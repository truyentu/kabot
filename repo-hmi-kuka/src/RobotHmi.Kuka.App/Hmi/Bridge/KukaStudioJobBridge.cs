using System.IO;
using System.Security.Cryptography;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Authoritative 8-key identity binding staged weld jobs and CAD workpiece display meshes (08-E / BS-15).
/// Any change across these 8 keys invalidates both cached staged job state and display mesh overlays.
/// </summary>
public sealed record StageBindingIdentity8(
    string ControllerBootId,
    ulong StagingRevision,
    string StageReceiptId,
    string ExecutionManifestSha256,
    string BindingKeySha256,
    ulong FrameRevision,
    string DisplayMeshManifestSha256,
    string StlSha256)
{
    public static readonly StageBindingIdentity8 Empty = new("", 0UL, "", "", "", 0UL, "", "");
    public bool HasTransactionalKeys => !string.IsNullOrEmpty(StageReceiptId) || StagingRevision > 0UL || !string.IsNullOrEmpty(ControllerBootId);
    public string SummaryKey => $"{ControllerBootId}|{StagingRevision}|{StageReceiptId}|{ExecutionManifestSha256}|{BindingKeySha256}|{FrameRevision}|{DisplayMeshManifestSha256}|{StlSha256}";
}

/// <summary>
/// Thread-safe bridge consuming GET_STAGED_WELD_JOB, GET_ACTIVE_CELL_SNAPSHOT, START_JOB (allow_t1_dry_run),
/// weldstudio.frame_binding/1, and optional weldstudio.cad_display_mesh/1 display meshes over HMI SDK v0.1.6 (ADR-013/ADR-015).
/// Enforces fail-closed F058/session/8-key invalidation, base-frame coordinate safety, transactional DRY_RUN lock, and controller SafetyShield authority.
/// </summary>
public sealed class KukaStudioJobBridge
{
    private const double MaxHalfExtentMm = 1e6;
    private const long MaxFrameBindingBytes = 1024L * 1024L;
    private readonly object _sync = new();
    private readonly GenericDaemonIpcAdapter _adapter;
    private StagedWeldJobDto? _stagedJob;
    private StageBindingIdentity8 _stagedBinding = StageBindingIdentity8.Empty;
    private StageBindingIdentity8 _meshBinding = StageBindingIdentity8.Empty;
    private bool _isTransactionalDryRunOnly;
    private string _stagedArtifactRoot = "", _stagedFrameBindingSha256 = "";
    private IReadOnlyList<WeldSeamTrail3D> _seamTrails = [];
    private WeldStudioDisplayMeshDto? _displayMesh;
    private string _stagedSourceSession = "", _stagedActiveModelId = "", _meshSourceSession = "", _meshActiveModelId = "", _lastError = "";
    private bool _ownsCadPackSeams;
    private IReadOnlyList<WeldSeamTrail3D>? _pushedTrailsRef;
    private HelixScene3DViewportAdapter? _registeredViewport;
    private TriangleMesh3D? _registeredMeshRef;
    private int _meshRegisterCount;

    public KukaStudioJobBridge(GenericDaemonIpcAdapter adapter) =>
        _adapter = adapter ?? throw new ArgumentNullException(nameof(adapter));

    public StagedWeldJobDto? LastStagedJob { get { lock (_sync) return _stagedJob; } }
    public StageBindingIdentity8 StagedBinding { get { lock (_sync) return _stagedBinding; } }
    public StageBindingIdentity8 MeshBinding { get { lock (_sync) return _meshBinding; } }
    public bool IsTransactionalDryRunOnly { get { lock (_sync) return _isTransactionalDryRunOnly; } }
    public string StagedArtifactRoot { get { lock (_sync) return _stagedArtifactRoot; } }
    public string ActiveBindingKey8Summary { get { lock (_sync) return $"{_stagedBinding.SummaryKey}|{_meshBinding.SummaryKey}|{_isTransactionalDryRunOnly}"; } }
    public IReadOnlyList<WeldSeamTrail3D> ActiveSeamTrails { get { lock (_sync) return _seamTrails; } }
    public WeldStudioDisplayMeshDto? LoadedDisplayMesh { get { lock (_sync) return _displayMesh; } }
    public string LastError { get { lock (_sync) return _lastError; } }
    public int MeshRegisterCount { get { lock (_sync) return _meshRegisterCount; } }

    public bool IsLinkFresh =>
        _adapter.IsConnected &&
        _adapter.LastSafetyBanner.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry);

    public StagedWeldJobDto? RefreshStagedWeldJob()
    {
        if (!IsLinkFresh) { ClearCachedJobLocked("OFFLINE_F058", clearDisplayMesh: true); return null; }
        string session = _adapter.SourceSession, modelId = _adapter.ActiveModelId;
        if (!_adapter.TryExecuteLockedClientIo(c => c.SendRaw("GET_STAGED_WELD_JOB", null, _adapter.PollTimeoutMs), out var env) || env is null || !env.IsOk)
        { ClearCachedJobLocked("GET_STAGED_WELD_JOB_FAILED", clearDisplayMesh: !IsLinkFresh); return null; }
        var dto = StagedWeldJobCodec.TryReadStagedWeldJob(env.Payload);
        if (dto is null)
        { ClearCachedJobLocked("GET_STAGED_WELD_JOB_DECODE_FAILED", clearDisplayMesh: !IsLinkFresh); return null; }
        if (!IsLinkFresh || !string.Equals(session, _adapter.SourceSession, StringComparison.Ordinal))
        { ClearCachedJobLocked("OFFLINE_F058", clearDisplayMesh: true); return null; }

        var nextBinding = ParseStageBinding8(env.Payload, out bool isTxStage, out string artRoot, out string fbSha);
        var trails = BuildSeamTrails(dto);
        lock (_sync)
        {
            bool bindingChanged = _stagedBinding.HasTransactionalKeys && nextBinding != _stagedBinding;
            bool meshMismatch = _displayMesh is not null &&
                ((_meshBinding.HasTransactionalKeys && nextBinding.HasTransactionalKeys && _meshBinding != nextBinding) ||
                 (nextBinding.HasTransactionalKeys && !string.IsNullOrEmpty(nextBinding.StlSha256) &&
                  !string.Equals(_displayMesh.StlSha256, nextBinding.StlSha256, StringComparison.OrdinalIgnoreCase)));
            if (bindingChanged || meshMismatch)
            {
                _displayMesh = null; _meshBinding = StageBindingIdentity8.Empty;
                _meshSourceSession = ""; _meshActiveModelId = ""; _registeredViewport = null; _registeredMeshRef = null;
            }
            _stagedJob = dto; _stagedBinding = nextBinding; _isTransactionalDryRunOnly = isTxStage;
            _stagedArtifactRoot = artRoot; _stagedFrameBindingSha256 = fbSha;
            _seamTrails = trails; _stagedSourceSession = session; _stagedActiveModelId = modelId; _lastError = "";
        }
        return dto;
    }

    public bool StartStagedWeldJob(bool allowT1DryRun, out string detail)
    {
        bool Fail(string msg, out string d) { d = msg; lock (_sync) _lastError = msg; return false; }
        if (!IsLinkFresh)
        { detail = "OFFLINE_F058: Telemetry offline or stale."; ClearCachedJobLocked(detail, clearDisplayMesh: true); return false; }
        var banner = _adapter.LastSafetyBanner;
        if (banner.State != SafetyBannerState.SafeReady || banner.MotionLocked) return Fail($"SAFETY_LOCKED: {banner.BannerText}", out detail);
        if (_adapter.IsJogOrBstepActive) return Fail("JOG_ACTIVE: Stop Jog/BSTEP before starting staged job.", out detail);

        StagedWeldJobDto? current; StageBindingIdentity8 cachedBinding; bool txDryRunOnly; string stagedSession, stagedModel;
        lock (_sync) { current = _stagedJob; cachedBinding = _stagedBinding; txDryRunOnly = _isTransactionalDryRunOnly; stagedSession = _stagedSourceSession; stagedModel = _stagedActiveModelId; }
        if (txDryRunOnly && !allowT1DryRun)
            return Fail("MODE_FORBIDDEN: Transactional stage locked to T1 DRY_RUN only.", out detail);

        var snap = _adapter.LastSnapshot;
        if (allowT1DryRun && snap.OperatingMode != CellOperatingMode.ManualT1)
            return Fail("MODE_FORBIDDEN: T1 Dry-Run requires ManualT1 mode.", out detail);
        if (!allowT1DryRun && snap.OperatingMode != CellOperatingMode.Auto)
            return Fail("MODE_FORBIDDEN: Live weld start requires Auto mode (use Dry-Run in T1).", out detail);

        string curSession = _adapter.SourceSession, curModel = _adapter.ActiveModelId;
        if (current is not null && IsStagedJobInvalidated(current, in snap, stagedSession, curSession, stagedModel, curModel))
        {
            detail = "STAGED_JOB_STALE: Controller session, model, or job changed; press Refresh.";
            ClearCachedJobLocked(detail, clearDisplayMesh: !string.Equals(stagedSession, curSession, StringComparison.Ordinal));
            return false;
        }
        if (current is not { HasStagedJob: true, ControllerPreflightVerified: true })
            return Fail("NO_VERIFIED_STAGED_JOB: Refresh a preflight-verified Studio job first.", out detail);
        if (!current.RecipeConfigured)
            return Fail("RECIPE_REQUIRED: Configure an active weld recipe on controller before starting.", out detail);

        if (txDryRunOnly && cachedBinding.HasTransactionalKeys)
        {
            var liveSnap = TryFetchActiveCellSnapshotIo();
            if (liveSnap is { } ls && IsSnapshotBindingMismatch(cachedBinding, ls))
            {
                detail = "STAGED_JOB_STALE: Active cell/stage binding changed on controller; press Refresh.";
                ClearCachedJobLocked(detail, clearDisplayMesh: true);
                return false;
            }
        }

        string startDetail = "";
        bool ioOk = _adapter.TryExecuteLockedClientIo(c => c.StartStagedWeldJob(allowT1DryRun, out startDetail), out bool started);
        if (!ioOk || !IsLinkFresh)
        { detail = "OFFLINE_F058: Transport disconnected during START_JOB."; ClearCachedJobLocked(detail, clearDisplayMesh: true); return false; }
        detail = startDetail;
        lock (_sync) _lastError = started ? "" : detail;
        return started;
    }

    public WeldStudioDisplayMeshDto LoadWorkpieceDisplayMeshFromArtifactRoot(string verifiedArtifactRoot)
    {
        if (string.IsNullOrWhiteSpace(verifiedArtifactRoot)) throw new ArgumentException("Artifact root is required.", nameof(verifiedArtifactRoot));
        string root = Path.GetFullPath(verifiedArtifactRoot);
        if (!Directory.Exists(root)) throw new DirectoryNotFoundException($"Artifact root not found: {root}");
        if ((File.GetAttributes(root) & FileAttributes.ReparsePoint) != 0) throw new InvalidDataException("Artifact root must not be a symlink or reparse point.");
        string fbPath = Path.Combine(root, "frame_binding.json");
        if (!File.Exists(fbPath)) throw new FileNotFoundException("frame_binding.json is required in transactional artifact root.", fbPath);
        return LoadWorkpieceDisplayMesh(root, "display_mesh.json", tWorldRobotBase: null);
    }

    public WeldStudioDisplayMeshDto LoadWorkpieceDisplayMesh(
        string sandboxRootDir, string relativeManifestPath, RigidTransform3d? tWorldRobotBase = null)
    {
        string root = Path.GetFullPath(sandboxRootDir);
        string sessionBefore = _adapter.SourceSession, modelBefore = _adapter.ActiveModelId;
        StageBindingIdentity8 bindingBefore; string expectedFbSha;
        lock (_sync) { bindingBefore = _stagedBinding; expectedFbSha = _stagedFrameBindingSha256; }
        ActiveCellSnapshotLite? snapBefore = bindingBefore.HasTransactionalKeys ? TryFetchActiveCellSnapshotIo() : null;

        string? fbBindingKey = null, fbDmSha = null, fbStlSha = null;
        string fbCandidate = Path.Combine(root, "frame_binding.json");
        if (tWorldRobotBase is null && File.Exists(fbCandidate))
        {
            tWorldRobotBase = LoadValidatedFrameBinding(fbCandidate, expectedFbSha, bindingBefore, snapBefore, out fbBindingKey, out fbDmSha, out fbStlSha);
        }

        // Validate containment, symlink safety, 5 MiB cap, STL SHA-256, and hardware_validated=false FIRST via SDK loader.
        var dto = WeldStudioDisplayMeshLoader.Load(root, relativeManifestPath, tWorldRobotBase);
        _ = ComputeValidatedHalfExtents(dto.Mesh);
        string manifestFull = Path.GetFullPath(Path.Combine(root, relativeManifestPath));
        string manifestSha = ComputeFileSha256Hex(manifestFull);
        if (!string.IsNullOrEmpty(fbDmSha) && !string.Equals(manifestSha, fbDmSha, StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("display_mesh.json SHA-256 does not match frame_binding.json.");
        if (!string.IsNullOrEmpty(bindingBefore.DisplayMeshManifestSha256) &&
            !string.Equals(manifestSha, bindingBefore.DisplayMeshManifestSha256, StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("display_mesh.json SHA-256 does not match active controller stage.");
        if (!string.IsNullOrEmpty(fbStlSha) && !string.Equals(dto.StlSha256, fbStlSha, StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("STL SHA-256 does not match frame_binding.json.");
        if (!string.IsNullOrEmpty(bindingBefore.StlSha256) &&
            !string.Equals(dto.StlSha256, bindingBefore.StlSha256, StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("STL SHA-256 does not match active controller stage.");

        // 08-E §7.2 Post-I/O race guard: verify cell/stage identity did not mutate during mesh load.
        if (snapBefore is { } sb)
        {
            var snapAfter = TryFetchActiveCellSnapshotIo();
            if (snapAfter is null || snapAfter != sb)
                throw new InvalidOperationException("STAGE_BINDING_CHANGED_DURING_MESH_LOAD");
        }
        lock (_sync)
        {
            if (!string.Equals(sessionBefore, _adapter.SourceSession, StringComparison.Ordinal) ||
                !string.Equals(modelBefore, _adapter.ActiveModelId, StringComparison.Ordinal) ||
                (bindingBefore.HasTransactionalKeys && _stagedBinding != bindingBefore))
            {
                throw new InvalidOperationException("STAGE_BINDING_CHANGED_DURING_MESH_LOAD");
            }
            _displayMesh = dto;
            _meshBinding = bindingBefore.HasTransactionalKeys
                ? bindingBefore with
                {
                    BindingKeySha256 = !string.IsNullOrEmpty(bindingBefore.BindingKeySha256) ? bindingBefore.BindingKeySha256 : (fbBindingKey ?? ""),
                    DisplayMeshManifestSha256 = !string.IsNullOrEmpty(bindingBefore.DisplayMeshManifestSha256) ? bindingBefore.DisplayMeshManifestSha256 : manifestSha,
                    StlSha256 = !string.IsNullOrEmpty(bindingBefore.StlSha256) ? bindingBefore.StlSha256 : (dto.StlSha256 ?? "")
                }
                : new StageBindingIdentity8("", 0UL, "", "", fbBindingKey ?? "", 0UL, manifestSha, dto.StlSha256 ?? "");
            _meshSourceSession = sessionBefore; _meshActiveModelId = modelBefore;
            _registeredViewport = null; _registeredMeshRef = null; _lastError = "";
        }
        return dto;
    }

    public void ClearWorkpieceDisplayMesh()
    {
        lock (_sync)
        { _displayMesh = null; _meshBinding = StageBindingIdentity8.Empty; _meshSourceSession = ""; _meshActiveModelId = ""; _registeredViewport = null; _registeredMeshRef = null; }
    }

    public void ApplyOverlayToScene(KukaShellHost host, CadMultiSeamTechPack cadPack, HelixScene3DViewportAdapter? viewport)
    {
        ArgumentNullException.ThrowIfNull(host);
        ArgumentNullException.ThrowIfNull(cadPack);
        if (!IsLinkFresh)
        {
            bool clearSeams;
            lock (_sync)
            { ClearCachedJobUnlocked("OFFLINE_F058", clearDisplayMesh: true); clearSeams = _ownsCadPackSeams; _ownsCadPackSeams = false; _pushedTrailsRef = null; }
            if (clearSeams) cadPack.SetExtractedSeams([]);
            host.SceneBuilder.ClearAttachedWorkpiece(WeldStudioDisplayMeshLoader.TargetNodeId);
            return;
        }

        var snap = _adapter.LastSnapshot;
        string curSession = _adapter.SourceSession, curModel = _adapter.ActiveModelId;
        WeldStudioDisplayMeshDto? meshDto; IReadOnlyList<WeldSeamTrail3D> trails;
        bool shouldClearCadSeams = false, shouldPushCadSeams = false, shouldRegisterMesh = false;
        lock (_sync)
        {
            if (_stagedJob is not null && IsStagedJobInvalidated(_stagedJob, in snap, _stagedSourceSession, curSession, _stagedActiveModelId, curModel))
                ClearCachedJobUnlocked("STAGED_JOB_CLEARED_BY_CONTROLLER", clearDisplayMesh: _meshBinding.HasTransactionalKeys);
            if (_displayMesh is not null &&
                ((_meshSourceSession.Length > 0 && !string.Equals(_meshSourceSession, curSession, StringComparison.Ordinal)) ||
                 (_meshActiveModelId.Length > 0 && !string.Equals(_meshActiveModelId, curModel, StringComparison.Ordinal)) ||
                 (_meshBinding.HasTransactionalKeys && _stagedBinding.HasTransactionalKeys && _meshBinding != _stagedBinding)))
            { _displayMesh = null; _meshBinding = StageBindingIdentity8.Empty; _meshSourceSession = ""; _meshActiveModelId = ""; _registeredViewport = null; _registeredMeshRef = null; }
            meshDto = _displayMesh; trails = _seamTrails;
            if (trails.Count > 0)
            { if (!ReferenceEquals(_pushedTrailsRef, trails)) { shouldPushCadSeams = true; _pushedTrailsRef = trails; _ownsCadPackSeams = true; } }
            else if (_ownsCadPackSeams)
            { shouldClearCadSeams = true; _ownsCadPackSeams = false; _pushedTrailsRef = null; }
            if (meshDto is not null && viewport is not null &&
                (!ReferenceEquals(_registeredViewport, viewport) || !ReferenceEquals(_registeredMeshRef, meshDto.Mesh)))
                shouldRegisterMesh = true;
        }

        if (shouldPushCadSeams) cadPack.SetExtractedSeams(trails);
        else if (shouldClearCadSeams) cadPack.SetExtractedSeams([]);
        if (meshDto is null) { host.SceneBuilder.ClearAttachedWorkpiece(WeldStudioDisplayMeshLoader.TargetNodeId); return; }

        if (shouldRegisterMesh && viewport is not null)
        {
            var disp = viewport.Viewport.Dispatcher;
            if (!disp.HasShutdownStarted && !disp.HasShutdownFinished)
            {
                void Reg() => viewport.RegisterMesh(meshDto.MeshKey, meshDto.Mesh);
                if (disp.CheckAccess()) Reg(); else disp.Invoke(Reg);
                lock (_sync) { _registeredViewport = viewport; _registeredMeshRef = meshDto.Mesh; _meshRegisterCount++; }
            }
        }
        host.SceneBuilder.SetAttachedWorkpiece(
            meshDto.NodeId, meshDto.MeshKey, meshDto.TBaseWorkpiece, ComputeValidatedHalfExtents(meshDto.Mesh),
            WorkpieceAttachmentFrame.WorldBase, meshDto.WorkpieceFrameId);
    }

    private void ClearCachedJobLocked(string reason, bool clearDisplayMesh) { lock (_sync) ClearCachedJobUnlocked(reason, clearDisplayMesh); }

    private void ClearCachedJobUnlocked(string reason, bool clearDisplayMesh)
    {
        _stagedJob = null; _stagedBinding = StageBindingIdentity8.Empty; _isTransactionalDryRunOnly = false;
        _stagedArtifactRoot = ""; _stagedFrameBindingSha256 = "";
        _seamTrails = []; _stagedSourceSession = ""; _stagedActiveModelId = "";
        if (clearDisplayMesh)
        { _displayMesh = null; _meshBinding = StageBindingIdentity8.Empty; _meshSourceSession = ""; _meshActiveModelId = ""; _registeredViewport = null; _registeredMeshRef = null; }
        _lastError = reason;
    }

    private readonly record struct ActiveCellSnapshotLite(string ControllerBootId, ulong StagingRevision, string ActiveStageReceiptId, string BindingKeySha256, ulong FrameRevision);

    private ActiveCellSnapshotLite? TryFetchActiveCellSnapshotIo()
    {
        if (!_adapter.TryExecuteLockedClientIo(c => c.SendRaw("GET_ACTIVE_CELL_SNAPSHOT", new JsonObject(), _adapter.PollTimeoutMs), out var env) || env is null || !env.IsOk)
            return null;
        string boot = ReadStr(env.Payload["controller_boot_id"]);
        string bkey = ReadStr(env.Payload["binding_key_sha256"]);
        string rcpt = ReadStr(env.Payload["active_stage_receipt_id"]);
        ulong srev = ReadU64(env.Payload["staging_revision"]), frev = ReadU64(env.Payload["frame_revision"]);
        return string.IsNullOrEmpty(boot) ? null : new ActiveCellSnapshotLite(boot, srev, rcpt, bkey, frev);
    }

    private static bool IsSnapshotBindingMismatch(StageBindingIdentity8 cached, ActiveCellSnapshotLite live) =>
        (!string.IsNullOrEmpty(cached.ControllerBootId) && !string.Equals(cached.ControllerBootId, live.ControllerBootId, StringComparison.Ordinal)) ||
        cached.StagingRevision != live.StagingRevision ||
        (!string.IsNullOrEmpty(cached.StageReceiptId) && !string.Equals(cached.StageReceiptId, live.ActiveStageReceiptId, StringComparison.Ordinal)) ||
        (!string.IsNullOrEmpty(cached.BindingKeySha256) && !string.Equals(cached.BindingKeySha256, live.BindingKeySha256, StringComparison.OrdinalIgnoreCase)) ||
        cached.FrameRevision != live.FrameRevision;

    private static StageBindingIdentity8 ParseStageBinding8(JsonObject p, out bool isTxDryRunOnly, out string artifactRoot, out string frameBindingSha)
    {
        bool tx = p["transactional_stage"] is JsonValue tv && tv.TryGetValue<bool>(out var b) && b;
        string boot = ReadStr(p["controller_boot_id"]), rcpt = ReadStr(p["stage_receipt_id"]), man = ReadStr(p["execution_manifest_sha256"]);
        string bkey = ReadStr(p["binding_key_sha256"]), dmSha = ReadStr(p["display_mesh_manifest_sha256"]), stlSha = ReadStr(p["stl_sha256"]);
        ulong srev = ReadU64(p["staging_revision"]), frev = ReadU64(p["frame_revision"]);
        artifactRoot = ReadStr(p["artifact_root"]);
        frameBindingSha = ReadStr(p["frame_binding_sha256"]);
        isTxDryRunOnly = tx || !string.IsNullOrEmpty(rcpt);
        return new StageBindingIdentity8(boot, srev, rcpt, man, bkey, frev, dmSha, stlSha);
    }

    private static RigidTransform3d LoadValidatedFrameBinding(
        string fbPath, string expectedFbSha, StageBindingIdentity8 activeBinding, ActiveCellSnapshotLite? liveSnap,
        out string bindingKeySha, out string displayMeshSha, out string stlSha)
    {
        var fi = new FileInfo(fbPath);
        if (!fi.Exists || (fi.Attributes & FileAttributes.ReparsePoint) != 0) throw new InvalidDataException("frame_binding.json missing or symlink/reparse point.");
        if (fi.Length <= 0 || fi.Length > MaxFrameBindingBytes) throw new InvalidDataException("frame_binding.json exceeds 1 MiB cap.");
        byte[] raw = File.ReadAllBytes(fbPath);
        string actualSha = Convert.ToHexString(SHA256.HashData(raw)).ToLowerInvariant();
        if (!string.IsNullOrEmpty(expectedFbSha) && !string.Equals(actualSha, expectedFbSha, StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("frame_binding.json SHA-256 mismatch with controller stage.");
        using var doc = JsonDocument.Parse(raw);
        var root = doc.RootElement;
        if (root.ValueKind != JsonValueKind.Object) throw new InvalidDataException("frame_binding.json root must be object.");
        if (!root.TryGetProperty("schema_id", out var sid) || sid.GetString() != "weldstudio.frame_binding/1")
            throw new InvalidDataException("frame_binding.json schema_id must be weldstudio.frame_binding/1.");
        if (!root.TryGetProperty("hardware_validated", out var hv) || hv.ValueKind != JsonValueKind.False ||
            !root.TryGetProperty("live_acquisition", out var la) || la.ValueKind != JsonValueKind.False)
            throw new InvalidDataException("frame_binding.json must lock hardware_validated=false and live_acquisition=false.");
        bindingKeySha = root.TryGetProperty("binding_key_sha256", out var bk) && bk.ValueKind == JsonValueKind.String ? (bk.GetString() ?? "") : "";
        displayMeshSha = root.TryGetProperty("display_mesh_manifest_sha256", out var dm) && dm.ValueKind == JsonValueKind.String ? (dm.GetString() ?? "") : "";
        stlSha = root.TryGetProperty("stl_sha256", out var st) && st.ValueKind == JsonValueKind.String ? (st.GetString() ?? "") : "";
        if (!IsHex64(bindingKeySha) || !IsHex64(displayMeshSha) || !IsHex64(stlSha))
            throw new InvalidDataException("frame_binding.json requires valid 64-hex binding_key_sha256, display_mesh_manifest_sha256, and stl_sha256.");
        string expectedKey = !string.IsNullOrEmpty(liveSnap?.BindingKeySha256) ? liveSnap.Value.BindingKeySha256 : activeBinding.BindingKeySha256;
        if (!string.IsNullOrEmpty(expectedKey) && !string.Equals(expectedKey, bindingKeySha, StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("frame_binding.json binding_key_sha256 mismatch with active robot instance.");
        if (!root.TryGetProperty("t_world_from_robot_base", out var tfObj) || tfObj.ValueKind != JsonValueKind.Object ||
            !tfObj.TryGetProperty("matrix_4x4_row_major", out var matEl) || matEl.ValueKind != JsonValueKind.Array || matEl.GetArrayLength() != 16)
            throw new InvalidDataException("frame_binding.json missing valid t_world_from_robot_base.matrix_4x4_row_major.");
        double[] m = new double[16];
        for (int i = 0; i < 16; i++)
        {
            if (matEl[i].ValueKind != JsonValueKind.Number || !double.IsFinite(m[i] = matEl[i].GetDouble()))
                throw new InvalidDataException("frame_binding.json contains non-finite transform element.");
        }
        if (!Workcell6dSupervisionFormatter.IsValidRigid16(m) ||
            Math.Abs(m[3]) > MaxHalfExtentMm || Math.Abs(m[7]) > MaxHalfExtentMm || Math.Abs(m[11]) > MaxHalfExtentMm)
            throw new InvalidDataException("frame_binding.json t_world_from_robot_base is not a valid bounded rigid SE(3) matrix.");
        return new RigidTransform3d(new Mat3d(m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]), new Vec3d(m[3], m[7], m[11]));
    }

    private static bool IsHex64(string? s) { if (s is not { Length: 64 }) return false; foreach (char c in s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false; return true; }

    private static string ComputeFileSha256Hex(string path) => Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(path))).ToLowerInvariant();
    private static string ReadStr(JsonNode? n) => n is JsonValue jv && jv.TryGetValue<string>(out var s) ? s : "";
    private static ulong ReadU64(JsonNode? n) => n is JsonValue jv ? (jv.TryGetValue<ulong>(out var u) ? u : (jv.TryGetValue<long>(out var l) && l >= 0 ? (ulong)l : 0UL)) : 0UL;

    private static bool IsStagedJobInvalidated(
        StagedWeldJobDto job, in TelemetrySnapshotV11 snap, string stagedSession, string curSession, string stagedModel, string curModel)
    {
        if (!string.Equals(stagedSession, curSession, StringComparison.Ordinal) ||
            !string.Equals(stagedModel, curModel, StringComparison.Ordinal)) return true;
        if (!job.HasStagedJob) return false;
        if (snap.Status is { } st &&
            (string.Equals(st.JobState, "EMPTY", StringComparison.OrdinalIgnoreCase) ||
             (!string.IsNullOrEmpty(st.JobId) && !string.Equals(st.JobId, job.JobId, StringComparison.Ordinal)))) return true;
        return snap.WeldState is { Configured: true, HasWeldJob: false };
    }

    private static Vec3d ComputeValidatedHalfExtents(TriangleMesh3D mesh)
    {
        var min = mesh.BoundsMinMm; var max = mesh.BoundsMaxMm;
        if (!min.IsFinite || !max.IsFinite) throw new InvalidDataException("Display mesh bounds are non-finite.");
        var half = new Vec3d(Math.Max(1.0, (max.X - min.X) * 0.5), Math.Max(1.0, (max.Y - min.Y) * 0.5), Math.Max(1.0, (max.Z - min.Z) * 0.5));
        if (!half.IsFinite || half.X > MaxHalfExtentMm || half.Y > MaxHalfExtentMm || half.Z > MaxHalfExtentMm)
            throw new InvalidDataException($"Display mesh half extents exceed {MaxHalfExtentMm} mm cap.");
        return half;
    }

    public static IReadOnlyList<WeldSeamTrail3D> BuildSeamTrails(StagedWeldJobDto dto)
    {
        if (!dto.HasStagedJob || dto.Seams.Count == 0) return [];
        var list = new List<WeldSeamTrail3D>(dto.Seams.Count);
        foreach (var sm in dto.Seams)
        {
            List<Vec3d>? pts = null;
            if (sm.PointsBaseMm.Count >= 2) pts = TryConvertPoints(sm.PointsBaseMm, null);
            else if (sm.PointsWpMm.Count >= 2 && dto.WorkpieceFrame is { } wf &&
                     string.Equals(wf.Parent, "base", StringComparison.Ordinal) &&
                     Workcell6dSupervisionFormatter.IsValidRigid16(wf.TransformParentToFrame16) &&
                     (string.IsNullOrWhiteSpace(sm.FrameId) || string.Equals(sm.FrameId, wf.FrameId, StringComparison.Ordinal)))
                pts = TryConvertPoints(sm.PointsWpMm, wf.TransformParentToFrame16);
            if (pts is { Count: >= 2 })
                list.Add(new WeldSeamTrail3D($"studio:{sm.SeamId}", "base", pts, ArcActive: string.Equals(dto.WeldState, "ARC_ACTIVE", StringComparison.Ordinal)));
        }
        return list;
    }

    private static List<Vec3d>? TryConvertPoints(IReadOnlyList<double[]> src, double[]? tf16)
    {
        var pts = new List<Vec3d>(src.Count);
        foreach (var p in src)
        {
            if (p.Length != 3 || !IsBoundedCoord(p[0]) || !IsBoundedCoord(p[1]) || !IsBoundedCoord(p[2])) return null;
            double x = p[0], y = p[1], z = p[2];
            if (tf16 is not null)
            {
                x = tf16[0] * p[0] + tf16[1] * p[1] + tf16[2] * p[2] + tf16[3];
                y = tf16[4] * p[0] + tf16[5] * p[1] + tf16[6] * p[2] + tf16[7];
                z = tf16[8] * p[0] + tf16[9] * p[1] + tf16[10] * p[2] + tf16[11];
                if (!IsBoundedCoord(x) || !IsBoundedCoord(y) || !IsBoundedCoord(z)) return null;
            }
            pts.Add(new Vec3d(x, y, z));
        }
        return pts;
    }

    private static bool IsBoundedCoord(double v) => double.IsFinite(v) && Math.Abs(v) <= StagedWeldJobCodec.MaxCoordMm;
}
