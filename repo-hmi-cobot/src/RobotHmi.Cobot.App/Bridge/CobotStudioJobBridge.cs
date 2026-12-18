using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Cobot.Bridge;

/// <summary>
/// Thread-safe Cobot bridge consuming GET_STAGED_WELD_JOB, START_JOB (allow_t1_dry_run),
/// and optional weldstudio.cad_display_mesh/1 display meshes over HMI SDK v0.1.4 (ADR-013).
/// Lock order: _overlaySync -> { _sync, CobotShellHost._sync, viewport._sync, _client._stateLock } (strictly acyclic).
/// </summary>
public sealed class CobotStudioJobBridge
{
    private const double MaxHalfExtentMm = 1e6;
    private readonly object _overlaySync = new();
    private readonly object _sync = new();
    private readonly CobotDaemonClient _client;
    private StagedWeldJobDto? _stagedJob;
    private IReadOnlyList<WeldSeamTrail3D> _seamTrails = [];
    private WeldStudioDisplayMeshDto? _displayMesh;
    private long _stagedEpoch = -1, _meshEpoch = -1;
    private string _stagedModelName = "", _meshModelName = "", _stagedMorphSig = "", _meshMorphSig = "", _lastError = "";
    private IReadOnlyList<WeldSeamTrail3D>? _pushedTrailsRef;
    private bool _ownsStudioSeams, _ownsDisplayWorkpiece;
    private AvaloniaOpenGlViewportAdapter? _regMainVp, _regCompactVp;
    private TriangleMesh3D? _regMeshRef;
    private int _meshRegisterCount;

    public CobotStudioJobBridge(CobotDaemonClient client) =>
        _client = client ?? throw new ArgumentNullException(nameof(client));

    public StagedWeldJobDto? LastStagedJob { get { lock (_sync) return _stagedJob; } }
    public IReadOnlyList<WeldSeamTrail3D> ActiveSeamTrails { get { lock (_sync) return _seamTrails; } }
    public WeldStudioDisplayMeshDto? LoadedDisplayMesh { get { lock (_sync) return _displayMesh; } }
    public string LastError { get { lock (_sync) return _lastError; } }
    public int MeshRegisterCount { get { lock (_sync) return _meshRegisterCount; } }

    public bool IsLinkFresh =>
        _client.IsConnected &&
        _client.LastSafetyBanner.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry);

    public StagedWeldJobDto? RefreshStagedWeldJob(string? activeModelName = null)
    {
        if (!IsLinkFresh) { ClearCachedJobLocked("OFFLINE_F058", clearDisplayMesh: true); return null; }
        long epoch = _client.SessionEpoch;
        var res = _client.SendCommand("GET_STAGED_WELD_JOB");
        if (!res.Ok || res.Envelope is not { Type: "STAGED_WELD_JOB", IsOk: true } ||
            StagedWeldJobCodec.TryReadStagedWeldJob(res.Envelope.Payload) is not { } dto)
        {
            bool lost = !IsLinkFresh || _client.SessionEpoch != epoch || res.ErrorCode == "DISCONNECTED";
            string reason = lost ? "OFFLINE_F058" : (string.IsNullOrWhiteSpace(res.ErrorCode) ? "GET_STAGED_WELD_JOB_FAILED" : res.ErrorCode);
            ClearCachedJobLocked(reason, clearDisplayMesh: lost);
            return null;
        }
        var trails = BuildSeamTrails(dto);
        var snap = _client.LastSnapshot;
        string morph = BuildMorphSignature(in snap);
        lock (_sync)
        {
            if (!IsLinkFresh || _client.SessionEpoch != epoch)
            { ClearCachedJobUnlocked("OFFLINE_F058", clearDisplayMesh: true); return null; }
            _stagedJob = dto; _seamTrails = trails;
            _stagedEpoch = epoch; _stagedModelName = activeModelName ?? ""; _stagedMorphSig = morph;
            _lastError = "";
        }
        return dto;
    }

    public bool StartStagedWeldJob(bool allowT1DryRun, out string detail, string? activeModelName = null)
    {
        bool Fail(string msg, out string d) { d = msg; lock (_sync) _lastError = msg; return false; }
        if (!IsLinkFresh)
        { detail = "OFFLINE_F058: Telemetry offline or stale."; ClearCachedJobLocked(detail, clearDisplayMesh: true); return false; }
        var banner = _client.LastSafetyBanner;
        if (banner.State != SafetyBannerState.SafeReady || banner.MotionLocked)
            return Fail($"SAFETY_LOCKED: {banner.BannerText}", out detail);
        if (_client.IsJogOrBstepActive)
            return Fail("JOG_ACTIVE: Stop Jog/BSTEP before starting staged job.", out detail);
        var snap = _client.LastSnapshot;
        if (allowT1DryRun && snap.OperatingMode != CellOperatingMode.ManualT1)
            return Fail("MODE_FORBIDDEN: T1 Dry-Run requires ManualT1 mode.", out detail);
        if (!allowT1DryRun && (snap.OperatingMode != CellOperatingMode.Auto || snap.Wave7 is { Configured: true, AutExtEnabled: true }))
            return Fail("MODE_FORBIDDEN: Live weld start requires local Auto mode (not T1 or AUT_EXT).", out detail);

        StagedWeldJobDto? current; long stagedEpoch; string stagedModel, stagedMorph;
        lock (_sync) { current = _stagedJob; stagedEpoch = _stagedEpoch; stagedModel = _stagedModelName; stagedMorph = _stagedMorphSig; }
        long curEpoch = _client.SessionEpoch;
        string curModel = activeModelName ?? "", curMorph = BuildMorphSignature(in snap);
        if (current is not null && IsStagedJobInvalidated(current, in snap, stagedEpoch, curEpoch, stagedModel, curModel, stagedMorph, curMorph))
        {
            detail = "STAGED_JOB_STALE: Controller session, model, or job changed; press Refresh.";
            ClearCachedJobLocked(detail, clearDisplayMesh: stagedEpoch != curEpoch);
            return false;
        }
        if (current is not { HasStagedJob: true, ControllerPreflightVerified: true })
            return Fail("NO_VERIFIED_STAGED_JOB: Refresh a preflight-verified Studio job first.", out detail);
        if (!current.RecipeConfigured)
            return Fail("RECIPE_REQUIRED: Configure an active weld recipe on controller before starting.", out detail);

        var res = _client.StartOrResumeJob(isPaused: false, allowT1DryRun: allowT1DryRun);
        if (!IsLinkFresh || !_client.IsConnected || _client.SessionEpoch != curEpoch || string.Equals(res.ErrorCode, "DISCONNECTED", StringComparison.Ordinal))
        {
            detail = "OFFLINE_F058: Transport disconnected during START_JOB.";
            ClearCachedJobLocked(detail, clearDisplayMesh: true);
            return false;
        }
        if (res.Ok && res.Envelope is { Type: "JOB_STARTED", IsOk: true })
        {
            detail = res.Envelope.Payload["job_id"] is JsonValue jv && jv.TryGetValue<string>(out var jid) && !string.IsNullOrWhiteSpace(jid) ? jid : "JOB_STARTED";
            lock (_sync) _lastError = "";
            return true;
        }
        string code = !string.IsNullOrWhiteSpace(res.ErrorCode) ? res.ErrorCode : (res.Envelope?.Type ?? "START_REJECTED");
        detail = string.IsNullOrWhiteSpace(res.Detail) ? code : $"{code}: {res.Detail}";
        lock (_sync) _lastError = detail;
        return false;
    }

    public WeldStudioDisplayMeshDto LoadWorkpieceDisplayMesh(
        string sandboxRootDir, string relativeManifestPath, RigidTransform3d? tWorldRobotBase = null, string? activeModelName = null)
    {
        if (!IsLinkFresh) throw new InvalidOperationException("OFFLINE_F058: Connect fresh controller telemetry before loading CAD display mesh.");
        long epoch = _client.SessionEpoch;
        var dto = WeldStudioDisplayMeshLoader.Load(sandboxRootDir, relativeManifestPath, tWorldRobotBase);
        _ = ComputeValidatedHalfExtents(dto.Mesh);
        var snap = _client.LastSnapshot;
        string morph = BuildMorphSignature(in snap);
        lock (_sync)
        {
            if (!IsLinkFresh || _client.SessionEpoch != epoch)
                throw new InvalidOperationException("OFFLINE_F058: Controller link dropped or session changed while loading CAD display mesh.");
            _displayMesh = dto; _meshEpoch = epoch; _meshModelName = activeModelName ?? ""; _meshMorphSig = morph;
            _regMainVp = null; _regCompactVp = null; _regMeshRef = null; _lastError = "";
        }
        return dto;
    }

    public void ClearWorkpieceDisplayMesh()
    {
        lock (_sync)
        { _displayMesh = null; _meshEpoch = -1; _meshModelName = ""; _meshMorphSig = ""; _regMainVp = null; _regCompactVp = null; _regMeshRef = null; }
    }

    public void ClearOnDisconnectOrStale(CobotShellHost host)
    {
        ArgumentNullException.ThrowIfNull(host);
        lock (_overlaySync) ClearOnDisconnectOrStaleUnderOverlayLock(host);
    }

    public void ApplyOverlayToScene(CobotShellHost host, AvaloniaOpenGlViewportAdapter? mainViewport, AvaloniaOpenGlViewportAdapter? compactViewport = null)
    {
        ArgumentNullException.ThrowIfNull(host);
        lock (_overlaySync)
        {
            if (!IsLinkFresh) { ClearOnDisconnectOrStaleUnderOverlayLock(host); return; }

            var snap = _client.LastSnapshot;
            long curEpoch = _client.SessionEpoch;
            string curModel = host.ActiveRobotModel?.Name ?? "", curMorph = BuildMorphSignature(in snap);
            WeldStudioDisplayMeshDto? meshDto; IReadOnlyList<WeldSeamTrail3D> trails;
            bool pushSeams = false, clearSeams = false, clearOwnedWp = false, regMain = false, regCompact = false;
            lock (_sync)
            {
                if (_stagedJob is not null && IsStagedJobInvalidated(_stagedJob, in snap, _stagedEpoch, curEpoch, _stagedModelName, curModel, _stagedMorphSig, curMorph))
                    ClearCachedJobUnlocked("STAGED_JOB_CLEARED_BY_CONTROLLER", clearDisplayMesh: false);
                if (_displayMesh is not null &&
                    ((_meshEpoch >= 0 && _meshEpoch != curEpoch) ||
                     (_meshModelName.Length > 0 && curModel.Length > 0 && !string.Equals(_meshModelName, curModel, StringComparison.Ordinal)) ||
                     (_meshMorphSig.Length > 0 && curMorph.Length > 0 && !string.Equals(_meshMorphSig, curMorph, StringComparison.Ordinal))))
                { _displayMesh = null; _meshEpoch = -1; _meshModelName = ""; _meshMorphSig = ""; _regMainVp = null; _regCompactVp = null; _regMeshRef = null; }

                meshDto = _displayMesh; trails = _seamTrails;
                if (trails.Count > 0) { if (!ReferenceEquals(_pushedTrailsRef, trails)) pushSeams = true; }
                else if (_ownsStudioSeams) clearSeams = true;
                if (meshDto is null && _ownsDisplayWorkpiece) clearOwnedWp = true;
                if (meshDto is not null)
                {
                    if (mainViewport is not null && (!ReferenceEquals(_regMainVp, mainViewport) || !ReferenceEquals(_regMeshRef, meshDto.Mesh))) regMain = true;
                    if (compactViewport is not null && (!ReferenceEquals(_regCompactVp, compactViewport) || !ReferenceEquals(_regMeshRef, meshDto.Mesh))) regCompact = true;
                }
            }

            if (!IsLinkFresh || _client.SessionEpoch != curEpoch) { ClearOnDisconnectOrStaleUnderOverlayLock(host); return; }

            if (pushSeams) { host.SetStudioSeamTrails(trails); lock (_sync) { _pushedTrailsRef = trails; _ownsStudioSeams = true; } }
            else if (clearSeams) { host.SetStudioSeamTrails([]); lock (_sync) { _pushedTrailsRef = null; _ownsStudioSeams = false; } }

            if (meshDto is null)
            {
                if (clearOwnedWp) { host.ClearAttachedWorkpiece(WeldStudioDisplayMeshLoader.TargetNodeId); lock (_sync) _ownsDisplayWorkpiece = false; }
                return;
            }

            if (regMain && mainViewport is not null)
            { mainViewport.RegisterMesh(meshDto.MeshKey, meshDto.Mesh); lock (_sync) { _regMainVp = mainViewport; _regMeshRef = meshDto.Mesh; _meshRegisterCount++; } }
            if (regCompact && compactViewport is not null)
            { compactViewport.RegisterMesh(meshDto.MeshKey, meshDto.Mesh); lock (_sync) { _regCompactVp = compactViewport; _regMeshRef = meshDto.Mesh; } }

            if (!IsLinkFresh || _client.SessionEpoch != curEpoch) { ClearOnDisconnectOrStaleUnderOverlayLock(host); return; }

            if (host.TrySetAttachedWorkpiece(meshDto.NodeId, meshDto.MeshKey, meshDto.TBaseWorkpiece,
                ComputeValidatedHalfExtents(meshDto.Mesh), WorkpieceAttachmentFrame.WorldBase, meshDto.WorkpieceFrameId))
                lock (_sync) _ownsDisplayWorkpiece = true;
        }
    }

    private void ClearOnDisconnectOrStaleUnderOverlayLock(CobotShellHost host)
    {
        bool hadSeams, hadWp;
        lock (_sync)
        {
            ClearCachedJobUnlocked("OFFLINE_F058", clearDisplayMesh: true);
            hadSeams = _ownsStudioSeams; _ownsStudioSeams = false; _pushedTrailsRef = null;
            hadWp = _ownsDisplayWorkpiece; _ownsDisplayWorkpiece = false;
        }
        if (hadSeams) host.SetStudioSeamTrails([]);
        if (hadWp) host.ClearAttachedWorkpiece(WeldStudioDisplayMeshLoader.TargetNodeId);
    }

    private void ClearCachedJobLocked(string reason, bool clearDisplayMesh) { lock (_sync) ClearCachedJobUnlocked(reason, clearDisplayMesh); }

    private void ClearCachedJobUnlocked(string reason, bool clearDisplayMesh)
    {
        _stagedJob = null; _seamTrails = []; _stagedEpoch = -1; _stagedModelName = ""; _stagedMorphSig = "";
        if (clearDisplayMesh)
        { _displayMesh = null; _meshEpoch = -1; _meshModelName = ""; _meshMorphSig = ""; _regMainVp = null; _regCompactVp = null; _regMeshRef = null; }
        _lastError = reason;
    }

    private static string BuildMorphSignature(in TelemetrySnapshotV11 snap) =>
        snap.JointPositions is { ActiveJoints: > 0 } jp ? $"{jp.ActiveJoints}:{jp.ArmDof}:{jp.JointKindMask11}" : "";

    private static bool IsStagedJobInvalidated(
        StagedWeldJobDto job, in TelemetrySnapshotV11 snap,
        long stagedEpoch, long curEpoch, string stagedModel, string curModel, string stagedMorph, string curMorph)
    {
        if (stagedEpoch != curEpoch) return true;
        if (stagedModel.Length > 0 && curModel.Length > 0 && !string.Equals(stagedModel, curModel, StringComparison.Ordinal)) return true;
        if (stagedMorph.Length > 0 && curMorph.Length > 0 && !string.Equals(stagedMorph, curMorph, StringComparison.Ordinal)) return true;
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
            if (p is not { Length: 3 } || !IsBoundedCoord(p[0]) || !IsBoundedCoord(p[1]) || !IsBoundedCoord(p[2])) return null;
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
