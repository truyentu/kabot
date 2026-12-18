using System.IO;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Thread-safe bridge consuming GET_STAGED_WELD_JOB, START_JOB (allow_t1_dry_run),
/// and optional weldstudio.cad_display_mesh/1 display meshes over HMI SDK v0.1.4 (ADR-013).
/// Enforces fail-closed F058/session clearing, base-frame coordinate safety, and controller SafetyShield authority.
/// </summary>
public sealed class KukaStudioJobBridge
{
    private const double MaxHalfExtentMm = 1e6;
    private readonly object _sync = new();
    private readonly GenericDaemonIpcAdapter _adapter;
    private StagedWeldJobDto? _stagedJob;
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
        if (!_adapter.TryExecuteLockedClientIo(c => c.GetStagedWeldJob(), out var dto) || dto is null)
        { ClearCachedJobLocked("GET_STAGED_WELD_JOB_FAILED", clearDisplayMesh: !IsLinkFresh); return null; }
        if (!IsLinkFresh || !string.Equals(session, _adapter.SourceSession, StringComparison.Ordinal))
        { ClearCachedJobLocked("OFFLINE_F058", clearDisplayMesh: true); return null; }
        var trails = BuildSeamTrails(dto);
        lock (_sync)
        {
            _stagedJob = dto; _seamTrails = trails;
            _stagedSourceSession = session; _stagedActiveModelId = modelId; _lastError = "";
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
        var snap = _adapter.LastSnapshot;
        if (allowT1DryRun && snap.OperatingMode != CellOperatingMode.ManualT1)
            return Fail("MODE_FORBIDDEN: T1 Dry-Run requires ManualT1 mode.", out detail);
        if (!allowT1DryRun && snap.OperatingMode != CellOperatingMode.Auto)
            return Fail("MODE_FORBIDDEN: Live weld start requires Auto mode (use Dry-Run in T1).", out detail);

        StagedWeldJobDto? current; string stagedSession, stagedModel;
        lock (_sync) { current = _stagedJob; stagedSession = _stagedSourceSession; stagedModel = _stagedActiveModelId; }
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

        string startDetail = "";
        bool ioOk = _adapter.TryExecuteLockedClientIo(c => c.StartStagedWeldJob(allowT1DryRun, out startDetail), out bool started);
        if (!ioOk || !IsLinkFresh)
        { detail = "OFFLINE_F058: Transport disconnected during START_JOB."; ClearCachedJobLocked(detail, clearDisplayMesh: true); return false; }
        detail = startDetail;
        lock (_sync) _lastError = started ? "" : detail;
        return started;
    }

    public WeldStudioDisplayMeshDto LoadWorkpieceDisplayMesh(
        string sandboxRootDir, string relativeManifestPath, RigidTransform3d? tWorldRobotBase = null)
    {
        var dto = WeldStudioDisplayMeshLoader.Load(sandboxRootDir, relativeManifestPath, tWorldRobotBase);
        _ = ComputeValidatedHalfExtents(dto.Mesh);
        lock (_sync)
        {
            _displayMesh = dto; _meshSourceSession = _adapter.SourceSession; _meshActiveModelId = _adapter.ActiveModelId;
            _registeredViewport = null; _registeredMeshRef = null; _lastError = "";
        }
        return dto;
    }

    public void ClearWorkpieceDisplayMesh()
    {
        lock (_sync)
        { _displayMesh = null; _meshSourceSession = ""; _meshActiveModelId = ""; _registeredViewport = null; _registeredMeshRef = null; }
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
                ClearCachedJobUnlocked("STAGED_JOB_CLEARED_BY_CONTROLLER", clearDisplayMesh: false);
            if (_displayMesh is not null &&
                ((_meshSourceSession.Length > 0 && !string.Equals(_meshSourceSession, curSession, StringComparison.Ordinal)) ||
                 (_meshActiveModelId.Length > 0 && !string.Equals(_meshActiveModelId, curModel, StringComparison.Ordinal))))
            { _displayMesh = null; _meshSourceSession = ""; _meshActiveModelId = ""; _registeredViewport = null; _registeredMeshRef = null; }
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
        _stagedJob = null; _seamTrails = []; _stagedSourceSession = ""; _stagedActiveModelId = "";
        if (clearDisplayMesh)
        { _displayMesh = null; _meshSourceSession = ""; _meshActiveModelId = ""; _registeredViewport = null; _registeredMeshRef = null; }
        _lastError = reason;
    }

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
