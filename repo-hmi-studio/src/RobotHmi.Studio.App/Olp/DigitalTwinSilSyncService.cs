using System.Runtime.CompilerServices;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Avalonia;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Studio.Olp;

public enum LiveTrailSegmentMode { None, DryRun, ArcOn, Completed }
public sealed record DiscoveredRobotPackageInfo(string FileName, string ModelId, string RobotName, int ArmDof, int ExtDof, bool HasBaseMesh, int VisualMeshCount);

/// <summary>Live Digital Twin FK/weld synchronizer bridging StudioDaemonSession telemetry to Scene3DFrameBuilder.</summary>
public sealed class DigitalTwinSilSyncService
{
    public const string LiveTcpTrailSeamId = "live_tcp_trail";
    private const double MinTrailStepMm = 0.25, MaxJointCoordAbs = 1e6, MaxTrailSpeedMmPerSec = 10000.0;
    private static readonly ConditionalWeakTable<Scene3DFrameBuilder, StrongBox<long>> SharedRevs = new();
    private static readonly ConditionalWeakTable<Scene3DFrameBuilder, StrongBox<RigidTransform3d>> SharedWpFrames = new();
    internal sealed record PreparedRobotPackage(string FullRoot, string RelativeYamlPath, RobotKinematicsModel3D Model, FkResult3D HomeFk, string[] ChainIds, IReadOnlyDictionary<string, TriangleMesh3D> Meshes, string LinkWarning);

    private readonly Scene3DFrameBuilder _sceneBuilder;
    private readonly object _sceneSyncLock, _stateLock = new();
    private readonly AvaloniaScene3DViewportControl? _viewport;
    private readonly int _maxLiveTrailPoints;
    private readonly List<Vec3d> _liveTrail = [];
    private readonly List<double> _liveTrailSpeeds = [];
    private RobotKinematicsModel3D? _robotModel;
    private FkResult3D? _lastFk;
    private double _lastFkParityErrorMm = double.NaN;
    private bool _liveWeldArcOn, _liveDryRunActive;
    private LiveTrailSegmentMode _liveTrailMode = LiveTrailSegmentMode.None;
    private long _lastTrailTsMs;
    private string _liveWeldState = "DISCONNECTED", _lastLinkMeshWarning = "";
    private string? _activePackagesDir, _activeRobotYamlPath;
    private int _loadedRobotLinkMeshCount;
    private long _syncCount, _modelGen;

    public DigitalTwinSilSyncService(Scene3DFrameBuilder sceneBuilder, object sceneSyncLock, AvaloniaScene3DViewportControl? viewport = null, int maxLiveTrailPoints = 2048)
    { _sceneBuilder = sceneBuilder ?? throw new ArgumentNullException(nameof(sceneBuilder)); _sceneSyncLock = sceneSyncLock ?? throw new ArgumentNullException(nameof(sceneSyncLock)); _viewport = viewport; _maxLiveTrailPoints = Math.Clamp(maxLiveTrailPoints, 16, 16384); }

    internal static ulong NextSceneRevision(Scene3DFrameBuilder b) => (ulong)Interlocked.Increment(ref SharedRevs.GetOrCreateValue(b).Value);
    internal static RigidTransform3d GetSharedWorkpieceFrame(Scene3DFrameBuilder b) => SharedWpFrames.TryGetValue(b, out var box) ? box.Value : RigidTransform3d.Identity;
    public RobotKinematicsModel3D? ActiveRobotModel { get { lock (_stateLock) return _robotModel; } }
    public FkResult3D? LastFk { get { lock (_stateLock) return _lastFk; } }
    public double LastFkParityErrorMm { get { lock (_stateLock) return _lastFkParityErrorMm; } }
    public bool LiveWeldArcOn { get { lock (_stateLock) return _liveWeldArcOn; } }
    public bool LiveDryRunActive { get { lock (_stateLock) return _liveDryRunActive; } }
    public string LiveWeldState { get { lock (_stateLock) return _liveWeldState; } }
    public LiveTrailSegmentMode LiveTrailMode { get { lock (_sceneSyncLock) return _liveTrailMode; } }
    public int LoadedRobotLinkMeshCount { get { lock (_stateLock) return _loadedRobotLinkMeshCount; } }
    public string LastLinkMeshWarning { get { lock (_stateLock) return _lastLinkMeshWarning; } }
    public string? ActivePackagesDir { get { lock (_stateLock) return _activePackagesDir; } }
    public string? ActiveRobotYamlPath { get { lock (_stateLock) return _activeRobotYamlPath; } }
    public int LiveTrailPointCount { get { lock (_sceneSyncLock) return _liveTrail.Count; } }
    public long SyncCount { get { lock (_stateLock) return _syncCount; } }
    public event EventHandler? TwinUpdated;

    public static IReadOnlyList<DiscoveredRobotPackageInfo> DiscoverRobotPackages(string packagesRootDir)
    {
        if (string.IsNullOrWhiteSpace(packagesRootDir)) throw new InvalidDataException("Packages root directory must be non-empty.");
        string tr = packagesRootDir.TrimStart(); if (packagesRootDir.Any(c => c < 0x20 || c == 0x7F) || (tr.Length >= 2 && (tr[0] is '\\' or '/') && (tr[1] is '\\' or '/'))) throw new UnauthorizedAccessException("Unsafe packages root rejected.");
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir));
        if (!Directory.Exists(fullRoot)) throw new DirectoryNotFoundException($"Packages directory not found: {fullRoot}");
        if ((File.GetAttributes(fullRoot) & FileAttributes.ReparsePoint) != 0 || new DirectoryInfo(fullRoot).LinkTarget is not null) throw new UnauthorizedAccessException("Symlink/reparse packages directory rejected.");
        var results = new List<DiscoveredRobotPackageInfo>();
        foreach (var full in Directory.GetFiles(fullRoot, "*.yaml", SearchOption.TopDirectoryOnly).OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal))
        { string fn = Path.GetFileName(full); try { var m = RobotPackageAndMeshLoader.LoadRobotYaml(fullRoot, fn); results.Add(new(fn, Path.GetFileNameWithoutExtension(fn), m.Name, m.ArmDof, m.ExtDof, !string.IsNullOrWhiteSpace(m.BaseMeshPath), (string.IsNullOrWhiteSpace(m.BaseMeshPath) ? 0 : 1) + m.Joints.Count(j => !string.IsNullOrWhiteSpace(j.VisualMeshPath)))); } catch (Exception ex) when (ex is UnauthorizedAccessException or InvalidDataException or IOException or ArgumentException) { } }
        return results.AsReadOnly();
    }
    internal static PreparedRobotPackage PrepareRobotPackage(string packagesRootDir, string relativeYamlPath)
    {
        var model = RobotPackageAndMeshLoader.LoadRobotYaml(packagesRootDir, relativeYamlPath);
        var homeFk = NdofKinematics3D.ComputeFk(model, NdofKinematics3D.GetHomeJointsSi(model));
        var chainIds = homeFk.JointFrames.Where(jf => jf.Role != ExternalAxisRole.Positioner).Select(jf => $"robot:joint:{jf.JointName}").ToArray();
        IReadOnlyDictionary<string, TriangleMesh3D> meshes = new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal); string warn = "";
        try { meshes = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(packagesRootDir, model); } catch (Exception ex) when (ex is UnauthorizedAccessException or InvalidDataException or IOException or ArgumentException) { warn = ex.Message; }
        return new(Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir)), relativeYamlPath, model, homeFk, chainIds, meshes, warn);
    }
    public RobotKinematicsModel3D LoadRobotPackage(string packagesRootDir, string relativeYamlPath) => CommitPreparedRobotPackage(PrepareRobotPackage(packagesRootDir, relativeYamlPath));
    internal RobotKinematicsModel3D CommitPreparedRobotPackage(PreparedRobotPackage p, Action<RobotKinematicsModel3D, FkResult3D?>? beforeCommitLocked = null)
    {
        lock (_sceneSyncLock)
        {
            FkResult3D? prevFk; lock (_stateLock) prevFk = _lastFk;
            _sceneBuilder.SetRobotState(p.Model, p.HomeFk);
            beforeCommitLocked?.Invoke(p.Model, prevFk);
            SharedWpFrames.GetOrCreateValue(_sceneBuilder).Value = p.HomeFk.WorldWorkpiece;
            ClearLiveTrailLocked();
            _viewport?.SetRobotVisualProfile(p.Model.Name);
            _viewport?.SetRobotLinkMeshes(p.Meshes);
            lock (_stateLock) { _robotModel = p.Model; _lastFk = p.HomeFk; _lastFkParityErrorMm = double.NaN; _loadedRobotLinkMeshCount = p.Meshes.Count; _lastLinkMeshWarning = p.LinkWarning; _activePackagesDir = p.FullRoot; _activeRobotYamlPath = p.RelativeYamlPath; _modelGen++; }
            _viewport?.SetRobotChainOrder(p.ChainIds);
            var snap = _sceneBuilder.BuildDiffSnapshot(NextSceneRevision(_sceneBuilder), DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            _viewport?.SyncSceneGraph(in snap);
        }
        TwinUpdated?.Invoke(this, EventArgs.Empty);
        return p.Model;
    }

    public void ClearLiveTrail()
    {
        lock (_sceneSyncLock)
        { ClearLiveTrailLocked(); var snap = _sceneBuilder.BuildDiffSnapshot(NextSceneRevision(_sceneBuilder), DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()); _viewport?.SyncSceneGraph(in snap); }
        TwinUpdated?.Invoke(this, EventArgs.Empty);
    }

    public void NotifyConnectionLost(ConnectionFreshnessState freshness) => FailStatus(freshness == ConnectionFreshnessState.StaleTelemetry ? "STALE" : "DISCONNECTED");

    public bool ApplyTelemetry(in TelemetrySnapshotV11 snap)
    {
        if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh) { NotifyConnectionLost(snap.Freshness); return false; }
        if (snap.JointPositions is not { } jp) return FailStatus(snap.Status is { Configured: false } ? "UNCONFIGURED" : "NO_JOINTS");

        RobotKinematicsModel3D? model; long gen; lock (_stateLock) { model = _robotModel; gen = _modelGen; }
        bool arcOn = snap.WeldState?.ArcOn ?? snap.BurstWeldState?.ArcOn ?? false;
        bool rawDry = (snap.WeldState is { DryRun: true } ws && ws.WeldState == "ARC_ACTIVE") || (snap.BurstWeldState is { DryRun: true } bws && bws.WeldState == "ARC_ACTIVE") || (snap.BurstStatus is { BurstDryRun: true, ArcEnableCmd: true });
        bool dryRun = !arcOn && rawDry;
        string weldState = arcOn ? "ARC_ACTIVE" : (snap.WeldState?.WeldState ?? snap.BurstWeldState?.WeldState ?? (dryRun ? "DRY_RUN_ACTIVE" : "IDLE"));
        if (model is null) { lock (_stateLock) { _liveWeldArcOn = arcOn; _liveDryRunActive = dryRun; _liveWeldState = weldState; _lastFkParityErrorMm = double.NaN; } TwinUpdated?.Invoke(this, EventArgs.Empty); return false; }

        int needDof = model.ArmDof + model.ExtDof;
        double[]? qSrc = jp.Q11 is { Length: >= 3 } ? jp.Q11 : jp.QRad;
        if (jp.ActiveJoints != needDof || jp.ArmDof != model.ArmDof || qSrc is null || qSrc.Length < needDof) return FailStatus("DOF_MISMATCH");
        for (int i = 0; i < needDof; i++) if (!double.IsFinite(qSrc[i]) || Math.Abs(qSrc[i]) > MaxJointCoordAbs) return FailStatus("INVALID_JOINTS");

        FkResult3D fk;
        try { fk = NdofKinematics3D.ComputeFk(model, qSrc.AsSpan(0, needDof)); }
        catch (Exception ex) when (ex is InvalidDataException or ArgumentException) { return FailStatus("FK_ERROR"); }

        double fkErrMm = string.Equals(jp.FrameId, "base", StringComparison.Ordinal) && jp.TcpXyzMm is { Length: >= 3 } t &&
                         double.IsFinite(t[0]) && double.IsFinite(t[1]) && double.IsFinite(t[2]) ? (fk.WorldTcp.P - new Vec3d(t[0], t[1], t[2])).Length : double.NaN;
        lock (_sceneSyncLock)
        {
            lock (_stateLock) if (_modelGen != gen) return false;
            _sceneBuilder.SetRobotState(model, fk); SharedWpFrames.GetOrCreateValue(_sceneBuilder).Value = fk.WorldWorkpiece;
            UpdateLiveTrailLocked(fk.WorldTcp.P, arcOn, dryRun, snap.TimestampMs);
            var graphSnap = _sceneBuilder.BuildDiffSnapshot(NextSceneRevision(_sceneBuilder), snap.TimestampMs);
            _viewport?.SyncSceneGraph(in graphSnap);
            lock (_stateLock) { _lastFk = fk; _lastFkParityErrorMm = fkErrMm; _liveWeldArcOn = arcOn; _liveDryRunActive = dryRun; _liveWeldState = weldState; _syncCount++; }
        }
        TwinUpdated?.Invoke(this, EventArgs.Empty);
        return true;
    }

    private bool FailStatus(string state) { lock (_stateLock) { _liveWeldArcOn = false; _liveDryRunActive = false; _liveWeldState = state; _lastFkParityErrorMm = double.NaN; } TwinUpdated?.Invoke(this, EventArgs.Empty); return false; }
    private void ClearLiveTrailLocked()
    {
        _liveTrail.Clear(); _liveTrailSpeeds.Clear(); _liveTrailMode = LiveTrailSegmentMode.None; _lastTrailTsMs = 0;
        _viewport?.SetTrailSpeeds(LiveTcpTrailSeamId, []);
        _sceneBuilder.AddWeldSeamTrail(new WeldSeamTrail3D(LiveTcpTrailSeamId, "base", [], false, null));
        _sceneBuilder.RemoveNode($"seam:{LiveTcpTrailSeamId}");
    }

    private void UpdateLiveTrailLocked(Vec3d tcpP, bool arcOn, bool dryRun, long timestampMs)
    {
        if (arcOn || dryRun)
        {
            var nextMode = arcOn ? LiveTrailSegmentMode.ArcOn : LiveTrailSegmentMode.DryRun;
            if (_liveTrailMode != LiveTrailSegmentMode.None && _liveTrailMode != nextMode) ClearLiveTrailLocked();
            _liveTrailMode = nextMode;
            double stepMm = _liveTrail.Count == 0 ? MinTrailStepMm : (_liveTrail[^1] - tcpP).Length;
            if (_liveTrail.Count == 0 || stepMm >= MinTrailStepMm)
            {
                double dtSec = _liveTrail.Count > 0 && timestampMs > _lastTrailTsMs ? (timestampMs - _lastTrailTsMs) * 1e-3 : 0.0;
                double speed = dtSec >= 1e-4 ? Math.Clamp(stepMm / dtSec, 0.0, MaxTrailSpeedMmPerSec) : 0.0;
                if (_liveTrail.Count >= _maxLiveTrailPoints) { _liveTrail.RemoveAt(0); if (_liveTrailSpeeds.Count > 0) _liveTrailSpeeds.RemoveAt(0); }
                _liveTrail.Add(tcpP); _liveTrailSpeeds.Add(speed); _lastTrailTsMs = timestampMs;
            }
            if (_liveTrail.Count >= 2)
            {
                _viewport?.SetTrailSpeeds(LiveTcpTrailSeamId, _liveTrailSpeeds);
                _sceneBuilder.AddWeldSeamTrail(new WeldSeamTrail3D(LiveTcpTrailSeamId, "base", [.. _liveTrail], arcOn, dryRun ? "dry_run" : "arc_on"));
            }
        }
        else if (_liveTrailMode is LiveTrailSegmentMode.ArcOn or LiveTrailSegmentMode.DryRun)
        {
            if (_liveTrail.Count >= 2)
            { _liveTrailMode = LiveTrailSegmentMode.Completed; _sceneBuilder.AddWeldSeamTrail(new WeldSeamTrail3D(LiveTcpTrailSeamId, "base", [.. _liveTrail], false, "completed")); }
            else ClearLiveTrailLocked();
        }
    }
}
