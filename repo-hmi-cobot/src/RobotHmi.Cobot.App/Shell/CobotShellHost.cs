using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Cobot.Shell;

public sealed record OmniCoreLauncherTile(string RouteId, string DisplayTitle, string Subtitle, HmiUserRole MinRole, bool RequiresT1Mode);

/// <summary>
/// IShellHost implementation for repo-hmi-cobot: ABB OmniCore launcher (&gt;= 56x56 px touch tiles),
/// dynamic URCap ITechPack registration/revocation, decoupled backend identity badge, and F058 fail-closed lockout.
/// </summary>
public sealed class CobotShellHost : IShellHost
{
    public const double MinTouchTargetPx = 56.0;
    public const string BadgeDisconnected = CobotBackendAndCapabilities.BadgeDisconnected, BadgeSim = CobotBackendAndCapabilities.BadgeSim;
    public const string BadgeUnvalidatedCia402 = CobotBackendAndCapabilities.BadgeUnvalidatedCia402, BadgeHwCia402 = CobotBackendAndCapabilities.BadgeHwCia402;
    public const string BadgeUnvalidatedSmc606 = CobotBackendAndCapabilities.BadgeUnvalidatedSmc606, BadgeHwSmc606 = CobotBackendAndCapabilities.BadgeHwSmc606;
    public const string BadgeUnknown = CobotBackendAndCapabilities.BadgeUnknown;
    public static readonly IReadOnlyList<string> DefaultIpcV11Capabilities = ["ipc/1.1", "skill_flow", "welding", "machine_tending", "vision_6d", "bstep"];

    public static readonly IReadOnlyList<OmniCoreLauncherTile> DefaultLauncherTiles =
    [
        new("cobot/jog-teach", "Jog & Teach", "3..11 DOF Move + Touch Deadman", HmiUserRole.Operator, true),
        new("cobot/skill-program", "Skill Program", "PolyScope SkillFlow Tree", HmiUserRole.Operator, false),
        new("cobot/weld-assistant", "Weld Assistant", "Arc & Weave Setup", HmiUserRole.Operator, false),
        new("cobot/machine-tending", "Machine Tending (E7)", "Pick & Place (Arc Off)", HmiUserRole.Operator, false),
        new("cobot/frames-zones", "Workcell Frames & Zones", "TCP, Base & Safety OBBs", HmiUserRole.Expert, true),
        new("cobot/logbook-safety", "Logbook & Safety", "F058 Banner & Audit", HmiUserRole.Operator, false)
    ];

    public static readonly IReadOnlyList<OmniCoreLauncherTile> PolyScopeAppTiles =
    [
        new("cobot/frames-zones", "Frames", "Base, Workpiece & Zones", HmiUserRole.Expert, true),
        new("cobot/end-effectors", "End Effectors", "TCP, Payload & CoG", HmiUserRole.Expert, true),
        new("cobot/motion-profiles", "Motion Profiles", "Vel / Accel / Blend", HmiUserRole.Expert, true),
        new("cobot/communication", "Communication", "64-ch I/O, SPS & AUT_EXT", HmiUserRole.Operator, false),
        new("cobot/logbook-safety", "Safety", "F058, OBBs & Logbook", HmiUserRole.Operator, false),
        new("cobot/operator", "Operator Screen", "ADR-010 Bounded Autonomy", HmiUserRole.Operator, false),
        new("cobot/system-info", "System Info", "SDK, Schema & Diagnostics", HmiUserRole.Operator, false),
        new("cobot/robot-model", "Robot Model", "3..11 DOF Morphology", HmiUserRole.Expert, true),
        new("cobot/backup-restore", "Backup & Restore", "SHA-256 Atomic Snapshot", HmiUserRole.SafetyAdmin, true),
        new("cobot/weld-assistant", "Weld Assistant", "TechPack: Arc & Weave", HmiUserRole.Operator, false),
        new("cobot/machine-tending", "Machine Tending (E7)", "TechPack: Arc Off Enforced", HmiUserRole.Operator, false),
        new("cobot/vision6d", "Vision 6D & Bead QA", "TechPack: Pose & QA", HmiUserRole.Operator, false)
    ];

    private readonly object _sync = new(), _viewportSync = new(), _bannerEmitSync = new();
    private readonly DynamicShellRouteRegistry _dynamicRoutes = new();
    private readonly List<ITechPack> _techPacks = [];
    private IReadOnlyList<WeldSeamTrail3D> _studioSeams = [];
    private Action? _beforeFreshTick, _onSessionInvalidated;
    private readonly HashSet<string> _activeRobotNodeIds = new(StringComparer.Ordinal);
    private readonly Dictionary<string, WorkpieceAttachmentFrame> _attachedWorkpieces = new(StringComparer.Ordinal);
    private readonly Scene3DFrameBuilder _sceneBuilder = new();
    private readonly IScene3DViewportAdapter? _viewport;
    private readonly SafetyBannerGuard _bannerGuard;
    private RobotKinematicsModel3D? _activeRobotModel; private FkResult3D? _lastFk;
    private HmiUserRole _currentRole = HmiUserRole.Operator; private CellOperatingMode _currentMode = CellOperatingMode.ManualT1;
    private ConnectionFreshnessState _freshness = ConnectionFreshnessState.Disconnected; private StatusBackendIdentityDto? _lastBackendIdentity;
    private string _lastSchemaVersion = IpcCodec.SchemaV11, _activeRouteId = "cobot/skill-program";
    private long _sessionGen, _tickGen, _lastSceneTsMs; private ulong _lastSceneSeq;

    public CobotShellHost(IScene3DViewportAdapter? viewportAdapter = null, ITwoStepSafetyPrompt? safetyPrompt = null, int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs)
    {
        _viewport = viewportAdapter;
        RouteRegistry = _dynamicRoutes;
        SafetyPrompt = safetyPrompt ?? new FailClosedTwoStepSafetyPrompt();
        UsesDefaultSafetyPrompt = safetyPrompt is null;
        _bannerGuard = new SafetyBannerGuard(staleTimeoutMs);
        foreach (var t in DefaultLauncherTiles) RouteRegistry.RegisterRoute(new ShellRouteDescriptor(t.RouteId, t.DisplayTitle, "OmniCoreLauncher", t.MinRole, t.RequiresT1Mode));
        foreach (var t in PolyScopeAppTiles) if (!RouteRegistry.TryGetRoute(t.RouteId, out _)) RouteRegistry.RegisterRoute(new ShellRouteDescriptor(t.RouteId, t.DisplayTitle, "PolyScopeApp", t.MinRole, t.RequiresT1Mode));
        RouteRegistry.RegisterRoute(new ShellRouteDescriptor("cobot/studio-job", "Studio Weld Job", "StudioHandoff", HmiUserRole.Operator, RequiresT1Mode: false));
    }

    public IShellRouteRegistry RouteRegistry { get; }
    public ITwoStepSafetyPrompt SafetyPrompt { get; }
    internal bool UsesDefaultSafetyPrompt { get; }
    public SafetyBannerGuard SafetyGuard => _bannerGuard;
    public SafetyBannerEvaluation LastSafetyBanner => _bannerGuard.LastEvaluation;
    public HmiUserRole CurrentRole { get { lock (_sync) return _currentRole; } }
    public CellOperatingMode CurrentMode { get { lock (_sync) return _currentMode; } }
    public ConnectionFreshnessState ConnectionFreshness { get { lock (_sync) return _freshness; } }
    public string ActiveRouteId { get { lock (_sync) return _activeRouteId; } }
    public long SessionGeneration => Interlocked.Read(ref _sessionGen);
    public IReadOnlyList<TechPackDescriptor> LoadedTechPacks { get { lock (_sync) return [.. _techPacks.Select(p => p.Descriptor)]; } }
    public string BackendDisplayBadge { get { lock (_sync) return CobotBackendAndCapabilities.FormatBackendBadge(_lastBackendIdentity, _lastSchemaVersion, _freshness != ConnectionFreshnessState.Disconnected); } }
    public RobotKinematicsModel3D? ActiveRobotModel { get { lock (_sync) return _activeRobotModel; } }
    public FkResult3D? LastFk { get { lock (_sync) return _lastFk; } }
    public bool HasAttachedPositionerWorkpiece { get { lock (_sync) return _attachedWorkpieces.Values.Any(f => f == WorkpieceAttachmentFrame.PositionerFaceplate); } }
    public IReadOnlyList<WeldSeamTrail3D> ActiveStudioSeamTrails { get { lock (_sync) return _studioSeams; } }
    public void SetStudioSeamTrails(IReadOnlyList<WeldSeamTrail3D>? trails) { lock (_sync) _studioSeams = trails is { Count: > 0 } ? [.. trails] : []; }
    internal void SetStudioOverlayHooks(Action? beforeFreshTick, Action? onInvalidated) { lock (_sync) { _beforeFreshTick = beforeFreshTick; _onSessionInvalidated = onInvalidated; } }

    public event EventHandler<SafetyBannerEvaluation>? SafetyBannerUpdated;
    public event EventHandler<string>? ActiveRouteChanged;

    public void SetUserRole(HmiUserRole role) { if (!Enum.IsDefined(role)) throw new ArgumentOutOfRangeException(nameof(role)); lock (_sync) _currentRole = role; }
    public void ResetSessionHardwareBadge() { lock (_sync) { _lastBackendIdentity = null; _lastSchemaVersion = IpcCodec.SchemaV11; } }

    public void SetActiveRobotModel(RobotKinematicsModel3D? model)
    { lock (_sync) { _activeRobotModel = model; if (model is null) ClearRobotNodesOnlyLocked(); else { _lastFk = null; if (!model.Positioner.Configured && model.ExtDof <= model.ExtTrackCount) ClearPositionerWorkpiecesLocked(); } } }

    public bool TrySetAttachedWorkpiece(string nodeId, string meshKey, RigidTransform3d localPose, Vec3d halfExtentsMm,
        WorkpieceAttachmentFrame attachmentFrame = WorkpieceAttachmentFrame.WorldBase, string? tag = null)
    {
        lock (_sync)
        {
            if (attachmentFrame == WorkpieceAttachmentFrame.PositionerFaceplate &&
                (_activeRobotModel is null || (!_activeRobotModel.Positioner.Configured && _activeRobotModel.ExtDof <= _activeRobotModel.ExtTrackCount))) return false;
            try { _sceneBuilder.SetAttachedWorkpiece(nodeId, meshKey, localPose, halfExtentsMm, attachmentFrame, tag); _attachedWorkpieces[nodeId] = attachmentFrame; return true; }
            catch (InvalidDataException) { return false; }
        }
    }

    public void ClearAttachedWorkpiece(string nodeId = "cad:workpiece")
    { if (!string.IsNullOrWhiteSpace(nodeId)) lock (_sync) { _sceneBuilder.ClearAttachedWorkpiece(nodeId); _attachedWorkpieces.Remove(nodeId); } }

    public void RegisterTechPack(ITechPack pack, IReadOnlyCollection<string>? negotiatedCapabilities = null)
    {
        ArgumentNullException.ThrowIfNull(pack);
        var desc = pack.Descriptor ?? throw new ArgumentException("TechPack descriptor cannot be null.", nameof(pack));
        if (string.IsNullOrWhiteSpace(desc.PackId) || string.IsNullOrWhiteSpace(desc.DisplayName) || string.IsNullOrWhiteSpace(desc.SemVer))
            throw new ArgumentException("TechPack descriptor fields must be non-empty.", nameof(pack));
        var caps = negotiatedCapabilities is null ? new HashSet<string>(StringComparer.Ordinal) : new HashSet<string>(negotiatedCapabilities, StringComparer.Ordinal);
        foreach (var reqCap in desc.RequiredIpcCapabilities)
            if (!caps.Contains(reqCap)) throw new InvalidOperationException($"TechPack '{desc.PackId}' requires missing IPC capability '{reqCap}'.");
        lock (_sync)
        {
            if (_techPacks.Any(p => string.Equals(p.Descriptor.PackId, desc.PackId, StringComparison.Ordinal)))
                throw new InvalidOperationException($"TechPack '{desc.PackId}' is already registered.");
            _dynamicRoutes.RegisterPackRoutes(desc.PackId, pack); _techPacks.Add(pack);
        }
    }

    public bool UnregisterTechPack(string packId)
    {
        if (string.IsNullOrWhiteSpace(packId)) return false;
        ITechPack? removed; CellOperatingMode mode; bool resetRoute = false, pushOverlay = false;
        long sessGen, myTickGen; ImmutableSceneGraphSnapshot cleared = default;
        lock (_sync)
        {
            int idx = _techPacks.FindIndex(p => string.Equals(p.Descriptor.PackId, packId, StringComparison.Ordinal));
            if (idx < 0) return false;
            removed = _techPacks[idx]; _techPacks.RemoveAt(idx); mode = _currentMode;
            foreach (var rid in _dynamicRoutes.UnregisterPackRoutes(packId))
                if (string.Equals(_activeRouteId, rid, StringComparison.Ordinal)) { _activeRouteId = "cobot/skill-program"; resetRoute = true; }
            sessGen = Interlocked.Read(ref _sessionGen); myTickGen = Interlocked.Increment(ref _tickGen);
            _sceneBuilder.ClearOverlays(); foreach (var st in _studioSeams) _sceneBuilder.AddWeldSeamTrail(st);
            if (_freshness == ConnectionFreshnessState.ConnectedFresh) { cleared = _sceneBuilder.BuildDiffSnapshot(Math.Max(1UL, _lastSceneSeq), Math.Max(1L, _lastSceneTsMs)); pushOverlay = true; }
        }
        if (pushOverlay) lock (_viewportSync) { if (Interlocked.Read(ref _sessionGen) == sessGen && Interlocked.Read(ref _tickGen) == myTickGen) _viewport?.SyncSceneGraph(in cleared); }
        NotifyTechPacks([removed], mode, waitForCompletion: false);
        if (resetRoute) ActiveRouteChanged?.Invoke(this, "cobot/skill-program");
        return true;
    }

    public bool NavigateTo(string routeId)
    {
        if (string.IsNullOrWhiteSpace(routeId)) return false;
        ShellRouteDescriptor? desc;
        lock (_sync) { if (!RouteRegistry.TryGetRoute(routeId, out desc) || desc is null || _currentRole < desc.MinRole || (desc.RequiresT1Mode && _currentMode != CellOperatingMode.ManualT1)) return false; _activeRouteId = desc.RouteId; }
        ActiveRouteChanged?.Invoke(this, desc.RouteId); return true;
    }

    public async ValueTask<ImmutableSceneGraphSnapshot> ProcessTelemetryTickAsync(
        TelemetrySnapshotV11 snapshot, RobotKinematicsModel3D? kinematicsModel = null, bool isJogging = false,
        bool windowHasFocus = true, bool deadmanHeld = false, Action? dispatchJogStop = null, CancellationToken ct = default,
        long? expectedSessionGen = null)
    {
        List<ITechPack> packs; CellOperatingMode prevMode, modeForCallback; bool modeOrFaultChanged; SafetyBannerEvaluation eval;
        long sessGen, myTickGen;
        lock (_sync)
        {
            if (expectedSessionGen is { } eg && Interlocked.Read(ref _sessionGen) != eg)
                return _sceneBuilder.BuildDiffSnapshot(0, 0);
            sessGen = Interlocked.Read(ref _sessionGen);
            myTickGen = Interlocked.Increment(ref _tickGen);
            prevMode = _currentMode; _freshness = snapshot.Freshness;
            if (snapshot.Freshness == ConnectionFreshnessState.Disconnected)
            { _lastBackendIdentity = null; _lastSchemaVersion = IpcCodec.SchemaV11; }
            else if (snapshot.Freshness == ConnectionFreshnessState.ConnectedFresh)
            {
                _currentMode = snapshot.OperatingMode;
                if (snapshot.BurstStatus is { } bs) _currentRole = HmiUserRoleMapper.FromWire(bs.UserRole);
                if (CobotBackendAndCapabilities.TryExtractStatusBackendIdentity(snapshot.Status, out var stId))
                { _lastSchemaVersion = snapshot.SchemaVersion; _lastBackendIdentity = stId; }
                else { _lastSchemaVersion = ""; _lastBackendIdentity = null; }
            }
            modeForCallback = _currentMode;
            eval = _bannerGuard.Evaluate(snapshot.Freshness, in snapshot, isJogging, windowHasFocus, deadmanHeld, dispatchJogStop: null);
            modeOrFaultChanged = prevMode != _currentMode || eval.State != SafetyBannerState.SafeReady;
            packs = [.. _techPacks];
        }
        if (eval.MustSendJogStop) { try { dispatchJogStop?.Invoke(); } catch { } }
        if (modeOrFaultChanged && Interlocked.Read(ref _sessionGen) == sessGen && Interlocked.Read(ref _tickGen) == myTickGen)
            foreach (var p in packs)
            {
                if (Interlocked.Read(ref _sessionGen) != sessGen || Interlocked.Read(ref _tickGen) != myTickGen) break;
                try { await p.OnEmergencyOrModeChangeAsync(modeForCallback, ct).ConfigureAwait(false); }
                catch when (!ct.IsCancellationRequested) { }
            }
        Action? beforeFreshTick;
        lock (_sync) beforeFreshTick = _beforeFreshTick;
        if (beforeFreshTick is not null && eval.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry) &&
            Interlocked.Read(ref _sessionGen) == sessGen && Interlocked.Read(ref _tickGen) == myTickGen)
        { try { beforeFreshTick(); } catch { } }

        ImmutableSceneGraphSnapshot graph; SourceSpanDto highlightSpan = SourceSpanDto.Empty;
        lock (_sync)
        {
            if (Interlocked.Read(ref _sessionGen) != sessGen || Interlocked.Read(ref _tickGen) != myTickGen)
                return _sceneBuilder.BuildDiffSnapshot(0, 0);
            bool isClear = eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry;
            if (isClear) { ClearRobotAndOverlayNodesLocked(); highlightSpan = SourceSpanDto.Empty; }
            else
            {
                _sceneBuilder.ClearOverlays();
                var km = kinematicsModel ?? _activeRobotModel;
                if (km is not null)
                {
                    bool updated = false;
                    if (snapshot.JointPositions is { } jp && (jp.Q11 ?? jp.QRad) is { } q && q.Length >= km.Joints.Count &&
                        (jp.ActiveJoints <= 0 || jp.ActiveJoints == km.Joints.Count) && (jp.ArmDof <= 0 || jp.ArmDof == km.ArmDof) &&
                        AreJointsFiniteWithZeroTail(q, km.Joints.Count))
                    {
                        try
                        {
                            var fk = NdofKinematics3D.ComputeFk(km, q.AsSpan(0, km.Joints.Count));
                            _sceneBuilder.SetRobotState(km, fk); _lastFk = fk; _activeRobotNodeIds.Clear();
                            foreach (var jf in fk.JointFrames) _activeRobotNodeIds.Add($"robot:joint:{jf.JointName}");
                            _activeRobotNodeIds.Add("robot:base"); _activeRobotNodeIds.Add("robot:flange"); _activeRobotNodeIds.Add("robot:tcp"); _activeRobotNodeIds.Add("robot:workpiece");
                            updated = true;
                        }
                        catch (Exception ex) when (ex is InvalidDataException or ArgumentException) { }
                    }
                    if (!updated) ClearRobotNodesOnlyLocked();
                }
                foreach (var p in _techPacks) p.OnTelemetryTick(in snapshot, _sceneBuilder);
                bool hasLiveWeld = snapshot.WeldState is not null || snapshot.BurstWeldState is not null;
                bool studioArcOn = (snapshot.WeldState?.ArcOn ?? false) || (snapshot.BurstWeldState?.ArcOn ?? false);
                foreach (var st in _studioSeams) _sceneBuilder.AddWeldSeamTrail(st with { ArcActive = hasLiveWeld ? studioArcOn : st.ArcActive });
                highlightSpan = snapshot.BurstStatus?.ActiveSpan ?? SourceSpanDto.Empty;
                _sceneBuilder.SetHighlightedTag(highlightSpan.NodeId);
            }
            if (!isClear) { _lastSceneSeq = snapshot.MonotonicSeq; _lastSceneTsMs = Math.Max(0L, snapshot.TimestampMs); }
            graph = isClear ? _sceneBuilder.BuildDiffSnapshot(0, 0) : _sceneBuilder.BuildDiffSnapshot(_lastSceneSeq, _lastSceneTsMs);
        }
        lock (_viewportSync)
        {
            if (Interlocked.Read(ref _sessionGen) != sessGen || Interlocked.Read(ref _tickGen) != myTickGen) return graph;
            if (_viewport is not null) { _viewport.SyncSceneGraph(in graph); _viewport.SetHighlightSpan(in highlightSpan); }
        }
        lock (_bannerEmitSync)
        {
            if (Interlocked.Read(ref _sessionGen) != sessGen || Interlocked.Read(ref _tickGen) != myTickGen) return graph;
            SafetyBannerUpdated?.Invoke(this, eval);
        }
        return graph;
    }

    public SafetyBannerEvaluation NotifyDisconnect(bool wasJogging, Action? dispatchJogStop = null, bool waitForTechPacks = true)
    {
        SafetyBannerEvaluation eval; ImmutableSceneGraphSnapshot cleared; List<ITechPack> packs; CellOperatingMode mode;
        long gen, tickGen;
        lock (_sync)
        {
            gen = Interlocked.Increment(ref _sessionGen);
            tickGen = Interlocked.Increment(ref _tickGen);
            _freshness = ConnectionFreshnessState.Disconnected;
            _lastBackendIdentity = null; _lastSchemaVersion = IpcCodec.SchemaV11;
            mode = _currentMode;
            packs = [.. _techPacks];
            eval = _bannerGuard.EvaluateDisconnectEvent(wasJogging, dispatchJogStop: null);
            ClearRobotAndOverlayNodesLocked();
            cleared = _sceneBuilder.BuildDiffSnapshot(0, 0);
        }
        if (eval.MustSendJogStop) { try { dispatchJogStop?.Invoke(); } catch { } }
        return FinishSessionInvalidation(gen, tickGen, in cleared, eval, packs, mode, waitForTechPacks);
    }

    public SafetyBannerEvaluation NotifyStaleTelemetry(bool wasJogging, Action? dispatchJogStop = null, bool waitForTechPacks = true)
    {
        SafetyBannerEvaluation eval; ImmutableSceneGraphSnapshot cleared; List<ITechPack> packs; CellOperatingMode mode;
        long gen, tickGen;
        lock (_sync)
        {
            gen = Interlocked.Increment(ref _sessionGen);
            tickGen = Interlocked.Increment(ref _tickGen);
            _freshness = ConnectionFreshnessState.StaleTelemetry;
            mode = _currentMode;
            packs = [.. _techPacks];
            var staleSnap = new TelemetrySnapshotV11(
                IpcCodec.SchemaV11, 0, 0, 0, ConnectionFreshnessState.StaleTelemetry,
                mode, null, null, null, null, null, null, null, null, false);
            eval = _bannerGuard.Evaluate(ConnectionFreshnessState.StaleTelemetry, in staleSnap, wasJogging, windowHasFocus: false, deadmanHeld: false, dispatchJogStop: null);
            ClearRobotAndOverlayNodesLocked();
            cleared = _sceneBuilder.BuildDiffSnapshot(0, 0);
        }
        if (eval.MustSendJogStop) { try { dispatchJogStop?.Invoke(); } catch { } }
        return FinishSessionInvalidation(gen, tickGen, in cleared, eval, packs, mode, waitForTechPacks);
    }

    private SafetyBannerEvaluation FinishSessionInvalidation(
        long gen, long tickGen, in ImmutableSceneGraphSnapshot cleared, SafetyBannerEvaluation eval,
        List<ITechPack> packs, CellOperatingMode mode, bool waitForTechPacks)
    {
        lock (_viewportSync)
        {
            if (Interlocked.Read(ref _sessionGen) == gen && Interlocked.Read(ref _tickGen) == tickGen)
            {
                _viewport?.SyncSceneGraph(in cleared);
                _viewport?.SetHighlightSpan(SourceSpanDto.Empty);
            }
        }
        lock (_bannerEmitSync)
        {
            if (Interlocked.Read(ref _sessionGen) == gen && Interlocked.Read(ref _tickGen) == tickGen)
                SafetyBannerUpdated?.Invoke(this, eval);
        }
        Action? onInv;
        lock (_sync) onInv = _onSessionInvalidated;
        if (onInv is not null) { try { onInv(); } catch { } }
        NotifyTechPacks(packs, mode, waitForTechPacks);
        return eval;
    }

    private static void NotifyTechPacks(List<ITechPack> packs, CellOperatingMode mode, bool waitForCompletion)
    {
        if (packs.Count == 0) return;
        var tasks = packs.Select(p => Task.Run(async () =>
        { try { await p.OnEmergencyOrModeChangeAsync(mode, CancellationToken.None).ConfigureAwait(false); } catch { } })).ToArray();
        if (waitForCompletion) { try { Task.WhenAll(tasks).Wait(200); } catch { } }
    }

    private static bool AreJointsFiniteWithZeroTail(double[] q, int n)
    { for (int i = 0; i < n; i++) if (!double.IsFinite(q[i]) || Math.Abs(q[i]) > 1e6) return false;
      for (int i = n; i < q.Length; i++) if (!double.IsFinite(q[i]) || q[i] != 0.0) return false; return true; }
    private void ClearPositionerWorkpiecesLocked()
    { foreach (var id in _attachedWorkpieces.Where(kv => kv.Value == WorkpieceAttachmentFrame.PositionerFaceplate).Select(kv => kv.Key).ToList()) { _sceneBuilder.ClearAttachedWorkpiece(id); _attachedWorkpieces.Remove(id); } }
    private void ClearRobotNodesOnlyLocked() { foreach (var id in _activeRobotNodeIds) _sceneBuilder.RemoveNode(id); _activeRobotNodeIds.Clear(); _lastFk = null; ClearPositionerWorkpiecesLocked(); }

    private void ClearRobotAndOverlayNodesLocked()
    { _sceneBuilder.ClearOverlays(); _studioSeams = []; ClearRobotNodesOnlyLocked(); _lastSceneSeq = 0; _lastSceneTsMs = 0;
      foreach (var id in _attachedWorkpieces.Keys.ToList()) _sceneBuilder.ClearAttachedWorkpiece(id); _attachedWorkpieces.Clear(); _sceneBuilder.SetHighlightedTag(null); }
}
