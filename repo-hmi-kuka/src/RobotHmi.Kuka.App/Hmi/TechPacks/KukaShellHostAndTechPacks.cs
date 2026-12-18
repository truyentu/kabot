using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.TechPacks;

/// <summary>
/// Commercial KUKA shell host implementing IShellHost over RobotHmi.Abstractions and RobotHmi.Scene3D.Core.
/// Enforces fail-closed capability negotiation, RBAC + T1 route gating, F058 safety banner evaluation,
/// and deterministic Scene3DFrameBuilder synchronization for 3..11 DOF robots and TechPacks.
/// </summary>
public sealed class KukaShellHost : IShellHost
{
    public static readonly IReadOnlyList<string> DefaultIpcV11Capabilities =
    [
        "LOCATE_WORKPIECE_6D",
        "FREEZE_SKILL_TEMPLATE",
        "EXTRACT_CAD_WELD_SEAMS",
        "PLAN_MULTI_SEAM_WELD_JOB",
        "INSPECT_POSTWELD_BEAD",
        "ACK_AUTONOMY_BEAD_REJECT"
    ];

    private sealed class DynamicShellRouteRegistry : IShellRouteRegistry
    {
        private readonly object _sync = new();
        private readonly Dictionary<string, ShellRouteDescriptor> _routes = new(StringComparer.Ordinal);
        public IReadOnlyList<ShellRouteDescriptor> Routes { get { lock (_sync) return [.. _routes.Values.OrderBy(r => r.RouteId, StringComparer.Ordinal)]; } }
        public void RegisterRoute(ShellRouteDescriptor route)
        {
            ArgumentNullException.ThrowIfNull(route);
            if (string.IsNullOrWhiteSpace(route.RouteId) || string.IsNullOrWhiteSpace(route.DisplayTitle)) throw new ArgumentException("RouteId and DisplayTitle must be non-empty.", nameof(route));
            if (!Enum.IsDefined(route.MinRole)) throw new ArgumentOutOfRangeException(nameof(route), "Invalid route MinRole.");
            lock (_sync)
            {
                if (_routes.ContainsKey(route.RouteId)) throw new InvalidOperationException($"Duplicate shell route '{route.RouteId}'.");
                _routes[route.RouteId] = route;
            }
        }
        public bool TryGetRoute(string routeId, out ShellRouteDescriptor? route) { route = null; if (string.IsNullOrWhiteSpace(routeId)) return false; lock (_sync) return _routes.TryGetValue(routeId, out route); }
        internal void RemoveRoutes(IEnumerable<string> routeIds) { lock (_sync) foreach (var id in routeIds) _routes.Remove(id); }
    }

    private sealed class CapturingRouteRegistry(IShellRouteRegistry inner, HashSet<string> capturedIds, HashSet<string>? reusableRevoked) : IShellRouteRegistry
    {
        public IReadOnlyList<ShellRouteDescriptor> Routes => inner.Routes;
        public void RegisterRoute(ShellRouteDescriptor route)
        {
            ArgumentNullException.ThrowIfNull(route);
            if (!(reusableRevoked is not null && reusableRevoked.Contains(route.RouteId) && inner.TryGetRoute(route.RouteId, out _)))
                inner.RegisterRoute(route);
            capturedIds.Add(route.RouteId);
        }
        public bool TryGetRoute(string routeId, out ShellRouteDescriptor? route) => inner.TryGetRoute(routeId, out route);
    }

    private readonly object _hostSync = new();
    private readonly List<ITechPack> _packs = [];
    private readonly Dictionary<string, HashSet<string>> _packRouteIds = new(StringComparer.Ordinal);
    private readonly HashSet<string> _activePackRoutes = new(StringComparer.Ordinal), _knownPackRoutes = new(StringComparer.Ordinal), _activeIpcCapabilities = new(StringComparer.Ordinal);
    private readonly DynamicShellRouteRegistry? _dynamicRoutes;
    private readonly Scene3DFrameBuilder _sceneBuilder = new();
    private readonly SafetyBannerGuard _safetyGuard;
    private bool _isHomed;
    private ulong _sceneRevision = 1;
    private long _tickGen;
    private ControllerCapabilitiesDto? _activeControllerCapabilities;
    private string _negotiatedSchemaVersion = "";

    public KukaShellHost(
        IShellRouteRegistry? routeRegistry = null,
        ITwoStepSafetyPrompt? safetyPrompt = null,
        IScene3DViewportAdapter? viewportAdapter = null,
        int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs)
    {
        _dynamicRoutes = routeRegistry is null ? new DynamicShellRouteRegistry() : null;
        RouteRegistry = routeRegistry ?? _dynamicRoutes!;
        SafetyPrompt = safetyPrompt ?? new FailClosedTwoStepSafetyPrompt();
        ViewportAdapter = viewportAdapter;
        _safetyGuard = new SafetyBannerGuard(staleTimeoutMs);
    }

    public IShellRouteRegistry RouteRegistry { get; }
    public ITwoStepSafetyPrompt SafetyPrompt { get; }
    public IScene3DViewportAdapter? ViewportAdapter { get; set; }
    public Scene3DFrameBuilder SceneBuilder => _sceneBuilder;
    public SafetyBannerGuard SafetyGuard => _safetyGuard;
    public SafetyBannerEvaluation LastSafetyBanner => _safetyGuard.LastEvaluation;
    public HmiUserRole CurrentRole { get; private set; } = HmiUserRole.Operator;
    public CellOperatingMode CurrentMode { get; private set; } = CellOperatingMode.ManualT1;
    public ConnectionFreshnessState ConnectionFreshness { get; private set; } = ConnectionFreshnessState.Disconnected;
    public string? ActiveRouteId { get; private set; }
    public ImmutableSceneGraphSnapshot LastSceneSnapshot { get; private set; }
    public FkResult3D? LastFk { get; private set; }
    public IReadOnlyList<TechPackDescriptor> LoadedTechPacks { get { lock (_hostSync) return [.. _packs.Select(p => p.Descriptor)]; } }
    public ControllerCapabilitiesDto? ActiveControllerCapabilities { get { lock (_hostSync) return _activeControllerCapabilities; } }
    public string NegotiatedSchemaVersion { get { lock (_hostSync) return _negotiatedSchemaVersion; } }
    public IReadOnlyList<string> ActiveIpcCapabilities { get { lock (_hostSync) return [.. _activeIpcCapabilities.OrderBy(c => c, StringComparer.Ordinal)]; } }
    public bool IsPackLoaded(string packId) { lock (_hostSync) return _packs.Any(p => string.Equals(p.Descriptor.PackId, packId, StringComparison.Ordinal)); }

    public static IReadOnlyList<string> DeriveTechPackCapabilities(ControllerCapabilitiesDto? capabilities, string? negotiatedSchemaVersion)
    {
        if (capabilities is not null)
        {
            var caps = new List<string>(6);
            if (capabilities.Process.BoundedAutonomy)
                caps.AddRange(["LOCATE_WORKPIECE_6D", "FREEZE_SKILL_TEMPLATE", "INSPECT_POSTWELD_BEAD", "ACK_AUTONOMY_BEAD_REJECT"]);
            if (capabilities.Process.ArcWelding && capabilities.Process.StagedWeldJob)
                caps.AddRange(["EXTRACT_CAD_WELD_SEAMS", "PLAN_MULTI_SEAM_WELD_JOB"]);
            return caps;
        }
        return string.Equals(negotiatedSchemaVersion, IpcCodec.SchemaV11, StringComparison.Ordinal) ? DefaultIpcV11Capabilities : [];
    }

    public void SyncTechPacksFromCapabilities(ControllerCapabilitiesDto? capabilities, string? negotiatedSchemaVersion, IReadOnlyList<ITechPack> candidatePacks)
    {
        ArgumentNullException.ThrowIfNull(candidatePacks);
        var removedPacks = new List<ITechPack>();
        CellOperatingMode curMode;
        lock (_hostSync)
        {
            curMode = CurrentMode;
            _activeControllerCapabilities = capabilities;
            _negotiatedSchemaVersion = negotiatedSchemaVersion ?? "";
            _activeIpcCapabilities.Clear();
            foreach (var c in DeriveTechPackCapabilities(capabilities, negotiatedSchemaVersion)) _activeIpcCapabilities.Add(c);
            var desired = candidatePacks.Where(p => p?.Descriptor is { } d && d.RequiredIpcCapabilities.All(_activeIpcCapabilities.Contains)).ToList();
            if (_packs.Count == desired.Count && _packs.Zip(desired, (a, b) => string.Equals(a.Descriptor.PackId, b.Descriptor.PackId, StringComparison.Ordinal)).All(x => x)) return;

            var desiredIds = new HashSet<string>(desired.Select(p => p.Descriptor.PackId), StringComparer.Ordinal);
            for (int i = _packs.Count - 1; i >= 0; i--)
            {
                if (!desiredIds.Contains(_packs[i].Descriptor.PackId))
                {
                    if (_packRouteIds.Remove(_packs[i].Descriptor.PackId, out var rids)) _dynamicRoutes?.RemoveRoutes(rids);
                    removedPacks.Add(_packs[i]);
                    _packs.RemoveAt(i);
                }
            }
            _activePackRoutes.Clear();
            foreach (var set in _packRouteIds.Values) foreach (var rid in set) _activePackRoutes.Add(rid);
            var reusableRevoked = _dynamicRoutes is null ? new HashSet<string>(_knownPackRoutes.Where(r => !_activePackRoutes.Contains(r)), StringComparer.Ordinal) : null;
            foreach (var pack in desired)
            {
                if (_packs.Any(p => string.Equals(p.Descriptor.PackId, pack.Descriptor.PackId, StringComparison.Ordinal))) continue;
                RegisterPackRoutesAtomicLocked(pack, reusableRevoked);
                _packs.Add(pack);
            }
            if (ActiveRouteId is not null && !NavigateToLocked(ActiveRouteId)) ActiveRouteId = null;
        }
        foreach (var removed in removedPacks)
        {
            if (removed is CadMultiSeamTechPack cadPack) cadPack.ResetForUnload();
            try { var vt = removed.OnEmergencyOrModeChangeAsync(curMode, CancellationToken.None); if (!vt.IsCompleted) _ = vt.AsTask().ContinueWith(_ => { }, TaskContinuationOptions.OnlyOnFaulted); } catch { }
        }
    }

    private void RegisterPackRoutesAtomicLocked(ITechPack pack, HashSet<string>? reusableRevoked)
    {
        var captured = new HashSet<string>(StringComparer.Ordinal);
        try { pack.RegisterRoutes(new CapturingRouteRegistry(RouteRegistry, captured, reusableRevoked)); }
        catch { _dynamicRoutes?.RemoveRoutes(captured); foreach (var rid in captured) _knownPackRoutes.Add(rid); throw; }
        _packRouteIds[pack.Descriptor.PackId] = captured;
        foreach (var rid in captured) { _activePackRoutes.Add(rid); _knownPackRoutes.Add(rid); }
    }

    public void SetRole(HmiUserRole role) { if (!Enum.IsDefined(role)) throw new ArgumentOutOfRangeException(nameof(role)); lock (_hostSync) CurrentRole = role; }

    public void RegisterTechPack(ITechPack pack, IReadOnlyCollection<string>? negotiatedCapabilities = null)
    {
        ArgumentNullException.ThrowIfNull(pack);
        var desc = pack.Descriptor ?? throw new ArgumentException("TechPack descriptor cannot be null.", nameof(pack));
        if (string.IsNullOrWhiteSpace(desc.PackId) || string.IsNullOrWhiteSpace(desc.DisplayName))
            throw new ArgumentException("TechPack PackId and DisplayName must be non-empty.", nameof(pack));
        var caps = negotiatedCapabilities is null ? new HashSet<string>(StringComparer.Ordinal) : new HashSet<string>(negotiatedCapabilities, StringComparer.Ordinal);
        foreach (var req in desc.RequiredIpcCapabilities)
            if (!caps.Contains(req)) throw new InvalidOperationException($"TechPack '{desc.PackId}' requires missing IPC capability '{req}'.");
        lock (_hostSync)
        {
            if (_packs.Any(p => string.Equals(p.Descriptor.PackId, desc.PackId, StringComparison.Ordinal)))
                throw new InvalidOperationException($"Duplicate TechPack '{desc.PackId}'.");
            RegisterPackRoutesAtomicLocked(pack, reusableRevoked: null);
            _packs.Add(pack);
        }
    }

    public bool NavigateTo(string routeId) { lock (_hostSync) return NavigateToLocked(routeId); }

    private bool NavigateToLocked(string routeId)
    {
        if (string.IsNullOrWhiteSpace(routeId) || (_knownPackRoutes.Contains(routeId) && !_activePackRoutes.Contains(routeId)) ||
            !RouteRegistry.TryGetRoute(routeId, out var desc) || desc is null)
            return false;
        if (CurrentRole < desc.MinRole) return false;
        if (desc.RequiresT1Mode && CurrentMode != CellOperatingMode.ManualT1) return false;
        if (desc.RequiresHomed && !_isHomed) return false;
        if ((desc.RequiresT1Mode || desc.RequiresHomed) && ConnectionFreshness != ConnectionFreshnessState.ConnectedFresh)
            return false;
        ActiveRouteId = desc.RouteId;
        return true;
    }

    public async ValueTask<ImmutableSceneGraphSnapshot> ProcessTelemetryTickAsync(
        TelemetrySnapshotV11 snapshot,
        RobotKinematicsModel3D? kinematicsModel = null,
        IReadOnlyList<SceneObb3D>? obbs = null,
        bool isJogging = false,
        bool windowHasFocus = true,
        bool deadmanHeld = false,
        Action? dispatchJogStop = null,
        CancellationToken ct = default)
    {
        long myTick = Interlocked.Increment(ref _tickGen);
        bool modeChanged; ITechPack[] packsSnapshot; CellOperatingMode modeNow; SafetyBannerEvaluation eval;
        lock (_hostSync)
        {
            modeChanged = snapshot.OperatingMode != CurrentMode;
            ConnectionFreshness = snapshot.Freshness;
            CurrentMode = modeNow = snapshot.OperatingMode;
            _isHomed = snapshot.Status?.IsHomed ?? false;
            if (snapshot.BurstStatus is { } bs) CurrentRole = HmiUserRoleMapper.FromWire(bs.UserRole);
            eval = _safetyGuard.Evaluate(snapshot.Freshness, in snapshot, isJogging, windowHasFocus, deadmanHeld, dispatchJogStop);
            packsSnapshot = [.. _packs];
        }

        if (modeChanged || eval.State != SafetyBannerState.SafeReady)
        {
            foreach (var pack in packsSnapshot)
                await pack.OnEmergencyOrModeChangeAsync(modeNow, ct);
        }

        if (Volatile.Read(ref _tickGen) != myTick) return LastSceneSnapshot;
        Monitor.Enter(_hostSync);
        ImmutableSceneGraphSnapshot graph; SourceSpanDto span; IScene3DViewportAdapter? viewport;
        try
        {
        if (Volatile.Read(ref _tickGen) != myTick) return LastSceneSnapshot;
        if (ActiveRouteId is not null && !NavigateToLocked(ActiveRouteId))
            ActiveRouteId = null;

        _sceneBuilder.ClearOverlays();
        LastFk = null;
        bool staleOrDisconnected = eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry;
        if (staleOrDisconnected)
        {
            foreach (var rn in LastSceneSnapshot.Nodes?.Where(n => n.NodeId.StartsWith("robot:", StringComparison.Ordinal)) ?? [])
                _sceneBuilder.RemoveNode(rn.NodeId);
        }
        else if (kinematicsModel is not null && snapshot.JointPositions is { } jp)
        {
            var rawQ = jp.Q11 ?? jp.QRad;
            int expected = kinematicsModel.ArmDof + kinematicsModel.ExtDof;
            if (rawQ is not null && jp.ActiveJoints == expected && rawQ.Length >= expected &&
                rawQ.Take(expected).All(double.IsFinite))
            {
                var fk = NdofKinematics3D.ComputeFk(kinematicsModel, rawQ.AsSpan(0, expected));
                LastFk = fk;
                _sceneBuilder.SetRobotState(kinematicsModel, fk);
            }
        }
        if (!staleOrDisconnected && obbs is { Count: > 0 })
            _sceneBuilder.AddObbs(obbs);

        if (!staleOrDisconnected)
        {
            foreach (var pack in _packs)
                pack.OnTelemetryTick(in snapshot, _sceneBuilder);
        }

        span = staleOrDisconnected ? SourceSpanDto.Empty : (snapshot.BurstStatus?.ActiveSpan ?? SourceSpanDto.Empty);
        _sceneBuilder.SetHighlightedTag(string.IsNullOrWhiteSpace(span.NodeId) ? null : span.NodeId);
        graph = _sceneBuilder.BuildDiffSnapshot(++_sceneRevision, Math.Max(0L, snapshot.TimestampMs));
        LastSceneSnapshot = graph;
        viewport = ViewportAdapter;
        }
        finally { Monitor.Exit(_hostSync); }
        viewport?.SyncSceneGraph(in graph);
        viewport?.SetHighlightSpan(in span);
        return graph;
    }
}

public sealed class Vision6DTechPack : ITechPack
{
    public const string RouteLocate = "TP-VISION6D-LOCATE";
    public const string RouteEnvelope = "TP-VISION6D-ENVELOPE";

    private AllowedPoseEnvelopeDto? _activeEnvelope;
    private SceneObb3D? _locatedWorkpieceObb;

    public TechPackDescriptor Descriptor { get; } = new(
        "kuka.techpack.vision6d",
        "Vision 6D Workpiece Locate & Envelope",
        "0.1.0",
        ["LOCATE_WORKPIECE_6D", "FREEZE_SKILL_TEMPLATE"],
        HmiUserRole.Expert);

    public bool HasActiveProposal => _activeEnvelope is not null;
    public int EmergencyClears { get; private set; }

    public void UpdateLocatedPose(AllowedPoseEnvelopeDto envelope, SceneObb3D? workpieceObb = null)
    {
        ArgumentNullException.ThrowIfNull(envelope);
        _activeEnvelope = envelope;
        _locatedWorkpieceObb = workpieceObb;
    }

    public void RegisterRoutes(IShellRouteRegistry routes)
    {
        routes.RegisterRoute(new ShellRouteDescriptor(RouteLocate, "Vision 6D Locate", "TechPack:Vision6D", HmiUserRole.Operator));
        routes.RegisterRoute(new ShellRouteDescriptor(RouteEnvelope, "Freeze Allowed Pose Envelope (T1)", "TechPack:Vision6D", HmiUserRole.Expert, RequiresT1Mode: true, RequiresHomed: true));
    }

    public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
    {
        if (snapshot.Freshness != ConnectionFreshnessState.ConnectedFresh) return;
        if (_activeEnvelope is not null) sceneOverlay.AddAllowedPoseEnvelope(_activeEnvelope);
        if (_locatedWorkpieceObb is not null) sceneOverlay.AddObb(_locatedWorkpieceObb);
    }

    public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
    {
        EmergencyClears++;
        _activeEnvelope = null;
        _locatedWorkpieceObb = null;
        return ValueTask.CompletedTask;
    }

    public async ValueTask<(bool Ok, string Reason, SkillTemplateRecordDto? Record)> FreezeTemplateWithTwoStepPromptAsync(
        IShellHost host,
        ZmtpIpcV11Client client,
        string templateId,
        CancellationToken ct = default)
    {
        ArgumentNullException.ThrowIfNull(host);
        ArgumentNullException.ThrowIfNull(client);
        if (string.IsNullOrWhiteSpace(templateId)) return (false, "INVALID_TEMPLATE_ID", null);
        if (!HasActiveProposal) return (false, "NO_ACTIVE_3D_PROPOSAL", null);
        if (host.ConnectionFreshness != ConnectionFreshnessState.ConnectedFresh ||
            (host is KukaShellHost kh && kh.LastSafetyBanner.MotionLocked))
            return (false, "CONNECTION_NOT_FRESH_OR_LOCKED", null);
        var req = new TwoStepSafetyPromptRequest(
            "FREEZE_SKILL_TEMPLATE",
            $"Freeze Skill Template '{templateId}'",
            "Confirm 3D AllowedPoseEnvelope preview is collision-free in T1 before freezing.",
            HmiUserRole.Expert,
            RequireT1Mode: true,
            RequireOperatorCheckmark: true);
        var confirm = await host.SafetyPrompt.RequestConfirmationAsync(req, host.CurrentMode, host.CurrentRole, ct);
        if (!confirm.Approved) return (false, confirm.Reason, null);
        // Post-await TOCTOU re-verification
        if (!HasActiveProposal || host.ConnectionFreshness != ConnectionFreshnessState.ConnectedFresh ||
            host.CurrentMode != CellOperatingMode.ManualT1 || host.CurrentRole < HmiUserRole.Expert ||
            (host is KukaShellHost kh2 && kh2.LastSafetyBanner.MotionLocked))
            return (false, "CONTEXT_CHANGED_AFTER_PROMPT", null);
        var frozen = client.FreezeSkillTemplate(templateId, preview3dConfirmed: true, operatorFreezeConfirmed: true);
        return frozen is not null ? (true, "FROZEN", frozen) : (false, "DAEMON_REJECTED_FREEZE", null);
    }
}

public sealed class CadMultiSeamTechPack : ITechPack
{
    public const string RouteSeams = "TP-CAD-SEAMS";
    public const string RoutePlan = "TP-CAD-PLAN";

    private readonly List<WeldSeamTrail3D> _seams = [];

    public TechPackDescriptor Descriptor { get; } = new(
        "kuka.techpack.cad-multiseam",
        "CAD Multi-Seam Extraction & Plan",
        "0.1.0",
        ["EXTRACT_CAD_WELD_SEAMS", "PLAN_MULTI_SEAM_WELD_JOB"],
        HmiUserRole.Expert);

    public IReadOnlyList<WeldSeamTrail3D> ExtractedSeams => _seams;
    public int EmergencyClears { get; private set; }

    public void SetExtractedSeams(IEnumerable<WeldSeamTrail3D> seams)
    {
        ArgumentNullException.ThrowIfNull(seams);
        _seams.Clear();
        _seams.AddRange(seams);
    }

    internal void ResetForUnload() => _seams.Clear();

    public void RegisterRoutes(IShellRouteRegistry routes)
    {
        routes.RegisterRoute(new ShellRouteDescriptor(RouteSeams, "CAD Extracted Seams", "TechPack:CadMultiSeam", HmiUserRole.Operator));
        routes.RegisterRoute(new ShellRouteDescriptor(RoutePlan, "Approve Multi-Seam Plan (T1)", "TechPack:CadMultiSeam", HmiUserRole.Expert, RequiresT1Mode: true, RequiresHomed: true));
    }

    public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
    {
        if (snapshot.Freshness != ConnectionFreshnessState.ConnectedFresh) return;
        bool arcActive = (snapshot.WeldState?.ArcOn ?? false) || (snapshot.BurstWeldState?.ArcOn ?? false);
        foreach (var seam in _seams)
            sceneOverlay.AddWeldSeamTrail(seam with { ArcActive = arcActive || seam.ArcActive });
    }

    public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
    {
        EmergencyClears++;
        for (int i = 0; i < _seams.Count; i++)
            _seams[i] = _seams[i] with { ArcActive = false };
        return ValueTask.CompletedTask;
    }

    public async ValueTask<(bool Ok, string Reason)> ApprovePlanWithTwoStepPromptAsync(
        IShellHost host,
        ZmtpIpcV11Client client,
        string jobId,
        CancellationToken ct = default)
    {
        ArgumentNullException.ThrowIfNull(host);
        ArgumentNullException.ThrowIfNull(client);
        if (string.IsNullOrWhiteSpace(jobId) || _seams.Count == 0) return (false, "NO_EXTRACTED_SEAMS");
        if (host.ConnectionFreshness != ConnectionFreshnessState.ConnectedFresh ||
            (host is KukaShellHost kh && kh.LastSafetyBanner.MotionLocked))
            return (false, "CONNECTION_NOT_FRESH_OR_LOCKED");
        var req = new TwoStepSafetyPromptRequest(
            "PLAN_MULTI_SEAM_WELD_JOB",
            $"Approve Multi-Seam Plan '{jobId}'",
            "Confirm extracted CAD weld seams and workspace zones in T1 before planning.",
            HmiUserRole.Expert,
            RequireT1Mode: true,
            RequireOperatorCheckmark: true);
        var confirm = await host.SafetyPrompt.RequestConfirmationAsync(req, host.CurrentMode, host.CurrentRole, ct);
        if (!confirm.Approved) return (false, confirm.Reason);
        if (_seams.Count == 0 || host.ConnectionFreshness != ConnectionFreshnessState.ConnectedFresh ||
            host.CurrentMode != CellOperatingMode.ManualT1 || host.CurrentRole < HmiUserRole.Expert ||
            (host is KukaShellHost kh2 && kh2.LastSafetyBanner.MotionLocked))
            return (false, "CONTEXT_CHANGED_AFTER_PROMPT");
        var env = client.SendRaw("PLAN_MULTI_SEAM_WELD_JOB", new JsonObject { ["job_id"] = jobId, ["strategy"] = "HELD_KARP" });
        return env.IsOk ? (true, "PLANNED") : (false, string.IsNullOrEmpty(env.ErrorCode) ? "PLAN_REJECTED" : env.ErrorCode);
    }
}

public sealed class BeadQaTechPack : ITechPack
{
    public const string RouteInspect = "TP-BEADQA-INSPECT";
    public const string RouteRework = "TP-BEADQA-REWORK";
    public const int MaxReworkPasses = 1;

    private bool _beadRejectLatched;
    private int _reworkPassesUsed;
    private bool _freshTelemetry;

    public TechPackDescriptor Descriptor { get; } = new(
        "kuka.techpack.bead-qa",
        "Post-Weld Bead QA & Single-Shot Rework",
        "0.1.0",
        ["INSPECT_POSTWELD_BEAD", "ACK_AUTONOMY_BEAD_REJECT"],
        HmiUserRole.Operator);

    public bool BeadRejectLatched => _beadRejectLatched;
    public int ReworkPassesUsed => _reworkPassesUsed;
    public bool CanRequestSingleShotRework => _freshTelemetry && !_beadRejectLatched && _reworkPassesUsed < MaxReworkPasses;
    public int EmergencyClears { get; private set; }

    public void RegisterRoutes(IShellRouteRegistry routes)
    {
        routes.RegisterRoute(new ShellRouteDescriptor(RouteInspect, "Post-Weld Bead QA", "TechPack:BeadQA", HmiUserRole.Operator));
        routes.RegisterRoute(new ShellRouteDescriptor(RouteRework, "Single-Shot Rework & Defect Ack (T1)", "TechPack:BeadQA", HmiUserRole.Operator, RequiresT1Mode: true));
    }

    public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
    {
        if (snapshot.Wave8 is { BeadRejectLatched: true })
            _beadRejectLatched = true;
        bool safeReadyT1 = snapshot.Freshness == ConnectionFreshnessState.ConnectedFresh &&
            snapshot.OperatingMode == CellOperatingMode.ManualT1 &&
            snapshot.IoState is { Configured: true, EstopActive: false, DriveFaultActive: false, DriveFaultLatched: false, DriveFaultPinActive: false } &&
            snapshot.IoState.SafetyVerdict is "ACCEPT" or "CLAMP" &&
            !string.Equals(snapshot.Status?.RunnerState, "FAULT_LATCHED", StringComparison.Ordinal) &&
            snapshot.Wave8 is not { RobStopLatched: true };
        _freshTelemetry = safeReadyT1;
    }

    public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
    {
        EmergencyClears++;
        _freshTelemetry = false;
        return ValueTask.CompletedTask;
    }

    public bool TryConsumeSingleShotRework()
    {
        if (!CanRequestSingleShotRework) return false;
        _reworkPassesUsed++;
        return true;
    }

    public void LatchDefectReject() => _beadRejectLatched = true;

    public async ValueTask<(bool Ok, string Reason)> AckBeadRejectWithTwoStepPromptAsync(
        IShellHost host,
        ZmtpIpcV11Client client,
        CancellationToken ct = default)
    {
        ArgumentNullException.ThrowIfNull(host);
        ArgumentNullException.ThrowIfNull(client);
        if (!_beadRejectLatched) return (false, "NO_BEAD_REJECT_LATCHED");
        if (host.ConnectionFreshness != ConnectionFreshnessState.ConnectedFresh)
            return (false, "CONNECTION_NOT_FRESH");
        var req = new TwoStepSafetyPromptRequest(
            "ACK_AUTONOMY_BEAD_REJECT",
            "Acknowledge Bead QA Reject Defect (T1)",
            "Confirm visual inspection of weld defect in T1 before clearing reject latch.",
            HmiUserRole.Operator,
            RequireT1Mode: true,
            RequireOperatorCheckmark: true);
        var confirm = await host.SafetyPrompt.RequestConfirmationAsync(req, host.CurrentMode, host.CurrentRole, ct);
        if (!confirm.Approved) return (false, confirm.Reason);
        if (!_beadRejectLatched || host.ConnectionFreshness != ConnectionFreshnessState.ConnectedFresh ||
            host.CurrentMode != CellOperatingMode.ManualT1)
            return (false, "CONTEXT_CHANGED_AFTER_PROMPT");
        bool acked = client.AckAutonomyBeadReject(visualInspectionConfirmed: true, operatorResetConfirmed: true);
        if (!acked) return (false, "DAEMON_REJECTED_ACK");
        _beadRejectLatched = false;
        _reworkPassesUsed = 0;
        return (true, "ACKED");
    }
}
