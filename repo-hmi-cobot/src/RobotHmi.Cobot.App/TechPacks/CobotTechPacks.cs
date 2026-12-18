using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Cobot.TechPacks;

public sealed record PolyScopePaletteBlock(string PackId, string DisplayLabel, SkillFlowNodeKind Kind, Func<string, SkillFlowTreeNode> CreateNode);

public interface ICobotTechPack : ITechPack
{
    IReadOnlyList<PolyScopePaletteBlock> ContributedBlocks { get; }
}

/// <summary>URCap-style Welding ITechPack contributing Arc/Weave blocks and 3D weld trail overlays.</summary>
public sealed class CobotWeldingTechPack : ICobotTechPack
{
    private readonly object _sync = new();
    private WeldSeamTrail3D? _previewSeam;

    public TechPackDescriptor Descriptor { get; } = new("pack.cobot.welding", "Cobot Welding Assistant", "0.1.0", ["ipc/1.1", "welding"], HmiUserRole.Operator);
    public IReadOnlyList<PolyScopePaletteBlock> ContributedBlocks { get; } =
    [
        new("pack.cobot.welding", "+ Arc Start", SkillFlowNodeKind.ArcStart, id => new() { NodeId = id, Kind = SkillFlowNodeKind.ArcStart, Label = "Arc Start", RecipeId = "mig_steel" }),
        new("pack.cobot.welding", "+ Weave Set", SkillFlowNodeKind.WeaveSet, id => new() { NodeId = id, Kind = SkillFlowNodeKind.WeaveSet, Label = "Weave", WeavePattern = "TRIANGULAR", WeaveAmplitudeMm = 1.5, WeaveWavelengthMm = 8.0 }),
        new("pack.cobot.welding", "+ Arc End", SkillFlowNodeKind.ArcEnd, id => new() { NodeId = id, Kind = SkillFlowNodeKind.ArcEnd, Label = "Arc End" })
    ];

    public void SetPreviewSeam(WeldSeamTrail3D? seam) { lock (_sync) _previewSeam = seam; }
    public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("techpack/cobot-welding", "Welding URCap", "TechPack", HmiUserRole.Operator));

    public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
    {
        WeldSeamTrail3D? seam; lock (_sync) seam = _previewSeam;
        if (seam is not null)
        {
            bool arcOn = (snapshot.WeldState?.ArcOn ?? false) || (snapshot.BurstWeldState?.ArcOn ?? false);
            sceneOverlay.AddWeldSeamTrail(seam with { ArcActive = arcOn });
        }
    }

    public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
    {
        lock (_sync) _previewSeam = null;
        return ValueTask.CompletedTask;
    }
}

/// <summary>URCap-style Machine Tending (E7) ITechPack guaranteeing ArcOn == false on MACHINE_TEND_PICK_PLACE.</summary>
public sealed class CobotMachineTendingTechPack : ICobotTechPack
{
    private readonly object _sync = new();
    private SceneObb3D? _fixtureObb;
    public bool LastExecutionArcWasOff { get; private set; } = true;

    public TechPackDescriptor Descriptor { get; } = new("pack.cobot.machine_tending", "Machine Tending (E7)", "0.1.0", ["ipc/1.1", "machine_tending"], HmiUserRole.Operator);
    public IReadOnlyList<PolyScopePaletteBlock> ContributedBlocks { get; } =
    [
        new("pack.cobot.machine_tending", "+ Gripper Action", SkillFlowNodeKind.GripperAction, id => new() { NodeId = id, Kind = SkillFlowNodeKind.GripperAction, Label = "Gripper DO", IoPin = 2, IoValue = true }),
        new("pack.cobot.machine_tending", "+ Wait Fixture DI", SkillFlowNodeKind.WaitInput, id => new() { NodeId = id, Kind = SkillFlowNodeKind.WaitInput, Label = "Wait Fixture", IoPin = 3, IoValue = true, TimeoutSec = 5.0 })
    ];

    public void SetFixtureOverlay(SceneObb3D? obb) { lock (_sync) _fixtureObb = obb; }
    public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("techpack/cobot-machine-tending", "Machine Tending E7 URCap", "TechPack", HmiUserRole.Operator));

    public CobotCommandResult ExecutePickPlace(CobotDaemonClient client, string skillId, double[] startQ11, double[] pickQ11, double[] placeQ11, double speedScale = 0.25, ulong digitalOutMask64 = 0UL)
        => ExecutePickPlace(client, skillId, [startQ11, pickQ11, placeQ11], speedScale, digitalOutMask64);
    public CobotCommandResult ExecutePickPlace(CobotDaemonClient client, string skillId, IReadOnlyList<double[]> qKnots11, double speedScale = 0.25, ulong digitalOutMask64 = 0UL)
    {
        ArgumentNullException.ThrowIfNull(client);
        var snapBefore = client.PollNow();
        if (!CobotDaemonClient.IsArcOff(in snapBefore))
        {
            LastExecutionArcWasOff = false;
            return new(false, "ARC_ACTIVE_FORBIDS_MACHINE_TEND", "Machine tending requires fresh telemetry with ArcOn == false.");
        }
        var res = client.ExecuteMachineTendPickPlace(skillId, qKnots11, speedScale, digitalOutMask64: digitalOutMask64, autoStart: true);
        if (!res.Ok)
        {
            LastExecutionArcWasOff = false;
            return res;
        }
        var snapAfter = client.PollNow();
        bool arcOffAfter = CobotDaemonClient.IsArcOff(in snapAfter);
        if (!arcOffAfter)
        {
            _ = client.SendCommand("WELD_ARC_STOP");
            _ = client.SendCommand("STOP_JOB");
            LastExecutionArcWasOff = false;
            return new(false, "SAFETY_INVARIANT_VIOLATION", "Post-command telemetry reported arc active or stale during machine tending.", res.Envelope);
        }
        LastExecutionArcWasOff = true;
        return res;
    }

    public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
    {
        SceneObb3D? obb; lock (_sync) obb = _fixtureObb;
        if (obb is not null) sceneOverlay.AddObb(obb);
    }

    public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
    {
        lock (_sync) _fixtureObb = null;
        return ValueTask.CompletedTask;
    }
}

/// <summary>URCap-style Vision 6D ITechPack contributing LocatePart6D block and AllowedPoseEnvelope overlay.</summary>
public sealed class CobotVision6DTechPack : ICobotTechPack
{
    private readonly object _sync = new();
    private AllowedPoseEnvelopeDto? _envelope;

    public TechPackDescriptor Descriptor { get; } = new("pack.cobot.vision6d", "Vision 6D Part Locator", "0.1.0", ["ipc/1.1", "vision_6d"], HmiUserRole.Operator);
    public IReadOnlyList<PolyScopePaletteBlock> ContributedBlocks { get; } =
    [
        new("pack.cobot.vision6d", "+ Locate Part 6D", SkillFlowNodeKind.LocatePart6D, id => new()
            { NodeId = id, Kind = SkillFlowNodeKind.LocatePart6D, Label = "Locate 6D", PerceptionOp = "LOCATE_6D", TargetId = "bracket_1", FrameId = "workpiece" })
    ];

    public void SetPoseEnvelope(AllowedPoseEnvelopeDto? env) { lock (_sync) _envelope = env; }
    public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("techpack/cobot-vision6d", "Vision 6D URCap", "TechPack", HmiUserRole.Operator));

    public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
    {
        AllowedPoseEnvelopeDto? env; lock (_sync) env = _envelope;
        if (env is not null) sceneOverlay.AddAllowedPoseEnvelope(env);
    }

    public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
    {
        lock (_sync) _envelope = null;
        return ValueTask.CompletedTask;
    }
}

/// <summary>Dynamic URCap-style ITechPack loader validating types and IPC capabilities before shell registration.</summary>
public sealed class DynamicCobotTechPackLoader
{
    private static readonly (string PackId, Type PackType, string[] ReqCaps)[] StandardPacks =
    [
        ("pack.cobot.welding", typeof(CobotWeldingTechPack), ["ipc/1.1", "welding"]),
        ("pack.cobot.machine_tending", typeof(CobotMachineTendingTechPack), ["ipc/1.1", "machine_tending"]),
        ("pack.cobot.vision6d", typeof(CobotVision6DTechPack), ["ipc/1.1", "vision_6d"])
    ];
    private readonly object _syncOp = new();
    private readonly object _sync = new();
    private readonly List<ICobotTechPack> _loaded = [];
    public IReadOnlyList<ICobotTechPack> LoadedPacks { get { lock (_sync) return [.. _loaded]; } }
    public IReadOnlyList<PolyScopePaletteBlock> AllPaletteBlocks { get { lock (_sync) return [.. _loaded.SelectMany(p => p.ContributedBlocks)]; } }

    public ICobotTechPack LoadFromType(Type packType, CobotShellHost host, IReadOnlyCollection<string> negotiatedCapabilities)
    {
        ArgumentNullException.ThrowIfNull(packType);
        ArgumentNullException.ThrowIfNull(host);
        if (packType.IsAbstract || !typeof(ICobotTechPack).IsAssignableFrom(packType))
            throw new InvalidOperationException($"Type '{packType.FullName}' is not a concrete ICobotTechPack.");
        if (Activator.CreateInstance(packType) is not ICobotTechPack instance)
            throw new InvalidOperationException($"Failed to instantiate TechPack '{packType.FullName}'.");
        lock (_syncOp)
        {
            host.RegisterTechPack(instance, negotiatedCapabilities);
            lock (_sync) _loaded.Add(instance);
        }
        return instance;
    }

    public IReadOnlyList<ICobotTechPack> LoadStandardCobotTechPacks(CobotShellHost host, IReadOnlyCollection<string>? negotiatedCapabilities = null)
    {
        lock (_syncOp)
        {
            var caps = negotiatedCapabilities ?? CobotShellHost.DefaultIpcV11Capabilities;
            LoadFromType(typeof(CobotWeldingTechPack), host, caps);
            LoadFromType(typeof(CobotMachineTendingTechPack), host, caps);
            LoadFromType(typeof(CobotVision6DTechPack), host, caps);
            return LoadedPacks;
        }
    }

    /// <summary>Synchronizes the 3 standard Cobot TechPacks dynamically (load allowed, revoke disallowed) without removing custom packs.</summary>
    public IReadOnlyList<ICobotTechPack> SyncStandardCobotTechPacks(CobotShellHost host, IReadOnlyCollection<string>? negotiatedCapabilities)
    {
        ArgumentNullException.ThrowIfNull(host);
        var capSet = negotiatedCapabilities is null ? new HashSet<string>(StringComparer.Ordinal) : new HashSet<string>(negotiatedCapabilities, StringComparer.Ordinal);
        lock (_syncOp)
        {
            foreach (var (packId, packType, reqCaps) in StandardPacks)
            {
                bool allowed = reqCaps.All(capSet.Contains);
                bool hostHas = host.LoadedTechPacks.Any(p => string.Equals(p.PackId, packId, StringComparison.Ordinal));
                if (allowed && !hostHas && Activator.CreateInstance(packType) is ICobotTechPack instance)
                {
                    host.RegisterTechPack(instance, capSet);
                    lock (_sync) { _loaded.RemoveAll(p => string.Equals(p.Descriptor.PackId, packId, StringComparison.Ordinal)); _loaded.Add(instance); }
                }
                else if (!allowed)
                {
                    if (hostHas) host.UnregisterTechPack(packId);
                    lock (_sync) _loaded.RemoveAll(p => string.Equals(p.Descriptor.PackId, packId, StringComparison.Ordinal));
                }
            }
            return LoadedPacks;
        }
    }
}
