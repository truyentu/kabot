using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Studio.Shell;

/// <summary>IShellHost for repo-hmi-studio hosting the 4 PC workstation routes + F058 safety banner.</summary>
public sealed class StudioShellHost : IShellHost
{
    public static readonly IReadOnlyList<ShellRouteDescriptor> DefaultRoutes =
    [
        new("studio/cad-olp", "CAD-to-Seam OLP", "Studio", HmiUserRole.Operator, RequiresT1Mode: false),
        new("studio/ai-composer", "AI Composer & Human Gate", "Studio", HmiUserRole.Expert, RequiresT1Mode: true),
        new("studio/replay-d1-d10", "Session Replay (D1..D10)", "Studio", HmiUserRole.Operator, RequiresT1Mode: false),
        new("studio/flywheel-canary", "Data Flywheel & Canary", "Studio", HmiUserRole.Expert, RequiresT1Mode: false)
    ];

    private readonly object _sync = new();
    private readonly List<ITechPack> _packs = [];
    private HmiUserRole _role = HmiUserRole.Operator;
    private CellOperatingMode _mode = CellOperatingMode.ManualT1;
    private ConnectionFreshnessState _freshness = ConnectionFreshnessState.Disconnected;
    private string _activeRoute = "studio/cad-olp";

    public StudioShellHost(ITwoStepSafetyPrompt? prompt = null)
    {
        RouteRegistry = new InMemoryShellRouteRegistry();
        SafetyPrompt = prompt ?? new FailClosedTwoStepSafetyPrompt();
        foreach (var r in DefaultRoutes) RouteRegistry.RegisterRoute(r);
    }

    public IShellRouteRegistry RouteRegistry { get; }
    public ITwoStepSafetyPrompt SafetyPrompt { get; }
    public HmiUserRole CurrentRole { get { lock (_sync) return _role; } }
    public CellOperatingMode CurrentMode { get { lock (_sync) return _mode; } }
    public ConnectionFreshnessState ConnectionFreshness { get { lock (_sync) return _freshness; } }
    public string ActiveRouteId { get { lock (_sync) return _activeRoute; } }
    public IReadOnlyList<TechPackDescriptor> LoadedTechPacks { get { lock (_sync) return [.. _packs.Select(p => p.Descriptor)]; } }

    public void SetRole(HmiUserRole role) { if (!Enum.IsDefined(role)) throw new ArgumentOutOfRangeException(nameof(role)); lock (_sync) _role = role; }
    public void UpdateTelemetryState(in TelemetrySnapshotV11 snap)
    {
        lock (_sync)
        {
            _freshness = snap.Freshness;
            if (snap.Freshness == ConnectionFreshnessState.ConnectedFresh)
            {
                _mode = snap.OperatingMode;
                if (snap.BurstStatus is { } bs) _role = HmiUserRoleMapper.FromWire(bs.UserRole);
            }
        }
    }

    public void RegisterTechPack(ITechPack pack, IReadOnlyCollection<string>? negotiatedCapabilities = null)
    {
        ArgumentNullException.ThrowIfNull(pack);
        var desc = pack.Descriptor ?? throw new ArgumentException("TechPack descriptor cannot be null.", nameof(pack));
        if (string.IsNullOrWhiteSpace(desc.PackId) || string.IsNullOrWhiteSpace(desc.DisplayName) || string.IsNullOrWhiteSpace(desc.SemVer))
            throw new ArgumentException("TechPack descriptor fields must be non-empty.", nameof(pack));
        var caps = negotiatedCapabilities is null ? new HashSet<string>(StringComparer.Ordinal) : new HashSet<string>(negotiatedCapabilities, StringComparer.Ordinal);
        foreach (var c in desc.RequiredIpcCapabilities)
            if (!caps.Contains(c)) throw new InvalidOperationException($"Missing capability '{c}'.");
        lock (_sync)
        {
            if (_packs.Any(p => string.Equals(p.Descriptor.PackId, desc.PackId, StringComparison.Ordinal))) throw new InvalidOperationException("Duplicate pack.");
            pack.RegisterRoutes(RouteRegistry); _packs.Add(pack);
        }
    }

    public bool NavigateTo(string routeId)
    {
        if (string.IsNullOrWhiteSpace(routeId) || !RouteRegistry.TryGetRoute(routeId, out var desc) || desc is null) return false;
        lock (_sync)
        {
            if (_role < desc.MinRole || (desc.RequiresT1Mode && _mode != CellOperatingMode.ManualT1)) return false;
            _activeRoute = desc.RouteId; return true;
        }
    }
}
