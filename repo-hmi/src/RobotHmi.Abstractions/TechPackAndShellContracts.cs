using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Abstractions;

public enum HmiUserRole { Operator = 0, Expert = 1, SafetyAdmin = 2 }

public static class HmiUserRoleMapper
{
    public static HmiUserRoleWire ToWire(HmiUserRole role) => role switch
    {
        HmiUserRole.Operator => HmiUserRoleWire.Operator,
        HmiUserRole.Expert => HmiUserRoleWire.Expert,
        HmiUserRole.SafetyAdmin => HmiUserRoleWire.SafetyAdmin,
        _ => throw new ArgumentOutOfRangeException(nameof(role), role, "Unsupported HMI user role.")
    };

    public static string ToWireString(HmiUserRole role) => role switch
    {
        HmiUserRole.Operator => "OPERATOR",
        HmiUserRole.Expert => "EXPERT",
        HmiUserRole.SafetyAdmin => "ADMIN",
        _ => throw new ArgumentOutOfRangeException(nameof(role), role, "Unsupported HMI user role.")
    };

    public static HmiUserRole FromWire(HmiUserRoleWire wireRole) => wireRole switch
    {
        HmiUserRoleWire.Operator => HmiUserRole.Operator,
        HmiUserRoleWire.Expert => HmiUserRole.Expert,
        HmiUserRoleWire.SafetyAdmin => HmiUserRole.SafetyAdmin,
        _ => throw new ArgumentOutOfRangeException(nameof(wireRole), wireRole, "Unsupported wire user role.")
    };

    public static bool TryParseWireString(string? wireText, out HmiUserRole role)
    {
        switch (wireText?.Trim().ToUpperInvariant())
        {
            case "OPERATOR": role = HmiUserRole.Operator; return true;
            case "EXPERT": role = HmiUserRole.Expert; return true;
            case "ADMIN": role = HmiUserRole.SafetyAdmin; return true;
            default: role = HmiUserRole.Operator; return false;
        }
    }
}

public sealed record ShellRouteDescriptor(string RouteId, string DisplayTitle, string Category, HmiUserRole MinRole, bool RequiresT1Mode = false, bool RequiresHomed = false);

public interface IShellRouteRegistry
{
    IReadOnlyList<ShellRouteDescriptor> Routes { get; }
    void RegisterRoute(ShellRouteDescriptor route);
    bool TryGetRoute(string routeId, out ShellRouteDescriptor? route);
}

public sealed class InMemoryShellRouteRegistry : IShellRouteRegistry
{
    private readonly object _sync = new();
    private readonly Dictionary<string, ShellRouteDescriptor> _routes = new(StringComparer.Ordinal);
    public IReadOnlyList<ShellRouteDescriptor> Routes { get { lock (_sync) return [.. _routes.Values.OrderBy(r => r.RouteId, StringComparer.Ordinal)]; } }

    public void RegisterRoute(ShellRouteDescriptor route)
    {
        ArgumentNullException.ThrowIfNull(route);
        if (string.IsNullOrWhiteSpace(route.RouteId) || string.IsNullOrWhiteSpace(route.DisplayTitle))
            throw new ArgumentException("RouteId and DisplayTitle must be non-empty.", nameof(route));
        if (!Enum.IsDefined(route.MinRole))
            throw new ArgumentOutOfRangeException(nameof(route), route.MinRole, "Unsupported HMI user role.");
        lock (_sync)
            if (!_routes.TryAdd(route.RouteId, route))
                throw new InvalidOperationException($"Duplicate shell route '{route.RouteId}'.");
    }

    public bool TryGetRoute(string routeId, out ShellRouteDescriptor? route)
    { lock (_sync) return _routes.TryGetValue(routeId ?? string.Empty, out route); }
}

public sealed record TwoStepSafetyPromptRequest(string ActionId, string Title, string WarningSummary, HmiUserRole MinRole, bool RequireT1Mode, bool RequireOperatorCheckmark = true);
public sealed record TwoStepSafetyPromptResult(bool Approved, bool OperatorConfirmedCheckmark, string Reason);

public interface ITwoStepSafetyPrompt
{
    ValueTask<TwoStepSafetyPromptResult> RequestConfirmationAsync(TwoStepSafetyPromptRequest request, CellOperatingMode currentMode, HmiUserRole currentRole, CancellationToken ct = default);
}

public sealed class FailClosedTwoStepSafetyPrompt : ITwoStepSafetyPrompt
{
    private readonly Func<TwoStepSafetyPromptRequest, CancellationToken, ValueTask<(bool Approved, bool Checked)>>? _handler;

    public FailClosedTwoStepSafetyPrompt(Func<TwoStepSafetyPromptRequest, CancellationToken, ValueTask<(bool Approved, bool Checked)>>? handler = null)
        => _handler = handler;

    public async ValueTask<TwoStepSafetyPromptResult> RequestConfirmationAsync(TwoStepSafetyPromptRequest request, CellOperatingMode currentMode, HmiUserRole currentRole, CancellationToken ct = default)
    {
        ArgumentNullException.ThrowIfNull(request);
        if (ct.IsCancellationRequested) return new(false, false, "CANCELLED");
        if (string.IsNullOrWhiteSpace(request.ActionId) || string.IsNullOrWhiteSpace(request.Title))
            return new(false, false, "INVALID_PROMPT_REQUEST");
        if (!Enum.IsDefined(currentRole) || !Enum.IsDefined(request.MinRole) || !Enum.IsDefined(currentMode))
            return new(false, false, "INVALID_ROLE_OR_MODE");
        if (currentRole < request.MinRole) return new(false, false, "INSUFFICIENT_ROLE");
        if (request.RequireT1Mode && currentMode != CellOperatingMode.ManualT1) return new(false, false, "T1_MODE_REQUIRED");
        if (_handler is null) return new(false, false, "NO_CONFIRMATION_HANDLER");
        (bool approved, bool checkmark) result;
        try { result = await _handler(request, ct).ConfigureAwait(false); }
        catch (OperationCanceledException) { return new(false, false, "CANCELLED"); }
        if (ct.IsCancellationRequested) return new(false, false, "CANCELLED");
        if (!result.approved) return new(false, result.checkmark, "OPERATOR_REJECTED");
        if (request.RequireOperatorCheckmark && !result.checkmark) return new(false, false, "CHECKMARK_REQUIRED");
        return new(true, result.checkmark, "APPROVED");
    }
}

public sealed record TechPackDescriptor(string PackId, string DisplayName, string SemVer, IReadOnlyList<string> RequiredIpcCapabilities, HmiUserRole MinConfigRole);

public interface ITechPack
{
    TechPackDescriptor Descriptor { get; }
    void RegisterRoutes(IShellRouteRegistry routes);
    void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay);
    ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct);
}

public interface IShellHost
{
    IShellRouteRegistry RouteRegistry { get; }
    ITwoStepSafetyPrompt SafetyPrompt { get; }
    HmiUserRole CurrentRole { get; }
    CellOperatingMode CurrentMode { get; }
    ConnectionFreshnessState ConnectionFreshness { get; }
    IReadOnlyList<TechPackDescriptor> LoadedTechPacks { get; }
    void RegisterTechPack(ITechPack pack, IReadOnlyCollection<string>? negotiatedCapabilities = null);
    bool NavigateTo(string routeId);
}
