namespace RobotController.UI.Hmi.Shell;

public sealed record HmiRouteContext(string ScreenId, string? SelectionId = null, int Caret = 0,
    long? SavedRevision = null, bool Dirty = false);

/// <summary>Navigation owns context only. This class has no controller/IPC dependency.</summary>
public sealed class HmiRouter(HmiRouteCatalog catalog, IEnumerable<string> implemented, Func<bool>? canNavigate = null)
{
    private const int MaxHistory = 64;
    private readonly HashSet<string> _implemented = new(implemented,StringComparer.Ordinal);
    private readonly LinkedList<HmiRouteContext> _history = new();
    private readonly List<string> _recent = [];
    public HmiRouteContext? Current { get; private set; }
    public IReadOnlyList<string> Recent => _recent.AsReadOnly();
    public event Action? Changed;
    /// <summary>Optional presentation policy receives the exact destination and a replay-free local continuation.</summary>
    public Func<HmiRouteContext,Action,bool>? NavigationPolicy { get; set; }

    public bool IsAvailable(string id) => catalog.Resolve(id) is { } route && _implemented.Contains(route.ScreenId);

    public bool Navigate(HmiRouteContext context)
    {
        if (canNavigate?.Invoke() == false || catalog.Resolve(context.ScreenId) is not { } route || !IsAvailable(route.ScreenId)) return false;
        if (NavigationPolicy?.Invoke(context,()=>Navigate(context)) == false) return false;
        if (Current is { } old && old != context)
        {
            if (_history.Count >= MaxHistory) _history.RemoveFirst();
            _history.AddLast(old);
        }
        Current=context with { ScreenId=route.ScreenId,SelectionId=context.SelectionId ?? (context.ScreenId.Contains('/')?context.ScreenId.Split('/')[1]:null) };
        var recent=(Current.SelectionId is "tool" or "base" && route.ScreenId.StartsWith("UI05-",StringComparison.Ordinal)) ||
            (Current.SelectionId is "warmup" or "collision" or "torque" && route.ScreenId=="E05B-MONITORING-R01") ||
            (Current.SelectionId is "limits" or "mastering" or "reference" or "unmaster" && route.ScreenId=="E05C-COMMISSIONING-R01") ||
            (Current.SelectionId is "tolerances" or "abc-world" or "abc-2point" or "xyz-reference" or "base-indirect" && route.ScreenId=="E05D1-CALIBRATION-R01") ||
            (Current.SelectionId is "payload" or "supplementary" or "long-texts" && route.ScreenId=="E05D2-LOAD-R01") ||
            (Current.SelectionId is "variables" or "network" or "safety" or "eco-auth" && route.ScreenId=="E05E-SYSTEM-R01") ||
            (Current.SelectionId is "fixed-tcp" or "fixed-numeric" or "workpiece-direct" or "workpiece-indirect" or "ext-root" or "ext-offset" or "ext-tool" or "ext-tool-numeric" or "linear-unit" or "linear-numeric" or "tool-direction" && route.ScreenId=="E05D3-EXTCALIB-R01") ||
            (Current.SelectionId is "config" or "warning" or "boundary" && route.ScreenId=="E05F-BACKWARD-R01") ||
            (Current.SelectionId is "folds" or "conflicts"
                && route.ScreenId=="UI07-SUBMIT-CONFIG-R10") ||
            (Current.SelectionId is "system"
                && route.ScreenId=="UI03-NAVIGATOR-R05") ||
            (Current.SelectionId is "config" && route.ScreenId=="UI08-LOG-R11") ||
            (Current.SelectionId is "info" or "robot" or "cycle" or "bundle" && route.ScreenId=="UI09-HELP-INFO-R01")
            ? route.ScreenId+"/"+Current.SelectionId : route.ScreenId;
        _recent.Remove(recent); _recent.Insert(0,recent);
        if (_recent.Count>6) _recent.RemoveAt(6);
        Changed?.Invoke(); return true;
    }

    public bool Back()
    {
        if (canNavigate?.Invoke() == false || _history.Last is not { Value: var previous }) return false;
        if (NavigationPolicy?.Invoke(previous,()=>Back()) == false) return false;
        _history.RemoveLast();
        Current=previous; Changed?.Invoke(); return true;
    }
}
