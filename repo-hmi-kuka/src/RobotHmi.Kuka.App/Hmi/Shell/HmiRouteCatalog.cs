using System.Collections.ObjectModel;
using System.Reflection;
using System.Text.Json;

namespace RobotController.UI.Hmi.Shell;

public sealed record HmiRouteDefinition(string ScreenId, string BaselineId, string ManifestSha256,
    string Feature, string Component);

public sealed class HmiRouteCatalog
{
    private static readonly HmiRouteDefinition CellPackage16x10Route = new(
        "UI06-CELL-PACKAGE-16X10", "B01",
        "1610c3111610c3111610c3111610c3111610c3111610c3111610c3111610c311",
        "Start-up > Cell & Robot Package", "CellPackageView");
    private static readonly HmiRouteDefinition StudioJob16x10Route = new(
        "UI06-STUDIO-JOB-16X10", "B01",
        "1610570d1610570d1610570d1610570d1610570d1610570d1610570d1610570d",
        "File > Studio Job (OLP)", "StudioJobPanelView");
    private readonly IReadOnlyDictionary<string,HmiRouteDefinition> _routes;
    public IReadOnlyCollection<HmiRouteDefinition> Routes => _routes.Values.ToArray();
    public HmiRouteCatalog()
    {
        using var source=Assembly.GetExecutingAssembly().GetManifestResourceStream("RobotController.UI.Hmi.Shell.ApprovedRoutes.json")
            ?? throw new InvalidOperationException("Approved HMI route pins are missing");
        var routes=JsonSerializer.Deserialize<List<HmiRouteDefinition>>(source) ?? [];
        _routes = new ReadOnlyDictionary<string,HmiRouteDefinition>(routes.ToDictionary(r=>r.ScreenId,StringComparer.Ordinal));
    }

    public HmiRouteDefinition? Resolve(string screenId)
    {
        var key = screenId == "UI01-NAVIGATOR-R02" ? "UI03-NAVIGATOR-R05" : screenId.Split('/')[0];
        if (key == CellPackage16x10Route.ScreenId) return CellPackage16x10Route;
        if (key == StudioJob16x10Route.ScreenId) return StudioJob16x10Route;
        return _routes.GetValueOrDefault(key);
    }
}
