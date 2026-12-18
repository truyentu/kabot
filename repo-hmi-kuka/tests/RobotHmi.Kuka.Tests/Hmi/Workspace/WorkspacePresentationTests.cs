using System.IO;
using System.Windows;
using System.Xml.Linq;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Workspace;
namespace RobotController.Tests.Hmi.Workspace;
public class WorkspacePresentationTests
{
    private static string Source(string name){var dir=new DirectoryInfo(AppContext.BaseDirectory);while(dir!=null&&!Directory.Exists(Path.Combine(dir.FullName,"src")))dir=dir.Parent;return File.ReadAllText(Path.Combine(dir!.FullName,"src/RobotHmi.Kuka.App/Hmi/Workspace",name));}
    [Fact] public void WorkspaceIsImplementedWithOneOwner(){Assert.Contains("E05A-WORKSPACE-R01",HmiShellViewModel.ImplementedScreens);}
    [Fact] public void ViewContainsFourVariantsAndPinnedCommandFooter()
    {
        var source=Source("WorkspaceView.xaml");var doc=XDocument.Parse(source);XNamespace x="http://schemas.microsoft.com/winfx/2006/xaml";
        foreach(var caption in new[]{"Cartesian","Axis-specific","Signals","Reteach limits","mm","deg","UNASSIGNED","CONFIG_SIM"})Assert.Contains(caption,source);
        var footer=doc.Descendants().Single(e=>(string?)e.Attribute(x+"Name")=="WorkspaceFooter");
        foreach(var command in new[]{"StopCommand","BackCommand","CancelCommand","ValidateCommand","SaveGeometryCommand","SaveSignalsCommand","SavePolicyCommand"})Assert.Contains(command,footer.ToString());
        Assert.Contains("runtime monitoring unavailable",source);Assert.Contains("safety rating unavailable",source);Assert.Contains("Workspace recovery Discard",source);Assert.Contains("NeedsReadback",source);Assert.Contains("Correction scope",source);Assert.Contains("CanEdit",source);Assert.Contains("Reason",source);
    }
    [Fact] public void VariantTitlesUnitsAndUnsupportedMetadataStayExplicit()
    {
        using var f=new WorkspaceFixture();var titles=new List<string>();foreach(var variant in f.Vm.Variants){f.Vm.SelectedVariant=variant;titles.Add(f.Vm.Title);}
        Assert.Equal(new[]{"Workspace monitoring · Configuration","Workspace monitoring · Axis-specific","Workspace signals","Point coordinate correction limit"},titles);
        f.Vm.SelectedVariant=WorkspaceVariant.AxisSpecific;
        Assert.All(f.Vm.Axes.Take(6),a=>Assert.Equal("deg",a.Unit));Assert.All(f.Vm.Axes.Skip(6),a=>{Assert.False(a.CanEdit);Assert.NotEmpty(a.Reason);});Assert.All(f.Vm.Axes.Skip(8),a=>Assert.Contains("unsupported",a.Reason));
        Assert.Equal("UNASSIGNED",Assert.Single(f.Vm.SignalChoices).Caption);Assert.Equal("No confirmed record for this region",f.Vm.ConfirmedValueSummary);
    }
    [Fact] public void AllFourVariantsInstantiateAndArrangeIn515x696WithoutBindingErrors()=>RobotController.Tests.Hmi.Shell.ShellLayoutTests.OnSta(()=>
    {
        using var f=new WorkspaceFixture();
        var view=new WorkspaceView {DataContext=f.Vm};
        view.Measure(new Size(515,696));view.Arrange(new Rect(0,0,515,696));view.UpdateLayout();
        Assert.Equal(515,view.ActualWidth,3);Assert.Equal(696,view.ActualHeight,3);
        foreach(var variant in f.Vm.Variants)
        {
            f.Vm.SelectedVariant=variant;view.Measure(new Size(515,696));view.Arrange(new Rect(0,0,515,696));view.UpdateLayout();
            f.Vm.BeginEdit();view.Measure(new Size(515,696));view.Arrange(new Rect(0,0,515,696));view.UpdateLayout();
            f.Vm.Cancel();view.UpdateLayout();
        }
    });
    [Fact] public void ReteachM10G05ConfirmedExternalAxisRendersUnitAndDisablesUnconfirmedIn515x696()=>RobotController.Tests.Hmi.Shell.ShellLayoutTests.OnSta(()=>
    {
        using var f=new WorkspaceFixture();
        Assert.Equal("External axis: unsupported",f.Vm.ExternalScopeCaption);
        f.Facts["workspace"]!["capabilities"]!["axes"]!.AsArray().Add(System.Text.Json.Nodes.JsonNode.Parse("""{"name":"E1","slot":6,"type":"rotary","unit":"deg"}"""));
        f.Facts["workspace"]!["capabilities"]!["reteach_external_supported"]=true;
        f.Publish();
        f.Vm.SelectedVariant=WorkspaceVariant.Reteach;
        Assert.Equal("External axes: E1/E2",f.Vm.ExternalScopeCaption);
        Assert.Equal(2,f.Vm.ReteachExternalAxes.Count);
        Assert.True(f.Vm.ReteachExternalAxes[0].Supported);
        Assert.Equal("deg",f.Vm.ReteachExternalAxes[0].Unit);
        Assert.False(f.Vm.ReteachExternalAxes[1].Supported);
        var view=new WorkspaceView {DataContext=f.Vm};
        view.Measure(new Size(515,696));view.Arrange(new Rect(0,0,515,696));view.UpdateLayout();
        f.Vm.BeginEdit();
        f.Vm.ReteachExternalAxes[0].Limit="12.5";
        f.Vm.Validate();
        Assert.True(f.Vm.CanSavePolicy,f.Vm.ValidationSummary+f.Vm.DisabledReason);
        view.Measure(new Size(515,696));view.Arrange(new Rect(0,0,515,696));view.UpdateLayout();
        f.Vm.Cancel();
    });
}
