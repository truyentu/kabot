using System.IO;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Workspace;
namespace RobotController.Tests.Hmi.Workspace;
public class WorkspaceRoutingTests
{
    private static HmiShellViewModel Shell(WorkspaceFixture f)=>new(f.Session,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"));
    private static WorkspaceViewModel Owner(HmiShellViewModel shell)=>shell.Workspace;
    [Fact] public void FullMenuHierarchyOpensRetainedOwnerWithoutRequests()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);var owner=Owner(shell);shell.Menu.Open();
        foreach(var (from,child) in new[]{("root","configuration"),("configuration","misc"),("misc","workspace-monitoring")})Assert.True(shell.Menu.Choose(from,Assert.Single(MainMenuModel.Tree[from].Items,i=>i.Child==child)));
        Assert.True(shell.Menu.Choose("workspace-monitoring",Assert.Single(MainMenuModel.Tree["workspace-monitoring"].Items,i=>i.Label=="Configuration")));
        foreach(var variant in owner.Variants){owner.SelectedVariant=variant;owner.SelectedRegion=2;}
        Assert.Equal("E05A-WORKSPACE-R01",shell.Screen);Assert.Same(owner,Owner(shell));Assert.Empty(f.Requests);
    }
    [Fact] public void DirtyMenuNavigationKeepsExactTargetAndDiscardContinues()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);var owner=Owner(shell);shell.Router.Navigate(new("E05A-WORKSPACE-R01"));owner.BeginEdit();owner.Name="Draft";
        var target=new HmiRouteContext("UI03-EDITOR-OPEN-R06","module",19,4,true);
        Assert.False(shell.Router.Navigate(target));Assert.True(owner.LeavePrompt);Assert.Equal("E05A-WORKSPACE-R01",shell.Screen);
        owner.Keep();Assert.False(owner.LeavePrompt);Assert.True(owner.IsEditing);Assert.False(shell.Router.Navigate(target));owner.Discard();Assert.Equal(target,shell.Router.Current);Assert.Empty(f.Requests);
    }
    [Fact] public void CloseBackAndRecentRestoreExactOriginWhileHomeOnlyChangesMenu()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);var owner=Owner(shell);var origin=new HmiRouteContext("UI03-EDITOR-OPEN-R06","part",42,7,true);shell.Router.Navigate(origin);shell.Router.Navigate(new("E05A-WORKSPACE-R01"));
        shell.Menu.Open();shell.Menu.Home();Assert.Equal("E05A-WORKSPACE-R01",shell.Screen);shell.Menu.Close();owner.BeginEdit();shell.CloseWorkspaceCommand.Execute(null);Assert.True(owner.LeavePrompt);owner.Discard();Assert.Equal(origin,shell.Router.Current);
        shell.NavigateCommand.Execute("E05A-WORKSPACE-R01");Assert.Same(owner,Owner(shell));Assert.True(shell.Router.Back());Assert.Equal(origin,shell.Router.Current);Assert.Empty(f.Requests);
    }
    [Fact] public async Task PendingCanHideAndRecentRevealsSameOwnerWithStartBlocked()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);var owner=Owner(shell);shell.Router.Navigate(new("E05A-WORKSPACE-R01"));owner.BeginEdit();owner.Name="Cell";owner.XMin="-1";owner.XMax="1";owner.YMin="-1";owner.YMax="1";owner.ZMin="-1";owner.ZMax="1";owner.Validate();
        f.Pending=new(TaskCreationOptions.RunContinuationsAsynchronously);var save=owner.SaveGeometryAsync();Assert.True(owner.IsPending);shell.CloseWorkspaceCommand.Execute(null);Assert.True(owner.PresentationHidden);Assert.NotEqual("E05A-WORKSPACE-R01",shell.Screen);Assert.False(shell.StartSurfaceClear);
        shell.NavigateCommand.Execute("E05A-WORKSPACE-R01");Assert.Same(owner,Owner(shell));Assert.False(owner.PresentationHidden);Assert.Single(f.Requests);f.Pending.SetResult(f.Acceptance(f.Requests[0]));await save;
    }
    [Fact] public void ActualMenuLeafIsGuardedAndDiscardResumesChosenPage()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);var owner=Owner(shell);shell.Router.Navigate(new("E05A-WORKSPACE-R01"));owner.BeginEdit();
        shell.Menu.Open();Assert.True(shell.Menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(i=>i.Child=="display")));
        var position=MainMenuModel.Tree["display"].Items.Single(i=>i.Route=="UI02-POSITION-R04");
        Assert.False(shell.Menu.Choose("display",position));Assert.True(owner.LeavePrompt);Assert.False(shell.Menu.IsOpen);Assert.Null(shell.Popup);
        owner.Keep();Assert.False(owner.LeavePrompt);Assert.True(owner.IsEditing);Assert.Equal("E05A-WORKSPACE-R01",shell.Screen);
        shell.Menu.Open();Assert.False(shell.Menu.Choose("display",position));Assert.True(owner.LeavePrompt);Assert.False(shell.Menu.IsOpen);
        owner.Discard();Assert.Equal("UI02-POSITION-R04",shell.Screen);Assert.Empty(f.Requests);
    }
    [Fact] public void DirtyBackPreservesHistoryUntilDiscardAndRestoresCaret()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);var origin=new HmiRouteContext("UI03-EDITOR-OPEN-R06","program",77,9,true);shell.Router.Navigate(origin);shell.Router.Navigate(new("E05A-WORKSPACE-R01"));var owner=Owner(shell);owner.BeginEdit();
        Assert.False(shell.Router.Back());owner.Keep();Assert.False(shell.Router.Back());owner.Discard();Assert.Equal(origin,shell.Router.Current);Assert.Empty(f.Requests);
    }
    [Fact] public async Task UnknownBackRetainsOwnerAndRecentDoesNotReplay()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);shell.Router.Navigate(new("E05A-WORKSPACE-R01"));var owner=Owner(shell);owner.BeginEdit();owner.Name="Cell";owner.XMin="-1";owner.XMax="1";owner.YMin="-1";owner.YMax="1";owner.ZMin="-1";owner.ZMax="1";owner.Validate();
        f.Pending=new(TaskCreationOptions.RunContinuationsAsynchronously);var save=owner.SaveGeometryAsync();f.Facts["virtual_enable"]=true;f.ContextRevision++;f.Publish();Assert.True(owner.NeedsReadback);Assert.True(shell.Router.Back());Assert.True(owner.PresentationHidden);Assert.False(shell.StartSurfaceClear);
        shell.NavigateCommand.Execute("E05A-WORKSPACE-R01");Assert.Same(owner,Owner(shell));Assert.True(owner.NeedsReadback);Assert.Single(f.Requests);f.Pending.SetResult(f.Acceptance(f.Requests[0]));await save;Assert.True(owner.NeedsReadback);
    }
    [Fact] public void DirtyCloseFromR04OptionsRestoresOwnerStack()
    {
        using var f=new WorkspaceFixture();using var shell=Shell(f);var navigator=shell.Router.Current;shell.Router.Navigate(new("UI02-POSITION-R04","position",6));var position=shell.Router.Current;shell.Router.Navigate(new("E05A-WORKSPACE-R01"));shell.Workspace.BeginEdit();shell.CloseWorkspaceCommand.Execute(null);shell.Workspace.Discard();Assert.Equal(position,shell.Router.Current);shell.CloseWorkspaceCommand.Execute(null);Assert.Equal(navigator,shell.Router.Current);
    }
}
