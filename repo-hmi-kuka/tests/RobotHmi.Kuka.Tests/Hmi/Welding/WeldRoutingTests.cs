using System.IO;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldRoutingTests
{
    private static HmiShellViewModel CreateShell(WeldTestFixture f) =>
        new(f.Session, new HmiLaunchOptions(
            HmiMode.Approved,
            HmiBackendKind.CoreSim,
            Path.Combine(Path.GetTempPath(), "weld-shell-" + Guid.NewGuid().ToString("N")),
            "tcp://127.0.0.1:15555",
            "tcp://127.0.0.1:15556"));

    [Theory]
    [InlineData("configuration", "config-welding", "Seam / inline editor", "UI07-INLINE-R10")]
    [InlineData("configuration", "config-welding", "Recipe editor", "UI07-RECIPE-R10")]
    [InlineData("configuration", "config-welding", "Program context", "UI07-CONTEXT-R10")]
    [InlineData("display", "display-welding", "Process monitor", "UI07-PROCESS-R10")]
    [InlineData("display", "display-welding", "Program context", "UI07-CONTEXT-R10")]
    public void MenuEntriesOpenSingleRetainedWeldingOwnerWithZeroIpcRequestsAndPreserveIndexZero(
        string parent, string submenu, string leafLabel, string expectedRoute)
    {
        Assert.Equal("Inputs/outputs", MainMenuModel.Tree["configuration"].Items[0].Label);
        Assert.Equal("Actual position", MainMenuModel.Tree["display"].Items[0].Label);

        using var f = new WeldTestFixture();
        using var shell = CreateShell(f);
        var owner = shell.Welding;
        f.Requests.Clear();

        shell.Menu.Open();
        Assert.True(shell.Menu.Choose("root", Assert.Single(MainMenuModel.Tree["root"].Items, i => i.Child == parent)));
        Assert.True(shell.Menu.Choose(parent, Assert.Single(MainMenuModel.Tree[parent].Items, i => i.Child == submenu)));
        Assert.True(shell.Menu.Choose(submenu, Assert.Single(MainMenuModel.Tree[submenu].Items, i => i.Label == leafLabel)));

        Assert.Equal(expectedRoute, shell.Screen);
        Assert.Same(owner, shell.Welding);
        Assert.False(shell.StartSurfaceClear);
        Assert.Empty(f.Requests);
    }

    [Fact]
    public void ProgramEditorCommandsHandoffNavigatesToInlineWeldingWithoutIpcRequests()
    {
        using var f = new WeldTestFixture();
        using var shell = CreateShell(f);
        shell.Router.Navigate(new HmiRouteContext("UI03-EDITOR-OPEN-R06"));
        f.Requests.Clear();

        shell.Programs.OpenWeldingSeamWorkspaceCommand.Execute(null);
        Assert.Equal("UI07-INLINE-R10", shell.Screen);
        Assert.Empty(f.Requests);

        // Clean Close restores UI03-EDITOR-OPEN-R06
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal("UI03-EDITOR-OPEN-R06", shell.Screen);
        Assert.Empty(f.Requests);
    }

    [Fact]
    public void DirtyLeavePromptsKeepOrDiscardAndPendingHidesPresentationWithoutReplay()
    {
        using var f = new WeldTestFixture();
        using var shell = CreateShell(f);
        var owner = shell.Welding;

        shell.Router.Navigate(new HmiRouteContext("UI07-INLINE-R10"));
        owner.BeginArcStartCommand.Execute(null);
        owner.ConfirmInlineCommand.Execute(null);
        Assert.True(owner.Dirty);

        var target = new HmiRouteContext("UI02-POSITION-R04");
        Assert.False(shell.Router.Navigate(target));
        Assert.True(owner.LeavePrompt);
        Assert.Equal("UI07-INLINE-R10", shell.Screen);

        owner.KeepCommand.Execute(null);
        Assert.False(owner.LeavePrompt);
        Assert.True(owner.Dirty);

        Assert.False(shell.Router.Navigate(target));
        owner.DiscardCommand.Execute(null);
        Assert.Equal("UI02-POSITION-R04", shell.Screen);
        Assert.False(owner.Dirty);

        // Reopen via Recent, start a pending Save, Close hides presentation while keeping StartSurfaceClear == false
        shell.NavigateCommand.Execute("UI07-INLINE-R10");
        owner.SaveProgramCommand.Execute(null);
        Assert.True(owner.Busy);
        var pendingId = owner.Adapter.Pending!.Id;

        shell.CloseWorkspaceCommand.Execute(null);
        Assert.True(owner.PresentationHidden);
        Assert.NotEqual("UI07-INLINE-R10", shell.Screen);
        Assert.False(shell.StartSurfaceClear);

        // Reopening from Recent reveals the exact same pending request ID without replaying
        shell.NavigateCommand.Execute("UI07-INLINE-R10");
        Assert.False(owner.PresentationHidden);
        Assert.Equal(pendingId, owner.Adapter.Pending!.Id);
        owner.SimAckCommand.Execute(null);
        Assert.False(owner.Busy);
        Assert.Empty(f.Requests);
    }

    [Fact]
    public void ActiveSimulatedWeldingProcessBlocksLeavingUntilStopped()
    {
        using var f = new WeldTestFixture();
        using var shell = CreateShell(f);
        var owner = shell.Welding;

        shell.Router.Navigate(new HmiRouteContext("UI07-INLINE-R10"));
        owner.BeginArcStartCommand.Execute(null);
        owner.ConfirmInlineCommand.Execute(null);
        owner.BeginArcEndCommand.Execute(null);
        owner.ConfirmInlineCommand.Execute(null);
        owner.SaveProgramCommand.Execute(null);
        owner.SimAckCommand.Execute(null);
        owner.SelectCommand.Execute(null);
        owner.SimAckCommand.Execute(null);
        owner.PreflightCommand.Execute(null);
        owner.SimAckCommand.Execute(null);
        owner.SimStartCommand.Execute(null);
        owner.SimAckCommand.Execute(null);
        Assert.True(owner.ProcessActive);

        // Leaving to Navigator is blocked while RUNNING
        Assert.False(shell.Router.Navigate(new HmiRouteContext("UI03-NAVIGATOR-R05")));
        Assert.StartsWith("UI07-", shell.Screen);

        // Stop + ACK reaches terminal STOPPED -> can leave cleanly
        owner.StopCommand.Execute(null);
        owner.SimAckCommand.Execute(null);
        Assert.False(owner.ProcessActive);
        Assert.True(shell.Router.Navigate(new HmiRouteContext("UI03-NAVIGATOR-R05")));
    }

    [Fact]
    public void IntraWeldingNavigationBlocksPendingOrWriteModalsAndClosesReadOnlyRecipeInspection()
    {
        using var f = new WeldTestFixture();
        using var shell = CreateShell(f);
        var owner = shell.Welding;

        shell.Router.Navigate(new HmiRouteContext("UI07-INLINE-R10"));
        owner.BeginArcStartCommand.Execute(null);
        Assert.True(owner.InlineOpen);
        Assert.False(owner.SaveProgramCommand.CanExecute(null));

        // Open inline write modal blocks switching to UI07-CONTEXT-R10
        Assert.False(shell.Router.Navigate(new HmiRouteContext("UI07-CONTEXT-R10")));
        Assert.Equal("UI07-INLINE-R10", shell.Screen);

        // Confirm inline -> LeavePrompt blocks footer Save/Select while Keep/Discard modal is open
        owner.ConfirmInlineCommand.Execute(null);
        Assert.False(shell.Router.Navigate(new HmiRouteContext("UI03-NAVIGATOR-R05")));
        Assert.True(owner.LeavePrompt);
        Assert.False(owner.SaveProgramCommand.CanExecute(null));
        owner.KeepCommand.Execute(null);

        // Pending Save blocks switching between UI07-* routes; if hidden and rejected, dirty draft still blocks StartSurfaceClear
        owner.SaveProgramCommand.Execute(null);
        Assert.False(shell.Router.Navigate(new HmiRouteContext("UI07-CONTEXT-R10")));
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.True(owner.PresentationHidden);
        owner.SimRejectCommand.Execute(null);
        Assert.True(owner.Dirty);
        Assert.False(shell.StartSurfaceClear);

        // Save + ACK + Select + ACK -> opening UI07-RECIPE-R10 enters ReadOnly inspection, and switching to UI07-CONTEXT-R10 closes it cleanly
        shell.NavigateCommand.Execute("UI07-INLINE-R10");
        owner.BeginArcEndCommand.Execute(null);
        owner.ConfirmInlineCommand.Execute(null);
        owner.SaveProgramCommand.Execute(null);
        owner.SimAckCommand.Execute(null);
        owner.SelectCommand.Execute(null);
        owner.SimAckCommand.Execute(null);

        Assert.True(shell.Router.Navigate(new HmiRouteContext("UI07-RECIPE-R10")));
        Assert.True(owner.RecipeDialogOpen);
        Assert.True(owner.RecipeInspectionOnly);

        Assert.True(shell.Router.Navigate(new HmiRouteContext("UI07-CONTEXT-R10")));
        Assert.False(owner.RecipeDialogOpen);
        Assert.True(owner.ShowContextSheet);
    }
}
