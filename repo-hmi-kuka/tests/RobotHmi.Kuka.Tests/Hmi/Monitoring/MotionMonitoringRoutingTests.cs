using System.IO;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Monitoring;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Monitoring;

public class MotionMonitoringRoutingTests
{
    private static HmiShellViewModel Shell(MotionMonitoringFixture f) =>
        new(f.Session, new(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b"));

    [Fact]
    public void MiscMenuPreservesWorkspaceIndex0AndOpensAllThreeMonitoringVariantsWithoutIpc()
    {
        using var f = new MotionMonitoringFixture(withProgram: true);
        using var shell = Shell(f);
        var miscItems = MainMenuModel.Tree["misc"].Items;
        Assert.Equal("Workspace monitoring", miscItems[0].Label);

        foreach (var (label, expectedVariant, expectedRecent) in new[]
        {
            ("Warm-up monitoring", MonitoringVariant.Warmup, "E05B-MONITORING-R01/warmup"),
            ("Collision detection", MonitoringVariant.Collision, "E05B-MONITORING-R01/collision"),
            ("Torque monitoring", MonitoringVariant.Torque, "E05B-MONITORING-R01/torque")
        })
        {
            shell.Menu.Open();
            shell.Menu.Home();
            Assert.True(shell.Menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == "configuration")));
            Assert.True(shell.Menu.Choose("configuration", MainMenuModel.Tree["configuration"].Items.Single(i => i.Child == "misc")));
            Assert.True(shell.Menu.Choose("misc", MainMenuModel.Tree["misc"].Items.Single(i => i.Label == label)));
            Assert.Equal("E05B-MONITORING-R01", shell.Screen);
            Assert.Equal(expectedVariant, shell.Monitoring.SelectedVariant);
            Assert.Contains(expectedRecent, shell.Router.Recent);
        }
        Assert.Empty(f.Requests);
    }

    [Fact]
    public void DirtyLeaveFromMenuOrBackPromptsKeepDiscardAndRestoresExactOrigin()
    {
        using var f = new MotionMonitoringFixture(withProgram: false);
        using var shell = Shell(f);
        var origin = new HmiRouteContext("UI03-EDITOR-OPEN-R06", "part", 12, 3, true);
        shell.Router.Navigate(origin);
        shell.Router.Navigate(new("E05B-MONITORING-R01/warmup"));
        shell.Monitoring.BeginEdit();
        shell.Monitoring.WarmupEnabled = true;

        Assert.False(shell.Router.Back());
        Assert.True(shell.Monitoring.LeavePrompt);
        shell.Monitoring.Keep();
        Assert.False(shell.Monitoring.LeavePrompt);
        Assert.True(shell.Monitoring.IsEditing);

        Assert.False(shell.Router.Back());
        shell.Monitoring.Discard();
        Assert.Equal(origin, shell.Router.Current);
        Assert.Empty(f.Requests);
    }

    [Fact]
    public async Task PendingOrUnknownHidesPresentationAndBlocksShellStartSurface()
    {
        using var f = new MotionMonitoringFixture(withProgram: false);
        using var shell = Shell(f);
        shell.Router.Navigate(new("E05B-MONITORING-R01/warmup"));
        shell.Monitoring.BeginEdit();
        shell.Monitoring.WarmupEnabled = true;
        shell.Monitoring.Validate();
        f.Pending = new(TaskCreationOptions.RunContinuationsAsynchronously);

        var save = shell.Monitoring.SaveWarmupCommand.ExecuteAsync(null);
        Assert.True(shell.Monitoring.IsPending);
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.True(shell.Monitoring.PresentationHidden);
        Assert.NotEqual("E05B-MONITORING-R01", shell.Screen);
        Assert.False(shell.StartSurfaceClear);

        shell.NavigateCommand.Execute("E05B-MONITORING-R01/warmup");
        Assert.False(shell.Monitoring.PresentationHidden);
        f.Pending.SetResult(f.Acceptance(f.Requests[0]));
        await save;
        Assert.True(shell.StartSurfaceClear);
    }
}
