using System.IO;
using System.Windows;
using System.Windows.Controls;
using Moq;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Backward;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Backward;

public class BackwardMotionRoutingTests
{
    [Fact]
    public void MiscellaneousMenuPreservesExistingFiveRowsAndAddsBackwardMotionSubmenuWithinSevenItemCap()
    {
        var misc = MainMenuModel.Tree["misc"].Items;
        Assert.Equal(6, misc.Count);
        Assert.True(misc.Count <= 7);
        Assert.Equal("Workspace monitoring", misc[0].Label);
        Assert.Equal("Warm-up monitoring", misc[1].Label);
        Assert.Equal("Collision detection", misc[2].Label);
        Assert.Equal("Torque monitoring", misc[3].Label);
        Assert.Equal("ECO / Auth status", misc[4].Label);
        Assert.Equal("Backward motion", misc[5].Label);
        Assert.Equal("backward-motion", misc[5].Child);

        var sub = MainMenuModel.Tree["backward-motion"].Items;
        Assert.Equal(3, sub.Count);
        Assert.Equal("E05F-BACKWARD-R01/config", sub[0].Route);
        Assert.Equal("E05F-BACKWARD-R01/warning", sub[1].Route);
        Assert.Equal("E05F-BACKWARD-R01/boundary", sub[2].Route);
    }

    [Fact]
    public void MenuNavigationSelectsAllThreeTabsRecordsDistinctRecentChipsAndSendsZeroIpc() => ShellLayoutTests.OnSta(() =>
    {
        var ipc = new Mock<IIpcClientService>();
        var options = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b");
        using var session = new HmiSessionContext(ipc.Object, options, a => a());
        using var shell = new HmiShellViewModel(session, options);

        void Pick(string leafLabel)
        {
            shell.Menu.Open();
            shell.Menu.Home();
            Assert.True(shell.Menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == "configuration")));
            Assert.True(shell.Menu.Choose("configuration", MainMenuModel.Tree["configuration"].Items.Single(i => i.Child == "misc")));
            Assert.True(shell.Menu.Choose("misc", MainMenuModel.Tree["misc"].Items.Single(i => i.Child == "backward-motion")));
            Assert.True(shell.Menu.Choose("backward-motion", MainMenuModel.Tree["backward-motion"].Items.Single(i => i.Label == leafLabel)));
        }

        Pick("Configuration (BACKWARD_STEP)");
        Assert.Equal("E05F-BACKWARD-R01", shell.Screen);
        Assert.Equal(BackwardMotionVariant.Config, shell.BackwardMotion.SelectedVariant);
        Assert.Equal("E05F-BACKWARD-R01/config", shell.Menu.Recent[0]);

        Pick("Warning & #BSTEP gate");
        Assert.Equal(BackwardMotionVariant.Warning, shell.BackwardMotion.SelectedVariant);
        Assert.Equal("E05F-BACKWARD-R01/warning", shell.Menu.Recent[0]);

        Pick("Motion trace & V8.3.6");
        Assert.Equal(BackwardMotionVariant.Boundary, shell.BackwardMotion.SelectedVariant);
        Assert.Equal("E05F-BACKWARD-R01/boundary", shell.Menu.Recent[0]);

        // Verify two-line Recent button labels render cleanly in MainMenuView
        var menuView = new MainMenuView { DataContext = shell };
        shell.Menu.Open();
        menuView.Measure(new Size(597, 750));
        menuView.Arrange(new Rect(0, 0, 597, 750));
        menuView.UpdateLayout();

        var recentTexts = FindButtons(menuView).Select(b => b.Content as string).Where(s => s != null).ToList();
        Assert.Contains("Backward motion\nConfig (§6.16)", recentTexts);
        Assert.Contains("Backward motion\nWarning & dry-run", recentTexts);
        Assert.Contains("Backward motion\nUndo & M15 audit", recentTexts);

        // Local handoffs to R07 Execution Flow and R11 Messages send 0 IPC
        shell.Menu.Close();
        shell.BackwardMotion.OpenExecutionFlowCommand.Execute(null);
        Assert.Equal("UI04-EXECUTION-FLOW-R07", shell.Screen);

        Pick("Warning & #BSTEP gate");
        shell.BackwardMotion.OpenMessagesCommand.Execute(null);
        Assert.Equal("UI08-MESSAGES-R11", shell.Screen);

        ipc.Verify(x => x.SendHmiRequestAsync(It.IsAny<string>(), It.IsAny<object>(), It.IsAny<CancellationToken>()), Times.Never);
    });

    private static IEnumerable<Button> FindButtons(DependencyObject root)
    {
        int count = System.Windows.Media.VisualTreeHelper.GetChildrenCount(root);
        for (int i = 0; i < count; i++)
        {
            var child = System.Windows.Media.VisualTreeHelper.GetChild(root, i);
            if (child is Button b) yield return b;
            foreach (var sub in FindButtons(child)) yield return sub;
        }
    }
}
