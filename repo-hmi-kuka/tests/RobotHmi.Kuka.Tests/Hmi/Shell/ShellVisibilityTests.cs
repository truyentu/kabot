using System.IO;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Shell;

public class ShellVisibilityTests
{
    private static HmiShellViewModel Create(Mock<IIpcClientService>? ipc=null)
    {
        var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,
            Path.Combine(Path.GetTempPath(),"shell-visibility-"+Guid.NewGuid().ToString("N")),"a","b");
        return new(new HmiSessionContext((ipc??new Mock<IIpcClientService>()).Object,options,a=>a()),options);
    }

    [Fact] public void FreshStartupShowsNavigatorWithoutOpeningOrSelectingProgram()
    {
        using var shell=Create();
        Assert.Equal("UI03-NAVIGATOR-R05",shell.Screen);
        Assert.Null(shell.Programs.Document);
        Assert.False(shell.Menu.IsOpen);
        Assert.Null(shell.Popup);
        Assert.False(shell.SimToolsOpen);
    }

    [Fact] public void MenuKeyTogglesAndRetainsSubmenuPath()
    {
        using var shell=Create();
        shell.TopbarCommand.Execute("menu");
        shell.Menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(i=>i.Child=="display"));
        shell.TopbarCommand.Execute("menu");
        Assert.False(shell.Menu.IsOpen);
        shell.TopbarCommand.Execute("menu");
        Assert.True(shell.Menu.IsOpen);
        Assert.Equal(new[]{"display"},shell.Menu.Path);
    }

    [Fact] public void ContextNavigationClosesMenuAndPopupWithoutIssuingControllerActions()
    {
        var ipc=new Mock<IIpcClientService>();using var shell=Create(ipc);
        shell.TopbarCommand.Execute("identity");
        shell.NavigateCommand.Execute("UI02-POSITION-R04");
        Assert.Null(shell.Popup);
        shell.TopbarCommand.Execute("menu");
        shell.NavigateCommand.Execute("UI03-NAVIGATOR-R05");
        Assert.False(shell.Menu.IsOpen);
        Assert.Null(shell.Programs.Document);
        Assert.DoesNotContain(ipc.Invocations,i=>i.Method.Name==nameof(IIpcClientService.SendHmiRequestAsync));
    }

    [Fact] public void OptionsCloseReturnsToOriginAcrossTabsAndDoesNotApplyOrSelect()
    {
        var ipc=new Mock<IIpcClientService>();using var shell=Create(ipc);
        shell.TopbarCommand.Execute("override");
        shell.Popovers.RouteCommand.Execute("UI02-JOG-GENERAL-R04");
        Assert.True(shell.HasWorkspaceClose);
        shell.NavigateCommand.Execute("UI02-JOG-KEYS-R04");
        shell.NavigateCommand.Execute("UI02-ACTIVE-FRAMES-R04");
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal("UI03-NAVIGATOR-R05",shell.Screen);
        Assert.False(shell.HasWorkspaceClose);
        Assert.Null(shell.Programs.Document);
        Assert.DoesNotContain(ipc.Invocations,i=>i.Method.Name==nameof(IIpcClientService.SendHmiRequestAsync));
    }

    [Theory]
    [InlineData("UI03-EDITOR-OPEN-R06")]
    [InlineData("UI04-EXECUTION-FLOW-R07")]
    public void RunModeAndPositionCloseRestoreTheirActualOrigin(string origin)
    {
        using var shell=Create();
        shell.NavigateCommand.Execute(origin);
        shell.TopbarCommand.Execute("runmode");
        shell.Popovers.RouteCommand.Execute("UI04-RUNMODE-R07");
        shell.NavigateCommand.Execute("UI02-JOG-KEYS-R04");
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal(origin,shell.Screen);
        shell.NavigateCommand.Execute("UI02-POSITION-R04");
        shell.NavigateCommand.Execute("UI02-JOG-GENERAL-R04");
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal("UI02-POSITION-R04",shell.Screen);
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal(origin,shell.Screen);
    }

    [Fact] public async Task ReopeningToolsDoesNotIssueActionsOrRestoreKeys()
    {
        var ipc=new Mock<IIpcClientService>();using var shell=Create(ipc);
        await shell.SetSimToolsOpenAsync(true);
        await shell.SetSimToolsOpenAsync(false);
        Assert.False(shell.CanStartT1);
        Assert.False(shell.CanHoldStartT1);
        Assert.False(shell.CanJog);
        Assert.False(shell.RunAutCommand.CanExecute(null));
        Assert.True(shell.Programs.StopCommand.CanExecute(null));
        await shell.SetSimToolsOpenAsync(true);
        Assert.False(shell.KeysActive);
        Assert.Equal("UI03-NAVIGATOR-R05",shell.Screen);
        Assert.Null(shell.Programs.Document);
        Assert.DoesNotContain(ipc.Invocations,i=>i.Method.Name==nameof(IIpcClientService.SendHmiRequestAsync));
    }

    [Fact] public void PopupOwnerButtonsRemainStableDuringPeriodicReadback()
    {
        using var shell=Create();
        shell.TopbarCommand.Execute("override");
        var routes=shell.Popovers.Routes;
        shell.Popovers.Refresh();
        Assert.Same(routes,shell.Popovers.Routes);
        shell.Popovers.Open("increment");
        Assert.NotSame(routes,shell.Popovers.Routes);
    }

    [Fact] public void NestedPositionAndOptionsUnwindWithoutReturnLoop()
    {
        using var shell=Create();
        shell.NavigateCommand.Execute("UI02-JOG-GENERAL-R04");
        shell.NavigateCommand.Execute("UI02-POSITION-R04");
        shell.NavigateCommand.Execute("UI02-JOG-KEYS-R04");
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal("UI02-POSITION-R04",shell.Screen);
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal("UI02-JOG-GENERAL-R04",shell.Screen);
        shell.CloseWorkspaceCommand.Execute(null);
        Assert.Equal("UI03-NAVIGATOR-R05",shell.Screen);
    }
}
