using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.SystemConfig;

namespace RobotController.Tests.Hmi.SystemConfig;

public class SystemConfigRoutingTests
{
    [Theory]
    [InlineData("display", "Variable", "E05E-SYSTEM-R01/variables")]
    [InlineData("startup", "Network configuration", "E05E-SYSTEM-R01/network")]
    [InlineData("configuration", "Safety configuration", "E05E-SYSTEM-R01/safety")]
    [InlineData("misc", "ECO / Auth status", "E05E-SYSTEM-R01/eco-auth")]
    public void MenuLeavesRouteToSingleOwnerWithDistinctRecentEntriesAndDisabledIoDrivers(string column, string label, string expectedRecent)
    {
        var catalog = new HmiRouteCatalog();
        var router = new HmiRouter(catalog, HmiShellViewModel.ImplementedScreens);
        var menu = new MainMenuModel(router);
        menu.Open();

        if (column == "misc")
        {
            Assert.True(menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == "configuration")));
            Assert.True(menu.Choose("configuration", MainMenuModel.Tree["configuration"].Items.Single(i => i.Child == "misc")));
        }
        else
        {
            Assert.True(menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == column)));
        }

        var item = Assert.Single(MainMenuModel.Tree[column].Items, i => i.Label == label);
        Assert.True(menu.Choose(column, item));
        Assert.Equal("E05E-SYSTEM-R01", router.Current!.ScreenId);
        Assert.Equal(expectedRecent, router.Recent[0]);

        // Configuration -> Inputs/outputs -> I/O drivers remains capability-locked disabled
        var ioDrivers = Assert.Single(MainMenuModel.Tree["config-io"].Items, i => i.Label == "I/O drivers");
        Assert.False(menu.IsEnabled(ioDrivers));
    }

    [Fact]
    public void OpenPageMapsSelectionIdsAndLocalAuthDiagHandoffsSendZeroIpc()
    {
        using var f = new SystemConfigFixture();
        string? navTarget = null;
        f.Vm.NavigationRequested += id => navTarget = id;

        f.Vm.OpenPage("variables");
        Assert.Equal(SystemConfigVariant.Variables, f.Vm.SelectedVariant);

        f.Vm.OpenPage("network");
        Assert.Equal(SystemConfigVariant.Network, f.Vm.SelectedVariant);

        f.Vm.OpenPage("safety");
        Assert.Equal(SystemConfigVariant.Safety, f.Vm.SelectedVariant);
        f.Vm.OpenR11DiagnosticsCommand.Execute(null);
        Assert.Equal("UI08-DIAGNOSTICS-R11", navTarget);

        f.Vm.OpenPage("eco-auth");
        Assert.Equal(SystemConfigVariant.EcoAuth, f.Vm.SelectedVariant);
        f.Vm.OpenUsersGroupCommand.Execute(null);
        Assert.Equal("UI08-USERS-R12", navTarget);
        Assert.Empty(f.Requests);
    }
}
