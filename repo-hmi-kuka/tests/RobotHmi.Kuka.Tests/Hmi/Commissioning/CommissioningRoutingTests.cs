using System.IO;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Commissioning;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Commissioning;

public class CommissioningRoutingTests
{
    [Theory]
    [InlineData("service", "Software limit switch", "limits", CommissioningVariant.Limits)]
    [InlineData("master", "Mastering & EMD", "mastering", CommissioningVariant.Mastering)]
    [InlineData("master", "Reference ($MAMES)", "reference", CommissioningVariant.Reference)]
    [InlineData("master", "Unmaster", "unmaster", CommissioningVariant.Unmaster)]
    public void StartupMenusRouteToCommissioningVariantsWithZeroIpcAndPreserveMaintenance(
        string parentId, string itemLabel, string selectionId, CommissioningVariant expectedVariant)
    {
        var ipc = new Mock<IIpcClientService>();
        var options = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b");
        using var session = new HmiSessionContext(ipc.Object, options, a => a());
        using var shell = new HmiShellViewModel(session, options);

        // Maintenance handbook stays index 0 under Service
        Assert.Equal("Maintenance handbook", MainMenuModel.Tree["service"].Items[0].Label);

        shell.Menu.Open();
        Assert.True(shell.Menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == "startup")));
        Assert.True(shell.Menu.Choose("startup", MainMenuModel.Tree["startup"].Items.Single(i => i.Child == parentId)));
        Assert.True(shell.Menu.Choose(parentId, MainMenuModel.Tree[parentId].Items.Single(i => i.Label == itemLabel)));

        Assert.Equal("E05C-COMMISSIONING-R01", shell.Screen);
        Assert.Equal(selectionId, shell.Router.Current!.SelectionId);
        Assert.Equal(expectedVariant, shell.Commissioning.SelectedVariant);
        Assert.Contains($"E05C-COMMISSIONING-R01/{selectionId}", shell.Router.Recent);

        // Opening and switching variants sends ZERO IPC commands
        shell.Commissioning.SelectedVariant = CommissioningVariant.Limits;
        shell.Commissioning.SelectedVariant = CommissioningVariant.Mastering;
        ipc.Verify(x => x.SendHmiRequestAsync(It.IsAny<string>(), It.IsAny<object>(), It.IsAny<CancellationToken>()), Times.Never);
    }
}
