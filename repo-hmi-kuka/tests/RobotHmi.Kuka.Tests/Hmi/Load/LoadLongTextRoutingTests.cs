using System.IO;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Load;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Load;

public class LoadLongTextRoutingTests
{
    [Theory]
    [InlineData(new[] { "startup", "calibrate", "calibrate-tool" }, "Payload data", "payload", LoadLongTextVariant.Payload, "E05D2-LOAD-R01/payload")]
    [InlineData(new[] { "startup", "calibrate" }, "Supplementary load data", "supplementary", LoadLongTextVariant.Supplementary, "E05D2-LOAD-R01/supplementary")]
    [InlineData(new[] { "startup", "service" }, "Long texts", "long-texts", LoadLongTextVariant.LongTexts, "E05D2-LOAD-R01/long-texts")]
    public void MenuEntriesRouteToSingleOwnerWithZeroIpcAndDistinctRecent(
        string[] branchPath, string leafLabel, string expectedSelection, LoadLongTextVariant expectedVariant, string expectedRecent)
    {
        var ipc = new Mock<IIpcClientService>();
        var options = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b");
        using var session = new HmiSessionContext(ipc.Object, options, a => a());
        using var shell = new HmiShellViewModel(session, options);

        shell.Menu.Open();
        string parent = "root";
        foreach (var child in branchPath)
        {
            Assert.True(shell.Menu.Choose(parent, MainMenuModel.Tree[parent].Items.Single(i => i.Child == child)));
            parent = child;
        }
        Assert.True(shell.Menu.Choose(parent, MainMenuModel.Tree[parent].Items.Single(i => i.Label == leafLabel)));

        Assert.Equal("E05D2-LOAD-R01", shell.Screen);
        Assert.Equal(expectedSelection, shell.Router.Current!.SelectionId);
        Assert.Equal(expectedVariant, shell.LoadLongText.SelectedVariant);
        Assert.Contains(expectedRecent, shell.Router.Recent);
        Assert.False(shell.StartSurfaceClear);

        // Disabled Load data determination stays capability-locked
        var detItem = MainMenuModel.Tree["service"].Items.Single(i => i.Label == "Load data determination");
        Assert.Null(detItem.Route);
        Assert.False(shell.Menu.IsEnabled(detItem));

        ipc.Verify(x => x.SendHmiRequestAsync(It.IsAny<string>(), It.IsAny<object>(), It.IsAny<CancellationToken>()), Times.Never);
    }

    [Fact]
    public void RecentLabelsCoverAllThreeE05D2Variants()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        var menuView = File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Shell/MainMenuView.xaml.cs"));

        Assert.Contains("\"E05D2-LOAD-R01/payload\"=>\"Calibrate Tool\\nPayload data\"", menuView);
        Assert.Contains("\"E05D2-LOAD-R01/supplementary\"=>\"Calibrate\\nSupplementary load\"", menuView);
        Assert.Contains("\"E05D2-LOAD-R01/long-texts\"=>\"Service\\nLong texts\"", menuView);
    }
}
