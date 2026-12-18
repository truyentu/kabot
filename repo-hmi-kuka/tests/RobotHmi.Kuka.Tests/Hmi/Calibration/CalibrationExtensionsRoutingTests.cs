using System.IO;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Calibration;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Calibration;

public class CalibrationExtensionsRoutingTests
{
    [Theory]
    [InlineData(new[] { "startup", "calibrate" }, "Tolerances", "E05D1-CALIBRATION-R01", "tolerances", CalibrationExtVariant.Tolerances, "E05D1-CALIBRATION-R01/tolerances")]
    [InlineData(new[] { "startup", "calibrate", "calibrate-tool" }, "ABC World", "UI05-ABC-WORLD-R08", "tool", CalibrationExtVariant.AbcWorld, "UI05-ABC-WORLD-R08/tool")]
    [InlineData(new[] { "startup", "calibrate", "calibrate-tool" }, "ABC 2-point", "E05D1-CALIBRATION-R01", "abc-2point", CalibrationExtVariant.Abc2Point, "E05D1-CALIBRATION-R01/abc-2point")]
    [InlineData(new[] { "startup", "calibrate", "calibrate-tool" }, "XYZ Reference", "E05D1-CALIBRATION-R01", "xyz-reference", CalibrationExtVariant.XyzReference, "E05D1-CALIBRATION-R01/xyz-reference")]
    [InlineData(new[] { "startup", "calibrate", "calibrate-base" }, "Indirect", "E05D1-CALIBRATION-R01", "base-indirect", CalibrationExtVariant.BaseIndirect, "E05D1-CALIBRATION-R01/base-indirect")]
    public void CalibrateMenuEntriesRouteToSingleOwnerWithZeroIpcAndDistinctRecent(
        string[] branchPath, string leafLabel, string expectedScreen, string expectedSelection,
        CalibrationExtVariant expectedVariant, string expectedRecent)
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

        Assert.Equal(expectedScreen, shell.Screen);
        Assert.Equal(expectedSelection, shell.Router.Current!.SelectionId);
        Assert.Equal(expectedVariant, shell.CalibrationExtensions.SelectedVariant);
        Assert.Contains(expectedRecent, shell.Router.Recent);
        Assert.False(shell.StartSurfaceClear);

        // Switching variants locally sends zero IPC
        shell.CalibrationExtensions.SelectedVariant = CalibrationExtVariant.Tolerances;
        shell.CalibrationExtensions.SelectedVariant = CalibrationExtVariant.BaseIndirect;
        ipc.Verify(x => x.SendHmiRequestAsync(It.IsAny<string>(), It.IsAny<object>(), It.IsAny<CancellationToken>()), Times.Never);
    }

    [Fact]
    public void RecentLabelsCoverAllFiveCalibrationRoutesIncludingAbcWorldWithoutUi05FallbackOverwrite()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        var menuView = File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Shell/MainMenuView.xaml.cs"));

        Assert.Contains("\"E05D1-CALIBRATION-R01/tolerances\"=>\"Calibrate\\nTolerances\"", menuView);
        Assert.Contains("\"UI05-ABC-WORLD-R08/tool\"=>\"Calibrate Tool\\nABC World\"", menuView);
        Assert.Contains("\"E05D1-CALIBRATION-R01/abc-2point\"=>\"Calibrate Tool\\nABC 2-point\"", menuView);
        Assert.Contains("\"E05D1-CALIBRATION-R01/xyz-reference\"=>\"Calibrate Tool\\nXYZ Reference\"", menuView);
        Assert.Contains("\"E05D1-CALIBRATION-R01/base-indirect\"=>\"Calibrate Base\\nIndirect\"", menuView);
        Assert.Contains("!route.StartsWith(\"UI05-ABC-WORLD-R08\"", menuView);
    }
}
