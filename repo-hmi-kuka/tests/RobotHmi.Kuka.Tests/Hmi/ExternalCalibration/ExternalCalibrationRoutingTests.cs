using RobotController.UI.Hmi.ExternalCalibration;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.ExternalCalibration;

public class ExternalCalibrationRoutingTests
{
    [Theory]
    [InlineData("fixed-tcp", ExternalCalibVariant.FixedAndWorkpiece, "Calibrate Fixed\nTool (5D/6D)")]
    [InlineData("fixed-numeric", ExternalCalibVariant.FixedAndWorkpiece, "Calibrate Fixed\nNumeric (WORLD)")]
    [InlineData("workpiece-direct", ExternalCalibVariant.FixedAndWorkpiece, "Calibrate WP\nDirect (3-point)")]
    [InlineData("workpiece-indirect", ExternalCalibVariant.FixedAndWorkpiece, "Calibrate WP\nIndirect (4-CAD)")]
    [InlineData("ext-root", ExternalCalibVariant.ExternalKinematics, "Ext. Kinematic\nRoot (4-pin)")]
    [InlineData("ext-offset", ExternalCalibVariant.ExternalKinematics, "Ext. Kinematic\nOffset (3-point)")]
    [InlineData("ext-tool", ExternalCalibVariant.ExternalKinematics, "Calibrate Fixed\nExt. kin. offset")]
    [InlineData("ext-tool-numeric", ExternalCalibVariant.ExternalKinematics, "Calibrate Fixed\nExt. tool numeric")]
    [InlineData("linear-unit", ExternalCalibVariant.LinearUnit, "Ext. Kinematic\nLinear ($ETx_TFLA3)")]
    [InlineData("linear-numeric", ExternalCalibVariant.LinearUnit, "Ext. Kinematic\nLinear (numeric)")]
    [InlineData("tool-direction", ExternalCalibVariant.DirectionAndPolicy, "Calibrate\nTool direction (#X)")]
    public void SubRoutesMapToSingleOwnerAndPreserveDistinctRecentEntries(
        string selection,
        ExternalCalibVariant expectedTab,
        string _)
    {
        using var f = new ExternalCalibrationFixture();
        var router = new HmiRouter(new(), HmiShellViewModel.ImplementedScreens);

        Assert.True(router.Navigate(new("E05D3-EXTCALIB-R01/" + selection)));
        Assert.Equal("E05D3-EXTCALIB-R01", router.Current!.ScreenId);
        Assert.Equal(selection, router.Current.SelectionId);
        Assert.Equal("E05D3-EXTCALIB-R01/" + selection, router.Recent[0]);

        f.Vm.OpenPage(selection);
        Assert.Equal(expectedTab, f.Vm.SelectedVariant);
    }

    [Fact]
    public void MainMenuCalibrateTreeContainsFixedToolWorkpieceExternalAndToolDirectionWithinSevenRowLimit()
    {
        var calItems = MainMenuModel.Tree["calibrate"].Items;
        Assert.Equal(7, calItems.Count);
        Assert.Contains(calItems, i => i.Child == "calibrate-fixed" && i.Label == "Fixed tool");
        Assert.Contains(calItems, i => i.Route == "E05D3-EXTCALIB-R01/tool-direction");

        var fixedItems = MainMenuModel.Tree["calibrate-fixed"].Items;
        Assert.Contains(fixedItems, i => i.Child == "calibrate-fixed-wp" && i.Label == "Workpiece");
        Assert.Contains(fixedItems, i => i.Route == "E05D3-EXTCALIB-R01/ext-tool");

        var wpItems = MainMenuModel.Tree["calibrate-fixed-wp"].Items;
        Assert.Equal(2, wpItems.Count);

        var extItems = MainMenuModel.Tree["calibrate-external"].Items;
        Assert.Contains(extItems, i => i.Route == "E05D3-EXTCALIB-R01/ext-root");
        Assert.Contains(extItems, i => i.Route == "UI06-ROOT-R09");
        Assert.Contains(extItems, i => i.Route == "E05D3-EXTCALIB-R01/ext-offset");
        Assert.Contains(extItems, i => i.Route == "UI06-OFFSET-R09");
        Assert.Contains(extItems, i => i.Route == "E05D3-EXTCALIB-R01/linear-unit");
        Assert.Contains(extItems, i => i.Route == "E05D3-EXTCALIB-R01/linear-numeric");
    }
}
