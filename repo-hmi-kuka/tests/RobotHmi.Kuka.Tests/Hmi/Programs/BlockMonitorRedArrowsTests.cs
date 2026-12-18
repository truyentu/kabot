using RobotController.UI.Hmi.Backward;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Programs;

public class BlockMonitorRedArrowsTests
{
    [Fact]
    public void ResolvePointerVisual_DistinguishesBlueForwardAndFourRedBackwardArrowsFigs8_7To8_10()
    {
        var fwdApp = HmiCodeEditor.ResolvePointerVisual("Approaching point");
        var fwdRch = HmiCodeEditor.ResolvePointerVisual("Point reached");
        Assert.Equal("#177DCC", fwdApp.FillHex);
        Assert.Equal("#177DCC", fwdRch.FillHex);
        Assert.Null(fwdApp.ExtraShapeData);
        Assert.NotEqual(fwdApp.PathData, fwdRch.PathData);

        var bwdApp = HmiCodeEditor.ResolvePointerVisual("BWD_APPROACHING");
        var bwdRch = HmiCodeEditor.ResolvePointerVisual("BWD_REACHED");
        var bwdAuxApp = HmiCodeEditor.ResolvePointerVisual("BWD_AUX_APPROACHING");
        var bwdAuxRch = HmiCodeEditor.ResolvePointerVisual("BWD_AUX_REACHED");

        Assert.Equal("#E0160D", bwdApp.FillHex);
        Assert.Equal("#E0160D", bwdRch.FillHex);
        Assert.Equal("#E0160D", bwdAuxApp.FillHex);
        Assert.Equal("#E0160D", bwdAuxRch.FillHex);

        // Fig. 8-7 L-up vs Fig. 8-8 straight-right have distinct main paths and no extra dot/bar
        Assert.NotEqual(bwdApp.PathData, bwdRch.PathData);
        Assert.Null(bwdApp.ExtraShapeData);
        Assert.Null(bwdRch.ExtraShapeData);

        // Fig. 8-9 aux approaching has square dot; Fig. 8-10 aux reached has vertical tip bar
        Assert.NotNull(bwdAuxApp.ExtraShapeData);
        Assert.NotNull(bwdAuxRch.ExtraShapeData);
        Assert.NotEqual(bwdAuxApp.ExtraShapeData, bwdAuxRch.ExtraShapeData);
    }

    [Fact]
    public void ComputeV836SysVars_ReturnsAllSevenCompatibilityVariablesWithCorrectBitmap()
    {
        var rows = BackwardSysVarRow.ComputeV836(enable: true, movements: 30, backwardWarning: false);
        Assert.Equal(7, rows.Count);
        Assert.Contains(rows, r => r.Name == "$BWD_INFO" && r.ValueContract.StartsWith("0x079", StringComparison.Ordinal));
        Assert.Contains(rows, r => r.Name == "$BWDSTART");
        Assert.Contains(rows, r => r.Name == "$VW_BACKWARD" && r.ValueContract == "TRUE");
        Assert.Contains(rows, r => r.Name == "$VW_CYCFLAG");
        Assert.Contains(rows, r => r.Name == "$VW_MOVEMENT" && r.ValueContract == "30");
        Assert.Contains(rows, r => r.Name == "$VW_RETRACE_AMF");
        Assert.Contains(rows, r => r.Name == "$LOAD_BWINI");
    }
}
