using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldDialectTests
{
    [Fact]
    public void BaseDraftHasApproachWeldAndRetreatWithoutArcCalls()
    {
        var source = WeldDialectCodec.RenderSource(new WeldSeamDraft(false, false, 1, 20));
        Assert.Contains("DEF Seam1()", source);
        Assert.Contains("$TOOL = TOOL_DATA[1]", source);
        Assert.Contains("$BASE = BASE_DATA[1]", source);
        Assert.Contains("$VEL.CP = 0.05", source);
        Assert.Contains("$VEL.CP = 0.02", source);
        Assert.DoesNotContain("ArcStart", source);
        Assert.DoesNotContain("ArcEnd", source);
        Assert.DoesNotContain("MOVL", source);
        Assert.DoesNotContain("MOVJ", source);
        Assert.DoesNotContain("ARC ON", source);
        Assert.DoesNotContain("ARC OFF", source);
        Assert.DoesNotContain("WDAT", source);
        Assert.DoesNotContain("CPDAT", source);
    }

    [Fact]
    public void ConfirmingArcStartAndRepeatedEditReplacesSingleSeamCallWithoutDuplicates()
    {
        var first = WeldDialectCodec.RenderSource(new WeldSeamDraft(true, true, 1, 20));
        var second = WeldDialectCodec.RenderSource(new WeldSeamDraft(true, true, 2, 15));
        var lines = second.Split('\n');
        Assert.Single(lines, l => l.StartsWith("ArcStart(", StringComparison.Ordinal));
        Assert.Contains("ArcStart(Job_ID:=2)", second);
        Assert.Contains("$VEL.CP = 0.015", second);
        Assert.Equal(2, lines.Count(l => l == "$VEL.CP = 0.05"));
        Assert.Single(lines, l => l == "ArcEnd");
        Assert.NotEqual(first, second);
    }

    [Fact]
    public void InstructionLineLookupFindsOneBasedLinesAccurately()
    {
        var source = WeldDialectCodec.RenderSource(new WeldSeamDraft(true, true, 1, 20));
        Assert.Equal(5, WeldDialectCodec.FindLine(source, "LIN P1"));
        Assert.Equal(6, WeldDialectCodec.FindLine(source, "ArcStart("));
        Assert.Equal(8, WeldDialectCodec.FindLine(source, "LIN P2"));
        Assert.Equal(9, WeldDialectCodec.FindLine(source, "ArcEnd"));
        Assert.Equal(11, WeldDialectCodec.FindLine(source, "LIN P3"));
        Assert.Equal(12, WeldDialectCodec.FindLine(source, "END"));
        Assert.Equal(6, WeldDialectCodec.FindLine(source.Replace("\n", "\r\n"), "ArcStart("));
        Assert.Equal(0, WeldDialectCodec.FindLine(source, "NON_EXISTENT"));
    }
}
