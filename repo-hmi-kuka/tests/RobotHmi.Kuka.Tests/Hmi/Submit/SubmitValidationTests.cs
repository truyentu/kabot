using RobotController.UI.Hmi.Submit;

namespace RobotController.Tests.Hmi.Submit;

public class SubmitValidationTests
{
    [Theory]
    [InlineData("rot", "Red")]
    [InlineData("Rot", "Red")]
    [InlineData("red", "Red")]
    [InlineData("Red", "Red")]
    [InlineData("grau", "Gray")]
    [InlineData("Grau", "Gray")]
    [InlineData("gray", "Gray")]
    [InlineData("grey", "Gray")]
    [InlineData("gelb", "Yellow")]
    [InlineData("yellow", "Yellow")]
    [InlineData("grün", "Green")]
    [InlineData("gruen", "Green")]
    [InlineData("green", "Green")]
    public void NormalizeColor_MapsGermanAndEnglishToCanonical(
        string raw, string expected)
    {
        Assert.Equal(expected, SubmitValidation.NormalizeColor(raw));
    }

    [Theory]
    [InlineData(SubmitState.Deselected, false, true, true,
        SubmitIconColor.Gray)]
    [InlineData(SubmitState.Running, false, true, true,
        SubmitIconColor.Green)]
    [InlineData(SubmitState.Error, false, true, true,
        SubmitIconColor.Red)]
    [InlineData(SubmitState.Stopped, false, true, true,
        SubmitIconColor.Yellow)]
    [InlineData(SubmitState.Stopped, true, true, true,
        SubmitIconColor.Red)]
    [InlineData(SubmitState.Deselected, false, false, true,
        SubmitIconColor.Unknown)]
    [InlineData(SubmitState.Running, true, true, false,
        SubmitIconColor.Unknown)]
    public void ComputeIconColor_AllStateAndFreshCombinations(
        SubmitState state, bool hasStarted,
        bool connected, bool fresh,
        SubmitIconColor expected)
    {
        Assert.Equal(expected,
            SubmitValidation.ComputeIconColor(
                state, hasStarted, connected, fresh));
    }

    [Fact]
    public void NormalizeSelectStartLabel_SwapsStartSelect()
    {
        Assert.Equal("Select/Start",
            SubmitValidation.NormalizeSelectStartLabel("Start/Select"));
        Assert.Equal("Select/Start",
            SubmitValidation.NormalizeSelectStartLabel("Select/Start"));
    }

    [Theory]
    [InlineData("SPS", false)]
    [InlineData("sps", false)]
    [InlineData("Sps", false)]
    [InlineData("MyModule", true)]
    [InlineData("Test_1", true)]
    [InlineData("1Bad", false)]
    [InlineData("", false)]
    [InlineData("ABCDEFGHIJKLMNOPQRSTUVWXY", false)]
    public void ValidateSubModuleName_BlocksReservedAndInvalid(
        string name, bool expectOk)
    {
        var result = SubmitValidation.ValidateSubModuleName(
            name, []);
        Assert.Equal(expectOk, result.Ok);
    }

    [Fact]
    public void ValidateSubModuleName_BlocksCaseInsensitiveDuplicate()
    {
        var result = SubmitValidation.ValidateSubModuleName(
            "MyMod", ["MYMOD"]);
        Assert.False(result.Ok);
        Assert.Contains("case-insensitive", result.Error);
    }

    [Theory]
    [InlineData("Expert", "T1", true, true, true)]
    [InlineData("Expert", "T2", true, true, true)]
    [InlineData("Operator", "T1", true, true, false)]
    [InlineData("Expert", "AUT", true, true, false)]
    [InlineData("Expert", "T1", false, true, false)]
    [InlineData("Expert", "T1", true, false, false)]
    public void CheckExpertTestPermission_GatesCorrectly(
        string role, string mode,
        bool connected, bool fresh, bool expectOk)
    {
        var result = SubmitValidation.CheckExpertTestPermission(
            role, mode, connected, fresh);
        Assert.Equal(expectOk, result.Ok);
    }

    [Fact]
    public void GenerateTemplate_ModuleHasFullSkeleton()
    {
        var source = SubmitValidation.GenerateTemplate("Module");
        Assert.Contains("DEF SPS()", source);
        Assert.Contains(";FOLD USER INIT", source);
        Assert.Contains(";FOLD USER PLC", source);
        Assert.Contains("LOOP", source);
        Assert.Contains("ENDLOOP", source);
        Assert.Contains("END", source);
    }

    [Fact]
    public void GenerateTemplate_ExpertSubmitHasBareDef()
    {
        var source = SubmitValidation.GenerateTemplate(
            "Expert Submit", "MyProg");
        Assert.Equal("DEF MyProg()\nEND\n", source);
    }

    [Fact]
    public void ValidateProtectedFolds_CleanSourcePasses()
    {
        var source = SubmitValidation.InjectUserSections(
            "$FLAG[1] = FALSE", "$OUT[20] = $IN[20]");
        var result = SubmitValidation.ValidateProtectedFolds(source);
        Assert.True(result.Ok);
    }

    [Theory]
    [InlineData("PTP P1")]
    [InlineData("LIN P2")]
    [InlineData("CIRC P3,P4")]
    [InlineData("SPLINE WITH")]
    [InlineData("BRAKE F")]
    [InlineData("TRIGGER WHEN DISTANCE")]
    [InlineData("RESUME")]
    [InlineData("HALT")]
    public void ValidateProtectedFolds_ForbiddenPatternsRejected(
        string forbidden)
    {
        var source = SubmitValidation.InjectUserSections(
            forbidden, "");
        var result = SubmitValidation.ValidateProtectedFolds(source);
        Assert.False(result.Ok);
        Assert.Contains("forbidden", result.Error,
            StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void ValidateProtectedFolds_OvProBlockedInT1()
    {
        var source = SubmitValidation.InjectUserSections(
            "$OV_PRO = 50", "");
        var result = SubmitValidation.ValidateProtectedFolds(
            source, "T1");
        Assert.False(result.Ok);
        Assert.Contains("$OV_PRO", result.Error);
    }

    [Fact]
    public void ValidateProtectedFolds_OvProAllowedInAut()
    {
        var source = SubmitValidation.InjectUserSections(
            "$OV_PRO = 50", "");
        var result = SubmitValidation.ValidateProtectedFolds(
            source, "AUT");
        Assert.True(result.Ok);
    }

    [Fact]
    public void ValidateProtectedFolds_ModifiedSkeletonRejected()
    {
        // Tamper with protected skeleton outside user folds
        var source = SubmitValidation.InjectUserSections("", "");
        source = source.Replace(
            "LOOP", "LOOP ; modified");
        var result = SubmitValidation.ValidateProtectedFolds(source);
        Assert.False(result.Ok);
        Assert.Contains("protected skeleton", result.Error);
    }

    [Fact]
    public void NormalizeNewlines_ConvertsAllToLf()
    {
        Assert.Equal("a\nb\nc",
            SubmitValidation.NormalizeNewlines("a\r\nb\rc"));
    }

    [Fact]
    public void InjectUserSections_EmptyBodiesProduceCleanSkeleton()
    {
        var source = SubmitValidation.InjectUserSections("", "");
        Assert.Contains("DEF SPS()", source);
        Assert.Contains(";FOLD USER INIT", source);
        Assert.Contains(";FOLD USER PLC", source);
        Assert.DoesNotContain("PTP", source);
    }

    [Fact]
    public void SubmitTemplates_DefaultsToModule()
    {
        Assert.Equal("Module", SubmitValidation.SubmitTemplates[0]);
        Assert.Equal(3, SubmitValidation.SubmitTemplates.Length);
        Assert.Contains("Submit", SubmitValidation.SubmitTemplates);
        Assert.Contains("Expert Submit",
            SubmitValidation.SubmitTemplates);
    }
}
