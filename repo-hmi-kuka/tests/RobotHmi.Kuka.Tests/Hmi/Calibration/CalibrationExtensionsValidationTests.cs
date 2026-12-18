using RobotController.UI.Hmi.Calibration;

namespace RobotController.Tests.Hmi.Calibration;

public class CalibrationExtensionsValidationTests
{
    [Fact]
    public void DefaultsAndBoundaryValuesPassWithoutErrors()
    {
        var def = CalibrationExtensionsValidation.DefaultTolerances();
        Assert.Equal(8.0, def.MinToolDistanceMm);
        Assert.Equal(50.0, def.MinBaseDistanceMm);
        Assert.Equal(2.5, def.MinAngleDeg);
        Assert.Equal(5.0, def.MaxErrorMm);

        var errs0 = CalibrationExtensionsValidation.ValidateTolerances("0", "0", "0", "0", out var v0);
        Assert.Empty(errs0);
        Assert.NotNull(v0);
        Assert.Equal(0.0, v0!.MinToolDistanceMm);

        var errsMax = CalibrationExtensionsValidation.ValidateTolerances("200", "200", "360", "200", out var vMax);
        Assert.Empty(errsMax);
        Assert.NotNull(vMax);
        Assert.Equal(360.0, vMax!.MinAngleDeg);
    }

    [Theory]
    [InlineData("-0.01", "50", "2.5", "5", "Minimum Distance (TOOL)")]
    [InlineData("200.01", "50", "2.5", "5", "Minimum Distance (TOOL)")]
    [InlineData("8", "205", "2.5", "5", "Minimum Distance (BASE)")]
    [InlineData("8", "50", "360.1", "5", "Minimum Angle")]
    [InlineData("8", "50", "-1", "5", "Minimum Angle")]
    [InlineData("8", "50", "2.5", "201", "Maximum error")]
    [InlineData("NaN", "50", "2.5", "5", "Minimum Distance (TOOL)")]
    [InlineData("Infinity", "50", "2.5", "5", "Minimum Distance (TOOL)")]
    [InlineData("", "50", "2.5", "5", "Minimum Distance (TOOL)")]
    public void OutOfRangeAndNonFiniteInputsFailWithoutClamping(string tool, string baseDist, string angle, string maxErr, string expectedField)
    {
        var errs = CalibrationExtensionsValidation.ValidateTolerances(tool, baseDist, angle, maxErr, out var parsed);
        Assert.Null(parsed);
        Assert.Contains(errs, e => e.Field == expectedField);
    }
}
