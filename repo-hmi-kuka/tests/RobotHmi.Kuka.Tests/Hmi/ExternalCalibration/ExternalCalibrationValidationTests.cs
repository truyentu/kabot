using RobotController.UI.Hmi.ExternalCalibration;

namespace RobotController.Tests.Hmi.ExternalCalibration;

public class ExternalCalibrationValidationTests
{
    [Fact]
    public void NumericPoseRejectsOutOfBoundsWithoutClamping()
    {
        var ok = ExternalCalibrationValidation.ValidatePoseInputs(
            "Pedestal Torch",
            ["812.4", "-164.25", "428.8", "90.0", "-12.5", "4.2"],
            requireName: true,
            out var pose);
        Assert.Empty(ok);
        Assert.Equal(812.4, pose[0], 3);
        Assert.Equal(4.2, pose[5], 3);

        var bad = ExternalCalibrationValidation.ValidatePoseInputs(
            "Pedestal Torch",
            ["15000.0", "0", "400", "420.0", "0", "0"],
            requireName: true,
            out _);
        Assert.Contains(bad, e => e.Field == "pose_xyz");
        Assert.Contains(bad, e => e.Field == "pose_abc");
    }

    [Fact]
    public void ReferencePinRejectsOnAxisZeroRadialOffset()
    {
        var badOnAxis = ExternalCalibrationValidation.ValidatePinInputs("0.0", "2.0", "120.0", out _);
        Assert.NotEmpty(badOnAxis);

        var okOffAxis = ExternalCalibrationValidation.ValidatePinInputs("250.0", "10.0", "120.0", out var pin);
        Assert.Empty(okOffAxis);
        Assert.Equal(250.0, pin[0], 3);
    }

    [Fact]
    public void CadMatrixRejectsCoincidentOrCollinearPoints()
    {
        var collinear = ExternalCalibrationValidation.ValidateCadMatrix(
        [
            ["0", "0", "0"],
            ["100", "0", "0"],
            ["200", "0", "0"],
            ["300", "0", "0"]
        ], out _);
        Assert.NotEmpty(collinear);

        var valid = ExternalCalibrationValidation.ValidateCadMatrix(
        [
            ["0", "0", "0"],
            ["150", "0", "0"],
            ["150", "180", "0"],
            ["40", "180", "95"]
        ], out var pts);
        Assert.Empty(valid);
        Assert.Equal(4, pts.Length);
    }
}
