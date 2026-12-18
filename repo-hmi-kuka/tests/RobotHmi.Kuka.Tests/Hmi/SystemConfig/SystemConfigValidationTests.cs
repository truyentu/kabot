using RobotController.UI.Hmi.SystemConfig;

namespace RobotController.Tests.Hmi.SystemConfig;

public class SystemConfigValidationTests
{
    [Fact]
    public void VariablePathGrammar_EnforcesSysvarAndTwoSegmentR1WithoutFoldersOrExtensions()
    {
        Assert.Equal("", SystemConfigValidation.ValidateVariablePath("$OV_PRO"));
        Assert.Equal("", SystemConfigValidation.ValidateVariablePath("$VEL.CP"));
        Assert.Equal("", SystemConfigValidation.ValidateVariablePath("$ECO_LEVEL"));
        Assert.Equal("", SystemConfigValidation.ValidateVariablePath("/R1/WELD_01/seam_cnt"));

        Assert.NotEqual("", SystemConfigValidation.ValidateVariablePath("/R1/Folder/WELD_01/seam_cnt"));
        Assert.NotEqual("", SystemConfigValidation.ValidateVariablePath("/R1/WELD_01.src/seam_cnt"));
        Assert.NotEqual("", SystemConfigValidation.ValidateVariablePath("/R1/WELD_01.dat/seam_cnt"));
        Assert.NotEqual("", SystemConfigValidation.ValidateVariablePath("$VEL_AXIS[1]"));
    }

    [Fact]
    public void NetworkValidation_FlagsNonContiguousMaskAndReservedEtherCatCollisionWithoutClamping()
    {
        Assert.True(SystemConfigValidation.TryParseIpv4("255.255.240.0", out var m240));
        Assert.True(SystemConfigValidation.IsContiguousSubnetMask(m240, out var p20));
        Assert.Equal(20, p20);

        Assert.True(SystemConfigValidation.TryParseIpv4("255.255.208.0", out var m208));
        Assert.False(SystemConfigValidation.IsContiguousSubnetMask(m208, out _));

        // Variant 04: 10.10.0.42 + 255.255.208.0 triggers BOTH subnet_mask error AND nic_ecat collision
        var errs = SystemConfigValidation.ValidateNetworkDraft(
            "nic_hmi", "FIXED",
            ["10", "10", "0", "42"],
            ["255", "255", "208", "0"],
            ["0", "0", "0", "0"],
            ["0", "0", "0", "0"],
            out var parsed,
            out var colliding);

        Assert.Null(parsed);
        Assert.Contains(errs, e => e.Field == "subnet_mask");
        Assert.Contains(errs, e => e.Field == "ip");
        Assert.Contains("nic_ecat", colliding);

        // Valid Fixed IP with 0.0.0.0 DNS (PDF 157 admissible)
        var okErrs = SystemConfigValidation.ValidateNetworkDraft(
            "nic_hmi", "FIXED",
            ["10", "20", "30", "15"],
            ["255", "255", "255", "0"],
            ["10", "20", "30", "1"],
            ["0", "0", "0", "0"],
            out var okParsed,
            out var okColliding);

        Assert.Empty(okErrs);
        Assert.Empty(okColliding);
        Assert.NotNull(okParsed);
        Assert.Equal("10.20.30.15", okParsed!.Ip);
    }
}
