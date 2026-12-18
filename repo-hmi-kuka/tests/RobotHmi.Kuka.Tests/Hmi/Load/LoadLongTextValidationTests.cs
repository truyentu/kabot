using RobotController.UI.Hmi.Load;

namespace RobotController.Tests.Hmi.Load;

public class LoadLongTextValidationTests
{
    [Fact]
    public void ValidPayloadInputsParseWithoutClampingAndSeparateAbcFromTcp()
    {
        var errs = LoadLongTextValidation.ValidateLoadInputs(
            "2.50", "0.00", "-12.5", "90.00",
            "5.0", "15.0", "-3.5",
            "0.012", "0.018", "0.006",
            out var parsed);
        Assert.Empty(errs);
        Assert.NotNull(parsed);
        Assert.Equal(2.50, parsed!.MassKg, 6);
        Assert.Equal(-12.5, parsed.CogYMm, 6);
        Assert.Equal(15.0, parsed.InertiaBDeg, 6);
        Assert.Equal(0.012, parsed.InertiaJxKgm2, 6);
    }

    [Theory]
    [InlineData("-1.5", "0", "0", "0", "0", "0", "0", "0.01", "0.01", "0.01", "M")]
    [InlineData("2.5", "0", "0", "0", "0", "0", "0", "-0.01", "0.01", "0.01", "JX")]
    [InlineData("NaN", "0", "0", "0", "0", "0", "0", "0.01", "0.01", "0.01", "M")]
    [InlineData("—", "0", "0", "0", "0", "0", "0", "0.01", "0.01", "0.01", "M")]
    [InlineData("2.5", "0", "0", "0", "abc", "0", "0", "0.01", "0.01", "0.01", "A")]
    public void NegativeNonFiniteAndUnsetDashInputsAreRejectedWithoutClamping(
        string m, string x, string y, string z, string a, string b, string c,
        string jx, string jy, string jz, string expectedField)
    {
        var errs = LoadLongTextValidation.ValidateLoadInputs(m, x, y, z, a, b, c, jx, jy, jz, out var parsed);
        Assert.Null(parsed);
        Assert.Contains(errs, e => e.Field == expectedField);
    }

    [Theory]
    [InlineData("my_testfile", true)]
    [InlineData("line2-labels_01", true)]
    [InlineData("../escape", false)]
    [InlineData("sub/file", false)]
    [InlineData("a\\b", false)]
    [InlineData("foo.csv", false)]
    [InlineData("foo.de", false)]
    [InlineData("", false)]
    public void SandboxFileNameGuardMatchesCoreRules(string name, bool valid)
    {
        var err = LoadLongTextValidation.ValidateFileName(name);
        Assert.Equal(valid, string.IsNullOrEmpty(err));
    }

    [Fact]
    public void DeriveFullFileNameAppendsLanguageAndFormat()
    {
        Assert.Equal("exchange/my_testfile.de.csv", LoadLongTextValidation.DeriveFullFileName("my_testfile", "de", "csv"));
        Assert.Equal("exchange/full_bundle.all.txt", LoadLongTextValidation.DeriveFullFileName("full_bundle", "all", "txt"));
    }
}
