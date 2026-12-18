using RobotController.UI.Hmi.Support;

namespace RobotController.Tests.Hmi.Support;

public class SupportBundleValidationTests
{
    [Theory]
    [InlineData("diag_bundle_01")]
    [InlineData("a")]
    [InlineData("ABC-123_test")]
    [InlineData("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa")] // 48 chars
    public void ValidLabel_ReturnsOk(string label)
    {
        var r = SupportBundleValidation.ValidateSafeBundleLabel(label);
        Assert.True(r.Ok, r.Error);
    }

    [Theory]
    [InlineData("")]
    [InlineData(null)]
    public void EmptyOrNull_ReturnsError(string? label)
    {
        var r = SupportBundleValidation.ValidateSafeBundleLabel(label!);
        Assert.False(r.Ok);
        Assert.Contains("1..48", r.Error!);
    }

    [Fact]
    public void TooLong_ReturnsError()
    {
        var label = new string('x', 49);
        var r = SupportBundleValidation.ValidateSafeBundleLabel(label);
        Assert.False(r.Ok);
        Assert.Contains("1..48", r.Error!);
    }

    [Theory]
    [InlineData("../escape")]
    [InlineData("path/sep")]
    [InlineData("back\\slash")]
    [InlineData("has space")]
    [InlineData("has.dot")]
    [InlineData("colon:bad")]
    [InlineData("pipe|bad")]
    public void InvalidChars_ReturnsError(string label)
    {
        var r = SupportBundleValidation.ValidateSafeBundleLabel(label);
        Assert.False(r.Ok);
        Assert.Contains("[A-Za-z0-9_-]", r.Error!);
    }
}
