using System.Text.Json;
using RobotController.UI.Hmi.Monitoring;

namespace RobotController.Tests.Hmi.Monitoring;

public class MotionMonitoringValidationTests
{
    [Fact]
    public void WarmupFiniteOutOfRangeReportsOutOfRangeFieldsWithoutClampOrHardError()
    {
        var errors = MotionMonitoringValidation.ValidateWarmup(
            "30", "120", "105", "60", "5", true,
            out var parsed, out var outOfRange);
        Assert.Empty(errors);
        Assert.NotNull(parsed);
        Assert.Equal(105.0, parsed!.CurrentLimitPct);
        Assert.Contains("current_limit_pct", outOfRange);
    }

    [Theory]
    [InlineData("NaN", "120", "95", "60", "5")]
    [InlineData("30", "abc", "95", "60", "5")]
    [InlineData("30", "120", "Infinity", "60", "5")]
    [InlineData("", "120", "95", "60", "5")]
    public void WarmupRejectsNonFiniteOrMalformedText(string wt, string ct, string cl, string mf, string sr)
    {
        var errors = MotionMonitoringValidation.ValidateWarmup(wt, ct, cl, mf, sr, true, out var parsed, out _);
        Assert.NotEmpty(errors);
        Assert.Null(parsed);
    }

    [Theory]
    [InlineData("0", "30")]
    [InlineData("201", "30")]
    [InlineData("20.5", "30")]
    [InlineData("20", "-1")]
    [InlineData("abc", "30")]
    public void CollisionOffsetsRequireStrictIntegersIn1To200(string torque, string impact)
    {
        var errors = MotionMonitoringValidation.ValidateCollisionOffset(torque, impact, out _, out _);
        Assert.NotEmpty(errors);
    }

    [Fact]
    public void TorqueRejectsActiveLimitsWhenCollisionMonOnAndAllows200Percent()
    {
        var blocked = MotionMonitoringValidation.ValidateTorque(
            ["50", "50", "50", "50", "50", "50"], "0", true, cdMonOn: true,
            out _, out _, out var conflict);
        Assert.True(conflict);
        Assert.NotEmpty(blocked);

        var allowed200 = MotionMonitoringValidation.ValidateTorque(
            ["200", "200", "200", "200", "200", "200"], "0", true, cdMonOn: true,
            out var limits, out var timeMs, out var conflict2);
        Assert.False(conflict2);
        Assert.Empty(allowed200);
        Assert.All(limits, v => Assert.Equal(200, v));
        Assert.Equal(0, timeMs);
    }

    [Fact]
    public void TryParseRejectsGreenCollisionWithoutDynamicsAndFakeZeroTorqDiff()
    {
        var badGreen = MotionMonitoringTestData.Json(true);
        badGreen["collision"]!["status_color"] = "GREEN";
        Assert.False(MotionMonitoringValidation.TryParse(JsonSerializer.SerializeToElement(badGreen), out _, out _));

        var fakeZero = MotionMonitoringTestData.Json(true);
        fakeZero["torque"]!["torq_diff_pct"]![0] = 0.0;
        Assert.False(MotionMonitoringValidation.TryParse(JsonSerializer.SerializeToElement(fakeZero), out _, out _));
    }

    [Fact]
    public void TryParseAcceptsWellFormedUnknownDomainError()
    {
        var node = MotionMonitoringTestData.Json(false);
        node["quality"] = "UNKNOWN";
        node["error"] = "Monitoring persistence unreadable";
        Assert.True(MotionMonitoringValidation.TryParse(JsonSerializer.SerializeToElement(node), out var snap, out var err), err);
        Assert.Equal(MonitoringQuality.Unknown, snap!.Quality);
        Assert.Equal("Monitoring persistence unreadable", snap.Error);
    }
}
