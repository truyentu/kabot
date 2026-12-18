using System.Text.Json;
using RobotController.UI.Hmi.Commissioning;

namespace RobotController.Tests.Hmi.Commissioning;

public class CommissioningValidationTests
{
    [Fact]
    public void TryParseAcceptsValidSnapshotAndRejectsFakeDeviationOrDeactivatedLimits()
    {
        var node = CommissioningTestData.Json(withD500: true);
        Assert.True(CommissioningValidation.TryParse(
            JsonSerializer.SerializeToElement(node), out var snap, out var err), err);
        Assert.NotNull(snap);
        Assert.Equal(8, snap!.LimitsAxes.Length);
        Assert.True(snap.SoftwareLimitsActive);
        Assert.False(snap.Capabilities.EmdConnected);
        Assert.Null(snap.Capabilities.LoadOffsetDeviationDeg);

        // Reject if software_limits.active is false (target refuses KUKA limit deactivation!)
        var badLim = CommissioningTestData.Json(withD500: false);
        badLim["software_limits"]!["active"] = false;
        Assert.False(CommissioningValidation.TryParse(JsonSerializer.SerializeToElement(badLim), out _, out _));

        // Reject if probe unavailable yet load_offset_deviation_deg is non-null (fake 0°)
        var fakeDev = CommissioningTestData.Json(withD500: false);
        fakeDev["capabilities"]!["load_offset_deviation_deg"] = 0.0;
        Assert.False(CommissioningValidation.TryParse(JsonSerializer.SerializeToElement(fakeDev), out _, out _));
    }

    [Fact]
    public void ValidateLimitsRejectsOutOfMechanicalBoundsAndReversedWithoutClamping()
    {
        var node = CommissioningTestData.Json(withD500: true);
        Assert.True(CommissioningValidation.TryParse(JsonSerializer.SerializeToElement(node), out var snap, out _));

        var badDrafts = snap!.LimitsAxes.Select(a =>
            a.Name == "A2" ? (a.Name, a.Unit, "-115.0", "155.0") :
            a.Name == "A4" ? (a.Name, a.Unit, "40.0", "30.0") :
            (a.Name, a.Unit, a.Negative.ToString("R", System.Globalization.CultureInfo.InvariantCulture),
                             a.Positive.ToString("R", System.Globalization.CultureInfo.InvariantCulture))).ToArray();

        var errs = CommissioningValidation.ValidateLimits(snap.LimitsAxes, badDrafts, out var parsed);
        Assert.Empty(parsed);
        Assert.Contains(errs, e => e.Field == "A2");
        Assert.Contains(errs, e => e.Field == "A4");

        var goodDrafts = snap.LimitsAxes.Select(a =>
            a.Name == "A1" ? (a.Name, a.Unit, "-170", "170") :
            (a.Name, a.Unit, a.Negative.ToString("R", System.Globalization.CultureInfo.InvariantCulture),
                             a.Positive.ToString("R", System.Globalization.CultureInfo.InvariantCulture))).ToArray();

        var okErrs = CommissioningValidation.ValidateLimits(snap.LimitsAxes, goodDrafts, out var okParsed);
        Assert.Empty(okErrs);
        Assert.Equal(8, okParsed.Length);
        Assert.Equal(-170.0, okParsed[0].Negative);
        Assert.Equal(170.0, okParsed[0].Positive);
    }

    [Fact]
    public void PredictUnmasterCascadeMatchesKss83WristCouplingOnly()
    {
        Assert.Equal(["A5", "A6"], CommissioningValidation.PredictUnmasterCascade("A4"));
        Assert.Equal(["A6"], CommissioningValidation.PredictUnmasterCascade("A5"));
        Assert.Empty(CommissioningValidation.PredictUnmasterCascade("A1"));
        Assert.Empty(CommissioningValidation.PredictUnmasterCascade("A6"));
        Assert.Empty(CommissioningValidation.PredictUnmasterCascade("E1"));
    }
}
