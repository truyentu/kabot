using RobotController.UI.Hmi.ExternalCalibration;

namespace RobotController.Tests.Hmi.ExternalCalibration;

public class ExternalCalibrationTransactionTests
{
    [Fact]
    public async Task CorrelatedNumericSaveStagesAcceptedThenCompleteAndClearsDraft()
    {
        using var f = new ExternalCalibrationFixture();
        f.Vm.OpenPage("fixed-numeric");
        f.Vm.NumXInput = "815.5";
        Assert.True(f.Vm.IsEditing);
        Assert.True(f.Vm.CanSaveNumeric);

        f.PendingSync = new();
        var saveTask = f.Vm.SaveNumericAsync();
        Assert.Equal(ExternalCalibEditState.Accepted, f.Vm.State);

        var syncReply = f.PendingSync;
        f.PendingSync = null;
        f.Publish();
        syncReply.SetResult(new() { Type = "HMI_SIM", Payload = System.Text.Json.JsonSerializer.SerializeToElement(f.Facts) });
        await saveTask;

        Assert.Equal(ExternalCalibEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.IsEditing);
        Assert.Equal(815.5, f.Vm.ConfirmedSnapshot!.FixedTools[0].Pose[0], 3);
    }

    [Fact]
    public async Task MidFlightContextDriftTransitionsToStickyUnknownZeroReplayAndRecoversInPlace()
    {
        using var f = new ExternalCalibrationFixture();
        bool leftPage = false;
        f.Vm.LeaveRequested += () => leftPage = true;

        f.Vm.OpenPage("fixed-numeric");
        f.Vm.NumXInput = "822.0";
        f.Pending = new();

        var saveTask = f.Vm.SaveNumericAsync();
        Assert.True(f.Vm.IsPending);

        // Simulate Operator/AUT drift before reply arrives
        f.ContextRevision = 2;
        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.Publish();

        f.Pending.SetResult(null);
        await saveTask;

        Assert.Equal(ExternalCalibEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.False(f.Vm.CanDiscard);
        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "EXT_CAL_NUMERIC_SAVE"));

        await f.Vm.ReadbackAsync();
        Assert.True(f.Vm.CanDiscard);

        await f.Vm.DiscardAsync();
        Assert.False(f.Vm.NeedsReadback);
        Assert.False(f.Vm.IsEditing);
        Assert.False(leftPage); // In-place recovery on E05D3-EXTCALIB-R01!
        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "EXT_CAL_NUMERIC_SAVE"));
    }

    [Fact]
    public void HandoffButtonsEmitLocalRoutesWithZeroIpc()
    {
        using var f = new ExternalCalibrationFixture();
        string? routed = null;
        f.Vm.NavigationRequested += r => routed = r;

        f.Vm.OpenStationR09Command.Execute(null);
        Assert.Equal("UI06-STATION-R09", routed);

        f.Vm.OpenLimitsE05CCommand.Execute(null);
        Assert.Equal("E05C-COMMISSIONING-R01/limits", routed);

        f.Vm.OpenTolerancesE05D1Command.Execute(null);
        Assert.Equal("E05D1-CALIBRATION-R01/tolerances", routed);

        Assert.Empty(f.Requests);
    }
}
