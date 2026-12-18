using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Commissioning;

namespace RobotController.Tests.Hmi.Commissioning;

public class CommissioningTransactionTests
{
    [Fact]
    public async Task ManualLimitsSaveSeparatesAcceptedAckFromCompleteReadbackAndBlocksInvalidBounds()
    {
        using var f = new CommissioningFixture(withD500: true);
        Assert.Equal(8, f.Vm.LimitRows.Count);

        // Out-of-bounds A2 (-115 < -105) disables Save without clamping
        f.Vm.LimitRows[1].NegativeInput = "-115";
        Assert.True(f.Vm.IsEditing);
        Assert.True(f.Vm.LimitRows[1].HasError);
        Assert.False(f.Vm.CanSaveLimits);
        Assert.Equal("-115", f.Vm.LimitRows[1].NegativeInput); // zero silent clamping!

        // Fix A2 and edit A1 [-170, 170]
        f.Vm.LimitRows[1].NegativeInput = "-105";
        f.Vm.LimitRows[0].NegativeInput = "-170";
        f.Vm.LimitRows[0].PositiveInput = "170";
        Assert.True(f.Vm.CanSaveLimits);

        // Stage ACK before newer SYNC readback -> stays Accepted until SYNC arrives
        f.ApplyReadback = false;
        f.PendingSync = new();
        var saveTask = f.Vm.SaveLimitsAsync();
        Assert.Equal(CommissioningEditState.Accepted, f.Vm.State);
        Assert.Equal(-180.0, f.Vm.Confirmed!.LimitsAxes[0].Negative);

        // Now deliver matching readback SYNC -> transitions to Complete
        f.Facts["commissioning"]!["limits_revision"] = 1.ToString("X").PadLeft(64, 'D');
        f.Facts["commissioning"]!["software_limits"]!["axes"]![0]!["negative"] = -170.0;
        f.Facts["commissioning"]!["software_limits"]!["axes"]![0]!["positive"] = 170.0;
        f.PendingSync.SetResult(f.SyncMessage());
        await saveTask;

        Assert.Equal(CommissioningEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.IsEditing);
        Assert.Equal(-170.0, f.Vm.Confirmed!.LimitsAxes[0].Negative);
    }

    [Fact]
    public async Task AutoDetectionEndTransfersUnsavedDraftWithoutSavingUntilExplicitSave()
    {
        using var f = new CommissioningFixture(withD500: true);
        var revBefore = f.Vm.Confirmed!.LimitsRevision;

        await f.Vm.StartAutoDetectionAsync();
        Assert.True(f.Vm.IsAutoRunning);
        Assert.Equal("Minimum", f.Vm.LimitsCol1Header);
        Assert.Equal("Maximum", f.Vm.LimitsCol3Header);
        Assert.False(f.Vm.CanStartAutoDetection);
        Assert.True(f.Vm.CanEndAutoDetection);
        Assert.False(f.Vm.CanSaveLimits);

        await f.Vm.EndAutoDetectionAsync();
        Assert.False(f.Vm.IsAutoRunning);
        Assert.True(f.Vm.IsDraftFromEnd);
        Assert.True(f.Vm.IsEditing);
        Assert.Equal("-30", f.Vm.LimitRows[0].NegativeInput);
        Assert.Equal("45", f.Vm.LimitRows[0].PositiveInput);
        // End MUST NOT save!
        Assert.Equal(revBefore, f.Vm.Confirmed!.LimitsRevision);
        Assert.Equal(-180.0, f.Vm.Confirmed.LimitsAxes[0].Negative);

        // Explicit Save commits the End-transferred limits
        await f.Vm.SaveLimitsAsync();
        Assert.Equal(CommissioningEditState.Complete, f.Vm.State);
        Assert.Equal(-30.0, f.Vm.Confirmed!.LimitsAxes[0].Negative);
        Assert.Equal(45.0, f.Vm.Confirmed.LimitsAxes[0].Positive);
    }

    [Fact]
    public async Task UnmasterA4RequiresConfirmationCascadesToA5A6KeepsLimitsActiveAndLocksHardwareMaster()
    {
        using var f = new CommissioningFixture(withD500: true);
        Assert.False(f.Vm.HardwareProbeAvailable);
        Assert.False(f.Vm.HardwareMasterLockedCommand.CanExecute(null));

        f.Vm.SelectedVariant = CommissioningVariant.Unmaster;
        f.Vm.SelectedUnmasterAxis = "A4";
        Assert.True(f.Vm.CanRequestUnmaster);
        Assert.False(f.Vm.UnmasterConfirmOpen);

        f.Vm.RequestUnmasterCommand.Execute(null);
        Assert.True(f.Vm.UnmasterConfirmOpen);
        Assert.True(f.Vm.BlocksStart);
        Assert.Contains("A5, A6", f.Vm.UnmasterConfirmText);
        Assert.Contains("STAY ACTIVE", f.Vm.UnmasterConfirmText);

        await f.Vm.ConfirmUnmasterAsync();
        Assert.Equal(CommissioningEditState.Complete, f.Vm.State);
        Assert.Equal("INVALIDATED_UNMASTER", f.Vm.Confirmed!.MasteringAxes[3].State);
        Assert.Equal("INVALIDATED_CASCADE", f.Vm.Confirmed.MasteringAxes[4].State);
        Assert.Equal("INVALIDATED_CASCADE", f.Vm.Confirmed.MasteringAxes[5].State);
        Assert.True(f.Vm.Confirmed.SoftwareLimitsActive);
        Assert.Single(f.Vm.Confirmed.AuditLog);
    }

    [Fact]
    public async Task ContextDriftMidFlightEntersStickyUnknownWithZeroReplayAndOperatorIsReadOnly()
    {
        using var opFix = new CommissioningFixture(role: "Operator", withD500: false);
        Assert.False(opFix.Vm.CanEditLimits);
        Assert.False(opFix.Vm.CanStartAutoDetection);
        Assert.False(opFix.Vm.CanRequestUnmaster);

        using var f = new CommissioningFixture(role: "Expert", withD500: false);
        f.Vm.LimitRows[0].NegativeInput = "-165";
        Assert.True(f.Vm.CanSaveLimits);

        // Hold save reply while context flips to Operator/AUT
        f.Pending = new();
        var saveTask = f.Vm.SaveLimitsAsync();
        Assert.Equal(CommissioningEditState.Requested, f.Vm.State);

        f.ContextRevision++;
        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.Publish();

        Assert.Equal(CommissioningEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.False(f.Vm.CanDiscard);
        Assert.True(f.Vm.BlocksStart);

        // Late reply cannot clear sticky UNKNOWN or auto-replay
        f.Pending.SetResult(new IpcMessage { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(new { success = false, accepted = false, error = "stale" }) });
        await saveTask;
        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "COMMISSIONING_LIMITS_SAVE"));
        Assert.True(f.Vm.NeedsReadback);

        // Explicit Readback unlocks Discard; Discard restores confirmed without sending Save
        await f.Vm.ReadbackAsync();
        Assert.True(f.Vm.CanDiscard);
        f.Vm.Discard();
        Assert.False(f.Vm.NeedsReadback);
        Assert.False(f.Vm.IsEditing);
        Assert.Equal(-180.0, f.Vm.Confirmed!.LimitsAxes[0].Negative);
    }
}
