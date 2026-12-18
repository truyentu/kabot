using RobotController.UI.Hmi.Backward;

namespace RobotController.Tests.Hmi.Backward;

public class BackwardMotionTransactionTests
{
    [Fact]
    public async Task StagedSaveSeparatesSavedFromColdReloadedUntilExplicitReloadSim()
    {
        using var f = new BackwardMotionFixture();
        Assert.NotNull(f.Vm.ConfirmedSnapshot);
        Assert.False(f.Vm.ConfirmedSnapshot!.PendingColdReload);
        Assert.False(f.Vm.CanReloadColdStartSim);

        f.Vm.ApplyFig620PresetCommand.Execute(null);
        Assert.True(f.Vm.CanSaveConfig);

        // Stage SYNC to observe Accepted before Complete
        f.PendingSync = new();
        var saveTask = f.Vm.SaveConfigAsync();
        Assert.Equal(BackwardEditState.Accepted, f.Vm.State);

        var syncReply = f.SyncMessage();
        var pending = f.PendingSync;
        f.PendingSync = null;
        pending.SetResult(syncReply);
        await saveTask;

        Assert.Equal(BackwardEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.IsEditing);
        Assert.True(f.Vm.ConfirmedSnapshot!.PendingColdReload);
        Assert.Equal(20, f.Vm.ConfirmedSnapshot.Saved.Movements);
        Assert.Equal(30, f.Vm.ConfirmedSnapshot.Reloaded.Movements);
        Assert.True(f.Vm.CanReloadColdStartSim);

        // Promote Saved -> Cold-Start Reloaded SIM
        await f.Vm.ReloadColdStartSimAsync();
        Assert.Equal(BackwardEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.ConfirmedSnapshot!.PendingColdReload);
        Assert.Equal(20, f.Vm.ConfirmedSnapshot.Reloaded.Movements);
        Assert.True(f.Vm.ConfirmedSnapshot.Reloaded.BackwardWarning);
    }

    [Fact]
    public async Task TwoStepWarningDryRunRequiresExplicitAckAndNewPressWithZeroReplay()
    {
        using var f = new BackwardMotionFixture();
        f.Vm.ApplyFig620PresetCommand.Execute(null);
        await f.Vm.SaveConfigAsync();
        await f.Vm.ReloadColdStartSimAsync();

        f.Vm.SelectedVariant = BackwardMotionVariant.Warning;
        await f.Vm.MarkForwardCycleSimAsync();
        Assert.Equal("ARMED_AFTER_FWD", f.Vm.ConfirmedSnapshot!.WarningDryRun.WarningLatchState);

        // 1st press -> latches warning ("Caution! Robot is moving backwards.")
        await f.Vm.DryRunPrecheckAsync();
        Assert.Equal("WARNING_LATCHED_PENDING_ACK", f.Vm.ConfirmedSnapshot!.WarningDryRun.WarningLatchState);
        Assert.Equal("Caution! Robot is moving backwards.", f.Vm.ConfirmedSnapshot.WarningDryRun.WarningMessage);
        Assert.True(f.Vm.CanAcknowledgeWarning);

        // Acknowledge warning -> 0 replay of dry-run precheck
        int dryRunsBeforeAck = f.Requests.Count(r => r.GetProperty("op").GetString() == "BACKWARD_DRYRUN_PRECHECK");
        await f.Vm.AcknowledgeWarningAsync();
        int dryRunsAfterAck = f.Requests.Count(r => r.GetProperty("op").GetString() == "BACKWARD_DRYRUN_PRECHECK");
        Assert.Equal(dryRunsBeforeAck, dryRunsAfterAck);
        Assert.Equal("ACKED_NEW_PRESS_REQUIRED", f.Vm.ConfirmedSnapshot!.WarningDryRun.WarningLatchState);

        // 2nd explicit press -> hits M15 runtime gate
        await f.Vm.DryRunPrecheckAsync();
        Assert.Equal("BLOCKED_M15_RUNTIME_GATE", f.Vm.ConfirmedSnapshot!.WarningDryRun.LastDryRunOutcome);
    }

    [Fact]
    public async Task DirtyLeavePromptAndMidFlightContextDriftEnterStickyUnknownWithZeroReplayAndInPlaceDiscard()
    {
        using var f = new BackwardMotionFixture();
        f.Vm.MovementsInput = "25";
        Assert.True(f.Vm.IsEditing);

        // Dirty leave prompts Keep / Discard
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        f.Vm.KeepCommand.Execute(null);
        Assert.False(f.Vm.LeavePrompt);

        // Mid-flight context drift -> Sticky UNKNOWN, 0 replay, Readback required before Discard
        f.Pending = new();
        var saveTask = f.Vm.SaveConfigAsync();
        Assert.Equal(BackwardEditState.Requested, f.Vm.State);

        f.ContextRevision++;
        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.Publish();

        Assert.Equal(BackwardEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.False(f.Vm.CanDiscard);

        var p = f.Pending;
        f.Pending = null;
        p.SetResult(null);
        await saveTask;

        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "BACKWARD_CONFIG_SAVE"));

        int leaveEvents = 0;
        f.Vm.LeaveRequested += () => leaveEvents++;

        await f.Vm.ReadbackAsync();
        Assert.True(f.Vm.CanDiscard);
        await f.Vm.DiscardAsync();
        Assert.False(f.Vm.NeedsReadback);
        Assert.Equal(0, leaveEvents);

        // Restore Expert/T1, dirty draft, RequestLeave -> Discard invokes LeaveRequested
        f.ContextRevision++;
        f.Facts["role"] = "Expert";
        f.Facts["sim_mode"] = "T1";
        f.Publish();
        f.Vm.MovementsInput = "15";
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        await f.Vm.DiscardAsync();
        Assert.Equal(1, leaveEvents);
    }
}
