using System.Text.Json;
using RobotController.UI.Hmi.Monitoring;

namespace RobotController.Tests.Hmi.Monitoring;

public class MotionMonitoringTransactionTests
{
    [Fact]
    public void OperatorIsReadOnlyAcrossAllVariants()
    {
        using var f = new MotionMonitoringFixture(role: "Operator", withProgram: true);
        foreach (var v in f.Vm.Variants)
        {
            f.Vm.SelectedVariant = v;
            Assert.False(f.Vm.CanEdit);
            Assert.Contains("Expert", f.Vm.DisabledReason);
        }
        Assert.Empty(f.Requests);
    }

    [Fact]
    public void OpenAndVariantSwitchingSendZeroRequests()
    {
        using var f = new MotionMonitoringFixture(withProgram: true);
        f.Vm.OpenPage("warmup");
        f.Vm.SelectedVariant = MonitoringVariant.Collision;
        f.Vm.SelectedVariant = MonitoringVariant.Torque;
        f.Vm.OpenPage("collision");
        Assert.Empty(f.Requests);
    }

    [Fact]
    public async Task WarmupOutOfRangePersistsWithoutClampAndLeavesDisplayedPovUntouched()
    {
        using var f = new MotionMonitoringFixture(withProgram: false);
        f.Vm.SelectedVariant = MonitoringVariant.Warmup;
        f.Vm.BeginEdit();
        f.Vm.WarmupEnabled = true;
        f.Vm.WarmupCurrentLimitInput = "105";
        f.Vm.Validate();
        Assert.Equal(MonitoringEditState.Validated, f.Vm.State);
        Assert.True(f.Vm.CanSaveWarmup);
        Assert.True(f.Vm.HasWarmupOutOfRange);

        await f.Vm.SaveWarmupCommand.ExecuteAsync(null);
        Assert.Equal(MonitoringEditState.Complete, f.Vm.State);
        Assert.Equal(105.0, f.Vm.Confirmed!.Warmup.CurrentLimitPct);
        Assert.Equal("INACTIVE_OUT_OF_RANGE", f.Vm.Confirmed.WarmupTelemetry.EffectiveState);
        Assert.True(f.Vm.Confirmed.WarmupTelemetry.ColdResetRequired);
        Assert.Equal(100, f.Vm.Confirmed.WarmupTelemetry.DisplayedPovPct);
        Assert.Null(f.Vm.Confirmed.WarmupTelemetry.InternalFactorPct);
    }

    [Fact]
    public async Task CollisionSpinnerPinsTm2OrangeIndependentlyOfPointerAndHidesActivate()
    {
        using var f = new MotionMonitoringFixture(withProgram: true);
        f.Vm.SelectedVariant = MonitoringVariant.Collision;
        Assert.Equal("TM3", f.Vm.Confirmed!.Collision.CurrentPointerTmId);
        Assert.True(f.Vm.ShowCollisionActivateButton);

        f.Vm.SelectedBlockTmId = "TM2";
        f.Vm.DecrementTorqueCommand.Execute(null);
        f.Vm.DecrementTorqueCommand.Execute(null);

        Assert.True(f.Vm.IsCollisionOffsetDirty);
        Assert.Equal("TM2", f.Vm.PinnedBlockTmId);
        Assert.Equal("18", f.Vm.CollisionTorqueOffsetInput);
        Assert.Equal("ORANGE PINNED", f.Vm.MotionPointerBadgeText);
        Assert.False(f.Vm.ShowCollisionActivateButton);
        Assert.Contains("TM3", f.Vm.CurrentPointerCaption);
        Assert.Contains("TM2", f.Vm.DisplayedBlockCaption);

        // Cancel restores clean state and reveals Activate again without IPC
        f.Vm.Cancel();
        Assert.False(f.Vm.IsCollisionOffsetDirty);
        Assert.True(f.Vm.ShowCollisionActivateButton);
        Assert.Empty(f.Requests);

        // Re-edit TM2 and Save offsets
        f.Vm.SelectedBlockTmId = "TM2";
        f.Vm.DecrementTorqueCommand.Execute(null);
        Assert.True(f.Vm.CanSaveCollisionOffsets);
        await f.Vm.SaveCollisionOffsetsCommand.ExecuteAsync(null);
        Assert.Equal(MonitoringEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.IsCollisionOffsetDirty);
        Assert.True(f.Vm.ShowCollisionActivateButton);
        var tm2 = f.Vm.Confirmed!.Collision.Blocks.Single(b => b.TmId == "TM2");
        Assert.Equal(19, tm2.TorqueOffset);
    }

    [Fact]
    public async Task TorqueSetDefaultStages200LocallyAndMutexBlocksUnder200WhenMonOn()
    {
        using var f = new MotionMonitoringFixture(withProgram: true, kcpMonState: "MonOn");
        f.Vm.SelectedVariant = MonitoringVariant.Torque;
        f.Vm.BeginEdit();
        f.Vm.TorqueAxisInputs[0] = "50";
        Assert.True(f.Vm.IsTorqueMutexConflict);
        Assert.False(f.Vm.CanSaveTorque);

        // SetDefault stages 200% locally with zero IPC
        f.Vm.SetTorqueDefaultCommand.Execute(null);
        Assert.Empty(f.Requests);
        Assert.All(f.Vm.TorqueAxisInputs, v => Assert.Equal("200", v));
        Assert.False(f.Vm.IsTorqueMutexConflict);
        Assert.True(f.Vm.CanSaveTorque);

        await f.Vm.SaveTorqueCommand.ExecuteAsync(null);
        Assert.Equal(MonitoringEditState.Complete, f.Vm.State);
        Assert.Single(f.Requests.Where(r => r.GetProperty("op").GetString() == "TORQUE_POLICY_SAVE"));
    }

    [Fact]
    public async Task AckBeforeSyncIsAcceptedAndPriorConfirmedStaysIntactUntilSync()
    {
        using var f = new MotionMonitoringFixture(withProgram: false);
        f.Vm.SelectedVariant = MonitoringVariant.Warmup;
        f.Vm.BeginEdit();
        f.Vm.WarmupEnabled = true;
        f.Vm.Validate();
        var syncHit = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        f.PendingSync = new(TaskCreationOptions.RunContinuationsAsynchronously);
        f.OnSyncRequested = _ => syncHit.TrySetResult();

        var save = f.Vm.SaveWarmupCommand.ExecuteAsync(null);
        await syncHit.Task.WaitAsync(TimeSpan.FromSeconds(5));
        Assert.Equal(MonitoringEditState.Accepted, f.Vm.State);
        Assert.False(f.Vm.Confirmed!.Warmup.Enabled);
        Assert.False(f.Vm.CanCancel);

        f.PendingSync.SetResult(f.SyncMessage());
        await save;
        Assert.Equal(MonitoringEditState.Complete, f.Vm.State);
        Assert.True(f.Vm.Confirmed!.Warmup.Enabled);
    }

    [Fact]
    public async Task ContextDriftDuringSaveEntersStickyUnknownWithZeroReplayUntilReadbackAndDiscard()
    {
        using var f = new MotionMonitoringFixture(withProgram: true);
        f.Vm.SelectedVariant = MonitoringVariant.Collision;
        f.Vm.SelectedBlockTmId = "TM2";
        f.Vm.DecrementTorqueCommand.Execute(null);
        f.Pending = new(TaskCreationOptions.RunContinuationsAsynchronously);

        var save = f.Vm.SaveCollisionOffsetsCommand.ExecuteAsync(null);
        Assert.Equal(MonitoringEditState.Requested, f.Vm.State);

        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.ContextRevision++;
        f.Publish();

        Assert.Equal(MonitoringEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.False(f.Vm.CanSaveCollisionOffsets);

        // Zero replay when attempting save again
        await f.Vm.SaveCollisionOffsetsCommand.ExecuteAsync(null);
        Assert.Single(f.Requests.Where(r => r.GetProperty("op").GetString() == "COLLISION_OFFSET_SAVE"));

        f.Pending.SetResult(f.Acceptance(f.Requests[0]));
        await save;
        Assert.Equal(MonitoringEditState.Unknown, f.Vm.State);
        Assert.Equal(20, f.Vm.Confirmed!.Collision.Blocks.Single(b => b.TmId == "TM2").TorqueOffset);

        await f.Vm.ReadbackCommand.ExecuteAsync(null);
        Assert.True(f.Vm.NeedsReadback);
        Assert.True(f.Vm.CanDiscard);
        f.Vm.DiscardCommand.Execute(null);
        Assert.False(f.Vm.NeedsReadback);
        Assert.False(f.Vm.IsEditing);
    }

    [Fact]
    public async Task TimeoutExpiresIntoStickyUnknownWithoutReplay()
    {
        using var f = new MotionMonitoringFixture(withProgram: false);
        f.Vm.SelectedVariant = MonitoringVariant.Warmup;
        f.Vm.BeginEdit();
        f.Vm.WarmupEnabled = true;
        f.Vm.Validate();
        f.Pending = new(TaskCreationOptions.RunContinuationsAsynchronously);

        var save = f.Vm.SaveWarmupCommand.ExecuteAsync(null);
        f.Clock = 6000;
        f.Vm.Tick();
        Assert.Equal(MonitoringEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);

        await f.Vm.SaveWarmupCommand.ExecuteAsync(null);
        Assert.Single(f.Requests);
        f.Pending.SetResult(f.Acceptance(f.Requests[0]));
        await save;
        Assert.Equal(MonitoringEditState.Unknown, f.Vm.State);
    }
}
