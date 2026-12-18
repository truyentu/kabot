using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Calibration;

namespace RobotController.Tests.Hmi.Calibration;

public class CalibrationExtensionsTransactionTests
{
    [Fact]
    public async Task DefaultRestoresUnsavedLocalDraftWithZeroIpcAndStagedOkSeparatesAcceptedFromComplete()
    {
        using var f = new CalibrationExtensionsFixture(minTool: 14.0, minBase: 65.0, minAngle: 4.5, maxError: 7.5);
        Assert.Equal("Confirmed", f.Vm.StateCaption);
        Assert.Equal("14.00", f.Vm.MinToolDistanceInput);

        // Press Default -> fills 8.00 / 50.00 / 2.50 / 5.00 into UNSAVED local draft, 0 IPC
        Assert.True(f.Vm.CanRestoreDefaultTolerances);
        f.Vm.RestoreDefaultTolerancesCommand.Execute(null);

        Assert.True(f.Vm.IsPolicyEditing);
        Assert.True(f.Vm.IsDefaultDraft);
        Assert.Equal("DEFAULT DRAFT (UNSAVED)", f.Vm.PolicyBadgeText);
        Assert.Equal("8.00", f.Vm.MinToolDistanceInput);
        Assert.Equal("50.00", f.Vm.MinBaseDistanceInput);
        Assert.Equal("2.50", f.Vm.MinAngleInput);
        Assert.Equal("5.00", f.Vm.MaxErrorInput);
        Assert.Empty(f.Requests);
        Assert.Equal(14.0, f.Vm.ConfirmedPolicy!.Tolerances.MinToolDistanceMm); // confirmed untouched!

        // Out-of-range edit blocks Save without silent clamping
        f.Vm.MinToolDistanceInput = "250";
        Assert.False(f.Vm.CanSavePolicy);
        Assert.Equal("250", f.Vm.MinToolDistanceInput);
        Assert.Equal("VALIDATION BLOCKED", f.Vm.PolicyBadgeText);

        // Restore valid value and commit with staged ACK before SYNC readback
        f.Vm.MinToolDistanceInput = "12.00";
        Assert.True(f.Vm.CanSavePolicy);

        f.ApplyReadback = false;
        f.PendingSync = new();
        var saveTask = f.Vm.SavePolicyAsync();
        Assert.Equal(CalibrationExtEditState.Accepted, f.Vm.State);
        Assert.Equal(14.0, f.Vm.ConfirmedPolicy!.Tolerances.MinToolDistanceMm);

        // Deliver matching newer SYNC readback -> transitions Accepted -> Complete
        f.Facts["calibration_policy"]!["version"] = 2L;
        f.Facts["calibration_policy"]!["revision"] = 1.ToString("X").PadLeft(64, 'E');
        f.Facts["calibration_policy"]!["tolerances"]!["min_tool_distance_mm"] = 12.0;
        f.Facts["calibration_policy"]!["tolerances"]!["min_base_distance_mm"] = 50.0;
        f.Facts["calibration_policy"]!["tolerances"]!["min_angle_deg"] = 2.5;
        f.Facts["calibration_policy"]!["tolerances"]!["max_error_mm"] = 5.0;
        f.PendingSync.SetResult(f.SyncMessage());
        await saveTask;

        Assert.Equal(CalibrationExtEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.IsPolicyEditing);
        Assert.Equal(12.0, f.Vm.ConfirmedPolicy!.Tolerances.MinToolDistanceMm);
    }

    [Fact]
    public async Task DefinitiveRejectionPreservesConfirmedAndAllowsKeepOrDiscard()
    {
        using var f = new CalibrationExtensionsFixture();
        f.Vm.MaxErrorInput = "3.50";
        Assert.True(f.Vm.CanSavePolicy);

        f.RejectNextMessage = "Stale revision";
        await f.Vm.SavePolicyAsync();

        Assert.Equal(CalibrationExtEditState.Rejected, f.Vm.State);
        Assert.Contains("Stale revision", f.Vm.Notice);
        Assert.Equal(5.0, f.Vm.ConfirmedPolicy!.Tolerances.MaxErrorMm);

        // RequestLeave opens dirty prompt -> Keep preserves draft -> Discard reverts without Save
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        f.Vm.KeepCommand.Execute(null);
        Assert.False(f.Vm.LeavePrompt);
        Assert.True(f.Vm.IsPolicyEditing);

        await f.Vm.DiscardAsync();
        Assert.False(f.Vm.IsPolicyEditing);
        Assert.Equal("5.00", f.Vm.MaxErrorInput);
    }

    [Fact]
    public async Task MidFlightContextDriftEntersStickyUnknownWithZeroReplayAndOperatorIsReadOnly()
    {
        using var opFix = new CalibrationExtensionsFixture(role: "Operator", mode: "AUT");
        Assert.False(opFix.Vm.CanEditPolicyFields);
        Assert.False(opFix.Vm.CanRestoreDefaultTolerances);
        Assert.False(opFix.Vm.CanSavePolicy);

        using var f = new CalibrationExtensionsFixture(role: "Expert", mode: "T1");
        f.Vm.MinAngleInput = "4.00";
        Assert.True(f.Vm.CanSavePolicy);

        f.Pending = new();
        var saveTask = f.Vm.SavePolicyAsync();
        Assert.Equal(CalibrationExtEditState.Requested, f.Vm.State);

        // Mid-flight context flips to Operator/AUT
        f.ContextRevision++;
        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.Publish();

        Assert.Equal(CalibrationExtEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.False(f.Vm.CanDiscard);
        Assert.True(f.Vm.BlocksStart);

        // Late reply cannot clear sticky UNKNOWN or auto-replay
        f.Pending.SetResult(new IpcMessage
        {
            Type = "HMI_SIM",
            Payload = JsonSerializer.SerializeToElement(new { success = false, error = "late" })
        });
        await saveTask;
        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "CAL_POLICY_SAVE"));
        Assert.True(f.Vm.NeedsReadback);

        // Explicit Readback unlocks Discard
        await f.Vm.ReadbackAsync();
        Assert.True(f.Vm.CanDiscard);
        await f.Vm.DiscardAsync();
        Assert.False(f.Vm.NeedsReadback);
        Assert.False(f.Vm.IsPolicyEditing);
        Assert.Equal(2.5, f.Vm.ConfirmedPolicy!.Tolerances.MinAngleDeg);
    }
}
