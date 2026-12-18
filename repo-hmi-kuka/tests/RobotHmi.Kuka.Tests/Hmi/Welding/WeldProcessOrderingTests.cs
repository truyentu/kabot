using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldProcessOrderingTests
{
    private static FeatureSimWeldAdapter ReadyAdapter()
    {
        var adapter = new FeatureSimWeldAdapter();
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.OpenInline(WeldInlineKind.End));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.SaveProgram());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Select());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Preflight());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        return adapter;
    }

    [Fact]
    public void FullElevenStepBarrierSequenceRejectsOutOfOrderEventsAndKeepsWireFeedingUnknown()
    {
        var adapter = ReadyAdapter();
        Assert.True(adapter.Start());
        Assert.Equal(WeldProgramState.Starting, adapter.Program);
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));

        // Step 1: ACCEPTED at ArcStart (line 6), arcPresent is null (UNKNOWN)
        Assert.Equal(WeldProgramState.Running, adapter.Program);
        Assert.Equal(WeldProcessPhase.Accepted, adapter.Phase);
        Assert.Null(adapter.Telemetry.ArcPresent);
        Assert.Equal(6, adapter.CurrentLine);

        // Out-of-order SEGMENT_COMPLETE or RETREAT_COMPLETE rejected before WELDING
        Assert.False(adapter.ApplyEvent("SEGMENT_COMPLETE"));
        Assert.False(adapter.ApplyEvent("RETREAT_COMPLETE"));
        Assert.Equal(WeldProcessPhase.Accepted, adapter.Phase);
        Assert.Equal(6, adapter.CurrentLine);

        // Steps 2 & 3: PRE_FLOW -> ARC_START hold pointer at ArcStart (line 6), arcPresent == false
        Assert.True(adapter.ApplyEvent("PRE_FLOW"));
        Assert.Equal(WeldProcessPhase.PreFlow, adapter.Phase);
        Assert.Equal(false, adapter.Telemetry.ArcPresent);
        Assert.Equal(6, adapter.CurrentLine);

        Assert.True(adapter.ApplyEvent("ARC_START"));
        Assert.Equal(WeldProcessPhase.ArcStart, adapter.Phase);
        Assert.Equal(false, adapter.Telemetry.ArcPresent);
        Assert.Equal(6, adapter.CurrentLine);

        // Step 4: ARC_CONFIRMED -> WELDING releases pointer to LIN P2 (line 8) with independent actuals
        Assert.True(adapter.ApplyEvent("ARC_CONFIRMED"));
        Assert.Equal(WeldProcessPhase.Welding, adapter.Phase);
        Assert.Equal(8, adapter.CurrentLine);
        Assert.Equal(true, adapter.Telemetry.ArcPresent);
        Assert.Equal(true, adapter.Telemetry.GasFlowOk);
        Assert.Equal(178.0, adapter.Telemetry.ActualCurrentA);
        Assert.Equal(21.8, adapter.Telemetry.ActualVoltageV);
        Assert.Equal(7.9, adapter.Telemetry.ActualWireSpeedMPerMin);
        Assert.Null(adapter.Telemetry.WireFeeding);
        Assert.Null(adapter.Telemetry.WireConsumedM);

        // Steps 5..9: SEGMENT_COMPLETE -> END_ACCEPTED -> ARC_EXTINGUISHED -> BURN_BACK -> POST_FLOW hold at ArcEnd (line 9)
        Assert.True(adapter.ApplyEvent("SEGMENT_COMPLETE"));
        Assert.Equal(WeldProcessPhase.EndRequested, adapter.Phase);
        Assert.Equal(9, adapter.CurrentLine);

        Assert.True(adapter.ApplyEvent("END_ACCEPTED"));
        Assert.Equal(WeldProcessPhase.CraterFill, adapter.Phase);
        Assert.Equal(9, adapter.CurrentLine);

        Assert.True(adapter.ApplyEvent("ARC_EXTINGUISHED"));
        Assert.Equal(WeldProcessPhase.ArcEnd, adapter.Phase);
        Assert.Equal(false, adapter.Telemetry.ArcPresent);
        Assert.Null(adapter.Telemetry.ActualCurrentA);
        Assert.Null(adapter.Telemetry.ActualVoltageV);
        Assert.Null(adapter.Telemetry.ActualWireSpeedMPerMin);
        Assert.Null(adapter.Telemetry.GasFlowOk);
        Assert.Equal(9, adapter.CurrentLine);

        Assert.True(adapter.ApplyEvent("BURN_BACK"));
        Assert.Equal(WeldProcessPhase.BurnBack, adapter.Phase);
        Assert.Equal(9, adapter.CurrentLine);

        Assert.True(adapter.ApplyEvent("POST_FLOW"));
        Assert.Equal(WeldProcessPhase.PostFlow, adapter.Phase);
        Assert.Equal(9, adapter.CurrentLine);
        Assert.False(adapter.ApplyEvent("RETREAT_COMPLETE"));

        // Step 10: PROCESS_COMPLETE -> Phase Idle, ProcessComplete == true, pointer advances to LIN P3 (line 11)
        Assert.True(adapter.ApplyEvent("PROCESS_COMPLETE"));
        Assert.Equal(WeldProcessPhase.Idle, adapter.Phase);
        Assert.True(adapter.ProcessComplete);
        Assert.Equal(WeldProgramState.Running, adapter.Program);
        Assert.Equal(11, adapter.CurrentLine);

        // Step 11: RETREAT_COMPLETE -> Program Completed at END (line 12), preflight cleared
        Assert.True(adapter.ApplyEvent("RETREAT_COMPLETE"));
        Assert.Equal(WeldProgramState.Completed, adapter.Program);
        Assert.False(adapter.PreflightEligible);
        Assert.Equal(12, adapter.CurrentLine);
    }

    [Fact]
    public void StopDuringWeldingRequestsAbortWithoutNormalCompletionOrResume()
    {
        var adapter = ReadyAdapter();
        Assert.True(adapter.Start());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.ApplyEvent("PRE_FLOW"));
        Assert.True(adapter.ApplyEvent("ARC_START"));
        Assert.True(adapter.ApplyEvent("ARC_CONFIRMED"));
        Assert.Equal(8, adapter.CurrentLine);

        Assert.True(adapter.Stop());
        Assert.Equal(WeldProgramState.Stopping, adapter.Program);
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.Equal(WeldProgramState.Stopped, adapter.Program);
        Assert.Equal(WeldProcessPhase.AbortRequested, adapter.Phase);
        Assert.Equal(WeldTelemetrySnapshot.Unknown, adapter.Telemetry);

        Assert.True(adapter.ApplyEvent("ABORT_CONFIRMED"));
        Assert.Equal(WeldProgramState.Stopped, adapter.Program);
        Assert.Equal(WeldProcessPhase.Idle, adapter.Phase);
        Assert.False(adapter.ProcessComplete);
        Assert.Equal(8, adapter.CurrentLine);
        Assert.False(adapter.ApplyEvent("RETREAT_COMPLETE"));
        Assert.False(adapter.Start());
    }

    [Fact]
    public void ArcLostFaultClearsMeasurementsAndRequiresExplicitReadbackThenReselect()
    {
        var adapter = ReadyAdapter();
        Assert.True(adapter.Start());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.ApplyEvent("PRE_FLOW"));
        Assert.True(adapter.ApplyEvent("ARC_START"));
        Assert.True(adapter.ApplyEvent("ARC_CONFIRMED"));

        Assert.True(adapter.TriggerFault("ARC_LOST"));
        Assert.Equal(WeldProgramState.Error, adapter.Program);
        Assert.Equal(WeldProcessPhase.Fault, adapter.Phase);
        Assert.Equal("ARC_LOST", adapter.FaultCode);
        Assert.Equal(false, adapter.Telemetry.ArcPresent);
        Assert.Null(adapter.Telemetry.ActualCurrentA);
        Assert.Null(adapter.Telemetry.GasFlowOk);
        Assert.False(adapter.Start());
        Assert.False(adapter.Deselect());

        // Explicit ReadbackIdle clears fault/loaded and requires fresh Select + Preflight
        Assert.True(adapter.ReadbackIdle());
        Assert.Equal(WeldProgramState.None, adapter.Program);
        Assert.Equal(WeldProcessPhase.Idle, adapter.Phase);
        Assert.Null(adapter.Loaded);
        Assert.False(adapter.PreflightEligible);
        Assert.False(adapter.Start());
    }
}
