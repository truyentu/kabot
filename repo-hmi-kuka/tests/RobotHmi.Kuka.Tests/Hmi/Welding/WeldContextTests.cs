using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldContextTests
{
    [Fact]
    public void InlinePickJobThenCancelLeavesSourceByteIdenticalAndArcEndLocksPicker()
    {
        var adapter = new FeatureSimWeldAdapter();
        var originalSource = adapter.RenderedSource;

        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.PickJob(2));
        Assert.Equal(originalSource, adapter.RenderedSource);
        Assert.True(adapter.CancelInline());
        Assert.Equal(originalSource, adapter.RenderedSource);
        Assert.False(adapter.Dirty);

        // Confirm Job2 ArcStart -> updates draft only, saved & program revision unchanged
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.PickJob(2));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.Dirty);
        Assert.Equal(1, adapter.ProgramRevision);
        Assert.Contains("ArcStart(Job_ID:=2)", adapter.RenderedSource);
        Assert.DoesNotContain("ArcStart", adapter.SavedSource);

        // ArcEnd disables Job picker and emits exact ArcEnd without arguments
        Assert.True(adapter.OpenInline(WeldInlineKind.End));
        Assert.False(adapter.PickJob(1));
        Assert.True(adapter.ConfirmInline());
        Assert.Contains("\nArcEnd\n", adapter.RenderedSource);
    }

    [Fact]
    public void LoadedSnapshotRemainsImmutableAcrossSourceAndRecipeEditsUntilExplicitReselect()
    {
        var adapter = new FeatureSimWeldAdapter();
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.OpenInline(WeldInlineKind.End));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.SaveProgram());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.Equal(2, adapter.ProgramRevision);

        Assert.True(adapter.Select());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Preflight());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.PreflightEligible);

        var pinnedLoaded = adapter.Loaded!;
        Assert.Equal(2, pinnedLoaded.ProgramRevision);
        Assert.Equal(1, pinnedLoaded.Recipe.Revision);

        // Editing local draft invalidates preflight and blocks Start while keeping Loaded snapshot immutable
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.PickJob(2));
        Assert.True(adapter.ConfirmInline());
        Assert.False(adapter.PreflightEligible);
        Assert.False(adapter.Start());
        Assert.Same(pinnedLoaded, adapter.Loaded);
        Assert.Contains("ArcStart(Job_ID:=1)", adapter.Loaded!.Source);

        // Saving source increments ProgramRevision to 3, Loaded stays at r2 and blocks Preflight until Reselect
        Assert.True(adapter.SetLinSpeed(15));
        Assert.True(adapter.SaveProgram());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.Equal(3, adapter.ProgramRevision);
        Assert.Equal(2, adapter.Loaded.ProgramRevision);
        Assert.False(adapter.Preflight());
    }

    [Fact]
    public void TravelSpeedMismatchBlocksPreflightWithoutOverwritingValuesUntilMatched()
    {
        var adapter = new FeatureSimWeldAdapter();
        // Job 2 has recipe TravelSpeed = 15 mm/s, default LIN speed is 20 mm/s
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.PickJob(2));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.OpenInline(WeldInlineKind.End));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.SaveProgram());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Select());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));

        Assert.False(adapter.Preflight());
        Assert.False(adapter.PreflightEligible);
        // Neither LIN speed nor recipe travel speed was silently overwritten
        Assert.Equal(20, adapter.Saved.LinSpeedMmPerS);
        Assert.Equal(15, adapter.GetRecipe(2).TravelSpeedMmPerS);

        // Explicit SetLinSpeed(15) -> Save -> Select -> Preflight succeeds
        Assert.True(adapter.SetLinSpeed(15));
        Assert.True(adapter.SaveProgram());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Select());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Preflight());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.PreflightEligible);
    }

    [Fact]
    public void BaseToolOrStationRevisionChangeInvalidatesPreflightWhenIdleAndEntersUnknownWhenPending()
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
        Assert.True(adapter.PreflightEligible);

        // Idle Base revision drift cancels preflight but keeps Loaded snapshot for mismatch comparison
        adapter.UpdateContext(adapter.Context with { BaseRevision = "r5" });
        Assert.False(adapter.PreflightEligible);
        Assert.False(adapter.UnknownState);
        Assert.Equal("r4", adapter.Loaded!.Context.BaseRevision);
        Assert.False(adapter.Preflight());

        // Reselect with Base r5 -> while request is pending, Station revision changes -> sticky UNKNOWN
        Assert.True(adapter.Select());
        var staleSelectId = adapter.Pending!.Id;
        adapter.UpdateContext(adapter.Context with { StationRevision = "r9" });
        Assert.True(adapter.UnknownState);
        Assert.Equal(WeldProgramState.Unknown, adapter.Program);
        Assert.False(adapter.Reply(staleSelectId, "ACK"));
    }

    [Fact]
    public void ViewModelRequiresFreshCoreSimReadbackWhenDisconnectedOrStale()
    {
        using var f = new WeldTestFixture(HmiBackendKind.CoreSim, connectAndPublish: false);
        Assert.False(f.Vm.CanMutate);
        Assert.Contains("Fresh CORE_SIM readback required", f.Vm.DisabledReason);
        Assert.Empty(f.Requests);
    }

    [Fact]
    public void ViewModelProjectsLiveCoreSimFramesAndStationAndInvalidatesOnBaseOrContextChange()
    {
        using var f = new WeldTestFixture(
            HmiBackendKind.CoreSim,
            connectAndPublish: true,
            role: "Expert",
            mode: "T1",
            toolRev: "revToolA",
            baseRev: "revBaseB",
            stationRev: "revStationS");

        Assert.True(f.Vm.CanMutate, f.Vm.DisabledReason);
        Assert.Equal("tool_1", f.Vm.ContextBinding.ToolId);
        Assert.Equal("revToolA", f.Vm.ContextBinding.ToolRevision);
        Assert.Equal("base_1", f.Vm.ContextBinding.BaseId);
        Assert.Equal("revBaseB", f.Vm.ContextBinding.BaseRevision);
        Assert.Equal("revStationS", f.Vm.ContextBinding.StationRevision);

        f.Vm.BeginArcStartCommand.Execute(null);
        f.Vm.ConfirmInlineCommand.Execute(null);
        f.Vm.BeginArcEndCommand.Execute(null);
        f.Vm.ConfirmInlineCommand.Execute(null);
        f.Vm.SaveProgramCommand.Execute(null);
        f.Vm.SimAckCommand.Execute(null);
        f.Vm.SelectCommand.Execute(null);
        f.Vm.SimAckCommand.Execute(null);
        f.Vm.PreflightCommand.Execute(null);
        f.Vm.SimAckCommand.Execute(null);
        Assert.True(f.Vm.PreflightEligible);
        Assert.Empty(f.Requests);

        // Live active_base_revision change in CORE_SIM Facts invalidates preflight immediately
        f.Facts["active_base_revision"] = "revBaseB2";
        f.Facts["bases"]![0]!["revision"] = "revBaseB2";
        f.Publish();
        Assert.False(f.Vm.PreflightEligible);
        Assert.False(f.Vm.UnknownState);
        Assert.Equal("revBaseB", f.Vm.LoadedSnapshot!.Context.BaseRevision);
        Assert.Equal("revBaseB2", f.Vm.ContextBinding.BaseRevision);

        // Reselect + Preflight + SimStart + SimAck -> active RUNNING, then role flip to Operator/AUT -> sticky UNKNOWN
        f.Vm.SelectCommand.Execute(null);
        f.Vm.SimAckCommand.Execute(null);
        f.Vm.PreflightCommand.Execute(null);
        f.Vm.SimAckCommand.Execute(null);
        f.Vm.SimStartCommand.Execute(null);
        f.Vm.SimAckCommand.Execute(null);
        Assert.True(f.Vm.ProcessActive);

        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.ContextRevision++;
        f.Publish();
        Assert.True(f.Vm.UnknownState);
        Assert.Equal(WeldProgramState.Unknown, f.Vm.ProgramState);
        Assert.Empty(f.Requests);
    }

    [Fact]
    public void TickTimeoutExpiresInjectedClockRequestsWhileManualFixtureModeDoesNotAutoExpire()
    {
        using var f = new WeldTestFixture();
        f.Vm.SaveProgramCommand.Execute(null);
        Assert.True(f.Vm.Busy);
        Assert.False(f.Vm.SimReadbackIdleCommand.CanExecute(null));

        f.ClockMs += 5001;
        f.Vm.TickTimeout();
        Assert.False(f.Vm.Busy);
        Assert.True(f.Vm.UnknownState);
        Assert.True(f.Vm.SimReadbackIdleCommand.CanExecute(null));

        // Default live manual adapter (clockMs == null) keeps Pending alive until explicit SIM ACK or SIM TIMEOUT
        var manualAdapter = new FeatureSimWeldAdapter();
        Assert.True(manualAdapter.SaveProgram());
        var reqId = manualAdapter.Pending!.Id;
        Assert.False(manualAdapter.CheckTimeout());
        Assert.True(manualAdapter.Reply(reqId, "ACK"));
        Assert.False(manualAdapter.UnknownState);
    }

    [Fact]
    public void DisconnectFromLiveSessionEntersStickyUnknownAndNonStoppedCoreBlocksMutation()
    {
        using var f = new WeldTestFixture();
        Assert.True(f.Vm.CanMutate);

        // Non-stopped CORE_SIM (jog_moving == true) blocks mutation with explicit reason
        f.Facts["jog_moving"] = true;
        f.Publish();
        Assert.False(f.Vm.CanMutate);
        Assert.Contains("Stopped CORE_SIM", f.Vm.DisabledReason);

        f.Facts["jog_moving"] = false;
        f.Publish();
        Assert.True(f.Vm.CanMutate);

        // Disconnect from live connected session enters sticky UNKNOWN even when Program == None / Loaded == null
        f.Session.Disconnect();
        Assert.True(f.Vm.UnknownState);
        Assert.Equal(WeldProgramState.Unknown, f.Vm.ProgramState);
    }

    [Fact]
    public void CompletedProgramBlocksPreflightUntilFreshReselect()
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
        Assert.True(adapter.Start());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        foreach (var ev in new[] { "PRE_FLOW", "ARC_START", "ARC_CONFIRMED", "SEGMENT_COMPLETE", "END_ACCEPTED", "ARC_EXTINGUISHED", "BURN_BACK", "POST_FLOW", "PROCESS_COMPLETE", "RETREAT_COMPLETE" })
            Assert.True(adapter.ApplyEvent(ev));

        Assert.Equal(WeldProgramState.Completed, adapter.Program);
        Assert.False(adapter.Preflight());
        Assert.True(adapter.Select());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Preflight());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.PreflightEligible);
    }
}
