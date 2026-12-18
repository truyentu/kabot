using System.Diagnostics;
using System.Text.Json.Nodes;
using Avalonia.Headless.XUnit;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// Adversarial regression tests targeting real safety, concurrency, UI, and SkillFlow parity bugs
/// discovered during independent review of Batch B25 repo-hmi-cobot.
/// </summary>
public sealed class CobotAdversarialReviewRegressionTests
{
    [Fact]
    public async Task BackgroundPump_MaintainsFreshTelemetryOver400ms_AndDetectsSuddenDisconnectUnder250msWithoutManualPoll()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        int telemetryEvents = 0;
        client.TelemetryUpdated += (_, _) => Interlocked.Increment(ref telemetryEvents);
        Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));

        // Wait 420 ms (> 250 ms staleTimeoutMs) WITHOUT manually calling PollNow().
        // A real Cobot HMI pump MUST stay fresh and Connected — never falsely lock StaleTelemetry!
        await Task.Delay(420);
        Assert.True(client.IsConnected, $"False-stale lockout after idle! Banner={client.LastSafetyBanner}");
        Assert.Equal(SafetyBannerState.SafeReady, client.LastSafetyBanner.State);
        Assert.False(client.LastSafetyBanner.MotionLocked);
        Assert.True(Volatile.Read(ref telemetryEvents) >= 1, "Background pump never fired TelemetryUpdated.");

        // Now kill mock abruptly WITHOUT manual PollNow() -> background pump MUST detect and lock <= 250 ms!
        var sw = Stopwatch.StartNew();
        mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        while (sw.ElapsedMilliseconds < 400 && client.LastSafetyBanner.State != SafetyBannerState.UnknownDisconnected)
            await Task.Delay(10);
        sw.Stop();

        Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
        Assert.True(client.LastSafetyBanner.MotionLocked);
        Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Autonomous pump F058 reaction took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
    }

    [Fact]
    public void Bstep_TransportDisconnectDuringCall_FailsClosedAndClearsBstepActive()
    {
        using var transport = new FaultingBstepTransport();
        using var client = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }).Ok);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

        transport.ThrowOnBstep = true;
        var res = client.StepBackwardHoldLease(200, 50.0);
        Assert.False(res.Ok);
        Assert.Equal("DISCONNECTED", res.ErrorCode);
        Assert.False(client.IsJogOrBstepActive);
        Assert.False(client.IsConnected);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
    }

    [Fact]
    public void JogStopCounter_IsNotFabricatedWhenTransportIsDisconnected()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 5.0, 0.05));

        long sentWireBefore = transport.SentCommands.Count(c => c == "JOG_STOP");
        // Drop underlying transport before releasing deadman so JOG_STOP cannot be delivered on wire
        transport.Disconnect();
        long counterBefore = client.JogStopDispatchedCount;
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
        long sentWireAfter = transport.SentCommands.Count(c => c == "JOG_STOP");

        Assert.Equal(sentWireBefore, sentWireAfter);
        Assert.Equal(counterBefore, client.JogStopDispatchedCount);
    }

    [AvaloniaFact]
    public async Task OmniCoreMainWindow_OffThreadTechPackYieldAndDisconnect_DoesNotCrashUiThread_AndClearsPackOverlays()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6));
        using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub");

        var window = new OmniCoreMainWindow();
        try
        {
            var asyncPack = new YieldingOverlayTechPack();
            window.ShellHost.RegisterTechPack(asyncPack, ["ipc/1.1"]);
            window.Show();

            var snap = client.PollTelemetrySnapshot(250, includeWave78: true);
            // Force a mode/fault transition so ProcessTelemetryTickAsync awaits asyncPack across thread pool!
            var hwSnap = snap with
            {
                OperatingMode = CellOperatingMode.Auto,
                Status = snap.Status! with
                {
                    BackendKind = ControllerCapabilityConstants.BackendEtherCatCia402,
                    DriverFamily = ControllerCapabilityConstants.DriverEtherCatCia402,
                    ExecutionModel = ControllerCapabilityConstants.ExecutionCyclicSetpoint,
                    HardwareValidated = true
                },
                Wave8 = snap.Wave8! with { Cia402Armed = true, Cia402OperationEnabled = true }
            };
            await window.ShellHost.ProcessTelemetryTickAsync(hwSnap);
            Dispatcher.UIThread.RunJobs();

            Assert.Equal(CobotShellHost.BadgeHwCia402, window.ShellHost.BackendDisplayBadge);
            Assert.Equal(CobotShellHost.BadgeHwCia402, window.DisplayedBackendBadge);

            // Disconnect must reset TechPack overlays and session backend badge so next SIM session doesn't inherit stale HW/overlays
            window.ShellHost.NotifyDisconnect(wasJogging: false);
            Dispatcher.UIThread.RunJobs();
            Assert.True(asyncPack.OverlayClearedOnDisconnect, "TechPack overlay was NOT cleared on NotifyDisconnect.");

            await window.ShellHost.ProcessTelemetryTickAsync(snap);
            Dispatcher.UIThread.RunJobs();
            Assert.Equal(CobotShellHost.BadgeSim, window.ShellHost.BackendDisplayBadge);
        }
        finally
        {
            window.Close();
        }
    }

    [AvaloniaFact]
    public void PolyScopePanel_HandlesNestedTreeSelection_StaleFreshnessF058_AndFull11DofReadout()
    {
        var tree = new SkillFlowTreeModel();
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1, ConditionExpectedVal = true }));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_child1", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.2 }, parentNodeId: "n_if"));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_child2", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.3 }, parentNodeId: "n_if"));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_after", Kind = SkillFlowNodeKind.MoveL, TargetXyzRpyMmRad = [400, 0, 300, 0, 0, 0], SpeedMmS = 77.0 }));

        var panel = new PolyScopeWorkspacePanel(tree);
        // Row 3 in flattened tree is n_after (0=n_if, 1=n_child1, 2=n_child2, 3=n_after), while RootNodes.Count == 2!
        Assert.Equal("n_after", panel.SelectDisplayRow(3)?.NodeId);
        Assert.Contains("n_after", panel.DisplayedInspectorText);

        // 11-DOF readout must show E3, E4, E5 (not truncate at 8 axes!)
        var jp11 = new JointPositionsDto(
            [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], "tcp_0", "base", [0, 0, 0], [0, 0, 0],
            ActiveJoints: 11, ArmDof: 6, JointKindMask11: (1 << 6), Q11: [0, 0, 0, 0, 0, 0, 0.5, 0.1, 0.2, 0.3, 0.4]);
        var burstExt = new BurstStatusExtensionDto(
            new SourceSpanDto(0, 1, 1, SourceDialectKind.SkillFlowJson, 0, "n_after"), "NONE", "IDLE", "CONT",
            true, false, false, true, true, false, false, false, "", HmiUserRoleWire.Operator);
        var freshSnap = new TelemetrySnapshotV11("ipc/1.1", 1, 1, 1000, ConnectionFreshnessState.ConnectedFresh,
            CellOperatingMode.ManualT1, null, burstExt,
            null, jp11, null, null, null, null, false);
        panel.ApplyTelemetrySnapshot(in freshSnap);
        Assert.Contains("E5:", panel.DisplayedAxesText);
        Assert.Equal("n_after", panel.HighlightedNodeLabel);

        // F058: Stale snapshot with non-null JointPositions MUST display UNKNOWN / STALE and clear active highlight!
        var staleSnap = freshSnap with { Freshness = ConnectionFreshnessState.StaleTelemetry };
        panel.ApplyTelemetrySnapshot(in staleSnap);
        Assert.Contains("UNKNOWN", panel.DisplayedAxesText);
        Assert.Equal("", panel.HighlightedNodeLabel);
    }

    [Fact]
    public void SkillFlowTreeModel_MatchesCppCompilerParity_RejectsOverBoundScalarsBadWeaveAndMalformedJson()
    {
        // 1) Scalar > 1e6 (kMaxCoordAbs in SkillFlowFrontendCompiler.cpp) must fail Validate()
        var m1 = new SkillFlowTreeModel();
        m1.InsertNode(new SkillFlowTreeNode { NodeId = "n_fast", Kind = SkillFlowNodeKind.MoveL, TargetXyzRpyMmRad = [100, 0, 200, 0, 0, 0], SpeedMmS = 2_000_000.0 });
        Assert.False(m1.Validate().Valid);

        // 2) Unknown weave pattern must fail Validate()
        var m2 = new SkillFlowTreeModel();
        m2.InsertNode(new SkillFlowTreeNode { NodeId = "n_wv", Kind = SkillFlowNodeKind.WeaveSet, WeavePattern = "ZIGZAG", WeaveAmplitudeMm = 1.5, WeaveWavelengthMm = 8.0 });
        Assert.False(m2.Validate().Valid);

        // 3) Malformed JSON types & missing required fields MUST throw InvalidDataException (never InvalidOperationException or silent default)
        string[] badJsons =
        [
            """{"schema_version":123,"nodes":[]}""",
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"wait_sec","node_id":"w1"}]}""",
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"set_out","node_id":"o1"}]}""",
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"perception_call","node_id":"p1"}]}""",
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"if","node_id":"i1","cond":{"in_pin":1}}]}""",
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"lin","node_id":"l1","speed_mm_s":"fast","target_xyz_rpy_mm_rad":[1,2,3,0,0,0]}]}"""
        ];
        foreach (var bj in badJsons)
            Assert.Throws<InvalidDataException>(() => SkillFlowTreeModel.DeserializeFromSkillFlowJson(bj));

        // 4) InsertNode must reject inserting a deep subtree that would exceed MaxNestingDepth (32)
        var deep = new SkillFlowTreeModel();
        string? parent = null;
        for (int d = 0; d < SkillFlowTreeModel.MaxNestingDepth; d++)
        {
            string id = $"d_{d}";
            Assert.True(deep.InsertNode(new SkillFlowTreeNode { NodeId = id, Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 }, parent));
            parent = id;
        }
        var sub = new SkillFlowTreeNode { NodeId = "sub_top", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 };
        sub.Children.Add(new SkillFlowTreeNode { NodeId = "sub_leaf", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 });
        Assert.False(deep.InsertNode(sub, parent));
    }

    [Fact]
    public async Task DeadmanRelease_ConcurrentWithPumpBannerAndDisconnect_NeverDeadlocks_AndStaysUnder50Ms()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 20));
        mock.Start();

        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));

        using var stopCts = new CancellationTokenSource();
        var readerTask = Task.Run(() =>
        {
            while (!stopCts.IsCancellationRequested)
            {
                _ = client.IsJogOrBstepActive;
                _ = client.TouchDeadmanHeld;
                client.SetWindowFocus(true);
            }
        });

        double maxReleaseMs = 0.0;
        for (int i = 0; i < 40; i++)
        {
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            _ = client.TryBeginMixedJointJog(0, 3.0, 0.05);
            var sw = Stopwatch.StartNew();
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            sw.Stop();
            if (sw.Elapsed.TotalMilliseconds > maxReleaseMs) maxReleaseMs = sw.Elapsed.TotalMilliseconds;
            Assert.False(client.IsJogOrBstepActive);
        }

        // Concurrent disconnect while reader thread pounds state lock
        var discTask = Task.Run(() => client.Disconnect());
        Assert.True(await Task.WhenAny(discTask, Task.Delay(2000)) == discTask, "AB-BA deadlock detected during Disconnect!");
        stopCts.Cancel();
        Assert.True(await Task.WhenAny(readerTask, Task.Delay(2000)) == readerTask, "AB-BA deadlock detected in state reader!");
        Assert.True(maxReleaseMs < 50.0, $"Touch Deadman release exceeded 50 ms under concurrency: max={maxReleaseMs:F2} ms");
    }

    [Fact]
    public void MalformedFrameExceptions_BstepAndSendCommand_FailClosed_ClearBstepAndAtTraceStart()
    {
        foreach (var exFactory in new Func<Exception>[]
        {
            () => new InvalidDataException("corrupt_zmtp_frame"),
            () => new InvalidOperationException("socket_closed_concurrently")
        })
        {
            // Case 1: BSTEP throws InvalidDataException / InvalidOperationException
            using (var transport = new ConfigurableFaultTransport { BstepExceptionFactory = exFactory })
            using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
            {
                Assert.True(client.Connect("mock://rep", "mock://pub"));
                Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }).Ok);
                client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

                var res = client.StepBackwardHoldLease(200, 50.0);
                Assert.False(res.Ok);
                Assert.Equal("DISCONNECTED", res.ErrorCode);
                Assert.False(client.IsJogOrBstepActive);
                Assert.False(client.IsConnected);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            }

            // Case 2: SendCommand throws InvalidDataException / InvalidOperationException
            using (var transport = new ConfigurableFaultTransport { CommandExceptionFactory = exFactory })
            using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
            {
                Assert.True(client.Connect("mock://rep", "mock://pub"));
                var res = client.SendCommand("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 });
                Assert.False(res.Ok);
                Assert.Equal("DISCONNECTED", res.ErrorCode);
                Assert.False(client.IsConnected);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            }
        }

        // Case 3: BSTEP reaching AtTraceStart == true clears _bstepActive
        using (var transport = new ConfigurableFaultTransport { BstepAtTraceStart = true })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }).Ok);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            var ok = client.StepBackwardHoldLease(200, 50.0);
            Assert.True(ok.Ok);
            Assert.False(client.IsJogOrBstepActive);
        }
    }

    [Fact]
    public void IsArcOff_AndBstep_FailClosedOnArcOn_BurstArcEnableCmd_OrMissingWeldState()
    {
        var baseSnap = new TelemetrySnapshotV11("ipc/1.1", 1, 1, 1000, ConnectionFreshnessState.ConnectedFresh,
            CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);
        // Missing BOTH WeldState and BurstWeldState -> MUST fail closed (false)!
        Assert.False(CobotDaemonClient.IsArcOff(in baseSnap));

        var offWeld = new BurstWeldStateDto(true, true, "mig", "IDLE", "NONE", false, false, false, false, true, false, "j", 0, 0, 0, 0);
        var cleanSnap = baseSnap with { BurstWeldState = offWeld };
        Assert.True(CobotDaemonClient.IsArcOff(in cleanSnap));

        // BurstStatus.ArcEnableCmd == true -> MUST fail closed (false)!
        var burstArcOn = new BurstStatusExtensionDto(SourceSpanDto.Empty, "NONE", "RUNNING", "CONT", true, ArcEnableCmd: true, false, false, false, false, false, false, "", HmiUserRoleWire.Operator);
        var snapBurstArc = cleanSnap with { BurstStatus = burstArcOn };
        Assert.False(CobotDaemonClient.IsArcOff(in snapBurstArc));

        // Stale freshness -> MUST fail closed (false)!
        var snapStale = cleanSnap with { Freshness = ConnectionFreshnessState.StaleTelemetry };
        Assert.False(CobotDaemonClient.IsArcOff(in snapStale));

        // Live client #BSTEP blocked when ArcOn == true
        using var transport = new ConfigurableFaultTransport { ForceWeldArcOn = true };
        using var client = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        var bstep = client.StepBackwardHoldLease(200, 50.0);
        Assert.False(bstep.Ok);
        Assert.Equal("ARC_ACTIVE_FORBIDS_BSTEP", bstep.ErrorCode);
    }

    [Fact]
    public void MachineTending_ChecksDaemonArcEnabledField_FailClosedAndSendsEmergencyStop()
    {
        double[] q0 = new double[11];
        double[] q1 = new double[11]; q1[0] = 0.1;
        double[] q2 = new double[11]; q2[0] = -0.1;

        // 1) Daemon replies "arc_enabled": true -> SAFETY_INVARIANT_VIOLATION + WELD_ARC_STOP + STOP_JOB
        using (var transport = new ConfigurableFaultTransport { TypedSkillReplyMode = "arc_true" })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            var pack = new CobotMachineTendingTechPack();
            var res = pack.ExecutePickPlace(client, "e7_bad_arc", q0, q1, q2);
            Assert.False(res.Ok);
            Assert.Equal("SAFETY_INVARIANT_VIOLATION", res.ErrorCode);
            Assert.False(pack.LastExecutionArcWasOff);
            Assert.Contains("WELD_ARC_STOP", transport.SentCommands);
            Assert.Contains("STOP_JOB", transport.SentCommands);
        }

        // 2) Daemon omits "arc_enabled" -> fail-closed SAFETY_INVARIANT_VIOLATION
        using (var transport = new ConfigurableFaultTransport { TypedSkillReplyMode = "arc_missing" })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            var res = client.ExecuteMachineTendPickPlace("e7_missing_arc", [q0, q1]);
            Assert.False(res.Ok);
            Assert.Equal("SAFETY_INVARIANT_VIOLATION", res.ErrorCode);
        }

        // 3) Daemon replies "arc_enabled": false, but post-command telemetry has ArcOn == true -> TechPack catches it via fresh PollNow()!
        using (var transport = new ConfigurableFaultTransport { TypedSkillReplyMode = "arc_false_but_flip_telemetry" })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            var pack = new CobotMachineTendingTechPack();
            var res = pack.ExecutePickPlace(client, "e7_flip_arc", q0, q1, q2);
            Assert.False(res.Ok);
            Assert.Equal("SAFETY_INVARIANT_VIOLATION", res.ErrorCode);
            Assert.False(pack.LastExecutionArcWasOff);
        }

        // 4) Valid "arc_enabled": false and clean fresh telemetry -> succeeds with LastExecutionArcWasOff == true
        using (var transport = new ConfigurableFaultTransport { TypedSkillReplyMode = "arc_false_clean" })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            var pack = new CobotMachineTendingTechPack();
            var res = pack.ExecutePickPlace(client, "e7_clean", q0, q1, q2);
            Assert.True(res.Ok, $"{res.ErrorCode}:{res.Detail}");
            Assert.True(pack.LastExecutionArcWasOff);
        }

        // 5) MAJOR-R3-1: Stale post-command telemetry during MachineTending MUST STILL deliver emergency WELD_ARC_STOP & STOP_JOB on wire!
        using (var transport = new ConfigurableFaultTransport { TypedSkillReplyMode = "arc_false_but_stale_after" })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            var pack = new CobotMachineTendingTechPack();
            var res = pack.ExecutePickPlace(client, "e7_stale_after", q0, q1, q2);
            Assert.False(res.Ok);
            Assert.Equal("SAFETY_INVARIANT_VIOLATION", res.ErrorCode);
            Assert.False(pack.LastExecutionArcWasOff);
            Assert.Contains("WELD_ARC_STOP", transport.SentCommands);
            Assert.Contains("STOP_JOB", transport.SentCommands);
        }
    }

    [Fact]
    public void CobotAxisProjection_RejectsNonZeroInactiveTail_AndShellHostEmitsBannerBeforeSlowTechPack()
    {
        // M2-DEBT-02 zero-tail enforcement: 6-DOF robot with non-zero inactive slot 7 MUST fail closed
        double[] badTail = [0.1, 0.2, 0.3, 0, 0, 0, 0, 0.05, 0, 0, 0];
        Assert.False(CobotAxisProjection.TryProjectAxes(badTail, 6, 0, out _));
        double[] cleanTail = [0.1, 0.2, 0.3, 0, 0, 0, 0, 0, 0, 0, 0];
        Assert.True(CobotAxisProjection.TryProjectAxes(cleanTail, 6, 0, out var slots));
        Assert.Equal("—", slots[7].DisplayText);

        // NotifyDisconnect must emit SafetyBannerUpdated BEFORE waiting on slow TechPack!
        var host = new CobotShellHost();
        long bannerTick = 0, packDoneTick = 0;
        var slowPack = new SlowDisconnectTechPack(() => Volatile.Write(ref packDoneTick, Stopwatch.GetTimestamp()));
        host.RegisterTechPack(slowPack, ["ipc/1.1"]);
        host.SafetyBannerUpdated += (_, _) => Volatile.Write(ref bannerTick, Stopwatch.GetTimestamp());
        host.NotifyDisconnect(wasJogging: false);
        Assert.True(bannerTick > 0);
        Assert.True(packDoneTick == 0 || bannerTick < packDoneTick, "SafetyBannerUpdated fired AFTER slow TechPack wait!");

        // Dispose must suppress subsequent events across Disconnect, SetWindowFocus, SetTouchDeadmanPosition, and PollNow
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        var client = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        int eventsAfterDispose = 0, telemetryAfterDispose = 0;
        client.Dispose();
        client.SafetyBannerChanged += (_, _) => Interlocked.Increment(ref eventsAfterDispose);
        client.TelemetryUpdated += (_, _) => Interlocked.Increment(ref telemetryAfterDispose);
        client.Disconnect();
        client.SetWindowFocus(false);
        client.SetWindowFocus(true);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        client.OnTouchPointerCanceledOrLost();
        _ = client.PollNow();
        Assert.Equal(0, Volatile.Read(ref eventsAfterDispose));
        Assert.Equal(0, Volatile.Read(ref telemetryAfterDispose));
    }

    [Fact]
    public async Task FallbackJogStop_IsNeverDroppedWhenIoLockBlockedOver150Ms_AndBstepInFlightReleaseSendsJogStop()
    {
        // 1) Slow RPC holds _ioLock for 180 ms (> old 80/120 ms TryEnter drop cap) -> fallback JOG_STOP MUST still be delivered!
        using (var transport = new SlowAndBstepRaceTransport { SlowOverrideMs = 180 })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));

            var slowRpcEntered = transport.SlowRpcEntered;
            var slowTask = Task.Run(() => client.SetSpeedOverride(0.5));
            Assert.True(await Task.WhenAny(slowRpcEntered.Task, Task.Delay(1000)) == slowRpcEntered.Task);

            long stopsBefore = client.JogStopDispatchedCount;
            var sw = Stopwatch.StartNew();
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            sw.Stop();
            Assert.True(sw.Elapsed.TotalMilliseconds < 50.0, $"Release blocked {sw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");
            Assert.False(client.IsJogOrBstepActive);

            await slowTask;
            var waitSw = Stopwatch.StartNew();
            while (waitSw.ElapsedMilliseconds < 1000 && client.JogStopDispatchedCount <= stopsBefore) await Task.Delay(10);
            Assert.True(client.JogStopDispatchedCount > stopsBefore, "Fallback JOG_STOP was silently dropped under _ioLock contention!");
        }

        // 2) True 2-thread race: Deadman released on Thread 2 WHILE Thread 1 executes STEP_BACKWARD_HOLD_LEASE on the wire ->
        //    returns ENABLE_OR_FOCUS_REQUIRED, clears _bstepActive, and JOG_STOP MUST appear AFTER STEP_BACKWARD_HOLD_LEASE on the wire!
        using (var gate = new ManualResetEventSlim(false))
        using (var transport = new SlowAndBstepRaceTransport { BstepProceedGate = gate })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            ArmBstepMilestones(client);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

            long stopsBefore = client.JogStopDispatchedCount;
            var bstepTask = Task.Run(() => client.StepBackwardHoldLease(200, 50.0));
            Assert.True(await Task.WhenAny(transport.BstepEnteredWire.Task, Task.Delay(1000)) == transport.BstepEnteredWire.Task);

            var relSw = Stopwatch.StartNew();
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            relSw.Stop();
            Assert.True(relSw.Elapsed.TotalMilliseconds < 50.0, $"Concurrent #BSTEP deadman release blocked {relSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            gate.Set();
            var res = await bstepTask;
            Assert.False(res.Ok);
            Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", res.ErrorCode);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore, "Expected JOG_STOP after in-flight #BSTEP deadman release.");

            var wire = transport.SnapshotWireCommands();
            int bstepIdx = wire.LastIndexOf("STEP_BACKWARD_HOLD_LEASE");
            int stopIdx = wire.LastIndexOf("JOG_STOP");
            Assert.True(bstepIdx >= 0 && stopIdx > bstepIdx, $"Expected JOG_STOP AFTER STEP_BACKWARD_HOLD_LEASE on wire; bstepIdx={bstepIdx}, stopIdx={stopIdx}");
        }

        // 3) True 2-thread race: Window focus loss during in-flight #BSTEP also dispatches JOG_STOP AFTER STEP_BACKWARD_HOLD_LEASE on wire!
        using (var gate = new ManualResetEventSlim(false))
        using (var transport = new SlowAndBstepRaceTransport { BstepProceedGate = gate })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            ArmBstepMilestones(client);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

            long stopsBefore = client.JogStopDispatchedCount;
            var bstepTask = Task.Run(() => client.StepBackwardHoldLease(200, 50.0));
            Assert.True(await Task.WhenAny(transport.BstepEnteredWire.Task, Task.Delay(1000)) == transport.BstepEnteredWire.Task);

            client.SetWindowFocus(false);
            gate.Set();
            var res = await bstepTask;
            Assert.False(res.Ok);
            Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", res.ErrorCode);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            var wire = transport.SnapshotWireCommands();
            int bstepIdx = wire.LastIndexOf("STEP_BACKWARD_HOLD_LEASE");
            int stopIdx = wire.LastIndexOf("JOG_STOP");
            Assert.True(bstepIdx >= 0 && stopIdx > bstepIdx, $"Expected JOG_STOP AFTER STEP_BACKWARD_HOLD_LEASE on focus loss; bstepIdx={bstepIdx}, stopIdx={stopIdx}");
        }

        // 4) Dispose() while _bstepActive == true MUST send JOG_STOP on the wire before disconnecting!
        using (var transport = new SlowAndBstepRaceTransport())
        {
            var client = new CobotDaemonClient(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            ArmBstepMilestones(client);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            var ok = client.StepBackwardHoldLease(200, 50.0);
            Assert.True(ok.Ok, $"Expected #BSTEP ok: {ok.ErrorCode}:{ok.Detail}");
            Assert.True(client.IsJogOrBstepActive, "Expected _bstepActive == true while tracing milestones.");

            long stopsBefore = client.JogStopDispatchedCount;
            client.Dispose();
            Assert.True(client.JogStopDispatchedCount > stopsBefore, "Dispose() failed to dispatch JOG_STOP while _bstepActive == true!");
            var wire = transport.SnapshotWireCommands();
            int bstepIdx = wire.LastIndexOf("STEP_BACKWARD_HOLD_LEASE");
            int stopIdx = wire.LastIndexOf("JOG_STOP");
            Assert.True(bstepIdx >= 0 && stopIdx > bstepIdx, $"Dispose() did not send JOG_STOP after STEP_BACKWARD_HOLD_LEASE; bstepIdx={bstepIdx}, stopIdx={stopIdx}");
        }
    }

    [Fact]
    public async Task BstepRelease_StalledBlackholedRepSocket_UsesBoundedStopTimeoutAndFailsClosed()
    {
        // Case A: Post-lease #BSTEP release (StopBstepIfActiveNonBlocking) on stalled/blackholed REP socket
        using (var transport = new SlowAndBstepRaceTransport())
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250, requestTimeoutMs: 1500))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            ArmBstepMilestones(client);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            var bRes = client.StepBackwardHoldLease(200, 50.0);
            Assert.True(bRes.Ok, $"Expected #BSTEP ok: {bRes.ErrorCode}:{bRes.Detail}");
            Assert.True(client.IsJogOrBstepActive, "Expected _bstepActive == true while tracing milestones.");

            long stopsBefore = client.JogStopDispatchedCount;
            transport.BlackholeJogStop = true;
            var sw = Stopwatch.StartNew();
            var eval = client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            sw.Stop();

            Assert.InRange(transport.LastJogStopTimeoutMs, 1, 40);
            Assert.True(sw.Elapsed.TotalMilliseconds < 100.0, $"Blackholed #BSTEP release took {sw.Elapsed.TotalMilliseconds:F2} ms (unbounded timeout!)");
            Assert.Equal(SafetyBannerState.UnknownDisconnected, eval.State);
            Assert.True(eval.MustSendJogStop, "Disconnect metadata downgraded: expected MustSendJogStop == true.");
            Assert.Equal("SUDDEN_DISCONNECT", eval.Reason);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MustSendJogStop);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.False(client.IsConnected);
            Assert.False(client.IsJogOrBstepActive);
            Assert.False(client.TouchDeadmanHeld);
            Assert.Equal(stopsBefore, client.JogStopDispatchedCount);
        }

        // Case B: In-flight #BSTEP release (SendJogStopDirectIoLocked) on stalled/blackholed REP socket
        using (var gate = new ManualResetEventSlim(false))
        using (var transport = new SlowAndBstepRaceTransport { BstepProceedGate = gate, BlackholeJogStop = true })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250, requestTimeoutMs: 1500))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            ArmBstepMilestones(client);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

            long stopsBefore = client.JogStopDispatchedCount;
            var bstepTask = Task.Run(() => client.StepBackwardHoldLease(200, 50.0));
            Assert.True(await Task.WhenAny(transport.BstepEnteredWire.Task, Task.Delay(1000)) == transport.BstepEnteredWire.Task);

            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            var afterGateSw = Stopwatch.StartNew();
            gate.Set();
            var res = await bstepTask;
            afterGateSw.Stop();

            Assert.InRange(transport.LastJogStopTimeoutMs, 1, 40);
            Assert.True(afterGateSw.Elapsed.TotalMilliseconds < 100.0, $"In-flight blackholed JOG_STOP took {afterGateSw.Elapsed.TotalMilliseconds:F2} ms");
            Assert.False(res.Ok);
            Assert.Equal("DISCONNECTED", res.ErrorCode);
            Assert.False(client.IsConnected);
            Assert.False(client.IsJogOrBstepActive);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.Equal(stopsBefore, client.JogStopDispatchedCount);
        }

        // Case C: Blackholed JOG_KEEPALIVE while releasing Touch Deadman must NOT starve _deadmanLock >= 50 ms
        long fakeNowMs = 1000;
        using (var transport = new SlowAndBstepRaceTransport { BlackholeKeepalive = true })
        using (var client = new CobotDaemonClient(transport, staleTimeoutMs: 250, requestTimeoutMs: 1500, nowMs: () => Interlocked.Read(ref fakeNowMs)))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));

            Interlocked.Add(ref fakeNowMs, 120);
            Assert.True(await Task.WhenAny(transport.KeepaliveEnteredWire.Task, Task.Delay(1000)) == transport.KeepaliveEnteredWire.Task);

            var relSw = Stopwatch.StartNew();
            var relEval = client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            relSw.Stop();

            Assert.InRange(transport.LastKeepaliveTimeoutMs, 1, 40);
            Assert.True(relSw.Elapsed.TotalMilliseconds < 50.0, $"Blackholed JOG_KEEPALIVE starved Touch Deadman release for {relSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms!");
            Assert.Equal(SafetyBannerState.UnknownDisconnected, relEval.State);
            Assert.False(client.IsConnected);
            Assert.False(client.TouchDeadmanHeld);
            Assert.False(client.IsJogOrBstepActive);
        }
    }

    [Fact]
    public async Task FallbackJogStop_IsEpochScoped_NeverSpuriouslyFiresOnSubsequentSession()
    {
        using var slowGate = new ManualResetEventSlim(false);
        using var transport = new SlowAndBstepRaceTransport { SlowOverrideGate = slowGate };
        using var client = new CobotDaemonClient(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));

        var slowTask = Task.Run(() => client.SetSpeedOverride(0.5));
        Assert.True(await Task.WhenAny(transport.SlowRpcEntered.Task, Task.Delay(1000)) == transport.SlowRpcEntered.Task);

        // Release deadman while _ioLock is held -> queues epoch-scoped EnqueueGuaranteedJogStop on Session 1
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
        // Disconnect Session 1 (unblocking slow RPC via transport disconnect) & release gate
        var discTask = Task.Run(() => client.Disconnect());
        slowGate.Set();
        await Task.WhenAll(slowTask, discTask);

        // Start clean Session 2 -> stale Session 1 fallback JOG_STOP must NEVER fire on Session 2
        transport.SlowOverrideGate = null;
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        int stopsAtSession2Start = transport.SnapshotWireCommands().Count(c => c == "JOG_STOP");
        await Task.Delay(120);
        int stopsAfterDelay = transport.SnapshotWireCommands().Count(c => c == "JOG_STOP");
        Assert.Equal(stopsAtSession2Start, stopsAfterDelay);
        Assert.True(client.IsConnected);
        Assert.Equal(SafetyBannerState.SafeReady, client.LastSafetyBanner.State);
    }

    private static void ArmBstepMilestones(CobotDaemonClient client)
    {
        var tree = new SkillFlowTreeModel { ProgramId = "bstep_trace_prog", ModuleName = "BSTEP_TRACE" };
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_wait", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 }));
        Assert.True(client.CompileAndSelectSkillFlow("bstep_trace_prog", tree.SerializeToSkillFlowJson(), bcoConfirmed: true).Ok);
        Assert.True(client.SendCommand("WELD_SET_DRY_RUN", new JsonObject { ["dry_run"] = true }).Ok);
        Assert.True(client.SendCommand("START_JOB", new JsonObject { ["allow_t1_dry_run"] = true }).Ok);
        Assert.True(client.SendCommand("PAUSE_JOB").Ok);
        Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }).Ok);
        _ = client.PollNow();
    }

    [Fact]
    public async Task TouchDeadman_PreventsUnfocusedLatch_AndSerializesConcurrentReleaseAgainstBstep()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client = new CobotDaemonClient(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }).Ok);

        // (b) Unfocused deadman latch prevention: pressing CenterEnabled while unfocused MUST force Released
        //     and MUST NOT latch once focus is regained!
        client.SetWindowFocus(false);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.Equal(DeadmanSwitchPosition.Released, client.TouchDeadmanPosition);
        Assert.False(client.TouchDeadmanHeld);

        client.SetWindowFocus(true);
        Assert.Equal(DeadmanSwitchPosition.Released, client.TouchDeadmanPosition);
        Assert.False(client.TouchDeadmanHeld);
        Assert.False(client.TryBeginMixedJointJog(0, 5.0, 0.05));
        var latchedBstep = client.StepBackwardHoldLease(200, 50.0);
        Assert.False(latchedBstep.Ok);
        Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", latchedBstep.ErrorCode);

        // (a) Concurrent stale overwrite race: CenterEnabled racing Released / OnTouchPointerCanceledOrLost / SetWindowFocus(false)
        //     must NEVER leave _touchDeadmanHeld == true while _deadman.DeadmanEngaged == false!
        for (int round = 0; round < 100; round++)
        {
            client.SetWindowFocus(true);
            using var startGate = new ManualResetEventSlim(false);
            var tPress = Task.Run(() =>
            {
                startGate.Wait();
                client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            });
            var tRelease = Task.Run(() =>
            {
                startGate.Wait();
                if ((round & 1) == 0) client.OnTouchPointerCanceledOrLost();
                else client.SetWindowFocus(false);
            });
            startGate.Set();
            await Task.WhenAll(tPress, tRelease);

            if (!client.WindowHasFocus)
            {
                Assert.Equal(DeadmanSwitchPosition.Released, client.TouchDeadmanPosition);
                Assert.False(client.TouchDeadmanHeld);
            }
            if (client.TouchDeadmanPosition != DeadmanSwitchPosition.CenterEnabled)
            {
                Assert.False(client.TouchDeadmanHeld, $"Round {round}: TouchDeadmanHeld=true while TouchDeadmanPosition={client.TouchDeadmanPosition}");
                var bstep = client.StepBackwardHoldLease(200, 50.0);
                Assert.False(bstep.Ok, $"Round {round}: #BSTEP was permitted while deadman was released!");
                Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", bstep.ErrorCode);
            }
            else
            {
                Assert.True(client.WindowHasFocus);
                Assert.True(client.TouchDeadmanHeld);
            }
            client.OnTouchPointerCanceledOrLost();
            Assert.Equal(DeadmanSwitchPosition.Released, client.TouchDeadmanPosition);
            Assert.False(client.TouchDeadmanHeld);
        }
    }

    [AvaloniaFact]
    public async Task OmniCoreMainWindow_WiredCobotDaemonClient_DisconnectAndStale_ClearSceneAndPolyScope_AndPreventBannerResurrection()
    {
        // Phase 1: Live wired CobotDaemonClient disconnect across in-flight OnEmergencyOrModeChangeAsync await
        using (var transport = new ControllableSpanAndStaleTransport { ActiveSpanNodeId = "sf_weld_live" })
        using (var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250, requestTimeoutMs: 1000))
        {
            var window = new OmniCoreMainWindow(daemonClient: daemon);
            try
            {
                Assert.True(window.PolyScopePanel.TreeModel.InsertNode(
                    new SkillFlowTreeNode { NodeId = "sf_weld_live", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 }));
                window.PolyScopePanel.RefreshTreeDisplay();
                var gatePack = new BlockingModeTechPack();
                window.ShellHost.RegisterTechPack(gatePack, ["ipc/1.1"]);
                window.Show();

                Assert.True(daemon.Connect("mock://rep", "mock://pub"));
                Dispatcher.UIThread.RunJobs();

                Assert.Contains("SAFE READY", window.DisplayedSafetyBanner);
                Assert.Equal(CobotShellHost.BadgeSim, window.DisplayedBackendBadge);
                Assert.True(window.Viewport.RenderedNodeCount >= 1);
                Assert.Equal("sf_weld_live", window.Viewport.ActiveHighlightSpan.NodeId);
                Assert.Equal("sf_weld_live", window.PolyScopePanel.HighlightedNodeLabel);
                Assert.DoesNotContain("UNKNOWN", window.PolyScopePanel.DisplayedAxesText);

                // Trigger mode change -> ProcessTelemetryTickAsync suspends inside BlockingModeTechPack.OnEmergencyOrModeChangeAsync
                Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
                _ = daemon.PollNow();
                Assert.True(await Task.WhenAny(gatePack.Entered.Task, Task.Delay(1500)) == gatePack.Entered.Task);

                // Disconnect while ProcessTelemetryTickAsync is suspended mid-flight
                daemon.Disconnect();
                Dispatcher.UIThread.RunJobs();

                Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, window.DisplayedSafetyBanner);
                Assert.Equal(CobotShellHost.BadgeDisconnected, window.DisplayedBackendBadge);
                Assert.Contains("LOCKED", window.DisplayedModeBadge);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, window.ShellHost.LastSafetyBanner.State);
                Assert.Equal(0, window.Viewport.RenderedNodeCount);
                Assert.Equal("", window.Viewport.ActiveHighlightSpan.NodeId);
                Assert.Equal("", window.PolyScopePanel.HighlightedNodeLabel);
                Assert.Contains("UNKNOWN", window.PolyScopePanel.DisplayedAxesText);

                // Release suspended OnEmergencyOrModeChangeAsync -> MUST NOT resurrect GREEN banner, 3D scene, or PolyScope!
                gatePack.Release.TrySetResult();
                await Task.Delay(50);
                Dispatcher.UIThread.RunJobs();

                // Even delayed out-of-order SafeReady or FaultOrEstop banner posts MUST be clamped to UnknownDisconnected!
                window.ApplySafetyBanner(new SafetyBannerEvaluation(SafetyBannerState.SafeReady, "SAFE READY (STALE)", false, false, "STALE_RACE"));
                window.ApplySafetyBanner(new SafetyBannerEvaluation(SafetyBannerState.FaultOrEstop, "FAULT / LOCKED (STALE)", true, false, "STALE_FAULT"));
                Dispatcher.UIThread.RunJobs();

                Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, window.DisplayedSafetyBanner);
                Assert.Equal(CobotShellHost.BadgeDisconnected, window.DisplayedBackendBadge);
                Assert.Contains("LOCKED", window.DisplayedModeBadge);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, window.ShellHost.LastSafetyBanner.State);
                Assert.Equal(0, window.Viewport.RenderedNodeCount);
                Assert.Equal("", window.Viewport.ActiveHighlightSpan.NodeId);
                Assert.Equal("", window.PolyScopePanel.HighlightedNodeLabel);
                Assert.Contains("UNKNOWN", window.PolyScopePanel.DisplayedAxesText);
            }
            finally { window.Close(); }
        }

        // Phase 2: Live wired CobotDaemonClient StaleTelemetry across in-flight OnEmergencyOrModeChangeAsync await
        using (var transport = new ControllableSpanAndStaleTransport { ActiveSpanNodeId = "sf_weld_stale" })
        using (var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250, requestTimeoutMs: 1000))
        {
            var window = new OmniCoreMainWindow(daemonClient: daemon);
            try
            {
                Assert.True(window.PolyScopePanel.TreeModel.InsertNode(
                    new SkillFlowTreeNode { NodeId = "sf_weld_stale", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 }));
                window.PolyScopePanel.RefreshTreeDisplay();
                var gatePack = new BlockingModeTechPack();
                window.ShellHost.RegisterTechPack(gatePack, ["ipc/1.1"]);
                window.Show();

                Assert.True(daemon.Connect("mock://rep", "mock://pub"));
                Dispatcher.UIThread.RunJobs();
                Assert.True(window.Viewport.RenderedNodeCount >= 1);
                Assert.Equal("sf_weld_stale", window.PolyScopePanel.HighlightedNodeLabel);

                // Trigger mode change -> suspend inside BlockingModeTechPack.OnEmergencyOrModeChangeAsync
                Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
                _ = daemon.PollNow();
                Assert.True(await Task.WhenAny(gatePack.Entered.Task, Task.Delay(1500)) == gatePack.Entered.Task);

                // Force StaleTelemetry while suspended mid-flight
                transport.ForceStaleStatus = true;
                _ = daemon.PollNow();
                Dispatcher.UIThread.RunJobs();

                Assert.Equal(SafetyBannerGuard.StaleTelemetryBanner, window.DisplayedSafetyBanner);
                Assert.Contains("LOCKED", window.DisplayedModeBadge);
                Assert.Equal(SafetyBannerState.StaleTelemetry, window.ShellHost.LastSafetyBanner.State);
                Assert.Equal(0, window.Viewport.RenderedNodeCount);
                Assert.Equal("", window.Viewport.ActiveHighlightSpan.NodeId);
                Assert.Equal("", window.PolyScopePanel.HighlightedNodeLabel);
                Assert.Contains("UNKNOWN", window.PolyScopePanel.DisplayedAxesText);

                // Release suspended OnEmergencyOrModeChangeAsync -> MUST NOT resurrect GREEN banner, 3D scene, or PolyScope!
                gatePack.Release.TrySetResult();
                await Task.Delay(50);
                Dispatcher.UIThread.RunJobs();

                Assert.Equal(SafetyBannerGuard.StaleTelemetryBanner, window.DisplayedSafetyBanner);
                Assert.Contains("LOCKED", window.DisplayedModeBadge);
                Assert.Equal(SafetyBannerState.StaleTelemetry, window.ShellHost.LastSafetyBanner.State);
                Assert.Equal(0, window.Viewport.RenderedNodeCount);
                Assert.Equal("", window.Viewport.ActiveHighlightSpan.NodeId);
                Assert.Equal("", window.PolyScopePanel.HighlightedNodeLabel);
                Assert.Contains("UNKNOWN", window.PolyScopePanel.DisplayedAxesText);
            }
            finally { window.Close(); }
        }
    }

    [AvaloniaFact]
    public async Task CobotShellHost_DisconnectDuringAsyncTickDoesNotResurrectScene_AndStaleClearsHighlight()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6));
        using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub");

        using var viewport = new RobotHmi.Cobot.Viewport3D.AvaloniaOpenGlViewportAdapter();
        var host = new CobotShellHost(viewport);
        var gatePack = new BlockingModeTechPack();
        host.RegisterTechPack(gatePack, ["ipc/1.1"]);

        var snap = client.PollTelemetrySnapshot(250, includeWave78: true);
        var activeSpan = new SourceSpanDto(0, 2, 1, SourceDialectKind.SkillFlowJson, 0, "sf_weld_live");
        var modeSnap = snap with
        {
            OperatingMode = CellOperatingMode.Auto,
            BurstStatus = (snap.BurstStatus ?? new BurstStatusExtensionDto(activeSpan, "NONE", "RUNNING", "CONT", true, false, false, true, true, false, false, false, "", HmiUserRoleWire.Operator)) with { ActiveSpan = activeSpan }
        };

        var tickTask = host.ProcessTelemetryTickAsync(modeSnap).AsTask();
        Assert.True(await Task.WhenAny(gatePack.Entered.Task, Task.Delay(1000)) == gatePack.Entered.Task);

        // NotifyDisconnect races while ProcessTelemetryTickAsync is suspended at await OnEmergencyOrModeChangeAsync!
        int resurrectedBanners = 0;
        host.SafetyBannerUpdated += (_, e) => { if (e.State == SafetyBannerState.SafeReady) Interlocked.Increment(ref resurrectedBanners); };
        var discEval = host.NotifyDisconnect(wasJogging: false);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, discEval.State);
        gatePack.Release.TrySetResult();
        await tickTask;

        Assert.Equal(SafetyBannerState.UnknownDisconnected, host.LastSafetyBanner.State);
        Assert.Equal(0, Volatile.Read(ref resurrectedBanners));
        Assert.Equal("", viewport.ActiveHighlightSpan.NodeId);

        // Stale telemetry with non-empty ActiveSpan MUST clear ActiveHighlightSpan on viewport!
        viewport.SetHighlightSpan(activeSpan);
        Assert.Equal("sf_weld_live", viewport.ActiveHighlightSpan.NodeId);
        var staleSnap = modeSnap with { Freshness = ConnectionFreshnessState.StaleTelemetry };
        await host.ProcessTelemetryTickAsync(staleSnap);
        Assert.Equal("", viewport.ActiveHighlightSpan.NodeId);
    }

    [AvaloniaFact]
    public async Task CobotShellHost_ConcurrentTicksAndDisconnect_NeverResurrectViewportOrBanner()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6));
        using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub");
        var baseSnap = client.PollTelemetrySnapshot(250, includeWave78: true);
        var activeSpan = new SourceSpanDto(0, 2, 1, SourceDialectKind.SkillFlowJson, 0, "sf_race_node");
        var freshSnap = baseSnap with
        {
            BurstStatus = (baseSnap.BurstStatus ?? new BurstStatusExtensionDto(activeSpan, "NONE", "RUNNING", "CONT", true, false, false, true, true, false, false, false, "", HmiUserRoleWire.Operator)) with { ActiveSpan = activeSpan }
        };

        using var viewport = new RobotHmi.Cobot.Viewport3D.AvaloniaOpenGlViewportAdapter();
        var host = new CobotShellHost(viewport);
        host.RegisterTechPack(new YieldingOverlayTechPack(), ["ipc/1.1"]);

        for (int round = 0; round < 40; round++)
        {
            long gen = host.SessionGeneration;
            var tickA = Task.Run(() => host.ProcessTelemetryTickAsync(freshSnap, expectedSessionGen: gen).AsTask());
            var tickB = Task.Run(() => host.ProcessTelemetryTickAsync(freshSnap with { OperatingMode = CellOperatingMode.Auto }, expectedSessionGen: gen).AsTask());
            var disc = Task.Run(() => (round & 1) == 0 ? host.NotifyDisconnect(false, waitForTechPacks: false) : host.NotifyStaleTelemetry(false, waitForTechPacks: false));
            await Task.WhenAll(tickA, tickB, disc);

            Assert.Equal(0, viewport.RenderedNodeCount);
            Assert.Equal("", viewport.ActiveHighlightSpan.NodeId);
            Assert.NotEqual(SafetyBannerState.SafeReady, host.LastSafetyBanner.State);
        }
    }

    [Fact]
    public async Task StalePump_ReconnectRace_NeverDisconnectsNewSession()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 25));
        mock.Start();

        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        for (int i = 0; i < 6; i++)
        {
            Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
            await Task.Delay(50);
            client.Disconnect();
            Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
            await Task.Delay(120);
            Assert.True(client.IsConnected, $"Reconnect cycle {i} torn down by stale pump!");
            Assert.Equal(SafetyBannerState.SafeReady, client.LastSafetyBanner.State);
        }
    }

    [AvaloniaFact]
    public async Task PolyScopePanel_OffThreadTelemetryMarshalsSafely_AndPreservesSelectedIndex()
    {
        var tree = new SkillFlowTreeModel();
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_1", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 }));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_2", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.2 }));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_3", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.3 }));

        var panel = new PolyScopeWorkspacePanel(tree);
        Assert.Equal("n_2", panel.SelectDisplayRow(1)?.NodeId);

        var jp = new JointPositionsDto([0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], "tcp", "base", [0, 0, 0], [0, 0, 0], 6, 6, 0, [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        var bs = new BurstStatusExtensionDto(new SourceSpanDto(0, 1, 1, SourceDialectKind.SkillFlowJson, 0, "n_1"), "NONE", "RUNNING", "CONT", true, false, false, true, true, false, false, false, "", HmiUserRoleWire.Operator);
        var snap = new TelemetrySnapshotV11("ipc/1.1", 1, 1, 1000, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.ManualT1, null, bs, null, jp, null, null, null, null, false);

        // Call from background thread pool -> MUST marshal cleanly onto UI thread without throwing AND preserve SelectedIndex on n_2!
        await Task.Run(() => panel.ApplyTelemetrySnapshot(in snap));
        Dispatcher.UIThread.RunJobs();
        Assert.Equal("n_1", panel.HighlightedNodeLabel);
        Assert.Contains("n_2", panel.DisplayedInspectorText);

        // Repeated 25 Hz ticks with unchanged span preserve selection
        await Task.Run(() => panel.ApplyTelemetrySnapshot(in snap));
        Dispatcher.UIThread.RunJobs();
        Assert.Contains("n_2", panel.DisplayedInspectorText);
    }

    [Fact]
    public void SkillFlowTreeModel_MinorParity_TargetPrecedence_WeaveUppercase_Depth32EmptyContainer_AndSetOutTimeout()
    {
        // 1) Invalid higher-precedence TargetQRad with valid TargetXyzRpyMmRad MUST fail Validate()
        var mTarget = new SkillFlowTreeModel();
        mTarget.InsertNode(new SkillFlowTreeNode
        {
            NodeId = "n_bad_t", Kind = SkillFlowNodeKind.MoveL,
            TargetQRad = [double.NaN, 0, 0, 0, 0, 0],
            TargetXyzRpyMmRad = [400, 0, 300, 0, 0, 0]
        });
        Assert.False(mTarget.Validate().Valid);

        // 2) Mixed-case weave pattern serializes as canonical uppercase matching C++ ParseWeaveStr
        var mWeave = new SkillFlowTreeModel();
        mWeave.InsertNode(new SkillFlowTreeNode { NodeId = "n_wv", Kind = SkillFlowNodeKind.WeaveSet, WeavePattern = "Triangular", WeaveAmplitudeMm = 1.5, WeaveWavelengthMm = 8.0 });
        Assert.Contains("\"pattern\":\"TRIANGULAR\"", mWeave.SerializeToSkillFlowJson());

        // 3) Empty IfCondition / WhileBounded at depth 32 MUST be rejected by InsertNode (C++ recurses to depth 33 > 32)
        var deep = new SkillFlowTreeModel();
        string? parent = null;
        for (int d = 0; d < SkillFlowTreeModel.MaxNestingDepth; d++)
        {
            string id = $"k_{d}";
            Assert.True(deep.InsertNode(new SkillFlowTreeNode { NodeId = id, Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 }, parent));
            parent = id;
        }
        Assert.False(deep.InsertNode(new SkillFlowTreeNode { NodeId = "empty_if_32", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 }, parent));
        Assert.False(deep.InsertNode(new SkillFlowTreeNode { NodeId = "empty_wh_32", Kind = SkillFlowNodeKind.WhileBounded, ConditionInPin = 1, MaxLoopIterations = 2 }, parent));
        Assert.True(deep.InsertNode(new SkillFlowTreeNode { NodeId = "leaf_32", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 }, parent));

        // 4) set_out with timeout_sec <= 0 MUST be rejected on DeserializeFromSkillFlowJson (matches C++ compiler)
        Assert.Throws<InvalidDataException>(() => SkillFlowTreeModel.DeserializeFromSkillFlowJson(
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"set_out","node_id":"o1","pin":1,"val":true,"timeout_sec":0}]}"""));

        // 5) MINOR-C4 / SPEC-MINOR-R3-1: Corrupt higher-precedence target_q_rad / target_q_deg MUST fail closed (never fall through to Cartesian)
        Assert.Throws<InvalidDataException>(() => SkillFlowTreeModel.DeserializeFromSkillFlowJson(
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"lin","node_id":"l1","target_q_rad":"corrupt","target_xyz_rpy_mm_rad":[400,0,300,0,0,0]}]}"""));
        Assert.Throws<InvalidDataException>(() => SkillFlowTreeModel.DeserializeFromSkillFlowJson(
            """{"schema_version":"skill-flow/1.0","nodes":[{"type":"lin","node_id":"l2","target_q_deg":123,"target_xyz_rpy_mm_rad":[400,0,300,0,0,0]}]}"""));
    }

    [Fact]
    public async Task RealTcpContention_DeadmanAndFocusUnder50Ms_SubPumpStaleUnder250Ms_AndSharedDeadlinePoll()
    {
        // 1) Real-TCP ZmtpMockServer contention (StaleTelemetry 900ms during SendCommand):
        //    SetTouchDeadmanPosition(Released) < 50 ms, SetWindowFocus(false) < 50 ms, IsConnected/BackendDisplayBadge non-blocking,
        //    autonomous SubPumpLoop locks StaleTelemetry <= 250 ms, and queued fallback JOG_STOP fires when RPC releases _ioLock!
        using (var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30)))
        {
            mock.Start();
            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 2000);
            Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));
            long stopsBefore = client.JogStopDispatchedCount;

            mock.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 900);
            var rpcSw = Stopwatch.StartNew();
            var cmdTask = Task.Run(() => client.SendCommand("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }));

            await Task.Delay(40);
            var dmSw = Stopwatch.StartNew();
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            dmSw.Stop();
            Assert.True(dmSw.Elapsed.TotalMilliseconds < 50.0, $"Real-TCP contended SetTouchDeadmanPosition(Released) took {dmSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");
            Assert.False(client.TouchDeadmanHeld);
            Assert.False(client.IsJogOrBstepActive);

            var focusSw = Stopwatch.StartNew();
            client.SetWindowFocus(false);
            focusSw.Stop();
            Assert.True(focusSw.Elapsed.TotalMilliseconds < 50.0, $"Real-TCP contended SetWindowFocus(false) took {focusSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            var getterSw = Stopwatch.StartNew();
            _ = client.IsConnected;
            _ = client.BackendDisplayBadge;
            _ = client.LastSnapshot;
            getterSw.Stop();
            Assert.True(getterSw.Elapsed.TotalMilliseconds < 50.0, $"Real-TCP contended IsConnected/BackendDisplayBadge blocked for {getterSw.Elapsed.TotalMilliseconds:F2} ms");

            while (rpcSw.ElapsedMilliseconds < 400 && client.LastSafetyBanner.State != SafetyBannerState.StaleTelemetry)
                await Task.Delay(5);
            double staleLockMs = rpcSw.Elapsed.TotalMilliseconds;
            Assert.Equal(SafetyBannerState.StaleTelemetry, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.False(client.IsConnected);
            Assert.True(staleLockMs <= 250.0, $"Autonomous SubPumpLoop took {staleLockMs:F2} ms > 250 ms to lock StaleTelemetry during 900 ms TCP RPC");

            mock.Faults.Clear();
            var cmdRes = await cmdTask;
            Assert.True(cmdRes.Ok, $"{cmdRes.ErrorCode}:{cmdRes.Detail}");

            var stopWaitSw = Stopwatch.StartNew();
            while (stopWaitSw.ElapsedMilliseconds < 500 && client.JogStopDispatchedCount <= stopsBefore)
                await Task.Delay(5);
            Assert.True(client.JogStopDispatchedCount > stopsBefore, "Queued guaranteed JOG_STOP did not fire after contended TCP RPC finished");

            client.SetWindowFocus(true);
            var recovered = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, recovered.Freshness);
            Assert.True(client.IsConnected);
        }

        // 2) Shared-deadline degraded 6-RPC poll (4x85ms slow base RPCs) MUST abort <= 2 RPCs & <= 250 ms
        using (var tr = new SharedDeadlinePollFaultTransport())
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            tr.ResetBaseCount();
            tr.PerBaseRpcDelayMs = 85;
            var sw = Stopwatch.StartNew();
            var snap = client.PollNow();
            sw.Stop();
            Assert.Equal(ConnectionFreshnessState.StaleTelemetry, snap.Freshness);
            Assert.False(client.IsConnected);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.True(tr.BaseRpcCount <= 2, $"Expected shared deadline abort <= 2 RPCs, ran {tr.BaseRpcCount}");
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Degraded 6-RPC poll exceeded 250 ms: {sw.Elapsed.TotalMilliseconds:F2} ms");
        }

        // 3) Shared-deadline mid-poll silent hang (50ms GET_STATUS + hang on GET_IO_STATE) deducts elapsed budget & locks <= 250 ms
        using (var tr = new SharedDeadlinePollFaultTransport())
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            tr.PerBaseRpcDelayMs = 50;
            tr.HangOnRpc = "GET_IO_STATE";
            tr.HangDelayMs = 1000;
            var sw = Stopwatch.StartNew();
            var snap = client.PollNow();
            sw.Stop();
            Assert.Equal(ConnectionFreshnessState.Disconnected, snap.Freshness);
            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.True(tr.LastHangRpcTimeoutMs is > 0 and <= 115, $"Expected shared-deadline timeout <= 115 ms, got {tr.LastHangRpcTimeoutMs} ms");
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Mid-poll silent hang exceeded 250 ms: {sw.Elapsed.TotalMilliseconds:F2} ms");
        }
    }

    [Fact]
    public async Task EmergencyStops_PassWhileStaleWithBoundedTimeout_DrainPendingStopBeforeNewJog_AndEventsOrdered()
    {
        // 1) MAJOR-R3-1: All 4 emergency stops pass while StaleTelemetry (with bounded timeout), while regular commands fail closed
        using (var tr = new ConfigurableFaultTransport())
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250, requestTimeoutMs: 2000))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            tr.ForceWeldStateError = true;
            var staleSnap = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.StaleTelemetry, staleSnap.Freshness);
            Assert.False(client.IsConnected);

            // Regular command MUST be blocked while stale
            var reg = client.SendCommand("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 });
            Assert.False(reg.Ok);
            Assert.Equal("DISCONNECTED", reg.ErrorCode);

            // All 4 emergency stop commands MUST hit the wire with bounded stop timeout (<= 50 ms)
            tr.SentCommands.Clear();
            tr.RecordedTimeouts.Clear();
            foreach (var cmd in new[] { "WELD_ARC_STOP", "STOP_JOB", "JOG_STOP", "ESTOP" })
                _ = client.SendCommand(cmd);
            foreach (var cmd in new[] { "WELD_ARC_STOP", "STOP_JOB", "JOG_STOP", "ESTOP" })
            {
                Assert.Contains(cmd, tr.SentCommands);
                Assert.True(tr.RecordedTimeouts.TryGetValue(cmd, out int t) && t is > 0 and <= 50,
                    $"Emergency stop '{cmd}' timeout was {t} ms (expected 1..50 ms when stale)");
            }
        }

        // 2) MINOR-C1: Pending guaranteed JOG_STOP is drained BEFORE a new JOG_JOINT on wire
        using (var slowGate = new ManualResetEventSlim(false))
        using (var tr = new SlowAndBstepRaceTransport { SlowOverrideGate = slowGate })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, requestTimeoutMs: 1500))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));

            var slowTask = Task.Run(() => client.SetSpeedOverride(0.5));
            Assert.True(await Task.WhenAny(tr.SlowRpcEntered.Task, Task.Delay(1000)) == tr.SlowRpcEntered.Task);

            // Release deadman while _ioLock held -> queues pending guaranteed JOG_STOP
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            slowGate.Set();
            await slowTask;

            // Immediately re-engage deadman & start Jog 2 -> JOG_STOP for Jog 1 MUST precede Jog 2 on wire
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));
            await Task.Delay(80);
            var wire = tr.SnapshotWireCommands();
            int firstJogIdx = wire.IndexOf("JOG_JOINT");
            int lastJogIdx = wire.LastIndexOf("JOG_JOINT");
            Assert.True(firstJogIdx >= 0 && lastJogIdx > firstJogIdx, "Expected two JOG_JOINT commands on wire");
            int stopBetween = wire.FindIndex(firstJogIdx + 1, lastJogIdx - firstJogIdx - 1, c => c == "JOG_STOP");
            Assert.True(stopBetween > firstJogIdx && stopBetween < lastJogIdx, "Expected pending JOG_STOP to drain BEFORE second JOG_JOINT");
            int spuriousStopAfter = wire.FindIndex(lastJogIdx + 1, wire.Count - lastJogIdx - 1, c => c == "JOG_STOP");
            Assert.Equal(-1, spuriousStopAfter);
        }

        // 3) MINOR-C2: Direct SafetyBannerChanged subscriber calling Disconnect() never deadlocks _eventLock vs StopPump()
        using (var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true)))
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            int triggered = 0;
            client.SafetyBannerChanged += (_, _) =>
            {
                if (Interlocked.Exchange(ref triggered, 1) == 0)
                    client.Disconnect();
            };
            var pollTask = Task.Run(() => client.PollNow());
            Assert.True(await Task.WhenAny(pollTask, Task.Delay(1500)) == pollTask, "Re-entrant Disconnect() inside SafetyBannerChanged deadlocked!");
            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
        }
    }

    [AvaloniaFact]
    public async Task CobotShellHost_OverlappingSafeVsEstopTick_DispatchJogStopReentrantDisconnect_AndViewportPostDisposeRegisterMesh()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub");
        var snap = client.PollTelemetrySnapshot(250, includeWave78: true);

        // 1) MAJOR-R3-2: Overlapping ProcessTelemetryTickAsync (Tick 1 SafeReady awaiting slow TechPack vs Tick 2 ConnectedFresh FaultOrEstop)
        using (var vp = new RobotHmi.Cobot.Viewport3D.AvaloniaOpenGlViewportAdapter())
        {
            var host = new CobotShellHost(vp);
            var firstOnlyPack = new FirstCallBlockingTechPack();
            host.RegisterTechPack(firstOnlyPack, ["ipc/1.1"]);

            var activeSpan = new SourceSpanDto(0, 2, 1, SourceDialectKind.SkillFlowJson, 0, "sf_tick1");
            var safeModeSnap = snap with
            {
                OperatingMode = CellOperatingMode.Auto,
                BurstStatus = (snap.BurstStatus ?? new BurstStatusExtensionDto(activeSpan, "NONE", "RUNNING", "CONT", true, false, false, true, true, false, false, false, "", HmiUserRoleWire.Operator)) with { ActiveSpan = activeSpan }
            };
            var estopSpan = new SourceSpanDto(0, 3, 1, SourceDialectKind.SkillFlowJson, 0, "sf_estop");
            var estopSnap = safeModeSnap with
            {
                IoState = snap.IoState! with { EstopActive = true },
                BurstStatus = safeModeSnap.BurstStatus with { ActiveSpan = estopSpan }
            };

            var observedBanners = new List<SafetyBannerState>();
            host.SafetyBannerUpdated += (_, e) => { lock (observedBanners) observedBanners.Add(e.State); };

            var t1 = host.ProcessTelemetryTickAsync(safeModeSnap).AsTask();
            Assert.True(await Task.WhenAny(firstOnlyPack.Entered.Task, Task.Delay(1000)) == firstOnlyPack.Entered.Task);

            // Tick 2 (ConnectedFresh E-Stop) overtakes Tick 1 on the SAME session!
            await host.ProcessTelemetryTickAsync(estopSnap);
            Assert.Equal(SafetyBannerState.FaultOrEstop, host.LastSafetyBanner.State);
            Assert.Equal("sf_estop", vp.ActiveHighlightSpan.NodeId);

            // Release Tick 1 -> MUST NOT overwrite FaultOrEstop or emit SafeReady or overwrite viewport highlight!
            firstOnlyPack.Release.TrySetResult();
            await t1;
            Assert.Equal(SafetyBannerState.FaultOrEstop, host.LastSafetyBanner.State);
            Assert.Equal("sf_estop", vp.ActiveHighlightSpan.NodeId);
            lock (observedBanners) Assert.DoesNotContain(SafetyBannerState.SafeReady, observedBanners);
        }

        // 2) MAJOR-R3-2: dispatchJogStop triggering NotifyDisconnect (and SafetyBannerUpdated re-entering host) MUST NOT deadlock!
        using (var vp = new RobotHmi.Cobot.Viewport3D.AvaloniaOpenGlViewportAdapter())
        {
            var host = new CobotShellHost(vp);
            int reentrantCalls = 0;
            host.SafetyBannerUpdated += (_, _) =>
            {
                _ = host.CurrentMode;
                if (Interlocked.Increment(ref reentrantCalls) == 1) _ = host.BackendDisplayBadge;
            };
            var tickTask = Task.Run(async () =>
            {
                var estopSnap = snap with { IoState = snap.IoState! with { EstopActive = true } };
                await host.ProcessTelemetryTickAsync(estopSnap, isJogging: true,
                    dispatchJogStop: () => host.NotifyDisconnect(wasJogging: true, waitForTechPacks: false));
            });
            Assert.True(await Task.WhenAny(tickTask, Task.Delay(1500)) == tickTask, "dispatchJogStop -> NotifyDisconnect deadlocked CobotShellHost!");
            Assert.Equal(SafetyBannerState.UnknownDisconnected, host.LastSafetyBanner.State);
            Assert.Equal(0, vp.RenderedNodeCount);

            var staleTask = Task.Run(() => host.NotifyStaleTelemetry(wasJogging: true,
                dispatchJogStop: () => host.NotifyDisconnect(wasJogging: true, waitForTechPacks: false), waitForTechPacks: false));
            Assert.True(await Task.WhenAny(staleTask, Task.Delay(1500)) == staleTask, "NotifyStaleTelemetry dispatchJogStop -> NotifyDisconnect deadlocked!");
            Assert.Equal(SafetyBannerState.UnknownDisconnected, host.LastSafetyBanner.State);
        }

        // 3) MINOR-C4: AvaloniaOpenGlViewportAdapter.RegisterMesh after Dispose() is safely ignored (no mutation / no throw)
        var mesh = new TriangleMesh3D("m",
            [new System.Numerics.Vector3(0, 0, 0), new System.Numerics.Vector3(10, 0, 0), new System.Numerics.Vector3(0, 10, 0)],
            [System.Numerics.Vector3.UnitZ, System.Numerics.Vector3.UnitZ, System.Numerics.Vector3.UnitZ],
            [0, 1, 2], 1, new Vec3d(0, 0, 0), new Vec3d(10, 10, 0));
        using var disposedVp = new RobotHmi.Cobot.Viewport3D.AvaloniaOpenGlViewportAdapter();
        disposedVp.Dispose();
        disposedVp.RegisterMesh("after_dispose", mesh);
        Assert.Equal(0, disposedVp.RenderedNodeCount);
    }

    [Fact]
    public async Task Round4Audit_Bug1_SubPumpKeepaliveWireDisconnect_DoesNotDeadlockStopPumpOnReentrantDisconnect()
    {
        // BUG 1: SubPumpLoop wire disconnect inside TickKeepaliveLocked MUST propagate fromPump:true to FlushPendingWireDisconnectBanner
        // so a concurrent SafetyBannerChanged subscriber calling Disconnect() exits StopPump() immediately (< 200 ms, NOT 500 ms deadlock timeout)!
        long fakeNowMs = 1000;
        var enteredBanner = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var triggerDisconnect = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        using var tr = new PumpKeepaliveDisconnectTransport();
        using var client = new CobotDaemonClient(tr, staleTimeoutMs: 250, requestTimeoutMs: 1500, nowMs: () => Interlocked.Read(ref fakeNowMs));
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));

        int focusThreadId = 0, armed = 0;
        double disconnectElapsedMs = -1;
        client.SafetyBannerChanged += (_, _) =>
        {
            if (Environment.CurrentManagedThreadId == Volatile.Read(ref focusThreadId) &&
                Interlocked.Exchange(ref armed, 1) == 0)
            {
                enteredBanner.TrySetResult();
                triggerDisconnect.Task.Wait(1500);
                var sw = Stopwatch.StartNew();
                client.Disconnect();
                sw.Stop();
                disconnectElapsedMs = sw.Elapsed.TotalMilliseconds;
            }
        };

        // 1) Hold _eventLock inside SafetyBannerChanged on focusTask (_deadmanLock and _ioLock are FREE!)
        var focusTask = Task.Run(() =>
        {
            Volatile.Write(ref focusThreadId, Environment.CurrentManagedThreadId);
            client.SetWindowFocus(true);
        });
        Assert.True(await Task.WhenAny(enteredBanner.Task, Task.Delay(1000)) == enteredBanner.Task);

        // 2) Advance clock so SubPumpLoop executes TickKeepaliveLocked -> throws IOException -> FlushPendingWireDisconnectBanner
        //    (Must NOT be starved by _eventLock before TickKeepaliveLocked, and must pass fromPump:true so StopPump() exits immediately!)
        Interlocked.Add(ref fakeNowMs, 120);
        Assert.True(await Task.WhenAny(tr.KeepaliveThrew.Task, Task.Delay(1000)) == tr.KeepaliveThrew.Task);
        await Task.Delay(25);

        triggerDisconnect.TrySetResult();
        Assert.True(await Task.WhenAny(focusTask, Task.Delay(2000)) == focusTask);
        Assert.True(disconnectElapsedMs is >= 0 and < 200.0,
            $"StopPump() AB-BA deadlock detected! Disconnect() took {disconnectElapsedMs:F2} ms (expected < 200 ms, hit 500 ms StopPump timeout)");
    }

    [Fact]
    public void Round4Audit_Bug2_ReentrantFocusInSafetyBannerChanged_DoesNotDropFreshTelemetryUpdated()
    {
        // BUG 2: Re-entrant SetWindowFocus(true) inside SafetyBannerChanged MUST NOT drop TelemetryUpdated for a fresh poll!
        using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client = new CobotDaemonClient(tr, staleTimeoutMs: 250);
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        int bannerCount = 0, telemetryCount = 0;
        bool reenterFocus = true;
        client.SafetyBannerChanged += (_, _) =>
        {
            Interlocked.Increment(ref bannerCount);
            if (reenterFocus)
            {
                reenterFocus = false;
                client.SetWindowFocus(true);
            }
        };
        client.TelemetryUpdated += (_, snap) =>
        {
            if (snap.Freshness == ConnectionFreshnessState.ConnectedFresh)
                Interlocked.Increment(ref telemetryCount);
        };
        var polled = client.PollNow();
        Assert.Equal(ConnectionFreshnessState.ConnectedFresh, polled.Freshness);
        Assert.True(Volatile.Read(ref bannerCount) >= 1);
        Assert.True(Volatile.Read(ref telemetryCount) >= 1,
            "TelemetryUpdated was silently dropped when SafetyBannerChanged triggered SetWindowFocus(true)!");
    }

    [Fact]
    public async Task Round4Audit_Bug6_SendCommand_DrainsPendingJogStopBeforeStartHoming_NeverCancelsSubsequentMotion()
    {
        // BUG 6 (caught in Live 3-Process E2E Run 3/3): If a queued guaranteed JOG_STOP is pending when SendCommand("START_HOMING")
        // acquires _ioLock, JOG_STOP MUST drain BEFORE START_HOMING on the wire — otherwise the late JOG_STOP aborts START_HOMING!
        for (int round = 0; round < 5; round++)
        {
            using var slowGate = new ManualResetEventSlim(false);
            using var tr = new SlowAndBstepRaceTransport { SlowOverrideGate = slowGate };
            using var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, requestTimeoutMs: 1500);
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));

            var slowTask = Task.Run(() => client.SetSpeedOverride(0.5));
            Assert.True(await Task.WhenAny(tr.SlowRpcEntered.Task, Task.Delay(1000)) == tr.SlowRpcEntered.Task);

            // Release deadman while _ioLock held -> queues pending guaranteed JOG_STOP
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);

            // Queue START_HOMING right behind _ioLock, then release slow RPC
            var homeTask = Task.Run(() => client.SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 }));
            await Task.Delay(25);
            slowGate.Set();
            await Task.WhenAll(slowTask, homeTask);
            await Task.Delay(60);

            var wire = tr.SnapshotWireCommands();
            int homeIdx = wire.LastIndexOf("START_HOMING");
            int stopIdx = wire.LastIndexOf("JOG_STOP");
            Assert.True(homeIdx >= 0, "Expected START_HOMING on wire");
            Assert.True(stopIdx >= 0 && stopIdx < homeIdx,
                $"Round {round}: Late queued JOG_STOP fired AFTER START_HOMING (stopIdx={stopIdx}, homeIdx={homeIdx})!");
        }
    }

    [Fact]
    public async Task Round4Audit_Bug3And4_PendingStopOnDisconnect_BackwardTraceFailClosed_AndPollEdgeBranches()
    {
        // 1) BUG 3B: Disconnect() while a pending guaranteed JOG_STOP is queued MUST dispatch JOG_STOP before closing socket
        for (int round = 0; round < 5; round++)
        {
            using var slowGate = new ManualResetEventSlim(false);
            using var tr = new SlowAndBstepRaceTransport { SlowOverrideGate = slowGate };
            using var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, requestTimeoutMs: 1500);
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));

            var slowTask = Task.Run(() => client.SetSpeedOverride(0.5));
            Assert.True(await Task.WhenAny(tr.SlowRpcEntered.Task, Task.Delay(1000)) == tr.SlowRpcEntered.Task);

            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            Assert.False(client.IsJogOrBstepActive);

            var discTask = Task.Run(() => client.Disconnect());
            await Task.Delay(25);
            slowGate.Set();
            await Task.WhenAll(slowTask, discTask);

            Assert.Contains("JOG_STOP", tr.SnapshotWireCommands());
            Assert.False(client.IsConnected);
        }

        // 2) BUG 4B: GetBackwardTraceState transport failure while jogging fails closed without recursive JOG_STOP on faulted wire
        using (var tr = new PollEdgeBranchTransport { ThrowOnBackwardTrace = true })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 4.0, 0.05));
            int stopsBefore = tr.CommandCount("JOG_STOP");
            Assert.Null(client.GetBackwardTraceState());
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.False(client.IsConnected);
            Assert.Equal(stopsBefore, tr.CommandCount("JOG_STOP"));
        }

        // 2b) BUG 4C: Blackholed JOG_JOINT during TryBeginMixedJointJog MUST bound _deadmanLock hold so SetTouchDeadmanPosition(Released) < 50 ms
        using (var tr = new PollEdgeBranchTransport { BlackholeJogJoint = true })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            var jogTask = Task.Run(() => client.TryBeginMixedJointJog(0, 4.0, 0.05));
            Assert.True(await Task.WhenAny(tr.JogJointEntered.Task, Task.Delay(1000)) == tr.JogJointEntered.Task);

            var relSw = Stopwatch.StartNew();
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            relSw.Stop();
            Assert.False(await jogTask);
            Assert.InRange(tr.LastJogJointTimeoutMs, 1, 20);
            Assert.True(relSw.Elapsed.TotalMilliseconds < 50.0, $"Blackholed JOG_JOINT held _deadmanLock for {relSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");
            Assert.False(client.IsJogOrBstepActive);
            Assert.False(client.TouchDeadmanHeld);
        }

        // 3) PollTelemetryWithWave78IoLocked edge branches:
        //    (a) st.Configured == false -> Connects, locks MotionLocked (UNCONFIGURED), blocks Jog & #BSTEP
        using (var tr = new PollEdgeBranchTransport { ForceUnconfigured = true })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            Assert.Equal(SafetyBannerState.StaleTelemetry, client.LastSafetyBanner.State);
            Assert.Equal("UNCONFIGURED", client.LastSafetyBanner.Reason);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.False(client.TryBeginMixedJointJog(0, 4.0, 0.05));
            Assert.False(client.StepBackwardHoldLease(200, 50.0).Ok);
        }

        //    (b) UNSUPPORTED_COMMAND on optional GET_WELD_STATE / GET_WAVE7 / GET_WAVE8 still produces ConnectedFresh
        using (var tr = new PollEdgeBranchTransport { UnsupportedOptionalRpcs = true })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            Assert.True(client.IsConnected);
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, client.LastSnapshot.Freshness);
            Assert.Null(client.LastSnapshot.WeldState);
            Assert.Null(client.LastSnapshot.BurstWeldState);
            Assert.Null(client.LastSnapshot.Wave7);
            Assert.Null(client.LastSnapshot.Wave8);
            Assert.False(CobotDaemonClient.IsArcOff(client.LastSnapshot));
        }

        //    (c) Long printable 300-char last_logbook_message accepted via compat truncation; malformed burstExt rejected fail-closed
        using (var tr = new PollEdgeBranchTransport { LongLogbookLen = 300 })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250))
        {
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            Assert.True(client.IsConnected);
            Assert.NotNull(client.LastSnapshot.Wave8);

            tr.MalformedBurstExt = true;
            var bad = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.StaleTelemetry, bad.Freshness);
            Assert.True(client.LastSafetyBanner.MotionLocked);
        }
    }

    [AvaloniaFact]
    public async Task Round4Audit_Bug5_ShellHost_SkipsDuplicateTechPackCallbackAfterDisconnect_AndResetsCia402OnDisconnectedTick()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub");
        var snap = client.PollTelemetrySnapshot(250, includeWave78: true);

        using var vp = new RobotHmi.Cobot.Viewport3D.AvaloniaOpenGlViewportAdapter();
        var host = new CobotShellHost(vp);
        var counterPack = new CountingEmergencyTechPack();
        host.RegisterTechPack(counterPack, ["ipc/1.1"]);

        // 1) BUG 5A: dispatchJogStop calling NotifyDisconnect MUST NOT invoke OnEmergencyOrModeChangeAsync a second time for the invalidated tick
        var estopSnap = snap with { IoState = snap.IoState! with { EstopActive = true } };
        await host.ProcessTelemetryTickAsync(estopSnap, isJogging: true,
            dispatchJogStop: () => host.NotifyDisconnect(wasJogging: true, waitForTechPacks: true));
        Assert.Equal(1, counterPack.EmergencyCalls);

        // 2) BUG 5B: Disconnected snapshot via ProcessTelemetryTickAsync MUST reset session backend badge for next SIM session
        var hwSnap = snap with
        {
            Status = snap.Status! with
            {
                BackendKind = ControllerCapabilityConstants.BackendEtherCatCia402,
                DriverFamily = ControllerCapabilityConstants.DriverEtherCatCia402,
                ExecutionModel = ControllerCapabilityConstants.ExecutionCyclicSetpoint,
                HardwareValidated = true
            },
            Wave8 = snap.Wave8! with { Cia402Armed = true, Cia402OperationEnabled = true }
        };
        await host.ProcessTelemetryTickAsync(hwSnap);
        Assert.Equal(CobotShellHost.BadgeHwCia402, host.BackendDisplayBadge);

        var discSnap = snap with { Freshness = ConnectionFreshnessState.Disconnected };
        await host.ProcessTelemetryTickAsync(discSnap);
        Assert.Equal(CobotShellHost.BadgeDisconnected, host.BackendDisplayBadge);

        await host.ProcessTelemetryTickAsync(snap);
        Assert.Equal(CobotShellHost.BadgeSim, host.BackendDisplayBadge);
    }

    private sealed class PumpKeepaliveDisconnectTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public TaskCompletionSource KeepaliveThrew { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "JOG_KEEPALIVE")
            {
                KeepaliveThrew.TrySetResult();
                throw new IOException("simulated_keepalive_drop");
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class PollEdgeBranchTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private readonly object _sync = new();
        private readonly List<string> _cmds = [];
        public bool ThrowOnBackwardTrace { get; set; }
        public bool BlackholeJogJoint { get; set; }
        public bool ForceUnconfigured { get; set; }
        public bool UnsupportedOptionalRpcs { get; set; }
        public int LongLogbookLen { get; set; }
        public bool MalformedBurstExt { get; set; }
        public int LastJogJointTimeoutMs { get; private set; }
        public TaskCompletionSource JogJointEntered { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public int CommandCount(string cmd) { lock (_sync) return _cmds.Count(c => c == cmd); }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            lock (_sync) _cmds.Add(type);
            if (ThrowOnBackwardTrace && type == "GET_BACKWARD_TRACE_STATE")
                throw new InvalidDataException("corrupt_bstep_trace_frame");
            if (BlackholeJogJoint && type == "JOG_JOINT")
            {
                LastJogJointTimeoutMs = timeoutMs;
                JogJointEntered.TrySetResult();
                using var stall = new ManualResetEventSlim(false);
                stall.Wait(Math.Max(1, timeoutMs));
                throw new TimeoutException($"Simulated blackholed JOG_JOINT ({timeoutMs}ms)");
            }
            if (UnsupportedOptionalRpcs && type is "GET_WELD_STATE" or "GET_WAVE7_CELL_SPLINE_STATE" or "GET_WAVE8_CELL_OPS_STATE")
                return new(SchemaVersion, "ERROR", cid, 5000, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND", ["detail"] = "unsupported" });
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (type == "GET_STATUS" && env.IsOk)
            {
                if (ForceUnconfigured)
                {
                    var pl = (JsonObject)env.Payload.DeepClone();
                    pl["configured"] = false;
                    return env with { Payload = pl };
                }
                if (MalformedBurstExt)
                {
                    var pl = (JsonObject)env.Payload.DeepClone();
                    pl["active_span"] = "not_an_object";
                    return env with { Payload = pl };
                }
            }
            if (type == "GET_WAVE8_CELL_OPS_STATE" && env.IsOk && LongLogbookLen > 0)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["last_logbook_message"] = new string('A', LongLogbookLen);
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class CountingEmergencyTechPack : ITechPack
    {
        private int _calls;
        public int EmergencyCalls => Volatile.Read(ref _calls);
        public TechPackDescriptor Descriptor { get; } = new("pack.test.count", "Count", "0.1.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("cobot/count", "Count", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
        {
            Interlocked.Increment(ref _calls);
            return ValueTask.CompletedTask;
        }
    }

    private sealed class SharedDeadlinePollFaultTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private int _baseRpcCount, _targetThreadId = Environment.CurrentManagedThreadId;
        public int PerBaseRpcDelayMs { get; set; }
        public string? HangOnRpc { get; set; }
        public int HangDelayMs { get; set; } = 1000;
        public int LastHangRpcTimeoutMs { get; private set; }
        public int BaseRpcCount => Volatile.Read(ref _baseRpcCount);
        public void ResetBaseCount() { Volatile.Write(ref _targetThreadId, Environment.CurrentManagedThreadId); Interlocked.Exchange(ref _baseRpcCount, 0); }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (Environment.CurrentManagedThreadId == Volatile.Read(ref _targetThreadId) &&
                type is "GET_STATUS" or "GET_IO_STATE" or "GET_JOINT_POSITIONS" or "GET_WELD_STATE")
                Interlocked.Increment(ref _baseRpcCount);
            if (HangOnRpc == type)
            {
                LastHangRpcTimeoutMs = timeoutMs;
                Thread.Sleep(Math.Min(HangDelayMs, timeoutMs));
                if (HangDelayMs >= timeoutMs)
                {
                    _inner.Disconnect();
                    throw new TimeoutException($"Simulated RPC timeout ({timeoutMs}ms) on {type}");
                }
            }
            else if (PerBaseRpcDelayMs > 0 && type is "GET_STATUS" or "GET_IO_STATE" or "GET_JOINT_POSITIONS" or "GET_WELD_STATE")
            {
                Thread.Sleep(PerBaseRpcDelayMs);
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class FirstCallBlockingTechPack : ITechPack
    {
        private int _calls;
        public TaskCompletionSource Entered { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public TaskCompletionSource Release { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public TechPackDescriptor Descriptor { get; } = new("pack.test.firstblock", "FirstBlock", "0.1.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("cobot/firstblock", "FirstBlock", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
            => sceneOverlay.AddObb(new SceneObb3D("tick_obb", "WorldObstacle", "fixture", new Vec3d(100, 0, 100), new Vec3d(20, 20, 20), Mat3d.Identity, false));
        public async ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
        {
            if (Interlocked.Increment(ref _calls) == 1)
            {
                Entered.TrySetResult();
                await Release.Task.WaitAsync(TimeSpan.FromSeconds(2), ct);
            }
        }
    }

    private sealed class SlowAndBstepRaceTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private readonly object _logSync = new();
        private readonly List<string> _wireCommands = [];
        private int _lastJogStopTimeoutMs, _lastKeepaliveTimeoutMs;
        public int SlowOverrideMs { get; set; }
        public ManualResetEventSlim? SlowOverrideGate { get; set; }
        public ManualResetEventSlim? BstepProceedGate { get; set; }
        public bool BlackholeJogStop { get; set; }
        public bool BlackholeKeepalive { get; set; }
        public int LastJogStopTimeoutMs => Volatile.Read(ref _lastJogStopTimeoutMs);
        public int LastKeepaliveTimeoutMs => Volatile.Read(ref _lastKeepaliveTimeoutMs);
        public TaskCompletionSource SlowRpcEntered { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public TaskCompletionSource BstepEnteredWire { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public TaskCompletionSource KeepaliveEnteredWire { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public List<string> SnapshotWireCommands() { lock (_logSync) return [.. _wireCommands]; }
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            lock (_logSync) _wireCommands.Add(type);
            if (type == "SET_SPEED_OVERRIDE")
            {
                if (SlowOverrideGate is { } sGate) { SlowRpcEntered.TrySetResult(); sGate.Wait(2000); }
                else if (SlowOverrideMs > 0) { SlowRpcEntered.TrySetResult(); Thread.Sleep(SlowOverrideMs); }
            }
            if (type == "STEP_BACKWARD_HOLD_LEASE" && BstepProceedGate is { } gate)
            {
                BstepEnteredWire.TrySetResult();
                gate.Wait(2000);
            }
            if (type == "JOG_KEEPALIVE")
            {
                Volatile.Write(ref _lastKeepaliveTimeoutMs, timeoutMs);
                if (BlackholeKeepalive)
                {
                    KeepaliveEnteredWire.TrySetResult();
                    using var stall = new ManualResetEventSlim(false);
                    stall.Wait(Math.Max(1, timeoutMs));
                    throw new TimeoutException($"Simulated blackholed JOG_KEEPALIVE timeout ({timeoutMs} ms).");
                }
            }
            if (type == "JOG_STOP")
            {
                Volatile.Write(ref _lastJogStopTimeoutMs, timeoutMs);
                if (BlackholeJogStop)
                {
                    using var stall = new ManualResetEventSlim(false);
                    stall.Wait(Math.Max(1, timeoutMs));
                    throw new TimeoutException($"Simulated blackholed REP socket timeout ({timeoutMs} ms).");
                }
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class ControllableSpanAndStaleTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        public string ActiveSpanNodeId { get; set; } = "";
        public volatile bool ForceStaleStatus;
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (ForceStaleStatus && type == "GET_STATUS")
                return new(SchemaVersion, "ERROR", cid, 5000, new JsonObject { ["ok"] = false, ["error_code"] = "STALE_SIM", ["detail"] = "simulated_stale" });
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (type == "GET_STATUS" && env.IsOk && !string.IsNullOrEmpty(ActiveSpanNodeId))
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["active_span"] = new JsonObject
                {
                    ["module_id"] = 0, ["line_no"] = 2, ["col_no"] = 1,
                    ["dialect"] = "SKILL_FLOW_JSON", ["flags"] = 0, ["node_id"] = ActiveSpanNodeId
                };
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class BlockingModeTechPack : ITechPack
    {
        public TaskCompletionSource Entered { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public TaskCompletionSource Release { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public TechPackDescriptor Descriptor { get; } = new("pack.test.blockmode", "BlockMode", "0.1.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("cobot/blockmode", "BlockMode", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
            => sceneOverlay.AddObb(new SceneObb3D("ghost_obb", "WorldObstacle", "fixture", new Vec3d(100, 0, 100), new Vec3d(20, 20, 20), Mat3d.Identity, false));
        public async ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
        {
            Entered.TrySetResult();
            await Release.Task.WaitAsync(TimeSpan.FromSeconds(2), ct);
        }
    }

    private sealed class ConfigurableFaultTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private bool _postTypedSkillArcOn, _postTypedSkillStale;
        public Func<Exception>? BstepExceptionFactory { get; set; }
        public Func<Exception>? CommandExceptionFactory { get; set; }
        public bool BstepAtTraceStart { get; set; }
        public bool ForceWeldArcOn { get; set; }
        public bool ForceWeldStateError { get; set; }
        public string TypedSkillReplyMode { get; set; } = "";
        public List<string> SentCommands { get; } = [];
        public Dictionary<string, int> RecordedTimeouts { get; } = new(StringComparer.Ordinal);
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            SentCommands.Add(type);
            RecordedTimeouts[type] = timeoutMs;
            if (BstepExceptionFactory is not null && type == "STEP_BACKWARD_HOLD_LEASE")
                throw BstepExceptionFactory();
            if (CommandExceptionFactory is not null && type == "SET_SPEED_OVERRIDE")
                throw CommandExceptionFactory();
            if (BstepAtTraceStart && type == "STEP_BACKWARD_HOLD_LEASE")
            {
                var bEnv = _inner.SendRequest(type, cid, payload, timeoutMs);
                var pl = (JsonObject)bEnv.Payload.DeepClone();
                pl["at_trace_start"] = true;
                return bEnv with { Payload = pl };
            }
            if (type == "EXECUTE_TYPED_SKILL" && !string.IsNullOrEmpty(TypedSkillReplyMode))
            {
                if (TypedSkillReplyMode == "arc_true")
                    return new(SchemaVersion, "TYPED_SKILL_EXECUTED", cid, 5001, new JsonObject { ["ok"] = true, ["skill_id"] = "s", ["arc_enabled"] = true });
                if (TypedSkillReplyMode == "arc_missing")
                    return new(SchemaVersion, "TYPED_SKILL_EXECUTED", cid, 5001, new JsonObject { ["ok"] = true, ["skill_id"] = "s" });
                if (TypedSkillReplyMode == "arc_false_but_flip_telemetry")
                {
                    _postTypedSkillArcOn = true;
                    return new(SchemaVersion, "TYPED_SKILL_EXECUTED", cid, 5001, new JsonObject { ["ok"] = true, ["skill_id"] = "s", ["arc_enabled"] = false });
                }
                if (TypedSkillReplyMode == "arc_false_but_stale_after")
                {
                    _postTypedSkillStale = true;
                    return new(SchemaVersion, "TYPED_SKILL_EXECUTED", cid, 5001, new JsonObject { ["ok"] = true, ["skill_id"] = "s", ["arc_enabled"] = false });
                }
                if (TypedSkillReplyMode == "arc_false_clean")
                    return new(SchemaVersion, "TYPED_SKILL_EXECUTED", cid, 5001, new JsonObject { ["ok"] = true, ["skill_id"] = "s", ["arc_enabled"] = false });
            }
            if ((_postTypedSkillStale || ForceWeldStateError) && type == "GET_WELD_STATE")
                return new(SchemaVersion, "ERROR", cid, 5002, new JsonObject { ["ok"] = false, ["error_code"] = "INTERNAL_ERROR", ["detail"] = "stale_weld_state" });
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if ((ForceWeldArcOn || _postTypedSkillArcOn) && type == "GET_WELD_STATE" && env.IsOk)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["arc_on"] = true; pl["arc_cmd"] = true;
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class SlowDisconnectTechPack(Action onDone) : ITechPack
    {
        public TechPackDescriptor Descriptor { get; } = new("pack.test.slow", "Slow", "0.1.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("cobot/slow", "Slow", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public async ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
        {
            await Task.Delay(60, ct);
            onDone();
        }
    }

    private sealed class FaultingBstepTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool ThrowOnBstep { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (ThrowOnBstep && type == "STEP_BACKWARD_HOLD_LEASE")
            {
                _inner.Disconnect();
                throw new IOException("simulated_socket_drop_during_bstep");
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class YieldingOverlayTechPack : ITechPack
    {
        public bool OverlayClearedOnDisconnect { get; private set; }
        public TechPackDescriptor Descriptor { get; } = new("pack.test.yielding", "Yielding", "0.1.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("cobot/yielding", "Yielding", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public async ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
        {
            await Task.Yield();
            OverlayClearedOnDisconnect = true;
        }
    }
}
