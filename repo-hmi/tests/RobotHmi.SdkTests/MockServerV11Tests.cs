using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Text.Json.Nodes;
using RobotHmi.MockServer;
using RobotHmi.Protocol;

namespace RobotHmi.SdkTests;

internal static class MockServerV11Tests
{
    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    { if (!cond) throw new InvalidOperationException("MOCKSERVER TEST FAILED: " + msg); }

    public static void RunAll()
    {
        TestPendantViewModelOverTcpZmtpMockServerOffline();
        TestPendantViewModelOverInMemoryMockTransportAndFaults();
        TestZmtpIpcV11ClientAll31CommandsAndFaultScenarios();
        TestRound2MockServerRegressions();
        Console.WriteLine("[B23-U2] MockServer v1.1 offline tests PASSED");
    }

    private static void TestPendantViewModelOverTcpZmtpMockServerOffline()
    {
        using var server = new ZmtpMockServer(new MockServerOptions(InitialModelId: "robot_package_e2_valid", StartHomed: true));
        server.Start();
        Check(server.RepEndpoint.StartsWith("tcp://127.0.0.1:", StringComparison.Ordinal) && server.PubEndpoint.StartsWith("tcp://127.0.0.1:", StringComparison.Ordinal));

        using var vm = new PendantViewModel(staleTimeoutMs: 500, keepaliveIntervalMs: 80);
        Check(vm.Connect(server.RepEndpoint, server.PubEndpoint, 2000), "PendantViewModel connects to ZmtpMockServer");
        Check(vm.IsTelemetryFresh && vm.Configured && vm.IsHomed && vm.HasAuthoritativeIo && vm.HasValidJointPose);
        Check(vm.HasValidWeldState && vm.HasValidScanState && vm.HasValidDataPlane && vm.HasValidExternalAxes);
        Check(vm.HasValidSeamTracking && vm.HasValidWorkcell6d && vm.HasValidMultiSeamZone && vm.HasValidWave7Cell && vm.HasValidWave8Ops);
        Check(vm.RefreshCatalogAndTools() && vm.CatalogModels.Count >= 2 && vm.ToolItems.Count >= 1);

        // Deadman jog + keepalive + stop offline over real TCP ZMTP 3.0
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 5.0, 0.10) && vm.IsJogActive);
        vm.PollTelemetryCycle();
        vm.ReleaseJog();
        vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && vm.JointDeg[0] > 4.5);

        // Teach & job flow offline
        Check(vm.RecordWaypoint("JOINT", 0.5) && vm.RecordedWaypoints == 1);
        Check(vm.SaveTeachPath("mock_job_1", clearAfterSave: true) && vm.RecordedWaypoints == 0);
        Check(vm.SetOperationMode("AUTO") && vm.LoadJob("mock_job_1") && vm.StartJob(false) && vm.JobState == "COMPLETED");
        Check(vm.SetOperationMode("MANUAL_T1"));

        // Sudden disconnect F058 <= 250ms while jogging
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(1, 2.0, 0.10) && vm.IsJogActive);
        var sw = Stopwatch.StartNew();
        server.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        vm.PollTelemetryCycle();
        sw.Stop();
        Check(!vm.IsTelemetryFresh && vm.SafetyBanner == PendantViewModel.UnknownCommsBanner && !vm.IsJogActive && sw.ElapsedMilliseconds <= 250,
            $"F058 disconnect transition took {sw.ElapsedMilliseconds}ms");
    }

    private static void TestPendantViewModelOverInMemoryMockTransportAndFaults()
    {
        using var tr = new InMemoryMockTransport();
        using var vm = new PendantViewModel(tr, staleTimeoutMs: 500, keepaliveIntervalMs: 80);
        Check(vm.Connect("inmem://rep", "inmem://pub") && vm.IsSystemSafeReady);

        // Fault: ZoneViolation
        tr.Faults.Inject(MockFaultScenario.ZoneViolation);
        vm.PollTelemetryCycle();
        Check(vm.MultiSeamZoneState is { LastZoneVerdict: "CARTESIAN_ZONE_VIOLATION", LastViolatedZoneId: 1 } && vm.WorkspaceZoneBadgeText.Contains("VIOLATION"));

        // Fault: BeadReject (blocks motion until 2-step T1 ack)
        tr.Faults.Inject(MockFaultScenario.BeadReject);
        vm.PollTelemetryCycle();
        Check(vm.Wave8OpsState is { BeadRejectLatched: true } && vm.IsWave8MotionBlocked && vm.Wave8OpsBadgeText == "WAVE 8: BEAD REJECT!");
        vm.OperatorBeadDefectConfirmed = true;
        Check(vm.AckBeadDefectInT1() && !vm.IsWave8MotionBlocked);

        // Fault: PerceptionOfflineF068
        tr.Faults.Inject(MockFaultScenario.PerceptionOfflineF068);
        vm.PollTelemetryCycle();
        Check(vm.ScanState is { PerceptionOnline: false } && vm.Wave8OpsState is { PerceptionOnline: false });

        // Fault: AutExtSafeStop
        tr.Faults.Inject(MockFaultScenario.AutExtSafeStop);
        vm.PollTelemetryCycle();
        Check(vm.OperationMode == "EXT" && vm.Wave7CellState is { UserSafClosed: false, AutExtFaultCode: "USER_SAF_OPEN" });

        // Fault: EstopActive -> Clear -> 2-step ack
        tr.Faults.Inject(MockFaultScenario.EstopActive);
        vm.PollTelemetryCycle();
        Check(vm.EstopActive && vm.RunnerState == "FAULT_LATCHED" && !vm.CanAcknowledgeFault);
        tr.Faults.Clear();
        vm.PollTelemetryCycle();
        Check(!vm.EstopActive && vm.IsSystemSafeReady);

        // Fault: DriveFault
        tr.Faults.Inject(MockFaultScenario.DriveFault);
        vm.PollTelemetryCycle();
        Check(vm.DriveFaultPinActive && vm.DriveFaultLatched && vm.RunnerState == "FAULT_LATCHED");
        tr.Faults.Clear();

        // Verify JOG_STOP dispatched on safety fault while connected AND SuddenDisconnect clears jog + sets UNKNOWN banner
        vm.PollTelemetryCycle();
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 1.5, 0.10) && vm.IsJogActive);
        vm.OnWindowDeactivated();
        Check(!vm.IsJogActive && tr.SentCommands.Contains("JOG_STOP"));
        vm.PollTelemetryCycle();
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 1.5, 0.10) && vm.IsJogActive);
        tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        vm.PollTelemetryCycle();
        Check(!vm.IsTelemetryFresh && !vm.IsJogActive && vm.SafetyBanner == PendantViewModel.UnknownCommsBanner);
    }

    private static void TestZmtpIpcV11ClientAll31CommandsAndFaultScenarios()
    {
        using var server = new ZmtpMockServer();
        server.Start();
        using var cli = new ZmtpIpcV11Client(staleTimeoutMs: 250);
        var hello = cli.Connect(server.RepEndpoint, server.PubEndpoint, 2000, IpcCodec.SchemaV11);
        Check(hello.NegotiatedVersion == "ipc/1.1");

        // Negative safety override trap
        var trap = cli.SendRaw("OVERRIDE_SAFETY");
        Check(!trap.IsOk && trap.ErrorCode == "FORBIDDEN_SAFETY_OVERRIDE");

        // Group B1 (all 9)
        var p1 = cli.CreateProgram("p1", "Prog 1", SourceDialectKind.KrlSrc, "DEF MAIN()\nEND\n");
        Check(p1 is { ProgramId: "p1", SavedRevision: 1UL });
        Check(cli.DuplicateProgram("p1", "p2", "Prog 2") is { ProgramId: "p2" });
        Check(cli.RenameProgram("p2", "p3", "Prog 3") is { ProgramId: "p3" });
        Check(cli.ArchiveProgram("p3", true) is { ArchiveSha256.Length: 64 });
        Check(cli.ListPrograms(includeArchived: false) is { Programs.Count: 1 });
        Check(cli.GetProgramSource("p1") is { SrcSource: "DEF MAIN()\nEND\n" });
        Check(cli.SaveProgramSource("p1", 99UL, "DEF M()\nEND\n") is null); // CAS fail
        var p1Saved = cli.SaveProgramSource("p1", 1UL, "DEF MAIN()\n$OUT[2]=TRUE\nEND\n");
        Check(p1Saved is { SavedRevision: 2UL });
        Check(cli.CompileBurstProgram(new JsonObject { ["program_id"] = "p1" }) is { SchemaVersion: "burst-ir/1.0" });
        Check(cli.DeleteProgram("p3", 2UL) is { Deleted: true });

        // Group B2 (all 5)
        Check(cli.SelectProgramBco("p1", bcoConfirmed: false) is { BcoComplete: false, OrchestratorState: "LOADED_BCO_REQUIRED" });
        Check(cli.BlockSelectLine(2, bcoConfirmed: true) is { Pc: 2u, BcoComplete: true, OrchestratorState: "READY" });
        Check(cli.SetStepMode("#BSTEP") == "BSTEP" && cli.SetStepMode("#GO") == "GO");
        // Live weld START_JOB in MANUAL_T1 must be forbidden (matches C++ live_weld_forbidden_in_t1)
        Check(cli.SendRaw("START_JOB") is { IsOk: false, ErrorCode: "MODE_FORBIDDEN" }, "Live weld in T1 must be forbidden");
        Check(cli.SetOperatingMode(CellOperatingMode.Auto));
        Check(cli.SendRaw("START_JOB") is { Type: "JOB_STARTED", IsOk: true });
        // Active burst weld -> TryReadBurstWeldState orchestrator_owned: true + evt-burst-* PUB!
        var snapLive = cli.PollTelemetrySnapshot();
        Check(snapLive.IsBurstEvent && snapLive.BurstWeldState is { OrchestratorOwned: true, ArcOn: true });
        // STOP 2 path brake
        server.Faults.Inject(MockFaultScenario.Stop2PathBrake);
        Thread.Sleep(20);
        var snapStop2 = cli.PollTelemetrySnapshot();
        Check(snapStop2.IsBurstEvent && snapStop2.BurstStatus is { OrchestratorState: "PAUSED", ArcEnableCmd: false, PostflowGasActive: true, PausedInSeam: true });
        Check(cli.AckWeldInterrupt(true, true) is { WeldInterruptAcked: true, SeamOverlapRestartReady: true });
        Check(cli.SendRaw("STOP_JOB") is { Type: "JOB_STOPPED", IsOk: true });
        server.Faults.Clear();
        Check(cli.SetOperatingMode(CellOperatingMode.ManualT1));
        Check(cli.SendRaw("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }) is { Type: "BACKWARD_WARNING_ACKED", IsOk: true });
        Check(cli.StepBackwardHoldLease(260, 50) is null); // lease > 250ms rejected client-side
        Check(cli.StepBackwardHoldLease(150, 50) is { BstepArrowState: "ACTIVE_RETRACING" });
        Check(cli.GetBackwardTraceState() is { LeaseActive: true });
        Check(cli.SendJogStop());

        // Group B3 (all 10)
        Check(cli.UpsertWeldWeave(new JsonObject { ["slot"] = 1, ["weave_id"] = "w1", ["weave_type"] = 2, ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 12.0 }) is { Slot: 1 });
        Check(cli.GetWeldWeave(1) is { WeaveId: "w1" } && cli.ListWeldWeaves() is { Weaves.Count: 1 });
        Check(cli.UpsertWeldRecipe(new JsonObject { ["slot"] = 1, ["recipe_id"] = "r1", ["default_weave_id"] = "w1", ["wire_speed_m_min"] = 5.5, ["voltage_v"] = 20.5, ["current_a"] = 170.0, ["travel_speed_mm_s"] = 14.0 }) is { Slot: 1, WireFeedMmMin: 5500.0 });
        Check(cli.GetWeldRecipe(1) is { DefaultWeaveId: "w1" } && cli.ListWeldRecipes() is { Recipes.Count: 1 });
        Check(cli.DeleteWeldWeave(1) is null); // FK restrict
        Check(cli.DeleteWeldRecipe(1, 1UL) is { Deleted: true });
        Check(cli.DeleteWeldWeave(1, 1UL) is { Deleted: true });
        Check(cli.SetWeldDryRun(true) == true);

        // Group B4 (all 7)
        Check(cli.GetCallerStack() is not null && cli.GetInterruptTable() is not null);
        Check(cli.SendRaw("CONFIGURE_SUBMIT_TASK", new JsonObject { ["rules"] = new JsonArray(new JsonObject { ["rule_id"] = "r3", ["target_out_pin"] = 3 }) }) is { IsOk: true });
        Check(cli.GetDigitalIoBank() is { SubmitOwnedOutMask64: 4UL });
        Check(cli.SetDigitalOutputSafe(3, true) is null); // SPS.SUB owned!
        Check(cli.SetDigitalOutputSafe(5, true) is { Pin: 5, Value: true });
        Check(cli.SwitchUserRole(HmiUserRoleWire.SafetyAdmin, "wrong") is null);
        Check(cli.SwitchUserRole(HmiUserRoleWire.SafetyAdmin, "kuka_admin") == HmiUserRoleWire.SafetyAdmin);
        var bk = cli.CreateControllerBackup("bk_mock");
        Check(bk is { BackupId: "bk_mock", ManifestSha256.Length: 64 });
        Check(cli.RestoreControllerBackup("bk_mock", bk!.ManifestSha256) is { Restored: true });

        // Stale telemetry fault scenario over TCP — actually poll during StaleTelemetry!
        server.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 300);
        var snapStaleTcp = cli.PollTelemetrySnapshot(timeoutMs: 1500);
        Check(snapStaleTcp.Freshness == ConnectionFreshnessState.StaleTelemetry && snapStaleTcp.Status is null,
            $"TCP StaleTelemetry poll must return StaleTelemetry, got {snapStaleTcp.Freshness}");
        server.Faults.Clear();

        // Regression tests for B23-U2 review findings (U2-1..U2-4):
        // 1) InMemoryMockTransport honors preferredVersion = "ipc/1.0" AND accepts C# int JsonValue literals
        using var inMem = new InMemoryMockTransport();
        using var cMem = new ZmtpIpcV11Client(inMem, staleTimeoutMs: 250);
        var h10 = cMem.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV10);
        Check(h10.NegotiatedVersion == IpcCodec.SchemaV10 && inMem.SchemaVersion == IpcCodec.SchemaV10,
            $"InMemoryMockTransport must negotiate ipc/1.0, got {h10.NegotiatedVersion}");
        Check(cMem.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
        Check(cMem.CreateProgram("pa", "A") is { SavedRevision: 1UL });
        Check(cMem.CreateProgram("pb", "B") is { SavedRevision: 1UL });
        // Rename onto existing live program must fail-closed
        Check(cMem.RenameProgram("pa", "pb", "OverwriteAttempt") is null, "Rename onto live target must fail");
        Check(cMem.GetProgramSource("pb") is { Record.Name: "B" }, "Target program pb must remain intact");
        // C# int literals in JsonObject for in-memory transport (no JSON round-trip)
        var saveIntRev = cMem.SendRaw("PROGRAM_SOURCE_SAVE", new JsonObject { ["program_id"] = "pa", ["expected_revision"] = 1, ["src_source"] = "DEF A()\nEND\n" });
        Check(saveIntRev.IsOk, $"PROGRAM_SOURCE_SAVE with int expected_revision failed: {saveIntRev.ErrorCode} {saveIntRev.ErrorDetail}");
        var recInt = cMem.UpsertWeldRecipe(new JsonObject { ["slot"] = 2, ["recipe_id"] = "r_int", ["wire_feed_mm_min"] = 5500, ["voltage_v"] = 20, ["current_a"] = 170, ["travel_speed_mm_s"] = 14 });
        Check(recInt is { Slot: 2, WireFeedMmMin: 5500.0 }, "UpsertWeldRecipe with int literals must succeed");
        // Jog outside MANUAL_T1 must fail MODE_FORBIDDEN; BLOCK_SELECT_LINE > 1_000_000 must fail
        Check(cMem.SetOperatingMode(CellOperatingMode.Auto));
        var jogAuto = cMem.SendRaw("JOG_JOINT", new JsonObject { ["joint_idx"] = 0, ["delta_rad"] = 0.05 });
        Check(!jogAuto.IsOk && jogAuto.ErrorCode == "MODE_FORBIDDEN", $"Jog in AUTO must be MODE_FORBIDDEN, got {jogAuto.Type}:{jogAuto.ErrorCode}");
        Check(cMem.SetOperatingMode(CellOperatingMode.ManualT1));
        var badLine = cMem.SendRaw("BLOCK_SELECT_LINE", new JsonObject { ["line_no"] = 0x1_0000_0001UL });
        Check(!badLine.IsOk && badLine.ErrorCode == "INVALID_PAYLOAD", "BLOCK_SELECT_LINE > 1e6 must fail");
        // InMemoryMockTransport StaleTelemetry poll must freeze feedback seq and return StaleTelemetry
        inMem.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 280);
        var snapStaleMem = cMem.PollTelemetrySnapshot(timeoutMs: 1500);
        Check(snapStaleMem.Freshness == ConnectionFreshnessState.StaleTelemetry, $"InMem StaleTelemetry poll got {snapStaleMem.Freshness}");
        inMem.Faults.Clear();

        // 2) PUB handshake race stress: publishing events while clients connect must not corrupt ZMTP handshake
        using var pubStressSrv = new ZmtpMockServer();
        pubStressSrv.Start();
        using var stopStress = new CancellationTokenSource();
        var pubTask = Task.Run(() =>
        {
            while (!stopStress.IsCancellationRequested)
            {
                pubStressSrv.PublishEvent(pubStressSrv.State.BuildBurstPubEvent());
                Thread.SpinWait(50);
            }
        });
        try
        {
            for (int k = 0; k < 12; k++)
            {
                using var cStress = new ZmtpIpcV11Client(staleTimeoutMs: 500);
                var hs = cStress.Connect(pubStressSrv.RepEndpoint, pubStressSrv.PubEndpoint, 2000, IpcCodec.SchemaV11);
                Check(hs.NegotiatedVersion == IpcCodec.SchemaV11);
                Check(cStress.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.ConnectedFresh);
            }
        }
        finally { stopStress.Cancel(); pubTask.Wait(2000); }
    }

    private static void TestRound2MockServerRegressions()
    {
        // BLOCKER-1: InMemoryMockTransport healthy PollTelemetrySnapshot + all 5 v1.1 commands + 64 KiB cap
        using var tr = new InMemoryMockTransport();
        using var cli = new ZmtpIpcV11Client(tr, staleTimeoutMs: 500);
        Check(cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
        var snap = cli.PollTelemetrySnapshot(includeWave78: true);
        Check(snap.Freshness == ConnectionFreshnessState.ConnectedFresh && cli.Freshness == ConnectionFreshnessState.ConnectedFresh &&
              snap.BurstStatus is not null && snap.IoState is not null && snap.Wave7 is not null && snap.Wave8 is not null,
              $"InMemory healthy poll failed: snap={snap.Freshness}, cli={cli.Freshness}, burst={snap.BurstStatus is not null}");

        Check(cli.CreateProgram("pmem1", "Mem Prog", SourceDialectKind.KrlSrc, "DEF MAIN()\nEND\n") is { ProgramId: "pmem1" });
        Check(cli.SelectProgramBco("pmem1", bcoConfirmed: false) is { ProgramId: "pmem1", BcoComplete: false, OrchestratorState: "LOADED_BCO_REQUIRED" });
        Check(cli.BlockSelectLine(2u, bcoConfirmed: true) is { Pc: 2u, BcoComplete: true, OrchestratorState: "READY" });
        Check(cli.GetCallerStack() is { ProgramId: "pmem1", Pc: 2u });
        Check(cli.SendRaw("START_JOB") is { IsOk: false, ErrorCode: "MODE_FORBIDDEN" }, "InMem live weld in T1 must fail MODE_FORBIDDEN");
        Check(cli.SetWeldDryRun(true) == true);
        Check(cli.SendRaw("START_JOB") is { Type: "JOB_STARTED", IsOk: true });
        var dryWeld = cli.PollTelemetrySnapshot();
        Check(dryWeld.BurstWeldState is { DryRun: true, GasValveCmd: false }, "Dry-run burst must keep gas_valve_cmd=false");
        Check(cli.SendRaw("RESUME_JOB") is { IsOk: false, ErrorCode: "MODE_FORBIDDEN" }, "RESUME_JOB while RUNNING must fail MODE_FORBIDDEN");
        Check(cli.SendRaw("PAUSE_JOB") is { Type: "JOB_PAUSED", IsOk: true });
        // Round-2 MAJOR-1: RESUME_JOB & START_HOMING must be blocked by all safety faults
        foreach (var sc in new[] { MockFaultScenario.EstopActive, MockFaultScenario.DriveFault, MockFaultScenario.ZoneViolation, MockFaultScenario.BeadReject, MockFaultScenario.AutExtSafeStop })
        {
            tr.Faults.Inject(sc);
            var rj = cli.SendRaw("RESUME_JOB");
            Check(!rj.IsOk && rj.ErrorCode == "FAULT_LATCHED", $"RESUME_JOB under {sc} must fail FAULT_LATCHED, got {rj.Type}:{rj.ErrorCode}");
            if (sc is MockFaultScenario.EstopActive or MockFaultScenario.DriveFault)
                Check(cli.SendRaw("START_HOMING") is { IsOk: false, ErrorCode: "FAULT_LATCHED" }, $"START_HOMING under {sc} must fail");
        }
        // MINOR-5: Switching EstopActive -> ZoneViolation clears runner_state & violation_code
        tr.Faults.Inject(MockFaultScenario.EstopActive);
        tr.Faults.Inject(MockFaultScenario.ZoneViolation);
        var stSwitch = IpcCodec.TryReadStatus(cli.SendRaw("GET_STATUS").Payload);
        Check(stSwitch is { RunnerState: "IDLE", LastViolationCode: 0 }, "Switching Estop -> ZoneViolation must clear FAULT_LATCHED/violation_code");
        tr.Faults.Clear();
        Check(cli.SetWeldDryRun(false) == false);
        Check(cli.SendRaw("STOP_JOB") is { Type: "JOB_STOPPED", IsOk: true });
        Check(cli.SendRaw("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }) is { IsOk: true });
        Check(cli.StepBackwardHoldLease(150u, 50.0) is { BstepArrowState: "ACTIVE_RETRACING" });
        Check(cli.GetBackwardTraceState() is { LeaseActive: true, MilestoneCount: > 0UL });
        Check(cli.SendJogStop());

        // 64 KiB wire cap enforced by InMemoryMockTransport round-trip
        bool capThrew = false;
        try { _ = tr.SendRequest("PROGRAM_CATALOG_CREATE", "c-big", new JsonObject { ["program_id"] = "p_big", ["src_source"] = new string('A', 70_000) }); }
        catch (InvalidOperationException) { capThrew = true; }
        Check(capThrew, "InMemoryMockTransport must enforce 64 KiB cap");

        // SPEC MAJOR-1: WELD_WEAVE_CATALOG_UPSERT parity (pattern-only derivation + fail-closed validation without corrupting slot)
        var wSin = cli.UpsertWeldWeave(new JsonObject { ["slot"] = 5, ["weave_id"] = "w_sin_only", ["pattern"] = "SINUSOIDAL", ["amplitude_mm"] = 2.0, ["wavelength_mm"] = 14.0 });
        Check(wSin is { Slot: 5, WeaveType: 2, Pattern: "SINUSOIDAL", AmplitudeMm: 2.0, WavelengthMm: 14.0 }, "pattern-only SINUSOIDAL must derive weave_type=2");
        var wFig8 = cli.UpsertWeldWeave(new JsonObject { ["slot"] = 6, ["weave_id"] = "w_fig8_only", ["pattern"] = "FIGURE8", ["amplitude_mm"] = 1.8, ["wavelength_mm"] = 10.0, ["figure8_ratio"] = 0.6, ["lateral_dir_base"] = new JsonArray(0.0, 0.0, 1.0) });
        Check(wFig8 is { Slot: 6, WeaveType: 1, Pattern: "FIGURE8", Figure8Ratio: 0.6 }, "pattern-only FIGURE8 must derive weave_type=1");
        var wNone = cli.UpsertWeldWeave(new JsonObject { ["slot"] = 7, ["weave_id"] = "w_none_only", ["pattern"] = "NONE" });
        Check(wNone is { Slot: 7, WeaveType: 0, Pattern: "NONE", AmplitudeMm: 0.0 });

        var badWeaves = new JsonObject[]
        {
            new() { ["slot"] = 5, ["weave_id"] = "w_bad1", ["pattern"] = "ZIGZAG", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 10.0 },
            new() { ["slot"] = 5, ["weave_id"] = "w_bad2", ["weave_type"] = 1, ["pattern"] = "SINUSOIDAL", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 10.0 },
            new() { ["slot"] = 5, ["weave_id"] = "w_bad3", ["pattern"] = "TRIANGULAR", ["amplitude_mm"] = 0.0, ["wavelength_mm"] = 10.0 },
            new() { ["slot"] = 5, ["weave_id"] = "w_bad4", ["pattern"] = "LINEAR", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 1.5 },
            new() { ["slot"] = 5, ["weave_id"] = "w_bad5", ["pattern"] = "CIRCULAR", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 550.0 },
            new() { ["slot"] = 5, ["weave_id"] = "w_bad6", ["pattern"] = "FIGURE8", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 10.0, ["figure8_ratio"] = 1.5 },
            new() { ["slot"] = 5, ["weave_id"] = "w_bad7", ["pattern"] = "CRESCENT", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 10.0, ["lateral_dir_base"] = new JsonArray(0.0, 0.0, 0.0) }
        };
        foreach (var bw in badWeaves)
        {
            var err = cli.SendRaw("WELD_WEAVE_CATALOG_UPSERT", bw);
            Check(!err.IsOk && err.ErrorCode == "INVALID_PAYLOAD", $"Bad weave payload must fail INVALID_PAYLOAD: {bw.ToJsonString()}");
        }
        // Slot 5 must remain completely uncorrupted!
        Check(cli.GetWeldWeave(5) is { WeaveId: "w_sin_only", WeaveType: 2, Pattern: "SINUSOIDAL", SavedRevision: 1UL }, "Slot 5 corrupted by rejected upsert");

        // MINOR: FORBIDDEN_SAFETY_OVERRIDE catches E_STOP and FAULT
        Check(cli.SendRaw("RESET_E_STOP") is { IsOk: false, ErrorCode: "FORBIDDEN_SAFETY_OVERRIDE" });
        Check(cli.SendRaw("CLEAR_FAULT") is { IsOk: false, ErrorCode: "FORBIDDEN_SAFETY_OVERRIDE" });

        // MINOR: SELECT_ROBOT_MODEL resets _q11, _activeJoints, _armDof, _jointMask11
        Check(cli.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "ndof_gantry_ppprr_5dof" }).IsOk);
        Check(cli.SendRaw("JOG_JOINT", new JsonObject { ["joint_idx"] = 0, ["delta_rad"] = 0.25 }).IsOk);
        var jpGantry = IpcCodec.TryReadJointPositions(cli.SendRaw("GET_JOINT_POSITIONS").Payload);
        Check(jpGantry is { ActiveJoints: 5, ArmDof: 5, JointKindMask11: 0b111 } && Math.Abs(jpGantry.Q11![0] - 0.25) < 1e-9);
        Check(cli.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" }).IsOk);
        var jpReset = IpcCodec.TryReadJointPositions(cli.SendRaw("GET_JOINT_POSITIONS").Payload);
        Check(jpReset is { ActiveJoints: 6, ArmDof: 6, JointKindMask11: 0 } && Math.Abs(jpReset.Q11![0]) < 1e-9, "SELECT_ROBOT_MODEL must reset q11 & morphology");

        // MINOR: ZmtpMockServer detects peer TCP FIN on SUB without blocking subsequent clients
        using var finSrv = new ZmtpMockServer();
        finSrv.Start();
        using (var c1 = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            Check(c1.Connect(finSrv.RepEndpoint, finSrv.PubEndpoint, 2000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
            c1.Disconnect();
        }
        Thread.Sleep(60);
        finSrv.PublishEvent(finSrv.State.BuildBurstPubEvent());
        using (var c2 = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            Check(c2.Connect(finSrv.RepEndpoint, finSrv.PubEndpoint, 2000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
            Check(c2.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.ConnectedFresh);
        }

        // Round-2 MAJOR-1: ZmtpMockServer rapid Stop/Start shutdown safety & reserved ZMTP flag rejection
        for (int iter = 0; iter < 5; iter++)
        {
            using var srvRace = new ZmtpMockServer();
            srvRace.Start();
            using var cr = new ZmtpIpcV11Client(staleTimeoutMs: 500);
            Check(cr.Connect(srvRace.RepEndpoint, srvRace.PubEndpoint, 2000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
            srvRace.Stop(); // Must not throw ObjectDisposedException or hang
        }
        using var flagSrv = new ZmtpMockServer();
        flagSrv.Start();
        int repPort = int.Parse(flagSrv.RepEndpoint[(flagSrv.RepEndpoint.LastIndexOf(':') + 1)..]);
        using (var rawTcp = new System.Net.Sockets.TcpClient("127.0.0.1", repPort))
        {
            rawTcp.ReceiveTimeout = 1000;
            var ns = rawTcp.GetStream();
            var g = new byte[64]; g[0] = 0xFF; g[8] = 0x01; g[9] = 0x7F; g[10] = 3; g[11] = 0;
            System.Text.Encoding.ASCII.GetBytes("NULL").CopyTo(g, 12); ns.Write(g);
            var pg = new byte[64]; for (int o = 0, r; o < 64; o += r) if ((r = ns.Read(pg, o, 64 - o)) <= 0) throw new EndOfStreamException();
            // Send reserved flag byte 0x80 instead of valid READY command
            ns.Write(new byte[] { 0x80, 0x00 });
            var buf = new byte[64];
            bool closed = false;
            try
            {
                // Drain server's READY frame then expect EOF
                while (ns.Read(buf, 0, buf.Length) > 0) { }
                closed = true;
            }
            catch (IOException) { closed = true; }
            Check(closed, "Server must disconnect peer sending reserved ZMTP flag byte 0x80");
        }
    }
}
