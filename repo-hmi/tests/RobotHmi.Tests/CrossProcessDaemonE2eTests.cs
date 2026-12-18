using System.Buffers.Binary;
using System.Diagnostics;
using System.Globalization;
using System.Net.Sockets;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.Tests;

public static class CrossProcessDaemonE2eTests
{
    private static void Check(bool c, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(c))] string m = "")
    { if (!c) throw new InvalidOperationException("U6/U10 E2E ASSERT FAILED: " + m); }

    public static void RunAll()
    {
        VerifyWeldCodecAndSupervisionInvariants();
        VerifyScanAndCalibrationInvariants();
        VerifyDataPlaneAndModelRolloutInvariants();
        VerifyWave8CodecAndVmSupervisionInvariants();
        string? daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE");
        string? pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        if (string.IsNullOrWhiteSpace(daemonExe) || !File.Exists(daemonExe) || string.IsNullOrWhiteSpace(pkgDir) || !Directory.Exists(pkgDir) ||
            string.IsNullOrWhiteSpace(percExe) || !File.Exists(percExe))
            throw new InvalidOperationException("ROBOTHMI_DAEMON_EXE, ROBOTHMI_PERCEPTION_DAEMON_EXE, and ROBOTHMI_PACKAGES_DIR must exist.");

        string appExe = FindBuiltWpfAppExe();
        string runRoot = Path.Combine(Path.GetTempPath(), $"robothmi_e5u5_e2e_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkgDir = Path.Combine(runRoot, "gói_robot_việt"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "dữ_liệu_việt"), pinDir = Path.Combine(runRoot, "pins");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReadyFile = Path.Combine(runRoot, "perc_ready.json"), percStopFile = Path.Combine(runRoot, "perc.stop");
        Directory.CreateDirectory(localPkgDir); Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir); Directory.CreateDirectory(dataRoot); Directory.CreateDirectory(pinDir);
        foreach (string yf in Directory.GetFiles(pkgDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkgDir, Path.GetFileName(yf)));
        WriteEightAxisFixtureYaml(Path.Combine(localPkgDir, "ma2010_d500_8axis.yaml"));
        WriteCobotFixtureYaml(Path.Combine(localPkgDir, "ur10e_cobot_weld.yaml"));
        WriteUrdfVerifiedKr10FixtureYaml(Path.Combine(localPkgDir, "kr10r1420.yaml"));
        WriteDownhandSixAxisFixtureYaml(Path.Combine(localPkgDir, "ma2010_weld6.yaml"));

        string percSessionId = "sess_perc_e5u5", percSessionDir = Path.Combine(dataRoot, "sessions", percSessionId);
        Directory.CreateDirectory(percSessionDir);
        var percPsi = new ProcessStartInfo(percExe)
        {
            WorkingDirectory = Path.GetDirectoryName(percExe)!,
            UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true
        };
        foreach (string a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percSessionDir,
            "--ready-file", percReadyFile, "--stop-file", percStopFile, "--max-runtime-ms", "480000" })
            percPsi.ArgumentList.Add(a);
        Process? percDaemon = null, daemon = null;
        Task<string>? percErrTask = null, daemonErrTask = null;
        bool bodyCompleted = false;
        try
        {
            percDaemon = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to launch perception daemon.");
            percErrTask = percDaemon.StandardError.ReadToEndAsync();
            string percRepEp = WaitForPerceptionEndpoint(percReadyFile, percDaemon, percErrTask, 5000);

            string initModelId = Directory.GetFiles(localPkgDir, "*.yaml")
                .Select(Path.GetFileNameWithoutExtension)
                .FirstOrDefault(n => n is not null && !n.Contains("invalid", StringComparison.OrdinalIgnoreCase) && n.Contains("valid", StringComparison.OrdinalIgnoreCase))
                ?? Directory.GetFiles(localPkgDir, "*.yaml").Select(Path.GetFileNameWithoutExtension).First(n => n is not null && !n.Contains("invalid", StringComparison.OrdinalIgnoreCase))!;
            WriteAtomicSimDiskProbe(pinDir, "107374182400 53687091200\n"); // 50% healthy deterministic probe

            var psi = new ProcessStartInfo(daemonExe)
            {
                WorkingDirectory = Path.GetDirectoryName(daemonExe)!,
                UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true
            };
            psi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percRepEp;
            foreach (string a in new[] {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkgDir,
                "--initial-model", initModelId, "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", "sess_e4u6_e2e", "--operator-id", "op_hmi", "--ready-file", readyFile,
                "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500",
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "480000" })
                psi.ArgumentList.Add(a);

            daemon = Process.Start(psi) ?? throw new InvalidOperationException("Failed to launch daemon.");
            daemonErrTask = daemon.StandardError.ReadToEndAsync();
            var (repEp, pubEp) = WaitForReadyEndpoints(readyFile, daemon, daemonErrTask, 5000);

            // 1. STA WPF MainWindow Smoke (--sta-smoke against live daemon + Unicode packages_dir)
            RunStaWpfSmokeProcess(appExe, repEp, pubEp);

            // 2. Full Commissioning from Vietnamese Unicode packages_dir (E3-DEBT-02), Deadman Jog + Keepalive, Plain Job 0% Feed-Hold
            using var vm = new PendantViewModel(staleTimeoutMs: 600, keepaliveIntervalMs: 60);
            Check(vm.WeldState is null && vm.WeldReadoutText.Contains("UNKNOWN", StringComparison.Ordinal), "disconnected F058 weld unknown");
            Check(vm.Connect(repEp, pubEp, 3000) && vm.RefreshCatalogAndTools() && vm.CatalogModels.Count > 0, "vm connect & Unicode catalog");
            WaitUntil(vm, () => !vm.Configured || vm.RunnerState == "IDLE", 3000, "daemon settled after STA smoke");
            string modelId = vm.CatalogModels.FirstOrDefault(m => m.ModelId.Contains("valid", StringComparison.OrdinalIgnoreCase))?.ModelId ?? vm.CatalogModels[0].ModelId;
            Check(vm.SelectRobotModel(modelId) && vm.Configured && vm.IsSystemSafeReady && vm.HasValidJointPose && vm.HasValidWeldState, "select model");

            var baseTool = vm.ToolItems.First(t => t.Compatible);
            Check(vm.UpsertTool("torch_e2e", baseTool.XyzMm, baseTool.RpyDeg, "Certified E2E Torch") && vm.SelectActiveTool("torch_e2e") && vm.ActiveTcpId == "torch_e2e");

            Check(vm.StartHoming(0.10));
            WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "homing complete");
            double q0HomeDeg = vm.JointDeg[0], homeTcpX = vm.TcpXyzMm[0];

            vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Check(vm.CanJog && vm.PressJointJog(0, 2.5, 0.10) && vm.IsJogActive, "live joint jog start");
            for (int k = 0; k < 7; k++) { Thread.Sleep(50); vm.PollTelemetryCycle(); Check(vm.RunnerState is "JOGGING" or "IDLE" && vm.RunnerState != "FAULT_LATCHED", "keepalive holds jog >300ms"); }
            vm.ReleaseJog();
            WaitUntil(vm, () => vm.RunnerState == "IDLE", 3000, "jog stop settle");
            Check(vm.JointDeg[0] > q0HomeDeg + 0.05, "joint 0 moved positive");

            Check(vm.RecordWaypoint("JOINT", 0.90) && vm.RecordedWaypoints == 1);
            Check(vm.PressJointJog(0, -2.5, 0.10));
            for (int k = 0; k < 10; k++) { Thread.Sleep(50); vm.PollTelemetryCycle(); }
            vm.ReleaseJog();
            WaitUntil(vm, () => vm.RunnerState == "IDLE", 3000, "second pose settle");
            Check(vm.RecordWaypoint("CARTESIAN", 0.90) && vm.RecordedWaypoints == 2);
            Check(vm.SaveTeachPath("job_u10_plain", clearAfterSave: true) && vm.RecordedWaypoints == 0);
            Check(vm.StartHoming(0.10));
            WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "re-home before plain AUTO job");

            Check(vm.SetOperationMode("AUTO") && vm.LoadJob("job_u10_plain") && vm.TotalSegments >= 1);
            Check(vm.SetSpeedOverride(1.0) && vm.StartJob(false) && vm.JobState == "RUNNING");
            Thread.Sleep(50); vm.PollTelemetryCycle();
            Check(vm.SetSpeedOverride(0.0) && vm.SpeedOverridePercent == 0, "plain job 0% feed-hold");
            Thread.Sleep(60); vm.PollTelemetryCycle();
            double heldDeg = vm.JointDeg[0];
            Thread.Sleep(100); vm.PollTelemetryCycle();
            Check(vm.JobState == "RUNNING" && Math.Abs(vm.JointDeg[0] - heldDeg) < 0.03, "plain job 0% feed-hold freezes motion");
            Check(vm.SetSpeedOverride(0.50) && vm.SpeedOverridePercent == 50 && vm.SetSpeedOverride(1.0));
            WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE", 15000, "plain job completion");
            Check(vm.SetOperationMode("MANUAL_T1"));

            // 3. SafetyShield Workspace-Wall Arrest + E3-DEBT-01 Full E-Stop & Servo Fault Pin-vs-Latch Recovery
            string srcYaml = File.ReadAllText(Path.Combine(localPkgDir, modelId + ".yaml"), Encoding.UTF8);
            double wallX = homeTcpX + 0.25;
            File.WriteAllText(Path.Combine(localPkgDir, "ws_wall_pkg.yaml"),
                srcYaml.Replace("workspace_x_max: 3000", "workspace_x_max: " + wallX.ToString("F3", CultureInfo.InvariantCulture), StringComparison.Ordinal), Encoding.UTF8);
            Check(vm.RefreshCatalogAndTools() && vm.SelectRobotModel("ws_wall_pkg", "torch_e2e") && vm.IsSystemSafeReady, "select tight workspace pkg");
            vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Check(vm.PressCartesianJog(3.0, 0.0, 0.0, 0.10), "start +X cartesian jog toward workspace wall");
            WaitUntil(vm, () => vm.RunnerState == "FAULT_LATCHED", 3000, "SafetyShield workspace fault latch");
            Check(!vm.EstopActive && !vm.DriveFaultActive && !vm.IsJogActive && vm.TcpXyzMm[0] <= wallX + 0.05, "arrested inside wall & jog cut");
            Check(!vm.CanAcknowledgeFault && !vm.AcknowledgeSafetyFault(), "ack blocked before Step 1");
            vm.OperatorPhysicalCheckConfirmed = true;
            Check(vm.CanAcknowledgeFault && vm.AcknowledgeSafetyFault() && !vm.OperatorPhysicalCheckConfirmed && vm.IsSystemSafeReady && vm.RunnerState == "IDLE", "wall fault 2-step ack");

            File.WriteAllText(Path.Combine(pinDir, "estop_assert"), "1", Encoding.ASCII);
            WaitUntil(vm, () => vm.EstopActive && vm.RunnerState == "FAULT_LATCHED", 3000, "estop assert latched");
            Check(vm.EstopBadgeText == "ESTOP ACTIVE" && !vm.IsSystemSafeReady);
            vm.OperatorPhysicalCheckConfirmed = true;
            Check(!vm.OperatorPhysicalCheckConfirmed && !vm.CanAcknowledgeFault && !vm.AcknowledgeSafetyFault(), "ack blocked while estop active");
            File.WriteAllText(Path.Combine(pinDir, "estop_release"), "1", Encoding.ASCII);
            WaitUntil(vm, () => !vm.EstopActive && vm.CanCheckFaultStep1, 3000, "estop released ready for 2-step ack");
            vm.OperatorPhysicalCheckConfirmed = true;
            Check(vm.AcknowledgeSafetyFault() && vm.IsSystemSafeReady && vm.RunnerState == "IDLE", "estop_release -> 2-step Ack -> IDLE");

            File.WriteAllText(Path.Combine(pinDir, "fault_assert"), "1", Encoding.ASCII);
            WaitUntil(vm, () => vm.DriveFaultPinActive && vm.DriveFaultLatched && vm.RunnerState == "FAULT_LATCHED", 3000, "servo fault assert latched");
            vm.OperatorPhysicalCheckConfirmed = true;
            Check(!vm.CanAcknowledgeFault && !vm.AcknowledgeSafetyFault(), "ack blocked while servo fault pin active");
            File.WriteAllText(Path.Combine(pinDir, "fault_release"), "1", Encoding.ASCII);
            WaitUntil(vm, () => !vm.DriveFaultPinActive && vm.DriveFaultLatched && vm.DriveFaultActive && vm.CanCheckFaultStep1, 3000, "servo pin cleared while latch held");
            vm.OperatorPhysicalCheckConfirmed = true;
            Check(vm.AcknowledgeSafetyFault() && !vm.DriveFaultActive && !vm.DriveFaultLatched && vm.IsSystemSafeReady && vm.RunnerState == "IDLE", "fault_release -> 2-step Ack -> IDLE");

            // 4. E4 Weld Workflow E2E: CypWeld Import -> Recipe -> Weave -> T1 Dry-Run -> AUTO Live -> 0% Cutoff -> weld_arc_loss Cutoff & Recovery -> COMPLETED
            Check(vm.SelectRobotModel(modelId, "torch_e2e") && vm.StartHoming(0.10));
            WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "home for E4 weld workflow");
            Check(vm.RecordWaypoint("CARTESIAN", 0.25) && vm.SaveTeachPath("seed_weld_u6", clearAfterSave: true));
            string weldJobPath = Path.Combine(jobsDir, "weld_e4_u6.json");
            File.WriteAllText(weldJobPath, BuildWeldJobFromSeed(Path.Combine(jobsDir, "seed_weld_u6.json"), "weld_e4_u6", "torch_e2e"), Encoding.UTF8);

            Check(vm.ImportWeldJob("weld_e4_u6") && vm.WeldState is { HasWeldJob: true, JobId: "weld_e4_u6" }, "ImportWeldJob weld-job/0.1");
            Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0), "SetWeldRecipe");
            Check(vm.ConfigureWeave("SINUSOIDAL", 0.8, 20.0), "ConfigureWeave");

            Check(vm.StartJob(allowT1DryRun: true), "start T1 dry-run weld job");
            var swDry = Stopwatch.StartNew();
            while (swDry.ElapsedMilliseconds < 30000)
            {
                vm.PollTelemetryCycle();
                Check(vm.WeldState is { ArcOn: false, ArcCmd: false }, "T1 dry-run ArcOn must stay false 100%");
                if (vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE") break;
                Thread.Sleep(20);
            }
            Check(vm.JobState == "COMPLETED", "T1 dry-run completed");

            Check(vm.SetOperationMode("AUTO") && !vm.StartJob(allowT1DryRun: true) && vm.StartJob(allowT1DryRun: false), "T1 dry-run blocked in AUTO; live AUTO starts");
            WaitUntil(vm, () => vm.WeldState is { ArcOn: true }, 15000, "live arc established #1");
            var liveWs = vm.WeldState!;
            Check(liveWs.MeasuredCurrentA > 100.0 && Math.Abs(liveWs.MeasuredCurrentA - liveWs.RequestedCurrentA) > 0.1 &&
                  vm.WeldReadoutText.Contains("REQ:", StringComparison.Ordinal) && vm.WeldReadoutText.Contains("MEAS:", StringComparison.Ordinal), "Req vs Meas telemetry");
            Check(vm.SetSpeedOverride(0.0), "0% feed-hold during live weld");
            Check(vm.WeldState is { ArcCmd: false, FaultCode: "FEED_HOLD_ABORT" } && vm.IsWeldFaultLatched &&
                  !vm.IsSystemSafeReady && vm.CanModifyModeOrOverride && !vm.PressJointJog(0, 1.0, 0.10) && !vm.StartJob(false) && !vm.SelectActiveTool("torch_e2e"), "0% feed-hold immediate arc cutoff & IsSystemSafeReady false");
            Check(vm.SetSpeedOverride(1.0), "restore speed override 100% while weld fault latched");
            WaitUntil(vm, () => vm.RunnerState == "IDLE" && vm.CanCheckFaultStep1, 4000, "settled after feed-hold abort");
            vm.OperatorPhysicalCheckConfirmed = true;
            Check(vm.AcknowledgeSafetyFault() && !vm.IsWeldFaultLatched && vm.WeldState is { WeldState: "IDLE" }, "ack FEED_HOLD_ABORT");

            Check(vm.StartJob(allowT1DryRun: false), "start AUTO live weld #2");
            WaitUntil(vm, () => vm.WeldState is { ArcOn: true }, 15000, "live arc established #2");
            File.WriteAllText(Path.Combine(pinDir, "weld_arc_loss"), "1", Encoding.ASCII);
            WaitUntil(vm, () => vm.IsWeldFaultLatched && vm.WeldState is { FaultCode: "ARC_LOSS", ArcCmd: false } && vm.RunnerState == "IDLE", 4000, "weld_arc_loss arrest");
            Check(vm.JobState is "ABORTED" or "STOPPING" && !vm.CanAcknowledgeFault, "job aborted & ack gated");
            File.WriteAllText(Path.Combine(pinDir, "weld_arc_release"), "1", Encoding.ASCII);
            Thread.Sleep(30); vm.PollTelemetryCycle();
            vm.OperatorPhysicalCheckConfirmed = true;
            Check(vm.AcknowledgeSafetyFault() && !vm.IsWeldFaultLatched, "ack ARC_LOSS");

            Check(vm.StartJob(allowT1DryRun: false), "start AUTO live weld #3 to completion");
            WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 25000, "AUTO weld job #3 completed");
            Check(vm.ManualArcStop() && vm.SetOperationMode("MANUAL_T1"), "ManualArcStop & return to T1");

            // 4b. B13 Wave 2 E2E: TWA Cartesian Jog near J5~0.6 deg + 6 WeavePatterns (figure8_ratio) + PLAN_CONTINUOUS_WELD_JOB (MoveL/CornerBlend/MoveC)
            RunB13Wave2TwaJogSixWeavesAndContinuousWeld(vm, jobsDir);

            // 4c. B14 Wave 3 E2E: 8-Axis Positioner Deadman E1/E2 Jog, 3-Phase Calibration (<0.05 mm), Rotating-OBB Reject, T1 Dry-Run & AUTO Curved PA/1G RTCP Weld
            RunB14Wave3PositionerEightAxisRtcpAndLaserScanE2e(vm, modelId, toolsDir);

            // 4d. B15 Wave 4 E2E: Multi-Robot Solver Switching (ANALYTICAL vs NUMERICAL Cobot vs 8-Axis), Cobot Deadman Jog, Cobot Scan-to-Weld & Live Laser Seam Tracking
            RunB15Wave4CobotAndLiveSeamTrackingE2e(vm, modelId, pinDir, dataRoot, percSessionId);

            // 4e. B16 Wave 5 E2E: URDF-Verified kr10r1420, 6D TCP ABC + 4-Pt Indirect Base + Hand-Eye AX=XB, 6-DoF ICP Locate/Review/Weld & Globally Optimal DP PA/1G RTCP
            RunB16Wave5Workcell6dHandEyeAndDpRtcpE2e(vm, modelId, toolsDir, dataRoot, percSessionId);

            // 4f. B17 Wave 6 E2E: KSS 4-Pin External Root Calib, Workspace Zones, CAD Seam Extraction/Review, Held-Karp Multi-Seam Weld & QP Coordinated RTCP Jog
            RunB17Wave6CadMultiSeamZonesAndQpJogE2e(vm, modelId, toolsDir, dataRoot, percSessionId);

            // 4g. B18 Wave 7 E2E: B17-DEBT-01 Import Zone Gate, Payload Derating/Overload, $USER_SAF & AUT EXT PLC Handshake, Curved Groove Multi-Pass Spline, Two-Step Backward/Overlap Restart & Support Bundle
            RunB18Wave7SplineMultipassAutExtAndRestartE2e(vm, modelId, jobsDir, toolsDir, dataRoot, percSessionId);

            // 4h. B19 Wave 8 E2E: Structured Logbook, SPS.SUB $OUT/RobStopLatch, CiA-402 FSA, RT Qualification [PENDING_LINUX_HW], Post-Weld Bead QA (REJECT_DEFECT + ADR-004 Rework) & Milestone E7 Typed Skills
            RunB19Wave8OpsBeadQaAndTypedSkillsE2e(vm, modelId, dataRoot, percSessionId);

            // 4i. B20 N-DOF Mixed-Units E2E: 4-DOF SCARA (RRRP), 5-DOF Gantry (PPPRR mm <-> SI m), 7R Cobot & 9-DOF Workcell (6R + Track mm + 2R Positioner deg)
            RunB20NdofMixedUnitsAndWorkcellE2e(vm, modelId);

            // 5. E5 3-Process Calibration, Scan-to-Weld Collision Gate, Laser 2D Scan-to-Weld, AUTO Weld & Mid-Weld Hot-Kill Crash Isolation (F068)
            RunE5ThreeProcessScanCalibAndCrashIsolation(vm, percDaemon, modelId, pinDir, toolsDir, dataRoot, percSessionId);

            // 6. Cross-Process Fuzz, Poll RTT Timing (p50 / p99) & Offline F058 Reset
            var rng = new Random(0xE406F4);
            double[] badNums = [double.NaN, double.PositiveInfinity, -5.0, 99999.0];
            for (int i = 0; i < 60; i++)
            {
                _ = vm.PressJointJog(rng.Next(-2, 8), badNums[rng.Next(badNums.Length)], 0.50);
                _ = vm.ImportWeldJob(i % 2 == 0 ? "AUX" : "../escape");
                _ = vm.SetWeldRecipe("bad", badNums[rng.Next(badNums.Length)], -10.0, 0.0, 9999.0);
                _ = vm.ConfigureWeave("FIGURE8", 1.0, 14.0, null, badNums[rng.Next(badNums.Length)]);
                _ = vm.PlanContinuousWeldJob(i % 2 == 0 ? "AUX" : "cont_fz", [400.0, 0.0, 400.0], [1.0, 0.0, 0.0, 0.0],
                    new JsonArray(new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = new JsonObject { ["pos_mm"] = new JsonArray(405.0, 0.0, 400.0), ["quat_wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0) }, ["v_max_mm_s"] = badNums[rng.Next(badNums.Length)] }),
                    null, null, new JsonObject { ["nan"] = badNums[rng.Next(badNums.Length)] });
                _ = vm.StartTcpCalibration(i % 2 == 0 ? "CON" : "../bad", badNums[rng.Next(badNums.Length)]);
                _ = vm.RecordTcpCalibrationPoint([1.0, double.NaN]);
                _ = vm.StartBaseCalibration(i % 2 == 0 ? "base" : "LPT1");
                _ = vm.RecordBaseCalibrationPoint([double.PositiveInfinity, 0.0, 0.0]);
                _ = vm.TriggerScan(i % 2 == 0 ? "base" : "wp_e5_cell", 14.0, new JsonArray(new JsonObject { ["v"] = badNums[rng.Next(badNums.Length)] }), "laser_v_groove", i % 2 == 0 ? "LAP_JOINT" : "BOGUS");
                _ = vm.AcceptSeamProposal(badNums[rng.Next(badNums.Length)]);
                _ = vm.PromoteCanaryModel(badNums[rng.Next(badNums.Length)], badNums[rng.Next(badNums.Length)]);
                _ = vm.SetPositionerAngle(badNums[rng.Next(badNums.Length)], 0.0, badNums[rng.Next(badNums.Length)]);
                _ = vm.StartPositionerCalibration(i % 2 == 0 ? "BOGUS" : "VERIFICATION", badNums[rng.Next(badNums.Length)], -1);
                _ = vm.PlanRtcpWeldJob(i % 2 == 0 ? "CON" : "rtcp_fz", new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(badNums[rng.Next(badNums.Length)], 0.0, 0.0)), [0.0, 0.0, badNums[rng.Next(badNums.Length)]], badNums[rng.Next(badNums.Length)]);
                _ = ScanSupervisionFormatter.FormatReadout(i % 2 == 0, vm.ScanState, vm.CalibrationState);
                _ = PositionerSupervisionFormatter.FormatReadout(i % 2 == 0, vm.ExternalAxesState);
                _ = vm.ConfigureSeamTracking(i % 2 == 0, i % 3 == 0 ? "v_groove" : "bogus", badNums[rng.Next(badNums.Length)], 3.0, badNums[rng.Next(badNums.Length)]);
                _ = SeamTrackingSupervisionFormatter.FormatReadout(i % 2 == 0, vm.SeamTrackingState);
                _ = vm.LocateWorkpiece6d(i % 2 == 0 ? "base" : "../bad", [badNums[rng.Next(badNums.Length)], 0, 0]);
                _ = vm.OptimizeRtcpWeldJob(i % 2 == 0 ? "CON" : "dp_fz", new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(badNums[rng.Next(badNums.Length)], 0.0, 0.0)), [0.0, 0.0, badNums[rng.Next(badNums.Length)]], badNums[rng.Next(badNums.Length)]);
                _ = Workcell6dSupervisionFormatter.FormatReadout(i % 2 == 0, vm.Workcell6dState);
                _ = vm.ConfigureWorkspaceZones(new JsonArray(new JsonObject { ["id"] = 0, ["mode"] = "BOGUS" }));
                _ = vm.ExtractCadWeldSeams(i % 2 == 0 ? "base" : "../bad", "gusset_box", badNums[rng.Next(badNums.Length)]);
                _ = vm.PlanMultiSeamWeldJob(i % 2 == 0 ? "CON" : "ms_fz", "BOGUS", badNums[rng.Next(badNums.Length)]);
                _ = vm.JogRtcpCoordinated("WORKPIECE_TWIST", badNums[rng.Next(badNums.Length)], 0.0, 0.35, 0.50);
                _ = CadMultiSeamZoneSupervisionFormatter.FormatReadout(i % 2 == 0, vm.MultiSeamZoneState);
                _ = vm.ConfigureToolPayload(badNums[rng.Next(badNums.Length)], [0, 0, 80], [0.04, 0.04, 0.02], true);
                _ = vm.AnalyzeCurvedWeldGroove(i % 2 == 0 ? "base" : "../bad");
                _ = vm.PlanSplineMultipassWeldJob(i % 2 == 0 ? "CON" : "sp_fz", badNums[rng.Next(badNums.Length)]);
                _ = vm.StepBackwardOnPath(badNums[rng.Next(badNums.Length)], 400.0);
                _ = vm.ExportSupportBundle(i % 2 == 0 ? "../escape" : "AUX");
                _ = Wave7CellSplineSupervisionFormatter.FormatReadout(i % 2 == 0, vm.Wave7CellState);
                _ = vm.QueryLogbook(i % 2 == 0 ? 0 : 999, 0x999999u);
                _ = vm.ConfigureLogbookFilter(i % 2 == 0 ? 0x999999u : 1u, new JsonObject { ["type"] = i % 2 == 0 ? 123 : "ERROR_MSG", ["user_class"] = "USER", ["code"] = "E1", ["module_name"] = "M1", ["message"] = "m", ["safety_protected"] = "bad" });
                _ = vm.ConfigureSubmitTask(new JsonArray(new JsonObject { ["rule_id"] = "../bad", ["raw_statement"] = "PTP", ["op"] = "BOGUS" }));
                _ = vm.StepCia402DriveState(i % 2 == 0 ? -1 : 99999);
                _ = vm.InspectPostWeldBead(i % 2 == 0 ? "base" : "../bad", "s1", "iso5817_pass", 2, badNums[rng.Next(badNums.Length)]);
                _ = vm.ExecuteMachineTendSkill(i % 2 == 0 ? "CON" : "sk_fz", new JsonArray(), 0UL, 999, badNums[rng.Next(badNums.Length)]);
                _ = Wave8SupervisionFormatter.FormatReadout(i % 2 == 0, vm.Wave8OpsState);
            }
            vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);
            for (int i = 0; i < 14; i++) Check(vm.SetSpeedOverride(0.95) && vm.SetSpeedOverride(1.0), "torture speed-override intervention sample");
            var rttMs = new double[80];
            for (int i = 0; i < rttMs.Length; i++)
            {
                long t0 = Stopwatch.GetTimestamp(); vm.PollTelemetryCycle(); long t1 = Stopwatch.GetTimestamp();
                rttMs[i] = ((t1 - t0) * 1000.0) / Stopwatch.Frequency;
            }
            Array.Sort(rttMs);
            Console.WriteLine($"[E4U6_E2E_POLL_MS] p50_ms={rttMs[40]:F2} p99_ms={rttMs[79]:F2}");
            Check(vm.IsSystemSafeReady && rttMs[79] < 100.0, "live poll p99 < 100ms");

            vm.Disconnect();
            Check(vm.WeldState is null && vm.WeldReadoutText.Contains("UNKNOWN", StringComparison.Ordinal) &&
                  vm.ExternalAxesState is null && vm.ExtAxesBadgeText == PositionerSupervisionFormatter.UnknownBadge &&
                  vm.SeamTrackingState is null && vm.SeamTrackBadgeText == SeamTrackingSupervisionFormatter.UnknownBadge &&
                  vm.Workcell6dState is null && vm.Workcell6dBadgeText == Workcell6dSupervisionFormatter.UnknownBadge &&
                  vm.MultiSeamZoneState is null && vm.CadMultiSeamBadgeText == CadMultiSeamZoneSupervisionFormatter.UnknownBadge &&
                  vm.Wave7CellState is null && vm.Wave7CellBadgeText == Wave7CellSplineSupervisionFormatter.UnknownBadge &&
                  vm.Wave8OpsState is null && vm.Wave8OpsBadgeText == Wave8SupervisionFormatter.UnknownBadge &&
                  vm.ScanState is null && vm.CalibrationState is null && vm.PerceptionBadgeText == ScanSupervisionFormatter.UnknownBadge, "disconnect clears weld, ext-axes, seam, workcell6d, wave6, wave7, wave8, scan & calib telemetry F058");
            bodyCompleted = true;
        }
        finally
        {
            if (percDaemon is not null)
            {
                try { if (!percDaemon.HasExited) { File.WriteAllText(percStopFile, "stop", Encoding.ASCII); if (!percDaemon.WaitForExit(2000)) { percDaemon.Kill(true); percDaemon.WaitForExit(2000); } } } catch { }
                try { _ = percErrTask?.Wait(1000); } catch { }
                percDaemon.Dispose();
            }
            if (daemon is not null)
            {
                try { File.WriteAllText(stopFile, "stop", Encoding.ASCII); } catch { }
                if (!daemon.WaitForExit(6000))
                {
                    try { daemon.Kill(true); daemon.WaitForExit(2000); } catch { }
                    if (bodyCompleted) { daemon.Dispose(); throw new InvalidOperationException("Daemon did not exit gracefully."); }
                }
                try { _ = daemonErrTask?.Wait(1000); } catch { }
            }
        }
        using (daemon!)
        {
            Check(daemon.ExitCode == 0, $"daemon exit code {daemon.ExitCode}: {daemonErrTask?.Result}");
        }
        VerifySessionDataPlaneFiles(dataRoot, "sess_e4u6_e2e");
        RunE6ClosedLoopFlywheelStage(daemonExe, percExe, localPkgDir, dataRoot, "sess_e4u6_e2e", Path.Combine(dataRoot, "sessions", percSessionId, "ai_predictions.jsonl"), runRoot);
        int leaked = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length + Process.GetProcessesByName(Path.GetFileNameWithoutExtension(percExe)).Length;
        Console.WriteLine($"[B15U6_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
        Check(leaked == 0, $"Expected 0 leaked daemon processes, found {leaked}");
        Console.WriteLine("[E6-U5] ALL WPF STA, UNICODE/RECOVERY, WELD, B14 EXTAXIS RTCP, B15 COBOT SEAM TRACK, E5 & CLOSED-LOOP DATA FLYWHEEL E2E TESTS PASSED");
    }

    private static void WriteUrdfVerifiedKr10FixtureYaml(string path)
    {
        const string yaml =
            "name: kr10r1420\nkinematics:\n  convention: standard_dh\n  ik_solver: auto\n  wrist_type: spherical\n" +
            "  tcp_xyz_mm: [0, 0, 110]\n  tcp_rpy_deg: [0, 10, 0]\n  home_position_deg: [0, -45, 45, 0, 30, 0]\n" +
            "  urdf: {flange_xyz_mm: [0, 0, 90], flange_rpy_deg: [0, 0, 0], pos_tol_mm: 0.01, ori_tol_rad: 0.0001}\n  joints:\n" +
            "    - {name: A1, revolute: true, dh: {a_mm: 25, alpha_deg: -90, d_mm: 400, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -170, q_max_deg: 170, max_velocity_deg_s: 180, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 2500}, urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1]}}\n" +
            "    - {name: A2, revolute: true, dh: {a_mm: 560, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -185, q_max_deg: 65, max_velocity_deg_s: 160, max_acceleration_deg_s2: 450, max_jerk_deg_s3: 2200}, urdf: {origin_xyz_mm: [25, 0, 400], origin_rpy_deg: [-90, -90, 0], axis: [0, 0, 1]}}\n" +
            "    - {name: A3, revolute: true, dh: {a_mm: 25, alpha_deg: -90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -137, q_max_deg: 163, max_velocity_deg_s: 180, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 2500}, urdf: {origin_xyz_mm: [560, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1]}}\n" +
            "    - {name: A4, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 515, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -185, q_max_deg: 185, max_velocity_deg_s: 240, max_acceleration_deg_s2: 650, max_jerk_deg_s3: 3200}, urdf: {origin_xyz_mm: [25, 0, 0], origin_rpy_deg: [-90, 0, 0], axis: [0, 0, -1]}}\n" +
            "    - {name: A5, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 650, max_jerk_deg_s3: 3200}, urdf: {origin_xyz_mm: [0, 0, 515], origin_rpy_deg: [90, 0, 0], axis: [0, 0, 1]}}\n" +
            "    - {name: A6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 90, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -350, q_max_deg: 350, max_velocity_deg_s: 300, max_acceleration_deg_s2: 800, max_jerk_deg_s3: 4000}, urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [-90, 0, 0], axis: [0, 0, -1]}}\n" +
            "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -2500, workspace_x_max: 2500, workspace_y_min: -2500, workspace_y_max: 2500, workspace_z_min: -1200, workspace_z_max: 2500, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 160, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
        File.WriteAllText(path, yaml, new UTF8Encoding(false));
    }


    private static void VerifyWave8CodecAndVmSupervisionInvariants()
    {
        Check(Wave8SupervisionFormatter.FormatBadge(false, null) == Wave8SupervisionFormatter.UnknownBadge &&
              Wave8SupervisionFormatter.FormatRtBadge(false, null) == Wave8SupervisionFormatter.UnknownRtBadge &&
              Wave8SupervisionFormatter.FormatReadout(false, null) == Wave8SupervisionFormatter.UnknownReadout, "F058 offline Wave 8 unknown");
        var goodW8 = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"perception_configured\":true,\"perception_online\":true,\"logbook_corrupt\":false,\"logbook_size\":3,\"logbook_protected_count\":1,\"logbook_evicted_count\":0,\"logbook_overrun_rejected_count\":0,\"logbook_filter_mask\":262143,\"logbook_revision\":2,\"last_logbook_code\":\"KSS01\",\"last_logbook_message\":\"Ready\",\"submit_state\":\"RUNNING\",\"submit_rule_count\":2,\"rob_stop_latched\":false,\"latched_stop_mode\":\"NONE\",\"submit_has_conflict\":false,\"submit_conflict_mask64\":0,\"submit_out_values_mask64\":2,\"submit_cycle_count\":10,\"cia402_armed\":true,\"cia402_state\":\"OPERATION_ENABLED\",\"cia402_statusword\":55,\"cia402_controlword\":15,\"cia402_operation_enabled\":true,\"cia402_fault_latched\":false,\"host_os\":\"windows\",\"preempt_rt_detected\":false,\"hard_rt_qualified\":false,\"timing_tier_passed\":true,\"rt_qual_failure_mask\":1,\"rt_total_cycles\":250,\"rt_p99_jitter_ns\":18000,\"rt_max_jitter_ns\":42000,\"has_bead_proposal\":false,\"bead_review_status\":\"none\",\"bead_reject_latched\":false,\"bead_proposal_id\":\"\",\"bead_seam_id\":\"\",\"bead_workpiece_frame_id\":\"\",\"bead_quality_class\":\"NONE\",\"bead_rework_permitted\":false,\"bead_defect_reason\":\"NONE\",\"bead_travel_trim_ratio\":0.0,\"bead_wire_trim_ratio\":0.0,\"bead_confidence\":0.0,\"active_skill_id\":\"\",\"active_skill_kind\":\"MACHINE_TEND_PICK_PLACE\",\"skill_lifecycle_state\":\"IDLE\",\"skill_arc_enabled\":false,\"skill_trim_clamped\":false,\"skill_total_steps\":0,\"skill_max_tcp_speed_mm_s\":0.0}")!.AsObject();
        var w8Dto = IpcCodec.TryReadWave8CellOpsState(goodW8);
        Check(w8Dto is { Configured: true, HardRtQualified: false, Cia402OperationEnabled: true } &&
              Wave8SupervisionFormatter.FormatBadge(true, w8Dto) == "WAVE 8: IDLE" &&
              Wave8SupervisionFormatter.FormatReadout(true, w8Dto).Contains("[PENDING_LINUX_HW]", StringComparison.Ordinal) &&
              !Wave8SupervisionFormatter.FormatReadout(true, w8Dto).Contains("rad", StringComparison.OrdinalIgnoreCase), "Wave 8 DTO & F059 readout");
        string repoRoot = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", ".."));
        string w8UiSrc = File.ReadAllText(Path.Combine(repoRoot, "src", "RobotHmi.Protocol", "Wave8CellOpsSupervisionModel.cs"), Encoding.UTF8) +
                         File.ReadAllText(Path.Combine(repoRoot, "src", "RobotHmi.App", "MainWindow.Wave8.cs"), Encoding.UTF8);
        Check(!w8UiSrc.Contains(" rad", StringComparison.OrdinalIgnoreCase) && !w8UiSrc.Contains("(rad", StringComparison.OrdinalIgnoreCase), "F059_VIOLATIONS=0 in Wave 8 UI");
        Console.WriteLine("[B19U7_F059_AUDIT] F059_VIOLATIONS=0");

        JsonObject CloneW8(string k, JsonNode? v) { var c = (JsonObject)goodW8.DeepClone(); c[k] = v; return c; }
        var overHot = CloneW8("hard_rt_qualified", true);
        var badProp = CloneW8("has_bead_proposal", true);
        var badRej = CloneW8("bead_reject_latched", true); badRej["bead_review_status"] = "proposal"; badRej["bead_rework_permitted"] = true;
        Check(IpcCodec.TryReadWave8CellOpsState(CloneW8("ok", false)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("logbook_size", 513)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("logbook_protected_count", 4)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("logbook_filter_mask", 0x40000)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("last_logbook_message", "bad\u0001msg")) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("submit_state", "BOGUS")) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("rob_stop_latched", true)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("submit_has_conflict", true)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("cia402_state", "SWITCHED_ON")) is null &&
              IpcCodec.TryReadWave8CellOpsState(overHot) is null &&
              IpcCodec.TryReadWave8CellOpsState(badProp) is null &&
              IpcCodec.TryReadWave8CellOpsState(badRej) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("bead_workpiece_frame_id", "base")) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("bead_travel_trim_ratio", 0.25)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("bead_confidence", 1.1)) is null &&
              IpcCodec.TryReadWave8CellOpsState(CloneW8("skill_lifecycle_state", "BOGUS")) is null, "TryReadWave8CellOpsState negative fail-closed suite");

        var goodLb = JsonNode.Parse("{\"ok\":true,\"entries\":[{\"seq\":1,\"epoch_ms\":1000,\"kss_timestamp\":\"1970-01-01 00:00:01'000\",\"type\":\"ERROR_MSG\",\"user_class\":\"USER\",\"code\":\"E1\",\"module_name\":\"CELL\",\"message\":\"Fault\",\"safety_protected\":true}],\"total_size\":1,\"protected_count\":1,\"filter_mask\":262143}")!.AsObject();
        var goodRt = JsonNode.Parse("{\"ok\":true,\"host_os\":\"windows\",\"kernel_release\":\"10.0\",\"preempt_rt_detected\":false,\"mlockall_active\":false,\"rt_priority_active\":false,\"hard_rt_qualified\":false,\"timing_tier_passed\":true,\"failure_mask\":1,\"failure_count\":1,\"total_cycles\":100,\"sample_count\":100,\"overrun_cycles\":0,\"p50_period_ns\":1000000,\"p99_period_ns\":1010000,\"p99_jitter_ns\":10000,\"max_jitter_ns\":20000,\"p99_work_ns\":15000,\"max_work_ns\":25000}")!.AsObject();
        var fakeRt = (JsonObject)goodRt.DeepClone(); fakeRt["hard_rt_qualified"] = true;
        Check(IpcCodec.TryReadLogbookEntries(goodLb) is { Count: 1 } && IpcCodec.TryReadRtQualificationSnapshot(goodRt) is { HardRtQualified: false } && IpcCodec.TryReadRtQualificationSnapshot(fakeRt) is null, "Logbook & RT snapshot codecs");

        bool corruptW8 = false, robStop = false, outConf = false, drvOp = true, beadRej = false;
        string mode = "MANUAL_T1", runner = "IDLE", beadPropId = "bp_1"; int jogStops = 0; JsonObject? lastSkillPl = null; ScanGateMockTransport? mock = null;
        mock = new ScanGateMockTransport((type, ts) =>
        {
            if (type == "JOG_JOINT") { runner = "JOGGING"; return new IpcEnvelopeDto("ipc/1.0", "JOG_JOINT_ACK", "c", ts, new JsonObject { ["ok"] = true }); }
            if (type == "JOG_STOP") { jogStops++; runner = "IDLE"; return new IpcEnvelopeDto("ipc/1.0", "JOG_STOP_ACK", "c", ts, new JsonObject { ["ok"] = true, ["runner_state"] = "IDLE" }); }
            if (type == "SET_OPERATION_MODE") { mode = "AUTO"; return new IpcEnvelopeDto("ipc/1.0", "OPERATION_MODE_CHANGED", "c", ts, new JsonObject { ["ok"] = true, ["operation_mode"] = mode }); }
            if (type == "REVIEW_BEAD_INSPECTION") { beadRej = false; return new IpcEnvelopeDto("ipc/1.0", "BEAD_INSPECTION_REVIEWED", "c", ts, new JsonObject { ["ok"] = true, ["decision"] = "ack_defect", ["review_status"] = "defect_acked", ["rework_armed"] = false }); }
            if (type == "EXECUTE_TYPED_SKILL") { lastSkillPl = mock!.LastPayload; return new IpcEnvelopeDto("ipc/1.0", "TYPED_SKILL_EXECUTED", "c", ts, new JsonObject { ["ok"] = true, ["lifecycle_state"] = "IDLE" }); }
            if (type == "GET_STATUS") return new IpcEnvelopeDto("ipc/1.0", "STATUS", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = runner, ["operation_mode"] = mode, ["job_state"] = "EMPTY", ["job_id"] = "", ["current_segment"] = 0, ["total_segments"] = 0, ["recorded_waypoints"] = 0, ["last_violation_code"] = 0 });
            if (type == "GET_IO_STATE") return new IpcEnvelopeDto("ipc/1.0", "IO_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["estop_active"] = false, ["drive_fault_active"] = false, ["drive_running"] = runner == "JOGGING", ["last_feedback_seq"] = 1UL, ["safety_verdict"] = 0, ["violation_code"] = 0 });
            if (type == "GET_JOINT_POSITIONS") return new IpcEnvelopeDto("ipc/1.0", "JOINT_POSITIONS", "c", ts, new JsonObject { ["ok"] = true, ["q_rad"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0), ["tcp_id"] = "t1", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(400.0, 0.0, 500.0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) });
            if (type == "GET_WAVE8_CELL_OPS_STATE")
            {
                if (corruptW8) return new IpcEnvelopeDto("ipc/1.0", "WAVE8_CELL_OPS_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["submit_state"] = "BOGUS" });
                var s = (JsonObject)goodW8.DeepClone();
                s["rob_stop_latched"] = robStop; s["latched_stop_mode"] = robStop ? "PATH_MAINTAINING" : "NONE";
                s["submit_has_conflict"] = outConf; s["submit_conflict_mask64"] = outConf ? 2UL : 0UL;
                s["cia402_operation_enabled"] = drvOp; s["cia402_state"] = drvOp ? "OPERATION_ENABLED" : "SWITCHED_ON";
                if (beadRej) { s["bead_reject_latched"] = true; s["bead_review_status"] = "proposal"; s["bead_proposal_id"] = beadPropId; s["bead_seam_id"] = "s1"; s["bead_workpiece_frame_id"] = "wp1"; s["bead_quality_class"] = "REJECT_DEFECT"; s["bead_defect_reason"] = "UNDERCUT"; }
                return new IpcEnvelopeDto("ipc/1.0", "WAVE8_CELL_OPS_STATE", "c", ts, s);
            }
            return null;
        });
        using var mvm = new PendantViewModel(mock, () => mock.NowMs);
        mvm.PollTelemetryCycle(); mvm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(mvm.PressJointJog(0, 2.0, 0.10) && mvm.IsJogActive, "Wave 8 mock jog starts");
        Check(!mvm.ConfigureLogbookFilter(1u, new JsonObject { ["type"] = 123 }) && !mvm.ConfigureLogbookFilter(1u, new JsonObject { ["type"] = "STATUS", ["user_class"] = "USER", ["code"] = "C", ["module_name"] = "M", ["message"] = "ok", ["safety_protected"] = 1 }) &&
              !mvm.InspectPostWeldBead("base") && !mvm.ExecuteMachineTendSkill("../bad", new JsonArray()) && mvm.IsJogActive, "client validation preserves active jog & zero-throw on non-string JSON");
        robStop = true; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.IsJogActive && jogStops >= 1 && !mvm.CanJog && !mvm.StartJob(true) && mvm.Wave8OpsBadgeText == "WAVE 8: ROB_STOP LATCHED!", "RobStopLatch cuts jog & blocks motion");
        robStop = false; outConf = true; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.CanJog && mvm.Wave8OpsBadgeText == "WAVE 8: SUBMIT $OUT CONFLICT!", "Submit $OUT conflict blocks motion");
        outConf = false; drvOp = false; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.CanJog && mvm.CanStepCia402Drive && mvm.Wave8OpsBadgeText == "WAVE 8: DRIVE NOT OP-ENABLED", "CiA-402 !OpEnabled blocks motion while keeping drive control enabled");
        drvOp = true; beadRej = true; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.CanJog && !mvm.CanAcceptBeadProposal && !mvm.CanInspectPostWeldBead && mvm.CanConfirmBeadDefectAckInT1 && !mvm.AckBeadDefectInT1(), "REJECT_DEFECT requires 2-step T1 ack");
        mvm.OperatorBeadDefectConfirmed = true; mock.NowMs += 700; mvm.PollTelemetryCycle();
        Check(!mvm.OperatorBeadDefectConfirmed, "stale telemetry blackout clears OperatorBeadDefectConfirmed");
        mvm.OperatorBeadDefectConfirmed = true; beadPropId = "bp_2"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.OperatorBeadDefectConfirmed, "BeadProposalId change clears OperatorBeadDefectConfirmed");
        mvm.OperatorBeadDefectConfirmed = true;
        Check(mvm.CanAckBeadDefectInT1 && mvm.AckBeadDefectInT1() && !mvm.OperatorBeadDefectConfirmed && mvm.CanJog && beadPropId == "bp_2", "2-step AckBeadDefectInT1 clears latch");
        var kDeg12 = new JsonArray(new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0), new JsonArray(180.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
        mvm.ReleaseJog();
        Check(Wave8SupervisionFormatter.IsValidMachineTendArgs("tend_m1", kDeg12, 0, 0.5, null) && mvm.ExecuteMachineTendSkill("tend_m1", kDeg12) &&
              Math.Abs(lastSkillPl!["q_knots_rad"]![1]![0]!.GetValue<double>() - Math.PI) < 1e-12, "ExecuteMachineTendSkill deg->rad");
        corruptW8 = true; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.HasValidWave8Ops && !mvm.IsSystemSafeReady && mvm.Wave8OpsBadgeText == Wave8SupervisionFormatter.UnknownBadge, "_wave8OpsPollFailed F058 masks & locks");
        var w8Rng = new Random(0xB1907F2); string[] w8Keys = goodW8.Select(kv => kv.Key).ToArray();
        for (int i = 0; i < 200; i++)
        {
            var fz = (JsonObject)goodW8.DeepClone(); string fk = w8Keys[w8Rng.Next(w8Keys.Length)];
            fz[fk] = (i % 4) switch { 0 => null, 1 => "BAD\u0001STR", 2 => -999999, _ => new JsonArray(1, 2) };
            Check(IpcCodec.TryReadWave8CellOpsState(fz) is null, $"Wave 8 codec fuzz fail-closed key={fk}");
        }
    }

    private static void WriteDownhandSixAxisFixtureYaml(string path) => File.WriteAllText(path,
        "name: ma2010_weld6\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [" +
        "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n" +
        "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n", new UTF8Encoding(false));

    private static void RunB19Wave8OpsBeadQaAndTypedSkillsE2e(PendantViewModel vm, string sixAxisModelId, string dataRoot, string percSessionId)
    {
        Check(vm.RefreshCatalogAndTools() && vm.SelectRobotModel("ma2010_weld6") && vm.StartHoming(0.10), "select ma2010_weld6 for B19 Wave 8");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "ma2010_weld6 homed ready for B19 Wave 8");
        Check(vm.SetWeldRecipe("mig_b19_w8", 6000.0, 21.0, 175.0, 40.0, preflowMs: 2.0, craterFillMs: 2.0, postflowMs: 10.0), "B19 Wave 8 40 mm/s recipe");
        vm.PollTelemetryCycle();
        Check(vm.HasValidWave8Ops && vm.Wave8OpsState is { HardRtQualified: false, PreemptRtDetected: false } &&
              vm.Wave8RtBadgeText.Contains("[PENDING_LINUX_HW]", StringComparison.Ordinal) &&
              vm.RefreshRtQualificationSnapshot() && vm.RtQualificationSnapshot is { HardRtQualified: false, PreemptRtDetected: false }, "Wave 8 live RT qualification PENDING_LINUX_HW");

        var errEntry = new JsonObject { ["type"] = "ERROR_MSG", ["user_class"] = "USER", ["code"] = "KSS08001", ["module_name"] = "CELL", ["message"] = "Protected cell alarm", ["safety_protected"] = true };
        var infoEntry = new JsonObject { ["type"] = "NOTIFICATION", ["user_class"] = "EXPERT", ["code"] = "KSS08002", ["module_name"] = "SPS", ["message"] = "Wave 8 commissioned", ["safety_protected"] = false };
        Check(vm.ConfigureLogbookFilter(0x3FFFFu, errEntry) && vm.ConfigureLogbookFilter(0x3FFFFu, infoEntry) &&
              vm.QueryLogbook(32) && vm.LogbookEntries.Any(e => e.Code == "KSS08001" && e.SafetyProtected), "Wave 8 StructuredLogbook append & query");

        var badSps = new JsonArray(new JsonObject { ["rule_id"] = "r_bad", ["raw_statement"] = "PTP {A1 5}", ["op"] = "COPY_IN", ["in_a"] = 1, ["in_b"] = 1, ["target_out_pin"] = 2 });
        Check(!vm.ConfigureSubmitTask(badSps) && vm.LastCommandError.Contains("MODE_FORBIDDEN", StringComparison.Ordinal), "SPS.SUB rejects motion statement");
        var okSps = new JsonArray(
            new JsonObject { ["rule_id"] = "r_out2", ["raw_statement"] = "$OUT[2] = $IN[1]", ["op"] = "COPY_IN", ["in_a"] = 1, ["in_b"] = 1, ["target_out_pin"] = 2 },
            new JsonObject { ["rule_id"] = "r_stop", ["raw_statement"] = "ROB_STOP = $IN[3]", ["op"] = "REQUEST_ROB_STOP", ["in_a"] = 3, ["in_b"] = 3, ["stop_mode"] = "PATH_MAINTAINING" });
        Check(!vm.ConfigureSubmitTask(okSps, robotJobOutMask64: 2UL) && vm.Wave8OpsState is { SubmitHasConflict: true, SubmitConflictMask64: 2UL } &&
              !vm.CanJog && !vm.ControlSubmitState("start"), "SPS.SUB shared $OUT[2] conflict latches & blocks motion/start");
        Check(vm.SetOperationMode("AUTO") && !vm.ControlSubmitState("deselect") && vm.SetOperationMode("MANUAL_T1") &&
              vm.ControlSubmitState("deselect") && vm.Wave8OpsState is { SubmitHasConflict: false }, "SPS.SUB deselect requires MANUAL_T1 & clears conflict");
        Check(vm.ConfigureSubmitTask(okSps) && vm.ControlSubmitState("start") &&
              vm.ControlSubmitState("step", 0x05UL) && vm.Wave8OpsState is { RobStopLatched: true, LatchedStopMode: "PATH_MAINTAINING" } && !vm.CanJog &&
              vm.ControlSubmitState("step", 0x01UL) && vm.Wave8OpsState is { RobStopLatched: false }, "SPS.SUB RobStopLatch assert & release");

        Check(vm.StepCia402DriveState(0x000F) && vm.Wave8OpsState is { Cia402Armed: true, Cia402OperationEnabled: false } && !vm.CanJog, "CiA-402 shortcut 0x000F rejected");
        Check(!vm.StepCia402DriveState(0x0000, armSupervision: false, simHwFaultPin: true), "CiA-402 fault-edge disarm blocked");
        Check(vm.StepCia402DriveState(0x0006) && vm.StepCia402DriveState(0x0007) && vm.StepCia402DriveState(0x000F) &&
              vm.Wave8OpsState is { Cia402State: "OPERATION_ENABLED", Cia402OperationEnabled: true }, "CiA-402 0x06->0x07->0x0F OPERATION_ENABLED");

        double[] hp = vm.TcpXyzMm;
        var cad4 = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(60.0, 0.0, 0.0), new JsonArray(0.0, 60.0, 0.0), new JsonArray(20.0, 20.0, 25.0));
        var tcp4 = new JsonArray(new JsonArray(hp[0] - 20.0, hp[1], hp[2] - 35.0), new JsonArray(hp[0] + 40.0, hp[1], hp[2] - 35.0), new JsonArray(hp[0] - 20.0, hp[1] + 60.0, hp[2] - 35.0), new JsonArray(hp[0], hp[1] + 20.0, hp[2] - 10.0));
        Check(vm.CalibrateBaseIndirect4Pt("wp_b19_bead", cad4, tcp4), "Wave 8 calibrate wp_b19_bead");

        Check(vm.InspectPostWeldBead("wp_b19_bead", "seam_b19", "undercut_reject", 5, 32.0) &&
              vm.Wave8OpsState is { BeadRejectLatched: true, BeadQualityClass: "REJECT_DEFECT", BeadReworkPermitted: false } &&
              !vm.CanJog && !vm.CanAcceptBeadProposal && !vm.InspectPostWeldBead("wp_b19_bead"), "Post-weld REJECT_DEFECT latches & blocks bypass");
        Check(vm.SetOperationMode("AUTO") && !vm.CanConfirmBeadDefectAckInT1 && !vm.AckBeadDefectInT1() && vm.SetOperationMode("MANUAL_T1"), "REJECT_DEFECT ack blocked in AUTO");
        vm.OperatorBeadDefectConfirmed = true;
        Check(vm.AckBeadDefectInT1() && vm.Wave8OpsState is { BeadRejectLatched: false, BeadReviewStatus: "defect_acked" }, "2-step T1 AckBeadDefectInT1");

        Check(vm.InspectPostWeldBead("wp_b19_bead", "seam_b19", "underfill_rework", 5, 32.0) &&
              vm.Wave8OpsState is { HasBeadProposal: true, BeadQualityClass: "REWORK_CAP_PROPOSAL", BeadReworkPermitted: true } &&
              !vm.ExecuteApprovedCapReworkSkill("rw_premature"), "REWORK_CAP_PROPOSAL requires operator review");
        Check(vm.AcceptBeadReworkProposal() && vm.Wave8OpsState is { HasBeadProposal: false, BeadReviewStatus: "accepted", BeadReworkPermitted: true }, "AcceptBeadReworkProposal arms single-shot rework");
        bool rwStarted = vm.SetOperationMode("AUTO") && vm.ExecuteApprovedCapReworkSkill("rework_b19_01", 1.2, autoStart: true);
        Check(rwStarted, $"AUTO ExecuteApprovedCapReworkSkill started err={vm.LastCommandError}");
        WaitUntil(vm, () => vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false } && vm.Wave8OpsState is { SkillLifecycleState: "COMPLETED" }, 35000, "ADR-004 rework skill COMPLETED");
        Check(!vm.ExecuteApprovedCapReworkSkill("rework_b19_02"), "single-shot rework consumed");

        double[] qCur = vm.JointDeg;
        JsonArray Knot11(double j0) => new(j0, qCur[1], qCur[2], qCur[3], qCur[4], qCur[5], 0.0, 0.0, 0.0, 0.0, 0.0);
        var tendKnots = new JsonArray(Knot11(qCur[0]), Knot11(qCur[0] + 4.5), Knot11(qCur[0]));
        Check(!vm.ExecuteMachineTendSkill("tend_clash", tendKnots, digitalOutMask64: 2UL, speedScale: 0.45), "E7 skill blocked on SPS.SUB $OUT[2] conflict");
        bool tendOk = vm.ExecuteMachineTendSkill("tend_e7_01", tendKnots, digitalOutMask64: 16UL, speedScale: 0.45);
        Check(tendOk, $"E7 non-weld machine-tend skill started err={vm.LastCommandError}");
        WaitUntil(vm, () =>
        {
            Check(vm.WeldState is { ArcOn: false, ArcCmd: false }, "E7 non-weld skill keeps ArcOn false 100%");
            return vm.RunnerState == "IDLE" && vm.Wave8OpsState is { SkillLifecycleState: "COMPLETED" };
        }, 15000, "E7 non-weld machine-tend skill COMPLETED");

        double[] pNow = vm.TcpXyzMm;
        var sweepKnots = new JsonArray(new JsonArray(pNow[0] - 15.0, pNow[1] - 20.0, pNow[2] - 50.0), new JsonArray(pNow[0] - 15.0, pNow[1] - 6.0, pNow[2] - 50.0), new JsonArray(pNow[0] - 15.0, pNow[1] + 6.0, pNow[2] - 50.0), new JsonArray(pNow[0] - 15.0, pNow[1] + 20.0, pNow[2] - 50.0));
        bool sweepOk = vm.ExecuteLaserInspectSweepSkill("sweep_b19_01", sweepKnots, [0.0, 0.0, 1.0], 45.0, 35.0);
        Check(sweepOk, $"Laser inspect sweep skill started err={vm.LastCommandError}");
        WaitUntil(vm, () => vm.RunnerState == "IDLE" && vm.Wave8OpsState is { SkillLifecycleState: "COMPLETED" }, 15000, "Laser inspect sweep COMPLETED");

        string d9Text = File.ReadAllText(Path.Combine(dataRoot, "sessions", percSessionId, "ai_predictions.jsonl"), Encoding.UTF8);
        string d7Text = File.ReadAllText(Path.Combine(dataRoot, "sessions", "sess_e4u6_e2e", "operator_events.jsonl"), Encoding.UTF8);
        string d10Text = File.ReadAllText(Path.Combine(dataRoot, "sessions", "sess_e4u6_e2e", "safety_events.jsonl"), Encoding.UTF8);
        Check(d9Text.Contains("postweld_bead_inspector_v1", StringComparison.Ordinal) && d10Text.Contains("BEAD_REJECT_DEFECT", StringComparison.Ordinal) &&
              new[] { "configure_logbook_filter", "configure_submit_task", "control_submit_state", "step_cia402_drive", "inspect_postweld_bead", "ack_bead_defect", "accept_bead_rework" }
                  .All(a => d7Text.Contains(a, StringComparison.Ordinal)), "D9/D10/D7 recorded Wave 8 audit & safety events");
        Check(vm.SetOperationMode("MANUAL_T1") && vm.StepCia402DriveState(0x0000, armSupervision: false) && vm.ControlSubmitState("deselect") &&
              vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "restore 6-axis after B19 Wave 8");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis re-homed after B19 Wave 8");
        Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0), "restore recipe after B19 Wave 8");
    }

    private static void RunB18Wave7SplineMultipassAutExtAndRestartE2e(PendantViewModel vm, string sixAxisModelId, string jobsDir, string toolsDir, string dataRoot, string percSessionId)
    {
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis homed ready for B18 Wave 7");
        Check(vm.ConfigureWeave("NONE"), "reset weave before B18 Wave 7");
        double[] hp = vm.TcpXyzMm;
        File.WriteAllText(Path.Combine(jobsDir, "cyp_b18_debt01.json"), BuildWeldJobFromSeed(Path.Combine(jobsDir, "seed_weld_u6.json"), "cyp_b18_debt01", "torch_e2e"), new UTF8Encoding(false));
        var blkZone = new JsonArray(new JsonObject { ["id"] = 2, ["mode"] = "INSIDE_STOP", ["check_flange_and_wrist"] = true, ["origin_xyz_mm"] = new JsonArray(hp[0], hp[1] + 18.0, hp[2]), ["origin_rpy_rad"] = new JsonArray(0.0, 0.0, 0.0), ["min_xyz_mm"] = new JsonArray(-30.0, -10.0, -30.0), ["max_xyz_mm"] = new JsonArray(30.0, 30.0, 30.0) });
        Check(vm.ConfigureWorkspaceZones(blkZone, new JsonArray()) && !vm.ImportWeldJob("cyp_b18_debt01") && vm.LastCommandError.Contains("zone_violation", StringComparison.Ordinal), "B17-DEBT-01 IMPORT_WELD_JOB job_id blocked by INSIDE_STOP zone");
        Check(vm.ConfigureWorkspaceZones(new JsonArray(), new JsonArray()) && vm.ImportWeldJob("cyp_b18_debt01"), "clear zone & import cyp_b18_debt01");

        Check(vm.ConfigureToolPayload(5.0, [0.0, 0.0, 80.0], [0.04, 0.04, 0.02], loadVerified: false) && vm.Wave7CellState is { PayloadGateOk: false } && !vm.CanJog, "unverified payload blocks motion");
        Check(!vm.ConfigureToolPayload(19.0, [0.0, 0.0, 160.0], [0.2, 0.2, 0.1], loadVerified: true) && vm.LastCommandError.Contains("PREFLIGHT_FAILED", StringComparison.Ordinal), "overload payload rejected");
        Check(vm.ConfigureToolPayload(8.2, [0.0, 0.0, 120.0], [0.08, 0.08, 0.04], loadVerified: true) && vm.Wave7CellState is { PayloadGateOk: true, PayloadVelocityScale: < 0.99 }, "verified payload staged with derating");
        Check(vm.ImportWeldJob("cyp_b18_debt01"), "re-import weld job after payload staging");

        Check(vm.ConfigureAutExtCell(true, true, 1025, true, "BINARY", 8, "EVEN", new JsonArray(new JsonObject { ["pgno"] = 3, ["job_id"] = "cyp_b18_debt01" })) &&
              vm.Wave7CellState is { AutExtFaultCode: "SHIPPING_1025_MOVE_ENABLE_BLOCKED" }, "shipping 1025 fault surfaced");
        Check(vm.SetOperationMode("AUTO") && !vm.StartJob(false) && vm.SetOperationMode("MANUAL_T1"), "shipping 1025 blocks AUTO StartJob");
        Check(vm.ConfigureAutExtCell(false, true, 101, true, "BINARY", 8, "EVEN", new JsonArray(new JsonObject { ["pgno"] = 3, ["job_id"] = "cyp_b18_debt01" })) &&
              vm.SetOperationMode("AUTO") && !vm.StartJob(false), "$USER_SAF open blocks AUTO StartJob");
        Check(vm.StepAutExtPlcIo(true, true, false, false, false, false, 0, false, userSafClosed: true) &&
              vm.StepAutExtPlcIo(true, true, true, true, false, false, 0, false, userSafClosed: true) && vm.Wave7CellState is { PeriRdy: true, PgnoReq: true }, "AUT EXT PLC DRIVES_ON + CONF_MESS -> PGNO_REQ");
        Check(vm.StepAutExtPlcIo(true, true, false, false, true, true, 3, false, userSafClosed: true), "AUT EXT PLC EXT_START triggers job");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 25000, "AUT EXT job COMPLETED");
        Check(vm.Wave7CellState is { ProAct: false } && vm.SetOperationMode("MANUAL_T1") &&
              vm.ConfigureAutExtCell(true, false) && vm.ConfigureToolPayload(2.0, [0.0, 0.0, 60.0], [0.02, 0.02, 0.01], loadVerified: true), "reset AUT EXT & nominal payload");

        Check(vm.SelectRobotModel("ma2010_d500_8axis") && vm.StartHoming(0.10), "select 8-axis for Wave 7 spline multipass");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "8-axis homed for Wave 7");
        Check(vm.SetWeldRecipe("mig_b18_w7", 6200.0, 21.0, 180.0, 24.0, preflowMs: 2.0, craterFillMs: 2.0, postflowMs: 20.0), "Wave 7 8-axis recipe");
        static double[] PosPinBaseW7(double e1d, double e2d)
        {
            double e1 = -HmiUnits.DegToRad(e1d), e2 = -HmiUnits.DegToRad(e2d), c1 = Math.Cos(e1), s1 = Math.Sin(e1), c2 = Math.Cos(e2), s2 = Math.Sin(e2);
            double x2 = c2 * 110.0 + s2 * 45.0, y2 = s2 * 110.0 - c2 * 45.0, z2 = 155.0;
            return [-980.0 + c1 * x2 + s1 * z2, y2, 1100.0 - s1 * x2 + c1 * z2];
        }
        var tcp4 = new JsonArray(); var ext4 = new JsonArray();
        foreach (var (d1, d2) in new[] { (0.0, 0.0), (20.0, 40.0), (-18.0, -45.0), (16.0, 105.0), (-15.0, -110.0) })
        { double[] p = PosPinBaseW7(d1, d2); tcp4.Add(new JsonArray(p[0], p[1], p[2])); ext4.Add(new JsonArray(d1, d2)); }
        Check(vm.CalibrateExternalRoot4Pin(null, tcp4, ext4), "Wave 7 4-pin calib");
        var cad4 = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(80.0, 0.0, 0.0), new JsonArray(0.0, 60.0, 0.0), new JsonArray(20.0, 20.0, 30.0));
        var tcpWp = new JsonArray(new JsonArray(-1000.0, 0.0, 1220.0), new JsonArray(-920.0, 0.0, 1220.0), new JsonArray(-1000.0, 60.0, 1220.0), new JsonArray(-980.0, 20.0, 1250.0));
        Check(vm.CalibrateBaseIndirect4Pt("wp_b18_pipe", cad4, tcpWp), "Wave 7 indirect base calib");

        Check(vm.AnalyzeCurvedWeldGroove("wp_b18_pipe", "pipe_g1", "curved_pipe_v_groove", 6, 90.0, 32.0, 7.0, 1.6, 16.0) &&
              vm.Wave7CellState is { HasGrooveProposal: true, GroovePassCount: 3 }, "AnalyzeCurvedWeldGroove 3-pass ROOT/FILL/CAP proposal ready");
        Check(!vm.StartJob(true) && !vm.PlanSplineMultipassWeldJob("sp_blk"), "pending groove proposal blocks StartJob & PlanSpline");
        Check(vm.RejectCurvedGrooveProposal() && vm.Wave7CellState is { HasGrooveProposal: false, GrooveReviewStatus: "rejected" }, "RejectCurvedGrooveProposal");
        Check(vm.AnalyzeCurvedWeldGroove("wp_b18_pipe", "pipe_g1", "curved_pipe_v_groove", 6, 90.0, 32.0, 7.0, 1.6, 16.0) &&
              vm.AcceptCurvedGrooveProposal() && vm.Wave7CellState is { GrooveReviewStatus: "accepted", GroovePassCount: 3 }, "AcceptCurvedGrooveProposal 3-pass");
        Check(vm.PlanSplineMultipassWeldJob("sp_b18_mp", 28.0, 75.0, 160, 24.0) &&
              vm.Wave7CellState is { SplineMultipassArmed: true, SplineWindowCount: 3 } &&
              vm.MultiSeamZoneState is { MultiSeamArmed: false }, "PlanSplineMultipassWeldJob arms 3-pass spline & keeps MultiSeamArmed false");

        Check(vm.SetOperationMode("AUTO") && vm.StartJob(false), "start AUTO multi-pass spline weld");
        WaitUntil(vm, () => vm.WeldState is { ArcOn: true }, 15000, "Wave 7 spline live arc established");
        Thread.Sleep(420);
        Check(vm.PauseJob() && vm.StopJob(), "mid-seam pause & stop on spline");
        WaitUntil(vm, () => vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 10000, "mid-seam stop settled");
        Check(vm.SetOperationMode("MANUAL_T1") && vm.Wave7CellState is { CanRetraceOrRestart: true, BackwardWarningAcked: false }, "T1 mid-seam retrace ready");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(!vm.StepBackwardOnPath(8.0, 35.0), "StepBackwardOnPath blocked before AckBackwardWarning");
        Check(vm.AckBackwardWarning() && vm.Wave7CellState is { BackwardWarningAcked: true }, "AckBackwardWarning");
        Check(vm.StepBackwardOnPath(8.0, 35.0), "StepBackwardOnPath started");
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 10000, "backward retrace settled");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released); vm.PollTelemetryCycle();
        Check(vm.Wave7CellState is { BackwardWarningAcked: false, CanRetraceOrRestart: true }, "one-shot backward ack consumed");
        bool prepOk = vm.PrepareSeamOverlapRestart();
        Check(prepOk && vm.Wave7CellState is { OverlapReady: true, SplineMultipassArmed: true, SplineWindowCount: 3 }, $"PrepareSeamOverlapRestart ok={prepOk} err={vm.LastCommandError}");
        Check(vm.SetOperationMode("AUTO") && vm.StartJob(false), "restart AUTO spline weld from overlap");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 45000, "overlap restart spline weld COMPLETED");
        Check(vm.SetOperationMode("MANUAL_T1") && vm.ExportSupportBundle("diag_b18_e2e") &&
              vm.Wave7CellState is { LastBundleId: "diag_b18_e2e", LastBundleManifestSha256.Length: 64 }, "ExportSupportBundle SHA-256");
        string d9All = File.ReadAllText(Path.Combine(dataRoot, "sessions", percSessionId, "ai_predictions.jsonl"), Encoding.UTF8);
        Check(d9All.Contains("curved_groove_multipass_v1", StringComparison.Ordinal), "D9 recorded curved_groove_multipass_v1");

        Check(vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "restore 6-axis after B18 Wave 7");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis homed after B18 Wave 7");
        Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0), "restore recipe after B18 Wave 7");
    }

    private static void RunB17Wave6CadMultiSeamZonesAndQpJogE2e(PendantViewModel vm, string sixAxisModelId, string toolsDir, string dataRoot, string percSessionId)
    {
        Check(vm.SelectRobotModel("ma2010_d500_8axis") && vm.StartHoming(0.10), "select 8-axis for B17 Wave 6");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "8-axis homed for Wave 6");
        Check(vm.SetWeldRecipe("mig_b17_w6", 6200.0, 21.0, 180.0, 65.0, preflowMs: 2.0, craterFillMs: 2.0, postflowMs: 2.0), "Wave 6 recipe");

        // 1. KSS 4-Pin External Root Calibration (< 0.01 mm) + Positioner persistence
        static double[] PosPinBase(double e1d, double e2d)
        {
            double e1 = -HmiUnits.DegToRad(e1d), e2 = -HmiUnits.DegToRad(e2d);
            double c1 = Math.Cos(e1), s1 = Math.Sin(e1), c2 = Math.Cos(e2), s2 = Math.Sin(e2);
            double px = 110.0, py = -45.0, pz = 155.0; // faceplate_z(120) + pin_z(35)
            double x2 = c2 * px - s2 * py, y2 = s2 * px + c2 * py, z2 = pz;
            return [-980.0 + c1 * x2 + s1 * z2, y2, 1100.0 - s1 * x2 + c1 * z2];
        }
        var tcp4 = new JsonArray(); var ext4 = new JsonArray();
        foreach (var (d1, d2) in new[] { (0.0, 0.0), (20.0, 40.0), (-18.0, -45.0), (16.0, 105.0), (-15.0, -110.0) })
        {
            double[] p = PosPinBase(d1, d2);
            tcp4.Add(new JsonArray(p[0], p[1], p[2])); ext4.Add(new JsonArray(d1, d2));
        }
        Check(vm.CalibrateExternalRoot4Pin(null, tcp4, ext4) &&
              vm.MultiSeamZoneState is { ExtRoot4PinCalibrated: true, ExtRootRmsMm: < 0.01 } &&
              Directory.GetFiles(Path.Combine(toolsDir, "positioner", "ma2010_d500_8axis"), "positioner_calib_rev_*.json").Length >= 1, "4-pin external root calibrated <0.01mm");

        // 2. Workspace Zone INSIDE_STOP blocking jog & clearing, plus QP Coordinated Locked-TCP & Workpiece-Twist Jog (< 0.05 mm)
        Check(!vm.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 2.0, -2.0, 0.45, 0.20), "Deadman Released blocks coordinated jog");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        double[] hp = vm.TcpXyzMm;
        var blkZone = new JsonArray(new JsonObject { ["id"] = 4, ["mode"] = "INSIDE_STOP", ["check_flange_and_wrist"] = true, ["origin_xyz_mm"] = new JsonArray(hp[0], hp[1], hp[2]), ["origin_rpy_rad"] = new JsonArray(0.0, 0.0, 0.0), ["min_xyz_mm"] = new JsonArray(-35.0, -35.0, -35.0), ["max_xyz_mm"] = new JsonArray(35.0, 35.0, 35.0) });
        Check(vm.ConfigureWorkspaceZones(blkZone) && vm.WorkspaceZoneBadgeText == "ZONES: ACTIVE (1C/0A)", "arm INSIDE_STOP zone around TCP");
        Check(!vm.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 2.0, -2.0, 0.45, 0.20) && vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: ZONE VIOLATION!", "workspace zone blocks coordinated jog");
        Check(vm.ConfigureWorkspaceZones(new JsonArray(), new JsonArray()) && vm.WorkspaceZoneBadgeText == "ZONES: CLEAR (0)", "clear workspace zones");

        Check(vm.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 2.2, -2.8, 0.45, 0.20) &&
              vm.MultiSeamZoneState is { LastJogLockedErrMm: < 0.05, LastJogMaxTcpMmS: <= 250.0 }, "QP Locked-TCP jog <0.05mm & <=250mm/s");
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 8000, "QP Locked-TCP jog settled");
        Check(vm.JogRtcpCoordinated("WORKPIECE_TWIST", 0.0, 0.0, 0.35, 0.20, [30.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0]), "QP Workpiece-Twist jog started");
        WaitUntil(vm, () => vm.RunnerState == "IDLE" && !vm.IsJogActive, 8000, "QP Workpiece-Twist jog settled");
        double e1BeforeCut = vm.ExternalAxesState!.Axes[0].QDeg;
        var swCut = Stopwatch.StartNew();
        Check(vm.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 4.0, -4.5, 2.00, 0.20) && vm.IsJogActive && vm.CanJog, "2.0s QP Locked-TCP jog keeps IsJogActive & CanJog true");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);
        WaitUntil(vm, () => vm.RunnerState == "IDLE" && !vm.IsJogActive, 800, "Deadman release cuts live 2.0s coordinated jog <800ms");
        Check(swCut.ElapsedMilliseconds < 800 && Math.Abs(vm.ExternalAxesState!.Axes[0].QDeg - e1BeforeCut) < 2.5 && vm.ViolationCode == 0, "Deadman release arrested E1 mid-flight <800ms with 0 faults");
        Check(vm.StartHoming(0.10), "re-home 8-axis before CAD multi-seam");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "8-axis re-homed before CAD multi-seam");

        // 3. CAD Seam Extraction -> Premature START_JOB Block -> Occluded Reject -> Accessible Accept -> Zone Bridge Block -> Held-Karp Multi-Seam AUTO Weld
        var cadPts = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(80.0, 0.0, 0.0), new JsonArray(0.0, 60.0, 0.0), new JsonArray(20.0, 20.0, 30.0));
        var tcpPts = new JsonArray(new JsonArray(-970.0, 35.0, 1220.0), new JsonArray(-890.0, 35.0, 1220.0), new JsonArray(-970.0, 95.0, 1220.0), new JsonArray(-950.0, 55.0, 1250.0));
        Check(vm.CalibrateBaseIndirect4Pt("wp_cad_w6", cadPts, tcpPts), "calibrate wp_cad_w6 on faceplate");

        Check(vm.ExtractCadWeldSeams("wp_cad_w6", "gusset_box", 0.30, 8.0) &&
              vm.MultiSeamZoneState is { HasCadProposal: true, CadAccessibleCount: >= 2, CadOccludedCount: >= 1 } &&
              vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: PENDING REVIEW", "ExtractCadWeldSeams proposal ready");
        Check(!vm.StartJob(true) && vm.LastCommandError.Contains("PREFLIGHT_FAILED", StringComparison.Ordinal), "premature START_JOB blocked while CAD proposal unreviewed");
        Check(vm.RejectCadSeamProposals() && vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: REJECTED", "RejectCadSeamProposals");

        Check(vm.ExtractCadWeldSeams("wp_cad_w6", "gusset_box", 0.30, 8.0) && vm.CadCandidateSeams.Count >= 3, "re-extract CAD weld seams");
        string occId = vm.CadCandidateSeams.First(c => !c.IsAccessible).SeamId;
        string[] accIds = vm.CadCandidateSeams.Where(c => c.IsAccessible && c.NormalZ > 0.2).Take(2).Select(c => c.SeamId).ToArray();
        Check(accIds.Length == 2 && !vm.AcceptCadSeamProposals([accIds[0], occId]) && vm.LastCommandError.Contains("PREFLIGHT_FAILED", StringComparison.Ordinal), "occluded CAD seam rejected fail-closed");
        Check(vm.AcceptCadSeamProposals(accIds) && vm.MultiSeamZoneState is { CadReviewStatus: "accepted", AcceptedSeamCount: 2 }, "AcceptCadSeamProposals accessible seams");

        var bridgeZone = new JsonArray(new JsonObject { ["id"] = 7, ["mode"] = "INSIDE_STOP", ["check_flange_and_wrist"] = true, ["origin_xyz_mm"] = new JsonArray(-965.0, 40.0, 1245.0), ["origin_rpy_rad"] = new JsonArray(0.0, 0.0, 0.0), ["min_xyz_mm"] = new JsonArray(-250.0, -250.0, -150.0), ["max_xyz_mm"] = new JsonArray(250.0, 250.0, 150.0) });
        Check(vm.ConfigureWorkspaceZones(bridgeZone) && !vm.PlanMultiSeamWeldJob("ms_zone_blk", "OPTIMAL_TSP", 55.0, 22.0, 220, 65.0) &&
              vm.LastCommandError.Contains("zone_violation", StringComparison.Ordinal), "workspace zone blocks multi-seam plan");
        Check(vm.ConfigureWorkspaceZones(new JsonArray(), new JsonArray()), "clear bridge zone");

        Check(vm.PlanMultiSeamWeldJob("ms_b17_live", "OPTIMAL_TSP", 55.0, 22.0, 220, 65.0) &&
              vm.MultiSeamZoneState is { MultiSeamArmed: true, MultiSeamWindowCount: >= 2 }, "Held-Karp multi-seam plan armed");
        string sessOpLog = Path.Combine(dataRoot, "sessions", "sess_e4u6_e2e", "operator_events.jsonl");
        int startsBefore = File.Exists(sessOpLog) ? File.ReadAllLines(sessOpLog, Encoding.UTF8).Count(l => l.Contains("\"weld_arc_started\"", StringComparison.Ordinal)) : 0;

        Check(vm.SetOperationMode("AUTO") && vm.StartJob(allowT1DryRun: false), "start multi-seam AUTO weld");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 90000, "multi-seam AUTO weld COMPLETED");
        string opText = File.ReadAllText(sessOpLog, Encoding.UTF8);
        int startsAfter = opText.Split('\n').Count(l => l.Contains("\"weld_arc_started\"", StringComparison.Ordinal));
        Check((startsAfter - startsBefore) >= 2 &&
              new[] { "configure_zones", "calibrate_ext_root_4pin", "extract_cad_seams", "reject_cad_seams", "accept_cad_seams", "plan_multiseam_weld", "jog_rtcp_coordinated" }
                  .All(act => opText.Contains($"\"{act}\"", StringComparison.Ordinal)) &&
              File.ReadAllText(Path.Combine(dataRoot, "sessions", percSessionId, "ai_predictions.jsonl"), Encoding.UTF8)
                  .Contains("cad_mesh_seam_extractor_v1", StringComparison.Ordinal), "multi-seam D7 logged >=2 arc ignitions + all 7 Wave 6 actions & D9 logged cad_mesh_seam_extractor_v1");

        Check(vm.SetOperationMode("MANUAL_T1") && vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "restore 6-axis after B17 Wave 6");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis re-homed after B17 Wave 6");
        Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0), "restore E4 recipe after B17 Wave 6");
    }

    private static void RunB16Wave5Workcell6dHandEyeAndDpRtcpE2e(PendantViewModel vm, string sixAxisModelId, string toolsDir, string dataRoot, string percSessionId)
    {
        static double[] Mul4(double[] a, double[] b)
        {
            var c = new double[16];
            for (int r = 0; r < 4; r++) for (int k = 0; k < 4; k++) c[4 * r + k] = a[4 * r] * b[k] + a[4 * r + 1] * b[4 + k] + a[4 * r + 2] * b[8 + k] + a[4 * r + 3] * b[12 + k];
            return c;
        }
        static double[] InvSe3(double[] t)
        {
            double[] o = [t[0], t[4], t[8], 0, t[1], t[5], t[9], 0, t[2], t[6], t[10], 0, 0, 0, 0, 1];
            o[3] = -(o[0] * t[3] + o[1] * t[7] + o[2] * t[11]); o[7] = -(o[4] * t[3] + o[5] * t[7] + o[6] * t[11]); o[11] = -(o[8] * t[3] + o[9] * t[7] + o[10] * t[11]);
            return o;
        }
        static double[] Se3Rpy(double x, double y, double z, double rd, double pd, double yd)
        {
            double r = HmiUnits.DegToRad(rd), p = HmiUnits.DegToRad(pd), yw = HmiUnits.DegToRad(yd);
            double cr = Math.Cos(r), sr = Math.Sin(r), cp = Math.Cos(p), sp = Math.Sin(p), cy = Math.Cos(yw), sy = Math.Sin(yw);
            return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y, -sp, cp * sr, cp * cr, z, 0, 0, 0, 1];
        }
        static JsonArray ToJ16(double[] m) => new(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14], m[15]);

        // 1. URDF-verified kr10r1420 package commissioning (<0.01 mm DH-vs-URDF gate in LoadRobotPackage)
        Check(vm.RefreshCatalogAndTools() && vm.CatalogModels.Any(m => m.ModelId == "kr10r1420"), "URDF-verified kr10r1420 in catalog");
        Check(vm.SelectRobotModel("kr10r1420") && vm.StartHoming(0.10), "select & home URDF-verified kr10r1420");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "kr10r1420 homed");
        Check(vm.SeamTrackingState is { ActiveIkSolver: "ANALYTICAL", ActiveWristType: "spherical" }, "kr10r1420 ANALYTICAL spherical");

        // 2. Return to 6-axis cell + certified torch_e2e: 6D TCP ABC (2-point), 4-Pt Indirect Base (Kabsch) & Hand-Eye AX=XB (<0.25 mm)
        Check(vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "select 6-axis for Wave 5 6D calibration");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis homed for Wave 5");
        Check(vm.SetWeldRecipe("mig_b16_w5", 6000.0, 21.0, 180.0, 150.0, preflowMs: 2.0, craterFillMs: 3.0, postflowMs: 3.0), "Wave 5 recipe");

        double[] qRefDeg = vm.JointDeg;
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressCartesianJog(-10.0, 0.0, 0.0, 0.10), "jog -X for TCP ABC point 1");
        for (int k = 0; k < 14; k++) { Thread.Sleep(40); vm.EvaluateWatchdogTick(); vm.PollTelemetryCycle(); }
        vm.ReleaseJog(); WaitUntil(vm, () => vm.RunnerState == "IDLE", 4000, "TCP ABC -X settled");
        double[] qNegXDeg = vm.JointDeg;
        Check(vm.StartHoming(0.10), "re-home before TCP ABC -Y"); WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "re-homed for TCP ABC -Y");
        Check(vm.PressCartesianJog(0.0, -10.0, 0.0, 0.10), "jog -Y for TCP ABC point 2");
        for (int k = 0; k < 14; k++) { Thread.Sleep(40); vm.EvaluateWatchdogTick(); vm.PollTelemetryCycle(); }
        vm.ReleaseJog(); vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 4000, "TCP ABC -Y settled");
        double[] qNegYDeg = vm.JointDeg;
        Check(vm.StartHoming(0.10), "re-home after TCP ABC points"); WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "re-homed after TCP ABC");
        Check(vm.CalibrateTcpOrientationAbc("torch_abc_w5", qRefDeg, qNegXDeg, qNegYDeg) &&
              vm.Workcell6dState is { LastAbcValid: true, LastAbcTcpId: "torch_abc_w5" } &&
              vm.ToolItems.Any(t => t.TcpId == "torch_abc_w5"), "CalibrateTcpOrientationAbc persisted & reloaded in catalog");

        double[] hp = vm.TcpXyzMm;
        double ox = hp[0] - 25.0, oy = hp[1] + 15.0, oz = hp[2] - 10.0;
        var cad4 = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(80.0, 0.0, 0.0), new JsonArray(0.0, 60.0, 0.0), new JsonArray(20.0, 20.0, 30.0));
        var tcp4 = new JsonArray(new JsonArray(ox, oy, oz), new JsonArray(ox, oy + 80.0, oz), new JsonArray(ox - 60.0, oy, oz), new JsonArray(ox - 20.0, oy + 20.0, oz + 30.0));
        Check(vm.CalibrateBaseIndirect4Pt("wp_b16_6d", cad4, tcp4) &&
              vm.Workcell6dState is { LastBase4Valid: true, LastBase4FrameId: "wp_b16_6d", LastBase4RmsMm: < 0.01 }, "CalibrateBaseIndirect4Pt Kabsch <0.01 mm");

        double[] xTrue = Se3Rpy(22.0, -14.0, 88.0, 4.0, -6.0, 10.0), tBt = Se3Rpy(840.0, 25.0, 490.0, -3.0, 5.0, 12.0);
        var aSeq = new JsonArray(); var bSeq = new JsonArray();
        foreach (var (ax, ay, az, ar, ap, ayw) in new[] { (610.0, 10.0, 520.0, 0.0, 5.0, 0.0), (635.0, 40.0, 505.0, 18.0, -12.0, 22.0), (590.0, -30.0, 535.0, -20.0, 16.0, -25.0), (620.0, 25.0, 485.0, 12.0, 20.0, -18.0), (600.0, -15.0, 510.0, -15.0, -18.0, 30.0) })
        {
            double[] a = Se3Rpy(ax, ay, az, ar, ap, ayw);
            aSeq.Add(ToJ16(a)); bSeq.Add(ToJ16(Mul4(InvSe3(Mul4(a, xTrue)), tBt)));
        }
        Check(vm.CalibrateHandEye("laser_he_w5", bSeq, null, aSeq, 0.25, true) &&
              vm.Workcell6dState is { HandEyeCalibrated: true, HandEyeSynced: true, HandEyeRmsMm: < 0.25 } &&
              vm.HandEyeBadgeText == "HAND-EYE: CALIBRATED [SYNC]" &&
              File.Exists(Path.Combine(toolsDir, "sensors", sixAxisModelId, "sensor_calib_rev_000001.json")), "CalibrateHandEye <0.25mm persisted & synced to perception");

        // 3. Displaced & Rotated Workpiece (+35, -22) mm, +12 deg -> LOCATE_WORKPIECE_6D -> premature START_JOB blocked -> reject -> colliding OBB blocked -> accept -> AUTO weld
        var refSeam = new JsonArray(new JsonArray(10.0, 0.0, 0.0), new JsonArray(30.0, 0.0, 0.0));
        Check(vm.LocateWorkpiece6d("wp_b16_6d", [35.0, -22.0, 0.0], [0.0, 0.0, 12.0], refSeam) &&
              vm.Workcell6dState is { HasPoseProposal: true, PoseReviewStatus: "proposal", PoseRmsMm: < 0.5 } &&
              vm.Workcell6dBadgeText == "WORKPIECE 6D: PENDING REVIEW", "LocateWorkpiece6d (+35,-22)mm +12deg proposal ready");
        Check(!vm.StartJob(true) && vm.LastCommandError.Contains("PREFLIGHT_FAILED", StringComparison.Ordinal), "premature START_JOB blocked while 6D pose unreviewed");
        Check(vm.RejectWorkpiecePose() && vm.Workcell6dBadgeText == "WORKPIECE 6D: REJECTED", "RejectWorkpiecePose");

        var colObs = new JsonArray(new JsonObject { ["obstacle_id"] = "clamp_w5", ["frame_id"] = "wp_b16_6d", ["kind"] = "fixture", ["center_mm"] = new JsonArray(20.0, 0.0, 8.0), ["half_extents_mm"] = new JsonArray(28.0, 28.0, 28.0), ["quat_wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0) });
        Check(vm.LocateWorkpiece6d("wp_b16_6d", [35.0, -22.0, 0.0], [0.0, 0.0, 12.0], refSeam, colObs) &&
              !vm.AcceptWorkpiecePose() && vm.Workcell6dState is { LastCollisionVerdict: "OBB_COLLISION", LastCollidingId: "clamp_w5" }, "localized OBB collision blocks AcceptWorkpiecePose");

        Check(vm.LocateWorkpiece6d("wp_b16_6d", [35.0, -22.0, 0.0], [0.0, 0.0, 12.0], refSeam) &&
              vm.SetOperationMode("AUTO") && vm.AcceptWorkpiecePose() && vm.Workcell6dBadgeText == "WORKPIECE 6D: ACCEPTED" &&
              vm.StartJob(allowT1DryRun: false), "AcceptWorkpiecePose + AUTO live weld start");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 50000, "6D localized AUTO weld COMPLETED");
        Check(vm.SetOperationMode("MANUAL_T1") && File.ReadAllText(Path.Combine(dataRoot, "sessions", percSessionId, "ai_predictions.jsonl"), Encoding.UTF8)
            .Contains("icp_point_to_plane_6d_v1", StringComparison.Ordinal), "D9 recorded icp_point_to_plane_6d_v1");

        // 4. Globally Optimal DP PA/1G RTCP on 8-Axis Cell (OBB rejection + AUTO execution)
        Check(vm.SelectRobotModel("ma2010_d500_8axis") && vm.StartHoming(0.10), "select 8-axis for DP RTCP");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "8-axis homed for DP RTCP");
        Check(vm.SetWeldRecipe("mig_b16_dp", 6000.0, 21.0, 180.0, 45.0, preflowMs: 2.0, craterFillMs: 3.0, postflowMs: 3.0), "8-axis DP recipe");
        vm.PollTelemetryCycle();
        var dpColWs = new JsonObject
        {
            ["schema_version"] = "world-snapshot/0.1", ["ts_ns"] = vm.DataPlaneState!.LastD1TsNs, ["scene_revision"] = 9UL, ["producer"] = "b16",
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad" }, ["frames"] = new JsonArray(),
            ["obstacles"] = new JsonArray(new JsonObject { ["obstacle_id"] = "pos_clamp_dp", ["frame_id"] = "base", ["kind"] = "fixture", ["center_mm"] = new JsonArray(-912.0, -10.0, 1275.0), ["half_extents_mm"] = new JsonArray(18.0, 42.0, 18.0), ["quat_wxyz"] = new JsonArray(1, 0, 0, 0) })
        };
        Check(!vm.OptimizeRtcpWeldJob("dp_col", new JsonArray(new JsonArray(-10.0, 0.0, 10.0), new JsonArray(10.0, 0.0, 10.0)), [0.6, 0.0, 0.8], 45.0, dpColWs) &&
              vm.LastCommandError.Contains("OBB_COLLISION", StringComparison.Ordinal), "OptimizeRtcpWeldJob rotating OBB collision rejected");
        Check(vm.OptimizeRtcpWeldJob("dp_b16_auto", new JsonArray(new JsonArray(-14.0, 0.0, 22.0), new JsonArray(14.0, 0.0, 22.0)), [0.28, 0.0, 0.96], 45.0) &&
              vm.Workcell6dBadgeText == "WORKPIECE 6D: DP RTCP ARMED" && vm.Workcell6dState is { DpArmed: true, LastDpMaxGravityDeg: < 2.0 }, "OptimizeRtcpWeldJob armed PA/1G <2 deg");
        Check(vm.SetOperationMode("AUTO") && vm.StartJob(allowT1DryRun: false), "start DP RTCP AUTO weld");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 50000, "DP RTCP AUTO weld COMPLETED");
        Check(vm.SetOperationMode("MANUAL_T1") && vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "restore 6-axis after B16 Wave 5");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis re-homed after B16 Wave 5");
        Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0), "restore E4 recipe after B16 Wave 5");
    }

    private static void WriteCobotFixtureYaml(string path)
    {
        const string yaml =
            "name: ur10e_cobot_weld\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: offset, home_position_deg: [0, -75, 95, -110, -90, 0], tcp_xyz_mm: [0, 0, 120], tcp_rpy_deg: [0, 0, 0], joints: [" +
            "{name: j1, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 180.7, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 150, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 3000}}," +
            "{name: j2, revolute: true, dh: {a_mm: -612.7, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 150, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 3000}}," +
            "{name: j3, revolute: true, dh: {a_mm: -571.55, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3600}}," +
            "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 174.15, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 210, max_acceleration_deg_s2: 650, max_jerk_deg_s3: 4000}}," +
            "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 119.85, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 210, max_acceleration_deg_s2: 650, max_jerk_deg_s3: 4000}}," +
            "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 116.55, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 240, max_acceleration_deg_s2: 750, max_jerk_deg_s3: 4500}}]}\n" +
            "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, allow_seam_offset: true, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -1800, workspace_x_max: 1800, workspace_y_min: -1800, workspace_y_max: 1800, workspace_z_min: -600, workspace_z_max: 1800, sigma_min_threshold: 0.005, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 120, travel_speed_max_mm_s: 400, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
        File.WriteAllText(path, yaml, new UTF8Encoding(false));
    }

    private static void RunB15Wave4CobotAndLiveSeamTrackingE2e(PendantViewModel vm, string sixAxisModelId, string pinDir, string dataRoot, string percSessionId)
    {
        vm.PollTelemetryCycle();
        Check(vm.SeamTrackingState is { ActiveIkSolver: "ANALYTICAL", ActiveWristType: "spherical", AllowSeamOffset: false } &&
              vm.IkSolverBadgeText == "IK: ANALYTICAL [SPHERICAL]" && vm.SeamTrackBadgeText == "SEAM TRACK: NOT ALLOWED", "spherical 6-axis reports ANALYTICAL & NOT ALLOWED");
        Check(vm.SetOperationMode("AUTO") && !vm.CanEnableSeamTracking && !vm.ConfigureSeamTracking(true) && vm.SetOperationMode("MANUAL_T1"), "seam tracking blocked on non-offset package");
        Check(vm.SelectRobotModel("ma2010_d500_8axis") && vm.IkSolverBadgeText == "IK: MULTI-AXIS" && !vm.SeamTrackingState!.AllowSeamOffset, "8-axis reports MULTI-AXIS");
        Check(vm.SelectRobotModel("ur10e_cobot_weld") && vm.SeamTrackingState is { ActiveIkSolver: "NUMERICAL", ActiveWristType: "offset", AllowSeamOffset: true } &&
              vm.IkSolverBadgeText == "IK: NUMERICAL [OFFSET]" && vm.SeamTrackBadgeText == "SEAM TRACK: OFF", "ur10e_cobot_weld reports NUMERICAL [OFFSET]");

        Check(vm.StartHoming(0.10), "start cobot homing");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "cobot homed");
        double j0Home = vm.JointDeg[0];
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 2.5, 0.10) && vm.IsJogActive, "cobot Deadman J0 jog");
        for (int k = 0; k < 5; k++) { Thread.Sleep(40); vm.EvaluateWatchdogTick(); vm.PollTelemetryCycle(); Check(vm.RunnerState != "FAULT_LATCHED", "cobot J0 jog safe"); }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 4000, "cobot J0 jog settled");
        Check(vm.JointDeg[0] > j0Home + 0.05, "cobot J0 moved");
        double yBeforeCart = vm.TcpXyzMm[1];
        Check(vm.PressCartesianJog(0.0, 8.0, 0.0, 0.10) && vm.IsJogActive, "cobot Deadman Cartesian +Y jog via numerical DLS");
        for (int k = 0; k < 8; k++) { Thread.Sleep(40); vm.EvaluateWatchdogTick(); vm.PollTelemetryCycle(); Check(vm.RunnerState != "FAULT_LATCHED", "cobot Cart jog safe"); }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 4000, "cobot Cartesian jog settled");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);
        Check(vm.TcpXyzMm[1] > yBeforeCart + 0.4, "cobot Cartesian jog moved +Y");
        Check(vm.StartHoming(0.10), "re-home cobot before scan & live seam weld");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "cobot re-homed");

        // Cobot Scan-to-Weld preflight (VerifyWeldDocPlansAndCollision via SolveRobotIk6) + Live Continuous Weld with (+2.2, -1.4) mm thermal drift
        Check(vm.SetWeldRecipe("mig_ur10_b15", 5500.0, 19.5, 160.0, 35.0, preflowMs: 2.0, craterFillMs: 2.0, postflowMs: 2.0) &&
              vm.ConfigureWeave("SINUSOIDAL", 0.8, 22.0, [0.0, 1.0, 0.0]), "cobot recipe & weave");
        double[] cp = vm.TcpXyzMm, cq = HmiUnits.RpyDegToQuatWxyz(vm.TcpRpyDeg);
        Check(vm.StartBaseCalibration("wp_ur10_cell") && vm.RecordBaseCalibrationPoint([cp[0], cp[1], cp[2]]) &&
              vm.RecordBaseCalibrationPoint([cp[0], cp[1] + 50.0, cp[2]]) && vm.RecordBaseCalibrationPoint([cp[0] - 50.0, cp[1], cp[2]]) &&
              vm.FinishBaseCalibration(), "cobot 3-pt base calibration");
        Check(vm.TriggerScan("wp_ur10_cell", 14.0, null, "laser_v_groove", "V_GROOVE") && vm.SetOperationMode("AUTO") && vm.AcceptSeamProposal(), "cobot Scan-to-Weld accept via SolveRobotIk6");
        Check(vm.SetWeldRecipe("mig_ur10_b15", 5500.0, 19.5, 160.0, 35.0, preflowMs: 2.0, craterFillMs: 2.0, postflowMs: 2.0), "clear accepted scan job before continuous weld");

        JsonObject Pose(double x, double y, double z) => new() { ["pos_mm"] = new JsonArray(x, y, z), ["quat_wxyz"] = new JsonArray(cq[0], cq[1], cq[2], cq[3]) };
        var segs = new JsonArray(
            new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(cp[0] + 28.0, cp[1], cp[2]), ["v_max_mm_s"] = 30.0, ["blend_radius_mm"] = 2.0 },
            new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(cp[0] + 48.0, cp[1] + 4.0, cp[2]), ["v_max_mm_s"] = 30.0 });
        Check(vm.PlanContinuousWeldJob("ur10_live_seam", cp, cq, segs, [0.0, 0.0, 8.0], [0.0, 0.0, 8.0]), "PlanContinuousWeldJob on ur10e_cobot_weld");
        File.WriteAllText(Path.Combine(pinDir, "seam_drift.txt"), "2.2 -1.4\n", Encoding.ASCII);
        Check(vm.CanEnableSeamTracking && vm.ConfigureSeamTracking(true, "v_groove", 4.0, 3.5, 25.0, true, 150.0, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]) &&
              vm.SeamTrackBadgeText == "SEAM TRACK: ARMED", "arm seam tracking on ur10e_cobot_weld");
        Check(vm.StartJob(allowT1DryRun: false), "start cobot AUTO live seam-tracked weld");
        double peakY = 0.0, minZ = 0.0;
        WaitUntil(vm, () =>
        {
            if (vm.SeamTrackingState is { TrackingState: "TRACKING" } st) { peakY = Math.Max(peakY, st.AppliedOffsetBaseMm[1]); minZ = Math.Min(minZ, st.AppliedOffsetBaseMm[2]); }
            return peakY > 1.2 && minZ < -0.7;
        }, 15000, "live thermal drift (+2.2, -1.4) mm tracked in RT");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 25000, "cobot seam-tracked weld COMPLETED");
        Check(vm.ViolationCode == 0 && File.ReadAllText(Path.Combine(dataRoot, "sessions", percSessionId, "ai_predictions.jsonl"), Encoding.UTF8)
            .Contains("laser_kalman_tracker_v1", StringComparison.Ordinal), "0 Shield faults & D9 recorded laser_kalman_tracker_v1");

        File.WriteAllText(Path.Combine(pinDir, "seam_drift.txt"), "0.0 0.0\n", Encoding.ASCII);
        Check(vm.ConfigureSeamTracking(false) && vm.SetOperationMode("MANUAL_T1") && vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "restore 6-axis cell after B15");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis re-homed after B15");
        Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0), "restore recipe after B15");
    }

    private static void WriteEightAxisFixtureYaml(string path)
    {
        const string yaml =
            "name: ma2010_d500_8axis\n" +
            "kinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [" +
            "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}}," +
            "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}}," +
            "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}}," +
            "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}," +
            "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}," +
            "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n" +
            "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [" +
            "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}}," +
            "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n" +
            "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
        File.WriteAllText(path, yaml, new UTF8Encoding(false));
    }

    private static void RunB14Wave3PositionerEightAxisRtcpAndLaserScanE2e(PendantViewModel vm, string sixAxisModelId, string toolsDir)
    {
        vm.PollTelemetryCycle();
        Check(vm.HasValidExternalAxes && vm.ExternalAxisCount == 0 && vm.ExtAxesBadgeText == PositionerSupervisionFormatter.NoneBadge &&
              !vm.PressJointJog(6, 2.0, 0.10) && !vm.CanControlPositionerInT1 && !vm.CanPlanRtcpWeld, "6-axis cell reports NONE & locks ext axes");
        Check(vm.RefreshCatalogAndTools() && vm.CatalogModels.Any(m => m.ModelId == "ma2010_d500_8axis" && m.NumJoints == 8), "8-axis package in catalog");
        Check(vm.SelectRobotModel("ma2010_d500_8axis") && vm.ExternalAxisCount == 2 && vm.ExtAxesBadgeText == "EXT 2-AXIS | UNVERIFIED", "select 8-axis model");
        Check(vm.StartHoming(0.10), "start 8-axis homing");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "8-axis homed");

        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(6, 3.0, 0.10) && vm.IsJogActive, "Deadman E1 jog start");
        for (int k = 0; k < 5; k++) { Thread.Sleep(45); vm.EvaluateWatchdogTick(); vm.PollTelemetryCycle(); Check(vm.RunnerState != "FAULT_LATCHED", "E1 jog keepalive"); }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 4000, "E1 jog settled");
        Check(vm.ExternalAxesState!.Axes[0].QDeg > 0.10, "E1 moved positive");

        Check(vm.PressJointJog(7, -3.0, 0.10) && vm.IsJogActive, "Deadman E2 jog start");
        for (int k = 0; k < 5; k++) { Thread.Sleep(45); vm.EvaluateWatchdogTick(); vm.PollTelemetryCycle(); }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 4000, "E2 jog settled");
        Check(vm.ExternalAxesState!.Axes[1].QDeg < -0.10, "E2 moved negative");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);

        Check(vm.SetPositionerAngle(0.0, 0.0, 0.20), "SetPositionerAngle E1=0 E2=0");
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 8000, "positioner returned to zero");
        Check(Math.Abs(vm.ExternalAxesState!.Axes[0].QDeg) < 0.05 && Math.Abs(vm.ExternalAxesState.Axes[1].QDeg) < 0.05, "E1/E2 settled at 0 deg");

        Check(vm.StartPositionerCalibration("POSITIONER_BASE") &&
              vm.RecordPositionerPoint([-980.0, 0.0, 840.0], 0.0, 0.0) &&
              vm.RecordPositionerPoint([-880.0, 0.0, 840.0], 0.0, 0.0) &&
              vm.RecordPositionerPoint([-980.0, 100.0, 840.0], 0.0, 0.0) &&
              vm.FinishPositionerCalibration(), "Phase A POSITIONER_BASE calibration");
        Check(vm.StartPositionerCalibration("WORKPIECE_FRAME") &&
              vm.RecordPositionerPoint([-970.0, -10.0, 1220.0], 0.0, 0.0) &&
              vm.RecordPositionerPoint([-850.0, -10.0, 1220.0], 0.0, 0.0) &&
              vm.RecordPositionerPoint([-970.0, 110.0, 1220.0], 0.0, 0.0) &&
              vm.FinishPositionerCalibration(), "Phase B WORKPIECE_FRAME calibration");
        Check(vm.StartPositionerCalibration("VERIFICATION", 0.5, 3) &&
              vm.RecordPositionerPoint([-930.0, 0.0, 1220.0], 0.0, 0.0) &&
              vm.RecordPositionerPoint([-980.0, -50.0, 1220.0], 0.0, 90.0) &&
              vm.RecordPositionerPoint([-1012.0, 0.0, 1226.0], 36.86989764584402, 0.0) &&
              vm.FinishPositionerCalibration(), "Phase C VERIFICATION (<0.05 mm)");
        Check(vm.ExternalAxesState is { Verified: true, CalibRevision: 3, MaxVerifyDeviationMm: < 0.05 } && vm.CanPlanRtcpWeld &&
              File.Exists(Path.Combine(toolsDir, "positioner", "ma2010_d500_8axis", "positioner_calib_rev_000003.json")), "positioner_calib_rev_000003 persisted");

        Check(vm.SetWeldRecipe("mig_b14_rtcp", 6000.0, 21.0, 180.0, 35.0, preflowMs: 2.0, craterFillMs: 3.0, postflowMs: 3.0) &&
              vm.ConfigureWeave("SINUSOIDAL", 1.0, 12.0), "recipe & weave for 8-axis RTCP");

        var staleWs = new JsonObject { ["schema_version"] = "world-snapshot/0.1", ["ts_ns"] = 1UL, ["scene_revision"] = 1UL, ["producer"] = "b14", ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad" }, ["frames"] = new JsonArray(), ["obstacles"] = new JsonArray() };
        var straightPts = new JsonArray(new JsonArray(-10.0, 0.0, 10.0), new JsonArray(10.0, 0.0, 10.0));
        Check(!vm.PlanRtcpWeldJob("rtcp_stale", straightPts, [0.0, 0.0, 1.0], 35.0, staleWs) && vm.LastCommandError.Contains("PREFLIGHT_STALE", StringComparison.Ordinal), "RTCP stale scene rejected");

        vm.PollTelemetryCycle();
        var rotWs = new JsonObject
        {
            ["schema_version"] = "world-snapshot/0.1", ["ts_ns"] = vm.DataPlaneState!.LastD1TsNs, ["scene_revision"] = 2UL, ["producer"] = "b14",
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad" }, ["frames"] = new JsonArray(),
            ["obstacles"] = new JsonArray(new JsonObject { ["obstacle_id"] = "pos_clamp", ["frame_id"] = "base", ["kind"] = "fixture", ["center_mm"] = new JsonArray(-912.0, -10.0, 1275.0), ["half_extents_mm"] = new JsonArray(14.0, 40.0, 16.0), ["quat_wxyz"] = new JsonArray(1, 0, 0, 0) })
        };
        Check(!vm.PlanRtcpWeldJob("rtcp_col", straightPts, [0.6, 0.0, 0.8], 35.0, rotWs) &&
              vm.LastCommandError.Contains("OBB_COLLISION", StringComparison.Ordinal) &&
              vm.ExternalAxesState is { LastCollisionVerdict: "OBB_COLLISION", LastCollidingId: "pos_clamp" }, "rotating faceplate OBB collision rejected");

        var curvedPts = new JsonArray(new JsonArray(-10.0, -5.0, 25.0), new JsonArray(0.0, 0.0, 25.0), new JsonArray(10.0, 5.0, 25.0));
        var curvedNrms = new JsonArray(new JsonArray(0.0, 0.0, 1.0), new JsonArray(0.28, 0.0, 0.96), new JsonArray(0.352, 0.264, 0.8979977728));
        Check(vm.PlanRtcpWeldJob("rtcp_b14_t1", curvedPts, [0.0, 0.0, 1.0], 35.0, null, curvedNrms) &&
              vm.ExternalAxesState is { RtcpJobState: "PREFLIGHT_OK", MaxGravityResidualDeg: < 1.0 }, "curved PA/1G RTCP weld planned");
        Check(vm.StartJob(allowT1DryRun: true), "start 8-axis RTCP T1 dry-run");
        Thread.Sleep(35);
        Check(vm.SetSpeedOverride(0.0) && vm.SpeedOverridePercent == 0, "8-axis RTCP T1 0% feed-hold");
        WaitUntil(vm, () => !vm.DriveRunning, 4000, "8-axis RTCP T1 0% feed-hold settled");
        Check(vm.JobState == "RUNNING" && vm.WeldState is { ArcOn: false }, "8-axis RTCP T1 0% feed-hold freezes motion without fault");
        Check(vm.SetSpeedOverride(1.0), "restore 100% after 8-axis RTCP T1 feed-hold");
        var swDry = Stopwatch.StartNew();
        while (swDry.ElapsedMilliseconds < 35000)
        {
            vm.PollTelemetryCycle();
            Check(vm.WeldState is { ArcOn: false, ArcCmd: false }, "8-axis RTCP T1 dry-run ArcOn false");
            if (vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE") break;
            Thread.Sleep(20);
        }
        Check(vm.JobState == "COMPLETED" && Math.Abs(vm.ExternalAxesState!.Axes[0].QDeg) > 5.0, "RTCP dry-run COMPLETED & E1 dynamically tilted");

        Check(vm.SetPositionerAngle(0.0, 0.0, 0.20), "reset E1/E2 before AUTO live RTCP");
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 8000, "E1/E2 reset before AUTO live RTCP");
        Check(vm.PlanRtcpWeldJob("rtcp_b14_auto", new JsonArray(new JsonArray(-12.0, 0.0, 25.0), new JsonArray(12.0, 0.0, 25.0)), [0.0, 0.0, 1.0], 35.0) &&
              vm.SetOperationMode("AUTO") && vm.StartJob(allowT1DryRun: false), "start 8-axis AUTO live RTCP weld");
        WaitUntil(vm, () => vm.WeldState is { ArcOn: true }, 15000, "8-axis RTCP live arc established");
        Check(vm.PauseJob() && vm.JobState == "PAUSED", "PAUSE_JOB during 8-axis RTCP");
        WaitUntil(vm, () => !vm.DriveRunning, 4000, "8-axis RTCP paused settle");
        Check(vm.SetSpeedOverride(0.50) && !vm.DriveRunning && vm.JobState == "PAUSED" && vm.SetSpeedOverride(1.0) && vm.ResumeJob(), "paused override held stationary & resumed");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 35000, "8-axis AUTO live RTCP COMPLETED");
        Check(vm.SetOperationMode("MANUAL_T1"), "return to T1 after 8-axis RTCP");

        // Restore 6-axis cell + certified torch + homing + recipe for Stage 5 (E5)
        Check(vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "restore 6-axis model before E5");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis re-homed before E5");
        Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0), "restore recipe before E5");
    }

    private sealed class ScanGateMockTransport(Func<string, long, IpcEnvelopeDto?> onReq) : IHmiIpcTransport
    {
        public bool Connected { get; set; } = true;
        public long NowMs { get; set; } = 1000;
        public JsonObject? LastPayload { get; private set; }
        public bool IsConnected => Connected;
        public void Connect(string r, string p, int t = 2000) => Connected = true;
        public void Disconnect() => Connected = false;
        public void Dispose() => Connected = false;
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) { envelope = null; return false; }
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        { LastPayload = payload; return onReq(type, NowMs) ?? new IpcEnvelopeDto("ipc/1.0", "OK_ACK", cid, NowMs, new JsonObject { ["ok"] = true }); }
    }

    private static void VerifyScanAndCalibrationInvariants()
    {
        Check(ScanSupervisionFormatter.FormatBadge(false, null) == ScanSupervisionFormatter.UnknownBadge &&
              ScanSupervisionFormatter.FormatReadout(false, null, null).Contains("UNKNOWN", StringComparison.Ordinal), "F058 offline scan unknown");
        var goodScan = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"perception_configured\":true,\"perception_online\":true,\"has_proposal\":true,\"review_status\":\"proposal\",\"proposal_id\":\"prop_1\",\"workpiece_frame_id\":\"wp1\",\"confidence\":0.92,\"rms_residual_mm\":0.15,\"scene_revision\":2,\"seam_points_wp_mm\":[[0,0,0],[20,0,0]],\"last_collision_verdict\":\"CLEAR\",\"last_colliding_id\":\"\"}")!.AsObject();
        var ssDto = IpcCodec.TryReadScanState(goodScan);
        Check(ssDto is { HasProposal: true, ReviewStatus: "proposal" } && ScanSupervisionFormatter.FormatBadge(true, ssDto).Contains("PROPOSAL READY", StringComparison.Ordinal));
        var uncfgScan = IpcCodec.TryReadScanState(new JsonObject(goodScan.Select(kv => KeyValuePair.Create(kv.Key, kv.Value?.DeepClone()))) { ["configured"] = false })!;
        Check(ScanSupervisionFormatter.FormatBadge(true, uncfgScan) == ScanSupervisionFormatter.UnknownBadge &&
              ScanSupervisionFormatter.FormatReadout(true, uncfgScan, null) == ScanSupervisionFormatter.UnknownReadout, "F058 unconfigured scan masked");

        JsonObject CloneScan(string key, JsonNode? val) { var c = (JsonObject)goodScan.DeepClone(); c[key] = val; return c; }
        var over128 = new JsonArray(); for (int i = 0; i < 129; i++) over128.Add(new JsonArray(0.0, 0.0, 0.0));
        Check(IpcCodec.TryReadScanState(CloneScan("review_status", "accepted")) is null &&
              IpcCodec.TryReadScanState(CloneScan("confidence", 0.0)) is null &&
              IpcCodec.TryReadScanState(CloneScan("confidence", 1.1)) is null &&
              IpcCodec.TryReadScanState(CloneScan("rms_residual_mm", -0.1)) is null &&
              IpcCodec.TryReadScanState(CloneScan("workpiece_frame_id", "base")) is null &&
              IpcCodec.TryReadScanState(CloneScan("proposal_id", "../bad")) is null &&
              IpcCodec.TryReadScanState(CloneScan("seam_points_wp_mm", new JsonArray(new JsonArray(0.0, 0.0, 0.0)))) is null &&
              IpcCodec.TryReadScanState(CloneScan("seam_points_wp_mm", over128)) is null &&
              IpcCodec.TryReadScanState(CloneScan("seam_points_wp_mm", new JsonArray(new JsonArray(0.0, 0.0), new JsonArray(1.0, 0.0, 0.0)))) is null &&
              IpcCodec.TryReadScanState(CloneScan("last_collision_verdict", "BOGUS")) is null &&
              IpcCodec.TryReadScanState(new JsonObject()) is null, "TryReadScanState negative fail-closed suite");

        var goodCal = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"tcp_active\":false,\"tcp_id\":\"tcp_1\",\"tcp_points_recorded\":4,\"last_tcp_valid\":true,\"last_tcp_xyz_mm\":[1.0,2.0,120.0],\"last_tcp_rms_mm\":0.04,\"base_active\":false,\"base_frame_id\":\"wp1\",\"base_points_recorded\":3,\"frame_revision\":2}")!.AsObject();
        var calDto = IpcCodec.TryReadCalibrationState(goodCal);
        Check(calDto is { Configured: true, LastTcpValid: true, FrameRevision: 2 } &&
              ScanSupervisionFormatter.FormatReadout(true, ssDto, calDto).Contains("RMS 0.04mm", StringComparison.Ordinal), "TryReadCalibrationState valid");
        var uncfgCal = IpcCodec.TryReadCalibrationState(new JsonObject(goodCal.Select(kv => KeyValuePair.Create(kv.Key, kv.Value?.DeepClone()))) { ["configured"] = false })!;
        Check(ScanSupervisionFormatter.FormatReadout(true, ssDto, uncfgCal).Contains("TCP: --- | BASE: ---", StringComparison.Ordinal), "F058 unconfigured calib masked");
        JsonObject CloneCal(string key, JsonNode? val) { var c = (JsonObject)goodCal.DeepClone(); c[key] = val; return c; }
        Check(IpcCodec.TryReadCalibrationState(CloneCal("ok", false)) is null &&
              IpcCodec.TryReadCalibrationState(CloneCal("tcp_points_recorded", -1)) is null &&
              IpcCodec.TryReadCalibrationState(CloneCal("tcp_points_recorded", (long)int.MaxValue + 1L)) is null &&
              IpcCodec.TryReadCalibrationState(CloneCal("last_tcp_rms_mm", -0.01)) is null &&
              IpcCodec.TryReadCalibrationState(CloneCal("last_tcp_xyz_mm", new JsonArray(1.0, 2.0))) is null &&
              IpcCodec.TryReadCalibrationState(CloneCal("tcp_id", "CON")) is null &&
              IpcCodec.TryReadCalibrationState(CloneCal("base_frame_id", "base")) is null, "TryReadCalibrationState negative fail-closed suite");

        var offlineDto = IpcCodec.TryReadScanState(new JsonObject(goodScan.Select(kv => KeyValuePair.Create(kv.Key, kv.Value?.DeepClone()))) { ["perception_online"] = false, ["has_proposal"] = false, ["review_status"] = "none" })!;
        Check(ScanSupervisionFormatter.FormatBadge(true, offlineDto).Contains("OFFLINE", StringComparison.Ordinal), "perception offline badge");

        bool corruptScan = false, corruptCalib = false, recipeConfigured = false; string mockMode = "MANUAL_T1";
        var mock = new ScanGateMockTransport((type, ts) => type switch
        {
            "GET_STATUS" => new IpcEnvelopeDto("ipc/1.0", "STATUS", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = mockMode, ["job_state"] = "EMPTY", ["job_id"] = "", ["current_segment"] = 0, ["total_segments"] = 0, ["recorded_waypoints"] = 0, ["last_violation_code"] = 0 }),
            "GET_IO_STATE" => new IpcEnvelopeDto("ipc/1.0", "IO_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["estop_active"] = false, ["drive_fault_active"] = false, ["drive_running"] = false, ["last_feedback_seq"] = 1UL, ["safety_verdict"] = 0, ["violation_code"] = 0 }),
            "GET_JOINT_POSITIONS" => new IpcEnvelopeDto("ipc/1.0", "JOINT_POSITIONS", "c", ts, new JsonObject { ["ok"] = true, ["q_rad"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0), ["tcp_id"] = "t1", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(400.0, 0.0, 500.0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) }),
            "GET_WELD_STATE" => new IpcEnvelopeDto("ipc/1.0", "WELD_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["recipe_configured"] = recipeConfigured, ["recipe_id"] = recipeConfigured ? "r1" : "", ["weld_state"] = "IDLE", ["fault_code"] = "NONE", ["weave_pattern"] = "NONE", ["weave_amplitude_mm"] = 0.0, ["weave_wavelength_mm"] = 10.0, ["arc_cmd"] = false, ["arc_on"] = false, ["gas_valve_cmd"] = false, ["gas_pressure_ok"] = true, ["power_source_fault"] = false, ["dry_run"] = false, ["has_weld_job"] = false, ["job_id"] = "", ["provenance_hash"] = "", ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 0.0, ["voltage_v"] = 0.0, ["current_a"] = 0.0, ["travel_speed_mm_s"] = 0.0 }, ["measured"] = new JsonObject { ["wire_feed_mm_min"] = 0.0, ["voltage_v"] = 0.0, ["current_a"] = 0.0 } }),
            "GET_SCAN_STATE" => corruptScan ? new IpcEnvelopeDto("ipc/1.0", "SCAN_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["review_status"] = "BOGUS" }) : new IpcEnvelopeDto("ipc/1.0", "SCAN_STATE", "c", ts, (JsonObject)goodScan.DeepClone()),
            "GET_CALIBRATION_STATE" => corruptCalib ? new IpcEnvelopeDto("ipc/1.0", "ERROR", "c", ts, new JsonObject { ["ok"] = false, ["error_code"] = "IO_ERROR" }) : new IpcEnvelopeDto("ipc/1.0", "CALIBRATION_STATE", "c", ts, (JsonObject)goodCal.DeepClone()),
            "SELECT_ROBOT_MODEL" => new IpcEnvelopeDto("ipc/1.0", "SELECT_ROBOT_MODEL_ACK", "c", ts, new JsonObject { ["ok"] = true }),
            _ => null
        });
        using var mvm = new PendantViewModel(mock, () => mock.NowMs);
        mvm.PollTelemetryCycle();
        Check(mvm.CanRejectSeamProposal && !mvm.CanAcceptSeamProposal && mvm.CanCalibrateInT1 && mvm.CanTriggerScan, "CanAcceptSeamProposal locked when RecipeConfigured==false");
        recipeConfigured = true; mockMode = "AUTO"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(mvm.CanAcceptSeamProposal && !mvm.CanCalibrateInT1, "CanCalibrateInT1 locked in AUTO while CanAcceptSeamProposal enabled with recipe");
        mockMode = "MANUAL_T1"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(mvm.RefreshCalibrationState() && mvm.CalibrationState is { LastTcpValid: true }, "mock RefreshCalibrationState populated");
        corruptCalib = true;
        Check(mvm.SelectRobotModel("m2") && mvm.CalibrationState is null && mvm.ScanReadoutText.Contains("TCP: --- | BASE: ---", StringComparison.Ordinal), "F058 SelectRobotModel + failed RefreshCalibrationState clears stale CalibrationState");
        corruptScan = true; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.HasValidScanState && mvm.PerceptionBadgeText == ScanSupervisionFormatter.UnknownBadge && !mvm.CanTriggerScan && !mvm.CanCalibrateInT1 && !mvm.CanAcceptSeamProposal && !mvm.CanRejectSeamProposal, "_scanPollFailed fail-closed locks scan & calib gates");
    }

    private static void RunE5ThreeProcessScanCalibAndCrashIsolation(PendantViewModel vm, Process percDaemon, string sixAxisModelId, string pinDir, string toolsDir, string dataRoot, string percSessionId)
    {
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 5000, "E5 idle ready");
        Check(vm.ConfigureWeave("NONE"), "reset weave for E5 scan/calib");

        double[] qh = vm.JointDeg.Select(HmiUnits.DegToRad).ToArray();
        Check(vm.StartTcpCalibration("torch_calib_e5", 1.5), "StartTcpCalibration");
        foreach (var wDeg in new[] { (0.0, 29.0, 0.0), (35.0, 45.0, 40.0), (-35.0, 52.0, -45.0), (22.0, 68.0, 75.0) })
            Check(vm.RecordTcpCalibrationPoint([qh[0], qh[1], qh[2], HmiUnits.DegToRad(wDeg.Item1), HmiUnits.DegToRad(wDeg.Item2), HmiUnits.DegToRad(wDeg.Item3)]), "RecordTcpCalibrationPoint");
        Check(vm.FinishTcpCalibration() && vm.CalibrationState is { LastTcpValid: true } csTcp && Math.Abs(csTcp.LastTcpXyzMm[2] - (-100.0)) < 0.05 && csTcp.LastTcpRmsMm < 0.05, "FinishTcpCalibration SVD wrist center");

        double[] hp = vm.TcpXyzMm;
        Check(vm.StartBaseCalibration("wp_e5_cell") &&
              vm.RecordBaseCalibrationPoint([hp[0], hp[1], hp[2]]) &&
              vm.RecordBaseCalibrationPoint([hp[0], hp[1] + 50.0, hp[2]]) &&
              vm.RecordBaseCalibrationPoint([hp[0] - 50.0, hp[1], hp[2]]) &&
              vm.FinishBaseCalibration(), "Base 3-pt calibration");
        Check(vm.CalibrationState is { FrameRevision: >= 1 } && Directory.GetFiles(Path.Combine(toolsDir, "frames"), "frame_registry_rev_*.json").Length >= 1, "frame_registry_rev persisted");

        var clampObs = new JsonArray(new JsonObject
        {
            ["obstacle_id"] = "clamp_e5", ["frame_id"] = "wp_e5_cell", ["kind"] = "fixture",
            ["center_mm"] = new JsonArray(9.0, 0.0, 0.0), ["half_extents_mm"] = new JsonArray(35.0, 35.0, 35.0), ["quat_wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0)
        });
        Check(vm.TriggerScan("wp_e5_cell", 18.0, clampObs) && vm.ScanState is { PerceptionOnline: true, HasProposal: true, ReviewStatus: "proposal" } && vm.CanAcceptSeamProposal, "scan with obstacle produces proposal");
        Check(!vm.StartJob(true) && !vm.AcceptSeamProposal() && vm.ScanState is { LastCollisionVerdict: "OBB_COLLISION", LastCollidingId: "clamp_e5" }, "premature START_JOB & colliding accept blocked");

        Check(vm.TriggerScan("wp_e5_cell", 14.0, null, "laser_v_groove", "V_GROOVE") &&
              vm.ScanState is { PerceptionOnline: true, HasProposal: true, ReviewStatus: "proposal" }, "B13 Laser 2D V-groove scan proposal");
        Check(!vm.TriggerScan("wp_e5_cell", 14.0, null, "laser_v_groove", "LAP_JOINT"), "conflicting preset/joint_type blocked");
        Check(vm.SetOperationMode("AUTO") && vm.AcceptSeamProposal() &&
              vm.ConfigureWeave("FIGURE8", 0.5, 10.0, [0.0, 1.0, 0.0], 0.55) && vm.StartJob(allowT1DryRun: false), "Laser scan accept + FIGURE8 recheck + AUTO start");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 35000, "Laser scan AUTO weld COMPLETED");
        Check(!vm.ConfigureWeave("NONE") && vm.LastCommandError.Contains("PREFLIGHT_STALE", StringComparison.Ordinal), "post-weld pose change invalidates stale accepted scan job");
        Check(vm.ConfigureWeave("NONE") && vm.SetOperationMode("MANUAL_T1"), "reset weave & return to T1 after stale scan cleared");

        Check(vm.TriggerScan("wp_e5_cell", 18.0) && vm.RejectSeamProposal() && vm.ScanState is { HasProposal: false, ReviewStatus: "rejected" } && !vm.CanAcceptSeamProposal, "operator reject clears proposal");
        Check(vm.TriggerScan("wp_e5_cell", 18.0) && vm.SetOperationMode("AUTO") && vm.AcceptSeamProposal(), "clean scan -> AUTO -> operator accept");
        Check(vm.StartJob(allowT1DryRun: false), "start accepted AI scan weld job");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 25000, "AI scan weld job COMPLETED");
        Check(vm.SetOperationMode("MANUAL_T1"), "return to MANUAL_T1 before hot-kill");

        string d9Path = Path.Combine(dataRoot, "sessions", percSessionId, "ai_predictions.jsonl");
        string d9All = File.ReadAllText(d9Path, Encoding.UTF8);
        Check(File.Exists(d9Path) && File.ReadAllLines(d9Path, Encoding.UTF8).Length >= 4 &&
              d9All.Contains("laser_profile_ransac_v1", StringComparison.Ordinal), "D9 ai_predictions.jsonl recorded fillet & laser_profile_ransac_v1");

        // Mid-weld perception hot-kill (F068) on ur10e_cobot_weld: TRACKING -> PERCEPTION_OFFLINE -> smooth decay to 0.0 -> COMPLETED with 0 Shield faults!
        Check(vm.SelectRobotModel("ur10e_cobot_weld") && vm.StartHoming(0.10), "select cobot for mid-weld hot-kill");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "cobot homed for mid-weld hot-kill");
        Check(vm.SetWeldRecipe("mig_ur10_kill", 5500.0, 19.5, 160.0, 22.0, preflowMs: 2.0, craterFillMs: 2.0, postflowMs: 2.0) &&
              vm.SetOperationMode("AUTO"), "cobot recipe & AUTO for mid-weld hot-kill");
        double[] kp = vm.TcpXyzMm, kq = HmiUnits.RpyDegToQuatWxyz(vm.TcpRpyDeg);
        var kSegs = new JsonArray(new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = new JsonObject { ["pos_mm"] = new JsonArray(kp[0] + 50.0, kp[1], kp[2]), ["quat_wxyz"] = new JsonArray(kq[0], kq[1], kq[2], kq[3]) }, ["v_max_mm_s"] = 22.0 });
        Check(vm.PlanContinuousWeldJob("ur10_hotkill_weld", kp, kq, kSegs, [0.0, 0.0, 6.0], [0.0, 0.0, 6.0]), "plan cobot hot-kill weld");
        File.WriteAllText(Path.Combine(pinDir, "seam_drift.txt"), "2.2 -1.4\n", Encoding.ASCII);
        Check(vm.ConfigureSeamTracking(true, "v_groove", 4.0, 3.5, 25.0, true, 150.0, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]) && vm.StartJob(false), "start cobot weld before hot-kill");
        WaitUntil(vm, () => vm.SeamTrackingState is { TrackingState: "TRACKING" } s && s.AppliedOffsetBaseMm[1] > 1.0, 15000, "cobot actively tracking before mid-weld kill");

        percDaemon.Kill(entireProcessTree: true);
        Check(percDaemon.WaitForExit(3000), "perception process terminated mid-weld");
        bool sawSeamOffline = false;
        WaitUntil(vm, () =>
        {
            if (vm.SeamTrackBadgeText == "SEAM TRACK: PERCEPTION OFFLINE (DECAY 0)") sawSeamOffline = true;
            return vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE";
        }, 30000, "cobot weld COMPLETED cleanly after mid-weld perception hot-kill");
        double[] finOff = vm.SeamTrackingState!.AppliedOffsetBaseMm;
        Check(sawSeamOffline && vm.ViolationCode == 0 && Math.Abs(finOff[0]) < 1e-3 && Math.Abs(finOff[1]) < 1e-3 && Math.Abs(finOff[2]) < 1e-3, "mid-weld F068 decayed offset to 0 with 0 Shield faults");
        File.WriteAllText(Path.Combine(pinDir, "seam_drift.txt"), "0.0 0.0\n", Encoding.ASCII);
        Check(vm.ConfigureSeamTracking(false) && vm.SetOperationMode("MANUAL_T1") && vm.SelectRobotModel(sixAxisModelId, "torch_e2e") && vm.StartHoming(0.10), "restore 6-axis after mid-weld hot-kill");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "6-axis homed after mid-weld hot-kill");
        long k0 = Stopwatch.GetTimestamp();
        bool scanDead = vm.TriggerScan("wp_e5_cell", 18.0);
        double killMs = ((Stopwatch.GetTimestamp() - k0) * 1000.0) / Stopwatch.Frequency;
        Check(!scanDead && killMs < 800.0 && vm.LastCommandError.Contains("IO_ERROR", StringComparison.Ordinal) &&
              vm.LastCommandError.Contains("perception_unavailable", StringComparison.OrdinalIgnoreCase) &&
              vm.PerceptionBadgeText.Contains("OFFLINE", StringComparison.Ordinal) && vm.IsSystemSafeReady, "F068 hot-kill perception crash isolated <800ms");
        long k6 = Stopwatch.GetTimestamp();
        bool locDead = vm.LocateWorkpiece6d("wp_b16_6d");
        double kill6Ms = ((Stopwatch.GetTimestamp() - k6) * 1000.0) / Stopwatch.Frequency;
        Check(!locDead && kill6Ms < 800.0 && vm.Workcell6dBadgeText == "WORKPIECE 6D: PERCEPTION OFFLINE" &&
              vm.Workcell6dState is { PerceptionOnline: false, HandEyeSynced: false } && vm.IsSystemSafeReady, "F068 LocateWorkpiece6d fails closed <800ms & clears HandEyeSynced");
        long k7 = Stopwatch.GetTimestamp();
        bool cadDead = vm.ExtractCadWeldSeams("wp_b16_6d");
        double kill7Ms = ((Stopwatch.GetTimestamp() - k7) * 1000.0) / Stopwatch.Frequency;
        Check(!cadDead && kill7Ms < 800.0 && vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: PERCEPTION OFFLINE" &&
              vm.MultiSeamZoneState is { PerceptionOnline: false } && vm.IsSystemSafeReady, "F068 ExtractCadWeldSeams fails closed <800ms");
        long k8 = Stopwatch.GetTimestamp();
        bool grvDead = vm.AnalyzeCurvedWeldGroove("wp_e5_cell");
        double kill8Ms = ((Stopwatch.GetTimestamp() - k8) * 1000.0) / Stopwatch.Frequency;
        Check(!grvDead && kill8Ms < 800.0 && vm.Wave7CellBadgeText == "WAVE 7: PERCEPTION OFFLINE" &&
              vm.Wave7CellState is { PerceptionOnline: false } && vm.IsSystemSafeReady, "F068 AnalyzeCurvedWeldGroove fails closed <800ms");
        long k9 = Stopwatch.GetTimestamp();
        bool beadDead = vm.InspectPostWeldBead("wp_e5_cell");
        double kill9Ms = ((Stopwatch.GetTimestamp() - k9) * 1000.0) / Stopwatch.Frequency;
        Check(!beadDead && kill9Ms < 800.0 && vm.Wave8OpsBadgeText == "WAVE 8: PERCEPTION OFFLINE" &&
              vm.Wave8OpsState is { PerceptionOnline: false } && vm.IsSystemSafeReady, "F068 InspectPostWeldBead fails closed <800ms");

        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 1.5, 0.10), "manual T1 jog unaffected after perception crash");
        Thread.Sleep(60); vm.PollTelemetryCycle(); vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 3000, "manual jog settled after perception crash");
        Check(vm.SetOperationMode("AUTO") && vm.LoadJob("job_u10_plain") && vm.StartJob(false), "manual job start unaffected after perception crash");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE", 15000, "manual job completed after perception crash");
        Check(vm.SetOperationMode("MANUAL_T1"), "return to MANUAL_T1 after manual fallback job");
    }

    private static string WaitForPerceptionEndpoint(string readyFile, Process proc, Task<string> errTask, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) { _ = errTask.Wait(1000); throw new InvalidOperationException("Perception daemon exited early: " + (errTask.IsCompletedSuccessfully ? errTask.Result : "")); }
            if (File.Exists(readyFile))
            {
                try { if (JsonNode.Parse(File.ReadAllText(readyFile, Encoding.UTF8))?["rep_endpoint"]?.GetValue<string>() is { Length: > 0 } ep) return ep; } catch { }
            }
            Thread.Sleep(20);
        }
        throw new TimeoutException("Timed out waiting for perception ready_file.");
    }

    private static void RunB13Wave2TwaJogSixWeavesAndContinuousWeld(PendantViewModel vm, string jobsDir)
    {
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "B13 homed ready");
        string rname = JsonNode.Parse(File.ReadAllText(Path.Combine(jobsDir, "seed_weld_u6.json"), Encoding.UTF8))!["robot_name"]!.GetValue<string>();
        void WriteJointJob(string id, double j5Deg) => File.WriteAllText(Path.Combine(jobsDir, id + ".json"), new JsonObject
        {
            ["schema_version"] = "waypoint-job/0.1", ["job_id"] = id, ["robot_name"] = rname, ["tcp_id"] = "torch_e2e", ["frame_id"] = "base",
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad" },
            ["waypoints"] = new JsonArray(new JsonObject { ["kind"] = "JOINT", ["q_rad"] = new JsonArray(0.0, HmiUnits.DegToRad(23.0), HmiUnits.DegToRad(6.0), 0.0, HmiUnits.DegToRad(j5Deg), 0.0), ["speed_scale"] = 0.90 })
        }.ToJsonString(), Encoding.UTF8);
        WriteJointJob("job_b13_j5_sing", 0.6);
        WriteJointJob("job_b13_home", 29.0);

        // 1. TWA Cartesian Jog near wrist singularity (J5 = 0.6 deg): smooth jog without wrist flip or fault latch
        Check(vm.SetOperationMode("AUTO") && vm.LoadJob("job_b13_j5_sing") && vm.StartJob(false), "move to J5=0.6 deg near wrist singularity");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE", 15000, "J5=0.6 deg reached");
        Check(vm.SetOperationMode("MANUAL_T1") && Math.Abs(vm.JointDeg[4] - 0.6) < 0.2, $"J5 near singularity ({vm.JointDeg[4]:F2} deg)");
        double j4Before = vm.JointDeg[3], j6Before = vm.JointDeg[5], yBefore = vm.TcpXyzMm[1];
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressCartesianJog(0.0, 8.0, 0.0, 0.10), "start TWA Cartesian +Y jog near J5=0.6 deg");
        for (int k = 0; k < 200; k++)
        {
            Thread.Sleep(12); vm.EvaluateWatchdogTick();
            if (k % 4 == 3) { vm.PollTelemetryCycle(); Check(vm.RunnerState != "FAULT_LATCHED", "TWA jog must not fault"); if (vm.TcpXyzMm[1] > yBefore + 1.2 || vm.RunnerState == "IDLE") break; }
        }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 15000, "TWA Cartesian jog settled");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);
        Check(vm.TcpXyzMm[1] > yBefore + 0.8 && Math.Abs(vm.JointDeg[3] - j4Before) < 25.0 && Math.Abs(vm.JointDeg[5] - j6Before) < 25.0, "TWA moved TCP +Y without wrist flip");
        Check(vm.SetOperationMode("AUTO") && vm.LoadJob("job_b13_home") && vm.StartJob(false), "restore home pose after TWA jog");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE", 15000, "home restored after TWA jog");
        Check(vm.SetOperationMode("MANUAL_T1"), "return to T1 before weave & continuous weld");

        // 2. All 6 active WeavePatterns + figure8_ratio over IPC + HMI readout
        Check(vm.SetWeldRecipe("mig_b13_e2e", 6000.0, 21.0, 180.0, 45.0, preflowMs: 2.0, craterFillMs: 3.0, postflowMs: 3.0), "SetWeldRecipe 45 mm/s for weave & cont weld");
        foreach (string pat in new[] { "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT", "NONE" })
        {
            Check(vm.ConfigureWeave(pat, pat == "NONE" ? 0.0 : 1.0, 14.0, [1.0, 0.0, 0.0], figure8Ratio: 0.65) &&
                  vm.WeldState?.WeavePattern == pat, $"E2E ConfigureWeave {pat}");
            if (pat == "FIGURE8") Check(Math.Abs(vm.WeldState!.WeaveFigure8Ratio - 0.65) < 1e-9 && vm.WeldReadoutText.Contains("r=0.65", StringComparison.Ordinal), "E2E FIGURE8 readout");
        }

        // 3. PLAN_CONTINUOUS_WELD_JOB (MoveL + CornerBlend + MoveC): OBB/stale block, T1 dry-run & AUTO live weld
        JsonArray BuildContSegs(double[] p, double[] q)
        {
            JsonObject Pose(double x, double y, double z) => new() { ["pos_mm"] = new JsonArray(x, y, z), ["quat_wxyz"] = new JsonArray(q[0], q[1], q[2], q[3]) };
            return new JsonArray(
                new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(p[0], p[1] + 10.0, p[2] - 5.0), ["v_max_mm_s"] = 45.0, ["a_max_mm_s2"] = 220.0, ["j_max_mm_s3"] = 1500.0, ["blend_radius_mm"] = 2.0 },
                new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(p[0] + 8.0, p[1] + 10.0, p[2] - 5.0), ["v_max_mm_s"] = 45.0, ["a_max_mm_s2"] = 220.0, ["j_max_mm_s3"] = 1500.0, ["blend_radius_mm"] = 0.0 },
                new JsonObject { ["kind"] = "MOVE_C", ["via_pose"] = Pose(p[0] + 12.0, p[1] + 6.0, p[2] - 5.0), ["target_pose"] = Pose(p[0] + 8.0, p[1] + 2.0, p[2] - 5.0), ["v_max_mm_s"] = 40.0, ["a_max_mm_s2"] = 200.0, ["j_max_mm_s3"] = 1400.0 });
        }
        double[] pT1 = (double[])vm.TcpXyzMm.Clone(), qT1 = HmiUnits.RpyDegToQuatWxyz(vm.TcpRpyDeg);
        var segsT1 = BuildContSegs(pT1, qT1);
        vm.PollTelemetryCycle();
        var staleWorld = new JsonObject
        {
            ["schema_version"] = "world-snapshot/0.1", ["ts_ns"] = 1UL, ["scene_revision"] = 1UL, ["producer"] = "hmi_test",
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad" }, ["frames"] = new JsonArray(), ["obstacles"] = new JsonArray()
        };
        Check(!vm.PlanContinuousWeldJob("cont_e2e_stale", [pT1[0], pT1[1], pT1[2] - 5.0], qT1, segsT1, [0.0, 0.0, 5.0], [0.0, 0.0, 5.0], staleWorld) &&
              vm.LastCommandError.Contains("PREFLIGHT_STALE", StringComparison.Ordinal), "PlanContinuousWeldJob stale scene rejected");
        vm.PollTelemetryCycle();
        ulong freshSceneTsNs = vm.DataPlaneState!.LastD1TsNs;
        var blkWorld = new JsonObject
        {
            ["schema_version"] = "world-snapshot/0.1", ["ts_ns"] = freshSceneTsNs, ["scene_revision"] = 2UL, ["producer"] = "hmi_test",
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad" }, ["frames"] = new JsonArray(),
            ["obstacles"] = new JsonArray(new JsonObject { ["obstacle_id"] = "clamp_c", ["frame_id"] = "base", ["kind"] = "fixture", ["center_mm"] = new JsonArray(pT1[0], pT1[1] + 10.0, pT1[2] - 5.0), ["half_extents_mm"] = new JsonArray(30.0, 30.0, 30.0), ["quat_wxyz"] = new JsonArray(1, 0, 0, 0) })
        };
        Check(!vm.PlanContinuousWeldJob("cont_e2e_blk", [pT1[0], pT1[1], pT1[2] - 5.0], qT1, segsT1, [0.0, 0.0, 5.0], [0.0, 0.0, 5.0], blkWorld) &&
              vm.LastCommandError.Contains("OBB_COLLISION", StringComparison.Ordinal) && vm.LastCommandError.Contains("clamp_c", StringComparison.Ordinal), "PlanContinuousWeldJob OBB collision rejected");
        Check(vm.PlanContinuousWeldJob("cont_e2e_t1", [pT1[0], pT1[1], pT1[2] - 5.0], qT1, segsT1, [0.0, 0.0, 5.0], [0.0, 0.0, 5.0]) &&
              vm.WeldState is { HasWeldJob: true, JobId: "cont_e2e_t1" } && vm.TotalSegments == 4, "PlanContinuousWeldJob T1");
        Check(vm.StartJob(allowT1DryRun: true), "start continuous weld T1 dry-run");
        var swDry = Stopwatch.StartNew();
        while (swDry.ElapsedMilliseconds < 35000)
        {
            vm.PollTelemetryCycle();
            Check(vm.WeldState is { ArcOn: false, ArcCmd: false }, "continuous T1 dry-run ArcOn false");
            if (vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE") break;
            Thread.Sleep(20);
        }
        Check(vm.JobState == "COMPLETED", "continuous T1 dry-run COMPLETED");

        double[] pAu = (double[])vm.TcpXyzMm.Clone(), qAu = HmiUnits.RpyDegToQuatWxyz(vm.TcpRpyDeg);
        Check(vm.SetOperationMode("AUTO") &&
              vm.PlanContinuousWeldJob("cont_e2e_auto", [pAu[0], pAu[1], pAu[2] - 5.0], qAu, BuildContSegs(pAu, qAu), [0.0, 0.0, 5.0], [0.0, 0.0, 5.0]) &&
              vm.StartJob(allowT1DryRun: false), "start continuous AUTO live weld");
        WaitUntil(vm, () => vm.WeldState is { ArcOn: true }, 15000, "continuous AUTO live arc established");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE" && vm.WeldState is { WeldState: "IDLE", ArcOn: false }, 35000, "continuous AUTO live weld COMPLETED");
        Check(vm.SetWeldRecipe("mig_e4_u6", 6200.0, 21.0, 180.0, 180.0, preflowMs: 2.0, craterFillMs: 4.0, postflowMs: 4.0) &&
              vm.LoadJob("job_b13_home") && vm.StartJob(false), "restore recipe & home before E5");
        WaitUntil(vm, () => vm.JobState == "COMPLETED" && vm.RunnerState == "IDLE", 15000, "home restored before E5");
        Check(vm.SetOperationMode("MANUAL_T1"), "return to T1 before E5");
    }

    private static void VerifyWeldCodecAndSupervisionInvariants()
    {
        Check(WeldSupervisionFormatter.FormatArcBadge(false, null) == WeldSupervisionFormatter.UnknownBadge &&
              WeldSupervisionFormatter.FormatReadout(false, null).Contains("UNKNOWN", StringComparison.Ordinal) &&
              !WeldSupervisionFormatter.FormatReadout(false, null).Contains("ARC OFF", StringComparison.Ordinal), "F058 offline badge & readout");
        Check(!WeldSupervisionFormatter.IsValidRecipeArgs(double.NaN, 20, 180, 150, 2, 0, 2, 0, 0) &&
              !WeldSupervisionFormatter.IsValidRecipeArgs(5000, 20, 180, 150, 2, 5, 2, 0, 0) &&
              !WeldSupervisionFormatter.IsValidWeaveArgs("SINUSOIDAL", 0.0, 20.0, null) &&
              !WeldSupervisionFormatter.IsValidWeaveArgs("FIGURE8", 1.0, 20.0, null, 0.0) &&
              !WeldSupervisionFormatter.IsValidWeaveArgs("FIGURE8", 1.0, 20.0, null, 1.1) &&
              WeldSupervisionFormatter.IsValidWeaveArgs("LINEAR", 1.0, 20.0, null) &&
              WeldSupervisionFormatter.IsValidWeaveArgs("CIRCULAR", 1.0, 20.0, null) &&
              WeldSupervisionFormatter.IsValidWeaveArgs("CRESCENT", 1.0, 20.0, null) &&
              WeldSupervisionFormatter.IsValidWeaveArgs("FIGURE8", 1.0, 20.0, null, 0.6) &&
              !WeldSupervisionFormatter.IsValidWeaveArgs("SINUSOIDAL", 1.0, 20.0, [0.0, 0.0, 0.0]), "recipe/weave negative & 6-weave validation");
        var goodWs = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"recipe_configured\":true,\"recipe_id\":\"r1\",\"weld_state\":\"ARC_ACTIVE\",\"fault_code\":\"NONE\",\"weave_pattern\":\"FIGURE8\",\"weave_amplitude_mm\":0.8,\"weave_wavelength_mm\":20.0,\"weave_figure8_ratio\":0.65,\"arc_cmd\":true,\"arc_on\":true,\"gas_valve_cmd\":true,\"gas_pressure_ok\":true,\"power_source_fault\":false,\"dry_run\":false,\"has_weld_job\":true,\"job_id\":\"wj1\",\"provenance_hash\":\"sha256:aa\",\"last_feedback_ts_ns\":99,\"requested\":{\"wire_feed_mm_min\":6000,\"voltage_v\":21,\"current_a\":180,\"travel_speed_mm_s\":180},\"measured\":{\"wire_feed_mm_min\":5910,\"voltage_v\":20.9,\"current_a\":177.6}}")!.AsObject();
        var dto = IpcCodec.TryReadWeldState(goodWs);
        Check(dto is { ArcOn: true, WeldState: "ARC_ACTIVE", WeavePattern: "FIGURE8", WeaveFigure8Ratio: 0.65 } &&
              WeldSupervisionFormatter.FormatArcBadge(true, dto) == "ARC ON (LIVE)" &&
              WeldSupervisionFormatter.FormatReadout(true, dto).Contains("r=0.65", StringComparison.Ordinal));
        var omittedF8 = (JsonObject)goodWs.DeepClone(); omittedF8.Remove("weave_figure8_ratio");
        Check(IpcCodec.TryReadWeldState(omittedF8) is { WeaveFigure8Ratio: 0.5 }, "omitted weave_figure8_ratio defaults to 0.5");
        var noneZeroF8 = (JsonObject)goodWs.DeepClone(); noneZeroF8["weave_pattern"] = "NONE"; noneZeroF8["weave_amplitude_mm"] = 0.0; noneZeroF8["weave_figure8_ratio"] = 0.0;
        Check(IpcCodec.TryReadWeldState(noneZeroF8) is { WeavePattern: "NONE", WeaveFigure8Ratio: 0.0 }, "NONE allows weave_figure8_ratio == 0.0");
        var badF8 = (JsonObject)goodWs.DeepClone(); badF8["weave_figure8_ratio"] = 0.0;
        var negF8 = (JsonObject)goodWs.DeepClone(); negF8["weave_figure8_ratio"] = -0.1;
        var overF8 = (JsonObject)goodWs.DeepClone(); overF8["weave_figure8_ratio"] = 1.01;
        var strF8 = (JsonObject)goodWs.DeepClone(); strF8["weave_figure8_ratio"] = "0.5";
        Check(IpcCodec.TryReadWeldState(badF8) is null && IpcCodec.TryReadWeldState(negF8) is null &&
              IpcCodec.TryReadWeldState(overF8) is null && IpcCodec.TryReadWeldState(strF8) is null, "weave_figure8_ratio bounds & type fail-closed");
        var badWs1 = (JsonObject)goodWs.DeepClone(); badWs1["weld_state"] = "BOGUS";
        var badWs2 = (JsonObject)goodWs.DeepClone(); badWs2["measured"]!["current_a"] = -1.0;
        Check(IpcCodec.TryReadWeldState(badWs1) is null && IpcCodec.TryReadWeldState(badWs2) is null && IpcCodec.TryReadWeldState(new JsonObject()) is null, "TryReadWeldState fail-closed");
        var uncfgDto = IpcCodec.TryReadWeldState(new JsonObject(goodWs.Select(kv => KeyValuePair.Create(kv.Key, kv.Value?.DeepClone()))) { ["configured"] = false })!;
        Check(WeldSupervisionFormatter.FormatArcBadge(true, uncfgDto) == WeldSupervisionFormatter.UnknownBadge &&
              WeldSupervisionFormatter.FormatReadout(true, uncfgDto) == WeldSupervisionFormatter.UnknownReadout, "F058 unconfigured WeldStateSnapshotDto masked");

        long now = 1000;
        var fake = new FakeHmiTransport { Connected = true, Configured = true, RunnerState = "IDLE", NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now);
        vm.PollTelemetryCycle(); vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "setup jog before weld fault");
        var faultWs = (JsonObject)goodWs.DeepClone(); faultWs["weld_state"] = "FAULT_LATCHED"; faultWs["fault_code"] = "ARC_LOSS"; faultWs["arc_on"] = true;
        fake.PubQueue.Enqueue(new IpcEnvelopeDto("ipc/1.0", "WELD_STATE", "evt-w1", now + 1, faultWs));
        now += 10; vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && !vm.IsSystemSafeReady && vm.SafetyBanner.Contains("INVALID", StringComparison.Ordinal), "weld_supported + missing GET_WELD_STATE triggers _weldPollFailed fail-closed");
        fake.RunnerState = "FAULT_LATCHED"; now += 10; vm.PollTelemetryCycle();
        Check(!vm.CanCheckFaultStep1, "_weldPollFailed blocks Step 1 ack even when motion fault pins clear");
        var stuckArcDto = IpcCodec.TryReadWeldState(faultWs)!;
        Check(WeldSupervisionFormatter.FormatArcBadge(true, stuckArcDto).Contains("ARC ON!", StringComparison.Ordinal), "welded contactor FAULT_LATCHED+ArcOn badge warning");
    }

    private static string BuildWeldJobFromSeed(string seedPath, string jobId, string tcpId)
    {
        var seed = JsonNode.Parse(File.ReadAllText(seedPath, Encoding.UTF8))!.AsObject();
        string rname = seed["robot_name"]!.GetValue<string>();
        var wp0 = seed["waypoints"]![0]!.AsObject();
        var pm = wp0["pos_mm"]!.AsArray(); var qwxyz = wp0["quat_wxyz"]!.AsArray();
        double hx = pm[0]!.GetValue<double>(), hy = pm[1]!.GetValue<double>(), hz = pm[2]!.GetValue<double>();
        double bw = qwxyz[0]!.GetValue<double>(), bx = qwxyz[1]!.GetValue<double>(), by = qwxyz[2]!.GetValue<double>(), bz = qwxyz[3]!.GetValue<double>();
        const double c = 0.70710678118654752440, s = -0.70710678118654752440;
        double qw = c * bw - s * bz, qx = c * bx - s * by, qy = c * by + s * bx, qz = c * bz + s * bw;
        JsonObject Sample(double x, double z, bool app, bool ret) => new()
        {
            ["position_mm"] = new JsonArray(x, 0.0, z),
            ["orientation"] = new JsonObject { ["format"] = "xyzw", ["value"] = new JsonArray(qx, qy, qz, qw) },
            ["approach"] = app, ["retract"] = ret, ["process"] = new JsonObject { ["travel_speed_mm_s"] = 180.0 }
        };
        var doc = new JsonObject
        {
            ["schema_version"] = "weld-job/0.1", ["job_id"] = jobId,
            ["source_provenance"] = new JsonObject { ["project_id"] = "p_u6", ["scan_asset_id"] = "s_u6", ["scan_revision"] = 6, ["producer"] = "cypweld", ["producer_version"] = "0.1.0", ["content_hash"] = "sha256:e406beef" },
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad", ["feed"] = "mm_s" },
            ["workpiece_frame"] = new JsonObject { ["frame_id"] = "wp_u6", ["parent"] = "base", ["transform_parent_to_frame"] = new JsonArray(0.0, -1.0, 0.0, hx, 1.0, 0.0, 0.0, hy, 0.0, 0.0, 1.0, hz, 0.0, 0.0, 0.0, 1.0) },
            ["seams"] = new JsonArray(new JsonObject { ["seam_id"] = "sm1", ["review_status"] = "accepted", ["geometry"] = new JsonObject { ["type"] = "polyline3d", ["frame_id"] = "wp_u6", ["points"] = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(20.0, 0.0, 0.0)) } }),
            ["torch_path"] = new JsonObject { ["status"] = "proposal", ["frame_id"] = "wp_u6", ["samples"] = new JsonArray(Sample(0.0, 10.0, true, false), Sample(0.0, 0.0, false, false), Sample(20.0, 0.0, false, false), Sample(20.0, 10.0, false, true)) },
            ["robot_requirements"] = new JsonObject { ["tcp_id"] = tcpId, ["robot_package_id"] = rname, ["external_axes"] = new JsonArray() },
            ["validation"] = new JsonObject { ["geometry_checked"] = true, ["ik_checked"] = false, ["collision_checked"] = false }
        };
        return doc.ToJsonString();
    }

    private static void RunStaWpfSmokeProcess(string appExe, string repEp, string pubEp)
    {
        var psi = new ProcessStartInfo(appExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
        psi.ArgumentList.Add("--sta-smoke"); psi.ArgumentList.Add(repEp); psi.ArgumentList.Add(pubEp);
        using var p = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start RobotHmi.App.");
        Task<string> outTask = p.StandardOutput.ReadToEndAsync(), errTask = p.StandardError.ReadToEndAsync();
        try
        {
            if (!p.WaitForExit(10000)) { try { p.Kill(true); p.WaitForExit(2000); } catch { } throw new TimeoutException("RobotHmi.App --sta-smoke timed out."); }
            Task.WaitAll([outTask, errTask], 2000);
            string stdout = outTask.IsCompletedSuccessfully ? outTask.Result : "", stderr = errTask.IsCompletedSuccessfully ? errTask.Result : "";
            Check(p.ExitCode == 0 && stdout.Contains("[STA_WPF_SMOKE_PASS]", StringComparison.Ordinal), $"WPF STA smoke failed (exit={p.ExitCode}): {stdout} {stderr}");
            Console.WriteLine(stdout.Trim());
        }
        finally { if (!p.HasExited) { try { p.Kill(true); p.WaitForExit(1000); } catch { } } }
    }

    private static (string Rep, string Pub) WaitForReadyEndpoints(string readyFile, Process daemon, Task<string> errTask, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (daemon.HasExited) { _ = errTask.Wait(1000); throw new InvalidOperationException("Daemon exited early: " + (errTask.IsCompletedSuccessfully ? errTask.Result : "")); }
            if (File.Exists(readyFile))
            {
                try
                {
                    if (JsonNode.Parse(File.ReadAllText(readyFile, Encoding.UTF8)) is JsonObject o &&
                        o["rep_endpoint"]?.GetValue<string>() is { Length: > 0 } rep && o["pub_endpoint"]?.GetValue<string>() is { Length: > 0 } pub)
                        return (rep, pub);
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException("Timed out waiting for daemon ready_file.");
    }

    private static void WaitUntil(PendantViewModel vm, Func<bool> pred, int timeoutMs, string desc)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs) { vm.PollTelemetryCycle(); if (pred()) return; Thread.Sleep(25); }
        throw new TimeoutException($"Timed out waiting for {desc} (runner={vm.RunnerState}, job={vm.JobState}, weld={vm.WeldState?.WeldState}, estop={vm.EstopActive}, err={vm.LastCommandError})");
    }

    private static void VerifySessionDataPlaneFiles(string dataRoot, string sessionId)
    {
        string sDir = Path.Combine(dataRoot, "sessions", sessionId);
        Check(File.Exists(Path.Combine(sDir, "summary.json")) && File.Exists(Path.Combine(sDir, "meta.json")), "summary & meta exist");
        Check(File.ReadAllText(Path.Combine(sDir, "meta.json"), Encoding.UTF8).Contains("\"closed\"", StringComparison.Ordinal), "session closed");
        string opLog = File.ReadAllText(Path.Combine(sDir, "operator_events.jsonl"), Encoding.UTF8);
        foreach (string tag in new[] { "upsert_tool", "select_tool", "start_homing", "set_speed_override", "ack_fault", "import_weld_job", "plan_continuous_weld", "set_recipe", "set_weave", "ack_weld_fault", "arc_stop", "start_pos_calib", "finish_pos_calib", "set_positioner_angle", "plan_rtcp_weld", "start_rtcp_job", "rtcp_job_completed", "finish_tcp_calib", "finish_base_calib", "scan_start", "reject_seam", "accept_seam", "finish_tcp_abc", "finish_base_indirect", "finish_hand_eye", "locate_workpiece_6d", "reject_workpiece_pose", "optimize_rtcp_dp", "configure_tool_payload", "configure_aut_ext", "aut_ext_start", "analyze_curved_groove", "accept_curved_groove", "plan_spline_multipass", "ack_backward_warning", "step_backward_on_path", "prepare_overlap_restart", "export_support_bundle" })
            Check(opLog.Contains(tag, StringComparison.Ordinal), "missing operator event: " + tag);
        string[] d3Lines = File.ReadAllLines(Path.Combine(sDir, "weld_process.jsonl"), Encoding.UTF8);
        Check(d3Lines.Length > 10, "D3 weld_process.jsonl has >10 records");
        bool sawLiveArcD3 = false;
        foreach (string l in d3Lines)
        {
            if (string.IsNullOrWhiteSpace(l)) continue;
            var jo = JsonNode.Parse(l)!.AsObject();
            Check(jo["schema_version"]?.GetValue<string>() == "weld-d3/0.1", "D3 schema");
            if (jo["dry_run"]!.GetValue<bool>()) Check(!jo["arc_on"]!.GetValue<bool>(), "D3 dry_run must have arc_on==false");
            if (jo["arc_on"]!.GetValue<bool>()) sawLiveArcD3 = true;
        }
        Check(sawLiveArcD3, "D3 recorded live arc_on==true");
        var rep = JsonNode.Parse(File.ReadAllText(Path.Combine(sDir, "weld_session_report.json"), Encoding.UTF8))!.AsObject();
        Check(rep["schema_version"]?.GetValue<string>() == "weld-session-report/0.1" && rep["fault_aborts"]!.GetValue<int>() >= 2 && rep["arc_on_cycles"]!.GetValue<int>() > 0, "weld_session_report.json");
        string uiLog = File.ReadAllText(Path.Combine(sDir, "ui_events.jsonl"), Encoding.UTF8);
        string safeLog = File.ReadAllText(Path.Combine(sDir, "safety_events.jsonl"), Encoding.UTF8);
        string critLog = File.ReadAllText(Path.Combine(dataRoot, "critical_safety.jsonl"), Encoding.UTF8);
        Check(uiLog.Length > 50 && safeLog.Contains("CARTESIAN", StringComparison.OrdinalIgnoreCase) && safeLog.Contains("ARC_LOSS", StringComparison.Ordinal) && critLog.Contains("E_STOP", StringComparison.OrdinalIgnoreCase), "D7/D8/D10 content");
    }

    private static void VerifyDataPlaneAndModelRolloutInvariants()
    {
        Check(DataFlywheelFormatter.FormatBadge(false, null) == DataFlywheelFormatter.UnknownBadge &&
              DataFlywheelFormatter.FormatReadout(false, null, null) == DataFlywheelFormatter.UnknownReadout, "F058 offline dataplane unknown");
        Check(!DataFlywheelFormatter.IsValidPromoteThresholds(double.NaN, 0.2) && !DataFlywheelFormatter.IsValidPromoteThresholds(0.0, 0.2) &&
              !DataFlywheelFormatter.IsValidPromoteThresholds(2.5, 0.2) && !DataFlywheelFormatter.IsValidPromoteThresholds(0.5, -0.1) &&
              !DataFlywheelFormatter.IsValidPromoteThresholds(0.5, 1.1) && DataFlywheelFormatter.IsValidPromoteThresholds(0.5, 0.2), "promote threshold validation");
        string shaA = new('a', 64), shaB = new('b', 64);
        var goodDp = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"session_open\":true,\"session_id\":\"s1\",\"d1_records_written\":42,\"dropped_d1_records\":0,\"d1_records_decimated\":10,\"last_d1_ts_ns\":1000,\"operator_events\":5,\"ui_events\":12,\"safety_events\":1,\"interventions\":1,\"disk_probe_valid\":true,\"disk_usage_pct\":45.2,\"disk_warning_active\":false,\"d1_shedding_active\":false,\"disk_alert\":\"OK\",\"safety_logging_protected\":true,\"perception_configured\":true,\"perception_online\":true,\"registry_synced\":true,\"registry_revision\":1,\"active_model_id\":\"ransac_fillet_v1\",\"active_model_version\":\"0.1.0\",\"active_model_sha256\":\"" + shaA + "\",\"has_canary_model\":true,\"canary_model_version\":\"0.2.0\",\"has_previous_model\":false}")!.AsObject();
        var dpDto = IpcCodec.TryReadDataPlaneState(goodDp);
        Check(dpDto is { Configured: true, D1RecordsWritten: 42, SafetyLoggingProtected: true } &&
              DataFlywheelFormatter.FormatBadge(true, dpDto).Contains("DATA OK", StringComparison.Ordinal), "valid DataPlaneStateDto");
        JsonObject CloneDp(params (string K, JsonNode? V)[] kv) { var c = (JsonObject)goodDp.DeepClone(); foreach (var (k, v) in kv) c[k] = v; return c; }
        var uncfgDp = IpcCodec.TryReadDataPlaneState(CloneDp(("configured", false)))!;
        Check(DataFlywheelFormatter.FormatBadge(true, uncfgDp) == DataFlywheelFormatter.UnknownBadge &&
              DataFlywheelFormatter.FormatReadout(true, uncfgDp, null) == DataFlywheelFormatter.UnknownReadout, "F058 unconfigured DataPlane masked");
        var warnDp = IpcCodec.TryReadDataPlaneState(CloneDp(("disk_usage_pct", 85.0), ("disk_warning_active", true), ("disk_alert", "DISK_WARNING")))!;
        var shedDp = IpcCodec.TryReadDataPlaneState(CloneDp(("disk_usage_pct", 92.0), ("disk_warning_active", true), ("d1_shedding_active", true), ("disk_alert", "DISK_WARNING")))!;
        var unprotDp = IpcCodec.TryReadDataPlaneState(CloneDp(("safety_logging_protected", false)))!;
        Check(DataFlywheelFormatter.FormatBadge(true, warnDp).Contains("DISK WARNING", StringComparison.Ordinal) &&
              DataFlywheelFormatter.FormatBadge(true, shedDp).Contains("D1 SHED", StringComparison.Ordinal) &&
              DataFlywheelFormatter.FormatBadge(true, unprotDp) == "D10 LOG UNPROTECTED", "warning/shedding/unprotected badges");
        Check(IpcCodec.TryReadDataPlaneState(CloneDp(("disk_usage_pct", -1.0))) is null &&
              IpcCodec.TryReadDataPlaneState(CloneDp(("disk_usage_pct", 101.0))) is null &&
              IpcCodec.TryReadDataPlaneState(CloneDp(("disk_usage_pct", 85.0))) is null && // >80% with disk_warning_active==false rejected
              IpcCodec.TryReadDataPlaneState(CloneDp(("disk_alert", "DISK_WARNING"))) is null &&
              IpcCodec.TryReadDataPlaneState(CloneDp(("d1_shedding_active", true))) is null &&
              IpcCodec.TryReadDataPlaneState(CloneDp(("registry_synced", false))) is null && // has_canary_model==true with registry_synced==false rejected
              IpcCodec.TryReadDataPlaneState(CloneDp(("disk_alert", "BOGUS"))) is null &&
              IpcCodec.TryReadDataPlaneState(CloneDp(("active_model_sha256", "short"))) is null &&
              IpcCodec.TryReadDataPlaneState(new JsonObject()) is null, "TryReadDataPlaneState fail-closed negatives");

        var goodReg = JsonNode.Parse("{\"ok\":true,\"revision\":2,\"active\":{\"model_id\":\"ransac_fillet_v1\",\"model_version\":\"0.1.0\",\"manifest_sha256\":\"" + shaA + "\"},\"has_canary\":true,\"canary\":{\"model_id\":\"ransac_fillet_v2\",\"model_version\":\"0.2.0\",\"manifest_sha256\":\"" + shaB + "\"},\"has_previous\":true,\"previous\":{\"model_id\":\"ransac_fillet_v1\",\"model_version\":\"0.0.9\",\"manifest_sha256\":\"" + shaA + "\"}}")!.AsObject();
        var regDto = IpcCodec.TryReadModelRegistry(goodReg);
        Check(regDto is { Revision: 2, HasCanary: true, HasPrevious: true, CanaryModelVersion: "0.2.0" }, "valid ModelRegistryStateDto");
        var badReg = (JsonObject)goodReg.DeepClone(); badReg["active"]!["manifest_sha256"] = "ZZZZ";
        var badReg2 = (JsonObject)goodReg.DeepClone(); badReg2["has_canary"] = false; // non-null canary while has_canary==false
        Check(IpcCodec.TryReadModelRegistry(badReg) is null && IpcCodec.TryReadModelRegistry(badReg2) is null && IpcCodec.TryReadModelRegistry(new JsonObject()) is null, "TryReadModelRegistry fail-closed");

        bool corruptDp = false, mockHomed = true; string mockRunner = "IDLE", mockMode = "MANUAL_T1", mockWeld = "IDLE"; ulong dpRev = 2;
        var mock = new ScanGateMockTransport((type, ts) => type switch
        {
            "GET_STATUS" => new IpcEnvelopeDto("ipc/1.0", "STATUS", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = mockHomed, ["speed_override"] = 1.0, ["runner_state"] = mockRunner, ["operation_mode"] = mockMode, ["job_state"] = "EMPTY", ["job_id"] = "", ["current_segment"] = 0, ["total_segments"] = 0, ["recorded_waypoints"] = 0, ["last_violation_code"] = 0 }),
            "GET_IO_STATE" => new IpcEnvelopeDto("ipc/1.0", "IO_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = mockHomed, ["estop_active"] = false, ["drive_fault_active"] = false, ["drive_running"] = false, ["last_feedback_seq"] = 1UL, ["safety_verdict"] = 0, ["violation_code"] = 0 }),
            "GET_JOINT_POSITIONS" => new IpcEnvelopeDto("ipc/1.0", "JOINT_POSITIONS", "c", ts, new JsonObject { ["ok"] = true, ["q_rad"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0), ["tcp_id"] = "t1", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(400.0, 0.0, 500.0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) }),
            "GET_WELD_STATE" => new IpcEnvelopeDto("ipc/1.0", "WELD_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["recipe_configured"] = true, ["recipe_id"] = "r1", ["weld_state"] = mockWeld, ["fault_code"] = "NONE", ["weave_pattern"] = "NONE", ["weave_amplitude_mm"] = 0.0, ["weave_wavelength_mm"] = 10.0, ["arc_cmd"] = mockWeld == "ARC_ACTIVE", ["arc_on"] = mockWeld == "ARC_ACTIVE", ["gas_valve_cmd"] = false, ["gas_pressure_ok"] = true, ["power_source_fault"] = false, ["dry_run"] = false, ["has_weld_job"] = false, ["job_id"] = "", ["provenance_hash"] = "", ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 0.0, ["voltage_v"] = 0.0, ["current_a"] = 0.0, ["travel_speed_mm_s"] = 0.0 }, ["measured"] = new JsonObject { ["wire_feed_mm_min"] = 0.0, ["voltage_v"] = 0.0, ["current_a"] = 0.0 } }),
            "GET_DATAPLANE_STATE" => corruptDp ? new IpcEnvelopeDto("ipc/1.0", "DATAPLANE_STATE", "c", ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["disk_alert"] = "CORRUPT" }) : new IpcEnvelopeDto("ipc/1.0", "DATAPLANE_STATE", "c", ts, CloneDp(("registry_revision", dpRev))),
            "GET_MODEL_REGISTRY" => new IpcEnvelopeDto("ipc/1.0", "MODEL_REGISTRY", "c", ts, (JsonObject)goodReg.DeepClone()),
            "SELECT_ROBOT_MODEL" => new IpcEnvelopeDto("ipc/1.0", "SELECT_ROBOT_MODEL_ACK", "c", ts, new JsonObject { ["ok"] = true }),
            _ => null
        });
        using var mvm = new PendantViewModel(mock, () => mock.NowMs, staleTimeoutMs: 500);
        mvm.PollTelemetryCycle();
        Check(mvm.HasValidDataPlane && mvm.RefreshModelRegistry() && !mvm.CanPromoteCanaryModel && !mvm.CanRollbackModel, "rollout locked before operator confirmation");
        mvm.OperatorModelRolloutConfirmed = true;
        Check(mvm.CanPromoteCanaryModel && mvm.CanRollbackModel, "rollout unlocked after confirmation");
        // Stale blackout (>500ms) during PollTelemetryCycle must clear OperatorModelRolloutConfirmed
        mock.NowMs += 700; mvm.PollTelemetryCycle();
        Check(!mvm.OperatorModelRolloutConfirmed && !mvm.CanPromoteCanaryModel, "stale blackout clears rollout confirmation");
        // Unhomed & active weld lock rollout; mode change & revision drift clear confirmation & stale registry cache
        mockHomed = false; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.CanConfirmModelRollout, "unhomed locks rollout");
        mockHomed = true; mockWeld = "ARC_ACTIVE"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.CanConfirmModelRollout, "active weld locks rollout");
        mockWeld = "IDLE"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        mvm.OperatorModelRolloutConfirmed = true;
        mockMode = "AUTO"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.OperatorModelRolloutConfirmed, "mode switch clears rollout confirmation");
        mockMode = "MANUAL_T1"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        mvm.OperatorModelRolloutConfirmed = true;
        dpRev = 3; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(mvm.ModelRegistryState is null && !mvm.OperatorModelRolloutConfirmed, "revision drift invalidates registry cache & confirmation");
        Check(mvm.RefreshModelRegistry());
        mvm.OperatorModelRolloutConfirmed = true;
        mockRunner = "FAULT_LATCHED"; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.OperatorModelRolloutConfirmed && !mvm.CanPromoteCanaryModel && !mvm.CanRollbackModel, "fault clears rollout confirmation");
        mockRunner = "IDLE"; corruptDp = true; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(!mvm.HasValidDataPlane && mvm.DataPlaneBadgeText == DataFlywheelFormatter.UnknownBadge && !mvm.CanPromoteCanaryModel, "_dataplanePollFailed F058 masks & locks");
        corruptDp = false; mock.NowMs += 10; mvm.PollTelemetryCycle();
        Check(mvm.RefreshModelRegistry()); mvm.OperatorModelRolloutConfirmed = true;
        Check(mvm.SelectRobotModel("m2") && mvm.ModelRegistryState is null && !mvm.OperatorModelRolloutConfirmed, "SelectRobotModel clears registry & confirmation");
    }

    private static JsonObject SendPerceptionRpc(string endpoint, string type, string cid, JsonObject payload, int timeoutMs = 3000)
    {
        string rest = endpoint.Substring(6); int colon = rest.LastIndexOf(':');
        using var tcp = new TcpClient { NoDelay = true, SendTimeout = timeoutMs, ReceiveTimeout = timeoutMs };
        tcp.Connect(rest.Substring(0, colon), int.Parse(rest.Substring(colon + 1), CultureInfo.InvariantCulture));
        var ns = tcp.GetStream();
        var g = new byte[64]; g[0] = 0xFF; g[8] = 0x01; g[9] = 0x7F; g[10] = 3; Encoding.ASCII.GetBytes("NULL").CopyTo(g, 12);
        ns.Write(g); ReadExactBytes(ns, new byte[64]);
        byte[] k = Encoding.ASCII.GetBytes("Socket-Type"), v = Encoding.ASCII.GetBytes("REQ");
        var rb = new byte[6 + 1 + k.Length + 4 + v.Length]; rb[0] = 5; Encoding.ASCII.GetBytes("READY").CopyTo(rb, 1);
        rb[6] = (byte)k.Length; k.CopyTo(rb, 7); BinaryPrimitives.WriteUInt32BigEndian(rb.AsSpan(7 + k.Length, 4), (uint)v.Length); v.CopyTo(rb, 7 + k.Length + 4);
        ns.Write([0x04, (byte)rb.Length]); ns.Write(rb); _ = ReadZmtpBody(ns);
        byte[] req = Encoding.UTF8.GetBytes(new JsonObject { ["schema_version"] = "perception-ipc/0.1", ["type"] = type, ["correlation_id"] = cid, ["ts_ms"] = 100, ["payload"] = payload }.ToJsonString());
        ns.Write([0x01, 0x00]);
        if (req.Length <= 255) ns.Write([0x00, (byte)req.Length]);
        else { var hdr = new byte[9]; hdr[0] = 0x02; BinaryPrimitives.WriteUInt64BigEndian(hdr.AsSpan(1, 8), (ulong)req.Length); ns.Write(hdr); }
        ns.Write(req);
        _ = ReadZmtpBody(ns);
        return JsonNode.Parse(Encoding.UTF8.GetString(ReadZmtpBody(ns)))!.AsObject();
    }
    private static void ReadExactBytes(NetworkStream s, byte[] buf) { for (int o = 0, r; o < buf.Length; o += r) if ((r = s.Read(buf, o, buf.Length - o)) <= 0) throw new EndOfStreamException(); }
    private static byte[] ReadZmtpBody(NetworkStream s)
    {
        var h = new byte[1]; ReadExactBytes(s, h); ulong len;
        if ((h[0] & 0x02) != 0) { var lb = new byte[8]; ReadExactBytes(s, lb); len = BinaryPrimitives.ReadUInt64BigEndian(lb); }
        else { var sb = new byte[1]; ReadExactBytes(s, sb); len = sb[0]; }
        var body = new byte[checked((int)len)]; if (body.Length > 0) ReadExactBytes(s, body); return body;
    }

    private static (int Code, string StdOut, string StdErr) RunPythonCli(string flywheelRepoDir, params string[] args)
    {
        var psi = new ProcessStartInfo("python") { WorkingDirectory = flywheelRepoDir, UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
        psi.ArgumentList.Add("-m"); psi.ArgumentList.Add("flywheel.cli");
        foreach (string a in args) psi.ArgumentList.Add(a);
        using var p = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start python flywheel.cli");
        var oTask = p.StandardOutput.ReadToEndAsync(); var eTask = p.StandardError.ReadToEndAsync();
        try
        {
            if (!p.WaitForExit(120000)) throw new TimeoutException("python flywheel.cli timed out");
            Task.WaitAll([oTask, eTask], 3000);
            return (p.ExitCode, oTask.IsCompletedSuccessfully ? oTask.Result : "", eTask.IsCompletedSuccessfully ? eTask.Result : "");
        }
        finally { if (!p.HasExited) { try { p.Kill(true); p.WaitForExit(2000); } catch { } } }
    }

    private static void WriteAtomicSimDiskProbe(string pinDir, string content)
    {
        string dst = Path.Combine(pinDir, "sim_disk_probe");
        string tmp = Path.Combine(pinDir, $"sim_disk_probe.{Guid.NewGuid():N}.tmp");
        File.WriteAllText(tmp, content, new UTF8Encoding(false));
        for (int attempt = 0; attempt < 20; attempt++)
        {
            try { File.Move(tmp, dst, overwrite: true); return; }
            catch (IOException) when (attempt < 19) { Thread.Sleep(5); }
            catch (UnauthorizedAccessException) when (attempt < 19) { Thread.Sleep(5); }
        }
    }

    private static void RunE6ClosedLoopFlywheelStage(string daemonExe, string percExe, string localPkgDir, string phase1DataRoot, string phase1SessionId, string phase1D9Path, string runRoot)
    {
        string? flywheelRepo = Environment.GetEnvironmentVariable("ROBOTHMI_FLYWHEEL_REPO_DIR");
        Check(!string.IsNullOrWhiteSpace(flywheelRepo) && Directory.Exists(Path.Combine(flywheelRepo, "flywheel")), "ROBOTHMI_FLYWHEEL_REPO_DIR must point to repo-perception-ai with flywheel/");
        string sDir = Path.Combine(phase1DataRoot, "sessions", phase1SessionId);
        string healthPath = Path.Combine(sDir, "dataplane_health.json");
        Check(File.Exists(healthPath), "Phase 1 dataplane_health.json written");
        var hdoc = JsonNode.Parse(File.ReadAllText(healthPath, Encoding.UTF8))!.AsObject();
        Check(hdoc["schema_version"]?.GetValue<string>() == "dataplane-health/0.1" && hdoc["safety_logging_protected"]!.GetValue<bool>(), "dataplane_health schema & D10 protected");

        // Direct raw D1+D3+D7+D8+D10 session (ZERO synthesis) fed directly into flywheel.cli under strict < 1 ms skew
        Check(File.Exists(Path.Combine(sDir, "joint_states.jsonl")) && File.Exists(Path.Combine(sDir, "weld_process.jsonl")), "direct raw D1 and D3 files exist");
        Check(hdoc["disk_probe_valid"]!.GetValue<bool>() && hdoc["disk_usage_pct"]!.GetValue<double>() is >= 49.5 and <= 50.5 &&
              !hdoc["disk_warning_active"]!.GetValue<bool>() && !hdoc["d1_shedding_active"]!.GetValue<bool>() &&
              hdoc["d1_records_written"]!.GetValue<ulong>() > 0UL && hdoc["d1_records_decimated"]!.GetValue<ulong>() == 0UL &&
              hdoc["dropped_d1_records"]!.GetValue<ulong>() == 0UL, "Phase 1 deterministic 50% probe recorded raw D1 with zero drops/decimation");
        Console.WriteLine($"[E6U5_D1_MODE] direct_raw_d1_written={hdoc["d1_records_written"]!.GetValue<ulong>()} disk_pct={hdoc["disk_usage_pct"]!.GetValue<double>():F2}");

        string dsOut = Path.Combine(runRoot, "flywheel_dataset");
        var rDs = RunPythonCli(flywheelRepo!, "build-dataset", "--sessions", sDir, "--d9", phase1D9Path, "--output", dsOut, "--max-sync-skew-ns", "1000000");
        Check(rDs.Code == 0 && File.Exists(Path.Combine(dsOut, "joints.parquet")) && File.Exists(Path.Combine(dsOut, "weld.parquet")) &&
              File.Exists(Path.Combine(dsOut, "interventions.parquet")) && File.Exists(Path.Combine(dsOut, "dataset_manifest.json")), $"direct flywheel build-dataset (<1ms) failed: {rDs.StdErr}");
        var dmDoc = JsonNode.Parse(File.ReadAllText(Path.Combine(dsOut, "dataset_manifest.json"), Encoding.UTF8))!.AsObject();
        long maxSkewNs = dmDoc["max_observed_sync_skew_ns"]!.GetValue<long>();
        var rc = dmDoc["row_counts"]!.AsObject();
        Check(dmDoc["compression"]?.GetValue<string>() == "zstd" && maxSkewNs >= 0 && maxSkewNs < 1_000_000L &&
              rc["joints"]!.GetValue<int>() > 0 && rc["weld"]!.GetValue<int>() > 0 && rc["interventions"]!.GetValue<int>() > 0 &&
              rc["operator_events"]!.GetValue<int>() > 0 && rc["ui_events"]!.GetValue<int>() > 0 &&
              rc["safety_events"]!.GetValue<int>() > 0 && rc["ai_predictions"]!.GetValue<int>() > 0,
              $"direct dataset_manifest zstd/<1ms/all-streams check failed (skew={maxSkewNs})");
        Console.WriteLine($"[B11U2_DIRECT_FLYWHEEL] joints={rc["joints"]} weld={rc["weld"]} d7={rc["operator_events"]} d8={rc["ui_events"]} d10={rc["safety_events"]} d9={rc["ai_predictions"]} interventions={rc["interventions"]} max_skew_ns={maxSkewNs}");
        var candPath = Path.Combine(runRoot, "candidate_v2.json");
        var candParams = new JsonObject { ["inlier_threshold_mm"] = 1.25, ["min_dihedral_deg"] = 25.0, ["min_seam_length_mm"] = 5.0, ["min_plane_inliers"] = 16, ["ransac_iterations"] = 256, ["rng_seed"] = 3842162415L };
        File.WriteAllText(candPath, new JsonObject { ["model_id"] = "ransac_fillet_v2", ["model_version"] = "0.2.0", ["params"] = candParams.DeepClone() }.ToJsonString(), new UTF8Encoding(false));
        // Negative gate: Phase 1 torture-test manifest (high jog-override intervention rate > 0.20) must fail closed (rc=2)
        string valRejOut = Path.Combine(runRoot, "validation_report_rejected.json");
        var rEvRej = RunPythonCli(flywheelRepo!, "evaluate-candidate", "--candidate-json", candPath, "--dataset-manifest", Path.Combine(dsOut, "dataset_manifest.json"), "--output", valRejOut);
        Check(rEvRej.Code == 2 && File.Exists(valRejOut) && !JsonNode.Parse(File.ReadAllText(valRejOut, Encoding.UTF8))!["safety_regression_passed"]!.GetValue<bool>(), "high-intervention torture manifest fails holdout gate closed");
        // Positive gate: independent holdout evaluation under default strict thresholds (<=0.5mm, <=1.0deg, <=0.20)
        string valOut = Path.Combine(runRoot, "validation_report.json");
        var rEv = RunPythonCli(flywheelRepo!, "evaluate-candidate", "--candidate-json", candPath, "--output", valOut);
        Check(rEv.Code == 0 && File.Exists(valOut), $"flywheel evaluate-candidate failed (rc={rEv.Code}): {rEv.StdOut} {rEv.StdErr}");
        var vdoc = JsonNode.Parse(File.ReadAllText(valOut, Encoding.UTF8))!.AsObject();
        Check(vdoc["safety_regression_passed"]!.GetValue<bool>(), "Python holdout gate passed");
        string candSha = vdoc["manifest_sha256"]!.GetValue<string>(), repSha = vdoc["report_sha256"]!.GetValue<string>();
        double rmsMm = vdoc["holdout_rms_mm"]!.GetValue<double>(), intRate = vdoc["observed_intervention_rate"]!.GetValue<double>();

        // Phase 2 live 3-process canary registration -> HMI gated promote -> D9 SHA verification -> HMI gated rollback -> deterministic 95% D1 shedding
        string p2Root = Path.Combine(runRoot, "phase2"), p2Data = Path.Combine(p2Root, "data"), p2Jobs = Path.Combine(p2Root, "jobs"), p2Tools = Path.Combine(p2Root, "tools"), p2Pins = Path.Combine(p2Root, "pins");
        string p2PercDir = Path.Combine(p2Data, "sessions", "sess_perc_p2"), p2PercReady = Path.Combine(p2Root, "p_ready.json"), p2PercStop = Path.Combine(p2Root, "p.stop");
        string p2Ready = Path.Combine(p2Root, "d_ready.json"), p2Stop = Path.Combine(p2Root, "d.stop");
        Directory.CreateDirectory(p2PercDir); Directory.CreateDirectory(p2Jobs); Directory.CreateDirectory(p2Tools); Directory.CreateDirectory(p2Pins);
        WriteAtomicSimDiskProbe(p2Pins, "107374182400 53687091200\n"); // 50% healthy start

        var pPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
        foreach (string a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", p2PercDir, "--ready-file", p2PercReady, "--stop-file", p2PercStop, "--max-runtime-ms", "120000" }) pPsi.ArgumentList.Add(a);
        using var p2Perc = Process.Start(pPsi) ?? throw new InvalidOperationException("Phase 2 perception launch failed.");
        var p2PercErr = p2Perc.StandardError.ReadToEndAsync();
        Process? p2Ctrl = null; Task<string>? p2CtrlErr = null;
        try
        {
            string p2PercEp = WaitForPerceptionEndpoint(p2PercReady, p2Perc, p2PercErr, 5000);
            // Rejected validation report (safety_regression_passed=false) must be refused by perception daemon
            var rejRep = SendPerceptionRpc(p2PercEp, "REGISTER_CANARY_MODEL", "e6-reg-rej", new JsonObject
            {
                ["model_id"] = "ransac_fillet_v2", ["model_version"] = "0.2.0", ["manifest_sha256"] = candSha,
                ["validation_report_sha256"] = repSha, ["safety_regression_passed"] = false,
                ["holdout_rms_mm"] = rmsMm, ["holdout_intervention_rate"] = 0.25, ["params"] = candParams.DeepClone()
            });
            Check(rejRep["type"]?.GetValue<string>() == "ERROR", "REGISTER_CANARY_MODEL must reject safety_regression_passed=false");
            var regRep = SendPerceptionRpc(p2PercEp, "REGISTER_CANARY_MODEL", "e6-reg", new JsonObject
            {
                ["model_id"] = "ransac_fillet_v2", ["model_version"] = "0.2.0", ["manifest_sha256"] = candSha,
                ["validation_report_sha256"] = repSha, ["safety_regression_passed"] = true,
                ["holdout_rms_mm"] = rmsMm, ["holdout_intervention_rate"] = intRate, ["params"] = candParams.DeepClone()
            });
            Check(regRep["type"]?.GetValue<string>() == "CANARY_MODEL_REGISTERED", $"REGISTER_CANARY_MODEL failed: {regRep.ToJsonString()}");

            var cPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            cPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = p2PercEp;
            foreach (string a in new[] { "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkgDir, "--jobs-dir", p2Jobs, "--tools-dir", p2Tools, "--data-root", p2Data, "--session-id", "sess_e6_p2", "--operator-id", "op_hmi", "--ready-file", p2Ready, "--stop-file", p2Stop, "--sim-pin-dir", p2Pins, "--d1-decimation-stride", "1", "--cycle-sleep-us", "300", "--max-runtime-ms", "120000" }) cPsi.ArgumentList.Add(a);
            p2Ctrl = Process.Start(cPsi) ?? throw new InvalidOperationException("Phase 2 controller launch failed.");
            p2CtrlErr = p2Ctrl.StandardError.ReadToEndAsync();
            var (rep2, pub2) = WaitForReadyEndpoints(p2Ready, p2Ctrl, p2CtrlErr, 5000);

            using var vm2 = new PendantViewModel(staleTimeoutMs: 600, keepaliveIntervalMs: 60);
            Check(vm2.Connect(rep2, pub2, 3000) && vm2.RefreshCatalogAndTools(), "Phase 2 connect");
            string mid = vm2.CatalogModels.First(m => m.ModelId.Contains("valid", StringComparison.OrdinalIgnoreCase)).ModelId;
            Check(vm2.SelectRobotModel(mid) && vm2.StartHoming(0.10), "Phase 2 select & home");
            WaitUntil(vm2, () => vm2.IsHomed && vm2.RunnerState == "IDLE", 15000, "Phase 2 homed");
            Check(vm2.DataPlaneState is { DiskProbeValid: true, DiskWarningActive: false, D1SheddingActive: false, SafetyLoggingProtected: true } &&
                  vm2.DataPlaneBadgeText == "DATA OK | DISK 50%", "Phase 2 starts healthy at 50% sim_disk_probe");
            double[] hp = vm2.TcpXyzMm;
            Check(vm2.StartBaseCalibration("wp_e6") && vm2.RecordBaseCalibrationPoint([hp[0], hp[1], hp[2]]) && vm2.RecordBaseCalibrationPoint([hp[0], hp[1] + 50.0, hp[2]]) && vm2.RecordBaseCalibrationPoint([hp[0] - 50.0, hp[1], hp[2]]) && vm2.FinishBaseCalibration(), "Phase 2 base calib");
            Check(vm2.HasValidDataPlane && vm2.RefreshModelRegistry() && vm2.ModelRegistryState is { ActiveModelVersion: "0.1.0", HasCanary: true, CanaryModelVersion: "0.2.0" }, "Phase 2 registry synced");
            Check(vm2.TriggerScan("wp_e6", 18.0) && vm2.ScanState is { HasProposal: true }, "Phase 2 scan creates pending proposal");
            Check(!vm2.CanPromoteCanaryModel && !vm2.PromoteCanaryModel(), "promote blocked before confirmation");
            vm2.OperatorModelRolloutConfirmed = true;
            Check(vm2.CanPromoteCanaryModel && vm2.PromoteCanaryModel() && !vm2.OperatorModelRolloutConfirmed, "HMI gated promote succeeded");
            Check(vm2.ModelRegistryState is { ActiveModelVersion: "0.2.0", HasPrevious: true } && vm2.ScanState is { HasProposal: false }, "active=0.2.0 & pending scan invalidated");

            Check(vm2.TriggerScan("wp_e6", 18.0), "scan with promoted 0.2.0");
            string d9P2 = Path.Combine(p2PercDir, "ai_predictions.jsonl");
            string lastD9Prom = File.ReadAllLines(d9P2, Encoding.UTF8).Last(l => !string.IsNullOrWhiteSpace(l));
            Check(lastD9Prom.Contains("\"model_version\":\"0.2.0\"", StringComparison.Ordinal) && lastD9Prom.Contains(candSha, StringComparison.Ordinal), "D9 stamped promoted version & Python manifest_sha256");

            Check(!vm2.CanRollbackModel && !vm2.RollbackModel(), "rollback blocked before confirmation");
            vm2.OperatorModelRolloutConfirmed = true;
            Check(vm2.CanRollbackModel && vm2.RollbackModel() && !vm2.OperatorModelRolloutConfirmed && vm2.ModelRegistryState is { ActiveModelVersion: "0.1.0" }, "HMI gated rollback to 0.1.0");
            Check(vm2.TriggerScan("wp_e6", 18.0), "scan after rollback");
            string lastD9Rb = File.ReadAllLines(d9P2, Encoding.UTF8).Last(l => !string.IsNullOrWhiteSpace(l));
            Check(lastD9Rb.Contains("\"model_version\":\"0.1.0\"", StringComparison.Ordinal), "D9 reverted to 0.1.0");

            // Deterministic >90% (95%) D1 shedding verification independent of host drive C: fullness + 100% D10 preservation
            WriteAtomicSimDiskProbe(p2Pins, "107374182400 5368709120\n"); // 95% used -> D1 shed
            WaitUntil(vm2, () => vm2.DataPlaneState is { DiskProbeValid: true, DiskWarningActive: true, D1SheddingActive: true, SafetyLoggingProtected: true, DroppedD1Records: > 0 } &&
                vm2.DataPlaneBadgeText == "DISK WARNING 95% (D1 SHED)", 5000, "deterministic 95% D1 shedding active before E-stop");
            Check(vm2.DataPlaneState!.DiskUsagePct is >= 94.5 and <= 95.5 && vm2.IsDiskWarningActive, "95% shedding telemetry exact");
            ulong safeBefore = vm2.DataPlaneState.SafetyEvents;
            ulong d1WrittenAtShed = vm2.DataPlaneState.D1RecordsWritten;
            ulong droppedAtShed = vm2.DataPlaneState.DroppedD1Records;
            File.WriteAllText(Path.Combine(p2Pins, "estop_assert"), "1", Encoding.ASCII);
            WaitUntil(vm2, () => vm2.EstopActive && vm2.RunnerState == "FAULT_LATCHED" &&
                vm2.DataPlaneState is { D1SheddingActive: true, SafetyLoggingProtected: true } &&
                vm2.DataPlaneState.SafetyEvents > safeBefore && vm2.DataPlaneState.DroppedD1Records > droppedAtShed,
                5000, "E-stop D10 recorded while D1 actively shedding");
            Check(vm2.DataPlaneState.D1RecordsWritten == d1WrittenAtShed, "D1 stayed shed (0 writes) while D10 E_STOP was recorded");
            File.WriteAllText(Path.Combine(p2Pins, "estop_release"), "1", Encoding.ASCII);
            WaitUntil(vm2, () => !vm2.EstopActive && vm2.CanCheckFaultStep1, 3000, "Phase 2 estop released under 95% shedding");
            vm2.OperatorPhysicalCheckConfirmed = true;
            Check(vm2.AcknowledgeSafetyFault() && vm2.RunnerState == "IDLE" &&
                  vm2.DataPlaneState is { D1SheddingActive: true, SafetyLoggingProtected: true }, "2-step ack succeeds while 95% shedding active");
            vm2.Disconnect();
        }
        finally
        {
            if (p2Ctrl is not null)
            {
                try { File.WriteAllText(p2Stop, "stop", Encoding.ASCII); } catch { }
                try { if (!p2Ctrl.WaitForExit(5000)) { p2Ctrl.Kill(true); p2Ctrl.WaitForExit(2000); } } catch { }
                try { _ = p2CtrlErr?.Wait(1000); } catch { }
            }
            try { File.WriteAllText(p2PercStop, "stop", Encoding.ASCII); } catch { }
            try { if (!p2Perc.WaitForExit(3000)) { p2Perc.Kill(true); p2Perc.WaitForExit(2000); } } catch { }
            try { _ = p2PercErr.Wait(1000); } catch { }
        }
        using (p2Ctrl!) Check(p2Ctrl.ExitCode == 0, $"Phase 2 controller exit code {p2Ctrl.ExitCode}");
        Check(p2Perc.ExitCode == 0, $"Phase 2 perception exit code {p2Perc.ExitCode}");
        string p2SessDir = Path.Combine(p2Data, "sessions", "sess_e6_p2");
        string p2OpLog = File.ReadAllText(Path.Combine(p2SessDir, "operator_events.jsonl"), Encoding.UTF8);
        Check(p2OpLog.Contains("model_canary_promoted", StringComparison.Ordinal) && p2OpLog.Contains("model_rolled_back", StringComparison.Ordinal), "D7 audit logged promote & rollback");
        var p2Health = JsonNode.Parse(File.ReadAllText(Path.Combine(p2SessDir, "dataplane_health.json"), Encoding.UTF8))!.AsObject();
        Check(p2Health["disk_probe_valid"]!.GetValue<bool>() && p2Health["disk_usage_pct"]!.GetValue<double>() > 90.0 &&
              p2Health["disk_warning_active"]!.GetValue<bool>() && p2Health["d1_shedding_active"]!.GetValue<bool>() &&
              p2Health["dropped_d1_records"]!.GetValue<ulong>() > 0UL && p2Health["safety_logging_protected"]!.GetValue<bool>(),
              "Phase 2 dataplane_health.json confirms deterministic >90% shedding & D10 protection");
        string p2SafeLog = File.ReadAllText(Path.Combine(p2SessDir, "safety_events.jsonl"), Encoding.UTF8);
        string p2CritLog = File.ReadAllText(Path.Combine(p2Data, "critical_safety.jsonl"), Encoding.UTF8);
        Check(p2SafeLog.Contains("E_STOP", StringComparison.OrdinalIgnoreCase) && p2CritLog.Contains("E_STOP", StringComparison.OrdinalIgnoreCase),
              "D10 safety_events.jsonl & critical_safety.jsonl preserved 100% during >90% D1 shedding");
        Console.WriteLine($"[B11U2_SHED_CHECK] disk_pct={p2Health["disk_usage_pct"]!.GetValue<double>():F2} dropped_d1={p2Health["dropped_d1_records"]!.GetValue<ulong>()} d10_protected=true");
    }

    private static void RunB20NdofMixedUnitsAndWorkcellE2e(PendantViewModel vm, string restoreModelId)
    {
        Check(vm.RefreshCatalogAndTools(), "B20 refresh catalog");
        Check(vm.CatalogModels.Any(m => m.ModelId == "ndof_scara_4dof" && m.NumJoints == 4 && m.JointKindMask11 == 8) &&
              vm.CatalogModels.Any(m => m.ModelId == "ndof_gantry_ppprr_5dof" && m.NumJoints == 5 && m.JointKindMask11 == 7) &&
              vm.CatalogModels.Any(m => m.ModelId == "ndof_cobot_7r" && m.NumJoints == 7 && m.JointKindMask11 == 0) &&
              vm.CatalogModels.Any(m => m.ModelId == "ndof_workcell_6r_track_pos_9dof" && m.NumJoints == 9 && m.JointKindMask11 == 64),
              "B20 catalog exposes 4/5/7/9-DOF models and joint_kind_mask11");

        // 1. 4-DOF SCARA (RRRP): quill J4 in mm, J1..J3 in deg
        Check(vm.SelectRobotModel("ndof_scara_4dof") && vm.StartHoming(0.10), "B20 select & home 4-DOF SCARA");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "B20 4-DOF SCARA homed");
        Check(vm.ActiveJointCount == 4 && vm.JointKindMask11 == 8 && vm.IsJointPrismatic(3) && !vm.IsJointPrismatic(0) &&
              Math.Abs(vm.JointDisplayValues11[3] - 80.0) < 0.05 &&
              vm.FormatNdofJointReadout().Contains("J4:    80.00 mm ", StringComparison.Ordinal), "B20 SCARA J4 displays 80.00 mm");

        // 2. 5-DOF PPPRR Gantry: mixed mm <-> SI m & deg <-> rad jog + Deadman release immediate stop + QP Cartesian jog
        Check(vm.SelectRobotModel("ndof_gantry_ppprr_5dof") && vm.StartHoming(0.10), "B20 select & home 5-DOF PPPRR gantry");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "B20 5-DOF gantry homed");
        Check(vm.ActiveJointCount == 5 && vm.JointKindMask11 == 7 && Math.Abs(vm.JointDisplayValues11[0] - 400.0) < 0.05 &&
              Math.Abs(vm.JointDisplayValues11[3] - 15.0) < 0.05, "B20 gantry home 400 mm & 15 deg");
        double gx0Mm = vm.JointDisplayValues11[0], tcpX0 = vm.TcpXyzMm[0];
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(!vm.PressMixedJointJog(5, 5.0, 0.10), "B20 reject out-of-range J6 on 5-DOF gantry");
        Check(vm.PressMixedJointJog(0, 20.0, 0.10) && vm.IsJogActive, "B20 gantry +20 mm prismatic jog start");
        Thread.Sleep(60); vm.PollTelemetryCycle();
        var swCut = Stopwatch.StartNew();
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);
        long cutMs = swCut.ElapsedMilliseconds;
        Check(!vm.IsJogActive && cutMs < 50, $"B20 Deadman release immediate JOG_STOP (<50 ms, got {cutMs} ms)");
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 3000, "B20 gantry Deadman cut settle");
        Check(vm.JointDisplayValues11[0] > gx0Mm + 0.5 && vm.JointDisplayValues11[0] <= gx0Mm + 20.1, "B20 gantry stopped mid-stroke on Deadman release");

        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        double preCartX = vm.TcpXyzMm[0];
        Check(vm.PressCartesianJog(12.0, -6.0, 0.0, 0.10), "B20 gantry QP Cartesian jog");
        for (int k = 0; k < 12; k++) { Thread.Sleep(45); vm.PollTelemetryCycle(); }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 3000, "B20 gantry Cartesian jog settle");
        Check(vm.TcpXyzMm[0] > preCartX + 1.0 && Math.Abs((vm.TcpXyzMm[0] - tcpX0) - (vm.JointDisplayValues11[0] - gx0Mm)) < 25.0, "B20 gantry TCP tracks bridge mm");

        // 3. 7R Redundant Cobot: J7 revolute jog in deg
        Check(vm.SelectRobotModel("ndof_cobot_7r") && vm.StartHoming(0.10), "B20 select & home 7R cobot");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "B20 7R cobot homed");
        double j7HomeDeg = vm.JointDisplayValues11[6];
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.ActiveJointCount == 7 && vm.PressMixedJointJog(6, 3.0, 0.10), "B20 7R J7 +3 deg jog");
        for (int k = 0; k < 8; k++) { Thread.Sleep(40); vm.PollTelemetryCycle(); }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 3000, "B20 7R J7 settle");
        Check(vm.JointDisplayValues11[6] > j7HomeDeg + 0.2, "B20 7R J7 advanced in deg");

        // 4. 9-DOF Workcell (6R + 1P Track mm + 2R Positioner deg)
        Check(vm.SelectRobotModel("ndof_workcell_6r_track_pos_9dof") && vm.StartHoming(0.10), "B20 select & home 9-DOF workcell");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "B20 9-DOF workcell homed");
        Check(vm.ActiveJointCount == 9 && vm.ActiveArmDof == 6 && vm.JointKindMask11 == 64 &&
              vm.ExternalAxesState is { ExtAxisCount: 3, CalibCorrupt: false } &&
              vm.ExtAxesReadoutText.Contains("track_x (J7):  250.00 mm", StringComparison.Ordinal) &&
              vm.ExtAxesReadoutText.Contains("pos_tilt (J8):   15.00 deg", StringComparison.Ordinal),
              "B20 9-DOF external axes mixed mm + deg telemetry");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressMixedJointJog(6, 25.0, 0.10), "B20 9-DOF track_x +25 mm jog");
        for (int k = 0; k < 10; k++) { Thread.Sleep(45); vm.PollTelemetryCycle(); }
        vm.ReleaseJog();
        WaitUntil(vm, () => vm.RunnerState == "IDLE", 3000, "B20 9-DOF track_x settle");
        Check(vm.JointDisplayValues11[6] > 251.0 && vm.ExternalAxesState!.Axes[0].QMm > 251.0, "B20 9-DOF track_x moved in mm");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);

        // Restore baseline 6R model & torch_e2e for downstream Stage 5
        Check(vm.SelectRobotModel(restoreModelId, "torch_e2e") && vm.StartHoming(0.10), "B20 restore baseline 6R model");
        WaitUntil(vm, () => vm.IsHomed && vm.RunnerState == "IDLE", 15000, "B20 baseline 6R re-homed");
        Console.WriteLine("[B20_NDOF_E2E_PASS] scara4=ok gantry5_ppprr=ok cobot7r=ok workcell9=ok");
    }

    private static string FindBuiltWpfAppExe()
    {
        string repoRoot = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", ".."));
        foreach (string cfg in new[] { "Release", "Debug" })
        {
            string candidate = Path.Combine(repoRoot, "src", "RobotHmi.App", "bin", cfg, "net8.0-windows", "RobotHmi.App.exe");
            if (File.Exists(candidate)) return candidate;
        }
        throw new FileNotFoundException("Built RobotHmi.App.exe not found.");
    }
}
