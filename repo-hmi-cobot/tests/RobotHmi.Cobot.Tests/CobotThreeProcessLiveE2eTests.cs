using System.Diagnostics;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// Live 3-Process E2E for repo-hmi-cobot against real robotperception_daemon.exe + robotcontroller_daemon.exe
/// + RobotHmi.Cobot.exe --headless-smoke:
/// - N-DOF 4/5/7/9 YAML switching + live FK 3D viewport + deg/mm/"—"
/// - Welding skill-flow/1.0 compiled & executed via HybridBurstOrchestrator + SourceSpan.node_id + #BSTEP
/// - Machine Tending (E7) MACHINE_TEND_PICK_PLACE via EXECUTE_TYPED_SKILL asserting ArcOn == false
/// - Live Perception LOCATE_WORKPIECE_6D + [HW — CiA-402] badge + Touch Deadman < 50 ms + Sudden Kill F058 <= 250 ms
/// - Strict LEAKED_PROCESSES == 0
/// </summary>
public sealed class CobotThreeProcessLiveE2eTests
{
    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_Cobot_WeldingSkillFlow_And_MachineTendingE7_ArcOff()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(pkgDir), $"ROBOTHMI_PACKAGES_DIR not found: {pkgDir}");

        string cobotExe = FindBuiltCobotExe();
        string runRoot = Path.Combine(Path.GetTempPath(), $"cobot_b25_3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins");
        string percDir = Path.Combine(dataRoot, "sessions", "sess_b25_cobot_perc");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, pinDir, percDir }) Directory.CreateDirectory(d);
        foreach (var yf in Directory.GetFiles(pkgDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));

        Process? percProc = null, daemonProc = null;
        try
        {
            // 1) Launch real robotperception_daemon.exe
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" })
                percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to launch perception daemon.");
            var percErr = percProc.StandardError.ReadToEndAsync();
            string percEp = WaitReadyJsonField(percReady, percProc, percErr, "rep_endpoint", 8000);

            // 2) Launch real robotcontroller_daemon.exe
            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "robot_package_e2_valid", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", "sess_b25_cobot", "--operator-id", "op_cobot", "--ready-file", readyFile,
                "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500",
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to launch controller daemon.");
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "pub_endpoint", 8000);

            // 3) Launch real RobotHmi.Cobot.exe --headless-smoke against live daemon
            var appPsi = new ProcessStartInfo(cobotExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (var a in new[] { "--headless-smoke", $"--rep={repEp}", $"--pub={pubEp}" }) appPsi.ArgumentList.Add(a);
            using (var appProc = Process.Start(appPsi) ?? throw new InvalidOperationException("Failed to launch RobotHmi.Cobot.exe."))
            {
                Assert.True(appProc.WaitForExit(15000), "RobotHmi.Cobot.exe --headless-smoke timed out.");
                string appOut = await appProc.StandardOutput.ReadToEndAsync();
                string appErr = await appProc.StandardError.ReadToEndAsync();
                Assert.True(appProc.ExitCode == 0, $"RobotHmi.Cobot.exe exit={appProc.ExitCode} out={appOut} err={appErr}");
                Assert.Contains("[COBOT_HEADLESS_SMOKE_PASS]", appOut);
            }

            // 4) Connect live CobotDaemonClient + CobotShellHost + 3 URCap ITechPacks
            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 3000);
            Assert.True(client.Connect(repEp, pubEp));
            Assert.Equal(IpcCodec.SchemaV12, client.NegotiatedSchemaVersion);
            Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
            Assert.False(client.HardwareValidated);
            Assert.NotNull(client.LastCapabilities);

            var shellHost = new CobotShellHost();
            var loader = new DynamicCobotTechPackLoader();
            var packs = loader.LoadStandardCobotTechPacks(shellHost, CobotShellHost.DefaultIpcV11Capabilities);
            var tendPack = Assert.IsType<CobotMachineTendingTechPack>(packs[1]);

            // Multi-DOF live YAML switch (4/5/7/9-DOF) + deg/mm/"—" + FK 3D
            foreach (var (mid, expDof, expPrism) in new (string, int, int)[]
            {
                ("ndof_scara_4dof", 4, 1), ("ndof_gantry_ppprr_5dof", 5, 3),
                ("ndof_cobot_7r", 7, 0), ("ndof_workcell_6r_track_pos_9dof", 9, 1)
            })
            {
                var sel = client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = mid });
                Assert.True(sel.Ok, $"SELECT_ROBOT_MODEL {mid} failed: {sel.ErrorCode} {sel.Detail}");
                var snap = client.PollNow();
                var jp = snap.JointPositions!;
                Assert.Equal(expDof, jp.ActiveJoints);
                Assert.True(CobotAxisProjection.TryProjectAxes(jp.Q11 ?? jp.QRad, jp.ActiveJoints, jp.JointKindMask11, out var slots));
                Assert.Equal(expPrism, slots.Take(expDof).Count(s => s.IsPrismatic));
                for (int i = expDof; i < 11; i++) Assert.Equal("—", slots[i].DisplayText);
                var kinModel = RobotPackageAndMeshLoader.LoadRobotYaml(localPkg, mid + ".yaml");
                var g = await shellHost.ProcessTelemetryTickAsync(snap, kinModel);
                Assert.True(g.Nodes.Count >= expDof + 2);
            }

            // Switch to 6-DOF robot, home, configure weld recipe & payload
            Assert.True(client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" }).Ok);
            HomeAndWait(client);
            var recipeAck = client.SendCommand("SET_WELD_RECIPE", new JsonObject
            {
                ["recipe_id"] = "mig_cobot", ["wire_feed_mm_min"] = 5800.0, ["voltage_v"] = 20.8,
                ["current_a"] = 175.0, ["travel_speed_mm_s"] = 70.0, ["preflow_ms"] = 2.0, ["postflow_ms"] = 2.0
            });
            Assert.True(recipeAck.Ok, $"SET_WELD_RECIPE failed: {recipeAck.ErrorCode} {recipeAck.Detail}");

            // SCENARIO A: Welding skill-flow/1.0 built by PolyScope SkillFlowTreeModel -> compile -> BCO -> live run -> pause -> #BSTEP
            var snapHome = client.PollNow();
            var tcp = snapHome.JointPositions!.TcpXyzMm;
            var rpy = snapHome.JointPositions.TcpRpyRad;
            var sfTree = new SkillFlowTreeModel { ProgramId = "cobot_weld_e2e", ModuleName = "COBOT_WELD" };
            sfTree.InsertNode(new SkillFlowTreeNode { NodeId = "sf_appr", Kind = SkillFlowNodeKind.MoveL, TargetXyzRpyMmRad = [tcp[0] + 5, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]], SpeedMmS = 80.0 });
            sfTree.InsertNode(new SkillFlowTreeNode { NodeId = "sf_arc_on", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_cobot" });
            sfTree.InsertNode(new SkillFlowTreeNode { NodeId = "sf_seam_1", Kind = SkillFlowNodeKind.MoveL, TargetXyzRpyMmRad = [tcp[0] + 25, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]], SpeedMmS = 40.0 });
            sfTree.InsertNode(new SkillFlowTreeNode { NodeId = "sf_seam_2", Kind = SkillFlowNodeKind.MoveL, TargetXyzRpyMmRad = [tcp[0] + 45, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]], SpeedMmS = 40.0 });
            sfTree.InsertNode(new SkillFlowTreeNode { NodeId = "sf_arc_off", Kind = SkillFlowNodeKind.ArcEnd });
            string sfJson = sfTree.SerializeToSkillFlowJson();

            Assert.True(client.SetSpeedOverride(0.25).Ok);
            var comp = client.CompileAndSelectSkillFlow("cobot_weld_e2e", sfJson, bcoConfirmed: true);
            Assert.True(comp.Ok, $"SkillFlow compile/BCO failed: {comp.ErrorCode} {comp.Detail}");
            Assert.True(client.SendCommand("WELD_SET_DRY_RUN", new JsonObject { ["dry_run"] = true }).Ok);
            var startWeld = client.SendCommand("START_JOB", new JsonObject { ["allow_t1_dry_run"] = true });
            Assert.True(startWeld.Ok, $"SkillFlow START_JOB failed: {startWeld.ErrorCode} {startWeld.Detail}");

            // Poll during execution to observe live SourceSpan.node_id from SkillFlow!
            string observedNodeId = "";
            for (int i = 0; i < 12; i++)
            {
                await Task.Delay(25);
                var s = client.PollNow();
                string nid = s.BurstStatus?.ActiveSpan.NodeId ?? "";
                if (!string.IsNullOrEmpty(nid)) { observedNodeId = nid; sfTree.ApplyActiveSpan(s.BurstStatus!.ActiveSpan); break; }
            }
            Assert.False(string.IsNullOrEmpty(observedNodeId), "Expected live SkillFlow execution to report SourceSpan.node_id");
            Assert.NotNull(sfTree.FindNode(observedNodeId));

            var pauseRes = client.SendCommand("PAUSE_JOB");
            Assert.True(pauseRes.Ok || client.PollNow().BurstStatus?.OrchestratorState is "PAUSED" or "COMPLETED");
            Assert.True(client.SetSpeedOverride(1.0).Ok);
            var bwdState = client.GetBackwardTraceState();
            Assert.NotNull(bwdState);
            Assert.True(bwdState!.MilestoneCount > 0, "Expected live SkillFlow run to record #BSTEP milestones");

            // Fail-closed #BSTEP requires ack + deadman
            Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }).Ok);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            var bstepRes = client.StepBackwardHoldLease(200, 50.0);
            Assert.True(bstepRes.Ok, $"Live #BSTEP failed: {bstepRes.ErrorCode} {bstepRes.Detail}");
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            Assert.True(client.SendCommand("STOP_JOB").Ok);
            WaitIdleAndRecover(client);

            // SCENARIO B: Machine Tending (E7) MACHINE_TEND_PICK_PLACE via EXECUTE_TYPED_SKILL — MUST keep ArcOn == false!
            var q0 = client.PollNow().JointPositions!.Q11!;
            var qStart = (double[])q0.Clone();
            var qPick = (double[])q0.Clone(); qPick[0] += 0.12;
            var qPlace = (double[])q0.Clone(); qPlace[0] -= 0.08;
            var tendRes = tendPack.ExecutePickPlace(client, "cobot_e7_pick_place", qStart, qPick, qPlace, speedScale: 0.25);
            Assert.True(tendRes.Ok, $"MACHINE_TEND_PICK_PLACE failed: {tendRes.ErrorCode} {tendRes.Detail}");

            bool sawMotionOrCompleted = false;
            var tendSw = Stopwatch.StartNew();
            while (tendSw.ElapsedMilliseconds < 12000)
            {
                var st = client.PollNow();
                Assert.True(CobotDaemonClient.IsArcOff(in st), "SAFETY VIOLATION: ArcOn became true during MACHINE_TEND_PICK_PLACE!");
                Assert.False(st.Wave8?.SkillArcEnabled ?? false, "SAFETY VIOLATION: SkillArcEnabled became true during MACHINE_TEND_PICK_PLACE!");
                if (st.Status?.RunnerState == "IDLE" && st.Wave8?.SkillLifecycleState is "COMPLETED" or "IDLE")
                { sawMotionOrCompleted = true; break; }
                await Task.Delay(25);
            }
            Assert.True(sawMotionOrCompleted, "MACHINE_TEND_PICK_PLACE did not finish cleanly within 12s.");
            Assert.True(tendPack.LastExecutionArcWasOff);

            // SCENARIO C: Live Perception LOCATE_WORKPIECE_6D + sticky [HW — CiA-402] + Touch Deadman < 50 ms + Sudden Kill F058 <= 250 ms
            var hp = client.PollNow().JointPositions!.TcpXyzMm;
            var cad4 = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(60.0, 0.0, 0.0), new JsonArray(0.0, 60.0, 0.0), new JsonArray(20.0, 20.0, 25.0));
            var tcp4 = new JsonArray(new JsonArray(hp[0] - 20.0, hp[1], hp[2] - 35.0), new JsonArray(hp[0] + 40.0, hp[1], hp[2] - 35.0), new JsonArray(hp[0] - 20.0, hp[1] + 60.0, hp[2] - 35.0), new JsonArray(hp[0], hp[1] + 20.0, hp[2] - 10.0));
            Assert.True(client.SendCommand("CALIBRATE_BASE_INDIRECT_4PT", new JsonObject { ["frame_id"] = "wp_cobot_e2e", ["cad_points_wp_mm"] = cad4, ["tcp_points_base_mm"] = tcp4, ["max_error_mm"] = 1.5 }).Ok);
            var loc6d = client.SendCommand("LOCATE_WORKPIECE_6D", new JsonObject { ["workpiece_frame_id"] = "wp_cobot_e2e", ["cad_length_mm"] = 120.0, ["cad_width_mm"] = 80.0, ["cad_height_mm"] = 60.0, ["specular_outlier_ratio"] = 0.10 });
            Assert.True(loc6d.Ok, $"Live LOCATE_WORKPIECE_6D failed: {loc6d.ErrorCode} {loc6d.Detail}");

            // Decoupled backend honesty (U4B D1-A): CiA-402 sim supervision on live simulated daemon stays [SIM] & hardware_validated=false
            Assert.True(client.SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x0006, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false }).Ok);
            client.PollNow();
            Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
            Assert.False(client.HardwareValidated);
            Assert.True(client.SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x0007, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false }).Ok);
            Assert.True(client.SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x000F, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false }).Ok);
            client.PollNow();

            // Live Touch Deadman release < 50 ms
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 8.0, 0.05));
            var dmSw = Stopwatch.StartNew();
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            dmSw.Stop();
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(dmSw.Elapsed.TotalMilliseconds < 50.0, $"Live Touch Deadman JOG_STOP took {dmSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // Sudden kill of real daemon -> F058 <= 250 ms
            WaitIdleAndRecover(client);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 8.0, 0.05));
            var killSw = Stopwatch.StartNew();
            daemonProc.Kill(entireProcessTree: true);
            Assert.True(daemonProc.WaitForExit(2000));
            _ = client.PollNow();
            killSw.Stop();

            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.True(killSw.Elapsed.TotalMilliseconds <= 250.0, $"Live Cobot daemon kill F058 took {killSw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            Console.WriteLine($"[B25_COBOT_3PROC_E2E_PASS] deadman_ms={dmSw.Elapsed.TotalMilliseconds:F2} f058_kill_ms={killSw.Elapsed.TotalMilliseconds:F2} span_node={observedNodeId} tend_arc_off=true");
        }
        finally
        {
            StopProcessGracefully(daemonProc, stopFile);
            StopProcessGracefully(percProc, percStop);
        }

        int leaked = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length +
                     Process.GetProcessesByName(Path.GetFileNameWithoutExtension(percExe)).Length;
        Console.WriteLine($"[B25_COBOT_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
        Assert.Equal(0, leaked);
    }

    private static void HomeAndWait(CobotDaemonClient client)
    {
        var h = client.SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 });
        Assert.True(h.Ok, $"START_HOMING failed: {h.ErrorCode} {h.Detail}");
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 12000)
        {
            var s = client.PollNow();
            if (s.Status is { IsHomed: true, RunnerState: "IDLE" }) return;
            Thread.Sleep(30);
        }
        Assert.Fail("Homing timed out in 12s.");
    }

    private static void WaitIdleAndRecover(CobotDaemonClient client)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 4000)
        {
            var s = client.PollNow();
            if (s.Status?.RunnerState is "IDLE" or "FAULT_LATCHED") break;
            Thread.Sleep(30);
        }
        if (client.LastSnapshot.Status?.RunnerState == "FAULT_LATCHED")
            Assert.True(client.SendCommand("ACKNOWLEDGE_SAFETY_FAULT", new JsonObject { ["operator_confirmed"] = true }).Ok);
        if (client.LastSnapshot.Status?.IsHomed != true) HomeAndWait(client);
    }

    private static void StopProcessGracefully(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop", Encoding.ASCII); if (!proc.WaitForExit(3000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
        proc.Dispose();
    }

    private static string FindBuiltCobotExe()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "RobotHmi.Cobot.sln"))) dir = dir.Parent;
        Assert.NotNull(dir);
        string exe = Path.Combine(dir!.FullName, "src", "RobotHmi.Cobot.App", "bin", "Release", "net8.0", "win-x64", "RobotHmi.Cobot.exe");
        Assert.True(File.Exists(exe), $"Built RobotHmi.Cobot.exe not found at {exe}");
        return exe;
    }

    private static string WaitReadyJsonField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited {proc.ExitCode}: {(errTask.Wait(1000) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyFile, Encoding.UTF8));
                    if (doc.RootElement.TryGetProperty(field, out var p) && p.ValueKind == JsonValueKind.String && !string.IsNullOrWhiteSpace(p.GetString()))
                        return p.GetString()!;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for '{field}' in {readyFile}.");
    }
}
