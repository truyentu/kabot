using System.Diagnostics;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.Tests;

internal static class B22AutonomyE2eTests
{
    private static void Check(bool c, string msg)
    { if (!c) throw new InvalidOperationException("B22 3-PROC E2E ASSERT FAILED: " + msg); }

    private static string WaitReadyFile(string readyFile, Process proc, Task<string> errTask, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited early ({proc.ExitCode}): {errTask.GetAwaiter().GetResult()}");
            if (File.Exists(readyFile))
            {
                try { string t = File.ReadAllText(readyFile, Encoding.UTF8).Trim(); if (t.Length > 0) return t; } catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for ready file {readyFile}");
    }

    public static void RunAll()
    {
        string? daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE");
        string? pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        if (string.IsNullOrWhiteSpace(daemonExe) || !File.Exists(daemonExe) ||
            string.IsNullOrWhiteSpace(percExe) || !File.Exists(percExe) ||
            string.IsNullOrWhiteSpace(pkgDir) || !Directory.Exists(pkgDir))
            throw new InvalidOperationException("ROBOTHMI_DAEMON_EXE, ROBOTHMI_PERCEPTION_DAEMON_EXE, and ROBOTHMI_PACKAGES_DIR must exist.");

        string runRoot = Path.Combine(Path.GetTempPath(), $"robothmi_b22_e2e_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), percDir = Path.Combine(runRoot, "perc_data");
        string readyFile = Path.Combine(runRoot, "ctrl_ready.json"), stopFile = Path.Combine(runRoot, "ctrl.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.txt"), percStop = Path.Combine(runRoot, "perc.stop");
        Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir);
        Directory.CreateDirectory(dataRoot); Directory.CreateDirectory(percDir);

        string initModel = Directory.GetFiles(pkgDir, "*.yaml").Select(Path.GetFileNameWithoutExtension)
            .First(n => n is not null && n.Contains("valid", StringComparison.OrdinalIgnoreCase) && !n.Contains("invalid", StringComparison.OrdinalIgnoreCase))!;

        var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
        foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" })
            percPsi.ArgumentList.Add(a);

        Process? percProc = null, ctrlProc = null;
        Task<string>? percErr = null, ctrlErr = null;
        try
        {
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to start perception daemon.");
            percErr = percProc.StandardError.ReadToEndAsync();
            string percReadyText = WaitReadyFile(percReady, percProc, percErr, 6000);
            string percEp = percReadyText.StartsWith('{')
                ? JsonNode.Parse(percReadyText)!.AsObject()["rep_endpoint"]!.GetValue<string>()
                : percReadyText;

            var ctrlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctrlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[] {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", pkgDir,
                "--initial-model", initModel, "--d1-decimation-stride", "1", "--jobs-dir", jobsDir,
                "--tools-dir", toolsDir, "--data-root", dataRoot, "--session-id", "sess_b22_e2e",
                "--operator-id", "op_b22", "--ready-file", readyFile, "--stop-file", stopFile,
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000" })
                ctrlPsi.ArgumentList.Add(a);

            ctrlProc = Process.Start(ctrlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            ctrlErr = ctrlProc.StandardError.ReadToEndAsync();
            var readyJson = JsonNode.Parse(WaitReadyFile(readyFile, ctrlProc, ctrlErr, 6000))!.AsObject();
            string repEp = readyJson["rep_endpoint"]!.GetValue<string>();
            string pubEp = readyJson["pub_endpoint"]!.GetValue<string>();

            using var cli = new ZmtpIpcV11Client(staleTimeoutMs: 2000);
            var hello = cli.Connect(repEp, pubEp, 4000, IpcCodec.SchemaV11);
            Check(hello.NegotiatedVersion == IpcCodec.SchemaV11, "ipc/1.1 negotiated");

            Check(cli.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = initModel }) is { Type: "SELECT_ROBOT_MODEL_ACK", IsOk: true }, "select model");
            Check(cli.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 }) is { Type: "HOMING_STATE", IsOk: true }, "start homing");
            var swHome = Stopwatch.StartNew();
            JsonObject stPl = new();
            while (swHome.ElapsedMilliseconds < 15000)
            {
                var st = cli.SendRaw("GET_STATUS");
                if (st is { Type: "STATUS", IsOk: true } && st.Payload["is_homed"]?.GetValue<bool>() == true &&
                    st.Payload["runner_state"]?.GetValue<string>() == "IDLE") { stPl = st.Payload; break; }
                Thread.Sleep(25);
            }
            Check(stPl["is_homed"]?.GetValue<bool>() == true, "robot homed & IDLE");

            // 1. Register Canary model (reject forged SHA-256, accept canonical FIPS 180-4 SHA-256) + enable Shadow Canary mode
            string forgedSha = new('b', 64), valSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("b22_val_report_0_2_0"))).ToLowerInvariant();
            Check(cli.RegisterCanaryModel(true, "ransac_fillet_v1", "0.2.0", forgedSha, valSha, true, 0.14, 0.03) is null, "forged canary SHA-256 rejected fail-closed");
            string canonicalCard = string.Create(CultureInfo.InvariantCulture, $"ransac_fillet_v1|0.2.0|{0.5:F6}|{60.0:F6}|{5.0:F6}|12|120|42");
            string canarySha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(canonicalCard))).ToLowerInvariant();
            var regCan = cli.RegisterCanaryModel(true, "ransac_fillet_v1", "0.2.0", canarySha, valSha, true, 0.14, 0.03);
            Check(regCan is { HasCanary: true, CanaryModelVersion: "0.2.0" }, "canary registered via controller IPC");
            var sh = cli.SetCanaryShadowMode(true, 180);
            Check(sh is { Enabled: true, BudgetMs: 180, HasCanary: true }, "shadow canary enabled");

            // 2. Calibrate workpiece frame wp_b22 at home TCP + verify payload
            var jp = cli.SendRaw("GET_JOINT_POSITIONS");
            Check(jp is { Type: "JOINT_POSITIONS", IsOk: true }, "get joint positions & TCP");
            var tcp = jp.Payload["tcp_xyz_mm"]!.AsArray();
            var rpy = jp.Payload["tcp_rpy_rad"]!.AsArray();
            double tx = tcp[0]!.GetValue<double>(), ty = tcp[1]!.GetValue<double>(), tz = tcp[2]!.GetValue<double>();
            double r0 = rpy[0]!.GetValue<double>(), r1 = rpy[1]!.GetValue<double>(), r2 = rpy[2]!.GetValue<double>();
            Check(cli.SendRaw("START_BASE_CALIBRATION", new JsonObject { ["frame_id"] = "wp_b22" }).IsOk, "start base calib");
            Check(cli.SendRaw("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tx, ty, tz) }).IsOk, "pt1");
            Check(cli.SendRaw("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tx + 50.0, ty, tz) }).IsOk, "pt2");
            Check(cli.SendRaw("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tx, ty + 50.0, tz) }).IsOk, "pt3");
            Check(cli.SendRaw("FINISH_BASE_CALIBRATION").IsOk, "finish base calib");
            Check(cli.SendRaw("CONFIGURE_TOOL_PAYLOAD", new JsonObject
            {
                ["mass_kg"] = 2.5, ["cog_xyz_mm"] = new JsonArray(0.0, 0.0, 45.0),
                ["principal_inertia_kgm2"] = new JsonArray(0.01, 0.01, 0.01), ["load_verified"] = true
            }) is { Type: "TOOL_PAYLOAD_CONFIGURED", IsOk: true }, "payload verified");
            Check(cli.SendRaw("SET_WELD_RECIPE", new JsonObject
            {
                ["recipe_id"] = "mig_steel", ["wire_feed_mm_min"] = 6000.0, ["voltage_v"] = 21.0,
                ["current_a"] = 180.0, ["travel_speed_mm_s"] = 80.0, ["preflow_ms"] = 2.0, ["postflow_ms"] = 2.0
            }) is { Type: "WELD_RECIPE_ACK", IsOk: true }, "weld recipe configured");

            // 3. Register DRAFT SkillTemplate -> verify blocked in AUTO -> verify 64 corners -> freeze 2-step
            string sfJson = new JsonObject
            {
                ["schema_version"] = "skill-flow/1.0", ["program_id"] = "sf_b22_e2e", ["module_name"] = "B22_E2E",
                ["nodes"] = new JsonArray(
                    new JsonObject { ["type"] = "lin", ["node_id"] = "n1", ["target_xyz_rpy_mm_rad"] = new JsonArray(tx + 5.0, ty, tz, r0, r1, r2), ["speed_mm_s"] = 100.0 },
                    new JsonObject { ["type"] = "arc_start", ["node_id"] = "n2", ["recipe_id"] = "mig_steel" },
                    new JsonObject { ["type"] = "lin", ["node_id"] = "n3", ["target_xyz_rpy_mm_rad"] = new JsonArray(tx + 14.0, ty, tz, r0, r1, r2), ["speed_mm_s"] = 85.0 },
                    new JsonObject { ["type"] = "arc_end", ["node_id"] = "n4" })
            }.ToJsonString();
            var envDto = new SkillPoseEnvelopeDto(6.0, 6.0, 4.0, 2.0, 2.0, 3.0);
            var draft = cli.RegisterSkillTemplate("bracket_e2e_v1", sfJson, "wp_b22", envDto);
            Check(draft is { Status: "DRAFT_PROPOSAL" }, "registered DRAFT_PROPOSAL");

            Check(cli.SetOperatingMode(CellOperatingMode.Auto), "switch to AUTO");
            var draftRun = cli.RunApprovedSkillAutonomous("bracket_e2e_v1");
            Check(!draftRun.Ok && draftRun.Detail == "TEMPLATE_CONTEXT_DRIFT", "DRAFT forbidden in AUTO");

            var (vOk, vDto, _, _) = cli.VerifySkillTemplateEnvelope("bracket_e2e_v1");
            Check(vOk && vDto is { AllClear: true, CornersChecked: 64u }, "64-corner offline sweep CLEAR");
            var frozen = cli.FreezeSkillTemplate("bracket_e2e_v1", true, true);
            Check(frozen is { Status: "APPROVED_FROZEN", TemplateSha256.Length: 64 }, "frozen SHA-256 template");

            // 4. Multi-part consecutive AUTO cycles via LIVE PerceptionDaemonHost INSPECT_WELD_BEAD (0 manual ACCEPT clicks!)
            //    First prove raw "bead_qa_verdicts" bypass payload is REJECTED fail-closed by robotcontroller_daemon!
            var forbidQa = cli.SendRaw("RUN_APPROVED_SKILL_AUTONOMOUS", new JsonObject
            {
                ["template_id"] = "bracket_e2e_v1",
                ["bead_qa_verdicts"] = new JsonArray("PASS_QUALITY")
            });
            Check(forbidQa.Type == "ERROR" && forbidQa.ErrorCode == "INVALID_PAYLOAD",
                $"raw bead_qa_verdicts bypass MUST fail closed INVALID_PAYLOAD, got: {forbidQa.Type}/{forbidQa.ErrorCode}");

            double[][] shifts = [[1.5, -1.0, 0.5], [-2.0, 1.5, -0.5], [2.5, 0.5, 1.0]];
            for (int p = 0; p < shifts.Length; p++)
            {
                var trim = (p == 1) ? new JsonObject { ["wire_feed_trim"] = 0.42, ["voltage_trim"] = -0.35, ["travel_speed_trim"] = 0.05 } : null;
                var res = (p == 2)
                    ? cli.RunApprovedSkillAutonomous("bracket_e2e_v1", shifts[p], [0.4, -0.3, 0.7], trim, beadQaPresets: ["underfill_rework", "iso5817_pass"])
                    : cli.RunApprovedSkillAutonomous("bracket_e2e_v1", shifts[p], [0.4, -0.3, 0.7], trim, beadQaPreset: "iso5817_pass");
                Check(res.Ok && res.Report is not null && res.Report.Gates.All(g => g == "PASS"), $"multi-part AUTO #{p + 1} failed: {res.Detail}");
                if (p == 1) Check(res.Report!.TrimClamped && Math.Abs(res.Report.AppliedWireFeedTrim - 0.20) < 1e-6, "G4 trim clamped to +0.20");
                if (p == 2) Check(res.Report!.ReworkPassesUsed == 1u, "G6 single-shot live rework pass succeeded");
                string sumTxt = BoundedAutonomyCodec.FormatAutonomySummary(res.Report);
                Check(!sumTxt.Contains(" rad", StringComparison.OrdinalIgnoreCase) && !sumTxt.Contains("(rad", StringComparison.OrdinalIgnoreCase), "F059=0");
            }
            var stAfter3 = cli.GetSkillTemplateState("bracket_e2e_v1");
            Check(stAfter3 is { AutonomousPasses: 3UL, BeadRejectLatched: false }, "3 consecutive autonomous passes completed");

            // 5. Adversarial G2 Envelope violation (outside +6 mm -> 0 motion)
            var envFail = cli.RunApprovedSkillAutonomous("bracket_e2e_v1", [9.5, 0.0, 0.0]);
            Check(!envFail.Ok && envFail.Detail == "POSE_OUTSIDE_APPROVED_ENVELOPE" && envFail.Report is { MotionStarted: false }, "G2 envelope reject");

            // 6. Adversarial G6 2nd LIVE rework fail hard latches -> AUTO blocked -> 2-step MANUAL_T1 ack -> AUTO resumes
            var g6Fail = cli.RunApprovedSkillAutonomous("bracket_e2e_v1", [0.5, 0.0, 0.0], beadQaPresets: ["underfill_rework", "underfill_rework"]);
            Check(!g6Fail.Ok && g6Fail.Detail == "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED" && g6Fail.Report is { BeadRejectLatched: true, ReworkPassesUsed: 1u }, "G6 2nd rework fail latches");
            var blk = cli.RunApprovedSkillAutonomous("bracket_e2e_v1");
            Check(!blk.Ok && blk.Detail == "BEAD_REJECT_LATCHED_T1_REQUIRED" && blk.Report is { MotionStarted: false }, "latched AUTO blocked");
            Check(!cli.AckAutonomyBeadReject(true, true), "ack forbidden in AUTO");
            Check(cli.SetOperatingMode(CellOperatingMode.ManualT1) && cli.AckAutonomyBeadReject(true, true), "2-step MANUAL_T1 ack clears latch");

            // 7. Promote canary triggers live G1 TEMPLATE_CONTEXT_DRIFT; Rollback restores active model!
            Check(cli.PromoteCanaryModel(true) is { ActiveModelVersion: "0.2.0", HasPrevious: true }, "promote canary 0.2.0");
            Check(cli.SetOperatingMode(CellOperatingMode.Auto), "AUTO for drift check");
            var drift = cli.RunApprovedSkillAutonomous("bracket_e2e_v1");
            Check(!drift.Ok && drift.Detail == "TEMPLATE_CONTEXT_DRIFT" && drift.Report is { MotionStarted: false }, "G1 drift after promote");
            Check(cli.RollbackModel(true) is { ActiveModelVersion: "0.1.0" }, "rollback to 0.1.0");
            // 8. Real 3-process live INSPECT_WELD_BEAD pass after rollback
            var livePass = cli.RunApprovedSkillAutonomous("bracket_e2e_v1", [1.0, 0.5, 0.0], beadQaPreset: "iso5817_pass");
            Check(livePass.Ok && livePass.AutonomousPasses == 4UL, $"live INSPECT_WELD_BEAD pass failed: {livePass.Detail}");

            // 9. $USER_SAF safety fence open MUST block AUTO execution with 0 joint motion
            Check(cli.SendRaw("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["user_saf_closed"] = false }) is { Type: "AUT_EXT_CELL_CONFIGURED", IsOk: true }, "open $USER_SAF fence");
            var safBlocked = cli.RunApprovedSkillAutonomous("bracket_e2e_v1", [0.5, 0.0, 0.0], beadQaPreset: "iso5817_pass");
            Check(!safBlocked.Ok && safBlocked.Detail == "user_saf_open", $"$USER_SAF open must fail closed, got: {safBlocked.Detail}");
            Check(cli.SendRaw("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["user_saf_closed"] = true }) is { Type: "AUT_EXT_CELL_CONFIGURED", IsOk: true }, "close $USER_SAF fence");

            // 10. Real 3-process live INSPECT_WELD_BEAD undercut_reject -> hard latch -> 2-step T1 ack!
            var liveReject = cli.RunApprovedSkillAutonomous("bracket_e2e_v1", [0.5, -0.5, 0.0], beadQaPreset: "undercut_reject");
            Check(!liveReject.Ok && liveReject.Detail == "BEAD_REJECT_LATCHED_T1_REQUIRED" && liveReject.Report is { BeadRejectLatched: true }, $"live INSPECT_WELD_BEAD reject must hard-latch, got: {liveReject.Detail}");
            Check(cli.SetOperatingMode(CellOperatingMode.ManualT1) && cli.AckAutonomyBeadReject(true, true), "clear live bead reject latch in MANUAL_T1");
            Thread.Sleep(250); // Allow async shadow canary worker to flush D9 before orderly stop
            cli.Disconnect();
        }
        finally
        {
            if (ctrlProc is not null)
            {
                try { File.WriteAllText(stopFile, "stop", Encoding.ASCII); } catch { }
                try { if (!ctrlProc.WaitForExit(6000)) { ctrlProc.Kill(true); ctrlProc.WaitForExit(2000); } } catch { }
                try { _ = ctrlErr?.Wait(1000); } catch { }
            }
            if (percProc is not null)
            {
                try { File.WriteAllText(percStop, "stop", Encoding.ASCII); } catch { }
                try { if (!percProc.WaitForExit(6000)) { percProc.Kill(true); percProc.WaitForExit(2000); } } catch { }
                try { _ = percErr?.Wait(1000); } catch { }
            }
        }
        Check(ctrlProc!.ExitCode == 0, $"B22 controller exit code {ctrlProc.ExitCode}");
        Check(percProc!.ExitCode == 0, $"B22 perception exit code {percProc.ExitCode}");

        // Verify live Shadow Canary pairs & monotonic ts_ns in perception D9 + session D9 autonomy audit + D10 critical safety
        string d9Path = Path.Combine(percDir, "ai_predictions.jsonl");
        Check(File.Exists(d9Path), "perception D9 ai_predictions.jsonl exists");
        int shadowRows = 0; ulong prevTs = 0;
        foreach (string line in File.ReadAllLines(d9Path, Encoding.UTF8))
        {
            if (string.IsNullOrWhiteSpace(line)) continue;
            var j = JsonNode.Parse(line)!.AsObject();
            ulong ts = j["ts_ns"]!.GetValue<ulong>();
            Check(ts >= prevTs, "perception D9 ts_ns monotonic"); prevTs = ts;
            if (j["role"]?.GetValue<string>() == "shadow_canary")
            {
                Check(j["active_pose"] is JsonArray && j["canary_pose"] is JsonArray &&
                      j["delta_mm"] is not null && j["delta_deg"] is not null && j["canary_latency_ms"] is not null,
                      "shadow_canary D9 row complete");
                shadowRows++;
            }
        }
        Check(shadowRows >= 3, $"expected >=3 shadow_canary D9 rows, got {shadowRows}");
        string sessD9Path = Path.Combine(dataRoot, "sessions", "sess_b22_e2e", "ai_predictions.jsonl");
        Check(File.Exists(sessD9Path), "controller session D9 ai_predictions.jsonl exists");
        int autonomyAuditRows = 0; ulong prevSessTs = 0;
        foreach (string line in File.ReadAllLines(sessD9Path, Encoding.UTF8))
        {
            if (string.IsNullOrWhiteSpace(line)) continue;
            var j = JsonNode.Parse(line)!.AsObject();
            Check(j["schema_version"]?.GetValue<string>() == "ai-d9/0.1", "session D9 schema ai-d9/0.1");
            ulong ts = j["ts_ns"]!.GetValue<ulong>();
            Check(ts >= prevSessTs, "session D9 ts_ns monotonic"); prevSessTs = ts;
            if (j["role"]?.GetValue<string>() == "autonomy_gate_audit") autonomyAuditRows++;
        }
        Check(autonomyAuditRows >= 8, $"expected >=8 autonomy_gate_audit D9 rows, got {autonomyAuditRows}");
        string critPath = Path.Combine(dataRoot, "critical_safety.jsonl");
        Check(File.Exists(critPath) && File.ReadAllText(critPath, Encoding.UTF8).Contains("POSE_OUTSIDE_APPROVED_ENVELOPE", StringComparison.Ordinal),
              "D10 critical_safety.jsonl preserved B22 vetoes");
        Console.WriteLine($"[B22_AUTONOMY_E2E_PASS] multipass_auto=4 live_bead_qa=ok user_saf_block=ok shadow_canary_d9_rows={shadowRows} sess_d9_audit_rows={autonomyAuditRows} g1_drift=ok g2_env=ok g4_trim=ok g6_latch_t1=ok f059=0 d10_protected=true");
    }
}
