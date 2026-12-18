using System.Diagnostics;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Autonomy;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Flywheel;
using RobotHmi.Studio.Olp;
using RobotHmi.Studio.Replay;
using RobotHmi.Scene3D.Avalonia;
using Xunit;

namespace RobotHmi.Studio.Tests;

/// <summary>
/// Live 3-Process E2E for repo-hmi-studio against real robotperception_daemon.exe + robotcontroller_daemon.exe
/// + RobotHmi.Studio.exe --headless-smoke:
/// 1) 8-axis CAD .stl Digital Twin -> EXTRACT_CAD_WELD_SEAMS -> REVIEW -> PLAN_MULTISEAM_WELD_JOB -> OPTIMIZE_RTCP_WELD_JOB
/// 2) 6-axis AI Skill Composer DRAFT_PROPOSAL (blocked in AUTO) -> 3D Envelope Preview -> REGISTER -> VERIFY (64 corners) -> 2-step T1 Expert Freeze SHA-256 -> AUTO Autonomous Pass
/// 3) Data Flywheel & Shadow Canary: REGISTER_CANARY_MODEL -> Default SHADOW_CANARY -> Live D9 Active vs Canary divergence -> 2-step Promote (triggers TEMPLATE_CONTEXT_DRIFT) -> 2-step Rollback
/// 4) Multimodal Session Replay D1..D10 on REAL daemon logs (< 1 ms sync)
/// 5) Sudden daemon kill -> F058 <= 250 ms + LEAKED_PROCESSES == 0
/// </summary>
public sealed class StudioThreeProcessLiveE2eTests
{
    private const string Ma2010D5008AxisYaml =
        "name: ma2010_d500_8axis\n" +
        "kinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n" +
        "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n" +
        "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_Studio_OlpCadMultiSeamRtcp_AiComposerGate_FlywheelCanary_Replay1Ms()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(pkgDir), $"ROBOTHMI_PACKAGES_DIR not found: {pkgDir}");

        string studioExe = FindBuiltStudioExe();
        string runRoot = Path.Combine(Path.GetTempPath(), $"studio_b25_3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), cadDir = Path.Combine(runRoot, "cad"), pinDir = Path.Combine(runRoot, "pins");
        string sessId = "sess_b25_studio";
        string sessDir = Path.Combine(dataRoot, "sessions", sessId);
        string percDir = Path.Combine(dataRoot, "sessions", "sess_b25_studio_perc");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, percDir, cadDir, pinDir }) Directory.CreateDirectory(d);
        File.WriteAllText(Path.Combine(pinDir, "sim_disk_probe"), "107374182400 64424509440\n", Encoding.ASCII);
        foreach (var yf in Directory.GetFiles(pkgDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));
        File.WriteAllText(Path.Combine(localPkg, "ma2010_d500_8axis.yaml"), Ma2010D5008AxisYaml, Encoding.UTF8);

        // Write a real ASCII STL workpiece for CAD-to-Seam Digital Twin verification
        string stlPath = Path.Combine(cadDir, "gusset_box.stl");
        File.WriteAllText(stlPath,
            "solid gusset_box\n" +
            "facet normal 0 0 1\nouter loop\nvertex -20 -20 12\nvertex 20 -20 12\nvertex 20 20 12\nendloop\nendfacet\n" +
            "facet normal 0 0 1\nouter loop\nvertex -20 -20 12\nvertex 20 20 12\nvertex -20 20 12\nendloop\nendfacet\n" +
            "endsolid gusset_box\n", Encoding.ASCII);

        Process? percProc = null, daemonProc = null;
        double f058KillMs = 0;
        int shadowRows = 0;
        ulong replayMaxSkewNs = ulong.MaxValue;
        string frozenSha = "";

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
                "--initial-model", "ma2010_d500_8axis", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", sessId, "--operator-id", "op_studio", "--ready-file", readyFile,
                "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to launch controller daemon.");
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "pub_endpoint", 8000);

            // 3) Launch real RobotHmi.Studio.exe --headless-smoke against live daemon
            var appPsi = new ProcessStartInfo(studioExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (var a in new[] { "--headless-smoke", $"--rep={repEp}", $"--pub={pubEp}" }) appPsi.ArgumentList.Add(a);
            using (var appProc = Process.Start(appPsi) ?? throw new InvalidOperationException("Failed to launch RobotHmi.Studio.exe."))
            {
                Assert.True(appProc.WaitForExit(15000), "RobotHmi.Studio.exe --headless-smoke timed out.");
                string appOut = await appProc.StandardOutput.ReadToEndAsync();
                string appErr = await appProc.StandardError.ReadToEndAsync();
                Assert.True(appProc.ExitCode == 0, $"RobotHmi.Studio.exe exit={appProc.ExitCode} out={appOut} err={appErr}");
                Assert.Contains("[STUDIO_HEADLESS_SMOKE_PASS]", appOut);
            }

            // 4) Connect live StudioDaemonSession
            using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 4000);
            Assert.True(session.Connect(repEp, pubEp));
            Assert.Equal(IpcCodec.SchemaV11, session.NegotiatedSchemaVersion);
            Assert.Equal(StudioDaemonSession.BadgeSim, session.BackendDisplayBadge);

            // --- PHASE 1: 8-AXIS CAD .stl DIGITAL TWIN -> EXTRACT_CAD_WELD_SEAMS -> REVIEW -> PLAN_MULTISEAM_WELD_JOB -> OPTIMIZE_RTCP_WELD_JOB ---
            HomeAndWait(session);
            // Calibrate 4-pin external root matching ma2010_d500_8axis external_axes geometry
            var (tcp4Pin, ext4Pin, fk0Faceplate) = BuildPositioner4PinSamples(-975.0, 25.0, 845.0, 0.0, -0.02, 0.05);
            var c4p = session.SendCommand("CALIBRATE_EXTERNAL_ROOT_4PIN", new JsonObject { ["tcp_samples_base_mm"] = tcp4Pin, ["ext_samples_rad"] = ext4Pin }, 6000);
            Assert.True(c4p.Ok, $"CALIBRATE_EXTERNAL_ROOT_4PIN failed: {c4p.ErrorCode} {c4p.Detail}");
            Assert.True(session.SendCommand("SET_WELD_RECIPE", new JsonObject
            {
                ["recipe_id"] = "mig_studio", ["wire_feed_mm_min"] = 6200.0, ["voltage_v"] = 21.0,
                ["current_a"] = 180.0, ["travel_speed_mm_s"] = 65.0, ["preflow_ms"] = 2.0, ["postflow_ms"] = 2.0
            }).Ok);
            var (cad4, tcp4) = BuildIndirect4PtSamples(fk0Faceplate);
            var cb4 = session.SendCommand("CALIBRATE_BASE_INDIRECT_4PT", new JsonObject { ["frame_id"] = "wp_cad", ["cad_points_wp_mm"] = cad4, ["tcp_points_base_mm"] = tcp4 }, 6000);
            Assert.True(cb4.Ok, $"CALIBRATE_BASE_INDIRECT_4PT failed: {cb4.ErrorCode} {cb4.Detail}");

            using var viewport = new AvaloniaScene3DViewportControl();
            var olp = new CadToSeamOlpWorkflow(viewport: viewport);
            var mesh = olp.LoadWorkpieceStl(cadDir, "gusset_box.stl", "gusset_box");
            Assert.True(mesh.TriangleCount >= 2);

            var extRes = olp.ExtractAndDisplaySeams(session, "wp_cad", cadPreset: "gusset_box", cadScale: 0.30, minSeamLengthMm: 8.0);
            Assert.True(extRes.Ok, $"EXTRACT_CAD_WELD_SEAMS failed: {extRes.ErrorDetail}");
            var topAccessible = extRes.Seams.Where(s => s.IsAccessible && s.SurfaceNormalWp.Z > 0.2).Take(2).ToList();
            Assert.True(topAccessible.Count >= 2, $"Expected >=2 top accessible CAD seams, got {topAccessible.Count}");

            var msPlan = olp.AcceptAccessibleSeamsAndPlanMultiSeam(session, extRes.ProposalId, "studio_ms_01", topAccessible.Select(s => s.SeamId).ToList(), 65.0);
            Assert.True(msPlan.Ok, $"REVIEW + PLAN_MULTISEAM_WELD_JOB failed: {msPlan.ErrorCode} {msPlan.Detail}");

            var rtcpOpt = session.OptimizeRtcpWeldJob("studio_rtcp_01", new[] { new[] { -12.0, 0.0, 12.0 }, new[] { 12.0, 0.0, 12.0 } }, new[] { 0.0, 0.0, 1.0 }, 45.0, 28.0);
            Assert.True(rtcpOpt.Ok, $"OPTIMIZE_RTCP_WELD_JOB failed: {rtcpOpt.ErrorCode} {rtcpOpt.Detail}");

            // --- PHASE 2: 6-AXIS AI SKILL COMPOSER + ADR-010 DESIGN-TIME HUMAN GATE + AUTO EXECUTION ---
            var sel6 = session.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" });
            Assert.True(sel6.Ok, $"SELECT_ROBOT_MODEL 6-axis failed: {sel6.ErrorCode} {sel6.Detail}");
            HomeAndWait(session);
            var jpHome = session.PollNow().JointPositions!;
            double tx = jpHome.TcpXyzMm[0], ty = jpHome.TcpXyzMm[1], tz = jpHome.TcpXyzMm[2];
            double r0 = jpHome.TcpRpyRad[0], r1 = jpHome.TcpRpyRad[1], r2 = jpHome.TcpRpyRad[2];
            var sb0 = session.SendCommand("START_BASE_CALIBRATION", new JsonObject { ["frame_id"] = "wp_studio" });
            Assert.True(sb0.Ok, $"START_BASE_CALIBRATION failed: {sb0.ErrorCode} {sb0.Detail}");
            Assert.True(session.SendCommand("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tx, ty, tz) }).Ok, "RECORD_BASE_POINT 1 failed");
            Assert.True(session.SendCommand("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tx + 50.0, ty, tz) }).Ok, "RECORD_BASE_POINT 2 failed");
            Assert.True(session.SendCommand("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tx, ty + 50.0, tz) }).Ok, "RECORD_BASE_POINT 3 failed");
            var fb0 = session.SendCommand("FINISH_BASE_CALIBRATION");
            Assert.True(fb0.Ok, $"FINISH_BASE_CALIBRATION failed: {fb0.ErrorCode} {fb0.Detail}");
            var cpl = session.SendCommand("CONFIGURE_TOOL_PAYLOAD", new JsonObject
            {
                ["mass_kg"] = 2.5, ["cog_xyz_mm"] = new JsonArray(0.0, 0.0, 45.0),
                ["principal_inertia_kgm2"] = new JsonArray(0.01, 0.01, 0.01), ["load_verified"] = true
            });
            Assert.True(cpl.Ok, $"CONFIGURE_TOOL_PAYLOAD failed: {cpl.ErrorCode} {cpl.Detail}");
            var swr = session.SendCommand("SET_WELD_RECIPE", new JsonObject
            {
                ["recipe_id"] = "mig_steel", ["wire_feed_mm_min"] = 6000.0, ["voltage_v"] = 21.0,
                ["current_a"] = 180.0, ["travel_speed_mm_s"] = 80.0, ["preflow_ms"] = 2.0, ["postflow_ms"] = 2.0
            });
            Assert.True(swr.Ok, $"SET_WELD_RECIPE 6-axis failed: {swr.ErrorCode} {swr.Detail}");

            // Register Canary BEFORE autonomous runs so live autonomous perception triggers REAL ShadowCanary D9 rows!
            var flywheel = new FlywheelCanaryController();
            string canonicalCard = string.Create(CultureInfo.InvariantCulture, $"ransac_fillet_v1|0.2.0|{0.5:F6}|{60.0:F6}|{5.0:F6}|12|120|42");
            string canarySha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(canonicalCard))).ToLowerInvariant();
            string valSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("b25_studio_val_0_2_0"))).ToLowerInvariant();
            var regCan = flywheel.RegisterCanaryWithDefaultShadow(session, CellOperatingMode.ManualT1, HmiUserRole.Expert, true,
                "ransac_fillet_v1", "0.2.0", canarySha, valSha, true, 0.14, 0.03, shadowBudgetMs: 180);
            Assert.True(regCan.Ok, $"RegisterCanaryWithDefaultShadow failed: {regCan.ErrorCode} {regCan.Detail}");
            Assert.True(regCan.ShadowMode!.Enabled, "ShadowMode not enabled");

            // AI Skill Composer -> DRAFT_PROPOSAL (Cấm AUTO/EXT) -> 3D Envelope Preview -> Register -> Verify 64 corners -> 2-step T1 Expert Freeze
            var composer = new AiSkillComposerAndGateService();
            var envDto = new SkillPoseEnvelopeDto(6.0, 6.0, 4.0, 2.0, 2.0, 3.0);
            composer.ComposeWeldSkillFlowDraft("studio_bracket_v1", "mig_steel",
                new[] { new[] { tx, ty, tz, r0, r1, r2 }, new[] { tx + 14.0, ty, tz, r0, r1, r2 } },
                travelSpeedMmS: 85.0, approachOffsetMm: 5.0);
            composer.UpdatePoseEnvelope(envDto);
            Assert.Equal(SkillTemplateGateStage.DraftProposal, composer.Stage);
            Assert.False(composer.CanExecuteInAutoOrExt);
            Assert.False(composer.GuardAutoOrExtExecution(CellOperatingMode.Auto).Allowed);

            var regTpl = composer.RegisterDraft(session, "studio_bracket_v1", "wp_studio");
            Assert.True(regTpl.Ok, $"REGISTER_SKILL_TEMPLATE failed: {regTpl.Error}");

            // Confirm DRAFT is blocked in AUTO on live daemon
            var swAuto0 = session.SwitchOperationMode(CellOperatingMode.Auto);
            Assert.True(swAuto0.Ok, $"Switch AUTO (draft check) failed: {swAuto0.ErrorCode} {swAuto0.Detail}");
            var draftAuto = session.RunApprovedSkillAutonomous("studio_bracket_v1");
            Assert.False(draftAuto.Ok);
            Assert.Equal("TEMPLATE_CONTEXT_DRIFT", draftAuto.Detail);
            var swT10 = session.SwitchOperationMode(CellOperatingMode.ManualT1);
            Assert.True(swT10.Ok, $"Switch T1 (after draft check) failed: {swT10.ErrorCode} {swT10.Detail}");
            _ = session.PollNow();

            // 3D Envelope Preview + 64-corner verification + 2-step T1 Expert Freeze
            var sceneBuilder = new Scene3DFrameBuilder();
            Assert.True(composer.Render3DEnvelopePreview(sceneBuilder, viewport, new Vec3d(tx, ty, tz), envDto), "Render3DEnvelopePreview failed");
            var verRes = composer.VerifyEnvelope64Corners(session);
            Assert.True(verRes.Ok, $"VERIFY_SKILL_TEMPLATE_ENVELOPE failed: {verRes.Error}");
            Assert.Equal(64u, verRes.Verification!.CornersChecked);
            Assert.True(verRes.Verification.AllClear, "Verification AllClear false");

            var approvePrompt = new LiveApprovingTwoStepPrompt();
            var frzRes = await composer.FreezeWithTwoStepExpertGateAsync(session, approvePrompt, HmiUserRole.Expert, () => HmiUserRole.Expert);
            Assert.True(frzRes.Ok, $"FREEZE_SKILL_TEMPLATE failed: {frzRes.ErrorCode} {frzRes.Detail}");
            Assert.Equal(SkillTemplateGateStage.ApprovedFrozen, composer.Stage);
            Assert.Equal(64, composer.FrozenTemplateSha256.Length);
            frozenSha = composer.FrozenTemplateSha256;

            // Execute 2 real AUTO autonomous cycles (triggers real ShadowCanary worker on robotperception_daemon.exe!)
            var swAuto1 = session.SwitchOperationMode(CellOperatingMode.Auto);
            Assert.True(swAuto1.Ok, $"Switch AUTO (autonomous run) failed: {swAuto1.ErrorCode} {swAuto1.Detail}");
            foreach (var shift in new double[][] { [1.5, -1.0, 0.5], [-1.5, 1.0, -0.5] })
            {
                var autoRun = session.RunApprovedSkillAutonomous("studio_bracket_v1", shift, [0.4, -0.3, 0.7], beadQaPreset: "iso5817_pass");
                Assert.True(autoRun.Ok, $"Live AUTO cycle failed: {autoRun.ErrorCode} {autoRun.Detail}");
                Assert.NotNull(autoRun.Report);
                Assert.True(autoRun.Report!.Gates.All(g => g == "PASS"), "Not all 8 autonomy gates PASS");
            }

            // Allow ShadowCanary background worker to flush D9 rows
            await Task.Delay(350);

            // --- PHASE 3: 2-STEP T1 EXPERT PROMOTE (BLOCKS TEMPLATE VIA DRIFT) -> 2-STEP ROLLBACK ---
            var swT11 = session.SwitchOperationMode(CellOperatingMode.ManualT1);
            Assert.True(swT11.Ok, $"Switch T1 (before promote) failed: {swT11.ErrorCode} {swT11.Detail}");
            _ = session.PollNow();
            var promRes = await flywheel.PromoteCanaryWithTwoStepGateAsync(
                session, CellOperatingMode.ManualT1, () => CellOperatingMode.ManualT1, () => HmiUserRole.Expert, () => Task.FromResult(true));
            Assert.True(promRes.Ok, $"PROMOTE_CANARY_MODEL failed: {promRes.ErrorCode} {promRes.Detail}");
            Assert.Equal("0.2.0", promRes.Registry!.ActiveModelVersion);

            var swAuto2 = session.SwitchOperationMode(CellOperatingMode.Auto);
            Assert.True(swAuto2.Ok, $"Switch AUTO (drift check) failed: {swAuto2.ErrorCode} {swAuto2.Detail}");
            var driftRun = session.RunApprovedSkillAutonomous("studio_bracket_v1");
            Assert.False(driftRun.Ok);
            Assert.Equal("TEMPLATE_CONTEXT_DRIFT", driftRun.Detail);

            var swT12 = session.SwitchOperationMode(CellOperatingMode.ManualT1);
            Assert.True(swT12.Ok, $"Switch T1 (before rollback) failed: {swT12.ErrorCode} {swT12.Detail}");
            _ = session.PollNow();
            var rbRes = await flywheel.RollbackModelWithTwoStepGateAsync(
                session, CellOperatingMode.ManualT1, () => CellOperatingMode.ManualT1, () => HmiUserRole.Expert, () => Task.FromResult(true));
            Assert.True(rbRes.Ok, $"ROLLBACK_MODEL failed: {rbRes.ErrorCode} {rbRes.Detail}");
            Assert.Equal("0.1.0", rbRes.Registry!.ActiveModelVersion);
            session.Disconnect();
        }
        finally
        {
            StopProcessGracefully(daemonProc, stopFile);
            StopProcessGracefully(percProc, percStop);
        }

        // --- PHASE 4: MULTIMODAL REPLAY D1..D10 ON REAL CLEANLY-FLUSHED DAEMON LOGS (< 1 ms SYNC) + REAL D9 DIVERGENCE ---
        var replay = new SessionReplayEngine();
        var loadReal = replay.LoadSession(sessDir, percDir, allowedRoot: dataRoot);
        Assert.True(loadReal.Ok, $"Real SessionReplayEngine load failed: {loadReal.ErrorCode} {loadReal.Detail}");
        Assert.True(replay.D1Samples.Count >= 100, $"Expected >=100 real D1 samples, got {replay.D1Samples.Count}");
        Assert.True(replay.D7Events.Count >= 1, "Expected real D7 operator events");

        var divReal = replay.ComputeShadowCanaryDivergence();
        shadowRows = divReal.ShadowCanaryCount;
        Assert.True(shadowRows >= 2, $"Expected >=2 real ShadowCanary D9 rows, got {shadowRows}");
        Assert.True(double.IsFinite(divReal.MeanDeltaMm) && divReal.MeanDeltaMm >= 0.0);
        Assert.True(double.IsFinite(divReal.MeanDeltaDeg) && divReal.MeanDeltaDeg >= 0.0);

        // Scrub across real recorded D1 timeline frames & real D3 weld timestamps, asserting < 1 ms synchronization
        ulong maxScrubSkew = 0;
        int nD1 = replay.D1Samples.Count;
        foreach (int idx in new[] { 0, nD1 / 4, nD1 / 2, (3 * nD1) / 4, nD1 - 1 })
        {
            var fr = replay.SeekToTimestampNs(replay.D1Samples[idx].TsNs);
            Assert.NotNull(fr);
            Assert.True(fr!.Within1MsSync, $"Scrub at D1[{idx}] exceeded 1ms sync: skew={fr.D1SkewNs} ns");
            maxScrubSkew = Math.Max(maxScrubSkew, fr.D1SkewNs);
        }
        foreach (var w in replay.D3Samples)
        {
            var fr = replay.SeekToTimestampNs(w.TsNs);
            Assert.NotNull(fr);
            Assert.True(fr!.Within1MsSync, $"Real D3<->D1 sync exceeded 1ms: skew={fr.D1SkewNs} ns");
            maxScrubSkew = Math.Max(maxScrubSkew, fr.D1SkewNs);
        }
        replayMaxSkewNs = maxScrubSkew;

        // --- PHASE 5: SUDDEN DAEMON KILL -> F058 <= 250 ms ---
        string ready2 = Path.Combine(runRoot, "daemon2_ready.json"), stop2 = Path.Combine(runRoot, "daemon2.stop");
        Process? daemon2 = null;
        try
        {
            var ctlPsi2 = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "robot_package_e2_valid", "--jobs-dir", jobsDir, "--tools-dir", toolsDir,
                "--data-root", dataRoot, "--session-id", "sess_b25_studio_kill", "--operator-id", "op_studio",
                "--ready-file", ready2, "--stop-file", stop2, "--sim-pin-dir", pinDir, "--cycle-sleep-us", "300", "--max-runtime-ms", "60000"
            })
                ctlPsi2.ArgumentList.Add(a);
            daemon2 = Process.Start(ctlPsi2) ?? throw new InvalidOperationException("Failed to launch kill-test daemon.");
            var err2 = daemon2.StandardError.ReadToEndAsync();
            string rep2 = WaitReadyJsonField(ready2, daemon2, err2, "rep_endpoint", 8000);
            string pub2 = WaitReadyJsonField(ready2, daemon2, err2, "pub_endpoint", 8000);

            using var killSession = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 3000);
            Assert.True(killSession.Connect(rep2, pub2));
            _ = killSession.PollNow();
            Assert.True(killSession.IsConnected, "Expected killSession connected before sudden kill");
            var killSw = Stopwatch.StartNew();
            daemon2.Kill(entireProcessTree: true);
            Assert.True(daemon2.WaitForExit(2000));
            _ = killSession.PollNow();
            killSw.Stop();
            f058KillMs = killSw.Elapsed.TotalMilliseconds;
            Assert.False(killSession.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, killSession.LastSafetyBanner.State);
            Assert.True(f058KillMs <= 250.0, $"Studio daemon kill F058 took {f058KillMs:F2} ms > 250 ms");
        }
        finally
        {
            StopProcessGracefully(daemon2, stop2);
        }

        int leaked = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length +
                     Process.GetProcessesByName(Path.GetFileNameWithoutExtension(percExe)).Length;
        Console.WriteLine($"[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms={f058KillMs:F2} frozen_sha={frozenSha[..12]} shadow_d9_rows={shadowRows} replay_d1={replay.D1Samples.Count} replay_max_skew_ns={replayMaxSkewNs} LEAKED_PROCESSES={leaked}");
        Assert.Equal(0, leaked);
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public void LiveDualClient_Sw08DigitalTwinSil_Generic6AxisE2_WorkpiecePose_FkParity_AndDryRun()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(Directory.Exists(pkgDir), $"ROBOTHMI_PACKAGES_DIR not found: {pkgDir}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"studio_c02_sil_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), cadDir = Path.Combine(runRoot, "cad"), pinDir = Path.Combine(runRoot, "pins");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, cadDir, pinDir }) Directory.CreateDirectory(d);
        File.WriteAllText(Path.Combine(pinDir, "sim_disk_probe"), "107374182400 64424509440\n", Encoding.ASCII);
        string e2Src = Path.Combine(pkgDir, "robot_package_e2_valid.yaml");
        Assert.True(File.Exists(e2Src), $"robot_package_e2_valid.yaml not found in {pkgDir}");
        File.Copy(e2Src, Path.Combine(localPkg, "robot_package_e2_valid.yaml"));

        // Prepare SW07-CAD Binary STL + weldstudio.cad_display_mesh/1 with non-identity T_base_workpiece
        var robotModel = RobotPackageAndMeshLoader.LoadRobotYaml(localPkg, "robot_package_e2_valid.yaml");
        var homeFk = NdofKinematics3D.ComputeFk(robotModel, NdofKinematics3D.GetHomeJointsSi(robotModel));
        var tWorldRobotBase = RigidTransform3d.FromXyzRpy(new Vec3d(100.0, -40.0, 0.0), new Vec3d(0.0, 0.0, 0.15));
        var tBaseWp = RigidTransform3d.FromXyzRpy(new Vec3d(homeFk.WorldTcp.P.X, homeFk.WorldTcp.P.Y, homeFk.WorldTcp.P.Z - 20.0), new Vec3d(0.0, 0.0, 0.20));
        var tWorldWp = tWorldRobotBase.Multiply(tBaseWp);

        byte[] stlBytes = StudioWeldStudioSilBridgeTests.BuildDeterministicBinaryStl(4);
        string stlRel = "artifacts/cad/sil_workpiece.stl";
        string stlFull = Path.Combine(cadDir, "artifacts", "cad", "sil_workpiece.stl");
        Directory.CreateDirectory(Path.GetDirectoryName(stlFull)!);
        File.WriteAllBytes(stlFull, stlBytes);
        File.WriteAllText(Path.Combine(cadDir, "display_mesh.json"),
            StudioWeldStudioSilBridgeTests.BuildDisplayMeshManifestJson(stlBytes, stlRel, tWorldWp), Encoding.UTF8);

        // Prepare valid weld-job/0.1 in jobs_dir using robot_package_id="generic_6axis_e2", xyzw orientation, parent="base"
        double[] qStart = NdofKinematics3D.GetHomeJointsSi(robotModel);
        double[] qEnd = [qStart[0] + 0.08, qStart[1] + 0.03, qStart[2] - 0.02, qStart[3], qStart[4] + 0.02, qStart[5]];
        var fkA = NdofKinematics3D.ComputeFk(robotModel, qStart);
        var fkB = NdofKinematics3D.ComputeFk(robotModel, qEnd);
        var wpInv = tBaseWp.Inverse();
        var pA = wpInv.Multiply(fkA.WorldTcp);
        var pB = wpInv.Multiply(fkB.WorldTcp);
        var qA = MatToQuatXyzw(pA.R);
        var qB = MatToQuatXyzw(pB.R);
        double[] wpMat16 = tBaseWp.ToRowMajor16();
        var wpMatArr = new JsonArray();
        foreach (double v in wpMat16) wpMatArr.Add(v);
        var weldJob = new JsonObject
        {
            ["schema_version"] = "weld-job/0.1",
            ["job_id"] = "sw08_sil_job",
            ["source_provenance"] = new JsonObject
            {
                ["project_id"] = "sw08_sil_proj",
                ["scan_asset_id"] = "cad_workpiece_01",
                ["producer"] = "weldstudio",
                ["producer_version"] = "0.7.0",
                ["content_hash"] = "c02_sil_u1_e2e_hash",
                ["scan_revision"] = 1
            },
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad", ["feed"] = "mm_s" },
            ["robot_requirements"] = new JsonObject { ["tcp_id"] = "welding_torch", ["robot_package_id"] = "generic_6axis_e2" },
            ["workpiece_frame"] = new JsonObject { ["frame_id"] = "workpiece", ["parent"] = "base", ["transform_parent_to_frame"] = wpMatArr },
            ["seams"] = new JsonArray(new JsonObject
            {
                ["seam_id"] = "S1",
                ["review_status"] = "accepted",
                ["geometry"] = new JsonObject
                {
                    ["type"] = "polyline3d",
                    ["frame_id"] = "workpiece",
                    ["points"] = new JsonArray(new JsonArray(pA.P.X, pA.P.Y, pA.P.Z), new JsonArray(pB.P.X, pB.P.Y, pB.P.Z))
                }
            }),
            ["validation"] = new JsonObject { ["geometry_checked"] = true, ["ik_checked"] = true, ["collision_checked"] = true },
            ["torch_path"] = new JsonObject
            {
                ["status"] = "validated",
                ["frame_id"] = "workpiece",
                ["samples"] = new JsonArray(
                    new JsonObject
                    {
                        ["position_mm"] = new JsonArray(pA.P.X, pA.P.Y, pA.P.Z),
                        ["orientation"] = new JsonObject { ["format"] = "xyzw", ["value"] = new JsonArray(qA.X, qA.Y, qA.Z, qA.W) },
                        ["approach"] = false,
                        ["retract"] = false,
                        ["process"] = new JsonObject { ["travel_speed_mm_s"] = 45.0 }
                    },
                    new JsonObject
                    {
                        ["position_mm"] = new JsonArray(pB.P.X, pB.P.Y, pB.P.Z),
                        ["orientation"] = new JsonObject { ["format"] = "xyzw", ["value"] = new JsonArray(qB.X, qB.Y, qB.Z, qB.W) },
                        ["approach"] = false,
                        ["retract"] = false,
                        ["process"] = new JsonObject { ["travel_speed_mm_s"] = 45.0 }
                    })
            }
        };
        File.WriteAllText(Path.Combine(jobsDir, "sw08_sil_job.json"), weldJob.ToJsonString(), Encoding.UTF8);

        Process? daemonProc = null;
        double maxFkErrMm = 0.0;
        bool observedDryRun = false, observedArcOn = false, observedGasOn = false, observedMotion = false;
        int studioFreshTicks = 0, studioStaleTicks = 0, fkParitySamples = 0;
        double f058KillMs = 0.0;

        try
        {
            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "robot_package_e2_valid", "--jobs-dir", jobsDir, "--tools-dir", toolsDir,
                "--data-root", dataRoot, "--session-id", "sess_c02_sil_u1", "--operator-id", "op_sw08",
                "--ready-file", readyFile, "--stop-file", stopFile, "--sim-pin-dir", pinDir,
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "120000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to launch controller daemon.");
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "pub_endpoint", 8000);

            // Client 1: RobotHmi.Studio Digital Twin (shared Scene3DFrameBuilder + live telemetry pump)
            var sharedScene = new Scene3DFrameBuilder();
            var sceneLock = new object();
            using var viewport = new AvaloniaScene3DViewportControl();
            var olp = new CadToSeamOlpWorkflow(sharedScene, viewport, sceneLock);
            var twin = new DigitalTwinSilSyncService(sharedScene, sceneLock, viewport);
            twin.LoadRobotPackage(localPkg, "robot_package_e2_valid.yaml");
            var loadedMesh = olp.LoadWeldStudioDisplayMesh(cadDir, "display_mesh.json", tWorldRobotBase);
            Assert.True(loadedMesh.TBaseWorkpiece.ApproxEquals(tBaseWp, 1e-6, 1e-6));

            using var studioSession = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 3000);
            var metricsLock = new object();
            studioSession.SafetyBannerChanged += (_, eval) =>
            {
                if (eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry)
                    lock (metricsLock) studioStaleTicks++;
            };
            studioSession.TelemetryUpdated += (_, snap) =>
            {
                if (twin.ApplyTelemetry(in snap))
                {
                    lock (metricsLock)
                    {
                        studioFreshTicks++;
                        if (double.IsFinite(twin.LastFkParityErrorMm))
                        {
                            fkParitySamples++;
                            maxFkErrMm = Math.Max(maxFkErrMm, twin.LastFkParityErrorMm);
                        }
                        if (twin.LiveDryRunActive) observedDryRun = true;
                        if (snap.WeldState is { ArcOn: true }) observedArcOn = true;
                        if (snap.WeldState is { GasValveCmd: true }) observedGasOn = true;
                        if (snap.JointPositions is { } jp && Math.Abs(jp.QRad[0] - qStart[0]) > 0.01) observedMotion = true;
                    }
                }
            };
            Assert.True(studioSession.Connect(repEp, pubEp));

            // Client 2: Simulated WeldStudio.exe using RobotHmi.Protocol ZmtpReqClient concurrently!
            using var weldStudioReq = new ZmtpReqClient();
            weldStudioReq.Connect(repEp, 2000);
            var hello = weldStudioReq.NegotiateHello(IpcCodec.SchemaV11, "ws-hello");
            Assert.Equal(IpcCodec.SchemaV11, hello.NegotiatedVersion);

            int seq = 0;
            IpcEnvelopeDto SendWs(string type, JsonObject? pl = null)
            {
                var rep = weldStudioReq.Request(type, $"ws-{++seq}", pl, 4000);
                Assert.True(rep.IsOk, $"WeldStudio {type} failed: {rep.Type} {rep.ErrorCode} {rep.ErrorDetail}");
                return rep;
            }

            SendWs("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" });
            SendWs("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 });
            var swHome = Stopwatch.StartNew();
            bool homed = false;
            while (swHome.ElapsedMilliseconds < 12000)
            {
                var st = IpcCodec.TryReadStatus(SendWs("GET_STATUS").Payload);
                if (st is { IsHomed: true, RunnerState: "IDLE" }) { homed = true; break; }
                Thread.Sleep(30);
            }
            Assert.True(homed, "generic_6axis_e2 homing did not finish in 12s.");
            SendWs("SET_WELD_RECIPE", new JsonObject
            {
                ["recipe_id"] = "mig_sw08", ["wire_feed_mm_min"] = 6000.0, ["voltage_v"] = 21.0,
                ["current_a"] = 180.0, ["travel_speed_mm_s"] = 45.0, ["preflow_ms"] = 2.0, ["postflow_ms"] = 2.0
            });
            SendWs("WEAVE_CONFIG", new JsonObject { ["pattern"] = "NONE" });
            SendWs("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" });
            SendWs("IMPORT_WELD_JOB", new JsonObject { ["job_id"] = "sw08_sil_job" });
            SendWs("START_JOB", new JsonObject { ["allow_t1_dry_run"] = true });

            var swRun = Stopwatch.StartNew();
            bool completed = false;
            while (swRun.ElapsedMilliseconds < 15000)
            {
                var st = IpcCodec.TryReadStatus(SendWs("GET_STATUS").Payload);
                if (st is { JobState: "COMPLETED", RunnerState: "IDLE" }) { completed = true; break; }
                Thread.Sleep(25);
            }
            Assert.True(completed, "SW08 dry-run weld job did not reach COMPLETED within 15s.");
            Thread.Sleep(80);

            int freshSnap, staleBeforeKill, paritySnap; double fkErrSnap; bool drySnap, arcSnap, gasSnap, motSnap;
            lock (metricsLock)
            {
                freshSnap = studioFreshTicks; staleBeforeKill = studioStaleTicks; paritySnap = fkParitySamples;
                fkErrSnap = maxFkErrMm; drySnap = observedDryRun; arcSnap = observedArcOn; gasSnap = observedGasOn; motSnap = observedMotion;
            }

            // Verify Digital Twin 1:1 parity, workpiece placement, and dry-run safety
            Assert.True(freshSnap >= 5, $"Expected >=5 live Studio telemetry ticks, got {freshSnap}");
            Assert.True(paritySnap >= 5, $"Expected >=5 finite FK parity samples, got {paritySnap}");
            Assert.True(fkErrSnap < 1e-3, $"FK parity error {fkErrSnap:E3} mm >= 1e-3 mm");
            Assert.True(motSnap, "Studio Digital Twin did not observe live joint motion along weld job.");
            Assert.True(drySnap, "Studio Digital Twin did not observe dry_run ARC_ACTIVE telemetry.");
            Assert.False(arcSnap, "Dry-run weld job must NEVER energize arc_on=true.");
            Assert.False(gasSnap, "Dry-run weld job must NEVER open gas_valve_cmd=true.");
            Assert.True(viewport.HasRobotNodes);
            Assert.True(viewport.TryGetNodeTransform("cad:workpiece", out var wpFinal));
            Assert.True(wpFinal.ApproxEquals(tBaseWp, 1e-6, 1e-6));

            // Kill daemon -> F058 <= 250 ms
            var killSw = Stopwatch.StartNew();
            daemonProc.Kill(entireProcessTree: true);
            Assert.True(daemonProc.WaitForExit(2000));
            _ = studioSession.PollNow();
            killSw.Stop();
            f058KillMs = killSw.Elapsed.TotalMilliseconds;
            Assert.False(studioSession.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, studioSession.LastSafetyBanner.State);
            Assert.True(f058KillMs <= 250.0, $"C02 SIL F058 took {f058KillMs:F2} ms > 250 ms");
            studioSession.Disconnect();
            int leakedNow = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length;
            Console.WriteLine($"[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks={freshSnap} stale_before_kill={staleBeforeKill} fk_samples={paritySnap} max_fk_err_mm={fkErrSnap:E3} f058_kill_ms={f058KillMs:F2} LEAKED_PROCESSES={leakedNow}");
        }
        finally
        {
            StopProcessGracefully(daemonProc, stopFile);
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int leaked = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length;
        Assert.Equal(0, leaked);
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public void LiveRealRobotThreePackages_Studio7Stl_IndustrialColors_AndZeroMmFkParity()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string robotsDir = Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR") ?? "";
        if (string.IsNullOrWhiteSpace(robotsDir))
        {
            string? pkgFallback = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
            if (!string.IsNullOrWhiteSpace(pkgFallback) && File.Exists(Path.Combine(pkgFallback, "yaskawa_ma2010.yaml"))) robotsDir = pkgFallback;
        }
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(Directory.Exists(robotsDir) && File.Exists(Path.Combine(robotsDir, "yaskawa_ma2010.yaml")),
            $"ROBOTHMI_REAL_ROBOTS_DIR with real robot YAMLs + 21 STLs required: {robotsDir}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"studio_u3_real_robots_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"), dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        foreach (var d in new[] { jobsDir, toolsDir, dataRoot, pinDir }) Directory.CreateDirectory(d);
        File.WriteAllText(Path.Combine(pinDir, "sim_disk_probe"), "107374182400 64424509440\n", Encoding.ASCII);

        Process? daemonProc = null;
        try
        {
            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", robotsDir,
                "--initial-model", "yaskawa_ma2010", "--jobs-dir", jobsDir, "--tools-dir", toolsDir,
                "--data-root", dataRoot, "--session-id", "sess_u3_real_robots", "--operator-id", "op_u3",
                "--ready-file", readyFile, "--stop-file", stopFile, "--sim-pin-dir", pinDir,
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "120000"
            }) ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to launch controller daemon.");
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "pub_endpoint", 8000);

            using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 4000);
            Assert.True(session.Connect(repEp, pubEp));

            var sb = new Scene3DFrameBuilder();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sb, new object(), vp);
            var discovered = DigitalTwinSilSyncService.DiscoverRobotPackages(robotsDir);
            Assert.True(discovered.Count >= 3);

            double maxErrMm = 0.0;
            var specs = new (string ModelId, string Yaml, int ExpectedTris, bool ExpectBlue)[]
            {
                ("yaskawa_ma2010", "yaskawa_ma2010.yaml", 26182, true),
                ("kuka_kr10r1420", "kuka_kr10r1420.yaml", 72860, false),
                ("yaskawa_gp110", "yaskawa_gp110.yaml", 55056, true)
            };
            foreach (var (modelId, yaml, expTris, expectBlue) in specs)
            {
                var sel = session.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = modelId });
                Assert.True(sel.Ok, $"SELECT_ROBOT_MODEL {modelId} failed: {sel.ErrorCode} {sel.Detail}");
                _ = twin.LoadRobotPackage(robotsDir, yaml);
                Assert.Equal(7, twin.LoadedRobotLinkMeshCount);
                Assert.Equal("", twin.LastLinkMeshWarning);

                var snap = session.PollNow();
                Assert.Equal(ConnectionFreshnessState.ConnectedFresh, snap.Freshness);
                Assert.True(twin.ApplyTelemetry(in snap), $"ApplyTelemetry failed for {modelId}: {twin.LiveWeldState}");
                Assert.True(double.IsFinite(twin.LastFkParityErrorMm) && twin.LastFkParityErrorMm < 1e-3,
                    $"FK parity error {twin.LastFkParityErrorMm:E3} mm on {modelId}");
                maxErrMm = Math.Max(maxErrMm, twin.LastFkParityErrorMm);

                var (triBuf, _) = vp.RebuildSceneBuffersForTest(800, 600);
                Assert.False(vp.UsingProceduralRobotGeometry);
                Assert.Equal(7, vp.RenderedRobotStlLinkCount);
                Assert.True(vp.HasBaseMeshRendered);
                Assert.Equal(expTris * 3, vp.LastTriangleVertexCount);

                bool sawBlue = false, sawOrange = false;
                for (int v = 0; v < triBuf.Length; v += 10)
                {
                    if (triBuf[v + 9] > triBuf[v + 7] + 0.25f) sawBlue = true;
                    if (triBuf[v + 7] > 0.85f && triBuf[v + 8] > 0.30f && triBuf[v + 9] < 0.25f) sawOrange = true;
                }
                Assert.Equal(expectBlue, sawBlue);
                Assert.Equal(!expectBlue, sawOrange);
            }
            session.Disconnect();
            Console.WriteLine($"[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm={maxErrMm:E3}");
        }
        finally
        {
            StopProcessGracefully(daemonProc, stopFile);
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }
        Assert.Empty(Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)));
    }

    private static (double X, double Y, double Z, double W) MatToQuatXyzw(Mat3d r)
    {
        double tr = r.M00 + r.M11 + r.M22;
        double w, x, y, z;
        if (tr > 0) { double s = Math.Sqrt(tr + 1.0) * 2.0; w = 0.25 * s; x = (r.M21 - r.M12) / s; y = (r.M02 - r.M20) / s; z = (r.M10 - r.M01) / s; }
        else if (r.M00 > r.M11 && r.M00 > r.M22) { double s = Math.Sqrt(1.0 + r.M00 - r.M11 - r.M22) * 2.0; w = (r.M21 - r.M12) / s; x = 0.25 * s; y = (r.M01 + r.M10) / s; z = (r.M02 + r.M20) / s; }
        else if (r.M11 > r.M22) { double s = Math.Sqrt(1.0 + r.M11 - r.M00 - r.M22) * 2.0; w = (r.M02 - r.M20) / s; x = (r.M01 + r.M10) / s; y = 0.25 * s; z = (r.M12 + r.M21) / s; }
        else { double s = Math.Sqrt(1.0 + r.M22 - r.M00 - r.M11) * 2.0; w = (r.M10 - r.M01) / s; x = (r.M02 + r.M20) / s; y = (r.M12 + r.M21) / s; z = 0.25 * s; }
        double n = Math.Sqrt(w * w + x * x + y * y + z * z);
        return (x / n, y / n, z / n, w / n);
    }

    // Exact SE(3) positioner kinematics matching ma2010_d500_8axis external_axes:
    // base(bxyz, brpy) * T(0,0,260) * R_y(-e1) * R_z(-e2) * T(0,0,120)
    private static (JsonArray Tcp4Pin, JsonArray Ext4Pin, double[] Fk0) BuildPositioner4PinSamples(double bx, double by, double bz, double br, double bp, double byw)
    {
        double[] baseM = MakeSe3Rpy(bx, by, bz, br, bp, byw);
        double[] tE1 = MakeSe3Rpy(0, 0, 260, 0, 0, 0);
        double[] tFp = MakeSe3Rpy(0, 0, 120, 0, 0, 0);
        double[] Fk(double e1, double e2) => MulSe3(MulSe3(MulSe3(MulSe3(baseM, tE1), MakeSe3Rpy(0, 0, 0, 0, -e1, 0)), MakeSe3Rpy(0, 0, 0, 0, 0, -e2)), tFp);

        var tcpArr = new JsonArray();
        var extArr = new JsonArray();
        foreach (var (e1, e2) in new (double, double)[] { (0.0, 0.0), (0.35, 0.70), (-0.32, -0.80), (0.28, 1.85), (-0.25, -1.90) })
        {
            var m = Fk(e1, e2);
            tcpArr.Add(new JsonArray(
                m[0] * 110.0 - m[1] * 45.0 + m[2] * 35.0 + m[3],
                m[4] * 110.0 - m[5] * 45.0 + m[6] * 35.0 + m[7],
                m[8] * 110.0 - m[9] * 45.0 + m[10] * 35.0 + m[11]));
            extArr.Add(new JsonArray(e1, e2));
        }
        return (tcpArr, extArr, Fk(0.0, 0.0));
    }

    private static (JsonArray Cad4, JsonArray Tcp4) BuildIndirect4PtSamples(double[] fk0)
    {
        var tbw = MulSe3(fk0, MakeSe3Rpy(10.0, 15.0, 0.0, 0.0, 0.0, 0.08));
        var cadPts = new double[][] { [0, 0, 0], [80, 0, 0], [0, 60, 0], [20, 20, 30] };
        var cadArr = new JsonArray();
        var tcpArr = new JsonArray();
        foreach (var c in cadPts)
        {
            cadArr.Add(new JsonArray(c[0], c[1], c[2]));
            tcpArr.Add(new JsonArray(
                tbw[0] * c[0] + tbw[1] * c[1] + tbw[2] * c[2] + tbw[3],
                tbw[4] * c[0] + tbw[5] * c[1] + tbw[6] * c[2] + tbw[7],
                tbw[8] * c[0] + tbw[9] * c[1] + tbw[10] * c[2] + tbw[11]));
        }
        return (cadArr, tcpArr);
    }

    private static double[] MakeSe3Rpy(double x, double y, double z, double r, double p, double yw)
    {
        double cr = Math.Cos(r), sr = Math.Sin(r), cp = Math.Cos(p), sp = Math.Sin(p), cy = Math.Cos(yw), sy = Math.Sin(yw);
        return
        [
            cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
            -sp,     cp * sr,                cp * cr,                z,
            0,       0,                      0,                      1
        ];
    }

    private static double[] MulSe3(double[] a, double[] b)
    {
        var c = new double[16];
        for (int r = 0; r < 4; r++)
            for (int k = 0; k < 4; k++)
                c[r * 4 + k] = a[r * 4] * b[k] + a[r * 4 + 1] * b[4 + k] + a[r * 4 + 2] * b[8 + k] + a[r * 4 + 3] * b[12 + k];
        return c;
    }

    private static void HomeAndWait(StudioDaemonSession session)
    {
        var h = session.SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 });
        Assert.True(h.Ok, $"START_HOMING failed: {h.ErrorCode} {h.Detail}");
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 12000)
        {
            var s = session.PollNow();
            if (s.Status is { IsHomed: true, RunnerState: "IDLE" }) return;
            Thread.Sleep(30);
        }
        Assert.Fail("Homing timed out in 12s.");
    }

    private static void StopProcessGracefully(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop", Encoding.ASCII); if (!proc.WaitForExit(3000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
        proc.Dispose();
    }

    private static string FindBuiltStudioExe()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "RobotHmi.Studio.sln"))) dir = dir.Parent;
        Assert.NotNull(dir);
        string exe = Path.Combine(dir!.FullName, "src", "RobotHmi.Studio.App", "bin", "Release", "net8.0", "win-x64", "RobotHmi.Studio.exe");
        Assert.True(File.Exists(exe), $"Built RobotHmi.Studio.exe not found at {exe}");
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

    private sealed class LiveApprovingTwoStepPrompt : ITwoStepSafetyPrompt
    {
        public ValueTask<TwoStepSafetyPromptResult> RequestConfirmationAsync(
            TwoStepSafetyPromptRequest request, CellOperatingMode currentMode, HmiUserRole currentRole, CancellationToken ct = default) =>
            ValueTask.FromResult(new TwoStepSafetyPromptResult(true, true, "APPROVED"));
    }
}
