using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using Avalonia.Headless.XUnit;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Flywheel;
using RobotHmi.Studio.Replay;
using RobotHmi.Studio.Shell;
using Xunit;

namespace RobotHmi.Studio.Tests;

public sealed class StudioFlywheelAndReplayTests
{
    [Fact]
    public void ReplayEngine_D1ThroughD10_11Axis_SynchronizesUnder1Ms_AndAggregatesShadowCanaryDivergence()
    {
        string root = Path.Combine(Path.GetTempPath(), $"studio_replay_u4_{Guid.NewGuid():N}");
        string sessDir = Path.Combine(root, "sess_01");
        string percDir = Path.Combine(root, "perc_01");
        Directory.CreateDirectory(sessDir);
        Directory.CreateDirectory(percDir);

        try
        {
            const ulong t0 = 10_000_000_000UL;
            var d1Lines = new List<string>();
            for (int i = 0; i < 40; i++)
            {
                ulong ts = t0 + (ulong)i * 500_000UL; // 0.5 ms stride (2 kHz) -> guaranteed < 1 ms sync
                double q0 = i * 0.01;
                double e1 = i * 0.005;
                d1Lines.Add(new JsonObject
                {
                    ["schema_version"] = "joint-state-d1/0.1", ["ts_ns"] = ts, ["seq"] = (ulong)(i + 1),
                    ["active_joints"] = 11, ["joint_kind_mask11"] = 0b00001000000, // 1 prismatic + 10 revolute
                    ["q"] = new JsonArray(q0, 0.1, -0.2, 0, -0.5, 0),
                    ["qd"] = new JsonArray(0.02, 0, 0, 0, 0, 0),
                    ["cmd_q"] = new JsonArray(q0, 0.1, -0.2, 0, -0.5, 0),
                    ["q11"] = new JsonArray(q0, 0.1, -0.2, 0, -0.5, 0, 120.0 + i, e1, -e1, 0.02, -0.02),
                    ["qd11"] = new JsonArray(0.02, 0, 0, 0, 0, 0, 1.0, 0.01, -0.01, 0, 0),
                    ["cmd_q11"] = new JsonArray(q0, 0.1, -0.2, 0, -0.5, 0, 120.0 + i, e1, -e1, 0.02, -0.02),
                    ["safety_verdict"] = 0, ["violation_code"] = 0
                }.ToJsonString());
            }
            File.WriteAllLines(Path.Combine(sessDir, "joint_states.jsonl"), d1Lines, Encoding.UTF8);

            File.WriteAllLines(Path.Combine(sessDir, "weld_process.jsonl"), new[]
            {
                new JsonObject { ["schema_version"] = "weld-d3/0.1", ["ts_ns"] = t0 + 2_100_000UL, ["seq"] = 1UL, ["state"] = "WELDING", ["fault_code"] = "NONE", ["arc_on"] = true, ["gas_valve_on"] = true, ["weave_active"] = false, ["dry_run"] = false, ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 6000.0, ["voltage_v"] = 21.0, ["current_a"] = 180.0 }, ["measured"] = new JsonObject { ["wire_feed_mm_min"] = 5990.0, ["voltage_v"] = 20.9, ["current_a"] = 179.0 } }.ToJsonString()
            }, Encoding.UTF8);
            File.WriteAllLines(Path.Combine(sessDir, "operator_events.jsonl"), new[]
            {
                new JsonObject { ["schema_version"] = "operator-event/1.0", ["ts_ns"] = t0 + 4_150_000UL, ["event"] = "weld_arc_started", ["action"] = "arc_on", ["reason"] = "seam_1", ["correlation_id"] = "c1" }.ToJsonString()
            }, Encoding.UTF8);
            File.WriteAllLines(Path.Combine(sessDir, "ui_events.jsonl"), new[]
            {
                new JsonObject { ["schema_version"] = "ui-event/1.0", ["ts_ns"] = t0 + 5_200_000UL, ["event"] = "start_job", ["type"] = "START_JOB", ["outcome"] = "OK", ["detail"] = "auto" }.ToJsonString()
            }, Encoding.UTF8);
            File.WriteAllLines(Path.Combine(sessDir, "safety_events.jsonl"), new[]
            {
                new JsonObject { ["schema_version"] = "safety-event/1.0", ["ts_ns"] = t0 + 8_100_000UL, ["severity"] = "WARNING", ["violation"] = "POSE_OUTSIDE_APPROVED_ENVELOPE", ["violation_code"] = 41, ["action"] = "HOLD", ["recovery_hint"] = "re-fixture" }.ToJsonString()
            }, Encoding.UTF8);
            File.WriteAllLines(Path.Combine(percDir, "ai_predictions.jsonl"), new[]
            {
                new JsonObject { ["schema_version"] = "ai-d9/0.1", ["ts_ns"] = t0 + 3_100_000UL, ["role"] = "shadow_canary", ["model"] = "ransac_fillet_v1", ["model_version"] = "0.2.0", ["model_sha256"] = new string('b', 64), ["active_model_id"] = "ransac_fillet_v1", ["active_model_version"] = "0.1.0", ["delta_mm"] = 0.24, ["delta_deg"] = 0.15, ["canary_latency_ms"] = 18.5, ["budget_exceeded"] = false, ["canary_status"] = "OK", ["confidence"] = 0.94, ["inlier_ratio"] = 0.89, ["icp_rms_mm"] = 0.14 }.ToJsonString(),
                new JsonObject { ["schema_version"] = "ai-d9/0.1", ["ts_ns"] = t0 + 6_200_000UL, ["role"] = "shadow_canary", ["model"] = "ransac_fillet_v1", ["model_version"] = "0.2.0", ["model_sha256"] = new string('b', 64), ["active_model_id"] = "ransac_fillet_v1", ["active_model_version"] = "0.1.0", ["delta_mm"] = 0.36, ["delta_deg"] = 0.25, ["canary_latency_ms"] = 21.5, ["budget_exceeded"] = false, ["canary_status"] = "OK", ["confidence"] = 0.92, ["inlier_ratio"] = 0.87, ["icp_rms_mm"] = 0.16 }.ToJsonString()
            }, Encoding.UTF8);

            var engine = new SessionReplayEngine();
            var load = engine.LoadSession(sessDir, percDir, allowedRoot: root);
            Assert.True(load.Ok, $"LoadSession failed: {load.ErrorCode} {load.Detail}");
            Assert.Equal(40, engine.D1Samples.Count);
            Assert.True(load.MaxInterStreamSkewNs < SessionReplayEngine.MaxSyncSkewNs, $"Expected < 1ms skew, got {load.MaxInterStreamSkewNs} ns");

            var frame = engine.SeekToTimestampNs(t0 + 8_250_000UL);
            Assert.NotNull(frame);
            Assert.True(frame!.Within1MsSync);
            Assert.Equal(11, frame.D1.ActiveJoints);
            Assert.NotNull(frame.D3); Assert.True(frame.D3!.ArcOn);
            Assert.NotNull(frame.D7); Assert.Equal("weld_arc_started", frame.D7!.Event);
            Assert.NotNull(frame.D8); Assert.Equal("start_job", frame.D8!.Event);
            Assert.NotNull(frame.D9); Assert.Equal("shadow_canary", frame.D9!.Role);
            Assert.NotNull(frame.D10); Assert.Equal("POSE_OUTSIDE_APPROVED_ENVELOPE", frame.D10!.Violation);

            var div = engine.ComputeShadowCanaryDivergence();
            Assert.Equal(2, div.ShadowCanaryCount);
            Assert.Equal(0.30, div.MeanDeltaMm, 6);
            Assert.Equal(0.36, div.MaxDeltaMm, 6);
            Assert.Equal(0.20, div.MeanDeltaDeg, 6);
            Assert.Equal(20.0, div.MeanLatencyMs, 6);
            Assert.Equal(0, div.BudgetExceededCount);
            Assert.Equal(0, div.NonOkCount);

            // Fail-closed path traversal and corrupt/non-monotonic log checks
            Assert.False(engine.LoadSession(Path.Combine(sessDir, "..", "sess_01"), null, root).Ok);
            string badSess = Path.Combine(root, "sess_bad");
            Directory.CreateDirectory(badSess);
            File.WriteAllLines(Path.Combine(badSess, "joint_states.jsonl"), new[] { d1Lines[5], d1Lines[2] }, Encoding.UTF8);
            var badRes = engine.LoadSession(badSess, null, root);
            Assert.False(badRes.Ok);
            Assert.Equal("PARSE_ERROR", badRes.ErrorCode);
        }
        finally { try { Directory.Delete(root, recursive: true); } catch { } }
    }

    [Fact]
    public async Task FlywheelCanaryController_DefaultShadowCanary_TwoStepPromoteRollback_AndToctouBlocksDrift()
    {
        using var transport = new StudioAutonomyMockTransport(new MockServerOptions { StartHomed = true });
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("mock://rep", "mock://pub"));
        _ = session.PollNow();

        var ctrl = new FlywheelCanaryController();
        Assert.True(ctrl.RefreshState(session));
        Assert.Contains("DATA OK", ctrl.FormatDataPlaneBadge(session.IsConnected));

        string manSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("canary_manifest"))).ToLowerInvariant();
        string valSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("canary_val"))).ToLowerInvariant();

        // Register rejected in AUTO or Operator role
        Assert.False(ctrl.RegisterCanaryWithDefaultShadow(session, CellOperatingMode.Auto, HmiUserRole.Expert, true, "ransac_fillet_v1", "0.2.0", manSha, valSha, true, 0.14, 0.03).Ok);
        Assert.False(ctrl.RegisterCanaryWithDefaultShadow(session, CellOperatingMode.ManualT1, HmiUserRole.Operator, true, "ransac_fillet_v1", "0.2.0", manSha, valSha, true, 0.14, 0.03).Ok);

        // Register in T1 Expert activates default SHADOW_CANARY
        var reg = ctrl.RegisterCanaryWithDefaultShadow(session, CellOperatingMode.ManualT1, HmiUserRole.Expert, true, "ransac_fillet_v1", "0.2.0", manSha, valSha, true, 0.14, 0.03, shadowBudgetMs: 140);
        Assert.True(reg.Ok, $"{reg.ErrorCode}: {reg.Detail}");
        Assert.NotNull(reg.ShadowMode);
        Assert.True(reg.ShadowMode!.Enabled);
        Assert.Equal(140u, reg.ShadowMode.BudgetMs);
        Assert.Contains("SHADOW_CANARY ACTIVE", ctrl.FormatShadowModeLabel());

        // TOCTOU: if registry revision drifts during step-2 await, Promote MUST fail closed!
        var driftProm = await ctrl.PromoteCanaryWithTwoStepGateAsync(
            session, CellOperatingMode.ManualT1, () => CellOperatingMode.ManualT1, () => HmiUserRole.Expert,
            () => { transport.BumpRegistryRevision(); return Task.FromResult(true); });
        Assert.False(driftProm.Ok);
        Assert.Equal("TOCTOU_REGISTRY_DRIFT", driftProm.ErrorCode);

        // TOCTOU: if mode switches to AUTO during step-2 await, Promote MUST fail closed!
        var liveMode = CellOperatingMode.ManualT1;
        var modeDriftProm = await ctrl.PromoteCanaryWithTwoStepGateAsync(
            session, CellOperatingMode.ManualT1, () => liveMode, () => HmiUserRole.Expert,
            () => { liveMode = CellOperatingMode.Auto; return Task.FromResult(true); });
        Assert.False(modeDriftProm.Ok);
        Assert.Equal("TOCTOU_STATE_DRIFT", modeDriftProm.ErrorCode);

        // Valid 2-step T1 Expert Promote succeeds
        var prom = await ctrl.PromoteCanaryWithTwoStepGateAsync(
            session, CellOperatingMode.ManualT1, () => CellOperatingMode.ManualT1, () => HmiUserRole.Expert,
            () => Task.FromResult(true));
        Assert.True(prom.Ok, $"{prom.ErrorCode}: {prom.Detail}");
        Assert.Equal("0.2.0", prom.Registry!.ActiveModelVersion);
        Assert.True(prom.Registry.HasPrevious);

        // TOCTOU: if role drops to Operator during Rollback await, Rollback MUST fail closed!
        var liveRole = HmiUserRole.Expert;
        var roleDriftRb = await ctrl.RollbackModelWithTwoStepGateAsync(
            session, CellOperatingMode.ManualT1, () => CellOperatingMode.ManualT1, () => liveRole,
            () => { liveRole = HmiUserRole.Operator; return Task.FromResult(true); });
        Assert.False(roleDriftRb.Ok);
        Assert.Equal("TOCTOU_STATE_DRIFT", roleDriftRb.ErrorCode);

        // Valid 2-step T1 Expert Rollback restores 0.1.0
        var rb = await ctrl.RollbackModelWithTwoStepGateAsync(
            session, CellOperatingMode.ManualT1, () => CellOperatingMode.ManualT1, () => HmiUserRole.Expert,
            () => Task.FromResult(true));
        Assert.True(rb.Ok, $"{rb.ErrorCode}: {rb.Detail}");
        Assert.Equal("0.1.0", rb.Registry!.ActiveModelVersion);
    }

    [AvaloniaFact]
    public void HeadlessUi_StudioMainWindow_ReplayAndFlywheelPanels_RenderSyncAndDivergence()
    {
        var win = new StudioMainWindow();
        win.Show();
        try
        {
            using var transport = new StudioAutonomyMockTransport(new MockServerOptions { StartHomed = true });
            using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
            Assert.True(session.Connect("mock://rep", "mock://pub"));
            _ = session.PollNow();

            Assert.True(win.FlywheelPanel.Controller.RefreshState(session));
            win.FlywheelPanel.RefreshView(session.IsConnected);
            Assert.Contains("DATA OK", win.FlywheelPanel.DisplayedDataPlaneBadge);
            Assert.Contains("SHADOW_CANARY ACTIVE", win.FlywheelPanel.DisplayedShadowMode);

            // Load a minimal session and scrub
            string root = Path.Combine(Path.GetTempPath(), $"studio_ui_replay_{Guid.NewGuid():N}");
            Directory.CreateDirectory(root);
            try
            {
                const ulong t0 = 5_000_000_000UL;
                File.WriteAllLines(Path.Combine(root, "joint_states.jsonl"), new[]
                {
                    new JsonObject { ["schema_version"] = "joint-state-d1/0.1", ["ts_ns"] = t0, ["seq"] = 1UL, ["active_joints"] = 6, ["joint_kind_mask11"] = 0, ["q"] = new JsonArray(0,0,0,0,0,0), ["qd"] = new JsonArray(0,0,0,0,0,0), ["cmd_q"] = new JsonArray(0,0,0,0,0,0), ["q11"] = new JsonArray(0.1,0.2,0.3,0,0,0,0,0,0,0,0), ["qd11"] = new JsonArray(0,0,0,0,0,0,0,0,0,0,0), ["cmd_q11"] = new JsonArray(0.1,0.2,0.3,0,0,0,0,0,0,0,0) }.ToJsonString(),
                    new JsonObject { ["schema_version"] = "joint-state-d1/0.1", ["ts_ns"] = t0 + 500_000UL, ["seq"] = 2UL, ["active_joints"] = 6, ["joint_kind_mask11"] = 0, ["q"] = new JsonArray(0,0,0,0,0,0), ["qd"] = new JsonArray(0,0,0,0,0,0), ["cmd_q"] = new JsonArray(0,0,0,0,0,0), ["q11"] = new JsonArray(0.2,0.3,0.4,0,0,0,0,0,0,0,0), ["qd11"] = new JsonArray(0,0,0,0,0,0,0,0,0,0,0), ["cmd_q11"] = new JsonArray(0.2,0.3,0.4,0,0,0,0,0,0,0,0) }.ToJsonString()
                }, Encoding.UTF8);
                var lr = win.ReplayPanel.LoadSession(root, null, root);
                Assert.True(lr.Ok);
                var fr = win.ReplayPanel.ScrubTo(1.0);
                Assert.NotNull(fr);
                Assert.Contains("Sync<1ms=PASS", win.ReplayPanel.DisplayedSyncStatus);
                Assert.Contains("A1=0.200", win.ReplayPanel.DisplayedJointReadout);

                // Verify viewport sync executes cleanly in headless mode using a minimal block-YAML 6-DOF model
                string yamlPath = Path.Combine(root, "replay_6dof.yaml");
                File.WriteAllText(yamlPath,
                    "name: replay_6dof\n" +
                    "kinematics:\n" +
                    "  convention: standard_dh\n" +
                    "  tcp_xyz_mm: [0, 0, 100]\n" +
                    "  tcp_rpy_deg: [0, 0, 0]\n" +
                    "  joints:\n" +
                    "    - name: j1\n      revolute: true\n      dh:\n        a_mm: 0\n        alpha_deg: -90\n        d_mm: 300\n        theta_offset_deg: 0\n        sign: 1\n" +
                    "    - name: j2\n      revolute: true\n      dh:\n        a_mm: 400\n        alpha_deg: 0\n        d_mm: 0\n        theta_offset_deg: -90\n        sign: 1\n" +
                    "    - name: j3\n      revolute: true\n      dh:\n        a_mm: 0\n        alpha_deg: 90\n        d_mm: 0\n        theta_offset_deg: 0\n        sign: 1\n" +
                    "    - name: j4\n      revolute: true\n      dh:\n        a_mm: 0\n        alpha_deg: -90\n        d_mm: 400\n        theta_offset_deg: 0\n        sign: 1\n" +
                    "    - name: j5\n      revolute: true\n      dh:\n        a_mm: 0\n        alpha_deg: 90\n        d_mm: 0\n        theta_offset_deg: 0\n        sign: 1\n" +
                    "    - name: j6\n      revolute: true\n      dh:\n        a_mm: 0\n        alpha_deg: 0\n        d_mm: 80\n        theta_offset_deg: 0\n        sign: 1\n", Encoding.UTF8);
                var kin = RobotPackageAndMeshLoader.LoadRobotYaml(root, "replay_6dof.yaml");
                Assert.True(SessionReplayEngine.SyncFrameToViewport(fr!, kin, new Scene3DFrameBuilder(), win.Viewport));
                Assert.True(win.Viewport.RenderedNodeCount >= 6);
            }
            finally { try { Directory.Delete(root, recursive: true); } catch { } }
        }
        finally { win.Close(); }
    }
}
