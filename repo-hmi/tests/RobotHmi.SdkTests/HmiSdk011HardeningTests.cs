using System.Buffers.Binary;
using System.Diagnostics;
using System.Numerics;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.SdkTests;

internal static class HmiSdk011HardeningTests
{
    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    { if (!cond) throw new InvalidOperationException("SDK-011 TEST FAILED: " + msg); }

    private static void CheckThrows<TEx>(Action action, string label) where TEx : Exception
    {
        try { action(); } catch (TEx) { return; }
        throw new InvalidOperationException($"SDK-011 TEST FAILED: Expected {typeof(TEx).Name} for {label}");
    }

    public static void RunAll()
    {
        var cases = new (string Name, Action Fn)[]
        {
            (nameof(TestB23Debt01_MockServerMotionGatesArcAndInterruptReset), TestB23Debt01_MockServerMotionGatesArcAndInterruptReset),
            (nameof(TestB23Debt01_MockServerVolatileAndStartStopWorkers), TestB23Debt01_MockServerVolatileAndStartStopWorkers),
            (nameof(TestB23Debt01_Scene3DExtremeFloatBounds), TestB23Debt01_Scene3DExtremeFloatBounds),
            (nameof(TestB25Debt01_Wave8AndLogbookLongMessageCaps), TestB25Debt01_Wave8AndLogbookLongMessageCaps),
            (nameof(TestB25Debt02_NonBlockingDisconnectDuringInFlightRpcAndSub), TestB25Debt02_NonBlockingDisconnectDuringInFlightRpcAndSub),
            (nameof(TestB25Debt02_TimeoutConfigurationAndAbi010Parity), TestB25Debt02_TimeoutConfigurationAndAbi010Parity)
        };
        var failures = new List<string>();
        foreach (var (name, fn) in cases)
        {
            try { fn(); }
            catch (Exception ex) { failures.Add($"{name}: {ex.Message}"); }
        }
        if (failures.Count > 0)
            throw new InvalidOperationException($"SDK-011 FAILED ({failures.Count}/{cases.Length}):\n - " + string.Join("\n - ", failures));
        Console.WriteLine($"[HMI-SDK-011] Hardening tests PASSED ({cases.Length}/{cases.Length})");
    }

    private static void TestB23Debt01_MockServerMotionGatesArcAndInterruptReset()
    {
        using var tr = new InMemoryMockTransport();
        using var cli = new ZmtpIpcV11Client(tr, staleTimeoutMs: 500);
        Check(cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);

        // Prepare live burst weld + BSTEP preconditions
        Check(cli.CreateProgram("p011", "P011", SourceDialectKind.KrlSrc, "DEF MAIN()\nEND\n") is { ProgramId: "p011" });
        Check(cli.SelectProgramBco("p011", bcoConfirmed: true) is { BcoComplete: true, OrchestratorState: "READY" });
        Check(cli.SetOperatingMode(CellOperatingMode.Auto));
        Check(cli.SendRaw("START_JOB") is { Type: "JOB_STARTED", IsOk: true });
        Check(cli.PollTelemetrySnapshot().BurstWeldState is { ArcCmd: true, ArcOn: true }, "Live weld must start with arc_cmd=true, arc_on=true");

        // B23-DEBT-01 #1: Every fault scenario must clear _arcCmd/_arcOn & lock power source off;
        // START_HOMING and STEP_BACKWARD_HOLD_LEASE must be blocked by ALL IsMotionBlocked() faults.
        foreach (var sc in new[] { MockFaultScenario.ZoneViolation, MockFaultScenario.BeadReject, MockFaultScenario.AutExtSafeStop, MockFaultScenario.EstopActive, MockFaultScenario.DriveFault })
        {
            tr.Faults.Clear();
            Check(cli.SetOperatingMode(CellOperatingMode.ManualT1));
            Check(cli.SelectProgramBco("p011", bcoConfirmed: true) is { BcoComplete: true });
            Check(cli.SetOperatingMode(CellOperatingMode.Auto));
            Check(cli.SendRaw("START_JOB") is { Type: "JOB_STARTED", IsOk: true });
            Check(cli.PollTelemetrySnapshot().BurstWeldState is { ArcCmd: true, ArcOn: true });

            tr.Faults.Inject(sc);
            var stEnv = cli.SendRaw("GET_STATUS");
            var bSt = IpcCodec.TryReadBurstStatusExtension(stEnv.Payload);
            var wEnv = cli.SendRaw("GET_WELD_STATE");
            var bw = IpcCodec.TryReadBurstWeldState(wEnv.Payload);
            Check(bSt is { ArcEnableCmd: false, PowerSourceLockedOff: true }, $"ApplyFaultScenario({sc}) must clear arc_enable_cmd & lock power off");
            Check(bw is { ArcCmd: false, ArcOn: false }, $"ApplyFaultScenario({sc}) must clear weld arc_cmd & arc_on");

            // Switch to T1 to test START_HOMING and STEP_BACKWARD_HOLD_LEASE under the injected fault
            Check(cli.SetOperatingMode(CellOperatingMode.ManualT1));
            Check(cli.SendRaw("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }) is { IsOk: true });
            var hm = cli.SendRaw("START_HOMING");
            Check(!hm.IsOk && hm.ErrorCode == "FAULT_LATCHED", $"START_HOMING under {sc} must fail FAULT_LATCHED, got {hm.Type}:{hm.ErrorCode}");
            var bs = cli.SendRaw("STEP_BACKWARD_HOLD_LEASE", new JsonObject { ["lease_ms"] = 150, ["speed_mm_s"] = 50.0 });
            Check(!bs.IsOk && bs.ErrorCode == "FAULT_LATCHED", $"STEP_BACKWARD_HOLD_LEASE under {sc} must fail FAULT_LATCHED, got {bs.Type}:{bs.ErrorCode}");
        }

        // B23-DEBT-01 #1b: _weldIntAck & _overlapReady must reset across PAUSE / RESUME / START / STOP cycles
        tr.Faults.Clear();
        Check(cli.SetOperatingMode(CellOperatingMode.ManualT1));
        Check(cli.SelectProgramBco("p011", bcoConfirmed: true) is { BcoComplete: true });
        Check(cli.SetOperatingMode(CellOperatingMode.Auto));
        Check(cli.SendRaw("START_JOB") is { Type: "JOB_STARTED", IsOk: true });
        Check(cli.SendRaw("PAUSE_JOB") is { Type: "JOB_PAUSED", IsOk: true });
        Check(cli.SendRaw("RESUME_JOB") is { IsOk: false, ErrorCode: "MODE_FORBIDDEN" }, "1st resume without interrupt ack must fail");
        Check(cli.AckWeldInterrupt(true, prepareOverlapRestart: true) is { WeldInterruptAcked: true, SeamOverlapRestartReady: true });
        Check(cli.SendRaw("RESUME_JOB") is { Type: "JOB_RESUMED", IsOk: true });
        var afterResume = IpcCodec.TryReadBurstStatusExtension(cli.SendRaw("GET_STATUS").Payload);
        Check(afterResume is { WeldInterruptAcked: false, SeamOverlapRestartReady: false }, "RESUME_JOB must clear weld_interrupt_acked & seam_overlap_restart_ready");

        // 2nd PAUSE must require fresh ack; Stop2PathBrake & START_JOB also clear stale _weldIntAck/_overlapReady
        Check(cli.SendRaw("PAUSE_JOB") is { Type: "JOB_PAUSED", IsOk: true });
        Check(cli.SendRaw("RESUME_JOB") is { IsOk: false, ErrorCode: "MODE_FORBIDDEN" }, "2nd pause/resume without fresh ack must fail MODE_FORBIDDEN");
        Check(cli.AckWeldInterrupt(true, prepareOverlapRestart: true) is { WeldInterruptAcked: true, SeamOverlapRestartReady: true });
        tr.Faults.Inject(MockFaultScenario.Stop2PathBrake);
        var afterStop2 = IpcCodec.TryReadBurstStatusExtension(cli.SendRaw("GET_STATUS").Payload);
        Check(afterStop2 is { WeldInterruptAcked: false, SeamOverlapRestartReady: false, ArcEnableCmd: false }, "Stop2PathBrake must clear weld_interrupt_acked & seam_overlap_restart_ready");
        Check(cli.AckWeldInterrupt(true, prepareOverlapRestart: true) is { WeldInterruptAcked: true, SeamOverlapRestartReady: true });
        tr.Faults.Clear();
        Check(cli.SetOperatingMode(CellOperatingMode.ManualT1));
        Check(cli.SelectProgramBco("p011", bcoConfirmed: true) is { BcoComplete: true });
        Check(cli.AckWeldInterrupt(true, prepareOverlapRestart: true) is { WeldInterruptAcked: true, SeamOverlapRestartReady: true });
        Check(cli.SetOperatingMode(CellOperatingMode.Auto));
        Check(cli.SendRaw("START_JOB") is { Type: "JOB_STARTED", IsOk: true });
        var afterStart = IpcCodec.TryReadBurstStatusExtension(cli.SendRaw("GET_STATUS").Payload);
        Check(afterStart is { WeldInterruptAcked: false, SeamOverlapRestartReady: false }, "START_JOB must clear stale weld_interrupt_acked & seam_overlap_restart_ready");
        Check(cli.SendRaw("PAUSE_JOB") is { Type: "JOB_PAUSED", IsOk: true });
        Check(cli.AckWeldInterrupt(true, prepareOverlapRestart: true) is { WeldInterruptAcked: true, SeamOverlapRestartReady: true });
        Check(cli.SendRaw("STOP_JOB") is { Type: "JOB_STOPPED", IsOk: true });
        var afterStop = IpcCodec.TryReadBurstStatusExtension(cli.SendRaw("GET_STATUS").Payload);
        Check(afterStop is { WeldInterruptAcked: false, SeamOverlapRestartReady: false }, "STOP_JOB must clear weld_interrupt_acked & seam_overlap_restart_ready");

        // COMPILE_BURST_PROGRAM 1:1 C++ parity:
        // (a) Inline SKILL_FLOW_JSON & KRL_SRC (+ dat_source) override existing live catalog program_id without mutating catalog
        const string sfJson = "{\"schema\":\"skill-flow/1.0\",\"nodes\":[{\"id\":\"n1\",\"kind\":\"HOME\"}]}";
        string expectedSfSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(sfJson))).ToLowerInvariant();
        var sfComp = cli.CompileBurstProgram(new JsonObject { ["program_id"] = "inline_sf_011", ["dialect"] = "SKILL_FLOW_JSON", ["skill_flow_json"] = sfJson });
        Check(sfComp is not null && sfComp.SourceSha256 == expectedSfSha, $"Inline SKILL_FLOW_JSON SHA mismatch: got {sfComp?.SourceSha256} expected {expectedSfSha}");

        string origCatSha = cli.GetProgramSource("p011")!.Record.SourceSha256;
        const string krlInlineSrc = "DEF EDITED_LOCAL()\nEND\n";
        const string krlInlineDat = "DEFDAT EDITED_LOCAL\nENDDAT\n";
        string expectedKrlSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(krlInlineDat + "\n---\n" + krlInlineSrc))).ToLowerInvariant();
        var overrideKrl = cli.CompileBurstProgram(new JsonObject { ["program_id"] = "p011", ["src_source"] = krlInlineSrc, ["dat_source"] = krlInlineDat });
        Check(overrideKrl is not null && overrideKrl.SourceSha256 == expectedKrlSha && overrideKrl.SourceSha256 != origCatSha,
            $"Inline KRL override on existing program_id must use dat+---\\n+src SHA: got {overrideKrl?.SourceSha256} expected {expectedKrlSha}");
        var overrideSf = cli.CompileBurstProgram(new JsonObject { ["program_id"] = "p011", ["skill_flow_json"] = sfJson });
        Check(overrideSf is not null && overrideSf.SourceSha256 == expectedSfSha, "Inline skill_flow_json override on existing program_id must hash skill_flow_json");
        Check(cli.GetProgramSource("p011")!.Record.SourceSha256 == origCatSha, "Inline compile must not mutate stored catalog record");

        // (b) Catalog-only compile on missing or deleted program_id must fail-closed INVALID_PAYLOAD (NOT_FOUND)
        Check(cli.SendRaw("COMPILE_BURST_PROGRAM", new JsonObject { ["program_id"] = "does_not_exist" }) is { IsOk: false, ErrorCode: "INVALID_PAYLOAD" });
        Check(cli.DeleteProgram("p011", 1UL) is { Deleted: true });
        Check(cli.SendRaw("COMPILE_BURST_PROGRAM", new JsonObject { ["program_id"] = "p011" }) is { IsOk: false, ErrorCode: "INVALID_PAYLOAD" });

        // (c) Inline compile reusing deleted program_id computes fresh KRL SHA (dat="" + "\n---\n" + src) without leaking deleted SHA
        const string newSrc = "DEF NEW_INLINE()\nEND\n";
        string expectedNewSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("\n---\n" + newSrc))).ToLowerInvariant();
        var delReuseComp = cli.CompileBurstProgram(new JsonObject { ["program_id"] = "p011", ["src_source"] = newSrc });
        Check(delReuseComp is not null && delReuseComp.SourceSha256 == expectedNewSha, $"Deleted program SHA leaked on inline compile: got {delReuseComp?.SourceSha256} expected {expectedNewSha}");
        Check(cli.SendRaw("COMPILE_BURST_PROGRAM", new JsonObject { ["program_id"] = "bad_d", ["dialect"] = "PYTHON", ["src_source"] = "pass" }) is { IsOk: false, ErrorCode: "INVALID_PAYLOAD" });
    }

    private static void TestB23Debt01_MockServerVolatileAndStartStopWorkers()
    {
        // B23-DEBT-01 #3: InMemoryMockTransport._schemaVersion must be volatile
        var f = typeof(InMemoryMockTransport).GetField("_schemaVersion", BindingFlags.Instance | BindingFlags.NonPublic);
        Check(f is not null, "InMemoryMockTransport._schemaVersion field missing");
        bool isVol = f!.GetRequiredCustomModifiers().Contains(typeof(IsVolatile));
        Check(isVol, "InMemoryMockTransport._schemaVersion must have volatile modifier");

        // B23-DEBT-01 #2: ZmtpMockServer rapid Start/Stop + zero leaked workers after short-lived client disconnects
        for (int i = 0; i < 15; i++)
        {
            using var s = new ZmtpMockServer();
            s.Start();
            s.Stop();
        }
        using var srv = new ZmtpMockServer();
        srv.Start();
        for (int i = 0; i < 20; i++)
        {
            using var c = new ZmtpIpcV11Client(staleTimeoutMs: 500);
            Check(c.Connect(srv.RepEndpoint, srv.PubEndpoint, 2000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
            Check(c.SendRaw("PING") is { Type: "PONG", IsOk: true });
            c.Disconnect();
        }
        // Wait briefly for server worker loops to observe EOF and remove themselves
        var workersField = typeof(ZmtpMockServer).GetField("_workers", BindingFlags.Instance | BindingFlags.NonPublic);
        var syncField = typeof(ZmtpMockServer).GetField("_clientsSync", BindingFlags.Instance | BindingFlags.NonPublic);
        Check(workersField is not null && syncField is not null);
        int remaining = -1;
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 1500)
        {
            lock (syncField!.GetValue(srv)!)
                remaining = ((HashSet<Task>)workersField!.GetValue(srv)!).Count;
            if (remaining == 0) break;
            Thread.Sleep(20);
        }
        Check(remaining == 0, $"ZmtpMockServer leaked {remaining} finished worker tasks in _workers");
    }

    private static void TestB23Debt01_Scene3DExtremeFloatBounds()
    {
        // B23-DEBT-01 #4a: BuildWorkspaceZoneObb overflow on min=-1e308, max=+1e308 must fail-closed (InvalidDataException)
        CheckThrows<InvalidDataException>(
            () => SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero,
                new Vec3d(-1e308, -1e308, -1e308), new Vec3d(1e308, 1e308, 1e308)),
            "BuildWorkspaceZoneObb ±1e308 half-extent overflow");
        CheckThrows<InvalidDataException>(
            () => SceneObbParser.BuildWorkspaceZoneObb(2, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero,
                new Vec3d(1e308, 0, 0), new Vec3d(1.5e308, 10, 10)),
            "BuildWorkspaceZoneObb +1e308 center overflow");
        CheckThrows<InvalidDataException>(
            () => SceneObbParser.BuildWorkspaceZoneObb(0, "DISABLED", Vec3d.Zero, Vec3d.Zero,
                new Vec3d(-1e308, 0, 0), new Vec3d(1e308, 10, 10)),
            "BuildWorkspaceZoneObb DISABLED ±1e308 half overflow");
        CheckThrows<InvalidDataException>(
            () => SceneObbParser.BuildWorkspaceZoneObb(0, "DISABLED", Vec3d.Zero, Vec3d.Zero,
                new Vec3d(10, 0, 0), new Vec3d(5, 10, 10)),
            "BuildWorkspaceZoneObb DISABLED min > max");
        CheckThrows<InvalidDataException>(
            () => SceneObbParser.BuildWorkspaceZoneObb(3, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero,
                new Vec3d(double.NaN, 0, 0), new Vec3d(10, 10, 10)),
            "BuildWorkspaceZoneObb NaN min");
        CheckThrows<InvalidDataException>(
            () => SceneObbParser.BuildWorkspaceZoneObb(4, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero,
                new Vec3d(0, 0, 0), new Vec3d(double.PositiveInfinity, 10, 10)),
            "BuildWorkspaceZoneObb Inf max");

        // B23-DEBT-01 #4b: SafeFaceNormal with huge/negative/MaxValue/NaN/degenerate normals & vertices
        byte[] stlBigNormal = BuildSingleTriBinaryStl(new Vector3(3e19f, 0f, 0f), Vector3.Zero, new Vector3(10f, 0f, 0f), new Vector3(0f, 10f, 0f));
        var m1 = RobotPackageAndMeshLoader.ParseStl(stlBigNormal, "big_n");
        Check(m1.Normals.Length == 3 && float.IsFinite(m1.Normals[0].X) && MathF.Abs(m1.Normals[0].Length() - 1f) < 1e-4f && MathF.Abs(m1.Normals[0].X - 1f) < 1e-4f,
            $"Huge face normal produced invalid normal: {m1.Normals[0]}");

        byte[] stlNegMaxNormal = BuildSingleTriBinaryStl(new Vector3(-float.MaxValue, 0f, 0f), Vector3.Zero, new Vector3(10f, 0f, 0f), new Vector3(0f, 10f, 0f));
        var mNeg = RobotPackageAndMeshLoader.ParseStl(stlNegMaxNormal, "neg_max_n");
        Check(MathF.Abs(mNeg.Normals[0].Length() - 1f) < 1e-4f && MathF.Abs(mNeg.Normals[0].X + 1f) < 1e-4f, $"Negative MaxValue normal failed: {mNeg.Normals[0]}");

        byte[] stlBigVerts = BuildSingleTriBinaryStl(Vector3.Zero, Vector3.Zero, new Vector3(3e19f, 0f, 0f), new Vector3(0f, 3e19f, 0f));
        var m2 = RobotPackageAndMeshLoader.ParseStl(stlBigVerts, "big_v");
        Check(m2.Normals.Length == 3 && float.IsFinite(m2.Normals[0].Z) && MathF.Abs(m2.Normals[0].Length() - 1f) < 1e-4f && MathF.Abs(m2.Normals[0].Z - 1f) < 1e-4f,
            $"Huge vertices cross normal produced invalid normal: {m2.Normals[0]}");

        byte[] stlNanNormal = BuildSingleTriBinaryStl(new Vector3(float.NaN, 0f, 0f), Vector3.Zero, new Vector3(0f, 10f, 0f), new Vector3(0f, 0f, 10f));
        var mNan = RobotPackageAndMeshLoader.ParseStl(stlNanNormal, "nan_n");
        Check(MathF.Abs(mNan.Normals[0].Length() - 1f) < 1e-4f && MathF.Abs(mNan.Normals[0].X - 1f) < 1e-4f, $"NaN normal must fall back to cross product: {mNan.Normals[0]}");

        byte[] stlDegen = BuildSingleTriBinaryStl(new Vector3(1e-7f, 0f, 0f), Vector3.Zero, new Vector3(1e-4f, 0f, 0f), new Vector3(0f, 1e-4f, 0f));
        var mDeg = RobotPackageAndMeshLoader.ParseStl(stlDegen, "degen");
        Check(mDeg.Normals[0] == Vector3.UnitZ, $"Sub-threshold normal + tiny triangle must fall back to UnitZ, got {mDeg.Normals[0]}");
    }

    private static void TestB25Debt01_Wave8AndLogbookLongMessageCaps()
    {
        var baseW8 = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"perception_configured\":true,\"perception_online\":true,\"logbook_corrupt\":false,\"logbook_size\":3,\"logbook_protected_count\":1,\"logbook_evicted_count\":0,\"logbook_overrun_rejected_count\":0,\"logbook_filter_mask\":262143,\"logbook_revision\":2,\"last_logbook_code\":\"KSS01\",\"last_logbook_message\":\"Ready\",\"submit_state\":\"RUNNING\",\"submit_rule_count\":2,\"rob_stop_latched\":false,\"latched_stop_mode\":\"NONE\",\"submit_has_conflict\":false,\"submit_conflict_mask64\":0,\"submit_out_values_mask64\":2,\"submit_cycle_count\":10,\"cia402_armed\":true,\"cia402_state\":\"OPERATION_ENABLED\",\"cia402_statusword\":55,\"cia402_controlword\":15,\"cia402_operation_enabled\":true,\"cia402_fault_latched\":false,\"host_os\":\"windows\",\"preempt_rt_detected\":false,\"hard_rt_qualified\":false,\"timing_tier_passed\":true,\"rt_qual_failure_mask\":1,\"rt_total_cycles\":250,\"rt_p99_jitter_ns\":18000,\"rt_max_jitter_ns\":42000,\"has_bead_proposal\":false,\"bead_review_status\":\"none\",\"bead_reject_latched\":false,\"bead_proposal_id\":\"\",\"bead_seam_id\":\"\",\"bead_workpiece_frame_id\":\"\",\"bead_quality_class\":\"NONE\",\"bead_rework_permitted\":false,\"bead_defect_reason\":\"NONE\",\"bead_travel_trim_ratio\":0.0,\"bead_wire_trim_ratio\":0.0,\"bead_confidence\":0.0,\"active_skill_id\":\"\",\"active_skill_kind\":\"MACHINE_TEND_PICK_PLACE\",\"skill_lifecycle_state\":\"IDLE\",\"skill_arc_enabled\":false,\"skill_trim_clamped\":false,\"skill_total_steps\":0,\"skill_max_tcp_speed_mm_s\":0.0}")!.AsObject();
        string msg251 = new('A', 251);
        string msg1024 = new('B', 1024);
        string msg1025 = new('C', 1025);

        JsonObject WithMsg(string m) { var c = (JsonObject)baseW8.DeepClone(); c["last_logbook_message"] = m; return c; }
        Check(IpcCodec.TryReadWave8CellOpsState(WithMsg(msg251)) is { LastLogbookMessage.Length: 251 }, "Wave8 must accept 251-char printable last_logbook_message");
        Check(IpcCodec.TryReadWave8CellOpsState(WithMsg(msg1024)) is { LastLogbookMessage.Length: 1024 }, "Wave8 must accept 1024-char printable last_logbook_message");
        Check(IpcCodec.TryReadWave8CellOpsState(WithMsg(msg1025)) is null, "Wave8 must reject 1025-char last_logbook_message");
        Check(IpcCodec.TryReadWave8CellOpsState(WithMsg(new string('A', 250) + "\n")) is null, "Wave8 must reject control char in long last_logbook_message");
        Check(IpcCodec.TryReadWave8CellOpsState(WithMsg(new string('A', 250) + "\x7F")) is null, "Wave8 must reject DEL in long last_logbook_message");

        // Logbook entries parity: accept 251..1024 printable, reject empty / 1025 / control char
        static JsonObject MakeLb(string m) => new()
        {
            ["ok"] = true, ["total_size"] = 1, ["protected_count"] = 1, ["filter_mask"] = 262143,
            ["entries"] = new JsonArray(new JsonObject
            {
                ["seq"] = 1UL, ["epoch_ms"] = 1000L, ["kss_timestamp"] = "2026-12-09 10:00:00'000",
                ["type"] = "NOTIFICATION", ["user_class"] = "USER", ["code"] = "AUT01",
                ["module_name"] = "AUTONOMY", ["message"] = m, ["safety_protected"] = true
            })
        };
        Check(IpcCodec.TryReadLogbookEntries(MakeLb(msg251)) is [{ Message.Length: 251 }], "LogbookEntry must accept 251-char message");
        Check(IpcCodec.TryReadLogbookEntries(MakeLb(msg1024)) is [{ Message.Length: 1024 }], "LogbookEntry must accept 1024-char message");
        Check(IpcCodec.TryReadLogbookEntries(MakeLb(msg1025)) is null, "LogbookEntry must reject 1025-char message");
        Check(IpcCodec.TryReadLogbookEntries(MakeLb("")) is null, "LogbookEntry must reject empty message");
        Check(IpcCodec.TryReadLogbookEntries(MakeLb("bad\x01")) is null, "LogbookEntry must reject control char");
    }

    private static void TestB25Debt02_NonBlockingDisconnectDuringInFlightRpcAndSub()
    {
        using var srv = new ZmtpMockServer();
        srv.Start();

        // 1) ZmtpReqClient.Disconnect() must NOT block on _sync while a 3000ms RPC is in flight
        using (var req = new ZmtpReqClient())
        {
            req.Connect(srv.RepEndpoint, 2000);
            srv.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 3000);
            var inFlightStarted = new ManualResetEventSlim(false);
            var rpcTask = Task.Run(() =>
            {
                inFlightStarted.Set();
                try { _ = req.Request("GET_STATUS", "hang-req-1", null, timeoutMs: 4000); return false; }
                catch { return true; }
            });
            Check(inFlightStarted.Wait(1000));
            Thread.Sleep(100); // ensure Thread A is blocked inside ns.Read holding _ioSync
            var swDisc = Stopwatch.StartNew();
            req.Disconnect();
            swDisc.Stop();
            Check(swDisc.ElapsedMilliseconds < 150, $"ZmtpReqClient.Disconnect() blocked for {swDisc.ElapsedMilliseconds}ms during in-flight RPC");
            Check(!req.IsConnected, "ZmtpReqClient must report IsConnected==false immediately after Disconnect()");
            Check(rpcTask.Wait(500) && rpcTask.Result, "In-flight RPC must abort promptly after Disconnect()");
        }
        srv.Faults.Clear();

        // 2) ZmtpSubClient.Disconnect() must NOT block while TryReceive(timeoutMs: 3000) is waiting
        using (var sub = new ZmtpSubClient())
        {
            sub.Connect(srv.PubEndpoint, 2000);
            var subStarted = new ManualResetEventSlim(false);
            var subTask = Task.Run(() =>
            {
                subStarted.Set();
                return sub.TryReceive(out _, timeoutMs: 3000);
            });
            Check(subStarted.Wait(1000));
            Thread.Sleep(80);
            var swSub = Stopwatch.StartNew();
            sub.Disconnect();
            swSub.Stop();
            Check(swSub.ElapsedMilliseconds < 150, $"ZmtpSubClient.Disconnect() blocked for {swSub.ElapsedMilliseconds}ms during TryReceive");
            Check(!sub.IsConnected, "ZmtpSubClient must report IsConnected==false immediately after Disconnect()");
            Check(subTask.Wait(500) && !subTask.Result, "In-flight TryReceive must return false promptly after Disconnect()");
        }

        // 3) ZmtpIpcV11Client.Disconnect() end-to-end non-blocking under slow RPC
        using (var cli = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            Check(cli.Connect(srv.RepEndpoint, srv.PubEndpoint, 2000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
            srv.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 3000);
            var started = new ManualResetEventSlim(false);
            var t = Task.Run(() =>
            {
                started.Set();
                try { _ = cli.SendRaw("GET_STATUS", null, timeoutMs: 4000); return false; }
                catch { return true; }
            });
            Check(started.Wait(1000));
            Thread.Sleep(100);
            var swCli = Stopwatch.StartNew();
            cli.Disconnect();
            swCli.Stop();
            Check(swCli.ElapsedMilliseconds < 150, $"ZmtpIpcV11Client.Disconnect() blocked for {swCli.ElapsedMilliseconds}ms");
            Check(!cli.IsConnected && cli.Freshness == ConnectionFreshnessState.Disconnected);
            Check(t.Wait(500) && t.Result, "ZmtpIpcV11Client in-flight SendRaw must abort promptly after Disconnect()");
        }

        // 4) Disconnect() during stalled ZMTP handshake must abort Connect() promptly (< 150ms) with 0 zombie connection
        using (var silentListener = new System.Net.Sockets.TcpListener(System.Net.IPAddress.Loopback, 0))
        {
            silentListener.Start();
            int silentPort = ((System.Net.IPEndPoint)silentListener.LocalEndpoint).Port;
            var acceptTask = silentListener.AcceptTcpClientAsync();
            using var reqH = new ZmtpReqClient();
            var connTask = Task.Run(() =>
            {
                try { reqH.Connect($"tcp://127.0.0.1:{silentPort}", timeoutMs: 3000); return false; }
                catch { return true; }
            });
            using var peer = acceptTask.Wait(1000) ? acceptTask.Result : throw new InvalidOperationException("Silent listener failed to accept");
            Thread.Sleep(60);
            var swH = Stopwatch.StartNew();
            reqH.Disconnect();
            swH.Stop();
            Check(swH.ElapsedMilliseconds < 150, $"Disconnect() during stalled handshake blocked {swH.ElapsedMilliseconds}ms");
            Check(connTask.Wait(500) && connTask.Result && !reqH.IsConnected, "Stalled Connect() must abort promptly and stay disconnected");
        }

        // 5) Reconnect race guard: unwinding catch in old SendRaw must NOT disconnect a freshly reconnected session
        using (var slowBarrier = new ManualResetEventSlim(false))
        using (var releaseOld = new ManualResetEventSlim(false))
        {
            using var baseTr = new InMemoryMockTransport();
            bool blockNext = true;
            using var raceTr = new ReconnectRaceTransport(baseTr, () =>
            {
                if (!blockNext) return false;
                blockNext = false;
                slowBarrier.Set();
                releaseOld.Wait(2000);
                return true;
            });
            using var cliRace = new ZmtpIpcV11Client(raceTr, staleTimeoutMs: 500);
            Check(cliRace.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
            var oldCall = Task.Run(() => { try { _ = cliRace.SendRaw("PING"); return false; } catch (IOException) { return true; } });
            Check(slowBarrier.Wait(1000), "Old SendRaw did not enter transport");
            cliRace.Disconnect();
            Check(cliRace.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);
            releaseOld.Set();
            Check(oldCall.Wait(1000) && oldCall.Result, "Old SendRaw must unwind with IOException");
            Check(cliRace.IsConnected && cliRace.SendRaw("PING") is { Type: "PONG", IsOk: true }, "Unwinding old SendRaw catch must NOT disconnect new session");
        }
    }

    private sealed class ReconnectRaceTransport(InMemoryMockTransport inner, Func<bool> shouldThrow) : ISchemaNegotiableIpcTransport
    {
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int tmo = 2000) => inner.Connect(rep, pub, tmo);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? env, int tmo = 0) => inner.TryPollEvent(out env, tmo);
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl = null, int tmo = 1500)
            => type == "PING" && shouldThrow() ? throw new IOException("old_session_aborted") : inner.SendRequest(type, cid, pl, tmo);
        public void Dispose() => inner.Dispose();
    }

    private sealed class TimeoutRecordingTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        public readonly List<(string Type, int TimeoutMs)> Recorded = [];
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int tmo = 2000) => inner.Connect(rep, pub, tmo);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? env, int tmo = 0) => inner.TryPollEvent(out env, tmo);
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl = null, int tmo = 1500)
        { Recorded.Add((type, tmo)); return inner.SendRequest(type, cid, pl, tmo); }
        public void Dispose() => inner.Dispose();
    }

    private static void TestB25Debt02_TimeoutConfigurationAndAbi010Parity()
    {
        using var inner = new InMemoryMockTransport();
        using var rec = new TimeoutRecordingTransport(inner);
        using var cli = new ZmtpIpcV11Client(rec, staleTimeoutMs: 500);
        Check(cli.DefaultRequestTimeoutMs == 1500, "DefaultRequestTimeoutMs must default to 1500");
        CheckThrows<ArgumentOutOfRangeException>(() => cli.DefaultRequestTimeoutMs = 0, "DefaultRequestTimeoutMs=0");
        CheckThrows<ArgumentOutOfRangeException>(() => cli.DefaultRequestTimeoutMs = -10, "DefaultRequestTimeoutMs=-10");
        Check(cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11).NegotiatedVersion == IpcCodec.SchemaV11);

        // Configure custom default timeout and verify all typed wrappers honor it
        cli.DefaultRequestTimeoutMs = 375;
        rec.Recorded.Clear();
        Check(cli.GetBackwardTraceState() is not null);
        Check(cli.ListPrograms() is not null);
        Check(cli.SetOperatingMode(CellOperatingMode.Auto));
        Check(cli.SetOperatingMode(CellOperatingMode.ManualT1));
        Check(cli.SendJogStop());
        Check(cli.SendRaw("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }, 222).IsOk);
        Check(cli.StepBackwardHoldLease(150, 50.0) is not null);
        Check(rec.Recorded.Any(r => r == ("GET_BACKWARD_TRACE_STATE", 375)), "GetBackwardTraceState() must use DefaultRequestTimeoutMs");
        Check(rec.Recorded.Any(r => r == ("PROGRAM_CATALOG_LIST", 375)), "ListPrograms() must use DefaultRequestTimeoutMs");
        Check(rec.Recorded.Any(r => r == ("SET_OPERATION_MODE", 375)), "SetOperatingMode() must use DefaultRequestTimeoutMs");
        Check(rec.Recorded.Any(r => r == ("JOG_STOP", 375)), "SendJogStop() must use DefaultRequestTimeoutMs");
        Check(rec.Recorded.Any(r => r == ("STEP_BACKWARD_HOLD_LEASE", 375)), "StepBackwardHoldLease() must use DefaultRequestTimeoutMs");

        // Explicit per-call timeoutMs overloads override DefaultRequestTimeoutMs and reject <= 0
        rec.Recorded.Clear();
        Check(cli.GetBackwardTraceState(180) is not null);
        Check(cli.StepBackwardHoldLease(150, 50.0, 190) is not null);
        Check(cli.SetOperatingMode(CellOperatingMode.ManualT1, 210));
        Check(cli.SendJogStop(140));
        Check(rec.Recorded.SequenceEqual([("GET_BACKWARD_TRACE_STATE", 180), ("STEP_BACKWARD_HOLD_LEASE", 190), ("SET_OPERATION_MODE", 210), ("JOG_STOP", 140)]),
            "Explicit timeoutMs overloads must forward exact timeoutMs");
        CheckThrows<ArgumentOutOfRangeException>(() => cli.GetBackwardTraceState(0), "GetBackwardTraceState(0)");
        CheckThrows<ArgumentOutOfRangeException>(() => cli.StepBackwardHoldLease(150, 50.0, 0), "StepBackwardHoldLease(..., 0)");
        CheckThrows<ArgumentOutOfRangeException>(() => cli.SetOperatingMode(CellOperatingMode.ManualT1, -1), "SetOperatingMode(..., -1)");
        CheckThrows<ArgumentOutOfRangeException>(() => cli.SendJogStop(0), "SendJogStop(0)");

        // 0.1.0 Binary ABI compatibility: verify exact 0.1.0 method signatures remain intact on ZmtpIpcV11Client
        var t = typeof(ZmtpIpcV11Client);
        Check(t.GetMethod(nameof(ZmtpIpcV11Client.GetBackwardTraceState), Type.EmptyTypes) is not null, "0.1.0 ABI GetBackwardTraceState() preserved");
        Check(t.GetMethod(nameof(ZmtpIpcV11Client.StepBackwardHoldLease), [typeof(uint), typeof(double)]) is not null, "0.1.0 ABI StepBackwardHoldLease(uint, double) preserved");
        Check(t.GetMethod(nameof(ZmtpIpcV11Client.SetOperatingMode), [typeof(CellOperatingMode)]) is not null, "0.1.0 ABI SetOperatingMode(CellOperatingMode) preserved");
        Check(t.GetMethod(nameof(ZmtpIpcV11Client.SendJogStop), Type.EmptyTypes) is not null, "0.1.0 ABI SendJogStop() preserved");
        Check(t.GetMethod(nameof(ZmtpIpcV11Client.SendRaw), [typeof(string), typeof(JsonObject), typeof(int)]) is not null, "0.1.0 ABI SendRaw preserved");
        Check(t.GetMethod(nameof(ZmtpIpcV11Client.PollTelemetrySnapshot), [typeof(int), typeof(bool)]) is not null, "0.1.0 ABI PollTelemetrySnapshot preserved");
    }

    private static byte[] BuildSingleTriBinaryStl(Vector3 normal, Vector3 v0, Vector3 v1, Vector3 v2)
    {
        var buf = new byte[84 + 50];
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), 1u);
        static void WriteVec(Span<byte> s, int off, Vector3 v)
        {
            BinaryPrimitives.WriteSingleLittleEndian(s.Slice(off, 4), v.X);
            BinaryPrimitives.WriteSingleLittleEndian(s.Slice(off + 4, 4), v.Y);
            BinaryPrimitives.WriteSingleLittleEndian(s.Slice(off + 8, 4), v.Z);
        }
        WriteVec(buf, 84, normal);
        WriteVec(buf, 84 + 12, v0);
        WriteVec(buf, 84 + 24, v1);
        WriteVec(buf, 84 + 36, v2);
        return buf;
    }
}
