using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.SdkTests;

internal static class ProtocolV11Tests
{
    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    { if (!cond) throw new InvalidOperationException("SDK TEST FAILED: " + msg); }

    public static void RunAll()
    {
        TestEnumsSchemaAndSpanCodec();
        TestEpochSeqGuardFailClosed();
        TestAll31CommandsCodecPositiveAndNegative();
        TestBurstStatusAndBurstWeldStateAndPubEvt();
        TestHelloFallbackAndClientFailClosedOnMockTransport();
        TestRound2ProtocolRegressions();
        TestLiveDaemonV11WireParityIfConfigured();
        Console.WriteLine("[B23-U1] Protocol v1.1 tests PASSED");
    }

    private sealed class StubTransport(Func<string, JsonObject?, IpcEnvelopeDto> handler) : IHmiIpcTransport
    {
        public bool IsConnected { get; set; }
        public void Connect(string rep, string pub, int tmo = 2000) => IsConnected = true;
        public void Disconnect() => IsConnected = false;
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl = null, int tmo = 1500)
            => !IsConnected ? throw new IOException("disconnected") : handler(type, pl);
        public bool TryPollEvent(out IpcEnvelopeDto? env, int tmo = 0) { env = null; return false; }
        public void Dispose() => Disconnect();
    }

    private static void TestHelloFallbackAndClientFailClosedOnMockTransport()
    {
        // Legacy ipc/1.0 server returning UNSUPPORTED_COMMAND on HELLO falls back cleanly to ipc/1.0
        long now = 1000, wireTs = 100; ulong fbSeq = 10; bool corruptWeld = false;
        using var t10 = new StubTransport((type, _) => type switch
        {
            "HELLO" => new IpcEnvelopeDto("ipc/1.0", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND", ["detail"] = "HELLO" }),
            "GET_STATUS" => new IpcEnvelopeDto("ipc/1.0", "STATUS", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "EXT", ["job_state"] = "EMPTY" }),
            "GET_IO_STATE" => new IpcEnvelopeDto("ipc/1.0", "IO_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["estop_active"] = false, ["drive_fault_active"] = false, ["drive_running"] = false, ["last_feedback_seq"] = fbSeq, ["safety_verdict"] = 0, ["violation_code"] = 0 }),
            "GET_JOINT_POSITIONS" => new IpcEnvelopeDto("ipc/1.0", "JOINT_POSITIONS", "c", wireTs, new JsonObject { ["ok"] = true, ["q_rad"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0), ["tcp_id"] = "t", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(0, 0, 0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) }),
            "GET_WELD_STATE" => corruptWeld
                ? new IpcEnvelopeDto("ipc/1.0", "WELD_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["weld_state"] = "BOGUS" })
                : new IpcEnvelopeDto("ipc/1.0", "WELD_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["recipe_configured"] = true, ["recipe_id"] = "r1", ["weld_state"] = "ARC_ACTIVE", ["fault_code"] = "NONE", ["arc_cmd"] = true, ["arc_on"] = true, ["gas_valve_cmd"] = true, ["dry_run"] = false, ["orchestrator_owned"] = true, ["paused_in_seam"] = false, ["job_id"] = "j1", ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 5000.0, ["voltage_v"] = 20.0, ["current_a"] = 160.0, ["travel_speed_mm_s"] = 12.0 } }),
            _ => new IpcEnvelopeDto("ipc/1.0", "OK_ACK", "c", wireTs, new JsonObject { ["ok"] = true })
        });
        using var c = new ZmtpIpcV11Client(t10, staleTimeoutMs: 200, nowMs: () => now);
        var h = c.Connect("inmem://rep", "inmem://pub");
        Check(h.NegotiatedVersion == "ipc/1.0" && c.NegotiatedSchemaVersion == "ipc/1.0");
        var s1 = c.PollTelemetrySnapshot();
        Check(s1.Freshness == ConnectionFreshnessState.ConnectedFresh && s1.OperatingMode == CellOperatingMode.AutExt && s1.BurstWeldState is { OrchestratorOwned: true, ArcOn: true });
        // Feedback seq rollback -> fail closed StaleTelemetry
        fbSeq = 5; wireTs = 105;
        var sRb = c.PollTelemetrySnapshot();
        Check(sRb.Freshness == ConnectionFreshnessState.StaleTelemetry && sRb.Status is null);
        // Corrupt weld payload -> fail closed StaleTelemetry
        fbSeq = 12; wireTs = 110; corruptWeld = true;
        var sBadW = c.PollTelemetrySnapshot();
        Check(sBadW.Freshness == ConnectionFreshnessState.StaleTelemetry && sBadW.Status is null);
        // Stale timeout after >200ms
        corruptWeld = false; wireTs = 115;
        Check(c.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.ConnectedFresh);
        now += 250;
        Check(c.Freshness == ConnectionFreshnessState.StaleTelemetry);
        // Sudden disconnect -> Disconnected without throwing
        t10.IsConnected = false;
        Check(c.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.Disconnected);

        // Regression tests for B23 review findings (U1-1..U1-4):
        // 1) Injected transport Connect must reject unsupported preferredVersion "ipc/2.0"
        bool badVerThrew = false;
        try { c.Connect("inmem://rep", "inmem://pub", 1000, "ipc/2.0"); } catch (ArgumentException) { badVerThrew = true; }
        Check(badVerThrew, "Injected Connect must reject ipc/2.0");

        // 2) Corrupt JOINT_POSITIONS or corrupt active_span on configured cell must fail-closed (StaleTelemetry)
        bool corruptJp = false, corruptSpan = false;
        long pollStepMs = 0;
        using var tBad = new StubTransport((type, _) =>
        {
            now += pollStepMs;
            return type switch
            {
                "HELLO" => new IpcEnvelopeDto("ipc/1.1", "HELLO_ACK", "c", ++wireTs, new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1") }),
                "GET_STATUS" => corruptSpan
                    ? new IpcEnvelopeDto("ipc/1.1", "STATUS", "c", ++wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY", ["active_span"] = "corrupt" })
                    : new IpcEnvelopeDto("ipc/1.1", "STATUS", "c", ++wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY" }),
                "GET_IO_STATE" => new IpcEnvelopeDto("ipc/1.1", "IO_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["estop_active"] = false, ["drive_fault_active"] = false, ["drive_running"] = false, ["last_feedback_seq"] = ++fbSeq, ["safety_verdict"] = 0, ["violation_code"] = 0 }),
                "GET_JOINT_POSITIONS" => corruptJp
                    ? new IpcEnvelopeDto("ipc/1.1", "JOINT_POSITIONS", "c", wireTs, new JsonObject { ["ok"] = true, ["tcp_id"] = "t" })
                    : new IpcEnvelopeDto("ipc/1.1", "JOINT_POSITIONS", "c", wireTs, new JsonObject { ["ok"] = true, ["q_rad"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0), ["tcp_id"] = "t", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(0, 0, 0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) }),
                "GET_WELD_STATE" => new IpcEnvelopeDto("ipc/1.1", "WELD_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["recipe_configured"] = true, ["recipe_id"] = "r1", ["weld_state"] = "IDLE", ["fault_code"] = "NONE", ["arc_cmd"] = false, ["arc_on"] = false, ["gas_valve_cmd"] = false, ["dry_run"] = false, ["orchestrator_owned"] = true, ["paused_in_seam"] = false, ["job_id"] = "", ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 5000.0, ["voltage_v"] = 20.0, ["current_a"] = 160.0, ["travel_speed_mm_s"] = 12.0 } }),
                "SET_OPERATION_MODE" => new IpcEnvelopeDto("ipc/1.1", "OPERATION_MODE_CHANGED", "c", wireTs, new JsonObject { ["ok"] = true, ["operation_mode"] = "MANUAL_T1" }),
                _ => new IpcEnvelopeDto("ipc/1.1", "OK_ACK", "c", wireTs, new JsonObject { ["ok"] = true })
            };
        });
        using var cBad = new ZmtpIpcV11Client(tBad, staleTimeoutMs: 200, nowMs: () => now);
        // Server attempting illegal upgrade ipc/1.0 -> ipc/1.1 must throw fail-closed
        bool illegalUpgradeThrew = false;
        try { cBad.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV10); } catch (InvalidDataException) { illegalUpgradeThrew = true; }
        Check(illegalUpgradeThrew, "Illegal ipc/1.0 -> ipc/1.1 server upgrade must fail-closed");

        Check(cBad.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11).NegotiatedVersion == "ipc/1.1");
        corruptJp = true;
        Check(cBad.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.StaleTelemetry, "Corrupt JOINT_POSITIONS must fail-closed");
        corruptJp = false; corruptSpan = true;
        Check(cBad.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.StaleTelemetry, "Corrupt active_span must fail-closed");
        corruptSpan = false;
        // Poll RTT > staleTimeoutMs (4 calls * 80ms = 320ms > 200ms) must fail-closed StaleTelemetry
        pollStepMs = 80;
        Check(cBad.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.StaleTelemetry, "Poll RTT exceeding staleTimeoutMs must fail-closed");
        pollStepMs = 0;
        // SetOperatingMode must verify returned operation_mode matches requested mode
        Check(!cBad.SetOperatingMode(CellOperatingMode.Auto), "Mismatched operation_mode in reply must return false");

        // 3) Codec fail-closed checks: weave type/pattern mismatch, zero amplitude on non-NONE weave, unsafe program_id on BCO
        var wBadType = new JsonObject { ["ok"] = true, ["slot"] = 2, ["weave_id"] = "w1", ["weave_type"] = 1, ["pattern"] = "SINUSOIDAL", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 12.0, ["lateral_dir_base"] = new JsonArray(0.0, 1.0, 0.0), ["figure8_ratio"] = 0.5, ["saved_revision"] = 1UL, ["deleted"] = false };
        Check(IpcCodec.TryReadNabotWeaveSlot(wBadType) is null, "Weave type/pattern mismatch must fail-closed");
        var wZeroAmp = (JsonObject)wBadType.DeepClone(); wZeroAmp["weave_type"] = 2; wZeroAmp["amplitude_mm"] = 0.0;
        Check(IpcCodec.TryReadNabotWeaveSlot(wZeroAmp) is null, "Non-NONE weave with 0 amplitude must fail-closed");
        Check(IpcCodec.TryReadProgramBcoSelected(new JsonObject { ["ok"] = true, ["program_id"] = "../evil", ["bco_complete"] = true, ["orchestrator_state"] = "READY", ["active_span"] = new JsonObject { ["module_id"] = 0, ["line_no"] = 1, ["col_no"] = 1, ["dialect"] = "KRL_SRC", ["flags"] = 0, ["node_id"] = "" } }) is null, "Unsafe program_id in BCO must fail-closed");

        // 4) Round-2 regressions (BLOCKER-1 + MAJOR-2):
        // 4a) In-memory JsonValuePrimitive<uint/ushort/byte/short/sbyte/float/decimal> widening
        var spPrims = new JsonObject { ["module_id"] = (uint)2u, ["line_no"] = (uint)42u, ["col_no"] = (ushort)7, ["dialect"] = "KRL_SRC", ["flags"] = (byte)3, ["node_id"] = "n_prim" };
        Check(IpcCodec.TryReadSourceSpan(spPrims) is { ModuleId: 2u, LineNo: 42u, ColNo: 7, Flags: 3, NodeId: "n_prim" }, "SourceSpan uint/ushort/byte primitives must parse");
        var spNegShort = (JsonObject)spPrims.DeepClone(); spNegShort["col_no"] = (short)-1;
        Check(IpcCodec.TryReadSourceSpan(spNegShort) is null, "Negative short must fail-closed for ulong");
        var wFloatDec = new JsonObject { ["ok"] = true, ["slot"] = (byte)3, ["weave_id"] = "wf", ["weave_type"] = (ushort)2, ["pattern"] = "SINUSOIDAL", ["amplitude_mm"] = 1.5f, ["wavelength_mm"] = 12.5m, ["lateral_dir_base"] = new JsonArray(0f, 1m, (sbyte)0), ["figure8_ratio"] = 0.5f, ["saved_revision"] = (uint)4u, ["deleted"] = false };
        Check(IpcCodec.TryReadNabotWeaveSlot(wFloatDec) is { Slot: 3, SavedRevision: 4UL, AmplitudeMm: 1.5, WavelengthMm: 12.5 }, "Float/decimal/byte/ushort/uint primitives must parse");
        var gPrim = new TelemetryEpochSeqGuard();
        Check(gPrim.TryAccept(10, 1UL, new JsonObject { ["epoch"] = (uint)1u, ["seq"] = (ushort)5 }, out _, out _, out _), "EpochSeqGuard uint/ushort must parse");
        Check(!gPrim.TryAccept(11, 2UL, new JsonObject { ["epoch"] = (sbyte)-1 }, out _, out _, out _), "EpochSeqGuard negative sbyte must fail");

        // 4b) Illegal HELLO upgrades (ipc/1.1 -> ipc/1.9, negotiated > server_max, client_version mismatch)
        Check(IpcCodec.TryReadHelloAck(new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.9", ["server_max_version"] = "ipc/1.9", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.9") }) is null, "TryReadHelloAck must reject negotiated > client_version");
        Check(IpcCodec.TryReadHelloAck(new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.9", ["server_max_version"] = "ipc/1.1", ["client_version"] = "ipc/1.9", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.9") }) is null, "TryReadHelloAck must reject negotiated > server_max");
        using var tUpgrade19 = new StubTransport((type, _) => new IpcEnvelopeDto("ipc/1.9", "HELLO_ACK", "c", ++wireTs, new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.9", ["server_max_version"] = "ipc/1.9", ["client_version"] = "ipc/1.9", ["supported_schemas"] = new JsonArray("ipc/1.1", "ipc/1.9") }));
        using var cUp19 = new ZmtpIpcV11Client(tUpgrade19);
        bool up19Threw = false;
        try { cUp19.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11); } catch (InvalidDataException) { up19Threw = true; }
        Check(up19Threw && !cUp19.IsConnected, "Injected Connect must reject ipc/1.1 -> ipc/1.9 upgrade & mismatched client_version");

        // 4c) Freshness desync + GET_WELD_STATE non-UNSUPPORTED error + corrupt Wave7/8 + partial burst extension keys
        string weldErrCode = "", w7Mode = "ok", statusMode = "ok";
        using var tDesync = new StubTransport((type, _) => type switch
        {
            "HELLO" => new IpcEnvelopeDto("ipc/1.1", "HELLO_ACK", "c", ++wireTs, new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1") }),
            "GET_STATUS" => statusMode == "orch_only"
                ? new IpcEnvelopeDto("ipc/1.1", "STATUS", "c", ++wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY", ["orchestrator_state"] = "READY" })
                : new IpcEnvelopeDto("ipc/1.1", "STATUS", "c", ++wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY" }),
            "GET_IO_STATE" => new IpcEnvelopeDto("ipc/1.1", "IO_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["estop_active"] = false, ["drive_fault_active"] = false, ["drive_running"] = false, ["last_feedback_seq"] = ++fbSeq, ["safety_verdict"] = 0, ["violation_code"] = 0 }),
            "GET_JOINT_POSITIONS" => new IpcEnvelopeDto("ipc/1.1", "JOINT_POSITIONS", "c", wireTs, new JsonObject { ["ok"] = true, ["q_rad"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0), ["tcp_id"] = "t", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(0, 0, 0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) }),
            "GET_WELD_STATE" => weldErrCode.Length > 0
                ? new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = weldErrCode, ["detail"] = "err" })
                : new IpcEnvelopeDto("ipc/1.1", "WELD_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["recipe_configured"] = true, ["recipe_id"] = "r1", ["weld_state"] = "IDLE", ["fault_code"] = "NONE", ["arc_cmd"] = false, ["arc_on"] = false, ["gas_valve_cmd"] = false, ["dry_run"] = false, ["orchestrator_owned"] = true, ["paused_in_seam"] = false, ["job_id"] = "", ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 5000.0, ["voltage_v"] = 20.0, ["current_a"] = 160.0, ["travel_speed_mm_s"] = 12.0 } }),
            "GET_WAVE7_CELL_SPLINE_STATE" => w7Mode == "corrupt"
                ? new IpcEnvelopeDto("ipc/1.1", "WAVE7_CELL_SPLINE_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = "bad" })
                : new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" }),
            "GET_WAVE8_CELL_OPS_STATE" => new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" }),
            _ => new IpcEnvelopeDto("ipc/1.1", "OK_ACK", "c", wireTs, new JsonObject { ["ok"] = true })
        });
        using var cDes = new ZmtpIpcV11Client(tDesync, staleTimeoutMs: 200, nowMs: () => now);
        Check(cDes.Connect("inmem://rep", "inmem://pub").NegotiatedVersion == "ipc/1.1");
        Check(cDes.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.ConnectedFresh && cDes.Freshness == ConnectionFreshnessState.ConnectedFresh);
        // Non-UNSUPPORTED_COMMAND error on GET_WELD_STATE must demote BOTH snapshot AND client.Freshness!
        weldErrCode = "INTERNAL_ERROR";
        var sWErr = cDes.PollTelemetrySnapshot();
        Check(sWErr.Freshness == ConnectionFreshnessState.StaleTelemetry && cDes.Freshness == ConnectionFreshnessState.StaleTelemetry, "GET_WELD_STATE error must demote client.Freshness");
        weldErrCode = "UNSUPPORTED_COMMAND";
        Check(cDes.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.ConnectedFresh && cDes.Freshness == ConnectionFreshnessState.ConnectedFresh, "UNSUPPORTED_COMMAND on GET_WELD_STATE remains backward-compatible");
        weldErrCode = "";
        w7Mode = "corrupt";
        var sW7 = cDes.PollTelemetrySnapshot(includeWave78: true);
        Check(sW7.Freshness == ConnectionFreshnessState.StaleTelemetry && cDes.Freshness == ConnectionFreshnessState.StaleTelemetry, "Corrupt Wave7 payload must fail-closed & demote client.Freshness");
        w7Mode = "ok";
        Check(cDes.PollTelemetrySnapshot(includeWave78: true).Freshness == ConnectionFreshnessState.ConnectedFresh);
        statusMode = "orch_only";
        var sOrch = cDes.PollTelemetrySnapshot();
        Check(sOrch.Freshness == ConnectionFreshnessState.StaleTelemetry && cDes.Freshness == ConnectionFreshnessState.StaleTelemetry, "Partial orchestrator_state without full burst extension must fail-closed");
    }

    private static void TestEnumsSchemaAndSpanCodec()
    {
        Check(IpcCodec.ToWireString(CellOperatingMode.ManualT1) == "MANUAL_T1");
        Check(IpcCodec.ToWireString(CellOperatingMode.ManualT2) == "MANUAL_T2");
        Check(IpcCodec.ToWireString(CellOperatingMode.Auto) == "AUTO");
        Check(IpcCodec.ToWireString(CellOperatingMode.AutExt) == "EXT");
        Check(IpcCodec.TryParseOperatingMode("EXT", out var m1) && m1 == CellOperatingMode.AutExt);
        Check(IpcCodec.TryParseOperatingMode("AUT_EXT", out var m2) && m2 == CellOperatingMode.AutExt);
        Check(IpcCodec.TryParseOperatingMode("T1", out var m3) && m3 == CellOperatingMode.ManualT1);
        Check(!IpcCodec.TryParseOperatingMode("BOGUS", out _));

        Check(IpcCodec.ToWireString(HmiUserRoleWire.Operator) == "OPERATOR");
        Check(IpcCodec.ToWireString(HmiUserRoleWire.Expert) == "EXPERT");
        Check(IpcCodec.ToWireString(HmiUserRoleWire.SafetyAdmin) == "ADMIN");
        Check(IpcCodec.TryParseUserRole("ADMIN", out var r1) && r1 == HmiUserRoleWire.SafetyAdmin);
        Check(!IpcCodec.TryParseUserRole("SAFETY_ADMIN", out _));

        string req10 = IpcCodec.BuildRequestJson("PING", "c10", 1);
        string req11 = IpcCodec.BuildRequestJson("HELLO", "c11", 2, null, IpcCodec.SchemaV11);
        Check(IpcCodec.TryParseEnvelope(req10, out var e10, out _) && e10!.SchemaVersion == "ipc/1.0");
        Check(IpcCodec.TryParseEnvelope(req11, out var e11, out _) && e11!.SchemaVersion == "ipc/1.1");
        bool threw = false;
        try { _ = IpcCodec.BuildRequestJson("PING", "c2", 1, null, "ipc/2.0"); } catch (ArgumentException) { threw = true; }
        Check(threw, "ipc/2.0 build must throw");

        var helloGood = new JsonObject
        {
            ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1",
            ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1")
        };
        var hDto = IpcCodec.TryReadHelloAck(helloGood);
        Check(hDto is { NegotiatedVersion: "ipc/1.1", ServerMaxVersion: "ipc/1.1" } && hDto.SupportedSchemas.Count == 2);
        var helloBad = (JsonObject)helloGood.DeepClone(); helloBad["negotiated_version"] = "ipc/2.0";
        Check(IpcCodec.TryReadHelloAck(helloBad) is null);
        var helloMissing = (JsonObject)helloGood.DeepClone(); helloMissing["supported_schemas"] = new JsonArray("ipc/1.0");
        Check(IpcCodec.TryReadHelloAck(helloMissing) is null);

        var spGood = new JsonObject { ["module_id"] = 2, ["line_no"] = 42, ["col_no"] = 3, ["dialect"] = "KRL_SRC", ["flags"] = 3, ["node_id"] = "blk_1" };
        var sp = IpcCodec.TryReadSourceSpan(spGood);
        Check(sp is { ModuleId: 2, LineNo: 42, ColNo: 3, Dialect: SourceDialectKind.KrlSrc, IsRelativeMotion: true, IsInsideSeam: true, NodeId: "blk_1" });
        var spLong = (JsonObject)spGood.DeepClone(); spLong["node_id"] = new string('x', 37);
        Check(IpcCodec.TryReadSourceSpan(spLong) is null);
        var spBadDialect = (JsonObject)spGood.DeepClone(); spBadDialect["dialect"] = "PYTHON";
        Check(IpcCodec.TryReadSourceSpan(spBadDialect) is null);
    }

    private static void TestEpochSeqGuardFailClosed()
    {
        var g = new TelemetryEpochSeqGuard();
        Check(g.CurrentSessionEpoch == 1UL);
        Check(g.TryAccept(100, 10UL, null, out ulong ep1, out ulong sq1, out _) && ep1 == 1UL && sq1 == 1UL);
        Check(g.TryAccept(100, 10UL, null, out _, out ulong sq2, out _) && sq2 == 2UL);
        Check(!g.TryAccept(99, 11UL, null, out _, out _, out var rTs) && rTs == "TS_MS_ROLLBACK");
        Check(!g.TryAccept(105, 9UL, null, out _, out _, out var rFb) && rFb == "FEEDBACK_SEQ_ROLLBACK");
        Check(!g.TryAccept(-1, 12UL, null, out _, out _, out var rNeg) && rNeg == "NEGATIVE_TS_MS");

        // Optional wire epoch/seq validation
        Check(g.TryAccept(110, 12UL, new JsonObject { ["epoch"] = 1, ["seq"] = 5 }, out _, out _, out _));
        Check(!g.TryAccept(111, 13UL, new JsonObject { ["epoch"] = 1, ["seq"] = 5 }, out _, out _, out var rDup) && rDup == "WIRE_SEQ_NON_MONOTONIC");
        Check(!g.TryAccept(112, 13UL, new JsonObject { ["epoch"] = 0, ["seq"] = 99 }, out _, out _, out var rEp) && rEp == "WIRE_EPOCH_ROLLBACK");
        Check(g.TryAccept(113, 13UL, new JsonObject { ["epoch"] = 2, ["seq"] = 1 }, out _, out _, out _));
        Check(!g.TryAccept(114, 13UL, new JsonObject { ["epoch"] = "bad" }, out _, out _, out var rBadE) && rBadE == "MALFORMED_WIRE_EPOCH");
        Check(!g.TryAccept(114, 13UL, new JsonObject { ["seq"] = -5 }, out _, out _, out var rBadS) && rBadS == "MALFORMED_WIRE_SEQ");

        ulong ep2 = g.ResetForNewSession();
        Check(ep2 == 2UL && g.CurrentMonotonicSeq == 0UL);
        Check(g.TryAccept(1, 0UL, null, out ulong epOut, out ulong sqOut, out _) && epOut == 2UL && sqOut == 1UL);
    }

    private static void TestAll31CommandsCodecPositiveAndNegative()
    {
        string sha64 = new('a', 64);
        var span = new JsonObject { ["module_id"] = 0, ["line_no"] = 7, ["col_no"] = 1, ["dialect"] = "SKILL_FLOW_JSON", ["flags"] = 1, ["node_id"] = "n_rel" };
        var rec = new JsonObject
        {
            ["ok"] = true, ["program_id"] = "p1", ["name"] = "Main", ["dialect"] = "KRL_SRC",
            ["saved_revision"] = 2, ["source_sha256"] = sha64, ["archived"] = false, ["deleted"] = false, ["updated_ts_ms"] = 1000
        };
        Check(IpcCodec.TryReadProgramCatalogRecord(rec) is { ProgramId: "p1", SavedRevision: 2UL });
        Check(IpcCodec.TryReadProgramCatalogList(new JsonObject { ["ok"] = true, ["revision"] = 3, ["programs"] = new JsonArray(rec.DeepClone()) }) is { Programs.Count: 1 });
        Check(IpcCodec.TryReadProgramDeleted(new JsonObject { ["ok"] = true, ["program_id"] = "p1", ["deleted"] = true, ["saved_revision"] = 3 }) is { Deleted: true });
        var arch = (JsonObject)rec.DeepClone(); arch["archive_sha256"] = sha64;
        Check(IpcCodec.TryReadProgramArchived(arch) is { ArchiveSha256.Length: 64 });
        var src = (JsonObject)rec.DeepClone(); src["src_source"] = "DEF M()\nEND\n"; src["dat_source"] = ""; src["skill_flow_json"] = "";
        Check(IpcCodec.TryReadProgramSource(src) is { SrcSource: "DEF M()\nEND\n" });
        Check(IpcCodec.TryReadBurstProgramCompiled(new JsonObject { ["ok"] = true, ["program_id"] = "p1", ["schema_version"] = "burst-ir/1.0", ["block_count"] = 2, ["isr_count"] = 1, ["source_sha256"] = sha64, ["loaded"] = true }) is { Loaded: true });
        Check(IpcCodec.TryReadBurstProgramCompiled(new JsonObject { ["ok"] = true, ["program_id"] = "p1", ["schema_version"] = "burst-ir/9.9", ["block_count"] = 2, ["isr_count"] = 1, ["source_sha256"] = sha64, ["loaded"] = true }) is null);

        Check(IpcCodec.TryReadProgramBcoSelected(new JsonObject { ["ok"] = true, ["program_id"] = "p1", ["bco_complete"] = true, ["orchestrator_state"] = "READY", ["active_span"] = span.DeepClone() }) is { BcoComplete: true });
        Check(IpcCodec.TryReadBlockLineSelected(new JsonObject { ["ok"] = true, ["program_id"] = "p1", ["pc"] = 3, ["bco_complete"] = false, ["orchestrator_state"] = "LOADED_BCO_REQUIRED", ["active_span"] = span.DeepClone() }) is { Pc: 3u });
        Check(IpcCodec.TryReadStepModeUpdated(new JsonObject { ["ok"] = true, ["step_mode"] = "BSTEP" }) == "BSTEP");
        Check(IpcCodec.TryReadStepModeUpdated(new JsonObject { ["ok"] = true, ["step_mode"] = "BOGUS" }) is null);
        Check(IpcCodec.TryReadBackwardHoldLeased(new JsonObject { ["ok"] = true, ["at_trace_start"] = false, ["bstep_arrow_state"] = "ACTIVE_RETRACING", ["cursor_offset"] = 12, ["milestone_count"] = 40, ["bco_required_for_forward"] = true, ["active_span"] = span.DeepClone() }) is { BcoRequiredForForward: true });
        Check(IpcCodec.TryReadBackwardTraceState(new JsonObject { ["ok"] = true, ["bstep_arrow_state"] = "READY_AT_LINE", ["milestone_count"] = 40, ["cursor_offset"] = 0, ["clear_count"] = 1, ["last_clear_reason"] = "PROGRAM_EDIT", ["warning_acknowledged"] = true, ["lease_active"] = false, ["bco_required_for_forward"] = false, ["step_mode"] = "GO", ["active_span"] = span.DeepClone() }) is { MilestoneCount: 40UL });

        var rSlot = new JsonObject { ["ok"] = true, ["slot"] = 1, ["recipe_id"] = "r1", ["default_weave_id"] = "w1", ["wire_feed_mm_min"] = 5500.0, ["voltage_v"] = 20.5, ["current_a"] = 170.0, ["travel_speed_mm_s"] = 14.0, ["crater_wire_feed_mm_min"] = 0.0, ["crater_voltage_v"] = 0.0, ["preflow_ns"] = 50000000UL, ["ignition_timeout_ns"] = 100000000UL, ["crater_fill_ns"] = 0UL, ["postflow_ns"] = 60000000UL, ["saved_revision"] = 1UL, ["deleted"] = false };
        Check(IpcCodec.TryReadNabotRecipeSlot(rSlot) is { Slot: 1, RecipeId: "r1" });
        var rBadSlot = (JsonObject)rSlot.DeepClone(); rBadSlot["slot"] = 100;
        Check(IpcCodec.TryReadNabotRecipeSlot(rBadSlot) is null);
        Check(IpcCodec.TryReadWeldRecipeCatalog(new JsonObject { ["ok"] = true, ["revision"] = 2, ["recipes"] = new JsonArray(rSlot.DeepClone()) }) is { Recipes.Count: 1 });

        var wSlot = new JsonObject { ["ok"] = true, ["slot"] = 2, ["weave_id"] = "w1", ["weave_type"] = 2, ["pattern"] = "SINUSOIDAL", ["amplitude_mm"] = 1.5, ["wavelength_mm"] = 12.0, ["lateral_dir_base"] = new JsonArray(0.0, 1.0, 0.0), ["figure8_ratio"] = 0.5, ["saved_revision"] = 1UL, ["deleted"] = false };
        Check(IpcCodec.TryReadNabotWeaveSlot(wSlot) is { Slot: 2, Pattern: "SINUSOIDAL" });
        var wBadLat = (JsonObject)wSlot.DeepClone(); wBadLat["lateral_dir_base"] = new JsonArray(0.0, 0.0, 0.0);
        Check(IpcCodec.TryReadNabotWeaveSlot(wBadLat) is null);
        Check(IpcCodec.TryReadWeldWeaveCatalog(new JsonObject { ["ok"] = true, ["revision"] = 2, ["weaves"] = new JsonArray(wSlot.DeepClone()) }) is { Weaves.Count: 1 });
        Check(IpcCodec.TryReadCatalogSlotDeleted(new JsonObject { ["ok"] = true, ["slot"] = 2, ["deleted"] = true, ["saved_revision"] = 2UL }) is { Deleted: true });
        Check(IpcCodec.TryReadWeldDryRunUpdated(new JsonObject { ["ok"] = true, ["dry_run"] = true }) == true);
        Check(IpcCodec.TryReadWeldInterruptAcked(new JsonObject { ["ok"] = true, ["paused_in_seam"] = true, ["weld_interrupt_acked"] = true, ["seam_overlap_restart_ready"] = true }) is { SeamOverlapRestartReady: true });

        Check(IpcCodec.TryReadCallerStack(new JsonObject { ["ok"] = true, ["program_id"] = "p1", ["orchestrator_state"] = "ISR_ACTIVE", ["pc"] = 1, ["frames"] = new JsonArray(new JsonObject { ["routine_name"] = "TOUCH_ISR", ["block_pc"] = 0, ["decl_depth"] = 1, ["is_isr"] = true, ["interrupted_burst"] = true, ["span"] = span.DeepClone() }) }) is { Frames.Count: 1 });
        Check(IpcCodec.TryReadInterruptTable(new JsonObject { ["ok"] = true, ["entries"] = new JsonArray(new JsonObject { ["priority"] = 10, ["in_pin"] = 7, ["edge_val"] = true, ["armed"] = true, ["last_pin_level"] = false, ["decl_depth"] = 0, ["isr_subroutine"] = "TOUCH_ISR", ["decl_span"] = span.DeepClone() }) }) is { Count: 1 });
        Check(IpcCodec.TryReadDigitalIoBank(new JsonObject { ["ok"] = true, ["digital_in_mask64"] = 64UL, ["digital_out_mask64"] = 128UL, ["robot_out_mask64"] = 128UL, ["submit_owned_out_mask64"] = 4UL, ["submit_out_values_mask64"] = 0UL, ["submit_state"] = "RUNNING" }) is { SubmitState: "RUNNING" });
        Check(IpcCodec.TryReadDigitalOutputUpdated(new JsonObject { ["ok"] = true, ["pin"] = 5, ["value"] = true, ["digital_out_mask64"] = 16UL }) is { Pin: 5, Value: true });
        Check(IpcCodec.TryReadDigitalOutputUpdated(new JsonObject { ["ok"] = true, ["pin"] = 65, ["value"] = true, ["digital_out_mask64"] = 0UL }) is null);
        Check(IpcCodec.TryReadUserRoleSwitched(new JsonObject { ["ok"] = true, ["user_role"] = "ADMIN" }) == HmiUserRoleWire.SafetyAdmin);
        Check(IpcCodec.TryReadControllerBackupCreated(new JsonObject { ["ok"] = true, ["backup_id"] = "bk1", ["snapshot_sha256"] = sha64, ["manifest_sha256"] = sha64 }) is { BackupId: "bk1" });
        Check(IpcCodec.TryReadControllerBackupRestored(new JsonObject { ["ok"] = true, ["backup_id"] = "bk1", ["snapshot_sha256"] = sha64, ["restored"] = true }) is { Restored: true });
    }

    private static void TestBurstStatusAndBurstWeldStateAndPubEvt()
    {
        var burstEvt = new IpcEnvelopeDto("ipc/1.0", "STATUS", "evt-burst-12", 500, new JsonObject { ["ok"] = true });
        Check(IpcCodec.IsBurstEventEnvelope(burstEvt));
        Check(!IpcCodec.IsBurstEventEnvelope(new IpcEnvelopeDto("ipc/1.0", "STATUS", "hb-status-1", 500, new JsonObject())));

        var ext = new JsonObject
        {
            ["ok"] = true,
            ["active_span"] = new JsonObject { ["module_id"] = 0, ["line_no"] = 5, ["col_no"] = 1, ["dialect"] = "KRL_SRC", ["flags"] = 2, ["node_id"] = "" },
            ["bstep_arrow_state"] = "READY_AT_LINE", ["orchestrator_state"] = "RUNNING_BURST", ["step_mode"] = "GO",
            ["bco_complete"] = true, ["arc_enable_cmd"] = true, ["postflow_gas_active"] = false, ["power_source_locked_off"] = false,
            ["burst_dry_run"] = false, ["paused_in_seam"] = false, ["weld_interrupt_acked"] = false, ["seam_overlap_restart_ready"] = false,
            ["burst_fault_code"] = "", ["user_role"] = "ADMIN"
        };
        Check(IpcCodec.TryReadBurstStatusExtension(ext) is { OrchestratorState: "RUNNING_BURST", UserRole: HmiUserRoleWire.SafetyAdmin, ArcEnableCmd: true });
        var badExt = (JsonObject)ext.DeepClone(); badExt["orchestrator_state"] = "BOGUS";
        Check(IpcCodec.TryReadBurstStatusExtension(badExt) is null);

        var bw = new JsonObject
        {
            ["ok"] = true, ["configured"] = true, ["recipe_configured"] = true, ["recipe_id"] = "r1",
            ["weld_state"] = "ARC_ACTIVE", ["fault_code"] = "NONE", ["arc_cmd"] = true, ["arc_on"] = true,
            ["gas_valve_cmd"] = true, ["dry_run"] = false, ["orchestrator_owned"] = true, ["paused_in_seam"] = false,
            ["job_id"] = "j1", ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 5400.0, ["voltage_v"] = 20.0, ["current_a"] = 165.0, ["travel_speed_mm_s"] = 14.0 }
        };
        Check(IpcCodec.TryReadBurstWeldState(bw) is { OrchestratorOwned: true, ArcOn: true, WeldState: "ARC_ACTIVE" });
        var notOwned = (JsonObject)bw.DeepClone(); notOwned["orchestrator_owned"] = false;
        Check(IpcCodec.TryReadBurstWeldState(notOwned) is null);
    }

    private static void TestRound2ProtocolRegressions()
    {
        // BLOCKER-1 (U1): JsonValue primitives uint / ushort / byte / ulong / float / decimal
        var spanPrim = new JsonObject
        {
            ["module_id"] = 3u, ["line_no"] = 19u, ["col_no"] = (ushort)7,
            ["dialect"] = "KRL_SRC", ["flags"] = (byte)3, ["node_id"] = "n_prim"
        };
        var parsedSpan = IpcCodec.TryReadSourceSpan(spanPrim);
        Check(parsedSpan is { ModuleId: 3u, LineNo: 19u, ColNo: 7, Flags: 3, IsRelativeMotion: true, IsInsideSeam: true });
        var stPrim = new JsonObject
        {
            ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 0.75m,
            ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY",
            ["current_segment"] = (ushort)1, ["total_segments"] = (byte)2, ["recorded_waypoints"] = 3u, ["last_violation_code"] = 0u
        };
        Check(IpcCodec.TryReadStatus(stPrim) is { SpeedOverride: 0.75, CurrentSegment: 1, TotalSegments: 2, RecordedWaypoints: 3 });
        var ioPrim = new JsonObject
        {
            ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["estop_active"] = false,
            ["drive_fault_active"] = false, ["drive_running"] = false, ["last_feedback_seq"] = 42u,
            ["safety_verdict"] = (byte)0, ["violation_code"] = (ushort)0
        };
        Check(IpcCodec.TryReadIoState(ioPrim) is { LastFeedbackSeq: 42UL, SafetyVerdict: "ACCEPT" });
        var wPrim = new JsonObject
        {
            ["ok"] = true, ["configured"] = true, ["recipe_configured"] = true, ["recipe_id"] = "r1",
            ["weld_state"] = "IDLE", ["fault_code"] = "NONE", ["arc_cmd"] = false, ["arc_on"] = false,
            ["gas_valve_cmd"] = false, ["dry_run"] = false, ["orchestrator_owned"] = true, ["paused_in_seam"] = false, ["job_id"] = "",
            ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 5500.5f, ["voltage_v"] = 20.5m, ["current_a"] = 170u, ["travel_speed_mm_s"] = (byte)14 }
        };
        Check(IpcCodec.TryReadBurstWeldState(wPrim) is { RequestedVoltageV: 20.5, RequestedCurrentA: 170.0, RequestedTravelSpeedMmS: 14.0 });
        var guardPrim = new TelemetryEpochSeqGuard();
        Check(guardPrim.TryAccept(10, 1UL, new JsonObject { ["epoch"] = (ushort)2, ["seq"] = (byte)5 }, out _, out _, out _));
        Check(guardPrim.TryAccept(11, 2UL, new JsonObject { ["epoch"] = 2u, ["seq"] = 6u }, out _, out _, out _));

        // MAJOR-2: strict canonical schema strings & HELLO validation
        Check(!IpcCodec.IsSupportedSchemaVersion("ipc/1.00") && !IpcCodec.IsSupportedSchemaVersion("ipc/01.0") && !IpcCodec.IsSupportedSchemaVersion("ipc/1.01"));
        Check(IpcCodec.TryParseSchemaV1Minor("ipc/1.0", out int m0) && m0 == 0 && IpcCodec.TryParseSchemaV1Minor("ipc/1.1", out int m1) && m1 == 1);
        Check(!IpcCodec.TryParseEnvelope("{\"schema_version\":\"ipc/1.00\",\"type\":\"PING\",\"correlation_id\":\"c\",\"ts_ms\":1,\"payload\":{}}", out _, out _));
        Check(!IpcCodec.TryParseEnvelope("{\"schema_version\":\"ipc/01.0\",\"type\":\"PING\",\"correlation_id\":\"c\",\"ts_ms\":1,\"payload\":{}}", out _, out _));

        Func<string, JsonObject?, IpcEnvelopeDto> mkHelloStub(JsonObject ackPayload) => (type, _) =>
            type == "HELLO" ? new IpcEnvelopeDto("ipc/1.1", "HELLO_ACK", "h", 1, ackPayload)
                : new IpcEnvelopeDto("ipc/1.1", "OK_ACK", "c", 1, new JsonObject { ["ok"] = true });

        // Reject preferredVersion outside {"ipc/1.0","ipc/1.1"} (e.g. "ipc/1.99", "ipc/1.00")
        using (var t = new StubTransport(mkHelloStub(new JsonObject { ["ok"] = true })))
        using (var cli = new ZmtpIpcV11Client(t))
        {
            foreach (var badPref in new[] { "ipc/1.99", "ipc/1.00", "ipc/2.0", "ipc/01.1" })
            {
                bool threw = false;
                try { cli.Connect("inmem://r", "inmem://p", 500, badPref); } catch (ArgumentException) { threw = true; }
                Check(threw, $"preferredVersion '{badPref}' must throw ArgumentException");
            }
        }

        // Reject client_version mismatch, neg > srvMax, neg > 1, non-canonical "ipc/1.00" in HELLO_ACK
        var badHelloPayloads = new JsonObject[]
        {
            new() { ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1", ["client_version"] = "ipc/1.0", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1") },
            new() { ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.0", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1") },
            new() { ["ok"] = true, ["negotiated_version"] = "ipc/1.2", ["server_max_version"] = "ipc/1.2", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.2") },
            new() { ["ok"] = true, ["negotiated_version"] = "ipc/1.00", ["server_max_version"] = "ipc/1.1", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.00", "ipc/1.1") }
        };
        foreach (var badAck in badHelloPayloads)
        {
            using var t = new StubTransport(mkHelloStub(badAck));
            using var cli = new ZmtpIpcV11Client(t);
            bool threw = false;
            try { cli.Connect("inmem://r", "inmem://p", 500, IpcCodec.SchemaV11); } catch (InvalidDataException) { threw = true; }
            Check(threw, $"Bad HELLO_ACK must fail-closed: {badAck.ToJsonString()}");
        }
        // ZmtpReqClient.SchemaVersion & NegotiateHello also reject "ipc/1.99" & "ipc/1.00"
        using (var reqCli = new ZmtpReqClient())
        {
            foreach (var badVer in new[] { "ipc/1.99", "ipc/1.00", "ipc/2.0" })
            {
                bool badSet = false, badNeg = false;
                try { reqCli.SchemaVersion = badVer; } catch (ArgumentException) { badSet = true; }
                try { _ = reqCli.NegotiateHello(badVer); } catch (ArgumentException) { badNeg = true; }
                Check(badSet && badNeg, $"ZmtpReqClient must reject '{badVer}'");
            }
        }

        // MAJOR-3: client.Freshness immediately drops to StaleTelemetry on fail-closed poll;
        // GET_WELD_STATE / Wave7 / Wave8 non-UNSUPPORTED ERROR or corrupt payload must fail-closed
        long now = 2000, wireTs = 200; ulong fb = 1;
        string weldMode = "OK", w7Mode = "UNSUPPORTED", w8Mode = "UNSUPPORTED";
        using var tPol = new StubTransport((type, _) => type switch
        {
            "HELLO" => new IpcEnvelopeDto("ipc/1.1", "HELLO_ACK", "c", ++wireTs, new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1") }),
            "GET_STATUS" => new IpcEnvelopeDto("ipc/1.1", "STATUS", "c", ++wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY" }),
            "GET_IO_STATE" => new IpcEnvelopeDto("ipc/1.1", "IO_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["estop_active"] = false, ["drive_fault_active"] = false, ["drive_running"] = false, ["last_feedback_seq"] = ++fb, ["safety_verdict"] = 0, ["violation_code"] = 0 }),
            "GET_JOINT_POSITIONS" => new IpcEnvelopeDto("ipc/1.1", "JOINT_POSITIONS", "c", wireTs, new JsonObject { ["ok"] = true, ["q_rad"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0), ["tcp_id"] = "t", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(0, 0, 0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) }),
            "GET_WELD_STATE" => weldMode switch
            {
                "ERR" => new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "IO_ERROR", ["detail"] = "weld_err" }),
                "UNSUPPORTED" => new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND", ["detail"] = "legacy" }),
                _ => new IpcEnvelopeDto("ipc/1.1", "WELD_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true, ["recipe_configured"] = true, ["recipe_id"] = "r1", ["weld_state"] = "IDLE", ["fault_code"] = "NONE", ["arc_cmd"] = false, ["arc_on"] = false, ["gas_valve_cmd"] = false, ["dry_run"] = false, ["orchestrator_owned"] = true, ["paused_in_seam"] = false, ["job_id"] = "", ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 5000.0, ["voltage_v"] = 20.0, ["current_a"] = 160.0, ["travel_speed_mm_s"] = 12.0 } })
            },
            "GET_WAVE7_CELL_SPLINE_STATE" => w7Mode switch
            {
                "CORRUPT" => new IpcEnvelopeDto("ipc/1.1", "WAVE7_CELL_SPLINE_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true }),
                "ERR" => new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "INTERNAL_ERROR" }),
                _ => new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" })
            },
            "GET_WAVE8_CELL_OPS_STATE" => w8Mode switch
            {
                "CORRUPT" => new IpcEnvelopeDto("ipc/1.1", "WAVE8_CELL_OPS_STATE", "c", wireTs, new JsonObject { ["ok"] = true, ["configured"] = true }),
                "ERR" => new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "INTERNAL_ERROR" }),
                _ => new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", wireTs, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" })
            },
            "BAD_ARG" => throw new ArgumentException("bad arg"),
            "JOG_STOP" => throw new IOException("transport dropped"),
            _ => new IpcEnvelopeDto("ipc/1.1", "OK_ACK", "c", wireTs, new JsonObject { ["ok"] = true })
        });
        using var cPol = new ZmtpIpcV11Client(tPol, staleTimeoutMs: 500, nowMs: () => now);
        cPol.Connect("inmem://r", "inmem://p");
        Check(cPol.PollTelemetrySnapshot(includeWave78: true).Freshness == ConnectionFreshnessState.ConnectedFresh && cPol.Freshness == ConnectionFreshnessState.ConnectedFresh);

        // Non-UNSUPPORTED ERROR on GET_WELD_STATE -> StaleTelemetry AND cPol.Freshness immediately StaleTelemetry!
        weldMode = "ERR";
        var sWeldErr = cPol.PollTelemetrySnapshot();
        Check(sWeldErr.Freshness == ConnectionFreshnessState.StaleTelemetry && cPol.Freshness == ConnectionFreshnessState.StaleTelemetry, "GET_WELD_STATE error must sync Freshness to StaleTelemetry");
        // UNSUPPORTED_COMMAND on GET_WELD_STATE -> tolerated
        weldMode = "UNSUPPORTED";
        Check(cPol.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.ConnectedFresh);
        weldMode = "OK";

        // Corrupt / ERR Wave7 & Wave8 when includeWave78: true -> StaleTelemetry + synced Freshness
        w7Mode = "CORRUPT";
        Check(cPol.PollTelemetrySnapshot(includeWave78: true).Freshness == ConnectionFreshnessState.StaleTelemetry && cPol.Freshness == ConnectionFreshnessState.StaleTelemetry);
        w7Mode = "ERR";
        Check(cPol.PollTelemetrySnapshot(includeWave78: true).Freshness == ConnectionFreshnessState.StaleTelemetry && cPol.Freshness == ConnectionFreshnessState.StaleTelemetry);
        w7Mode = "UNSUPPORTED"; w8Mode = "CORRUPT";
        Check(cPol.PollTelemetrySnapshot(includeWave78: true).Freshness == ConnectionFreshnessState.StaleTelemetry && cPol.Freshness == ConnectionFreshnessState.StaleTelemetry);
        w8Mode = "ERR";
        Check(cPol.PollTelemetrySnapshot(includeWave78: true).Freshness == ConnectionFreshnessState.StaleTelemetry && cPol.Freshness == ConnectionFreshnessState.StaleTelemetry);
        w8Mode = "UNSUPPORTED";
        Check(cPol.PollTelemetrySnapshot(includeWave78: true).Freshness == ConnectionFreshnessState.ConnectedFresh);

        // MINOR: SendRaw pre-send ArgumentException must NOT disconnect
        bool argThrew = false;
        try { cPol.SendRaw("BAD_ARG"); } catch (ArgumentException) { argThrew = true; }
        Check(argThrew && cPol.IsConnected, "Pre-send ArgumentException must not disconnect client");

        // BLOCKER-2 (U1): SendJogStop catches transport exception cleanly and returns false
        Check(!cPol.SendJogStop() && !cPol.IsConnected, "SendJogStop must catch IOException and return false");

        // MINOR: TryReadCallerStack validates IsSafeNonBaseId for non-empty program_id, allows empty
        Check(IpcCodec.TryReadCallerStack(new JsonObject { ["ok"] = true, ["program_id"] = "", ["orchestrator_state"] = "IDLE", ["pc"] = 0u, ["frames"] = new JsonArray() }) is { ProgramId: "" });
        Check(IpcCodec.TryReadCallerStack(new JsonObject { ["ok"] = true, ["program_id"] = "../evil", ["orchestrator_state"] = "IDLE", ["pc"] = 0u, ["frames"] = new JsonArray() }) is null);
    }

    private static void TestLiveDaemonV11WireParityIfConfigured()
    {
        string? daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        if (string.IsNullOrWhiteSpace(daemonExe) || !File.Exists(daemonExe) || string.IsNullOrWhiteSpace(pkgDir) || !Directory.Exists(pkgDir))
            return;

        string root = Path.Combine(Path.GetTempPath(), $"b23u1_live_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobs = Path.Combine(root, "jobs"), tools = Path.Combine(root, "tools");
        string ready = Path.Combine(root, "ready.json"), stop = Path.Combine(root, "daemon.stop");
        Directory.CreateDirectory(jobs); Directory.CreateDirectory(tools);
        var psi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
        string initModel = File.Exists(Path.Combine(pkgDir, "robot_package_e2_valid.yaml")) ? "robot_package_e2_valid" : "robot_package_valid";
        foreach (string a in new[] { "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", pkgDir, "--initial-model", initModel, "--jobs-dir", jobs, "--tools-dir", tools, "--ready-file", ready, "--stop-file", stop, "--cycle-sleep-us", "300", "--max-runtime-ms", "60000" })
            psi.ArgumentList.Add(a);
        using var proc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start daemon");
        try
        {
            var sw = Stopwatch.StartNew();
            while (!File.Exists(ready) && sw.ElapsedMilliseconds < 5000) Thread.Sleep(25);
            Check(File.Exists(ready), "daemon ready.json created");
            var rj = JsonNode.Parse(File.ReadAllText(ready, Encoding.UTF8))!.AsObject();
            string repEp = rj["rep_endpoint"]!.GetValue<string>(), pubEp = rj["pub_endpoint"]!.GetValue<string>();

            using var client = new ZmtpIpcV11Client();
            var hello = client.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV11);
            Check(hello.NegotiatedVersion == "ipc/1.1" && hello.SupportedSchemas.Contains("ipc/1.1"));

            var snap = client.PollTelemetrySnapshot();
            Check(snap.Freshness == ConnectionFreshnessState.ConnectedFresh && snap.Status is { Configured: true } && snap.BurstStatus is not null && snap.IoState is not null);
            if (snap.Status!.RunnerState == "FAULT_LATCHED")
                Check(client.SendRaw("ACKNOWLEDGE_SAFETY_FAULT", new JsonObject { ["operator_confirmed"] = true }) is { Type: "FAULT_ACKNOWLEDGED", IsOk: true });
            var hEnv = client.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.10 });
            Check(hEnv is { Type: "HOMING_STATE", IsOk: true });
            var swHome = Stopwatch.StartNew();
            while (swHome.ElapsedMilliseconds < 15000)
            {
                snap = client.PollTelemetrySnapshot();
                if (snap.Status is { IsHomed: true, RunnerState: "IDLE" }) break;
                Thread.Sleep(25);
            }
            Check(snap.Status is { IsHomed: true, RunnerState: "IDLE" }, "daemon homed and idle");
            var created = client.CreateProgram("b23_u1_krl", "B23 U1", SourceDialectKind.KrlSrc, "DEF MAIN()\n$OUT[2]=TRUE\nEND\n");
            Check(created is { ProgramId: "b23_u1_krl", SavedRevision: 1UL });
            Check(client.ListPrograms() is { Programs.Count: >= 1 });
            Check(client.GetProgramSource("b23_u1_krl") is { SrcSource: "DEF MAIN()\n$OUT[2]=TRUE\nEND\n" });
            Check(client.CompileBurstProgram(new JsonObject { ["program_id"] = "b23_u1_krl" }) is { SchemaVersion: "burst-ir/1.0" });
            Check(client.SelectProgramBco("b23_u1_krl", bcoConfirmed: true) is { BcoComplete: true, OrchestratorState: "READY" });
            Check(client.SetStepMode("#MSTEP") == "MSTEP" && client.SetStepMode("#GO") == "GO");
            Check(client.SendRaw("STOP_JOB") is { Type: "JOB_STOPPED", IsOk: true });
            Check(client.UpsertWeldWeave(new JsonObject { ["slot"] = 1, ["weave_id"] = "w1", ["weave_type"] = 2, ["amplitude_mm"] = 1.2, ["wavelength_mm"] = 12.0 }) is { Slot: 1 });
            Check(client.UpsertWeldRecipe(new JsonObject { ["slot"] = 1, ["recipe_id"] = "r1", ["default_weave_id"] = "w1", ["wire_feed_mm_min"] = 5500.0, ["voltage_v"] = 20.5, ["current_a"] = 170.0, ["travel_speed_mm_s"] = 14.0 }) is { Slot: 1 });
            Check(client.SetWeldDryRun(true) == true);
            Check(client.AckWeldInterrupt(true, true) is { WeldInterruptAcked: true, SeamOverlapRestartReady: true });
            Check(client.GetDigitalIoBank() is { SubmitState: not null });
            Check(client.SetDigitalOutputSafe(5, true) is { Pin: 5, Value: true });
            Check(client.SwitchUserRole(HmiUserRoleWire.SafetyAdmin, "kuka_admin") == HmiUserRoleWire.SafetyAdmin);
            var bk = client.CreateControllerBackup("bk_u1");
            Check(bk is { BackupId: "bk_u1", ManifestSha256.Length: 64 });
            Check(client.RestoreControllerBackup("bk_u1", bk!.ManifestSha256) is { Restored: true });
            Check(client.GetCallerStack() is not null && client.GetInterruptTable() is not null && client.GetBackwardTraceState() is not null);
            Console.WriteLine("[B23-U1] Live daemon ipc/1.1 parity PASSED");
        }
        finally
        {
            try { File.WriteAllText(stop, "stop", Encoding.ASCII); if (!proc.WaitForExit(5000)) { proc.Kill(true); proc.WaitForExit(2000); } } catch { }
            try { if (Directory.Exists(root)) Directory.Delete(root, recursive: true); } catch { }
        }
    }
}
