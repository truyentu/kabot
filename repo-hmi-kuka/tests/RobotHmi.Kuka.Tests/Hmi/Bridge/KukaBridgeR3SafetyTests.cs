using System.Diagnostics;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;

namespace RobotController.Tests.Hmi.Bridge;

/// <summary>
/// R3 4-group safety verification suite for B24-U2A/U2B (Unit, Property, Fuzz >= 10,000, Timing F058 <= 250 ms)
/// running completely isolated against RobotHmi.MockServer 0.1.0 (0 C++ checkout).
/// </summary>
public sealed class KukaBridgeR3SafetyTests
{
    private static async Task<(InMemoryMockTransport Tr, GenericDaemonIpcAdapter Adapter)> ConnectInMemoryAsync()
    {
        var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
        Assert.NotNull(await adapter.GetStatusAsync());
        return (tr, adapter);
    }

    // === GROUP 1: UNIT (Groups B1, B2, B3 Nabot 1..99 + SPS.SUB, B4 Diag/IO/Auth/Backup, C UI-only) ===
    [Fact]
    public async Task R3_Unit_GroupsB1ToB4AndC_MapCorrectlyAndEnforceFailClosedGuards()
    {
        var (tr, adapter) = await ConnectInMemoryAsync();
        using var _1 = tr; using var _2 = adapter;

        // B1: Program catalog CRUD + CAS + Compile
        var c = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PROG_CREATE", program_id = "seam_b1", name = "SeamB1" });
        Assert.True(c!.Payload.GetProperty("success").GetBoolean());
        var staleSave = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PROG_SAVE", program_id = "seam_b1", expected_revision = 99UL, src_source = "DEF MAIN()\nEND\n" });
        Assert.False(staleSave!.Payload.GetProperty("success").GetBoolean());
        var okSave = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PROG_SAVE", program_id = "seam_b1", expected_revision = 1UL, src_source = "DEF MAIN()\nLIN P1\nEND\n" });
        Assert.Equal(2UL, okSave!.Payload.GetProperty("saved_revision").GetUInt64());
        var dup = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PROG_DUPLICATE", source_program_id = "seam_b1", target_program_id = "seam_b1_copy" });
        Assert.True(dup!.Payload.GetProperty("success").GetBoolean());
        var arc = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PROG_ARCHIVE", program_id = "seam_b1_copy", archived = true });
        Assert.True(arc!.Payload.GetProperty("success").GetBoolean());
        var badLoop = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PROG_COMPILE", program_id = "bad", src_source = "DEF M()\nWHILE TRUE\nENDWHILE\nEND\n" });
        Assert.False(badLoop!.Payload.GetProperty("success").GetBoolean());

        // B2: Select BCO, Block Select, #BSTEP, 4 red-arrow states, lease/speed caps
        var sel = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SELECT_BCO", program_id = "seam_b1", bco_confirmed = true });
        Assert.True(sel!.Payload.GetProperty("bco_complete").GetBoolean());
        var dry = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_SET_DRY_RUN", dry_run = true });
        Assert.True(dry!.Payload.GetProperty("dry_run").GetBoolean());
        var run = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "RUN" });
        Assert.True(run!.Payload.GetProperty("success").GetBoolean());
        var pause = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PAUSE" });
        Assert.True(pause!.Payload.GetProperty("success").GetBoolean());
        var ackNoConfirm = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BACKWARD_WARNING_ACK", operator_confirmed = false });
        Assert.False(ackNoConfirm!.Payload.GetProperty("success").GetBoolean());
        var bwdTooFast = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BWD_STEP", lease_ms = 200UL, speed_mm_s = 251.0 });
        Assert.False(bwdTooFast!.Payload.GetProperty("success").GetBoolean());
        var bwdLongLease = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BWD_STEP", lease_ms = 251UL, speed_mm_s = 50.0 });
        Assert.False(bwdLongLease!.Payload.GetProperty("success").GetBoolean());
        var ackBwd = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BACKWARD_WARNING_ACK", operator_confirmed = true });
        Assert.True(ackBwd!.Payload.GetProperty("success").GetBoolean(), $"BACKWARD_WARNING_ACK: {ackBwd.Payload}");
        var enBwd = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true });
        Assert.True(enBwd!.Payload.GetProperty("success").GetBoolean(), $"ENABLE true: {enBwd.Payload} banner={adapter.LastSafetyBanner.State}/{adapter.LastSafetyBanner.MotionLocked}/{adapter.LastSafetyBanner.Reason}");
        var bwdOk = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BWD_STEP", lease_ms = 200UL, speed_mm_s = 50.0 });
        Assert.Equal("ACTIVE_RETRACING", bwdOk!.Payload.GetProperty("bstep_arrow_state").GetString());
        var enOff = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = false });
        Assert.True(enOff!.Payload.GetProperty("success").GetBoolean(), $"ENABLE false: {enOff.Payload}");
        var jStop = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_STOP" });
        Assert.True(jStop!.Payload.GetProperty("success").GetBoolean(), $"JOG_STOP: {jStop.Payload}");

        // B3: Nabot 1..99 Weave (Type 0/1/2) & Recipe CAS CRUD + WELD_ACK_INTERRUPT
        var wBad = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_WEAVE_UPSERT", slot = 1, weave_id = "w_bad", weave_type = 5 });
        Assert.False(wBad!.Payload.GetProperty("success").GetBoolean());
        var wOk = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_WEAVE_UPSERT", slot = 1, weave_id = "nabot_w1", weave_type = 2, amplitude_mm = 2.0, wavelength_mm = 12.0 });
        Assert.True(wOk!.Payload.GetProperty("success").GetBoolean());
        var rOk = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_RECIPE_UPSERT", slot = 99, recipe_id = "nabot_r99", default_weave_id = "nabot_w1", wire_speed_m_min = 6.5, voltage_v = 21.5, current_a = 185.0, travel_speed_mm_s = 12.0 });
        Assert.True(rOk!.Payload.GetProperty("success").GetBoolean());
        // Referenced weave cannot be deleted
        var wDelBlocked = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_WEAVE_DELETE", slot = 1 });
        Assert.False(wDelBlocked!.Payload.GetProperty("success").GetBoolean());
        var ackWeldFail = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_ACK_INTERRUPT", operator_confirmed = false });
        Assert.False(ackWeldFail!.Payload.GetProperty("success").GetBoolean());
        var ackWeldOk = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_ACK_INTERRUPT", operator_confirmed = true, prepare_overlap_restart = true });
        Assert.True(ackWeldOk!.Payload.GetProperty("seam_overlap_restart_ready").GetBoolean());

        // B4: Stack, Interrupts, Safe IO, Auth, Backup/Restore, RT Qualification truthful PENDING_LINUX_HW
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "STACK_READ" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "INTERRUPT_READ" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "IO_WRITE", pin = 5, value = true }))!.Payload.GetProperty("success").GetBoolean());
        var bk = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BACKUP_CREATE", backup_id = "b24_bk1" });
        Assert.True(bk!.Payload.GetProperty("success").GetBoolean());
        // Operator cannot restore
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BACKUP_RESTORE", backup_id = "b24_bk1" }))!.Payload.GetProperty("success").GetBoolean());
        // Switch to Expert with valid credentials -> restore succeeds
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "USER_SWITCH", role = "EXPERT", passcode = "kuka_expert" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BACKUP_RESTORE", backup_id = "b24_bk1" }))!.Payload.GetProperty("restored").GetBoolean());
        var rt = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CYCLE_TIMING_READ" });
        Assert.False(rt!.Payload.GetProperty("hard_rt_qualified").GetBoolean());
        Assert.Equal("PENDING_LINUX_HW", rt.Payload.GetProperty("qualification_note").GetString());

        // C: Isolated UI-only AUT_EXT CONFIG_SIM dispatches ZERO motion commands
        int cmdCountBefore = tr.SentCommands.Count;
        var simStep = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "AUT_EXT_HANDSHAKE_SIM", pgno = 7 });
        Assert.True(simStep!.Payload.GetProperty("success").GetBoolean());
        Assert.False(simStep.Payload.GetProperty("motion_dispatched").GetBoolean());
        Assert.Equal(cmdCountBefore, tr.SentCommands.Count);
    }

    // === GROUP 2: PROPERTY INVARIANTS (F059, "—" projection, #BSTEP safety, forbidden safety ops) ===
    [Fact]
    public async Task R3_Property_NdofProjectionAndSafetyInvariantsHoldAcrossMorphologies()
    {
        var rng = new Random(0xB24002);
        for (int dof = 3; dof <= 11; dof++)
        {
            for (int trial = 0; trial < 20; trial++)
            {
                ushort mask = (ushort)(rng.Next(0, 1 << Math.Min(dof, 11)));
                var qSi = new double[dof];
                for (int j = 0; j < dof; j++) qSi[j] = (rng.NextDouble() * 2.0 - 1.0) * (((mask >> j) & 1) != 0 ? 1.5 : Math.PI);
                var disp = KukaBackendAndAxisProjection.ConvertSiJointsToDisplay(qSi, dof, mask);
                Assert.Equal(dof, disp.Length);
                var view = KukaBackendAndAxisProjection.ProjectKuka8DisplayView(disp, mask);
                Assert.Equal(8, view.Count);
                for (int slot = 0; slot < 8; slot++)
                {
                    if (slot < dof)
                    {
                        Assert.True(view[slot].Configured);
                        Assert.NotNull(view[slot].Value);
                        Assert.Equal(((mask >> slot) & 1) != 0 ? "mm" : "deg", view[slot].Unit);
                    }
                    else
                    {
                        Assert.False(view[slot].Configured);
                        Assert.Null(view[slot].Value);
                        Assert.Equal("—", view[slot].DisplayText);
                    }
                }
            }
        }

        var (tr, adapter) = await ConnectInMemoryAsync();
        using var _1 = tr; using var _2 = adapter;
        foreach (var badOp in new[] { "OVERRIDE_SAFETY", "BYPASS_SHIELD", "FORCE_ESTOP_CLEAR", "CLEAR_SHIELD_LATCH", "WELD_INJECT_RUNTIME_FAULT" })
        {
            var r = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = badOp });
            Assert.NotNull(r);
            Assert.False(r!.Payload.GetProperty("success").GetBoolean());
            Assert.Equal("FORBIDDEN_SAFETY_OVERRIDE", r.Payload.GetProperty("error").GetString());
        }
    }

    // === GROUP 3: FUZZ (>= 10,000 adversarial payloads -> 0 crash, 0 bypass, 100% fail-closed) ===
    [Fact]
    public async Task R3_Fuzz_10500AdversarialPayloads_ZeroCrashAndFailClosed()
    {
        var (tr, adapter) = await ConnectInMemoryAsync();
        using var _1 = tr; using var _2 = adapter;
        var rng = new Random(0xB24F022);
        string[] ops =
        [
            "", " ", "UNKNOWN_OP", "OVERRIDE_SAFETY", "BYPASS_ESTOP", "WELD_INJECT_RUNTIME_FAULT",
            "SET_MODE", "OVERRIDE", "JOG_BEGIN", "BWD_STEP", "WELD_RECIPE_UPSERT", "WELD_WEAVE_UPSERT",
            "IO_WRITE", "USER_SWITCH", "BACKUP_RESTORE", "BLOCK_SELECT", "PROG_SAVE"
        ];

        for (int i = 0; i < 10_500; i++)
        {
            string op = ops[rng.Next(ops.Length)];
            object payload = (i % 7) switch
            {
                0 => new { op, sim_mode = "INVALID_" + i },
                1 => new { op, override_pct = rng.Next(101, 1500) * 1.1 },
                2 => new { op, axis = rng.Next(12, 30), direction = rng.Next(2, 5), speed = rng.Next(6, 20) * 0.5 },
                3 => new { op, lease_ms = (ulong)rng.Next(251, 5000), speed_mm_s = 251.0 + rng.Next(0, 500) },
                4 => new { op, slot = rng.Next(0, 2) == 0 ? 0 : rng.Next(100, 500), weave_type = rng.Next(3, 20) },
                5 => new { op, pin = rng.Next(0, 2) == 0 ? 0 : rng.Next(65, 200), value = true },
                _ => new { op, role = "HACKER", passcode = "wrong", line_no = 0UL, backup_id = "../escape" }
            };
            var reply = await adapter.SendHmiRequestAsync("HMI_SIM", payload);
            Assert.NotNull(reply);
            Assert.Equal("HMI_SIM", reply!.Type);
            Assert.True(reply.Payload.TryGetProperty("success", out var okProp));
            Assert.False(okProp.GetBoolean(), $"Adversarial fuzz op={op} case={i % 7} unexpectedly succeeded!");
        }

        // Also fuzz TryValidateJoints3To11 with invalid lengths, strings, NaN/Inf tokens & ConvertSiJointsToDisplay non-finite
        foreach (int badLen in new[] { 0, 1, 2, 12, 20 })
            Assert.False(KukaBackendAndAxisProjection.TryValidateJoints3To11(JsonSerializer.SerializeToElement(new double[badLen]), out _));
        foreach (var badJson in new[] { "[\"NaN\",0,0]", "[0,\"Infinity\",0]", "[1e400,0,0]", "null", "{}" })
            Assert.False(KukaBackendAndAxisProjection.TryValidateJoints3To11(JsonDocument.Parse(badJson).RootElement, out _));
        Assert.False(KukaBackendAndAxisProjection.TryConvertSiJointsToDisplay([double.NaN, 0, 0], 3, 0, out _));
        Assert.False(KukaBackendAndAxisProjection.TryConvertSiJointsToDisplay([0, double.PositiveInfinity, 0], 3, 0, out _));
        Assert.False(KukaBackendAndAxisProjection.TryConvertSiJointsToDisplay([0, 0], 3, 0, out _));
    }

    // === GROUP 4: TIMING (F058 SuddenDisconnect reaction <= 250 ms across 50 runs) ===
    [Fact]
    public async Task R3_Timing_F058SuddenDisconnectReactionWithin250Ms()
    {
        var samplesMs = new List<double>(50);
        for (int i = 0; i < 50; i++)
        {
            using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
            Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
            Assert.NotNull(await adapter.GetStatusAsync());
            Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
            Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 }))!.Payload.GetProperty("success").GetBoolean());

            var sw = Stopwatch.StartNew();
            tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            var st = await adapter.GetStatusAsync();
            sw.Stop();

            Assert.Null(st);
            Assert.False(adapter.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
            Assert.True(adapter.LastSafetyBanner.MotionLocked);
            samplesMs.Add(sw.Elapsed.TotalMilliseconds);
        }

        samplesMs.Sort();
        double p99 = samplesMs[(int)Math.Floor(samplesMs.Count * 0.99)];
        double max = samplesMs[^1];
        Assert.True(p99 <= 250.0, $"F058 p99={p99:F2}ms > 250ms");
        Assert.True(max <= 250.0, $"F058 max={max:F2}ms > 250ms");
    }

    // === B24-DEBT01-U2B (1A): ManualT2/AUTO/AUT_EXT strictly forbid manual DO writes with zero wire leakage ===
    [Fact]
    public async Task R3_Unit_ManualT2ForbidsDigitalOutputWriteOnAdapterAndTranslator()
    {
        var (tr, adapter) = await ConnectInMemoryAsync();
        using var _1 = tr; using var _2 = adapter;

        // ManualT1 permits DO write and forwards SET_DIGITAL_OUTPUT_SAFE on the wire
        var ioT1 = await adapter.GetIoStateAsync();
        Assert.NotNull(ioT1);
        Assert.True(ioT1!.WritePermitted);
        var wrT1 = await adapter.SetIoOutputAsync(new HmiIoWriteRequest("DO", 3, true, "u2b-t1", 1, "SIM-map-r1", 1));
        Assert.NotNull(wrT1);
        Assert.True(wrT1!.Success == true);
        Assert.Contains("SET_DIGITAL_OUTPUT_SAFE", tr.SentCommands);

        // T2, AUT, AUT_EXT: WritePermitted MUST be false, both SetIoOutputAsync & HMI_SIM IO_WRITE MUST reject
        // MODE_FORBIDDEN_REQUIRES_T1 locally, and ZERO SET_DIGITAL_OUTPUT_SAFE wire commands may be emitted.
        uint seq = 2;
        foreach (var mode in new[] { "T2", "AUT", "AUT_EXT" })
        {
            var sw = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SET_MODE", sim_mode = mode });
            Assert.NotNull(sw);
            Assert.True(sw!.Payload.GetProperty("success").GetBoolean(), $"SET_MODE {mode} failed");

            var io = await adapter.GetIoStateAsync();
            Assert.NotNull(io);
            Assert.False(io!.WritePermitted);

            int doSentBefore = tr.SentCommands.Count(c => c == "SET_DIGITAL_OUTPUT_SAFE");
            var wr = await adapter.SetIoOutputAsync(new HmiIoWriteRequest("DO", 4, true, $"u2b-{mode}", seq++, "SIM-map-r1", seq));
            Assert.NotNull(wr);
            Assert.False(wr!.Success == true);
            Assert.Equal("MODE_FORBIDDEN_REQUIRES_T1", wr.Error);

            var simWr = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "IO_WRITE", pin = 5, value = true });
            Assert.NotNull(simWr);
            Assert.False(simWr!.Payload.GetProperty("success").GetBoolean());
            Assert.Equal("MODE_FORBIDDEN_REQUIRES_T1", simWr.Payload.GetProperty("error").GetString());

            Assert.Equal(doSentBefore, tr.SentCommands.Count(c => c == "SET_DIGITAL_OUTPUT_SAFE"));
        }
    }
}
