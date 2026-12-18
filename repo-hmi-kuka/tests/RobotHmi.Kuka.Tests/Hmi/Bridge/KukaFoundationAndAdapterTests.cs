using System.Diagnostics;
using System.IO;
using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;

namespace RobotController.Tests.Hmi.Bridge;

public sealed class KukaFoundationAndAdapterTests
{
    private static HmiLaunchOptions LoopbackOpts(string req, string sub) =>
        new(HmiMode.Approved, HmiBackendKind.CoreSim, Path.Combine(Path.GetTempPath(), "kuka-u2a-" + Guid.NewGuid().ToString("N")), req, sub);

    [Theory]
    [InlineData("SimulatedDrive", null, false, "sim", "[SIM]")]
    [InlineData("FirmwareSimulator", null, false, "sim", "[SIM]")]
    [InlineData("SIMULATED_DRIVE", "SIMULATED", false, "sim", "[SIM]")]
    [InlineData("SimulatedDrive", "SIMULATED", true, "sim", "[UNKNOWN]")]
    [InlineData("CiA402Drive", null, false, "cia402_hw", "[UNVALIDATED — CiA-402]")]
    [InlineData("CiA402Drive", "ETHERCAT_CIA402", true, "cia402_hw", "[HW — CiA-402]")]
    [InlineData("Smc606IecDrive", "SMC606_STREAM", false, "smc606_stream", "[UNVALIDATED — SMC606]")]
    [InlineData("SMC606_IEC", "SMC606_STREAM", true, "smc606_stream", "[HW — SMC606]")]
    [InlineData("STM32", null, false, null, "[UNKNOWN]")]
    [InlineData("UNKNOWN", null, false, null, "[UNKNOWN]")]
    public void HardLock1_ResolvesBackendKindAndTruthfulBadgeFailClosed(
        string driver, string? explicitKind, bool hardwareValidated, string? expectedKind, string expectedBadge)
    {
        var kind = KukaBackendAndAxisProjection.ResolveBackendKind(driver, explicitKind);
        Assert.Equal(expectedKind, kind);
        Assert.Equal(expectedBadge, KukaBackendAndAxisProjection.FormatBackendBadge(kind, hardwareValidated));
    }

    [Fact]
    public void HardLock3_ProjectKuka8DisplayView_ShowsDashForUnconfiguredAndMixedUnits()
    {
        // 4-DOF SCARA: A1..A3 revolute (rad), A4 prismatic (m)
        double[] scaraSi = [Math.PI / 2.0, 0.0, -Math.PI / 4.0, 0.125];
        var disp = KukaBackendAndAxisProjection.ConvertSiJointsToDisplay(scaraSi, activeJoints: 4, jointKindMask11: 0b1000);
        Assert.Equal(4, disp.Length);
        Assert.InRange(Math.Abs(disp[0] - 90.0), 0.0, 1e-9);
        Assert.InRange(Math.Abs(disp[3] - 125.0), 0.0, 1e-9);

        var view = KukaBackendAndAxisProjection.ProjectKuka8DisplayView(disp, jointKindMask11: 0b1000);
        Assert.Equal(8, view.Count);
        Assert.True(view[0].Configured); Assert.Equal("deg", view[0].Unit);
        Assert.True(view[3].Configured); Assert.Equal("mm", view[3].Unit);
        for (int i = 4; i < 8; i++)
        {
            Assert.False(view[i].Configured);
            Assert.Null(view[i].Value);
            Assert.Equal("—", view[i].DisplayText);
        }
    }

    [Fact]
    public async Task GenericDaemonIpcAdapter_ConnectsViaTcpZmtpMockServer_SupportsAll4ModesAndNdofAndB1B2()
    {
        using var srv = new ZmtpMockServer(new MockServerOptions(StartHomed: true));
        srv.Start();
        using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, LoopbackOpts(srv.RepEndpoint, srv.PubEndpoint), a => a());

        await session.ConnectAsync();
        Assert.Equal(HmiSourceQuality.Valid, session.Quality);
        Assert.Equal("[SIM]", session.BackendDisplayBadge);
        Assert.Contains("[SIM]", session.Message);

        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh);

        // Hard-lock #2: T2 and AUT_EXT must NOT crash session
        foreach (var mode in new[] { "T2", "AUT", "AUT_EXT", "T1" })
        {
            await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = mode });
            Assert.True(session.Runtime.Fresh);
            Assert.Equal(mode, session.Runtime.Facts!.Value.GetProperty("sim_mode").GetString());
        }

        // Hard-lock #3: switch to 5-DOF Gantry PPPRR and verify 5 joints + 3 dashes
        await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "ndof_gantry_ppprr_5dof" });
        Assert.True(session.Runtime.Fresh);
        Assert.Equal(5, session.Runtime.Facts!.Value.GetProperty("joints").GetArrayLength());
        var view = session.Runtime.ProjectKuka8DisplayView();
        Assert.Equal("mm", view[0].Unit);
        Assert.Equal("mm", view[2].Unit);
        Assert.Equal("deg", view[3].Unit);
        Assert.Equal("—", view[5].DisplayText);
        Assert.Equal("—", view[7].DisplayText);

        // Verify direct IIpcClientService.GetIoStateAsync + SetIoOutputAsync in T1 + BackwardStepAsync (fail-closed without ack)
        var ioSnap = await adapter.GetIoStateAsync();
        Assert.NotNull(ioSnap);
        Assert.True(ioSnap!.Success && ioSnap.WritePermitted);
        var ioWriteOk = await adapter.SetIoOutputAsync(new HmiIoWriteRequest("OUTPUT", 4, true, adapter.SourceSession, 1, "SIM-map-r1", ioSnap.Sequence));
        Assert.NotNull(ioWriteOk);
        Assert.True(ioWriteOk!.Success);
        var bstepBlocked = await adapter.BackwardStepAsync();
        Assert.NotNull(bstepBlocked);
        Assert.False(bstepBlocked!.Success);
    }

    [Fact]
    public async Task GenericDaemonIpcAdapter_EnforcesF058SuddenDisconnectAndFocusLossWithin250Ms()
    {
        using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
        Assert.NotNull(await adapter.GetStatusAsync());

        // JOG_BEGIN without ENABLE must be rejected fail-closed
        var jogBlocked = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 });
        Assert.False(jogBlocked!.Payload.GetProperty("success").GetBoolean());

        // Explicit ENABLE -> JOG_BEGIN succeeds and survives SYNC while focus+deadman held
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
        var jogRes = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 });
        Assert.NotNull(jogRes);
        Assert.True(jogRes!.Payload.GetProperty("success").GetBoolean());
        Assert.True(adapter.IsJogOrBstepActive);
        var syncWhileJog = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SYNC" });
        Assert.NotNull(syncWhileJog);
        Assert.True(adapter.IsJogOrBstepActive);

        var focusEval = adapter.NotifyWindowFocusOrDeadman(windowHasFocus: false, deadmanHeld: true);
        Assert.True(focusEval.MotionLocked);
        Assert.True(focusEval.MustSendJogStop);
        Assert.Contains("JOG_STOP", tr.SentCommands);
        Assert.False(adapter.IsJogOrBstepActive);

        // Re-enable focus + ENABLE, start jog again, inject SuddenDisconnect -> UNKNOWN/DISCONNECTED <= 250 ms
        adapter.SetWindowFocus(true);
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 }))!.Payload.GetProperty("success").GetBoolean());
        var sw = Stopwatch.StartNew();
        tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        var deadStatus = await adapter.GetStatusAsync();
        sw.Stop();

        Assert.Null(deadStatus);
        Assert.False(adapter.IsConnected);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
        Assert.True(adapter.LastSafetyBanner.MotionLocked);
        Assert.True(sw.ElapsedMilliseconds <= 250, $"F058 reaction exceeded 250ms: {sw.ElapsedMilliseconds}ms");
    }

    [Fact]
    public async Task R3Fix1_ClosesRbacBypass_F059Override1Pct_Reconnect_Stale250Ms_AndDoIo()
    {
        using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        string ws = System.IO.Path.Combine(System.IO.Path.GetTempPath(), $"kuka_fix1_{Guid.NewGuid():N}");
        System.IO.Directory.CreateDirectory(ws);
        var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "inmem://rep", "inmem://pub");
        using var session = new HmiSessionContext(adapter, opts, a => a());

        // 1) Connect -> Disconnect -> Reconnect MUST succeed with a fresh SourceSession (BLOCKER-4)
        await session.ConnectAsync();
        Assert.True(session.State.IsConnected);
        string firstSession = adapter.SourceSession;
        session.Disconnect();
        Assert.False(session.State.IsConnected);
        await session.ConnectAsync();
        Assert.True(session.State.IsConnected);
        Assert.NotEqual(firstSession, adapter.SourceSession);
        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh);

        // 2) RBAC bypass blocked (BLOCKER-1): no hardcoded passcodes, invalid role & empty SET_MODE rejected
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CONTEXT", role = "SafetyAdmin" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CONTEXT", role = "Expert" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CONTEXT", role = "HACKER", passcode = "x" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SET_MODE" }))!.Payload.GetProperty("success").GetBoolean());

        // 3) F059 Override safety (BLOCKER-2): value=1 means 1% (0.01), NEVER 100% (1.0)!
        var ov1 = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "OVERRIDE", value = 1 });
        Assert.True(ov1!.Payload.GetProperty("success").GetBoolean());
        Assert.InRange(ov1.Payload.GetProperty("override_pct").GetDouble(), 0.0099, 0.0101);
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "OVERRIDE", value = 101 }))!.Payload.GetProperty("success").GetBoolean());

        // 4) BLOCKER-5: ENABLE without bool fails closed; JOG_BEGIN rejects out-of-range speed without clamping
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 9.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1 }))!.Payload.GetProperty("success").GetBoolean());

        // 5) MAJOR-3/5: SetIoOutputAsync accepts "DO" (SmartHMI) and returns Metadata on rejection
        var ioDo = await adapter.SetIoOutputAsync(new HmiIoWriteRequest("DO", 4, true, adapter.SourceSession, 1, "SIM-map-r1", 1));
        Assert.True(ioDo is { Success: true, Accepted: true, Metadata.IsValid: true });
        var ioDi = await adapter.SetIoOutputAsync(new HmiIoWriteRequest("DI", 4, true, adapter.SourceSession, 1, "SIM-map-r1", 1));
        Assert.True(ioDi is { Success: false, Metadata.IsValid: true });

        // 6) MAJOR-1: StatusPayload missing protocol version for generic daemon fails closed; conflicting driver/backend fails closed
        var noVer = new StatusPayload { HmiMeta = new HmiMetadata { Schema = 1, SourceSession = "S", SourceSequence = 1, ContextRevision = 1, CapabilityRevision = 1, Quality = "VALID" }, DriverName = "SimulatedDrive", HmiCapabilities = new() { ["sim"] = true } };
        Assert.False(KukaBackendAndAxisProjection.IsAllowedStatusBackend(noVer, out _));
        Assert.Null(KukaBackendAndAxisProjection.ResolveBackendKind("SimulatedDrive", "cia402_hw"));

        // 7) BLOCKER-3: Stalled/frozen daemon (> 250 ms) triggers fail-closed disconnect <= 250 ms
        tr.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 600);
        var sw = Stopwatch.StartNew();
        var stalled = await adapter.GetStatusAsync();
        sw.Stop();
        Assert.Null(stalled);
        Assert.True(sw.ElapsedMilliseconds <= 250, $"F058 stalled timeout took {sw.ElapsedMilliseconds}ms > 250ms");
    }

    [Fact]
    public async Task GenericDaemonIpcAdapter_BlocksSafetyOverrideAndAutoDigitalOutput()
    {
        using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
        Assert.NotNull(await adapter.GetStatusAsync());

        var bypass = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_INJECT_RUNTIME_FAULT" });
        Assert.NotNull(bypass);
        Assert.False(bypass!.Payload.GetProperty("success").GetBoolean());

        // Switch to AUTO -> SetIoOutputAsync must fail-closed
        await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SET_MODE", sim_mode = "AUT" });
        Assert.NotNull(await adapter.GetStatusAsync());
        var ioWrite = await adapter.SetIoOutputAsync(new HmiIoWriteRequest("OUTPUT", 4, true, adapter.SourceSession, 1, "SIM-map-r1", 1));
        Assert.NotNull(ioWrite);
        Assert.False(ioWrite!.Success ?? true);
    }
}
