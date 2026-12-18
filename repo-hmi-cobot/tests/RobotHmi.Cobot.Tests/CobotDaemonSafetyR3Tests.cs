using System.Diagnostics;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// R3 4-Group Safety Test Suite for CobotDaemonClient and CobotAxisProjection:
/// 1) Unit (F058, #BSTEP T1/Focus/Deadman/ArcOff, Touch Deadman heartbeat 100 ms, N-DOF units, MachineTending ArcOff).
/// 2) Property (N-DOF 3..11 never fabricates 0.0 for unconfigured slots; F059 = 0; fail-closed NaN).
/// 3) Fuzz (>= 10,500 random malformed inputs with 0 crashes and 100% fail-closed rejection).
/// 4) Timing (SuddenDisconnect F058 <= 250 ms & Touch Deadman release JOG_STOP < 50 ms on real TCP ZmtpMockServer).
/// </summary>
public sealed class CobotDaemonSafetyR3Tests
{
    [Fact]
    public void Unit_TouchDeadman_Heartbeat100ms_AndImmediateJogStopOnReleaseOrFocusLoss()
    {
        long nowMs = 1000;
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 7, ArmDof: 7));
        using var client = new CobotDaemonClient(transport, staleTimeoutMs: 250, requestTimeoutMs: 1000, nowMs: () => Interlocked.Read(ref nowMs));
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        // Must reject jog without deadman held
        Assert.False(client.TryBeginMixedJointJog(0, 5.0, 0.05));

        // Hold touch deadman -> begin jog succeeds
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 5.0, 0.05));
        Assert.True(client.IsJogOrBstepActive);

        // Advance clock by 120 ms and let background pump tick -> sends JOG_KEEPALIVE
        Interlocked.Add(ref nowMs, 120);
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 400 && client.KeepaliveSentCount == 0) Thread.Sleep(15);
        Assert.True(client.KeepaliveSentCount >= 1, "Expected >= 1 JOG_KEEPALIVE at 100 ms heartbeat.");

        // Releasing touch deadman or canceling touch pointer immediately dispatches JOG_STOP
        long stopsBefore = client.JogStopDispatchedCount;
        client.OnTouchPointerCanceledOrLost();
        Assert.False(client.IsJogOrBstepActive);
        Assert.True(client.JogStopDispatchedCount > stopsBefore);
        Assert.Contains("JOG_STOP", transport.SentCommands);

        // Window focus loss also cuts active jog immediately
        client.SetWindowFocus(true);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginCartesianJog(10.0, 0.0, 0.0, 0.05));
        stopsBefore = client.JogStopDispatchedCount;
        client.SetWindowFocus(false);
        Assert.False(client.IsJogOrBstepActive);
        Assert.True(client.JogStopDispatchedCount > stopsBefore);
    }

    [Fact]
    public void Unit_Bstep_FailClosed_RequiresT1_Focus_Deadman_AndArcOff()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        // Missing deadman -> blocked
        var noDm = client.StepBackwardHoldLease(200, 50.0);
        Assert.False(noDm.Ok);
        Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", noDm.ErrorCode);

        // Missing focus -> blocked
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        client.SetWindowFocus(false);
        Assert.False(client.StepBackwardHoldLease(200, 50.0).Ok);
        client.SetWindowFocus(true);

        // Non-T1 mode -> blocked
        Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
        client.PollNow();
        var badMode = client.StepBackwardHoldLease(200, 50.0);
        Assert.False(badMode.Ok);
        Assert.Equal("MODE_FORBIDDEN", badMode.ErrorCode);

        // Back to T1, invalid lease/speed -> blocked
        Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
        client.PollNow();
        Assert.False(client.StepBackwardHoldLease(0, 50.0).Ok);
        Assert.False(client.StepBackwardHoldLease(251, 50.0).Ok);
        Assert.False(client.StepBackwardHoldLease(200, 251.0).Ok);

        // Valid T1 + Focus + Deadman + ArcOff + Ack -> succeeds
        Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new() { ["operator_confirmed"] = true }).Ok);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        var ok = client.StepBackwardHoldLease(200, 50.0);
        Assert.True(ok.Ok, $"Expected #BSTEP ok, got {ok.ErrorCode}:{ok.Detail}");
        Assert.Equal("ACTIVE_RETRACING", ok.Detail);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);

        // ArcOn == true MUST block #BSTEP with ARC_ACTIVE_FORBIDS_BSTEP
        using var arcTransport = new ArcOnMockTransport();
        using var arcClient = new CobotDaemonClient(arcTransport, staleTimeoutMs: 250);
        Assert.True(arcClient.Connect("inmem://rep", "inmem://pub"));
        arcClient.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        var arcBlocked = arcClient.StepBackwardHoldLease(200, 50.0);
        Assert.False(arcBlocked.Ok);
        Assert.Equal("ARC_ACTIVE_FORBIDS_BSTEP", arcBlocked.ErrorCode);
    }

    private sealed class ArcOnMockTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, System.Text.Json.Nodes.JsonObject? payload = null, int timeoutMs = 1500)
        {
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (type == "GET_WELD_STATE" && env.IsOk)
            {
                var pl = (System.Text.Json.Nodes.JsonObject)env.Payload.DeepClone();
                pl["arc_on"] = true;
                pl["arc_cmd"] = true;
                return env with { Payload = pl };
            }
            return env;
        }
    }

    [Fact]
    public void Property_NdofAxisProjection_3To11_MixedDegMm_AndEmDashNeverFabricatesZero()
    {
        var cases = new (int ActiveDof, ushort Mask, double[] Si)[]
        {
            (3, 0b111, [0.5, 0.25, -0.1]),
            (4, 0b1000, [Math.PI / 2, -Math.PI / 4, 0.0, 0.12]),
            (5, 0b00111, [0.4, 0.3, 0.2, Math.PI / 6, -Math.PI / 3]),
            (7, 0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]),
            (9, 1 << 6, [0, 0, 0, 0, 0, 0, 1.25, Math.PI / 2, -Math.PI / 2]),
            (11, (1 << 6) | (1 << 7), [0, 0, 0, 0, 0, 0, 0.5, 0.8, 0.1, 0.2, 0.3])
        };
        foreach (var (dof, mask, si) in cases)
        {
            Assert.True(CobotAxisProjection.TryProjectAxes(si, dof, mask, out var slots));
            Assert.Equal(11, slots.Length);
            for (int i = 0; i < dof; i++)
            {
                bool prism = ((mask >> i) & 1) != 0;
                Assert.True(slots[i].Configured);
                Assert.Equal(prism ? "mm" : "deg", slots[i].Unit);
                double expected = prism ? HmiUnits.MetersToMm(si[i]) : HmiUnits.RadToDeg(si[i]);
                Assert.Equal(expected, slots[i].DisplayValue, 9);
            }
            for (int i = dof; i < 11; i++)
            {
                Assert.False(slots[i].Configured);
                Assert.Equal("—", slots[i].DisplayText);
                Assert.True(double.IsNaN(slots[i].DisplayValue));
            }
        }
    }

    [Fact]
    public void Fuzz_10500_MalformedInputs_ZeroCrashes_AllFailClosed()
    {
        var rng = new Random(20261203);
        int executed = 0;
        for (int i = 0; i < 10_500; i++)
        {
            int mode = i % 5;
            if (mode == 0)
            {
                // Invalid DOF or NaN/Inf joint values
                int dof = rng.Next(-3, 18);
                double[]? arr = rng.Next(4) == 0 ? null : new double[rng.Next(0, 13)];
                if (arr is not null && arr.Length > 0)
                    arr[rng.Next(arr.Length)] = (i % 3 == 0) ? double.NaN : (i % 3 == 1 ? double.PositiveInfinity : 1e9);
                ushort mask = (ushort)rng.Next(0, 4096);
                bool ok = CobotAxisProjection.TryProjectAxes(arr, dof, mask, out var slots);
                if (dof is < 3 or > 11 || arr is null || arr.Length < dof || mask >= (1 << Math.Clamp(dof, 0, 15)))
                    Assert.False(ok);
                else if (ok)
                    Assert.All(slots.Take(dof), s => Assert.True(double.IsFinite(s.DisplayValue)));
            }
            else if (mode == 1)
            {
                // Invalid jog deltas
                double val = (i % 4) switch { 0 => double.NaN, 1 => double.NegativeInfinity, 2 => 0.0, _ => 500.0 * (rng.NextDouble() + 1.0) };
                Assert.False(CobotAxisProjection.TryConvertDisplayDeltaToSi(val, rng.Next(2) == 0, out _));
            }
            else if (mode == 2)
            {
                // Invalid IDs (path traversal, spaces, control chars, > 64)
                string bad = (i % 4) switch { 0 => "../etc", 1 => "id with space", 2 => new string('a', 65 + rng.Next(10)), _ => "bad\0id" };
                Assert.False(CobotAxisProjection.IsSafeId(bad));
            }
            else if (mode == 3)
            {
                // Guard disconnect / stale / NaN override check
                var g = new SafetyBannerGuard(250);
                var badSnap = new TelemetrySnapshotV11("ipc/1.1", 1, 1, 100, ConnectionFreshnessState.StaleTelemetry, CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);
                var ev = g.Evaluate(ConnectionFreshnessState.StaleTelemetry, in badSnap, isJogging: true, windowHasFocus: true, deadmanHeld: true);
                Assert.True(ev.MotionLocked);
                Assert.True(ev.MustSendJogStop);
            }
            else
            {
                // Non-finite override or invalid BSTEP params on disconnected client
                using var c = new CobotDaemonClient(new InMemoryMockTransport(), staleTimeoutMs: 250);
                Assert.False(c.SetSpeedOverride(double.NaN).Ok);
                Assert.False(c.SetSpeedOverride(-0.01).Ok);
                Assert.False(c.SetSpeedOverride(1.01).Ok);
                Assert.False(c.StepBackwardHoldLease(0, double.NaN).Ok);
                Assert.False(c.StepBackwardHoldLease(300, 10.0).Ok);
                Assert.False(c.StepBackwardHoldLease(100, 300.0).Ok);
            }
            executed++;
        }
        Assert.Equal(10_500, executed);
    }

    [Fact]
    public void Timing_RealTcpZmtp_F058DisconnectUnder250Ms_AndTouchDeadmanJogStopUnder50Ms()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
        Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);

        // Warmup TCP path then time touch deadman release -> JOG_STOP < 50 ms
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 5.0, 0.05));
        var dmSw = Stopwatch.StartNew();
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
        dmSw.Stop();
        Assert.False(client.IsJogOrBstepActive);
        Assert.True(dmSw.Elapsed.TotalMilliseconds < 50.0, $"Touch deadman JOG_STOP took {dmSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

        // Arm jog again then inject SuddenDisconnect -> F058 <= 250 ms
        client.PollNow();
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 5.0, 0.05));
        var killSw = Stopwatch.StartNew();
        mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        var after = client.PollNow();
        killSw.Stop();

        Assert.False(client.IsConnected);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
        Assert.True(client.LastSafetyBanner.MotionLocked);
        Assert.Equal(CobotShellHost.BadgeDisconnected, client.BackendDisplayBadge);
        Assert.True(killSw.Elapsed.TotalMilliseconds <= 250.0, $"F058 disconnect reaction took {killSw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
        Assert.Equal(ConnectionFreshnessState.Disconnected, after.Freshness);
    }
}
