using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Text.Json.Nodes;
using Avalonia.Headless.XUnit;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

public sealed class CobotSdk011UpgradeTests
{
    private const string EmptySha256 = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855";

    private sealed class Sdk011SpyTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private readonly object _gate = new();
        private readonly List<(string Type, int TimeoutMs)> _calls = [];
        public int LongWave8Len { get; set; }
        public string? OverrideCompileSha { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();

        public int? LastTimeoutFor(string type)
        {
            lock (_gate)
            {
                for (int i = _calls.Count - 1; i >= 0; i--)
                    if (_calls[i].Type == type) return _calls[i].TimeoutMs;
                return null;
            }
        }

        public int CountOf(string type) { lock (_gate) return _calls.Count(c => c.Type == type); }

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            lock (_gate) _calls.Add((type, timeoutMs));
            var env = _inner.SendRequest(type, correlationId, payload, timeoutMs);
            if (LongWave8Len > 0 && type == "GET_WAVE8_CELL_OPS_STATE" && env.IsOk)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["last_logbook_message"] = new string('C', LongWave8Len);
                return env with { Payload = pl };
            }
            if (OverrideCompileSha is not null && type == "COMPILE_BURST_PROGRAM" && env.IsOk)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["source_sha256"] = OverrideCompileSha;
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class CallbackActionTechPack(string id, Action? onEmergency) : ITechPack
    {
        private readonly object _gate = new();
        private readonly List<CellOperatingMode> _modes = [];
        public int CallCount { get { lock (_gate) return _modes.Count; } }
        public IReadOnlyList<CellOperatingMode> ModesReceived { get { lock (_gate) return [.. _modes]; } }
        public TechPackDescriptor Descriptor { get; } = new(id, id, "0.1.1", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor($"cobot/{id}", id, "TechPack", HmiUserRole.Operator));
        public ValueTask OnActivatedAsync(CancellationToken ct = default) => ValueTask.CompletedTask;
        public ValueTask OnDeactivatedAsync(CancellationToken ct = default) => ValueTask.CompletedTask;
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneBuilder) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct = default)
        {
            lock (_gate) _modes.Add(newMode);
            onEmergency?.Invoke();
            return ValueTask.CompletedTask;
        }
    }

    private sealed class StallingTcpProxy : IDisposable
    {
        private readonly TcpListener _listener;
        private readonly int _targetPort;
        private readonly CancellationTokenSource _cts = new();
        private volatile bool _stall;
        private readonly ManualResetEventSlim _stalledReqSeen = new(false);
        public int ListenPort => ((IPEndPoint)_listener.LocalEndpoint).Port;
        public ManualResetEventSlim StalledRequestSeen => _stalledReqSeen;
        public bool Stall { get => _stall; set => _stall = value; }

        public StallingTcpProxy(int targetPort)
        {
            _targetPort = targetPort;
            _listener = new TcpListener(IPAddress.Loopback, 0);
            _listener.Start();
            _ = Task.Run(AcceptLoopAsync);
        }

        private async Task AcceptLoopAsync()
        {
            try
            {
                while (!_cts.IsCancellationRequested)
                {
                    var cli = await _listener.AcceptTcpClientAsync(_cts.Token).ConfigureAwait(false);
                    _ = Task.Run(() => RelayAsync(cli));
                }
            }
            catch { }
        }

        private async Task RelayAsync(TcpClient cli)
        {
            using (cli)
            using (var srv = new TcpClient())
            {
                try
                {
                    await srv.ConnectAsync(IPAddress.Loopback, _targetPort, _cts.Token).ConfigureAwait(false);
                    var cs = cli.GetStream();
                    var ss = srv.GetStream();
                    var up = Task.Run(async () =>
                    {
                        var buf = new byte[4096];
                        try
                        {
                            while (!_cts.IsCancellationRequested)
                            {
                                int n = await cs.ReadAsync(buf, _cts.Token).ConfigureAwait(false);
                                if (n <= 0) break;
                                if (_stall) _stalledReqSeen.Set();
                                await ss.WriteAsync(buf.AsMemory(0, n), _cts.Token).ConfigureAwait(false);
                            }
                        }
                        catch { }
                    });
                    var down = Task.Run(async () =>
                    {
                        var buf = new byte[4096];
                        try
                        {
                            while (!_cts.IsCancellationRequested)
                            {
                                int n = await ss.ReadAsync(buf, _cts.Token).ConfigureAwait(false);
                                if (n <= 0) break;
                                while (_stall && !_cts.IsCancellationRequested)
                                    await Task.Delay(15, _cts.Token).ConfigureAwait(false);
                                await cs.WriteAsync(buf.AsMemory(0, n), _cts.Token).ConfigureAwait(false);
                            }
                        }
                        catch { }
                    });
                    await Task.WhenAny(up, down).ConfigureAwait(false);
                }
                catch { }
            }
        }

        public void Dispose()
        {
            _cts.Cancel();
            try { _listener.Stop(); } catch { }
            _stalledReqSeen.Dispose();
            _cts.Dispose();
        }
    }

    [AvaloniaFact]
    public async Task CobotShellHost_StopsRemainingTechPacks_WhenSessionChangesMidLoop()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub");
        var snap = client.PollTelemetrySnapshot(250, includeWave78: true);

        using var vp = new RobotHmi.Cobot.Viewport3D.AvaloniaOpenGlViewportAdapter();
        var host = new CobotShellHost(vp);

        bool notifiedDisc = false;
        var pack1 = new CallbackActionTechPack("pack.u2.first", () =>
        {
            if (notifiedDisc) return;
            notifiedDisc = true;
            // Synchronously invalidate session mid-foreach; NotifyDisconnect notifies pack1 & pack2 once (count=1 for pack2)
            host.NotifyDisconnect(wasJogging: false, waitForTechPacks: true);
        });
        var pack2 = new CallbackActionTechPack("pack.u2.second", null);
        host.RegisterTechPack(pack1, ["ipc/1.1"]);
        host.RegisterTechPack(pack2, ["ipc/1.1"]);

        // 1) Session change mid-foreach MUST break before invoking pack2 a second time for the invalidated tick (1, not 2!)
        var autoEstopSnap = snap with { OperatingMode = CellOperatingMode.Auto, IoState = snap.IoState! with { EstopActive = true } };
        await host.ProcessTelemetryTickAsync(autoEstopSnap);

        Assert.Equal(2, pack1.CallCount);
        Assert.Equal(1, pack2.CallCount);

        // 2) Newer tick arriving mid-foreach (increments _tickGen) skips remaining packs for stale tick
        var host2 = new CobotShellHost(vp);
        Task? newerTickTask = null;
        var tickPack1 = new CallbackActionTechPack("pack.u2.tick1", () =>
        {
            if (newerTickTask is not null) return;
            newerTickTask = host2.ProcessTelemetryTickAsync(snap).AsTask();
        });
        var tickPack2 = new CallbackActionTechPack("pack.u2.tick2", null);
        host2.RegisterTechPack(tickPack1, ["ipc/1.1"]);
        host2.RegisterTechPack(tickPack2, ["ipc/1.1"]);
        var estopSnap = snap with { IoState = snap.IoState! with { EstopActive = true } };
        await host2.ProcessTelemetryTickAsync(estopSnap);
        Assert.NotNull(newerTickTask);
        await newerTickTask!;
        Assert.Equal(1, tickPack1.CallCount);
        Assert.Equal(0, tickPack2.CallCount);
    }

    [AvaloniaFact]
    public void Preflight_SendCompileAndBco_RejectsEmptyAndBlankShaStrict_AndAcceptsExactInlineSha()
    {
        using var spy = new Sdk011SpyTransport();
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 250, requestTimeoutMs: 650);
        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            win.Show();
            Assert.True(client.Connect("mock://rep", "mock://pub"));
            Assert.True(client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            win.ShellHost.SetUserRole(HmiUserRole.Expert);
            win.SyncNavAccessGates();
            _ = client.PollNow();
            Avalonia.Threading.Dispatcher.UIThread.RunJobs();
            var ws = win.PolyScopePanel;
            var bar = ws.BurstBar;

            var prog = new SkillFlowTreeModel { ProgramId = "u2_strict_sha_prog", ModuleName = "U2_STRICT" };
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveJ, "n1"));
            ws.ReplaceTreeContents(prog);
            Assert.True(ws.EditorEngine.TryExportCompileSkillFlowJson(out var json, out _, out _));

            // 1) Legacy EmptySha256 quirk MUST be rejected strictly with 0 SELECT_PROGRAM_BCO RPCs
            int bcoBefore = spy.CountOf("SELECT_PROGRAM_BCO");
            spy.OverrideCompileSha = EmptySha256;
            Assert.False(bar.CompileAndSelectBco(true));
            Assert.Equal("SOURCE_SHA_MISMATCH", bar.LastErrorCode);
            Assert.Equal(bcoBefore, spy.CountOf("SELECT_PROGRAM_BCO"));

            // 2) Blank source_sha256 MUST also be rejected fail-closed at DTO decode (0 SELECT_PROGRAM_BCO RPCs)
            spy.OverrideCompileSha = "";
            Assert.False(bar.CompileAndSelectBco(true));
            Assert.Equal("INVALID_PAYLOAD", bar.LastErrorCode);
            Assert.Equal(bcoBefore, spy.CountOf("SELECT_PROGRAM_BCO"));

            // 3) SDK 0.1.1 mock returns exact inline SHA -> succeeds with exact 64-hex SHA matching exported json
            spy.OverrideCompileSha = null;
            Assert.True(bar.CompileAndSelectBco(true), bar.LastErrorCode);
            string expectedSha = Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(System.Text.Encoding.UTF8.GetBytes(json))).ToLowerInvariant();
            Assert.Equal(expectedSha, bar.CompiledSourceSha256, ignoreCase: true);
        }
        finally
        {
            win.Close();
        }
    }

    [Fact]
    public void CobotDaemonClient_PreservesFullLongWave8Logbook_AndPropagatesRequestTimeoutToBstep()
    {
        using var spy = new Sdk011SpyTransport { LongWave8Len = 300 };
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 250, requestTimeoutMs: 650);
        Assert.True(client.Connect("mock://rep", "mock://pub"));
        Assert.NotNull(client.LastSnapshot.Wave8);
        Assert.Equal(300, client.LastSnapshot.Wave8!.LastLogbookMessage.Length);

        spy.LongWave8Len = 1024;
        var snap1024 = client.PollNow();
        Assert.Equal(ConnectionFreshnessState.ConnectedFresh, snap1024.Freshness);
        Assert.Equal(1024, snap1024.Wave8!.LastLogbookMessage.Length);

        spy.LongWave8Len = 1025;
        var snap1025 = client.PollNow();
        Assert.Equal(ConnectionFreshnessState.StaleTelemetry, snap1025.Freshness);
        Assert.True(client.LastSafetyBanner.MotionLocked);

        // Restore valid logbook & verify requestTimeoutMs propagation on BSTEP wrappers
        spy.LongWave8Len = 0;
        Assert.Equal(ConnectionFreshnessState.ConnectedFresh, client.PollNow().Freshness);
        _ = client.GetBackwardTraceState();
        Assert.Equal(650, spy.LastTimeoutFor("GET_BACKWARD_TRACE_STATE"));

        client.SetWindowFocus(true);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        _ = client.StepBackwardHoldLease(200, 50.0);
        Assert.Equal(650, spy.LastTimeoutFor("STEP_BACKWARD_HOLD_LEASE"));
    }

    [Fact]
    public async Task CobotDaemonClient_Disconnect_IsNonBlocking_DuringInFlightLongRpc()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true));
        mock.Start();
        int mockRepPort = new Uri(mock.RepEndpoint).Port;
        using var proxy = new StallingTcpProxy(mockRepPort);
        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 3000);

        Assert.True(client.Connect($"tcp://127.0.0.1:{proxy.ListenPort}", mock.PubEndpoint));

        proxy.Stall = true;
        var inFlight = Task.Run(() => client.SendCommand("GET_DATAPLANE_STATE"));
        Assert.True(proxy.StalledRequestSeen.Wait(2000), "Proxy did not observe in-flight RPC");

        var sw = Stopwatch.StartNew();
        client.Disconnect();
        sw.Stop();
        Assert.True(sw.ElapsedMilliseconds < 400, $"Cobot Disconnect() blocked {sw.ElapsedMilliseconds} ms during in-flight RPC");

        var completed = await Task.WhenAny(inFlight, Task.Delay(1000));
        Assert.Same(inFlight, completed);
    }
}
