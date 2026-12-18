using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Studio.Bridge;
using Xunit;

namespace RobotHmi.Studio.Tests;

public sealed class StudioSdk011UpgradeTests
{
    private sealed class TimeoutAndLogbookSpyTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private readonly object _gate = new();
        private readonly List<(string Type, int TimeoutMs)> _calls = [];
        public int LongWave8Len { get; set; }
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

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            lock (_gate) _calls.Add((type, timeoutMs));
            var env = _inner.SendRequest(type, correlationId, payload, timeoutMs);
            if (LongWave8Len > 0 && type == "GET_WAVE8_CELL_OPS_STATE" && env.IsOk)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["last_logbook_message"] = new string('S', LongWave8Len);
                return env with { Payload = pl };
            }
            return env;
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

    [Fact]
    public void StudioDaemonSession_PreservesFullLongWave8Logbook_AndPropagatesRequestTimeoutToTypedWrappers()
    {
        using var spy = new TimeoutAndLogbookSpyTransport { LongWave8Len = 300 };
        using var session = new StudioDaemonSession(spy, staleTimeoutMs: 250, requestTimeoutMs: 777);

        Assert.True(session.Connect("mock://rep", "mock://pub"));
        Assert.NotNull(session.LastSnapshot.Wave8);
        Assert.Equal(300, session.LastSnapshot.Wave8!.LastLogbookMessage.Length);

        spy.LongWave8Len = 1024;
        var s1024 = session.PollNow();
        Assert.Equal(ConnectionFreshnessState.ConnectedFresh, s1024.Freshness);
        Assert.Equal(1024, s1024.Wave8!.LastLogbookMessage.Length);

        spy.LongWave8Len = 1025;
        var s1025 = session.PollNow();
        Assert.Equal(ConnectionFreshnessState.StaleTelemetry, s1025.Freshness);
        Assert.True(session.LastSafetyBanner.MotionLocked);

        spy.LongWave8Len = 0;
        Assert.Equal(ConnectionFreshnessState.ConnectedFresh, session.PollNow().Freshness);
        _ = session.GetModelRegistry();
        Assert.Equal(777, spy.LastTimeoutFor("GET_MODEL_REGISTRY"));

        _ = session.GetSkillTemplateState("t_u2");
        Assert.Equal(777, spy.LastTimeoutFor("GET_SKILL_TEMPLATE_STATE"));
    }

    [Fact]
    public async Task StudioDaemonSession_Disconnect_IsNonBlocking_DuringInFlightLongRpc()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true));
        mock.Start();
        int mockRepPort = new Uri(mock.RepEndpoint).Port;
        using var proxy = new StallingTcpProxy(mockRepPort);
        using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 3000);

        Assert.True(session.Connect($"tcp://127.0.0.1:{proxy.ListenPort}", mock.PubEndpoint));

        proxy.Stall = true;
        var inFlight = Task.Run(() => session.SendCommand("GET_DATAPLANE_STATE", null, timeoutMs: 3000));
        Assert.True(proxy.StalledRequestSeen.Wait(2000), "Proxy did not observe in-flight RPC");

        var sw = Stopwatch.StartNew();
        session.Disconnect();
        sw.Stop();
        Assert.True(sw.ElapsedMilliseconds < 400, $"Studio Disconnect() blocked {sw.ElapsedMilliseconds} ms during in-flight RPC");

        var completed = await Task.WhenAny(inFlight, Task.Delay(1000));
        Assert.Same(inFlight, completed);
    }
}
