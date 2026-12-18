using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.Bridge;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using Xunit;

namespace RobotController.Tests.Hmi.Bridge;

public sealed class KukaSdk011UpgradeTests
{
    private sealed class TimeoutAndLogbookSpyTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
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
                pl["last_logbook_message"] = new string('K', LongWave8Len);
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
    public async Task KukaAdapter_PropagatesRequestAndPollTimeouts_AndPreservesLongWave8Logbook()
    {
        using var spy = new TimeoutAndLogbookSpyTransport { LongWave8Len = 300 };
        using var adapter = new GenericDaemonIpcAdapter(spy, staleTimeoutMs: 180, requestTimeoutMs: 720);

        Assert.True(await adapter.ConnectAsync("mock://rep", "mock://pub"));
        Assert.NotNull(await adapter.GetStatusAsync());
        Assert.NotNull(adapter.LastSnapshot.Wave8);
        Assert.Equal(300, adapter.LastSnapshot.Wave8!.LastLogbookMessage.Length);

        var io = await adapter.GetIoStateAsync();
        Assert.NotNull(io);
        Assert.Equal(720, spy.LastTimeoutFor("GET_DIGITAL_IO_BANK"));

        var ack = adapter.Client.SendRaw("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }, 720);
        Assert.True(ack.IsOk, ack.ErrorDetail);
        adapter.SetWindowFocus(true);
        adapter.SetDeadmanHeld(true);
        var bstep = await adapter.BackwardStepAsync();
        Assert.NotNull(bstep);
        Assert.True(bstep!.Success, bstep.Error);
        Assert.Equal(720, spy.LastTimeoutFor("STEP_BACKWARD_HOLD_LEASE"));

        adapter.SetDeadmanHeld(false);
        var jogStopTimeout = spy.LastTimeoutFor("JOG_STOP");
        Assert.NotNull(jogStopTimeout);
        Assert.InRange(jogStopTimeout!.Value, 50, 180);
    }

    [Fact]
    public async Task KukaAdapter_Disconnect_IsNonBlocking_DuringInFlightLongRpc()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true));
        mock.Start();
        int mockRepPort = new Uri(mock.RepEndpoint).Port;
        using var proxy = new StallingTcpProxy(mockRepPort);
        using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 3000);

        Assert.True(await adapter.ConnectAsync($"tcp://127.0.0.1:{proxy.ListenPort}", mock.PubEndpoint));
        Assert.NotNull(await adapter.GetStatusAsync());
        adapter.SetWindowFocus(true);
        adapter.SetDeadmanHeld(true);

        proxy.Stall = true;
        var inFlight = Task.Run(() => adapter.BackwardStepAsync());
        Assert.True(proxy.StalledRequestSeen.Wait(2000), "Proxy did not observe in-flight STEP_BACKWARD_HOLD_LEASE request");

        var sw = Stopwatch.StartNew();
        adapter.Disconnect();
        sw.Stop();
        Assert.True(sw.ElapsedMilliseconds < 400, $"Kuka Disconnect() blocked {sw.ElapsedMilliseconds} ms during in-flight RPC");

        var completed = await Task.WhenAny(inFlight, Task.Delay(1000));
        Assert.Same(inFlight, completed);
    }
}
