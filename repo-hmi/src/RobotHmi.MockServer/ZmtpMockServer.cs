using System.Buffers.Binary;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.MockServer;

public sealed class ZmtpMockServer : IDisposable
{
    private readonly object _clientsSync = new();
    private readonly List<TcpClient> _allClients = [], _readyPubClients = [];
    private readonly HashSet<Task> _workers = [];
    private readonly MockServerOptions _options;
    private TcpListener? _repListener, _pubListener;
    private CancellationTokenSource? _cts;
    private Task? _repTask, _pubTask;
    private bool _stopping;
    public DeterministicMockCellState State { get; }
    public MockFaultInjector Faults => State.Faults;
    public string RepEndpoint { get; private set; } = "";
    public string PubEndpoint { get; private set; } = "";
    public bool IsRunning => _cts is { IsCancellationRequested: false };
    public ZmtpMockServer(MockServerOptions? options = null)
    { _options = options ?? new MockServerOptions(); State = new DeterministicMockCellState(_options); Faults.ScenarioChanged += OnScenarioChanged; }
    public void Start()
    {
        if (IsRunning) return;
        lock (_clientsSync) _stopping = false;
        var cts = new CancellationTokenSource();
        var ct = cts.Token;
        var rep = new TcpListener(IPAddress.Loopback, 0); var pub = new TcpListener(IPAddress.Loopback, 0);
        rep.Start(); pub.Start();
        _cts = cts; _repListener = rep; _pubListener = pub;
        RepEndpoint = $"tcp://127.0.0.1:{((IPEndPoint)rep.LocalEndpoint).Port}";
        PubEndpoint = $"tcp://127.0.0.1:{((IPEndPoint)pub.LocalEndpoint).Port}";
        _repTask = Task.Run(() => AcceptLoopAsync(rep, isRep: true, ct));
        _pubTask = Task.Run(() => AcceptLoopAsync(pub, isRep: false, ct));
    }
    public void Stop()
    {
        lock (_clientsSync) _stopping = true;
        var cts = _cts; _cts = null;
        try { cts?.Cancel(); } catch { }
        try { _repListener?.Stop(); } catch { } try { _pubListener?.Stop(); } catch { }
        ForceDisconnectAllClients();
        try { _repTask?.Wait(1000); } catch { } try { _pubTask?.Wait(1000); } catch { }
        Task[] ws; lock (_clientsSync) ws = [.. _workers];
        try { if (ws.Length > 0) Task.WhenAll(ws).Wait(1000); } catch { }
        try { cts?.Dispose(); } catch { }
        _repListener = _pubListener = null; _repTask = _pubTask = null;
    }
    public void ForceDisconnectAllClients()
    {
        List<TcpClient> all;
        lock (_clientsSync) { all = [.. _allClients]; _allClients.Clear(); _readyPubClients.Clear(); }
        foreach (var c in all) { try { c.Client.LingerState = new LingerOption(true, 0); c.Close(); c.Dispose(); } catch { } }
    }
    public void PublishEvent(IpcEnvelopeDto env)
    {
        byte[] bytes = SerializeEnvelopeUtf8(env); List<TcpClient> subs;
        lock (_clientsSync) subs = [.. _readyPubClients];
        foreach (var c in subs) { try { lock (c) WriteFrame(c.GetStream(), 0x00, bytes); } catch { RemoveClient(c); } }
    }
    public void Dispose() { Faults.ScenarioChanged -= OnScenarioChanged; Stop(); }
    private void OnScenarioChanged(MockFaultScenario sc)
    {
        if (sc == MockFaultScenario.SuddenDisconnect) ForceDisconnectAllClients();
        else if (sc == MockFaultScenario.EstopActive) PublishEvent(State.BuildSafetyEvent(1, "ESTOP"));
        else if (sc == MockFaultScenario.DriveFault) PublishEvent(State.BuildSafetyEvent(2, "SERVO_FAULT"));
        else if (sc == MockFaultScenario.Stop2PathBrake) PublishEvent(State.BuildBurstPubEvent());
    }
    private async Task AcceptLoopAsync(TcpListener listener, bool isRep, CancellationToken ct)
    {
        while (!ct.IsCancellationRequested)
        {
            TcpClient client;
            try { client = await listener.AcceptTcpClientAsync(ct).ConfigureAwait(false); } catch { break; }
            client.NoDelay = true;
            lock (_clientsSync) { if (_stopping || ct.IsCancellationRequested || Faults.DropConnections) { try { client.Dispose(); } catch { } continue; } _allClients.Add(client); }
            bool done = false;
            Task? wt = null;
            wt = Task.Run(() => { try { if (isRep) HandleRepClient(client, ct); else HandlePubClient(client, ct); } finally { lock (_clientsSync) { done = true; if (wt is not null) _workers.Remove(wt); } } });
            lock (_clientsSync) if (!done) _workers.Add(wt);
        }
    }

    private void HandleRepClient(TcpClient client, CancellationToken ct)
    {
        try
        {
            var ns = client.GetStream();
            PerformServerHandshake(client, ns, "REP", "REQ");
            while (!ct.IsCancellationRequested && !Faults.DropConnections)
            {
                (byte Flags, byte[] Body) first;
                for (int cmdN = 0; ; cmdN++)
                {
                    first = ReadFrame(ns);
                    if ((first.Flags & 0x04) == 0) break;
                    if (cmdN >= 8) throw new InvalidDataException("Too many consecutive ZMTP commands.");
                    HandleCommand(ns, first.Body);
                }
                if (first.Flags != 0x01 || first.Body.Length != 0) break;
                var msg = ReadFrame(ns);
                if (Faults.DropConnections) { Array.Clear(msg.Body); break; }
                if (Faults.FreezeTelemetry && Faults.StaleDelayMs > 0) WaitCancellable(ct, Faults.StaleDelayMs);
                if (ct.IsCancellationRequested || Faults.DropConnections) { Array.Clear(msg.Body); break; }
                IReadOnlyList<IpcEnvelopeDto> evts = Array.Empty<IpcEnvelopeDto>();
                bool parsedReq; IpcEnvelopeDto? req = null; string err = "";
                try { parsedReq = IpcCodec.TryParseEnvelopeUtf8(msg.Body, out req, out err); } finally { Array.Clear(msg.Body); }
                var reply = parsedReq && req is not null
                    ? State.HandleRequest(req, out evts)
                    : new IpcEnvelopeDto(IpcCodec.SchemaV10, "ERROR", "", 1, new JsonObject { ["ok"] = false, ["error_code"] = err, ["detail"] = err });
                foreach (var ev in evts) PublishEvent(ev);
                byte[] repBytes = SerializeEnvelopeUtf8(reply);
                try { WriteFrame(ns, 0x01, ReadOnlySpan<byte>.Empty); WriteFrame(ns, 0x00, repBytes); } finally { Array.Clear(repBytes); }
            }
        }
        catch { }
        finally { RemoveClient(client); }
    }

    private void HandlePubClient(TcpClient client, CancellationToken ct)
    {
        try
        {
            var ns = client.GetStream();
            PerformServerHandshake(client, ns, "PUB", "SUB");
            _ = ReadFrame(ns); // subscribe frame (0x01)
            lock (_clientsSync) { if (!_stopping && !ct.IsCancellationRequested && !Faults.DropConnections && _allClients.Contains(client)) _readyPubClients.Add(client); }
            while (!ct.IsCancellationRequested && !Faults.DropConnections && client.Connected)
            {
                if (client.Client.Poll(0, SelectMode.SelectRead) && client.Client.Available == 0) break;
                if (State.CheckMastershipExpiry(out var expEvt) && expEvt is not null) PublishEvent(expEvt);
                if (_options.EnablePubHeartbeat && !Faults.FreezeTelemetry)
                {
                    var st = State.HandleRequest(new IpcEnvelopeDto(IpcCodec.SchemaV10, "GET_STATUS", "hb-status-1", 1, new JsonObject()), out var hbEvts);
                    foreach (var ev in hbEvts) PublishEvent(ev);
                    lock (client) WriteFrame(ns, 0x00, SerializeEnvelopeUtf8(st));
                    WaitCancellable(ct, Math.Max(10, _options.PubHeartbeatIntervalMs));
                }
                else WaitCancellable(ct, 20);
            }
        }
        catch { }
        finally { RemoveClient(client); }
    }

    private void RemoveClient(TcpClient client)
    { lock (_clientsSync) { _allClients.Remove(client); _readyPubClients.Remove(client); } try { client.Dispose(); } catch { } }

    private static void WaitCancellable(CancellationToken ct, int ms) { try { Task.Delay(ms, ct).GetAwaiter().GetResult(); } catch { } }

    private static void PerformServerHandshake(TcpClient client, NetworkStream ns, string ownType, string expectedPeerType)
    {
        client.ReceiveTimeout = client.SendTimeout = 5000;
        var g = new byte[64]; g[0] = 0xFF; g[8] = 0x01; g[9] = 0x7F; g[10] = 3; g[11] = 0;
        Encoding.ASCII.GetBytes("NULL").CopyTo(g, 12); ns.Write(g);
        var pg = new byte[64]; ReadExact(ns, pg);
        if (pg[0] != 0xFF || pg[9] != 0x7F || pg[10] < 3) throw new InvalidDataException("Bad ZMTP greeting.");
        ns.Write(BuildReadyFrame(ownType));
        var (flags, body) = ReadFrame(ns);
        if ((flags & 0x04) == 0 || body.Length < 6 || body[0] != 5 || Encoding.ASCII.GetString(body, 1, 5) != "READY") throw new InvalidDataException("Expected READY.");
        if (ParseSocketType(body.AsSpan(6)) != expectedPeerType) throw new InvalidDataException("Unexpected Socket-Type.");
        client.ReceiveTimeout = client.SendTimeout = 0;
    }

    private static string? ParseSocketType(ReadOnlySpan<byte> meta)
    {
        for (int i = 0; i < meta.Length; )
        {
            int kl = meta[i++]; if (kl == 0 || i + kl + 4 > meta.Length) return null;
            string k = Encoding.ASCII.GetString(meta.Slice(i, kl)); i += kl;
            uint vl = BinaryPrimitives.ReadUInt32BigEndian(meta.Slice(i, 4)); i += 4;
            if (vl > 256 || i + (int)vl > meta.Length) return null;
            string v = Encoding.UTF8.GetString(meta.Slice(i, (int)vl)); i += (int)vl;
            if (string.Equals(k, "Socket-Type", StringComparison.OrdinalIgnoreCase)) return v;
        }
        return null;
    }

    private static byte[] BuildReadyFrame(string socketType)
    {
        byte[] k = Encoding.ASCII.GetBytes("Socket-Type"), v = Encoding.ASCII.GetBytes(socketType);
        var b = new byte[6 + 1 + k.Length + 4 + v.Length];
        b[0] = 5; Encoding.ASCII.GetBytes("READY").CopyTo(b, 1); b[6] = (byte)k.Length;
        k.CopyTo(b, 7); BinaryPrimitives.WriteUInt32BigEndian(b.AsSpan(7 + k.Length, 4), (uint)v.Length); v.CopyTo(b, 11 + k.Length);
        var f = new byte[2 + b.Length]; f[0] = 0x04; f[1] = (byte)b.Length; b.CopyTo(f, 2); return f;
    }

    private static void HandleCommand(NetworkStream ns, ReadOnlySpan<byte> body)
    {
        if (body.Length is >= 7 and <= 23 && body[0] == 4 && Encoding.ASCII.GetString(body.Slice(1, 4)) == "PING")
        { var ctx = body.Slice(7); var pong = new byte[5 + ctx.Length]; pong[0] = 4; Encoding.ASCII.GetBytes("PONG").CopyTo(pong, 1); ctx.CopyTo(pong.AsSpan(5)); WriteFrame(ns, 0x04, pong); }
    }

    private static void WriteFrame(NetworkStream ns, byte flags, ReadOnlySpan<byte> payload)
    {
        if (payload.Length > IpcCodec.MaxMessageBytes) throw new InvalidDataException("Frame exceeds 64 KiB cap.");
        if (payload.Length <= 255) ns.Write([(byte)(flags & ~0x02), (byte)payload.Length]);
        else { Span<byte> h = stackalloc byte[9]; h[0] = (byte)(flags | 0x02); BinaryPrimitives.WriteUInt64BigEndian(h.Slice(1, 8), (ulong)payload.Length); ns.Write(h); }
        if (!payload.IsEmpty) ns.Write(payload);
    }

    private static (byte Flags, byte[] Body) ReadFrame(NetworkStream ns)
    {
        Span<byte> f = stackalloc byte[1]; ReadExact(ns, f);
        if ((f[0] & 0xF8) != 0 || (f[0] & 0x05) == 0x05) throw new InvalidDataException("Invalid ZMTP frame flags.");
        ulong len = (f[0] & 0x02) != 0 ? ReadU64(ns) : ReadU8(ns);
        if (len > IpcCodec.MaxMessageBytes) throw new InvalidDataException("Frame exceeds 64 KiB cap.");
        var body = new byte[(int)len]; if (body.Length > 0) ReadExact(ns, body);
        return (f[0], body);
    }
    private static ulong ReadU8(NetworkStream ns) { Span<byte> b = stackalloc byte[1]; ReadExact(ns, b); return b[0]; }
    private static ulong ReadU64(NetworkStream ns) { Span<byte> b = stackalloc byte[8]; ReadExact(ns, b); return BinaryPrimitives.ReadUInt64BigEndian(b); }
    private static void ReadExact(NetworkStream ns, Span<byte> buf)
    { for (int off = 0, r; off < buf.Length; off += r) if ((r = ns.Read(buf.Slice(off))) <= 0) throw new EndOfStreamException(); }

    internal static byte[] SerializeEnvelopeUtf8(IpcEnvelopeDto env)
        => Encoding.UTF8.GetBytes(new JsonObject { ["schema_version"] = env.SchemaVersion, ["type"] = env.Type, ["correlation_id"] = env.CorrelationId, ["ts_ms"] = env.TsMs, ["payload"] = env.Payload.DeepClone() }.ToJsonString());
}
