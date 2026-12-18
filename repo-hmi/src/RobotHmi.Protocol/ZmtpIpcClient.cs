using System.Buffers.Binary;
using System.Diagnostics;
using System.Globalization;
using System.Net.Sockets;
using System.Text;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

internal static class ZmtpWire
{
    public const int MaxFrameBytes = IpcCodec.MaxMessageBytes, MaxConsecutiveCommands = 8;

    public static long MakeDeadline(int timeoutMs)
        => Stopwatch.GetTimestamp() + (long)(((Int128)Math.Max(0, timeoutMs) * Stopwatch.Frequency) / 1000);

    public static int RemainingMs(long deadlineTicks, bool throwOnExpired)
    {
        long remTicks = deadlineTicks - Stopwatch.GetTimestamp();
        if (remTicks <= 0) return throwOnExpired ? throw new TimeoutException("ZMTP operation timed out.") : 0;
        return (int)Math.Clamp((long)(((Int128)remTicks * 1000) / Stopwatch.Frequency), 1L, int.MaxValue);
    }

    public static (string Host, int Port) ParseTcpEndpoint(string endpoint)
    {
        if (string.IsNullOrWhiteSpace(endpoint) || !endpoint.StartsWith("tcp://", StringComparison.Ordinal))
            throw new ArgumentException("Endpoint must use tcp://<host>:<port>.", nameof(endpoint));
        string rest = endpoint.Substring(6);
        int colon = rest.LastIndexOf(':');
        if (colon <= 0 || colon + 1 >= rest.Length || rest.Contains('/'))
            throw new ArgumentException("Malformed TCP endpoint.", nameof(endpoint));
        string host = rest.Substring(0, colon);
        if (host.StartsWith('[') && host.EndsWith(']') && host.Length > 2) host = host[1..^1];
        if (string.IsNullOrWhiteSpace(host) ||
            !int.TryParse(rest.AsSpan(colon + 1), NumberStyles.None, CultureInfo.InvariantCulture, out int port) ||
            port < 1 || port > 65535)
            throw new ArgumentException("TCP port must be in [1, 65535].", nameof(endpoint));
        return (host, port);
    }

    public static TcpClient ConnectTcp(string endpoint, int timeoutMs, out long deadlineTicks, CancellationToken cancel = default)
    {
        if (timeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        deadlineTicks = MakeDeadline(timeoutMs);
        var (host, port) = ParseTcpEndpoint(endpoint);
        var tcp = new TcpClient { NoDelay = true };
        try
        {
            using var cts = CancellationTokenSource.CreateLinkedTokenSource(cancel);
            cts.CancelAfter(timeoutMs);
            tcp.ConnectAsync(host, port, cts.Token).AsTask().GetAwaiter().GetResult();
            ApplyTimeouts(tcp, deadlineTicks);
            return tcp;
        }
        catch { tcp.Dispose(); throw; }
    }

    public static void ApplyTimeouts(TcpClient tcp, long deadlineTicks)
    {
        int rem = RemainingMs(deadlineTicks, throwOnExpired: true);
        tcp.SendTimeout = rem; tcp.ReceiveTimeout = rem;
    }

    public static void PerformNullHandshake(TcpClient tcp, NetworkStream ns, string ownSocketType, string expectedPeerSocketType, long deadlineTicks)
    {
        ApplyTimeouts(tcp, deadlineTicks);
        var greeting = new byte[64];
        greeting[0] = 0xFF; greeting[8] = 0x01; greeting[9] = 0x7F; greeting[10] = 3; greeting[11] = 0;
        Encoding.ASCII.GetBytes("NULL").CopyTo(greeting, 12);
        ns.Write(greeting, 0, greeting.Length);

        ApplyTimeouts(tcp, deadlineTicks);
        var peerGreeting = new byte[64];
        ReadExact(ns, peerGreeting);
        if (peerGreeting[0] != 0xFF || peerGreeting[9] != 0x7F || peerGreeting[10] < 3 || peerGreeting[32] != 0)
            throw new InvalidDataException("Invalid ZMTP 3.x peer greeting.");
        string mech = Encoding.ASCII.GetString(peerGreeting, 12, 20).TrimEnd('\0');
        if (mech != "NULL") throw new InvalidDataException("Unsupported ZMTP security mechanism: " + mech);

        ApplyTimeouts(tcp, deadlineTicks);
        byte[] readyCmd = BuildReadyCommand(ownSocketType);
        ns.Write(readyCmd, 0, readyCmd.Length);
        ApplyTimeouts(tcp, deadlineTicks);
        var (flags, body) = ReadFrame(ns);
        if ((flags & 0x04) == 0 || body.Length < 6 || body[0] != 5 || Encoding.ASCII.GetString(body, 1, 5) != "READY")
            throw new InvalidDataException("Expected ZMTP READY command frame.");
        if (ParseMetadataProperty(body.AsSpan(6), "Socket-Type") != expectedPeerSocketType)
            throw new InvalidDataException($"ZMTP peer Socket-Type != '{expectedPeerSocketType}'.");
    }

    public static void WriteFrame(NetworkStream ns, byte flags, ReadOnlySpan<byte> payload)
    {
        if (payload.Length > MaxFrameBytes) throw new InvalidOperationException("Frame exceeds 64 KiB cap.");
        if (payload.Length <= 255) ns.Write([(byte)(flags & ~0x02), (byte)payload.Length]);
        else
        {
            Span<byte> hdr = stackalloc byte[9]; hdr[0] = (byte)(flags | 0x02);
            BinaryPrimitives.WriteUInt64BigEndian(hdr.Slice(1, 8), (ulong)payload.Length);
            ns.Write(hdr);
        }
        if (!payload.IsEmpty) ns.Write(payload);
    }

    public static (byte Flags, byte[] Body) ReadFrame(NetworkStream ns)
    {
        Span<byte> f = stackalloc byte[1]; ReadExact(ns, f);
        byte flags = f[0];
        if ((flags & 0xF8) != 0 || (flags & 0x05) == 0x05) throw new InvalidDataException("Invalid or reserved ZMTP frame flags.");
        ulong length;
        if ((flags & 0x02) != 0) { Span<byte> lb = stackalloc byte[8]; ReadExact(ns, lb); length = BinaryPrimitives.ReadUInt64BigEndian(lb); }
        else { Span<byte> sb = stackalloc byte[1]; ReadExact(ns, sb); length = sb[0]; }
        if (length > MaxFrameBytes) throw new InvalidDataException($"ZMTP frame size {length} exceeds cap.");
        var body = new byte[(int)length];
        if (body.Length > 0) ReadExact(ns, body);
        return (flags, body);
    }

    public static void HandleCommandFrame(TcpClient tcp, NetworkStream ns, ReadOnlySpan<byte> cmdBody, long deadlineTicks)
    {
        if (cmdBody.Length == 0 || cmdBody.Length < 1 + cmdBody[0]) throw new InvalidDataException("Malformed ZMTP command frame.");
        string name = Encoding.ASCII.GetString(cmdBody.Slice(1, cmdBody[0]));
        if (name == "ERROR") throw new InvalidDataException("ZMTP peer signaled ERROR command.");
        if (name == "PING")
        {
            if (cmdBody.Length is < 7 or > 23) throw new InvalidDataException("Invalid ZMTP PING command size.");
            ReadOnlySpan<byte> ctx = cmdBody.Slice(7);
            var pong = new byte[5 + ctx.Length]; pong[0] = 4;
            Encoding.ASCII.GetBytes("PONG").CopyTo(pong, 1); ctx.CopyTo(pong.AsSpan(5));
            ApplyTimeouts(tcp, deadlineTicks); WriteFrame(ns, 0x04, pong);
        }
    }

    private static byte[] BuildReadyCommand(string socketType)
    {
        byte[] key = Encoding.ASCII.GetBytes("Socket-Type"), val = Encoding.ASCII.GetBytes(socketType);
        var body = new byte[6 + 1 + key.Length + 4 + val.Length];
        body[0] = 5; Encoding.ASCII.GetBytes("READY").CopyTo(body, 1); body[6] = (byte)key.Length;
        key.CopyTo(body, 7); BinaryPrimitives.WriteUInt32BigEndian(body.AsSpan(7 + key.Length, 4), (uint)val.Length);
        val.CopyTo(body, 7 + key.Length + 4);
        var frame = new byte[2 + body.Length]; frame[0] = 0x04; frame[1] = (byte)body.Length; body.CopyTo(frame, 2);
        return frame;
    }

    private static string? ParseMetadataProperty(ReadOnlySpan<byte> meta, string targetKey)
    {
        int idx = 0; string? found = null;
        while (idx < meta.Length)
        {
            int kLen = meta[idx++];
            if (kLen == 0 || idx + kLen + 4 > meta.Length) throw new InvalidDataException("Malformed ZMTP metadata key.");
            string key = Encoding.ASCII.GetString(meta.Slice(idx, kLen)); idx += kLen;
            uint vLen = BinaryPrimitives.ReadUInt32BigEndian(meta.Slice(idx, 4)); idx += 4;
            if (vLen > 4096 || idx + (int)vLen > meta.Length) throw new InvalidDataException("Malformed ZMTP metadata value.");
            string val = Encoding.UTF8.GetString(meta.Slice(idx, (int)vLen)); idx += (int)vLen;
            if (string.Equals(key, targetKey, StringComparison.OrdinalIgnoreCase))
            {
                if (found is not null && found != val) throw new InvalidDataException("Conflicting ZMTP metadata property.");
                found = val;
            }
        }
        return found;
    }

    private static void ReadExact(NetworkStream ns, Span<byte> buffer)
    {
        for (int off = 0, r; off < buffer.Length; off += r)
            if ((r = ns.Read(buffer.Slice(off))) <= 0) throw new EndOfStreamException("ZMTP TCP stream closed by peer.");
    }
}

internal sealed class ZmtpConn(TcpClient tcp, NetworkStream stream)
{
    private int _closed;
    public readonly TcpClient Tcp = tcp;
    public readonly NetworkStream Stream = stream;
    public bool IsOpen { get { if (Volatile.Read(ref _closed) != 0) return false; try { return Tcp.Connected; } catch { return false; } } }
    public void Close() { if (Interlocked.Exchange(ref _closed, 1) == 0) { try { Stream.Dispose(); } catch { } try { Tcp.Dispose(); } catch { } } }
}

internal sealed class ZmtpConnSlot
{
    private readonly object _stateSync = new();
    private ZmtpConn? _conn;
    private TcpClient? _pendingTcp;
    private CancellationTokenSource? _pendingCts;
    private long _epoch;

    public ZmtpConn? Current => Volatile.Read(ref _conn);
    public bool IsConnected => Current?.IsOpen == true;

    public void ConnectLocked(string endpoint, int timeoutMs, string ownType, string peerType, Action<TcpClient, NetworkStream, long>? afterHandshake = null)
    {
        ZmtpConn? prev; long gen; var cts = new CancellationTokenSource();
        lock (_stateSync) { prev = _conn; _conn = null; gen = _epoch; _pendingCts = cts; }
        prev?.Close();
        TcpClient? tcp = null;
        try
        {
            tcp = ZmtpWire.ConnectTcp(endpoint, timeoutMs, out long deadline, cts.Token);
            lock (_stateSync) { if (_epoch != gen) throw new IOException("Disconnected during connect."); _pendingTcp = tcp; }
            var ns = tcp.GetStream();
            ZmtpWire.PerformNullHandshake(tcp, ns, ownType, peerType, deadline);
            afterHandshake?.Invoke(tcp, ns, deadline);
            var next = new ZmtpConn(tcp, ns); bool aborted = false;
            lock (_stateSync) { _pendingTcp = null; _pendingCts = null; tcp = null; if (_epoch != gen) aborted = true; else _conn = next; }
            if (aborted) { next.Close(); throw new IOException("Disconnected during handshake."); }
        }
        catch
        {
            lock (_stateSync) { if (ReferenceEquals(_pendingTcp, tcp)) _pendingTcp = null; if (ReferenceEquals(_pendingCts, cts)) _pendingCts = null; }
            try { tcp?.Dispose(); } catch { }
            throw;
        }
        finally { lock (_stateSync) { if (ReferenceEquals(_pendingCts, cts)) _pendingCts = null; } cts.Dispose(); }
    }

    public void CloseIfCurrent(ZmtpConn conn) { lock (_stateSync) { if (ReferenceEquals(_conn, conn)) _conn = null; } conn.Close(); }

    public void Disconnect()
    {
        ZmtpConn? c; TcpClient? pt; CancellationTokenSource? pc;
        lock (_stateSync) { _epoch++; c = _conn; _conn = null; pt = _pendingTcp; _pendingTcp = null; pc = _pendingCts; _pendingCts = null; }
        try { pc?.Cancel(); } catch { }
        try { pt?.Dispose(); } catch { }
        c?.Close();
    }
}

public sealed class ZmtpReqClient : IDisposable
{
    private readonly object _sync = new();
    private readonly ZmtpConnSlot _slot = new();
    private readonly MonotonicClock _clock;
    private volatile string _schemaVersion = IpcCodec.SchemaV10;

    public ZmtpReqClient(MonotonicClock? clock = null) => _clock = clock ?? new MonotonicClock();
    public bool IsConnected => _slot.IsConnected;
    public string SchemaVersion
    {
        get => _schemaVersion;
        set
        {
            if (!IpcCodec.IsClientSupportedSchema(value)) throw new ArgumentException("Unsupported IPC schema version.", nameof(value));
            _schemaVersion = value;
        }
    }

    public void Connect(string endpoint, int timeoutMs = 2000) { lock (_sync) _slot.ConnectLocked(endpoint, timeoutMs, "REQ", "REP"); }

    public IpcEnvelopeDto Request(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 2000)
        => RequestWithSchema(type, correlationId, payload, _schemaVersion, identity: null, timeoutMs);

    public IpcEnvelopeDto Request(string type, string correlationId, JsonObject? payload, IpcRequestIdentity? identity, int timeoutMs = 2000)
        => RequestWithSchema(type, correlationId, payload, _schemaVersion, identity, timeoutMs);

    public IpcEnvelopeDto RequestWithSchema(string type, string correlationId, JsonObject? payload, string schemaVersion, int timeoutMs = 2000)
        => RequestWithSchema(type, correlationId, payload, schemaVersion, identity: null, timeoutMs);

    public IpcEnvelopeDto RequestWithSchema(string type, string correlationId, JsonObject? payload, string schemaVersion, IpcRequestIdentity? identity, int timeoutMs = 2000)
    {
        if (timeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        byte[] reqBytes = IpcCodec.BuildRequestUtf8(type, correlationId, _clock.NextMillis(), payload, schemaVersion, identity);
        long deadline = ZmtpWire.MakeDeadline(timeoutMs);
        try { return SendRequestBytesLocked(reqBytes, correlationId, deadline); }
        finally { Array.Clear(reqBytes); }
    }

    private IpcEnvelopeDto SendRequestBytesLocked(byte[] reqBytes, string correlationId, long deadline)
    {
        lock (_sync)
        {
            var conn = _slot.Current ?? throw new InvalidOperationException("ZmtpReqClient is not connected.");
            try
            {
                var _tcp = conn.Tcp; var _stream = conn.Stream;
                ZmtpWire.ApplyTimeouts(_tcp, deadline);
                ZmtpWire.WriteFrame(_stream, 0x01, ReadOnlySpan<byte>.Empty);
                ZmtpWire.WriteFrame(_stream, 0x00, reqBytes);
                (byte Flags, byte[] Body) first;
                for (int cmdCount = 0; ; )
                {
                    ZmtpWire.ApplyTimeouts(_tcp, deadline);
                    first = ZmtpWire.ReadFrame(_stream);
                    if ((first.Flags & 0x04) == 0) break;
                    if (++cmdCount > ZmtpWire.MaxConsecutiveCommands) throw new InvalidDataException("Excessive ZMTP command frames.");
                    ZmtpWire.HandleCommandFrame(_tcp, _stream, first.Body, deadline);
                }
                if (first.Flags != 0x01 || first.Body.Length != 0) throw new InvalidDataException("Expected empty MORE delimiter frame from ZMQ_REP.");
                ZmtpWire.ApplyTimeouts(_tcp, deadline);
                var msg = ZmtpWire.ReadFrame(_stream);
                if ((msg.Flags & 0x05) != 0) { Array.Clear(msg.Body); throw new InvalidDataException("Unexpected multipart or command frame in ZMQ_REP payload."); }
                bool parsed; IpcEnvelopeDto? env = null; string err = "";
                try { parsed = IpcCodec.TryParseEnvelopeUtf8(msg.Body, out env, out err); } finally { Array.Clear(msg.Body); }
                if (!parsed || env is null) throw new InvalidDataException("Invalid ipc/1.0 response envelope: " + err);
                if ((env.Type != "ERROR" && env.CorrelationId != correlationId) || (env.CorrelationId.Length > 0 && env.CorrelationId != correlationId))
                    throw new InvalidDataException("Mismatched correlation_id in ZMQ_REP reply.");
                return env;
            }
            catch { _slot.CloseIfCurrent(conn); throw; }
        }
    }

    public HelloNegotiationDto NegotiateHello(string preferredVersion = IpcCodec.SchemaV11, string correlationId = "hello-v11", int timeoutMs = 2000)
        => NegotiateHello(preferredVersion, correlationId, identity: null, timeoutMs);

    public HelloNegotiationDto NegotiateHello(string preferredVersion, string correlationId, IpcRequestIdentity? identity, int timeoutMs = 2000)
    {
        if (!IpcCodec.IsClientSupportedSchema(preferredVersion))
            throw new ArgumentException("Unsupported IPC schema version.", nameof(preferredVersion));
        IpcRequestIdentity? helloId = identity is { } id && (!string.IsNullOrEmpty(id.ClientId) || !string.IsNullOrEmpty(id.ClientKind))
            ? new IpcRequestIdentity(id.ClientId, id.ClientKind, "") : null;
        var env = RequestWithSchema("HELLO", correlationId, null, preferredVersion, helloId, timeoutMs);
        if (env is { Type: "HELLO_ACK", IsOk: true } && IpcCodec.TryReadHelloAck(env.Payload) is { } ack && IpcCodec.ValidateHelloAck(preferredVersion, ack))
        {
            _schemaVersion = ack.NegotiatedVersion;
            return ack;
        }
        if (env is { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" })
        {
            _schemaVersion = IpcCodec.SchemaV10;
            return new HelloNegotiationDto(IpcCodec.SchemaV10, IpcCodec.SchemaV10, preferredVersion, [IpcCodec.SchemaV10]);
        }
        Disconnect();
        throw new InvalidDataException($"HELLO negotiation failed ({env.Type}: {env.ErrorCode} {env.ErrorDetail}).");
    }

    public void Disconnect() => _slot.Disconnect();
    public void Dispose() => Disconnect();
}

public sealed class ZmtpSubClient : IDisposable
{
    private readonly object _sync = new();
    private readonly ZmtpConnSlot _slot = new();

    public bool IsConnected => _slot.IsConnected;

    public void Connect(string endpoint, int timeoutMs = 2000)
    {
        lock (_sync)
            _slot.ConnectLocked(endpoint, timeoutMs, "SUB", "PUB", static (tcp, ns, dl) => { ZmtpWire.ApplyTimeouts(tcp, dl); ZmtpWire.WriteFrame(ns, 0x00, [0x01]); });
    }

    public bool TryReceive(out IpcEnvelopeDto? envelope, int timeoutMs = 50)
    {
        envelope = null;
        if (timeoutMs < 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        long deadline = ZmtpWire.MakeDeadline(timeoutMs);
        lock (_sync)
        {
            var conn = _slot.Current;
            if (conn is null) return false;
            try
            {
                var _tcp = conn.Tcp; var _stream = conn.Stream;
                Socket sock = _tcp.Client;
                for (int cmdCount = 0; cmdCount <= ZmtpWire.MaxConsecutiveCommands; cmdCount++)
                {
                    if ((timeoutMs == 0 && cmdCount == 0) || (cmdCount > 0 && Stopwatch.GetTimestamp() >= deadline))
                    { if (!ReferenceEquals(_slot.Current, conn) || !sock.Poll(0, SelectMode.SelectRead)) return false; }
                    else
                    {
                        bool ready = false;
                        while (ReferenceEquals(_slot.Current, conn))
                        {
                            int remMs = ZmtpWire.RemainingMs(deadline, false);
                            if (remMs <= 0) return false;
                            if (sock.Poll(Math.Min(remMs, 20) * 1000, SelectMode.SelectRead)) { ready = true; break; }
                        }
                        if (!ready || !ReferenceEquals(_slot.Current, conn)) return false;
                    }
                    if (sock.Available == 0) { _slot.CloseIfCurrent(conn); return false; }
                    long ioDeadline = ZmtpWire.MakeDeadline(Math.Max(200, ZmtpWire.RemainingMs(deadline, false)));
                    ZmtpWire.ApplyTimeouts(_tcp, ioDeadline);
                    var frame = ZmtpWire.ReadFrame(_stream);
                    if ((frame.Flags & 0x04) != 0)
                    {
                        if (cmdCount == ZmtpWire.MaxConsecutiveCommands) throw new InvalidDataException("Excessive ZMTP command frames on SUB.");
                        ZmtpWire.HandleCommandFrame(_tcp, _stream, frame.Body, ioDeadline); continue;
                    }
                    if ((frame.Flags & 0x01) != 0) { _slot.CloseIfCurrent(conn); return false; }
                    return IpcCodec.TryParseEnvelopeUtf8(frame.Body, out envelope, out _);
                }
                return false;
            }
            catch { _slot.CloseIfCurrent(conn); return false; }
        }
    }

    public void Disconnect() => _slot.Disconnect();
    public void Dispose() => Disconnect();
}
