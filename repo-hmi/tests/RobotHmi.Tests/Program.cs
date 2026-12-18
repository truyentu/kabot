using System.Buffers.Binary;
using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

static void AssertTrue(bool cond, string msg) { if (!cond) throw new InvalidOperationException("ASSERT FAILED: " + msg); }
static void AssertNear(double a, double b, double tol, string msg)
{ if (!double.IsFinite(a) || Math.Abs(a - b) > tol) throw new InvalidOperationException($"ASSERT NEAR FAILED ({a} vs {b}): {msg}"); }
static void AssertThrows<TEx>(Action act, string msg) where TEx : Exception
{ try { act(); } catch (TEx) { return; } throw new InvalidOperationException($"EXPECTED {typeof(TEx).Name}: " + msg); }

static byte[] BuildZmtpGreeting(string mech = "NULL")
{
    var g = new byte[64]; g[0] = 0xFF; g[8] = 0x01; g[9] = 0x7F; g[10] = 3; g[11] = 1;
    Encoding.ASCII.GetBytes(mech).CopyTo(g, 12); return g;
}

static byte[] BuildReadyCommand(string socketType)
{
    byte[] st = Encoding.ASCII.GetBytes(socketType), key = Encoding.ASCII.GetBytes("Socket-Type");
    var body = new byte[6 + 1 + key.Length + 4 + st.Length];
    body[0] = 5; Encoding.ASCII.GetBytes("READY").CopyTo(body, 1); body[6] = (byte)key.Length;
    key.CopyTo(body, 7); BinaryPrimitives.WriteUInt32BigEndian(body.AsSpan(7 + key.Length, 4), (uint)st.Length);
    st.CopyTo(body, 7 + key.Length + 4);
    var frame = new byte[2 + body.Length]; frame[0] = 0x04; frame[1] = (byte)body.Length; body.CopyTo(frame, 2);
    return frame;
}

static byte[] BuildPingFrame(string ctx)
{
    var cb = Encoding.ASCII.GetBytes(ctx); var body = new byte[7 + cb.Length];
    body[0] = 4; Encoding.ASCII.GetBytes("PING").CopyTo(body, 1); body[6] = 100; cb.CopyTo(body, 7);
    var f = new byte[2 + body.Length]; f[0] = 0x04; f[1] = (byte)body.Length; body.CopyTo(f, 2); return f;
}

static void ReadExact(NetworkStream s, byte[] buf)
{ for (int off = 0, r; off < buf.Length; off += r) if ((r = s.Read(buf, off, buf.Length - off)) <= 0) throw new EndOfStreamException(); }

static (byte Flags, byte[] Body) ReadZmtpFrame(NetworkStream s)
{
    var h = new byte[1]; ReadExact(s, h); ulong len;
    if ((h[0] & 0x02) != 0) { var lb = new byte[8]; ReadExact(s, lb); len = BinaryPrimitives.ReadUInt64BigEndian(lb); }
    else { var sb = new byte[1]; ReadExact(s, sb); len = sb[0]; }
    var body = new byte[checked((int)len)]; if (body.Length > 0) ReadExact(s, body); return (h[0], body);
}

static void WriteZmtpMessage(NetworkStream s, byte[] payload, byte flags = 0x00)
{
    if (payload.Length <= 255) s.Write([(byte)(flags & ~0x02), (byte)payload.Length]);
    else { var hdr = new byte[9]; hdr[0] = (byte)(flags | 0x02); BinaryPrimitives.WriteUInt64BigEndian(hdr.AsSpan(1, 8), (ulong)payload.Length); s.Write(hdr); }
    if (payload.Length > 0) s.Write(payload);
}

static void TestUnitsCodecAndFreshness()
{
    AssertNear(HmiUnits.DegToRad(180.0), Math.PI, 1e-12, "180 deg -> pi");
    AssertNear(HmiUnits.RadToDeg(Math.PI / 2.0), 90.0, 1e-12, "pi/2 -> 90 deg");
    AssertNear(HmiUnits.MetersToMm(0.250), 250.0, 1e-12, "0.250 m -> 250 mm");
    AssertNear(HmiUnits.MmToMeters(250.0), 0.250, 1e-12, "250 mm -> 0.250 m");
    AssertTrue(BitConverter.DoubleToInt64Bits(HmiUnits.DegToRad(-0.0)) == 0L, "-0.0 normalized");
    AssertTrue(BitConverter.DoubleToInt64Bits(HmiUnits.MmToMeters(-0.0)) == 0L && BitConverter.DoubleToInt64Bits(HmiUnits.MetersToMm(-0.0)) == 0L, "-0.0 mm/m normalized");
    AssertThrows<ArgumentOutOfRangeException>(() => HmiUnits.RadToDeg(double.NaN), "NaN rad");
    AssertThrows<ArgumentOutOfRangeException>(() => HmiUnits.MetersToMm(double.NaN), "NaN m");
    AssertThrows<ArgumentOutOfRangeException>(() => HmiUnits.MetersToMm(1e308), "overflow m->mm");
    AssertThrows<ArgumentOutOfRangeException>(() => HmiUnits.MmToMeters(double.NegativeInfinity), "Inf mm");
    AssertThrows<ArgumentOutOfRangeException>(() => HmiUnits.RadToDeg(1e308), "overflow rad->deg");
    AssertThrows<ArgumentOutOfRangeException>(() => HmiUnits.DegToRad(double.PositiveInfinity), "Inf deg");

    var rng = new Random(0xE30801); var clk = new MonotonicClock(); long prevTs = -1;
    for (int i = 0; i < 300; i++)
    {
        double deg = (rng.NextDouble() * 720.0) - 360.0;
        AssertNear(HmiUnits.RadToDeg(HmiUnits.DegToRad(deg)), deg, 1e-11, "angle roundtrip");
        long cur = clk.NextMillis(); AssertTrue(cur >= prevTs && cur >= 0, "monotonic"); prevTs = cur;
    }

    AssertTrue(IpcCodec.TryParseEnvelope("{\"schema_version\":\"ipc/1.1\",\"type\":\"SAFETY_EVENT\",\"ts_ms\":9,\"payload\":{\"severity\":\"CRITICAL\",\"violation_code\":1}}", out var se, out _) && se!.CorrelationId == "", "ipc/1.1 SAFETY_EVENT without cid");
    AssertTrue(IpcCodec.TryParseEnvelope("{\"schema_version\":\"ipc/1.0\",\"type\":\"ERROR\",\"correlation_id\":\"\",\"ts_ms\":5,\"payload\":{\"ok\":false,\"error_code\":\"MALFORMED_JSON\"}}", out var errEnv, out _) && !errEnv!.IsOk && errEnv.ErrorCode == "MALFORMED_JSON", "ERROR env");
    AssertTrue(IpcCodec.TryParseEnvelope("{\"schema_version\":\"ipc/1.0\",\"type\":\"PONG\",\"correlation_id\":\"c1\",\"ts_ms\":5,\"payload\":{\"ok\":\"bad\"}}", out var badOk, out _) && !badOk!.IsOk, "non-bool ok fails closed");
    AssertThrows<ArgumentException>(() => IpcCodec.BuildRequestJson("PING", "", 1), "outgoing empty cid rejected");
    AssertTrue(!IpcCodec.TryParseEnvelope("{\"schema_version\":\"ipc/2.0\",\"type\":\"PING\",\"correlation_id\":\"c\",\"ts_ms\":1,\"payload\":{}}", out _, out _), "reject ipc/2.0");

    AssertTrue(IpcCodec.TryReadIoState(new JsonObject()) is null && IpcCodec.TryReadStatus(new JsonObject()) is null && IpcCodec.TryReadJointPositions(new JsonObject()) is null, "reject empty DTO payloads");
    AssertTrue(IpcCodec.TryReadIoState(errEnv!.Payload) is null && IpcCodec.TryReadStatus(errEnv.Payload) is null, "reject ERROR payload in DTO readers");
    var ioJson = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"is_homed\":false,\"estop_active\":true,\"drive_fault_active\":false,\"drive_running\":false,\"last_feedback_seq\":42,\"safety_verdict\":2,\"violation_code\":1}")!.AsObject();
    var ioDto = IpcCodec.TryReadIoState(ioJson);
    AssertTrue(ioDto is not null && ioDto.EstopActive && ioDto.SafetyVerdict == "REJECT" && ioDto.LastFeedbackSeq == 42UL, "C++ ABI uint8 safety_verdict=2->REJECT");
    ioJson["safety_verdict"] = 9;
    AssertTrue(IpcCodec.TryReadIoState(ioJson) is null, "reject out-of-domain safety_verdict");
    var stMem = new JsonObject { ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY" };
    AssertTrue(IpcCodec.TryReadStatus(stMem)?.SpeedOverride == 1.0, "in-memory int speed_override");

    var ft = new ConnectionFreshnessTracker(300);
    AssertThrows<ArgumentOutOfRangeException>(() => ft.Evaluate(-1), "negative nowMs rejected");
    AssertTrue(ft.Evaluate(100) == ConnectionFreshnessState.Disconnected, "initial disconnected");
    ft.MarkConnected(100); AssertTrue(ft.Evaluate(150) == ConnectionFreshnessState.StaleTelemetry, "connected without msg -> stale");
    ft.RecordValidMessage(200);
    AssertTrue(ft.Evaluate(500) == ConnectionFreshnessState.ConnectedFresh, "exact 300ms boundary -> fresh");
    AssertTrue(ft.Evaluate(501) == ConnectionFreshnessState.StaleTelemetry, "301ms -> stale");
    AssertTrue(ft.Evaluate(199) == ConnectionFreshnessState.StaleTelemetry, "clock rollback -> stale");
    ft.MarkDisconnected(); AssertTrue(ft.Evaluate(200) == ConnectionFreshnessState.Disconnected, "disconnected");
}

static void TestZmtpWireReqSubNegativesAndFuzz()
{
    using var repListener = new TcpListener(IPAddress.Loopback, 0);
    using var pubListener = new TcpListener(IPAddress.Loopback, 0);
    repListener.Start(); pubListener.Start();
    int repPort = ((IPEndPoint)repListener.LocalEndpoint).Port, pubPort = ((IPEndPoint)pubListener.LocalEndpoint).Port;

    var repTask = Task.Run(() =>
    {
        using (var tcp = repListener.AcceptTcpClient())
        {
            var ns = tcp.GetStream(); ns.Write(BuildZmtpGreeting()); ReadExact(ns, new byte[64]); ns.Write(BuildReadyCommand("REP")); _ = ReadZmtpFrame(ns);
            _ = ReadZmtpFrame(ns); var b1 = ReadZmtpFrame(ns); IpcCodec.TryParseEnvelopeUtf8(b1.Body, out var r1, out _);
            ns.Write(BuildPingFrame("hb"));
            var pong = ReadZmtpFrame(ns); AssertTrue(pong.Flags == 0x04 && Encoding.ASCII.GetString(pong.Body) == "\x04PONGhb", "REQ PONG reply");
            var pl = new JsonObject
            {
                ["ok"] = true, ["q_rad"] = new JsonArray(0.1, -0.2, 0.3, 0.0, 0.5, -0.1), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0),
                ["tcp_id"] = "welding_torch_long_padding_for_256_bytes", ["frame_id"] = "base",
                ["tcp_xyz_mm"] = new JsonArray(450.5, -12.0, 620.25), ["tcp_rpy_rad"] = new JsonArray(0.0, 1.57, 0.0)
            };
            var repBytes = Encoding.UTF8.GetBytes(IpcCodec.BuildRequestJson("JOINT_POSITIONS", r1!.CorrelationId, 99, pl));
            AssertTrue(repBytes.Length > 255, "long frame >255B");
            ns.Write([0x01, 0x00]); WriteZmtpMessage(ns, repBytes);

            _ = ReadZmtpFrame(ns); _ = ReadZmtpFrame(ns);
            ns.Write([0x01, 0x00]); WriteZmtpMessage(ns, Encoding.UTF8.GetBytes("{\"schema_version\":\"ipc/1.0\",\"type\":\"ERROR\",\"correlation_id\":\"\",\"ts_ms\":100,\"payload\":{\"ok\":false,\"error_code\":\"BUSY\",\"detail\":\"busy\"}}"));
            _ = ReadZmtpFrame(ns); _ = ReadZmtpFrame(ns);
            ns.Write([0x01, 0x00]); WriteZmtpMessage(ns, Encoding.UTF8.GetBytes(IpcCodec.BuildRequestJson("PONG", "wrong-cid", 101)));
        }
        using (var tcp2 = repListener.AcceptTcpClient()) { var ns = tcp2.GetStream(); ns.Write(BuildZmtpGreeting()); ReadExact(ns, new byte[64]); ns.Write(BuildReadyCommand("PUB")); try { _ = ReadZmtpFrame(ns); _ = ns.ReadByte(); } catch { } }
        using (var tcp3 = repListener.AcceptTcpClient()) { var ns = tcp3.GetStream(); ns.Write(BuildZmtpGreeting("CURVE")); ReadExact(ns, new byte[64]); try { _ = ns.ReadByte(); } catch { } }
        using (var tcp4 = repListener.AcceptTcpClient())
        {
            var ns = tcp4.GetStream(); ns.Write(BuildZmtpGreeting()); ReadExact(ns, new byte[64]); ns.Write(BuildReadyCommand("REP")); _ = ReadZmtpFrame(ns);
            _ = ReadZmtpFrame(ns); _ = ReadZmtpFrame(ns); ns.Write([0x04, 0x06, 0x05, (byte)'E', (byte)'R', (byte)'R', (byte)'O', (byte)'R']);
        }
    });

    var pubTask = Task.Run(() =>
    {
        using (var tcp = pubListener.AcceptTcpClient())
        {
            var ns = tcp.GetStream(); ns.Write(BuildZmtpGreeting()); ReadExact(ns, new byte[64]); ns.Write(BuildReadyCommand("PUB")); _ = ReadZmtpFrame(ns);
            var sub = ReadZmtpFrame(ns); AssertTrue(sub.Flags == 0x00 && sub.Body.Length == 1 && sub.Body[0] == 0x01, "subscribe all");
            ns.Write(BuildPingFrame("s1"));
            WriteZmtpMessage(ns, Encoding.UTF8.GetBytes("{\"schema_version\":\"ipc/1.0\",\"type\":\"SAFETY_EVENT\",\"ts_ms\":120,\"payload\":{\"severity\":\"CRITICAL\",\"violation_code\":1}}"));
            var sp = ReadZmtpFrame(ns); AssertTrue(sp.Flags == 0x04 && Encoding.ASCII.GetString(sp.Body) == "\x04PONGs1", "SUB PONG");
        }
        using (var tcp2 = pubListener.AcceptTcpClient())
        {
            var ns = tcp2.GetStream(); ns.Write(BuildZmtpGreeting()); ReadExact(ns, new byte[64]); ns.Write(BuildReadyCommand("PUB")); _ = ReadZmtpFrame(ns); _ = ReadZmtpFrame(ns);
            ns.Write([0x01, 0x01, 0x7B, 0x00, 0x01, 0x7D]); try { _ = ns.ReadByte(); } catch { }
        }
    });

    AssertThrows<ArgumentException>(() => new ZmtpReqClient().Connect("inproc://bad"), "non-tcp");
    AssertThrows<ArgumentException>(() => new ZmtpReqClient().Connect("tcp://127.0.0.1:+80"), "signed port rejected");

    using var reqClient = new ZmtpReqClient();
    reqClient.Connect($"tcp://127.0.0.1:{repPort}", 2000);
    var jpDto = IpcCodec.TryReadJointPositions(reqClient.Request("GET_JOINT_POSITIONS", "c-jp-1", null, 2000).Payload);
    AssertTrue(jpDto is not null && Math.Abs(jpDto.TcpXyzMm[0] - 450.5) < 1e-9 && jpDto.TcpXyzMm.Length == 3, "long frame JP");
    var errReply = reqClient.Request("START_JOB", "c-err-1", null, 2000);
    AssertTrue(!errReply.IsOk && errReply.ErrorCode == "BUSY" && reqClient.IsConnected, "valid ERROR reply keeps connection");
    AssertThrows<InvalidDataException>(() => reqClient.Request("PING", "c-ok", null, 2000), "mismatched cid rejected");
    AssertTrue(!reqClient.IsConnected, "disconnected on cid mismatch");
    AssertThrows<InvalidDataException>(() => reqClient.Connect($"tcp://127.0.0.1:{repPort}", 2000), "wrong Socket-Type");
    AssertThrows<InvalidDataException>(() => reqClient.Connect($"tcp://127.0.0.1:{repPort}", 2000), "non-NULL mechanism");
    reqClient.Connect($"tcp://127.0.0.1:{repPort}", 2000);
    AssertThrows<InvalidDataException>(() => reqClient.Request("PING", "c-zerr", null, 2000), "ZMTP ERROR command rejected");
    repTask.GetAwaiter().GetResult();

    using var subClient = new ZmtpSubClient();
    subClient.Connect($"tcp://127.0.0.1:{pubPort}", 2000);
    AssertTrue(subClient.TryReceive(out var seEnv, 2000) && seEnv?.Type == "SAFETY_EVENT", "SUB receives SAFETY_EVENT right after PING");
    Thread.Sleep(30);
    AssertTrue(!subClient.TryReceive(out _, 200) && !subClient.IsConnected, "SUB detects peer EOF");
    subClient.Connect($"tcp://127.0.0.1:{pubPort}", 2000);
    AssertTrue(!subClient.TryReceive(out _, 500) && !subClient.IsConnected, "SUB rejects multipart fail-closed");
    pubTask.GetAwaiter().GetResult();

    var rng = new Random(0xE308F2);
    for (int i = 0; i < 400; i++) { var buf = new byte[rng.Next(0, 128)]; rng.NextBytes(buf); _ = IpcCodec.TryParseEnvelopeUtf8(buf, out _, out _); }
    var sw = Stopwatch.StartNew();
    for (int i = 0; i < 1000; i++) _ = IpcCodec.BuildRequestUtf8("PING", "bm-1", i);
    sw.Stop();
    Console.WriteLine($"[E3U8_CODEC_1000_US] elapsed_us={sw.Elapsed.TotalMicroseconds:F1}");
}

if (args.Contains("--b22-only", StringComparer.OrdinalIgnoreCase))
{
    RobotHmi.Tests.B22AutonomyE2eTests.RunAll();
    return 0;
}
TestUnitsCodecAndFreshness();
TestZmtpWireReqSubNegativesAndFuzz();
RobotHmi.Tests.PendantSafetyVmTests.RunAll();
RobotHmi.Tests.CrossProcessDaemonE2eTests.RunAll();
RobotHmi.Tests.B22AutonomyE2eTests.RunAll();
Console.WriteLine("[E3-U8] ALL PROTOCOL TESTS PASSED");
return 0;
