using System.Collections.Concurrent;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.MockServer;

public sealed class InMemoryMockTransport : ISchemaNegotiableIpcTransport, IIdentityAwareIpcTransport
{
    private readonly ConcurrentQueue<IpcEnvelopeDto> _pubQueue = new();
    private readonly ConcurrentQueue<string> _sentCommands = new();
    private readonly MonotonicClock _clock = new();
    private volatile bool _connected;
    private volatile string _schemaVersion = IpcCodec.SchemaV11;

    public DeterministicMockCellState State { get; }
    public MockFaultInjector Faults => State.Faults;
    public bool IsConnected => _connected && !Faults.DropConnections;
    public IReadOnlyList<string> SentCommands => [.. _sentCommands];

    public InMemoryMockTransport(MockServerOptions? options = null)
    { State = new DeterministicMockCellState(options); Faults.ScenarioChanged += OnScenarioChanged; }

    public string SchemaVersion
    {
        get => _schemaVersion;
        set => _schemaVersion = value is IpcCodec.SchemaV10 or IpcCodec.SchemaV11 or IpcCodec.SchemaV12 ? value : throw new ArgumentException("Unsupported schema version.", nameof(value));
    }

    public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000)
    { if (Faults.DropConnections) throw new IOException("MockServer sudden disconnect active."); _connected = true; }
    public void Disconnect() => _connected = false;
    public void EnqueuePubEvent(IpcEnvelopeDto env) => _pubQueue.Enqueue(RoundTrip(env));

    public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        => SendRequest(type, correlationId, payload, identity: null, timeoutMs);

    public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload, IpcRequestIdentity? identity, int timeoutMs = 1500)
    {
        if (timeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        byte[] reqBytes = IpcCodec.BuildRequestUtf8(type, correlationId, _clock.NextMillis(), payload, _schemaVersion, identity);
        try { return SendRequestBytesCore(type, reqBytes, timeoutMs); } finally { Array.Clear(reqBytes); }
    }

    private IpcEnvelopeDto SendRequestBytesCore(string type, byte[] reqBytes, int timeoutMs)
    {
        _sentCommands.Enqueue(type);
        if (!IsConnected) { _connected = false; throw new IOException("InMemoryMockTransport disconnected."); }
        if (Faults.FreezeTelemetry && Faults.StaleDelayMs > 0)
        {
            if (Faults.StaleDelayMs > timeoutMs) throw new TimeoutException("MockServer stale telemetry timeout.");
            Thread.Sleep(Faults.StaleDelayMs);
            if (!IsConnected) { _connected = false; throw new IOException("InMemoryMockTransport disconnected."); }
        }
        if (!IpcCodec.TryParseEnvelopeUtf8(reqBytes, out var req, out string reqErr) || req is null)
            throw new InvalidDataException("Invalid in-memory IPC request: " + reqErr);
        var rep = State.HandleRequest(req, out var evts);
        foreach (var e in evts) _pubQueue.Enqueue(RoundTrip(e));
        return RoundTrip(rep);
    }

    public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
    { if (!IsConnected) { envelope = null; return false; } if (State.CheckMastershipExpiry(out var expEvt) && expEvt is not null) _pubQueue.Enqueue(RoundTrip(expEvt)); return _pubQueue.TryDequeue(out envelope); }

    public void Dispose() { Faults.ScenarioChanged -= OnScenarioChanged; Disconnect(); }

    private void OnScenarioChanged(MockFaultScenario sc)
    {
        if (sc == MockFaultScenario.SuddenDisconnect) _connected = false;
        else if (sc == MockFaultScenario.EstopActive) _pubQueue.Enqueue(RoundTrip(State.BuildSafetyEvent(1, "ESTOP")));
        else if (sc == MockFaultScenario.DriveFault) _pubQueue.Enqueue(RoundTrip(State.BuildSafetyEvent(2, "SERVO_FAULT")));
        else if (sc == MockFaultScenario.Stop2PathBrake) _pubQueue.Enqueue(RoundTrip(State.BuildBurstPubEvent()));
    }

    private static IpcEnvelopeDto RoundTrip(IpcEnvelopeDto env)
        => IpcCodec.TryParseEnvelopeUtf8(ZmtpMockServer.SerializeEnvelopeUtf8(env), out var parsed, out string err) && parsed is not null
            ? parsed : throw new InvalidDataException("Invalid in-memory IPC envelope: " + err);
}
