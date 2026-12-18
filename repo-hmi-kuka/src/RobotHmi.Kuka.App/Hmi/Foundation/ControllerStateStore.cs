using System.Text.Json;
using System.Diagnostics;
using RobotController.Common.Messages;

namespace RobotController.UI.Hmi.Foundation;

public enum HmiSourceQuality { Unknown, Valid, Stale, Offline, Unsupported }
public sealed record HmiSourceSnapshot(HmiMetadata Metadata, JsonElement Value, long ReceivedAt, long Generation);

public sealed class ControllerStateStore(Func<long>? monotonicMs = null)
{
    private readonly Func<long> _clock = monotonicMs ?? (() => (long)Stopwatch.GetElapsedTime(0).TotalMilliseconds);
    private readonly Dictionary<string, HmiSourceSnapshot> _sources = new(StringComparer.Ordinal);
    private readonly object _gate = new();
    private readonly HashSet<string> _invalid = new(StringComparer.Ordinal);
    public long Generation { get; private set; }
    public bool IsConnected { get; private set; }
    public string? SourceSession { get; private set; }
    public event Action? Changed;

    public void BeginConnection()
    { lock (_gate) { Generation++; IsConnected = true; SourceSession = null; } Changed?.Invoke(); }
    public void Disconnect()
    { lock (_gate) { Generation++; IsConnected = false; SourceSession = null; } Changed?.Invoke(); }

    public bool Accept(string domain, HmiMetadata? metadata, JsonElement value, bool explicitSync = false)
    {
        if (string.IsNullOrWhiteSpace(domain) || metadata?.IsValid != true ||
            value.ValueKind is JsonValueKind.Undefined or JsonValueKind.Null) return false;
        lock (_gate)
        {
            if (!IsConnected || (!explicitSync && SourceSession != metadata.SourceSession)) return false;
            if (_sources.TryGetValue(domain, out var previous) && previous.Metadata.SourceSession == metadata.SourceSession &&
                (metadata.SourceSequence <= previous.Metadata.SourceSequence || metadata.ContextRevision < previous.Metadata.ContextRevision)) return false;
            if (explicitSync) SourceSession = metadata.SourceSession;
            _sources[domain] = new(metadata, value.Clone(), _clock(), Generation);
            _invalid.Remove(domain);
        }
        Changed?.Invoke();
        return true;
    }

    public void Invalidate(string domain)
    { lock (_gate) _invalid.Add(domain); Changed?.Invoke(); }

    public HmiSourceSnapshot? Snapshot(string domain)
    { lock (_gate) return _sources.GetValueOrDefault(domain); }

    public HmiSourceQuality Quality(string domain, long maxAgeMs = 500)
    {
        lock (_gate)
        {
            if (!IsConnected) return _sources.ContainsKey(domain) ? HmiSourceQuality.Offline : HmiSourceQuality.Unknown;
            if (_invalid.Contains(domain) || !_sources.TryGetValue(domain, out var source) || source.Generation != Generation || SourceSession != source.Metadata.SourceSession) return HmiSourceQuality.Unknown;
            var age = _clock() - source.ReceivedAt;
            return age >= 0 && age <= maxAgeMs ? HmiSourceQuality.Valid : HmiSourceQuality.Stale;
        }
    }
}
