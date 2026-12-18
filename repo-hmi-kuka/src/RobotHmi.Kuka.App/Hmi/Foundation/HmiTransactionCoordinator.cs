using System.Text.Json;
using System.Text.Json.Nodes;
using System.Diagnostics;
using RobotController.Common.Messages;

namespace RobotController.UI.Hmi.Foundation;

public enum HmiTransactionState { Pending, AwaitingReadback, Confirmed, Rejected, Unknown }
public sealed record HmiTransactionKey(string Domain, string RequestId, string SourceSession,
    long Generation, long ContextRevision, long BaselineSequence);
public sealed record HmiTransaction(HmiTransactionKey Key, JsonElement Target, HmiTransactionState State, long StartedAt);

public sealed class HmiTransactionCoordinator(Func<long>? monotonicMs = null)
{
    private readonly Func<long> _clock = monotonicMs ?? (() => (long)Stopwatch.GetElapsedTime(0).TotalMilliseconds);
    private readonly Dictionary<string,HmiTransaction> _transactions = new(StringComparer.Ordinal);
    private readonly Dictionary<string,long> _lastSequence = new(StringComparer.Ordinal);
    private readonly HashSet<string> _matched = new(StringComparer.Ordinal);
    private readonly HashSet<string> _usedRequestIds = new(StringComparer.Ordinal);
    private static bool Active(HmiTransaction tx) => tx.State is HmiTransactionState.Pending or HmiTransactionState.AwaitingReadback;

    public HmiTransaction Begin(HmiTransactionKey key, JsonElement target)
    {
        if (string.IsNullOrWhiteSpace(key.Domain) || string.IsNullOrWhiteSpace(key.RequestId) || string.IsNullOrWhiteSpace(key.SourceSession) ||
            target.ValueKind == JsonValueKind.Undefined) throw new ArgumentException("A transaction needs immutable identity, source and target");
        if (_transactions.TryGetValue(key.Domain,out var existing) && Active(existing))
            throw new InvalidOperationException("A transaction is already pending in this domain");
        if (!_usedRequestIds.Add(key.RequestId)) throw new InvalidOperationException("Request IDs cannot be reused or replayed");
        var tx = new HmiTransaction(key,target.Clone(),HmiTransactionState.Pending,_clock());
        _transactions[key.Domain]=tx; _lastSequence[key.Domain]=key.BaselineSequence; _matched.Remove(key.Domain);
        return tx;
    }

    public HmiTransaction? Get(string domain) => _transactions.GetValueOrDefault(domain);

    public bool Acknowledge(HmiTransactionKey key, bool accepted)
    {
        if (Get(key.Domain) is not { } tx || tx.Key != key || tx.State != HmiTransactionState.Pending) return false;
        _transactions[key.Domain]=tx with { State = !accepted ? HmiTransactionState.Rejected :
            _matched.Contains(key.Domain) ? HmiTransactionState.Confirmed : HmiTransactionState.AwaitingReadback };
        return true;
    }

    public bool Observe(string domain, HmiMetadata metadata, JsonElement value)
    {
        if (Get(domain) is not { } tx || !Active(tx) || !metadata.IsValid || metadata.SourceSession != tx.Key.SourceSession ||
            metadata.ContextRevision != tx.Key.ContextRevision || metadata.SourceSequence <= _lastSequence[domain] ||
            value.ValueKind == JsonValueKind.Undefined) return false;
        _lastSequence[domain]=metadata.SourceSequence;
        if (!JsonNode.DeepEquals(JsonNode.Parse(tx.Target.GetRawText()),JsonNode.Parse(value.GetRawText())))
        { _matched.Remove(domain); return false; }
        _matched.Add(domain);
        if (tx.State == HmiTransactionState.AwaitingReadback)
            _transactions[domain]=tx with { State=HmiTransactionState.Confirmed };
        return true;
    }

    public void InvalidateContext()
    {
        foreach (var (domain,tx) in _transactions.ToArray())
            if (Active(tx)) _transactions[domain]=tx with { State=HmiTransactionState.Unknown };
        _matched.Clear();
    }

    public void Expire(long timeoutMs = 5000)
    {
        foreach (var (domain,tx) in _transactions.ToArray())
            if (Active(tx) && _clock()-tx.StartedAt > timeoutMs)
            { _transactions[domain]=tx with { State=HmiTransactionState.Unknown }; _matched.Remove(domain); }
    }
}
