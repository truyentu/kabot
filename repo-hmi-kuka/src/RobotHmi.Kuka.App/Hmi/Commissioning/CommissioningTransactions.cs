using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Commissioning;

public sealed partial class CommissioningViewModel
{
    private HmiTransactionKey? _transaction;
    private string? _activeOp;
    private JsonElement _target;
    private string? _ackRevision;
    private string? _matchedRevision;
    private long _matchedSequence;
    private string? _pendingUnmasterAxis;

    public async Task SaveLimitsAsync()
    {
        if (!CanSaveLimits || _draftBaseline == null)
        {
            if (!_disposed) { Notice = DisabledReason.Length == 0 ? "Validate software limits draft before saving" : DisabledReason; Notify(); }
            return;
        }
        var drafts = LimitRows.Select(r => (r.Name, r.Unit, r.NegativeInput, r.PositiveInput)).ToArray();
        var errs = CommissioningValidation.ValidateLimits(_draftBaseline.LimitsAxes, drafts, out var parsed);
        if (errs.Count > 0 || parsed.Length == 0) { ValidationErrors = errs; Notify(); return; }

        var targetDoc = CommissioningDocuments.Limits(parsed);
        await ExecuteTransactionAsync(
            domain: "limits",
            operation: "COMMISSIONING_LIMITS_SAVE",
            targetEvidence: targetDoc,
            payloadFields: new()
            {
                ["expected_revision"] = _draftBaseline.LimitsRevision,
                ["axes"] = targetDoc.Clone()
            },
            autoStartDraftIfNotEditing: false);
    }

    public async Task ConfirmUnmasterAsync()
    {
        if (!CanConfirmUnmaster || Confirmed == null)
        {
            if (!_disposed) { Notice = DisabledReason.Length == 0 ? "Confirm target axis before Unmaster" : DisabledReason; Notify(); }
            return;
        }
        var axis = _selectedUnmasterAxis;
        var cascaded = CommissioningValidation.PredictUnmasterCascade(axis);
        _pendingUnmasterAxis = axis;
        _unmasterConfirmOpen = false;
        var targetDoc = CommissioningDocuments.UnmasterTarget(axis, cascaded);
        await ExecuteTransactionAsync(
            domain: "mastering",
            operation: "COMMISSIONING_UNMASTER",
            targetEvidence: targetDoc,
            payloadFields: new()
            {
                ["expected_revision"] = Confirmed.MasteringRevision,
                ["axis"] = axis
            },
            autoStartDraftIfNotEditing: true);
    }

    public async Task StartAutoDetectionAsync()
    {
        if (!CanStartAutoDetection) return;
        try
        {
            if (IsEditing) ClearDraft();
            await _runtime.SendAsync("COMMISSIONING_AUTO_START", new(), syncAfter: true);
            Notice = "Auto detection running: execute program(s) fully then press End (Save locked until End)";
        }
        catch (Exception ex)
        {
            Notice = "Auto detection start failed: " + ex.Message;
        }
        Notify();
    }

    public async Task EndAutoDetectionAsync()
    {
        if (!CanEndAutoDetection) return;
        try
        {
            await _runtime.SendAsync("COMMISSIONING_AUTO_END", new(), syncAfter: true);
            if (Confirmed != null && Confirmed.AutoDetection.State is "ENDED_DRAFT" or "INCOMPLETE_DRAFT")
            {
                PopulateDraftFromEnd(Confirmed);
            }
        }
        catch (Exception ex)
        {
            Notice = "Auto detection End failed: " + ex.Message;
        }
        Notify();
    }

    public async Task CancelAutoDetectionAsync()
    {
        if (!CanCancelAutoDetection) return;
        try
        {
            await _runtime.SendAsync("COMMISSIONING_AUTO_CANCEL", new(), syncAfter: true);
            _draftFromEndActive = false;
            ClearDraft();
            Notice = "Auto detection cancelled; confirmed software limits unchanged";
        }
        catch (Exception ex)
        {
            Notice = "Auto detection cancel failed: " + ex.Message;
        }
        Notify();
    }

    private async Task ExecuteTransactionAsync(
        string domain,
        string operation,
        JsonElement targetEvidence,
        Dictionary<string, object?> payloadFields,
        bool autoStartDraftIfNotEditing)
    {
        if (autoStartDraftIfNotEditing && !IsEditing) StartDraft(domain);
        var source = _session.State.Snapshot("hmi")!;
        var key = new HmiTransactionKey(
            "commissioning." + domain,
            Guid.NewGuid().ToString("N"),
            source.Metadata.SourceSession,
            source.Generation,
            source.Metadata.ContextRevision,
            source.Metadata.SourceSequence);
        _activeOp = operation;
        _target = targetEvidence.Clone();
        _transaction = key;
        _ackRevision = null;
        _matchedRevision = null;
        _matchedSequence = 0;

        _coordinator.Begin(key, _target);
        State = CommissioningEditState.Requested;
        Notice = "Requested once; waiting for correlated ACK and newer SYNC readback";
        Notify();

        try
        {
            var guard = domain == "limits" ? LimitsGuardReason() : UnmasterGuardReason();
            if (NeedsReadback || !Pending || !SameContext(key) || guard != "")
            {
                Unknown("Mutation guards changed before submission");
                return;
            }
            var result = await _runtime.SendAsync(operation, payloadFields, syncAfter: false);
            if (_disposed || _transaction != key || NeedsReadback || !Pending) return;
            _coordinator.Expire();
            if (_coordinator.Get(key.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown("Late ACK after transaction timeout");
                return;
            }
            if (!SameContext(key) || !_runtime.Fresh)
            {
                Unknown("Source/context changed during commissioning save");
                return;
            }
            if (!ValidAck(result, domain, key, out var revision))
            {
                Unknown("Malformed or mismatched commissioning ACK");
                return;
            }
            _ackRevision = revision;
            if (_matchedRevision != null && _matchedRevision != _ackRevision)
            {
                Unknown("Readback revision differs from correlated ACK");
                return;
            }
            _coordinator.Acknowledge(key, true);
            State = CommissioningEditState.Accepted;
            Notice = "ACCEPTED; waiting for newer matching SYNC readback";
            CompleteIfConfirmed();
            Notify();
            if (State == CommissioningEditState.Accepted && !_disposed && _transaction == key && !NeedsReadback)
            {
                await _runtime.SyncAsync();
            }
        }
        catch (Exception ex)
        {
            if (_disposed || _transaction != key || NeedsReadback || !Pending) return;
            _coordinator.Expire();
            if (_coordinator.Get(key.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown("Late response after transaction timeout");
                return;
            }
            var changed = ex.Message.StartsWith("Commissioning session/context/domain revision changed;", StringComparison.Ordinal);
            if (ex.Data["HmiDefinitiveRejection"] is true && ex.Data["HmiDefinitiveReply"] is JsonElement refusal &&
                ValidRefusal(refusal, key) && _runtime.Fresh && SameContext(key) && !changed &&
                _observed?.Revision(domain) == _draftBaseline!.Revision(domain))
            {
                _coordinator.Acknowledge(key, false);
                State = CommissioningEditState.Rejected;
                if (autoStartDraftIfNotEditing) ClearDraft();
                Notice = "REJECTED: " + ex.Message;
                Notify();
            }
            else
            {
                Unknown("Outcome UNKNOWN: " + ex.Message);
            }
        }
    }

    private JsonElement ExtractEvidence(CommissioningSnapshot snap, string domain)
    {
        if (domain == "limits") return CommissioningDocuments.LimitsEvidence(snap);
        var axis = _pendingUnmasterAxis ?? _selectedUnmasterAxis;
        return CommissioningDocuments.UnmasterEvidence(snap, axis, CommissioningValidation.PredictUnmasterCascade(axis));
    }

    private bool ValidAck(JsonElement result, string domain, HmiTransactionKey key, out string revision)
    {
        revision = "";
        try
        {
            if (!ValidReplyMetadata(result, key) ||
                result.GetProperty("accepted").ValueKind != JsonValueKind.True ||
                result.GetProperty("adapter").GetString() != "CONFIG_SIM" ||
                result.GetProperty("domain").GetString() != domain)
            {
                return false;
            }
            revision = result.GetProperty("revision").GetString() ?? "";
            return CommissioningValidation.IsRevision(revision) &&
                   revision != _draftBaseline!.Revision(domain) &&
                   CommissioningValidation.TryParse(result.GetProperty("commissioning"), out var evidence, out _) &&
                   evidence is { Quality: CommissioningQuality.Valid, Error: "" } &&
                   evidence.Revision(domain) == revision &&
                   Equal(ExtractEvidence(evidence, domain), _target);
        }
        catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or JsonException)
        {
            return false;
        }
    }

    private static bool ValidReplyMetadata(JsonElement result, HmiTransactionKey key)
    {
        try
        {
            var metadata = result.GetProperty("hmi_meta").Deserialize<HmiMetadata>();
            return metadata?.IsValid == true &&
                   metadata.SourceSession == key.SourceSession &&
                   metadata.ContextRevision == key.ContextRevision &&
                   metadata.SourceSequence > key.BaselineSequence;
        }
        catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or JsonException)
        {
            return false;
        }
    }

    private static bool ValidRefusal(JsonElement result, HmiTransactionKey key)
    {
        try
        {
            return ValidReplyMetadata(result, key) &&
                   result.GetProperty("success").ValueKind == JsonValueKind.False &&
                   result.GetProperty("accepted").ValueKind == JsonValueKind.False &&
                   result.GetProperty("error").ValueKind == JsonValueKind.String &&
                   !string.IsNullOrWhiteSpace(result.GetProperty("error").GetString());
        }
        catch (Exception ex) when (ex is InvalidOperationException or KeyNotFoundException or JsonException)
        {
            return false;
        }
    }

    public void Refresh()
    {
        if (_disposed || _refreshing) return;
        _refreshing = true;
        try
        {
            _coordinator.Expire();
            if (Pending && _transaction is { } expired && _coordinator.Get(expired.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown("Commissioning transaction timed out; outcome UNKNOWN");
            }

            CommissioningSnapshot? latest = null;
            if (_runtime.Facts is { } f && f.TryGetProperty("commissioning", out var comm))
            {
                CommissioningValidation.TryParse(comm, out latest, out _);
            }
            _observed = latest;

            if (IsEditing)
            {
                if (!_runtime.Fresh || _draftGeneration != _session.State.Generation ||
                    _draftContext != _runtime.CaptureContext ||
                    latest is not { Quality: CommissioningQuality.Valid, Error: "" })
                {
                    Unknown("Source, generation, session, context, or commissioning quality changed");
                }
                else if (!NeedsReadback && Pending && _matchedRevision != null &&
                         (latest.Revision(_draftDomain!) != _matchedRevision || !Equal(ExtractEvidence(latest, _draftDomain!), _target)))
                {
                    Unknown("Latest commissioning readback replaced the pending matching evidence");
                }
                else if (!NeedsReadback && latest.Revision(_draftDomain!) != _draftBaseline!.Revision(_draftDomain!))
                {
                    var source = _session.State.Snapshot("hmi");
                    var ev = ExtractEvidence(latest, _draftDomain!);
                    if (Pending && _transaction is { } key && source != null && SameContext(key) &&
                        source.Metadata.SourceSequence > key.BaselineSequence && Equal(ev, _target) &&
                        (_ackRevision == null || _ackRevision == latest.Revision(_draftDomain!)))
                    {
                        if (_coordinator.Observe(key.Domain, source.Metadata, ev))
                        {
                            _matchedRevision = latest.Revision(_draftDomain!);
                            _matchedSequence = source.Metadata.SourceSequence;
                            CompleteIfConfirmed();
                        }
                    }
                    else
                    {
                        Unknown("Current commissioning domain revision changed; explicit readback required");
                    }
                }
            }

            if (!NeedsReadback && !Pending && latest is { Quality: CommissioningQuality.Valid, Error: "" } && _runtime.Fresh)
            {
                Confirmed = latest;
            }
            SyncRowsFromConfirmed();
            Notify();
        }
        finally
        {
            _refreshing = false;
        }
    }

    public void Tick()
    {
        if (_disposed) return;
        _coordinator.Expire();
        Refresh();
    }

    public async Task ReadbackAsync()
    {
        if (!CanReadback) return;
        _reading = true;
        Notify();
        try { await _runtime.SyncAsync(); }
        finally { _reading = false; }
        if (_disposed) return;
        Refresh();
        if (_runtime.Fresh && _observed is { Quality: CommissioningQuality.Valid, Error: "" })
        {
            Confirmed = _observed;
            _readbackReady = true;
            Notice = NeedsReadback
                ? "Readback refreshed confirmed values; Discard retained draft deliberately, then edit again"
                : "Confirmed commissioning snapshot refreshed";
        }
        else
        {
            Notice = "Readback unavailable; retain draft and UNKNOWN outcome";
        }
        Notify();
    }

    private void CompleteIfConfirmed()
    {
        if (NeedsReadback || _transaction is not { } key || _ackRevision == null ||
            _matchedRevision != _ackRevision || _matchedSequence <= key.BaselineSequence ||
            !SameContext(key) || _coordinator.Get(key.Domain)?.State != HmiTransactionState.Confirmed)
        {
            return;
        }
        var source = _session.State.Snapshot("hmi");
        if (!_runtime.Fresh || _observed is not { Quality: CommissioningQuality.Valid, Error: "" } latest ||
            source == null || source.Metadata.SourceSequence < _matchedSequence ||
            latest.Revision(_draftDomain!) != _ackRevision ||
            !Equal(ExtractEvidence(latest, _draftDomain!), _target))
        {
            Unknown("Latest commissioning evidence no longer confirms the accepted target");
            return;
        }
        Confirmed = latest;
        State = CommissioningEditState.Complete;
        _editing = false;
        _draftDomain = null;
        _draftBaseline = null;
        _draftFromEndActive = false;
        _pendingUnmasterAxis = null;
        _transaction = null;
        SyncRowsFromConfirmed();
        Notice = _activeOp == "COMMISSIONING_UNMASTER"
            ? "COMPLETE: No-motion Unmaster committed (zero joint motion · software limits STAY ACTIVE)"
            : "COMPLETE: correlated ACK and newer matching software limits revision";
    }

    private bool SameContext(HmiTransactionKey key) =>
        _session.State.Generation == key.Generation &&
        _session.State.Snapshot("hmi") is { } source &&
        source.Generation == key.Generation &&
        source.Metadata.SourceSession == key.SourceSession &&
        source.Metadata.ContextRevision == key.ContextRevision &&
        _draftContext == _runtime.CaptureContext;

    private void Unknown(string reason)
    {
        if (_disposed || !IsEditing) return;
        if (!NeedsReadback)
        {
            _coordinator.InvalidateContext();
            _readbackReady = false;
        }
        NeedsReadback = true;
        State = CommissioningEditState.Unknown;
        Notice = reason;
        Notify();
    }

    private static bool Equal(JsonElement left, JsonElement right) =>
        JsonNode.DeepEquals(JsonNode.Parse(left.GetRawText()), JsonNode.Parse(right.GetRawText()));
}
