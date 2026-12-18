using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Monitoring;

public sealed partial class MotionMonitoringViewModel
{
    private HmiTransactionKey? _transaction;
    private string? _activeOp;
    private JsonElement _target;
    private string? _ackRevision;
    private string? _matchedRevision;
    private long _matchedSequence;

    public async Task SaveWarmupAsync()
    {
        if (!CanSaveWarmup)
        {
            if (!_disposed) { Notice = DisabledReason.Length == 0 ? "Validate warm-up draft before saving" : DisabledReason; Notify(); }
            return;
        }
        var errs = MotionMonitoringValidation.ValidateWarmup(
            _warmupTimeInput, _warmupCooldownInput, _warmupCurrentLimitInput,
            _warmupMinFactorInput, _warmupSlewRateInput, _warmupEnabled,
            out var policy, out _);
        if (errs.Count > 0 || policy == null) { ValidationErrors = errs; Notify(); return; }
        var targetDoc = MonitoringDocuments.Warmup(policy);
        await ExecuteTransactionAsync(
            domain: "warmup",
            operation: "WARMUP_POLICY_SAVE",
            targetEvidence: targetDoc,
            payloadFields: new()
            {
                ["expected_revision"] = _draftBaseline!.WarmupRevision,
                ["warmup"] = targetDoc.Clone()
            },
            autoStartDraftIfNotEditing: false);
    }

    public async Task SaveCollisionOffsetsAsync()
    {
        if (!CanSaveCollisionOffsets || string.IsNullOrEmpty(_pinnedBlockTmId))
        {
            if (!_disposed) { Notice = DisabledReason.Length == 0 ? "Edit valid TMx offsets (1..200) before saving" : DisabledReason; Notify(); }
            return;
        }
        var errs = MotionMonitoringValidation.ValidateCollisionOffset(
            _collisionTorqueOffsetInput, _collisionImpactOffsetInput, out var torqueOff, out var impactOff);
        if (errs.Count > 0) { ValidationErrors = errs; Notify(); return; }
        var offsetsDoc = MonitoringDocuments.CollisionOffsets(_pinnedBlockTmId, torqueOff, impactOff);
        await ExecuteTransactionAsync(
            domain: "collision",
            operation: "COLLISION_OFFSET_SAVE",
            targetEvidence: offsetsDoc,
            payloadFields: new()
            {
                ["expected_revision"] = _draftBaseline!.CollisionRevision,
                ["program_id"] = _draftBaseline.Collision.ProgramId,
                ["program_sha256"] = _draftBaseline.Collision.ProgramSha256,
                ["offsets"] = offsetsDoc.Clone()
            },
            autoStartDraftIfNotEditing: false);
    }

    public async Task ToggleCollisionKcpAsync()
    {
        if (!CanToggleCollisionKcp || Confirmed == null)
        {
            if (!_disposed) { Notice = DisabledReason.Length == 0 ? "Cannot toggle Collision KCP activation" : DisabledReason; Notify(); }
            return;
        }
        var nextState = Confirmed.Collision.KcpMonState == "MonOn" ? "MonOff" : "MonOn";
        var targetDoc = MonitoringDocuments.CollisionKcpState(Confirmed.Collision.ProgramId, Confirmed.Collision.ProgramSha256, nextState);
        await ExecuteTransactionAsync(
            domain: "collision",
            operation: "COLLISION_TOGGLE_KCP",
            targetEvidence: targetDoc,
            payloadFields: new()
            {
                ["expected_revision"] = Confirmed.CollisionRevision,
                ["program_id"] = Confirmed.Collision.ProgramId,
                ["program_sha256"] = Confirmed.Collision.ProgramSha256,
                ["kcp_mon_state"] = nextState
            },
            autoStartDraftIfNotEditing: true);
    }

    public async Task SaveTorqueAsync()
    {
        if (!CanSaveTorque)
        {
            if (!_disposed) { Notice = DisabledReason.Length == 0 ? "Fix Legacy Torque errors or mutual exclusion conflict before saving" : DisabledReason; Notify(); }
            return;
        }
        var cdMonOn = _draftBaseline?.Collision.KcpMonState == "MonOn";
        var errs = MotionMonitoringValidation.ValidateTorque(
            TorqueAxisInputs, _torqueTimeMsInput, _torqueCollEnable, cdMonOn,
            out var limits, out var timeMs, out _torqueMutexConflict);
        if (errs.Count > 0) { ValidationErrors = errs; Notify(); return; }
        var targetDoc = MonitoringDocuments.Torque(limits, timeMs, _torqueCollEnable);
        await ExecuteTransactionAsync(
            domain: "torque",
            operation: "TORQUE_POLICY_SAVE",
            targetEvidence: targetDoc,
            payloadFields: new()
            {
                ["expected_revision"] = _draftBaseline!.TorqueRevision,
                ["program_id"] = _draftBaseline.Torque.ProgramId,
                ["program_sha256"] = _draftBaseline.Torque.ProgramSha256,
                ["torque"] = targetDoc.Clone()
            },
            autoStartDraftIfNotEditing: false);
    }

    private async Task ExecuteTransactionAsync(
        string domain,
        string operation,
        JsonElement targetEvidence,
        Dictionary<string, object?> payloadFields,
        bool autoStartDraftIfNotEditing)
    {
        if (autoStartDraftIfNotEditing && !IsEditing)
        {
            StartDraft(domain);
        }
        var source = _session.State.Snapshot("hmi")!;
        var key = new HmiTransactionKey(
            "monitoring." + domain,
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
        State = MonitoringEditState.Requested;
        Notice = "Requested once; waiting for correlated ACK and newer SYNC readback";
        Notify();

        try
        {
            if (NeedsReadback || !Pending || !SameContext(key) || GuardReasonForDomain(domain) != "")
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
                Unknown("Source/context changed during save");
                return;
            }
            if (!ValidAck(result, domain, key, out var revision))
            {
                Unknown("Malformed or mismatched monitoring ACK");
                return;
            }
            _ackRevision = revision;
            if (_matchedRevision != null && _matchedRevision != _ackRevision)
            {
                Unknown("Readback revision differs from correlated ACK");
                return;
            }
            _coordinator.Acknowledge(key, true);
            State = MonitoringEditState.Accepted;
            Notice = "ACCEPTED; waiting for newer matching SYNC readback";
            CompleteIfConfirmed();
            Notify();
            if (State == MonitoringEditState.Accepted && !_disposed && _transaction == key && !NeedsReadback)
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
            var changed = ex.Message.StartsWith("Monitoring session/context/domain revision changed;", StringComparison.Ordinal);
            if (ex.Data["HmiDefinitiveRejection"] is true && ex.Data["HmiDefinitiveReply"] is JsonElement refusal &&
                ValidRefusal(refusal, key) && _runtime.Fresh && SameContext(key) && !changed &&
                _observed?.Revision(domain) == _draftBaseline!.Revision(domain))
            {
                _coordinator.Acknowledge(key, false);
                State = MonitoringEditState.Rejected;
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

    private JsonElement ExtractEvidence(MonitoringSnapshot snap, string domain)
    {
        if (domain == "warmup") return MonitoringDocuments.Warmup(snap.Warmup);
        if (domain == "torque") return MonitoringDocuments.Torque(snap.Torque.AxisLimitsPct, snap.Torque.TorqmonTimeMs, snap.Torque.CollEnable);
        if (_activeOp == "COLLISION_TOGGLE_KCP")
            return MonitoringDocuments.CollisionKcpState(snap.Collision.ProgramId, snap.Collision.ProgramSha256, snap.Collision.KcpMonState);
        return MonitoringDocuments.CollisionOffsetsEvidence(snap.Collision, _pinnedBlockTmId ?? "");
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
            return MotionMonitoringValidation.IsRevision(revision) &&
                   revision != _draftBaseline!.Revision(domain) &&
                   MotionMonitoringValidation.TryParse(result.GetProperty("monitoring"), out var evidence, out _) &&
                   evidence is { Quality: MonitoringQuality.Valid, Error: "" } &&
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
                Unknown("Monitoring transaction timed out; outcome UNKNOWN");
            }

            MonitoringSnapshot? latest = null;
            if (_runtime.Facts is { } f && f.TryGetProperty("monitoring", out var mon))
            {
                MotionMonitoringValidation.TryParse(mon, out latest, out _);
            }
            _observed = latest;

            if (IsEditing)
            {
                var programDrifted = _draftDomain is "collision" or "torque" &&
                    latest != null && _draftBaseline != null &&
                    (latest.Collision.ProgramId != _draftBaseline.Collision.ProgramId ||
                     latest.Collision.ProgramSha256 != _draftBaseline.Collision.ProgramSha256);

                if (!_runtime.Fresh || _draftGeneration != _session.State.Generation ||
                    _draftContext != _runtime.CaptureContext ||
                    latest is not { Quality: MonitoringQuality.Valid, Error: "" } ||
                    programDrifted)
                {
                    Unknown("Source, generation, session, context, program SHA, or monitoring quality changed");
                }
                else if (!NeedsReadback && Pending && _matchedRevision != null &&
                         (latest.Revision(_draftDomain!) != _matchedRevision || !Equal(ExtractEvidence(latest, _draftDomain!), _target)))
                {
                    Unknown("Latest monitoring readback replaced the pending matching evidence");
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
                        Unknown("Current monitoring domain revision changed; explicit readback required");
                    }
                }
            }

            if (!NeedsReadback && !Pending && latest is { Quality: MonitoringQuality.Valid, Error: "" } && _runtime.Fresh)
            {
                Confirmed = latest;
            }
            if (!IsEditing) LoadFromConfirmedIfClean();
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
        if (_runtime.Fresh && _observed is { Quality: MonitoringQuality.Valid, Error: "" })
        {
            Confirmed = _observed;
            _readbackReady = true;
            Notice = NeedsReadback
                ? "Readback refreshed confirmed values; Discard retained draft deliberately, then edit again"
                : "Confirmed monitoring snapshot refreshed";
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
        if (!_runtime.Fresh || _observed is not { Quality: MonitoringQuality.Valid, Error: "" } latest ||
            source == null || source.Metadata.SourceSequence < _matchedSequence ||
            latest.Revision(_draftDomain!) != _ackRevision ||
            !Equal(ExtractEvidence(latest, _draftDomain!), _target))
        {
            Unknown("Latest monitoring evidence no longer confirms the accepted target");
            return;
        }
        Confirmed = latest;
        State = MonitoringEditState.Complete;
        _editing = false;
        _draftDomain = null;
        _draftBaseline = null;
        _pinnedBlockTmId = null;
        _collisionOffsetDirty = false;
        _torqueMutexConflict = false;
        _transaction = null;
        LoadFromSnapshot(latest);
        Notice = "COMPLETE: correlated ACK and newer matching monitoring revision/document";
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
        State = MonitoringEditState.Unknown;
        Notice = reason;
        Notify();
    }

    private static bool Equal(JsonElement left, JsonElement right) =>
        JsonNode.DeepEquals(JsonNode.Parse(left.GetRawText()), JsonNode.Parse(right.GetRawText()));
}
