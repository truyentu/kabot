using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Backward;

public sealed partial class BackwardMotionViewModel
{
    private HmiTransactionKey? _transaction;
    private string? _txDomain;
    private string? _txDryRunSubOp;
    private long _expectedDryRunCount;
    private long _expectedAckCount;
    private JsonElement _target;
    private string? _ackRevision;
    private bool _ackReceived;
    private string? _txSuccessMessage;

    private bool Pending =>
        _transaction != null && State is BackwardEditState.Requested or BackwardEditState.Accepted;

    public async Task SaveConfigAsync()
    {
        if (!CanSaveConfig || ConfirmedSnapshot == null)
        {
            if (!_disposed)
            {
                Notice = ConfigWriteGuardReason() is { Length: > 0 } g
                    ? g
                    : "Resolve red-frame MOVEMENTS (0..60) validation errors before saving";
                Notify();
            }
            return;
        }

        var errs = BackwardMotionValidation.ValidateDraft(
            _enableInput, _movementsInput, _backwardWarningInput, out var parsedMovements);
        if (errs.Count > 0)
        {
            ValidationErrors = errs;
            Notify();
            return;
        }

        var targetDoc = JsonSerializer.SerializeToElement(new
        {
            enable = _enableInput,
            movements = parsedMovements,
            backward_warning = _backwardWarningInput
        });

        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedSnapshot.SavedRevision
        };
        if (_resetToDefaultsDraft && _enableInput && parsedMovements == 30 && !_backwardWarningInput)
        {
            payload["reset_to_defaults"] = true;
        }
        else
        {
            payload["policy"] = new Dictionary<string, object?>
            {
                ["enable"] = _enableInput,
                ["movements"] = parsedMovements,
                ["backward_warning"] = _backwardWarningInput
            };
        }

        await ExecuteCorrelatedOpAsync(
            domain: "backward_config",
            dryRunSubOp: null,
            op: "BACKWARD_CONFIG_SAVE",
            payload: payload,
            targetDoc: targetDoc,
            requiresConfigGuard: true,
            requiresExpertDryRun: false,
            successMessage:
                $"COMPLETE: Saved BACKWARD_STEP (ENABLE={(_enableInput ? "TRUE" : "FALSE")}, " +
                $"MOVEMENTS={parsedMovements}, WARNING={(_backwardWarningInput ? "TRUE" : "FALSE")}) " +
                "to HmiBackward/backward_config.yaml. Run Reload SIM to promote active policy.");
    }

    public async Task ReloadColdStartSimAsync()
    {
        if (!CanReloadColdStartSim || ConfirmedSnapshot == null)
        {
            if (!_disposed)
            {
                Notice = ConfigWriteGuardReason() is { Length: > 0 } g
                    ? g
                    : "Reload Files (SIM Cold Start) requires a saved revision pending reload with no unsaved draft";
                Notify();
            }
            return;
        }

        var expectedSavedRev = ConfirmedSnapshot.SavedRevision;
        var targetDoc = JsonSerializer.SerializeToElement(new
        {
            pending_cold_reload = false,
            reloaded_revision = expectedSavedRev
        });
        var payload = new Dictionary<string, object?>
        {
            ["expected_saved_revision"] = expectedSavedRev
        };

        await ExecuteCorrelatedOpAsync(
            domain: "backward_reload",
            dryRunSubOp: null,
            op: "BACKWARD_CONFIG_RELOAD_SIM",
            payload: payload,
            targetDoc: targetDoc,
            requiresConfigGuard: true,
            requiresExpertDryRun: false,
            successMessage:
                "COMPLETE: SIM Cold-Start Reload promoted saved backward_config.yaml into active policy (PDF 188 Step 5).");
    }

    public async Task MarkForwardCycleSimAsync()
    {
        if (!CanMarkForwardCycleSim || ConfirmedSnapshot == null) return;
        var targetDoc = JsonSerializer.SerializeToElement(new
        {
            op = "MARK_FWD",
            forward_cycle_observed = true,
            warning_latch_state = "ARMED_AFTER_FWD"
        });
        await ExecuteCorrelatedOpAsync(
            domain: "backward_dryrun",
            dryRunSubOp: "MARK_FWD",
            op: "BACKWARD_SIM_MARK_FORWARD_CYCLE",
            payload: new(),
            targetDoc: targetDoc,
            requiresConfigGuard: false,
            requiresExpertDryRun: true,
            successMessage:
                "COMPLETE: Forward cycle armed in SIM (ARMED_AFTER_FWD · 0 joint motion). Press Dry-Run BWD to test warning.");
    }

    public async Task DryRunPrecheckAsync()
    {
        if (!CanDryRunPrecheck || ConfirmedSnapshot == null) return;
        _expectedDryRunCount = ConfirmedSnapshot.WarningDryRun.DryRunCount + 1;
        var targetDoc = JsonSerializer.SerializeToElement(new
        {
            op = "DRYRUN",
            dryrun_count = _expectedDryRunCount
        });
        await ExecuteCorrelatedOpAsync(
            domain: "backward_dryrun",
            dryRunSubOp: "DRYRUN",
            op: "BACKWARD_DRYRUN_PRECHECK",
            payload: new(),
            targetDoc: targetDoc,
            requiresConfigGuard: false,
            requiresExpertDryRun: false,
            successMessage: null);
    }

    public async Task AcknowledgeWarningAsync()
    {
        if (!CanAcknowledgeWarning || ConfirmedSnapshot == null) return;
        _expectedAckCount = ConfirmedSnapshot.WarningDryRun.AckCount + 1;
        var targetDoc = JsonSerializer.SerializeToElement(new
        {
            op = "ACK",
            ack_count = _expectedAckCount,
            warning_latch_state = "ACKED_NEW_PRESS_REQUIRED"
        });
        await ExecuteCorrelatedOpAsync(
            domain: "backward_dryrun",
            dryRunSubOp: "ACK",
            op: "BACKWARD_WARNING_ACK",
            payload: new(),
            targetDoc: targetDoc,
            requiresConfigGuard: false,
            requiresExpertDryRun: false,
            successMessage:
                "COMPLETE: Warning acknowledged (0 motion · 0 replay). A NEW Start backwards press is required (§6.16).");
    }

    private async Task ExecuteCorrelatedOpAsync(
        string domain,
        string? dryRunSubOp,
        string op,
        Dictionary<string, object?> payload,
        JsonElement targetDoc,
        bool requiresConfigGuard,
        bool requiresExpertDryRun,
        string? successMessage)
    {
        var source = _session.State.Snapshot("hmi");
        if (source == null)
        {
            Unknown($"{op} missing authoritative HMI snapshot");
            return;
        }

        var reqId = Guid.NewGuid().ToString("N");
        payload["request_id"] = reqId;
        var key = new HmiTransactionKey(
            "backward." + domain,
            reqId,
            source.Metadata.SourceSession,
            source.Generation,
            source.Metadata.ContextRevision,
            source.Metadata.SourceSequence);

        _target = targetDoc.Clone();
        _transaction = key;
        _txDomain = domain;
        _txDryRunSubOp = dryRunSubOp;
        _ackRevision = null;
        _ackReceived = false;
        _txSuccessMessage = successMessage;

        _coordinator.Begin(key, _target);
        State = BackwardEditState.Requested;
        Notice = $"Requested {op} once; waiting for correlated ACK and newer SYNC readback";
        Notify();

        try
        {
            var guardErr = requiresConfigGuard
                ? ConfigWriteGuardReason()
                : DryRunGuardReason(requiresExpertDryRun);
            if (NeedsReadback || !Pending || !SameContext(key) || guardErr != "")
            {
                Unknown($"{op} guards changed before submission");
                return;
            }

            var result = await _runtime.SendAsync(op, payload, syncAfter: false);

            if (_disposed || _transaction != key || NeedsReadback || !Pending) return;
            _coordinator.Expire();
            if (_coordinator.Get(key.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown($"Late ACK after {op} transaction timeout");
                return;
            }
            if (!SameContext(key) || !_runtime.Fresh)
            {
                Unknown($"Source/context changed during {op}");
                return;
            }
            if (!ValidAck(result, domain, reqId, out var revision))
            {
                Unknown($"Malformed or mismatched {op} ACK");
                return;
            }

            _ackRevision = revision;
            _ackReceived = true;
            _coordinator.Acknowledge(key, true);
            State = BackwardEditState.Accepted;
            Notice = "ACCEPTED; waiting for newer matching SYNC readback";
            TryMatchObservedSnapshot(_observedSnapshot, _session.State.Snapshot("hmi")?.Metadata.SourceSequence ?? 0);
            Notify();

            if (State == BackwardEditState.Accepted && !_disposed && _transaction == key && !NeedsReadback)
            {
                await _runtime.SyncAsync();
            }
        }
        catch (Exception ex)
        {
            if (_disposed || _transaction != key || NeedsReadback) return;
            if (Equals(ex.Data["HmiDefinitiveRejection"], true))
            {
                _coordinator.Acknowledge(key, false);
                _transaction = null;
                _txDomain = null;
                _txDryRunSubOp = null;
                State = BackwardEditState.Rejected;
                Notice = "REJECTED: " + ex.Message;
                Notify();
            }
            else
            {
                Unknown($"{op} outcome UNKNOWN: " + ex.Message);
            }
        }
    }
}
