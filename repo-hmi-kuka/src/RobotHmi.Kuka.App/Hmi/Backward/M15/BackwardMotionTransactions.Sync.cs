using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Backward;

public sealed partial class BackwardMotionViewModel
{
    public async Task ReadbackAsync()
    {
        if (!CanReadback) return;
        _reading = true;
        Notice = "Reading back authoritative CORE_SIM backward configuration…";
        Notify();
        try
        {
            await _runtime.SyncAsync();
            if (_disposed) return;
            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f &&
                BackwardConfigSnapshot.TryRead(f) is { } snap)
            {
                _observedSnapshot = snap;
                ConfirmedSnapshot = snap;
                SyncFenceRows(snap.FenceReasons);
                RefreshSysVarRows();
                _readbackReady = true;
                Notice =
                    $"Readback confirmed Saved r{snap.SavedVersion} ({ShortHash(snap.SavedRevision)}) / " +
                    $"Reloaded r{snap.ReloadedVersion} ({ShortHash(snap.ReloadedRevision)}). Discard is now enabled.";
            }
            else
            {
                Notice = "Readback failed; authoritative backward_config snapshot still unavailable";
            }
        }
        catch (Exception ex)
        {
            Notice = "Readback failed: " + ex.Message;
        }
        finally
        {
            _reading = false;
            Notify();
        }
    }

    public async Task DiscardAsync()
    {
        if (!CanDiscard) return;
        var shouldLeave = _leaveAfterDiscard || PresentationHidden;
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
            _txDomain = null;
            _txDryRunSubOp = null;
        }
        ClearDraft();
        Notice = "Discarded local draft; confirmed backward_config.yaml and active SIM reload unchanged.";
        Notify();
        if (shouldLeave) LeaveRequested?.Invoke();
        await Task.CompletedTask;
    }

    public void Refresh()
    {
        if (_disposed || _refreshing) return;
        _refreshing = true;
        try
        {
            _coordinator.Expire();
            if (_transaction is { } activeKey &&
                _coordinator.Get(activeKey.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown("Backward motion transaction timed out before readback");
            }
            if (Pending && _transaction is { } k && !SameContext(k))
            {
                Unknown("Context/session changed while backward motion transaction was in flight");
            }
            if (_editing && !Pending && !NeedsReadback &&
                (_draftContext != _runtime.CaptureContext ||
                 _draftGeneration != _session.State.Generation ||
                 ConfigWriteGuardReason() != ""))
            {
                Unknown("Context drifted during unsent backward draft; Readback required before Discard");
            }

            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f)
            {
                ObserveSnapshots(f);
            }
            else if (Pending)
            {
                Unknown("Connection/freshness lost before backward motion readback");
            }
        }
        finally
        {
            _refreshing = false;
            Notify();
        }
    }

    private void ObserveSnapshots(JsonElement facts)
    {
        var snap = BackwardConfigSnapshot.TryRead(facts);
        if (snap == null) return;

        var hmiSnap = _session.State.Snapshot("hmi");
        var seq = hmiSnap?.Metadata.SourceSequence ?? 0;
        _observedSnapshot = snap;

        if (!Pending && !NeedsReadback)
        {
            bool savedChanged = ConfirmedSnapshot?.SavedRevision != snap.SavedRevision;
            ConfirmedSnapshot = snap;
            SyncFenceRows(snap.FenceReasons);
            RefreshSysVarRows();
            if (!_editing && (savedChanged || !_inputsInitialized))
            {
                SyncInputsFromConfirmed();
            }
            return;
        }

        TryMatchObservedSnapshot(snap, seq);
    }

    private void TryMatchObservedSnapshot(BackwardConfigSnapshot? snap, long seq)
    {
        if (!Pending || !_ackReceived || _transaction is not { } key || snap == null || seq <= key.BaselineSequence)
            return;

        JsonElement observedTarget;
        if (_txDomain == "backward_config")
        {
            if (snap.SavedRevision != _ackRevision) return;
            observedTarget = JsonSerializer.SerializeToElement(new
            {
                enable = snap.Saved.Enable,
                movements = snap.Saved.Movements,
                backward_warning = snap.Saved.BackwardWarning
            });
        }
        else if (_txDomain == "backward_reload")
        {
            if (snap.PendingColdReload || snap.ReloadedRevision != _ackRevision) return;
            observedTarget = JsonSerializer.SerializeToElement(new
            {
                pending_cold_reload = snap.PendingColdReload,
                reloaded_revision = snap.ReloadedRevision
            });
        }
        else if (_txDomain == "backward_dryrun")
        {
            if (_txDryRunSubOp == "MARK_FWD")
            {
                if (!snap.WarningDryRun.ForwardCycleObserved ||
                    snap.WarningDryRun.WarningLatchState != "ARMED_AFTER_FWD")
                    return;
                observedTarget = JsonSerializer.SerializeToElement(new
                {
                    op = "MARK_FWD",
                    forward_cycle_observed = snap.WarningDryRun.ForwardCycleObserved,
                    warning_latch_state = snap.WarningDryRun.WarningLatchState
                });
            }
            else if (_txDryRunSubOp == "DRYRUN")
            {
                if (snap.WarningDryRun.DryRunCount != _expectedDryRunCount) return;
                observedTarget = JsonSerializer.SerializeToElement(new
                {
                    op = "DRYRUN",
                    dryrun_count = snap.WarningDryRun.DryRunCount
                });
            }
            else
            {
                if (snap.WarningDryRun.AckCount != _expectedAckCount ||
                    snap.WarningDryRun.WarningLatchState != "ACKED_NEW_PRESS_REQUIRED")
                    return;
                observedTarget = JsonSerializer.SerializeToElement(new
                {
                    op = "ACK",
                    ack_count = snap.WarningDryRun.AckCount,
                    warning_latch_state = snap.WarningDryRun.WarningLatchState
                });
            }
        }
        else return;

        var hmiSnap = _session.State.Snapshot("hmi");
        if (hmiSnap == null || !_coordinator.Observe(key.Domain, hmiSnap.Metadata, observedTarget))
        {
            Unknown("Readback payload mismatch after correlated backward ACK");
            return;
        }

        ConfirmedSnapshot = snap;
        SyncFenceRows(snap.FenceReasons);
        RefreshSysVarRows();

        var doneMsg = _txSuccessMessage ?? BuildDryRunOutcomeNotice(snap);
        _transaction = null;
        _txDomain = null;
        _txDryRunSubOp = null;
        _editing = false;
        _resetToDefaultsDraft = false;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        SyncInputsFromConfirmed();
        State = BackwardEditState.Complete;
        Notice = doneMsg;
    }

    private static string BuildDryRunOutcomeNotice(BackwardConfigSnapshot snap) =>
        snap.WarningDryRun.LastDryRunOutcome switch
        {
            "WARNING_LATCHED_FIRST_PRESS" =>
                "WARNING LATCHED (0 motion): \"Caution! Robot is moving backwards.\" Acknowledge warning first, then press again.",
            "BLOCKED_M15_RUNTIME_GATE" =>
                "DRY-RUN COMPLETE (0 motion): Pre-gates passed; use R07 Execution Flow Start backwards (#BSTEP) for T1 motion.",
            "DEACTIVATED_ENABLE_FALSE" =>
                "DEACTIVATED (0 motion): Reloaded ENABLE=FALSE disables Start backwards key.",
            "DEACTIVATED_ZERO_BUFFER" =>
                "DEACTIVATED (0 motion): Reloaded MOVEMENTS=0 records zero motions for backward step.",
            _ => "COMPLETE: Confirmed by newer CORE_SIM SYNC readback."
        };

    private void Unknown(string reason)
    {
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
            _txDomain = null;
            _txDryRunSubOp = null;
        }
        NeedsReadback = true;
        _readbackReady = false;
        State = BackwardEditState.Unknown;
        Notice = "UNKNOWN: " + reason + " · confirmed state preserved · zero replay.";
        Notify();
    }

    private bool SameContext(HmiTransactionKey key)
    {
        var snap = _session.State.Snapshot("hmi");
        return snap != null &&
               snap.Metadata.SourceSession == key.SourceSession &&
               snap.Generation == key.Generation &&
               snap.Metadata.ContextRevision == key.ContextRevision;
    }

    private static bool ValidAck(
        JsonElement result, string expectedDomain, string expectedReqId, out string revision)
    {
        revision = "";
        if (!result.TryGetProperty("accepted", out var acc) || acc.ValueKind != JsonValueKind.True) return false;
        if (!result.TryGetProperty("domain", out var dom) || dom.GetString() != expectedDomain) return false;
        if (!result.TryGetProperty("request_id", out var rid) || rid.GetString() != expectedReqId) return false;
        if (result.TryGetProperty("motion_dispatched", out var md) && md.ValueKind == JsonValueKind.True) return false;
        if (result.TryGetProperty("executor_backward_called", out var eb) && eb.ValueKind == JsonValueKind.True) return false;

        var revProp = expectedDomain == "backward_reload" ? "reloaded_revision" : "saved_revision";
        if (!result.TryGetProperty(revProp, out var rev) || rev.ValueKind != JsonValueKind.String) return false;
        var s = rev.GetString() ?? "";
        if (s.Length != 64 || !s.All(Uri.IsHexDigit)) return false;
        revision = s;
        return true;
    }
}
