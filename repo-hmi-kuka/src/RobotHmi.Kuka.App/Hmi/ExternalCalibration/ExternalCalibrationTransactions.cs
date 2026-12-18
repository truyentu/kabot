using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.ExternalCalibration;

public sealed partial class ExternalCalibrationViewModel
{
    private HmiTransactionKey? _transaction;
    private JsonElement _target;
    private string? _ackRevision;
    private string? _matchedRevision;
    private string? _txSuccessMessage;

    private bool Pending => _transaction != null && State is ExternalCalibEditState.Requested or ExternalCalibEditState.Accepted;

    public async Task SaveNumericAsync()
    {
        if (!CanSaveNumeric || ConfirmedSnapshot == null)
        {
            if (!_disposed)
            {
                Notice = WriteGuardReason() is { Length: > 0 } g ? g : "Fix validation errors before saving numeric frame";
                Notify();
            }
            return;
        }

        bool isFixed = SelectedVariant == ExternalCalibVariant.FixedAndWorkpiece && SelectedFixedSubMode == FixedSubMode.FixedNumeric;
        bool isExtTool = SelectedVariant == ExternalCalibVariant.ExternalKinematics && SelectedExternalSubMode == ExternalSubMode.ExternalToolNumeric;
        bool isRail = SelectedVariant == ExternalCalibVariant.LinearUnit && SelectedLinearSubMode == LinearSubMode.RailNumeric;
        if (!isFixed && !isExtTool && !isRail) return;

        var errs = ExternalCalibrationValidation.ValidatePoseInputs(
            _numNameInput,
            [_numXInput, _numYInput, _numZInput, _numAInput, _numBInput, _numCInput],
            requireName: !isRail,
            out var pose);
        if (errs.Count > 0)
        {
            ValidationErrors = errs;
            Notify();
            return;
        }

        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedSnapshot.Revision,
            ["pose"] = pose
        };

        string successMsg;
        if (isFixed)
        {
            payload["target_kind"] = "FIXED_TOOL_NUMERIC";
            payload["id"] = SelectedFixedToolId;
            payload["parent_frame"] = "WORLD";
            payload["name"] = _numNameInput.Trim();
            successMsg = $"COMPLETE: Fixed Tool '{_numNameInput.Trim()}' saved in WORLD (external_calib.yaml).";
        }
        else if (isExtTool)
        {
            if (!ConfirmedSnapshot.StationFrames.TryGetValue(SelectedRotaryUnitId, out var stFrame) ||
                stFrame.RootPose == null || string.IsNullOrEmpty(stFrame.RootRevision))
            {
                Notice = $"Known external kinematic ROOT required for {SelectedRotaryUnitId} before saving External Tool";
                Notify();
                return;
            }
            payload["target_kind"] = "EXT_TOOL_NUMERIC";
            payload["id"] = SelectedExtToolId;
            payload["unit_id"] = SelectedRotaryUnitId;
            payload["parent_frame"] = "EXTERNAL_FLANGE";
            payload["root_revision"] = stFrame.RootRevision;
            payload["name"] = _numNameInput.Trim();
            successMsg = $"COMPLETE: External Tool '{_numNameInput.Trim()}' saved in EXTERNAL_FLANGE ({SelectedRotaryUnitId}).";
        }
        else
        {
            payload["target_kind"] = "RAIL_NUMERIC";
            payload["unit_id"] = "track_custom_1";
            payload["parent_frame"] = "ERSYSROOT";
            payload["rail_sign"] = SelectedRailSign;
            successMsg = "COMPLETE: Linear Unit $ET1_TFLA3 saved in ERSYSROOT (Base 0 points untouched).";
        }

        await ExecuteCorrelatedWriteAsync(
            "EXT_CAL_NUMERIC_SAVE",
            payload,
            ExternalCalibrationDocuments.Target("EXT_CAL_NUMERIC_SAVE", payload),
            successMsg);
    }

    public async Task SavePinAsync()
    {
        if (!CanSavePin || ConfirmedSnapshot == null)
        {
            if (!_disposed)
            {
                Notice = WriteGuardReason() is { Length: > 0 } g ? g : "Fix $ETx_TPINFL validation errors before saving";
                Notify();
            }
            return;
        }

        var errs = ExternalCalibrationValidation.ValidatePinInputs(_pinXInput, _pinYInput, _pinZInput, out var pinMm);
        if (errs.Count > 0)
        {
            ValidationErrors = errs;
            Notify();
            return;
        }

        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedSnapshot.Revision,
            ["unit_id"] = SelectedRotaryUnitId,
            ["pin_mm"] = pinMm
        };

        await ExecuteCorrelatedWriteAsync(
            "EXT_CAL_PIN_SAVE",
            payload,
            ExternalCalibrationDocuments.Target("EXT_CAL_PIN_SAVE", payload),
            $"COMPLETE: Reference pin ({SelectedRotaryUnitId}) saved to HmiExternalCalib/external_calib.yaml.");
    }

    public async Task CommitMeasuredSaveAsync()
    {
        if (!CanCommitMeasured || ConfirmedSnapshot?.Session?.Result is not { } res)
        {
            if (!_disposed)
            {
                Notice = "Solve must pass M10-G14 GOOD_POLICY before Save is enabled";
                Notify();
            }
            return;
        }

        var sess = ConfirmedSnapshot.Session;
        var payload = new Dictionary<string, object?>
        {
            ["token"] = sess.Token,
            ["result_token"] = res.ResultToken,
            ["name"] = _measuredNameInput.Trim()
        };

        await ExecuteCorrelatedWriteAsync(
            "EXT_CAL_SAVE",
            payload,
            ExternalCalibrationDocuments.Target("EXT_CAL_SAVE", payload),
            $"COMPLETE: {sess.Method} saved ({(sess.Method is "EXT_ROOT_4PIN" or "EXT_OFFSET_3PT" ? "HmiStation.saved updated · applied unchanged" : "external_calib.yaml updated")}).");
    }

    public async Task BeginSessionAsync()
    {
        if (_sessionBusy || Pending || NeedsReadback || ConfirmedSnapshot == null) return;
        if (WriteGuardReason() is { Length: > 0 } guard)
        {
            Notice = guard;
            Notify();
            return;
        }

        var method = ActiveMeasuredMethodCode;
        if (string.IsNullOrEmpty(method)) return;

        if (method == "WORKPIECE_INDIRECT")
        {
            var cadErrs = ExternalCalibrationValidation.ValidateCadMatrix(GetCadRowStrings(), out _);
            if (cadErrs.Count > 0)
            {
                ValidationErrors = cadErrs;
                Notice = cadErrs[0].Message;
                Notify();
                return;
            }
        }

        var payload = new Dictionary<string, object?>
        {
            ["method"] = method,
            ["expected_revision"] = ConfirmedSnapshot.Revision,
            ["ref_tool_id"] = SelectedRefToolId
        };

        if (method is "FIXED_TCP_5D" or "FIXED_TCP_6D")
            payload["id"] = SelectedFixedToolId;
        else if (method is "WORKPIECE_DIRECT" or "WORKPIECE_INDIRECT")
        {
            payload["id"] = SelectedWorkpieceId;
            payload["fixed_tool_id"] = SelectedFixedToolId;
        }
        else if (method is "EXT_ROOT_4PIN" or "EXT_OFFSET_3PT")
        {
            payload["unit_id"] = SelectedRotaryUnitId;
            payload["expected_station_revision"] = ConfirmedSnapshot.StationSavedRevision;
        }
        else if (method is "EXT_TOOL_5D" or "EXT_TOOL_6D")
        {
            payload["id"] = SelectedExtToolId;
            payload["unit_id"] = SelectedRotaryUnitId;
            payload["expected_station_revision"] = ConfirmedSnapshot.StationSavedRevision;
        }
        else if (method == "RAIL_3TOUCH")
        {
            payload["unit_id"] = "track_custom_1";
            payload["rail_sign"] = SelectedRailSign;
        }

        await RunSessionRpcAsync("EXT_CAL_BEGIN", payload, $"Session started for {method} (0 runtime mutations).");
    }

    public async Task LoadSimSampleAsync()
    {
        if (_sessionBusy || Pending || NeedsReadback || ConfirmedSnapshot?.Session is not { Valid: true } s) return;
        int nextIdx = s.Samples.Count;
        if (nextIdx >= s.Required) return;

        var payload = new Dictionary<string, object?>
        {
            ["token"] = s.Token,
            ["index"] = nextIdx,
            ["scenario"] = SelectedSimScenario
        };
        await RunSessionRpcAsync("EXT_CAL_SIM_SAMPLE", payload, $"Loaded SIM '{SelectedSimScenario}' sample for P{nextIdx + 1}.");
    }

    public async Task CapturePointAsync()
    {
        if (_sessionBusy || Pending || NeedsReadback || ConfirmedSnapshot?.Session is not { Valid: true } s) return;
        int nextIdx = s.Samples.Count;
        if (nextIdx >= s.Required || s.CurrentSample == null)
        {
            Notice = "Load or refresh current sample before capturing point";
            Notify();
            return;
        }

        var payload = new Dictionary<string, object?>
        {
            ["token"] = s.Token,
            ["index"] = nextIdx,
            ["sample_id"] = s.CurrentSample.Id,
            ["frame"] = s.CurrentSample.Frame,
            ["alignment_ack"] = AlignmentAckChecked
        };

        if (s.Method == "WORKPIECE_INDIRECT")
        {
            var cadErrs = ExternalCalibrationValidation.ValidateCadMatrix(GetCadRowStrings(), out var cadPts);
            if (cadErrs.Count > 0)
            {
                ValidationErrors = cadErrs;
                Notice = cadErrs[0].Message;
                Notify();
                return;
            }
            payload["cad_point"] = cadPts[nextIdx];
        }

        await RunSessionRpcAsync("EXT_CAL_CAPTURE", payload, $"Captured point P{nextIdx + 1}/{s.Required}.");
    }

    public async Task RetakeLastPointAsync()
    {
        if (_sessionBusy || Pending || NeedsReadback || ConfirmedSnapshot?.Session is not { Valid: true } s) return;
        if (s.Samples.Count == 0) return;
        int targetIdx = s.Samples.Count - 1;
        var payload = new Dictionary<string, object?>
        {
            ["token"] = s.Token,
            ["index"] = targetIdx
        };
        await RunSessionRpcAsync("EXT_CAL_RETAKE", payload, $"Retaking from P{targetIdx + 1}.");
    }

    public async Task SolveSessionAsync()
    {
        if (_sessionBusy || Pending || NeedsReadback || ConfirmedSnapshot?.Session is not { Valid: true } s) return;
        if (s.Samples.Count != s.Required) return;
        var payload = new Dictionary<string, object?> { ["token"] = s.Token };
        await RunSessionRpcAsync("EXT_CAL_SOLVE", payload, "Evaluated SE(3) solver against active M10-G14 tolerances.");
    }

    public async Task CancelSessionAsync()
    {
        if (_sessionBusy || Pending || NeedsReadback || ConfirmedSnapshot?.Session is not { } s) return;
        var payload = new Dictionary<string, object?> { ["token"] = s.Token };
        await RunSessionRpcAsync("EXT_CAL_CANCEL", payload, "Cancelled active measured calibration session.");
    }

    private async Task RunSessionRpcAsync(string op, Dictionary<string, object?> payload, string okNotice)
    {
        _sessionBusy = true;
        Notify();
        try
        {
            await _runtime.SendAsync(op, payload, syncAfter: true);
            Notice = okNotice;
        }
        catch (Exception ex)
        {
            Notice = $"{op} rejected: {ex.Message}";
        }
        finally
        {
            _sessionBusy = false;
            Notify();
        }
    }

    private async Task ExecuteCorrelatedWriteAsync(
        string op,
        Dictionary<string, object?> payload,
        JsonElement targetDoc,
        string successMessage)
    {
        var source = _session.State.Snapshot("hmi")!;
        var key = new HmiTransactionKey(
            "extcal.write",
            Guid.NewGuid().ToString("N"),
            source.Metadata.SourceSession,
            source.Generation,
            source.Metadata.ContextRevision,
            source.Metadata.SourceSequence);

        _target = targetDoc.Clone();
        _transaction = key;
        _ackRevision = null;
        _matchedRevision = null;
        _txSuccessMessage = successMessage;

        _coordinator.Begin(key, _target);
        State = ExternalCalibEditState.Requested;
        Notice = $"Requested {op} once; waiting for correlated ACK and newer SYNC readback";
        Notify();

        try
        {
            if (NeedsReadback || !Pending || !SameContext(key) || WriteGuardReason() != "")
            {
                Unknown($"{op} write guards changed before submission");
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
            if (!ValidAck(result, out var revision))
            {
                Unknown($"Malformed or mismatched {op} ACK");
                return;
            }
            _ackRevision = revision;
            if (_matchedRevision != null && _matchedRevision != _ackRevision)
            {
                Unknown($"Readback revision differs from correlated {op} ACK");
                return;
            }
            _coordinator.Acknowledge(key, true);
            State = ExternalCalibEditState.Accepted;
            Notice = "ACCEPTED; waiting for newer matching SYNC readback";
            CompleteIfConfirmed();
            Notify();
            if (State == ExternalCalibEditState.Accepted && !_disposed && _transaction == key && !NeedsReadback)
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
                State = ExternalCalibEditState.Rejected;
                Notice = "REJECTED: " + ex.Message;
                Notify();
            }
            else
            {
                Unknown($"{op} outcome UNKNOWN: " + ex.Message);
            }
        }
    }

    public async Task ReadbackAsync()
    {
        if (!CanReadback) return;
        _reading = true;
        Notice = "Reading back authoritative CORE_SIM External/Fixed calibration & Station state…";
        Notify();
        try
        {
            await _runtime.SyncAsync();
            if (_disposed) return;
            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f &&
                ExternalCalibrationSnapshot.TryRead(f) is { } snap)
            {
                _observedSnapshot = snap;
                ConfirmedSnapshot = snap;
                RebuildSlotAndSessionCollections(snap);
                _readbackReady = true;
                Notice = $"Readback confirmed ExternalCalib r{snap.Version} ({ShortHash(snap.Revision)}). Discard is now enabled.";
            }
            else
            {
                Notice = "Readback failed; authoritative snapshot still unavailable";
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
        }
        ClearLocalDrafts();
        Notice = "Discarded local draft; confirmed External/Fixed calibration & Station state preserved.";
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
            if (_transaction is { } activeKey && _coordinator.Get(activeKey.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown("External calibration transaction timed out before readback");
            }
            if (Pending && _transaction is { } k && !SameContext(k))
            {
                Unknown("Context/session changed while external calibration write was in flight");
            }
            if (IsEditing && !Pending && !NeedsReadback &&
                (_draftContext != _runtime.CaptureContext ||
                 _draftGeneration != _session.State.Generation ||
                 WriteGuardReason() != ""))
            {
                Unknown("Context drifted during unsent draft; Readback required before Discard");
            }

            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f)
            {
                ObserveSnapshots(f);
            }
            else if (Pending)
            {
                Unknown("Connection/freshness lost before external calibration readback");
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
        var snap = ExternalCalibrationSnapshot.TryRead(facts);
        if (snap == null) return;

        var hmiSnap = _session.State.Snapshot("hmi");
        var seq = hmiSnap?.Metadata.SourceSequence ?? 0;

        _observedSnapshot = snap;

        if (!Pending && !NeedsReadback)
        {
            bool revChanged = ConfirmedSnapshot?.Revision != snap.Revision;
            ConfirmedSnapshot = snap;
            RebuildSlotAndSessionCollections(snap);
            if (!IsEditing && (revChanged || !_inputsInitialized))
            {
                SyncInputsFromConfirmed();
            }
            return;
        }

        if (Pending && _transaction is { } key && seq > key.BaselineSequence)
        {
            if (_ackRevision != null && snap.Revision == _ackRevision)
            {
                _matchedRevision = snap.Revision;
                CompleteIfConfirmed();
            }
        }
    }

    private void CompleteIfConfirmed()
    {
        if (_transaction is not { } key || _ackRevision == null || _matchedRevision == null || _observedSnapshot == null)
            return;
        if (_matchedRevision != _ackRevision)
        {
            Unknown("Readback revision mismatch after correlated ACK");
            return;
        }
        var hmiSnap = _session.State.Snapshot("hmi");
        if (hmiSnap == null) return;
        _coordinator.Observe(key.Domain, hmiSnap.Metadata, _target);

        var doneMsg = _txSuccessMessage ?? "COMPLETE: Confirmed by newer CORE_SIM SYNC readback.";
        ConfirmedSnapshot = _observedSnapshot;
        _transaction = null;
        _numericEditing = false;
        _pinEditing = false;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        RebuildSlotAndSessionCollections(_observedSnapshot);
        SyncInputsFromConfirmed();
        State = ExternalCalibEditState.Complete;
        Notice = doneMsg;
        Notify();
    }

    private void Unknown(string reason)
    {
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
        }
        NeedsReadback = true;
        _readbackReady = false;
        State = ExternalCalibEditState.Unknown;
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

    private static bool ValidAck(JsonElement result, out string revision)
    {
        revision = "";
        if (!result.TryGetProperty("accepted", out var acc) || acc.ValueKind != JsonValueKind.True) return false;
        if (!result.TryGetProperty("domain", out var dom) || dom.GetString() != "external_calibration") return false;
        if (!result.TryGetProperty("revision", out var rev) || rev.ValueKind != JsonValueKind.String) return false;
        var s = rev.GetString() ?? "";
        if (s.Length != 64 || !s.All(Uri.IsHexDigit)) return false;
        revision = s;
        return true;
    }
}
