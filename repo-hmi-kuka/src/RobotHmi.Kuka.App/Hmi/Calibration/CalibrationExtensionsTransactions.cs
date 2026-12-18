using System.Globalization;
using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Calibration;

public sealed partial class CalibrationExtensionsViewModel
{
    private HmiTransactionKey? _transaction;
    private JsonElement _target;
    private CalibrationToleranceValues? _targetPolicyValues;
    private string? _ackRevision;
    private string? _matchedRevision;
    private long _matchedSequence;

    private bool Pending => _transaction != null && State is CalibrationExtEditState.Requested or CalibrationExtEditState.Accepted;

    public async Task SavePolicyAsync()
    {
        if (!CanSavePolicy || _policyDraftBaseline == null)
        {
            if (!_disposed) { Notice = PolicyWriteGuardReason() is { Length: > 0 } g ? g : "Validate calibration tolerances before saving"; Notify(); }
            return;
        }
        var errs = CalibrationExtensionsValidation.ValidateTolerances(
            _minToolDistanceInput, _minBaseDistanceInput, _minAngleInput, _maxErrorInput, out var parsed);
        if (errs.Count > 0 || parsed == null)
        {
            ValidationErrors = errs;
            Notify();
            return;
        }

        var source = _session.State.Snapshot("hmi")!;
        var key = new HmiTransactionKey(
            "calibration.policy",
            Guid.NewGuid().ToString("N"),
            source.Metadata.SourceSession,
            source.Generation,
            source.Metadata.ContextRevision,
            source.Metadata.SourceSequence);

        var targetDoc = CalibrationExtensionsDocuments.Tolerances(parsed);
        _target = targetDoc.Clone();
        _targetPolicyValues = parsed;
        _transaction = key;
        _ackRevision = null;
        _matchedRevision = null;
        _matchedSequence = 0;

        _coordinator.Begin(key, _target);
        State = CalibrationExtEditState.Requested;
        Notice = "Requested CAL_POLICY_SAVE once; waiting for correlated ACK and newer SYNC readback";
        Notify();

        try
        {
            if (NeedsReadback || !Pending || !SameContext(key) || PolicyWriteGuardReason() != "")
            {
                Unknown("Calibration policy write guards changed before submission");
                return;
            }
            var result = await _runtime.SendAsync("CAL_POLICY_SAVE", new()
            {
                ["expected_revision"] = _policyDraftBaseline.Revision,
                ["tolerances"] = targetDoc.Clone()
            }, syncAfter: false);

            if (_disposed || _transaction != key || NeedsReadback || !Pending) return;
            _coordinator.Expire();
            if (_coordinator.Get(key.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown("Late ACK after calibration policy transaction timeout");
                return;
            }
            if (!SameContext(key) || !_runtime.Fresh)
            {
                Unknown("Source/context changed during calibration policy save");
                return;
            }
            if (!ValidPolicyAck(result, out var revision))
            {
                Unknown("Malformed or mismatched calibration policy ACK");
                return;
            }
            _ackRevision = revision;
            if (_matchedRevision != null && _matchedRevision != _ackRevision)
            {
                Unknown("Readback policy revision differs from correlated ACK");
                return;
            }
            _coordinator.Acknowledge(key, true);
            State = CalibrationExtEditState.Accepted;
            Notice = "ACCEPTED; waiting for newer matching SYNC readback";
            CompleteIfConfirmed();
            Notify();
            if (State == CalibrationExtEditState.Accepted && !_disposed && _transaction == key && !NeedsReadback)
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
                State = CalibrationExtEditState.Rejected;
                Notice = "REJECTED: " + ex.Message;
                Notify();
            }
            else
            {
                Unknown("Calibration policy save outcome UNKNOWN: " + ex.Message);
            }
        }
    }

    public async Task ReadbackAsync()
    {
        if (!CanReadback) return;
        _reading = true;
        Notice = "Reading back authoritative CORE_SIM calibration state…";
        Notify();
        try
        {
            await _runtime.SyncAsync();
            if (_disposed) return;
            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f &&
                CalibrationPolicySnapshot.TryRead(f) is { } snap)
            {
                _observedPolicy = snap;
                ConfirmedPolicy = snap;
                _readbackReady = true;
                Notice = $"Readback confirmed r{snap.Version} ({ShortHash(snap.Revision)}). Discard is now enabled.";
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
        if (_methodActive && _methodToken != null && _runtime.Fresh)
        {
            var token = _methodToken;
            _methodBusy = true;
            Notify();
            try { await _runtime.SendAsync("CAL_CANCEL", new() { ["token"] = token }, syncAfter: true); }
            catch (Exception) { /* Discard never replays an uncertain capture/save */ }
            finally { _methodBusy = false; }
        }
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
        }
        ClearPolicyDraft();
        ClearMethodSession();
        Notice = "Discarded local draft/session; confirmed tolerances and frame catalog unchanged.";
        Notify();
        LeaveRequested?.Invoke();
    }

    // Method session operations (ABC World 5D/6D, ABC 2-point, XYZ Reference, Base Indirect)
    public async Task BeginMethodAsync()
    {
        if (!CanBeginMethod) return;
        var method = ExpectedMethodCode;
        var isBase = SelectedVariant == CalibrationExtVariant.BaseIndirect;
        var id = isBase ? SelectedTargetBase!.Id : SelectedTargetTool!.Id;
        var rev = isBase ? SelectedTargetBase!.Revision : SelectedTargetTool!.Revision;

        _methodBusy = true;
        _methodInvalidated = false;
        _methodResult = null;
        _captureConfirmOpen = false;
        _pendingSampleId = null;
        _alignmentAck = false;
        _swapAck = false;
        _capturedCount = 0;
        CapturedMeasurements.Clear();
        foreach (var row in IndirectCadRows) { row.Captured = false; row.ErrorMm = null; row.Failed = false; }
        Notify();

        try
        {
            var payload = new Dictionary<string, object?>
            {
                ["kind"] = isBase ? "base" : "tool",
                ["method"] = method,
                ["id"] = id,
                ["expected_revision"] = rev
            };
            if (SelectedVariant == CalibrationExtVariant.XyzReference && SelectedRefTool != null)
            {
                payload["ref_tool_id"] = SelectedRefTool.Id;
                payload["expected_ref_revision"] = SelectedRefTool.Revision;
            }
            var response = await _runtime.SendAsync("CAL_BEGIN", payload, syncAfter: true);
            var token = response.GetProperty("token").GetString();
            if (string.IsNullOrEmpty(token) || CalibrationFacts is not { } cf ||
                cf.GetProperty("token").GetString() != token || !cf.GetProperty("valid").GetBoolean())
                throw new InvalidOperationException("CAL_BEGIN readback UNKNOWN; reopen required");

            _methodToken = token;
            _activeMethodCode = method;
            _methodDraftContext = _runtime.CaptureContext;
            _methodActive = true;
            if (string.IsNullOrWhiteSpace(_methodRecordName))
                _methodRecordName = isBase ? SelectedTargetBase!.Name : SelectedTargetTool!.Name;
            Notice = $"Started {method} session (token pinned). Capture ordered points without axis motion.";
        }
        catch (Exception ex)
        {
            Notice = "Start calibration failed: " + ex.Message;
            ClearMethodSession();
        }
        finally
        {
            _methodBusy = false;
            Notify();
        }
    }

    public async Task FeedMethodSyntheticAsync(string? scenario)
    {
        if (!CanFeedMethodSynthetic || _methodToken == null) return;
        _methodBusy = true;
        Notify();
        try
        {
            await _runtime.SendAsync("CAL_SIM_SAMPLE", new()
            {
                ["token"] = _methodToken,
                ["index"] = _capturedCount,
                ["scenario"] = string.IsNullOrEmpty(scenario) ? "ideal" : scenario
            }, syncAfter: true);
            Notice = $"SYNTHETIC ({scenario ?? "ideal"}) fixture loaded for P{_capturedCount + 1}/{RequiredMethodPoints}. Press Calibrate → Yes.";
        }
        catch (Exception ex)
        {
            HandleMethodError(ex);
        }
        finally
        {
            _methodBusy = false;
            Notify();
        }
    }

    private void PinCurrentSample()
    {
        if (!CanCalibratePoint || CurrentCalibrationSample is not { } sample) return;
        _pendingSampleId = sample.GetProperty("id").GetString();
        _captureConfirmOpen = true;
        Notice = $"Confirm P{_capturedCount + 1}/{RequiredMethodPoints}? Yes commits capture ACK; No keeps count unchanged.";
        Notify();
    }

    private void RejectCapture()
    {
        _captureConfirmOpen = false;
        _pendingSampleId = null;
        Notice = "Capture cancelled; no point added.";
        Notify();
    }

    public async Task ConfirmCaptureAsync()
    {
        if (!CanConfirmCapture || _methodToken == null) return;
        var sample = CurrentCalibrationSample;
        if (sample == null || sample.Value.GetProperty("id").GetString() != _pendingSampleId)
        {
            RejectCapture();
            Notice = "Sample changed before Yes; press Calibrate again.";
            return;
        }
        var sampleId = _pendingSampleId!;
        var index = _capturedCount;
        var frame = sample.Value.GetProperty("frame").GetString();
        _captureConfirmOpen = false;
        _methodBusy = true;
        Notify();

        try
        {
            var payload = new Dictionary<string, object?>
            {
                ["token"] = _methodToken,
                ["index"] = index,
                ["sample_id"] = sampleId,
                ["frame"] = frame
            };
            if (SelectedVariant == CalibrationExtVariant.AbcWorld)
                payload["alignment_ack"] = _alignmentAck;
            if (SelectedVariant == CalibrationExtVariant.XyzReference && index == 1)
                payload["swap_ack"] = _swapAck;
            if (SelectedVariant == CalibrationExtVariant.BaseIndirect)
            {
                if (!IndirectCadRows[index].TryParse(out var cad))
                    throw new InvalidOperationException("CAD point coordinates must be finite");
                payload["cad_point"] = cad;
            }
            var response = await _runtime.SendAsync("CAL_CAPTURE", payload, syncAfter: true);
            if (response.GetProperty("count").GetInt32() != index + 1 ||
                response.GetProperty("sample_id").GetString() != sampleId ||
                CalibrationFacts is not { } cf ||
                cf.GetProperty("samples").GetArrayLength() != index + 1)
                throw new InvalidOperationException("Capture ACK/readback mismatch");

            _pendingSampleId = null;
            _methodResult = null;
            SyncMethodSamplesFromCore(cf);
            Notice = $"Acknowledged P{index + 1}/{RequiredMethodPoints}.";
        }
        catch (Exception ex)
        {
            HandleMethodError(ex);
        }
        finally
        {
            _methodBusy = false;
            Notify();
        }
    }

    public async Task RetakePointAsync()
    {
        if (!CanRetakePoint || _methodToken == null) return;
        var index = _selectedMeasurementIndex;
        _methodBusy = true;
        Notify();
        try
        {
            var response = await _runtime.SendAsync("CAL_RETAKE", new()
            {
                ["token"] = _methodToken,
                ["index"] = index
            }, syncAfter: true);
            if (response.GetProperty("count").GetInt32() != index || CalibrationFacts is not { } cf)
                throw new InvalidOperationException("Retake readback mismatch");
            _methodResult = null;
            SyncMethodSamplesFromCore(cf);
            Notice = $"Retook from P{index + 1}; suffix and prior result cleared.";
        }
        catch (Exception ex)
        {
            HandleMethodError(ex);
        }
        finally
        {
            _methodBusy = false;
            Notify();
        }
    }

    public async Task SolveMethodAsync()
    {
        if (!CanSolveMethod || _methodToken == null) return;
        _methodBusy = true;
        Notify();
        try
        {
            var response = await _runtime.SendAsync("CAL_SOLVE", new()
            {
                ["token"] = _methodToken
            }, syncAfter: true);
            var res = response.GetProperty("result");
            if (CalibrationFacts is not { } cf ||
                cf.GetProperty("result").GetProperty("result_token").GetString() != res.GetProperty("result_token").GetString())
                throw new InvalidOperationException("Solve readback mismatch");

            _methodResult = res.Clone();
            ApplyIndirectErrorsFromResult(res);
            Notice = MethodQualityPass
                ? "GOOD_POLICY: passes active M10-G14 tolerances. Save updates catalog only (active Jog unchanged)."
                : "BAD_POLICY: rejected by M10-G14 tolerances (Save locked). Use Retake to re-measure.";
        }
        catch (Exception ex)
        {
            HandleMethodError(ex);
        }
        finally
        {
            _methodBusy = false;
            Notify();
        }
    }

    public async Task SaveMethodAsync(bool handoffToAbcWorld)
    {
        if (!CanSaveMethod || _methodToken == null || _methodResult is not { } res) return;
        var resultToken = res.GetProperty("result_token").GetString()!;
        var name = _methodRecordName.Trim();
        var savedToolId = SelectedTargetTool?.Id;
        var savedMethod = _activeMethodCode;

        _methodBusy = true;
        Notify();
        try
        {
            var response = await _runtime.SendAsync("CAL_SAVE", new()
            {
                ["token"] = _methodToken,
                ["result_token"] = resultToken,
                ["name"] = name
            }, syncAfter: true);
            var newRev = response.GetProperty("revision").GetString();
            if (!_runtime.Fresh || string.IsNullOrEmpty(newRev))
                throw new InvalidOperationException("Calibration Save readback UNKNOWN");

            ClearMethodSession();
            if (_runtime.Facts is { } f) RebuildFrameCatalogOptions(f);

            if (handoffToAbcWorld && savedToolId != null)
            {
                _variant = CalibrationExtVariant.AbcWorld;
                _selectedTargetTool = ToolOptions.FirstOrDefault(t => t.Id == savedToolId) ?? _selectedTargetTool;
                SyncMethodRecordNameFromSelection();
                Notice = $"Saved {savedMethod} (rev {ShortHash(newRev)}). Opened ABC World with preserved XYZ; active Jog unchanged.";
            }
            else
            {
                Notice = $"Saved {savedMethod} to catalog (rev {ShortHash(newRev)}). Active Jog and loaded program unchanged.";
            }
        }
        catch (Exception ex)
        {
            HandleMethodError(ex);
        }
        finally
        {
            _methodBusy = false;
            Notify();
        }
    }

    private void HandleMethodError(Exception ex)
    {
        if (Equals(ex.Data["HmiDefinitiveRejection"], true))
        {
            Notice = "REJECTED: " + ex.Message;
        }
        else
        {
            _methodInvalidated = true;
            Notice = "Calibration session invalidated/UNKNOWN: " + ex.Message + " · Discard and reopen.";
        }
    }

    private void ApplyIndirectErrorsFromResult(JsonElement res)
    {
        if (SelectedVariant != CalibrationExtVariant.BaseIndirect) return;
        var maxLimit = ConfirmedPolicy?.Tolerances.MaxErrorMm ?? 5.0;
        if (res.TryGetProperty("per_point_errors_mm", out var arr) && arr.ValueKind == JsonValueKind.Array)
        {
            int idx = 0;
            foreach (var item in arr.EnumerateArray())
            {
                if (idx >= IndirectCadRows.Count) break;
                if (item.ValueKind == JsonValueKind.Number && item.TryGetDouble(out var e))
                {
                    IndirectCadRows[idx].ErrorMm = e;
                    IndirectCadRows[idx].Failed = e > maxLimit;
                }
                idx++;
            }
        }
    }

    private void SyncMethodSamplesFromCore(JsonElement cf)
    {
        var samples = cf.GetProperty("samples");
        _capturedCount = samples.GetArrayLength();
        var lines = samples.EnumerateArray().Select((s, i) =>
            $"P{i + 1} · {s.GetProperty("source")} · {s.GetProperty("frame")} · " +
            string.Join(" / ", s.GetProperty("pose").EnumerateArray().Take(3).Select(v => v.GetDouble().ToString("0.##", CultureInfo.InvariantCulture))) + " mm").ToArray();
        if (!CapturedMeasurements.SequenceEqual(lines))
        {
            CapturedMeasurements.Clear();
            foreach (var l in lines) CapturedMeasurements.Add(l);
        }
        if (SelectedVariant == CalibrationExtVariant.BaseIndirect)
        {
            for (int i = 0; i < IndirectCadRows.Count; ++i)
            {
                IndirectCadRows[i].Captured = i < _capturedCount;
                if (i >= _capturedCount)
                {
                    IndirectCadRows[i].ErrorMm = null;
                    IndirectCadRows[i].Failed = false;
                }
            }
        }
        if (_selectedMeasurementIndex >= _capturedCount)
            _selectedMeasurementIndex = Math.Max(0, _capturedCount - 1);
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
                Unknown("Calibration policy transaction timed out before readback");
            }
            if (Pending && _transaction is { } k && !SameContext(k))
            {
                Unknown("Context/session changed while calibration policy write was in flight");
            }
            if (_policyEditing && !Pending && !NeedsReadback &&
                (_draftContext != _runtime.CaptureContext || _draftGeneration != _session.State.Generation || PolicyWriteGuardReason() != ""))
            {
                Unknown("Context drifted during unsent calibration tolerances draft; Readback required before Discard");
            }

            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f)
            {
                Observe(allowNewerOnly: false);
                RebuildFrameCatalogOptions(f);
                if (_methodActive && !_methodBusy && !_methodInvalidated)
                {
                    if (_methodDraftContext != _runtime.CaptureContext || CalibrationFacts is not { } cf ||
                        cf.GetProperty("token").GetString() != _methodToken || !cf.GetProperty("valid").GetBoolean())
                    {
                        _methodInvalidated = true;
                        _captureConfirmOpen = false;
                        Notice = "Calibration session context lost/changed; draft locked. Cancel → Discard to reopen.";
                    }
                    else
                    {
                        SyncMethodSamplesFromCore(cf);
                        if (_captureConfirmOpen && CurrentCalibrationSample?.GetProperty("id").GetString() != _pendingSampleId)
                        {
                            _captureConfirmOpen = false;
                            _pendingSampleId = null;
                            Notice = "Sample changed before Yes; press Calibrate again.";
                        }
                    }
                }
            }
            else if (Pending)
            {
                Unknown("Connection/freshness lost before calibration readback");
            }
        }
        finally
        {
            _refreshing = false;
            Notify();
        }
    }

    private void Observe(bool allowNewerOnly)
    {
        if (_runtime.Facts is not { } f) return;
        var snap = CalibrationPolicySnapshot.TryRead(f);
        if (snap == null) return;
        var hmiSnap = _session.State.Snapshot("hmi");
        var seq = hmiSnap?.Metadata.SourceSequence ?? 0;

        _observedPolicy = snap;
        if (!Pending && !NeedsReadback)
        {
            ConfirmedPolicy = snap;
            if (!_policyEditing) SyncPolicyInputsFromConfirmed();
            return;
        }
        if (Pending && _transaction is { } key && _targetPolicyValues is { } targetVal)
        {
            if (allowNewerOnly && seq <= key.BaselineSequence) return;
            if (seq > key.BaselineSequence && CalibrationExtensionsDocuments.Matches(snap.Tolerances, targetVal))
            {
                _matchedRevision = snap.Revision;
                _matchedSequence = seq;
                CompleteIfConfirmed();
            }
        }
    }

    private void CompleteIfConfirmed()
    {
        if (_transaction is not { } key || _ackRevision == null || _matchedRevision == null || _observedPolicy == null)
            return;
        if (_matchedRevision != _ackRevision)
        {
            Unknown("Readback revision mismatch after correlated calibration policy ACK");
            return;
        }
        var hmiSnap = _session.State.Snapshot("hmi");
        if (hmiSnap == null) return;
        _coordinator.Observe(key.Domain, hmiSnap.Metadata, _target);
        ConfirmedPolicy = _observedPolicy;
        _transaction = null;
        _policyEditing = false;
        _defaultDraftActive = false;
        _policyDraftBaseline = null;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        State = CalibrationExtEditState.Complete;
        SyncPolicyInputsFromConfirmed();
        Notice = $"COMPLETE: M10-G14 calibration tolerances confirmed (r{ConfirmedPolicy.Version} · {ShortHash(ConfirmedPolicy.Revision)}).";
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
        State = CalibrationExtEditState.Unknown;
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

    private static bool ValidPolicyAck(JsonElement result, out string revision)
    {
        revision = "";
        if (!result.TryGetProperty("accepted", out var acc) || acc.ValueKind != JsonValueKind.True) return false;
        if (!result.TryGetProperty("domain", out var dom) || dom.GetString() != "policy") return false;
        if (!result.TryGetProperty("revision", out var rev) || rev.ValueKind != JsonValueKind.String) return false;
        var s = rev.GetString() ?? "";
        if (s.Length != 64 || !s.All(Uri.IsHexDigit)) return false;
        revision = s;
        return true;
    }
}
