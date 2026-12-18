using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Load;

public sealed partial class LoadLongTextViewModel
{
    private HmiTransactionKey? _transaction;
    private string? _txDomain; // "load_payload", "load_supplementary", "longtext_export", "longtext_import"
    private JsonElement _target;
    private string? _ackRevision;
    private string? _matchedRevision;
    private string? _txSuccessMessage;

    private bool Pending => _transaction != null && State is LoadEditState.Requested or LoadEditState.Accepted;

    public async Task SavePayloadAsync()
    {
        if (!CanSavePayload || ConfirmedLoad == null || SelectedTool == null)
        {
            if (!_disposed) { Notice = WriteGuardReason() is { Length: > 0 } g ? g : "Validate Tool Payload inputs before saving"; Notify(); }
            return;
        }
        var errs = LoadLongTextValidation.ValidateLoadInputs(
            _payloadMassInput, _payloadCogXInput, _payloadCogYInput, _payloadCogZInput,
            _payloadAInput, _payloadBInput, _payloadCInput,
            _payloadJxInput, _payloadJyInput, _payloadJzInput, out var parsed);
        if (errs.Count > 0 || parsed == null)
        {
            ValidationErrors = errs;
            Notify();
            return;
        }

        var toolId = SelectedTool.ToolId;
        var targetDoc = LoadLongTextDocuments.PayloadTarget(
            toolId, true, _draftProvenance, parsed, _oldcEnabled, _oldcOverloadReaction, _oldcUnderloadReaction);

        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedLoad.Revision,
            ["tool_id"] = toolId,
            ["load_known"] = true,
            ["provenance"] = _draftProvenance,
            ["mass_kg"] = parsed.MassKg,
            ["cog_mm"] = new[] { parsed.CogXMm, parsed.CogYMm, parsed.CogZMm },
            ["inertia_abc_deg"] = new[] { parsed.InertiaADeg, parsed.InertiaBDeg, parsed.InertiaCDeg },
            ["inertia_j_kgm2"] = new[] { parsed.InertiaJxKgm2, parsed.InertiaJyKgm2, parsed.InertiaJzKgm2 },
            ["oldc"] = new Dictionary<string, object?>
            {
                ["enabled"] = _oldcEnabled,
                ["overload_reaction"] = _oldcOverloadReaction,
                ["underload_reaction"] = _oldcUnderloadReaction
            }
        };

        await ExecuteCorrelatedWriteAsync(
            "load_payload",
            "LOAD_PAYLOAD_SAVE",
            payload,
            targetDoc,
            $"COMPLETE: Tool payload & OLDC saved for {toolId} (HmiLoad/load_data.yaml; ToolManager TCP untouched).");
    }

    public async Task SaveSupplementaryAsync()
    {
        if (!CanSaveSupplementary || ConfirmedLoad == null)
        {
            if (!_disposed) { Notice = WriteGuardReason() is { Length: > 0 } g ? g : "Validate Supplementary Load inputs before saving"; Notify(); }
            return;
        }
        var errs = LoadLongTextValidation.ValidateLoadInputs(
            _suppMassInput, _suppCogXInput, _suppCogYInput, _suppCogZInput,
            _suppAInput, _suppBInput, _suppCInput,
            _suppJxInput, _suppJyInput, _suppJzInput, out var parsed);
        if (errs.Count > 0 || parsed == null)
        {
            ValidationErrors = errs;
            Notify();
            return;
        }

        var axis = _selectedSuppAxis;
        var targetDoc = LoadLongTextDocuments.SupplementaryTarget(axis, true, _draftProvenance, parsed);
        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedLoad.Revision,
            ["mount_axis"] = axis,
            ["load_known"] = true,
            ["provenance"] = _draftProvenance,
            ["mass_kg"] = parsed.MassKg,
            ["cog_mm"] = new[] { parsed.CogXMm, parsed.CogYMm, parsed.CogZMm },
            ["inertia_abc_deg"] = new[] { parsed.InertiaADeg, parsed.InertiaBDeg, parsed.InertiaCDeg },
            ["inertia_j_kgm2"] = new[] { parsed.InertiaJxKgm2, parsed.InertiaJyKgm2, parsed.InertiaJzKgm2 }
        };

        await ExecuteCorrelatedWriteAsync(
            "load_supplementary",
            "LOAD_SUPPLEMENTARY_SAVE",
            payload,
            targetDoc,
            $"COMPLETE: Supplementary load {axis} saved atomically to HmiLoad/load_data.yaml (no motion commanded).");
    }

    public async Task ExportLongTextsAsync()
    {
        if (!CanExportLongTexts || ConfirmedLongTexts == null)
        {
            if (!_disposed) { Notice = ExportTargetWarning is { Length: > 0 } w ? w : WriteGuardReason(); Notify(); }
            return;
        }
        var fn = _exportFileName.Trim();
        var lang = _selectedExportLanguage;
        var fmt = _selectedExportFormat;
        var rel = LoadLongTextValidation.DeriveFullFileName(fn, lang, fmt);
        var targetDoc = JsonSerializer.SerializeToElement(new { target = _selectedExportTargetId, file_name = fn, language = lang, format = fmt });

        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedLongTexts.Revision,
            ["target"] = _selectedExportTargetId,
            ["file_name"] = fn,
            ["language"] = lang,
            ["format"] = fmt
        };

        await ExecuteCorrelatedWriteAsync(
            "longtext_export",
            "LONGTEXT_EXPORT",
            payload,
            targetDoc,
            $"Export successful. Written to sandbox HmiLongTexts/{rel} (SHA-256 readback verified; R11 I/O untouched).");
    }

    public async Task PreflightImportAsync()
    {
        if (!CanPreflightImport)
        {
            if (!_disposed) { Notice = ImportSourceWarning is { Length: > 0 } w ? w : "Fresh CORE_SIM snapshot required for Preflight"; Notify(); }
            return;
        }
        _preflighting = true;
        InvalidateImportPreview();
        Notice = "Running core LONGTEXT_IMPORT_PREVIEW (read-only schema & sandbox check)…";
        Notify();
        try
        {
            var resp = await _runtime.SendAsync("LONGTEXT_IMPORT_PREVIEW", new()
            {
                ["source"] = _selectedImportSourceId,
                ["file_name"] = _importFileName.Trim(),
                ["language"] = _selectedImportLanguage,
                ["format"] = _selectedImportFormat,
                ["delete_existing"] = _deleteExisting
            }, syncAfter: false);

            var preview = LongTextImportPreview.TryRead(resp);
            if (preview == null)
            {
                Notice = "Preflight failed: malformed preview payload (0 mutations).";
                return;
            }
            _importPreview = preview;
            ImportDiffRows.Clear();
            foreach (var r in preview.DiffRows) ImportDiffRows.Add(r);

            Notice = preview.DeleteExisting
                ? $"Preflight PASS (Delete existing ON): {preview.DeleteCount} existing labels in '{preview.Language}' will be deleted → {preview.IncomingCount} applied. Press Commit to open red confirmation."
                : $"Preflight PASS (Merge · Delete existing OFF): {preview.OverwriteCount} overwrite · {preview.AddCount} add · {preview.RetainCount} retained · 0 I/O bit writes.";
        }
        catch (Exception ex)
        {
            InvalidateImportPreview();
            Notice = "Preflight REJECTED (0 mutations): " + ex.Message;
        }
        finally
        {
            _preflighting = false;
            Notify();
        }
    }

    public async Task RequestImportCommitAsync()
    {
        if (!CanCommitImport || _importPreview == null) return;
        if (_importPreview.DeleteExisting)
        {
            _deleteConfirmOpen = true;
            Notice = $"CONFIRM REPLACE (Delete existing ON): {_importPreview.DeleteCount} '{_importPreview.Language}' labels deleted → {_importPreview.IncomingCount} applied.";
            Notify();
            return;
        }
        await CommitImportCoreAsync(confirmDeleteExisting: false);
    }

    public async Task ConfirmDeleteAndCommitImportAsync()
    {
        if (!_deleteConfirmOpen || _importPreview == null) return;
        _deleteConfirmOpen = false;
        Notify();
        await CommitImportCoreAsync(confirmDeleteExisting: true);
    }

    private async Task CommitImportCoreAsync(bool confirmDeleteExisting)
    {
        if (_importPreview == null || ConfirmedLongTexts == null || WriteGuardReason() != "") return;
        var p = _importPreview;
        var targetDoc = JsonSerializer.SerializeToElement(new
        {
            source = _selectedImportSourceId,
            file_name = _importFileName.Trim(),
            language = p.Language,
            format = p.Format,
            delete_existing = p.DeleteExisting,
            preview_token = p.PreviewToken
        });
        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedLongTexts.Revision,
            ["source"] = _selectedImportSourceId,
            ["file_name"] = _importFileName.Trim(),
            ["language"] = p.Language,
            ["format"] = p.Format,
            ["delete_existing"] = p.DeleteExisting,
            ["confirm_delete_existing"] = confirmDeleteExisting,
            ["preview_token"] = p.PreviewToken
        };

        await ExecuteCorrelatedWriteAsync(
            "longtext_import",
            "LONGTEXT_IMPORT_COMMIT",
            payload,
            targetDoc,
            $"Import successful. Applied {p.IncomingCount} labels ({(p.DeleteExisting ? $"Replace '{p.Language}', deleted {p.DeleteCount}" : $"Merge · retained {p.RetainCount}")}; R11 I/O untouched).");
    }

    private async Task ExecuteCorrelatedWriteAsync(
        string domain,
        string op,
        Dictionary<string, object?> payload,
        JsonElement targetDoc,
        string successMessage)
    {
        var source = _session.State.Snapshot("hmi")!;
        var key = new HmiTransactionKey(
            "load." + domain,
            Guid.NewGuid().ToString("N"),
            source.Metadata.SourceSession,
            source.Generation,
            source.Metadata.ContextRevision,
            source.Metadata.SourceSequence);

        _target = targetDoc.Clone();
        _transaction = key;
        _txDomain = domain;
        _ackRevision = null;
        _matchedRevision = null;
        _txSuccessMessage = successMessage;

        _coordinator.Begin(key, _target);
        State = LoadEditState.Requested;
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
            if (!ValidAck(result, domain, out var revision))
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
            State = LoadEditState.Accepted;
            Notice = "ACCEPTED; waiting for newer matching SYNC readback";
            CompleteIfConfirmed();
            Notify();
            if (State == LoadEditState.Accepted && !_disposed && _transaction == key && !NeedsReadback)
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
                State = LoadEditState.Rejected;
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
        Notice = "Reading back authoritative CORE_SIM load & long-text state…";
        Notify();
        try
        {
            await _runtime.SyncAsync();
            if (_disposed) return;
            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f &&
                LoadDataSnapshot.TryRead(f) is { } ld && LongTextSnapshot.TryRead(f) is { } lt)
            {
                _observedLoad = ld;
                _observedLongTexts = lt;
                ConfirmedLoad = ld;
                ConfirmedLongTexts = lt;
                RebuildCollectionsFromConfirmed();
                _readbackReady = true;
                Notice = $"Readback confirmed load r{ld.Version} ({ShortHash(ld.Revision)}) / long texts r{lt.Version}. Discard is now enabled.";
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
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
            _txDomain = null;
        }
        InvalidateImportPreview();
        ClearAllDrafts();
        Notice = "Discarded local draft; confirmed load data and long-text catalog unchanged.";
        Notify();
        LeaveRequested?.Invoke();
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
                Unknown("Load/Long-text transaction timed out before readback");
            }
            if (Pending && _transaction is { } k && !SameContext(k))
            {
                Unknown("Context/session changed while load/long-text write was in flight");
            }
            if ((_payloadEditing || _suppEditing) && !Pending && !NeedsReadback &&
                (_draftContext != _runtime.CaptureContext || _draftGeneration != _session.State.Generation || WriteGuardReason() != ""))
            {
                Unknown("Context drifted during unsent draft; Readback required before Discard");
            }

            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f)
            {
                ObserveSnapshots(f);
            }
            else if (Pending)
            {
                Unknown("Connection/freshness lost before load/long-text readback");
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
        var ld = LoadDataSnapshot.TryRead(facts);
        var lt = LongTextSnapshot.TryRead(facts);
        if (ld == null || lt == null) return;

        var hmiSnap = _session.State.Snapshot("hmi");
        var seq = hmiSnap?.Metadata.SourceSequence ?? 0;

        _observedLoad = ld;
        _observedLongTexts = lt;

        if (!Pending && !NeedsReadback)
        {
            ConfirmedLoad = ld;
            ConfirmedLongTexts = lt;
            RebuildCollectionsFromConfirmed();
            if (!_payloadEditing) SyncPayloadInputsFromConfirmed();
            if (!_suppEditing) SyncSuppInputsFromConfirmed();
            return;
        }

        if (Pending && _transaction is { } key && seq > key.BaselineSequence)
        {
            var incomingRev = _txDomain is "load_payload" or "load_supplementary" ? ld.Revision : lt.Revision;
            if (_ackRevision != null && incomingRev == _ackRevision)
            {
                _matchedRevision = incomingRev;
                CompleteIfConfirmed();
            }
        }
    }

    private void CompleteIfConfirmed()
    {
        if (_transaction is not { } key || _ackRevision == null || _matchedRevision == null ||
            _observedLoad == null || _observedLongTexts == null)
            return;
        if (_matchedRevision != _ackRevision)
        {
            Unknown("Readback revision mismatch after correlated ACK");
            return;
        }
        var hmiSnap = _session.State.Snapshot("hmi");
        if (hmiSnap == null) return;
        _coordinator.Observe(key.Domain, hmiSnap.Metadata, _target);

        var doneDomain = _txDomain;
        var doneMsg = _txSuccessMessage ?? "COMPLETE: Confirmed by newer CORE_SIM SYNC readback.";
        ConfirmedLoad = _observedLoad;
        ConfirmedLongTexts = _observedLongTexts;
        _transaction = null;
        _txDomain = null;
        _payloadEditing = false;
        _suppEditing = false;
        _defaultDraftActive = false;
        _deleteConfirmOpen = false;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        if (doneDomain == "longtext_import") InvalidateImportPreview();
        RebuildCollectionsFromConfirmed();
        SyncPayloadInputsFromConfirmed();
        SyncSuppInputsFromConfirmed();
        State = LoadEditState.Complete;
        Notice = doneMsg;
        Notify();
    }

    private void Unknown(string reason)
    {
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
            _txDomain = null;
        }
        _deleteConfirmOpen = false;
        NeedsReadback = true;
        _readbackReady = false;
        State = LoadEditState.Unknown;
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

    private static bool ValidAck(JsonElement result, string expectedDomain, out string revision)
    {
        revision = "";
        if (!result.TryGetProperty("accepted", out var acc) || acc.ValueKind != JsonValueKind.True) return false;
        if (!result.TryGetProperty("domain", out var dom) || dom.GetString() != expectedDomain) return false;
        if (!result.TryGetProperty("revision", out var rev) || rev.ValueKind != JsonValueKind.String) return false;
        var s = rev.GetString() ?? "";
        if (s.Length != 64 || !s.All(Uri.IsHexDigit)) return false;
        revision = s;
        return true;
    }
}
