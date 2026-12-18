using System.ComponentModel;
using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Welding;

public sealed partial class WeldingWorkspaceViewModel
{
    private void OnSessionChanged()
    {
        if (_disposed || _previewMode) return;
        if (SyncContextFromSession()) Notify();
    }

    private void OnProgramsChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (_disposed || _previewMode || Adapter.Loaded != null) return;
        if (e.PropertyName is not (nameof(Programs.ProgramWorkspaceViewModel.Document)
            or nameof(Programs.ProgramWorkspaceViewModel.ExecutionMonitorLine)
            or nameof(Programs.ProgramWorkspaceViewModel.ExecutionMonitorText)))
        {
            return;
        }
        var sig = ComputeProgramMonitorSig();
        if (sig == _lastProgramMonitorSig) return;
        _lastProgramMonitorSig = sig;
        Notify();
    }

    private string ComputeProgramMonitorSig() =>
        $"{_programs?.MatchingMonitor}|{_programs?.Document?.LoadedToken}|{_programs?.ExecutionMonitorLine}";

    private bool TryReadLiveCoreWeld(out WeldCoreSnapshot? snap)
    {
        snap = null;
        return _session.Runtime.Fresh &&
               _session.Runtime.Facts is { } f &&
               f.TryGetProperty("weld", out var weldEl) &&
               WeldCoreSimClient.TryParseSnapshot(weldEl, out snap, out _);
    }

    private void SyncTopLevelRuntimeWeldIfPresent()
    {
        if (!_session.Runtime.Fresh || _session.Runtime.Facts is not { } f) return;
        if (f.TryGetProperty("runtime_weld", out var rtEl) &&
            WeldCoreSimClient.TryParseRuntimeWeld(rtEl, out var rt, out var rtWeaves))
        {
            Adapter.ApplyRuntimeWeldFacts(rt, rtWeaves.Count > 0 ? rtWeaves : null);
        }
    }

    private string ComputeCoreSyncSignature(WeldContextBinding next)
    {
        var seq = "";
        var sess = "";
        var ctxRev = "";
        var weldSig = "";
        var rtSig = "";
        var execSig = "";
        if (_session.Runtime.Facts is { } f)
        {
            if (f.TryGetProperty("hmi_meta", out var meta) && meta.ValueKind == JsonValueKind.Object)
            {
                sess = meta.TryGetProperty("source_session", out var ss) ? ss.GetString() ?? "" : "";
                seq = meta.TryGetProperty("source_seq", out var sq)
                    ? sq.ToString()
                    : (meta.TryGetProperty("source_sequence", out var sq2) ? sq2.ToString() : "");
                ctxRev = meta.TryGetProperty("context_revision", out var cr) ? cr.ToString() : "";
            }
            var es = f.TryGetProperty("execution_state", out var esEl) ? esEl.ToString() : "";
            var cl = f.TryGetProperty("current_line", out var clEl) ? clEl.ToString() : "";
            var lu = f.TryGetProperty("loaded_usable", out var luEl) ? luEl.ToString() : "";
            execSig = $"{es}|{cl}|{lu}";
            if (f.TryGetProperty("weld", out var weldEl)) weldSig = weldEl.GetRawText();
            if (f.TryGetProperty("runtime_weld", out var rtEl)) rtSig = rtEl.GetRawText();
        }
        var progSig = ComputeProgramMonitorSig();
        _lastProgramMonitorSig = progSig;
        return $"{_session.State.Generation}|{sess}|{seq}|{ctxRev}|{_session.Quality}|{_session.Runtime.Fresh}|{next}|{execSig}|{progSig}|{weldSig}|{rtSig}";
    }

    private bool SyncContextFromSession()
    {
        var next = ReadSessionContext();
        if (!_previewMode && _options.Backend == HmiBackendKind.CoreSim && TryReadLiveCoreWeld(out _))
            _coreWeldLatched = true;

        if (!CoreWeldAvailable)
        {
            SyncTopLevelRuntimeWeldIfPresent();
            if (Adapter.UpdateContext(next))
            {
                CloseTransientModals();
                SyncInputsFromDraftAndRecipe();
                return true;
            }
            return false;
        }

        if (_coreTransactionActive) return false;

        var sig = ComputeCoreSyncSignature(next);
        if (sig == _lastCoreSyncSignature) return false;
        _lastCoreSyncSignature = sig;

        var wasLive = Adapter.Context.Connected && Adapter.Context.Fresh;
        var hadWeldingState = Adapter.HasUnsentEdits || Adapter.Loaded != null || Adapter.Program != WeldProgramState.None;
        var contextChanged = next != Adapter.Context;

        if (Adapter.Pending != null ||
            (Adapter.IsProcessActive && (contextChanged || !next.Fresh || !next.Connected)) ||
            ((wasLive || hadWeldingState) && (!next.Fresh || !next.Connected)))
        {
            Adapter.UpdateContext(next);
            CloseTransientModals();
            SyncInputsFromDraftAndRecipe();
            return true;
        }

        if (Adapter.UnknownState)
        {
            Adapter.UpdateContextForUnknownCore(next);
            CloseTransientModals();
            return true;
        }

        if (TryReadLiveCoreWeld(out var snap) && snap != null)
        {
            var prevDraftSpeed = Adapter.Draft.LinSpeedMmPerS;
            var noticeOverride = contextChanged && (Adapter.Loaded != null || Adapter.HasUnsentEdits)
                ? "Context changed: local forms canceled and preflight invalidated; loaded snapshot preserved."
                : null;
            if (contextChanged) CloseTransientModals();
            Adapter.ApplyCoreSnapshot(snap, next, syncDraftToSaved: false, clearUnknown: false, noticeOverride: noticeOverride);
            if (snap.RuntimeWeld == null) SyncTopLevelRuntimeWeldIfPresent();
            if (Adapter.RuntimeWeld.ArcInterruptedLatch ||
                Adapter.RuntimeWeld.SessionState is "WELDING" or "WELDING_DRY_RUN")
            {
                _lastAckedInterruptReason = "";
            }
            if (!Adapter.HasUnsentEdits)
            {
                if (!WeldRecipeValidation.IsSpeedConsistent(prevDraftSpeed, Adapter.Draft.LinSpeedMmPerS))
                    _linSpeedInput = FormatNumber(Adapter.Draft.LinSpeedMmPerS);
                if (Adapter.Recipes.TryGetValue(Adapter.Draft.JobId, out var r)) SyncRecipeInputs(r);
            }
            return true;
        }

        SyncTopLevelRuntimeWeldIfPresent();
        return true;
    }

    private WeldContextBinding ReadSessionContext()
    {
        if (_session.Runtime.Fresh && _session.Runtime.Facts is { } f)
        {
            static string Prop(JsonElement obj, string name, string fallback = "—") =>
                obj.TryGetProperty(name, out var v) && v.ValueKind == JsonValueKind.String &&
                !string.IsNullOrWhiteSpace(v.GetString())
                    ? v.GetString()!
                    : fallback;

            var activeFrames = HmiActiveFrames.Read(_session.Runtime);
            var toolId = activeFrames?.Tool.Id ?? Prop(f, "active_tool_id");
            var baseId = activeFrames?.Base.Id ?? Prop(f, "active_base_id");
            var execState = Prop(f, "execution_state", "UNKNOWN");
            var coreStopped = execState is "IDLE" or "STOPPED" or "COMPLETED" or "ERROR" &&
                              !(f.TryGetProperty("worker_active", out var wa) && wa.ValueKind == JsonValueKind.True) &&
                              !(f.TryGetProperty("jog_moving", out var jm) && jm.ValueKind == JsonValueKind.True) &&
                              !(f.TryGetProperty("virtual_enable", out var ve) && ve.ValueKind == JsonValueKind.True) &&
                              !(f.TryGetProperty("start_held", out var sh) && sh.ValueKind == JsonValueKind.True);

            var stationSummary = "Robot only · Independent";
            var stationRev = "r0";
            if (f.TryGetProperty("station", out var station) && station.ValueKind == JsonValueKind.Object)
            {
                stationRev = Prop(station, "applied_revision", Prop(station, "saved_revision", "r0"));
                if (station.TryGetProperty("applied", out var applied) && applied.ValueKind == JsonValueKind.Object)
                {
                    var policy = Prop(applied, "policy", "INDEPENDENT");
                    var units = applied.TryGetProperty("included", out var inc) && inc.ValueKind == JsonValueKind.Array
                        ? string.Join(",", inc.EnumerateArray().Select(x => x.GetString()).Where(s => !string.IsNullOrEmpty(s)))
                        : "";
                    stationSummary = string.IsNullOrEmpty(units) ? $"Robot · {policy}" : $"{units} · {policy}";
                }
            }

            return new WeldContextBinding(
                Prop(f, "role", "UNKNOWN"), Prop(f, "sim_mode", "OFFLINE"),
                _options.Backend != HmiBackendKind.CoreSim || activeFrames != null,
                _session.State.IsConnected, Prop(f, "model_id"),
                toolId, activeFrames?.Tool.Name ?? Prop(f, "active_tool_name", toolId),
                activeFrames?.Tool.Revision ?? Prop(f, "active_tool_revision", "UNKNOWN"),
                baseId, activeFrames?.Base.Name ?? Prop(f, "active_base_name", baseId),
                activeFrames?.Base.Revision ?? Prop(f, "active_base_revision", "UNKNOWN"),
                stationSummary, stationRev, coreStopped);
        }

        if (_options.Backend == HmiBackendKind.FeatureSim) return FeatureSimWeldAdapter.DefaultFeatureSimContext;
        return new WeldContextBinding(
            "UNKNOWN", "OFFLINE", false, _session.State.IsConnected,
            "—", "—", "—", "—", "—", "—", "—", "—", "—");
    }

    private async Task ExecuteCoreTransactionAsync(
        string kind, string operation, Dictionary<string, object?>? payload, object pendingPayload,
        bool syncDraftToSaved = false, bool clearUnknown = false, Action? onAcceptedBeforeApply = null)
    {
        if (_disposed || !Adapter.BeginCoreRequest(kind, pendingPayload))
        {
            if (!_disposed) Notify();
            return;
        }
        var reqId = Adapter.Pending!.Id;
        var pinnedEpoch = Adapter.Epoch;
        var pinnedGen = _session.State.Generation;
        var pinnedSess = _session.State.SourceSession;
        var pinnedRole = ContextBinding.Role;
        var pinnedMode = ContextBinding.Mode;
        var pinnedSig = ContextBinding.BindingSignature;
        _coreTransactionActive = true;
        Notify();

        var needResync = false;
        try
        {
            if (operation == "WELD_READBACK_IDLE" && !_session.Runtime.Fresh && _session.State.IsConnected)
            {
                await _session.Runtime.SyncAsync();
                if (_disposed) return;
                pinnedGen = _session.State.Generation;
                pinnedSess = _session.State.SourceSession;
            }
            await _session.Runtime.SendAsync(operation, payload, syncAfter: false);
            if (_disposed) return;
            await _session.Runtime.SyncAsync();
            if (_disposed) return;

            if (Adapter.Pending is not { } active || active.Id != reqId || active.Epoch != pinnedEpoch || Adapter.Epoch != pinnedEpoch)
                return;

            var afterCtx = ReadSessionContext();
            _lastCoreSyncSignature = ComputeCoreSyncSignature(afterCtx);
            if (_session.State.Generation != pinnedGen || _session.State.SourceSession != pinnedSess ||
                !_session.Runtime.Fresh || !afterCtx.Connected || !afterCtx.Fresh ||
                (operation != "WELD_READBACK_IDLE" &&
                 (afterCtx.Role != pinnedRole || afterCtx.Mode != pinnedMode || afterCtx.BindingSignature != pinnedSig)) ||
                !TryReadLiveCoreWeld(out var snap) || snap == null)
            {
                Adapter.Invalidate($"CORE_SIM readback/context unconfirmed after {operation}; explicit Readback IDLE required.");
                return;
            }

            Adapter.ClearCorePending();
            onAcceptedBeforeApply?.Invoke();
            Adapter.ApplyCoreSnapshot(snap, afterCtx, syncDraftToSaved, clearUnknown, $"{kind} ACK CORE_SIM: confirmed via readback.");
            if (!Adapter.HasUnsentEdits) SyncInputsFromDraftAndRecipe();
        }
        catch (Exception ex)
        {
            if (_disposed || Adapter.Pending is not { } active || active.Id != reqId || active.Epoch != pinnedEpoch || Adapter.Epoch != pinnedEpoch)
                return;
            var drift = IsSessionOrContextDrift(ex.Message);
            if (ex.Data.Contains("HmiDefinitiveRejection") && !drift) Adapter.RejectCoreRequest(kind, ex.Message);
            else
            {
                Adapter.Invalidate($"CORE_SIM {operation} outcome UNKNOWN: {ex.Message}; explicit Readback IDLE required.");
                needResync = drift;
            }
        }
        finally
        {
            _coreTransactionActive = false;
            if (!_disposed) Notify();
        }
        if (needResync && !_disposed && _session.State.IsConnected) await _session.Runtime.SyncAsync();
    }

    private async Task<bool> ExecuteB02ActionAsync(
        string operation, Dictionary<string, object?>? payload, Func<string?> localFallback, string successNotice)
    {
        if (_disposed) return false;
        _weldingEngaged = true;
        _catalogValidationError = "";
        if (!CoreWeldAvailable)
        {
            var err = localFallback();
            _catalogValidationError = err ?? "";
            Notify();
            return err == null;
        }

        _coreTransactionActive = true;
        Notify();
        try
        {
            await _session.Runtime.SendAsync(operation, payload, syncAfter: false);
            if (_disposed) return false;
            await _session.Runtime.SyncAsync();
            if (_disposed) return false;

            var afterCtx = ReadSessionContext();
            _lastCoreSyncSignature = ComputeCoreSyncSignature(afterCtx);
            if (TryReadLiveCoreWeld(out var snap) && snap != null)
                Adapter.ApplyCoreSnapshot(snap, afterCtx, syncDraftToSaved: false, clearUnknown: false, noticeOverride: successNotice);
            SyncTopLevelRuntimeWeldIfPresent();
            return true;
        }
        catch (Exception ex)
        {
            if (_disposed) return false;
            var drift = IsSessionOrContextDrift(ex.Message);
            if (ex.Data.Contains("HmiDefinitiveRejection") && !drift)
            {
                _catalogValidationError = ex.Message;
                Adapter.RejectCoreRequest(operation, ex.Message);
            }
            else
            {
                _catalogValidationError = ex.Message;
                Adapter.Invalidate($"CORE_SIM {operation} outcome UNKNOWN: {ex.Message}; explicit Readback IDLE required.");
            }
            return false;
        }
        finally
        {
            _coreTransactionActive = false;
            if (!_disposed) Notify();
        }
    }

    private static bool IsSessionOrContextDrift(string message) =>
        message.Contains("Source session/context changed", StringComparison.Ordinal) ||
        message.Contains("Current source session/context required", StringComparison.Ordinal);
}
