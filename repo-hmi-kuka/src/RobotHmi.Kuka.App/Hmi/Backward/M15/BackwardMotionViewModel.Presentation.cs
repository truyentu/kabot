using System.Globalization;
using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Backward;

public sealed partial class BackwardMotionViewModel
{
    public string Title => SelectedVariant switch
    {
        BackwardMotionVariant.Config => "Backward Motion — Configuration (§6.16 BACKWARD_STEP)",
        BackwardMotionVariant.Warning => "Backward Motion — Warning & #BSTEP Lease",
        BackwardMotionVariant.SysVarsBco => "Backward Motion — V8.3.6+ Sysvars & BCO Rules",
        _ => "Backward Motion — Motion-Only Trace & Undo Audit"
    };

    public bool HasMovementsError => _editing && ValidationErrors.Any(e => e.Field == "movements");
    public bool HasValidationError => _editing && ValidationErrors.Count > 0;

    public string DraftXmlPreview
    {
        get
        {
            var errs = BackwardMotionValidation.ValidateDraft(
                _enableInput, _movementsInput, _backwardWarningInput, out var mv);
            return errs.Count == 0
                ? BackwardMotionValidation.FormatKrcXmlPreview(_enableInput, mv, _backwardWarningInput)
                : $"<BACKWARD_STEP ENABLE=\"{(_enableInput ? "true" : "false")}\" MOVEMENTS=\"INVALID({_movementsInput.Trim()})\" BACKWARD_WARNING=\"{(_backwardWarningInput ? "true" : "false")}\"/>";
        }
    }

    public string ConfigBadgeText => NeedsReadback ? "STICKY UNKNOWN"
        : HasValidationError ? "RED-FRAME BLOCKED"
        : _editing ? "UNSAVED DRAFT"
        : ConfirmedSnapshot is { PendingColdReload: true } ? "PENDING COLD RELOAD"
        : $"IN SYNC · r{ConfirmedSnapshot?.SavedVersion ?? 1}";

    public string SavedSlotSummary => ConfirmedSnapshot is { } s
        ? $"r{s.SavedVersion} ({ShortHash(s.SavedRevision)}) · {s.Saved.SummaryDisplay}"
        : "UNKNOWN";

    public string ReloadedSlotSummary => ConfirmedSnapshot is { } s
        ? $"r{s.ReloadedVersion} ({ShortHash(s.ReloadedRevision)}) · {s.Reloaded.SummaryDisplay}"
        : "UNKNOWN";

    public string ActivationBadgeText => ConfirmedSnapshot is { PendingColdReload: true }
        ? "SAVED != RELOADED (Cold Start Reload required)"
        : ConfirmedSnapshot?.ActivationState == "IN_SYNC_COLD_RELOADED_SIM"
            ? "IN SYNC (Promoted via SIM Cold-Start Reload)"
            : "IN SYNC (Cold Boot Baseline)";

    public string ValidationSummary => HasValidationError
        ? ValidationErrors[0].Message
        : _editing
            ? "Draft valid (0..60 motions · press Save YAML to commit; vendor C:\\KRC untouched)"
            : "KSS 8.3 §6.16 defaults: ENABLE=TRUE, MOVEMENTS=30, BACKWARD_WARNING=FALSE (Fig. 6-20 = 20 / TRUE).";

    public bool IsWarningLatched =>
        ConfirmedSnapshot?.WarningDryRun.WarningLatchState == "WARNING_LATCHED_PENDING_ACK";
    public string WarningLatchStateText =>
        ConfirmedSnapshot?.WarningDryRun.WarningLatchState ?? "IDLE";
    public string LastDryRunOutcomeText =>
        ConfirmedSnapshot?.WarningDryRun.LastDryRunOutcome ?? "NONE";
    public string ForwardCycleBadge =>
        ConfirmedSnapshot?.WarningDryRun.ForwardCycleObserved == true
            ? "ARMED (Forward cycle observed)"
            : "IDLE (No forward cycle since Select/Reset)";

    public string DryRunSummaryCaption => ConfirmedSnapshot is { } s
        ? $"Dry-runs: {s.WarningDryRun.DryRunCount} · ACKs: {s.WarningDryRun.AckCount} · Dry-run motion: FALSE · Replay: FALSE"
        : "Dry-runs: 0 · ACKs: 0 · Dry-run motion: FALSE";

    public string ProgramEligibilityTitle =>
        ConfirmedSnapshot?.ProgramEligibility is { ProgramSelected: true } pe
            ? $"Selected: {pe.LoadedProgramId} ({pe.ExecutionState})"
            : "No program selected (Select a KRL program in Navigator to inspect motion blocks)";

    public string ProgramEligibilityCounts =>
        ConfirmedSnapshot?.ProgramEligibility is { } pe
            ? $"Eligible motions: {pe.EligibleMotionCount} · Excluded non-motion stmts: {pe.ExcludedNonMotionCount} · Effective cap: {pe.EffectiveBufferCap}/{ConfirmedSnapshot.Reloaded.Movements}"
            : "Eligible motions: 0 · Excluded non-motion stmts: 0 · Effective cap: 0/30";

    public string LegacyUndoContrastCaption =>
        ConfirmedSnapshot?.ProgramEligibility is { } pe
            ? $"Executor::backward() M15 #BSTEP unlocked in T1 (250ms lease); legacy 1000-stmt undo stack ({pe.LegacyUndoStackCapacity}) bypassed."
            : "Executor::backward() M15 #BSTEP unlocked in T1 (250ms lease · motion-only ring buffer 0..60).";

    public bool CanEditConfig => !Pending && !NeedsReadback && ConfigWriteGuardReason() == "";
    public bool CanSaveConfig =>
        _editing && !Pending && !NeedsReadback && ValidationErrors.Count == 0 && ConfigWriteGuardReason() == "";
    public bool CanReloadColdStartSim =>
        !_editing && !Pending && !NeedsReadback &&
        ConfirmedSnapshot is { PendingColdReload: true } && ConfigWriteGuardReason() == "";
    public bool CanRestoreDefaults => CanEditConfig;
    public bool CanCancelDraft => (_editing || NeedsReadback) && !Pending;
    public bool CanMarkForwardCycleSim =>
        !_editing && !Pending && !NeedsReadback && DryRunGuardReason(requiresExpert: true) == "";
    public bool CanDryRunPrecheck =>
        !_editing && !Pending && !NeedsReadback && DryRunGuardReason(requiresExpert: false) == "";
    public bool CanAcknowledgeWarning =>
        !_editing && !Pending && !NeedsReadback && IsWarningLatched && DryRunGuardReason(requiresExpert: false) == "";
    public bool CanReadback => NeedsReadback && !_reading;
    public bool CanDiscard => !Pending && (!NeedsReadback || _readbackReady);

    private void ApplyFig620Preset()
    {
        if (!CanEditConfig) return;
        _syncingInputs = true;
        _enableInput = true;
        _movementsInput = "20";
        _backwardWarningInput = true;
        _resetToDefaultsDraft = false;
        _syncingInputs = false;
        OnDraftEdited("Loaded Fig. 6-20 preset into local draft (ENABLE=TRUE, MOVEMENTS=20, BACKWARD_WARNING=TRUE · 0 IPC).");
    }

    private void RestoreDefaults()
    {
        if (!CanRestoreDefaults) return;
        _syncingInputs = true;
        _enableInput = true;
        _movementsInput = "30";
        _backwardWarningInput = false;
        _resetToDefaultsDraft = true;
        _syncingInputs = false;
        OnDraftEdited("Loaded KSS 8.3 defaults into local draft (TRUE / 30 / FALSE · 0 IPC; press Save YAML to persist).");
    }

    private void CancelDraft()
    {
        if (!CanCancelDraft) return;
        if (NeedsReadback && !_readbackReady)
        {
            Notice = "Press Readback first before discarding STICKY UNKNOWN draft";
            Notify();
            return;
        }
        ClearDraft();
        Notice = "Reverted local draft to confirmed saved backward_config.yaml.";
        Notify();
    }

    private void ClearDraft()
    {
        _editing = false;
        _resetToDefaultsDraft = false;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        _leaveAfterDiscard = false;
        NeedsReadback = false;
        _readbackReady = false;
        State = BackwardEditState.Draft;
        SyncInputsFromConfirmed();
    }

    private void OnDraftEdited(string? customNotice = null)
    {
        if (_syncingInputs || _disposed) return;
        if (!_editing)
        {
            _editing = true;
            _draftContext = _runtime.CaptureContext;
            _draftGeneration = _session.State.Generation;
        }
        ValidationErrors = BackwardMotionValidation.ValidateDraft(
            _enableInput, _movementsInput, _backwardWarningInput, out _);
        State = ValidationErrors.Count == 0 ? BackwardEditState.Validated : BackwardEditState.Draft;
        Notice = customNotice ?? (ValidationErrors.Count > 0
            ? ValidationErrors[0].Message
            : "Unsaved local draft (0 IPC sent; press Save YAML to commit).");
        Notify();
    }

    private void SyncInputsFromConfirmed()
    {
        if (ConfirmedSnapshot == null) return;
        _syncingInputs = true;
        _enableInput = ConfirmedSnapshot.Saved.Enable;
        _movementsInput = ConfirmedSnapshot.Saved.Movements.ToString(CultureInfo.InvariantCulture);
        _backwardWarningInput = ConfirmedSnapshot.Saved.BackwardWarning;
        _inputsInitialized = true;
        _syncingInputs = false;
        RefreshSysVarRows();
    }

    private void SyncFenceRows(IReadOnlyList<BackwardFenceReasonRow> incoming)
    {
        if (FenceRows.SequenceEqual(incoming)) return;
        FenceRows.Clear();
        foreach (var item in incoming) FenceRows.Add(item);
    }

    private string ConfigWriteGuardReason()
    {
        if (!_runtime.Fresh || _session.Quality != HmiSourceQuality.Valid || _runtime.Facts is not { } f)
            return "Fresh CORE_SIM connection required";
        if (ConfirmedSnapshot is { Error.Length: > 0 } cs)
            return cs.Error;
        var role = f.TryGetProperty("role", out var r) ? r.GetString() : "";
        var mode = f.TryGetProperty("sim_mode", out var m) ? m.GetString() : "";
        if (role != "Expert" || mode != "T1")
            return "Backward configuration requires SIM Expert / T1";
        var execState = f.TryGetProperty("execution_state", out var es) ? es.GetString() : "IDLE";
        bool worker = f.TryGetProperty("worker_active", out var wa) && wa.ValueKind == JsonValueKind.True;
        bool jog = f.TryGetProperty("jog_moving", out var jm) && jm.ValueKind == JsonValueKind.True;
        bool vEn = f.TryGetProperty("virtual_enable", out var ve) && ve.ValueKind == JsonValueKind.True;
        bool sHeld = f.TryGetProperty("start_held", out var sh) && sh.ValueKind == JsonValueKind.True;
        if (worker || jog || vEn || sHeld || execState is "RUNNING" or "PAUSED" or "STEPPING" or "STOPPING")
            return "Robot must be stopped with Enable/Start released";
        if (f.TryGetProperty("loaded", out var ld) && ld.ValueKind != JsonValueKind.Null)
            return "Deselect active program before saving or cold-reloading BACKWARD_STEP";
        return "";
    }

    private string DryRunGuardReason(bool requiresExpert)
    {
        if (!_runtime.Fresh || _session.Quality != HmiSourceQuality.Valid || _runtime.Facts is not { } f)
            return "Fresh CORE_SIM connection required";
        var role = f.TryGetProperty("role", out var r) ? r.GetString() : "";
        var mode = f.TryGetProperty("sim_mode", out var m) ? m.GetString() : "";
        if (mode != "T1")
            return "Backward key dry-run requires T1 mode (forbidden in AUT)";
        if (requiresExpert && role != "Expert")
            return "SIM Forward-Cycle Marker requires Expert / T1";
        var execState = f.TryGetProperty("execution_state", out var es) ? es.GetString() : "IDLE";
        bool worker = f.TryGetProperty("worker_active", out var wa) && wa.ValueKind == JsonValueKind.True;
        bool jog = f.TryGetProperty("jog_moving", out var jm) && jm.ValueKind == JsonValueKind.True;
        if (worker || jog || execState is "RUNNING" or "STEPPING" or "STOPPING")
            return "Stop active motion/jog before backward key dry-run";
        return "";
    }

    private static string ShortHash(string? rev) =>
        string.IsNullOrEmpty(rev) ? "—" : rev.Length <= 8 ? rev : rev[..8];
}
