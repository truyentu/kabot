using System.Globalization;

namespace RobotController.UI.Hmi.Welding;

public sealed partial class WeldingWorkspaceViewModel
{
    public IReadOnlyList<string> RuntimeFaultCodes { get; } =
        ["ARC_LOST", "GAS_FAULT", "STICK_WIRE", "POWER_SUPPLY_FAULT"];

    public string SelectedRuntimeFaultCode
    {
        get => _selectedRuntimeFaultCode;
        set
        {
            if (string.IsNullOrWhiteSpace(value)) return;
            if (SetProperty(ref _selectedRuntimeFaultCode, value)) Notify();
        }
    }

    private bool UseB01SteppedProcessMirror =>
        Adapter.RuntimeWeld.SessionState == "IDLE" && !Adapter.RuntimeWeld.DryRun &&
        !Adapter.RuntimeWeld.ArcInterruptedLatch && Adapter.Phase != WeldProcessPhase.Idle;

    public WeldRuntimeSnapshot RuntimeWeld => Adapter.RuntimeWeld;
    public bool DryRunEnabled => Adapter.RuntimeWeld.DryRun;
    public bool GasLedOn => UseB01SteppedProcessMirror
        ? (Adapter.Telemetry.GasFlowOk == true || Adapter.Phase is WeldProcessPhase.PreFlow or WeldProcessPhase.ArcStart or WeldProcessPhase.Welding or WeldProcessPhase.CraterFill or WeldProcessPhase.PostFlow)
        : Adapter.RuntimeWeld.Outputs.GasValve;
    public bool WireLedOn => UseB01SteppedProcessMirror
        ? Adapter.Phase == WeldProcessPhase.Welding
        : Adapter.RuntimeWeld.Outputs.WireFeed;
    public bool ArcEnLedOn => UseB01SteppedProcessMirror
        ? (Adapter.Telemetry.ArcPresent == true || Adapter.Phase is WeldProcessPhase.ArcStart or WeldProcessPhase.Welding or WeldProcessPhase.CraterFill)
        : Adapter.RuntimeWeld.Outputs.ArcEnable;
    public bool WeaveLedOn => Adapter.RuntimeWeld.WeaveActive;
    public bool LatchLedOn => Adapter.RuntimeWeld.ArcInterruptedLatch;

    public bool IsNoticeError =>
        UnknownState || ProgramState == WeldProgramState.Error ||
        Adapter.RuntimeWeld.ArcInterruptedLatch || HasCatalogValidationError;

    public string ProvenanceModeBadgeText => DryRunEnabled ? "DRY-RUN ON" : "SIM MODE";

    public string RuntimeSessionBadgeText =>
        DryRunEnabled ? ((GasLedOn || WireLedOn || ArcEnLedOn) ? "DRY-RUN (POSTFLOW GAS)" : "DRY-RUN (0 OUTPUT)")
        : (Adapter.RuntimeWeld.ArcActive || (UseB01SteppedProcessMirror && ArcEnLedOn)) ? "ARC ACTIVE"
        : Adapter.RuntimeWeld.ArcInterruptedLatch ? "LATCHED INTERRUPT"
        : UseB01SteppedProcessMirror ? (Adapter.Phase == WeldProcessPhase.Fault ? "FAULT" : WeldFormat.ProcessPhase(Adapter.Phase))
        : "IDLE SIM";

    private bool HasLiveProgramMonitor =>
        !_previewMode && Adapter.Loaded == null &&
        _programs?.MatchingMonitor == true &&
        _programs.Document?.Loaded != null &&
        !string.IsNullOrEmpty(_programs.ExecutionMonitorText);

    private bool IsLiveProgramUsable =>
        HasLiveProgramMonitor && _session.Runtime.Fresh && _session.Runtime.Facts is { } f &&
        f.TryGetProperty("loaded_usable", out var lu) && lu.ValueKind == System.Text.Json.JsonValueKind.True;

    private string LiveProgramExecState =>
        _session.Runtime.Fresh && _session.Runtime.Facts is { } f &&
        f.TryGetProperty("execution_state", out var es) && es.ValueKind == System.Text.Json.JsonValueKind.String
            ? es.GetString() ?? "IDLE"
            : "IDLE";

    private bool TryReadKrlSpeedOverride(out double velMmPerS, out int jobId)
    {
        velMmPerS = 0.0;
        jobId = Adapter.RuntimeWeld.ActiveJobId > 0 ? Adapter.RuntimeWeld.ActiveJobId : Adapter.Saved.JobId;
        if (!HasLiveProgramMonitor) return false;
        var executing = LiveProgramExecState is "RUNNING" or "PAUSED";
        if (executing && !Adapter.RuntimeWeld.ArcActive) return false;
        return WeldRecipeValidation.TryFindKrlWeldSpeedOverride(
            _programs!.ExecutionMonitorText,
            _programs.ExecutionMonitorLine,
            limitToCurrentLine: executing,
            j => SafeRecipe(j).TravelSpeedMmPerS,
            jobId,
            out velMmPerS,
            out jobId);
    }

    private bool HasKrlSpeedOverrideMismatch =>
        string.Equals(Adapter.RuntimeWeld.DiagnosticCode, "WELD_SPEED_OVERRIDE_MISMATCH", StringComparison.Ordinal) ||
        TryReadKrlSpeedOverride(out _, out _);

    private bool CurrentMonitorLineContainsCDis()
    {
        if (!HasLiveProgramMonitor) return false;
        var ln = _programs!.ExecutionMonitorLine;
        if (ln < 1) return false;
        var lines = _programs.ExecutionMonitorText.Replace("\r\n", "\n").Split('\n');
        return ln <= lines.Length && lines[ln - 1].Contains("C_DIS", StringComparison.OrdinalIgnoreCase);
    }

    public string DiagnosticBadgeText
    {
        get
        {
            if (!string.IsNullOrWhiteSpace(_diagnosticOverride)) return _diagnosticOverride;
            if (!string.IsNullOrWhiteSpace(Adapter.RuntimeWeld.DiagnosticCode)) return Adapter.RuntimeWeld.DiagnosticCode;
            if (HasKrlSpeedOverrideMismatch) return "WELD_SPEED_OVERRIDE_MISMATCH";

            if (ShowMonitorDeck || Adapter.RuntimeWeld.SessionState != "IDLE")
            {
                return Adapter.RuntimeWeld.WeaveActive && CurrentMonitorLineContainsCDis()
                    ? "WEAVE_CDIS_SUPPRESSED_EXACT_STOP"
                    : "";
            }

            var effWeave = Adapter.ResolveEffectiveWeaveId(Adapter.Saved.JobId, Adapter.Saved.StartWeaveMode, Adapter.Saved.StartWeaveId);
            var hasContextCdisWeave =
                (HasLiveProgramMonitor &&
                 _programs!.ExecutionMonitorText.Contains("C_DIS", StringComparison.OrdinalIgnoreCase) &&
                 (effWeave > 0 || _programs.ExecutionMonitorText.Contains("Weave_ID", StringComparison.OrdinalIgnoreCase))) ||
                (effWeave > 0 && (Adapter.Saved.HasArcSwitch || Adapter.Draft.HasArcSwitch ||
                                  Adapter.RenderedSource.Contains("C_DIS", StringComparison.Ordinal)));
            return hasContextCdisWeave ? "WEAVE_CDIS_SUPPRESSED_EXACT_STOP" : "";
        }
    }

    public bool HasDiagnosticBadge => !string.IsNullOrWhiteSpace(DiagnosticBadgeText);

    public bool CanToggleDryRun
    {
        get
        {
            if (Busy || UnknownState || !ContextBinding.Connected || !ContextBinding.Fresh) return false;
            var rw = Adapter.RuntimeWeld;
            if (rw.ArcActive) return false;
            if (rw.DryRun && (rw.WeaveActive || rw.ActiveWeaveId > 0)) return false;
            var drainingPostFlow = rw.SessionState is "POST_FLOW" or "FAULT" && !rw.ArcActive && rw.Outputs.GasValve;
            var activeSession = rw.SessionState is "PRE_FLOW" or "ARC_START" or "WELDING" or "WELDING_DRY_RUN"
                or "CRATER_FILL" or "ARC_END" or "BURN_BACK" or "POST_FLOW";
            return (!ProcessActive && !activeSession) || drainingPostFlow;
        }
    }

    public bool CanInjectRuntimeFault =>
        !Busy && !UnknownState &&
        (ProcessActive ||
         Adapter.RuntimeWeld.SessionState is "PRE_FLOW" or "ARC_START" or "WELDING" or "WELDING_DRY_RUN"
             or "CRATER_FILL" or "ARC_END" or "BURN_BACK");

    public bool CanAckInterrupt =>
        !Busy && !UnknownState && !Adapter.RuntimeWeld.ArcActive &&
        (Adapter.RuntimeWeld.ArcInterruptedLatch || Adapter.RuntimeWeld.SessionState == "FAULT");

    public string DryRunBannerHeadline => DryRunEnabled
        ? "Dry-Run (Arc-Inhibit · WELD_SET_DRY_RUN): ON — OUTPUTS HARD-LOCKED OFF"
        : "Dry-Run (Arc-Inhibit · WELD_SET_DRY_RUN): OFF — STANDARD SIM ARC MODE";

    public string DryRunBannerDetail => DryRunEnabled
        ? "gas_valve=false, wire_feed=false, arc_enable=false; executes full LIN/CIRC/SPLINE & Weave trajectory."
        : "Toggleable only when idle or draining post-interruption PostFlow (locked while arc or weave active).";

    public string DryRunToggleButtonLabel => DryRunEnabled ? "Disable Dry-Run" : "Enable Dry-Run";
    public string MonitorDryRunButtonLabel => DryRunEnabled ? "Dry-Run: ON" : "Dry-Run: OFF";

    private async Task ToggleDryRunAsync()
    {
        var next = !DryRunEnabled;
        await ExecuteB02ActionAsync(
            "WELD_SET_DRY_RUN",
            new() { ["dry_run"] = next },
            () => Adapter.SetDryRunLocal(next, out var err) ? null : err,
            next ? "WELD_SET_DRY_RUN(true) ACK: outputs locked OFF." : "WELD_SET_DRY_RUN(false) ACK: SIM arc mode.");
    }

    private async Task InjectRuntimeFaultAsync()
    {
        var code = string.IsNullOrWhiteSpace(_selectedRuntimeFaultCode) ? "ARC_LOST" : _selectedRuntimeFaultCode;
        await ExecuteB02ActionAsync(
            "WELD_INJECT_RUNTIME_FAULT",
            new() { ["fault_code"] = code },
            () => Adapter.InjectRuntimeFaultLocal(code, out var err) ? null : err,
            $"WELD_INJECT_RUNTIME_FAULT({code}) ACK: STOP 2 + latch armed.");
    }

    private async Task AckInterruptAsync()
    {
        var prevReason = Adapter.RuntimeWeld.InterruptionReason;
        var ok = await ExecuteB02ActionAsync(
            "WELD_ACK_INTERRUPT",
            new() { ["operator_confirmed"] = true },
            () => Adapter.AcknowledgeInterruptLocal(out var err) ? null : err,
            "WELD_ACK_INTERRUPT ACK: latch cleared (0 motion, 0 auto-reignite).");
        if (ok && !string.IsNullOrWhiteSpace(prevReason))
        {
            _lastAckedInterruptReason = prevReason;
            Notify();
        }
    }

    private async Task ExecuteSaveProgramAsync()
    {
        _weldingEngaged = true;
        if (!CoreWeldAvailable) { Adapter.SaveProgram(); Notify(); return; }
        if (!CanSaveProgram) return;
        await ExecuteCoreTransactionAsync(
            "save", "WELD_PROGRAM_SAVE",
            new() { ["source"] = Adapter.RenderedSource, ["expected_program_revision"] = Adapter.ProgramRevision },
            Adapter.Draft, syncDraftToSaved: true);
    }

    private async Task ExecuteSelectProgramAsync()
    {
        _weldingEngaged = true;
        if (!CoreWeldAvailable) { Adapter.Select(); Notify(); return; }
        if (!CanSelectProgram) return;
        await ExecuteCoreTransactionAsync(
            "select", "WELD_SELECT",
            new() { ["expected_program_revision"] = Adapter.ProgramRevision }, Adapter.Saved);
    }

    private async Task ExecuteDeselectAsync()
    {
        _weldingEngaged = true;
        if (!CoreWeldAvailable) { Adapter.Deselect(); Notify(); return; }
        if (!CanDeselect) return;
        await ExecuteCoreTransactionAsync(
            "deselect", "WELD_DESELECT",
            new() { ["loaded_token"] = Adapter.CoreLoadedToken ?? "" }, "DESELECT");
    }

    private async Task ExecutePreflightAsync()
    {
        _weldingEngaged = true;
        if (!CoreWeldAvailable) { Adapter.Preflight(); Notify(); return; }
        if (!CanPreflight || Adapter.Loaded == null) return;
        await ExecuteCoreTransactionAsync(
            "preflight", "WELD_PREFLIGHT",
            new() { ["loaded_token"] = Adapter.CoreLoadedToken ?? "" }, Adapter.Loaded);
    }

    private async Task ExecuteStopAsync()
    {
        if (!CoreWeldAvailable)
        {
            if (Adapter.Stop()) { ForceMonitorDeck = true; ShowContextSheet = false; }
            Notify();
            return;
        }
        if (!CanStop) return;
        ForceMonitorDeck = true;
        ShowContextSheet = false;
        await ExecuteCoreTransactionAsync("stop", "WELD_STOP", null, "STOP");
    }

    private void SimAck()
    {
        if (CoreWeldAvailable || Adapter.Pending is not { } p) return;
        _lastStaleRequestId = p.Id;
        Adapter.Reply(p.Id, "ACK");
        SyncInputsFromDraftAndRecipe();
        Notify();
    }

    private void SimReject()
    {
        if (CoreWeldAvailable || Adapter.Pending is not { } p) return;
        _lastStaleRequestId = p.Id;
        Adapter.Reply(p.Id, "REJECT");
        Notify();
    }

    private void SimTimeout()
    {
        if (Adapter.Pending is { } p) { _lastStaleRequestId = p.Id; Adapter.Reply(p.Id, "TIMEOUT"); }
        else Adapter.Invalidate("Injected SIM timeout/stale loss: sticky UNKNOWN; explicit Readback IDLE required.");
        Notify();
    }

    private void SimLateAck()
    {
        Adapter.Reply(_lastStaleRequestId > 0 ? _lastStaleRequestId : -1, "ACK");
        Notify();
    }

    private async Task SimStartAsync()
    {
        if (!CoreWeldAvailable)
        {
            if (Adapter.Start()) { ShowContextSheet = false; ForceMonitorDeck = true; }
            Notify();
            return;
        }
        if (!CanSimStart || Adapter.Loaded == null) return;
        ShowContextSheet = false;
        ForceMonitorDeck = true;
        await ExecuteCoreTransactionAsync(
            "run", "WELD_RUN",
            new() { ["barrier_mode"] = "STEPPED_SIM", ["loaded_token"] = Adapter.CoreLoadedToken ?? "" },
            Adapter.Loaded);
    }

    private async Task SimNextEventAsync()
    {
        if (Adapter.NextExpectedEvent() is not { } ev) { Notify(); return; }
        ShowContextSheet = false;
        ForceMonitorDeck = true;
        if (!CoreWeldAvailable) { Adapter.ApplyEvent(ev); Notify(); return; }
        await ExecuteCoreTransactionAsync("event", "WELD_SIM_EVENT", new() { ["event"] = ev }, ev);
    }

    private async Task SimFaultArcLostAsync()
    {
        if (!CoreWeldAvailable)
        {
            if (Adapter.TriggerFault("ARC_LOST")) { ShowContextSheet = false; ForceMonitorDeck = true; }
            Notify();
            return;
        }
        ShowContextSheet = false;
        ForceMonitorDeck = true;
        await ExecuteCoreTransactionAsync("fault", "WELD_FAULT", new() { ["fault_code"] = "ARC_LOST" }, "ARC_LOST");
    }

    private async Task SimReadbackIdleAsync()
    {
        if (!CoreWeldAvailable)
        {
            if (!_previewMode) SyncContextFromSession();
            if (Adapter.ReadbackIdle()) ForceMonitorDeck = _currentRoute == "UI07-PROCESS-R10";
            Notify();
            return;
        }
        if (!CanSimReadbackIdle) return;
        await ExecuteCoreTransactionAsync(
            "readback", "WELD_READBACK_IDLE", null, "READBACK_IDLE", clearUnknown: true,
            onAcceptedBeforeApply: () => ForceMonitorDeck = _currentRoute == "UI07-PROCESS-R10");
    }
}
