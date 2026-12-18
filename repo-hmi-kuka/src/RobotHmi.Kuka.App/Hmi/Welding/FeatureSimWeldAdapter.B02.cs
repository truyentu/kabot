namespace RobotController.UI.Hmi.Welding;

public sealed partial class FeatureSimWeldAdapter
{
    public WeaveSlotRecord GetWeave(int weaveId) => _weaves[weaveId];

    public int ResolveEffectiveWeaveId(int jobId, WeldWeaveInlineMode mode, int explicitWeaveId) => mode switch
    {
        WeldWeaveInlineMode.SuppressOff => 0,
        WeldWeaveInlineMode.Explicit => explicitWeaveId,
        _ => _recipes.TryGetValue(jobId, out var r) ? r.DefaultWeaveId : 0
    };

    public bool SetInlineWeaveMode(WeldWeaveInlineMode mode)
    {
        if (Inline is not { Kind: WeldInlineKind.Start or WeldInlineKind.Switch } inline || !IsWritable)
            return false;

        var nextWeaveId = mode == WeldWeaveInlineMode.SuppressOff
            ? 0
            : (inline.WeaveId is >= WeldRecipeValidation.MinSlotId and <= WeldRecipeValidation.MaxSlotId
                ? inline.WeaveId
                : FirstWeaveIdOrOne());
        Inline = inline with { WeaveMode = mode, WeaveId = nextWeaveId };
        Notice = mode switch
        {
            WeldWeaveInlineMode.SuppressOff => "Staged Weave_ID:=0 (suppress recipe default weave).",
            WeldWeaveInlineMode.Explicit => $"Staged explicit Weave_ID:={nextWeaveId} in local inline form.",
            _ => "Staged Default weave mode (inherits recipe default_weave_id)."
        };
        return true;
    }

    public bool PickWeave(int weaveId)
    {
        if (Inline is not { Kind: WeldInlineKind.Start or WeldInlineKind.Switch or WeldInlineKind.WeaveStart } inline ||
            !IsWritable || !_weaves.TryGetValue(weaveId, out var weave))
        {
            return false;
        }
        Inline = inline with { WeaveMode = WeldWeaveInlineMode.Explicit, WeaveId = weaveId };
        Notice = $"Staged Weave_ID {weaveId} ({weave.Name}) in local inline form.";
        return true;
    }

    public bool UpsertRecipeLocal(
        WeldRecipeRecord candidate, int expectedRevision, out WeldRecipeRecord? committed, out string? error)
    {
        committed = null;
        if (!IsWritable || IsRuntimeProcessOrArcActive())
            return FailLocal("Cannot upsert recipe while welding process is active or context is locked.", out error);
        if (!WeldRecipeValidation.TryValidate(candidate, out var timingsMs, out error))
            return FailLocal(error ?? "Invalid recipe parameters.", out error);
        if (candidate.DefaultWeaveId > 0 && !_weaves.ContainsKey(candidate.DefaultWeaveId))
            return FailLocal("default_weave_id references nonexistent Weave_ID in WeldCatalog.", out error);

        var exists = _recipes.TryGetValue(candidate.JobId, out var existing);
        if (!TryResolveCasRevision(exists, existing?.Revision ?? 0, expectedRevision, "Recipe", "Job_ID", out var nextRev, out error))
            return false;

        committed = candidate with { Revision = nextRev };
        _recipes[committed.JobId] = committed;
        LastValidatedTimingsMs = timingsMs;
        PreflightEligible = false;
        Notice = $"Upserted Job_ID {committed.JobId} ({committed.RecipeId}) -> r{committed.Revision}.";
        error = null;
        return true;
    }

    public bool DeleteRecipeLocal(int jobId, int expectedRevision, out string? error)
    {
        if (jobId < WeldRecipeValidation.MinSlotId || jobId > WeldRecipeValidation.MaxSlotId || expectedRevision < 1)
            return FailLocal("job_id (1..99) and expected_revision (>=1) are required for WELD_RECIPE_DELETE.", out error);
        if (!IsWritable || IsRuntimeProcessOrArcActive())
            return FailLocal("Cannot delete recipe while welding process is active or context is locked.", out error);
        if (RuntimeWeld.ActiveJobId == jobId)
            return FailLocal("Cannot delete active Job_ID.", out error);
        if ((Saved.HasArcStart && Saved.JobId == jobId) || (Saved.HasArcSwitch && Saved.SwitchJobId == jobId))
            return FailLocal("Cannot delete recipe referenced by saved Welding seam.", out error);
        if (Loaded is { } l && (l.Seam.JobId == jobId || (l.Seam.HasArcSwitch && l.Seam.SwitchJobId == jobId)))
            return FailLocal("Cannot delete recipe referenced by loaded Welding seam.", out error);
        if (!_recipes.TryGetValue(jobId, out var existing))
            return FailLocal("Unknown Job_ID in recipe catalog.", out error);
        if (existing.Revision != expectedRevision)
            return FailLocal("Recipe revision changed (stale CAS); refresh before deleting.", out error);

        _recipes.Remove(jobId);
        Notice = $"Deleted Job_ID {jobId} from recipe catalog.";
        error = null;
        return true;
    }

    public bool UpsertWeaveLocal(
        WeaveSlotRecord candidate, int expectedRevision, out WeaveSlotRecord? committed, out string? error)
    {
        committed = null;
        if (!IsWritable || IsProcessActive || RuntimeWeld.ArcActive || RuntimeWeld.WeaveActive || IsRuntimeProcessOrArcActive())
            return FailLocal("Cannot upsert weave slot while welding or weave oscillation is active.", out error);
        if (!WeldRecipeValidation.TryValidateWeave(candidate, out error))
            return FailLocal(error ?? "Invalid weave parameters.", out error);

        var exists = _weaves.TryGetValue(candidate.WeaveId, out var existing);
        if (!TryResolveCasRevision(exists, existing?.Revision ?? 0, expectedRevision, "Weave slot", "Weave_ID", out var nextRev, out error))
            return false;

        committed = candidate with { Revision = nextRev };
        _weaves[committed.WeaveId] = committed;
        PreflightEligible = false;
        Notice = $"Upserted Weave_ID {committed.WeaveId} ({committed.Name}) -> r{committed.Revision}.";
        error = null;
        return true;
    }

    public bool DeleteWeaveLocal(int weaveId, int expectedRevision, out string? error)
    {
        if (weaveId < WeldRecipeValidation.MinSlotId || weaveId > WeldRecipeValidation.MaxSlotId || expectedRevision < 1)
            return FailLocal("weave_id (1..99) and expected_revision (>=1) are required for WELD_WEAVE_DELETE.", out error);
        if (!IsWritable || IsProcessActive || RuntimeWeld.ArcActive || RuntimeWeld.WeaveActive || IsRuntimeProcessOrArcActive())
            return FailLocal("Cannot delete weave slot while welding or weave oscillation is active.", out error);
        if (RuntimeWeld.ActiveWeaveId == weaveId)
            return FailLocal("Cannot delete active Weave_ID.", out error);

        foreach (var rec in _recipes.Values)
        {
            if (rec.DefaultWeaveId == weaveId)
                return FailLocal($"Cannot delete Weave_ID {weaveId} referenced by recipe {rec.RecipeId} default_weave_id.", out error);
        }
        if (!_weaves.TryGetValue(weaveId, out var existing))
            return FailLocal("Unknown Weave_ID in weave catalog.", out error);
        if (existing.Revision != expectedRevision)
            return FailLocal("Weave slot revision changed (stale CAS); refresh before deleting.", out error);

        _weaves.Remove(weaveId);
        Notice = $"Deleted Weave_ID {weaveId} from weave catalog.";
        error = null;
        return true;
    }

    public bool SetDryRunLocal(bool enabled, out string? error)
    {
        if (!Context.Connected || !Context.Fresh || UnknownState || Pending != null)
            return FailLocal("Cannot modify Dry-Run mode while context is disconnected, stale, unknown, or busy.", out error);
        if (RuntimeWeld.ArcActive)
            return FailLocal("Cannot modify Dry-Run mode while a live welding arc is active.", out error);

        var drainingPostFlow = _postFlowDraining ||
            (RuntimeWeld.SessionState is "POST_FLOW" or "FAULT" && !RuntimeWeld.ArcActive && RuntimeWeld.Outputs.GasValve);
        if ((IsProcessActive || IsRuntimeProcessActiveState(RuntimeWeld.SessionState)) && !drainingPostFlow)
            return FailLocal("Cannot modify Dry-Run mode while a welding process is active.", out error);
        if (!enabled && (RuntimeWeld.WeaveActive || RuntimeWeld.ActiveWeaveId > 0))
            return FailLocal("Cannot disable Dry-Run mode while weave oscillation is active; call WeaveEnd() or Reset first.", out error);

        var nextOutputs = enabled && !drainingPostFlow ? WeldRuntimeOutputs.AllOff : RuntimeWeld.Outputs;
        RuntimeWeld = RuntimeWeld with { DryRun = enabled, Outputs = nextOutputs };
        Notice = enabled
            ? "Dry-Run (Arc-Inhibit) enabled: gas, wire, and arc outputs hard-locked OFF."
            : "Dry-Run (Arc-Inhibit) disabled: standard SIM arc mode active.";
        error = null;
        return true;
    }

    public bool InjectRuntimeFaultLocal(string faultCode, out string? error)
    {
        var normalized = faultCode == "NO_GAS" ? "GAS_FAULT" : faultCode;
        if (normalized is not ("ARC_LOST" or "GAS_FAULT" or "STICK_WIRE" or "POWER_SUPPLY_FAULT" or "COLLISION"))
            return FailLocal($"Unsupported runtime weld fault_code: {faultCode}", out error);
        if (!IsProcessActive && !IsRuntimeProcessActiveState(RuntimeWeld.SessionState))
            return FailLocal("Cannot inject runtime weld fault when no welding process is active.", out error);

        var preserveGas = !RuntimeWeld.DryRun && normalized != "GAS_FAULT";
        _postFlowDraining = preserveGas;
        RuntimeWeld = RuntimeWeld with
        {
            SessionState = "FAULT",
            ArcActive = false,
            ArcInterruptedLatch = true,
            InterruptionReason = $"Weld runtime fault: {normalized}",
            FaultCode = normalized,
            ActiveWeaveId = 0,
            WeaveActive = false,
            ActualCurrentA = null,
            ActualVoltageV = null,
            ActualWireSpeedMPerMin = null,
            GasFlowOk = normalized == "GAS_FAULT" ? false : null,
            Outputs = new WeldRuntimeOutputs(preserveGas, false, false, false, true)
        };

        if (IsProcessActive)
        {
            Pending = null;
            Epoch++;
            Program = WeldProgramState.Error;
            Phase = WeldProcessPhase.Fault;
            FaultCode = normalized;
            PreflightEligible = false;
            Telemetry = WeldTelemetrySnapshot.Unknown with { ArcPresent = false };
        }

        Notice = $"Runtime fault {normalized}: arc/wire cut; {(preserveGas ? "PostFlow gas preserved" : "gas cut")}; latch set.";
        error = null;
        return true;
    }

    public bool AcknowledgeInterruptLocal(out string? error)
    {
        if (RuntimeWeld.ArcActive)
            return FailLocal("Cannot acknowledge weld interrupt while live arc is active.", out error);

        var keepPostFlow = _postFlowDraining && RuntimeWeld.Outputs.GasValve;
        var nextState = RuntimeWeld.SessionState == "FAULT" ? (keepPostFlow ? "POST_FLOW" : "IDLE") : RuntimeWeld.SessionState;
        RuntimeWeld = RuntimeWeld with
        {
            SessionState = nextState, ArcActive = false, ArcInterruptedLatch = false,
            InterruptionReason = "", FaultCode = "", ActiveJobId = nextState == "IDLE" ? 0 : RuntimeWeld.ActiveJobId
        };
        Notice = "Interrupt acknowledged: latch cleared with zero auto-reignite; Reset or enable Dry-Run to proceed.";
        error = null;
        return true;
    }

    public void ApplyRuntimeWeldFacts(WeldRuntimeSnapshot runtime, IReadOnlyDictionary<int, WeaveSlotRecord>? weaves = null)
    {
        var newlyLatched = runtime.ArcInterruptedLatch && !RuntimeWeld.ArcInterruptedLatch;
        RuntimeWeld = runtime;
        _postFlowDraining = runtime.SessionState is "POST_FLOW" or "FAULT" && !runtime.ArcActive && runtime.Outputs.GasValve;
        if (newlyLatched)
        {
            var why = !string.IsNullOrEmpty(runtime.FaultCode) ? runtime.FaultCode
                : (!string.IsNullOrEmpty(runtime.InterruptionReason) ? runtime.InterruptionReason : "INTERRUPTED");
            Notice = runtime.Outputs.GasValve
                ? $"STOP 2 weld interrupt ({why}): power/wire cut immediately, PostFlow gas active, auto-reignite blocked — Ack Interrupt required."
                : $"STOP 2 weld fault ({why}): arc/wire/gas outputs cut immediately, auto-reignite blocked — Ack Interrupt required.";
        }
        if (weaves == null) return;
        _weaves.Clear();
        foreach (var (id, slot) in weaves) _weaves[id] = slot;
    }

    public void ApplyCoreSnapshot(
        WeldCoreSnapshot snap, WeldContextBinding context,
        bool syncDraftToSaved = false, bool clearUnknown = false, string? noticeOverride = null)
    {
        CoreBacked = true;
        if (clearUnknown) { UnknownState = false; Epoch++; }
        if (UnknownState) { UpdateContextForUnknownCore(context); return; }

        var contextChanged = context != Context;
        var stateChanged = snap.ProgramState != Program || snap.ProcessPhase != Phase ||
                           snap.FaultCode != FaultCode || snap.PreflightEligible != PreflightEligible;
        var syncDraft = syncDraftToSaved || !Dirty;

        _recipes.Clear();
        foreach (var (jobId, entry) in snap.Recipes) _recipes[jobId] = entry.Record;
        if (snap.Weaves != null)
        {
            _weaves.Clear();
            foreach (var (weaveId, slot) in snap.Weaves) _weaves[weaveId] = slot;
        }
        if (snap.RuntimeWeld != null) ApplyRuntimeWeldFacts(snap.RuntimeWeld);
        if (contextChanged)
        {
            Inline = null;
            RecipeDraft = null;
            RecipeInspectionJobId = null;
        }

        Context = context;
        Saved = snap.SavedSeam;
        if (syncDraft) Draft = snap.SavedSeam;
        ProgramRevision = snap.ProgramRevision;
        Loaded = snap.Loaded?.Snapshot;
        CoreLoadedToken = snap.Loaded?.LoadedToken;
        CoreNextExpectedEvent = snap.NextExpectedEvent;
        PreflightEligible = snap.PreflightEligible;
        Program = snap.ProgramState;
        Phase = snap.ProcessPhase;
        ProcessComplete = snap.ProcessComplete;
        FaultCode = snap.FaultCode;
        CurrentLine = snap.CurrentLine;
        Telemetry = snap.Telemetry;

        if (noticeOverride != null) Notice = noticeOverride;
        else if (!context.Connected || !context.Fresh) Notice = "Fresh CORE_SIM readback required before Welding edits.";
        else if (stateChanged) Notice = FormatCoreStateNotice(snap);
    }

    private void SeedDefaultWeaves()
    {
        _weaves.Clear();
        _weaves[1] = new WeaveSlotRecord(1, "Sine Standard", 1, PendelWeaveType.Sine, true, 2.0, 3.0, 0, 0.0, 0.0, 0.0, 0.0);
        _weaves[2] = new WeaveSlotRecord(2, "Zigzag Plateau", 1, PendelWeaveType.Zigzag, true, 2.0, 4.0, 0, 0.0, 5.0, 0.1, 0.1);
        _weaves[3] = new WeaveSlotRecord(3, "Zigzag Dwell Hold", 1, PendelWeaveType.Zigzag, false, 1.5, 4.5, 1, 0.0, 0.0, 0.25, 0.25);
        _weaves[4] = new WeaveSlotRecord(4, "Circle Ortho LIN", 1, PendelWeaveType.Circle, true, 2.5, 2.5, 0, 0.0, 10.0, 0.0, 0.0);
    }

    private bool TryResolveCasRevision(
        bool exists, int currentRev, int expectedRev, string kind, string idLabel, out int nextRev, out string? error)
    {
        nextRev = 0;
        if (expectedRev < 0)
            return FailLocal("expected_revision must be >= 0 (0 to create, >0 for CAS update).", out error);
        if (expectedRev == 0)
        {
            if (exists) return FailLocal($"{kind} already exists; pass expected_revision > 0 for CAS update.", out error);
            nextRev = 1;
            error = null;
            return true;
        }
        if (!exists) return FailLocal($"Unknown {idLabel} for CAS update; pass expected_revision = 0 to create.", out error);
        if (currentRev != expectedRev) return FailLocal($"{kind} revision changed (stale CAS); refresh before saving.", out error);
        nextRev = currentRev + 1;
        error = null;
        return true;
    }

    private int FirstWeaveIdOrOne() => _weaves.Count > 0 ? _weaves.Keys.Min() : 1;

    private static bool IsRuntimeProcessActiveState(string state) =>
        state is "PRE_FLOW" or "ARC_START" or "WELDING" or "WELDING_DRY_RUN"
            or "CRATER_FILL" or "ARC_END" or "BURN_BACK" or "POST_FLOW";

    private bool IsRuntimeProcessOrArcActive() =>
        RuntimeWeld.ArcActive || IsRuntimeProcessActiveState(RuntimeWeld.SessionState);

    private bool FailLocal(string message, out string? error)
    {
        error = message;
        Notice = message;
        return false;
    }

    private static string FormatCoreStateNotice(WeldCoreSnapshot snap) => snap.ProgramState switch
    {
        WeldProgramState.Error => $"CORE_SIM fault {snap.FaultCode}: actuals cleared to UNKNOWN; explicit Readback IDLE required.",
        WeldProgramState.Stopped => "CORE_SIM Stop confirmed: terminal abort; explicit Readback IDLE required before Start.",
        WeldProgramState.Completed => "CORE_SIM seam completed at END; Reselect + Preflight required for next cycle.",
        WeldProgramState.Running => $"CORE_SIM active · phase {snap.ProcessPhase} at line {snap.CurrentLine}.",
        WeldProgramState.Ready when snap.PreflightEligible => "CORE_SIM preflight ELIGIBLE · binding and speed match.",
        WeldProgramState.Ready => "CORE_SIM snapshot Selected · explicit Preflight required before Start.",
        _ => "CORE_SIM idle · Insert Arc Start / Arc End or Select saved seam."
    };
}
