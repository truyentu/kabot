using System.Globalization;

namespace RobotController.UI.Hmi.Welding;

/// <summary>
/// Correlated FEATURE_SIM transaction and process-barrier engine for UI07-*-R10 (B01 + B02).
/// Never sends motion, IK, planner, or hardware welder outputs.
/// </summary>
public sealed partial class FeatureSimWeldAdapter
{
    private readonly Func<long> _clockMs;
    private readonly bool _enforceClockTimeout;
    private readonly long _requestTimeoutMs;
    private readonly Dictionary<int, WeldRecipeRecord> _recipes = [];
    private readonly Dictionary<int, WeaveSlotRecord> _weaves = [];
    private bool _postFlowDraining;

    public static WeldContextBinding DefaultFeatureSimContext { get; } = new(
        "Expert", "T1", Fresh: true, Connected: true, ModelId: "ma2010",
        ToolId: "tool_1", ToolName: "Tool 1", ToolRevision: "r3",
        BaseId: "base_1", BaseName: "Base 1", BaseRevision: "r4",
        StationSummary: "D500 · Independent", StationRevision: "r2", CoreStopped: true);

    public FeatureSimWeldAdapter(
        Func<long>? clockMs = null,
        long requestTimeoutMs = 5000,
        WeldContextBinding? initialContext = null)
    {
        _enforceClockTimeout = clockMs != null;
        _clockMs = clockMs ?? (() => Environment.TickCount64);
        _requestTimeoutMs = requestTimeoutMs;
        ResetToDefault(initialContext ?? DefaultFeatureSimContext);
    }

    public WeldContextBinding Context { get; private set; } = DefaultFeatureSimContext;
    public IReadOnlyDictionary<int, WeldRecipeRecord> Recipes => _recipes;
    public IReadOnlyDictionary<int, WeaveSlotRecord> Weaves => _weaves;
    public WeldRuntimeSnapshot RuntimeWeld { get; private set; } = WeldRuntimeSnapshot.IdleDefault;
    public WeldSeamDraft Draft { get; private set; } = new(false, false, 1, 20);
    public WeldSeamDraft Saved { get; private set; } = new(false, false, 1, 20);
    public int ProgramRevision { get; private set; } = 1;
    public WeldLoadedSnapshot? Loaded { get; private set; }
    public WeldInlineDraft? Inline { get; private set; }
    public WeldRecipeRecord? RecipeDraft { get; private set; }
    public int? RecipeInspectionJobId { get; private set; }
    public WeldCoreTimingMs? LastValidatedTimingsMs { get; private set; }
    public WeldPendingRequest? Pending { get; private set; }
    public bool CoreBacked { get; private set; }
    public string? CoreLoadedToken { get; private set; }
    public string? CoreNextExpectedEvent { get; private set; }
    public long Counter { get; private set; }
    public long Epoch { get; private set; }
    public bool UnknownState { get; private set; }
    public bool PreflightEligible { get; private set; }
    public WeldProgramState Program { get; private set; } = WeldProgramState.None;
    public WeldProcessPhase Phase { get; private set; } = WeldProcessPhase.Idle;
    public bool ProcessComplete { get; private set; }
    public string FaultCode { get; private set; } = "—";
    public int CurrentLine { get; private set; }
    public WeldTelemetrySnapshot Telemetry { get; private set; } = WeldTelemetrySnapshot.Unknown;
    public string Notice { get; private set; } = "SIM fixture · Insert Arc Start / Arc End to complete seam.";

    public bool Dirty => Draft != Saved;
    public bool HasUnsentEdits => Inline != null || RecipeDraft != null || Dirty;
    public string RenderedSource => WeldDialectCodec.RenderSource(Draft);
    public string SavedSource => WeldDialectCodec.RenderSource(Saved);
    public bool IsProcessActive => Program is WeldProgramState.Starting or WeldProgramState.Running or WeldProgramState.Stopping;
    public bool CanOpenRecipeEditor => IsWritable && Loaded == null && Inline == null;

    public bool IsWritable =>
        Pending == null && !UnknownState && Context.CanMutate &&
        !IsProcessActive && Program is not (WeldProgramState.Error or WeldProgramState.Stopped);

    public bool IsLoadedMatching =>
        Loaded is { } l && !Dirty && l.ProgramRevision == ProgramRevision &&
        l.Context.BindingSignature == Context.BindingSignature &&
        _recipes.TryGetValue(l.Seam.JobId, out var currentRecipe) &&
        l.Recipe.RecipeId == currentRecipe.RecipeId && l.Recipe.Revision == currentRecipe.Revision;

    public bool IsLoadedSpeedConsistent =>
        Loaded is { } l && WeldRecipeValidation.IsSpeedConsistent(l.Recipe.TravelSpeedMmPerS, l.Seam.LinSpeedMmPerS);

    public void ResetToDefault(WeldContextBinding? context = null)
    {
        _recipes.Clear();
        _recipes[1] = new WeldRecipeRecord(1, "RCP-MAG-01", "Steel 1.0", 1, 17, 20, 180, 22, 8, 0.3, 0.5, 0.5, 0.5, 0.05, 0);
        _recipes[2] = new WeldRecipeRecord(2, "RCP-MAG-02", "Steel 1.2", 1, 23, 15, 160, 21, 7, 0.4, 0.6, 0.6, 0.6, 0.06, 0);

        SeedDefaultWeaves();
        RuntimeWeld = WeldRuntimeSnapshot.IdleDefault;
        _postFlowDraining = false;

        Context = context ?? Context;
        Draft = new WeldSeamDraft(false, false, 1, 20);
        Saved = Draft;
        ProgramRevision = 1;
        Loaded = null;
        Inline = null;
        RecipeDraft = null;
        RecipeInspectionJobId = null;
        LastValidatedTimingsMs = null;
        Pending = null;
        CoreBacked = false;
        CoreLoadedToken = null;
        CoreNextExpectedEvent = null;
        Counter = 0;
        Epoch = 0;
        UnknownState = false;
        ResetProcessState(WeldProgramState.None);
        Notice = !Context.Connected || !Context.Fresh
            ? "Fresh CORE_SIM readback required before Welding edits."
            : "SIM fixture · Insert Arc Start / Arc End to complete seam.";
    }

    public WeldRecipeRecord GetRecipe(int jobId) => _recipes[jobId];

    public bool OpenInline(WeldInlineKind kind, WeldWeaveInlineMode? weaveMode = null, int? weaveId = null)
    {
        if (!IsWritable || RecipeDraft != null)
            return RejectWith("Inline form locked by context, pending request, recipe draft, or active process.");
        RecipeInspectionJobId = null;
        var swJob = _recipes.ContainsKey(Draft.SwitchJobId) ? Draft.SwitchJobId : Draft.JobId;
        var standaloneId = weaveId ?? (Draft.StandaloneWeaveId > 0 ? Draft.StandaloneWeaveId : FirstWeaveIdOrOne());

        (WeldInlineDraft? draft, string notice) staged = kind switch
        {
            WeldInlineKind.Start => (
                new WeldInlineDraft(kind, Draft.JobId, weaveMode ?? Draft.StartWeaveMode, weaveId ?? Draft.StartWeaveId),
                "Inline ArcStart staged; choose Job_ID or Cancel to keep source unchanged."),
            WeldInlineKind.End => (
                new WeldInlineDraft(kind, Draft.JobId, WeldWeaveInlineMode.Default, 0),
                "Inline ArcEnd staged; Job picker disabled, inherits active seam recipe."),
            WeldInlineKind.Switch => (
                new WeldInlineDraft(kind, swJob, weaveMode ?? Draft.SwitchWeaveMode, weaveId ?? Draft.SwitchWeaveId),
                "Inline ArcSwitch staged; choose Job_ID/Weave_ID for mid-seam switch without extinguishing arc."),
            WeldInlineKind.WeaveStart => (
                new WeldInlineDraft(kind, Draft.JobId, WeldWeaveInlineMode.Explicit, standaloneId),
                "Inline WeaveStart staged; outside ArcStart..ArcEnd requires Dry-Run = ON."),
            WeldInlineKind.WeaveEnd => (
                new WeldInlineDraft(kind, Draft.JobId, WeldWeaveInlineMode.SuppressOff, 0),
                "Inline WeaveEnd() staged; zero-argument weave termination (required before SPLINE)."),
            _ => (null, "Unsupported inline command kind.")
        };

        if (staged.draft == null) return RejectWith(staged.notice);
        Inline = staged.draft;
        Notice = staged.notice;
        return true;
    }

    public bool PickJob(int jobId)
    {
        if (Inline is not { Kind: WeldInlineKind.Start or WeldInlineKind.Switch } ||
            !IsWritable || !_recipes.ContainsKey(jobId))
        {
            return false;
        }
        Inline = Inline with { JobId = jobId };
        Notice = $"Staged Job_ID {jobId} ({_recipes[jobId].RecipeId} · PS #{_recipes[jobId].SynergicProgram}) in local inline form.";
        return true;
    }

    public bool ConfirmInline()
    {
        if (Inline is not { } inline || !IsWritable || RecipeInspectionJobId != null) return false;
        if (!TryApplyInlineDraft(inline, out var nextDraft, out var err)) return RejectWith(err!);

        Draft = nextDraft;
        Inline = null;
        PreflightEligible = false;
        Notice = "Cmd OK: updated local seam draft; explicit Save, Select and Preflight required.";
        return true;
    }

    public bool CancelInline()
    {
        if (Pending != null || Inline == null) return false;
        Inline = null;
        RecipeInspectionJobId = null;
        Notice = "Cancel: local seam source preserved byte-identical.";
        return true;
    }

    public bool OpenRecipeInspection()
    {
        if (Inline is not { } inline || Pending != null) return false;
        RecipeInspectionJobId = inline.JobId;
        Notice = $"Read-only recipe inspection for Job_ID {inline.JobId}; Back returns to open inline form.";
        return true;
    }

    public bool OpenReadOnlyRecipe(int jobId, string reason)
    {
        if (Pending != null || !_recipes.ContainsKey(jobId)) return false;
        RecipeDraft = null;
        RecipeInspectionJobId = jobId;
        Notice = reason;
        return true;
    }

    public bool CloseRecipeInspection()
    {
        if (Pending != null || RecipeInspectionJobId == null) return false;
        RecipeInspectionJobId = null;
        Notice = Inline != null
            ? "Returned to open inline form; staged Job_ID preserved."
            : "Closed read-only recipe inspection.";
        return true;
    }

    public bool SetLinSpeed(double mmPerS)
    {
        if (!IsWritable || Inline != null || RecipeDraft != null)
            return RejectWith("LIN speed edit locked by context, open modal, or active process.");
        if (!WeldRecipeValidation.IsValidLinSpeed(mmPerS))
            return RejectWith("LIN speed must be finite within 0.1..100 mm/s (no silent clamping).");
        Draft = Draft with { LinSpeedMmPerS = mmPerS };
        PreflightEligible = false;
        Notice = string.Create(
            CultureInfo.InvariantCulture,
            $"Updated LIN speed draft to {mmPerS:0.######} mm/s ({WeldDialectCodec.FormatVelCp(mmPerS)}); Save + Reselect + Preflight required.");
        return true;
    }

    public bool OpenRecipe(int jobId)
    {
        if (!IsWritable || Inline != null)
            return RejectWith("Recipe editor requires fresh stopped Expert/T1 with no pending or active process.");
        if (Loaded != null)
            return RejectWith("Recipe editor locked while program snapshot is Selected; Deselect first.");
        if (!_recipes.TryGetValue(jobId, out var recipe)) return false;
        RecipeInspectionJobId = null;
        RecipeDraft = recipe;
        Notice = $"Editing {recipe.RecipeId} r{recipe.Revision} (Job_ID {recipe.JobId} · PS #{recipe.SynergicProgram}).";
        return true;
    }

    public bool UpdateRecipeDraft(WeldRecipeRecord updated)
    {
        if (RecipeDraft is not { } cur || !IsWritable || Loaded != null) return false;
        if (updated.JobId != cur.JobId || updated.RecipeId != cur.RecipeId ||
            updated.Revision != cur.Revision || updated.SynergicProgram != cur.SynergicProgram)
        {
            return false;
        }
        RecipeDraft = updated;
        return true;
    }

    public bool SaveRecipe()
    {
        if (RecipeDraft is not { } draft || !IsWritable || Loaded != null)
            return RejectWith("Recipe Save requires Expert/T1, stopped, Deselected, and no pending request.");
        if (!WeldRecipeValidation.TryValidate(draft, out var timingsMs, out var error))
            return RejectWith(error ?? "Invalid recipe parameters.");
        if (draft.DefaultWeaveId > 0 && !_weaves.ContainsKey(draft.DefaultWeaveId))
            return RejectWith("default_weave_id references nonexistent Weave_ID in WeldCatalog.");
        LastValidatedTimingsMs = timingsMs;
        return IssueRequest("recipe", draft);
    }

    public bool CancelRecipe()
    {
        if (Pending != null || RecipeDraft == null) return false;
        RecipeDraft = null;
        Notice = "Cancel recipe: discarded local numeric draft; confirmed recipe unchanged.";
        return true;
    }

    public bool DiscardUnsentEdits()
    {
        if (Pending != null) return false;
        Inline = null;
        RecipeDraft = null;
        RecipeInspectionJobId = null;
        Draft = Saved;
        Notice = "Discarded unsent local edits; confirmed saved and loaded states preserved.";
        return true;
    }

    private bool TryApplyInlineDraft(WeldInlineDraft inline, out WeldSeamDraft next, out string? error)
    {
        next = Draft;
        error = null;
        var explicitMissing = inline.WeaveMode == WeldWeaveInlineMode.Explicit && !_weaves.ContainsKey(inline.WeaveId);
        switch (inline.Kind)
        {
            case WeldInlineKind.Start:
                if (explicitMissing) { error = "ArcStart references unknown Weave_ID in weave catalog."; return false; }
                next = Draft with
                {
                    HasArcStart = true,
                    HasStandaloneWeave = false,
                    JobId = inline.JobId,
                    StartWeaveMode = inline.WeaveMode,
                    StartWeaveId = inline.WeaveMode == WeldWeaveInlineMode.Explicit ? inline.WeaveId : Draft.StartWeaveId
                };
                return true;
            case WeldInlineKind.End:
                next = Draft with { HasArcEnd = true };
                return true;
            case WeldInlineKind.Switch:
                if (!_recipes.ContainsKey(inline.JobId)) { error = "ArcSwitch references unknown Job_ID in recipe catalog."; return false; }
                if (explicitMissing) { error = "ArcSwitch references unknown Weave_ID in weave catalog."; return false; }
                next = Draft with
                {
                    HasStandaloneWeave = false,
                    HasArcSwitch = true,
                    SwitchJobId = inline.JobId,
                    SwitchWeaveMode = inline.WeaveMode,
                    SwitchWeaveId = inline.WeaveMode == WeldWeaveInlineMode.Explicit ? inline.WeaveId : Draft.SwitchWeaveId
                };
                return true;
            case WeldInlineKind.WeaveStart:
                if (!_weaves.ContainsKey(inline.WeaveId)) { error = "WeaveStart references unknown Weave_ID in weave catalog."; return false; }
                next = Draft with { HasStandaloneWeave = true, StandaloneWeaveId = inline.WeaveId };
                return true;
            case WeldInlineKind.WeaveEnd:
                next = Draft with { HasWeaveEndBeforeSpline = true };
                return true;
            default:
                error = "Unsupported inline command kind.";
                return false;
        }
    }

    private bool IssueRequest(string kind, object payload)
    {
        if (Pending != null) return false;
        var id = ++Counter;
        Pending = new WeldPendingRequest(id, Epoch, kind, payload, _clockMs());
        Notice = $"{kind} · waiting for correlated SIM ACK #{id}";
        return true;
    }

    private bool RejectWith(string message)
    {
        Notice = message;
        return false;
    }
}
