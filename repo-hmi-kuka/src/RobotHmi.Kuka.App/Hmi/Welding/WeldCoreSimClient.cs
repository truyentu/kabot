using System.Text.Json;

namespace RobotController.UI.Hmi.Welding;

public sealed record WeldCoreLoadedSnapshot(
    string LoadedToken,
    WeldLoadedSnapshot Snapshot);

public sealed record WeldCoreSnapshot(
    int Schema,
    string Adapter,
    string BarrierMode,
    WeldProgramState ProgramState,
    WeldProcessPhase ProcessPhase,
    bool PreflightEligible,
    bool ProcessComplete,
    bool WorkerActive,
    string FaultCode,
    int CurrentLine,
    string? NextExpectedEvent,
    string RunToken,
    ulong StopFence,
    int ProgramRevision,
    string SavedSource,
    WeldSeamDraft SavedSeam,
    IReadOnlyDictionary<int, (WeldRecipeRecord Record, WeldCoreTimingMs TimingsMs)> Recipes,
    WeldCoreLoadedSnapshot? Loaded,
    WeldTelemetrySnapshot Telemetry,
    IReadOnlyDictionary<int, WeaveSlotRecord>? Weaves = null,
    WeldRuntimeSnapshot? RuntimeWeld = null);

public static partial class WeldCoreSimClient
{
    public const string ExpectedAdapter = "CORE_SIM_WELD_G08";

    public static Dictionary<string, object?> ToRecipePayload(WeldRecipeRecord r) => new()
    {
        ["job_id"] = r.JobId,
        ["recipe_id"] = r.RecipeId,
        ["name"] = r.Name,
        ["synergic_program"] = r.SynergicProgram,
        ["travel_speed_mm_s"] = r.TravelSpeedMmPerS,
        ["current_a"] = r.CurrentA,
        ["voltage_v"] = r.VoltageV,
        ["wire_speed_m_min"] = r.WireSpeedMPerMin,
        ["pre_flow_s"] = r.PreFlowS,
        ["arc_timeout_s"] = r.ArcTimeoutS,
        ["crater_fill_s"] = r.CraterFillS,
        ["post_flow_s"] = r.PostFlowS,
        ["burn_back_s"] = r.BurnBackS,
        ["default_weave_id"] = r.DefaultWeaveId
    };

    public static Dictionary<string, object?> ToWeavePayload(WeaveSlotRecord w) => new()
    {
        ["weave_id"] = w.WeaveId,
        ["name"] = w.Name,
        ["revision"] = w.Revision >= 1 ? w.Revision : 1,
        ["type"] = (int)w.Type,
        ["is_move"] = w.IsMove,
        ["freq_hz"] = w.FreqHz,
        ["amplitude_mm"] = w.AmplitudeMm,
        ["init_direction"] = w.InitDirection,
        ["horizontal_angle_deg"] = w.HorizontalAngleDeg,
        ["vertical_angle_deg"] = w.VerticalAngleDeg,
        ["up_standing_time_s"] = w.UpStandingTimeS,
        ["down_standing_time_s"] = w.DownStandingTimeS
    };

    public static bool TryParseSnapshot(JsonElement el, out WeldCoreSnapshot? snapshot, out string? error)
    {
        snapshot = null;
        if (el.ValueKind != JsonValueKind.Object)
        {
            error = "weld snapshot must be an object.";
            return false;
        }

        if (!TryInt(el, "schema", out var schema) || schema != 1 ||
            !TryString(el, "adapter", out var adapter) || adapter != ExpectedAdapter ||
            !TryString(el, "barrier_mode", out var barrierMode) ||
            barrierMode is not ("STEPPED_SIM" or "TIMED_STATE_MACHINE"))
        {
            error = "Unsupported weld snapshot schema/adapter/barrier_mode.";
            return false;
        }

        if (!TryString(el, "program_state", out var progStr) || !TryParseProgramState(progStr, out var progState) ||
            !TryString(el, "process_phase", out var phaseStr) || !TryParseProcessPhase(phaseStr, out var procPhase))
        {
            error = "Invalid weld program_state or process_phase.";
            return false;
        }

        if (!TryBool(el, "preflight_eligible", out var preflightEligible) ||
            !TryBool(el, "process_complete", out var processComplete) ||
            !TryBool(el, "worker_active", out var workerActive) ||
            !TryString(el, "fault_code", out var faultCode) ||
            !TryInt(el, "current_line", out var currentLine) ||
            !TryNullableString(el, "next_expected_event", out var nextExpectedEvent) ||
            !TryString(el, "run_token", out var runToken) ||
            !TryUInt64(el, "stop_fence", out var stopFence) ||
            !TryInt(el, "program_revision", out var programRevision) ||
            programRevision < 1 ||
            !TryString(el, "saved_source", out var savedSource))
        {
            error = "Missing or invalid scalar fields in weld snapshot.";
            return false;
        }

        if (!el.TryGetProperty("saved_seam", out var savedSeamEl) || !TryParseSeam(savedSeamEl, out var savedSeam))
        {
            error = "Invalid saved_seam in weld snapshot.";
            return false;
        }

        if (!el.TryGetProperty("recipes", out var recipesEl) ||
            recipesEl.ValueKind != JsonValueKind.Array ||
            recipesEl.GetArrayLength() < 1)
        {
            error = "Missing recipes array in weld snapshot.";
            return false;
        }

        var recipes = new Dictionary<int, (WeldRecipeRecord Record, WeldCoreTimingMs TimingsMs)>();
        foreach (var item in recipesEl.EnumerateArray())
        {
            if (!TryParseRecipe(item, out var rec, out var timings))
            {
                error = "Invalid recipe entry in weld snapshot.";
                return false;
            }
            recipes[rec.JobId] = (rec, timings);
        }

        WeldCoreLoadedSnapshot? loaded = null;
        if (!el.TryGetProperty("loaded", out var loadedEl) ||
            loadedEl.ValueKind is not (JsonValueKind.Null or JsonValueKind.Object))
        {
            error = "Invalid loaded field in weld snapshot.";
            return false;
        }
        if (loadedEl.ValueKind == JsonValueKind.Object && !TryParseLoaded(loadedEl, out loaded))
        {
            error = "Malformed loaded snapshot object in weld snapshot.";
            return false;
        }

        if (!recipes.ContainsKey(savedSeam.JobId) ||
            (loaded != null && !recipes.ContainsKey(loaded.Snapshot.Seam.JobId)))
        {
            error = "Seam Job_ID missing from weld snapshot recipes catalog.";
            return false;
        }

        if (!el.TryGetProperty("telemetry", out var telEl) || !TryParseTelemetry(telEl, out var telemetry))
        {
            error = "Malformed telemetry object in weld snapshot.";
            return false;
        }

        IReadOnlyDictionary<int, WeaveSlotRecord>? weaves = null;
        if (el.TryGetProperty("weaves", out var weavesEl) && weavesEl.ValueKind != JsonValueKind.Null)
        {
            if (!TryParseWeavesArray(weavesEl, out var parsedWeaves))
            {
                error = "Malformed weaves array in weld snapshot.";
                return false;
            }
            weaves = parsedWeaves;
        }

        WeldRuntimeSnapshot? runtimeWeld = null;
        if (el.TryGetProperty("runtime_weld", out var rtEl) && rtEl.ValueKind != JsonValueKind.Null)
        {
            if (!TryParseRuntimeWeld(rtEl, out var parsedRt, out var rtWeaves))
            {
                error = "Malformed runtime_weld object in weld snapshot.";
                return false;
            }
            runtimeWeld = parsedRt;
            if (weaves == null && rtWeaves.Count > 0)
            {
                weaves = rtWeaves;
            }
        }

        snapshot = new WeldCoreSnapshot(
            Schema: schema,
            Adapter: adapter,
            BarrierMode: barrierMode,
            ProgramState: progState,
            ProcessPhase: procPhase,
            PreflightEligible: preflightEligible,
            ProcessComplete: processComplete,
            WorkerActive: workerActive,
            FaultCode: faultCode,
            CurrentLine: currentLine,
            NextExpectedEvent: nextExpectedEvent,
            RunToken: runToken,
            StopFence: stopFence,
            ProgramRevision: programRevision,
            SavedSource: savedSource,
            SavedSeam: savedSeam,
            Recipes: recipes,
            Loaded: loaded,
            Telemetry: telemetry,
            Weaves: weaves,
            RuntimeWeld: runtimeWeld);
        error = null;
        return true;
    }

    public static bool TryParseRuntimeWeld(
        JsonElement el,
        out WeldRuntimeSnapshot runtime,
        out IReadOnlyDictionary<int, WeaveSlotRecord> weaves)
    {
        runtime = WeldRuntimeSnapshot.IdleDefault;
        weaves = new Dictionary<int, WeaveSlotRecord>();
        if (el.ValueKind != JsonValueKind.Object ||
            !TryString(el, "session_state", out var sessionState) || string.IsNullOrWhiteSpace(sessionState) ||
            !TryBool(el, "dry_run", out var dryRun) ||
            !TryBool(el, "arc_active", out var arcActive) ||
            !TryBool(el, "arc_interrupted_latch", out var latch) ||
            !TryString(el, "interruption_reason", out var reason) ||
            !TryString(el, "fault_code", out var faultCode) ||
            !TryInt(el, "active_job_id", out var activeJobId) || activeJobId < 0 ||
            !TryInt(el, "active_weave_id", out var activeWeaveId) || activeWeaveId < 0 ||
            !TryBool(el, "weave_active", out var weaveActive) ||
            !TryNullableDouble(el, "actual_current_a", out var actualCurrentA) ||
            !TryNullableDouble(el, "actual_voltage_v", out var actualVoltageV) ||
            !TryNullableDouble(el, "actual_wire_speed_m_min", out var actualWireSpeed) ||
            !TryNullableBool(el, "gas_flow_ok", out var gasFlowOk) ||
            !el.TryGetProperty("outputs", out var outEl) ||
            outEl.ValueKind != JsonValueKind.Object ||
            !TryBool(outEl, "gas_valve", out var gasValve) ||
            !TryBool(outEl, "wire_feed", out var wireFeed) ||
            !TryBool(outEl, "arc_enable", out var arcEnable) ||
            !TryBool(outEl, "torch_trigger", out var torchTrigger) ||
            !TryBool(outEl, "robot_ready", out var robotReady))
        {
            return false;
        }

        var diag = el.TryGetProperty("diagnostic_code", out var diagEl) && diagEl.ValueKind == JsonValueKind.String
            ? diagEl.GetString() ?? ""
            : "";

        if (el.TryGetProperty("weaves", out var weavesEl) && weavesEl.ValueKind != JsonValueKind.Null)
        {
            if (!TryParseWeavesArray(weavesEl, out var parsedWeaves))
            {
                return false;
            }
            weaves = parsedWeaves;
        }

        runtime = new WeldRuntimeSnapshot(
            SessionState: sessionState,
            DryRun: dryRun,
            ArcActive: arcActive,
            ArcInterruptedLatch: latch,
            InterruptionReason: reason,
            FaultCode: faultCode,
            ActiveJobId: activeJobId,
            ActiveWeaveId: activeWeaveId,
            WeaveActive: weaveActive,
            ActualCurrentA: actualCurrentA,
            ActualVoltageV: actualVoltageV,
            ActualWireSpeedMPerMin: actualWireSpeed,
            GasFlowOk: gasFlowOk,
            Outputs: new WeldRuntimeOutputs(gasValve, wireFeed, arcEnable, torchTrigger, robotReady),
            DiagnosticCode: diag);
        return true;
    }
}
