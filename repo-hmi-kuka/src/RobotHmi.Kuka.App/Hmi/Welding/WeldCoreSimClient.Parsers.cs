using System.Text.Json;

namespace RobotController.UI.Hmi.Welding;

public static partial class WeldCoreSimClient
{
    public static bool TryParseWeave(JsonElement el, out WeaveSlotRecord weave)
    {
        weave = default!;
        if (el.ValueKind != JsonValueKind.Object ||
            !TryInt(el, "weave_id", out var weaveId) ||
            !TryString(el, "name", out var name) || string.IsNullOrWhiteSpace(name) ||
            !TryInt(el, "type", out var rawType) ||
            !TryFiniteDouble(el, "freq_hz", out var freqHz) ||
            !TryFiniteDouble(el, "amplitude_mm", out var amplitudeMm) ||
            !TryInt(el, "init_direction", out var initDirection) ||
            !TryFiniteDouble(el, "horizontal_angle_deg", out var horizontalDeg) ||
            !TryFiniteDouble(el, "vertical_angle_deg", out var verticalDeg) ||
            !TryFiniteDouble(el, "up_standing_time_s", out var upStandingS) ||
            !TryFiniteDouble(el, "down_standing_time_s", out var downStandingS))
        {
            return false;
        }

        var isMove = true;
        if (el.TryGetProperty("is_move", out var moveEl))
        {
            if (moveEl.ValueKind is not (JsonValueKind.True or JsonValueKind.False)) return false;
            isMove = moveEl.GetBoolean();
        }

        var revision = 1;
        if (el.TryGetProperty("revision", out var revEl) &&
            (revEl.ValueKind != JsonValueKind.Number || !revEl.TryGetInt32(out revision) || revision < 1))
        {
            return false;
        }

        var candidate = new WeaveSlotRecord(
            weaveId, name, revision, (PendelWeaveType)rawType, isMove, freqHz, amplitudeMm,
            initDirection, horizontalDeg, verticalDeg, upStandingS, downStandingS);
        if (!WeldRecipeValidation.TryValidateWeave(candidate, out _)) return false;

        weave = candidate;
        return true;
    }

    public static bool TryParseWeavesArray(JsonElement el, out Dictionary<int, WeaveSlotRecord> weaves)
    {
        weaves = [];
        if (el.ValueKind != JsonValueKind.Array) return false;
        foreach (var item in el.EnumerateArray())
        {
            if (!TryParseWeave(item, out var slot)) return false;
            weaves[slot.WeaveId] = slot;
        }
        return true;
    }

    private static bool TryParseSeam(JsonElement el, out WeldSeamDraft seam)
    {
        seam = new WeldSeamDraft(false, false, 1, 20);
        if (el.ValueKind != JsonValueKind.Object ||
            !TryBool(el, "has_arc_start", out var hasStart) ||
            !TryBool(el, "has_arc_end", out var hasEnd) ||
            !TryInt(el, "job_id", out var jobId) || jobId < 1 ||
            !TryFiniteDouble(el, "lin_speed_mm_s", out var linSpeed))
        {
            return false;
        }
        seam = new WeldSeamDraft(hasStart, hasEnd, jobId, linSpeed);
        return true;
    }

    private static bool TryParseRecipe(JsonElement el, out WeldRecipeRecord record, out WeldCoreTimingMs timings)
    {
        record = default!;
        timings = new WeldCoreTimingMs(0, 0, 0, 0, 0);
        if (el.ValueKind != JsonValueKind.Object ||
            !TryInt(el, "job_id", out var jobId) ||
            !TryString(el, "recipe_id", out var recipeId) || string.IsNullOrWhiteSpace(recipeId) ||
            !TryString(el, "name", out var name) || string.IsNullOrWhiteSpace(name) ||
            !TryInt(el, "revision", out var revision) || revision < 1 ||
            !TryInt(el, "synergic_program", out var ps) || ps < 1 ||
            !TryFiniteDouble(el, "travel_speed_mm_s", out var travelSpeed) ||
            !TryFiniteDouble(el, "current_a", out var currentA) ||
            !TryFiniteDouble(el, "voltage_v", out var voltageV) ||
            !TryFiniteDouble(el, "wire_speed_m_min", out var wireSpeed) ||
            !TryFiniteDouble(el, "pre_flow_s", out var preFlowS) ||
            !TryFiniteDouble(el, "arc_timeout_s", out var arcTimeoutS) ||
            !TryFiniteDouble(el, "crater_fill_s", out var craterFillS) ||
            !TryFiniteDouble(el, "post_flow_s", out var postFlowS) ||
            !TryFiniteDouble(el, "burn_back_s", out var burnBackS) ||
            !el.TryGetProperty("timings_ms", out var tEl) || tEl.ValueKind != JsonValueKind.Object ||
            !TryUInt32(tEl, "pre_flow_ms", out var preMs) ||
            !TryUInt32(tEl, "arc_timeout_ms", out var arcMs) ||
            !TryUInt32(tEl, "crater_fill_ms", out var craterMs) ||
            !TryUInt32(tEl, "post_flow_ms", out var postMs) ||
            !TryUInt32(tEl, "burn_back_ms", out var burnMs))
        {
            return false;
        }

        var defaultWeaveId = 0;
        if (el.TryGetProperty("default_weave_id", out var dwEl) &&
            (dwEl.ValueKind != JsonValueKind.Number || !dwEl.TryGetInt32(out defaultWeaveId) ||
             defaultWeaveId < 0 || defaultWeaveId > WeldRecipeValidation.MaxSlotId))
        {
            return false;
        }

        record = new WeldRecipeRecord(
            jobId, recipeId, name, revision, ps, travelSpeed, currentA, voltageV, wireSpeed,
            preFlowS, arcTimeoutS, craterFillS, postFlowS, burnBackS, defaultWeaveId);
        timings = new WeldCoreTimingMs(preMs, arcMs, craterMs, postMs, burnMs);
        return true;
    }

    private static bool TryParseLoaded(JsonElement el, out WeldCoreLoadedSnapshot? loaded)
    {
        loaded = null;
        if (!TryString(el, "loaded_token", out var token) || string.IsNullOrWhiteSpace(token) ||
            !TryString(el, "source", out var source) ||
            !TryInt(el, "program_revision", out var progRev) || progRev < 1 ||
            !el.TryGetProperty("seam", out var seamEl) || !TryParseSeam(seamEl, out var seam) ||
            !el.TryGetProperty("recipe", out var recEl) || !TryParseRecipe(recEl, out var rec, out _) ||
            !el.TryGetProperty("context", out var ctxEl) || ctxEl.ValueKind != JsonValueKind.Object)
        {
            return false;
        }

        static string Prop(JsonElement obj, string key, string fallback = "—") =>
            obj.TryGetProperty(key, out var v) && v.ValueKind == JsonValueKind.String &&
            !string.IsNullOrWhiteSpace(v.GetString())
                ? v.GetString()!
                : fallback;

        var toolId = Prop(ctxEl, "tool_id");
        var baseId = Prop(ctxEl, "base_id");
        var ctx = new WeldContextBinding(
            Prop(ctxEl, "role", "Expert"), Prop(ctxEl, "mode", "T1"), true, true,
            Prop(ctxEl, "model_id"), toolId, Prop(ctxEl, "tool_name", toolId),
            Prop(ctxEl, "tool_revision", "UNKNOWN"), baseId, Prop(ctxEl, "base_name", baseId),
            Prop(ctxEl, "base_revision", "UNKNOWN"),
            Prop(ctxEl, "station_summary", "Robot only · Independent"),
            Prop(ctxEl, "station_revision", "r0"), CoreStopped: true);

        loaded = new WeldCoreLoadedSnapshot(token, new WeldLoadedSnapshot(source, seam, progRev, rec, ctx));
        return true;
    }

    private static bool TryParseTelemetry(JsonElement el, out WeldTelemetrySnapshot telemetry)
    {
        telemetry = WeldTelemetrySnapshot.Unknown;
        if (el.ValueKind != JsonValueKind.Object ||
            !TryNullableBool(el, "arc_present", out var arcPresent) ||
            !TryNullableBool(el, "gas_flow_ok", out var gasFlowOk) ||
            !TryNullableDouble(el, "actual_current_a", out var currentA) ||
            !TryNullableDouble(el, "actual_voltage_v", out var voltageV) ||
            !TryNullableDouble(el, "actual_wire_speed_m_min", out var wireSpeed) ||
            !TryNullableBool(el, "wire_feeding", out var wireFeeding) ||
            !TryNullableDouble(el, "wire_consumed_m", out var wireConsumed))
        {
            return false;
        }

        telemetry = new WeldTelemetrySnapshot(
            arcPresent, gasFlowOk, currentA, voltageV, wireSpeed, wireFeeding, wireConsumed);
        return true;
    }

    private static bool TryParseProgramState(string s, out WeldProgramState state)
    {
        state = s switch
        {
            "NONE" => WeldProgramState.None,
            "READY" => WeldProgramState.Ready,
            "STARTING" => WeldProgramState.Starting,
            "RUNNING" => WeldProgramState.Running,
            "STOPPING" => WeldProgramState.Stopping,
            "STOPPED" => WeldProgramState.Stopped,
            "ERROR" => WeldProgramState.Error,
            "COMPLETED" => WeldProgramState.Completed,
            _ => WeldProgramState.Unknown
        };
        return state != WeldProgramState.Unknown;
    }

    private static bool TryParseProcessPhase(string s, out WeldProcessPhase phase)
    {
        phase = s switch
        {
            "IDLE" => WeldProcessPhase.Idle,
            "ACCEPTED" => WeldProcessPhase.Accepted,
            "PRE_FLOW" => WeldProcessPhase.PreFlow,
            "ARC_START" => WeldProcessPhase.ArcStart,
            "WELDING" => WeldProcessPhase.Welding,
            "END_REQUESTED" => WeldProcessPhase.EndRequested,
            "CRATER_FILL" => WeldProcessPhase.CraterFill,
            "ARC_END" => WeldProcessPhase.ArcEnd,
            "BURN_BACK" => WeldProcessPhase.BurnBack,
            "POST_FLOW" => WeldProcessPhase.PostFlow,
            "ABORT_REQUESTED" => WeldProcessPhase.AbortRequested,
            "FAULT" => WeldProcessPhase.Fault,
            _ => WeldProcessPhase.Unknown
        };
        return phase != WeldProcessPhase.Unknown;
    }

    private static bool TryString(JsonElement obj, string key, out string val)
    {
        if (obj.TryGetProperty(key, out var p) && p.ValueKind == JsonValueKind.String && p.GetString() is { } s)
        {
            val = s;
            return true;
        }
        val = "";
        return false;
    }

    private static bool TryNullableString(JsonElement obj, string key, out string? val)
    {
        val = null;
        if (!obj.TryGetProperty(key, out var p)) return false;
        if (p.ValueKind == JsonValueKind.Null) return true;
        if (p.ValueKind != JsonValueKind.String) return false;
        val = p.GetString();
        return true;
    }

    private static bool TryBool(JsonElement obj, string key, out bool val)
    {
        if (obj.TryGetProperty(key, out var p) && p.ValueKind is JsonValueKind.True or JsonValueKind.False)
        {
            val = p.GetBoolean();
            return true;
        }
        val = false;
        return false;
    }

    private static bool TryNullableBool(JsonElement obj, string key, out bool? val)
    {
        val = null;
        if (!obj.TryGetProperty(key, out var p)) return false;
        if (p.ValueKind == JsonValueKind.Null) return true;
        if (p.ValueKind is not (JsonValueKind.True or JsonValueKind.False)) return false;
        val = p.GetBoolean();
        return true;
    }

    private static bool TryInt(JsonElement obj, string key, out int val)
    {
        if (obj.TryGetProperty(key, out var p) && p.ValueKind == JsonValueKind.Number && p.TryGetInt32(out val))
            return true;
        val = 0;
        return false;
    }

    private static bool TryUInt32(JsonElement obj, string key, out uint val)
    {
        if (obj.TryGetProperty(key, out var p) && p.ValueKind == JsonValueKind.Number && p.TryGetUInt32(out val))
            return true;
        val = 0;
        return false;
    }

    private static bool TryUInt64(JsonElement obj, string key, out ulong val)
    {
        if (obj.TryGetProperty(key, out var p) && p.ValueKind == JsonValueKind.Number && p.TryGetUInt64(out val))
            return true;
        val = 0;
        return false;
    }

    private static bool TryFiniteDouble(JsonElement obj, string key, out double val)
    {
        if (obj.TryGetProperty(key, out var p) && p.ValueKind == JsonValueKind.Number &&
            p.TryGetDouble(out val) && double.IsFinite(val))
        {
            return true;
        }
        val = double.NaN;
        return false;
    }

    private static bool TryNullableDouble(JsonElement obj, string key, out double? val)
    {
        val = null;
        if (!obj.TryGetProperty(key, out var p)) return false;
        if (p.ValueKind == JsonValueKind.Null) return true;
        if (p.ValueKind != JsonValueKind.Number || !p.TryGetDouble(out var d) || !double.IsFinite(d)) return false;
        val = d;
        return true;
    }
}
