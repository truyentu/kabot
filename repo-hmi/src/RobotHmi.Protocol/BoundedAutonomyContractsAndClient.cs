using System.Globalization;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed record CanaryShadowModeDto(bool Enabled, uint BudgetMs, bool HasCanary);

public sealed record SkillPoseEnvelopeDto(
    double DxMaxMm, double DyMaxMm, double DzMaxMm,
    double DrollMaxDeg, double DpitchMaxDeg, double DyawMaxDeg);

public sealed record SkillTemplateContextPinDto(
    string RobotModelId, string TcpId, ulong TcpRevision,
    string WorkpieceFrameId, ulong WorkpieceFrameRevision,
    string SensorCalibrationId, ulong SensorCalibRevision,
    ulong WorkspaceZonesRevision, string PayloadId, ulong PayloadRevision,
    bool PayloadVerified, string ActivePerceptionModelSha256);

public sealed record SkillTemplateRecordDto(
    string Schema, string TemplateId, string Status, ulong SavedRevision, long ApprovedTsMs,
    string TemplateSha256, string SkillFlowCanonicalSha256, string WorkpieceFrameId,
    IReadOnlyList<string> ApprovedPerceptionModelHashes, SkillPoseEnvelopeDto Envelope);

public sealed record SkillTemplateEnvelopeVerifyDto(
    bool NominalChecked, bool AllClear, uint CornersChecked, int FailedCornerIndex,
    string DiagnosticCode, string Detail);

public sealed record SkillTemplateStateDto(
    IReadOnlyList<SkillTemplateRecordDto> Templates, bool BeadRejectLatched,
    string BeadRejectReason, ulong TotalCycles, ulong AutonomousPasses,
    SkillTemplateContextPinDto ContextPin);

public sealed record AutonomyPoseDelta6DDto(
    double DxMm, double DyMm, double DzMm, double DrollDeg, double DpitchDeg, double DyawDeg);

public sealed record AutonomyCycleReportDto(
    string Status, string TemplateId, string TemplateSha256, string InterventionCode, string Detail,
    IReadOnlyList<string> Gates, AutonomyPoseDelta6DDto MeasuredPoseDelta,
    double AppliedWireFeedTrim, double AppliedVoltageTrim, double AppliedTravelSpeedTrim,
    bool TrimClamped, bool MotionStarted, bool ArcCutSafe, bool BeadRejectLatched,
    uint PerceptionAttempts, uint ReworkPassesUsed, ushort ShieldViolationCode,
    ulong AuditTsNs, double LogbookAuditUs);

public sealed record AutonomyCycleCallResultDto(
    bool Ok, string ErrorCode, string Detail, AutonomyCycleReportDto? Report,
    ulong AutonomousPasses, ulong TotalCycles);

public static class BoundedAutonomyCodec
{
    private static bool TryBool(JsonObject o, string k, out bool v)
    { v = false; return o[k] is JsonValue jv && jv.TryGetValue(out v); }
    private static bool TryStr(JsonObject o, string k, out string v)
    { v = ""; return o[k] is JsonValue jv && jv.TryGetValue(out string? s) && s is not null && (v = s) is not null; }
    private static bool TryFin(JsonObject o, string k, out double v)
    {
        v = 0;
        if (o[k] is not JsonValue jv) return false;
        if (jv.TryGetValue(out double d)) { v = d; return double.IsFinite(v); }
        if (jv.TryGetValue(out float f)) { v = f; return double.IsFinite(v); }
        if (jv.TryGetValue(out decimal m)) { v = (double)m; return double.IsFinite(v); }
        if (jv.TryGetValue(out long l)) { v = l; return true; }
        if (jv.TryGetValue(out int i)) { v = i; return true; }
        if (jv.TryGetValue(out short s)) { v = s; return true; }
        if (jv.TryGetValue(out sbyte sb)) { v = sb; return true; }
        if (jv.TryGetValue(out ulong u)) { v = u; return true; }
        if (jv.TryGetValue(out uint ui)) { v = ui; return true; }
        if (jv.TryGetValue(out ushort us)) { v = us; return true; }
        if (jv.TryGetValue(out byte b)) { v = b; return true; }
        return false;
    }
    internal static bool TryU64(JsonObject o, string k, out ulong v)
    {
        v = 0;
        if (o[k] is not JsonValue jv) return false;
        if (jv.TryGetValue(out ulong u)) { v = u; return true; }
        if (jv.TryGetValue(out uint ui)) { v = ui; return true; }
        if (jv.TryGetValue(out ushort us)) { v = us; return true; }
        if (jv.TryGetValue(out byte b)) { v = b; return true; }
        if (jv.TryGetValue(out long l) && l >= 0) { v = (ulong)l; return true; }
        if (jv.TryGetValue(out int i) && i >= 0) { v = (ulong)i; return true; }
        if (jv.TryGetValue(out short s) && s >= 0) { v = (ulong)s; return true; }
        if (jv.TryGetValue(out sbyte sb) && sb >= 0) { v = (ulong)sb; return true; }
        return false;
    }
    private static bool TryI64(JsonObject o, string k, out long v)
    {
        v = 0;
        if (o[k] is not JsonValue jv) return false;
        if (jv.TryGetValue(out long l)) { v = l; return true; }
        if (jv.TryGetValue(out int i)) { v = i; return true; }
        if (jv.TryGetValue(out short s)) { v = s; return true; }
        if (jv.TryGetValue(out sbyte sb)) { v = sb; return true; }
        if (jv.TryGetValue(out ulong u) && u <= long.MaxValue) { v = (long)u; return true; }
        if (jv.TryGetValue(out uint ui)) { v = ui; return true; }
        if (jv.TryGetValue(out ushort us)) { v = us; return true; }
        if (jv.TryGetValue(out byte b)) { v = b; return true; }
        return false;
    }
    private static bool TryI32(JsonObject o, string k, out int v)
    {
        v = 0;
        if (o[k] is not JsonValue jv) return false;
        if (jv.TryGetValue(out int i)) { v = i; return true; }
        if (jv.TryGetValue(out short s)) { v = s; return true; }
        if (jv.TryGetValue(out sbyte sb)) { v = sb; return true; }
        if (jv.TryGetValue(out ushort us)) { v = us; return true; }
        if (jv.TryGetValue(out byte b)) { v = b; return true; }
        if (jv.TryGetValue(out long l) && l is >= int.MinValue and <= int.MaxValue) { v = (int)l; return true; }
        if (jv.TryGetValue(out uint ui) && ui <= int.MaxValue) { v = (int)ui; return true; }
        if (jv.TryGetValue(out ulong u) && u <= int.MaxValue) { v = (int)u; return true; }
        return false;
    }

    public static CanaryShadowModeDto? TryReadCanaryShadowMode(JsonObject? p)
    {
        if (p is null) return null;
        bool hasEn = TryBool(p, "enabled", out bool en1), hasSc = TryBool(p, "shadow_canary_enabled", out bool en2);
        if ((!hasEn && !hasSc) || (hasEn && hasSc && en1 != en2)) return null;
        bool en = hasEn ? en1 : en2;
        if (!TryU64(p, "budget_ms", out ulong bm) || bm < 10UL || bm > 450UL || !TryBool(p, "has_canary", out bool hc)) return null;
        return new CanaryShadowModeDto(en, (uint)bm, hc);
    }

    public static SkillPoseEnvelopeDto? TryReadEnvelope(JsonObject? e)
    {
        if (e is null || !TryFin(e, "dx_max_mm", out double dx) || !TryFin(e, "dy_max_mm", out double dy) ||
            !TryFin(e, "dz_max_mm", out double dz) || !TryFin(e, "droll_max_deg", out double dr) ||
            !TryFin(e, "dpitch_max_deg", out double dp) || !TryFin(e, "dyaw_max_deg", out double dw) ||
            dx < 0 || dy < 0 || dz < 0 || dr < 0 || dp < 0 || dw < 0) return null;
        return new SkillPoseEnvelopeDto(dx, dy, dz, dr, dp, dw);
    }

    private static bool AllJsonElementNumbersFinite(System.Text.Json.JsonElement el, int depth)
    {
        if (depth > 32) return false;
        switch (el.ValueKind)
        {
            case System.Text.Json.JsonValueKind.Object:
                foreach (var prop in el.EnumerateObject()) if (!AllJsonElementNumbersFinite(prop.Value, depth + 1)) return false;
                return true;
            case System.Text.Json.JsonValueKind.Array:
                foreach (var item in el.EnumerateArray()) if (!AllJsonElementNumbersFinite(item, depth + 1)) return false;
                return true;
            case System.Text.Json.JsonValueKind.Number:
                return el.TryGetDouble(out double ed) && double.IsFinite(ed);
            default:
                return true;
        }
    }

    internal static bool AllNumbersFinite(JsonNode? node, int depth = 0)
    {
        if (depth > 32) return false;
        if (node is null) return true;
        if (node is JsonObject obj)
        {
            foreach (var kv in obj) if (!AllNumbersFinite(kv.Value, depth + 1)) return false;
            return true;
        }
        if (node is JsonArray arr)
        {
            foreach (var item in arr) if (!AllNumbersFinite(item, depth + 1)) return false;
            return true;
        }
        if (node is JsonValue jv)
        {
            if (jv.TryGetValue(out double d)) return double.IsFinite(d);
            if (jv.TryGetValue(out float f)) return float.IsFinite(f);
            if (jv.TryGetValue(out Half h)) return Half.IsFinite(h);
            if (jv.TryGetValue(out System.Text.Json.JsonElement el))
                return AllJsonElementNumbersFinite(el, depth + 1);
            return jv.TryGetValue(out string? _) || jv.TryGetValue(out bool _) || jv.TryGetValue(out decimal _) ||
                   jv.TryGetValue(out long _) || jv.TryGetValue(out ulong _) || jv.TryGetValue(out int _) ||
                   jv.TryGetValue(out uint _) || jv.TryGetValue(out short _) || jv.TryGetValue(out ushort _) ||
                   jv.TryGetValue(out sbyte _) || jv.TryGetValue(out byte _);
        }
        return false;
    }

    public static SkillTemplateContextPinDto? TryReadContextPin(JsonObject? p)
    {
        if (p is null || !TryStr(p, "robot_model_id", out var rm) || string.IsNullOrEmpty(rm) ||
            !TryStr(p, "tcp_id", out var tid) || string.IsNullOrEmpty(tid) ||
            !TryU64(p, "tcp_revision", out ulong trev) || trev == 0UL ||
            !TryStr(p, "workpiece_frame_id", out var wpf) || string.IsNullOrEmpty(wpf) ||
            !TryU64(p, "workpiece_frame_revision", out ulong wrev) || wrev == 0UL ||
            !TryStr(p, "sensor_calibration_id", out var sid) || string.IsNullOrEmpty(sid) ||
            !TryU64(p, "sensor_calib_revision", out ulong srev) || srev == 0UL ||
            !TryU64(p, "workspace_zones_revision", out ulong zrev) || zrev == 0UL ||
            !TryStr(p, "payload_id", out var pid) || string.IsNullOrEmpty(pid) ||
            !TryU64(p, "payload_revision", out ulong prev) || prev == 0UL ||
            !TryBool(p, "payload_verified", out bool pver) || !TryStr(p, "active_perception_model_sha256", out var sha) ||
            (!string.IsNullOrEmpty(sha) && !DataFlywheelFormatter.IsValidSha256(sha)))
            return null;
        return new SkillTemplateContextPinDto(rm, tid, trev, wpf, wrev, sid, srev, zrev, pid, prev, pver, sha);
    }

    public static SkillTemplateRecordDto? TryReadSkillTemplateRecord(JsonObject? t)
    {
        if (t is null || !TryStr(t, "schema", out var sch) || sch != "skill-template/1.0" ||
            !TryStr(t, "template_id", out var tid) || string.IsNullOrEmpty(tid) ||
            !TryStr(t, "status", out var st) || st is not ("DRAFT_PROPOSAL" or "VERIFIED_OFFLINE" or "APPROVED_FROZEN" or "INVALIDATED_DRIFT") ||
            !TryU64(t, "saved_revision", out ulong srev) || srev == 0UL || !TryI64(t, "approved_ts_ms", out long ats) || ats < 0L ||
            (st == "APPROVED_FROZEN" && ats == 0L) ||
            (st is "DRAFT_PROPOSAL" or "VERIFIED_OFFLINE" && ats != 0L) ||
            !TryStr(t, "template_sha256", out var tsha) || !TryStr(t, "skill_flow_canonical_sha256", out var sfsha) ||
            !DataFlywheelFormatter.IsValidSha256(sfsha) ||
            (st == "APPROVED_FROZEN" ? !DataFlywheelFormatter.IsValidSha256(tsha)
                : (st is "DRAFT_PROPOSAL" or "VERIFIED_OFFLINE" ? !string.IsNullOrEmpty(tsha) : (!string.IsNullOrEmpty(tsha) && !DataFlywheelFormatter.IsValidSha256(tsha)))) ||
            !TryStr(t, "workpiece_frame_id", out var wpf) || string.IsNullOrEmpty(wpf) || t["approved_perception_model_hashes"] is not JsonArray harr ||
            harr.Count is < 1 or > 16 ||
            TryReadEnvelope(t["allowed_pose_envelope"] as JsonObject) is not { } env) return null;
        var hashes = new List<string>(harr.Count);
        foreach (var n in harr)
        {
            if (n is not JsonValue jv || !jv.TryGetValue(out string? hs) || hs is null || !DataFlywheelFormatter.IsValidSha256(hs)) return null;
            hashes.Add(hs);
        }
        return new SkillTemplateRecordDto(sch, tid, st, srev, ats, tsha, sfsha, wpf, hashes, env);
    }

    public static SkillTemplateEnvelopeVerifyDto? TryReadEnvelopeVerify(JsonObject? v)
    {
        if (v is null || !TryBool(v, "nominal_checked", out bool nc) || !TryBool(v, "all_clear", out bool ac) ||
            !TryU64(v, "corners_checked", out ulong cc) || cc > 64UL ||
            !TryI32(v, "failed_corner_index", out int fci) || fci is < -1 or > 63 ||
            (ac && (!nc || cc != 64UL || fci != -1)) ||
            !TryStr(v, "diagnostic_code", out var dc) || !TryStr(v, "detail", out var det)) return null;
        return new SkillTemplateEnvelopeVerifyDto(nc, ac, (uint)cc, fci, dc, det);
    }

    public static SkillTemplateStateDto? TryReadSkillTemplateState(JsonObject? p)
    {
        if (p is null || p["templates"] is not JsonArray tarr || !TryBool(p, "bead_reject_latched", out bool lat) ||
            !TryStr(p, "bead_reject_reason", out var br) || !TryU64(p, "total_cycles", out ulong tc) ||
            !TryU64(p, "autonomous_passes", out ulong ap) || TryReadContextPin(p["context_pin"] as JsonObject) is not { } pin)
            return null;
        var list = new List<SkillTemplateRecordDto>(tarr.Count);
        foreach (var n in tarr)
        {
            if (TryReadSkillTemplateRecord(n as JsonObject) is not { } rec) return null;
            list.Add(rec);
        }
        return new SkillTemplateStateDto(list, lat, br, tc, ap, pin);
    }

    private static bool IsValidCycleStatus(string s) => s is
        "OK" or "MODE_FORBIDDEN" or "TEMPLATE_CONTEXT_DRIFT" or "POSE_OUTSIDE_APPROVED_ENVELOPE" or
        "PERCEPTION_QUALITY_OR_TIMEOUT" or "TRIM_OR_OFFSET_EXCEEDED" or "LIVE_PREFLIGHT_BLOCKED" or
        "BEAD_REJECT_LATCHED_T1_REQUIRED" or "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED" or
        "EXECUTION_BUDGET_EXCEEDED" or "SAFETY_SHIELD_VETO" or "HUMAN_APPROVAL_REQUIRED" or "INVALID_ARGUMENT" or "LOG_ERROR";

    public static AutonomyCycleReportDto? TryReadAutonomyCycleReport(JsonObject? r)
    {
        if (r is null || !TryStr(r, "status", out var st) || !IsValidCycleStatus(st) || !TryStr(r, "template_id", out var tid) ||
            !TryStr(r, "template_sha256", out var tsha) ||
            (st == "OK" ? !DataFlywheelFormatter.IsValidSha256(tsha) : (!string.IsNullOrEmpty(tsha) && !DataFlywheelFormatter.IsValidSha256(tsha))) ||
            !TryStr(r, "intervention_code", out var ic) ||
            !TryStr(r, "detail", out var det) || r["gates"] is not JsonArray garr || garr.Count != 8 ||
            r["measured_pose_delta"] is not JsonObject dp ||
            !TryFin(dp, "dx_mm", out double dx) || !TryFin(dp, "dy_mm", out double dy) || !TryFin(dp, "dz_mm", out double dz) ||
            !TryFin(dp, "droll_deg", out double dr) || !TryFin(dp, "dpitch_deg", out double dpt) || !TryFin(dp, "dyaw_deg", out double dw) ||
            !TryFin(r, "applied_wire_feed_trim", out double wf) || !TryFin(r, "applied_voltage_trim", out double vt) ||
            !TryFin(r, "applied_travel_speed_trim", out double ts) ||
            Math.Abs(wf) > 0.20 + 1e-9 || Math.Abs(vt) > 0.20 + 1e-9 || Math.Abs(ts) > 0.20 + 1e-9 ||
            !TryBool(r, "trim_clamped", out bool tcl) ||
            !TryBool(r, "motion_started", out bool ms) || !TryBool(r, "arc_cut_safe", out bool acs) ||
            !TryBool(r, "bead_reject_latched", out bool brl) || !TryU64(r, "perception_attempts", out ulong pa) || pa > uint.MaxValue ||
            !TryU64(r, "rework_passes_used", out ulong rw) || rw > 1UL || !TryU64(r, "shield_violation_code", out ulong svc) || svc > ushort.MaxValue ||
            !TryU64(r, "audit_ts_ns", out ulong ats) || !TryFin(r, "logbook_audit_us", out double laus) || laus < 0.0) return null;
        var gates = new List<string>(8);
        foreach (var g in garr)
        {
            if (g is not JsonValue gv || !gv.TryGetValue(out string? gs) || gs is not ("NOT_EVALUATED" or "PASS" or "FAIL")) return null;
            gates.Add(gs);
        }
        if (st == "OK" && (string.IsNullOrEmpty(tid) || brl || ats == 0UL || gates.Any(g => g != "PASS"))) return null;
        return new AutonomyCycleReportDto(st, tid, tsha, ic, det, gates, new AutonomyPoseDelta6DDto(dx, dy, dz, dr, dpt, dw),
            wf, vt, ts, tcl, ms, acs, brl, (uint)pa, (uint)rw, (ushort)svc, ats, laus);
    }

    public static string FormatAutonomySummary(AutonomyCycleReportDto? rep)
    {
        if (rep is null) return "AUTONOMY: UNKNOWN";
        return string.Create(CultureInfo.InvariantCulture,
            $"AUTONOMY: {rep.Status} | dXYZ=({rep.MeasuredPoseDelta.DxMm:F1},{rep.MeasuredPoseDelta.DyMm:F1},{rep.MeasuredPoseDelta.DzMm:F1}) mm | dRPY=({rep.MeasuredPoseDelta.DrollDeg:F1},{rep.MeasuredPoseDelta.DpitchDeg:F1},{rep.MeasuredPoseDelta.DyawDeg:F1}) deg");
    }
}

public sealed partial class ZmtpIpcV11Client
{
    public ModelRegistryStateDto? GetModelRegistry()
        => SendAndParse("GET_MODEL_REGISTRY", "MODEL_REGISTRY", null, IpcCodec.TryReadModelRegistry);

    public ModelRegistryStateDto? RegisterCanaryModel(
        bool operatorConfirmed, string modelId, string modelVersion, string manifestSha256,
        string validationReportSha256, bool safetyRegressionPassed, double holdoutRmsMm,
        double holdoutInterventionRate, JsonObject? paramsObj = null)
    {
        if (!operatorConfirmed || string.IsNullOrWhiteSpace(modelId) || string.IsNullOrWhiteSpace(modelVersion) ||
            !DataFlywheelFormatter.IsValidSha256(manifestSha256) || !DataFlywheelFormatter.IsValidSha256(validationReportSha256) ||
            !double.IsFinite(holdoutRmsMm) || holdoutRmsMm < 0.0 || !double.IsFinite(holdoutInterventionRate) ||
            holdoutInterventionRate is < 0.0 or > 1.0) return null;
        var pl = new JsonObject
        {
            ["operator_confirmed"] = true, ["model_id"] = modelId, ["model_version"] = modelVersion,
            ["manifest_sha256"] = manifestSha256, ["validation_report_sha256"] = validationReportSha256,
            ["safety_regression_passed"] = safetyRegressionPassed, ["holdout_rms_mm"] = holdoutRmsMm,
            ["holdout_intervention_rate"] = holdoutInterventionRate
        };
        if (paramsObj is not null)
        {
            if (!BoundedAutonomyCodec.AllNumbersFinite(paramsObj)) return null;
            pl["params"] = paramsObj.DeepClone();
        }
        return SendAndParse("REGISTER_CANARY_MODEL", "CANARY_MODEL_REGISTERED", pl, IpcCodec.TryReadModelRegistry);
    }

    public CanaryShadowModeDto? SetCanaryShadowMode(bool enabled, uint budgetMs = 120)
        => budgetMs is < 10 or > 450 ? null
            : SendAndParse("SET_CANARY_SHADOW_MODE", "CANARY_SHADOW_MODE_UPDATED",
                new JsonObject { ["enabled"] = enabled, ["budget_ms"] = budgetMs }, BoundedAutonomyCodec.TryReadCanaryShadowMode);

    public ModelRegistryStateDto? PromoteCanaryModel(bool operatorConfirmed, double maxHoldoutRmsMm = 0.5, double maxInterventionRate = 0.20)
        => !operatorConfirmed || !double.IsFinite(maxHoldoutRmsMm) || maxHoldoutRmsMm <= 0.0 ||
           !double.IsFinite(maxInterventionRate) || maxInterventionRate is < 0.0 or > 1.0 ? null
            : SendAndParse("PROMOTE_CANARY_MODEL", "MODEL_PROMOTED",
                new JsonObject { ["operator_confirmed"] = true, ["max_holdout_rms_mm"] = maxHoldoutRmsMm, ["max_intervention_rate"] = maxInterventionRate },
                IpcCodec.TryReadModelRegistry);

    public ModelRegistryStateDto? RollbackModel(bool operatorConfirmed)
        => !operatorConfirmed ? null
            : SendAndParse("ROLLBACK_MODEL", "MODEL_ROLLED_BACK", new JsonObject { ["operator_confirmed"] = true }, IpcCodec.TryReadModelRegistry);

    public SkillTemplateRecordDto? RegisterSkillTemplate(
        string templateId, string skillFlowJson, string workpieceFrameId,
        SkillPoseEnvelopeDto? envelope = null, IReadOnlyList<string>? approvedModelHashes = null, JsonObject? autonomyLimits = null)
    {
        if (string.IsNullOrWhiteSpace(templateId) || string.IsNullOrWhiteSpace(skillFlowJson) || string.IsNullOrWhiteSpace(workpieceFrameId))
            return null;
        var pl = new JsonObject { ["template_id"] = templateId, ["skill_flow_json"] = skillFlowJson, ["workpiece_frame_id"] = workpieceFrameId };
        if (envelope is not null)
        {
            if (!double.IsFinite(envelope.DxMaxMm) || envelope.DxMaxMm < 0 || !double.IsFinite(envelope.DyMaxMm) || envelope.DyMaxMm < 0 ||
                !double.IsFinite(envelope.DzMaxMm) || envelope.DzMaxMm < 0 || !double.IsFinite(envelope.DrollMaxDeg) || envelope.DrollMaxDeg < 0 ||
                !double.IsFinite(envelope.DpitchMaxDeg) || envelope.DpitchMaxDeg < 0 || !double.IsFinite(envelope.DyawMaxDeg) || envelope.DyawMaxDeg < 0)
                return null;
            pl["allowed_pose_envelope"] = new JsonObject
            {
                ["dx_max_mm"] = envelope.DxMaxMm, ["dy_max_mm"] = envelope.DyMaxMm, ["dz_max_mm"] = envelope.DzMaxMm,
                ["droll_max_deg"] = envelope.DrollMaxDeg, ["dpitch_max_deg"] = envelope.DpitchMaxDeg, ["dyaw_max_deg"] = envelope.DyawMaxDeg
            };
        }
        if (approvedModelHashes is not null)
        {
            var arr = new JsonArray();
            foreach (var h in approvedModelHashes)
            {
                if (!DataFlywheelFormatter.IsValidSha256(h)) return null;
                arr.Add(h);
            }
            pl["approved_perception_model_hashes"] = arr;
        }
        if (autonomyLimits is not null)
        {
            if (!BoundedAutonomyCodec.AllNumbersFinite(autonomyLimits)) return null;
            pl["autonomy_limits"] = autonomyLimits.DeepClone();
        }
        return SendAndParse("REGISTER_SKILL_TEMPLATE", "SKILL_TEMPLATE_REGISTERED", pl,
            p => BoundedAutonomyCodec.TryReadSkillTemplateRecord(p?["template"] as JsonObject));
    }

    public (bool Ok, SkillTemplateEnvelopeVerifyDto? Verification, string ErrorCode, string Detail) VerifySkillTemplateEnvelope(string templateId, int timeoutMs = 10000)
    {
        if (string.IsNullOrWhiteSpace(templateId) || timeoutMs <= 0) return (false, null, "INVALID_PAYLOAD", "invalid_template_id_or_timeout");
        var env = SendRaw("VERIFY_SKILL_TEMPLATE_ENVELOPE", new JsonObject { ["template_id"] = templateId }, timeoutMs);
        var ver = BoundedAutonomyCodec.TryReadEnvelopeVerify(env.Payload["verification"] as JsonObject);
        return (env.Type == "SKILL_TEMPLATE_ENVELOPE_VERIFIED" && env.IsOk && ver is { AllClear: true }, ver, env.ErrorCode,
            env.Payload["detail"] is JsonValue dv && dv.TryGetValue(out string? ds) && ds is not null ? ds : "");
    }

    public SkillTemplateRecordDto? FreezeSkillTemplate(string templateId, bool preview3dConfirmed, bool operatorFreezeConfirmed, int timeoutMs = 10000)
    {
        if (string.IsNullOrWhiteSpace(templateId) || !preview3dConfirmed || !operatorFreezeConfirmed || timeoutMs <= 0) return null;
        var env = SendRaw("FREEZE_SKILL_TEMPLATE", new JsonObject
        {
            ["template_id"] = templateId, ["preview_3d_confirmed"] = true, ["operator_freeze_confirmed"] = true
        }, timeoutMs);
        return (env.Type == "SKILL_TEMPLATE_FROZEN" && env.IsOk)
            ? BoundedAutonomyCodec.TryReadSkillTemplateRecord(env.Payload["template"] as JsonObject) : null;
    }

    public SkillTemplateStateDto? GetSkillTemplateState(string? templateId = null, string? workpieceFrameId = null)
    {
        var pl = new JsonObject();
        if (!string.IsNullOrWhiteSpace(templateId)) pl["template_id"] = templateId;
        if (!string.IsNullOrWhiteSpace(workpieceFrameId)) pl["workpiece_frame_id"] = workpieceFrameId;
        return SendAndParse("GET_SKILL_TEMPLATE_STATE", "SKILL_TEMPLATE_STATE", pl, BoundedAutonomyCodec.TryReadSkillTemplateState);
    }

    private static bool IsValidBeadPreset(string? s)
        => s is "iso5817_pass" or "underfill_rework" or "undercut_reject" or "cold_lap_reject";

    public AutonomyCycleCallResultDto RunApprovedSkillAutonomous(
        string templateId, double[]? syntheticOffsetXyzMm = null, double[]? syntheticOffsetRpyDeg = null,
        JsonObject? trimRequest = null, ulong maxCycleTicks = 25000,
        int timeoutMs = 20000, string? beadQaPreset = null, IReadOnlyList<string>? beadQaPresets = null)
    {
        if (string.IsNullOrWhiteSpace(templateId) || timeoutMs <= 0)
            return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "invalid_template_id_or_timeout", null, 0, 0);
        var pl = new JsonObject { ["template_id"] = templateId, ["max_cycle_ticks"] = maxCycleTicks };
        if (syntheticOffsetXyzMm is not null)
        {
            if (syntheticOffsetXyzMm.Length != 3 || !syntheticOffsetXyzMm.All(double.IsFinite))
                return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "invalid_synthetic_offset_xyz", null, 0, 0);
            pl["synthetic_offset_xyz_mm"] = new JsonArray(syntheticOffsetXyzMm[0], syntheticOffsetXyzMm[1], syntheticOffsetXyzMm[2]);
        }
        if (syntheticOffsetRpyDeg is not null)
        {
            if (syntheticOffsetRpyDeg.Length != 3 || !syntheticOffsetRpyDeg.All(double.IsFinite))
                return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "invalid_synthetic_offset_rpy", null, 0, 0);
            pl["synthetic_offset_rpy_deg"] = new JsonArray(syntheticOffsetRpyDeg[0], syntheticOffsetRpyDeg[1], syntheticOffsetRpyDeg[2]);
        }
        if (trimRequest is not null)
        {
            if (!BoundedAutonomyCodec.AllNumbersFinite(trimRequest))
                return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "non_finite_trim_request", null, 0, 0);
            pl["trim_request"] = trimRequest.DeepClone();
        }
        if (beadQaPreset is not null && beadQaPresets is not null)
            return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "conflicting_bead_qa_preset_fields", null, 0, 0);
        if (beadQaPreset is not null)
        {
            if (!IsValidBeadPreset(beadQaPreset))
                return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "invalid_bead_qa_preset", null, 0, 0);
            pl["bead_qa_preset"] = beadQaPreset;
        }
        if (beadQaPresets is not null)
        {
            if (beadQaPresets.Count is < 1 or > 2)
                return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "invalid_bead_qa_presets", null, 0, 0);
            var pa = new JsonArray();
            foreach (var pr in beadQaPresets)
            {
                if (!IsValidBeadPreset(pr))
                    return new AutonomyCycleCallResultDto(false, "INVALID_PAYLOAD", "invalid_bead_qa_preset", null, 0, 0);
                pa.Add(pr);
            }
            pl["bead_qa_presets"] = pa;
        }
        var env = SendRaw("RUN_APPROVED_SKILL_AUTONOMOUS", pl, timeoutMs);
        var rep = BoundedAutonomyCodec.TryReadAutonomyCycleReport(env.Payload["autonomy_report"] as JsonObject);
        string det = env.Payload["detail"] is JsonValue dv && dv.TryGetValue(out string? ds) && ds is not null ? ds : "";
        if (env.Type == "APPROVED_SKILL_AUTONOMOUS_RESULT" && env.IsOk)
        {
            if (rep is null || !BoundedAutonomyCodec.TryU64(env.Payload, "autonomous_passes", out ulong apv) ||
                !BoundedAutonomyCodec.TryU64(env.Payload, "total_cycles", out ulong tcv))
                return new AutonomyCycleCallResultDto(false, "INVALID_RESPONSE", "invalid_autonomy_result_payload", rep, 0, 0);
            return new AutonomyCycleCallResultDto(true, env.ErrorCode, det, rep, apv, tcv);
        }
        ulong apErr = BoundedAutonomyCodec.TryU64(env.Payload, "autonomous_passes", out ulong aev) ? aev : 0UL;
        ulong tcErr = BoundedAutonomyCodec.TryU64(env.Payload, "total_cycles", out ulong tev) ? tev : 0UL;
        return new AutonomyCycleCallResultDto(false, env.ErrorCode, det, rep, apErr, tcErr);
    }

    public bool AckAutonomyBeadReject(bool visualInspectionConfirmed, bool operatorResetConfirmed)
        => visualInspectionConfirmed && operatorResetConfirmed &&
           SendRaw("ACK_AUTONOMY_BEAD_REJECT", new JsonObject { ["visual_inspection_confirmed"] = true, ["operator_reset_confirmed"] = true }) is
           { Type: "AUTONOMY_BEAD_REJECT_ACKED", IsOk: true };
}
