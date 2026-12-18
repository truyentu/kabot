using System.Globalization;
using System.Text.Json;

namespace RobotController.UI.Hmi.ExternalCalibration;

public enum ExternalCalibVariant
{
    FixedAndWorkpiece,
    ExternalKinematics,
    LinearUnit,
    DirectionAndPolicy
}

public enum FixedSubMode
{
    FixedTcp,
    FixedNumeric,
    WorkpieceDirect,
    WorkpieceIndirect
}

public enum ExternalSubMode
{
    Root4Pin,
    Offset3Pt,
    ExternalTool,
    ExternalToolNumeric
}

public enum LinearSubMode
{
    Rail3Touch,
    RailNumeric
}

public enum ExternalCalibEditState
{
    Draft,
    Validated,
    Requested,
    Accepted,
    Complete,
    Rejected,
    Unknown
}

public sealed record ExternalValidationError(string Field, string Message);

public sealed record ExternalChoiceOption(string Code, string Label)
{
    public override string ToString() => Label;
}

public sealed record CaptureStepRowItem(
    int Index,
    string StepTitle,
    string StatusBadge,
    string SummaryText,
    bool IsCaptured,
    bool IsNext);

public sealed record ToolDirectionScopeRow(
    string MotionCategory,
    string ActiveDirection,
    string SimStatus);

public sealed record FixedToolRecordSnapshot(
    string Id,
    int Slot,
    string Name,
    string ParentFrame,
    double[] Pose,
    bool XyzKnown,
    bool AbcKnown,
    string AbcMode,
    string Provenance,
    string Revision);

public sealed record CarriedWorkpieceRecordSnapshot(
    string Id,
    int Slot,
    string Name,
    string ParentFrame,
    double[] Pose,
    bool XyzKnown,
    bool AbcKnown,
    string Method,
    string Provenance,
    string FixedToolId,
    string FixedToolRevision,
    bool FixedToolValid,
    double? RmsMm,
    double? MaxErrorMm,
    string Revision);

public sealed record ExternalToolRecordSnapshot(
    string Id,
    int Slot,
    string Name,
    string ParentFrame,
    string UnitId,
    double[] Pose,
    bool XyzKnown,
    bool AbcKnown,
    string AbcMode,
    string Provenance,
    string RootRevision,
    bool RootValid,
    string Revision);

public sealed record PinConfigSnapshot(
    string UnitId,
    string Sysvar,
    string ParentFrame,
    double[] PinMm,
    string Provenance,
    string Revision);

public sealed record LinearUnitSnapshot(
    string UnitId,
    string Name,
    string Sysvar,
    string ParentFrame,
    int RailSign,
    double[] PoseTfla3,
    bool XyzKnown,
    bool AbcKnown,
    string Provenance,
    double? RmsMm,
    double? MaxErrorMm,
    bool RollObservable,
    bool DriftJogSupported,
    string Base0Status,
    string Revision);

public sealed record StationUnitFrameSnapshot(
    string UnitId,
    double[]? RootPose,
    string RootRevision,
    string RootProvenance,
    double[]? OffsetPose,
    bool OffsetValid);

public sealed record ExternalSampleSnapshot(
    string Id,
    string Frame,
    double[] Pose,
    double[] ExtAxes,
    double RailPosMm,
    string Source);

public sealed record ExternalSolveResultSnapshot(
    string Method,
    bool Valid,
    bool QualityPass,
    string Quality,
    string Error,
    string AbcMode,
    double[]? Pose,
    double? RmsMm,
    double? MaxErrorMm,
    double? MinDistanceMm,
    double? AngleDeg,
    string ResultToken);

public sealed record ExternalSessionSnapshot(
    string Token,
    string Method,
    string Id,
    string UnitId,
    string FixedToolId,
    string RefToolId,
    int RailSign,
    bool Valid,
    int Required,
    bool AlignmentAck,
    IReadOnlyList<ExternalSampleSnapshot> Samples,
    ExternalSampleSnapshot? CurrentSample,
    ExternalSolveResultSnapshot? Result);

public sealed record ExternalCalibrationSnapshot(
    string Adapter,
    bool Initialized,
    string Error,
    long Version,
    string Revision,
    string PolicyRevision,
    double MinToolDistanceMm,
    double MinBaseDistanceMm,
    double MinAngleDeg,
    double MaxErrorMm,
    IReadOnlyList<FixedToolRecordSnapshot> FixedTools,
    IReadOnlyList<CarriedWorkpieceRecordSnapshot> CarriedWorkpieces,
    IReadOnlyList<ExternalToolRecordSnapshot> ExternalTools,
    IReadOnlyDictionary<string, PinConfigSnapshot> PinConfigs,
    LinearUnitSnapshot LinearUnit,
    string ToolDirection,
    bool ToolDirectionMutable,
    bool IpoModeTcpSupported,
    bool ExternalJogSupported,
    bool Base0AutoRewriteSupported,
    string StationSavedRevision,
    string StationAppliedRevision,
    IReadOnlyDictionary<string, StationUnitFrameSnapshot> StationFrames,
    IReadOnlyList<ExternalChoiceOption> WristTools,
    ExternalSessionSnapshot? Session)
{
    public static ExternalCalibrationSnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("external_calibration", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var rev = root.GetProperty("revision").GetString() ?? "";
            if (rev.Length != 64 || !rev.All(Uri.IsHexDigit)) return null;

            static double[] ReadArray(JsonElement el, int expected)
            {
                if (el.ValueKind != JsonValueKind.Array || el.GetArrayLength() != expected)
                    return new double[expected];
                var res = new double[expected];
                int i = 0;
                foreach (var v in el.EnumerateArray())
                    res[i++] = v.ValueKind == JsonValueKind.Number && v.TryGetDouble(out var d) && double.IsFinite(d) ? d : 0.0;
                return res;
            }

            static double? OptDouble(JsonElement obj, string prop) =>
                obj.TryGetProperty(prop, out var el) && el.ValueKind == JsonValueKind.Number && el.TryGetDouble(out var d) && double.IsFinite(d)
                    ? d
                    : null;

            var fixedTools = new List<FixedToolRecordSnapshot>();
            foreach (var ft in root.GetProperty("fixed_tools").EnumerateArray())
            {
                fixedTools.Add(new FixedToolRecordSnapshot(
                    ft.GetProperty("id").GetString() ?? "",
                    ft.GetProperty("slot").GetInt32(),
                    ft.GetProperty("name").GetString() ?? "",
                    ft.GetProperty("parent_frame").GetString() ?? "WORLD",
                    ReadArray(ft.GetProperty("pose"), 6),
                    ft.GetProperty("xyz_known").GetBoolean(),
                    ft.GetProperty("abc_known").GetBoolean(),
                    ft.GetProperty("abc_mode").GetString() ?? "",
                    ft.GetProperty("provenance").GetString() ?? "",
                    ft.GetProperty("revision").GetString() ?? ""));
            }

            var workpieces = new List<CarriedWorkpieceRecordSnapshot>();
            foreach (var wp in root.GetProperty("carried_workpieces").EnumerateArray())
            {
                workpieces.Add(new CarriedWorkpieceRecordSnapshot(
                    wp.GetProperty("id").GetString() ?? "",
                    wp.GetProperty("slot").GetInt32(),
                    wp.GetProperty("name").GetString() ?? "",
                    wp.GetProperty("parent_frame").GetString() ?? "ROBOT_FLANGE",
                    ReadArray(wp.GetProperty("pose"), 6),
                    wp.GetProperty("xyz_known").GetBoolean(),
                    wp.GetProperty("abc_known").GetBoolean(),
                    wp.GetProperty("method").GetString() ?? "",
                    wp.GetProperty("provenance").GetString() ?? "",
                    wp.GetProperty("fixed_tool_id").GetString() ?? "fixed_tool_1",
                    wp.GetProperty("fixed_tool_revision").GetString() ?? "",
                    wp.GetProperty("fixed_tool_valid").GetBoolean(),
                    OptDouble(wp, "rms_mm"),
                    OptDouble(wp, "max_error_mm"),
                    wp.GetProperty("revision").GetString() ?? ""));
            }

            var extTools = new List<ExternalToolRecordSnapshot>();
            foreach (var et in root.GetProperty("external_tools").EnumerateArray())
            {
                extTools.Add(new ExternalToolRecordSnapshot(
                    et.GetProperty("id").GetString() ?? "",
                    et.GetProperty("slot").GetInt32(),
                    et.GetProperty("name").GetString() ?? "",
                    et.GetProperty("parent_frame").GetString() ?? "EXTERNAL_FLANGE",
                    et.GetProperty("unit_id").GetString() ?? "positioner_d500",
                    ReadArray(et.GetProperty("pose"), 6),
                    et.GetProperty("xyz_known").GetBoolean(),
                    et.GetProperty("abc_known").GetBoolean(),
                    et.GetProperty("abc_mode").GetString() ?? "",
                    et.GetProperty("provenance").GetString() ?? "",
                    et.GetProperty("root_revision").GetString() ?? "",
                    et.GetProperty("root_valid").GetBoolean(),
                    et.GetProperty("revision").GetString() ?? ""));
            }

            var pins = new Dictionary<string, PinConfigSnapshot>(StringComparer.Ordinal);
            foreach (var p in root.GetProperty("pin_configs").EnumerateObject())
            {
                var v = p.Value;
                pins[p.Name] = new PinConfigSnapshot(
                    v.GetProperty("unit_id").GetString() ?? p.Name,
                    v.GetProperty("sysvar").GetString() ?? "$ET1_TPINFL",
                    v.GetProperty("parent_frame").GetString() ?? "EXTERNAL_FLANGE",
                    ReadArray(v.GetProperty("pin_mm"), 3),
                    v.GetProperty("provenance").GetString() ?? "",
                    v.GetProperty("revision").GetString() ?? "");
            }

            var lu = root.GetProperty("linear_unit");
            var linear = new LinearUnitSnapshot(
                lu.GetProperty("unit_id").GetString() ?? "track_custom_1",
                lu.GetProperty("name").GetString() ?? "Linear Track E1",
                lu.GetProperty("sysvar").GetString() ?? "$ET1_TFLA3",
                lu.GetProperty("parent_frame").GetString() ?? "ERSYSROOT",
                lu.GetProperty("rail_sign").GetInt32(),
                ReadArray(lu.GetProperty("pose_tfla3"), 6),
                lu.GetProperty("xyz_known").GetBoolean(),
                lu.GetProperty("abc_known").GetBoolean(),
                lu.GetProperty("provenance").GetString() ?? "",
                OptDouble(lu, "rms_mm"),
                OptDouble(lu, "max_error_mm"),
                lu.GetProperty("roll_observable").GetBoolean(),
                lu.GetProperty("drift_jog_supported").GetBoolean(),
                lu.GetProperty("base0_status").GetString() ?? "LOCKED_R06_NO_REWRITE",
                lu.GetProperty("revision").GetString() ?? "");

            var cap = root.GetProperty("capabilities");
            double minToolDist = 8.0, minBaseDist = 50.0, minAng = 2.5, maxErr = 5.0;
            if (root.TryGetProperty("tolerances", out var tol) && tol.ValueKind == JsonValueKind.Object)
            {
                minToolDist = OptDouble(tol, "min_tool_distance_mm") ?? 8.0;
                minBaseDist = OptDouble(tol, "min_base_distance_mm") ?? 50.0;
                minAng = OptDouble(tol, "min_angle_deg") ?? 2.5;
                maxErr = OptDouble(tol, "max_error_mm") ?? 5.0;
            }

            string stSavedRev = "", stAppliedRev = "";
            var stFrames = new Dictionary<string, StationUnitFrameSnapshot>(StringComparer.Ordinal);
            if (facts.TryGetProperty("station", out var st) && st.ValueKind == JsonValueKind.Object)
            {
                stSavedRev = st.TryGetProperty("saved_revision", out var sr) ? sr.GetString() ?? "" : "";
                stAppliedRev = st.TryGetProperty("applied_revision", out var ar) ? ar.GetString() ?? "" : "";
                if (st.TryGetProperty("saved", out var saved) && saved.ValueKind == JsonValueKind.Object &&
                    saved.TryGetProperty("frames", out var fObj) && fObj.ValueKind == JsonValueKind.Object)
                {
                    foreach (var prop in fObj.EnumerateObject())
                    {
                        var fv = prop.Value;
                        double[]? rPose = fv.TryGetProperty("root", out var rp) && rp.ValueKind == JsonValueKind.Array && rp.GetArrayLength() == 6
                            ? ReadArray(rp, 6)
                            : null;
                        double[]? oPose = fv.TryGetProperty("offset", out var opEl) && opEl.ValueKind == JsonValueKind.Array && opEl.GetArrayLength() == 6
                            ? ReadArray(opEl, 6)
                            : null;
                        stFrames[prop.Name] = new StationUnitFrameSnapshot(
                            prop.Name,
                            rPose,
                            fv.TryGetProperty("root_revision", out var rrev) ? rrev.GetString() ?? "" : "",
                            fv.TryGetProperty("root_provenance", out var rprov) ? rprov.GetString() ?? "UNKNOWN" : "UNKNOWN",
                            oPose,
                            fv.TryGetProperty("offset_valid", out var ov) && ov.ValueKind == JsonValueKind.True);
                    }
                }
            }

            var wristTools = new List<ExternalChoiceOption>();
            if (facts.TryGetProperty("tools", out var toolsEl) && toolsEl.ValueKind == JsonValueKind.Array)
            {
                foreach (var t in toolsEl.EnumerateArray())
                {
                    var tid = t.GetProperty("id").GetString() ?? "";
                    var tnm = t.GetProperty("name").GetString() ?? tid;
                    var known = !t.TryGetProperty("xyz_known", out var xk) || xk.ValueKind == JsonValueKind.True;
                    if (known && tid != "tool_default")
                        wristTools.Add(new ExternalChoiceOption(tid, $"{tnm} ({tid})"));
                }
            }
            if (wristTools.Count == 0)
                wristTools.Add(new ExternalChoiceOption("welding_torch", "MIG Welding Torch (welding_torch)"));

            ExternalSessionSnapshot? sessSnap = null;
            if (root.TryGetProperty("session", out var sEl) && sEl.ValueKind == JsonValueKind.Object)
            {
                static ExternalSampleSnapshot ReadSample(JsonElement smp) => new(
                    smp.TryGetProperty("id", out var sid) ? sid.GetString() ?? "" : "",
                    smp.GetProperty("frame").GetString() ?? "",
                    ReadArray(smp.GetProperty("pose"), 6),
                    smp.TryGetProperty("ext_axes", out var ea) ? ReadArray(ea, 2) : [0.0, 0.0],
                    OptDouble(smp, "rail_pos_mm") ?? 0.0,
                    smp.GetProperty("source").GetString() ?? "LIVE");

                var samples = new List<ExternalSampleSnapshot>();
                if (sEl.TryGetProperty("samples", out var sArr) && sArr.ValueKind == JsonValueKind.Array)
                {
                    foreach (var item in sArr.EnumerateArray()) samples.Add(ReadSample(item));
                }

                ExternalSampleSnapshot? curSample = null;
                if (sEl.TryGetProperty("current_sample", out var cs) && cs.ValueKind == JsonValueKind.Object)
                    curSample = ReadSample(cs);

                ExternalSolveResultSnapshot? solRes = null;
                if (sEl.TryGetProperty("result", out var rEl) && rEl.ValueKind == JsonValueKind.Object)
                {
                    double[]? solPose = rEl.TryGetProperty("pose", out var pEl) && pEl.ValueKind == JsonValueKind.Array && pEl.GetArrayLength() == 6
                        ? ReadArray(pEl, 6)
                        : null;
                    solRes = new ExternalSolveResultSnapshot(
                        rEl.GetProperty("method").GetString() ?? "",
                        rEl.TryGetProperty("valid", out var vld) && vld.ValueKind == JsonValueKind.True,
                        rEl.TryGetProperty("quality_pass", out var qp) && qp.ValueKind == JsonValueKind.True,
                        rEl.GetProperty("quality").GetString() ?? "BAD_POLICY",
                        rEl.TryGetProperty("error", out var er) ? er.GetString() ?? "" : "",
                        rEl.TryGetProperty("abc_mode", out var am) ? am.GetString() ?? "" : "",
                        solPose,
                        OptDouble(rEl, "rms_mm"),
                        OptDouble(rEl, "max_error_mm"),
                        OptDouble(rEl, "min_distance_mm"),
                        OptDouble(rEl, "angle_deg"),
                        rEl.TryGetProperty("result_token", out var rt) ? rt.GetString() ?? "" : "");
                }

                sessSnap = new ExternalSessionSnapshot(
                    sEl.GetProperty("token").GetString() ?? "",
                    sEl.GetProperty("method").GetString() ?? "",
                    sEl.GetProperty("id").GetString() ?? "",
                    sEl.GetProperty("unit_id").GetString() ?? "",
                    sEl.GetProperty("fixed_tool_id").GetString() ?? "",
                    sEl.GetProperty("ref_tool_id").GetString() ?? "",
                    sEl.GetProperty("rail_sign").GetInt32(),
                    sEl.GetProperty("valid").GetBoolean(),
                    sEl.GetProperty("required").GetInt32(),
                    sEl.GetProperty("alignment_ack").GetBoolean(),
                    samples,
                    curSample,
                    solRes);
            }

            return new ExternalCalibrationSnapshot(
                root.TryGetProperty("adapter", out var ad) ? ad.GetString() ?? "CONFIG_SIM" : "CONFIG_SIM",
                root.TryGetProperty("initialized", out var init) && init.GetBoolean(),
                root.TryGetProperty("error", out var err) ? err.GetString() ?? "" : "",
                root.GetProperty("version").GetInt64(),
                rev,
                root.TryGetProperty("policy_revision", out var pr) ? pr.GetString() ?? "" : "",
                minToolDist,
                minBaseDist,
                minAng,
                maxErr,
                fixedTools,
                workpieces,
                extTools,
                pins,
                linear,
                cap.GetProperty("tool_direction").GetString() ?? "#X",
                cap.GetProperty("tool_direction_mutable").GetBoolean(),
                cap.GetProperty("ipo_mode_tcp_supported").GetBoolean(),
                cap.GetProperty("external_jog_supported").GetBoolean(),
                cap.GetProperty("base0_auto_rewrite_supported").GetBoolean(),
                stSavedRev,
                stAppliedRev,
                stFrames,
                wristTools,
                sessSnap);
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }

    public static string FormatPose(double[]? p) =>
        p is { Length: 6 }
            ? string.Create(CultureInfo.InvariantCulture, $"X {p[0]:F2}  Y {p[1]:F2}  Z {p[2]:F2} mm · A {p[3]:F2}  B {p[4]:F2}  C {p[5]:F2}°")
            : "UNSET (—)";
}

public static class ExternalCalibrationDocuments
{
    public static JsonElement Target(string op, object payload) =>
        JsonSerializer.SerializeToElement(new { op, payload });
}
