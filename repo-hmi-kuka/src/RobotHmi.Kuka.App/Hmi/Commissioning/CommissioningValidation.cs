using System.Collections.Immutable;
using System.Globalization;
using System.Text.Json;

namespace RobotController.UI.Hmi.Commissioning;

public static class CommissioningValidation
{
    public static bool IsRevision(string? value) =>
        value?.Length == 64 && value.All(Uri.IsHexDigit);

    public static ImmutableArray<string> PredictUnmasterCascade(string axis) => axis switch
    {
        "A4" => ["A5", "A6"],
        "A5" => ["A6"],
        _ => []
    };

    public static IReadOnlyList<CommissioningValidationError> ValidateLimits(
        IReadOnlyList<AxisLimitInfo> activeAxes,
        IReadOnlyList<(string Name, string Unit, string NegativeText, string PositiveText)> drafts,
        out ImmutableArray<AxisLimitCandidate> parsed)
    {
        parsed = [];
        var errors = new List<CommissioningValidationError>();
        if (activeAxes.Count == 0 || drafts.Count != activeAxes.Count)
        {
            errors.Add(new("axes", "Complete active axis limit set (A1..A6 plus confirmed Station E1/E2) required"));
            return errors;
        }

        var builder = ImmutableArray.CreateBuilder<AxisLimitCandidate>(activeAxes.Count);
        for (var i = 0; i < activeAxes.Count; i++)
        {
            var expected = activeAxes[i];
            var draft = drafts[i];
            if (draft.Name != expected.Name || draft.Unit != expected.Unit)
            {
                errors.Add(new(expected.Name, $"Axis/unit mismatch (expected {expected.Name} [{expected.Unit}])"));
                continue;
            }
            var okNeg = double.TryParse(draft.NegativeText, NumberStyles.Float, CultureInfo.InvariantCulture, out var neg) && double.IsFinite(neg);
            var okPos = double.TryParse(draft.PositiveText, NumberStyles.Float, CultureInfo.InvariantCulture, out var pos) && double.IsFinite(pos);
            if (!okNeg || !okPos)
            {
                errors.Add(new(expected.Name, $"{expected.Name}: finite numeric Negative and Positive required"));
                continue;
            }
            if (!(neg < pos))
            {
                errors.Add(new(expected.Name, $"{expected.Name}: Negative ({neg:0.##}) must be < Positive ({pos:0.##}) (no clamp)"));
                continue;
            }
            if (neg < expected.MechMin - 1e-9 || pos > expected.MechMax + 1e-9)
            {
                errors.Add(new(expected.Name, $"{expected.Name}: outside mechanical envelope [{expected.MechMin:0.##}, {expected.MechMax:0.##}] {expected.Unit} (no clamp)"));
                continue;
            }
            builder.Add(new(expected.Name, expected.Unit, neg, pos));
        }

        if (errors.Count == 0)
        {
            parsed = builder.ToImmutable();
        }
        return errors;
    }

    public static bool TryParse(JsonElement data, out CommissioningSnapshot? snapshot, out string error)
    {
        snapshot = null;
        error = "Malformed commissioning snapshot";
        try
        {
            if (data.ValueKind != JsonValueKind.Object || Text(data, "adapter") != "CONFIG_SIM")
                return false;

            var quality = Text(data, "quality") switch
            {
                "VALID" => CommissioningQuality.Valid,
                "UNKNOWN" => CommissioningQuality.Unknown,
                _ => throw new FormatException("Unknown commissioning quality")
            };
            var errMsg = Text(data, "error");
            if ((quality == CommissioningQuality.Valid && errMsg != "") ||
                (quality == CommissioningQuality.Unknown && string.IsNullOrWhiteSpace(errMsg)))
            {
                return false;
            }

            var limRev = Text(data, "limits_revision");
            var masRev = Text(data, "mastering_revision");
            if (!IsRevision(limRev) || !IsRevision(masRev)) return false;

            var sw = data.GetProperty("software_limits");
            var limActive = sw.GetProperty("active").GetBoolean();
            var safetyRated = sw.GetProperty("safety_rated").GetBoolean();
            // Target invariant M06-G13: software limits stay active; ordinary limits are never safety-rated.
            if (!limActive || safetyRated) return false;

            var limAxes = sw.GetProperty("axes").EnumerateArray().Select(a =>
            {
                var mechMin = Finite(a, "mech_min");
                var mechMax = Finite(a, "mech_max");
                var neg = Finite(a, "negative");
                var pos = Finite(a, "positive");
                var cur = Finite(a, "current");
                if (!(mechMin < mechMax) || !(neg < pos))
                    throw new FormatException("Invalid axis bounds");
                return new AxisLimitInfo(
                    Text(a, "name"),
                    a.GetProperty("slot").GetInt32(),
                    Text(a, "type"),
                    Text(a, "unit"),
                    Text(a, "source_scope"),
                    mechMin,
                    mechMax,
                    neg,
                    pos,
                    cur);
            }).ToImmutableArray();
            if (limAxes.Length < 6) return false;

            var ad = data.GetProperty("auto_detection");
            var adState = Text(ad, "state");
            if (adState is not ("IDLE" or "RUNNING" or "ENDED_DRAFT" or "INCOMPLETE_DRAFT")) return false;
            var obsProgs = ad.GetProperty("observed_programs").EnumerateArray()
                .Select(p => p.GetString() ?? throw new FormatException()).ToImmutableArray();
            var runningExt = ad.GetProperty("running_extrema").EnumerateArray()
                .Select(e => new AutoExtremaEntry(
                    Text(e, "name"), e.GetProperty("slot").GetInt32(), Text(e, "unit"),
                    Finite(e, "min"), Finite(e, "max"), Finite(e, "current")))
                .ToImmutableArray();
            var draftEnd = ad.GetProperty("draft_from_end").EnumerateArray()
                .Select(e => new AutoExtremaEntry(
                    Text(e, "name"), e.GetProperty("slot").GetInt32(), Text(e, "unit"),
                    Finite(e, "min"), Finite(e, "max"), 0.0))
                .ToImmutableArray();
            var autoDetect = new AutoDetectionSnapshot(
                adState,
                ad.GetProperty("sample_ticks").GetInt64(),
                ad.GetProperty("motion_ticks").GetInt64(),
                ad.GetProperty("completed_runs").GetInt64(),
                obsProgs,
                runningExt,
                draftEnd);

            var mas = data.GetProperty("mastering");
            var masAxes = mas.GetProperty("axes").EnumerateArray().Select(a =>
            {
                var st = Text(a, "state");
                if (st is not ("MASTERED_SIM" or "UNMASTERED" or "INVALIDATED_UNMASTER" or "INVALIDATED_CASCADE" or "UNKNOWN"))
                    throw new FormatException("Unknown mastering state");
                return new MasteringAxisInfo(
                    Text(a, "name"),
                    a.GetProperty("slot").GetInt32(),
                    Text(a, "type"),
                    Text(a, "unit"),
                    Text(a, "source_scope"),
                    st,
                    Text(a, "provenance"),
                    Text(a, "cascade_parent"));
            }).ToImmutableArray();
            if (masAxes.Length != limAxes.Length) return false;

            var audit = mas.GetProperty("audit_log").EnumerateArray().Select(e =>
                new UnmasterAuditEntry(
                    e.GetProperty("seq").GetInt32(),
                    Text(e, "axis"),
                    e.GetProperty("cascaded_axes").EnumerateArray()
                        .Select(c => c.GetString() ?? throw new FormatException()).ToImmutableArray(),
                    e.GetProperty("limits_kept_active").GetBoolean(),
                    e.GetProperty("zero_motion").GetBoolean(),
                    Text(e, "role"),
                    Text(e, "mode")))
                .ToImmutableArray();

            var caps = data.GetProperty("capabilities");
            var emdConn = caps.GetProperty("emd_connected").GetBoolean();
            var semdAvail = caps.GetProperty("semd_available").GetBoolean();
            var memdAvail = caps.GetProperty("memd_available").GetBoolean();
            var devDeg = NullableDouble(caps, "load_offset_deviation_deg");
            var devInc = NullableDouble(caps, "load_offset_deviation_inc");
            // Honesty invariant: never accept fake 0° deviation while SEMD/MEMD probe unavailable.
            if (!semdAvail && !memdAvail && (devDeg != null || devInc != null)) return false;

            var capabilities = new CommissioningCapabilities(
                emdConn,
                Text(caps, "emd_range_state"),
                Text(caps, "emd_range_figure_label"),
                Text(caps, "emd_range_table_label"),
                semdAvail,
                memdAvail,
                caps.GetProperty("dial_available").GetBoolean(),
                caps.GetProperty("x32_ethercat_available").GetBoolean(),
                caps.GetProperty("mames_hardware_verified").GetBoolean(),
                caps.GetProperty("a6_line_mark_applicable").GetBoolean(),
                devDeg,
                devInc,
                caps.GetProperty("legacy_homing_ignored").GetBoolean(),
                caps.GetProperty("pose_valid_separate_from_mastering").GetBoolean(),
                caps.GetProperty("software_limits_stay_active_when_unmastered").GetBoolean(),
                caps.GetProperty("startup_safety_bypass_available").GetBoolean(),
                caps.GetProperty("profisafe_available").GetBoolean());

            snapshot = new(
                Text(data, "model_id"),
                data.GetProperty("pose_valid").GetBoolean(),
                limRev,
                masRev,
                limActive,
                safetyRated,
                limAxes,
                autoDetect,
                masAxes,
                audit,
                capabilities,
                quality,
                errMsg);
            error = "";
            return true;
        }
        catch (Exception ex) when (ex is JsonException or InvalidOperationException or KeyNotFoundException or FormatException or OverflowException or ArgumentException)
        {
            error = "Malformed commissioning snapshot: " + ex.Message;
            return false;
        }
    }

    private static string Text(JsonElement obj, string key) =>
        obj.GetProperty(key).GetString() ?? throw new FormatException(key + " must be string");

    private static double Finite(JsonElement obj, string key)
    {
        var v = obj.GetProperty(key).GetDouble();
        if (!double.IsFinite(v)) throw new FormatException(key + " must be finite");
        return v;
    }

    private static double? NullableDouble(JsonElement obj, string key)
    {
        var p = obj.GetProperty(key);
        if (p.ValueKind == JsonValueKind.Null) return null;
        var v = p.GetDouble();
        if (!double.IsFinite(v)) throw new FormatException(key + " must be finite");
        return v;
    }
}
