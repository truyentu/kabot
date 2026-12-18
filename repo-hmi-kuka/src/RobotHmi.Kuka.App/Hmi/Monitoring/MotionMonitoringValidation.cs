using System.Collections.Immutable;
using System.Globalization;
using System.Text.Json;

namespace RobotController.UI.Hmi.Monitoring;

public static class MotionMonitoringValidation
{
    public static bool IsRevision(string? value) =>
        value?.Length == 64 && value.All(Uri.IsHexDigit);

    public static IReadOnlyList<MonitoringValidationError> ValidateWarmup(
        string warmupTimeText,
        string cooldownTimeText,
        string currentLimitText,
        string minFactorText,
        string slewRateText,
        bool enabled,
        out WarmupPolicy? parsed,
        out ImmutableArray<string> outOfRangeFields)
    {
        parsed = null;
        var errors = new List<MonitoringValidationError>();
        var oor = ImmutableArray.CreateBuilder<string>();

        bool TryFinite(string field, string text, out double val)
        {
            if (double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out val) && double.IsFinite(val))
                return true;
            errors.Add(new(field, "Finite numeric value required"));
            val = double.NaN;
            return false;
        }

        var okWt = TryFinite("warmup_time_min", warmupTimeText, out var wt);
        var okCt = TryFinite("cooldown_time_min", cooldownTimeText, out var ct);
        var okCl = TryFinite("current_limit_pct", currentLimitText, out var cl);
        var okMf = TryFinite("min_factor_pct", minFactorText, out var mf);
        var okSr = TryFinite("slew_rate_pct_per_s", slewRateText, out var sr);

        if (okWt && okCt && okCl && okMf && okSr)
        {
            // KSS 8.3 p179: finite out-of-range values are persisted without clamping and deactivate the feature.
            if (wt <= 0.0) oor.Add("warmup_time_min");
            if (ct <= 0.0) oor.Add("cooldown_time_min");
            if (cl <= 0.0 || cl > 100.0) oor.Add("current_limit_pct");
            if (mf < 0.0 || mf > 100.0) oor.Add("min_factor_pct");
            if (sr <= 0.0) oor.Add("slew_rate_pct_per_s");
            parsed = new(enabled, wt, ct, cl, mf, sr);
        }

        outOfRangeFields = oor.ToImmutable();
        return errors;
    }

    public static IReadOnlyList<MonitoringValidationError> ValidateCollisionOffset(
        string torqueText,
        string impactText,
        out int torqueOffset,
        out int impactOffset)
    {
        var errors = new List<MonitoringValidationError>();
        if (!int.TryParse(torqueText, NumberStyles.Integer, CultureInfo.InvariantCulture, out torqueOffset) ||
            torqueOffset < 1 || torqueOffset > 200)
        {
            errors.Add(new("torque_offset", "Torque offset must be an integer in 1..200"));
        }

        if (!int.TryParse(impactText, NumberStyles.Integer, CultureInfo.InvariantCulture, out impactOffset) ||
            impactOffset < 1 || impactOffset > 200)
        {
            errors.Add(new("impact_offset", "Impact offset must be an integer in 1..200"));
        }

        return errors;
    }

    public static IReadOnlyList<MonitoringValidationError> ValidateTorque(
        IReadOnlyList<string> axisTexts,
        string torqmonTimeText,
        bool collEnable,
        bool cdMonOn,
        out ImmutableArray<int> limits,
        out int torqmonTimeMs,
        out bool mutexConflict)
    {
        var errors = new List<MonitoringValidationError>();
        var parsedLimits = ImmutableArray.CreateBuilder<int>(6);
        mutexConflict = false;
        _ = collEnable;

        if (axisTexts.Count != 6)
        {
            errors.Add(new("axis_limits_pct", "Exactly 6 axis limits (A1..A6) are required"));
        }
        else
        {
            for (var i = 0; i < 6; i++)
            {
                if (!int.TryParse(axisTexts[i], NumberStyles.Integer, CultureInfo.InvariantCulture, out var lim) ||
                    lim < 1 || lim > 200)
                {
                    errors.Add(new($"axis_limits_pct.A{i + 1}", $"A{i + 1} limit must be an integer in 1..200% (200=OFF)"));
                }
                else
                {
                    parsedLimits.Add(lim);
                }
            }
        }

        if (!int.TryParse(torqmonTimeText, NumberStyles.Integer, CultureInfo.InvariantCulture, out torqmonTimeMs) ||
            torqmonTimeMs < 0 || torqmonTimeMs > 10000)
        {
            errors.Add(new("torqmon_time_ms", "$TORQMON_TIME must be an integer in 0..10000 ms"));
        }

        if (parsedLimits.Count == 6 && parsedLimits.Any(v => v < 200) && cdMonOn)
        {
            mutexConflict = true;
            errors.Add(new("mutex", "Mutual exclusion (M10-A7): Collision Detection (CD) is enabled on this program; deactivate CD or set all TORQMON axes to 200%"));
        }

        limits = parsedLimits.Count == 6 ? parsedLimits.ToImmutable() : ImmutableArray<int>.Empty;
        return errors;
    }

    public static bool TryParse(JsonElement data, out MonitoringSnapshot? snapshot, out string error)
    {
        snapshot = null;
        error = "Malformed monitoring snapshot";
        try
        {
            if (data.ValueKind != JsonValueKind.Object ||
                data.GetProperty("schema").GetInt32() != 1 ||
                Text(data, "adapter") != "CONFIG_SIM")
            {
                return false;
            }

            var quality = Text(data, "quality") switch
            {
                "VALID" => MonitoringQuality.Valid,
                "UNKNOWN" => MonitoringQuality.Unknown,
                _ => throw new FormatException("Unknown monitoring quality")
            };
            var errMsg = Text(data, "error");
            if (quality == MonitoringQuality.Valid && errMsg != "" ||
                quality == MonitoringQuality.Unknown && string.IsNullOrWhiteSpace(errMsg))
            {
                return false;
            }

            var wr = Text(data, "warmup_revision");
            var cr = Text(data, "collision_revision");
            var tr = Text(data, "torque_revision");
            if (!new[] { wr, cr, tr }.All(IsRevision)) return false;

            // Warm-up
            var w = data.GetProperty("warmup");
            var warmup = new WarmupPolicy(
                w.GetProperty("enabled").GetBoolean(),
                Finite(w, "warmup_time_min"),
                Finite(w, "cooldown_time_min"),
                Finite(w, "current_limit_pct"),
                Finite(w, "min_factor_pct"),
                Finite(w, "slew_rate_pct_per_s"));

            var wt = data.GetProperty("warmup_telemetry");
            var effState = Text(wt, "effective_state");
            if (effState is not ("DISABLED" or "ARMED_CONFIG_ONLY" or "INACTIVE_OUT_OF_RANGE")) return false;
            var oor = wt.GetProperty("out_of_range_fields").EnumerateArray()
                .Select(v => v.GetString() ?? throw new FormatException()).ToImmutableArray();
            var motorSensorAvail = wt.GetProperty("motor_current_sensor_available").GetBoolean();
            var liveRetiming = wt.GetProperty("live_retiming_supported").GetBoolean();
            if (liveRetiming) return false;
            var internalFactorProp = wt.GetProperty("internal_factor_pct");
            double? internalFactor = internalFactorProp.ValueKind == JsonValueKind.Null
                ? null
                : internalFactorProp.GetDouble();
            if (!motorSensorAvail && internalFactor != null) return false;

            var events = wt.GetProperty("events").EnumerateArray().Select(ev =>
                new WarmupEventEntry(Text(ev, "class"), ev.GetProperty("count").GetInt32(), Text(ev, "status")))
                .ToImmutableArray();
            if (events.Length != 4) return false;

            var telemetry = new WarmupTelemetry(
                effState,
                oor,
                wt.GetProperty("cold_reset_required").GetBoolean(),
                wt.GetProperty("displayed_pov_pct").GetInt32(),
                internalFactor,
                motorSensorAvail,
                Text(wt, "servo_thermal_state"),
                Text(wt, "eligible_scope"),
                liveRetiming,
                events);

            // Collision
            var c = data.GetProperty("collision");
            var dynAvail = c.GetProperty("dynamics_feedback_available").GetBoolean();
            var statusColor = Text(c, "status_color");
            if (!dynAvail && statusColor != "RED") return false;
            var kcpMon = Text(c, "kcp_mon_state");
            if (kcpMon is not ("MonOff" or "MonOn")) return false;
            var plcMon = Text(c, "plc_mon_state");
            if (plcMon is not ("GRAY_OUTSIDE_AUT_EXT" or "UNKNOWN_PENDING_M11")) return false;
            var invState = Text(c, "invalidation_state");
            if (invState is not ("NO_PROGRAM" or "DEFAULT_UNSAVED" or "PINNED_VALID" or "INVALIDATED_PROGRAM_CHANGED"))
                return false;

            var blocks = c.GetProperty("blocks").EnumerateArray().Select(b =>
            {
                var cdEn = b.GetProperty("cd_enabled").GetBoolean();
                int? to = b.GetProperty("torque_offset").ValueKind == JsonValueKind.Null ? null : b.GetProperty("torque_offset").GetInt32();
                int? io = b.GetProperty("impact_offset").ValueKind == JsonValueKind.Null ? null : b.GetProperty("impact_offset").GetInt32();
                if (cdEn && (to is null or < 1 or > 200 || io is null or < 1 or > 200))
                    throw new FormatException("CD-enabled block requires 1..200 offsets");
                return new CollisionBlock(
                    Text(b, "tm_id"),
                    b.GetProperty("line").GetInt32(),
                    Text(b, "motion_kind"),
                    Text(b, "point_name"),
                    cdEn,
                    to,
                    io,
                    Text(b, "block_state"));
            }).ToImmutableArray();

            var unmonScopes = c.GetProperty("unmonitored_scopes").EnumerateArray()
                .Select(v => v.GetString() ?? throw new FormatException()).ToImmutableArray();

            var collision = new CollisionSnapshot(
                Text(c, "program_id"),
                Text(c, "program_sha256"),
                Text(c, "stored_program_sha256"),
                invState,
                c.GetProperty("current_line").GetInt32(),
                Text(c, "current_pointer_tm_id"),
                kcpMon,
                plcMon,
                dynAvail,
                statusColor,
                Text(c, "learning_state"),
                Text(c, "stop_reaction_status"),
                Text(c, "handler_status"),
                unmonScopes,
                blocks);

            // Torque
            var t = data.GetProperty("torque");
            var axisLimits = t.GetProperty("axis_limits_pct").EnumerateArray().Select(v => v.GetInt32()).ToImmutableArray();
            var runtimeLimits = t.GetProperty("runtime_active_limits_pct").EnumerateArray().Select(v => v.GetInt32()).ToImmutableArray();
            if (axisLimits.Length != 6 || runtimeLimits.Length != 6 ||
                axisLimits.Any(v => v is < 1 or > 200) || runtimeLimits.Any(v => v is < 1 or > 200))
            {
                return false;
            }
            var timeMs = t.GetProperty("torqmon_time_ms").GetInt32();
            if (timeMs is < 0 or > 10000) return false;
            var torqueSensorAvail = t.GetProperty("torque_sensor_available").GetBoolean();
            var diffResetAllowed = t.GetProperty("torq_diff_reset_allowed").GetBoolean();
            var torqDiff = t.GetProperty("torq_diff_pct").EnumerateArray()
                .Select(v => v.ValueKind == JsonValueKind.Null ? (double?)null : v.GetDouble())
                .ToImmutableArray();
            if (torqDiff.Length != 6) return false;
            // Honesty invariant: never accept fake 0% peak deviation or reset when torque sensor is unavailable.
            if (!torqueSensorAvail && (torqDiff.Any(v => v != null) || diffResetAllowed)) return false;

            var torque = new TorqueSnapshot(
                Text(t, "program_id"),
                Text(t, "program_sha256"),
                axisLimits,
                runtimeLimits,
                timeMs,
                t.GetProperty("coll_enable").GetBoolean(),
                torqDiff,
                diffResetAllowed,
                torqueSensorAvail,
                t.GetProperty("has_active_limits").GetBoolean(),
                t.GetProperty("cd_conflict_active").GetBoolean(),
                Text(t, "last_reset_reason"));

            snapshot = new(wr, cr, tr, warmup, telemetry, collision, torque, quality, errMsg);
            error = "";
            return true;
        }
        catch (Exception ex) when (ex is JsonException or InvalidOperationException or KeyNotFoundException or FormatException or OverflowException or ArgumentException)
        {
            error = "Malformed monitoring snapshot: " + ex.Message;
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
}
