using System.Globalization;

namespace RobotController.UI.Hmi.Welding;

public static class WeldRecipeValidation
{
    public const int MinSlotId = 1;
    public const int MaxSlotId = 99;
    public const int MaxSynergicProgram = 65535;
    public const double SpeedToleranceMmPerS = 1e-6;

    public static bool TryParseFinite(string? text, out double value)
    {
        value = double.NaN;
        if (string.IsNullOrWhiteSpace(text)) return false;
        return double.TryParse(
                   text.Trim(),
                   NumberStyles.Float | NumberStyles.AllowLeadingSign,
                   CultureInfo.InvariantCulture,
                   out value) &&
               double.IsFinite(value);
    }

    public static bool IsValidLinSpeed(double mmPerS) =>
        double.IsFinite(mmPerS) && mmPerS >= 0.1 && mmPerS <= 100.0;

    public static bool IsSpeedConsistent(double recipeSpeedMmPerS, double linSpeedMmPerS) =>
        double.IsFinite(recipeSpeedMmPerS) && double.IsFinite(linSpeedMmPerS) &&
        Math.Abs(recipeSpeedMmPerS - linSpeedMmPerS) <= SpeedToleranceMmPerS;

    public static bool TryValidate(WeldRecipeRecord r, out WeldCoreTimingMs timingsMs, out string? error)
    {
        timingsMs = new(0, 0, 0, 0, 0);
        if (r.JobId < MinSlotId || r.JobId > MaxSlotId ||
            string.IsNullOrWhiteSpace(r.RecipeId) ||
            string.IsNullOrWhiteSpace(r.Name) ||
            r.SynergicProgram < 1 || r.SynergicProgram > MaxSynergicProgram)
        {
            error = "Job_ID (1..99), non-empty Recipe ID/Name and power-source program (1..65535) are required.";
            return false;
        }
        if (!IsValidLinSpeed(r.TravelSpeedMmPerS))
        {
            error = "Travel speed must be finite within 0.1..100 mm/s (no silent clamping).";
            return false;
        }
        if (!InRange(r.CurrentA, 1.0, 400.0))
        {
            error = "Current target must be finite within 1..400 A.";
            return false;
        }
        if (!InRange(r.VoltageV, 1.0, 40.0))
        {
            error = "Voltage target must be finite within 1..40 V.";
            return false;
        }
        if (!InRange(r.WireSpeedMPerMin, 0.1, 30.0))
        {
            error = "Wire speed target must be finite within 0.1..30 m/min.";
            return false;
        }
        if (!InRange(r.PreFlowS, 0.0, 10.0) || !InRange(r.CraterFillS, 0.0, 10.0) ||
            !InRange(r.PostFlowS, 0.0, 10.0) || !InRange(r.BurnBackS, 0.0, 10.0))
        {
            error = "Pre-flow, crater, post-flow and burn-back times must be finite within 0..10 s.";
            return false;
        }
        if (!InRange(r.ArcTimeoutS, 0.01, 10.0))
        {
            error = "Arc establish timeout must be finite within 0.01..10 s.";
            return false;
        }
        if (r.DefaultWeaveId < 0 || r.DefaultWeaveId > MaxSlotId)
        {
            error = "default_weave_id must be 0 (none) or within 1..99.";
            return false;
        }

        try
        {
            timingsMs = new WeldCoreTimingMs(
                ToMillisChecked(r.PreFlowS),
                ToMillisChecked(r.ArcTimeoutS),
                ToMillisChecked(r.CraterFillS),
                ToMillisChecked(r.PostFlowS),
                ToMillisChecked(r.BurnBackS));
            error = null;
            return true;
        }
        catch (OverflowException)
        {
            error = "Timing conversion to uint32 milliseconds overflowed.";
            return false;
        }
    }

    public static bool TryValidateWeave(WeaveSlotRecord w, out string? error)
    {
        if (w.WeaveId < MinSlotId || w.WeaveId > MaxSlotId)
        {
            error = "Weave_ID must be within 1..99 (no silent clamping).";
            return false;
        }
        if (string.IsNullOrWhiteSpace(w.Name))
        {
            error = "Weave slot name cannot be empty.";
            return false;
        }
        var rawType = (int)w.Type;
        if (rawType is not (0 or 1 or 2))
        {
            error = "Pendel weave type must be 0 (Sine), 1 (Zigzag) or 2 (Circle).";
            return false;
        }
        if (!double.IsFinite(w.FreqHz) || w.FreqHz <= 0.0 || w.FreqHz > 20.0)
        {
            error = "Weave frequency must be finite within (0.0, 20.0] Hz.";
            return false;
        }
        if (!double.IsFinite(w.AmplitudeMm) || w.AmplitudeMm <= 0.0 || w.AmplitudeMm > 50.0)
        {
            error = "Weave amplitude must be finite within (0.0, 50.0] mm.";
            return false;
        }
        if (w.InitDirection is not (0 or 1))
        {
            error = "Weave initDirection must be strictly 0 or 1.";
            return false;
        }
        if (!InRange(w.HorizontalAngleDeg, -180.0, 180.0))
        {
            error = "Weave horizontalAngleDeg must be finite within [-180.0, 180.0] deg.";
            return false;
        }
        if (!InRange(w.VerticalAngleDeg, -180.0, 180.0))
        {
            error = "Weave verticalAngleDeg must be finite within [-180.0, 180.0] deg.";
            return false;
        }
        if (!InRange(w.UpStandingTimeS, 0.0, 5.0) || !InRange(w.DownStandingTimeS, 0.0, 5.0))
        {
            error = "Weave standing dwell times must be finite within [0.0, 5.0] s.";
            return false;
        }
        if (w.Type != PendelWeaveType.Zigzag && (w.UpStandingTimeS != 0.0 || w.DownStandingTimeS != 0.0))
        {
            var field = w.UpStandingTimeS != 0.0 ? "up_standing_time_s" : "down_standing_time_s";
            var typeLabel = w.Type == PendelWeaveType.Sine ? "Type 0 Sine" : "Type 2 Circle";
            error = $"Rejected WELD_WEAVE_UPSERT: {field} must be 0.0 s for {typeLabel} (only Type 1 Zigzag allows edge dwell).";
            return false;
        }

        error = null;
        return true;
    }

    private static readonly System.Text.RegularExpressions.Regex VelCpRegex =
        new(@"\$VEL\.CP\s*=\s*([0-9]+(?:\.[0-9]+)?)", System.Text.RegularExpressions.RegexOptions.IgnoreCase | System.Text.RegularExpressions.RegexOptions.Compiled);
    private static readonly System.Text.RegularExpressions.Regex JobIdArgRegex =
        new(@"Job_ID\s*:=\s*(\d+)", System.Text.RegularExpressions.RegexOptions.IgnoreCase | System.Text.RegularExpressions.RegexOptions.Compiled);

    public static bool TryFindKrlWeldSpeedOverride(
        string krlSource, int currentLine, bool limitToCurrentLine,
        Func<int, double> recipeSpeedMmPerS, int fallbackJobId,
        out double overrideVelMmPerS, out int overrideJobId)
    {
        overrideVelMmPerS = 0.0;
        overrideJobId = fallbackJobId;
        if (string.IsNullOrWhiteSpace(krlSource)) return false;

        var lines = krlSource.Replace("\r\n", "\n").Split('\n');
        var limit = limitToCurrentLine && currentLine > 0 ? Math.Min(currentLine, lines.Length) : lines.Length;
        var inArc = false;
        var activeJob = fallbackJobId;
        var curMismatch = false;
        var curVel = 0.0;
        var anyMismatch = false;
        var lastVel = 0.0;
        var lastJob = fallbackJobId;

        for (var i = 0; i < limit; i++)
        {
            var raw = lines[i];
            var semi = raw.IndexOf(';');
            var line = (semi >= 0 ? raw[..semi] : raw).Trim();
            if (line.Length == 0) continue;

            if (line.StartsWith("ArcStart", StringComparison.OrdinalIgnoreCase) ||
                line.StartsWith("ArcSwitch", StringComparison.OrdinalIgnoreCase))
            {
                inArc = true;
                var jm = JobIdArgRegex.Match(line);
                if (jm.Success && int.TryParse(jm.Groups[1].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out var parsedJob))
                    activeJob = parsedJob;
                curMismatch = false;
                continue;
            }
            if (line.StartsWith("ArcEnd", StringComparison.OrdinalIgnoreCase))
            {
                inArc = false;
                curMismatch = false;
                continue;
            }
            if (!inArc) continue;

            var vm = VelCpRegex.Match(line);
            if (!vm.Success || !double.TryParse(vm.Groups[1].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out var mps))
                continue;
            var velMm = Math.Round(mps * 1000.0, 4);
            if (!double.IsFinite(velMm) || velMm <= 0.0) continue;

            if (!IsSpeedConsistent(velMm, recipeSpeedMmPerS(activeJob)))
            {
                curMismatch = true;
                curVel = velMm;
                anyMismatch = true;
                lastVel = velMm;
                lastJob = activeJob;
            }
            else
            {
                curMismatch = false;
            }
        }

        if (limitToCurrentLine)
        {
            if (!inArc || !curMismatch) return false;
            overrideVelMmPerS = curVel;
            overrideJobId = activeJob;
            return true;
        }
        if (!anyMismatch) return false;
        overrideVelMmPerS = lastVel;
        overrideJobId = lastJob;
        return true;
    }

    private static bool InRange(double value, double min, double max) =>
        double.IsFinite(value) && value >= min && value <= max;

    private static uint ToMillisChecked(double seconds) =>
        checked((uint)Math.Round(seconds * 1000.0, MidpointRounding.AwayFromZero));
}
