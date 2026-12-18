using System.Globalization;

namespace RobotController.UI.Hmi.Welding;

public static class WeldDialectCodec
{
    public static double ToMetersPerSecond(double mmPerSecond) =>
        Math.Round(mmPerSecond / 1000.0, 9, MidpointRounding.AwayFromZero);

    public static string FormatVelCp(double mmPerSecond) =>
        "$VEL.CP = " + ToMetersPerSecond(mmPerSecond).ToString("0.#########", CultureInfo.InvariantCulture);

    public static string FormatArcStart(int jobId) =>
        $"ArcStart(Job_ID:={jobId.ToString(CultureInfo.InvariantCulture)})";

    public static string FormatArcStart(int jobId, WeldWeaveInlineMode mode, int weaveId) =>
        FormatJobAndWeaveCall("ArcStart", jobId, mode, weaveId);

    public static string FormatArcSwitch(int jobId, WeldWeaveInlineMode mode, int weaveId) =>
        FormatJobAndWeaveCall("ArcSwitch", jobId, mode, weaveId);

    public static string FormatWeaveStart(int weaveId) =>
        $"WeaveStart(Weave_ID:={weaveId.ToString(CultureInfo.InvariantCulture)})";

    public static string FormatWeaveEnd() => "WeaveEnd()";

    public static string FormatArcEnd() => "ArcEnd";

    public static string FormatInlineCall(WeldInlineDraft inline) => inline.Kind switch
    {
        WeldInlineKind.Start => FormatArcStart(inline.JobId, inline.WeaveMode, inline.WeaveId),
        WeldInlineKind.Switch => FormatArcSwitch(inline.JobId, inline.WeaveMode, inline.WeaveId),
        WeldInlineKind.End => FormatArcEnd(),
        WeldInlineKind.WeaveStart => FormatWeaveStart(inline.WeaveId),
        WeldInlineKind.WeaveEnd => FormatWeaveEnd(),
        _ => FormatArcEnd()
    };

    public static string RenderSource(WeldSeamDraft seam)
    {
        var lines = new List<string>
        {
            "DEF Seam1()",
            "$TOOL = TOOL_DATA[1]",
            "$BASE = BASE_DATA[1]",
            "$VEL.CP = 0.05",
            "LIN P1"
        };

        var isLegacySingleSeam =
            seam.StartWeaveMode == WeldWeaveInlineMode.Default &&
            !seam.HasArcSwitch &&
            !seam.HasStandaloneWeave &&
            !seam.HasWeaveEndBeforeSpline;

        if (isLegacySingleSeam)
        {
            if (seam.HasArcStart) lines.Add(FormatArcStart(seam.JobId));
            lines.Add(FormatVelCp(seam.LinSpeedMmPerS));
            lines.Add("LIN P2");
            if (seam.HasArcEnd) lines.Add(FormatArcEnd());
            lines.Add("$VEL.CP = 0.05");
            lines.Add("LIN P3");
            lines.Add("END");
            return string.Join("\n", lines);
        }

        if (seam.HasStandaloneWeave)
        {
            lines.Add(FormatWeaveStart(seam.StandaloneWeaveId));
            lines.Add(FormatVelCp(seam.LinSpeedMmPerS));
            lines.Add("LIN P2");
            lines.Add(FormatWeaveEnd());
            lines.Add("$VEL.CP = 0.05");
            lines.Add("LIN P3");
            lines.Add("END");
            return string.Join("\n", lines);
        }

        if (seam.HasArcStart)
        {
            lines.Add(FormatArcStart(seam.JobId, seam.StartWeaveMode, seam.StartWeaveId));
        }

        lines.Add(FormatVelCp(seam.LinSpeedMmPerS));
        lines.Add(seam.HasArcSwitch ? "LIN P2 C_DIS" : "LIN P2");

        if (seam.HasArcSwitch)
        {
            lines.Add(FormatArcSwitch(seam.SwitchJobId, seam.SwitchWeaveMode, seam.SwitchWeaveId));
            lines.Add("CIRC P3, P4");
        }

        if (seam.HasWeaveEndBeforeSpline)
        {
            lines.Add(FormatWeaveEnd());
            lines.Add("SPLINE SLIN P5 ENDSPLINE");
        }

        if (seam.HasArcEnd)
        {
            lines.Add("ArcEnd()");
        }

        lines.Add("$VEL.CP = 0.05");
        lines.Add(seam.HasArcSwitch || seam.HasWeaveEndBeforeSpline ? "LIN P_RET" : "LIN P3");
        lines.Add("END");
        return string.Join("\n", lines);
    }

    public static int FindLine(string source, string prefix)
    {
        var lines = source.Replace("\r\n", "\n").Split('\n');
        for (var i = 0; i < lines.Length; i++)
        {
            if (lines[i].StartsWith(prefix, StringComparison.Ordinal)) return i + 1;
        }
        return 0;
    }

    private static string FormatJobAndWeaveCall(string fnName, int jobId, WeldWeaveInlineMode mode, int weaveId)
    {
        var jobText = jobId.ToString(CultureInfo.InvariantCulture);
        return mode switch
        {
            WeldWeaveInlineMode.SuppressOff => $"{fnName}(Job_ID:={jobText}, Weave_ID:=0)",
            WeldWeaveInlineMode.Explicit => $"{fnName}(Job_ID:={jobText}, Weave_ID:={weaveId.ToString(CultureInfo.InvariantCulture)})",
            _ => $"{fnName}(Job_ID:={jobText})"
        };
    }
}
