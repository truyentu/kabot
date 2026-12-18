using System.Globalization;

namespace RobotHmi.Protocol;

public static class WeldSupervisionFormatter
{
    public const string UnknownBadge = "ARC: UNKNOWN";
    public const string UnknownReadout =
        "WELD: UNKNOWN (TELEMETRY OFFLINE / STALE)\n" +
        "ARC: --- | GAS: --- | STATE: UNKNOWN\n" +
        "REQ:  --- mm/min | --- V | --- A | --- mm/s\n" +
        "MEAS: --- mm/min | --- V | --- A";

    public static string FormatArcBadge(bool freshAndConfigured, WeldStateSnapshotDto? ws)
    {
        if (!freshAndConfigured || ws is not { Configured: true }) return UnknownBadge;
        if (ws.WeldState == "FAULT_LATCHED") return ws.ArcOn ? $"WELD FAULT (ARC ON!): {ws.FaultCode}" : $"WELD FAULT: {ws.FaultCode}";
        if (ws.ArcOn) return "ARC ON (LIVE)";
        if (ws.DryRun && ws.WeldState != "IDLE") return $"DRY-RUN ({ws.WeldState})";
        return $"ARC OFF ({ws.WeldState})";
    }

    public static string FormatReadout(bool freshAndConfigured, WeldStateSnapshotDto? ws)
    {
        if (!freshAndConfigured || ws is not { Configured: true }) return UnknownReadout;
        string recipe = ws.RecipeConfigured && !string.IsNullOrEmpty(ws.RecipeId) ? ws.RecipeId : "NONE";
        string job = ws.HasWeldJob && !string.IsNullOrEmpty(ws.JobId) ? ws.JobId : "NONE";
        string weave = ws.WeavePattern == "FIGURE8"
            ? string.Format(CultureInfo.InvariantCulture, "{0} ({1:F1}/{2:F1} mm, r={3:F2})", ws.WeavePattern, ws.WeaveAmplitudeMm, ws.WeaveWavelengthMm, ws.WeaveFigure8Ratio)
            : string.Format(CultureInfo.InvariantCulture, "{0} ({1:F1}/{2:F1} mm)", ws.WeavePattern, ws.WeaveAmplitudeMm, ws.WeaveWavelengthMm);
        return string.Format(
            CultureInfo.InvariantCulture,
            "STATE: {0} | FAULT: {1} | {2}\n" +
            "ARC: {3} (CMD {4}) | GAS: {5} | PWR: {6}\n" +
            "RECIPE: {7} | WEAVE: {8} | JOB: {9}\n" +
            "REQ:  {10,6:F0} mm/min | {11,5:F1} V | {12,5:F1} A | {13,5:F1} mm/s\n" +
            "MEAS: {14,6:F0} mm/min | {15,5:F1} V | {16,5:F1} A",
            ws.WeldState, ws.FaultCode, ws.DryRun ? "DRY-RUN" : "LIVE",
            ws.ArcOn ? "ON" : "OFF", ws.ArcCmd ? "ON" : "OFF",
            ws.GasPressureOk ? "OK" : "LOSS", ws.PowerSourceFault ? "FAULT" : "OK",
            recipe, weave, job,
            ws.RequestedWireFeedMmMin, ws.RequestedVoltageV, ws.RequestedCurrentA, ws.RequestedTravelSpeedMmS,
            ws.MeasuredWireFeedMmMin, ws.MeasuredVoltageV, ws.MeasuredCurrentA);
    }

    public static bool IsValidRecipeArgs(
        double wireFeedMmMin, double voltageV, double currentA, double travelSpeedMmS,
        double preflowMs, double craterFillMs, double postflowMs,
        double craterWireFeedMmMin, double craterVoltageV)
    {
        if (!double.IsFinite(wireFeedMmMin) || wireFeedMmMin <= 0.0 ||
            !double.IsFinite(voltageV) || voltageV < 5.0 || voltageV > 60.0 ||
            !double.IsFinite(currentA) || currentA < 10.0 || currentA > 600.0 ||
            !double.IsFinite(travelSpeedMmS) || travelSpeedMmS <= 0.0 ||
            !double.IsFinite(preflowMs) || preflowMs < 0.0 || preflowMs > 60000.0 ||
            !double.IsFinite(craterFillMs) || craterFillMs < 0.0 || craterFillMs > 60000.0 ||
            !double.IsFinite(postflowMs) || postflowMs < 0.0 || postflowMs > 60000.0 ||
            !double.IsFinite(craterWireFeedMmMin) || craterWireFeedMmMin < 0.0 ||
            !double.IsFinite(craterVoltageV) || craterVoltageV < 0.0 || craterVoltageV > 60.0)
            return false;
        return craterFillMs == 0.0 || (craterWireFeedMmMin > 0.0 && craterVoltageV >= 5.0);
    }

    public static bool IsValidWeaveArgs(string? pattern, double amplitudeMm, double wavelengthMm, double[]? lateralDirBase, double figure8Ratio = 0.5)
    {
        if (pattern is not ("NONE" or "TRIANGULAR" or "SINUSOIDAL" or "LINEAR" or "CIRCULAR" or "FIGURE8" or "CRESCENT") ||
            !double.IsFinite(amplitudeMm) || !double.IsFinite(wavelengthMm) ||
            !double.IsFinite(figure8Ratio) || figure8Ratio < 0.0 || figure8Ratio > 1.0 || (pattern == "FIGURE8" && figure8Ratio <= 0.0))
            return false;
        if (pattern == "NONE" ? (amplitudeMm < 0.0 || wavelengthMm < 0.0) : (amplitudeMm <= 0.0 || amplitudeMm > 25.0 || wavelengthMm < 2.0 || wavelengthMm > 500.0))
            return false;
        if (lateralDirBase is null) return true;
        if (lateralDirBase.Length != 3) return false;
        double n2 = 0.0;
        for (int i = 0; i < 3; i++) { if (!double.IsFinite(lateralDirBase[i])) return false; n2 += lateralDirBase[i] * lateralDirBase[i]; }
        return double.IsFinite(n2) && n2 > 1e-12;
    }

    public static bool IsValidPoseArgs(double[]? posMm, double[]? quatWxyz)
    {
        if (posMm is not { Length: 3 } || quatWxyz is not { Length: 4 }) return false;
        double p2 = 0.0, q2 = 0.0;
        for (int i = 0; i < 3; i++) { if (!double.IsFinite(posMm[i])) return false; p2 += posMm[i] * posMm[i]; }
        for (int i = 0; i < 4; i++) { if (!double.IsFinite(quatWxyz[i])) return false; q2 += quatWxyz[i] * quatWxyz[i]; }
        return double.IsFinite(p2) && Math.Sqrt(p2) <= 1.0e5 && double.IsFinite(q2) && Math.Abs(Math.Sqrt(q2) - 1.0) <= 1e-6;
    }
}
