using System.Globalization;

namespace RobotHmi.Protocol;

public static class DataFlywheelFormatter
{
    public const string UnknownBadge = "DATA PLANE: UNKNOWN";
    public const string UnknownReadout = "DATA PLANE: UNKNOWN | MODEL: UNKNOWN | DISK: UNKNOWN";

    public static bool IsDiskWarning(DataPlaneStateDto dp)
        => dp.DiskWarningActive || dp.D1SheddingActive || dp.DiskUsagePct > 80.0 ||
           dp.DiskAlert == "DISK_WARNING" || !dp.DiskProbeValid;

    public static string FormatBadge(bool freshAndConfigured, DataPlaneStateDto? dp)
    {
        if (!freshAndConfigured || dp is not { Configured: true }) return UnknownBadge;
        if (!dp.SafetyLoggingProtected) return "D10 LOG UNPROTECTED";
        if (!dp.DiskProbeValid) return "DISK: UNKNOWN (SHEDDING)";
        if (dp.D1SheddingActive)
            return string.Format(CultureInfo.InvariantCulture, "DISK WARNING {0:F0}% (D1 SHED)", dp.DiskUsagePct);
        if (IsDiskWarning(dp))
            return string.Format(CultureInfo.InvariantCulture, "DISK WARNING {0:F0}%", dp.DiskUsagePct);
        return string.Format(CultureInfo.InvariantCulture, "DATA OK | DISK {0:F0}%", dp.DiskUsagePct);
    }

    public static string FormatReadout(bool freshAndConfigured, DataPlaneStateDto? dp, ModelRegistryStateDto? reg)
    {
        if (!freshAndConfigured || dp is not { Configured: true }) return UnknownReadout;
        string d10 = dp.SafetyLoggingProtected ? "PROTECTED" : "UNPROTECTED";
        string alertTag = IsDiskWarning(dp) ? "DISK_WARNING" : dp.DiskAlert;
        string diskLine = dp.DiskProbeValid
            ? string.Format(CultureInfo.InvariantCulture, "DISK: {0:F1}% ({1}) | D1: {2} (drop {3}) | D10: {4}",
                dp.DiskUsagePct, alertTag, dp.D1RecordsWritten, dp.DroppedD1Records, d10)
            : $"DISK: UNKNOWN (FAIL-CLOSED) | D1: {dp.D1RecordsWritten} (drop {dp.DroppedD1Records}) | D10: {d10}";

        string modelLine;
        if (reg is not null)
        {
            modelLine = $"MODEL: {reg.ActiveModelId}@{reg.ActiveModelVersion} [{ShortSha(reg.ActiveSha256)}] | " +
                        $"CANARY: {(reg.HasCanary ? reg.CanaryModelVersion : "NONE")} | PREV: {(reg.HasPrevious ? "READY" : "NONE")}";
        }
        else if (dp.RegistrySynced)
        {
            modelLine = $"MODEL: {dp.ActiveModelId}@{dp.ActiveModelVersion} [{ShortSha(dp.ActiveModelSha256)}] | " +
                        $"CANARY: {(dp.HasCanaryModel ? dp.CanaryModelVersion : "NONE")} | PREV: {(dp.HasPreviousModel ? "READY" : "NONE")}";
        }
        else
        {
            modelLine = "MODEL: UNKNOWN (REFRESH REGISTRY)";
        }
        return $"{diskLine}\n{modelLine}";
    }

    public static bool IsValidSha256(string? s)
    {
        if (s is not { Length: 64 }) return false;
        foreach (char c in s) if (!(c is (>= '0' and <= '9') or (>= 'a' and <= 'f'))) return false;
        return true;
    }

    public static bool IsValidPromoteThresholds(double maxHoldoutRmsMm, double maxInterventionRate)
        => double.IsFinite(maxHoldoutRmsMm) && maxHoldoutRmsMm is > 0.0 and <= 2.0 &&
           double.IsFinite(maxInterventionRate) && maxInterventionRate is >= 0.0 and <= 1.0;

    private static string ShortSha(string s) => s.Length >= 8 ? s[..8] : "--------";
}
