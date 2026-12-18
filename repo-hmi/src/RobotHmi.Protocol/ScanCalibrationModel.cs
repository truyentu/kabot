using System.Globalization;

namespace RobotHmi.Protocol;

public static class ScanSupervisionFormatter
{
    public const string UnknownBadge = "PERCEPTION: UNKNOWN";
    public const string UnknownReadout =
        "PERCEPTION: UNKNOWN (TELEMETRY OFFLINE / STALE)\n" +
        "PROPOSAL: --- | CONF: --- | COLLISION: UNKNOWN\n" +
        "CALIB: TCP --- | BASE ---";

    public static string FormatBadge(bool freshAndConfigured, ScanStateSnapshotDto? ss)
    {
        if (!freshAndConfigured || ss is not { Configured: true }) return UnknownBadge;
        if (!ss.PerceptionConfigured) return "PERCEPTION: UNCONFIGURED (MANUAL)";
        if (!ss.PerceptionOnline) return "PERCEPTION: OFFLINE (MANUAL FALLBACK)";
        if (ss.HasProposal && ss.ReviewStatus == "proposal")
            return string.Format(CultureInfo.InvariantCulture, "PROPOSAL READY ({0:F0}%)", ss.Confidence * 100.0);
        return $"PERCEPTION: ONLINE ({ss.ReviewStatus.ToUpperInvariant()})";
    }

    public static string FormatReadout(bool freshAndConfigured, ScanStateSnapshotDto? ss, CalibrationStateSnapshotDto? cs)
    {
        if (!freshAndConfigured || ss is not { Configured: true }) return UnknownReadout;
        string pState = !ss.PerceptionConfigured ? "UNCONFIGURED (MANUAL)"
            : (ss.PerceptionOnline ? "ONLINE" : "OFFLINE (MANUAL FALLBACK)");
        string propLine = ss.HasProposal
            ? string.Format(CultureInfo.InvariantCulture, "{0} [{1}] | CONF {2:F0}% | RMS {3:F2} mm | PTS {4}",
                ss.ProposalId, ss.WorkpieceFrameId, ss.Confidence * 100.0, ss.RmsResidualMm, ss.SeamPointCount)
            : $"NONE ({ss.ReviewStatus.ToUpperInvariant()}) | SCENE REV {ss.SceneRevision}";
        string colLine = string.IsNullOrEmpty(ss.LastCollidingId)
            ? ss.LastCollisionVerdict : $"{ss.LastCollisionVerdict} ({ss.LastCollidingId})";
        string calibLine = cs is not { Configured: true } ? "TCP: --- | BASE: ---"
            : string.Format(CultureInfo.InvariantCulture, "TCP: {0} ({1} pts{2}) | BASE: {3} (rev {4})",
                string.IsNullOrEmpty(cs.TcpId) ? "none" : cs.TcpId, cs.TcpPointsRecorded,
                cs.LastTcpValid ? $", RMS {cs.LastTcpRmsMm:F2}mm" : "",
                string.IsNullOrEmpty(cs.BaseFrameId) ? "none" : cs.BaseFrameId, cs.FrameRevision);
        return $"PERCEPTION: {pState} | COLLISION: {colLine}\nPROPOSAL: {propLine}\n{calibLine}";
    }

    public static bool IsValidTcpCalibArgs(string? tcpId, double maxRmsMm)
        => IsSafeNonBaseId(tcpId, allowBase: false) && double.IsFinite(maxRmsMm) && maxRmsMm > 0.0 && maxRmsMm <= 20.0;

    public static bool IsValidBaseFrameId(string? frameId) => IsSafeNonBaseId(frameId, allowBase: false);

    public static bool IsValidScanArgs(string? workpieceFrameId, double seamLengthMm)
        => IsSafeNonBaseId(workpieceFrameId, allowBase: false) && double.IsFinite(seamLengthMm) && seamLengthMm >= 5.0 && seamLengthMm <= 2000.0;

    public static bool IsSafeNonBaseId(string? s, bool allowBase = false)
    {
        if (string.IsNullOrEmpty(s) || s.Length > 128 || (!allowBase && s == "base")) return false;
        string u = s.ToUpperInvariant();
        if (u is "CON" or "PRN" or "AUX" or "NUL" ||
            (u.Length == 4 && (u.StartsWith("COM", StringComparison.Ordinal) || u.StartsWith("LPT", StringComparison.Ordinal)) && u[3] is >= '1' and <= '9'))
            return false;
        foreach (char c in s) if (!(char.IsAsciiLetterOrDigit(c) || c is '_' or '-')) return false;
        return true;
    }
}
