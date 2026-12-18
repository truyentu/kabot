using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed record ExternalAxisItemDto(
    int Index, string Name, string Type, double QRad, double QDeg, double QdRadS, double QMinRad, double QMaxRad, double QMm = 0.0);

public sealed record ExternalAxesStateDto(
    bool Configured, int ExtAxisCount, IReadOnlyList<ExternalAxisItemDto> Axes,
    string CalibPhase, string CalibState, bool CalibCorrupt, int PointsRecorded, int PointsRequired,
    bool BaseCalibrated, bool WorkpieceCalibrated, bool Verified, double MaxVerifyDeviationMm, ulong CalibRevision,
    string RtcpJobState, string RtcpJobId, double MaxGravityResidualDeg, string LastCollisionVerdict, string LastCollidingId);

public static class PositionerSupervisionFormatter
{
    public const string UnknownBadge = "EXT AXES: UNKNOWN", NoneBadge = "EXT AXES: NONE (6-DOF)";
    public const string UnknownReadout = "EXT AXES: UNKNOWN (TELEMETRY OFFLINE / STALE)\nCALIB: --- | RTCP: UNKNOWN | PA/1G: ---";

    public static string FormatBadge(bool freshAndConfigured, ExternalAxesStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownBadge;
        if (s.CalibCorrupt || s.CalibState == "CALIB_ERROR") return "POS CALIB ERROR!";
        if (s.ExtAxisCount == 0) return NoneBadge;
        if (s.LastCollisionVerdict != "CLEAR") return $"RTCP BLOCKED ({s.LastCollisionVerdict})";
        if (s.RtcpJobState is "RUNNING" or "PAUSED") return $"RTCP {s.RtcpJobState}";
        return s.CalibState == "IN_PROGRESS" ? $"POS CALIB ({s.CalibPhase})" : (s.Verified ? $"EXT {s.ExtAxisCount}-AXIS | VERIFIED" : $"EXT {s.ExtAxisCount}-AXIS | UNVERIFIED");
    }

    public static string FormatReadout(bool freshAndConfigured, ExternalAxesStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownReadout;
        if (s.ExtAxisCount == 0 && !s.CalibCorrupt && s.CalibState != "CALIB_ERROR") return "EXT AXES: NONE (6-AXIS CELL) | RTCP: INACTIVE";
        var sb = new StringBuilder(192);
        for (int i = 0; i < s.Axes.Count; i++)
        {
            var ax = s.Axes[i];
            if (ax.Type == "prismatic")
                sb.AppendFormat(CultureInfo.InvariantCulture, "{0} (J{1}): {2,7:F2} mm | {3,6:F2} mm/s\n", ax.Name, ax.Index + 1, ax.QMm, HmiUnits.MetersToMm(ax.QdRadS));
            else
                sb.AppendFormat(CultureInfo.InvariantCulture, "{0} (J{1}): {2,7:F2} deg | {3,6:F2} deg/s\n", ax.Name, ax.Index + 1, ax.QDeg, HmiUnits.RadToDeg(ax.QdRadS));
        }
        string ver = s.CalibCorrupt ? "CORRUPT!" : s.CalibState == "CALIB_ERROR" ? "CALIB_ERROR!" : s.CalibState == "IN_PROGRESS" ? "IN_PROGRESS" : s.Verified ? string.Format(CultureInfo.InvariantCulture, "OK {0:F3}mm", s.MaxVerifyDeviationMm) : "UNVERIFIED";
        string jid = string.IsNullOrEmpty(s.RtcpJobId) ? "" : $" [{s.RtcpJobId}]";
        sb.AppendFormat(CultureInfo.InvariantCulture, "CALIB: {0}/{1} ({2}/{3}) | VERIFY: {4} (rev {5})\nRTCP: {6}{7} | PA/1G: {8:F2} deg | COL: {9}", s.CalibPhase, s.CalibState, s.PointsRecorded, s.PointsRequired, ver, s.CalibRevision, s.RtcpJobState, jid, s.MaxGravityResidualDeg, s.LastCollisionVerdict);
        return sb.ToString();
    }

    public static bool IsValidPositionerAngleArgs(double e1Deg, double e2Deg, double speedScale)
        => double.IsFinite(e1Deg) && Math.Abs(e1Deg) <= 720.0 && double.IsFinite(e2Deg) && Math.Abs(e2Deg) <= 720.0 &&
           double.IsFinite(speedScale) && speedScale > 0.0 && speedScale <= 0.25;

    public static bool IsValidPosCalibArgs(string? phase, double verifyToleranceMm, int verifyPoints)
        => phase is "POSITIONER_BASE" or "WORKPIECE_FRAME" or "VERIFICATION" &&
           double.IsFinite(verifyToleranceMm) && verifyToleranceMm is > 0.0 and <= 50.0 && verifyPoints is >= 2 and <= 32;

    public static bool IsValidRtcpPlanArgs(JsonArray? seamPointsWpMm, double[]? seamNormalWp, double? travelSpeedMmS, JsonArray? pointNormalsWp)
    {
        static bool ValidVec(double x, double y, double z, double maxNorm, bool unitReq)
        {
            if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z)) return false;
            double n = Math.Sqrt(x * x + y * y + z * z);
            return double.IsFinite(n) && n <= maxNorm && (!unitReq || Math.Abs(n - 1.0) <= 1e-2);
        }
        static bool TryJsonVec3(JsonNode? node, double maxNorm, bool unitReq)
        {
            if (node is not JsonArray a || a.Count != 3) return false;
            double[] v = new double[3];
            for (int i = 0; i < 3; i++)
            {
                if (a[i] is not JsonValue jv) return false;
                bool ok = jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out v[i]))
                    : (jv.TryGetValue(out v[i]) || (jv.TryGetValue(out long lv) && (v[i] = lv) == lv) || (jv.TryGetValue(out int iv) && (v[i] = iv) == iv));
                if (!ok) return false;
            }
            return ValidVec(v[0], v[1], v[2], maxNorm, unitReq);
        }
        if (seamPointsWpMm is not { Count: >= 2 and <= 256 } || seamNormalWp is not { Length: 3 } ||
            !ValidVec(seamNormalWp[0], seamNormalWp[1], seamNormalWp[2], 2.0, true)) return false;
        if (travelSpeedMmS is { } ts && (!double.IsFinite(ts) || ts is <= 0.0 or > 2000.0)) return false;
        foreach (var pt in seamPointsWpMm) if (!TryJsonVec3(pt, 1.0e5, false)) return false;
        if (pointNormalsWp is null) return true;
        if (pointNormalsWp.Count != seamPointsWpMm.Count) return false;
        foreach (var nv in pointNormalsWp) if (!TryJsonVec3(nv, 2.0, true)) return false;
        return true;
    }
}
