using System.Globalization;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed record Workcell6dStateDto(
    bool Configured, bool PerceptionConfigured, bool PerceptionOnline, string SensorId,
    bool HandEyeCalibrated, bool HandEyeCorrupt, bool HandEyeSynced, ulong HandEyeRevision,
    double HandEyeRmsMm, double HandEyeRotDeg, double[] TFlangeSensor,
    bool LastAbcValid, string LastAbcTcpId, double[] LastAbcRpyRad,
    bool LastBase4Valid, string LastBase4FrameId, double LastBase4RmsMm,
    bool HasPoseProposal, string PoseReviewStatus, string PoseProposalId, string WorkpieceFrameId,
    double PoseRmsMm, double PoseInlierRatio, double PoseConfidence, double[] TBaseWorkpiece,
    bool DpArmed, double LastDpCost, double LastDpMaxGravityDeg, double LastDpMinSigma,
    bool LastDpUsedNumericalIk, string LastCollisionVerdict, string LastCollidingId);

public static class Workcell6dSupervisionFormatter
{
    public const string UnknownBadge = "WORKPIECE 6D: UNKNOWN", UnknownHandEyeBadge = "HAND-EYE: UNKNOWN";
    public const string UnknownReadout = "WORKPIECE 6D: UNKNOWN (TELEMETRY OFFLINE / STALE)\nHAND-EYE: UNKNOWN | DP RTCP: UNKNOWN";

    public static string FormatHandEyeBadge(bool freshAndConfigured, Workcell6dStateDto? s)
        => (!freshAndConfigured || s is not { Configured: true }) ? UnknownHandEyeBadge
            : s.HandEyeCorrupt ? "HAND-EYE: CORRUPT!"
            : !s.HandEyeCalibrated ? "HAND-EYE: UNCALIBRATED"
            : (s.HandEyeSynced ? "HAND-EYE: CALIBRATED [SYNC]" : "HAND-EYE: CALIBRATED [LOCAL]");

    public static string FormatBadge(bool freshAndConfigured, Workcell6dStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownBadge;
        if (s.HandEyeCorrupt) return "WORKPIECE 6D: CALIB CORRUPT!";
        if (s.LastCollisionVerdict != "CLEAR") return $"WORKPIECE 6D: {s.LastCollisionVerdict}!";
        if (s.HasPoseProposal) return "WORKPIECE 6D: PENDING REVIEW";
        if (s.PerceptionConfigured && !s.PerceptionOnline) return "WORKPIECE 6D: PERCEPTION OFFLINE";
        if (s.DpArmed) return "WORKPIECE 6D: DP RTCP ARMED";
        return s.PoseReviewStatus switch { "accepted" => "WORKPIECE 6D: ACCEPTED", "rejected" => "WORKPIECE 6D: REJECTED", _ => "WORKPIECE 6D: IDLE" };
    }

    public static string FormatReadout(bool freshAndConfigured, Workcell6dStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownReadout;
        string he = s.HandEyeCorrupt ? "CORRUPT! (MOTION LOCKED)"
            : s.HandEyeCalibrated ? string.Format(CultureInfo.InvariantCulture, "CALIBRATED ({0}, RMS {1:F2}mm, {2:F2}deg, rev {3})", s.HandEyeSynced ? "SYNC" : "LOCAL", s.HandEyeRmsMm, s.HandEyeRotDeg, s.HandEyeRevision)
            : "UNCALIBRATED";
        string pose = s.HasPoseProposal || s.PoseReviewStatus == "accepted"
            ? string.Format(CultureInfo.InvariantCulture, "{0} [{1}] RMS {2:F2}mm | INL {3:F0}% | CONF {4:F0}%", s.PoseReviewStatus.ToUpperInvariant(), s.WorkpieceFrameId, s.PoseRmsMm, s.PoseInlierRatio * 100.0, s.PoseConfidence * 100.0)
            : $"NONE ({s.PoseReviewStatus.ToUpperInvariant()})";
        string dp = s.DpArmed
            ? string.Format(CultureInfo.InvariantCulture, "ARMED (COST {0:F2}, GRAV {1:F2}deg, SIG {2:F3}, {3})", s.LastDpCost, s.LastDpMaxGravityDeg, s.LastDpMinSigma, s.LastDpUsedNumericalIk ? "NUM" : "ANA")
            : "IDLE";
        return $"HE: {he}\n6D POSE: {pose} | COL: {s.LastCollisionVerdict}\nDP RTCP: {dp}";
    }

    public static bool IsValidRigid16(double[]? m)
    {
        if (m is not { Length: 16 } || m.Any(v => !double.IsFinite(v)) || Math.Abs(m[12]) > 1e-6 || Math.Abs(m[13]) > 1e-6 || Math.Abs(m[14]) > 1e-6 || Math.Abs(m[15] - 1.0) > 1e-6) return false;
        if (Math.Sqrt(m[3] * m[3] + m[7] * m[7] + m[11] * m[11]) > 1e6) return false;
        for (int c0 = 0; c0 < 3; c0++)
            for (int c1 = c0; c1 < 3; c1++)
                if (Math.Abs(m[c0] * m[c1] + m[4 + c0] * m[4 + c1] + m[8 + c0] * m[8 + c1] - (c0 == c1 ? 1.0 : 0.0)) > 1e-3) return false;
        double det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
        return Math.Abs(det - 1.0) <= 1e-3;
    }

    public static bool IsValidTcpAbcArgs(string? tcpId, double[]? qRefDeg, double[]? qNegXDeg, double[]? qNegYDeg, double[]? preservedXyzMm)
    {
        static bool OkQ(double[]? q) => q is { Length: 6 } && q.All(v => double.IsFinite(v) && Math.Abs(v) <= 720.0);
        return ScanSupervisionFormatter.IsSafeNonBaseId(tcpId, allowBase: false) && OkQ(qRefDeg) && OkQ(qNegXDeg) && OkQ(qNegYDeg) &&
               (preservedXyzMm is null || (preservedXyzMm.Length == 3 && preservedXyzMm.All(v => double.IsFinite(v) && Math.Abs(v) <= 1e5)));
    }

    public static bool IsValidLocate6dArgs(string? wpFrameId, double cadL, double cadW, double cadH, double outlierRatio)
        => ScanSupervisionFormatter.IsSafeNonBaseId(wpFrameId, allowBase: false) && double.IsFinite(cadL) && cadL is >= 20.0 and <= 1000.0 &&
           double.IsFinite(cadW) && cadW is >= 20.0 and <= 1000.0 && double.IsFinite(cadH) && cadH is >= 20.0 and <= 1000.0 && double.IsFinite(outlierRatio) && outlierRatio is >= 0.0 and <= 0.45;

    public static bool TryJsonDouble(JsonNode? n, out double v)
    {
        v = 0; if (n is not JsonValue jv) return false;
        bool ok = jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out v))
            : (jv.TryGetValue(out v) || (jv.TryGetValue(out long lv) && (v = lv) == lv) || (jv.TryGetValue(out int iv) && (v = iv) == iv));
        return ok && double.IsFinite(v);
    }

    public static bool IsValidJsonArrSeq(JsonArray? arr, int elemLen, int minCount, int maxCount, double maxAbs = 1e6)
    {
        if (arr is null || arr.Count < minCount || arr.Count > maxCount) return false;
        foreach (var item in arr)
            if (item is not JsonArray row || row.Count != elemLen || row.Any(c => !TryJsonDouble(c, out double v) || Math.Abs(v) > maxAbs)) return false;
        return true;
    }
}
