using System.Globalization;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed record CadSeamCandidateDto(string SeamId, string JointKind, bool IsAccessible, double LengthMm, double NormalZ);
public sealed record MultiSeamCadZoneStateDto(
    bool Configured, bool PerceptionConfigured, bool PerceptionOnline, ulong ZoneRevision, bool ZoneCorrupt,
    int CartesianZoneCount, int AxisZoneCount, string LastZoneVerdict, int LastViolatedZoneId,
    bool ExtRoot4PinCalibrated, double ExtRootRmsMm, double ExtRootMaxErrMm, double[] ExtRootPinFaceplateMm, double[] TBasePosroot,
    bool HasCadProposal, string CadReviewStatus, string CadProposalId, string CadAssemblyId, string CadWorkpieceFrameId,
    int CadTotalCandidates, int CadAccessibleCount, int CadOccludedCount, int AcceptedSeamCount,
    bool MultiSeamArmed, string MultiSeamJobId, int MultiSeamWindowCount, double MultiSeamAirTravelMm, double MultiSeamMaxGravityDeg,
    double LastJogLockedErrMm, double LastJogMaxTcpMmS);

public static class CadMultiSeamZoneSupervisionFormatter
{
    public const string UnknownBadge = "CAD MULTI-SEAM: UNKNOWN", UnknownZoneBadge = "ZONES: UNKNOWN";
    public const string UnknownReadout = "CAD MULTI-SEAM: UNKNOWN (TELEMETRY OFFLINE / STALE)\nZONES: UNKNOWN | 4-PIN ROOT: UNKNOWN";

    public static string FormatZoneBadge(bool freshAndConfigured, MultiSeamCadZoneStateDto? s)
        => (!freshAndConfigured || s is not { Configured: true }) ? UnknownZoneBadge
            : s.ZoneCorrupt ? "ZONES: CORRUPT!" : s.LastZoneVerdict != "CLEAR" ? $"ZONES: VIOLATION #{s.LastViolatedZoneId}!"
            : (s.CartesianZoneCount + s.AxisZoneCount) == 0 ? "ZONES: CLEAR (0)" : $"ZONES: ACTIVE ({s.CartesianZoneCount}C/{s.AxisZoneCount}A)";
    public static string FormatBadge(bool freshAndConfigured, MultiSeamCadZoneStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownBadge;
        if (s.ZoneCorrupt) return "CAD MULTI-SEAM: ZONE CORRUPT!";
        if (s.LastZoneVerdict != "CLEAR") return "CAD MULTI-SEAM: ZONE VIOLATION!";
        if (s.HasCadProposal) return "CAD MULTI-SEAM: PENDING REVIEW";
        if (s.PerceptionConfigured && !s.PerceptionOnline) return "CAD MULTI-SEAM: PERCEPTION OFFLINE";
        if (s.MultiSeamArmed) return $"CAD MULTI-SEAM: ARMED ({s.MultiSeamWindowCount} SEAMS)";
        return s.CadReviewStatus switch { "accepted" => $"CAD MULTI-SEAM: ACCEPTED ({s.AcceptedSeamCount})", "rejected" => "CAD MULTI-SEAM: REJECTED", _ => "CAD MULTI-SEAM: IDLE" };
    }
    public static string FormatReadout(bool freshAndConfigured, MultiSeamCadZoneStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownReadout;
        string zn = s.ZoneCorrupt ? "CORRUPT! (MOTION LOCKED)" : string.Format(CultureInfo.InvariantCulture, "REV {0} ({1}C/{2}A, {3})", s.ZoneRevision, s.CartesianZoneCount, s.AxisZoneCount, s.LastZoneVerdict);
        string p4 = s.ExtRoot4PinCalibrated ? string.Format(CultureInfo.InvariantCulture, "4-PIN OK (RMS {0:F3}mm, MAX {1:F3}mm)", s.ExtRootRmsMm, s.ExtRootMaxErrMm) : "4-PIN UNCALIBRATED";
        string cad = s.HasCadProposal ? string.Format(CultureInfo.InvariantCulture, "PROPOSAL [{0}] {1}/{2} ACC ({3} OCC)", s.CadWorkpieceFrameId, s.CadAccessibleCount, s.CadTotalCandidates, s.CadOccludedCount)
            : (s.MultiSeamArmed ? string.Format(CultureInfo.InvariantCulture, "ARMED [{0}] {1}W | AIR {2:F1}mm | GRAV {3:F2}deg", s.MultiSeamJobId, s.MultiSeamWindowCount, s.MultiSeamAirTravelMm, s.MultiSeamMaxGravityDeg)
            : $"CAD: {s.CadReviewStatus.ToUpperInvariant()} ({s.AcceptedSeamCount} SEAMS)");
        return $"ZONES: {zn} | {p4}\n{cad} | JOG ERR: {s.LastJogLockedErrMm.ToString("F3", CultureInfo.InvariantCulture)}mm";
    }
    private static bool JStr(JsonNode? n, out string s) { s = ""; return n is JsonValue v && v.TryGetValue<string>(out var r) && r is not null && (s = r) is not null; }
    private static bool OptJBool(JsonObject o, string k) => !o.ContainsKey(k) || (o[k] is JsonValue v && v.TryGetValue<bool>(out _));
    private static bool ValidUnit3(JsonNode? n) => n is JsonArray a && a.Count == 3 && Workcell6dSupervisionFormatter.TryJsonDouble(a[0], out double x) &&
        Workcell6dSupervisionFormatter.TryJsonDouble(a[1], out double y) && Workcell6dSupervisionFormatter.TryJsonDouble(a[2], out double z) && Math.Abs(Math.Sqrt(x * x + y * y + z * z) - 1.0) <= 0.01;
    public static bool IsValidWorkspaceZoneArgs(JsonArray? cartZones, JsonArray? axisZones)
    {
        if ((cartZones is null && axisZones is null) || (cartZones is { Count: > 8 }) || (axisZones is { Count: > 8 })) return false;
        static bool ValidBounds(JsonNode? minN, JsonNode? maxN, int len, double cap)
        {
            if (minN is not JsonArray mn || maxN is not JsonArray mx || mn.Count != len || mx.Count != len) return false;
            for (int i = 0; i < len; i++)
                if (!Workcell6dSupervisionFormatter.TryJsonDouble(mn[i], out double a) || !Workcell6dSupervisionFormatter.TryJsonDouble(mx[i], out double b) || Math.Abs(a) > cap || Math.Abs(b) > cap || a > b) return false;
            return true;
        }
        if (cartZones is not null)
            foreach (var n in cartZones)
                if (n is not JsonObject o || !Workcell6dSupervisionFormatter.TryJsonDouble(o["id"], out double id) || id is < 1 or > 255 || id != Math.Floor(id) ||
                    !JStr(o["mode"], out var cmd) || cmd is not ("DISABLED" or "INSIDE_STOP" or "OUTSIDE_STOP" or "INSIDE_PERMITTED") || !OptJBool(o, "check_flange_and_wrist") ||
                    o["origin_xyz_mm"] is not JsonArray ox || ox.Count != 3 || ox.Any(c => !Workcell6dSupervisionFormatter.TryJsonDouble(c, out double v) || Math.Abs(v) > 1e5) ||
                    o["origin_rpy_rad"] is not JsonArray orp || orp.Count != 3 || orp.Any(c => !Workcell6dSupervisionFormatter.TryJsonDouble(c, out double v) || Math.Abs(v) > 10.0) ||
                    !ValidBounds(o["min_xyz_mm"], o["max_xyz_mm"], 3, 1e5)) return false;
        if (axisZones is not null)
            foreach (var n in axisZones)
                if (n is not JsonObject o || !Workcell6dSupervisionFormatter.TryJsonDouble(o["id"], out double id) || id is < 1 or > 255 || id != Math.Floor(id) ||
                    !JStr(o["mode"], out var amd) || amd is not ("DISABLED" or "INSIDE_STOP" or "OUTSIDE_STOP" or "INSIDE_PERMITTED") ||
                    !Workcell6dSupervisionFormatter.TryJsonDouble(o["axis_mask"], out double mk) || mk is < 0 or > 0x7FF || mk != Math.Floor(mk) ||
                    !ValidBounds(o["min_rad"], o["max_rad"], 11, 20.0)) return false;
        return true;
    }
    public static bool IsValidExtRoot4PinArgs(JsonArray? q8Deg, JsonArray? tcpBaseMm, JsonArray? extDeg, double maxRmsMm, double maxErrMm)
        => double.IsFinite(maxRmsMm) && maxRmsMm is > 0.0 and <= 20.0 && double.IsFinite(maxErrMm) && maxErrMm >= maxRmsMm && maxErrMm <= 40.0 &&
           ((q8Deg is not null && tcpBaseMm is null && extDeg is null && Workcell6dSupervisionFormatter.IsValidJsonArrSeq(q8Deg, 8, 4, 32, 720.0)) ||
            (q8Deg is null && tcpBaseMm is not null && extDeg is not null && Workcell6dSupervisionFormatter.IsValidJsonArrSeq(tcpBaseMm, 3, 4, 32, 1e5) &&
             Workcell6dSupervisionFormatter.IsValidJsonArrSeq(extDeg, 2, tcpBaseMm.Count, tcpBaseMm.Count, 720.0)));
    public static bool IsValidExtractCadArgs(string? wpFrameId, string? preset, double scale, double minLenMm, double minOpenDeg)
        => ScanSupervisionFormatter.IsSafeNonBaseId(wpFrameId, allowBase: false) && ScanSupervisionFormatter.IsSafeNonBaseId(preset, allowBase: true) &&
           double.IsFinite(scale) && scale is >= 0.1 and <= 5.0 && double.IsFinite(minLenMm) && minLenMm is >= 2.0 and <= 500.0 && double.IsFinite(minOpenDeg) && minOpenDeg is >= 5.0 and <= 89.0;
    public static bool IsValidMultiSeamPlanArgs(string? jobId, string? seqMode, double bridgeMm, double standoffMm, int minBridgeSteps, double? speedMmS, JsonArray? seams)
        => ScanSupervisionFormatter.IsSafeNonBaseId(jobId, allowBase: false) && seqMode is "OPTIMAL_TSP" or "SYMMETRIC_ALTERNATING" &&
           double.IsFinite(bridgeMm) && bridgeMm is >= 15.0 and <= 400.0 && double.IsFinite(standoffMm) && standoffMm is >= 5.0 and <= 150.0 &&
           minBridgeSteps is >= 20 and <= 5000 && (speedMmS is null || (double.IsFinite(speedMmS.Value) && speedMmS.Value is > 0.0 and <= 1500.0)) &&
           (seams is null || (seams.Count is >= 2 and <= 12 && seams.All(s => s is JsonObject so && JStr(so["seam_id"], out var sid) && ScanSupervisionFormatter.IsSafeNonBaseId(sid, true) && OptJBool(so, "reversible") && ValidUnit3(so["surface_normal_wp"]) && Workcell6dSupervisionFormatter.IsValidJsonArrSeq(so["points_wp_mm"] as JsonArray, 3, 2, 128, 1e5))));
    public static bool IsValidCoordinatedJogArgs(string? mode, double dE1Deg, double dE2Deg, double durS, double scale, double[]? twistWp, double[]? nrmWp)
        => ((mode == "LOCKED_TCP_POSITIONER" && (dE1Deg != 0.0 || dE2Deg != 0.0) && twistWp is null) ||
            (mode == "WORKPIECE_TWIST" && twistWp is { Length: 6 } && twistWp.All(v => double.IsFinite(v) && Math.Abs(v) <= 250.0) && twistWp.Any(v => v != 0.0))) &&
           double.IsFinite(dE1Deg) && Math.Abs(dE1Deg) <= 45.0 && double.IsFinite(dE2Deg) && Math.Abs(dE2Deg) <= 45.0 &&
           double.IsFinite(durS) && durS is >= 0.05 and <= 2.0 && double.IsFinite(scale) && scale is > 0.0 and <= 0.25 &&
           (nrmWp is null || (nrmWp.Length == 3 && nrmWp.All(double.IsFinite) && Math.Abs(Math.Sqrt(nrmWp[0] * nrmWp[0] + nrmWp[1] * nrmWp[1] + nrmWp[2] * nrmWp[2]) - 1.0) <= 0.01));
}
