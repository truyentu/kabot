using System.Globalization;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed record Wave7CellSplineStateDto(
    bool Configured, bool PerceptionConfigured, bool PerceptionOnline, string ActiveTcpId,
    bool PayloadStaged, bool PayloadCorrupt, bool PayloadVerified, bool PayloadGateOk,
    string PayloadStatus, ulong PayloadRevision, double PayloadMassKg, double PayloadVelocityScale, double PayloadAccelJerkScale,
    bool UserSafClosed, bool AutExtEnabled, bool AutExtConfigured, string AutExtFaultCode,
    bool PeriRdy, bool Stopmess, bool ProAct, bool PgnoReq, int DecodedPgno, string SelectedJobId,
    bool HasGrooveProposal, string GrooveReviewStatus, string GrooveProposalId, string GrooveSeamId,
    string GrooveWorkpieceFrameId, int GroovePassCount, double GrooveArcLengthMm, double GrooveMaxRootGapMm,
    bool SplineMultipassArmed, string SplineJobId, int SplineWindowCount, double SplineArcLengthMm,
    bool CanRetraceOrRestart, int HaltedStep, int OverlapStep, bool BackwardWarningAcked, bool OverlapReady, double LastRetraceMm,
    string LastBundleId, string LastBundleManifestSha256);

public static class Wave7CellSplineSupervisionFormatter
{
    public const string UnknownBadge = "WAVE 7: UNKNOWN", UnknownPayloadBadge = "PAYLOAD: UNKNOWN";
    public const string UnknownReadout = "WAVE 7: UNKNOWN (TELEMETRY OFFLINE / STALE)\nPAYLOAD: UNKNOWN | $USER_SAF / AUT EXT: UNKNOWN";

    public static string FormatPayloadBadge(bool freshAndConfigured, Wave7CellSplineStateDto? s)
        => (!freshAndConfigured || s is not { Configured: true }) ? UnknownPayloadBadge
            : s.PayloadCorrupt ? "PAYLOAD: CORRUPT!"
            : !s.PayloadGateOk ? $"PAYLOAD: BLOCKED ({s.PayloadStatus})"
            : !s.PayloadStaged ? "PAYLOAD: DEFAULT (x1.00)"
            : string.Format(CultureInfo.InvariantCulture, "PAYLOAD: OK ({0:F1}kg x{1:F2})", s.PayloadMassKg, s.PayloadVelocityScale);

    public static string FormatBadge(bool freshAndConfigured, Wave7CellSplineStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownBadge;
        if (s.PayloadCorrupt) return "WAVE 7: PAYLOAD CORRUPT!";
        if (!s.PayloadGateOk) return "WAVE 7: PAYLOAD BLOCKED!";
        if (s.HasGrooveProposal) return "WAVE 7: GROOVE PENDING REVIEW";
        if (s.PerceptionConfigured && !s.PerceptionOnline) return "WAVE 7: PERCEPTION OFFLINE";
        if (s.SplineMultipassArmed) return $"WAVE 7: SPLINE ARMED ({s.SplineWindowCount}W)";
        if (s.CanRetraceOrRestart) return s.BackwardWarningAcked ? "WAVE 7: BWD ARMED (T1)" : "WAVE 7: RETRACE READY";
        if (s.ProAct) return "WAVE 7: AUT EXT ACTIVE";
        if (!s.UserSafClosed) return "WAVE 7: $USER_SAF OPEN!";
        return s.GrooveReviewStatus switch { "accepted" => $"WAVE 7: GROOVE ACCEPTED ({s.GroovePassCount}P)", "rejected" => "WAVE 7: GROOVE REJECTED", _ => "WAVE 7: IDLE" };
    }

    public static string FormatReadout(bool freshAndConfigured, Wave7CellSplineStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownReadout;
        string pl = s.PayloadCorrupt ? "CORRUPT! (LOCKED)" : !s.PayloadGateOk ? $"BLOCKED ({s.PayloadStatus})"
            : !s.PayloadStaged ? "DEFAULT (x1.00)" : string.Format(CultureInfo.InvariantCulture, "{0:F1}kg (V x{1:F2} A x{2:F2})", s.PayloadMassKg, s.PayloadVelocityScale, s.PayloadAccelJerkScale);
        string cell = $"$USER_SAF={(s.UserSafClosed ? "CLOSED" : "OPEN!")} | AUT_EXT={(s.AutExtEnabled ? s.AutExtFaultCode : "OFF")}";
        string gr = s.HasGrooveProposal ? string.Format(CultureInfo.InvariantCulture, "GROOVE [{0}] {1}P {2:F1}mm", s.GrooveWorkpieceFrameId, s.GroovePassCount, s.GrooveArcLengthMm)
            : s.SplineMultipassArmed ? string.Format(CultureInfo.InvariantCulture, "SPLINE [{0}] {1}W {2:F1}mm", s.SplineJobId, s.SplineWindowCount, s.SplineArcLengthMm)
            : s.CanRetraceOrRestart ? $"RETRACE STEP {s.HaltedStep} (ACK={(s.BackwardWarningAcked ? "YES" : "NO")})"
            : $"GROOVE: {s.GrooveReviewStatus.ToUpperInvariant()}";
        string bd = s.LastBundleId.Length > 0 ? $"BUNDLE: {s.LastBundleId}" : "BUNDLE: NONE";
        return $"PAYLOAD: {pl} | {cell}\n{gr} | {bd}";
    }

    public static bool IsValidToolPayloadArgs(string? tcpId, double massKg, double[]? cogMm, double[]? inertia, double? rMass, double? rMom, double? rIn)
    {
        if ((tcpId is not null && !ScanSupervisionFormatter.IsSafeNonBaseId(tcpId, true)) || !double.IsFinite(massKg) || massKg is < 0.0 or > 500.0 ||
            cogMm is not { Length: 3 } || cogMm.Any(v => !double.IsFinite(v) || Math.Abs(v) > 5000.0) ||
            inertia is not { Length: 3 } || inertia.Any(v => !double.IsFinite(v) || v is < 0.0 or > 500.0) ||
            (rMass is { } rm && (!double.IsFinite(rm) || rm is <= 0.0 or > 1e5)) ||
            (rMom is { } mm && (!double.IsFinite(mm) || mm is <= 0.0 or > 1e5)) ||
            (rIn is { } ri && (!double.IsFinite(ri) || ri is <= 0.0 or > 1e5))) return false;
        double jx = inertia[0], jy = inertia[1], jz = inertia[2];
        return !(massKg == 0.0 && (jx > 1e-12 || jy > 1e-12 || jz > 1e-12)) && jx + jy + 1e-12 >= jz && jy + jz + 1e-12 >= jx && jz + jx + 1e-12 >= jy;
    }

    public static bool IsValidAutExtArgs(bool? usaf, bool? en, int? meIdx, bool? chkMe, string? pType, int? pLen, string? pPar, JsonArray? allow)
    {
        if (usaf is null && en is null && meIdx is null && chkMe is null && pType is null && pLen is null && pPar is null && allow is null) return false;
        if ((meIdx is { } mi && mi is < 1 or > 4096) || (pType is not null && pType is not ("BINARY" or "BCD" or "ONE_OF_N")) ||
            (pLen is { } pl && pl is < 1 or > 16) || (pPar is not null && pPar is not ("NONE" or "EVEN" or "ODD")) || allow is { Count: > 32 }) return false;
        if (allow is not null)
            foreach (var n in allow)
                if (n is not JsonObject o || !Workcell6dSupervisionFormatter.TryJsonDouble(o["pgno"], out double pg) || pg is < 1 or > 65535 || pg != Math.Floor(pg) ||
                    o["job_id"] is not JsonValue jv || !jv.TryGetValue<string>(out var jid) || !ScanSupervisionFormatter.IsSafeNonBaseId(jid, true)) return false;
        return true;
    }

    public static bool IsValidAnalyzeGrooveArgs(string? wpf, string? seamId, string? preset, int stations, double radMm, double sweepDeg, double depthMm, double gapMm, double areaMm2)
        => ScanSupervisionFormatter.IsSafeNonBaseId(wpf, false) && ScanSupervisionFormatter.IsSafeNonBaseId(seamId, true) && ScanSupervisionFormatter.IsSafeNonBaseId(preset, true) &&
           stations is >= 3 and <= 32 && double.IsFinite(radMm) && radMm is >= 20.0 and <= 5000.0 && double.IsFinite(sweepDeg) && sweepDeg is >= 5.0 and <= 180.0 &&
           double.IsFinite(depthMm) && depthMm is >= 1.5 and <= 40.0 && double.IsFinite(gapMm) && gapMm is >= 0.0 and <= 15.0 && double.IsFinite(areaMm2) && areaMm2 is >= 2.0 and <= 80.0;

    public static bool IsValidSplinePlanArgs(string? jobId, double standoffMm, double bridgeMm, int minBridgeSteps, double? speedMmS, JsonArray? knots, double[]? nrm, JsonArray? passes)
        => ScanSupervisionFormatter.IsSafeNonBaseId(jobId, false) && double.IsFinite(standoffMm) && standoffMm is >= 5.0 and <= 150.0 &&
           double.IsFinite(bridgeMm) && bridgeMm is >= 15.0 and <= 400.0 && minBridgeSteps is >= 20 and <= 5000 &&
           (speedMmS is null || (double.IsFinite(speedMmS.Value) && speedMmS.Value is > 0.0 and <= 1500.0)) && ((knots is null) == (nrm is null)) &&
           (knots is null || (Workcell6dSupervisionFormatter.IsValidJsonArrSeq(knots, 3, 4, 64, 1e5) && nrm is { Length: 3 } && nrm.All(double.IsFinite) &&
            Math.Abs(Math.Sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]) - 1.0) <= 0.01)) &&
           (passes is null || (knots is not null && passes.Count is >= 1 and <= 8 && passes.All(n => n is JsonObject o && o["role"] is JsonValue rv && rv.TryGetValue<string>(out var rs) && rs is "ROOT" or "FILL" or "CAP")));

    public static bool IsValidStepBackwardArgs(double retraceMm, double speedMmS)
        => double.IsFinite(retraceMm) && retraceMm is >= 5.0 and <= 80.0 && double.IsFinite(speedMmS) && speedMmS is > 0.0 and <= 250.0;
}
