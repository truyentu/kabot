using System.Globalization;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed record Wave8CellOpsStateDto(
    bool Configured, bool PerceptionConfigured, bool PerceptionOnline,
    bool LogbookCorrupt, int LogbookSize, int LogbookProtectedCount, ulong LogbookEvictedCount,
    ulong LogbookOverrunRejectedCount, uint LogbookFilterMask, ulong LogbookRevision, string LastLogbookCode, string LastLogbookMessage,
    string SubmitState, int SubmitRuleCount, bool RobStopLatched, string LatchedStopMode,
    bool SubmitHasConflict, ulong SubmitConflictMask64, ulong SubmitOutValuesMask64, ulong SubmitCycleCount,
    bool Cia402Armed, string Cia402State, int Cia402Statusword, int Cia402Controlword, bool Cia402OperationEnabled, bool Cia402FaultLatched,
    string HostOs, bool PreemptRtDetected, bool HardRtQualified, bool TimingTierPassed, uint RtQualFailureMask,
    ulong RtTotalCycles, ulong RtP99JitterNs, ulong RtMaxJitterNs,
    bool HasBeadProposal, string BeadReviewStatus, bool BeadRejectLatched, string BeadProposalId, string BeadSeamId,
    string BeadWorkpieceFrameId, string BeadQualityClass, bool BeadReworkPermitted, string BeadDefectReason,
    double BeadTravelTrimRatio, double BeadWireTrimRatio, double BeadConfidence,
    string ActiveSkillId, string ActiveSkillKind, string SkillLifecycleState, bool SkillArcEnabled,
    bool SkillTrimClamped, int SkillTotalSteps, double SkillMaxTcpSpeedMmS);

public sealed record LogbookEntryDto(
    ulong Seq, long EpochMs, string KssTimestamp, string Type, string UserClass,
    string Code, string ModuleName, string Message, bool SafetyProtected);

public sealed record RtQualificationSnapshotDto(
    string HostOs, string KernelRelease, bool PreemptRtDetected, bool MlockallActive, bool RtPriorityActive,
    bool HardRtQualified, bool TimingTierPassed, uint FailureMask, uint FailureCount, ulong TotalCycles,
    ulong SampleCount, ulong OverrunCycles, ulong P50PeriodNs, ulong P99PeriodNs, ulong P99JitterNs,
    ulong MaxJitterNs, ulong P99WorkNs, ulong MaxWorkNs);

public static class Wave8SupervisionFormatter
{
    public const string UnknownBadge = "WAVE 8: UNKNOWN", UnknownRtBadge = "RT: UNKNOWN";
    public const string UnknownReadout = "WAVE 8: UNKNOWN (TELEMETRY OFFLINE / STALE)\nLOGBOOK / SPS.SUB / CIA-402 / BEAD QA: UNKNOWN";

    public static string FormatRtBadge(bool freshAndConfigured, Wave8CellOpsStateDto? s)
        => (!freshAndConfigured || s is not { Configured: true }) ? UnknownRtBadge
            : (s.HardRtQualified && s.PreemptRtDetected) ? "RT: QUALIFIED [PREEMPT_RT]"
            : $"RT: SIM-{(s.HostOs.StartsWith("win", StringComparison.OrdinalIgnoreCase) ? "WIN" : s.HostOs.ToUpperInvariant())} [PENDING_LINUX_HW]";

    public static string FormatBadge(bool freshAndConfigured, Wave8CellOpsStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownBadge;
        if (s.LogbookCorrupt) return "WAVE 8: LOGBOOK CORRUPT!";
        if (s.RobStopLatched) return "WAVE 8: ROB_STOP LATCHED!";
        if (s.SubmitHasConflict) return "WAVE 8: SUBMIT $OUT CONFLICT!";
        if (s.Cia402Armed && !s.Cia402OperationEnabled) return "WAVE 8: DRIVE NOT OP-ENABLED";
        if (s.BeadRejectLatched) return "WAVE 8: BEAD REJECT!";
        if (s.HasBeadProposal) return "WAVE 8: BEAD PENDING REVIEW";
        if (s.PerceptionConfigured && !s.PerceptionOnline) return "WAVE 8: PERCEPTION OFFLINE";
        if (s.SkillLifecycleState is "RUNNING" or "PAUSED_PATH_BRAKE") return $"WAVE 8: SKILL {s.SkillLifecycleState}";
        if (s.SkillLifecycleState == "PREFLIGHTED" || s.BeadReworkPermitted) return "WAVE 8: SKILL ARMED";
        return "WAVE 8: IDLE";
    }

    public static string FormatReadout(bool freshAndConfigured, Wave8CellOpsStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownReadout;
        string sps = s.RobStopLatched ? $"{s.SubmitState} [{s.LatchedStopMode}]" : s.SubmitHasConflict ? $"{s.SubmitState} [$OUT!]" : s.SubmitState;
        string drv = s.Cia402Armed ? string.Format(CultureInfo.InvariantCulture, "{0} (0x{1:X4})", s.Cia402State, s.Cia402Statusword) : "UNARMED";
        string bd = $"{s.BeadQualityClass} ({s.BeadReviewStatus.ToUpperInvariant()})";
        string sk = string.Format(CultureInfo.InvariantCulture, "{0} ({1:F1}mm/s)", s.SkillLifecycleState, s.SkillMaxTcpSpeedMmS);
        return $"LOG: {s.LogbookSize} ({s.LogbookProtectedCount}P) | SPS: {sps} | DRV: {drv}\nBEAD: {bd} | SKILL: {sk} | {FormatRtBadge(true, s)}";
    }

    public static bool IsSafeText(string? s, int maxLen = 240, bool allowEmpty = false)
        => s is not null && (allowEmpty ? s.Length >= 0 : s.Length > 0) && s.Length <= maxLen && s.All(c => c >= ' ' && c != '\x7F');

    public static bool IsValidSubmitRules(JsonArray? rules)
    {
        if (rules is null || rules.Count > 32) return false;
        foreach (var n in rules)
        {
            if (n is not JsonObject o || o["rule_id"] is not JsonValue idv || !idv.TryGetValue<string>(out var rid) || !ScanSupervisionFormatter.IsSafeNonBaseId(rid, true) ||
                o["raw_statement"] is not JsonValue rsv || !rsv.TryGetValue<string>(out var raw) || !IsSafeText(raw, 256) ||
                o["op"] is not JsonValue opv || !opv.TryGetValue<string>(out var op) || op is not ("COPY_IN" or "NOT_IN" or "AND_IN" or "OR_IN" or "SET_CONST" or "REQUEST_ROB_STOP")) return false;
        }
        return true;
    }

    public static bool IsValidInspectBeadArgs(string? wpf, string? seamId, string? preset, int stations, double lenMm, double spatterRatio, double noiseMm)
        => ScanSupervisionFormatter.IsSafeNonBaseId(wpf, false) && ScanSupervisionFormatter.IsSafeNonBaseId(seamId, true) && ScanSupervisionFormatter.IsSafeNonBaseId(preset, true) &&
           stations is >= 3 and <= 32 && double.IsFinite(lenMm) && lenMm is >= 10.0 and <= 5000.0 &&
           double.IsFinite(spatterRatio) && spatterRatio is >= 0.0 and <= 0.45 && double.IsFinite(noiseMm) && noiseMm is >= 0.0 and <= 50.0;

    public static bool IsValidMachineTendArgs(string? skillId, JsonArray? qKnotsDeg, int extIgnoreMask, double speedScale, JsonArray? timeBlocksS)
        => ScanSupervisionFormatter.IsSafeNonBaseId(skillId, false) && extIgnoreMask is >= 0 and <= 255 &&
           double.IsFinite(speedScale) && speedScale is > 0.0 and <= 1.0 &&
           Workcell6dSupervisionFormatter.IsValidJsonArrSeq(qKnotsDeg, 11, 2, 32, 720.0) &&
           (timeBlocksS is null || (timeBlocksS.Count == qKnotsDeg!.Count - 1 && timeBlocksS.All(t => Workcell6dSupervisionFormatter.TryJsonDouble(t, out double d) && d is >= 1e-3 and <= 1e4)));

    public static bool IsValidLaserSweepArgs(string? skillId, JsonArray? knotsMm, double[]? nrm, double speedMmS, double standoffMm)
        => ScanSupervisionFormatter.IsSafeNonBaseId(skillId, false) && Workcell6dSupervisionFormatter.IsValidJsonArrSeq(knotsMm, 3, 4, 64, 1e5) &&
           nrm is { Length: 3 } && nrm.All(double.IsFinite) && Math.Abs(Math.Sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]) - 1.0) <= 0.01 &&
           double.IsFinite(speedMmS) && speedMmS is > 0.0 and <= 1500.0 && double.IsFinite(standoffMm) && standoffMm is >= 10.0 and <= 150.0;
}
