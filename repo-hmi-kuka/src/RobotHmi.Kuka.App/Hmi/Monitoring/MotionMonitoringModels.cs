using System.Collections.Immutable;
using System.Text.Json;

namespace RobotController.UI.Hmi.Monitoring;

public enum MonitoringVariant { Warmup, Collision, Torque }
public enum MonitoringQuality { Valid, Unknown }
public enum MonitoringEditState { Draft, Validated, Requested, Accepted, Complete, Unknown, Rejected }

public sealed record WarmupPolicy(
    bool Enabled,
    double WarmupTimeMin,
    double CooldownTimeMin,
    double CurrentLimitPct,
    double MinFactorPct,
    double SlewRatePctPerS);

public sealed record WarmupEventEntry(string EventClass, int Count, string Status);

public sealed record WarmupTelemetry(
    string EffectiveState,
    ImmutableArray<string> OutOfRangeFields,
    bool ColdResetRequired,
    int DisplayedPovPct,
    double? InternalFactorPct,
    bool MotorCurrentSensorAvailable,
    string ServoThermalState,
    string EligibleScope,
    bool LiveRetimingSupported,
    ImmutableArray<WarmupEventEntry> Events);

public sealed record CollisionBlock(
    string TmId,
    int Line,
    string MotionKind,
    string PointName,
    bool CdEnabled,
    int? TorqueOffset,
    int? ImpactOffset,
    string BlockState);

public sealed record CollisionSnapshot(
    string ProgramId,
    string ProgramSha256,
    string StoredProgramSha256,
    string InvalidationState,
    int CurrentLine,
    string CurrentPointerTmId,
    string KcpMonState,
    string PlcMonState,
    bool DynamicsFeedbackAvailable,
    string StatusColor,
    string LearningState,
    string StopReactionStatus,
    string HandlerStatus,
    ImmutableArray<string> UnmonitoredScopes,
    ImmutableArray<CollisionBlock> Blocks);

public sealed record TorqueSnapshot(
    string ProgramId,
    string ProgramSha256,
    ImmutableArray<int> AxisLimitsPct,
    ImmutableArray<int> RuntimeActiveLimitsPct,
    int TorqmonTimeMs,
    bool CollEnable,
    ImmutableArray<double?> TorqDiffPct,
    bool TorqDiffResetAllowed,
    bool TorqueSensorAvailable,
    bool HasActiveLimits,
    bool CdConflictActive,
    string LastResetReason);

public sealed record MonitoringSnapshot(
    string WarmupRevision,
    string CollisionRevision,
    string TorqueRevision,
    WarmupPolicy Warmup,
    WarmupTelemetry WarmupTelemetry,
    CollisionSnapshot Collision,
    TorqueSnapshot Torque,
    MonitoringQuality Quality,
    string Error)
{
    public string Revision(string domain) => domain switch
    {
        "warmup" => WarmupRevision,
        "collision" => CollisionRevision,
        "torque" => TorqueRevision,
        _ => throw new ArgumentException("Unknown monitoring domain: " + domain)
    };
}

public sealed record MonitoringValidationError(string Field, string Message);

public sealed record CollisionBlockDisplayRow(
    string TmId,
    int Line,
    string StmtCaption,
    string PointName,
    string CdCaption,
    string OffsetsCaption,
    string StateCaption,
    bool CdEnabled,
    bool IsSelected,
    bool IsPinnedOrange);

public static class MonitoringDocuments
{
    public static JsonElement Warmup(WarmupPolicy value) => JsonSerializer.SerializeToElement(new
    {
        enabled = value.Enabled,
        warmup_time_min = value.WarmupTimeMin,
        cooldown_time_min = value.CooldownTimeMin,
        current_limit_pct = value.CurrentLimitPct,
        min_factor_pct = value.MinFactorPct,
        slew_rate_pct_per_s = value.SlewRatePctPerS
    });

    public static JsonElement CollisionOffsets(string tmId, int torqueOffset, int impactOffset) =>
        JsonSerializer.SerializeToElement(new[]
        {
            new { tm_id = tmId, torque_offset = torqueOffset, impact_offset = impactOffset }
        });

    public static JsonElement CollisionOffsetsEvidence(CollisionSnapshot collision, string tmId)
    {
        var block = collision.Blocks.FirstOrDefault(b => b.TmId == tmId);
        return JsonSerializer.SerializeToElement(new[]
        {
            new
            {
                tm_id = tmId,
                torque_offset = block?.TorqueOffset ?? -1,
                impact_offset = block?.ImpactOffset ?? -1
            }
        });
    }

    public static JsonElement CollisionKcpState(string programId, string programSha256, string kcpMonState) =>
        JsonSerializer.SerializeToElement(new
        {
            program_id = programId,
            program_sha256 = programSha256,
            kcp_mon_state = kcpMonState
        });

    public static JsonElement Torque(ImmutableArray<int> axisLimitsPct, int torqmonTimeMs, bool collEnable) =>
        JsonSerializer.SerializeToElement(new
        {
            axis_limits_pct = axisLimitsPct,
            torqmon_time_ms = torqmonTimeMs,
            coll_enable = collEnable
        });
}
