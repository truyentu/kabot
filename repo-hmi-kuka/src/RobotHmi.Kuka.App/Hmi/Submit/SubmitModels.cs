namespace RobotController.UI.Hmi.Submit;

/// <summary>4-colour S icon per KSS 8.3 §12.1 p454.</summary>
public enum SubmitIconColor { Gray, Yellow, Green, Red, Unknown }

/// <summary>Submit interpreter lifecycle state.</summary>
public enum SubmitState { Deselected, Stopped, Running, Error }

/// <summary>Immutable snapshot from SUBMIT_MGR_SYNC.</summary>
public sealed record SubmitSyncSnapshot(
    bool Success,
    bool Accepted,
    string Revision,
    SubmitState State,
    SubmitIconColor IconColor,
    int CurrentIp,
    string ProIo,
    string SpsPath,
    string LastError,
    bool ConfigDatErrorDeselected,
    bool HasStartedSinceLoad,
    IReadOnlyList<ConflictEntry> SharedOutputConflicts,
    IReadOnlyList<string> Templates,
    IReadOnlyList<string> EditableFolds,
    string Source);

/// <summary>Shared $OUT channel concurrent-write entry (§12.6 p458).</summary>
public sealed record ConflictEntry(
    int Channel,
    string SignalName,
    string RobotWriter,
    string SubmitWriter,
    string WriteKind,
    string Severity);

/// <summary>ROB_STOP dual-latch status.</summary>
public sealed record RobStopStatus(
    bool SubmitLatched,
    bool PlcLatched,
    string StopMode);

/// <summary>Validation result used by fold and name checks.</summary>
public sealed record ValidationResult(bool Ok, string? Error = null)
{
    public static readonly ValidationResult Pass = new(true);
}
