namespace RobotHmi.Protocol;

public enum CellOperatingMode { ManualT1 = 0, ManualT2 = 1, Auto = 2, AutExt = 3 }

public enum HmiUserRoleWire { Operator = 0, Expert = 1, SafetyAdmin = 2 }

public enum SourceDialectKind { KrlSrc = 0, SkillFlowJson = 1, CypweldImport = 2 }

public readonly record struct SourceSpanDto(
    uint ModuleId, uint LineNo, ushort ColNo, SourceDialectKind Dialect, byte Flags, string NodeId)
{
    public const byte FlagRelativeMotion = 0x01, FlagInsideSeam = 0x02;
    public static SourceSpanDto Empty => new(0, 0, 0, SourceDialectKind.KrlSrc, 0, "");
    public bool IsRelativeMotion => (Flags & FlagRelativeMotion) != 0;
    public bool IsInsideSeam => (Flags & FlagInsideSeam) != 0;
}

public sealed record HelloNegotiationDto(
    string NegotiatedVersion, string ServerMaxVersion, string ClientVersion, IReadOnlyList<string> SupportedSchemas,
    ControllerCapabilitiesDto? Capabilities = null);

public sealed record BurstStatusExtensionDto(
    SourceSpanDto ActiveSpan, string BstepArrowState, string OrchestratorState, string StepMode,
    bool BcoComplete, bool ArcEnableCmd, bool PostflowGasActive, bool PowerSourceLockedOff,
    bool BurstDryRun, bool PausedInSeam, bool WeldInterruptAcked, bool SeamOverlapRestartReady,
    string BurstFaultCode, HmiUserRoleWire UserRole);

public sealed record BurstWeldStateDto(
    bool Configured, bool RecipeConfigured, string RecipeId, string WeldState, string FaultCode,
    bool ArcCmd, bool ArcOn, bool GasValveCmd, bool DryRun, bool OrchestratorOwned, bool PausedInSeam,
    string JobId, double RequestedWireFeedMmMin, double RequestedVoltageV, double RequestedCurrentA, double RequestedTravelSpeedMmS);

public readonly record struct TelemetrySnapshotV11(
    string SchemaVersion, ulong SessionEpoch, ulong MonotonicSeq, long TimestampMs,
    ConnectionFreshnessState Freshness, CellOperatingMode OperatingMode,
    StatusSnapshotDto? Status, BurstStatusExtensionDto? BurstStatus, IoStateSnapshotDto? IoState,
    JointPositionsDto? JointPositions, WeldStateSnapshotDto? WeldState, BurstWeldStateDto? BurstWeldState,
    Wave7CellSplineStateDto? Wave7, Wave8CellOpsStateDto? Wave8, bool IsBurstEvent);

public sealed record ProgramCatalogRecordDto(
    string ProgramId, string Name, SourceDialectKind Dialect, ulong SavedRevision,
    string SourceSha256, bool Archived, bool Deleted, long UpdatedTsMs);

public sealed record ProgramCatalogListDto(ulong Revision, IReadOnlyList<ProgramCatalogRecordDto> Programs);
public sealed record ProgramDeletedDto(string ProgramId, bool Deleted, ulong SavedRevision);
public sealed record ProgramArchivedDto(ProgramCatalogRecordDto Record, string ArchiveSha256);
public sealed record ProgramSourceDto(ProgramCatalogRecordDto Record, string SrcSource, string DatSource, string SkillFlowJson);
public sealed record BurstProgramCompiledDto(
    string ProgramId, string SchemaVersion, int BlockCount, int IsrCount, string SourceSha256, bool Loaded);

public sealed record ProgramBcoSelectedDto(
    string ProgramId, bool BcoComplete, string OrchestratorState, SourceSpanDto ActiveSpan);
public sealed record BlockLineSelectedDto(
    string ProgramId, uint Pc, bool BcoComplete, string OrchestratorState, SourceSpanDto ActiveSpan);
public sealed record BackwardHoldLeasedDto(
    bool AtTraceStart, string BstepArrowState, ulong CursorOffset, ulong MilestoneCount,
    bool BcoRequiredForForward, SourceSpanDto ActiveSpan);
public sealed record BackwardTraceStateDto(
    string BstepArrowState, ulong MilestoneCount, ulong CursorOffset, ulong ClearCount, string LastClearReason,
    bool WarningAcknowledged, bool LeaseActive, bool BcoRequiredForForward, string StepMode, SourceSpanDto ActiveSpan);

public sealed record NabotRecipeSlotDto(
    int Slot, string RecipeId, string DefaultWeaveId, double WireFeedMmMin, double VoltageV, double CurrentA,
    double TravelSpeedMmS, double CraterWireFeedMmMin, double CraterVoltageV, ulong PreflowNs,
    ulong IgnitionTimeoutNs, ulong CraterFillNs, ulong PostflowNs, ulong SavedRevision, bool Deleted);
public sealed record WeldRecipeCatalogDto(ulong Revision, IReadOnlyList<NabotRecipeSlotDto> Recipes);

public sealed record NabotWeaveSlotDto(
    int Slot, string WeaveId, int WeaveType, string Pattern, double AmplitudeMm, double WavelengthMm,
    double[] LateralDirBase, double Figure8Ratio, ulong SavedRevision, bool Deleted);
public sealed record WeldWeaveCatalogDto(ulong Revision, IReadOnlyList<NabotWeaveSlotDto> Weaves);
public sealed record CatalogSlotDeletedDto(int Slot, bool Deleted, ulong SavedRevision);
public sealed record WeldInterruptAckedDto(bool PausedInSeam, bool WeldInterruptAcked, bool SeamOverlapRestartReady);

public sealed record CallerStackFrameDto(
    string RoutineName, uint BlockPc, uint DeclDepth, bool IsIsr, bool InterruptedBurst, SourceSpanDto Span);
public sealed record CallerStackDto(
    string ProgramId, string OrchestratorState, uint Pc, IReadOnlyList<CallerStackFrameDto> Frames);
public sealed record InterruptTableEntryDto(
    byte Priority, ushort InPin, bool EdgeVal, bool Armed, bool LastPinLevel, uint DeclDepth,
    string IsrSubroutine, SourceSpanDto DeclSpan);
public sealed record DigitalIoBankDto(
    ulong DigitalInMask64, ulong DigitalOutMask64, ulong RobotOutMask64,
    ulong SubmitOwnedOutMask64, ulong SubmitOutValuesMask64, string SubmitState);
public sealed record DigitalOutputUpdatedDto(int Pin, bool Value, ulong DigitalOutMask64);
public sealed record ControllerBackupCreatedDto(string BackupId, string SnapshotSha256, string ManifestSha256);
public sealed record ControllerBackupRestoredDto(string BackupId, string SnapshotSha256, bool Restored);
