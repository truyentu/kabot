namespace RobotController.UI.Hmi.Welding;

public enum WeldInlineKind { Start, End, Switch, WeaveStart, WeaveEnd }
public enum WeldWeaveInlineMode { Default, SuppressOff, Explicit }
public enum WeldRecipeTab { Start, Weld, End, Weave }
public enum PendelWeaveType { Sine = 0, Zigzag = 1, Circle = 2 }
public enum WeldProgramState { None, Ready, Starting, Running, Stopping, Stopped, Error, Unknown, Completed }

public enum WeldProcessPhase
{
    Idle,
    Accepted,
    PreFlow,
    ArcStart,
    Welding,
    EndRequested,
    CraterFill,
    ArcEnd,
    BurnBack,
    PostFlow,
    AbortRequested,
    Fault,
    Unknown
}

public sealed record WeldRecipeRecord(
    int JobId,
    string RecipeId,
    string Name,
    int Revision,
    int SynergicProgram,
    double TravelSpeedMmPerS,
    double CurrentA,
    double VoltageV,
    double WireSpeedMPerMin,
    double PreFlowS,
    double ArcTimeoutS,
    double CraterFillS,
    double PostFlowS,
    double BurnBackS,
    int DefaultWeaveId = 0);

public sealed record WeaveSlotRecord(
    int WeaveId,
    string Name,
    int Revision,
    PendelWeaveType Type,
    bool IsMove,
    double FreqHz,
    double AmplitudeMm,
    int InitDirection,
    double HorizontalAngleDeg,
    double VerticalAngleDeg,
    double UpStandingTimeS,
    double DownStandingTimeS);

public sealed record WeldCoreTimingMs(
    uint PreFlowMs,
    uint ArcTimeoutMs,
    uint CraterFillMs,
    uint PostFlowMs,
    uint BurnBackMs);

public sealed record WeldContextBinding(
    string Role,
    string Mode,
    bool Fresh,
    bool Connected,
    string ModelId,
    string ToolId,
    string ToolName,
    string ToolRevision,
    string BaseId,
    string BaseName,
    string BaseRevision,
    string StationSummary,
    string StationRevision,
    bool CoreStopped = true)
{
    public string BindingSignature => string.Join(
        "|",
        ModelId,
        ToolId,
        ToolRevision,
        BaseId,
        BaseRevision,
        StationSummary,
        StationRevision);

    public bool CanMutate => Connected && Fresh && CoreStopped && Role == "Expert" && Mode == "T1";
}

public sealed record WeldSeamDraft(
    bool HasArcStart,
    bool HasArcEnd,
    int JobId,
    double LinSpeedMmPerS,
    WeldWeaveInlineMode StartWeaveMode = WeldWeaveInlineMode.Default,
    int StartWeaveId = 1,
    bool HasArcSwitch = false,
    int SwitchJobId = 2,
    WeldWeaveInlineMode SwitchWeaveMode = WeldWeaveInlineMode.Default,
    int SwitchWeaveId = 2,
    bool HasStandaloneWeave = false,
    int StandaloneWeaveId = 1,
    bool HasWeaveEndBeforeSpline = false);

public sealed record WeldInlineDraft(
    WeldInlineKind Kind,
    int JobId,
    WeldWeaveInlineMode WeaveMode = WeldWeaveInlineMode.Default,
    int WeaveId = 1);

public sealed record WeldLoadedSnapshot(
    string Source,
    WeldSeamDraft Seam,
    int ProgramRevision,
    WeldRecipeRecord Recipe,
    WeldContextBinding Context);

public sealed record WeldTelemetrySnapshot(
    bool? ArcPresent,
    bool? GasFlowOk,
    double? ActualCurrentA,
    double? ActualVoltageV,
    double? ActualWireSpeedMPerMin,
    bool? WireFeeding,
    double? WireConsumedM)
{
    public static readonly WeldTelemetrySnapshot Unknown = new(null, null, null, null, null, null, null);
}

public sealed record WeldRuntimeOutputs(
    bool GasValve,
    bool WireFeed,
    bool ArcEnable,
    bool TorchTrigger,
    bool RobotReady)
{
    public static readonly WeldRuntimeOutputs AllOff = new(false, false, false, false, true);
}

public sealed record WeldRuntimeSnapshot(
    string SessionState,
    bool DryRun,
    bool ArcActive,
    bool ArcInterruptedLatch,
    string InterruptionReason,
    string FaultCode,
    int ActiveJobId,
    int ActiveWeaveId,
    bool WeaveActive,
    double? ActualCurrentA,
    double? ActualVoltageV,
    double? ActualWireSpeedMPerMin,
    bool? GasFlowOk,
    WeldRuntimeOutputs Outputs,
    string DiagnosticCode = "")
{
    public static readonly WeldRuntimeSnapshot IdleDefault = new(
        SessionState: "IDLE",
        DryRun: false,
        ArcActive: false,
        ArcInterruptedLatch: false,
        InterruptionReason: "",
        FaultCode: "",
        ActiveJobId: 0,
        ActiveWeaveId: 0,
        WeaveActive: false,
        ActualCurrentA: null,
        ActualVoltageV: null,
        ActualWireSpeedMPerMin: null,
        GasFlowOk: null,
        Outputs: WeldRuntimeOutputs.AllOff,
        DiagnosticCode: "");
}

public sealed record WeldPendingRequest(long Id, long Epoch, string Kind, object Payload, long RequestedAtMs);

public sealed record WeldCodeLineView(int LineNumber, string Prefix, string Text, bool IsPointer, bool IsCaret);
public sealed record WeldJobCatalogItem(int JobId, string JobKey, string RecipeSummary, int SynergicProgram);
public sealed record WeldContextComparisonRow(string Label, string LoadedValue, string CurrentValue, string BadgeTone = "");
public sealed record WeldFeedbackRow(string Metric, string ActualValue, string TargetValue);
public sealed record WeldChoiceItem<T>(T Value, string Label);
public sealed record WeldRecipeCatalogRow(int JobId, string JobKey, string IdentityText, string TargetsText, string DefaultWeaveText, bool IsSelected);
public sealed record WeldWeaveCatalogItem(int WeaveId, string WeaveKey, string NameAndRev, string TypeSummary, string ParamsSummary, bool IsSelected);
public sealed record WeldPreviewDotView(double Left, double Top);

internal static class WeldFormat
{
    public static string ProgramState(WeldProgramState state) => state switch
    {
        WeldProgramState.None => "NONE",
        WeldProgramState.Ready => "READY",
        WeldProgramState.Starting => "STARTING",
        WeldProgramState.Running => "RUNNING",
        WeldProgramState.Stopping => "STOPPING",
        WeldProgramState.Stopped => "STOPPED",
        WeldProgramState.Error => "ERROR",
        WeldProgramState.Completed => "COMPLETED",
        _ => "UNKNOWN"
    };

    public static string ProcessPhase(WeldProcessPhase phase) => phase switch
    {
        WeldProcessPhase.Idle => "IDLE",
        WeldProcessPhase.Accepted => "ACCEPTED",
        WeldProcessPhase.PreFlow => "PRE_FLOW",
        WeldProcessPhase.ArcStart => "ARC_START",
        WeldProcessPhase.Welding => "WELDING",
        WeldProcessPhase.EndRequested => "END_REQUESTED",
        WeldProcessPhase.CraterFill => "CRATER_FILL",
        WeldProcessPhase.ArcEnd => "ARC_END",
        WeldProcessPhase.BurnBack => "BURN_BACK",
        WeldProcessPhase.PostFlow => "POST_FLOW",
        WeldProcessPhase.AbortRequested => "ABORT_REQUESTED",
        WeldProcessPhase.Fault => "FAULT",
        _ => "UNKNOWN"
    };

    public static string BoolUnknown(bool? value) => value is null ? "UNKNOWN" : (value.Value ? "true" : "false");
    public static string ShortRev(string rev) => rev.Length > 12 ? rev[..12] + "…" : rev;
    public static string Measurement(double? value, string unit) =>
        value is null ? "UNKNOWN" : $"{value.Value.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture)} {unit}";
    public static string WeaveTypeShort(WeaveSlotRecord w) => w.Type switch
    {
        PendelWeaveType.Sine => "Type 0 Sine (LIN/CIRC)",
        PendelWeaveType.Zigzag => w.IsMove ? "Type 1 Zigzag Move (LIN/CIRC)" : "Type 1 Zigzag Dwell (LIN/CIRC)",
        _ => "Type 2 Circle (LIN only)"
    };
}
