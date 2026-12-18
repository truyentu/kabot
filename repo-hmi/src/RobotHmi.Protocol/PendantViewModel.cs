using System.ComponentModel;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public interface IHmiIpcTransport : IDisposable
{
    bool IsConnected { get; }
    void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000);
    void Disconnect();
    IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500);
    bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0);
}

public sealed class ZmtpHmiTransport : IHmiIpcTransport
{
    private readonly MonotonicClock _clock = new();
    private readonly ZmtpReqClient _req;
    private readonly ZmtpSubClient _sub = new();
    public ZmtpHmiTransport() => _req = new ZmtpReqClient(_clock);
    public bool IsConnected => _req.IsConnected && _sub.IsConnected;
    public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000)
    { Disconnect(); try { _sub.Connect(pubEndpoint, timeoutMs); _req.Connect(repEndpoint, timeoutMs); } catch { Disconnect(); throw; } }
    public void Disconnect() { _req.Disconnect(); _sub.Disconnect(); }
    public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
    { try { return _req.Request(type, correlationId, payload, timeoutMs); } catch { Disconnect(); throw; } }
    public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
    { bool got = _sub.TryReceive(out envelope, timeoutMs); if (!_sub.IsConnected) _req.Disconnect(); return got; }
    public void Dispose() { _req.Dispose(); _sub.Dispose(); }
}

public sealed record CatalogModelItemDto(string ModelId, string RobotName, int NumJoints, int ArmDof = 6, int NumExternalAxes = 0, ushort JointKindMask11 = 0);
public sealed record ToolItemDto(string TcpId, string FrameId, string Description, double[] XyzMm, double[] RpyDeg, bool IsActive, bool Compatible);

public sealed partial class PendantViewModel : INotifyPropertyChanged, IDisposable
{
    public const string UnknownCommsBanner = "COMMUNICATION LOST / STALE — STATE UNKNOWN";
    public event PropertyChangedEventHandler? PropertyChanged;

    private readonly IHmiIpcTransport _transport;
    private readonly bool _ownsTransport;
    private readonly Func<long> _nowMs;
    private readonly ConnectionFreshnessTracker _freshness;
    private readonly JogDeadmanCoordinator _jog;
    private readonly object _extJogSync = new();
    private readonly long _keepaliveIntervalMs;
    private long _cidSeq, _lastExtKeepaliveMs;
    private volatile bool _hasValidStatus, _hasAuthoritativeIo, _hasValidJointPose, _hasValidWeldState, _weldSupported, _weldPollFailed, _configured, _isHomed;
    private volatile bool _hasValidScanState, _scanSupported, _scanPollFailed;
    private volatile bool _hasValidDataPlane, _dataplaneSupported, _dataplanePollFailed, _operatorModelRolloutConfirmed;
    private volatile bool _hasValidExtAxes, _extAxesSupported, _extAxesPollFailed, _extJogActive, _coordJogActive;
    private volatile bool _hasValidSeamTrack, _seamSupported, _seamPollFailed;
    private volatile bool _hasValidWorkcell6d, _workcell6dSupported, _workcell6dPollFailed;
    private volatile bool _hasValidMultiSeamZone, _multiSeamZoneSupported, _multiSeamZonePollFailed;
    private volatile bool _hasValidWave7Cell, _wave7CellSupported, _wave7CellPollFailed, _hasValidWave8Ops, _wave8OpsSupported, _wave8OpsPollFailed, _operatorBeadDefectConfirmed;
    private volatile bool _estopActive, _driveFaultActive, _driveFaultPinActive, _driveFaultLatched, _driveRunning, _operatorPhysicalCheckConfirmed;
    private string _operationMode = "MANUAL_T1", _runnerState = "UNCONFIGURED", _jobState = "EMPTY", _activeJobId = "", _safetyVerdict = "UNKNOWN";
    private string _lastRecoveryHint = "", _lastCommandError = "", _activeModelId = "", _activeTcpId = "", _activeFrameId = "base";
    private int _currentSegment, _totalSegments, _recordedWaypoints, _violationCode;
    private double _speedOverride = 1.0;
    private ulong _lastFeedbackSeq;
    private double[] _jointDeg = new double[6], _jointVelDegS = new double[6], _tcpXyzMm = new double[3], _tcpRpyDeg = new double[3];
    private WeldStateSnapshotDto? _weldSnapshot;
    private ScanStateSnapshotDto? _scanSnapshot;
    private CalibrationStateSnapshotDto? _calibSnapshot;
    private DataPlaneStateDto? _dataPlaneSnapshot;
    private ModelRegistryStateDto? _modelRegistrySnapshot;
    private ExternalAxesStateDto? _extAxesSnapshot;
    private SeamTrackingStateDto? _seamTrackSnapshot;
    private Workcell6dStateDto? _workcell6dSnapshot;
    private MultiSeamCadZoneStateDto? _multiSeamZoneSnapshot;
    private Wave7CellSplineStateDto? _wave7CellSnapshot;
    private Wave8CellOpsStateDto? _wave8OpsSnapshot;
    private RtQualificationSnapshotDto? _rtQualSnapshot;
    private IReadOnlyList<LogbookEntryDto> _logbookEntries = Array.Empty<LogbookEntryDto>();
    private IReadOnlyList<CadSeamCandidateDto> _cadCandidates = Array.Empty<CadSeamCandidateDto>();
    private string _cadCandidatesPropId = "";
    private IReadOnlyList<CatalogModelItemDto> _catalogModels = Array.Empty<CatalogModelItemDto>();
    private IReadOnlyList<ToolItemDto> _toolItems = Array.Empty<ToolItemDto>();

    public PendantViewModel(IHmiIpcTransport? transport = null, Func<long>? nowMs = null, long staleTimeoutMs = 500, long keepaliveIntervalMs = 100)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(staleTimeoutMs);
        _ownsTransport = transport is null; _transport = transport ?? new ZmtpHmiTransport();
        var clock = new MonotonicClock(); _nowMs = nowMs ?? clock.NextMillis;
        _freshness = new ConnectionFreshnessTracker(staleTimeoutMs);
        _keepaliveIntervalMs = keepaliveIntervalMs;
        _jog = new JogDeadmanCoordinator((t, pl) => SendRaw(t, pl), _nowMs, keepaliveIntervalMs);
    }

    public ConnectionFreshnessState Freshness => _transport.IsConnected ? _freshness.Evaluate(_nowMs()) : ConnectionFreshnessState.Disconnected;
    public bool HasAuthoritativeIo => _hasAuthoritativeIo && Freshness == ConnectionFreshnessState.ConnectedFresh;
    public bool IsTelemetryFresh => Freshness == ConnectionFreshnessState.ConnectedFresh && _hasValidStatus && (!_configured || _hasAuthoritativeIo);
    public bool HasValidJointPose => IsTelemetryFresh && _configured && _hasValidJointPose;
    private bool AnyDriveFault => _driveFaultActive || _driveFaultPinActive || _driveFaultLatched;
    public bool HasValidWeldState => IsTelemetryFresh && _configured && !_weldPollFailed && _hasValidWeldState && _weldSnapshot is { Configured: true };
    public WeldStateSnapshotDto? WeldState => HasValidWeldState ? _weldSnapshot : null;
    public bool IsWeldFaultLatched => WeldState is { WeldState: "FAULT_LATCHED" };
    public string WeldArcBadgeText => WeldSupervisionFormatter.FormatArcBadge(IsTelemetryFresh && _configured, WeldState);
    public string WeldReadoutText => WeldSupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, WeldState);
    public bool HasValidScanState => IsTelemetryFresh && _configured && !_scanPollFailed && _hasValidScanState && _scanSnapshot is { Configured: true };
    public ScanStateSnapshotDto? ScanState => HasValidScanState ? _scanSnapshot : null;
    public CalibrationStateSnapshotDto? CalibrationState => IsTelemetryFresh && _configured ? _calibSnapshot : null;
    public string PerceptionBadgeText => ScanSupervisionFormatter.FormatBadge(IsTelemetryFresh && _configured, ScanState);
    public string ScanReadoutText => ScanSupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, ScanState, CalibrationState);
    public bool CanCalibrateInT1 => IsSystemSafeReady && !_scanPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE";
    public bool CanTriggerScan => IsSystemSafeReady && !_scanPollFailed && _isHomed && _runnerState == "IDLE";
    public bool CanRejectSeamProposal => IsSystemSafeReady && !_scanPollFailed && _isHomed && _runnerState == "IDLE" && ScanState is { HasProposal: true, ReviewStatus: "proposal" };
    public bool CanAcceptSeamProposal => CanRejectSeamProposal && (WeldState is null || WeldState.RecipeConfigured);
    public bool HasValidDataPlane => IsTelemetryFresh && _configured && !_dataplanePollFailed && _hasValidDataPlane && _dataPlaneSnapshot is { Configured: true };
    public DataPlaneStateDto? DataPlaneState => HasValidDataPlane ? _dataPlaneSnapshot : null;
    public ModelRegistryStateDto? ModelRegistryState => IsTelemetryFresh && _configured && !_dataplanePollFailed ? _modelRegistrySnapshot : null;
    public string DataPlaneBadgeText => DataFlywheelFormatter.FormatBadge(IsTelemetryFresh && _configured, DataPlaneState);
    public string DataPlaneReadoutText => DataFlywheelFormatter.FormatReadout(IsTelemetryFresh && _configured, DataPlaneState, ModelRegistryState);
    public bool IsDiskWarningActive => DataPlaneState is { } dp && DataFlywheelFormatter.IsDiskWarning(dp);
    public bool HasValidExternalAxes => IsTelemetryFresh && _configured && !_extAxesPollFailed && _hasValidExtAxes && _extAxesSnapshot is { Configured: true };
    public ExternalAxesStateDto? ExternalAxesState => HasValidExternalAxes ? _extAxesSnapshot : null;
    public int ExternalAxisCount => ExternalAxesState?.ExtAxisCount ?? 0;
    public bool IsPosCalibError => ExternalAxesState is { CalibCorrupt: true } or { CalibState: "CALIB_ERROR" };
    public string ExtAxesBadgeText => PositionerSupervisionFormatter.FormatBadge(IsTelemetryFresh && _configured, ExternalAxesState);
    public string ExtAxesReadoutText => PositionerSupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, ExternalAxesState);
    private bool IsNoActiveJobForPos => _jobState is not ("RUNNING" or "PAUSING" or "PAUSED" or "STOPPING") && ExternalAxesState is { RtcpJobState: not ("RUNNING" or "PAUSED") };
    private bool PreCheckPosT1() => IsSystemSafeReady && !_extAxesPollFailed && _isHomed && _operationMode == "MANUAL_T1" && ExternalAxisCount >= 2 && ExternalAxesState is { CalibCorrupt: false } && IsNoActiveJobForPos;
    private bool PreCheckRtcpPlan() => IsSystemSafeReady && !_extAxesPollFailed && !_multiSeamZonePollFailed && !_wave7CellPollFailed && !_wave8OpsPollFailed && !IsWave8MotionBlocked && _isHomed && ExternalAxisCount >= 2 && ExternalAxesState is { CalibCorrupt: false, CalibState: "IDLE" or "COMPLETED", BaseCalibrated: true, WorkpieceCalibrated: true, Verified: true } && MultiSeamZoneState is not { ZoneCorrupt: true } and not { HasCadProposal: true } && Wave7CellState is not { PayloadCorrupt: true } and not { PayloadGateOk: false } and not { HasGrooveProposal: true } && IsNoActiveJobForPos;
    public bool CanControlPositionerInT1 => PreCheckPosT1() && !IsJogActive && _runnerState == "IDLE";
    public bool CanPlanRtcpWeld => PreCheckRtcpPlan() && !IsJogActive && _runnerState == "IDLE";
    public bool HasValidSeamTracking => IsTelemetryFresh && _configured && !_seamPollFailed && _hasValidSeamTrack && _seamTrackSnapshot is { Configured: true };
    public SeamTrackingStateDto? SeamTrackingState => HasValidSeamTracking ? _seamTrackSnapshot : null;
    public string SeamTrackBadgeText => SeamTrackingSupervisionFormatter.FormatBadge(IsTelemetryFresh && _configured, SeamTrackingState);
    public string IkSolverBadgeText => SeamTrackingSupervisionFormatter.FormatSolverBadge(IsTelemetryFresh && _configured, SeamTrackingState);
    public string SeamTrackReadoutText => SeamTrackingSupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, SeamTrackingState);
    private bool IsNoActiveAnyJob => _jobState is not ("RUNNING" or "PAUSING" or "PAUSED" or "STOPPING") && ExternalAxesState is not { RtcpJobState: "RUNNING" or "PAUSED" } && Wave8OpsState is not { SkillLifecycleState: "RUNNING" or "PAUSED_PATH_BRAKE" };
    public bool CanEnableSeamTracking => IsSystemSafeReady && !_seamPollFailed && _isHomed && _operationMode == "AUTO" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && SeamTrackingState is { AllowSeamOffset: true, TrackingState: not "FAULT_ABORTED" };
    public bool CanDisableOrResetSeamTracking => IsTelemetryFresh && _configured && !_seamPollFailed && _hasValidSeamTrack;
    public bool HasValidWorkcell6d => IsTelemetryFresh && _configured && !_workcell6dPollFailed && _hasValidWorkcell6d && _workcell6dSnapshot is { Configured: true };
    public Workcell6dStateDto? Workcell6dState => HasValidWorkcell6d ? _workcell6dSnapshot : null;
    public string Workcell6dBadgeText => Workcell6dSupervisionFormatter.FormatBadge(IsTelemetryFresh && _configured, Workcell6dState);
    public string HandEyeBadgeText => Workcell6dSupervisionFormatter.FormatHandEyeBadge(IsTelemetryFresh && _configured, Workcell6dState);
    public string Workcell6dReadoutText => Workcell6dSupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, Workcell6dState);
    public bool CanCalibrateWorkcell6dInT1 => IsSystemSafeReady && !_workcell6dPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Workcell6dState is not { HandEyeCorrupt: true };
    public bool CanLocateWorkpiece6d => IsSystemSafeReady && !_workcell6dPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Workcell6dState is { PerceptionConfigured: true, HandEyeCorrupt: false };
    public bool CanRejectWorkpiecePose => IsSystemSafeReady && !_workcell6dPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Workcell6dState is { HasPoseProposal: true, PoseReviewStatus: "proposal" };
    public bool CanAcceptWorkpiecePose => CanRejectWorkpiecePose && (WeldState is null || WeldState.RecipeConfigured);
    public bool CanOptimizeDpRtcpWeld => PreCheckRtcpPlan() && !_workcell6dPollFailed && !_multiSeamZonePollFailed && !IsJogActive && _runnerState == "IDLE" && Workcell6dState is not { HasPoseProposal: true } && ScanState is not { HasProposal: true } && MultiSeamZoneState is not { HasCadProposal: true };
    public bool HasValidMultiSeamZone => IsTelemetryFresh && _configured && !_multiSeamZonePollFailed && _hasValidMultiSeamZone && _multiSeamZoneSnapshot is { Configured: true };
    public MultiSeamCadZoneStateDto? MultiSeamZoneState => HasValidMultiSeamZone ? _multiSeamZoneSnapshot : null;
    public IReadOnlyList<CadSeamCandidateDto> CadCandidateSeams => MultiSeamZoneState is { HasCadProposal: true } m && m.CadProposalId == _cadCandidatesPropId ? _cadCandidates : Array.Empty<CadSeamCandidateDto>();
    public string CadMultiSeamBadgeText => CadMultiSeamZoneSupervisionFormatter.FormatBadge(IsTelemetryFresh && _configured, MultiSeamZoneState);
    public string WorkspaceZoneBadgeText => CadMultiSeamZoneSupervisionFormatter.FormatZoneBadge(IsTelemetryFresh && _configured, MultiSeamZoneState);
    public string CadMultiSeamReadoutText => CadMultiSeamZoneSupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, MultiSeamZoneState);
    public bool CanConfigureWorkspaceZonesInT1 => IsSystemSafeReady && !_multiSeamZonePollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && MultiSeamZoneState is not { ZoneCorrupt: true };
    public bool CanCalibrateExtRoot4PinInT1 => CanConfigureWorkspaceZonesInT1 && ExternalAxisCount >= 2 && ExternalAxesState is { CalibCorrupt: false };
    public bool CanExtractCadWeldSeams => IsSystemSafeReady && !_multiSeamZonePollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && MultiSeamZoneState is { PerceptionConfigured: true, ZoneCorrupt: false };
    public bool CanRejectCadSeamProposals => IsSystemSafeReady && !_multiSeamZonePollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && MultiSeamZoneState is { HasCadProposal: true, CadReviewStatus: "proposal" };
    public bool CanAcceptCadSeamProposals => CanRejectCadSeamProposals && MultiSeamZoneState!.CadAccessibleCount >= 2;
    public bool CanPlanMultiSeamWeld => IsSystemSafeReady && !IsWave8MotionBlocked && !_multiSeamZonePollFailed && !_extAxesPollFailed && !_wave7CellPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && ExternalAxisCount >= 2 && ExternalAxesState is { CalibCorrupt: false, BaseCalibrated: true } && MultiSeamZoneState is { ZoneCorrupt: false, HasCadProposal: false, AcceptedSeamCount: >= 2 } && (WeldState is null || WeldState.RecipeConfigured) && Workcell6dState is not { HasPoseProposal: true } && ScanState is not { HasProposal: true } && Wave7CellState is not { PayloadCorrupt: true } and not { PayloadGateOk: false } and not { HasGrooveProposal: true };
    public bool CanJogRtcpCoordinatedInT1 => CanCalibrateExtRoot4PinInT1 && !IsWave8MotionBlocked && DeadmanEngaged && ExternalAxesState is { BaseCalibrated: true } && Wave7CellState is not { PayloadCorrupt: true } and not { PayloadGateOk: false };
    private bool IsModelRolloutGateReady => IsSystemSafeReady && !_dataplanePollFailed && _isHomed && !IsJogActive &&
        _runnerState == "IDLE" && _jobState is not ("RUNNING" or "PAUSING" or "PAUSED" or "STOPPING") &&
        (WeldState is null || (WeldState.WeldState == "IDLE" && !WeldState.ArcOn && !WeldState.ArcCmd));
    private bool HasRolloutCanary => ModelRegistryState is { HasCanary: true } || (ModelRegistryState is null && DataPlaneState is { RegistrySynced: true, HasCanaryModel: true });
    private bool HasRolloutPrevious => ModelRegistryState is { HasPrevious: true } || (ModelRegistryState is null && DataPlaneState is { RegistrySynced: true, HasPreviousModel: true });
    public bool CanConfirmModelRollout => IsModelRolloutGateReady && (HasRolloutCanary || HasRolloutPrevious);
    public bool OperatorModelRolloutConfirmed { get => _operatorModelRolloutConfirmed && CanConfirmModelRollout; set { _operatorModelRolloutConfirmed = value && CanConfirmModelRollout; NotifyAll(); } }
    public bool CanPromoteCanaryModel => OperatorModelRolloutConfirmed && HasRolloutCanary;
    public bool CanRollbackModel => OperatorModelRolloutConfirmed && HasRolloutPrevious;
    public bool CanModifyModeOrOverride => IsTelemetryFresh && _configured && _hasAuthoritativeIo && !_weldPollFailed && !_extAxesPollFailed && !_seamPollFailed && !_workcell6dPollFailed && !_multiSeamZonePollFailed && !_wave7CellPollFailed && !_wave8OpsPollFailed && !_estopActive && !AnyDriveFault && _runnerState != "FAULT_LATCHED";
    public bool IsSystemSafeReady => CanModifyModeOrOverride && !IsWeldFaultLatched;
    public string SafetyBanner => !IsTelemetryFresh ? UnknownCommsBanner
        : !_configured ? "CONNECTED — UNCONFIGURED (SELECT ROBOT MODEL)"
        : _estopActive ? "EMERGENCY STOP ACTIVE — MOTION INHIBITED"
        : _driveFaultPinActive ? "SERVO DRIVE FAULT ACTIVE — MOTION INHIBITED"
        : (AnyDriveFault || _runnerState == "FAULT_LATCHED") ? $"SAFETY FAULT LATCHED (CODE {_violationCode}) — VERIFY & ACKNOWLEDGE"
        : _weldPollFailed ? "WELD TELEMETRY INVALID — MOTION INHIBITED"
        : _extAxesPollFailed ? "EXTERNAL AXES TELEMETRY INVALID — MOTION INHIBITED"
        : _seamPollFailed ? "SEAM TRACKING TELEMETRY INVALID — MOTION INHIBITED"
        : _workcell6dPollFailed ? "WORKCELL 6D TELEMETRY INVALID — MOTION INHIBITED"
        : _multiSeamZonePollFailed ? "CAD / ZONE TELEMETRY INVALID — MOTION INHIBITED"
        : _wave7CellPollFailed ? "WAVE 7 CELL / PAYLOAD TELEMETRY INVALID — MOTION INHIBITED"
        : _wave8OpsPollFailed ? "WAVE 8 OPS TELEMETRY INVALID — MOTION INHIBITED"
        : IsWeldFaultLatched ? $"WELD PROCESS FAULT LATCHED ({_weldSnapshot!.FaultCode}) — VERIFY & ACKNOWLEDGE"
        : IsWave8MotionBlocked ? $"{Wave8OpsBadgeText} — MOTION INHIBITED"
        : $"SYSTEM SAFE — {_operationMode} ({_runnerState})";
    public string EstopBadgeText => (!IsTelemetryFresh || !_configured) ? "UNKNOWN" : (_estopActive ? "ESTOP ACTIVE" : "ESTOP CLEAR");
    public string DriveFaultBadgeText => (!IsTelemetryFresh || !_configured) ? "UNKNOWN" : (_driveFaultPinActive ? "DRIVE FAULT" : (AnyDriveFault ? "DRIVE LATCHED" : "DRIVE OK"));
    public bool Configured => _configured;
    public bool IsHomed => IsTelemetryFresh && _configured && _isHomed;
    public string OperationMode => _operationMode;
    public string RunnerState => _runnerState;
    public string JobState => _jobState;
    public string ActiveJobId => _activeJobId;
    public int CurrentSegment => _currentSegment;
    public int TotalSegments => _totalSegments;
    public int RecordedWaypoints => _recordedWaypoints;
    public double SpeedOverride => _speedOverride;
    public int SpeedOverridePercent => (int)Math.Round(_speedOverride * 100.0);
    public bool EstopActive => _estopActive;
    public bool DriveFaultActive => AnyDriveFault;
    public bool DriveFaultPinActive => _driveFaultPinActive;
    public bool DriveFaultLatched => _driveFaultLatched;
    public bool DriveRunning => IsTelemetryFresh && _driveRunning;
    public ulong LastFeedbackSeq => _lastFeedbackSeq;
    public string SafetyVerdict => IsTelemetryFresh && _configured ? _safetyVerdict : "UNKNOWN";
    public int ViolationCode => _violationCode;
    public string LastRecoveryHint => _lastRecoveryHint;
    public string LastCommandError => _lastCommandError;
    public double[] JointDeg => (double[])Volatile.Read(ref _jointDeg).Clone();
    public double[] JointVelDegS => (double[])Volatile.Read(ref _jointVelDegS).Clone();
    public double[] TcpXyzMm => (double[])Volatile.Read(ref _tcpXyzMm).Clone();
    public double[] TcpRpyDeg => (double[])Volatile.Read(ref _tcpRpyDeg).Clone();
    public string ActiveModelId => _activeModelId;
    public string ActiveTcpId => _activeTcpId;
    public string ActiveFrameId => _activeFrameId;
    public IReadOnlyList<CatalogModelItemDto> CatalogModels => _catalogModels;
    public IReadOnlyList<ToolItemDto> ToolItems => _toolItems;
    public DeadmanSwitchPosition DeadmanPosition => _jog.DeadmanPosition;
    public bool DeadmanEngaged => _jog.DeadmanEngaged;
    public bool IsJogActive => _jog.IsJogActive || _extJogActive || _coordJogActive;
    public bool CanJog => CurrentGate() is var g && (g.PermitsNewJog(_jog.DeadmanPosition) || ((_jog.IsJogActive || _extJogActive) && g.PermitsActiveJog(_jog.DeadmanPosition)) || (_coordJogActive && PermitsActiveCoordJog(g)));
    private bool IsMotionFaultAckReady => _runnerState == "FAULT_LATCHED" && !_estopActive && !_driveFaultPinActive;
    private bool IsWeldFaultAckReady => IsWeldFaultLatched && (_runnerState is "IDLE" or "FAULT_LATCHED") &&
        _jobState is not ("RUNNING" or "PAUSING" or "PAUSED" or "STOPPING") &&
        !_estopActive && !_driveFaultPinActive && !_weldSnapshot!.PowerSourceFault && _weldSnapshot.GasPressureOk && !_weldSnapshot.ArcOn;
    private bool IsFaultAckReadyForCheck => IsTelemetryFresh && _configured && _hasAuthoritativeIo && !_weldPollFailed && !_extAxesPollFailed && !_seamPollFailed && !_workcell6dPollFailed && !_multiSeamZonePollFailed && !_wave7CellPollFailed && !_wave8OpsPollFailed && (IsWeldFaultLatched ? IsWeldFaultAckReady : IsMotionFaultAckReady);
    public bool CanCheckFaultStep1 => IsFaultAckReadyForCheck;
    public bool OperatorPhysicalCheckConfirmed { get => _operatorPhysicalCheckConfirmed; set { _operatorPhysicalCheckConfirmed = value && IsFaultAckReadyForCheck; NotifyAll(); } }
    public bool CanAcknowledgeFault => _operatorPhysicalCheckConfirmed && IsFaultAckReadyForCheck;

    public bool Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000)
    {
        try
        {
            _jog.OnWindowDeactivated(); EndExtJogHold(); ResetTransientState();
            _transport.Connect(repEndpoint, pubEndpoint, timeoutMs); _freshness.MarkConnected(_nowMs()); PollTelemetryCycle(); return IsTelemetryFresh;
        }
        catch (Exception ex) { _lastCommandError = ex.Message; Disconnect(); return false; }
    }

    public void Disconnect()
    {
        _jog.OnWindowDeactivated(); EndExtJogHold(); ResetTransientState();
        _freshness.MarkDisconnected(); try { _transport.Disconnect(); } catch { } NotifyAll();
    }

    public void EvaluateWatchdogTick() { if (!IsTelemetryFresh) { _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false; } TickAllKeepalives(CurrentGate()); NotifyAll(); }

    public void PollTelemetryCycle()
    {
        if (!_transport.IsConnected) { MarkCommsLost("disconnected"); return; }
        if (!_hasValidStatus || Freshness != ConnectionFreshnessState.ConnectedFresh) { _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false; UpdateAllGateStates(CurrentGate()); }
        bool sawSafetyEvent = false, sawBadPubWeld = false; long latestSafetyTs = -1;
        for (int i = 0; i < 64 && _transport.TryPollEvent(out var pubEnv, 0); i++)
        {
            if (pubEnv is null) continue;
            if (pubEnv.Type == "SAFETY_EVENT")
            {
                sawSafetyEvent = true; latestSafetyTs = Math.Max(latestSafetyTs, pubEnv.TsMs);
                _runnerState = "FAULT_LATCHED"; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false;
                if (TryNonNegInt(pubEnv.Payload, "violation_code", out int vci)) _violationCode = vci;
                if (OptStr(pubEnv.Payload, "recovery_hint", out var rhs)) _lastRecoveryHint = rhs;
                CutAllActiveJogs();
            }
            else if (!sawSafetyEvent && pubEnv.Type == "STATUS" && IpcCodec.TryReadStatus(pubEnv.Payload) is { } ps) ApplyStatus(ps);
            else if (!sawSafetyEvent && pubEnv.Type == "HOMING_STATE")
            {
                if (pubEnv.Payload["is_homed"] is JsonValue ih && ih.TryGetValue(out bool hb)) _isHomed = hb;
                if (OptStr(pubEnv.Payload, "runner_state", out var hrs) && hrs.Length > 0) _runnerState = hrs;
            }
            else if (pubEnv.Type == "JOB_PROGRESS")
            {
                if (OptStr(pubEnv.Payload, "job_id", out var jid)) _activeJobId = jid;
                if (OptStr(pubEnv.Payload, "state", out var jst) && jst.Length > 0) _jobState = jst;
                if (TryNonNegInt(pubEnv.Payload, "current_segment", out int cs)) _currentSegment = cs;
                if (TryNonNegInt(pubEnv.Payload, "total_segments", out int ts)) _totalSegments = ts;
            }
            else if (pubEnv.Type == "WELD_STATE")
            {
                if (IpcCodec.TryReadWeldState(pubEnv.Payload) is { Configured: true } pw) ApplyWeldState(pw);
                else { sawBadPubWeld = true; _hasValidWeldState = false; _weldSnapshot = null; _weldPollFailed = true; _operatorPhysicalCheckConfirmed = false; CutAllActiveJogs(); }
            }
        }
        if (!_transport.IsConnected) { MarkCommsLost("sub_disconnected"); return; }

        var stEnv = SendRaw("GET_STATUS", null);
        if (stEnv is not { Type: "STATUS", IsOk: true } || IpcCodec.TryReadStatus(stEnv.Payload) is not { } stDto) { MarkCommsLost(stEnv?.ErrorCode ?? "status_poll_failed"); return; }
        ApplyStatus(stDto, true);
        if (sawSafetyEvent && latestSafetyTs >= stEnv.TsMs) { _runnerState = "FAULT_LATCHED"; _operatorPhysicalCheckConfirmed = false; _operatorBeadDefectConfirmed = false; }

        if (_configured)
        {
            var ioEnv = SendRaw("GET_IO_STATE", null);
            if (ioEnv is not { Type: "IO_STATE", IsOk: true } || IpcCodec.TryReadIoState(ioEnv.Payload) is not { } ioDto)
            { _hasAuthoritativeIo = false; _hasValidJointPose = false; _hasValidWeldState = false; _weldSnapshot = null; _hasValidScanState = false; _scanSnapshot = null; _calibSnapshot = null; _hasValidDataPlane = false; _dataPlaneSnapshot = null; _modelRegistrySnapshot = null; _hasValidExtAxes = false; _extAxesSnapshot = null; _hasValidSeamTrack = false; _seamTrackSnapshot = null; _hasValidWorkcell6d = false; _workcell6dSnapshot = null; _hasValidMultiSeamZone = false; _multiSeamZoneSnapshot = null; _hasValidWave7Cell = false; _wave7CellSnapshot = null; _hasValidWave8Ops = false; _wave8OpsSnapshot = null; _rtQualSnapshot = null; _logbookEntries = Array.Empty<LogbookEntryDto>(); _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = ""; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false; UpdateAllGateStates(CurrentGate()); NotifyAll(); return; }
            _estopActive = ioDto.EstopActive; _driveFaultActive = ioDto.DriveFaultActive;
            _driveFaultPinActive = ioDto.DriveFaultPinActive; _driveFaultLatched = ioDto.DriveFaultLatched;
            _driveRunning = ioDto.DriveRunning; _lastFeedbackSeq = ioDto.LastFeedbackSeq; _safetyVerdict = ioDto.SafetyVerdict;
            if (ioDto.ViolationCode > 0 || _runnerState != "FAULT_LATCHED")
            {
                if (ioDto.ViolationCode != _violationCode) _operatorPhysicalCheckConfirmed = false;
                _violationCode = ioDto.ViolationCode;
            }
            _hasAuthoritativeIo = true;

            var jpEnv = SendRaw("GET_JOINT_POSITIONS", null);
            if (!_transport.IsConnected) { MarkCommsLost("jp_disconnected"); return; }
            _hasValidJointPose = jpEnv is { Type: "JOINT_POSITIONS", IsOk: true } && IpcCodec.TryReadJointPositions(jpEnv.Payload) is { } jp && TryApplyJointPose(jp);

            var wsEnv = SendRaw("GET_WELD_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("weld_disconnected"); return; }
            if (!sawBadPubWeld && wsEnv is { Type: "WELD_STATE", IsOk: true } && IpcCodec.TryReadWeldState(wsEnv.Payload) is { Configured: true } wsDto)
            { _weldSupported = true; _weldPollFailed = false; ApplyWeldState(wsDto); }
            else if (!sawBadPubWeld && !_weldSupported && wsEnv is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidWeldState = false; _weldSnapshot = null; _weldPollFailed = false; }
            else
            { _hasValidWeldState = false; _weldSnapshot = null; _weldPollFailed = true; _operatorPhysicalCheckConfirmed = false; CutAllActiveJogs(); }

            var ssEnv = SendRaw("GET_SCAN_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("scan_disconnected"); return; }
            if (ssEnv is { Type: "SCAN_STATE", IsOk: true } && IpcCodec.TryReadScanState(ssEnv.Payload) is { Configured: true } ssDto)
            { _scanSupported = true; _scanPollFailed = false; _hasValidScanState = true; _scanSnapshot = ssDto; }
            else if (!_scanSupported && ssEnv is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidScanState = false; _scanSnapshot = null; _scanPollFailed = false; }
            else { _hasValidScanState = false; _scanSnapshot = null; _scanPollFailed = true; }

            var dpEnv = SendRaw("GET_DATAPLANE_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("dataplane_disconnected"); return; }
            if (dpEnv is { Type: "DATAPLANE_STATE", IsOk: true } && IpcCodec.TryReadDataPlaneState(dpEnv.Payload) is { Configured: true } dpDto)
            {
                if (_modelRegistrySnapshot is not null && dpDto.RegistrySynced && dpDto.RegistryRevision != _modelRegistrySnapshot.Revision)
                { _modelRegistrySnapshot = null; _operatorModelRolloutConfirmed = false; }
                if (_dataPlaneSnapshot is not null && (_dataPlaneSnapshot.RegistryRevision != dpDto.RegistryRevision ||
                    _dataPlaneSnapshot.ActiveModelSha256 != dpDto.ActiveModelSha256 || _dataPlaneSnapshot.HasCanaryModel != dpDto.HasCanaryModel ||
                    _dataPlaneSnapshot.HasPreviousModel != dpDto.HasPreviousModel))
                    _operatorModelRolloutConfirmed = false;
                _dataplaneSupported = true; _dataplanePollFailed = false; _hasValidDataPlane = true; _dataPlaneSnapshot = dpDto;
            }
            else if (!_dataplaneSupported && dpEnv is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidDataPlane = false; _dataPlaneSnapshot = null; _dataplanePollFailed = false; }
            else { _hasValidDataPlane = false; _dataPlaneSnapshot = null; _modelRegistrySnapshot = null; _dataplanePollFailed = true; _operatorModelRolloutConfirmed = false; }

            var exEnv = SendRaw("GET_EXTERNAL_AXES", null);
            if (!_transport.IsConnected) { MarkCommsLost("ext_axes_disconnected"); return; }
            if (exEnv is { Type: "EXTERNAL_AXES_STATE", IsOk: true } && IpcCodec.TryReadExternalAxesState(exEnv.Payload) is { Configured: true } exDto)
            { _extAxesSupported = true; _extAxesPollFailed = false; _hasValidExtAxes = true; _extAxesSnapshot = exDto; }
            else if (!_extAxesSupported && exEnv is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidExtAxes = false; _extAxesSnapshot = null; _extAxesPollFailed = false; }
            else { _hasValidExtAxes = false; _extAxesSnapshot = null; _extAxesPollFailed = true; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; CutAllActiveJogs(); }

            var smEnv = SendRaw("GET_SEAM_TRACKING_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("seam_disconnected"); return; }
            if (smEnv is { Type: "SEAM_TRACKING_STATE", IsOk: true } && IpcCodec.TryReadSeamTrackingState(smEnv.Payload) is { Configured: true } smDto)
            { _seamSupported = true; _seamPollFailed = false; _hasValidSeamTrack = true; _seamTrackSnapshot = smDto; }
            else if (!_seamSupported && smEnv is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidSeamTrack = false; _seamTrackSnapshot = null; _seamPollFailed = false; }
            else { _hasValidSeamTrack = false; _seamTrackSnapshot = null; _seamPollFailed = true; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; CutAllActiveJogs(); }

            var wcEnv = SendRaw("GET_WORKCELL_6D_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("workcell6d_disconnected"); return; }
            if (wcEnv is { Type: "WORKCELL_6D_STATE", IsOk: true } && IpcCodec.TryReadWorkcell6dState(wcEnv.Payload) is { Configured: true } wcDto)
            { _workcell6dSupported = true; _workcell6dPollFailed = false; _hasValidWorkcell6d = true; _workcell6dSnapshot = wcDto; }
            else if (!_workcell6dSupported && wcEnv is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidWorkcell6d = false; _workcell6dSnapshot = null; _workcell6dPollFailed = false; }
            else { _hasValidWorkcell6d = false; _workcell6dSnapshot = null; _workcell6dPollFailed = true; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; CutAllActiveJogs(); }

            var mszEnv = SendRaw("GET_MULTISEAM_CAD_ZONE_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("multiseam_zone_disconnected"); return; }
            if (mszEnv is { Type: "MULTISEAM_CAD_ZONE_STATE", IsOk: true } && IpcCodec.TryReadMultiSeamCadZoneState(mszEnv.Payload) is { Configured: true } mszDto)
            {
                _multiSeamZoneSupported = true; _multiSeamZonePollFailed = false; _hasValidMultiSeamZone = true; _multiSeamZoneSnapshot = mszDto;
                if (!mszDto.HasCadProposal || mszDto.CadProposalId != _cadCandidatesPropId) { _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = ""; }
            }
            else if (!_multiSeamZoneSupported && mszEnv is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidMultiSeamZone = false; _multiSeamZoneSnapshot = null; _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = ""; _multiSeamZonePollFailed = false; }
            else { _hasValidMultiSeamZone = false; _multiSeamZoneSnapshot = null; _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = ""; _multiSeamZonePollFailed = true; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; CutAllActiveJogs(); }

            var w7Env = SendRaw("GET_WAVE7_CELL_SPLINE_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("wave7_disconnected"); return; }
            if (w7Env is { Type: "WAVE7_CELL_SPLINE_STATE", IsOk: true } && IpcCodec.TryReadWave7CellSplineState(w7Env.Payload) is { Configured: true } w7Dto)
            { _wave7CellSupported = true; _wave7CellPollFailed = false; _hasValidWave7Cell = true; _wave7CellSnapshot = w7Dto; if (w7Dto.PayloadCorrupt || !w7Dto.PayloadGateOk) CutAllActiveJogs(); }
            else if (!_wave7CellSupported && w7Env is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidWave7Cell = false; _wave7CellSnapshot = null; _wave7CellPollFailed = false; }
            else { _hasValidWave7Cell = false; _wave7CellSnapshot = null; _wave7CellPollFailed = true; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; CutAllActiveJogs(); }

            var w8Env = SendRaw("GET_WAVE8_CELL_OPS_STATE", null);
            if (!_transport.IsConnected) { MarkCommsLost("wave8_disconnected"); return; }
            if (w8Env is { Type: "WAVE8_CELL_OPS_STATE", IsOk: true } && IpcCodec.TryReadWave8CellOpsState(w8Env.Payload) is { Configured: true } w8Dto)
            { if (_wave8OpsSnapshot is not null && _wave8OpsSnapshot.BeadProposalId != w8Dto.BeadProposalId) _operatorBeadDefectConfirmed = false; _wave8OpsSupported = true; _wave8OpsPollFailed = false; _hasValidWave8Ops = true; _wave8OpsSnapshot = w8Dto; if (IsWave8MotionBlocked) CutAllActiveJogs(); }
            else if (!_wave8OpsSupported && w8Env is { Type: "OK_ACK" } or { ErrorCode: "UNSUPPORTED_COMMAND" })
            { _hasValidWave8Ops = false; _wave8OpsSnapshot = null; _wave8OpsPollFailed = false; }
            else { _hasValidWave8Ops = false; _wave8OpsSnapshot = null; _rtQualSnapshot = null; _logbookEntries = Array.Empty<LogbookEntryDto>(); _wave8OpsPollFailed = true; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false; CutAllActiveJogs(); }
        }
        else { _hasAuthoritativeIo = false; _hasValidJointPose = false; _hasValidWeldState = false; _weldSnapshot = null; _hasValidScanState = false; _scanSnapshot = null; _calibSnapshot = null; _hasValidDataPlane = false; _dataPlaneSnapshot = null; _modelRegistrySnapshot = null; _hasValidExtAxes = false; _extAxesSnapshot = null; _hasValidSeamTrack = false; _seamTrackSnapshot = null; _hasValidWorkcell6d = false; _workcell6dSnapshot = null; _hasValidMultiSeamZone = false; _multiSeamZoneSnapshot = null; _hasValidWave7Cell = false; _wave7CellSnapshot = null; _hasValidWave8Ops = false; _wave8OpsSnapshot = null; _rtQualSnapshot = null; _logbookEntries = Array.Empty<LogbookEntryDto>(); _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = ""; _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false; }

        _freshness.RecordValidMessage(_nowMs());
        if (!IsFaultAckReadyForCheck) _operatorPhysicalCheckConfirmed = false;
        if (!CanConfirmModelRollout) _operatorModelRolloutConfirmed = false;
        if (!CanConfirmBeadDefectAckInT1) _operatorBeadDefectConfirmed = false;
        TickAllKeepalives(CurrentGate());
        NotifyAll();
    }

    public bool RefreshCatalogAndTools()
    {
        var cat = SendRaw("GET_ROBOT_CATALOG", null);
        if (cat is not { Type: "ROBOT_CATALOG", IsOk: true }) return false;
        if (OptStr(cat.Payload, "active_model_id", out var amid)) _activeModelId = amid;
        var models = new List<CatalogModelItemDto>();
        if (cat.Payload["models"] is JsonArray ma)
            foreach (var n in ma)
                if (n is JsonObject o && OptStr(o, "model_id", out var mid) && mid.Length > 0)
                {
                    int nj = TryNonNegInt(o, "num_joints", out int nji) && nji > 0 ? nji : 6;
                    int arm = TryNonNegInt(o, "arm_dof", out int ai) && ai > 0 ? ai : Math.Min(6, nj);
                    int ext = TryNonNegInt(o, "num_external_axes", out int ei) ? ei : 0;
                    ushort mk = (ushort)(TryNonNegInt(o, "joint_kind_mask11", out int mki) && mki <= 0x7FF ? mki : 0);
                    models.Add(new CatalogModelItemDto(mid, OptStr(o, "robot_name", out var rn) && rn.Length > 0 ? rn : mid, nj, arm, ext, mk));
                }
        _catalogModels = models;

        var tl = SendRaw("GET_TOOL_LIST", null);
        if (tl is { Type: "TOOL_LIST", IsOk: true } && tl.Payload["tools"] is JsonArray ta)
        {
            if (OptStr(tl.Payload, "active_tcp_id", out var atid)) _activeTcpId = atid;
            var tools = new List<ToolItemDto>();
            foreach (var n in ta)
            {
                if (n is not JsonObject o || !OptStr(o, "tcp_id", out var tid) || tid.Length == 0) continue;
                if (!TryReadVec3(o["tcp_xyz_mm"], false, out var xyz) || !TryReadVec3(o["tcp_rpy_rad"], true, out var rpyDeg)) continue;
                tools.Add(new ToolItemDto(tid, OptStr(o, "frame_id", out var fid) && fid.Length > 0 ? fid : "base", OptStr(o, "description", out var desc) ? desc : "",
                    xyz, rpyDeg, o["is_active"] is JsonValue ia && ia.TryGetValue(out bool iab) && iab, o["compatible_with_active_robot"] is JsonValue cp && cp.TryGetValue(out bool cpb) && cpb));
            }
            _toolItems = tools;
        }
        NotifyAll(); return true;
    }

    public bool SelectRobotModel(string modelId, string tcpId = "welding_torch")
    {
        if (!IsTelemetryFresh || !IsSafeIdentifier(modelId) || !IsSafeIdentifier(tcpId)) return false;
        EndAllJogHolds("select_model");
        if (!ExecCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = modelId, ["tcp_id"] = tcpId })) return false;
        _activeModelId = modelId; _activeTcpId = tcpId; _calibSnapshot = null; _modelRegistrySnapshot = null; _rtQualSnapshot = null; _logbookEntries = Array.Empty<LogbookEntryDto>(); _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = ""; _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false;
        PollTelemetryCycle(); _ = RefreshCatalogAndTools(); _ = RefreshCalibrationState(); return true;
    }
    public bool UpsertTool(string tcpId, double[] xyzMm, double[] rpyDeg, string description = "")
    {
        if (!IsTelemetryFresh || !IsSafeIdentifier(tcpId) || xyzMm is not { Length: 3 } || rpyDeg is not { Length: 3 } || description is null || description.Length > 256) return false;
        for (int i = 0; i < 3; i++) if (!double.IsFinite(xyzMm[i]) || !double.IsFinite(rpyDeg[i])) return false;
        EndAllJogHolds("upsert_tool");
        var pl = new JsonObject { ["tcp_id"] = tcpId, ["frame_id"] = "base", ["description"] = description, ["tcp_xyz_mm"] = new JsonArray(xyzMm[0], xyzMm[1], xyzMm[2]), ["tcp_rpy_rad"] = new JsonArray(HmiUnits.DegToRad(rpyDeg[0]), HmiUnits.DegToRad(rpyDeg[1]), HmiUnits.DegToRad(rpyDeg[2])) };
        if (!ExecCommand("UPSERT_TOOL", pl)) return false;
        _ = RefreshCatalogAndTools(); return true;
    }
    public bool SelectActiveTool(string tcpId)
    {
        if (!IsSystemSafeReady || !IsSafeIdentifier(tcpId)) return false;
        EndAllJogHolds("select_tool");
        if (!ExecCommand("SELECT_ACTIVE_TOOL", new JsonObject { ["tcp_id"] = tcpId })) return false;
        _activeTcpId = tcpId; _calibSnapshot = null; _operatorModelRolloutConfirmed = false;
        PollTelemetryCycle(); _ = RefreshCatalogAndTools(); _ = RefreshCalibrationState(); return true;
    }
    public bool SetOperationMode(string mode)
    {
        if (!CanModifyModeOrOverride || mode is not ("MANUAL_T1" or "AUTO")) return false;
        if (mode != "MANUAL_T1") EndAllJogHolds("mode_switch");
        _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false;
        bool ok = ExecCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = mode }); if (ok) PollTelemetryCycle(); return ok;
    }
    public bool SetSpeedOverride(double overridePct)
    {
        if (!CanModifyModeOrOverride || !double.IsFinite(overridePct) || overridePct < 0.0 || overridePct > 1.0) return false;
        bool ok = ExecCommand("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = overridePct == 0.0 ? 0.0 : overridePct }); if (ok) PollTelemetryCycle(); return ok;
    }
    public bool StartHoming(double speedScale = 0.10)
    {
        if (!IsSystemSafeReady || IsWeldFaultLatched || IsWave8MotionBlocked || _operationMode != "MANUAL_T1" || !double.IsFinite(speedScale) || speedScale <= 0.0 || speedScale > JogDeadmanCoordinator.MaxManualT1Scale) return false;
        EndAllJogHolds("start_homing"); bool ok = ExecCommand("START_HOMING", new JsonObject { ["speed_scale"] = speedScale }); if (ok) PollTelemetryCycle(); return ok;
    }
    public bool StopHoming() { EndAllJogHolds("stop_homing"); bool ok = ExecCommand("STOP_HOMING", null); PollTelemetryCycle(); return ok; }
    public void SetDeadmanPosition(DeadmanSwitchPosition pos)
    {
        var gate = CurrentGate(); _jog.SetDeadmanPosition(pos, gate);
        UpdateAllGateStates(gate);
        NotifyAll();
    }
    public bool PressJointJog(int jointIdx, double stepDeg, double t1Scale = 0.10)
        => PressMixedJointJog(jointIdx, stepDeg, t1Scale);
    public bool PressCartesianJog(double dxMm, double dyMm, double dzMm, double t1Scale = 0.10) { bool ok = !IsWeldFaultLatched && !_extJogActive && !_coordJogActive && _jog.TryBeginCartesianJog(dxMm, dyMm, dzMm, t1Scale, CurrentGate()); NotifyAll(); return ok; }
    public void ReleaseJog() { EndAllJogHolds("button_released"); NotifyAll(); }
    public void OnWindowDeactivated() { _jog.OnWindowDeactivated(); EndExtJogHold(); NotifyAll(); }

    public bool SetPositionerAngle(double e1Deg, double e2Deg, double speedScale = 0.20)
    {
        if (!PositionerSupervisionFormatter.IsValidPositionerAngleArgs(e1Deg, e2Deg, speedScale))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_positioner_angle_args"); return false; }
        if (!PreCheckPosT1() || IsWave8MotionBlocked) return false;
        EndAllJogHolds("set_positioner_angle");
        return _runnerState == "IDLE" && ExecAndSyncScan("SET_POSITIONER_ANGLE", new JsonObject { ["e1_rad"] = HmiUnits.DegToRad(e1Deg), ["e2_rad"] = HmiUnits.DegToRad(e2Deg), ["speed_scale"] = speedScale });
    }
    public bool StartPositionerCalibration(string phase, double verifyToleranceMm = 1.0, int verifyPoints = 3)
    {
        if (!PositionerSupervisionFormatter.IsValidPosCalibArgs(phase, verifyToleranceMm, verifyPoints))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_positioner_calib_args"); return false; }
        if (!PreCheckPosT1()) return false;
        EndAllJogHolds("start_pos_calib");
        return _runnerState == "IDLE" && ExecAndSyncScan("START_POSITIONER_CALIB", new JsonObject { ["phase"] = phase, ["verify_tolerance_mm"] = verifyToleranceMm, ["verify_points"] = verifyPoints });
    }
    public bool RecordPositionerPoint(double[]? tcpBaseMm = null, double? e1Deg = null, double? e2Deg = null)
    {
        if ((tcpBaseMm is not null && (tcpBaseMm.Length != 3 || tcpBaseMm.Any(v => !double.IsFinite(v) || Math.Abs(v) > 1e6))) ||
            (e1Deg is { } d1 && (!double.IsFinite(d1) || Math.Abs(d1) > 720.0)) ||
            (e2Deg is { } d2 && (!double.IsFinite(d2) || Math.Abs(d2) > 720.0)))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_record_positioner_point"); return false; }
        if (!PreCheckPosT1()) return false;
        var pl = new JsonObject();
        if (tcpBaseMm is not null) pl["tcp_base_mm"] = new JsonArray(tcpBaseMm[0], tcpBaseMm[1], tcpBaseMm[2]);
        if (e1Deg is { } a1) pl["e1_rad"] = HmiUnits.DegToRad(a1);
        if (e2Deg is { } a2) pl["e2_rad"] = HmiUnits.DegToRad(a2);
        EndAllJogHolds("record_pos_pt");
        return _runnerState == "IDLE" && ExecAndSyncScan("RECORD_POSITIONER_POINT", pl);
    }
    public bool FinishPositionerCalibration()
    {
        if (!PreCheckPosT1()) return false;
        EndAllJogHolds("finish_pos_calib");
        return _runnerState == "IDLE" && ExecAndSyncScan("FINISH_POSITIONER_CALIB", new JsonObject());
    }
    public bool PlanRtcpWeldJob(string jobId, JsonArray seamPointsWpMm, double[] seamNormalWp, double? travelSpeedMmS = null, JsonObject? worldSnapshot = null, JsonArray? pointNormalsWp = null)
    {
        if (!IsSafeIdentifier(jobId) || !PositionerSupervisionFormatter.IsValidRtcpPlanArgs(seamPointsWpMm, seamNormalWp, travelSpeedMmS, pointNormalsWp))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_rtcp_weld_args"); return false; }
        var pl = new JsonObject { ["job_id"] = jobId, ["seam_points_wp_mm"] = seamPointsWpMm.DeepClone(), ["seam_normal_wp"] = new JsonArray(seamNormalWp[0], seamNormalWp[1], seamNormalWp[2]) };
        if (travelSpeedMmS is { } ts) pl["travel_speed_mm_s"] = ts;
        if (worldSnapshot is not null) pl["world_snapshot"] = worldSnapshot.DeepClone();
        if (pointNormalsWp is not null) pl["point_normals_wp"] = pointNormalsWp.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: rtcp_payload_too_large" : "INVALID_PAYLOAD: invalid_rtcp_json"); return false; }
        if (!PreCheckRtcpPlan()) return false;
        EndAllJogHolds("plan_rtcp_weld");
        return _runnerState == "IDLE" && ExecAndSyncScan("PLAN_RTCP_WELD_JOB", pl);
    }

    public bool ConfigureSeamTracking(bool enabled, string jointPreset = "v_groove", double maxLateralMm = 3.5,
        double maxHeightMm = 3.5, double maxStepRateMmS = 25.0, bool requireArcOn = true, double maxStaleMs = 150.0,
        double[]? seamTangentBase = null, double[]? surfaceNormalBase = null)
    {
        if (!SeamTrackingSupervisionFormatter.IsValidSeamTrackArgs(jointPreset, maxLateralMm, maxHeightMm, maxStepRateMmS, maxStaleMs, seamTangentBase, surfaceNormalBase))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_seam_tracking_args"); return false; }
        if (enabled ? !CanEnableSeamTracking : !CanDisableOrResetSeamTracking) return false;
        var pl = new JsonObject
        {
            ["enabled"] = enabled, ["joint_preset"] = jointPreset, ["max_lateral_mm"] = maxLateralMm,
            ["max_height_mm"] = maxHeightMm, ["max_step_rate_mm_s"] = maxStepRateMmS, ["require_arc_on"] = requireArcOn, ["max_stale_ms"] = maxStaleMs
        };
        if (seamTangentBase is not null) pl["seam_tangent_base"] = new JsonArray(seamTangentBase[0], seamTangentBase[1], seamTangentBase[2]);
        if (surfaceNormalBase is not null) pl["surface_normal_base"] = new JsonArray(surfaceNormalBase[0], surfaceNormalBase[1], surfaceNormalBase[2]);
        EndAllJogHolds("configure_seam_track");
        return ExecAndSyncScan("CONFIGURE_SEAM_TRACKING", pl);
    }

    public bool ResetSeamTracking()
    {
        if (!CanDisableOrResetSeamTracking) return false;
        EndAllJogHolds("reset_seam_track");
        return ExecAndSyncScan("RESET_SEAM_TRACKING", new JsonObject());
    }
    public bool RecordWaypoint(string kind = "JOINT", double speedScale = 0.25)
    {
        if (!IsSystemSafeReady || IsWeldFaultLatched || kind is not ("JOINT" or "CARTESIAN") || !double.IsFinite(speedScale) || speedScale <= 0.0 || speedScale > 1.0) return false;
        bool ok = ExecCommand("RECORD_WAYPOINT", new JsonObject { ["kind"] = kind, ["speed_scale"] = speedScale }); if (ok) PollTelemetryCycle(); return ok;
    }
    public bool SaveTeachPath(string jobId, bool clearAfterSave = false)
    { if (!IsSystemSafeReady || IsWeldFaultLatched || !IsSafeIdentifier(jobId)) return false; bool ok = ExecCommand("SAVE_TEACH_PATH", new JsonObject { ["job_id"] = jobId, ["clear_after_save"] = clearAfterSave }); if (ok) PollTelemetryCycle(); return ok; }
    public bool LoadJob(string jobId) { if (!IsSystemSafeReady || IsWeldFaultLatched || !IsSafeIdentifier(jobId)) return false; bool ok = ExecCommand("LOAD_JOB", new JsonObject { ["job_id"] = jobId }); if (ok) PollTelemetryCycle(); return ok; }
    public bool StartJob(bool allowT1DryRun = false)
    {
        if (!IsSystemSafeReady || IsWave8MotionBlocked || (allowT1DryRun && _operationMode != "MANUAL_T1")) return false;
        EndAllJogHolds("start_job"); bool ok = ExecCommand("START_JOB", new JsonObject { ["allow_t1_dry_run"] = allowT1DryRun }); if (ok) PollTelemetryCycle(); return ok;
    }
    public bool PauseJob() { bool ok = ExecCommand("PAUSE_JOB", null); PollTelemetryCycle(); return ok; }
    public bool ResumeJob() { if (!IsSystemSafeReady || IsWeldFaultLatched || IsWave8MotionBlocked) return false; bool ok = ExecCommand("RESUME_JOB", null); PollTelemetryCycle(); return ok; }
    public bool StopJob() { EndAllJogHolds("stop_job"); bool ok = ExecCommand("STOP_JOB", null); PollTelemetryCycle(); return ok; }

    public bool SetWeldRecipe(string recipeId, double wireFeedMmMin, double voltageV, double currentA, double travelSpeedMmS,
        double preflowMs = 2.0, double craterFillMs = 3.0, double postflowMs = 3.0, double craterWireFeedMmMin = 3500.0, double craterVoltageV = 17.5)
    {
        if (!IsSystemSafeReady || IsWeldFaultLatched || !IsSafeIdentifier(recipeId) ||
            !WeldSupervisionFormatter.IsValidRecipeArgs(wireFeedMmMin, voltageV, currentA, travelSpeedMmS, preflowMs, craterFillMs, postflowMs, craterWireFeedMmMin, craterVoltageV))
            return false;
        EndAllJogHolds("set_weld_recipe");
        var pl = new JsonObject
        {
            ["recipe_id"] = recipeId, ["wire_feed_mm_min"] = wireFeedMmMin, ["voltage_v"] = voltageV, ["current_a"] = currentA,
            ["travel_speed_mm_s"] = travelSpeedMmS, ["preflow_ms"] = preflowMs, ["crater_fill_ms"] = craterFillMs, ["postflow_ms"] = postflowMs,
            ["crater_wire_feed_mm_min"] = craterFillMs > 0.0 ? craterWireFeedMmMin : 0.0, ["crater_voltage_v"] = craterFillMs > 0.0 ? craterVoltageV : 0.0
        };
        bool ok = ExecCommand("SET_WELD_RECIPE", pl); if (ok) PollTelemetryCycle(); return ok;
    }

    public bool ConfigureWeave(string pattern, double amplitudeMm = 0.0, double wavelengthMm = 10.0, double[]? lateralDirBase = null, double figure8Ratio = 0.5)
    {
        if (!IsSystemSafeReady || IsWeldFaultLatched || !WeldSupervisionFormatter.IsValidWeaveArgs(pattern, amplitudeMm, wavelengthMm, lateralDirBase, figure8Ratio)) return false;
        EndAllJogHolds("configure_weave");
        var pl = new JsonObject { ["pattern"] = pattern, ["amplitude_mm"] = pattern == "NONE" ? 0.0 : amplitudeMm, ["wavelength_mm"] = pattern == "NONE" ? 10.0 : wavelengthMm, ["figure8_ratio"] = figure8Ratio };
        if (lateralDirBase is { Length: 3 }) pl["lateral_dir_base"] = new JsonArray(lateralDirBase[0], lateralDirBase[1], lateralDirBase[2]);
        bool ok = ExecCommand("WEAVE_CONFIG", pl); if (ok) PollTelemetryCycle(); return ok;
    }

    public bool PlanContinuousWeldJob(string jobId, double[] startPosMm, double[] startQuatWxyz, JsonArray segments,
        double[]? approachOffsetMm = null, double[]? retractOffsetMm = null, JsonObject? worldSnapshot = null)
    {
        static bool ValidOffset(double[]? v)
        {
            if (v is null) return true;
            if (v.Length != 3 || !double.IsFinite(v[0]) || !double.IsFinite(v[1]) || !double.IsFinite(v[2])) return false;
            double n = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            return double.IsFinite(n) && n <= 500.0;
        }
        static bool ValidPoseNode(JsonNode? n)
        {
            if (n is not JsonObject po || !TryReadVec3(po["pos_mm"], false, out var pos) || po["quat_wxyz"] is not JsonArray qa || qa.Count != 4) return false;
            var q = new double[4];
            for (int i = 0; i < 4; i++)
            {
                if (qa[i] is not JsonValue jv) return false;
                bool ok = jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out q[i]))
                    : (jv.TryGetValue(out q[i]) || (jv.TryGetValue(out long lv) && (q[i] = lv) == lv) || (jv.TryGetValue(out int iv) && (q[i] = iv) == iv));
                if (!ok || !double.IsFinite(q[i])) return false;
            }
            return WeldSupervisionFormatter.IsValidPoseArgs(pos, q);
        }
        if (!IsSafeIdentifier(jobId) || !WeldSupervisionFormatter.IsValidPoseArgs(startPosMm, startQuatWxyz) ||
            segments is null || segments.Count is < 1 or > 64 || !ValidOffset(approachOffsetMm) || !ValidOffset(retractOffsetMm))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_continuous_weld_args"); return false; }
        foreach (var item in segments)
        {
            if (item is not JsonObject so || !OptStr(so, "kind", out var ks) || ks is not ("MOVE_L" or "MOVE_C") ||
                !ValidPoseNode(so["target_pose"]) || (ks == "MOVE_C" && !ValidPoseNode(so["via_pose"])) ||
                !OptFiniteNum(so, "v_max_mm_s", 0.0, true) || !OptFiniteNum(so, "a_max_mm_s2", 0.0, true) ||
                !OptFiniteNum(so, "j_max_mm_s3", 0.0, true) || !OptFiniteNum(so, "blend_radius_mm", 0.0, false))
            { ReportClientValidationError("INVALID_PAYLOAD: invalid_continuous_segment"); return false; }
        }
        var pl = new JsonObject
        {
            ["job_id"] = jobId,
            ["seam_start_pose"] = new JsonObject { ["pos_mm"] = new JsonArray(startPosMm[0], startPosMm[1], startPosMm[2]), ["quat_wxyz"] = new JsonArray(startQuatWxyz[0], startQuatWxyz[1], startQuatWxyz[2], startQuatWxyz[3]) },
            ["segments"] = segments.DeepClone()
        };
        if (approachOffsetMm is not null) pl["approach_offset_mm"] = new JsonArray(approachOffsetMm[0], approachOffsetMm[1], approachOffsetMm[2]);
        if (retractOffsetMm is not null) pl["retract_offset_mm"] = new JsonArray(retractOffsetMm[0], retractOffsetMm[1], retractOffsetMm[2]);
        if (worldSnapshot is not null) pl["world_snapshot"] = worldSnapshot.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: continuous_weld_payload_too_large" : "INVALID_PAYLOAD: invalid_continuous_json"); return false; }
        if (!IsSystemSafeReady || !HasValidJointPose || IsWeldFaultLatched || IsWave8MotionBlocked) return false;
        EndAllJogHolds("plan_continuous_weld");
        return ExecAndSyncScan("PLAN_CONTINUOUS_WELD_JOB", pl);
    }

    public bool ImportWeldJob(string jobId)
    {
        if (!IsSystemSafeReady || IsWeldFaultLatched || !IsSafeIdentifier(jobId)) return false;
        EndAllJogHolds("import_weld_job");
        bool ok = ExecCommand("IMPORT_WELD_JOB", new JsonObject { ["job_id"] = jobId }); PollTelemetryCycle(); return ok;
    }

    public bool ImportWeldJobJson(string weldJobJson)
    {
        if (!IsSystemSafeReady || IsWeldFaultLatched || string.IsNullOrWhiteSpace(weldJobJson) || Encoding.UTF8.GetByteCount(weldJobJson) > 60000) return false;
        EndAllJogHolds("import_weld_job_json");
        bool ok = ExecCommand("IMPORT_WELD_JOB", new JsonObject { ["weld_job_json"] = weldJobJson }); PollTelemetryCycle(); return ok;
    }

    public bool ManualArcStop()
    {
        EndAllJogHolds("manual_arc_stop");
        bool ok = ExecCommand("WELD_ARC_STOP", null); PollTelemetryCycle(); return ok;
    }

    public bool RefreshCalibrationState()
    {
        if (!IsTelemetryFresh || !_configured) { _calibSnapshot = null; NotifyAll(); return false; }
        var env = SendRaw("GET_CALIBRATION_STATE", null);
        if (env is not { Type: "CALIBRATION_STATE", IsOk: true } || IpcCodec.TryReadCalibrationState(env.Payload) is not { Configured: true } dto)
        { _calibSnapshot = null; NotifyAll(); return false; }
        _calibSnapshot = dto; NotifyAll(); return true;
    }

    public bool StartTcpCalibration(string tcpId = "tcp_calibrated", double maxRmsMm = 2.0)
    {
        if (!ScanSupervisionFormatter.IsValidTcpCalibArgs(tcpId, maxRmsMm)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_tcp_calib_args"); return false; }
        if (!CanCalibrateInT1) return false;
        EndAllJogHolds("start_tcp_calib");
        bool ok = ExecCommand("START_TCP_CALIBRATION", new JsonObject { ["tcp_id"] = tcpId, ["max_rms_mm"] = maxRmsMm });
        if (ok) _ = RefreshCalibrationState();
        return ok;
    }

    public bool RecordTcpCalibrationPoint(double[]? qRad = null)
    {
        if (!CanCalibrateInT1) return false;
        JsonObject? pl = null;
        if (qRad is not null)
        {
            if (qRad.Length != 6 || qRad.Any(v => !double.IsFinite(v))) { ReportClientValidationError("INVALID_PAYLOAD: invalid_q_rad"); return false; }
            pl = new JsonObject { ["q_rad"] = new JsonArray(qRad[0], qRad[1], qRad[2], qRad[3], qRad[4], qRad[5]) };
        }
        EndAllJogHolds("record_tcp_calib_pt");
        bool ok = ExecCommand("RECORD_CALIBRATION_POINT", pl);
        if (ok) _ = RefreshCalibrationState();
        return ok;
    }

    public bool FinishTcpCalibration()
    {
        if (!CanCalibrateInT1) return false;
        EndAllJogHolds("finish_tcp_calib");
        bool ok = ExecCommand("FINISH_CALIBRATION", null);
        if (ok) { _ = RefreshCatalogAndTools(); _ = RefreshCalibrationState(); }
        return ok;
    }

    public bool StartBaseCalibration(string frameId)
    {
        if (!ScanSupervisionFormatter.IsValidBaseFrameId(frameId)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_base_frame_id"); return false; }
        if (!CanCalibrateInT1) return false;
        EndAllJogHolds("start_base_calib");
        bool ok = ExecCommand("START_BASE_CALIBRATION", new JsonObject { ["frame_id"] = frameId });
        if (ok) _ = RefreshCalibrationState();
        return ok;
    }

    public bool RecordBaseCalibrationPoint(double[]? pointBaseMm = null)
    {
        if (!CanCalibrateInT1) return false;
        JsonObject? pl = null;
        if (pointBaseMm is not null)
        {
            if (pointBaseMm.Length != 3 || pointBaseMm.Any(v => !double.IsFinite(v))) { ReportClientValidationError("INVALID_PAYLOAD: invalid_point_base_mm"); return false; }
            pl = new JsonObject { ["point_base_mm"] = new JsonArray(pointBaseMm[0], pointBaseMm[1], pointBaseMm[2]) };
        }
        EndAllJogHolds("record_base_calib_pt");
        bool ok = ExecCommand("RECORD_BASE_POINT", pl);
        if (ok) _ = RefreshCalibrationState();
        return ok;
    }

    public bool FinishBaseCalibration()
    {
        if (!CanCalibrateInT1) return false;
        EndAllJogHolds("finish_base_calib");
        bool ok = ExecCommand("FINISH_BASE_CALIBRATION", null);
        if (ok) _ = RefreshCalibrationState();
        return ok;
    }

    public bool TriggerScan(string workpieceFrameId = "workpiece", double seamLengthMm = 30.0, JsonArray? fixtureObstacles = null, string? fixturePreset = null, string? jointType = null)
    {
        if (!ScanSupervisionFormatter.IsValidScanArgs(workpieceFrameId, seamLengthMm)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_scan_start_args"); return false; }
        if (fixtureObstacles is { Count: > 64 }) { ReportClientValidationError("INVALID_PAYLOAD: too_many_fixture_obstacles"); return false; }
        if (fixturePreset is not null && !IsSafeIdentifier(fixturePreset)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_fixture_preset"); return false; }
        if (jointType is not null)
        {
            string? mapped = jointType switch { "V_GROOVE" => "laser_v_groove", "LAP_JOINT" => "laser_lap", "FILLET_JOINT" => "laser_fillet", _ => null };
            if (mapped is null || (fixturePreset is not null && fixturePreset != mapped)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_or_conflicting_joint_type"); return false; }
        }
        var pl = new JsonObject { ["workpiece_frame_id"] = workpieceFrameId, ["seam_length_mm"] = seamLengthMm };
        if (fixtureObstacles is not null) pl["fixture_obstacles"] = fixtureObstacles.DeepClone();
        if (fixturePreset is not null) pl["fixture_preset"] = fixturePreset;
        if (jointType is not null) pl["joint_type"] = jointType;
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: scan_payload_too_large" : "INVALID_PAYLOAD: invalid_scan_json"); return false; }
        if (!CanTriggerScan) return false;
        EndAllJogHolds("trigger_scan");
        return ExecAndSyncScan("SCAN_START", pl);
    }

    public bool AcceptSeamProposal(double maxSceneAgeMs = 30000.0)
    {
        if (!double.IsFinite(maxSceneAgeMs) || maxSceneAgeMs <= 0.0 || maxSceneAgeMs > 600000.0) { ReportClientValidationError("INVALID_PAYLOAD: invalid_max_scene_age_ms"); return false; }
        if (!CanAcceptSeamProposal) return false;
        EndAllJogHolds("accept_seam");
        return ExecAndSyncScan("REVIEW_SEAM_PROPOSAL", new JsonObject { ["proposal_id"] = _scanSnapshot!.ProposalId, ["decision"] = "accept", ["max_scene_age_ms"] = maxSceneAgeMs });
    }

    public bool RejectSeamProposal()
    {
        if (!CanRejectSeamProposal) return false;
        EndAllJogHolds("reject_seam");
        return ExecAndSyncScan("REVIEW_SEAM_PROPOSAL", new JsonObject { ["proposal_id"] = _scanSnapshot!.ProposalId, ["decision"] = "reject" });
    }

    private bool PreCheckWorkcellCalibT1() => IsSystemSafeReady && !_workcell6dPollFailed && _isHomed && _operationMode == "MANUAL_T1" && IsNoActiveAnyJob && Workcell6dState is not { HandEyeCorrupt: true };

    public bool CalibrateTcpOrientationAbc(string tcpId, double[] qRefDeg, double[] qNegXDeg, double[] qNegYDeg, double[]? preservedXyzMm = null)
    {
        if (!Workcell6dSupervisionFormatter.IsValidTcpAbcArgs(tcpId, qRefDeg, qNegXDeg, qNegYDeg, preservedXyzMm))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_tcp_abc_args"); return false; }
        if (!PreCheckWorkcellCalibT1()) return false;
        static JsonArray DegArrToRad(double[] d) => new(HmiUnits.DegToRad(d[0]), HmiUnits.DegToRad(d[1]), HmiUnits.DegToRad(d[2]), HmiUnits.DegToRad(d[3]), HmiUnits.DegToRad(d[4]), HmiUnits.DegToRad(d[5]));
        var pl = new JsonObject { ["tcp_id"] = tcpId, ["q_ref_rad"] = DegArrToRad(qRefDeg), ["q_negx_rad"] = DegArrToRad(qNegXDeg), ["q_negy_rad"] = DegArrToRad(qNegYDeg) };
        if (preservedXyzMm is not null) pl["preserved_tcp_xyz_mm"] = new JsonArray(preservedXyzMm[0], preservedXyzMm[1], preservedXyzMm[2]);
        EndAllJogHolds("calib_tcp_abc");
        bool ok = _runnerState == "IDLE" && ExecAndSyncScan("CALIBRATE_TCP_ORIENTATION_ABC", pl);
        if (ok) _ = RefreshCatalogAndTools();
        return ok;
    }

    public bool CalibrateBaseIndirect4Pt(string frameId, JsonArray cadPointsWpMm, JsonArray tcpPointsBaseMm, double maxErrorMm = 1.5)
    {
        if (!ScanSupervisionFormatter.IsSafeNonBaseId(frameId, allowBase: false) || !double.IsFinite(maxErrorMm) || maxErrorMm is <= 0.0 or > 20.0 ||
            !Workcell6dSupervisionFormatter.IsValidJsonArrSeq(cadPointsWpMm, 3, 4, 64, 1e5) ||
            !Workcell6dSupervisionFormatter.IsValidJsonArrSeq(tcpPointsBaseMm, 3, cadPointsWpMm.Count, cadPointsWpMm.Count, 1e5))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_base_indirect_args"); return false; }
        if (!PreCheckWorkcellCalibT1()) return false;
        var pl = new JsonObject { ["frame_id"] = frameId, ["cad_points_wp_mm"] = cadPointsWpMm.DeepClone(), ["tcp_points_base_mm"] = tcpPointsBaseMm.DeepClone(), ["max_error_mm"] = maxErrorMm };
        EndAllJogHolds("calib_base_indirect");
        bool ok = _runnerState == "IDLE" && ExecAndSyncScan("CALIBRATE_BASE_INDIRECT_4PT", pl);
        if (ok) _ = RefreshCalibrationState();
        return ok;
    }

    public bool CalibrateHandEye(string sensorId, JsonArray tSensorTargetSeq, JsonArray? jointSamplesDeg = null, JsonArray? tBaseFlangeSeq = null, double maxRmsMm = 1.0, bool? syncToPerception = null)
    {
        if (!ScanSupervisionFormatter.IsSafeNonBaseId(sensorId, allowBase: true) || !double.IsFinite(maxRmsMm) || maxRmsMm is <= 0.0 or > 20.0 ||
            !Workcell6dSupervisionFormatter.IsValidJsonArrSeq(tSensorTargetSeq, 16, 4, 64, 1e6) ||
            (jointSamplesDeg is null == tBaseFlangeSeq is null) ||
            (jointSamplesDeg is not null && !Workcell6dSupervisionFormatter.IsValidJsonArrSeq(jointSamplesDeg, 6, tSensorTargetSeq.Count, tSensorTargetSeq.Count, 720.0)) ||
            (tBaseFlangeSeq is not null && !Workcell6dSupervisionFormatter.IsValidJsonArrSeq(tBaseFlangeSeq, 16, tSensorTargetSeq.Count, tSensorTargetSeq.Count, 1e6)))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_hand_eye_args"); return false; }
        if (!PreCheckWorkcellCalibT1()) return false;
        var pl = new JsonObject { ["sensor_id"] = sensorId, ["T_sensor_target_seq"] = tSensorTargetSeq.DeepClone(), ["max_rms_mm"] = maxRmsMm };
        if (syncToPerception is { } sp) pl["sync_to_perception"] = sp;
        if (jointSamplesDeg is not null)
        {
            var qRadSeq = new JsonArray();
            foreach (var row in jointSamplesDeg)
            {
                var r = row!.AsArray();
                _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[0], out double q0); _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[1], out double q1);
                _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[2], out double q2); _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[3], out double q3);
                _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[4], out double q4); _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[5], out double q5);
                qRadSeq.Add(new JsonArray(HmiUnits.DegToRad(q0), HmiUnits.DegToRad(q1), HmiUnits.DegToRad(q2), HmiUnits.DegToRad(q3), HmiUnits.DegToRad(q4), HmiUnits.DegToRad(q5)));
            }
            pl["joint_samples_rad"] = qRadSeq;
        }
        else pl["T_base_flange_seq"] = tBaseFlangeSeq!.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: hand_eye_payload_too_large" : "INVALID_PAYLOAD: invalid_hand_eye_json"); return false; }
        EndAllJogHolds("calib_hand_eye");
        return _runnerState == "IDLE" && ExecAndSyncScan("CALIBRATE_HAND_EYE", pl);
    }

    public bool LocateWorkpiece6d(string workpieceFrameId, double[]? syntheticOffsetXyzMm = null, double[]? syntheticOffsetRpyDeg = null,
        JsonArray? referenceSeamWpMm = null, JsonArray? fixtureObstacles = null, double cadLengthMm = 120.0, double cadWidthMm = 80.0, double cadHeightMm = 60.0, double specularOutlierRatio = 0.12)
    {
        if (!Workcell6dSupervisionFormatter.IsValidLocate6dArgs(workpieceFrameId, cadLengthMm, cadWidthMm, cadHeightMm, specularOutlierRatio) ||
            (syntheticOffsetXyzMm is not null && (syntheticOffsetXyzMm.Length != 3 || syntheticOffsetXyzMm.Any(v => !double.IsFinite(v) || Math.Abs(v) > 1000.0))) ||
            (syntheticOffsetRpyDeg is not null && (syntheticOffsetRpyDeg.Length != 3 || syntheticOffsetRpyDeg.Any(v => !double.IsFinite(v) || Math.Abs(v) > 120.0))) ||
            (referenceSeamWpMm is not null && !Workcell6dSupervisionFormatter.IsValidJsonArrSeq(referenceSeamWpMm, 3, 2, 128, 1e5)) ||
            fixtureObstacles is { Count: > 64 })
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_locate_6d_args"); return false; }
        var pl = new JsonObject { ["workpiece_frame_id"] = workpieceFrameId, ["cad_length_mm"] = cadLengthMm, ["cad_width_mm"] = cadWidthMm, ["cad_height_mm"] = cadHeightMm, ["specular_outlier_ratio"] = specularOutlierRatio };
        if (syntheticOffsetXyzMm is not null) pl["synthetic_offset_xyz_mm"] = new JsonArray(syntheticOffsetXyzMm[0], syntheticOffsetXyzMm[1], syntheticOffsetXyzMm[2]);
        if (syntheticOffsetRpyDeg is not null) pl["synthetic_offset_rpy_deg"] = new JsonArray(syntheticOffsetRpyDeg[0], syntheticOffsetRpyDeg[1], syntheticOffsetRpyDeg[2]);
        if (referenceSeamWpMm is not null) pl["reference_seam_wp_mm"] = referenceSeamWpMm.DeepClone();
        if (fixtureObstacles is not null) pl["fixture_obstacles"] = fixtureObstacles.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: locate_6d_payload_too_large" : "INVALID_PAYLOAD: invalid_locate_6d_json"); return false; }
        if (!(IsSystemSafeReady && !_workcell6dPollFailed && _isHomed && IsNoActiveAnyJob && Workcell6dState is not { HandEyeCorrupt: true })) return false;
        EndAllJogHolds("locate_workpiece_6d");
        return _runnerState == "IDLE" && ExecAndSyncScan("LOCATE_WORKPIECE_6D", pl);
    }

    public bool AcceptWorkpiecePose(double maxSceneAgeMs = 30000.0)
    {
        if (!double.IsFinite(maxSceneAgeMs) || maxSceneAgeMs is <= 0.0 or > 600000.0) { ReportClientValidationError("INVALID_PAYLOAD: invalid_max_scene_age_ms"); return false; }
        if (!CanAcceptWorkpiecePose) return false;
        EndAllJogHolds("accept_workpiece_pose");
        bool ok = ExecAndSyncScan("REVIEW_WORKPIECE_POSE", new JsonObject { ["proposal_id"] = _workcell6dSnapshot!.PoseProposalId, ["decision"] = "accept", ["max_scene_age_ms"] = maxSceneAgeMs });
        if (ok) _ = RefreshCalibrationState();
        return ok;
    }

    public bool RejectWorkpiecePose()
    {
        if (!CanRejectWorkpiecePose) return false;
        EndAllJogHolds("reject_workpiece_pose");
        return ExecAndSyncScan("REVIEW_WORKPIECE_POSE", new JsonObject { ["proposal_id"] = _workcell6dSnapshot!.PoseProposalId, ["decision"] = "reject" });
    }

    public bool OptimizeRtcpWeldJob(string jobId, JsonArray seamPointsWpMm, double[] seamNormalWp, double? travelSpeedMmS = null,
        JsonObject? worldSnapshot = null, JsonArray? pointNormalsWp = null, double? maxGravityDeg = null)
    {
        if (!IsSafeIdentifier(jobId) || !PositionerSupervisionFormatter.IsValidRtcpPlanArgs(seamPointsWpMm, seamNormalWp, travelSpeedMmS, pointNormalsWp) ||
            (maxGravityDeg is { } mg && (!double.IsFinite(mg) || mg is <= 0.0 or > 45.0)))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_dp_rtcp_args"); return false; }
        var pl = new JsonObject { ["job_id"] = jobId, ["seam_points_wp_mm"] = seamPointsWpMm.DeepClone(), ["seam_normal_wp"] = new JsonArray(seamNormalWp[0], seamNormalWp[1], seamNormalWp[2]) };
        if (travelSpeedMmS is { } ts) pl["travel_speed_mm_s"] = ts;
        if (worldSnapshot is not null) pl["world_snapshot"] = worldSnapshot.DeepClone();
        if (pointNormalsWp is not null) pl["point_normals_wp"] = pointNormalsWp.DeepClone();
        if (maxGravityDeg is { } gd) pl["max_gravity_deviation_deg"] = gd;
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: dp_rtcp_payload_too_large" : "INVALID_PAYLOAD: invalid_dp_rtcp_json"); return false; }
        if (!(PreCheckRtcpPlan() && !_workcell6dPollFailed && !_multiSeamZonePollFailed && Workcell6dState is not { HasPoseProposal: true } && ScanState is not { HasProposal: true } && MultiSeamZoneState is not { HasCadProposal: true })) return false;
        EndAllJogHolds("optimize_dp_rtcp");
        return _runnerState == "IDLE" && ExecAndSyncScan("OPTIMIZE_RTCP_WELD_JOB", pl);
    }

    public bool ConfigureWorkspaceZones(JsonArray? cartesianZones = null, JsonArray? axisZones = null)
    {
        if (!CadMultiSeamZoneSupervisionFormatter.IsValidWorkspaceZoneArgs(cartesianZones, axisZones))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_workspace_zones_args"); return false; }
        var pl = new JsonObject { ["cartesian_zones"] = cartesianZones?.DeepClone() ?? new JsonArray(), ["axis_zones"] = axisZones?.DeepClone() ?? new JsonArray() };
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: zones_payload_too_large" : "INVALID_PAYLOAD: invalid_zones_json"); return false; }
        if (!(IsSystemSafeReady && !_multiSeamZonePollFailed && _isHomed && _operationMode == "MANUAL_T1" && IsNoActiveAnyJob && MultiSeamZoneState is not { ZoneCorrupt: true })) return false;
        EndAllJogHolds("configure_workspace_zones");
        return _runnerState == "IDLE" && ExecAndSyncScan("CONFIGURE_WORKSPACE_ZONES", pl);
    }

    public bool CalibrateExternalRoot4Pin(JsonArray? joint8SamplesDeg = null, JsonArray? tcpSamplesBaseMm = null, JsonArray? extSamplesDeg = null, double maxRmsMm = 1.0, double maxErrorMm = 2.0)
    {
        if (!CadMultiSeamZoneSupervisionFormatter.IsValidExtRoot4PinArgs(joint8SamplesDeg, tcpSamplesBaseMm, extSamplesDeg, maxRmsMm, maxErrorMm))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_ext_root_4pin_args"); return false; }
        if (!(IsSystemSafeReady && !_multiSeamZonePollFailed && !_extAxesPollFailed && _isHomed && _operationMode == "MANUAL_T1" && ExternalAxisCount >= 2 && ExternalAxesState is { CalibCorrupt: false } && MultiSeamZoneState is not { ZoneCorrupt: true } && IsNoActiveAnyJob)) return false;
        var pl = new JsonObject { ["max_rms_mm"] = maxRmsMm, ["max_error_mm"] = maxErrorMm };
        if (joint8SamplesDeg is not null)
        {
            var q8Rad = new JsonArray();
            foreach (var row in joint8SamplesDeg)
            {
                var r = row!.AsArray(); var jr = new JsonArray();
                for (int k = 0; k < 8; k++) { _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[k], out double d); jr.Add(HmiUnits.DegToRad(d)); }
                q8Rad.Add(jr);
            }
            pl["joint8_samples_rad"] = q8Rad;
        }
        else
        {
            var extRad = new JsonArray();
            foreach (var row in extSamplesDeg!)
            {
                var r = row!.AsArray(); _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[0], out double e1); _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[1], out double e2);
                extRad.Add(new JsonArray(HmiUnits.DegToRad(e1), HmiUnits.DegToRad(e2)));
            }
            pl["tcp_samples_base_mm"] = tcpSamplesBaseMm!.DeepClone(); pl["ext_samples_rad"] = extRad;
        }
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: ext4pin_payload_too_large" : "INVALID_PAYLOAD: invalid_ext4pin_json"); return false; }
        EndAllJogHolds("calib_ext_root_4pin");
        return _runnerState == "IDLE" && ExecAndSyncScan("CALIBRATE_EXTERNAL_ROOT_4PIN", pl);
    }

    public bool ExtractCadWeldSeams(string workpieceFrameId, string cadPreset = "gusset_box", double cadScale = 1.0, double minSeamLengthMm = 12.0,
        double minOpennessDeg = 35.0, bool onlyAccessible = false, JsonArray? fixtureObstacles = null, JsonObject? cadAssembly = null)
    {
        if (!CadMultiSeamZoneSupervisionFormatter.IsValidExtractCadArgs(workpieceFrameId, cadPreset, cadScale, minSeamLengthMm, minOpennessDeg) || fixtureObstacles is { Count: > 64 })
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_extract_cad_args"); return false; }
        var pl = new JsonObject { ["workpiece_frame_id"] = workpieceFrameId, ["cad_preset"] = cadPreset, ["cad_scale"] = cadScale, ["min_seam_length_mm"] = minSeamLengthMm, ["min_openness_deg"] = minOpennessDeg, ["only_accessible"] = onlyAccessible };
        if (fixtureObstacles is not null) pl["fixture_obstacles"] = fixtureObstacles.DeepClone();
        if (cadAssembly is not null) pl["cad_assembly"] = cadAssembly.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: cad_extract_payload_too_large" : "INVALID_PAYLOAD: invalid_cad_extract_json"); return false; }
        if (!(IsSystemSafeReady && !_multiSeamZonePollFailed && _isHomed && IsNoActiveAnyJob && MultiSeamZoneState is { PerceptionConfigured: true, ZoneCorrupt: false })) return false;
        EndAllJogHolds("extract_cad_seams");
        if (_runnerState != "IDLE") return false;
        var resp = SendRaw("EXTRACT_CAD_WELD_SEAMS", pl);
        bool ok = resp is { Type: "CAD_SEAM_PROPOSALS_READY", IsOk: true };
        if (ok)
        {
            var list = new List<CadSeamCandidateDto>();
            if (resp!.Payload["seams"] is JsonArray sa)
                foreach (var n in sa)
                    if (n is JsonObject o && OptStr(o, "seam_id", out var sid) && sid.Length > 0 && OptStr(o, "joint_kind", out var jk) &&
                        o["is_accessible"] is JsonValue av && av.TryGetValue(out bool acc) &&
                        Workcell6dSupervisionFormatter.TryJsonDouble(o["length_mm"], out double len) &&
                        o["surface_normal_wp"] is JsonArray na && na.Count == 3 && Workcell6dSupervisionFormatter.TryJsonDouble(na[2], out double nz))
                        list.Add(new CadSeamCandidateDto(sid, jk, acc, len, nz));
            _cadCandidates = list; _cadCandidatesPropId = OptStr(resp!.Payload, "proposal_id", out var rpid) ? rpid : ""; _lastCommandError = "";
        }
        else
        {
            _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = "";
            if (resp is not null) _lastCommandError = string.IsNullOrEmpty(resp.ErrorCode) ? resp.Type : $"{resp.ErrorCode}: {resp.ErrorDetail}";
        }
        string savedErr = _lastCommandError; PollTelemetryCycle();
        if (!ok && !string.IsNullOrEmpty(savedErr)) { _lastCommandError = savedErr; NotifyAll(); }
        return ok;
    }

    public bool AcceptCadSeamProposals(IReadOnlyList<string>? selectedSeamIds = null)
    {
        if (selectedSeamIds is not null)
        {
            if (selectedSeamIds.Count is < 2 or > 12 || selectedSeamIds.Any(id => !IsSafeIdentifier(id)) || selectedSeamIds.Distinct(StringComparer.Ordinal).Count() != selectedSeamIds.Count)
            { ReportClientValidationError("INVALID_PAYLOAD: invalid_selected_seam_ids"); return false; }
        }
        if (!CanAcceptCadSeamProposals) return false;
        var pl = new JsonObject { ["proposal_id"] = _multiSeamZoneSnapshot!.CadProposalId, ["decision"] = "accept" };
        if (selectedSeamIds is not null) { var arr = new JsonArray(); foreach (string s in selectedSeamIds) arr.Add(s); pl["selected_seam_ids"] = arr; }
        EndAllJogHolds("accept_cad_seams");
        return ExecAndSyncScan("REVIEW_CAD_SEAM_PROPOSALS", pl);
    }

    public bool RejectCadSeamProposals()
    {
        if (!CanRejectCadSeamProposals) return false;
        EndAllJogHolds("reject_cad_seams");
        return ExecAndSyncScan("REVIEW_CAD_SEAM_PROPOSALS", new JsonObject { ["proposal_id"] = _multiSeamZoneSnapshot!.CadProposalId, ["decision"] = "reject" });
    }

    public bool PlanMultiSeamWeldJob(string jobId, string sequenceMode = "OPTIMAL_TSP", double bridgeClearanceMm = 75.0, double standoffMm = 28.0,
        int minBridgeSteps = 220, double? travelSpeedMmS = null, bool useDpPerSeam = false, JsonArray? seams = null, JsonObject? worldSnapshot = null)
    {
        if (!CadMultiSeamZoneSupervisionFormatter.IsValidMultiSeamPlanArgs(jobId, sequenceMode, bridgeClearanceMm, standoffMm, minBridgeSteps, travelSpeedMmS, seams))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_multiseam_plan_args"); return false; }
        var pl = new JsonObject { ["job_id"] = jobId, ["sequence_mode"] = sequenceMode, ["bridge_clearance_mm"] = bridgeClearanceMm, ["standoff_mm"] = standoffMm, ["min_bridge_steps"] = minBridgeSteps, ["use_dp_per_seam"] = useDpPerSeam };
        if (travelSpeedMmS is { } ts) pl["travel_speed_mm_s"] = ts;
        if (seams is not null) pl["seams"] = seams.DeepClone();
        if (worldSnapshot is not null) pl["world_snapshot"] = worldSnapshot.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: multiseam_payload_too_large" : "INVALID_PAYLOAD: invalid_multiseam_json"); return false; }
        if (!(IsSystemSafeReady && !IsWave8MotionBlocked && !_multiSeamZonePollFailed && !_extAxesPollFailed && !_wave7CellPollFailed && _isHomed && IsNoActiveAnyJob && ExternalAxisCount >= 2 && ExternalAxesState is { CalibCorrupt: false, BaseCalibrated: true } && MultiSeamZoneState is { ZoneCorrupt: false, HasCadProposal: false } && (WeldState is null || WeldState.RecipeConfigured) && (seams is not null || MultiSeamZoneState is { AcceptedSeamCount: >= 2 }) && Workcell6dState is not { HasPoseProposal: true } && ScanState is not { HasProposal: true } && Wave7CellState is not { PayloadCorrupt: true } and not { PayloadGateOk: false } and not { HasGrooveProposal: true })) return false;
        EndAllJogHolds("plan_multiseam_weld");
        return _runnerState == "IDLE" && ExecAndSyncScan("PLAN_MULTISEAM_WELD_JOB", pl);
    }

    public bool JogRtcpCoordinated(string mode = "LOCKED_TCP_POSITIONER", double deltaE1Deg = 0.0, double deltaE2Deg = 0.0,
        double durationS = 0.45, double speedScale = 0.20, double[]? twistWpMmRadS = null, double[]? seamNormalWp = null)
    {
        if (!CadMultiSeamZoneSupervisionFormatter.IsValidCoordinatedJogArgs(mode, deltaE1Deg, deltaE2Deg, durationS, speedScale, twistWpMmRadS, seamNormalWp))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_coordinated_jog_args"); return false; }
        if (!(DeadmanEngaged && IsSystemSafeReady && !IsWave8MotionBlocked && !_multiSeamZonePollFailed && !_extAxesPollFailed && _isHomed && _operationMode == "MANUAL_T1" && IsNoActiveAnyJob && ExternalAxisCount >= 2 && ExternalAxesState is { CalibCorrupt: false, BaseCalibrated: true } && MultiSeamZoneState is not { ZoneCorrupt: true })) return false;
        var pl = new JsonObject { ["mode"] = mode, ["delta_e1_rad"] = HmiUnits.DegToRad(deltaE1Deg), ["delta_e2_rad"] = HmiUnits.DegToRad(deltaE2Deg), ["duration_s"] = durationS, ["speed_scale"] = speedScale };
        if (twistWpMmRadS is not null) pl["twist_wp_mm_rad_s"] = new JsonArray(twistWpMmRadS[0], twistWpMmRadS[1], twistWpMmRadS[2], twistWpMmRadS[3], twistWpMmRadS[4], twistWpMmRadS[5]);
        if (seamNormalWp is not null) pl["seam_normal_wp"] = new JsonArray(seamNormalWp[0], seamNormalWp[1], seamNormalWp[2]);
        EndAllJogHolds("jog_rtcp_coordinated");
        if (_runnerState != "IDLE") return false;
        IpcEnvelopeDto? resp;
        lock (_extJogSync)
        {
            if (_extJogActive || _coordJogActive || _jog.IsJogActive || !CurrentGate().PermitsNewJog(_jog.DeadmanPosition)) return false;
            resp = SendRaw("JOG_RTCP_COORDINATED", pl);
            if (resp is { Type: "RTCP_COORDINATED_JOG_STARTED", IsOk: true }) { _coordJogActive = true; _runnerState = "TRAJECTORY_ACTIVE"; }
        }
        bool ok = resp is { Type: "RTCP_COORDINATED_JOG_STARTED", IsOk: true };
        if (ok) _lastCommandError = "";
        else if (resp is not null) _lastCommandError = string.IsNullOrEmpty(resp.ErrorCode) ? resp.Type : $"{resp.ErrorCode}: {resp.ErrorDetail}";
        string savedErr = _lastCommandError; PollTelemetryCycle();
        if (!ok && !string.IsNullOrEmpty(savedErr)) { _lastCommandError = savedErr; NotifyAll(); }
        return ok;
    }

    private bool ExecAndSyncScan(string type, JsonObject payload)
    {
        if ((type is "PLAN_SPLINE_MULTIPASS_WELD_JOB" or "PREPARE_SEAM_OVERLAP_RESTART" || (type == "STEP_AUT_EXT_PLC_IO" && payload["ext_start"] is JsonValue ev && ev.TryGetValue(out bool es) && es)) && IsWave8MotionBlocked) return false;
        bool ok = ExecCommand(type, payload);
        string savedErr = _lastCommandError;
        PollTelemetryCycle();
        if (!ok && !string.IsNullOrEmpty(savedErr)) { _lastCommandError = savedErr; NotifyAll(); }
        return ok;
    }

    public bool RefreshModelRegistry()
    {
        _operatorModelRolloutConfirmed = false;
        if (!IsTelemetryFresh || !_configured) { _modelRegistrySnapshot = null; NotifyAll(); return false; }
        var env = SendRaw("GET_MODEL_REGISTRY", null);
        if (env is not { Type: "MODEL_REGISTRY", IsOk: true } || IpcCodec.TryReadModelRegistry(env.Payload) is not { } dto)
        {
            _modelRegistrySnapshot = null;
            if (env is not null && !env.IsOk) _lastCommandError = string.IsNullOrEmpty(env.ErrorCode) ? env.Type : $"{env.ErrorCode}: {env.ErrorDetail}";
            NotifyAll(); return false;
        }
        _modelRegistrySnapshot = dto; _lastCommandError = "";
        NotifyAll(); return true;
    }

    public bool PromoteCanaryModel(double maxHoldoutRmsMm = 0.5, double maxInterventionRate = 0.20)
    {
        if (!DataFlywheelFormatter.IsValidPromoteThresholds(maxHoldoutRmsMm, maxInterventionRate))
        { _operatorModelRolloutConfirmed = false; ReportClientValidationError("INVALID_PAYLOAD: invalid_promote_thresholds"); return false; }
        bool eligible = CanPromoteCanaryModel; _operatorModelRolloutConfirmed = false;
        try
        {
            if (!eligible) return false;
            EndAllJogHolds("promote_canary");
            var pl = new JsonObject { ["operator_confirmed"] = true, ["max_holdout_rms_mm"] = maxHoldoutRmsMm, ["max_intervention_rate"] = maxInterventionRate };
            var resp = SendRaw("PROMOTE_CANARY_MODEL", pl);
            if (resp is not { Type: "MODEL_PROMOTED", IsOk: true } || IpcCodec.TryReadModelRegistry(resp.Payload) is not { } dto)
            {
                _modelRegistrySnapshot = null;
                string err = resp is null ? _lastCommandError : (string.IsNullOrEmpty(resp.ErrorCode) ? "INVALID_MODEL_PROMOTED_REPLY" : $"{resp.ErrorCode}: {resp.ErrorDetail}");
                if (_transport.IsConnected) PollTelemetryCycle();
                if (!string.IsNullOrEmpty(err)) _lastCommandError = err;
                return false;
            }
            _modelRegistrySnapshot = dto; _lastCommandError = "";
            PollTelemetryCycle(); return true;
        }
        finally { _operatorModelRolloutConfirmed = false; NotifyAll(); }
    }

    public bool RollbackModel()
    {
        bool eligible = CanRollbackModel; _operatorModelRolloutConfirmed = false;
        try
        {
            if (!eligible) return false;
            EndAllJogHolds("rollback_model");
            var resp = SendRaw("ROLLBACK_MODEL", new JsonObject { ["operator_confirmed"] = true });
            if (resp is not { Type: "MODEL_ROLLED_BACK", IsOk: true } || IpcCodec.TryReadModelRegistry(resp.Payload) is not { } dto)
            {
                _modelRegistrySnapshot = null;
                string err = resp is null ? _lastCommandError : (string.IsNullOrEmpty(resp.ErrorCode) ? "INVALID_MODEL_ROLLBACK_REPLY" : $"{resp.ErrorCode}: {resp.ErrorDetail}");
                if (_transport.IsConnected) PollTelemetryCycle();
                if (!string.IsNullOrEmpty(err)) _lastCommandError = err;
                return false;
            }
            _modelRegistrySnapshot = dto; _lastCommandError = "";
            PollTelemetryCycle(); return true;
        }
        finally { _operatorModelRolloutConfirmed = false; NotifyAll(); }
    }

    public bool AcknowledgeSafetyFault()
    {
        bool eligible = CanAcknowledgeFault; _operatorPhysicalCheckConfirmed = false;
        try { if (!eligible || !ExecCommand("ACKNOWLEDGE_SAFETY_FAULT", new JsonObject { ["operator_confirmed"] = true })) return false; PollTelemetryCycle(); return IsSystemSafeReady && !IsWeldFaultLatched; }
        finally { _operatorPhysicalCheckConfirmed = false; NotifyAll(); }
    }

    public void Dispose() { Disconnect(); if (_ownsTransport) _transport.Dispose(); }

    public void ReportClientValidationError(string detail) { _lastCommandError = detail ?? "INVALID_INPUT"; NotifyAll(); }

    private void ResetTransientState()
    {
        _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; _hasValidStatus = false; _hasAuthoritativeIo = false; _hasValidJointPose = false;
        _hasValidWeldState = false; _weldSupported = false; _weldPollFailed = false; _weldSnapshot = null;
        _hasValidScanState = false; _scanSupported = false; _scanPollFailed = false; _scanSnapshot = null; _calibSnapshot = null;
        _hasValidDataPlane = false; _dataplaneSupported = false; _dataplanePollFailed = false; _dataPlaneSnapshot = null; _modelRegistrySnapshot = null;
        _hasValidExtAxes = false; _extAxesSupported = false; _extAxesPollFailed = false; _extAxesSnapshot = null;
        _hasValidSeamTrack = false; _seamSupported = false; _seamPollFailed = false; _seamTrackSnapshot = null;
        _hasValidWorkcell6d = false; _workcell6dSupported = false; _workcell6dPollFailed = false; _workcell6dSnapshot = null;
        _hasValidMultiSeamZone = false; _multiSeamZoneSupported = false; _multiSeamZonePollFailed = false; _multiSeamZoneSnapshot = null; _hasValidWave7Cell = false; _wave7CellSupported = false; _wave7CellPollFailed = false; _wave7CellSnapshot = null; _hasValidWave8Ops = false; _wave8OpsSupported = false; _wave8OpsPollFailed = false; _wave8OpsSnapshot = null; _rtQualSnapshot = null; _logbookEntries = Array.Empty<LogbookEntryDto>(); _operatorBeadDefectConfirmed = false; _coordJogActive = false; _cadCandidates = Array.Empty<CadSeamCandidateDto>(); _cadCandidatesPropId = ""; ResetNdofState();
    }

    private JogSafetyGateState CurrentGate() => new(_configured, _operationMode, _runnerState, Freshness, HasAuthoritativeIo, _estopActive, AnyDriveFault || _weldPollFailed || _extAxesPollFailed || _seamPollFailed || _workcell6dPollFailed || _multiSeamZonePollFailed || _wave7CellPollFailed || _wave8OpsPollFailed || IsWeldFaultLatched || Wave7CellState is { PayloadCorrupt: true } or { PayloadGateOk: false } || IsWave8MotionBlocked);
    private bool PermitsActiveCoordJog(JogSafetyGateState g) => _jog.DeadmanPosition == DeadmanSwitchPosition.CenterEnabled && g.Configured && g.OperationMode == "MANUAL_T1" && g.Freshness == ConnectionFreshnessState.ConnectedFresh && g.HasAuthoritativeIo && !g.IsFaultLatched && !g.EstopActive && !g.DriveFaultActive && g.RunnerState is "IDLE" or "TRAJECTORY_ACTIVE";

    private void EndExtJogHold()
    { lock (_extJogSync) { if (!_extJogActive && !_coordJogActive) return; _extJogActive = false; _coordJogActive = false; _ = SendRaw("JOG_STOP", null); } }
    private void EndAllJogHolds(string reason = "stop") { var j = _jog; j.EndJogHold(reason); EndExtJogHold(); }
    private void CutAllActiveJogs() { var j = _jog; j.OnSafetyEventOrFault(); EndExtJogHold(); }
    private void UpdateAllGateStates(JogSafetyGateState gate)
    { _jog.UpdateGateState(gate); if ((_extJogActive && !gate.PermitsActiveJog(_jog.DeadmanPosition)) || (_coordJogActive && !PermitsActiveCoordJog(gate))) EndExtJogHold(); }
    private void TickAllKeepalives(JogSafetyGateState gate)
    {
        _jog.TickKeepalive(gate);
        if (_coordJogActive && !PermitsActiveCoordJog(gate)) EndExtJogHold();
        lock (_extJogSync)
        {
            if (!_extJogActive) return;
            long now = _nowMs();
            if (!gate.PermitsActiveJog(_jog.DeadmanPosition) || ExternalAxisCount <= 0 || now < 0 || now < _lastExtKeepaliveMs) { _extJogActive = false; _ = SendRaw("JOG_STOP", null); return; }
            if ((now - _lastExtKeepaliveMs) < _keepaliveIntervalMs) return;
            if (SendRaw("JOG_KEEPALIVE", null) is { IsOk: true }) { _lastExtKeepaliveMs = now; return; }
            _extJogActive = false; _ = SendRaw("JOG_STOP", null);
        }
    }

    private void ApplyStatus(StatusSnapshotDto s, bool authoritative = false)
    {
        if ((_runnerState != "FAULT_LATCHED" && s.RunnerState == "FAULT_LATCHED") || (s.RunnerState != "FAULT_LATCHED" && !IsWeldFaultLatched) || s.LastViolationCode != _violationCode)
            _operatorPhysicalCheckConfirmed = false;
        if (s.RunnerState != "IDLE" || s.OperationMode != _operationMode || !s.IsHomed ||
            s.JobState is "RUNNING" or "PAUSING" or "PAUSED" or "STOPPING")
        { _operatorModelRolloutConfirmed = false; _operatorBeadDefectConfirmed = false; }
        _hasValidStatus = true; _configured = s.Configured; _isHomed = s.IsHomed; _speedOverride = s.SpeedOverride;
        if (!(!authoritative && _coordJogActive && s.RunnerState == "IDLE")) _runnerState = s.RunnerState;
        _operationMode = s.OperationMode; _jobState = s.JobState; _activeJobId = s.JobId;
        _currentSegment = s.CurrentSegment; _totalSegments = s.TotalSegments; _recordedWaypoints = s.RecordedWaypoints; _violationCode = s.LastViolationCode;
        if (authoritative && _coordJogActive && _runnerState != "TRAJECTORY_ACTIVE") _coordJogActive = false;
        if (_runnerState == "FAULT_LATCHED") CutAllActiveJogs();
    }

    private void ApplyWeldState(WeldStateSnapshotDto w)
    {
        if ((_weldSnapshot?.WeldState != "FAULT_LATCHED" && w.WeldState == "FAULT_LATCHED") || (_weldSnapshot is not null && _weldSnapshot.FaultCode != w.FaultCode))
        { _operatorPhysicalCheckConfirmed = false; _operatorModelRolloutConfirmed = false; }
        if (w.WeldState != "IDLE" || w.ArcOn || w.ArcCmd) _operatorModelRolloutConfirmed = false;
        _weldSnapshot = w; _hasValidWeldState = true; _weldSupported = true; _weldPollFailed = false;
        if (w.WeldState == "FAULT_LATCHED")
        {
            _lastRecoveryHint = "Verify gas/power/torch safety, clear fault source, then acknowledge";
            CutAllActiveJogs();
        }
    }

    private bool TryApplyJointPose(JointPositionsDto jp)
    {
        try { return ApplyNdofJointPose(jp); }
        catch (ArgumentOutOfRangeException) { return false; }
    }

    private void MarkCommsLost(string err)
    {
        _lastCommandError = err; ResetTransientState();
        if (!_transport.IsConnected) _freshness.MarkDisconnected();
        UpdateAllGateStates(CurrentGate()); NotifyAll();
    }

    private bool ExecCommand(string type, JsonObject? payload)
    {
        var resp = SendRaw(type, payload);
        if (resp is { IsOk: true }) { _lastCommandError = ""; return true; }
        if (resp is not null) _lastCommandError = string.IsNullOrEmpty(resp.ErrorCode) ? resp.Type : $"{resp.ErrorCode}: {resp.ErrorDetail}";
        return false;
    }

    private IpcEnvelopeDto? SendRaw(string type, JsonObject? payload)
    {
        if (!_transport.IsConnected) return null;
        try
        {
            var resp = _transport.SendRequest(type, $"hmi-{Interlocked.Increment(ref _cidSeq)}", payload);
            if (resp.IsOk && _runnerState != "FAULT_LATCHED")
            {
                if (type is "JOG_JOINT" or "JOG_CARTESIAN") _runnerState = "JOGGING";
                else if (type == "JOG_STOP" && OptStr(resp.Payload, "runner_state", out var rs) && rs.Length > 0) _runnerState = rs;
            }
            return resp;
        }
        catch (Exception ex) { _lastCommandError = ex.Message; if (!_transport.IsConnected) _freshness.MarkDisconnected(); return null; }
    }

    private static bool OptStr(JsonObject o, string k, out string s) { s = ""; return o[k] is JsonValue jv && jv.TryGetValue<string>(out var v) && v is not null && (s = v) is not null; }
    private static bool OptFiniteNum(JsonObject o, string k, double minVal, bool strictGt)
    {
        if (!o.ContainsKey(k)) return true;
        if (o[k] is not JsonValue jv) return false;
        double raw = 0;
        bool ok = jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out raw))
            : (jv.TryGetValue(out raw) || (jv.TryGetValue(out long lv) && (raw = lv) == lv) || (jv.TryGetValue(out int iv) && (raw = iv) == iv));
        return ok && double.IsFinite(raw) && (strictGt ? raw > minVal : raw >= minVal);
    }
    private static bool TryCheckJsonByteCap(JsonObject pl, out bool tooLarge, int maxBytes = 60000)
    {
        tooLarge = false;
        try { tooLarge = Encoding.UTF8.GetByteCount(pl.ToJsonString()) > maxBytes; return !tooLarge; }
        catch (Exception ex) when (ex is ArgumentException or JsonException or InvalidOperationException) { return false; }
    }
    private static bool TryNonNegInt(JsonObject o, string k, out int v)
    { v = 0; if (o[k] is not JsonValue jv) return false; return jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetInt32(out v) && v >= 0) : (jv.TryGetValue(out v) && v >= 0); }

    private static bool IsSafeIdentifier(string? s)
    {
        if (string.IsNullOrEmpty(s) || s.Length > 128) return false;
        string u = s.ToUpperInvariant();
        if (u is "CON" or "PRN" or "AUX" or "NUL" || (u.Length == 4 && (u.StartsWith("COM", StringComparison.Ordinal) || u.StartsWith("LPT", StringComparison.Ordinal)) && u[3] is >= '1' and <= '9')) return false;
        foreach (char c in s) if (!(char.IsAsciiLetterOrDigit(c) || c is '_' or '-')) return false;
        return true;
    }

    private static bool TryReadVec3(JsonNode? n, bool radToDeg, out double[] v)
    {
        v = new double[3]; if (n is not JsonArray a || a.Count != 3) return false;
        for (int i = 0; i < 3; i++)
        {
            if (a[i] is not JsonValue jv) return false;
            double raw = 0;
            bool ok = jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out raw))
                : (jv.TryGetValue(out raw) || (jv.TryGetValue(out long lv) && (raw = lv) == lv) || (jv.TryGetValue(out int iv) && (raw = iv) == iv));
            if (!ok || !double.IsFinite(raw)) return false;
            try { v[i] = radToDeg ? HmiUnits.RadToDeg(raw) : raw; } catch { return false; }
        }
        return true;
    }

    private void NotifyAll() => PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(string.Empty));
}
