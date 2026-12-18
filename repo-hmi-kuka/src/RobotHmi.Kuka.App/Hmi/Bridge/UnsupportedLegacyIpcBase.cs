using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.Common.Services;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Base IIpcClientService that rejects all 115 legacy CNC/G-code/UDP methods outside the SmartHMI contract.
/// Concrete adapters implement only the 10 active SmartHMI members.
/// </summary>
public abstract class UnsupportedLegacyIpcBase : IIpcClientService
{
    protected static Task<T> Blocked<T>(string member) =>
        Task.FromException<T>(new NotSupportedException($"Blocked outside SmartHMI contract: {member}"));

    protected static Task BlockedTask(string member) =>
        Task.FromException(new NotSupportedException($"Blocked outside SmartHMI contract: {member}"));

    public abstract bool IsConnected { get; }
    public abstract event EventHandler<StatusPayload>? StatusReceived;
#pragma warning disable CS0067
    public virtual event EventHandler<bool>? ConnectionStateChanged;
    public virtual event EventHandler<string>? ErrorOccurred;
    public virtual event EventHandler<RobotConfigChangedEvent>? RobotConfigChanged;
    public virtual event EventHandler<HomingStateChangedEvent>? HomingStateChanged;
    public virtual event EventHandler<ToolChangedEvent>? ToolChanged;
    public virtual event EventHandler<OperationModeChangedEvent>? OperationModeChanged;
    public virtual event EventHandler<BaseChangedEvent>? BaseChanged;
    public virtual event EventHandler<OverrideChangedEvent>? OverrideChanged;
    public virtual event EventHandler<FirmwarePacketLogEntry>? FirmwarePacketLogged;
#pragma warning restore CS0067

    public abstract Task<bool> ConnectAsync(string requestAddress, string subscribeAddress, CancellationToken cancellationToken = default);
    public abstract void Disconnect();
    public abstract void Dispose();
    public abstract Task<StatusPayload?> GetStatusAsync(CancellationToken cancellationToken = default);
    public abstract Task<IpcMessage?> SendHmiRequestAsync(string type, object payload, CancellationToken cancellationToken = default);
    public abstract Task<HmiIoSnapshot?> GetIoStateAsync(CancellationToken cancellationToken = default);
    public abstract Task<HmiIoWriteResponse?> SetIoOutputAsync(HmiIoWriteRequest request, CancellationToken cancellationToken = default);
    public abstract Task<BackwardStepResponse?> BackwardStepAsync(CancellationToken cancellationToken = default);

    public virtual Task<PongPayload?> PingAsync(CancellationToken ct = default) => Blocked<PongPayload?>(nameof(PingAsync));
    public virtual Task<JointPositionsPayload?> GetJointPositionsAsync(CancellationToken ct = default) => Blocked<JointPositionsPayload?>(nameof(GetJointPositionsAsync));
    public virtual Task<bool> SendCommandAsync(string command, object? parameters = null, CancellationToken ct = default) => Blocked<bool>(nameof(SendCommandAsync));
    public virtual Task<GetRobotCatalogResponse?> GetRobotCatalogAsync(CancellationToken ct = default) => Blocked<GetRobotCatalogResponse?>(nameof(GetRobotCatalogAsync));
    public virtual Task<SelectRobotModelResponse?> SelectRobotModelAsync(string modelId, CancellationToken ct = default) => Blocked<SelectRobotModelResponse?>(nameof(SelectRobotModelAsync));
    public virtual Task<GetActiveRobotResponse?> GetActiveRobotAsync(CancellationToken ct = default) => Blocked<GetActiveRobotResponse?>(nameof(GetActiveRobotAsync));
    public virtual Task<StartHomingResponse?> StartHomingAsync(int jointIndex = -1, string method = "LIMIT_SWITCH", CancellationToken ct = default) => Blocked<StartHomingResponse?>(nameof(StartHomingAsync));
    public virtual Task<StopHomingResponse?> StopHomingAsync(int jointIndex = -1, CancellationToken ct = default) => Blocked<StopHomingResponse?>(nameof(StopHomingAsync));
    public virtual Task<HomingStateResponse?> GetHomingStateAsync(CancellationToken ct = default) => Blocked<HomingStateResponse?>(nameof(GetHomingStateAsync));
    public virtual Task<GetToolListResponse?> GetToolListAsync(CancellationToken ct = default) => Blocked<GetToolListResponse?>(nameof(GetToolListAsync));
    public virtual Task<GetToolResponse?> GetToolAsync(string toolId, CancellationToken ct = default) => Blocked<GetToolResponse?>(nameof(GetToolAsync));
    public virtual Task<CreateToolResponse?> CreateToolAsync(ToolData tool, CancellationToken ct = default) => Blocked<CreateToolResponse?>(nameof(CreateToolAsync));
    public virtual Task<UpdateToolResponse?> UpdateToolAsync(string toolId, ToolData tool, CancellationToken ct = default) => Blocked<UpdateToolResponse?>(nameof(UpdateToolAsync));
    public virtual Task<DeleteToolResponse?> DeleteToolAsync(string toolId, CancellationToken ct = default) => Blocked<DeleteToolResponse?>(nameof(DeleteToolAsync));
    public virtual Task<SelectToolResponse?> SelectToolAsync(string toolId, CancellationToken ct = default) => Blocked<SelectToolResponse?>(nameof(SelectToolAsync));
    public virtual Task<GetActiveToolResponse?> GetActiveToolAsync(CancellationToken ct = default) => Blocked<GetActiveToolResponse?>(nameof(GetActiveToolAsync));
    public virtual Task<StartCalibrationResponse?> StartTcpCalibrationAsync(string method = "FOUR_POINT", CancellationToken ct = default) => Blocked<StartCalibrationResponse?>(nameof(StartTcpCalibrationAsync));
    public virtual Task<RecordCalibrationPointResponse?> RecordCalibrationPointAsync(List<double> jointAngles, CancellationToken ct = default) => Blocked<RecordCalibrationPointResponse?>(nameof(RecordCalibrationPointAsync));
    public virtual Task<FinishCalibrationResponse?> FinishCalibrationAsync(CancellationToken ct = default) => Blocked<FinishCalibrationResponse?>(nameof(FinishCalibrationAsync));
    public virtual Task<bool> CancelCalibrationAsync(CancellationToken ct = default) => Blocked<bool>(nameof(CancelCalibrationAsync));
    public virtual Task<CalibrationStatusResponse?> GetCalibrationStatusAsync(CancellationToken ct = default) => Blocked<CalibrationStatusResponse?>(nameof(GetCalibrationStatusAsync));
    public virtual Task<GetOperationModeResponse?> GetOperationModeAsync(CancellationToken ct = default) => Blocked<GetOperationModeResponse?>(nameof(GetOperationModeAsync));
    public virtual Task<SetOperationModeResponse?> SetOperationModeAsync(string mode, CancellationToken ct = default) => Blocked<SetOperationModeResponse?>(nameof(SetOperationModeAsync));
    public virtual Task<GetModeRequirementsResponse?> GetModeRequirementsAsync(string targetMode, CancellationToken ct = default) => Blocked<GetModeRequirementsResponse?>(nameof(GetModeRequirementsAsync));
    public virtual Task<GetBaseListResponse?> GetBaseListAsync(CancellationToken ct = default) => Blocked<GetBaseListResponse?>(nameof(GetBaseListAsync));
    public virtual Task<GetBaseResponse?> GetBaseAsync(string baseId, CancellationToken ct = default) => Blocked<GetBaseResponse?>(nameof(GetBaseAsync));
    public virtual Task<CreateBaseResponse?> CreateBaseAsync(BaseFrameData baseFrame, CancellationToken ct = default) => Blocked<CreateBaseResponse?>(nameof(CreateBaseAsync));
    public virtual Task<UpdateBaseResponse?> UpdateBaseAsync(string baseId, BaseFrameData baseFrame, CancellationToken ct = default) => Blocked<UpdateBaseResponse?>(nameof(UpdateBaseAsync));
    public virtual Task<DeleteBaseResponse?> DeleteBaseAsync(string baseId, CancellationToken ct = default) => Blocked<DeleteBaseResponse?>(nameof(DeleteBaseAsync));
    public virtual Task<SelectBaseResponse?> SelectBaseAsync(string baseId, CancellationToken ct = default) => Blocked<SelectBaseResponse?>(nameof(SelectBaseAsync));
    public virtual Task<GetActiveBaseResponse?> GetActiveBaseAsync(CancellationToken ct = default) => Blocked<GetActiveBaseResponse?>(nameof(GetActiveBaseAsync));
    public virtual Task<StartBaseCalibrationResponse?> StartBaseCalibrationAsync(string method = "THREE_POINT", CancellationToken ct = default) => Blocked<StartBaseCalibrationResponse?>(nameof(StartBaseCalibrationAsync));
    public virtual Task<RecordBasePointResponse?> RecordBasePointAsync(int pointIndex, List<double> jointAngles, List<double> tcpPosition, CancellationToken ct = default) => Blocked<RecordBasePointResponse?>(nameof(RecordBasePointAsync));
    public virtual Task<FinishBaseCalibrationResponse?> FinishBaseCalibrationAsync(CancellationToken ct = default) => Blocked<FinishBaseCalibrationResponse?>(nameof(FinishBaseCalibrationAsync));
    public virtual Task<bool> CancelBaseCalibrationAsync(CancellationToken ct = default) => Blocked<bool>(nameof(CancelBaseCalibrationAsync));
    public virtual Task<BaseCalibrationStatusResponse?> GetBaseCalibrationStatusAsync(CancellationToken ct = default) => Blocked<BaseCalibrationStatusResponse?>(nameof(GetBaseCalibrationStatusAsync));
    public virtual Task<GetOverrideResponse?> GetOverrideAsync(CancellationToken ct = default) => Blocked<GetOverrideResponse?>(nameof(GetOverrideAsync));
    public virtual Task<SetOverrideResponse?> SetOverrideAsync(int programOverride = -1, int jogOverride = -1, int manualOverride = -1, CancellationToken ct = default) => Blocked<SetOverrideResponse?>(nameof(SetOverrideAsync));
    public virtual Task<GetRobotPackagesResponse?> GetRobotPackagesAsync(CancellationToken ct = default) => Blocked<GetRobotPackagesResponse?>(nameof(GetRobotPackagesAsync));
    public virtual Task<LoadRobotPackageResponse?> LoadRobotPackageAsync(string packageId, CancellationToken ct = default) => Blocked<LoadRobotPackageResponse?>(nameof(LoadRobotPackageAsync));
    public virtual Task<ReloadPackagesResponse?> ReloadPackagesAsync(CancellationToken ct = default) => Blocked<ReloadPackagesResponse?>(nameof(ReloadPackagesAsync));
    public virtual Task<LoadProgramResponse?> LoadProgramAsync(string source, CancellationToken ct = default) => Blocked<LoadProgramResponse?>(nameof(LoadProgramAsync));
    public virtual Task<LoadProgramResponse?> LoadGcodeProgramAsync(string gcodeSource, string name = "", CancellationToken ct = default) => Blocked<LoadProgramResponse?>(nameof(LoadGcodeProgramAsync));
    public virtual Task<SetGcodeFeedScaleResponse?> SetGcodeFeedScaleAsync(double feedScale = -1, double rapidSpeed = -1, CancellationToken ct = default) => Blocked<SetGcodeFeedScaleResponse?>(nameof(SetGcodeFeedScaleAsync));
    public virtual Task<bool> RunProgramAsync(CancellationToken ct = default) => Blocked<bool>(nameof(RunProgramAsync));
    public virtual Task<StepProgramResponse?> StepProgramAsync(CancellationToken ct = default) => Blocked<StepProgramResponse?>(nameof(StepProgramAsync));
    public virtual Task<bool> SetProModeAsync(string mode, CancellationToken ct = default) => Blocked<bool>(nameof(SetProModeAsync));
    public virtual Task<bool> ExecuteSplineAsync(object waypoints, CancellationToken ct = default) => Blocked<bool>(nameof(ExecuteSplineAsync));
    public virtual Task<bool> PauseProgramAsync(CancellationToken ct = default) => Blocked<bool>(nameof(PauseProgramAsync));
    public virtual Task<bool> StopProgramAsync(CancellationToken ct = default) => Blocked<bool>(nameof(StopProgramAsync));
    public virtual Task<bool> ResetProgramAsync(CancellationToken ct = default) => Blocked<bool>(nameof(ResetProgramAsync));
    public virtual Task<GetProgramStateResponse?> GetProgramStateAsync(CancellationToken ct = default) => Blocked<GetProgramStateResponse?>(nameof(GetProgramStateAsync));
    public virtual Task<GetProgramStateResponse?> GetProgramStateAsync(bool includeVariables, CancellationToken ct = default) => Blocked<GetProgramStateResponse?>(nameof(GetProgramStateAsync));
    public virtual Task<bool> SetPointAsync(string name, double[] values, CancellationToken ct = default) => Blocked<bool>(nameof(SetPointAsync));
    public virtual Task<GetPointsResponse?> GetPointsAsync(CancellationToken ct = default) => Blocked<GetPointsResponse?>(nameof(GetPointsAsync));
    public virtual Task<BlockSelectResponse?> BlockSelectAsync(int line, CancellationToken ct = default) => Blocked<BlockSelectResponse?>(nameof(BlockSelectAsync));
    public virtual Task<ParseUrdfResponse?> ParseUrdfAsync(string urdfContent, bool isFilePath = false, CancellationToken ct = default) => Blocked<ParseUrdfResponse?>(nameof(ParseUrdfAsync));
    public virtual Task<GenerateRobotYamlResponse?> GenerateRobotYamlAsync(string urdfContent, bool isFilePath, string robotName, string manufacturer = "Unknown", string outputPath = "", CancellationToken ct = default) => Blocked<GenerateRobotYamlResponse?>(nameof(GenerateRobotYamlAsync));
    public virtual Task<JogStartResponse?> StartJogModeAsync(bool enableDeadman = true, CancellationToken ct = default) => Blocked<JogStartResponse?>(nameof(StartJogModeAsync));
    public virtual Task<JogStartResponse?> StopJogModeAsync(CancellationToken ct = default) => Blocked<JogStartResponse?>(nameof(StopJogModeAsync));
    public virtual Task<JogMoveResponse?> JogMoveAsync(JogMode mode, int axis, int direction, double speedPercent, JogFrame frame = JogFrame.World, CancellationToken ct = default) => Blocked<JogMoveResponse?>(nameof(JogMoveAsync));
    public virtual Task<JogMoveResponse?> JogStepAsync(JogMode mode, int axis, int direction, double increment, double speedPercent, JogFrame frame = JogFrame.World, CancellationToken ct = default) => Blocked<JogMoveResponse?>(nameof(JogStepAsync));
    public virtual Task<ComputeIKResponse?> ComputeIKAsync(double[] targetPose, double[] currentJoints, bool apply = false, CancellationToken ct = default) => Blocked<ComputeIKResponse?>(nameof(ComputeIKAsync));
    public virtual Task<ComputeIKResponse?> ComputeIKDeltaAsync(double[] deltaPose, double[] currentJoints, bool apply = false, CancellationToken ct = default) => Blocked<ComputeIKResponse?>(nameof(ComputeIKDeltaAsync));
    public virtual Task<bool> SetJointsAsync(double[] jointsDegrees, CancellationToken ct = default) => Blocked<bool>(nameof(SetJointsAsync));
    public virtual Task<GotoPtpResponse?> GotoPtpAsync(double[] targetJointsDeg, double speedPct = 100.0, CancellationToken ct = default) => Blocked<GotoPtpResponse?>(nameof(GotoPtpAsync));
    public virtual Task AbortGotoPtpAsync(CancellationToken ct = default) => BlockedTask(nameof(AbortGotoPtpAsync));
    public virtual Task<GotoLinResponse?> GotoLinAsync(double[] targetTcpWorkpiece, double targetE1, double targetE2, double feedRate = 0, double speedPct = 100.0, string segmentType = "UNDEFINED", CancellationToken ct = default) => Blocked<GotoLinResponse?>(nameof(GotoLinAsync));
    public virtual Task<GravityE1E2Response?> ComputeGravityE1E2Async(double[] seamNormal, double? seedE1 = null, double? seedE2 = null, CancellationToken ct = default) => Blocked<GravityE1E2Response?>(nameof(ComputeGravityE1E2Async));
    public virtual Task<SetMotionModeResponse?> SetMotionModeAsync(string mode, CancellationToken ct = default) => Blocked<SetMotionModeResponse?>(nameof(SetMotionModeAsync));
    public virtual Task<SetAutoGravityResponse?> SetAutoGravityAsync(bool enabled, CancellationToken ct = default) => Blocked<SetAutoGravityResponse?>(nameof(SetAutoGravityAsync));
    public virtual Task<SetAutoGravityResponse?> SetRtcpModeAsync(bool enabled, bool gravityLock = false, CancellationToken ct = default) => Blocked<SetAutoGravityResponse?>(nameof(SetRtcpModeAsync));
    public virtual Task<JsonElement?> LockRtcpPointAsync(CancellationToken ct = default) => Blocked<JsonElement?>(nameof(LockRtcpPointAsync));
    public virtual Task<JsonElement?> UnlockRtcpPointAsync(CancellationToken ct = default) => Blocked<JsonElement?>(nameof(UnlockRtcpPointAsync));
    public virtual Task<FirmwareConnectResponse?> ConnectFirmwareAsync(string port = "", int baudRate = 115200, CancellationToken ct = default) => Blocked<FirmwareConnectResponse?>(nameof(ConnectFirmwareAsync));
    public virtual Task<FirmwareConnectResponse?> DisconnectFirmwareAsync(CancellationToken ct = default) => Blocked<FirmwareConnectResponse?>(nameof(DisconnectFirmwareAsync));
    public virtual Task<FirmwareModeResponse?> GetFirmwareModeAsync(CancellationToken ct = default) => Blocked<FirmwareModeResponse?>(nameof(GetFirmwareModeAsync));
    public virtual Task<ScanPortsResponse?> ScanPortsAsync(CancellationToken ct = default) => Blocked<ScanPortsResponse?>(nameof(ScanPortsAsync));
    public virtual Task<Stm32ConnectResponse?> ConnectStm32Async(string ip = "192.168.1.100", int port = 5001, CancellationToken ct = default) => Blocked<Stm32ConnectResponse?>(nameof(ConnectStm32Async));
    public virtual Task<Stm32ConnectResponse?> DisconnectStm32Async(CancellationToken ct = default) => Blocked<Stm32ConnectResponse?>(nameof(DisconnectStm32Async));
    public virtual Task<GetWorkOffsetsResponse?> GetWorkOffsetsAsync(CancellationToken ct = default) => Blocked<GetWorkOffsetsResponse?>(nameof(GetWorkOffsetsAsync));
    public virtual Task<SetWorkOffsetResponse?> SetWorkOffsetAsync(int index, double x, double y, double z, double a, double b, double c, CancellationToken ct = default) => Blocked<SetWorkOffsetResponse?>(nameof(SetWorkOffsetAsync));
    public virtual Task<TeachWorkOffsetResponse?> TeachWorkOffsetAsync(int index, CancellationToken ct = default) => Blocked<TeachWorkOffsetResponse?>(nameof(TeachWorkOffsetAsync));
    public virtual Task<TeachWorkOffset3PointResponse?> TeachWorkOffset3PointAsync(int index, double[] p1, double[] p2, double[] p3, CancellationToken ct = default) => Blocked<TeachWorkOffset3PointResponse?>(nameof(TeachWorkOffset3PointAsync));
    public virtual Task<SetDefaultToolOrientationResponse?> SetDefaultToolOrientationAsync(double a, double b, double c, CancellationToken ct = default) => Blocked<SetDefaultToolOrientationResponse?>(nameof(SetDefaultToolOrientationAsync));
    public virtual Task<StepLoadedResponse?> LoadStepAsync(string filePath, double meshDeflection = 0.1, bool healShapes = true, CancellationToken ct = default) => Blocked<StepLoadedResponse?>(nameof(LoadStepAsync));
    public virtual Task<SeamsDetectedResponse?> DetectSeamsAsync(double gapTolerance = 2.0, double tessellationStep = 1.0, double minSeamLength = 5.0, CancellationToken ct = default) => Blocked<SeamsDetectedResponse?>(nameof(DetectSeamsAsync));
    public virtual Task<WeldPathGeneratedResponse?> GenerateWeldPathAsync(int seamIndex = -1, double stepDistance = 2.0, double workAngle = 0.0, double travelAngle = 0.0, double stickout = 15.0, bool enableSlerp = true, double feedRate = 300.0, double tcpFrameRz = 0.0, string exportFormat = "gcode", int startPointIndex = -1, int endPointIndex = -1, List<double>? startTorchDir = null, List<double>? endTorchDir = null, CancellationToken ct = default) => Blocked<WeldPathGeneratedResponse?>(nameof(GenerateWeldPathAsync));
    public virtual Task<SetPositionerConfigResponse?> SetPositionerConfigAsync(object config, CancellationToken ct = default) => Blocked<SetPositionerConfigResponse?>(nameof(SetPositionerConfigAsync));
    public virtual Task<StartPosCalibResponse?> StartPosBaseCalibrationAsync(CancellationToken ct = default) => Blocked<StartPosCalibResponse?>(nameof(StartPosBaseCalibrationAsync));
    public virtual Task<StartPosCalibResponse?> StartWorkpieceCalibrationAsync(CancellationToken ct = default) => Blocked<StartPosCalibResponse?>(nameof(StartWorkpieceCalibrationAsync));
    public virtual Task<RecordPosCalibPointResponse?> RecordPosCalibPointAsync(int pointIndex, List<double> jointAngles, List<double> tcpPosition, CancellationToken ct = default) => Blocked<RecordPosCalibPointResponse?>(nameof(RecordPosCalibPointAsync));
    public virtual Task<FinishPosCalibResponse?> FinishPosBaseCalibrationAsync(CancellationToken ct = default) => Blocked<FinishPosCalibResponse?>(nameof(FinishPosBaseCalibrationAsync));
    public virtual Task<FinishPosCalibResponse?> FinishWorkpieceCalibrationAsync(CancellationToken ct = default) => Blocked<FinishPosCalibResponse?>(nameof(FinishWorkpieceCalibrationAsync));
    public virtual Task<StartPosCalibResponse?> StartPosVerificationAsync(int numAngles = 4, double toleranceMm = 1.0, CancellationToken ct = default) => Blocked<StartPosCalibResponse?>(nameof(StartPosVerificationAsync));
    public virtual Task<RecordPosCalibPointResponse?> RecordPosVerifyPointAsync(double e1Deg, double e2Deg, List<double> tcpPosition, CancellationToken ct = default) => Blocked<RecordPosCalibPointResponse?>(nameof(RecordPosVerifyPointAsync));
    public virtual Task<PosVerificationResponse?> FinishPosVerificationAsync(CancellationToken ct = default) => Blocked<PosVerificationResponse?>(nameof(FinishPosVerificationAsync));
    public virtual Task<bool> CancelPosCalibrationAsync(CancellationToken ct = default) => Blocked<bool>(nameof(CancelPosCalibrationAsync));
    public virtual Task<PosCalibStatusResponse?> GetPosCalibStatusAsync(CancellationToken ct = default) => Blocked<PosCalibStatusResponse?>(nameof(GetPosCalibStatusAsync));
    public virtual Task<SetWorkpieceMountingResponse?> SetWorkpieceMountingAsync(double x, double y, double z, double rx, double ry, double rz, CancellationToken ct = default) => Blocked<SetWorkpieceMountingResponse?>(nameof(SetWorkpieceMountingAsync));
    public virtual Task<TransformPointResponse?> TransformWorldToWorkpieceAsync(double[] tcp, double e1Deg, double e2Deg, CancellationToken ct = default) => Blocked<TransformPointResponse?>(nameof(TransformWorldToWorkpieceAsync));
    public virtual Task<TransformPointResponse?> TransformWorkpieceToWorldAsync(double[] tcp, double e1Deg, double e2Deg, CancellationToken ct = default) => Blocked<TransformPointResponse?>(nameof(TransformWorkpieceToWorldAsync));
    public virtual Task<ExternalUnitsResponse?> GetExternalUnitsAsync(CancellationToken ct = default) => Blocked<ExternalUnitsResponse?>(nameof(GetExternalUnitsAsync));
    public virtual Task<ExternalUnitDetailResponse?> GetExternalUnitDetailAsync(string unitId, CancellationToken ct = default) => Blocked<ExternalUnitDetailResponse?>(nameof(GetExternalUnitDetailAsync));
    public virtual Task<UnitActionResponse?> ActivateUnitAsync(string unitId, CancellationToken ct = default) => Blocked<UnitActionResponse?>(nameof(ActivateUnitAsync));
    public virtual Task<UnitActionResponse?> DeactivateUnitAsync(string unitId, CancellationToken ct = default) => Blocked<UnitActionResponse?>(nameof(DeactivateUnitAsync));
    public virtual Task<ConfigureUnitResponse?> ConfigureExternalUnitAsync(ConfigureUnitRequest request, CancellationToken ct = default) => Blocked<ConfigureUnitResponse?>(nameof(ConfigureExternalUnitAsync));
    public virtual Task<AddUnitResponse?> AddExternalUnitAsync(string yamlPath, CancellationToken ct = default) => Blocked<AddUnitResponse?>(nameof(AddExternalUnitAsync));
    public virtual Task<RemoveUnitResponse?> RemoveExternalUnitAsync(string unitId, bool deleteFiles = false, CancellationToken ct = default) => Blocked<RemoveUnitResponse?>(nameof(RemoveExternalUnitAsync));
}

/// <summary>Fail-closed disconnected transport used before GenericDaemonIpcAdapter is wired in B24-U2A.</summary>
public sealed class DisconnectedBootstrapIpcClient : UnsupportedLegacyIpcBase
{
    public override bool IsConnected => false;
#pragma warning disable CS0067
    public override event EventHandler<StatusPayload>? StatusReceived;
#pragma warning restore CS0067
    public override Task<bool> ConnectAsync(string requestAddress, string subscribeAddress, CancellationToken cancellationToken = default) => Task.FromResult(false);
    public override void Disconnect() { }
    public override void Dispose() { }
    public override Task<StatusPayload?> GetStatusAsync(CancellationToken cancellationToken = default) => Task.FromResult<StatusPayload?>(null);
    public override Task<IpcMessage?> SendHmiRequestAsync(string type, object payload, CancellationToken cancellationToken = default) => Task.FromResult<IpcMessage?>(null);
    public override Task<HmiIoSnapshot?> GetIoStateAsync(CancellationToken cancellationToken = default) => Task.FromResult<HmiIoSnapshot?>(null);
    public override Task<HmiIoWriteResponse?> SetIoOutputAsync(HmiIoWriteRequest request, CancellationToken cancellationToken = default) => Task.FromResult<HmiIoWriteResponse?>(null);
    public override Task<BackwardStepResponse?> BackwardStepAsync(CancellationToken cancellationToken = default) => Task.FromResult<BackwardStepResponse?>(null);
}
