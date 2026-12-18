using RobotController.Common.Messages;
using System.Text.Json;

namespace RobotController.Common.Services;

public interface IIpcClientService : IDisposable
{
    bool IsConnected { get; }

    event EventHandler<StatusPayload>? StatusReceived;
    event EventHandler<bool>? ConnectionStateChanged;
    event EventHandler<string>? ErrorOccurred;
    event EventHandler<RobotConfigChangedEvent>? RobotConfigChanged;
    event EventHandler<HomingStateChangedEvent>? HomingStateChanged;
    event EventHandler<ToolChangedEvent>? ToolChanged;
    event EventHandler<OperationModeChangedEvent>? OperationModeChanged;
    event EventHandler<BaseChangedEvent>? BaseChanged;
    event EventHandler<OverrideChangedEvent>? OverrideChanged;
    event EventHandler<FirmwarePacketLogEntry>? FirmwarePacketLogged;

    Task<bool> ConnectAsync(string requestAddress, string subscribeAddress, CancellationToken cancellationToken = default);

    void Disconnect();

    Task<PongPayload?> PingAsync(CancellationToken cancellationToken = default);

    Task<StatusPayload?> GetStatusAsync(CancellationToken cancellationToken = default);

    /// <summary>Versioned approved-HMI extension over the same correlated IPC transport.</summary>
    Task<IpcMessage?> SendHmiRequestAsync(string type, object payload, CancellationToken cancellationToken = default);

    Task<HmiIoSnapshot?> GetIoStateAsync(CancellationToken cancellationToken = default);
    Task<HmiIoWriteResponse?> SetIoOutputAsync(HmiIoWriteRequest request, CancellationToken cancellationToken = default);

    Task<JointPositionsPayload?> GetJointPositionsAsync(CancellationToken cancellationToken = default);

    Task<bool> SendCommandAsync(string command, object? parameters = null, CancellationToken cancellationToken = default);

    // Robot Catalog operations
    Task<GetRobotCatalogResponse?> GetRobotCatalogAsync(CancellationToken cancellationToken = default);

    Task<SelectRobotModelResponse?> SelectRobotModelAsync(string modelId, CancellationToken cancellationToken = default);

    Task<GetActiveRobotResponse?> GetActiveRobotAsync(CancellationToken cancellationToken = default);

    // Homing operations
    Task<StartHomingResponse?> StartHomingAsync(int jointIndex = -1, string method = "LIMIT_SWITCH", CancellationToken cancellationToken = default);

    Task<StopHomingResponse?> StopHomingAsync(int jointIndex = -1, CancellationToken cancellationToken = default);

    Task<HomingStateResponse?> GetHomingStateAsync(CancellationToken cancellationToken = default);

    // Tool Management operations
    Task<GetToolListResponse?> GetToolListAsync(CancellationToken cancellationToken = default);

    Task<GetToolResponse?> GetToolAsync(string toolId, CancellationToken cancellationToken = default);

    Task<CreateToolResponse?> CreateToolAsync(ToolData tool, CancellationToken cancellationToken = default);

    Task<UpdateToolResponse?> UpdateToolAsync(string toolId, ToolData tool, CancellationToken cancellationToken = default);

    Task<DeleteToolResponse?> DeleteToolAsync(string toolId, CancellationToken cancellationToken = default);

    Task<SelectToolResponse?> SelectToolAsync(string toolId, CancellationToken cancellationToken = default);

    Task<GetActiveToolResponse?> GetActiveToolAsync(CancellationToken cancellationToken = default);

    // Tool Calibration operations
    Task<StartCalibrationResponse?> StartTcpCalibrationAsync(string method = "FOUR_POINT", CancellationToken cancellationToken = default);

    Task<RecordCalibrationPointResponse?> RecordCalibrationPointAsync(List<double> jointAngles, CancellationToken cancellationToken = default);

    Task<FinishCalibrationResponse?> FinishCalibrationAsync(CancellationToken cancellationToken = default);

    Task<bool> CancelCalibrationAsync(CancellationToken cancellationToken = default);

    Task<CalibrationStatusResponse?> GetCalibrationStatusAsync(CancellationToken cancellationToken = default);

    // Operation Mode operations
    Task<GetOperationModeResponse?> GetOperationModeAsync(CancellationToken cancellationToken = default);

    Task<SetOperationModeResponse?> SetOperationModeAsync(string mode, CancellationToken cancellationToken = default);

    Task<GetModeRequirementsResponse?> GetModeRequirementsAsync(string targetMode, CancellationToken cancellationToken = default);

    // Base Frame operations
    Task<GetBaseListResponse?> GetBaseListAsync(CancellationToken cancellationToken = default);

    Task<GetBaseResponse?> GetBaseAsync(string baseId, CancellationToken cancellationToken = default);

    Task<CreateBaseResponse?> CreateBaseAsync(BaseFrameData baseFrame, CancellationToken cancellationToken = default);

    Task<UpdateBaseResponse?> UpdateBaseAsync(string baseId, BaseFrameData baseFrame, CancellationToken cancellationToken = default);

    Task<DeleteBaseResponse?> DeleteBaseAsync(string baseId, CancellationToken cancellationToken = default);

    Task<SelectBaseResponse?> SelectBaseAsync(string baseId, CancellationToken cancellationToken = default);

    Task<GetActiveBaseResponse?> GetActiveBaseAsync(CancellationToken cancellationToken = default);

    // Base Frame Calibration
    Task<StartBaseCalibrationResponse?> StartBaseCalibrationAsync(string method = "THREE_POINT", CancellationToken cancellationToken = default);

    Task<RecordBasePointResponse?> RecordBasePointAsync(int pointIndex, List<double> jointAngles, List<double> tcpPosition, CancellationToken cancellationToken = default);

    Task<FinishBaseCalibrationResponse?> FinishBaseCalibrationAsync(CancellationToken cancellationToken = default);

    Task<bool> CancelBaseCalibrationAsync(CancellationToken cancellationToken = default);

    Task<BaseCalibrationStatusResponse?> GetBaseCalibrationStatusAsync(CancellationToken cancellationToken = default);

    // Override Control operations
    Task<GetOverrideResponse?> GetOverrideAsync(CancellationToken cancellationToken = default);

    Task<SetOverrideResponse?> SetOverrideAsync(int programOverride = -1, int jogOverride = -1, int manualOverride = -1, CancellationToken cancellationToken = default);

    // Robot Package operations (Virtual Simulation)
    Task<GetRobotPackagesResponse?> GetRobotPackagesAsync(CancellationToken cancellationToken = default);

    Task<LoadRobotPackageResponse?> LoadRobotPackageAsync(string packageId, CancellationToken cancellationToken = default);

    Task<ReloadPackagesResponse?> ReloadPackagesAsync(CancellationToken cancellationToken = default);

    // Program Execution operations (Virtual Simulation)
    Task<LoadProgramResponse?> LoadProgramAsync(string source, CancellationToken cancellationToken = default);

    Task<LoadProgramResponse?> LoadGcodeProgramAsync(string gcodeSource, string name = "", CancellationToken cancellationToken = default);

    Task<SetGcodeFeedScaleResponse?> SetGcodeFeedScaleAsync(double feedScale = -1, double rapidSpeed = -1, CancellationToken cancellationToken = default);

    Task<bool> RunProgramAsync(CancellationToken cancellationToken = default);

    Task<StepProgramResponse?> StepProgramAsync(CancellationToken cancellationToken = default);

    Task<bool> SetProModeAsync(string mode, CancellationToken cancellationToken = default);

    Task<bool> ExecuteSplineAsync(object waypoints, CancellationToken cancellationToken = default);

    Task<bool> PauseProgramAsync(CancellationToken cancellationToken = default);

    Task<bool> StopProgramAsync(CancellationToken cancellationToken = default);

    Task<bool> ResetProgramAsync(CancellationToken cancellationToken = default);

    Task<GetProgramStateResponse?> GetProgramStateAsync(CancellationToken cancellationToken = default);

    Task<GetProgramStateResponse?> GetProgramStateAsync(bool includeVariables, CancellationToken cancellationToken = default);

    Task<bool> SetPointAsync(string name, double[] values, CancellationToken cancellationToken = default);

    Task<GetPointsResponse?> GetPointsAsync(CancellationToken cancellationToken = default);

    Task<BlockSelectResponse?> BlockSelectAsync(int line, CancellationToken cancellationToken = default);

    Task<BackwardStepResponse?> BackwardStepAsync(CancellationToken cancellationToken = default);

    // URDF Import operations (Auto robot package creation)
    Task<ParseUrdfResponse?> ParseUrdfAsync(string urdfContent, bool isFilePath = false, CancellationToken cancellationToken = default);

    Task<GenerateRobotYamlResponse?> GenerateRobotYamlAsync(string urdfContent, bool isFilePath, string robotName, string manufacturer = "Unknown", string outputPath = "", CancellationToken cancellationToken = default);

    // Jog Control operations
    Task<JogStartResponse?> StartJogModeAsync(bool enableDeadman = true, CancellationToken cancellationToken = default);

    Task<JogStartResponse?> StopJogModeAsync(CancellationToken cancellationToken = default);

    Task<JogMoveResponse?> JogMoveAsync(JogMode mode, int axis, int direction, double speedPercent, JogFrame frame = JogFrame.World, CancellationToken cancellationToken = default);

    Task<JogMoveResponse?> JogStepAsync(JogMode mode, int axis, int direction, double increment, double speedPercent, JogFrame frame = JogFrame.World, CancellationToken cancellationToken = default);

    // Kinematics (3D Jogging)
    Task<ComputeIKResponse?> ComputeIKAsync(double[] targetPose, double[] currentJoints, bool apply = false, CancellationToken cancellationToken = default);

    /// <summary>Compute IK with delta mode: target = FK(currentJoints) + deltaPose</summary>
    Task<ComputeIKResponse?> ComputeIKDeltaAsync(double[] deltaPose, double[] currentJoints, bool apply = false, CancellationToken cancellationToken = default);

    Task<bool> SetJointsAsync(double[] jointsDegrees, CancellationToken cancellationToken = default);

    /// <summary>Smooth PTP motion to target joints (blocking until motion complete or aborted)</summary>
    Task<GotoPtpResponse?> GotoPtpAsync(double[] targetJointsDeg, double speedPct = 100.0, CancellationToken cancellationToken = default);

    /// <summary>Abort an in-progress GOTO_PTP motion</summary>
    Task AbortGotoPtpAsync(CancellationToken cancellationToken = default);

    /// <summary>Coordinated 8-axis LIN motion in workpiece frame</summary>
    Task<GotoLinResponse?> GotoLinAsync(double[] targetTcpWorkpiece, double targetE1, double targetE2,
        double feedRate = 0, double speedPct = 100.0, string segmentType = "UNDEFINED",
        CancellationToken cancellationToken = default);

    /// <summary>Compute optimal E1/E2 for gravity alignment from seam normal (analytical solver)</summary>
    Task<GravityE1E2Response?> ComputeGravityE1E2Async(double[] seamNormal,
        double? seedE1 = null, double? seedE2 = null, CancellationToken cancellationToken = default);

    /// <summary>Set motion mode: STANDARD_6AXIS, EXTENDED_8AXIS, or COORDINATED_8AXIS</summary>
    Task<SetMotionModeResponse?> SetMotionModeAsync(string mode, CancellationToken cancellationToken = default);

    /// <summary>Enable/disable auto-gravity optimization for LIN motions</summary>
    Task<SetAutoGravityResponse?> SetAutoGravityAsync(bool enabled, CancellationToken cancellationToken = default);

    /// <summary>Enable/disable True RTCP per-step positioner IK</summary>
    Task<SetAutoGravityResponse?> SetRtcpModeAsync(bool enabled, bool gravityLock = false, CancellationToken cancellationToken = default);

    /// <summary>Lock current TCP as RTCP reference point on workpiece</summary>
    Task<JsonElement?> LockRtcpPointAsync(CancellationToken cancellationToken = default);

    /// <summary>Unlock RTCP reference point</summary>
    Task<JsonElement?> UnlockRtcpPointAsync(CancellationToken cancellationToken = default);

    // Firmware Control operations
    Task<FirmwareConnectResponse?> ConnectFirmwareAsync(string port = "", int baudRate = 115200, CancellationToken cancellationToken = default);

    Task<FirmwareConnectResponse?> DisconnectFirmwareAsync(CancellationToken cancellationToken = default);

    Task<FirmwareModeResponse?> GetFirmwareModeAsync(CancellationToken cancellationToken = default);

    Task<ScanPortsResponse?> ScanPortsAsync(CancellationToken cancellationToken = default);

    // STM32 Ethernet Connection
    Task<Stm32ConnectResponse?> ConnectStm32Async(string ip = "192.168.1.100", int port = 5001, CancellationToken cancellationToken = default);

    Task<Stm32ConnectResponse?> DisconnectStm32Async(CancellationToken cancellationToken = default);

    // CNC Work Offset operations
    Task<GetWorkOffsetsResponse?> GetWorkOffsetsAsync(CancellationToken cancellationToken = default);

    Task<SetWorkOffsetResponse?> SetWorkOffsetAsync(int index, double x, double y, double z, double a, double b, double c, CancellationToken cancellationToken = default);

    Task<TeachWorkOffsetResponse?> TeachWorkOffsetAsync(int index, CancellationToken cancellationToken = default);

    Task<TeachWorkOffset3PointResponse?> TeachWorkOffset3PointAsync(int index, double[] p1, double[] p2, double[] p3, CancellationToken cancellationToken = default);

    Task<SetDefaultToolOrientationResponse?> SetDefaultToolOrientationAsync(double a, double b, double c, CancellationToken cancellationToken = default);

    // CAD / OLP (Offline Programming) operations
    Task<StepLoadedResponse?> LoadStepAsync(string filePath, double meshDeflection = 0.1, bool healShapes = true, CancellationToken cancellationToken = default);

    Task<SeamsDetectedResponse?> DetectSeamsAsync(double gapTolerance = 2.0, double tessellationStep = 1.0, double minSeamLength = 5.0, CancellationToken cancellationToken = default);

    Task<WeldPathGeneratedResponse?> GenerateWeldPathAsync(int seamIndex = -1, double stepDistance = 2.0, double workAngle = 0.0, double travelAngle = 0.0, double stickout = 15.0, bool enableSlerp = true, double feedRate = 300.0, double tcpFrameRz = 0.0, string exportFormat = "gcode", int startPointIndex = -1, int endPointIndex = -1, List<double>? startTorchDir = null, List<double>? endTorchDir = null, CancellationToken cancellationToken = default);

    // Positioner Configuration
    Task<SetPositionerConfigResponse?> SetPositionerConfigAsync(object config, CancellationToken cancellationToken = default);

    // Positioner Calibration
    Task<StartPosCalibResponse?> StartPosBaseCalibrationAsync(CancellationToken cancellationToken = default);
    Task<StartPosCalibResponse?> StartWorkpieceCalibrationAsync(CancellationToken cancellationToken = default);
    Task<RecordPosCalibPointResponse?> RecordPosCalibPointAsync(int pointIndex, List<double> jointAngles, List<double> tcpPosition, CancellationToken cancellationToken = default);
    Task<FinishPosCalibResponse?> FinishPosBaseCalibrationAsync(CancellationToken cancellationToken = default);
    Task<FinishPosCalibResponse?> FinishWorkpieceCalibrationAsync(CancellationToken cancellationToken = default);
    Task<StartPosCalibResponse?> StartPosVerificationAsync(int numAngles = 4, double toleranceMm = 1.0, CancellationToken cancellationToken = default);
    Task<RecordPosCalibPointResponse?> RecordPosVerifyPointAsync(double e1Deg, double e2Deg, List<double> tcpPosition, CancellationToken cancellationToken = default);
    Task<PosVerificationResponse?> FinishPosVerificationAsync(CancellationToken cancellationToken = default);
    Task<bool> CancelPosCalibrationAsync(CancellationToken cancellationToken = default);
    Task<PosCalibStatusResponse?> GetPosCalibStatusAsync(CancellationToken cancellationToken = default);

    // Workpiece Mounting
    Task<SetWorkpieceMountingResponse?> SetWorkpieceMountingAsync(double x, double y, double z, double rx, double ry, double rz, CancellationToken cancellationToken = default);

    // Coordinate Transform (World ↔ Workpiece)
    Task<TransformPointResponse?> TransformWorldToWorkpieceAsync(double[] tcp, double e1Deg, double e2Deg, CancellationToken cancellationToken = default);
    Task<TransformPointResponse?> TransformWorkpieceToWorldAsync(double[] tcp, double e1Deg, double e2Deg, CancellationToken cancellationToken = default);

    // External Axis Management (ABB-style Mechanical Unit)
    Task<ExternalUnitsResponse?> GetExternalUnitsAsync(CancellationToken cancellationToken = default);
    Task<ExternalUnitDetailResponse?> GetExternalUnitDetailAsync(string unitId, CancellationToken cancellationToken = default);
    Task<UnitActionResponse?> ActivateUnitAsync(string unitId, CancellationToken cancellationToken = default);
    Task<UnitActionResponse?> DeactivateUnitAsync(string unitId, CancellationToken cancellationToken = default);
    Task<ConfigureUnitResponse?> ConfigureExternalUnitAsync(ConfigureUnitRequest request, CancellationToken cancellationToken = default);
    Task<AddUnitResponse?> AddExternalUnitAsync(string yamlPath, CancellationToken cancellationToken = default);
    Task<RemoveUnitResponse?> RemoveExternalUnitAsync(string unitId, bool deleteFiles = false, CancellationToken cancellationToken = default);
}
