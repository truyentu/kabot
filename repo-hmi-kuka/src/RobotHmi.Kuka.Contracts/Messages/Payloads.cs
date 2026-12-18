using System.Text.Json;
using System.Text.Json.Serialization;

namespace RobotController.Common.Messages;

/// <summary>
/// PONG response payload
/// </summary>
public class PongPayload
{
    [JsonPropertyName("core_version")]
    public string CoreVersion { get; set; } = string.Empty;

    [JsonPropertyName("protocol_version")]
    public string? ProtocolVersion { get; set; }

    [JsonPropertyName("protocol_major")]
    public int? ProtocolMajor { get; set; }

    [JsonPropertyName("protocol_minor")]
    public int? ProtocolMinor { get; set; }

    [JsonPropertyName("hmi_schema")]
    public int? HmiSchema { get; set; }

    [JsonPropertyName("hmi_api")]
    public int? HmiApi { get; set; }

    [JsonPropertyName("compatible")]
    public bool? Compatible { get; set; }

    [JsonPropertyName("negotiated")]
    public bool? Negotiated { get; set; }

    [JsonPropertyName("incompatible_reason")]
    public string? IncompatibleReason { get; set; }

    [JsonPropertyName("uptime_ms")]
    public long UptimeMs { get; set; }
}

/// <summary>
/// STATUS payload (published periodically)
/// </summary>
public class StatusPayload
{
    [JsonPropertyName("core_version")]
    public string? CoreVersion { get; set; }

    [JsonPropertyName("protocol_version")]
    public string? ProtocolVersion { get; set; }

    [JsonPropertyName("protocol_major")]
    public int? ProtocolMajor { get; set; }

    [JsonPropertyName("protocol_minor")]
    public int? ProtocolMinor { get; set; }

    [JsonPropertyName("hmi_meta")]
    public HmiMetadata? HmiMeta { get; set; }

    [JsonPropertyName("driver_name")]
    public string? DriverName { get; set; }

    [JsonPropertyName("backend_kind")]
    public string? BackendKind { get; set; }

    [JsonPropertyName("driver_family")]
    public string? DriverFamily { get; set; }

    [JsonPropertyName("execution_model")]
    public string? ExecutionModel { get; set; }

    [JsonPropertyName("hardware_validated")]
    public bool? HardwareValidated { get; set; }

    [JsonPropertyName("hmi_capabilities")]
    public Dictionary<string, bool>? HmiCapabilities { get; set; }
    [JsonPropertyName("state")]
    public string State { get; set; } = "IDLE";

    [JsonPropertyName("mode")]
    public string Mode { get; set; } = "MANUAL";

    [JsonPropertyName("joints")]
    public List<double> Joints { get; set; } = new();

    [JsonPropertyName("tcp_position")]
    public List<double> TcpPosition { get; set; } = new();

    [JsonPropertyName("tcp_in_base")]
    public List<double> TcpInBase { get; set; } = new();

    [JsonPropertyName("active_base_id")]
    public string ActiveBaseId { get; set; } = "world";

    [JsonPropertyName("active_tool_id")]
    public string ActiveToolId { get; set; } = "tool_default";

    [JsonPropertyName("program_override")]
    public int ProgramOverride { get; set; } = 100;

    [JsonPropertyName("jog_override")]
    public int JogOverride { get; set; } = 100;

    [JsonPropertyName("manual_override")]
    public int ManualOverride { get; set; } = 100;

    [JsonPropertyName("bco_required")]
    public bool BcoRequired { get; set; }

    [JsonPropertyName("bco_in_progress")]
    public bool BcoInProgress { get; set; }

    [JsonPropertyName("bco_reached")]
    public bool BcoReached { get; set; }

    [JsonPropertyName("submit_state")]
    public string SubmitState { get; set; } = "DESELECTED";

    [JsonPropertyName("drive_ready")]
    public bool DriveReady { get; set; }

    [JsonPropertyName("pro_mode")]
    public string ProMode { get; set; } = "#GO";

    [JsonPropertyName("errors")]
    public List<string> Errors { get; set; } = new();

    [JsonPropertyName("homed")]
    public bool Homed { get; set; }

    [JsonPropertyName("enabled")]
    public bool Enabled { get; set; }

    [JsonPropertyName("path_deviation")]
    public PathDeviationPayload? PathDeviation { get; set; }

    [JsonPropertyName("motion_mode")]
    public string MotionMode { get; set; } = "STANDARD_6AXIS";

    /// <summary>
    /// Positioner faceplate world transform from C++ Pashkevich FK.
    /// 16 doubles (4x4 row-major matrix). Authoritative for scene object positioning.
    /// </summary>
    [JsonPropertyName("positioner_faceplate")]
    public List<double>? PositionerFaceplate { get; set; }

    /// <summary>
    /// RTCP lock point world position [x, y, z] (mm). Present only when RTCP lock is active.
    /// Updated every STATUS frame so C# can render a tracking marker.
    /// </summary>
    [JsonPropertyName("rtcp_lock_world")]
    public List<double>? RtcpLockWorld { get; set; }

    /// <summary>
    /// Active external axis units summary (ABB Mechanical Unit).
    /// Updated every STATUS frame from C++ ExternalAxisRegistry.
    /// </summary>
    [JsonPropertyName("external_units")]
    public List<ExternalUnitStatusInfo>? ExternalUnits { get; set; }

    /// <summary>
    /// Number of active external axes (sum across active units).
    /// </summary>
    [JsonPropertyName("external_axis_count")]
    public int ExternalAxisCount { get; set; }
}

/// <summary>
/// Path deviation metrics embedded in STATUS payload.
/// Active during LIN/CIRC motion execution.
/// </summary>
public class PathDeviationPayload
{
    [JsonPropertyName("active")]
    public bool Active { get; set; }

    [JsonPropertyName("current_mm")]
    public double CurrentMm { get; set; }

    [JsonPropertyName("max_mm")]
    public double MaxMm { get; set; }

    [JsonPropertyName("avg_mm")]
    public double AvgMm { get; set; }

    [JsonPropertyName("step")]
    public int Step { get; set; }

    [JsonPropertyName("total_steps")]
    public int TotalSteps { get; set; }

    [JsonPropertyName("ik_failures")]
    public int IkFailures { get; set; }

    [JsonPropertyName("motion_type")]
    public string MotionType { get; set; } = "";
}

/// <summary>
/// Joint positions payload
/// </summary>
public class JointPositionsPayload
{
    [JsonPropertyName("joints")]
    public double[] Joints { get; set; } = new double[8];  // J1-J6 + E1-E2

    [JsonPropertyName("unit")]
    public string Unit { get; set; } = "degrees";
}

/// <summary>
/// Error payload
/// </summary>
public class ErrorPayload
{
    [JsonPropertyName("code")]
    public int Code { get; set; }

    [JsonPropertyName("message")]
    public string Message { get; set; } = string.Empty;

    [JsonPropertyName("details")]
    public string? Details { get; set; }
}

/// <summary>
/// Command payload
/// </summary>
public class CommandPayload
{
    [JsonPropertyName("command")]
    public string Command { get; set; } = string.Empty;

    [JsonPropertyName("parameters")]
    public JsonElement Parameters { get; set; }
}

/// <summary>
/// Firmware packet log entry (from STM32EthernetDriver)
/// </summary>
public class FirmwarePacketLogEntry
{
    [JsonPropertyName("dir")]
    public string Dir { get; set; } = "";

    [JsonPropertyName("type")]
    public int Type { get; set; }

    [JsonPropertyName("seq")]
    public int Seq { get; set; }

    [JsonPropertyName("len")]
    public int Len { get; set; }

    [JsonPropertyName("hex")]
    public string Hex { get; set; } = "";

    [JsonPropertyName("ts")]
    public long Ts { get; set; }
}

// ──── CNC Work Offset Payloads ────

public class WorkOffsetEntry
{
    [JsonPropertyName("index")]
    public int Index { get; set; }

    [JsonPropertyName("name")]
    public string Name { get; set; } = "";

    [JsonPropertyName("x")]
    public double X { get; set; }

    [JsonPropertyName("y")]
    public double Y { get; set; }

    [JsonPropertyName("z")]
    public double Z { get; set; }

    [JsonPropertyName("a")]
    public double A { get; set; }

    [JsonPropertyName("b")]
    public double B { get; set; }

    [JsonPropertyName("c")]
    public double C { get; set; }
}

public class GetWorkOffsetsResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("offsets")]
    public List<WorkOffsetEntry> Offsets { get; set; } = new();
}

public class SetWorkOffsetResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class TeachWorkOffsetResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("offset")]
    public WorkOffsetEntry? Offset { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class TeachWorkOffset3PointResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("offset")]
    public WorkOffsetEntry? Offset { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class SetDefaultToolOrientationResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("orientation")]
    public ToolOrientationData? Orientation { get; set; }
}

// Positioner Configuration
public class SetPositionerConfigResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

// ════════════════════════════════════════════════════════════════
// Positioner Calibration Payloads
// ════════════════════════════════════════════════════════════════

public class StartPosCalibResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("points_required")]
    public int PointsRequired { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class RecordPosCalibPointRequest
{
    [JsonPropertyName("point_index")]
    public int PointIndex { get; set; }

    [JsonPropertyName("joint_angles")]
    public List<double> JointAngles { get; set; } = new();

    [JsonPropertyName("tcp_position")]
    public List<double> TcpPosition { get; set; } = new();
}

public class RecordPosCalibPointResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("point_index")]
    public int PointIndex { get; set; }

    [JsonPropertyName("point_name")]
    public string? PointName { get; set; }

    [JsonPropertyName("total_points")]
    public int TotalPoints { get; set; }

    [JsonPropertyName("recorded_points")]
    public int RecordedPoints { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class FinishPosCalibResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("x")]
    public double X { get; set; }

    [JsonPropertyName("y")]
    public double Y { get; set; }

    [JsonPropertyName("z")]
    public double Z { get; set; }

    [JsonPropertyName("rx")]
    public double Rx { get; set; }

    [JsonPropertyName("ry")]
    public double Ry { get; set; }

    [JsonPropertyName("rz")]
    public double Rz { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class StartPosVerificationRequest
{
    [JsonPropertyName("num_angles")]
    public int NumAngles { get; set; } = 4;

    [JsonPropertyName("tolerance_mm")]
    public double ToleranceMm { get; set; } = 1.0;
}

public class RecordPosVerifyPointRequest
{
    [JsonPropertyName("e1_deg")]
    public double E1Deg { get; set; }

    [JsonPropertyName("e2_deg")]
    public double E2Deg { get; set; }

    [JsonPropertyName("tcp_position")]
    public List<double> TcpPosition { get; set; } = new();
}

public class PosVerificationResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("passed")]
    public bool Passed { get; set; }

    [JsonPropertyName("max_deviation_mm")]
    public double MaxDeviationMm { get; set; }

    [JsonPropertyName("avg_deviation_mm")]
    public double AvgDeviationMm { get; set; }

    [JsonPropertyName("num_points")]
    public int NumPoints { get; set; }

    [JsonPropertyName("tolerance_mm")]
    public double ToleranceMm { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class PosCalibStatusResponse
{
    [JsonPropertyName("phase")]
    public string? Phase { get; set; }

    [JsonPropertyName("state")]
    public string? State { get; set; }

    [JsonPropertyName("points_required")]
    public int PointsRequired { get; set; }

    [JsonPropertyName("points_recorded")]
    public int PointsRecorded { get; set; }

    [JsonPropertyName("current_point_name")]
    public string? CurrentPointName { get; set; }

    [JsonPropertyName("error_message")]
    public string? ErrorMessage { get; set; }

    [JsonPropertyName("verify_points_recorded")]
    public int VerifyPointsRecorded { get; set; }

    [JsonPropertyName("verify_points_total")]
    public int VerifyPointsTotal { get; set; }
}

public class ToolOrientationData
{
    [JsonPropertyName("a")]
    public double A { get; set; }

    [JsonPropertyName("b")]
    public double B { get; set; }

    [JsonPropertyName("c")]
    public double C { get; set; }
}

public class SetGcodeFeedScaleResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("feed_scale")]
    public double FeedScale { get; set; }

    [JsonPropertyName("rapid_speed")]
    public double RapidSpeed { get; set; }
}

// ──── CAD / OLP Payloads ────

public class LoadStepRequest
{
    [JsonPropertyName("file_path")]
    public string FilePath { get; set; } = "";

    [JsonPropertyName("mesh_deflection")]
    public double MeshDeflection { get; set; } = 0.1;

    [JsonPropertyName("heal_shapes")]
    public bool HealShapes { get; set; } = true;
}

public class FaceInfoPayload
{
    [JsonPropertyName("face_index")]
    public int FaceIndex { get; set; }

    [JsonPropertyName("surface_type")]
    public string SurfaceType { get; set; } = "";

    [JsonPropertyName("is_planar")]
    public bool IsPlanar { get; set; }

    [JsonPropertyName("normal")]
    public List<double> Normal { get; set; } = new();

    [JsonPropertyName("centroid")]
    public List<double> Centroid { get; set; } = new();

    [JsonPropertyName("area")]
    public double Area { get; set; }

    [JsonPropertyName("triangle_start")]
    public int TriangleStart { get; set; }

    [JsonPropertyName("triangle_count")]
    public int TriangleCount { get; set; }
}

public class StlBodyInfo
{
    [JsonPropertyName("index")]
    public int Index { get; set; }

    [JsonPropertyName("name")]
    public string Name { get; set; } = "";

    [JsonPropertyName("stl_path")]
    public string StlPath { get; set; } = "";

    [JsonPropertyName("bbox_min")]
    public List<double> BboxMin { get; set; } = new();

    [JsonPropertyName("bbox_max")]
    public List<double> BboxMax { get; set; } = new();

    [JsonPropertyName("vertex_count")]
    public int VertexCount { get; set; }

    [JsonPropertyName("triangle_count")]
    public int TriangleCount { get; set; }

    [JsonPropertyName("face_count")]
    public int FaceCount { get; set; }

    [JsonPropertyName("faces")]
    public List<FaceInfoPayload> Faces { get; set; } = new();
}

public class StepLoadedResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }

    [JsonPropertyName("file_name")]
    public string FileName { get; set; } = "";

    [JsonPropertyName("solid_count")]
    public int SolidCount { get; set; }

    [JsonPropertyName("bodies")]
    public List<StlBodyInfo> Bodies { get; set; } = new();
}

public class DetectSeamsRequest
{
    [JsonPropertyName("gap_tolerance")]
    public double GapTolerance { get; set; } = 2.0;

    [JsonPropertyName("tessellation_step")]
    public double TessellationStep { get; set; } = 1.0;

    [JsonPropertyName("min_seam_length")]
    public double MinSeamLength { get; set; } = 5.0;
}

public class SeamPointInfo
{
    [JsonPropertyName("position")]
    public List<double> Position { get; set; } = new();

    [JsonPropertyName("normal_a")]
    public List<double> NormalA { get; set; } = new();

    [JsonPropertyName("normal_b")]
    public List<double> NormalB { get; set; } = new();

    [JsonPropertyName("tangent")]
    public List<double> Tangent { get; set; } = new();
}

public class SeamInfo
{
    [JsonPropertyName("seam_index")]
    public int SeamIndex { get; set; }

    [JsonPropertyName("body_index_a")]
    public int BodyIndexA { get; set; }

    [JsonPropertyName("body_index_b")]
    public int BodyIndexB { get; set; }

    [JsonPropertyName("joint_type")]
    public string JointType { get; set; } = "";

    [JsonPropertyName("length")]
    public double Length { get; set; }

    [JsonPropertyName("inter_face_angle")]
    public double InterFaceAngle { get; set; }

    [JsonPropertyName("is_accessible")]
    public bool IsAccessible { get; set; } = true;

    [JsonPropertyName("point_count")]
    public int PointCount { get; set; }

    [JsonPropertyName("points")]
    public List<SeamPointInfo> Points { get; set; } = new();
}

public class SeamsDetectedResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }

    [JsonPropertyName("seam_count")]
    public int SeamCount { get; set; }

    [JsonPropertyName("seams")]
    public List<SeamInfo> Seams { get; set; } = new();
}

public class GenerateWeldPathRequest
{
    [JsonPropertyName("seam_index")]
    public int SeamIndex { get; set; } = -1;

    [JsonPropertyName("step_distance")]
    public double StepDistance { get; set; } = 2.0;

    [JsonPropertyName("work_angle")]
    public double WorkAngle { get; set; }

    [JsonPropertyName("travel_angle")]
    public double TravelAngle { get; set; }

    [JsonPropertyName("stickout")]
    public double Stickout { get; set; } = 15.0;

    [JsonPropertyName("enable_slerp")]
    public bool EnableSlerp { get; set; } = true;

    [JsonPropertyName("feed_rate")]
    public double FeedRate { get; set; } = 300.0;

    [JsonPropertyName("tcp_frame_rz")]
    public double TcpFrameRz { get; set; }

    [JsonPropertyName("export_format")]
    public string ExportFormat { get; set; } = "gcode";

    [JsonPropertyName("start_point_index")]
    public int StartPointIndex { get; set; } = -1;

    [JsonPropertyName("end_point_index")]
    public int EndPointIndex { get; set; } = -1;

    [JsonPropertyName("start_torch_dir")]
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public List<double>? StartTorchDir { get; set; }

    [JsonPropertyName("end_torch_dir")]
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public List<double>? EndTorchDir { get; set; }
}

public class WeldPathWaypoint
{
    [JsonPropertyName("position")]
    public List<double> Position { get; set; } = new();

    [JsonPropertyName("torch_direction")]
    public List<double> TorchDirection { get; set; } = new();

    [JsonPropertyName("rpy")]
    public List<double> Rpy { get; set; } = new();

    [JsonPropertyName("arc_length")]
    public double ArcLength { get; set; }

    // Per-waypoint positioner angles (computed by gravity optimizer)
    [JsonIgnore]
    public double E1 { get; set; }

    [JsonIgnore]
    public double E2 { get; set; }

    // Seam normal for gravity optimization (interpolated from SeamPointInfo)
    [JsonIgnore]
    public double[]? SeamNormal { get; set; }
}

public class WeldPathInfo
{
    [JsonPropertyName("seam_index")]
    public int SeamIndex { get; set; }

    [JsonPropertyName("joint_type")]
    public string JointType { get; set; } = "";

    [JsonPropertyName("total_length")]
    public double TotalLength { get; set; }

    [JsonPropertyName("step_distance")]
    public double StepDistance { get; set; }

    [JsonPropertyName("waypoint_count")]
    public int WaypointCount { get; set; }

    [JsonPropertyName("waypoints")]
    public List<WeldPathWaypoint> Waypoints { get; set; } = new();

    [JsonPropertyName("gcode")]
    public string Gcode { get; set; } = "";

    [JsonPropertyName("gcode_file_path")]
    public string GcodeFilePath { get; set; } = "";
}

public class WeldPathGeneratedResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }

    [JsonPropertyName("path_count")]
    public int PathCount { get; set; }

    [JsonPropertyName("paths")]
    public List<WeldPathInfo> Paths { get; set; } = new();
}

// ═══════════════════════════════════════════════════════════════
// Workpiece Mounting Payloads
// ═══════════════════════════════════════════════════════════════

public class SetWorkpieceMountingRequest
{
    [JsonPropertyName("x")]
    public double X { get; set; }

    [JsonPropertyName("y")]
    public double Y { get; set; }

    [JsonPropertyName("z")]
    public double Z { get; set; }

    [JsonPropertyName("rx")]
    public double Rx { get; set; }

    [JsonPropertyName("ry")]
    public double Ry { get; set; }

    [JsonPropertyName("rz")]
    public double Rz { get; set; }
}

public class SetWorkpieceMountingResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("x")]
    public double X { get; set; }

    [JsonPropertyName("y")]
    public double Y { get; set; }

    [JsonPropertyName("z")]
    public double Z { get; set; }

    [JsonPropertyName("rx")]
    public double Rx { get; set; }

    [JsonPropertyName("ry")]
    public double Ry { get; set; }

    [JsonPropertyName("rz")]
    public double Rz { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

// ═══════════════════════════════════════════════════════════════
// Coordinate Transform Payloads (World ↔ Workpiece)
// ═══════════════════════════════════════════════════════════════

public class TransformPointRequest
{
    [JsonPropertyName("tcp")]
    public List<double> Tcp { get; set; } = new();

    [JsonPropertyName("e1_deg")]
    public double E1Deg { get; set; }

    [JsonPropertyName("e2_deg")]
    public double E2Deg { get; set; }
}

public class TransformPointResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("tcp")]
    public List<double> Tcp { get; set; } = new();

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

public class WorkpieceTransformResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("matrix")]
    public List<double> Matrix { get; set; } = new(); // 16 doubles (4x4 row-major WPF)

    [JsonPropertyName("error")]
    public string? Error { get; set; }
}

// ============================================================================
// External Axis Management (ABB-style Mechanical Unit)
// ============================================================================

public class ExternalAxisDefInfo
{
    [JsonPropertyName("global_index")]
    public int GlobalIndex { get; set; }

    [JsonPropertyName("name")]
    public string Name { get; set; } = "";

    [JsonPropertyName("type")]
    public string Type { get; set; } = "rotary";

    [JsonPropertyName("min_limit")]
    public double MinLimit { get; set; }

    [JsonPropertyName("max_limit")]
    public double MaxLimit { get; set; }

    [JsonPropertyName("max_velocity")]
    public double MaxVelocity { get; set; }

    [JsonPropertyName("max_accel")]
    public double MaxAccel { get; set; }
}

public class ExternalUnitInfo
{
    [JsonPropertyName("id")]
    public string Id { get; set; } = "";

    [JsonPropertyName("display_name")]
    public string DisplayName { get; set; } = "";

    [JsonPropertyName("unit_type")]
    public string UnitType { get; set; } = "";

    [JsonPropertyName("num_axes")]
    public int NumAxes { get; set; }

    [JsonPropertyName("active")]
    public bool Active { get; set; }

    [JsonPropertyName("axes")]
    public List<ExternalAxisDefInfo> Axes { get; set; } = new();
}

public class ExternalUnitsResponse
{
    [JsonPropertyName("units")]
    public List<ExternalUnitInfo> Units { get; set; } = new();
}

public class UnitActionResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("unit_id")]
    public string UnitId { get; set; } = "";

    [JsonPropertyName("message")]
    public string Message { get; set; } = "";
}

/// <summary>
/// Lightweight unit status info embedded in STATUS payload (published every frame).
/// Matches C++ publishStatus() output: {id, type, active, axis_indices}.
/// </summary>
public class ExternalUnitStatusInfo
{
    [JsonPropertyName("id")]
    public string Id { get; set; } = "";

    [JsonPropertyName("type")]
    public string Type { get; set; } = "";

    [JsonPropertyName("active")]
    public bool Active { get; set; }

    [JsonPropertyName("axis_indices")]
    public List<int> AxisIndices { get; set; } = new();

    [JsonPropertyName("axis_values")]
    public List<double> AxisValues { get; set; } = new();
}

// ============================================================================
// GET_EXTERNAL_UNIT_DETAIL response
// ============================================================================

public class InstallationPosition
{
    [JsonPropertyName("x")]
    public double X { get; set; }

    [JsonPropertyName("y")]
    public double Y { get; set; }

    [JsonPropertyName("z")]
    public double Z { get; set; }
}

public class InstallationRotation
{
    [JsonPropertyName("rx")]
    public double Rx { get; set; }

    [JsonPropertyName("ry")]
    public double Ry { get; set; }

    [JsonPropertyName("rz")]
    public double Rz { get; set; }
}

public class InstallationInfo
{
    [JsonPropertyName("position")]
    public InstallationPosition Position { get; set; } = new();

    [JsonPropertyName("rotation")]
    public InstallationRotation Rotation { get; set; } = new();
}

public class ExternalUnitDetailResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("error")]
    public string? Error { get; set; }

    [JsonPropertyName("id")]
    public string Id { get; set; } = "";

    [JsonPropertyName("display_name")]
    public string DisplayName { get; set; } = "";

    [JsonPropertyName("unit_type")]
    public string UnitType { get; set; } = "";

    [JsonPropertyName("num_axes")]
    public int NumAxes { get; set; }

    [JsonPropertyName("active")]
    public bool Active { get; set; }

    [JsonPropertyName("axes")]
    public List<ExternalAxisDefInfo> Axes { get; set; } = new();

    [JsonPropertyName("installation")]
    public InstallationInfo? Installation { get; set; }
}

// ============================================================================
// CONFIGURE_EXTERNAL_UNIT request / response
// ============================================================================

public class ConfigureUnitRequest
{
    [JsonPropertyName("unit_id")]
    public string UnitId { get; set; } = "";

    [JsonPropertyName("installation")]
    public InstallationInfo? Installation { get; set; }
}

public class ConfigureUnitResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("unit_id")]
    public string UnitId { get; set; } = "";

    [JsonPropertyName("message")]
    public string Message { get; set; } = "";
}

// ============================================================================
// ADD_EXTERNAL_UNIT / REMOVE_EXTERNAL_UNIT
// ============================================================================

public class AddUnitRequest
{
    [JsonPropertyName("yaml_path")]
    public string YamlPath { get; set; } = "";
}

public class AddUnitResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("unit_id")]
    public string UnitId { get; set; } = "";

    [JsonPropertyName("message")]
    public string Message { get; set; } = "";
}

public class RemoveUnitRequest
{
    [JsonPropertyName("unit_id")]
    public string UnitId { get; set; } = "";

    [JsonPropertyName("delete_files")]
    public bool DeleteFiles { get; set; }
}

public class RemoveUnitResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("unit_id")]
    public string UnitId { get; set; } = "";

    [JsonPropertyName("message")]
    public string Message { get; set; } = "";
}
