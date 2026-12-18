using System.Diagnostics;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.Tests;

internal sealed class FakeHmiTransport : IHmiIpcTransport
{
    public Func<long> NowFunc { get; set; } = () => 100;
    public bool Connected { get; set; }
    public bool Configured { get; set; } = true;
    public bool IsHomed { get; set; } = true;
    public string RunnerState { get; set; } = "IDLE";
    public string OperationMode { get; set; } = "MANUAL_T1";
    public string JobState { get; set; } = "EMPTY";
    public double SpeedOverride { get; set; } = 1.0;
    public bool EstopActive { get; set; }
    public bool DriveFaultActive { get; set; }
    public int ViolationCode { get; set; }
    public bool FailAckOnce { get; set; }
    public bool FailIoState { get; set; }
    public bool FailIoAfterAckOnce { get; set; }
    public bool FailKeepaliveOnce { get; set; }
    public bool EnableWeldState { get; set; }
    public bool EnableScanState { get; set; }
    public bool EnableExtAxes { get; set; }
    public bool ExtFirstPrismatic { get; set; }
    public bool EnableSeamTrack { get; set; }
    public bool EnableWorkcell6d { get; set; }
    public bool CorruptWorkcell6d { get; set; }
    public bool WorkcellHandEyeCorrupt { get; set; }
    public bool WorkcellHandEyeCalib { get; set; }
    public bool WorkcellPercOnline { get; set; } = true;
    public bool WorkcellHasPoseProposal { get; set; }
    public string WorkcellPoseStatus { get; set; } = "none";
    public bool WorkcellDpArmed { get; set; }
    public bool EnableMultiSeamZone { get; set; }
    public bool CorruptMultiSeamZone { get; set; }
    public bool ZoneCorruptFlag { get; set; }
    public int CartZoneCount { get; set; }
    public string LastZoneVerdictStr { get; set; } = "CLEAR";
    public bool ExtRoot4PinCalib { get; set; }
    public bool HasCadProposalFlag { get; set; }
    public string CadReviewStatusStr { get; set; } = "none";
    public int AcceptedCadSeams { get; set; }
    public bool MultiSeamArmedFlag { get; set; }
    public bool EnableWave7Cell { get; set; }
    public bool CorruptWave7Cell { get; set; }
    public bool PayloadStagedFlag { get; set; }
    public bool PayloadCorruptFlag { get; set; }
    public bool PayloadVerifiedFlag { get; set; } = true;
    public bool PayloadGateOkFlag { get; set; } = true;
    public string PayloadStatusStr { get; set; } = "NOT_FOUND";
    public double PayloadMassKgVal { get; set; }
    public double PayloadVelScaleVal { get; set; } = 1.0;
    public double PayloadAccScaleVal { get; set; } = 1.0;
    public bool UserSafClosedFlag { get; set; } = true;
    public bool AutExtEnabledFlag { get; set; }
    public string AutExtFaultCodeStr { get; set; } = "SHIPPING_1025_MOVE_ENABLE_BLOCKED";
    public bool HasGrooveProposalFlag { get; set; }
    public string GrooveReviewStatusStr { get; set; } = "none";
    public int GroovePassCountVal { get; set; }
    public bool SplineArmedFlag { get; set; }
    public bool CanRetraceFlag { get; set; }
    public bool BackwardAckedFlag { get; set; }
    public bool OverlapReadyFlag { get; set; }
    public string LastBundleSha256Str { get; set; } = "";
    public bool AllowSeamOffset { get; set; } = true;
    public bool CorruptSeamTrack { get; set; }
    public bool SeamEnabled { get; set; }
    public string SeamTrackingStateStr { get; set; } = "OFF";
    public string ActiveIkSolverStr { get; set; } = "NUMERICAL";
    public string ActiveWristTypeStr { get; set; } = "offset";
    public int ExtAxisCount { get; set; }
    public bool CorruptExtAxes { get; set; }
    public bool PosCalibVerified { get; set; }
    public bool PosCalibCorruptFlag { get; set; }
    public string PosCalibStateOverride { get; set; } = "";
    public bool FailRtcpPlanOnce { get; set; }
    public double ExtE1Rad { get; set; }
    public double ExtE2Rad { get; set; }
    public bool WeldFaultLatched { get; set; }
    public bool WeldArcOnFlag { get; set; }
    public bool FailPlanContOnce { get; set; }
    public string ActiveWeavePattern { get; set; } = "NONE";
    public double ActiveFigure8Ratio { get; set; } = 0.5;
    public double Joint0Rad { get; set; } = Math.PI / 2;
    public List<(string Type, JsonObject Payload)> Sent { get; } = new();
    public Queue<IpcEnvelopeDto> PubQueue { get; } = new();

    public bool IsConnected => Connected;
    public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => Connected = true;
    public void Disconnect() => Connected = false;
    public void Dispose() => Connected = false;

    public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
    {
        if (!Connected || PubQueue.Count == 0) { envelope = null; return false; }
        envelope = PubQueue.Dequeue(); return true;
    }

    public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
    {
        if (!Connected) throw new InvalidOperationException("Disconnected");
        var pl = payload is null ? new JsonObject() : (JsonObject)payload.DeepClone();
        Sent.Add((type, pl));
        long ts = NowFunc();
        if (type == "GET_STATUS")
            return new IpcEnvelopeDto("ipc/1.0", "STATUS", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["is_homed"] = IsHomed, ["speed_override"] = SpeedOverride,
                ["runner_state"] = RunnerState, ["operation_mode"] = OperationMode, ["job_state"] = JobState,
                ["job_id"] = "j1", ["current_segment"] = 0, ["total_segments"] = 0, ["recorded_waypoints"] = 0, ["last_violation_code"] = ViolationCode
            });
        if (type == "GET_IO_STATE")
        {
            if (!Configured || FailIoState)
                return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "NOT_READY", ["detail"] = "no_io" });
            return new IpcEnvelopeDto("ipc/1.0", "IO_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["is_homed"] = IsHomed, ["estop_active"] = EstopActive,
                ["drive_fault_active"] = DriveFaultActive, ["drive_running"] = RunnerState == "JOGGING",
                ["last_feedback_seq"] = 101UL, ["safety_verdict"] = (EstopActive || DriveFaultActive) ? 2 : 0, ["violation_code"] = ViolationCode
            });
        }
        if (type == "GET_JOINT_POSITIONS")
            return new IpcEnvelopeDto("ipc/1.0", "JOINT_POSITIONS", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["q_rad"] = new JsonArray(Joint0Rad, 0, 0, 0, 0, 0), ["qd_rad_s"] = new JsonArray(0, 0, 0, 0, 0, 0),
                ["tcp_id"] = "welding_torch", ["frame_id"] = "base", ["tcp_xyz_mm"] = new JsonArray(400.0, 10.0, 500.0), ["tcp_rpy_rad"] = new JsonArray(0, Math.PI / 2, 0)
            });
        if (type == "GET_ROBOT_CATALOG")
            return new IpcEnvelopeDto("ipc/1.0", "ROBOT_CATALOG", correlationId, ts, new JsonObject
            { ["ok"] = true, ["active_model_id"] = Configured ? "m1" : "", ["models"] = new JsonArray(new JsonObject { ["model_id"] = "m1", ["robot_name"] = "R6", ["num_joints"] = 6 }) });
        if (type == "GET_TOOL_LIST")
            return new IpcEnvelopeDto("ipc/1.0", "TOOL_LIST", correlationId, ts, new JsonObject
            { ["ok"] = true, ["active_tcp_id"] = "welding_torch", ["tools"] = new JsonArray(new JsonObject { ["tcp_id"] = "welding_torch", ["frame_id"] = "base", ["description"] = "d", ["tcp_xyz_mm"] = new JsonArray(0, 0, 150), ["tcp_rpy_rad"] = new JsonArray(0, 0, Math.PI / 2), ["is_active"] = true, ["compatible_with_active_robot"] = true }) });
        if (type == "SELECT_ROBOT_MODEL") { Configured = true; RunnerState = "IDLE"; return new IpcEnvelopeDto("ipc/1.0", "SELECT_ROBOT_MODEL_ACK", correlationId, ts, new JsonObject { ["ok"] = true }); }
        if (type is "JOG_JOINT" or "JOG_CARTESIAN")
        {
            if (OperationMode != "MANUAL_T1" || RunnerState != "IDLE" || EstopActive || DriveFaultActive)
                return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "MODE_FORBIDDEN" });
            RunnerState = "JOGGING";
            return new IpcEnvelopeDto("ipc/1.0", type + "_ACK", correlationId, ts, new JsonObject { ["ok"] = true });
        }
        if (type == "JOG_KEEPALIVE")
        {
            if (FailKeepaliveOnce) { FailKeepaliveOnce = false; return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "FAULT_LATCHED" }); }
            return new IpcEnvelopeDto("ipc/1.0", "JOG_KEEPALIVE_ACK", correlationId, ts, new JsonObject { ["ok"] = true });
        }
        if (type == "JOG_STOP") { if (RunnerState is "JOGGING" or "TRAJECTORY_ACTIVE") RunnerState = "IDLE"; return new IpcEnvelopeDto("ipc/1.0", "JOG_STOP_ACK", correlationId, ts, new JsonObject { ["ok"] = true, ["runner_state"] = RunnerState }); }
        if (type == "SET_OPERATION_MODE") { OperationMode = pl["mode"]!.GetValue<string>(); return new IpcEnvelopeDto("ipc/1.0", "OPERATION_MODE_CHANGED", correlationId, ts, new JsonObject { ["ok"] = true, ["operation_mode"] = OperationMode }); }
        if (type == "SET_SPEED_OVERRIDE") { SpeedOverride = pl["override_pct"]!.GetValue<double>(); return new IpcEnvelopeDto("ipc/1.0", "SPEED_OVERRIDE_ACK", correlationId, ts, new JsonObject { ["ok"] = true, ["override_pct"] = SpeedOverride }); }
        if (type == "ACKNOWLEDGE_SAFETY_FAULT")
        {
            if (FailAckOnce || EstopActive || DriveFaultActive || RunnerState != "FAULT_LATCHED" || pl["operator_confirmed"]?.GetValue<bool>() != true)
            { FailAckOnce = false; return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "FAULT_LATCHED" }); }
            RunnerState = "IDLE"; ViolationCode = 0;
            if (FailIoAfterAckOnce) { FailIoAfterAckOnce = false; FailIoState = true; }
            return new IpcEnvelopeDto("ipc/1.0", "FAULT_ACKNOWLEDGED", correlationId, ts, new JsonObject { ["ok"] = true, ["runner_state"] = "IDLE", ["job_state"] = "EMPTY", ["is_homed"] = IsHomed });
        }
        if (type == "GET_WELD_STATE" && EnableWeldState)
            return new IpcEnvelopeDto("ipc/1.0", "WELD_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["recipe_configured"] = true, ["recipe_id"] = "r1",
                ["weld_state"] = WeldFaultLatched ? "FAULT_LATCHED" : "IDLE", ["fault_code"] = WeldFaultLatched ? "ARC_LOSS" : "NONE", ["weave_pattern"] = ActiveWeavePattern,
                ["weave_amplitude_mm"] = ActiveWeavePattern == "NONE" ? 0.0 : 1.0, ["weave_wavelength_mm"] = 14.0,
                ["weave_figure8_ratio"] = ActiveFigure8Ratio, ["arc_cmd"] = WeldArcOnFlag, ["arc_on"] = WeldArcOnFlag,
                ["gas_valve_cmd"] = false, ["gas_pressure_ok"] = true, ["power_source_fault"] = false, ["dry_run"] = false,
                ["has_weld_job"] = !FailPlanContOnce, ["job_id"] = "j1", ["provenance_hash"] = "cont_j1",
                ["requested"] = new JsonObject { ["wire_feed_mm_min"] = 0.0, ["voltage_v"] = 0.0, ["current_a"] = 0.0, ["travel_speed_mm_s"] = 0.0 },
                ["measured"] = new JsonObject { ["wire_feed_mm_min"] = 0.0, ["voltage_v"] = 0.0, ["current_a"] = 0.0 }
            });
        if (type == "WEAVE_CONFIG" && EnableWeldState)
        {
            ActiveWeavePattern = pl["pattern"]!.GetValue<string>();
            ActiveFigure8Ratio = pl["figure8_ratio"]?.GetValue<double>() ?? 0.5;
            return new IpcEnvelopeDto("ipc/1.0", "WEAVE_ACK", correlationId, ts, new JsonObject { ["ok"] = true, ["pattern"] = ActiveWeavePattern, ["figure8_ratio"] = ActiveFigure8Ratio });
        }
        if (type == "PLAN_CONTINUOUS_WELD_JOB" && EnableWeldState)
        {
            if (FailPlanContOnce) { FailPlanContOnce = false; return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "PREFLIGHT_FAILED", ["detail"] = "collision:OBB_COLLISION:c1" }); }
            JobState = "PREFLIGHT_OK";
            return new IpcEnvelopeDto("ipc/1.0", "CONTINUOUS_WELD_JOB_PLANNED", correlationId, ts, new JsonObject { ["ok"] = true, ["job_id"] = pl["job_id"]?.DeepClone(), ["total_segments"] = 4, ["weld_segments"] = 1 });
        }
        if (type == "GET_SCAN_STATE" && EnableScanState)
            return new IpcEnvelopeDto("ipc/1.0", "SCAN_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["perception_configured"] = true, ["perception_online"] = true,
                ["has_proposal"] = true, ["review_status"] = "proposal", ["proposal_id"] = "p_scan_1", ["workpiece_frame_id"] = "wp1",
                ["confidence"] = 0.95, ["rms_residual_mm"] = 0.08, ["scene_revision"] = 1UL,
                ["seam_points_wp_mm"] = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(15.0, 0.0, 0.0)),
                ["last_collision_verdict"] = "CLEAR", ["last_colliding_id"] = ""
            });
        if (type == "SCAN_START" && EnableScanState)
            return new IpcEnvelopeDto("ipc/1.0", "SCAN_COMPLETED", correlationId, ts, new JsonObject { ["ok"] = true, ["proposal_id"] = "p_scan_1" });
        if (type == "GET_EXTERNAL_AXES" && EnableExtAxes)
        {
            if (CorruptExtAxes) return new IpcEnvelopeDto("ipc/1.0", "EXTERNAL_AXES_STATE", correlationId, ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["ext_axis_count"] = -1 });
            var axes = new JsonArray();
            for (int k = 0; k < ExtAxisCount; k++)
            {
                double qr = k == 0 ? ExtE1Rad : ExtE2Rad;
                if (ExtFirstPrismatic && k == 0)
                    axes.Add(new JsonObject { ["index"] = 6, ["name"] = "track_x", ["type"] = "prismatic", ["q_rad"] = qr, ["q_mm"] = HmiUnits.MetersToMm(qr), ["qd_rad_s"] = 0.12, ["q_min_rad"] = -0.5, ["q_max_rad"] = 2.5 });
                else
                    axes.Add(new JsonObject { ["index"] = 6 + k, ["name"] = $"E{k + 1}", ["type"] = "rotary", ["q_rad"] = qr, ["q_deg"] = HmiUnits.RadToDeg(qr), ["qd_rad_s"] = 0.0, ["q_min_rad"] = -3.0, ["q_max_rad"] = 3.0 });
            }
            string cst = PosCalibStateOverride.Length > 0 ? PosCalibStateOverride : (PosCalibVerified ? "COMPLETED" : "IDLE");
            return new IpcEnvelopeDto("ipc/1.0", "EXTERNAL_AXES_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["ext_axis_count"] = Configured ? ExtAxisCount : 0, ["axes"] = axes,
                ["calib_phase"] = PosCalibVerified ? "VERIFICATION" : "IDLE", ["calib_state"] = cst,
                ["calib_corrupt"] = PosCalibCorruptFlag, ["points_recorded"] = PosCalibVerified ? 3 : 0, ["points_required"] = PosCalibVerified ? 3 : 0,
                ["base_calibrated"] = PosCalibVerified, ["workpiece_calibrated"] = PosCalibVerified, ["verified"] = PosCalibVerified,
                ["max_verify_deviation_mm"] = PosCalibVerified ? 0.012 : 0.0, ["calib_revision"] = PosCalibVerified ? 3UL : 0UL,
                ["rtcp_job_state"] = JobState == "PREFLIGHT_OK" ? "PREFLIGHT_OK" : "EMPTY", ["rtcp_job_id"] = "rtcp_1",
                ["max_gravity_residual_deg"] = 0.15, ["last_collision_verdict"] = "CLEAR", ["last_colliding_id"] = ""
            });
        }
        if (type == "SET_POSITIONER_ANGLE" && EnableExtAxes)
        {
            ExtE1Rad = pl["e1_rad"]!.GetValue<double>(); ExtE2Rad = pl["e2_rad"]!.GetValue<double>();
            return new IpcEnvelopeDto("ipc/1.0", "POSITIONER_ANGLE_SET", correlationId, ts, new JsonObject { ["ok"] = true, ["e1_rad"] = ExtE1Rad, ["e2_rad"] = ExtE2Rad });
        }
        if (type == "START_POSITIONER_CALIB" && EnableExtAxes)
            return new IpcEnvelopeDto("ipc/1.0", "POSITIONER_CALIB_STARTED", correlationId, ts, new JsonObject { ["ok"] = true, ["phase"] = pl["phase"]?.DeepClone() });
        if (type == "RECORD_POSITIONER_POINT" && EnableExtAxes)
            return new IpcEnvelopeDto("ipc/1.0", "POSITIONER_POINT_RECORDED", correlationId, ts, new JsonObject { ["ok"] = true });
        if (type == "FINISH_POSITIONER_CALIB" && EnableExtAxes)
        { PosCalibVerified = true; return new IpcEnvelopeDto("ipc/1.0", "POSITIONER_CALIB_FINISHED", correlationId, ts, new JsonObject { ["ok"] = true, ["verified"] = true }); }
        if (type == "PLAN_RTCP_WELD_JOB" && EnableExtAxes)
        {
            if (FailRtcpPlanOnce) { FailRtcpPlanOnce = false; return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "PREFLIGHT_FAILED", ["detail"] = "collision:OBB_COLLISION:pos_clamp" }); }
            JobState = "PREFLIGHT_OK";
            return new IpcEnvelopeDto("ipc/1.0", "RTCP_WELD_JOB_PLANNED", correlationId, ts, new JsonObject { ["ok"] = true, ["job_id"] = pl["job_id"]?.DeepClone() });
        }
        if (type == "GET_SEAM_TRACKING_STATE" && EnableSeamTrack)
        {
            if (CorruptSeamTrack) return new IpcEnvelopeDto("ipc/1.0", "SEAM_TRACKING_STATE", correlationId, ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["tracking_state"] = "BOGUS" });
            return new IpcEnvelopeDto("ipc/1.0", "SEAM_TRACKING_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["allow_seam_offset"] = Configured && AllowSeamOffset, ["enabled"] = SeamEnabled,
                ["require_arc_on"] = true, ["tracking_state"] = SeamTrackingStateStr, ["active_ik_solver"] = Configured ? ActiveIkSolverStr : "UNCONFIGURED",
                ["active_wrist_type"] = Configured ? ActiveWristTypeStr : "none", ["joint_preset"] = "v_groove", ["perception_online"] = true,
                ["lateral_offset_mm"] = 1.4, ["height_offset_mm"] = -0.8, ["applied_offset_base_mm"] = new JsonArray(0.0, 1.3, -0.7),
                ["clamped_envelope"] = false, ["clamped_20pct"] = false, ["confidence"] = 0.94, ["lost_frames"] = 0
            });
        }
        if (type == "CONFIGURE_SEAM_TRACKING" && EnableSeamTrack)
        {
            bool en = pl["enabled"]!.GetValue<bool>();
            if (en && (!AllowSeamOffset || OperationMode != "AUTO" || RunnerState != "IDLE"))
                return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "MODE_FORBIDDEN" });
            SeamEnabled = en; SeamTrackingStateStr = en ? "ARMED" : "OFF";
            return new IpcEnvelopeDto("ipc/1.0", "SEAM_TRACKING_CONFIG_ACK", correlationId, ts, new JsonObject { ["ok"] = true, ["enabled"] = en, ["tracking_state"] = SeamTrackingStateStr });
        }
        if (type == "RESET_SEAM_TRACKING" && EnableSeamTrack)
        { SeamEnabled = false; SeamTrackingStateStr = "OFF"; return new IpcEnvelopeDto("ipc/1.0", "SEAM_TRACKING_RESET_ACK", correlationId, ts, new JsonObject { ["ok"] = true }); }
        if (type == "GET_WORKCELL_6D_STATE" && EnableWorkcell6d)
        {
            if (CorruptWorkcell6d) return new IpcEnvelopeDto("ipc/1.0", "WORKCELL_6D_STATE", correlationId, ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["pose_review_status"] = "BOGUS" });
            JsonArray Id16() => new(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
            return new IpcEnvelopeDto("ipc/1.0", "WORKCELL_6D_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["perception_configured"] = true, ["perception_online"] = WorkcellPercOnline,
                ["sensor_id"] = "laser_he_01", ["hand_eye_calibrated"] = WorkcellHandEyeCalib && !WorkcellHandEyeCorrupt,
                ["hand_eye_corrupt"] = WorkcellHandEyeCorrupt, ["hand_eye_synced"] = WorkcellHandEyeCalib && !WorkcellHandEyeCorrupt && WorkcellPercOnline,
                ["hand_eye_revision"] = WorkcellHandEyeCalib ? 1UL : 0UL, ["hand_eye_rms_mm"] = 0.08, ["hand_eye_rot_deg"] = 0.03,
                ["T_flange_sensor"] = Id16(), ["last_abc_valid"] = true, ["last_abc_tcp_id"] = "torch_abc", ["last_abc_rpy_rad"] = new JsonArray(0.0, 0.1, 0.2),
                ["last_base4_valid"] = true, ["last_base4_frame_id"] = "wp_6d", ["last_base4_rms_mm"] = 0.02,
                ["has_pose_proposal"] = WorkcellHasPoseProposal, ["pose_review_status"] = WorkcellPoseStatus,
                ["pose_proposal_id"] = WorkcellHasPoseProposal || WorkcellPoseStatus == "accepted" ? "prop_6d_1" : "",
                ["workpiece_frame_id"] = WorkcellHasPoseProposal || WorkcellPoseStatus == "accepted" ? "wp_6d" : "",
                ["pose_rms_mm"] = 0.09, ["pose_inlier_ratio"] = 0.85, ["pose_confidence"] = 0.94, ["T_base_workpiece"] = Id16(),
                ["dp_armed"] = WorkcellDpArmed, ["last_dp_cost"] = 1.25, ["last_dp_max_gravity_deg"] = 0.42,
                ["last_dp_min_sigma"] = 0.085, ["last_dp_used_numerical_ik"] = false, ["last_collision_verdict"] = "CLEAR", ["last_colliding_id"] = ""
            });
        }
        if (type is "CALIBRATE_TCP_ORIENTATION_ABC" or "CALIBRATE_BASE_INDIRECT_4PT" or "CALIBRATE_HAND_EYE" && EnableWorkcell6d)
        {
            if (OperationMode != "MANUAL_T1" || RunnerState != "IDLE") return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "MODE_FORBIDDEN" });
            if (type == "CALIBRATE_HAND_EYE") WorkcellHandEyeCalib = true;
            string ack = type == "CALIBRATE_TCP_ORIENTATION_ABC" ? "TCP_ORIENTATION_ABC_CALIBRATED" : (type == "CALIBRATE_BASE_INDIRECT_4PT" ? "BASE_INDIRECT_CALIBRATED" : "HAND_EYE_CALIBRATED");
            return new IpcEnvelopeDto("ipc/1.0", ack, correlationId, ts, new JsonObject { ["ok"] = true });
        }
        if (type == "LOCATE_WORKPIECE_6D" && EnableWorkcell6d)
        { WorkcellHasPoseProposal = true; WorkcellPoseStatus = "proposal"; return new IpcEnvelopeDto("ipc/1.0", "WORKPIECE_POSE_PROPOSAL_READY", correlationId, ts, new JsonObject { ["ok"] = true, ["proposal_id"] = "prop_6d_1" }); }
        if (type == "REVIEW_WORKPIECE_POSE" && EnableWorkcell6d)
        {
            string dec = pl["decision"]!.GetValue<string>(); WorkcellHasPoseProposal = false; WorkcellPoseStatus = dec == "accept" ? "accepted" : "rejected";
            if (dec == "accept") JobState = "PREFLIGHT_OK";
            return new IpcEnvelopeDto("ipc/1.0", "WORKPIECE_POSE_REVIEWED", correlationId, ts, new JsonObject { ["ok"] = true, ["decision"] = dec, ["review_status"] = WorkcellPoseStatus });
        }
        if (type == "OPTIMIZE_RTCP_WELD_JOB" && EnableWorkcell6d)
        { WorkcellDpArmed = true; JobState = "PREFLIGHT_OK"; return new IpcEnvelopeDto("ipc/1.0", "DP_RTCP_WELD_JOB_OPTIMIZED", correlationId, ts, new JsonObject { ["ok"] = true, ["job_id"] = pl["job_id"]?.DeepClone() }); }
        if (type == "GET_MULTISEAM_CAD_ZONE_STATE" && EnableMultiSeamZone)
        {
            if (CorruptMultiSeamZone) return new IpcEnvelopeDto("ipc/1.0", "MULTISEAM_CAD_ZONE_STATE", correlationId, ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["cad_review_status"] = "BOGUS" });
            return new IpcEnvelopeDto("ipc/1.0", "MULTISEAM_CAD_ZONE_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["perception_configured"] = true, ["perception_online"] = WorkcellPercOnline,
                ["zone_revision"] = CartZoneCount > 0 ? 1UL : 0UL, ["zone_corrupt"] = ZoneCorruptFlag,
                ["cartesian_zone_count"] = ZoneCorruptFlag ? 0 : CartZoneCount, ["axis_zone_count"] = 0,
                ["last_zone_verdict"] = LastZoneVerdictStr, ["last_violated_zone_id"] = LastZoneVerdictStr == "CLEAR" ? 0 : 3,
                ["ext_root_4pin_calibrated"] = ExtRoot4PinCalib, ["ext_root_rms_mm"] = 0.004, ["ext_root_max_err_mm"] = 0.009,
                ["ext_root_pin_faceplate_mm"] = new JsonArray(110.0, -45.0, 35.0),
                ["T_base_posroot"] = new JsonArray(1.0, 0.0, 0.0, -972.5, 0.0, 1.0, 0.0, 14.0, 0.0, 0.0, 1.0, 845.0, 0.0, 0.0, 0.0, 1.0),
                ["has_cad_proposal"] = HasCadProposalFlag, ["cad_review_status"] = CadReviewStatusStr,
                ["cad_proposal_id"] = HasCadProposalFlag || CadReviewStatusStr == "accepted" ? "cad_p1" : "",
                ["cad_assembly_id"] = HasCadProposalFlag || CadReviewStatusStr == "accepted" ? "gusset_box" : "",
                ["cad_workpiece_frame_id"] = HasCadProposalFlag || CadReviewStatusStr == "accepted" ? "wp_cad" : "",
                ["cad_total_candidates"] = HasCadProposalFlag ? 3 : AcceptedCadSeams, ["cad_accessible_count"] = HasCadProposalFlag ? 2 : AcceptedCadSeams,
                ["cad_occluded_count"] = HasCadProposalFlag ? 1 : 0, ["accepted_seam_count"] = AcceptedCadSeams,
                ["multiseam_armed"] = MultiSeamArmedFlag, ["multiseam_job_id"] = MultiSeamArmedFlag ? "ms_1" : "",
                ["multiseam_window_count"] = MultiSeamArmedFlag ? 2 : 0, ["multiseam_air_travel_mm"] = 68.5, ["multiseam_max_gravity_deg"] = 0.35,
                ["last_jog_locked_err_mm"] = 0.008, ["last_jog_max_tcp_mm_s"] = 42.0
            });
        }
        if (type == "CONFIGURE_WORKSPACE_ZONES" && EnableMultiSeamZone)
        { CartZoneCount = (pl["cartesian_zones"] as JsonArray)?.Count ?? 0; LastZoneVerdictStr = "CLEAR"; return new IpcEnvelopeDto("ipc/1.0", "WORKSPACE_ZONES_CONFIGURED", correlationId, ts, new JsonObject { ["ok"] = true, ["revision"] = 1UL }); }
        if (type == "CALIBRATE_EXTERNAL_ROOT_4PIN" && EnableMultiSeamZone)
        { ExtRoot4PinCalib = true; return new IpcEnvelopeDto("ipc/1.0", "EXTERNAL_ROOT_4PIN_CALIBRATED", correlationId, ts, new JsonObject { ["ok"] = true, ["rms_error_mm"] = 0.004 }); }
        if (type == "EXTRACT_CAD_WELD_SEAMS" && EnableMultiSeamZone)
        {
            HasCadProposalFlag = true; CadReviewStatusStr = "proposal";
            var seams = new JsonArray(
                new JsonObject { ["seam_id"] = "seam_a", ["joint_kind"] = "FILLET", ["is_accessible"] = true, ["length_mm"] = 32.0, ["surface_normal_wp"] = new JsonArray(0.0, -0.7, 0.7) },
                new JsonObject { ["seam_id"] = "seam_b", ["joint_kind"] = "BUTT", ["is_accessible"] = true, ["length_mm"] = 28.0, ["surface_normal_wp"] = new JsonArray(0.0, 0.0, 1.0) },
                new JsonObject { ["seam_id"] = "seam_occ", ["joint_kind"] = "FILLET", ["is_accessible"] = false, ["length_mm"] = 24.0, ["surface_normal_wp"] = new JsonArray(0.0, 0.7, 0.7) });
            return new IpcEnvelopeDto("ipc/1.0", "CAD_SEAM_PROPOSALS_READY", correlationId, ts, new JsonObject { ["ok"] = true, ["proposal_id"] = "cad_p1", ["seams"] = seams });
        }
        if (type == "REVIEW_CAD_SEAM_PROPOSALS" && EnableMultiSeamZone)
        {
            if (pl["selected_seam_ids"] is JsonArray sa && sa.Any(x => x?.GetValue<string>() == "seam_occ"))
                return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "PREFLIGHT_FAILED", ["detail"] = "selected_seam_missing_or_occluded" });
            string dec = pl["decision"]!.GetValue<string>(); HasCadProposalFlag = false; CadReviewStatusStr = dec == "accept" ? "accepted" : "rejected";
            AcceptedCadSeams = dec == "accept" ? 2 : 0;
            return new IpcEnvelopeDto("ipc/1.0", "CAD_SEAM_PROPOSALS_REVIEWED", correlationId, ts, new JsonObject { ["ok"] = true, ["decision"] = dec, ["review_status"] = CadReviewStatusStr, ["accepted_seam_count"] = AcceptedCadSeams });
        }
        if (type == "PLAN_MULTISEAM_WELD_JOB" && EnableMultiSeamZone)
        { MultiSeamArmedFlag = true; JobState = "PREFLIGHT_OK"; return new IpcEnvelopeDto("ipc/1.0", "MULTISEAM_WELD_JOB_PLANNED", correlationId, ts, new JsonObject { ["ok"] = true, ["job_id"] = pl["job_id"]?.DeepClone() }); }
        if (type == "JOG_RTCP_COORDINATED" && EnableMultiSeamZone)
        { RunnerState = "TRAJECTORY_ACTIVE"; return new IpcEnvelopeDto("ipc/1.0", "RTCP_COORDINATED_JOG_STARTED", correlationId, ts, new JsonObject { ["ok"] = true, ["max_locked_tcp_pos_err_mm"] = 0.008 }); }
        if (type == "GET_WAVE7_CELL_SPLINE_STATE" && EnableWave7Cell)
        {
            if (CorruptWave7Cell) return new IpcEnvelopeDto("ipc/1.0", "WAVE7_CELL_SPLINE_STATE", correlationId, ts, new JsonObject { ["ok"] = true, ["configured"] = true, ["groove_review_status"] = "BOGUS" });
            return new IpcEnvelopeDto("ipc/1.0", "WAVE7_CELL_SPLINE_STATE", correlationId, ts, new JsonObject
            {
                ["ok"] = true, ["configured"] = Configured, ["perception_configured"] = true, ["perception_online"] = WorkcellPercOnline, ["active_tcp_id"] = "welding_torch",
                ["payload_staged"] = PayloadStagedFlag, ["payload_corrupt"] = PayloadCorruptFlag, ["payload_verified"] = PayloadStagedFlag && PayloadVerifiedFlag, ["payload_gate_ok"] = PayloadGateOkFlag && !PayloadCorruptFlag,
                ["payload_status"] = PayloadStatusStr, ["payload_revision"] = PayloadStagedFlag ? 1UL : 0UL, ["payload_mass_kg"] = PayloadMassKgVal, ["payload_velocity_scale"] = PayloadVelScaleVal, ["payload_accel_jerk_scale"] = PayloadAccScaleVal,
                ["user_saf_closed"] = UserSafClosedFlag, ["aut_ext_enabled"] = AutExtEnabledFlag, ["aut_ext_configured"] = AutExtEnabledFlag, ["aut_ext_fault_code"] = AutExtFaultCodeStr,
                ["peri_rdy"] = UserSafClosedFlag && PayloadGateOkFlag, ["stopmess"] = !UserSafClosedFlag || !PayloadGateOkFlag, ["pro_act"] = JobState == "RUNNING", ["pgno_req"] = AutExtEnabledFlag && UserSafClosedFlag, ["decoded_pgno"] = 3, ["selected_job_id"] = AutExtEnabledFlag ? "cyp_1" : "",
                ["has_groove_proposal"] = HasGrooveProposalFlag, ["groove_review_status"] = GrooveReviewStatusStr, ["groove_proposal_id"] = HasGrooveProposalFlag || GrooveReviewStatusStr == "accepted" ? "cg_1" : "",
                ["groove_seam_id"] = HasGrooveProposalFlag || GrooveReviewStatusStr == "accepted" ? "pipe_g1" : "", ["groove_workpiece_frame_id"] = HasGrooveProposalFlag || GrooveReviewStatusStr == "accepted" ? "wp_pipe" : "",
                ["groove_pass_count"] = GroovePassCountVal, ["groove_arc_length_mm"] = 48.5, ["groove_max_root_gap_mm"] = 1.8,
                ["spline_multipass_armed"] = SplineArmedFlag, ["spline_job_id"] = SplineArmedFlag ? "sp_1" : "", ["spline_window_count"] = SplineArmedFlag ? 2 : 0, ["spline_arc_length_mm"] = SplineArmedFlag ? 48.5 : 0.0,
                ["can_retrace_or_restart"] = CanRetraceFlag, ["halted_step"] = CanRetraceFlag ? 120 : 0, ["overlap_step"] = CanRetraceFlag || OverlapReadyFlag ? 105 : 0, ["backward_warning_acked"] = BackwardAckedFlag, ["overlap_ready"] = OverlapReadyFlag, ["last_retrace_mm"] = CanRetraceFlag || OverlapReadyFlag ? 12.0 : 0.0,
                ["last_bundle_id"] = LastBundleSha256Str.Length > 0 ? "diag_1" : "", ["last_bundle_manifest_sha256"] = LastBundleSha256Str
            });
        }
        if (type == "CONFIGURE_TOOL_PAYLOAD" && EnableWave7Cell)
        {
            PayloadMassKgVal = pl["mass_kg"]!.GetValue<double>(); PayloadVerifiedFlag = pl["load_verified"]!.GetValue<bool>();
            if (PayloadMassKgVal > 10.0) { PayloadGateOkFlag = false; PayloadStatusStr = "PAYLOAD_OVERLOAD"; PayloadVelScaleVal = 0.0; PayloadAccScaleVal = 0.0; return new IpcEnvelopeDto("ipc/1.0", "ERROR", correlationId, ts, new JsonObject { ["ok"] = false, ["error_code"] = "PREFLIGHT_FAILED", ["detail"] = "PAYLOAD_OVERLOAD" }); }
            PayloadStagedFlag = true; PayloadGateOkFlag = PayloadVerifiedFlag; PayloadStatusStr = PayloadVerifiedFlag ? "OK" : "UNVERIFIED_LOAD"; PayloadVelScaleVal = PayloadVerifiedFlag ? 0.82 : 0.0; PayloadAccScaleVal = PayloadVerifiedFlag ? 0.70 : 0.0;
            return new IpcEnvelopeDto("ipc/1.0", "TOOL_PAYLOAD_CONFIGURED", correlationId, ts, new JsonObject { ["ok"] = true, ["payload_gate_ok"] = PayloadGateOkFlag, ["velocity_scale"] = PayloadVelScaleVal });
        }
        if (type == "CONFIGURE_AUT_EXT_CELL" && EnableWave7Cell)
        {
            if (pl["user_saf_closed"] is JsonValue uv && uv.TryGetValue(out bool ub)) UserSafClosedFlag = ub;
            if (pl["aut_ext_enabled"] is JsonValue av && av.TryGetValue(out bool ab)) AutExtEnabledFlag = ab;
            int idx = pl["move_enable_input_index"]?.GetValue<int>() ?? 101;
            AutExtFaultCodeStr = idx == 1025 ? "SHIPPING_1025_MOVE_ENABLE_BLOCKED" : (UserSafClosedFlag ? "NONE" : "USER_SAF_OPEN");
            return new IpcEnvelopeDto("ipc/1.0", "AUT_EXT_CELL_CONFIGURED", correlationId, ts, new JsonObject { ["ok"] = true, ["aut_ext_fault_code"] = AutExtFaultCodeStr });
        }
        if (type == "STEP_AUT_EXT_PLC_IO" && EnableWave7Cell)
        {
            if (pl["user_saf_closed"] is JsonValue uv && uv.TryGetValue(out bool ub)) UserSafClosedFlag = ub;
            if (pl["ext_start"]?.GetValue<bool>() == true && UserSafClosedFlag && AutExtEnabledFlag && AutExtFaultCodeStr == "NONE") JobState = "RUNNING";
            return new IpcEnvelopeDto("ipc/1.0", "AUT_EXT_PLC_STEPPED", correlationId, ts, new JsonObject { ["ok"] = true, ["start_triggered"] = JobState == "RUNNING" });
        }
        if (type == "ANALYZE_CURVED_WELD_GROOVE" && EnableWave7Cell)
        { HasGrooveProposalFlag = true; GrooveReviewStatusStr = "proposal"; GroovePassCountVal = 2; return new IpcEnvelopeDto("ipc/1.0", "CURVED_GROOVE_PROPOSAL_READY", correlationId, ts, new JsonObject { ["ok"] = true, ["proposal_id"] = "cg_1", ["pass_count"] = 2 }); }
        if (type == "REVIEW_CURVED_GROOVE_PROPOSAL" && EnableWave7Cell)
        { string dec = pl["decision"]!.GetValue<string>(); HasGrooveProposalFlag = false; GrooveReviewStatusStr = dec == "accept" ? "accepted" : "rejected"; GroovePassCountVal = dec == "accept" ? 2 : 0; return new IpcEnvelopeDto("ipc/1.0", "CURVED_GROOVE_PROPOSAL_REVIEWED", correlationId, ts, new JsonObject { ["ok"] = true, ["decision"] = dec, ["review_status"] = GrooveReviewStatusStr }); }
        if (type == "PLAN_SPLINE_MULTIPASS_WELD_JOB" && EnableWave7Cell)
        { SplineArmedFlag = true; JobState = "PREFLIGHT_OK"; return new IpcEnvelopeDto("ipc/1.0", "SPLINE_MULTIPASS_WELD_JOB_PLANNED", correlationId, ts, new JsonObject { ["ok"] = true, ["job_id"] = pl["job_id"]?.DeepClone(), ["window_count"] = 2 }); }
        if (type == "ACK_BACKWARD_WARNING" && EnableWave7Cell)
        { BackwardAckedFlag = true; return new IpcEnvelopeDto("ipc/1.0", "BACKWARD_WARNING_ACKED", correlationId, ts, new JsonObject { ["ok"] = true, ["backward_warning_acked"] = true }); }
        if (type == "STEP_BACKWARD_ON_PATH" && EnableWave7Cell)
        { BackwardAckedFlag = false; RunnerState = "TRAJECTORY_ACTIVE"; OverlapReadyFlag = false; return new IpcEnvelopeDto("ipc/1.0", "BACKWARD_ON_PATH_STARTED", correlationId, ts, new JsonObject { ["ok"] = true, ["actual_retrace_mm"] = 12.0 }); }
        if (type == "PREPARE_SEAM_OVERLAP_RESTART" && EnableWave7Cell)
        { CanRetraceFlag = false; OverlapReadyFlag = true; SplineArmedFlag = true; JobState = "PREFLIGHT_OK"; return new IpcEnvelopeDto("ipc/1.0", "SEAM_OVERLAP_RESTART_PREPARED", correlationId, ts, new JsonObject { ["ok"] = true }); }
        if (type == "EXPORT_SUPPORT_BUNDLE" && EnableWave7Cell)
        { LastBundleSha256Str = new string('e', 64); return new IpcEnvelopeDto("ipc/1.0", "SUPPORT_BUNDLE_EXPORTED", correlationId, ts, new JsonObject { ["ok"] = true, ["manifest_verified"] = true, ["manifest_sha256"] = LastBundleSha256Str }); }
        return new IpcEnvelopeDto("ipc/1.0", "OK_ACK", correlationId, ts, new JsonObject { ["ok"] = true });
    }
}

public static class PendantSafetyVmTests
{
    private static void Check(bool c, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(c))] string m = "") { if (!c) throw new InvalidOperationException("U9 ASSERT FAILED: " + m); }

    public static void RunAll()
    {
        TestUnitSafetyInterlocksAndTwoStepAck();
        TestPropertyDeadmanKeepaliveInvariants();
        TestFuzzAndTimingBudget();
        TestWave2SixWeaveContinuousWeldAndLaserScanVm();
        TestWave3PositionerCalibAndRtcpWeldVm();
        TestWave4SeamTrackingAndSolverSupervisionVm();
        TestWave5Workcell6dHandEyeAndDpRtcpVm();
        TestWave6CadMultiSeamWorkspaceZonesAndQpJogVm();
        TestWave7CellSplinePayloadAutExtAndBackwardRestartVm();
        TestB20NdofMixedUnitsCodecJogAndSupervisionVm();
        Console.WriteLine("[E3-U9] ALL PENDANT SAFETY VM TESTS PASSED");
    }

    private static void TestB20NdofMixedUnitsCodecJogAndSupervisionVm()
    {
        var jp5 = JsonNode.Parse("{\"ok\":true,\"q_rad\":[0.4,0.2,0.3,0.1,0.2,0],\"qd_rad_s\":[0.1,-0.05,0,0.2,0,0],\"active_joints\":5,\"arm_dof\":5,\"joint_kind_mask11\":7,\"q11\":[0.4,0.2,0.3,0.1,0.2,0,0,0,0,0,0],\"qd11\":[0.1,-0.05,0,0.2,0,0,0,0,0,0,0],\"tcp_id\":\"welding_torch\",\"frame_id\":\"base\",\"tcp_xyz_mm\":[400,200,700],\"tcp_rpy_rad\":[0,0.4,0.2]}")!.AsObject();
        var dto5 = IpcCodec.TryReadJointPositions(jp5);
        Check(dto5 is { ActiveJoints: 5, ArmDof: 5, JointKindMask11: 7 }, "5-DOF PPPRR JointPositionsDto parsed");
        var badMask = (JsonObject)jp5.DeepClone(); badMask["joint_kind_mask11"] = 64;
        Check(IpcCodec.TryReadJointPositions(badMask) is null, "reject mask bit >= active_joints");
        var badTail = (JsonObject)jp5.DeepClone(); badTail["q11"] = new JsonArray(0.4, 0.2, 0.3, 0.1, 0.2, 0.01, 0, 0, 0, 0, 0);
        Check(IpcCodec.TryReadJointPositions(badTail) is null, "reject non-zero inactive q11 slot");

        var ext9 = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"ext_axis_count\":3,\"axes\":[{\"index\":6,\"name\":\"track_x\",\"type\":\"prismatic\",\"q_rad\":0.25,\"q_mm\":250.0,\"qd_rad_s\":0.12,\"q_min_rad\":-0.5,\"q_max_rad\":2.5},{\"index\":7,\"name\":\"pos_tilt\",\"type\":\"rotary\",\"q_rad\":0.2617993877991494,\"q_deg\":15.0,\"qd_rad_s\":0.0,\"q_min_rad\":-1.9,\"q_max_rad\":1.9},{\"index\":8,\"name\":\"pos_rot\",\"type\":\"rotary\",\"q_rad\":0.5235987755982988,\"q_deg\":30.0,\"qd_rad_s\":0.0,\"q_min_rad\":-6.2,\"q_max_rad\":6.2}],\"calib_phase\":\"IDLE\",\"calib_state\":\"IDLE\",\"calib_corrupt\":false,\"points_recorded\":0,\"points_required\":0,\"base_calibrated\":false,\"workpiece_calibrated\":false,\"verified\":false,\"max_verify_deviation_mm\":0.0,\"calib_revision\":0,\"rtcp_job_state\":\"EMPTY\",\"rtcp_job_id\":\"\",\"max_gravity_residual_deg\":0.0,\"last_collision_verdict\":\"CLEAR\",\"last_colliding_id\":\"\"}")!.AsObject();
        var extDto = IpcCodec.TryReadExternalAxesState(ext9);
        Check(extDto is { ExtAxisCount: 3 } && extDto.Axes[0].Type == "prismatic" && Math.Abs(extDto.Axes[0].QMm - 250.0) < 1e-6, "9-DOF mixed prismatic+rotary ExternalAxesStateDto");
        string extReadout = PositionerSupervisionFormatter.FormatReadout(true, extDto);
        Check(extReadout.Contains("track_x (J7):  250.00 mm | 120.00 mm/s", StringComparison.Ordinal) &&
              extReadout.Contains("pos_tilt (J8):   15.00 deg", StringComparison.Ordinal), "9-DOF mixed-unit external readout");
        var badExtMm = (JsonObject)ext9.DeepClone(); ((JsonArray)badExtMm["axes"]!)[0]!["q_mm"] = 999.0;
        Check(IpcCodec.TryReadExternalAxesState(badExtMm) is null, "reject mismatched wire q_mm vs SI m q_rad");

        long now = 9000;
        var sent = new List<(string Type, JsonObject Payload)>();
        var jog = new JogDeadmanCoordinator((t, pl) =>
        {
            sent.Add((t, pl is null ? new JsonObject() : (JsonObject)pl.DeepClone()));
            return new IpcEnvelopeDto("ipc/1.0", t == "JOG_STOP" ? "JOG_STOP_ACK" : t + "_ACK", "c", now, new JsonObject { ["ok"] = true });
        }, () => now, 100);
        var gate = new JogSafetyGateState(true, "MANUAL_T1", "IDLE", ConnectionFreshnessState.ConnectedFresh, true, false, false);
        jog.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled, gate);
        Check(!jog.TryBeginMixedJointJog(5, 5, true, 10.0, 0.10, gate), "reject jointIdx >= activeJoints (5-DOF)");
        Check(!jog.TryBeginMixedJointJog(0, 5, true, 120.0, 0.10, gate), "reject >100 mm prismatic step");
        Check(jog.TryBeginMixedJointJog(0, 5, true, 15.0, 0.10, gate) && jog.IsJogActive, "start +15 mm prismatic jog");
        Check(Math.Abs(sent.Last().Payload["delta_rad"]!.GetValue<double>() - 0.015) < 1e-12, "15 mm converted to 0.015 SI m on wire");
        jog.SetDeadmanPosition(DeadmanSwitchPosition.Released, gate with { RunnerState = "JOGGING" });
        Check(!jog.IsJogActive && sent.Last().Type == "JOG_STOP", "Deadman release immediately sends JOG_STOP");

        // Regression: legacy 6-axis JOINT_POSITIONS (joint_kind_mask11 == 0) + prismatic external axis track_x (J7) must display mm (F059 = 0)
        var fakePris = new FakeHmiTransport { Connected = true, EnableExtAxes = true, ExtFirstPrismatic = true, ExtAxisCount = 2, ExtE1Rad = 0.25, ExtE2Rad = Math.PI / 12.0, NowFunc = () => now };
        using var vmPris = new PendantViewModel(fakePris, () => now);
        vmPris.PollTelemetryCycle();
        Check(vmPris.ActiveJointCount == 8 && vmPris.JointKindMask11 == 64 && vmPris.HasMixedPrismaticJoints && vmPris.IsJointPrismatic(6) && !vmPris.IsJointPrismatic(7) &&
              vmPris.JointHeaderTitle.Contains("8-AXIS MIXED JOINT TELEMETRY (mm / deg)", StringComparison.Ordinal) &&
              vmPris.FormatNdofJointReadout().Contains("J7:   250.00 mm  |  120.00 mm/s", StringComparison.Ordinal) &&
              vmPris.FormatNdofJointReadout().Contains("J8:    15.00 deg", StringComparison.Ordinal),
              "legacy mask=0 + prismatic external axis J7 displays mm without F059 unit desync");
    }

    private static void TestWave7CellSplinePayloadAutExtAndBackwardRestartVm()
    {
        Check(Wave7CellSplineSupervisionFormatter.FormatBadge(false, null) == Wave7CellSplineSupervisionFormatter.UnknownBadge &&
              Wave7CellSplineSupervisionFormatter.FormatPayloadBadge(false, null) == Wave7CellSplineSupervisionFormatter.UnknownPayloadBadge &&
              Wave7CellSplineSupervisionFormatter.FormatReadout(false, null) == Wave7CellSplineSupervisionFormatter.UnknownReadout, "F058 Wave 7 unknown");
        string sha64 = new('b', 64);
        var goodW7 = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"perception_configured\":true,\"perception_online\":true,\"active_tcp_id\":\"welding_torch\",\"payload_staged\":true,\"payload_corrupt\":false,\"payload_verified\":true,\"payload_gate_ok\":true,\"payload_status\":\"OK\",\"payload_revision\":2,\"payload_mass_kg\":7.5,\"payload_velocity_scale\":0.82,\"payload_accel_jerk_scale\":0.70,\"user_saf_closed\":true,\"aut_ext_enabled\":true,\"aut_ext_configured\":true,\"aut_ext_fault_code\":\"NONE\",\"peri_rdy\":true,\"stopmess\":false,\"pro_act\":false,\"pgno_req\":true,\"decoded_pgno\":3,\"selected_job_id\":\"cyp_1\",\"has_groove_proposal\":true,\"groove_review_status\":\"proposal\",\"groove_proposal_id\":\"cg_1\",\"groove_seam_id\":\"pipe_g1\",\"groove_workpiece_frame_id\":\"wp_pipe\",\"groove_pass_count\":2,\"groove_arc_length_mm\":48.5,\"groove_max_root_gap_mm\":1.8,\"spline_multipass_armed\":false,\"spline_job_id\":\"\",\"spline_window_count\":0,\"spline_arc_length_mm\":0.0,\"can_retrace_or_restart\":false,\"halted_step\":0,\"overlap_step\":0,\"backward_warning_acked\":false,\"overlap_ready\":false,\"last_retrace_mm\":0.0,\"last_bundle_id\":\"diag_1\",\"last_bundle_manifest_sha256\":\"" + sha64 + "\"}")!.AsObject();
        var w7Dto = IpcCodec.TryReadWave7CellSplineState(goodW7);
        Check(w7Dto is { PayloadGateOk: true, HasGrooveProposal: true, UserSafClosed: true } &&
              Wave7CellSplineSupervisionFormatter.FormatBadge(true, w7Dto) == "WAVE 7: GROOVE PENDING REVIEW" &&
              Wave7CellSplineSupervisionFormatter.FormatPayloadBadge(true, w7Dto) == "PAYLOAD: OK (7.5kg x0.82)", "valid Wave7CellSplineStateDto & badges");
        JsonObject CloneW7(string k, JsonNode? v) { var c = (JsonObject)goodW7.DeepClone(); c[k] = v; return c; }
        Check(IpcCodec.TryReadWave7CellSplineState(new JsonObject()) is null &&
              IpcCodec.TryReadWave7CellSplineState(CloneW7("groove_review_status", "accepted")) is null &&
              IpcCodec.TryReadWave7CellSplineState(CloneW7("payload_corrupt", true)) is null &&
              IpcCodec.TryReadWave7CellSplineState(CloneW7("payload_velocity_scale", 0.0)) is null &&
              IpcCodec.TryReadWave7CellSplineState(CloneW7("aut_ext_fault_code", "BOGUS")) is null &&
              IpcCodec.TryReadWave7CellSplineState(CloneW7("groove_workpiece_frame_id", "base")) is null &&
              IpcCodec.TryReadWave7CellSplineState(CloneW7("spline_multipass_armed", true)) is null &&
              IpcCodec.TryReadWave7CellSplineState(new JsonObject(goodW7.Select(kv => KeyValuePair.Create(kv.Key, kv.Value?.DeepClone()))) { ["has_groove_proposal"] = false, ["groove_review_status"] = "accepted", ["spline_multipass_armed"] = true, ["spline_job_id"] = "sp_ov", ["spline_window_count"] = 9, ["spline_arc_length_mm"] = 48.5 }) is null &&
              IpcCodec.TryReadWave7CellSplineState(new JsonObject(goodW7.Select(kv => KeyValuePair.Create(kv.Key, kv.Value?.DeepClone()))) { ["has_groove_proposal"] = false, ["groove_review_status"] = "accepted", ["spline_multipass_armed"] = true, ["spline_job_id"] = "sp_ov", ["spline_window_count"] = 0, ["spline_arc_length_mm"] = 0.0, ["overlap_ready"] = false }) is { SplineMultipassArmed: true, SplineWindowCount: 0, OverlapReady: false } &&
              IpcCodec.TryReadWave7CellSplineState(CloneW7("last_bundle_manifest_sha256", "not_hex")) is null, "TryReadWave7CellSplineState fail-closed negatives");

        long now = 8000;
        var fake = new FakeHmiTransport { Connected = true, Configured = true, EnableWave7Cell = true, EnableMultiSeamZone = true, EnableWorkcell6d = true, EnableWeldState = true, EnableExtAxes = true, ExtAxisCount = 2, PosCalibVerified = true, NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now, staleTimeoutMs: 400, keepaliveIntervalMs: 100);
        vm.PollTelemetryCycle();
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.CanConfigureToolPayloadInT1 && vm.CanConfigureAutExtInT1 && vm.CanAnalyzeCurvedGroove && vm.CanJogRtcpCoordinatedInT1 && vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "Wave 7 T1 ready & jog active");
        Check(!vm.ConfigureToolPayload(double.NaN, [0, 0, 80], [0.04, 0.04, 0.02], true) &&
              !vm.ConfigureAutExtCell(true, true, 0) &&
              !vm.AnalyzeCurvedWeldGroove("base") &&
              !vm.PlanSplineMultipassWeldJob("CON") &&
              !vm.PlanSplineMultipassWeldJob("sp_bad_p", passes: new JsonArray(new JsonObject { ["role"] = "BOGUS" })) &&
              !vm.StepBackwardOnPath(0.5, 400.0) &&
              !vm.ExportSupportBundle("../bad") && vm.IsJogActive, "F059 Wave 7 0-throw client validation preserves active jog");
        Check(vm.ConfigureToolPayload(5.0, [0, 0, 80], [0.04, 0.04, 0.02], false) && !vm.IsJogActive && vm.Wave7CellState is { PayloadGateOk: false } && !vm.CanJog && !vm.CanJogRtcpCoordinatedInT1 && !vm.PressJointJog(0, 2.0, 0.10), "unverified payload cuts jog & blocks new jog + LK JOG");
        Check(!vm.ConfigureToolPayload(19.0, [0, 0, 150], [0.2, 0.2, 0.1], true) && !vm.CanJog, "overload payload rejected & keeps motion blocked");
        Check(vm.ConfigureToolPayload(8.0, [0, 0, 120], [0.08, 0.08, 0.04], true) && vm.Wave7CellState is { PayloadGateOk: true, PayloadVelocityScale: < 0.99 } && vm.CanJog && vm.CanJogRtcpCoordinatedInT1, "verified payload restores motion with derating");
        Check(vm.ConfigureAutExtCell(false, true, 1025) && vm.Wave7CellState is { UserSafClosed: false, AutExtFaultCode: "SHIPPING_1025_MOVE_ENABLE_BLOCKED" } && vm.Wave7CellBadgeText == "WAVE 7: $USER_SAF OPEN!", "shipping 1025 & user_saf open badge");
        Check(vm.SetOperationMode("AUTO") && !vm.CanConfigureAutExtInT1 && !vm.ConfigureAutExtCell(true, false) && vm.SetOperationMode("MANUAL_T1"), "ConfigureAutExtCell blocked in AUTO");
        Check(vm.ConfigureAutExtCell(true, true, 101, true, "BINARY", 8, "EVEN", new JsonArray(new JsonObject { ["pgno"] = 3, ["job_id"] = "cyp_1" })) && vm.Wave7CellState is { AutExtFaultCode: "NONE" }, "AUT EXT configured cleanly");
        Check(vm.AnalyzeCurvedWeldGroove("wp_pipe") && vm.CanAcceptCurvedGrooveProposal && !vm.CanPlanSplineMultipassWeld && !vm.CanPlanRtcpWeld && !vm.CanPlanMultiSeamWeld, "pending groove proposal locks planning");
        Check(vm.RejectCurvedGrooveProposal() && vm.AnalyzeCurvedWeldGroove("wp_pipe") && vm.AcceptCurvedGrooveProposal() && vm.CanPlanSplineMultipassWeld, "groove reject/re-analyze/accept");
        Check(vm.PlanSplineMultipassWeldJob("sp_1") && vm.Wave7CellState is { SplineMultipassArmed: true, SplineWindowCount: 2 }, "spline multipass armed");
        fake.CanRetraceFlag = true; fake.SplineArmedFlag = false; fake.JobState = "STOPPED"; now += 15; vm.PollTelemetryCycle();
        Check(vm.CanAckBackwardWarningInT1 && !vm.CanStepBackwardOnPathInT1 && !vm.StepBackwardOnPath(12.0, 40.0), "backward retrace blocked before ACK_BACKWARD_WARNING");
        Check(vm.AckBackwardWarning() && vm.Wave7CellState is { BackwardWarningAcked: true } && vm.CanStepBackwardOnPathInT1, "ACK_BACKWARD_WARNING unlocks StepBackwardOnPath");
        fake.WeldArcOnFlag = true; now += 10; vm.PollTelemetryCycle();
        Check(!vm.CanStepBackwardOnPathInT1 && !vm.StepBackwardOnPath(12.0, 40.0) && vm.Wave7CellState is { BackwardWarningAcked: true }, "ArcOn==true blocks CanStepBackwardOnPathInT1 & StepBackwardOnPath");
        fake.WeldArcOnFlag = false; now += 10; vm.PollTelemetryCycle();
        fake.PubQueue.Enqueue(new IpcEnvelopeDto("ipc/1.0", "STATUS", "pub-w7-idle", now, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "STOPPED", ["job_id"] = "sp_1", ["current_segment"] = 1, ["total_segments"] = 5, ["recorded_waypoints"] = 0, ["last_violation_code"] = 0 }));
        Check(vm.StepBackwardOnPath(12.0, 40.0) && vm.IsJogActive && vm.Wave7CellState is { BackwardWarningAcked: false, OverlapReady: false }, "StepBackwardOnPath consumes one-shot ack & activates deadman-supervised motion");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released); vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && vm.RunnerState == "IDLE", "Deadman release immediately cuts backward retrace via JOG_STOP");
        Check(vm.PrepareSeamOverlapRestart() && vm.Wave7CellState is { OverlapReady: true, SplineMultipassArmed: true }, "PrepareSeamOverlapRestart re-arms spline");
        Check(vm.ExportSupportBundle("diag_1") && vm.Wave7CellState is { LastBundleManifestSha256.Length: 64 }, "ExportSupportBundle");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled); Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "jog before corrupt Wave 7 poll");
        fake.CorruptWave7Cell = true; now += 20; vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && !vm.IsSystemSafeReady && vm.Wave7CellBadgeText == Wave7CellSplineSupervisionFormatter.UnknownBadge &&
              vm.SafetyBanner.Contains("WAVE 7 CELL / PAYLOAD TELEMETRY INVALID", StringComparison.Ordinal), "_wave7CellPollFailed F058 cuts jog & inhibits motion");
    }


    private static void TestWave6CadMultiSeamWorkspaceZonesAndQpJogVm()
    {
        Check(CadMultiSeamZoneSupervisionFormatter.FormatBadge(false, null) == CadMultiSeamZoneSupervisionFormatter.UnknownBadge &&
              CadMultiSeamZoneSupervisionFormatter.FormatZoneBadge(false, null) == CadMultiSeamZoneSupervisionFormatter.UnknownZoneBadge &&
              CadMultiSeamZoneSupervisionFormatter.FormatReadout(false, null) == CadMultiSeamZoneSupervisionFormatter.UnknownReadout, "F058 Wave 6 unknown");
        var goodMsz = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"perception_configured\":true,\"perception_online\":true,\"zone_revision\":2,\"zone_corrupt\":false,\"cartesian_zone_count\":1,\"axis_zone_count\":0,\"last_zone_verdict\":\"CLEAR\",\"last_violated_zone_id\":0,\"ext_root_4pin_calibrated\":true,\"ext_root_rms_mm\":0.004,\"ext_root_max_err_mm\":0.009,\"ext_root_pin_faceplate_mm\":[110,-45,35],\"T_base_posroot\":[1,0,0,-972.5,0,1,0,14,0,0,1,845,0,0,0,1],\"has_cad_proposal\":true,\"cad_review_status\":\"proposal\",\"cad_proposal_id\":\"cad_p1\",\"cad_assembly_id\":\"gusset_box\",\"cad_workpiece_frame_id\":\"wp_cad\",\"cad_total_candidates\":3,\"cad_accessible_count\":2,\"cad_occluded_count\":1,\"accepted_seam_count\":0,\"multiseam_armed\":false,\"multiseam_job_id\":\"\",\"multiseam_window_count\":0,\"multiseam_air_travel_mm\":0.0,\"multiseam_max_gravity_deg\":0.0,\"last_jog_locked_err_mm\":0.008,\"last_jog_max_tcp_mm_s\":42.0}")!.AsObject();
        var mszDto = IpcCodec.TryReadMultiSeamCadZoneState(goodMsz);
        Check(mszDto is { ExtRoot4PinCalibrated: true, HasCadProposal: true, CartesianZoneCount: 1 } &&
              CadMultiSeamZoneSupervisionFormatter.FormatBadge(true, mszDto) == "CAD MULTI-SEAM: PENDING REVIEW" &&
              CadMultiSeamZoneSupervisionFormatter.FormatZoneBadge(true, mszDto) == "ZONES: ACTIVE (1C/0A)", "valid MultiSeamCadZoneStateDto & badges");
        JsonObject CloneM(string k, JsonNode? v) { var c = (JsonObject)goodMsz.DeepClone(); c[k] = v; return c; }
        Check(IpcCodec.TryReadMultiSeamCadZoneState(new JsonObject()) is null &&
              IpcCodec.TryReadMultiSeamCadZoneState(CloneM("cad_review_status", "accepted")) is null &&
              IpcCodec.TryReadMultiSeamCadZoneState(CloneM("zone_corrupt", true)) is null &&
              IpcCodec.TryReadMultiSeamCadZoneState(CloneM("cad_workpiece_frame_id", "base")) is null &&
              IpcCodec.TryReadMultiSeamCadZoneState(CloneM("cad_total_candidates", 2)) is null &&
              IpcCodec.TryReadMultiSeamCadZoneState(CloneM("T_base_posroot", new JsonArray(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1))) is null, "TryReadMultiSeamCadZoneState fail-closed negatives");

        long now = 6000;
        var fake = new FakeHmiTransport { Connected = true, Configured = true, EnableMultiSeamZone = true, EnableWorkcell6d = true, EnableWeldState = true, EnableExtAxes = true, ExtAxisCount = 2, PosCalibVerified = true, NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now, staleTimeoutMs: 400, keepaliveIntervalMs: 100);
        vm.PollTelemetryCycle();
        Check(vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: IDLE" && vm.WorkspaceZoneBadgeText == "ZONES: CLEAR (0)" &&
              vm.CanConfigureWorkspaceZonesInT1 && vm.CanCalibrateExtRoot4PinInT1 && vm.CanExtractCadWeldSeams && !vm.CanPlanMultiSeamWeld &&
              !vm.CanJogRtcpCoordinatedInT1 && !vm.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 2.0, -3.0, 0.35, 0.10), "initial Wave 6 T1 gates & Deadman Released blocks JogRtcpCoordinated");

        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.CanJogRtcpCoordinatedInT1 && vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "jog active before Wave 6 client validation");
        Check(!vm.ConfigureWorkspaceZones(null, null) &&
              !vm.ConfigureWorkspaceZones(new JsonArray(new JsonObject { ["id"] = 1, ["mode"] = 123 })) &&
              !vm.ConfigureWorkspaceZones(new JsonArray(new JsonObject { ["id"] = 1, ["mode"] = new JsonArray() })) &&
              !vm.CalibrateExternalRoot4Pin(new JsonArray()) &&
              !vm.ExtractCadWeldSeams("base") &&
              !vm.PlanMultiSeamWeldJob("ms_bad", "OPTIMAL_TSP", 10.0) &&
              !vm.PlanMultiSeamWeldJob("ms_bad2", "OPTIMAL_TSP", 55.0, 22.0, 220, 45.0, false, new JsonArray(new JsonObject { ["seam_id"] = "s1", ["points_wp_mm"] = new JsonArray(new JsonArray(0, 0, 0), new JsonArray(10, 0, 0)) }, new JsonObject { ["seam_id"] = "s2", ["points_wp_mm"] = new JsonArray(new JsonArray(0, 5, 0), new JsonArray(10, 5, 0)) })) &&
              !vm.JogRtcpCoordinated("BOGUS", 90.0, 0.0, 0.35, 0.50) && vm.IsJogActive, "F059 Wave 6 0-throw client reject preserves active jog");
        var tcp4 = new JsonArray(new JsonArray(-900, 0, 900), new JsonArray(-905, 20, 910), new JsonArray(-895, -20, 905), new JsonArray(-910, 15, 895));
        var ext4 = new JsonArray(new JsonArray(0, 0), new JsonArray(20, 40), new JsonArray(-20, -40), new JsonArray(15, 95));
        Check(vm.CalibrateExternalRoot4Pin(null, tcp4, ext4) && !vm.IsJogActive && vm.MultiSeamZoneState is { ExtRoot4PinCalibrated: true }, "CalibrateExternalRoot4Pin cuts jog & converts deg->rad");
        Check(vm.ConfigureWorkspaceZones(new JsonArray(new JsonObject { ["id"] = 1, ["mode"] = "INSIDE_STOP", ["origin_xyz_mm"] = new JsonArray(500, 0, 500), ["origin_rpy_rad"] = new JsonArray(0, 0, 0), ["min_xyz_mm"] = new JsonArray(-20, -20, -20), ["max_xyz_mm"] = new JsonArray(20, 20, 20) })) &&
              vm.WorkspaceZoneBadgeText == "ZONES: ACTIVE (1C/0A)", "ConfigureWorkspaceZones updates badge");
        fake.PubQueue.Enqueue(new IpcEnvelopeDto("ipc/1.0", "STATUS", "pub-stale-idle", now, new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY", ["job_id"] = "", ["current_segment"] = 0, ["total_segments"] = 0, ["recorded_waypoints"] = 0, ["last_violation_code"] = 0 }));
        Check(vm.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 2.0, -3.0, 0.45, 0.20) && vm.IsJogActive && vm.CanJog && vm.RunnerState == "TRAJECTORY_ACTIVE", "JogRtcpCoordinated sets IsJogActive & CanJog true despite pre-command PUB IDLE");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.Released);
        vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && vm.RunnerState == "IDLE", "Deadman release immediately cuts active coordinated jog via JOG_STOP");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.SetOperationMode("AUTO") && !vm.CanConfigureWorkspaceZonesInT1 && !vm.CanCalibrateExtRoot4PinInT1 && !vm.CanJogRtcpCoordinatedInT1 &&
              !vm.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 2.0, 0.0, 0.35, 0.20), "T1-only Wave 6 commands blocked in AUTO");
        Check(vm.ExtractCadWeldSeams("wp_cad") && vm.CadCandidateSeams.Count == 3 && vm.CanAcceptCadSeamProposals && vm.CanRejectCadSeamProposals && !vm.CanPlanMultiSeamWeld && !vm.CanOptimizeDpRtcpWeld && !vm.CanPlanRtcpWeld, "ExtractCadWeldSeams locks MultiSeam & RTCP until reviewed");
        Check(!vm.AcceptCadSeamProposals(["s1", "s1"]) && !vm.AcceptCadSeamProposals(["seam_a", "seam_occ"]), "duplicate or occluded selectedSeamIds rejected");
        Check(vm.RejectCadSeamProposals() && vm.CadCandidateSeams.Count == 0 && vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: REJECTED" && !vm.CanPlanMultiSeamWeld && vm.CanPlanRtcpWeld, "RejectCadSeamProposals");
        Check(vm.ExtractCadWeldSeams("wp_cad") && vm.AcceptCadSeamProposals(["seam_a", "seam_b"]) && vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: ACCEPTED (2)" && vm.CanPlanMultiSeamWeld, "AcceptCadSeamProposals");
        Check(vm.PlanMultiSeamWeldJob("ms_vm_1", "OPTIMAL_TSP", 55.0, 22.0, 220, 45.0) && vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: ARMED (2 SEAMS)", "PlanMultiSeamWeldJob arms multi-seam");
        Check(vm.SetOperationMode("MANUAL_T1"), "back to MANUAL_T1");

        fake.ZoneCorruptFlag = true; now += 15; vm.PollTelemetryCycle();
        Check(vm.CadMultiSeamBadgeText == "CAD MULTI-SEAM: ZONE CORRUPT!" && vm.WorkspaceZoneBadgeText == "ZONES: CORRUPT!" &&
              !vm.CadMultiSeamReadoutText.Contains("CLEAR", StringComparison.Ordinal) && !vm.CanConfigureWorkspaceZonesInT1 && !vm.CanPlanMultiSeamWeld, "F058 zone_corrupt masks CLEAR & locks");
        fake.ZoneCorruptFlag = false; now += 15; vm.PollTelemetryCycle();

        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "jog before corrupt multiseam poll");
        fake.CorruptMultiSeamZone = true; now += 20; vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && !vm.IsSystemSafeReady && vm.CadMultiSeamBadgeText == CadMultiSeamZoneSupervisionFormatter.UnknownBadge &&
              vm.SafetyBanner.Contains("CAD / ZONE TELEMETRY INVALID", StringComparison.Ordinal), "_multiSeamZonePollFailed F058 cuts jog & inhibits motion");
    }

    private static void TestWave5Workcell6dHandEyeAndDpRtcpVm()
    {
        Check(Workcell6dSupervisionFormatter.FormatBadge(false, null) == Workcell6dSupervisionFormatter.UnknownBadge &&
              Workcell6dSupervisionFormatter.FormatHandEyeBadge(false, null) == Workcell6dSupervisionFormatter.UnknownHandEyeBadge &&
              Workcell6dSupervisionFormatter.FormatReadout(false, null) == Workcell6dSupervisionFormatter.UnknownReadout, "F058 workcell 6D unknown");
        var goodW6 = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"perception_configured\":true,\"perception_online\":true,\"sensor_id\":\"laser_he_01\",\"hand_eye_calibrated\":true,\"hand_eye_corrupt\":false,\"hand_eye_synced\":true,\"hand_eye_revision\":2,\"hand_eye_rms_mm\":0.07,\"hand_eye_rot_deg\":0.03,\"T_flange_sensor\":[1,0,0,20,0,1,0,-10,0,0,1,85,0,0,0,1],\"last_abc_valid\":true,\"last_abc_tcp_id\":\"torch_abc\",\"last_abc_rpy_rad\":[0.1,-0.1,0.2],\"last_base4_valid\":true,\"last_base4_frame_id\":\"wp_6d\",\"last_base4_rms_mm\":0.02,\"has_pose_proposal\":true,\"pose_review_status\":\"proposal\",\"pose_proposal_id\":\"prop_6d_1\",\"workpiece_frame_id\":\"wp_6d\",\"pose_rms_mm\":0.09,\"pose_inlier_ratio\":0.86,\"pose_confidence\":0.95,\"T_base_workpiece\":[1,0,0,600,0,1,0,10,0,0,1,400,0,0,0,1],\"dp_armed\":false,\"last_dp_cost\":1.2,\"last_dp_max_gravity_deg\":0.4,\"last_dp_min_sigma\":0.08,\"last_dp_used_numerical_ik\":false,\"last_collision_verdict\":\"CLEAR\",\"last_colliding_id\":\"\"}")!.AsObject();
        var w6Dto = IpcCodec.TryReadWorkcell6dState(goodW6);
        Check(w6Dto is { HandEyeCalibrated: true, HasPoseProposal: true, PoseReviewStatus: "proposal" } &&
              Workcell6dSupervisionFormatter.FormatBadge(true, w6Dto) == "WORKPIECE 6D: PENDING REVIEW" &&
              Workcell6dSupervisionFormatter.FormatHandEyeBadge(true, w6Dto) == "HAND-EYE: CALIBRATED [SYNC]", "valid workcell 6D dto & badges");
        JsonObject CloneW6(string k, JsonNode? v) { var c = (JsonObject)goodW6.DeepClone(); c[k] = v; return c; }
        Check(IpcCodec.TryReadWorkcell6dState(new JsonObject()) is null &&
              IpcCodec.TryReadWorkcell6dState(CloneW6("pose_review_status", "accepted")) is null &&
              IpcCodec.TryReadWorkcell6dState(CloneW6("hand_eye_corrupt", true)) is null &&
              IpcCodec.TryReadWorkcell6dState(CloneW6("perception_online", false)) is null &&
              IpcCodec.TryReadWorkcell6dState(CloneW6("workpiece_frame_id", "base")) is null &&
              IpcCodec.TryReadWorkcell6dState(CloneW6("T_base_workpiece", new JsonArray(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1))) is null, "TryReadWorkcell6dState fail-closed negatives");

        long now = 5000;
        var fake = new FakeHmiTransport { Connected = true, Configured = true, EnableWorkcell6d = true, EnableWeldState = true, EnableExtAxes = true, ExtAxisCount = 2, PosCalibVerified = true, NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now, staleTimeoutMs: 400, keepaliveIntervalMs: 100);
        vm.PollTelemetryCycle();
        Check(vm.Workcell6dBadgeText == "WORKPIECE 6D: IDLE" && vm.HandEyeBadgeText == "HAND-EYE: UNCALIBRATED" && vm.CanCalibrateWorkcell6dInT1 && vm.CanLocateWorkpiece6d && vm.CanOptimizeDpRtcpWeld, "initial Wave 5 T1 gates");

        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "jog active before Wave 5 client arg check");
        Check(!vm.CalibrateTcpOrientationAbc("../bad", [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]) &&
              !vm.CalibrateBaseIndirect4Pt("base", new JsonArray(), new JsonArray()) &&
              !vm.LocateWorkpiece6d("base") &&
              !vm.OptimizeRtcpWeldJob("CON", new JsonArray(), [0, 0, 0]) && vm.IsJogActive, "F059 client reject preserves active jog");
        Check(vm.CalibrateTcpOrientationAbc("torch_abc", [0, -15, 20, 0, -30, 0], [5, -15, 20, 0, -30, 0], [0, -10, 20, 0, -30, 5]) && !vm.IsJogActive, "CalibrateTcpOrientationAbc cuts jog & converts deg->rad");
        var id16 = new JsonArray(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        Check(vm.CalibrateHandEye("laser_he_01", new JsonArray(id16.DeepClone(), id16.DeepClone(), id16.DeepClone(), id16.DeepClone()),
              new JsonArray(new JsonArray(0, 0, 0, 0, 0, 0), new JsonArray(10, 0, 0, 15, 0, 0), new JsonArray(-10, 5, 0, 0, 15, 0), new JsonArray(5, -5, 10, 0, 0, 20))) &&
              vm.HandEyeBadgeText == "HAND-EYE: CALIBRATED [SYNC]", "CalibrateHandEye updates badge");
        Check(vm.SetOperationMode("AUTO") && !vm.CanCalibrateWorkcell6dInT1 && !vm.CalibrateTcpOrientationAbc("t2", [0, 0, 0, 0, 0, 0], [1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0]), "calibration blocked in AUTO");
        Check(vm.LocateWorkpiece6d("wp_6d", [35.0, -22.0, 0.0], [0.0, 0.0, 12.0]) && vm.CanAcceptWorkpiecePose && vm.CanRejectWorkpiecePose && !vm.CanOptimizeDpRtcpWeld, "LocateWorkpiece6d arms proposal & locks DP RTCP");
        Check(vm.RejectWorkpiecePose() && vm.Workcell6dBadgeText == "WORKPIECE 6D: REJECTED" && vm.CanOptimizeDpRtcpWeld, "RejectWorkpiecePose clears proposal");
        Check(vm.LocateWorkpiece6d("wp_6d") && vm.AcceptWorkpiecePose() && vm.Workcell6dBadgeText == "WORKPIECE 6D: ACCEPTED", "AcceptWorkpiecePose");
        Check(vm.SetOperationMode("MANUAL_T1") && vm.OptimizeRtcpWeldJob("dp_vm_1", new JsonArray(new JsonArray(-12.0, 0.0, 15.0), new JsonArray(12.0, 0.0, 15.0)), [0.0, 0.0, 1.0], 35.0) &&
              vm.Workcell6dBadgeText == "WORKPIECE 6D: DP RTCP ARMED", "OptimizeRtcpWeldJob arms DP RTCP");

        fake.WorkcellHandEyeCorrupt = true; now += 15; vm.PollTelemetryCycle();
        Check(vm.Workcell6dBadgeText == "WORKPIECE 6D: CALIB CORRUPT!" && vm.HandEyeBadgeText == "HAND-EYE: CORRUPT!" &&
              !vm.Workcell6dReadoutText.Contains("CALIBRATED", StringComparison.Ordinal) && !vm.CanCalibrateWorkcell6dInT1 && !vm.CanLocateWorkpiece6d, "F058 hand_eye_corrupt masks CALIBRATED & locks");
        fake.WorkcellHandEyeCorrupt = false; now += 15; vm.PollTelemetryCycle();

        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "jog before corrupt workcell poll");
        fake.CorruptWorkcell6d = true; now += 20; vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && !vm.IsSystemSafeReady && vm.Workcell6dBadgeText == Workcell6dSupervisionFormatter.UnknownBadge &&
              vm.SafetyBanner.Contains("WORKCELL 6D TELEMETRY INVALID", StringComparison.Ordinal), "_workcell6dPollFailed F058 cuts jog & inhibits motion");
    }

    private static void TestWave4SeamTrackingAndSolverSupervisionVm()
    {
        Check(SeamTrackingSupervisionFormatter.FormatBadge(false, null) == SeamTrackingSupervisionFormatter.UnknownBadge &&
              SeamTrackingSupervisionFormatter.FormatSolverBadge(false, null) == SeamTrackingSupervisionFormatter.UnknownSolverBadge &&
              SeamTrackingSupervisionFormatter.FormatReadout(false, null) == SeamTrackingSupervisionFormatter.UnknownReadout, "F058 seam unknown");
        var goodSm = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"allow_seam_offset\":true,\"enabled\":true,\"require_arc_on\":true,\"tracking_state\":\"TRACKING\",\"active_ik_solver\":\"NUMERICAL\",\"active_wrist_type\":\"offset\",\"joint_preset\":\"v_groove\",\"perception_online\":true,\"lateral_offset_mm\":2.1,\"height_offset_mm\":-1.3,\"applied_offset_base_mm\":[0.0,1.9,-1.2],\"clamped_envelope\":false,\"clamped_20pct\":true,\"confidence\":0.96,\"lost_frames\":0}")!.AsObject();
        var smDto = IpcCodec.TryReadSeamTrackingState(goodSm);
        Check(smDto is { TrackingState: "TRACKING", ActiveIkSolver: "NUMERICAL", ActiveWristType: "offset", Clamped20Pct: true } &&
              SeamTrackingSupervisionFormatter.FormatBadge(true, smDto) == "SEAM TRACK: TRACKING [CLAMP 20%]" &&
              SeamTrackingSupervisionFormatter.FormatSolverBadge(true, smDto) == "IK: NUMERICAL [OFFSET]" &&
              SeamTrackingSupervisionFormatter.FormatReadout(true, smDto).Contains("APP: [+0.00, +1.90, -1.20]mm", StringComparison.Ordinal), "seam tracking 20% clamp & cobot solver readout");
        JsonObject CloneSm(string k, JsonNode? v) { var c = (JsonObject)goodSm.DeepClone(); c[k] = v; return c; }
        var disEnabled = CloneSm("allow_seam_offset", false);
        Check(IpcCodec.TryReadSeamTrackingState(new JsonObject()) is null &&
              IpcCodec.TryReadSeamTrackingState(CloneSm("tracking_state", "BOGUS")) is null &&
              IpcCodec.TryReadSeamTrackingState(CloneSm("active_ik_solver", "KDL_BOGUS")) is null &&
              IpcCodec.TryReadSeamTrackingState(CloneSm("active_wrist_type", "bogus")) is null &&
              IpcCodec.TryReadSeamTrackingState(CloneSm("joint_preset", "butt")) is null &&
              IpcCodec.TryReadSeamTrackingState(CloneSm("confidence", 1.2)) is null &&
              IpcCodec.TryReadSeamTrackingState(CloneSm("lost_frames", -1)) is null &&
              IpcCodec.TryReadSeamTrackingState(disEnabled) is null, "TryReadSeamTrackingState fail-closed suite");

        long now = 4000;
        var fake = new FakeHmiTransport { Connected = true, Configured = true, EnableSeamTrack = true, AllowSeamOffset = false, ActiveIkSolverStr = "ANALYTICAL", ActiveWristTypeStr = "spherical", NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now, staleTimeoutMs: 400, keepaliveIntervalMs: 100);
        vm.PollTelemetryCycle();
        Check(vm.SeamTrackBadgeText == "SEAM TRACK: NOT ALLOWED" && vm.IkSolverBadgeText == "IK: ANALYTICAL [SPHERICAL]" &&
              !vm.CanEnableSeamTracking && !vm.ConfigureSeamTracking(true), "blocked when AllowSeamOffset==false");

        fake.AllowSeamOffset = true; fake.ActiveIkSolverStr = "NUMERICAL"; fake.ActiveWristTypeStr = "offset"; now += 20; vm.PollTelemetryCycle();
        Check(vm.SeamTrackBadgeText == "SEAM TRACK: OFF" && vm.IkSolverBadgeText == "IK: NUMERICAL [OFFSET]" &&
              !vm.CanEnableSeamTracking && !vm.ConfigureSeamTracking(true), "blocked in MANUAL_T1");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "cobot jog before client arg check");
        Check(!vm.ConfigureSeamTracking(true, "bogus") && !vm.ConfigureSeamTracking(true, "v_groove", 6.5) &&
              !vm.ConfigureSeamTracking(true, "v_groove", 3.0, 3.0, 25.0, true, 150.0, [1, 0, 0], [1, 0, 0]) && vm.IsJogActive, "client reject preserves active jog");
        vm.ReleaseJog();

        Check(vm.SetOperationMode("AUTO") && vm.CanEnableSeamTracking && vm.ConfigureSeamTracking(true, "lap", 3.5, 3.0, 20.0) &&
              vm.SeamTrackBadgeText == "SEAM TRACK: ARMED", "enable seam tracking in AUTO");
        fake.SeamTrackingStateStr = "PERCEPTION_OFFLINE"; now += 15; vm.PollTelemetryCycle();
        Check(vm.SeamTrackBadgeText == "SEAM TRACK: PERCEPTION OFFLINE (DECAY 0)", "F068 offline badge");
        fake.SeamTrackingStateStr = "FAULT_ABORTED"; now += 15; vm.PollTelemetryCycle();
        Check(vm.SeamTrackBadgeText == "SEAM TRACK: FAULT ABORT!" && !vm.CanEnableSeamTracking && vm.ResetSeamTracking() &&
              vm.SeamTrackBadgeText == "SEAM TRACK: OFF" && vm.CanEnableSeamTracking, "FAULT_ABORTED blocks arming until ResetSeamTracking");
        Check(vm.SetOperationMode("MANUAL_T1") && vm.ConfigureSeamTracking(false), "ConfigureSeamTracking(false) allowed in MANUAL_T1");

        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "jog before corrupt seam poll");
        fake.CorruptSeamTrack = true; now += 20; vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && !vm.IsSystemSafeReady && vm.SeamTrackBadgeText == SeamTrackingSupervisionFormatter.UnknownBadge &&
              vm.SafetyBanner.Contains("SEAM TRACKING TELEMETRY INVALID", StringComparison.Ordinal), "_seamPollFailed F058 cuts jog & inhibits motion");
    }

    private static void TestWave3PositionerCalibAndRtcpWeldVm()
    {
        Check(PositionerSupervisionFormatter.FormatBadge(false, null) == PositionerSupervisionFormatter.UnknownBadge &&
              PositionerSupervisionFormatter.FormatReadout(false, null) == PositionerSupervisionFormatter.UnknownReadout, "F058 ext axes unknown");
        var goodEx = JsonNode.Parse("{\"ok\":true,\"configured\":true,\"ext_axis_count\":2,\"axes\":[{\"index\":6,\"name\":\"E1\",\"type\":\"rotary\",\"q_rad\":0.1,\"q_deg\":5.72957795,\"qd_rad_s\":0.0,\"q_min_rad\":-2.3,\"q_max_rad\":2.3},{\"index\":7,\"name\":\"E2\",\"type\":\"rotary\",\"q_rad\":-0.2,\"q_deg\":-11.4591559,\"qd_rad_s\":0.0,\"q_min_rad\":-3.4,\"q_max_rad\":3.4}],\"calib_phase\":\"VERIFICATION\",\"calib_state\":\"COMPLETED\",\"calib_corrupt\":false,\"points_recorded\":3,\"points_required\":3,\"base_calibrated\":true,\"workpiece_calibrated\":true,\"verified\":true,\"max_verify_deviation_mm\":0.02,\"calib_revision\":3,\"rtcp_job_state\":\"PREFLIGHT_OK\",\"rtcp_job_id\":\"rtcp_1\",\"max_gravity_residual_deg\":0.25,\"last_collision_verdict\":\"CLEAR\",\"last_colliding_id\":\"\"}")!.AsObject();
        var exDto = IpcCodec.TryReadExternalAxesState(goodEx);
        Check(exDto is { ExtAxisCount: 2, Verified: true } && PositionerSupervisionFormatter.FormatBadge(true, exDto) == "EXT 2-AXIS | VERIFIED" &&
              PositionerSupervisionFormatter.FormatReadout(true, exDto).Contains("PA/1G: 0.25 deg", StringComparison.Ordinal), "valid 8-axis readout");
        JsonObject CloneEx(string k, JsonNode? v) { var c = (JsonObject)goodEx.DeepClone(); c[k] = v; return c; }
        var badDeg = (JsonObject)goodEx.DeepClone(); badDeg["axes"]![0]!["q_deg"] = 99.0;
        var badLim = (JsonObject)goodEx.DeepClone(); badLim["axes"]![0]!["q_min_rad"] = 3.0;
        var badTyp = (JsonObject)goodEx.DeepClone(); badTyp["axes"]![0]!["type"] = "linear";
        Check(IpcCodec.TryReadExternalAxesState(new JsonObject()) is null &&
              IpcCodec.TryReadExternalAxesState(CloneEx("ext_axis_count", 1)) is null &&
              IpcCodec.TryReadExternalAxesState(CloneEx("calib_corrupt", true)) is null &&
              IpcCodec.TryReadExternalAxesState(CloneEx("rtcp_job_state", "BOGUS")) is null &&
              IpcCodec.TryReadExternalAxesState(CloneEx("max_gravity_residual_deg", -0.1)) is null &&
              IpcCodec.TryReadExternalAxesState(badDeg) is null &&
              IpcCodec.TryReadExternalAxesState(badLim) is null &&
              IpcCodec.TryReadExternalAxesState(badTyp) is null, "TryReadExternalAxesState fail-closed suite");

        long now = 3000;
        var fake = new FakeHmiTransport { Connected = true, Configured = true, EnableExtAxes = true, ExtAxisCount = 0, EnableWeldState = true, NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now, staleTimeoutMs: 400, keepaliveIntervalMs: 100);
        vm.PollTelemetryCycle();
        Check(vm.ExtAxesBadgeText == PositionerSupervisionFormatter.NoneBadge && !vm.CanControlPositionerInT1 && !vm.CanPlanRtcpWeld &&
              !vm.SetPositionerAngle(10.0, -5.0, 0.20) && !vm.StartPositionerCalibration("POSITIONER_BASE"), "blocked on 6-DOF cell");

        fake.ExtAxisCount = 2; now += 20; vm.PollTelemetryCycle();
        Check(vm.ExternalAxisCount == 2 && vm.CanControlPositionerInT1 && !vm.CanPlanRtcpWeld, "8-axis unverified locks RTCP plan");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(6, 3.0, 0.10) && vm.IsJogActive && !vm.PressJointJog(0, 2.0, 0.10) && !vm.PressJointJog(8, 2.0, 0.10), "E1 jog active & blocks J0/J8");
        now += 110; vm.PollTelemetryCycle();
        Check(fake.Sent.Any(x => x.Type == "JOG_KEEPALIVE"), "E1 jog sends 100ms JOG_KEEPALIVE");
        vm.ReleaseJog();
        Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "ReleaseJog cuts E1 jog");
        Check(vm.PressJointJog(7, -3.0, 0.10) && vm.IsJogActive, "E2 jog starts");
        vm.OnWindowDeactivated();
        Check(!vm.IsJogActive && vm.DeadmanPosition == DeadmanSwitchPosition.Released && fake.Sent.Last().Type == "JOG_STOP", "focus loss cuts E2 jog");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(6, 2.0, 0.10)); vm.SetDeadmanPosition(DeadmanSwitchPosition.Released); Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "Released cuts E1 jog");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(7, 2.0, 0.10)); vm.SetDeadmanPosition(DeadmanSwitchPosition.PanicPressed); Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "Panic cuts E2 jog");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(6, 2.0, 0.10) && vm.SetOperationMode("AUTO") && !vm.IsJogActive && !vm.CanJog && vm.SetOperationMode("MANUAL_T1"), "AUTO switch cuts E1 jog");
        fake.FailKeepaliveOnce = true; Check(vm.PressJointJog(7, 2.0, 0.10)); now += 110; vm.EvaluateWatchdogTick(); Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "keepalive fail cuts E2 jog");
        Check(vm.PressJointJog(6, 2.0, 0.10)); now += 450; vm.PollTelemetryCycle(); Check(!vm.IsJogActive, "stale blackout cuts E1 jog");
        Check(vm.PressJointJog(7, 2.0, 0.10));
        fake.RunnerState = "FAULT_LATCHED"; fake.ViolationCode = 4; fake.PubQueue.Enqueue(new IpcEnvelopeDto("ipc/1.0", "SAFETY_EVENT", "", now + 2, new JsonObject { ["severity"] = "ERROR", ["violation_code"] = 4 }));
        now += 15; vm.PollTelemetryCycle(); Check(!vm.IsJogActive && vm.RunnerState == "FAULT_LATCHED", "SAFETY_EVENT cuts E2 jog");
        vm.OperatorPhysicalCheckConfirmed = true; Check(vm.AcknowledgeSafetyFault() && vm.RunnerState == "IDLE", "2-step ack after E2 jog fault");
        Check(vm.PressJointJog(7, 2.0, 0.10)); vm.Disconnect(); Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "Disconnect cuts E2 jog");
        Check(vm.Connect("tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556"));

        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(6, 2.0, 0.10) && vm.IsJogActive, "E1 jog before calib");
        Check(!vm.SetPositionerAngle(10.0, 0.0, 0.50) && !vm.StartPositionerCalibration("BOGUS") && vm.IsJogActive, "client reject preserves active E1 jog");
        Check(vm.SetPositionerAngle(15.0, -10.0, 0.20) && !vm.IsJogActive && Math.Abs(vm.ExternalAxesState!.Axes[0].QDeg - 15.0) < 1e-4, "SetPositionerAngle cuts jog & converts deg->rad");
        Check(vm.StartPositionerCalibration("POSITIONER_BASE") && vm.RecordPositionerPoint([-980.0, 0.0, 840.0], 0.0, 0.0) && vm.FinishPositionerCalibration() && vm.CanPlanRtcpWeld, "3-phase calib unlocks CanPlanRtcpWeld");

        var seamPts = new JsonArray(new JsonArray(-10.0, 0.0, 20.0), new JsonArray(10.0, 0.0, 20.0));
        fake.PosCalibStateOverride = "CALIB_ERROR"; fake.PosCalibCorruptFlag = true; now += 15; vm.PollTelemetryCycle();
        Check(vm.IsPosCalibError && vm.ExtAxesBadgeText == "POS CALIB ERROR!" && vm.ExtAxesReadoutText.Contains("CORRUPT!", StringComparison.Ordinal) &&
              !vm.ExtAxesReadoutText.Contains("OK", StringComparison.Ordinal) && !vm.CanControlPositionerInT1 && !vm.CanPlanRtcpWeld && !vm.PlanRtcpWeldJob("rtcp_c1", seamPts, [0.0, 0.0, 1.0]), "corrupt calib F058 locks Pos & RTCP");
        fake.PosCalibCorruptFlag = false; now += 15; vm.PollTelemetryCycle();
        Check(vm.IsPosCalibError && vm.ExtAxesBadgeText == "POS CALIB ERROR!" && vm.ExtAxesReadoutText.Contains("CALIB_ERROR!", StringComparison.Ordinal) &&
              !vm.ExtAxesReadoutText.Contains("OK", StringComparison.Ordinal) && !vm.CanPlanRtcpWeld && !vm.PlanRtcpWeldJob("rtcp_c2", seamPts, [0.0, 0.0, 1.0]), "CALIB_ERROR with verified=true F058 locks RTCP & masks OK");
        fake.PosCalibStateOverride = "IN_PROGRESS"; now += 15; vm.PollTelemetryCycle();
        Check(!vm.IsPosCalibError && vm.ExtAxesBadgeText == "POS CALIB (VERIFICATION)" && vm.ExtAxesReadoutText.Contains("IN_PROGRESS", StringComparison.Ordinal) &&
              !vm.ExtAxesReadoutText.Contains("OK", StringComparison.Ordinal) && !vm.CanPlanRtcpWeld && !vm.PlanRtcpWeldJob("rtcp_ip", seamPts, [0.0, 0.0, 1.0]), "IN_PROGRESS with verified=true masks VERIFIED & locks RTCP");
        fake.PosCalibStateOverride = ""; fake.JobState = "PAUSED"; now += 15; vm.PollTelemetryCycle();
        Check(!vm.CanControlPositionerInT1 && !vm.CanPlanRtcpWeld && !vm.SetPositionerAngle(0.0, 0.0, 0.20) && !vm.PlanRtcpWeldJob("rtcp_p", seamPts, [0.0, 0.0, 1.0]), "PAUSED job locks Pos & RTCP");
        fake.JobState = "EMPTY"; now += 15; vm.PollTelemetryCycle();

        fake.FailRtcpPlanOnce = true;
        Check(!vm.PlanRtcpWeldJob("rtcp_col", seamPts, [0.0, 0.0, 1.0], 35.0) && vm.LastCommandError.Contains("OBB_COLLISION", StringComparison.Ordinal), "RTCP collision error preserved");
        Check(!vm.PlanRtcpWeldJob("rtcp_bad_n", seamPts, [0.0, 0.0, 2.0], 35.0) &&
              !vm.PlanRtcpWeldJob("rtcp_nan", seamPts, [0.0, 0.0, 1.0], 35.0, new JsonObject { ["nan"] = double.NaN }), "RTCP client guards fail-closed");
        Check(vm.PlanRtcpWeldJob("rtcp_ok", seamPts, [0.0, 0.0, 1.0], 35.0) && vm.ExternalAxesState is { RtcpJobState: "PREFLIGHT_OK" }, "PlanRtcpWeldJob succeeds");

        Check(vm.PressJointJog(6, 2.0, 0.10) && vm.IsJogActive, "E1 jog before corrupt poll");
        fake.CorruptExtAxes = true; now += 20; vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && !vm.IsSystemSafeReady && vm.ExtAxesBadgeText == PositionerSupervisionFormatter.UnknownBadge &&
              vm.SafetyBanner.Contains("EXTERNAL AXES TELEMETRY INVALID", StringComparison.Ordinal), "_extAxesPollFailed F058 cuts jog & inhibits motion");
    }

    private static void TestWave2SixWeaveContinuousWeldAndLaserScanVm()
    {
        long now = 2000;
        var fake = new FakeHmiTransport { Connected = true, Configured = true, EnableWeldState = true, EnableScanState = true, NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now);
        vm.PollTelemetryCycle();

        double[] qId = HmiUnits.RpyDegToQuatWxyz([0.0, 0.0, 0.0]);
        Check(Math.Abs(qId[0] - 1.0) < 1e-12 && Math.Abs(qId[1]) < 1e-12 && Math.Abs(qId[2]) < 1e-12 && Math.Abs(qId[3]) < 1e-12, "RPY 0 -> identity wxyz");
        var rngRpy = new Random(0xB1307);
        for (int s = 0; s < 25; s++)
        {
            double rd = (rngRpy.NextDouble() * 340.0) - 170.0, pd = (rngRpy.NextDouble() * 170.0) - 85.0, yd = (rngRpy.NextDouble() * 340.0) - 170.0;
            double[] q = HmiUnits.RpyDegToQuatWxyz([rd, pd, yd]);
            double w = q[0], x = q[1], y = q[2], z = q[3];
            Check(Math.Abs(Math.Sqrt(w * w + x * x + y * y + z * z) - 1.0) < 1e-12, "unit norm");
            double r = HmiUnits.DegToRad(rd), p = HmiUnits.DegToRad(pd), yw = HmiUnits.DegToRad(yd);
            double cr = Math.Cos(r), sr = Math.Sin(r), cp = Math.Cos(p), sp = Math.Sin(p), cy = Math.Cos(yw), sy = Math.Sin(yw);
            double[,] rZyx = { { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr }, { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr }, { -sp, cp * sr, cp * cr } };
            double[,] rQuat = { { 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w) }, { 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w) }, { 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y) } };
            for (int rIdx = 0; rIdx < 3; rIdx++) for (int cIdx = 0; cIdx < 3; cIdx++) Check(Math.Abs(rZyx[rIdx, cIdx] - rQuat[rIdx, cIdx]) < 1e-12, "R(quat)==Rz(y)Ry(p)Rx(r)");
        }
        bool threwNan = false, threwLen = false;
        try { _ = HmiUnits.RpyDegToQuatWxyz([double.NaN, 0.0, 0.0]); } catch (ArgumentOutOfRangeException) { threwNan = true; }
        try { _ = HmiUnits.RpyDegToQuatWxyz([0.0, 0.0]); } catch (ArgumentOutOfRangeException) { threwLen = true; }
        Check(threwNan && threwLen, "RpyDegToQuatWxyz rejects NaN & bad length");

        foreach (string pat in new[] { "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT", "NONE" })
        {
            double amp = pat == "NONE" ? 0.0 : 1.1;
            Check(vm.ConfigureWeave(pat, amp, 16.0, [1.0, 0.0, 0.0], figure8Ratio: 0.65) && vm.WeldState?.WeavePattern == pat, $"ConfigureWeave {pat}");
            if (pat == "FIGURE8")
                Check(Math.Abs(vm.WeldState!.WeaveFigure8Ratio - 0.65) < 1e-9 && vm.WeldReadoutText.Contains("r=0.65", StringComparison.Ordinal), "FIGURE8 ratio readout");
        }
        Check(!vm.ConfigureWeave("FIGURE8", 1.0, 14.0, null, figure8Ratio: 0.0) &&
              !vm.ConfigureWeave("FIGURE8", 1.0, 14.0, null, figure8Ratio: 1.2) &&
              !vm.ConfigureWeave("UNKNOWN_PAT", 1.0, 14.0), "invalid weave/figure8Ratio blocked client-side");

        JsonObject Pose(double x, double y, double z) => new() { ["pos_mm"] = new JsonArray(x, y, z), ["quat_wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0) };
        var segs = new JsonArray(
            new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(410.0, 25.0, 500.0), ["v_max_mm_s"] = 40.0, ["a_max_mm_s2"] = 200.0, ["j_max_mm_s3"] = 1500.0, ["blend_radius_mm"] = 2.0 },
            new JsonObject { ["kind"] = "MOVE_C", ["via_pose"] = Pose(415.0, 30.0, 500.0), ["target_pose"] = Pose(410.0, 35.0, 500.0), ["v_max_mm_s"] = 35.0 });
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "active jog before PlanContinuousWeldJob");
        int beforeIdx = fake.Sent.Count;
        Check(vm.PlanContinuousWeldJob("cont_vm_01", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], segs, [0.0, 0.0, 30.0], [0.0, 0.0, 30.0]) && !vm.IsJogActive, "PlanContinuousWeldJob cuts active jog & dispatches");
        Check(fake.Sent[beforeIdx].Type == "JOG_STOP" && fake.Sent[beforeIdx + 1].Type == "PLAN_CONTINUOUS_WELD_JOB", "JOG_STOP sent before PLAN_CONTINUOUS_WELD_JOB");

        fake.FailPlanContOnce = true;
        Check(!vm.PlanContinuousWeldJob("cont_vm_col", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], segs) &&
              vm.LastCommandError.Contains("OBB_COLLISION", StringComparison.Ordinal), "daemon error preserved across sync poll");
        fake.Joint0Rad = 1e308; now += 10; vm.PollTelemetryCycle();
        Check(!vm.HasValidJointPose && !vm.PlanContinuousWeldJob("cont_no_jp", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], segs), "blocked when !HasValidJointPose");
        fake.Joint0Rad = 0.2; fake.WeldFaultLatched = true; now += 10; vm.PollTelemetryCycle();
        Check(vm.IsWeldFaultLatched && !vm.PlanContinuousWeldJob("cont_wf", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], segs), "blocked when IsWeldFaultLatched");
        fake.WeldFaultLatched = false; now += 10; vm.PollTelemetryCycle();

        var moveCMissingVia = new JsonArray(new JsonObject { ["kind"] = "MOVE_C", ["target_pose"] = Pose(410.0, 25.0, 500.0) });
        var badVmax = new JsonArray(new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(410.0, 25.0, 500.0), ["v_max_mm_s"] = 0.0 });
        var badBlend = new JsonArray(new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(410.0, 25.0, 500.0), ["blend_radius_mm"] = -0.1 });
        var nanWorld = new JsonObject { ["bad"] = double.NaN };
        var hugeWorld = new JsonObject { ["pad"] = new string('x', 62000) };
        Check(vm.PressJointJog(0, 2.0, 0.10) && vm.IsJogActive, "jog stays active on client validation reject");
        Check(!vm.PlanContinuousWeldJob("../bad", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], segs) &&
              !vm.PlanContinuousWeldJob("cont_bad_q", [400.0, 10.0, 500.0], [0.7071, 0.7071, 0.0, 0.0], segs) &&
              !vm.PlanContinuousWeldJob("cont_empty", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], new JsonArray()) &&
              !vm.PlanContinuousWeldJob("cont_novia", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], moveCMissingVia) &&
              !vm.PlanContinuousWeldJob("cont_badv", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], badVmax) &&
              !vm.PlanContinuousWeldJob("cont_badb", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], badBlend) &&
              !vm.PlanContinuousWeldJob("cont_nan", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], segs, null, null, nanWorld) &&
              !vm.PlanContinuousWeldJob("cont_big", [400.0, 10.0, 500.0], [1.0, 0.0, 0.0, 0.0], segs, null, null, hugeWorld) &&
              vm.IsJogActive, "PlanContinuousWeldJob fail-closed client guards without throwing or cutting jog");
        vm.ReleaseJog();

        foreach (var (jt, fp) in new[] { ("V_GROOVE", "laser_v_groove"), ("LAP_JOINT", "laser_lap"), ("FILLET_JOINT", "laser_fillet") })
            Check(vm.TriggerScan("wp1", 15.0, null, fp, jt) && fake.Sent.Last(x => x.Type == "SCAN_START").Payload["joint_type"]!.GetValue<string>() == jt, $"TriggerScan {jt}");
        var obs65 = new JsonArray(); for (int i = 0; i < 65; i++) obs65.Add(new JsonObject { ["obstacle_id"] = $"o{i}" });
        var obsNan = new JsonArray(new JsonObject { ["x"] = double.PositiveInfinity });
        Check(!vm.TriggerScan("wp1", 15.0, null, "../bad", null) &&
              !vm.TriggerScan("wp1", 15.0, null, null, "BUTT_BOGUS") &&
              !vm.TriggerScan("wp1", 15.0, null, "laser_lap", "V_GROOVE") &&
              !vm.TriggerScan("wp1", 15.0, obs65) &&
              !vm.TriggerScan("wp1", 15.0, obsNan), "TriggerScan client-side preset/jointType/64-obs/NaN guards");
    }

    private static void TestUnitSafetyInterlocksAndTwoStepAck()
    {
        long now = 1000;
        var fake = new FakeHmiTransport { Configured = false, RunnerState = "UNCONFIGURED", NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now, staleTimeoutMs: 300, keepaliveIntervalMs: 100);

        Check(!vm.IsSystemSafeReady && vm.SafetyBanner == PendantViewModel.UnknownCommsBanner && vm.EstopBadgeText == "UNKNOWN" && !vm.CanJog, "initial unknown");
        Check(vm.Connect("tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556") && vm.RefreshCatalogAndTools() && vm.SelectRobotModel("m1"), "commission m1");
        Check(vm.IsSystemSafeReady && vm.HasValidJointPose && Math.Abs(vm.JointDeg[0] - 90.0) < 1e-9 && Math.Abs(vm.TcpXyzMm[0] - 400.0) < 1e-9, "unit conversion");
        Check(vm.UpsertTool("torch_b", [0, 0, 150], [0, 0, 180], "t") && Math.Abs(fake.Sent.First(x => x.Type == "UPSERT_TOOL").Payload["tcp_rpy_rad"]![2]!.GetValue<double>() - Math.PI) < 1e-11, "deg->rad");

        // Button release, Released position, Panic squeeze, Focus loss, Mode switch, Disconnect, SAFETY_EVENT during active jog
        Check(!vm.PressJointJog(0, 5.0, 0.10), "jog blocked when deadman Released");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Check(vm.PressJointJog(0, 5.0, 0.10) && vm.IsJogActive, "jog starts");
        now += 110; vm.PollTelemetryCycle(); Check(fake.Sent.Any(x => x.Type == "JOG_KEEPALIVE"), "100ms keepalive");
        vm.ReleaseJog(); Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "ReleaseJog sends JOG_STOP");
        Check(vm.PressJointJog(0, 5.0, 0.10)); vm.SetDeadmanPosition(DeadmanSwitchPosition.Released); Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "Released cuts jog");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        fake.FailKeepaliveOnce = true; Check(vm.PressJointJog(0, 5.0, 0.10)); now += 110; vm.EvaluateWatchdogTick(); Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "keepalive fail cuts jog");
        Check(vm.PressJointJog(0, 5.0, 0.10)); vm.SetDeadmanPosition(DeadmanSwitchPosition.PanicPressed); Check(!vm.DeadmanEngaged && !vm.IsJogActive, "PanicPressed cuts jog");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled); Check(vm.PressCartesianJog(10.0, 0.0, 0.0, 0.10)); vm.OnWindowDeactivated();
        Check(vm.DeadmanPosition == DeadmanSwitchPosition.Released && !vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP", "focus loss cuts deadman & jog");
        vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled); Check(vm.PressJointJog(1, -3.0, 0.10));
        Check(vm.SetOperationMode("AUTO") && !vm.IsJogActive && !vm.CanJog && vm.SetOperationMode("MANUAL_T1") && vm.SetSpeedOverride(0.0) && vm.SpeedOverridePercent == 0, "AUTO & 0% override");

        // Disconnect while jogging sends JOG_STOP before closing; reconnect & test stale blackout + SAFETY_EVENT mid-jog + 2-step Ack
        Check(vm.PressJointJog(2, 2.0, 0.10) && vm.IsJogActive); vm.Disconnect();
        Check(!vm.IsJogActive && fake.Sent.Last().Type == "JOG_STOP" && vm.SafetyBanner == PendantViewModel.UnknownCommsBanner, "Disconnect sends JOG_STOP");
        Check(vm.Connect("tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556")); vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        vm.OperatorPhysicalCheckConfirmed = true; Check(!vm.OperatorPhysicalCheckConfirmed, "cannot pre-check in IDLE");
        Check(vm.PressJointJog(0, 3.0, 0.10)); now += 350; vm.PollTelemetryCycle(); Check(!vm.IsJogActive, "stale blackout cuts jog before refresh");

        Check(vm.PressJointJog(0, 3.0, 0.10) && vm.IsJogActive);
        fake.EstopActive = true; fake.DriveFaultActive = true; fake.RunnerState = "FAULT_LATCHED"; fake.ViolationCode = 1;
        fake.PubQueue.Enqueue(new IpcEnvelopeDto("ipc/1.0", "SAFETY_EVENT", "", now + 5, new JsonObject { ["severity"] = "CRITICAL", ["violation_code"] = 1, ["recovery_hint"] = "Release E-stop" }));
        now += 20; vm.PollTelemetryCycle();
        Check(!vm.IsJogActive && vm.RunnerState == "FAULT_LATCHED", "SAFETY_EVENT mid-jog cuts jog");
        vm.OperatorPhysicalCheckConfirmed = true; Check(!vm.OperatorPhysicalCheckConfirmed && !vm.CanAcknowledgeFault, "setter blocks pre-check while EstopActive");
        fake.EstopActive = false; now += 20; vm.PollTelemetryCycle();
        vm.OperatorPhysicalCheckConfirmed = true; Check(!vm.OperatorPhysicalCheckConfirmed && !vm.CanAcknowledgeFault, "setter blocks pre-check while DriveFaultActive");
        fake.DriveFaultActive = false; now += 20; vm.PollTelemetryCycle();
        vm.OperatorPhysicalCheckConfirmed = true; Check(vm.OperatorPhysicalCheckConfirmed && vm.CanAcknowledgeFault, "enabled when faults clear");
        fake.ViolationCode = 4; now += 20; vm.PollTelemetryCycle(); Check(!vm.OperatorPhysicalCheckConfirmed, "new violation_code clears pre-check");
        vm.OperatorPhysicalCheckConfirmed = true; fake.FailAckOnce = true;
        Check(!vm.AcknowledgeSafetyFault() && !vm.OperatorPhysicalCheckConfirmed && vm.RunnerState == "FAULT_LATCHED", "failed ack resets checkbox");
        vm.OperatorPhysicalCheckConfirmed = true; fake.FailIoAfterAckOnce = true;
        Check(!vm.AcknowledgeSafetyFault() && !vm.OperatorPhysicalCheckConfirmed && !vm.IsSystemSafeReady, "ack returns false if post-ack IO_STATE fails");
        fake.FailIoState = false; fake.RunnerState = "FAULT_LATCHED"; fake.ViolationCode = 4; now += 20; vm.PollTelemetryCycle();
        vm.OperatorPhysicalCheckConfirmed = true;
        Check(vm.AcknowledgeSafetyFault() && !vm.OperatorPhysicalCheckConfirmed && vm.IsSystemSafeReady && vm.RunnerState == "IDLE", "2-step ack succeeds");
    }

    private static void TestPropertyDeadmanKeepaliveInvariants()
    {
        var rng = new Random(0xE309A1); long now = 5000;
        JogSafetyGateState curGate = new(true, "MANUAL_T1", "IDLE", ConnectionFreshnessState.ConnectedFresh, true, false, false);
        JogDeadmanCoordinator? coordRef = null;
        var coord = new JogDeadmanCoordinator((type, _) =>
        {
            if (type == "JOG_KEEPALIVE") Check(coordRef!.DeadmanEngaged && curGate.PermitsActiveJog(coordRef.DeadmanPosition), "illegal JOG_KEEPALIVE");
            return new IpcEnvelopeDto("ipc/1.0", type + "_ACK", "p", now, new JsonObject { ["ok"] = true });
        }, () => now, 100);
        coordRef = coord;
        string[] modes = ["MANUAL_T1", "AUTO"], states = ["IDLE", "JOGGING", "FAULT_LATCHED", "HOMING"];
        ConnectionFreshnessState[] freshArr = [ConnectionFreshnessState.ConnectedFresh, ConnectionFreshnessState.StaleTelemetry, ConnectionFreshnessState.Disconnected];
        DeadmanSwitchPosition[] dmArr = [DeadmanSwitchPosition.Released, DeadmanSwitchPosition.CenterEnabled, DeadmanSwitchPosition.PanicPressed, (DeadmanSwitchPosition)99];
        for (int step = 0; step < 1200; step++)
        {
            now += rng.Next(-5, 140);
            curGate = new JogSafetyGateState(rng.Next(10) > 0, modes[rng.Next(modes.Length)], states[rng.Next(states.Length)],
                freshArr[rng.Next(freshArr.Length)], rng.Next(10) > 1, rng.Next(8) == 0, rng.Next(8) == 0);
            int act = rng.Next(6);
            if (act == 0) coord.SetDeadmanPosition(dmArr[rng.Next(dmArr.Length)], curGate);
            else if (act == 1 && coord.TryBeginJointJog(rng.Next(0, 6), 2.5, 0.10, curGate)) Check(coord.DeadmanEngaged && curGate.PermitsNewJog(coord.DeadmanPosition), "illegal jog start");
            else if (act == 2) coord.EndJogHold();
            else if (act == 3) coord.OnWindowDeactivated();
            else if (act == 4) coord.OnSafetyEventOrFault();
            coord.TickKeepalive(curGate);
            if (!coord.DeadmanEngaged || !curGate.PermitsActiveJog(coord.DeadmanPosition) || now < 0) Check(!coord.IsJogActive, "jog stayed active");
        }
    }

    private static void TestFuzzAndTimingBudget()
    {
        long now = 10000;
        var fake = new FakeHmiTransport { Connected = true, NowFunc = () => now };
        using var vm = new PendantViewModel(fake, () => now);
        vm.PollTelemetryCycle(); vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        fake.Joint0Rad = 1e308; now += 20; vm.PollTelemetryCycle();
        Check(!vm.HasValidJointPose && vm.IsSystemSafeReady, "1e308 radian overflow caught fail-closed without crashing PollTelemetryCycle");
        fake.Joint0Rad = 0.2;

        fake.Sent.Clear();
        var rng = new Random(0xE309F2);
        double[] weird = [double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0.0, -999.0, 999.0, 0.05];
        for (int i = 0; i < 1000; i++)
        {
            if (i == 500)
            {
                foreach (var (t, p) in fake.Sent)
                {
                    if (t == "JOG_JOINT") Check(p["joint_idx"]!.GetValue<int>() is >= 0 and <= 5 && p["speed_scale"]!.GetValue<double>() is > 0 and <= 0.10, "6-DOF fuzz sent bad JOG_JOINT");
                    if (t is "SELECT_ROBOT_MODEL" or "SET_POSITIONER_ANGLE" or "PLAN_RTCP_WELD_JOB") throw new InvalidOperationException("6-DOF fuzz sent forbidden cmd: " + t);
                }
                fake.Sent.Clear(); fake.EnableExtAxes = true; fake.ExtAxisCount = 2; fake.PosCalibVerified = true; fake.EnableWeldState = true; vm.PollTelemetryCycle();
            }
            if (vm.PressJointJog(rng.Next(-3, 9), weird[rng.Next(weird.Length)], weird[rng.Next(weird.Length)])) vm.ReleaseJog();
            if (vm.PressCartesianJog(weird[rng.Next(weird.Length)], 0.0, 0.0, weird[rng.Next(weird.Length)])) vm.ReleaseJog();
            _ = vm.SetSpeedOverride(weird[rng.Next(weird.Length)]);
            _ = vm.SelectRobotModel(i % 2 == 0 ? "CON" : "../bad");
            _ = vm.ConfigureWeave(i % 2 == 0 ? "FIGURE8" : "BOGUS", weird[rng.Next(weird.Length)], weird[rng.Next(weird.Length)], null, weird[rng.Next(weird.Length)]);
            _ = vm.PlanContinuousWeldJob(i % 2 == 0 ? "cont_f" : "../bad", [weird[rng.Next(weird.Length)], 0.0, 0.0], [1.0, 0.0, 0.0, 0.0],
                new JsonArray(new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = new JsonObject { ["pos_mm"] = new JsonArray(1.0, 2.0, 3.0), ["quat_wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0) }, ["v_max_mm_s"] = weird[rng.Next(weird.Length)] }),
                null, null, new JsonObject { ["f"] = weird[rng.Next(weird.Length)] });
            _ = vm.TriggerScan("wp_f", 15.0, new JsonArray(new JsonObject { ["v"] = weird[rng.Next(weird.Length)] }), i % 2 == 0 ? "laser_v_groove" : "../bad", i % 3 == 0 ? "LAP_JOINT" : "BAD");
            _ = vm.SetPositionerAngle(weird[rng.Next(weird.Length)], weird[rng.Next(weird.Length)], weird[rng.Next(weird.Length)]);
            _ = vm.StartPositionerCalibration(i % 2 == 0 ? "POSITIONER_BASE" : "BOGUS", weird[rng.Next(weird.Length)], rng.Next(-2, 40));
            _ = vm.RecordPositionerPoint([weird[rng.Next(weird.Length)], 0.0, 0.0], weird[rng.Next(weird.Length)], 0.0);
            _ = vm.PlanRtcpWeldJob(i % 2 == 0 ? "rtcp_f" : "CON", new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(weird[rng.Next(weird.Length)], 0.0, 0.0)), [0.0, 0.0, weird[rng.Next(weird.Length)]], weird[rng.Next(weird.Length)]);
            _ = vm.ConfigureSeamTracking(i % 2 == 0, i % 3 == 0 ? "v_groove" : "bogus", weird[rng.Next(weird.Length)], weird[rng.Next(weird.Length)], weird[rng.Next(weird.Length)]);
            fake.JobState = "EMPTY";
            fake.PubQueue.Enqueue(new IpcEnvelopeDto("ipc/1.0", "JOB_PROGRESS", "f", now, new JsonObject { ["job_id"] = 123, ["current_segment"] = -5 }));
            now += 5; vm.PollTelemetryCycle();
        }
        foreach (var (t, p) in fake.Sent)
        {
            if (t == "JOG_JOINT") Check(p["joint_idx"]!.GetValue<int>() is >= 0 and <= 7 && p["speed_scale"]!.GetValue<double>() is > 0 and <= 0.10, "8-DOF fuzz sent bad JOG_JOINT");
            if (t == "SET_POSITIONER_ANGLE") Check(double.IsFinite(p["e1_rad"]!.GetValue<double>()) && p["speed_scale"]!.GetValue<double>() is > 0 and <= 0.25, "8-DOF fuzz sent bad SET_POSITIONER_ANGLE");
            if (t == "START_POSITIONER_CALIB") Check(p["phase"]!.GetValue<string>() is "POSITIONER_BASE" or "WORKPIECE_FRAME" or "VERIFICATION", "8-DOF fuzz sent bad phase");
            if (t == "PLAN_RTCP_WELD_JOB") Check(p["job_id"]!.GetValue<string>() == "rtcp_f", "8-DOF fuzz sent bad rtcp job_id");
            if (t == "SELECT_ROBOT_MODEL") throw new InvalidOperationException("fuzz sent invalid model_id");
        }

        long tNow = 1000;
        var idleGate = new JogSafetyGateState(true, "MANUAL_T1", "IDLE", ConnectionFreshnessState.ConnectedFresh, true, false, false);
        var jogGate = idleGate with { RunnerState = "JOGGING" };
        var coord = new JogDeadmanCoordinator((_, _) => new IpcEnvelopeDto("ipc/1.0", "OK", "t", tNow, new JsonObject { ["ok"] = true }), () => tNow, 100);
        coord.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled, idleGate);
        Check(coord.TryBeginJointJog(0, 5.0, 0.10, idleGate) && coord.IsJogActive, "timing setup active jog");
        var samplesUs = new double[10000];
        for (int i = 0; i < samplesUs.Length; i++)
        {
            tNow += 20; long s0 = Stopwatch.GetTimestamp(); coord.TickKeepalive(jogGate); long s1 = Stopwatch.GetTimestamp();
            samplesUs[i] = ((s1 - s0) * 1_000_000.0) / Stopwatch.Frequency;
        }
        Array.Sort(samplesUs);
        double p50 = samplesUs[5000], p99 = samplesUs[9900];
        Console.WriteLine($"[E3U9_INTERLOCK_TIMING_US] p50_us={p50:F3} p99_us={p99:F3} keepalives={coord.KeepaliveSentCount}");
        Check(coord.IsJogActive && coord.KeepaliveSentCount >= 1900 && p99 < 250.0, "active interlock timing p99 & keepalives");
    }
}
