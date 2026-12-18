using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.MockServer;

public sealed partial class DeterministicMockCellState
{
    private sealed class ProgRec
    {
        public string Id = "", Name = "", Dialect = "KRL_SRC", Src = "", Dat = "", SkillJson = "", Sha = "";
        public ulong Rev = 1; public bool Archived, Deleted; public long UpdatedTs;
    }
    private sealed class RecipeRec
    {
        public int Slot; public string Id = "", DefaultWeave = ""; public double WireFeed = 5500, Voltage = 20.5, Current = 170, Speed = 14, CraterWf = 0, CraterV = 0;
        public ulong PreflowNs = 50_000_000, IgnNs = 100_000_000, CraterNs = 0, PostflowNs = 60_000_000, Rev; public bool Populated, Deleted;
    }
    private sealed class WeaveRec
    {
        public int Slot; public string Id = "", Pattern = "NONE"; public int Type; public double Amp, Wl = 10, Fig8 = 0.5;
        public double[] Lat = [0, 1, 0]; public ulong Rev; public bool Populated, Deleted;
    }

    private readonly object _sync = new();
    private readonly Dictionary<string, ProgRec> _progs = new(StringComparer.Ordinal);
    private readonly Dictionary<string, (string SnapSha, string ManSha)> _backups = new(StringComparer.Ordinal);
    private readonly RecipeRec[] _recipes = Enumerable.Range(0, 100).Select(i => new RecipeRec { Slot = i }).ToArray();
    private readonly WeaveRec[] _weaves = Enumerable.Range(0, 100).Select(i => new WeaveRec { Slot = i }).ToArray();
    private bool _configured, _isHomed, _estop, _driveFault, _drivePin, _driveLatched, _driveRun, _percOnline = true;
    private bool _bcoComplete, _arcCmd, _arcOn, _postflow, _powerLockedOff = true, _burstDryRun, _pausedInSeam, _weldIntAck, _overlapReady, _burstOwnsWeld;
    private bool _userSafClosed = true, _autExtEnabled, _beadRejectLatched, _hasBeadProposal, _bwdWarnAck, _bstepLeaseActive, _bcoReqForward;
    private string _modelId, _initModelId, _tcpId, _runnerState = "IDLE", _opMode = "MANUAL_T1", _jobState = "EMPTY", _jobId = "";
    private string _orchState = "IDLE", _stepMode = "GO", _bstepArrow = "HIDDEN", _lastClear = "PROGRAM_RESET", _burstFault = "";
    private string _zoneVerdict = "CLEAR", _autExtFault = "NONE", _beadStatus = "none", _beadPropId = "", _beadClass = "NONE", _beadReason = "NONE";
    private string _submitState = "DESELECTED", _activeRecipeId = "mig_mock_1", _weavePat = "NONE";
    private int _activeJoints, _armDof, _initActiveJoints, _initArmDof, _recordedWp, _violationCode, _violatedZoneId, _curSeg, _totSeg;
    private ushort _jointMask11, _initJointMask11;
    private double _speedOverride = 1.0, _weaveAmp, _weaveWl = 12.0;
    private ulong _fbSeq = 1, _progCatRev, _recipeCatRev, _weaveCatRev, _bstepMilestones, _bstepCursor, _bstepClears;
    private ulong _dinMask = 0, _doutMask, _submitOwnedMask, _submitOutVals = 0, _pubSeq;
    private long _tsMs = 1000; private uint _pc;
    private HmiUserRoleWire _role = HmiUserRoleWire.Operator;
    private SourceSpanDto _activeSpan = SourceSpanDto.Empty;
    private readonly double[] _q11 = new double[11], _qd11 = new double[11], _tcpXyz = [620.0, 0.0, 810.0], _tcpRpy = [0.0, 0.0, 0.0];
    public MockFaultInjector Faults { get; } = new();
    public DeterministicMockCellState(MockServerOptions? options = null)
    {
        var o = options ?? new MockServerOptions();
        (_configured, _modelId, _activeJoints, _armDof, _jointMask11) = SanitizeInitialMorphology(o);
        _isHomed = _configured && o.StartHomed; _initModelId = _modelId; _tcpId = o.InitialTcpId; _initActiveJoints = _activeJoints; _initArmDof = _armDof; _initJointMask11 = _jointMask11;
        (_backendKind, _driverFamily, _executionModel) = NormalizeMockBackend(o.BackendKind); _allowSeamOffset = o.AllowSeamOffset; InitControlAuthority(o);
        Faults.ScenarioChanged += ApplyFaultScenario;
    }

    public IpcEnvelopeDto HandleRequest(IpcEnvelopeDto req, out IReadOnlyList<IpcEnvelopeDto> pubEvents)
    {
        lock (_sync)
        {
            var evts = new List<IpcEnvelopeDto>(); pubEvents = evts;
            string sv = NegotiateSchemaV1(req.SchemaVersion);
            long ts = Faults.FreezeTelemetry ? _tsMs : (++_tsMs); CheckMastershipExpiryLocked(ts, evts);
            string t = req.Type, cid = req.CorrelationId; JsonObject p = req.Payload;
            IpcEnvelopeDto Ok(string rt, JsonObject b) { b["ok"] = true; return new(sv, rt, cid, ts, b); }
            IpcEnvelopeDto Err(string ec, string det) => new(sv, "ERROR", cid, ts, new JsonObject { ["ok"] = false, ["error_code"] = ec, ["detail"] = det });
            if (t != "ACKNOWLEDGE_SAFETY_FAULT" && (t.Contains("ESTOP") || t.Contains("E_STOP") || t.Contains("BYPASS") || t.Contains("SHIELD") || t.Contains("FAULT") || t == "OVERRIDE_SAFETY"))
                return Err("FORBIDDEN_SAFETY_OVERRIDE", "hardware_safety_owned");
            if (!ControlAuthorityCodec.IsEmergencyStopCommand(t, p) && TryHandleControlAuthority(req, ts, evts, Ok, Err, out var authReply)) return authReply;

            if (t == "PING") return Ok("PONG", new JsonObject { ["status"] = "PONG" });
            if (t == "HELLO") return Ok("HELLO_ACK", BuildHelloAckPayload(sv, req.SchemaVersion));
            if (t == "GET_CONTROLLER_CAPABILITIES") return Ok("CONTROLLER_CAPABILITIES", BuildControllerCapabilitiesPayload());
            if (t == "GET_STATUS") return Ok("STATUS", BuildStatusPayload());
            if (t == "GET_IO_STATE") return !_configured ? Err("NOT_READY", "unconfigured") : Ok("IO_STATE", new JsonObject { ["configured"] = true, ["is_homed"] = _isHomed, ["estop_active"] = _estop, ["drive_fault_active"] = _driveFault, ["drive_fault_pin_active"] = _drivePin, ["drive_fault_latched"] = _driveLatched, ["drive_running"] = _driveRun, ["last_feedback_seq"] = Faults.FreezeTelemetry ? _fbSeq : ++_fbSeq, ["safety_verdict"] = (_estop || _driveFault || _runnerState == "FAULT_LATCHED") ? 2 : 0, ["violation_code"] = _violationCode });
            if (t == "GET_JOINT_POSITIONS") return !_configured ? Err("NOT_READY", "unconfigured") : Ok("JOINT_POSITIONS", BuildJointPositionsPayload());
            if (t == "GET_WELD_STATE") return !_configured ? Err("NOT_READY", "unconfigured") : Ok("WELD_STATE", BuildWeldStatePayload());
            if (t == "GET_STAGED_WELD_JOB") return Ok("STAGED_WELD_JOB", BuildStagedWeldJobPayload());
            if (t == "IMPORT_WELD_JOB") return HandleImportWeldJob(p, Ok, Err);
            if (t == "GET_SCAN_STATE") return Ok("SCAN_STATE", BuildScanPayload());
            if (t == "GET_DATAPLANE_STATE") return Ok("DATAPLANE_STATE", BuildDataPlanePayload());
            if (t == "GET_EXTERNAL_AXES") return Ok("EXTERNAL_AXES_STATE", BuildExtAxesPayload());
            if (t == "GET_SEAM_TRACKING_STATE") return Ok("SEAM_TRACKING_STATE", BuildSeamTrackPayload());
            if (t == "GET_WORKCELL_6D_STATE") return Ok("WORKCELL_6D_STATE", BuildWorkcell6dPayload());
            if (t == "GET_MULTISEAM_CAD_ZONE_STATE") return Ok("MULTISEAM_CAD_ZONE_STATE", BuildMultiSeamZonePayload());
            if (t == "GET_WAVE7_CELL_SPLINE_STATE") return Ok("WAVE7_CELL_SPLINE_STATE", BuildWave7Payload());
            if (t == "GET_WAVE8_CELL_OPS_STATE") return Ok("WAVE8_CELL_OPS_STATE", BuildWave8Payload());
            if (t == "GET_RT_QUALIFICATION_SNAPSHOT") return Ok("RT_QUALIFICATION_SNAPSHOT", new JsonObject { ["host_os"] = "windows-mock", ["kernel_release"] = "sim-0.1.0", ["preempt_rt_detected"] = false, ["mlockall_active"] = false, ["rt_priority_active"] = false, ["hard_rt_qualified"] = false, ["timing_tier_passed"] = true, ["failure_mask"] = 1UL, ["failure_count"] = 1UL, ["total_cycles"] = _fbSeq, ["sample_count"] = _fbSeq, ["overrun_cycles"] = 0UL, ["p50_period_ns"] = 1_000_000UL, ["p99_period_ns"] = 1_010_000UL, ["p99_jitter_ns"] = 10_000UL, ["max_jitter_ns"] = 20_000UL, ["p99_work_ns"] = 12_000UL, ["max_work_ns"] = 25_000UL });
            if (t == "GET_ROBOT_CATALOG") return Ok("ROBOT_CATALOG", new JsonObject { ["active_model_id"] = _configured ? _modelId : "", ["models"] = new JsonArray(new JsonObject { ["model_id"] = _modelId, ["robot_name"] = _modelId, ["num_joints"] = _activeJoints, ["arm_dof"] = _armDof, ["num_external_axes"] = _activeJoints - _armDof, ["joint_kind_mask11"] = (int)_jointMask11 }, new JsonObject { ["model_id"] = "ndof_gantry_ppprr_5dof", ["robot_name"] = "ndof_gantry_ppprr_5dof", ["num_joints"] = 5, ["arm_dof"] = 5, ["num_external_axes"] = 0, ["joint_kind_mask11"] = 7 }) });
            if (t == "GET_TOOL_LIST") return Ok("TOOL_LIST", new JsonObject { ["revision"] = 1UL, ["active_tcp_id"] = _tcpId, ["tools"] = new JsonArray(new JsonObject { ["tcp_id"] = _tcpId, ["frame_id"] = "base", ["description"] = "Mock Torch", ["tcp_xyz_mm"] = Arr3(0, 0, 100), ["tcp_rpy_rad"] = Arr3(0, 0, 0), ["is_active"] = true, ["compatible_with_active_robot"] = true }) });
            if (t == "GET_CALIBRATION_STATE") return Ok("CALIBRATION_STATE", new JsonObject { ["configured"] = _configured, ["tcp_active"] = false, ["tcp_id"] = _tcpId, ["tcp_points_recorded"] = 0, ["last_tcp_valid"] = true, ["last_tcp_xyz_mm"] = Arr3(0, 0, 100), ["last_tcp_rms_mm"] = 0.02, ["base_active"] = false, ["base_frame_id"] = "", ["base_points_recorded"] = 0, ["frame_revision"] = 1UL });

            if (t == "SELECT_ROBOT_MODEL")
            {
                string mid = Str(p, "model_id", _modelId), tcp = Str(p, "tcp_id", _tcpId); if (!IsValidModelSelectionIds(mid, tcp)) return Err("INVALID_PAYLOAD", "invalid_model_or_tcp_id");
                _modelId = mid; _tcpId = tcp; _configured = _isHomed = true;
                Array.Clear(_q11); Array.Clear(_qd11);
                if (mid.Contains("5dof_e1", StringComparison.OrdinalIgnoreCase)) { _activeJoints = 6; _armDof = 5; _jointMask11 = 0b111; }
                else if (mid.Contains("pos2", StringComparison.OrdinalIgnoreCase) || mid.Contains("8axis", StringComparison.OrdinalIgnoreCase)) { _activeJoints = 8; _armDof = 6; _jointMask11 = 0; }
                else if (mid.Contains("gantry", StringComparison.OrdinalIgnoreCase)) { _activeJoints = _armDof = 5; _jointMask11 = 0b111; }
                else if (mid.Contains("scara", StringComparison.OrdinalIgnoreCase)) { _activeJoints = _armDof = 4; _jointMask11 = 0b1000; }
                else if (mid.Contains("cobot", StringComparison.OrdinalIgnoreCase)) { _activeJoints = _armDof = 7; _jointMask11 = 0; }
                else if (mid.Contains("workcell", StringComparison.OrdinalIgnoreCase)) { _activeJoints = 9; _armDof = 6; _jointMask11 = 1 << 6; }
                else if (mid == _initModelId) { _activeJoints = _initActiveJoints; _armDof = _initArmDof; _jointMask11 = _initJointMask11; }
                else { _activeJoints = _armDof = 6; _jointMask11 = 0; }
                ClearBstep("ROBOT_MODEL_CHANGE");
                ClearStagedWeldJob(resetJobState: true);
                return Ok("SELECT_ROBOT_MODEL_ACK", new JsonObject { ["model_id"] = _modelId, ["robot_name"] = _modelId, ["tcp_id"] = _tcpId });
            }
            if (t == "START_HOMING") { if (IsMotionBlocked()) return Err("FAULT_LATCHED", "homing_blocked"); _isHomed = true; _runnerState = "IDLE"; return Ok("HOMING_STATE", new JsonObject { ["is_homed"] = true, ["homing_active"] = false, ["runner_state"] = "IDLE" }); }
            if (t == "STOP_HOMING") { if (!_configured) return Err("NOT_READY", "unconfigured"); if (_runnerState == "FAULT_LATCHED") return Err("FAULT_LATCHED", "FAULT_LATCHED"); return Ok("HOMING_STATE", new JsonObject { ["is_homed"] = _isHomed, ["homing_active"] = false, ["runner_state"] = _runnerState }); }
            if (t == "SET_OPERATION_MODE")
            {
                if (!IpcCodec.TryParseOperatingMode(Str(p, "mode", ""), out var m)) return Err("INVALID_PAYLOAD", "unknown_mode");
                _opMode = IpcCodec.ToWireString(m);
                if (m is CellOperatingMode.Auto or CellOperatingMode.AutExt) ClearBstep("MODE_TO_AUTO_OR_EXT");
                return Ok("OPERATION_MODE_CHANGED", new JsonObject { ["operation_mode"] = _opMode });
            }
            if (t == "SET_SPEED_OVERRIDE")
            {
                if (!Num(p, "override_pct", out double ov) || ov is < 0.0 or > 1.0) return Err("INVALID_PAYLOAD", "invalid_override");
                _speedOverride = ov; return Ok("SPEED_OVERRIDE_ACK", new JsonObject { ["override_pct"] = ov });
            }
            if (t == "ACKNOWLEDGE_SAFETY_FAULT")
            {
                if (!Bool(p, "operator_confirmed", false)) return Err("INVALID_PAYLOAD", "operator_confirmation_required");
                if (_estop || _drivePin) return Err("FAULT_LATCHED", "hardware_pin_active");
                _driveFault = _driveLatched = false; _violationCode = 0; _runnerState = "IDLE";
                return Ok("FAULT_ACKNOWLEDGED", new JsonObject { ["runner_state"] = _runnerState, ["job_state"] = _jobState, ["is_homed"] = _isHomed });
            }
            if (t is "JOG_JOINT" or "JOG_CARTESIAN")
            {
                if (IsMotionBlocked()) return Err("FAULT_LATCHED", "motion_blocked");
                if (_opMode != "MANUAL_T1") return Err("MODE_FORBIDDEN", "not_t1");
                if (t == "JOG_JOINT")
                {
                    int idx = Int(p, "joint_idx", -1); if (idx < 0 || idx >= _activeJoints || !Num(p, "delta_rad", out double d)) return Err("INVALID_PAYLOAD", "invalid_jog");
                    _q11[idx] += d; _runnerState = "JOGGING"; _driveRun = true;
                    return Ok("JOG_JOINT_ACK", new JsonObject { ["joint_idx"] = idx, ["applied_delta_rad"] = d, ["safety_verdict"] = "ACCEPT" });
                }
                if (!Num(p, "dx_mm", out double dx) || !Num(p, "dy_mm", out double dy) || !Num(p, "dz_mm", out double dz)) return Err("INVALID_PAYLOAD", "invalid_jog");
                _tcpXyz[0] += dx; _tcpXyz[1] += dy; _tcpXyz[2] += dz; _runnerState = "JOGGING"; _driveRun = true;
                return Ok("JOG_CARTESIAN_ACK", new JsonObject { ["dx_mm"] = dx, ["dy_mm"] = dy, ["dz_mm"] = dz, ["safety_verdict"] = "ACCEPT" });
            }
            if (t == "JOG_KEEPALIVE") return HandleJogKeepaliveLocked(p, Ok, Err);
            if (t is "JOG_STOP" or "DISARM_VLA_STREAM") { if (_runnerState != "FAULT_LATCHED") _runnerState = "IDLE"; _driveRun = _bstepLeaseActive = false; return t == "JOG_STOP" ? Ok("JOG_STOP_ACK", new JsonObject { ["runner_state"] = _runnerState }) : Ok("VLA_STREAM_DISARMED", new JsonObject { ["armed"] = false }); }
            if (t == "RECORD_WAYPOINT") return Ok("WAYPOINT_RECORDED", new JsonObject { ["recorded_waypoints"] = ++_recordedWp });
            if (t == "SAVE_TEACH_PATH") { string jid = Str(p, "job_id", "job_1"); if (Bool(p, "clear_after_save", false)) _recordedWp = 0; return Ok("TEACH_PATH_SAVED", new JsonObject { ["job_id"] = jid }); }
            if (t == "LOAD_JOB") { ClearStagedWeldJob(resetJobState: false); _jobId = Str(p, "job_id", "job_1"); _jobState = "PREFLIGHT_OK"; _totSeg = 2; _curSeg = 0; return Ok("JOB_LOADED", new JsonObject { ["job_id"] = _jobId, ["total_segments"] = _totSeg }); }
            if (t == "START_JOB")
            {
                if (IsMotionBlocked()) return Err("PREFLIGHT_FAILED", "safety_gate_blocked");
                if (_orchState == "LOADED_BCO_REQUIRED") return Err("MODE_FORBIDDEN", "BCO_REQUIRED");
                if (_orchState == "READY" && _opMode == "MANUAL_T1" && !_burstDryRun) return Err("MODE_FORBIDDEN", "live_weld_forbidden_in_t1");
                bool allowT1DryRun = false;
                if (p.TryGetPropertyValue("allow_t1_dry_run", out var t1Node))
                {
                    if (t1Node is not JsonValue t1v || !t1v.TryGetValue(out allowT1DryRun)) return Err("INVALID_PAYLOAD", "invalid_allow_t1_dry_run");
                }
                if (_orchState == "READY")
                {
                    _orchState = "RUNNING_BURST"; _jobState = "RUNNING"; _bstepMilestones = 10; _bstepArrow = "READY_AT_LINE";
                    _pausedInSeam = _weldIntAck = _overlapReady = false;
                    _burstOwnsWeld = true; _arcCmd = _arcOn = !_burstDryRun; _powerLockedOff = _burstDryRun; evts.Add(BuildBurstPubEvent(ts));
                }
                else
                {
                    if (!_configured || _jobState != "PREFLIGHT_OK") return Err("NOT_READY", "no_preflighted_job");
                    if (_hasStagedWeldJob)
                    {
                        if (string.IsNullOrWhiteSpace(_activeRecipeId)) return Err("NOT_READY", "weld_recipe_not_configured");
                        if (_opMode is not ("MANUAL_T1" or "AUTO")) return Err("MODE_FORBIDDEN", "weld_mode_forbidden");
                        if (_opMode == "MANUAL_T1" && !allowT1DryRun) return Err("MODE_FORBIDDEN", "weld_mode_forbidden");
                    }
                    _jobState = "COMPLETED"; _curSeg = _totSeg; _pausedInSeam = _weldIntAck = _overlapReady = false;
                }
                return Ok("JOB_STARTED", new JsonObject { ["job_id"] = _jobId, ["orchestrator_state"] = _orchState });
            }
            if (t == "PAUSE_JOB") { _orchState = "PAUSED"; _jobState = "PAUSED"; _arcCmd = _arcOn = _weldIntAck = _overlapReady = false; _pausedInSeam = _postflow = _burstOwnsWeld; evts.Add(BuildBurstPubEvent(ts)); return Ok("JOB_PAUSED", new JsonObject { ["job_id"] = _jobId, ["job_state"] = "PAUSED", ["orchestrator_state"] = _orchState }); }
            if (t == "RESUME_JOB") { if (IsMotionBlocked()) return Err("FAULT_LATCHED", "safety_gate_blocked"); if (_orchState != "PAUSED") return Err("MODE_FORBIDDEN", "not_paused"); if (_pausedInSeam && !_weldIntAck) return Err("MODE_FORBIDDEN", "WELD_INTERRUPT_ACK_REQUIRED"); _orchState = "RUNNING_BURST"; _jobState = "RUNNING"; _pausedInSeam = _weldIntAck = _overlapReady = false; evts.Add(BuildBurstPubEvent(ts)); return Ok("JOB_RESUMED", new JsonObject { ["job_id"] = _jobId, ["job_state"] = "RUNNING", ["orchestrator_state"] = _orchState }); }
            if (t == "STOP_JOB") { _orchState = "IDLE"; _jobState = "STOPPED"; _arcCmd = _arcOn = _postflow = _pausedInSeam = _weldIntAck = _overlapReady = _burstOwnsWeld = false; _powerLockedOff = true; return Ok("JOB_STOPPED", new JsonObject { ["job_id"] = _jobId, ["job_state"] = "STOPPED" }); }
            if (t == "WELD_ARC_STOP") { _arcCmd = _arcOn = false; _postflow = _powerLockedOff = true; return Ok("WELD_STATE", BuildWeldStatePayload()); }
            if (t == "SET_WELD_RECIPE") { _activeRecipeId = Str(p, "recipe_id", "mig_1"); return Ok("WELD_RECIPE_SET", new JsonObject { ["recipe_id"] = _activeRecipeId }); }
            if (t == "WEAVE_CONFIG") { _weavePat = Str(p, "pattern", "NONE"); _weaveAmp = Dbl(p, "amplitude_mm", 0); _weaveWl = Dbl(p, "wavelength_mm", 12); return Ok("WEAVE_CONFIG_SET", new JsonObject { ["weave_pattern"] = _weavePat }); }
            if (t == "ACK_BACKWARD_WARNING")
            {
                if (!Bool(p, "operator_confirmed", false)) return Err("INVALID_PAYLOAD", "operator_confirmation_required");
                if (_opMode != "MANUAL_T1") return Err("MODE_FORBIDDEN", "requires_t1");
                _bwdWarnAck = true; return Ok("BACKWARD_WARNING_ACKED", new JsonObject { ["job_id"] = _jobId, ["backward_warning_acked"] = true, ["bstep_arrow_state"] = _bstepArrow });
            }
            if (t == "CONFIGURE_SUBMIT_TASK")
            {
                ulong om = 0; if (p["rules"] is JsonArray ra) foreach (var rn in ra) if (rn is JsonObject ro && Int(ro, "target_out_pin", 0) is >= 1 and <= 64 and int pin) om |= 1UL << (pin - 1);
                _submitOwnedMask = om; _submitState = om != 0 ? "RUNNING" : "DESELECTED";
                return Ok("SUBMIT_TASK_CONFIGURED", new JsonObject { ["submit_out_mask64"] = _submitOwnedMask, ["submit_state"] = _submitState });
            }
            if (t == "REVIEW_BEAD_INSPECTION")
            {
                string dec = Str(p, "decision", "");
                if (dec == "ack_defect" && (_opMode != "MANUAL_T1" || !Bool(p, "operator_confirmed", false))) return Err("MODE_FORBIDDEN", "requires_t1_2step");
                _beadRejectLatched = _hasBeadProposal = false; _beadStatus = dec == "ack_defect" ? "defect_acked" : dec + "ed";
                return Ok("BEAD_INSPECTION_REVIEWED", new JsonObject { ["decision"] = dec, ["review_status"] = _beadStatus, ["rework_armed"] = false });
            }
            return HandleV11B1ToB4(t, p, ts, Ok, Err);
        }
    }

    private IpcEnvelopeDto HandleV11B1ToB4(string t, JsonObject p, long ts,
        Func<string, JsonObject, IpcEnvelopeDto> Ok, Func<string, string, IpcEnvelopeDto> Err)
    {
        if (t == "PROGRAM_CATALOG_LIST")
        {
            bool incDel = Bool(p, "include_deleted", false), incArch = Bool(p, "include_archived", true);
            var arr = new JsonArray(); foreach (var r in _progs.Values) if ((incDel || !r.Deleted) && (incArch || !r.Archived)) arr.Add(ProgJson(r));
            return Ok("PROGRAM_CATALOG", new JsonObject { ["revision"] = _progCatRev, ["programs"] = arr });
        }
        if (t == "PROGRAM_CATALOG_CREATE")
        {
            string pid = Str(p, "program_id", ""); if (!ScanSupervisionFormatter.IsSafeNonBaseId(pid, true)) return Err("INVALID_PAYLOAD", "invalid_program_id");
            if (_progs.TryGetValue(pid, out var ex) && !ex.Deleted) return Err("INVALID_PAYLOAD", "program_already_exists");
            var r = new ProgRec { Id = pid, Name = Str(p, "name", pid), Dialect = Str(p, "dialect", "KRL_SRC"), Src = Str(p, "src_source", "DEF MAIN()\nEND\n"), Dat = Str(p, "dat_source", ""), SkillJson = Str(p, "skill_flow_json", ""), Rev = ex is not null ? ex.Rev + 1 : 1, UpdatedTs = ts };
            r.Sha = ProgSha(r); _progs[pid] = r; _progCatRev++; return Ok("PROGRAM_CREATED", ProgJson(r));
        }
        if (t == "PROGRAM_CATALOG_DUPLICATE")
        {
            string sid = Str(p, "source_program_id", ""), tid = Str(p, "target_program_id", "");
            if (!_progs.TryGetValue(sid, out var s) || s.Deleted || !ScanSupervisionFormatter.IsSafeNonBaseId(tid, true)) return Err("INVALID_PAYLOAD", "invalid_duplicate");
            if (_progs.TryGetValue(tid, out var d) && !d.Deleted) return Err("INVALID_PAYLOAD", "target_exists");
            var cp = new ProgRec { Id = tid, Name = Str(p, "target_name", tid), Dialect = s.Dialect, Src = s.Src, Dat = s.Dat, SkillJson = s.SkillJson, Rev = d is not null ? d.Rev + 1 : 1, UpdatedTs = ts };
            cp.Sha = ProgSha(cp); _progs[tid] = cp; _progCatRev++; return Ok("PROGRAM_DUPLICATED", ProgJson(cp));
        }
        if (t == "PROGRAM_CATALOG_RENAME")
        {
            string pid = Str(p, "program_id", ""), npid = Str(p, "new_program_id", pid), nname = Str(p, "new_name", npid);
            if (!_progs.TryGetValue(pid, out var r) || r.Deleted || !ScanSupervisionFormatter.IsSafeNonBaseId(npid, true)) return Err("INVALID_PAYLOAD", "invalid_rename");
            if (npid == pid) { r.Name = nname; r.Rev++; r.UpdatedTs = ts; }
            else
            {
                if (_progs.TryGetValue(npid, out var dst) && !dst.Deleted) return Err("INVALID_PAYLOAD", "target_program_exists");
                r.Deleted = true; r.Rev++; var mv = new ProgRec { Id = npid, Name = nname, Dialect = r.Dialect, Src = r.Src, Dat = r.Dat, SkillJson = r.SkillJson, Sha = r.Sha, Rev = dst is not null ? dst.Rev + 1 : 1, UpdatedTs = ts }; _progs[npid] = mv; r = mv;
            }
            _progCatRev++; ClearBstep("PROGRAM_EDIT"); return Ok("PROGRAM_RENAMED", ProgJson(r));
        }
        if (t == "PROGRAM_CATALOG_DELETE")
        {
            string pid = Str(p, "program_id", ""); if (!_progs.TryGetValue(pid, out var r) || r.Deleted) return Err("INVALID_PAYLOAD", "program_not_found");
            if (p.ContainsKey("expected_revision") && U64(p, "expected_revision", ulong.MaxValue) != r.Rev) return Err("PREFLIGHT_STALE", "cas_revision_mismatch");
            r.Deleted = true; r.Rev++; _progCatRev++; ClearBstep("PROGRAM_EDIT");
            return Ok("PROGRAM_DELETED", new JsonObject { ["program_id"] = pid, ["deleted"] = true, ["saved_revision"] = r.Rev });
        }
        if (t == "PROGRAM_CATALOG_ARCHIVE")
        {
            string pid = Str(p, "program_id", ""); if (!_progs.TryGetValue(pid, out var r) || r.Deleted) return Err("INVALID_PAYLOAD", "program_not_found");
            r.Archived = Bool(p, "archived", true); r.Rev++; _progCatRev++;
            var o = ProgJson(r); o["archive_sha256"] = Sha256Hex($"{r.Id}:{r.Rev}:{r.Sha}"); return Ok("PROGRAM_ARCHIVED", o);
        }
        if (t == "PROGRAM_SOURCE_GET")
        {
            string pid = Str(p, "program_id", ""); if (!_progs.TryGetValue(pid, out var r) || r.Deleted) return Err("INVALID_PAYLOAD", "program_not_found");
            var o = ProgJson(r); o["src_source"] = r.Src; o["dat_source"] = r.Dat; o["skill_flow_json"] = r.SkillJson; return Ok("PROGRAM_SOURCE", o);
        }
        if (t == "PROGRAM_SOURCE_SAVE")
        {
            string pid = Str(p, "program_id", ""); ulong er = U64(p, "expected_revision", ulong.MaxValue);
            if (!_progs.TryGetValue(pid, out var r) || r.Deleted) return Err("INVALID_PAYLOAD", "program_not_found");
            if (er != r.Rev) return Err("PREFLIGHT_STALE", "cas_revision_mismatch");
            string ns = Str(p, "src_source", r.Src), nd = Str(p, "dat_source", r.Dat), nsf = Str(p, "skill_flow_json", r.SkillJson);
            string nsha = Sha256Hex(r.Dialect == "SKILL_FLOW_JSON" ? nsf : (nd + "\n---\n" + ns));
            if (p.ContainsKey("expected_sha256") && Str(p, "expected_sha256", "") != nsha) return Err("INVALID_PAYLOAD", "source_sha256_mismatch");
            r.Src = ns; r.Dat = nd; r.SkillJson = nsf; r.Sha = nsha; r.Rev++; r.UpdatedTs = ts; _progCatRev++; ClearBstep("PROGRAM_EDIT");
            return Ok("PROGRAM_SOURCE_SAVED", ProgJson(r));
        }
        if (t == "COMPILE_BURST_PROGRAM")
        {
            string pid = Str(p, "program_id", "inline_prog"); bool load = Bool(p, "load_into_orchestrator", false), bco = Bool(p, "bco_confirmed", false);
            bool hasInline = p.ContainsKey("src_source") || p.ContainsKey("skill_flow_json");
            bool isSf; string src, sha;
            if (!hasInline && p.ContainsKey("program_id"))
            {
                if (!_progs.TryGetValue(pid, out var pr) || pr.Deleted) return Err("INVALID_PAYLOAD", "NOT_FOUND:0:program_not_found");
                isSf = pr.Dialect == "SKILL_FLOW_JSON"; src = isSf ? pr.SkillJson : pr.Src; sha = pr.Sha;
            }
            else
            {
                string dial = Str(p, "dialect", p.ContainsKey("skill_flow_json") ? "SKILL_FLOW_JSON" : "KRL_SRC");
                if (dial is not ("KRL_SRC" or "SKILL_FLOW_JSON")) return Err("INVALID_PAYLOAD", "INVALID_ARGS:0:invalid_dialect");
                isSf = dial == "SKILL_FLOW_JSON"; src = isSf ? Str(p, "skill_flow_json", "") : Str(p, "src_source", "");
                sha = Sha256Hex(isSf ? src : (Str(p, "dat_source", "") + "\n---\n" + src));
            }
            if (src.Contains("WHILE TRUE", StringComparison.OrdinalIgnoreCase)) return Err("PREFLIGHT_FAILED", "UNBOUNDED_LOOP:2:while_true");
            if (load) { ClearStagedWeldJob(resetJobState: false); _jobId = pid; _bcoComplete = bco; _orchState = bco ? "READY" : "LOADED_BCO_REQUIRED"; _activeSpan = new(0, 1, 1, isSf ? SourceDialectKind.SkillFlowJson : SourceDialectKind.KrlSrc, 0, ""); }
            return Ok("BURST_PROGRAM_COMPILED", new JsonObject { ["program_id"] = pid, ["schema_version"] = "burst-ir/1.0", ["block_count"] = 2, ["isr_count"] = 0, ["source_sha256"] = sha, ["loaded"] = load });
        }
        if (t == "SELECT_PROGRAM_BCO")
        {
            bool bco = Bool(p, "bco_confirmed", false), only = Bool(p, "bco_confirm_only", false);
            if ((bco || only) && _opMode != "MANUAL_T1") return Err("MODE_FORBIDDEN", "bco_requires_t1");
            if (!only) { ClearStagedWeldJob(resetJobState: false); _jobId = Str(p, "program_id", "inline_prog"); _activeSpan = new(0, 1, 1, Str(p, "dialect", "KRL_SRC") == "SKILL_FLOW_JSON" ? SourceDialectKind.SkillFlowJson : SourceDialectKind.KrlSrc, 0, "n1"); }
            _bcoComplete = bco || only; _bcoReqForward = !_bcoComplete; _orchState = _bcoComplete ? "READY" : "LOADED_BCO_REQUIRED";
            return Ok("PROGRAM_BCO_SELECTED", new JsonObject { ["program_id"] = _jobId, ["bco_complete"] = _bcoComplete, ["orchestrator_state"] = _orchState, ["active_span"] = SpanJson(_activeSpan) });
        }
        if (t == "BLOCK_SELECT_LINE")
        {
            if (_opMode != "MANUAL_T1") return Err("MODE_FORBIDDEN", "block_select_requires_t1");
            ulong lnRaw = U64(p, "line_no", 0); if (lnRaw is 0 or > 1_000_000) return Err("INVALID_PAYLOAD", "invalid_line_no");
            uint ln = (uint)lnRaw;
            bool bco = Bool(p, "bco_confirmed", false); _pc = ln; _bcoComplete = bco; _orchState = bco ? "READY" : "LOADED_BCO_REQUIRED"; _activeSpan = _activeSpan with { LineNo = ln };
            return Ok("BLOCK_LINE_SELECTED", new JsonObject { ["program_id"] = _jobId, ["pc"] = _pc, ["bco_complete"] = _bcoComplete, ["orchestrator_state"] = _orchState, ["active_span"] = SpanJson(_activeSpan) });
        }
        if (t == "STEP_MODE_SET")
        {
            string raw = Str(p, "step_mode", "").TrimStart('#');
            if (raw is not ("GO" or "MSTEP" or "ISTEP" or "BSTEP")) return Err("INVALID_PAYLOAD", "invalid_step_mode");
            _stepMode = raw; return Ok("STEP_MODE_UPDATED", new JsonObject { ["step_mode"] = _stepMode });
        }
        if (t == "STEP_BACKWARD_HOLD_LEASE")
        {
            ulong lms = U64(p, "lease_ms", 200); double spd = Dbl(p, "speed_mm_s", 50.0);
            if (lms is 0 or > 250 || !double.IsFinite(spd) || spd is <= 0.0 or > 250.0) return Err("INVALID_PAYLOAD", "invalid_bstep_lease_or_speed");
            if (IsMotionBlocked()) return Err("FAULT_LATCHED", "motion_blocked");
            if (_opMode != "MANUAL_T1" || !_bwdWarnAck || _arcOn) return Err("MODE_FORBIDDEN", "bstep_precondition_failed");
            _bstepLeaseActive = true; _bstepArrow = "ACTIVE_RETRACING"; if (_bstepCursor < _bstepMilestones) _bstepCursor++;
            return Ok("BACKWARD_HOLD_LEASED", new JsonObject { ["at_trace_start"] = _bstepMilestones == 0, ["bstep_arrow_state"] = _bstepArrow, ["cursor_offset"] = _bstepCursor, ["milestone_count"] = _bstepMilestones, ["bco_required_for_forward"] = _bcoReqForward, ["active_span"] = SpanJson(_activeSpan) });
        }
        if (t == "GET_BACKWARD_TRACE_STATE")
            return Ok("BACKWARD_TRACE_STATE", new JsonObject { ["bstep_arrow_state"] = _bstepArrow, ["milestone_count"] = _bstepMilestones, ["cursor_offset"] = _bstepCursor, ["clear_count"] = _bstepClears, ["last_clear_reason"] = _lastClear, ["warning_acknowledged"] = _bwdWarnAck, ["lease_active"] = _bstepLeaseActive, ["bco_required_for_forward"] = _bcoReqForward, ["step_mode"] = _stepMode, ["active_span"] = SpanJson(_activeSpan) });
        if (t is "WELD_RECIPE_CATALOG_LIST" or "WELD_WEAVE_CATALOG_LIST")
        {
            bool incDel = Bool(p, "include_deleted", false), isR = t == "WELD_RECIPE_CATALOG_LIST"; var arr = new JsonArray();
            for (int s = 1; s <= 99; s++) if (isR ? (_recipes[s].Populated && (incDel || !_recipes[s].Deleted)) : (_weaves[s].Populated && (incDel || !_weaves[s].Deleted))) arr.Add(isR ? RecipeJson(_recipes[s]) : WeaveJson(_weaves[s]));
            return isR ? Ok("WELD_RECIPE_CATALOG", new JsonObject { ["revision"] = _recipeCatRev, ["recipes"] = arr }) : Ok("WELD_WEAVE_CATALOG", new JsonObject { ["revision"] = _weaveCatRev, ["weaves"] = arr });
        }
        if (t is "WELD_RECIPE_CATALOG_GET" or "WELD_WEAVE_CATALOG_GET")
        {
            int sl = Int(p, "slot", 0); if (sl is < 1 or > 99) return Err("INVALID_PAYLOAD", "invalid_slot");
            return t == "WELD_RECIPE_CATALOG_GET" ? (_recipes[sl].Populated && !_recipes[sl].Deleted ? Ok("WELD_RECIPE_ENTRY", RecipeJson(_recipes[sl])) : Err("INVALID_PAYLOAD", "recipe_slot_not_found")) : (_weaves[sl].Populated && !_weaves[sl].Deleted ? Ok("WELD_WEAVE_ENTRY", WeaveJson(_weaves[sl])) : Err("INVALID_PAYLOAD", "weave_slot_not_found"));
        }
        if (t == "WELD_RECIPE_CATALOG_UPSERT")
        {
            int sl = Int(p, "slot", 0); if (sl is < 1 or > 99) return Err("INVALID_PAYLOAD", "invalid_slot");
            var cur = _recipes[sl]; if (p.ContainsKey("expected_revision") && U64(p, "expected_revision", ulong.MaxValue) != cur.Rev) return Err("PREFLIGHT_STALE", "cas_revision_mismatch");
            string dw = Str(p, "default_weave_id", ""); if (dw.Length > 0 && !_weaves.Any(w => w.Populated && !w.Deleted && w.Id == dw)) return Err("PREFLIGHT_FAILED", "unknown_default_weave_id");
            double wf = p.ContainsKey("wire_feed_mm_min") ? Dbl(p, "wire_feed_mm_min", 0) : Dbl(p, "wire_speed_m_min", 0) * 1000.0, v = Dbl(p, "voltage_v", 0), curA = Dbl(p, "current_a", 0), spd = Dbl(p, "travel_speed_mm_s", 0);
            if (wf <= 0 || v <= 0 || curA <= 0 || spd <= 0) return Err("INVALID_PAYLOAD", "invalid_recipe_parameters");
            cur.Id = Str(p, "recipe_id", $"nabot_r{sl}"); cur.DefaultWeave = dw; cur.WireFeed = wf; cur.Voltage = v; cur.Current = curA; cur.Speed = spd; cur.Populated = true; cur.Deleted = false; cur.Rev++; _recipeCatRev++;
            return Ok("WELD_RECIPE_UPSERTED", RecipeJson(cur));
        }
        if (t == "WELD_WEAVE_CATALOG_UPSERT")
        {
            int sl = Int(p, "slot", 0); if (sl is < 1 or > 99) return Err("INVALID_PAYLOAD", "invalid_slot");
            var cur = _weaves[sl]; if (p.ContainsKey("expected_revision") && U64(p, "expected_revision", ulong.MaxValue) != cur.Rev) return Err("PREFLIGHT_STALE", "cas_revision_mismatch");
            string wid = Str(p, "weave_id", $"nabot_w{sl}"); if (!ScanSupervisionFormatter.IsSafeNonBaseId(wid, true) || _weaves.Any(w => w.Slot != sl && w.Populated && !w.Deleted && w.Id == wid)) return Err("INVALID_PAYLOAD", "invalid_or_duplicate_weave_id");
            if (cur.Populated && !cur.Deleted && cur.Id != wid && _recipes.Any(r => r.Populated && !r.Deleted && r.DefaultWeave == cur.Id)) return Err("PREFLIGHT_FAILED", "weave_referenced_by_recipe");
            int wt = 0; string pat = "NONE"; bool hasWt = p.ContainsKey("weave_type"), hasPat = p.ContainsKey("pattern");
            if (hasWt) { wt = Int(p, "weave_type", -1); if (wt is < 0 or > 2) return Err("INVALID_PAYLOAD", "invalid_nabot_weave_type_0_1_2"); pat = wt == 0 ? "NONE" : (wt == 2 ? "SINUSOIDAL" : "TRIANGULAR"); }
            if (hasPat)
            {
                string ps = Str(p, "pattern", "");
                if (ps is not ("NONE" or "TRIANGULAR" or "SINUSOIDAL" or "LINEAR" or "CIRCULAR" or "FIGURE8" or "CRESCENT")) return Err("INVALID_PAYLOAD", "invalid_weave_pattern");
                int derivedWt = ps == "NONE" ? 0 : (ps == "SINUSOIDAL" ? 2 : 1);
                if (hasWt && derivedWt != wt) return Err("INVALID_PAYLOAD", "weave_type_pattern_mismatch");
                wt = derivedWt; pat = ps;
            }
            double amp = pat == "NONE" ? 0.0 : 1.5, wl = 10.0, f8 = 0.5; double[] lat = [0.0, 1.0, 0.0];
            if ((p.ContainsKey("amplitude_mm") && !Num(p, "amplitude_mm", out amp)) || (p.ContainsKey("wavelength_mm") && !Num(p, "wavelength_mm", out wl)) ||
                (p.ContainsKey("figure8_ratio") && !Num(p, "figure8_ratio", out f8)) || !OptLat(p, ref lat) ||
                amp is < 0.0 or > 25.0 || wl <= 0.0 || f8 is < 0.0 or > 1.0 || (pat == "FIGURE8" && f8 <= 0.0) ||
                (pat != "NONE" && (amp <= 0.0 || wl is < 2.0 or > 500.0))) return Err("INVALID_PAYLOAD", "invalid_weave_parameters");
            cur.Id = wid; cur.Type = wt; cur.Pattern = pat; cur.Amp = amp; cur.Wl = wl; cur.Fig8 = f8; cur.Lat = lat; cur.Populated = true; cur.Deleted = false; cur.Rev++; _weaveCatRev++;
            return Ok("WELD_WEAVE_UPSERTED", WeaveJson(cur));
        }
        if (t is "WELD_RECIPE_CATALOG_DELETE" or "WELD_WEAVE_CATALOG_DELETE")
        {
            int sl = Int(p, "slot", 0); if (sl is < 1 or > 99) return Err("INVALID_PAYLOAD", "invalid_slot");
            if (t == "WELD_RECIPE_CATALOG_DELETE")
            {
                var c = _recipes[sl]; if (!c.Populated || c.Deleted) return Err("INVALID_PAYLOAD", "recipe_slot_not_found");
                if (p.ContainsKey("expected_revision") && U64(p, "expected_revision", ulong.MaxValue) != c.Rev) return Err("PREFLIGHT_STALE", "cas_revision_mismatch");
                c.Deleted = true; c.Rev++; _recipeCatRev++; return Ok("WELD_RECIPE_DELETED", new JsonObject { ["slot"] = sl, ["deleted"] = true, ["saved_revision"] = c.Rev });
            }
            var w = _weaves[sl]; if (!w.Populated || w.Deleted) return Err("INVALID_PAYLOAD", "weave_slot_not_found");
            if (p.ContainsKey("expected_revision") && U64(p, "expected_revision", ulong.MaxValue) != w.Rev) return Err("PREFLIGHT_STALE", "cas_revision_mismatch");
            if (_recipes.Any(r => r.Populated && !r.Deleted && r.DefaultWeave == w.Id)) return Err("PREFLIGHT_FAILED", "weave_referenced_by_recipe");
            w.Deleted = true; w.Rev++; _weaveCatRev++; return Ok("WELD_WEAVE_DELETED", new JsonObject { ["slot"] = sl, ["deleted"] = true, ["saved_revision"] = w.Rev });
        }
        if (t == "WELD_SET_DRY_RUN") { _burstDryRun = Bool(p, "dry_run", false); return Ok("WELD_DRY_RUN_UPDATED", new JsonObject { ["dry_run"] = _burstDryRun }); }
        if (t == "WELD_ACK_INTERRUPT") { if (!Bool(p, "operator_confirmed", false)) return Err("INVALID_PAYLOAD", "operator_confirmation_required"); _weldIntAck = true; if (Bool(p, "prepare_overlap_restart", false)) _overlapReady = true; return Ok("WELD_INTERRUPT_ACKED", new JsonObject { ["paused_in_seam"] = _pausedInSeam, ["weld_interrupt_acked"] = _weldIntAck, ["seam_overlap_restart_ready"] = _overlapReady }); }
        if (t == "GET_CALLER_STACK") return Ok("CALLER_STACK", new JsonObject { ["program_id"] = _jobId, ["orchestrator_state"] = _orchState, ["pc"] = _pc, ["frames"] = new JsonArray() });
        if (t == "GET_INTERRUPT_TABLE") return Ok("INTERRUPT_TABLE", new JsonObject { ["entries"] = new JsonArray() });
        if (t == "GET_DIGITAL_IO_BANK") return Ok("DIGITAL_IO_BANK", new JsonObject { ["digital_in_mask64"] = _dinMask, ["digital_out_mask64"] = (_doutMask & ~_submitOwnedMask) | (_submitOutVals & _submitOwnedMask), ["robot_out_mask64"] = _doutMask, ["submit_owned_out_mask64"] = _submitOwnedMask, ["submit_out_values_mask64"] = _submitOutVals, ["submit_state"] = _submitState });
        if (t == "SET_DIGITAL_OUTPUT_SAFE")
        {
            int pin = Int(p, "pin", 0); if (pin is < 1 or > 64) return Err("INVALID_PAYLOAD", "invalid_pin");
            if (_opMode is "AUTO" or "EXT") return Err("MODE_FORBIDDEN", "manual_mode_required");
            if (((_submitOwnedMask >> (pin - 1)) & 1UL) != 0) return Err("PREFLIGHT_FAILED", "submit_owned_output_pin");
            bool val = Bool(p, "value", false); if (val) _doutMask |= 1UL << (pin - 1); else _doutMask &= ~(1UL << (pin - 1));
            return Ok("DIGITAL_OUTPUT_UPDATED", new JsonObject { ["pin"] = pin, ["value"] = val, ["digital_out_mask64"] = (_doutMask & ~_submitOwnedMask) | (_submitOutVals & _submitOwnedMask) });
        }
        if (t == "AUTH_SWITCH_USER_ROLE")
        {
            string rs = Str(p, "role", ""), pc = Str(p, "passcode", "");
            if (rs == "OPERATOR") _role = HmiUserRoleWire.Operator;
            else if (rs == "EXPERT" && pc == "kuka_expert") _role = HmiUserRoleWire.Expert;
            else if (rs == "ADMIN" && pc == "kuka_admin") _role = HmiUserRoleWire.SafetyAdmin;
            else return Err(rs is "EXPERT" or "ADMIN" ? "MODE_FORBIDDEN" : "INVALID_PAYLOAD", "invalid_role_credentials");
            return Ok("USER_ROLE_SWITCHED", new JsonObject { ["user_role"] = IpcCodec.ToWireString(_role) });
        }
        if (t == "CREATE_CONTROLLER_BACKUP")
        {
            string bid = Str(p, "backup_id", "backup_01"); if (!ScanSupervisionFormatter.IsSafeNonBaseId(bid, true)) return Err("INVALID_PAYLOAD", "invalid_backup_id");
            string ssha = Sha256Hex($"{{\"progs\":{_progs.Count},\"rev\":{_progCatRev}}}"), msha = Sha256Hex($"{bid}:{ssha}");
            _backups[bid] = (ssha, msha); return Ok("CONTROLLER_BACKUP_CREATED", new JsonObject { ["backup_id"] = bid, ["snapshot_sha256"] = ssha, ["manifest_sha256"] = msha });
        }
        if (t == "RESTORE_CONTROLLER_BACKUP")
        {
            string bid = Str(p, "backup_id", ""); if (!_backups.TryGetValue(bid, out var bk)) return Err("IO_ERROR", "backup_not_found");
            if (_role == HmiUserRoleWire.Operator || _opMode != "MANUAL_T1") return Err("MODE_FORBIDDEN", "restore_requires_expert_admin_t1");
            if (p.ContainsKey("expected_manifest_sha256") && Str(p, "expected_manifest_sha256", "") != bk.ManSha) return Err("PREFLIGHT_FAILED", "manifest_sha256_mismatch");
            ClearBstep("PROGRAM_EDIT"); return Ok("CONTROLLER_BACKUP_RESTORED", new JsonObject { ["backup_id"] = bid, ["snapshot_sha256"] = bk.SnapSha, ["restored"] = true });
        }
        return Err("UNSUPPORTED_COMMAND", t);
    }

    public IpcEnvelopeDto BuildSafetyEvent(int vcode, string name)
    { lock (_sync) return new(IpcCodec.SchemaV10, "SAFETY_EVENT", "", ++_tsMs, new JsonObject { ["severity"] = "CRITICAL", ["code"] = name, ["violation_code"] = vcode, ["action_taken"] = "HOLD", ["recovery_hint"] = "Clear fault then acknowledge" }); }
    public IpcEnvelopeDto BuildBurstPubEvent(long tsMs = 0)
    { lock (_sync) { var pl = BuildStatusPayload(); pl["ok"] = true; return new(IpcCodec.SchemaV10, "STATUS", $"evt-burst-{++_pubSeq}", tsMs > 0 ? tsMs : ++_tsMs, pl); } }

    private void ApplyFaultScenario(MockFaultScenario sc)
    {
        lock (_sync)
        {
            _estop = sc == MockFaultScenario.EstopActive; _drivePin = _driveLatched = _driveFault = sc == MockFaultScenario.DriveFault;
            _zoneVerdict = sc == MockFaultScenario.ZoneViolation ? "CARTESIAN_ZONE_VIOLATION" : "CLEAR"; _violatedZoneId = sc == MockFaultScenario.ZoneViolation ? 1 : 0;
            _percOnline = sc != MockFaultScenario.PerceptionOfflineF068;
            _beadRejectLatched = sc == MockFaultScenario.BeadReject; _beadStatus = sc == MockFaultScenario.BeadReject ? "proposal" : "none";
            _beadPropId = sc == MockFaultScenario.BeadReject ? "bp_mock_1" : ""; _beadClass = sc == MockFaultScenario.BeadReject ? "REJECT_DEFECT" : "NONE"; _beadReason = sc == MockFaultScenario.BeadReject ? "UNDERCUT_MOCK" : "NONE";
            _userSafClosed = sc != MockFaultScenario.AutExtSafeStop; _autExtEnabled = sc == MockFaultScenario.AutExtSafeStop; _autExtFault = sc == MockFaultScenario.AutExtSafeStop ? "USER_SAF_OPEN" : "NONE";
            if (sc is MockFaultScenario.EstopActive or MockFaultScenario.DriveFault or MockFaultScenario.ZoneViolation or MockFaultScenario.BeadReject or MockFaultScenario.AutExtSafeStop or MockFaultScenario.Stop2PathBrake)
            { _arcCmd = _arcOn = _driveRun = _bstepLeaseActive = false; _powerLockedOff = true; }
            if (sc == MockFaultScenario.AutExtSafeStop) { _opMode = "EXT"; _runnerState = "IDLE"; }
            if (sc == MockFaultScenario.Stop2PathBrake) { _orchState = "PAUSED"; _postflow = _pausedInSeam = true; _weldIntAck = _overlapReady = false; }
            if (sc is MockFaultScenario.EstopActive or MockFaultScenario.DriveFault) { _runnerState = "FAULT_LATCHED"; _violationCode = sc == MockFaultScenario.EstopActive ? 1 : 2; if (_jobState == "RUNNING") _jobState = "FAULTED"; }
            else { _runnerState = "IDLE"; _violationCode = 0; if (sc == MockFaultScenario.None) { _orchState = "IDLE"; _arcCmd = _arcOn = _postflow = _pausedInSeam = _weldIntAck = _overlapReady = _bstepLeaseActive = _burstOwnsWeld = false; _powerLockedOff = true; _opMode = "MANUAL_T1"; } }
        }
    }

    private bool IsMotionBlocked() => _estop || _driveFault || _runnerState == "FAULT_LATCHED" || _zoneVerdict != "CLEAR" || _beadRejectLatched || !_userSafClosed;

    private JsonObject BuildStatusPayload() { var pl = new JsonObject { ["configured"] = _configured, ["is_homed"] = _isHomed, ["speed_override"] = _speedOverride, ["runner_state"] = _runnerState, ["operation_mode"] = _opMode, ["job_state"] = _jobState, ["job_id"] = _jobId, ["current_segment"] = _curSeg, ["total_segments"] = _totSeg, ["recorded_waypoints"] = _recordedWp, ["last_violation_code"] = _violationCode, ["active_span"] = SpanJson(_activeSpan), ["bstep_arrow_state"] = _bstepArrow, ["orchestrator_state"] = _orchState, ["step_mode"] = _stepMode, ["bco_complete"] = _bcoComplete, ["arc_enable_cmd"] = _arcCmd, ["postflow_gas_active"] = _postflow, ["power_source_locked_off"] = _powerLockedOff, ["burst_dry_run"] = _burstDryRun, ["paused_in_seam"] = _pausedInSeam, ["weld_interrupt_acked"] = _weldIntAck, ["seam_overlap_restart_ready"] = _overlapReady, ["burst_fault_code"] = _burstFault, ["user_role"] = IpcCodec.ToWireString(_role) }; AugmentStatusBackendIdentity(pl); return pl; }
    private JsonObject BuildJointPositionsPayload()
    {
        JsonArray q6 = new(), qd6 = new(), q11 = new(), qd11 = new(), qmn = new(), qmx = new(), jRad = new(), extRad = new();
        for (int i = 0; i < 6; i++) { q6.Add(_q11[i]); qd6.Add(_qd11[i]); }
        for (int i = 0; i < _armDof; i++) jRad.Add(_q11[i]);
        for (int i = _armDof; i < _activeJoints; i++) extRad.Add(_q11[i]);
        for (int i = 0; i < 11; i++) { q11.Add(_q11[i]); qd11.Add(_qd11[i]); qmn.Add(-3.14); qmx.Add(3.14); }
        return new() { ["q_rad"] = q6, ["qd_rad_s"] = qd6, ["joints_rad"] = jRad, ["external_axes_rad"] = extRad, ["runner_state"] = _runnerState, ["active_joints"] = _activeJoints, ["arm_dof"] = _armDof, ["joint_kind_mask11"] = (int)_jointMask11, ["q11"] = q11, ["qd11"] = qd11, ["q_min11"] = qmn, ["q_max11"] = qmx, ["tcp_id"] = _tcpId, ["frame_id"] = "base", ["tcp_xyz_mm"] = Arr3(_tcpXyz[0], _tcpXyz[1], _tcpXyz[2]), ["tcp_rpy_rad"] = Arr3(_tcpRpy[0], _tcpRpy[1], _tcpRpy[2]) };
    }
    private JsonObject BuildWeldStatePayload()
    {
        string ws = _arcCmd ? "ARC_ACTIVE" : (_postflow ? "POSTFLOW" : "IDLE");
        var req = new JsonObject { ["wire_feed_mm_min"] = 5500.0, ["voltage_v"] = 20.5, ["current_a"] = 170.0, ["travel_speed_mm_s"] = 14.0 };
        if (_burstOwnsWeld) return new() { ["configured"] = _configured, ["recipe_configured"] = true, ["recipe_id"] = _activeRecipeId, ["weld_state"] = ws, ["fault_code"] = "NONE", ["arc_cmd"] = _arcCmd, ["arc_on"] = _arcOn, ["gas_valve_cmd"] = (_arcCmd || _postflow) && !_burstDryRun, ["dry_run"] = _burstDryRun, ["orchestrator_owned"] = true, ["paused_in_seam"] = _pausedInSeam, ["job_id"] = _jobId, ["requested"] = req };
        return new() { ["configured"] = _configured, ["recipe_configured"] = true, ["recipe_id"] = _activeRecipeId, ["weld_state"] = ws, ["fault_code"] = "NONE", ["weave_pattern"] = _weavePat, ["weave_amplitude_mm"] = _weaveAmp, ["weave_wavelength_mm"] = _weaveWl, ["weave_figure8_ratio"] = 0.5, ["arc_cmd"] = _arcCmd, ["arc_on"] = _arcOn, ["gas_valve_cmd"] = _arcCmd || _postflow, ["gas_pressure_ok"] = true, ["power_source_fault"] = false, ["dry_run"] = _burstDryRun, ["has_weld_job"] = _hasStagedWeldJob, ["job_id"] = _jobId, ["provenance_hash"] = _hasStagedWeldJob ? _stagedHash : "", ["last_feedback_ts_ns"] = _fbSeq * 1_000_000UL, ["requested"] = req, ["measured"] = new JsonObject { ["wire_feed_mm_min"] = _arcOn ? 5480.0 : 0.0, ["voltage_v"] = _arcOn ? 20.4 : 0.0, ["current_a"] = _arcOn ? 168.0 : 0.0 } };
    }
    private JsonObject BuildScanPayload() => new() { ["configured"] = true, ["perception_configured"] = true, ["perception_online"] = _percOnline, ["has_proposal"] = false, ["review_status"] = "none", ["proposal_id"] = "", ["workpiece_frame_id"] = "", ["confidence"] = 0.0, ["rms_residual_mm"] = 0.0, ["scene_revision"] = 1UL, ["seam_points_wp_mm"] = new JsonArray(), ["last_collision_verdict"] = "CLEAR", ["last_colliding_id"] = "" };
    private JsonObject BuildDataPlanePayload() => new() { ["configured"] = true, ["session_open"] = true, ["session_id"] = "mock_sess_1", ["d1_records_written"] = _fbSeq, ["dropped_d1_records"] = 0UL, ["d1_records_decimated"] = 0UL, ["last_d1_ts_ns"] = _fbSeq * 1_000_000UL, ["operator_events"] = 1UL, ["ui_events"] = 1UL, ["safety_events"] = 0UL, ["interventions"] = 0UL, ["disk_probe_valid"] = true, ["disk_usage_pct"] = 42.0, ["disk_warning_active"] = false, ["d1_shedding_active"] = false, ["disk_alert"] = "OK", ["safety_logging_protected"] = true, ["perception_configured"] = true, ["perception_online"] = _percOnline, ["registry_synced"] = false, ["registry_revision"] = 1UL, ["active_model_id"] = "", ["active_model_version"] = "", ["active_model_sha256"] = "", ["has_canary_model"] = false, ["canary_model_version"] = "", ["has_previous_model"] = false };
    private JsonObject BuildExtAxesPayload() => new() { ["configured"] = true, ["ext_axis_count"] = 0, ["axes"] = new JsonArray(), ["calib_phase"] = "IDLE", ["calib_state"] = "IDLE", ["calib_corrupt"] = false, ["points_recorded"] = 0, ["points_required"] = 0, ["base_calibrated"] = false, ["workpiece_calibrated"] = false, ["verified"] = false, ["max_verify_deviation_mm"] = 0.0, ["calib_revision"] = 1UL, ["rtcp_job_state"] = "EMPTY", ["rtcp_job_id"] = "", ["max_gravity_residual_deg"] = 0.0, ["last_collision_verdict"] = "CLEAR", ["last_colliding_id"] = "" };
    private JsonObject BuildSeamTrackPayload() => new() { ["configured"] = true, ["allow_seam_offset"] = IsMockSeamTrackingAllowed(), ["enabled"] = false, ["require_arc_on"] = true, ["tracking_state"] = "OFF", ["active_ik_solver"] = "ANALYTICAL", ["active_wrist_type"] = "spherical", ["joint_preset"] = "v_groove", ["perception_online"] = _percOnline, ["lateral_offset_mm"] = 0.0, ["height_offset_mm"] = 0.0, ["applied_offset_base_mm"] = Arr3(0, 0, 0), ["clamped_envelope"] = false, ["clamped_20pct"] = false, ["confidence"] = 0.0, ["lost_frames"] = 0UL };
    private JsonObject BuildWorkcell6dPayload() => new() { ["configured"] = true, ["perception_configured"] = true, ["perception_online"] = _percOnline, ["sensor_id"] = "cam0", ["hand_eye_calibrated"] = false, ["hand_eye_corrupt"] = false, ["hand_eye_synced"] = false, ["hand_eye_revision"] = 0UL, ["hand_eye_rms_mm"] = 0.0, ["hand_eye_rot_deg"] = 0.0, ["T_flange_sensor"] = Eye16(), ["last_abc_valid"] = false, ["last_abc_tcp_id"] = "", ["last_abc_rpy_rad"] = Arr3(0, 0, 0), ["last_base4_valid"] = false, ["last_base4_frame_id"] = "", ["last_base4_rms_mm"] = 0.0, ["has_pose_proposal"] = false, ["pose_review_status"] = "none", ["pose_proposal_id"] = "", ["workpiece_frame_id"] = "", ["pose_rms_mm"] = 0.0, ["pose_inlier_ratio"] = 0.0, ["pose_confidence"] = 0.0, ["T_base_workpiece"] = Eye16(), ["dp_armed"] = false, ["last_dp_cost"] = 0.0, ["last_dp_max_gravity_deg"] = 0.0, ["last_dp_min_sigma"] = 0.0, ["last_dp_used_numerical_ik"] = false, ["last_collision_verdict"] = "CLEAR", ["last_colliding_id"] = "" };
    private JsonObject BuildMultiSeamZonePayload() => new() { ["configured"] = true, ["perception_configured"] = true, ["perception_online"] = _percOnline, ["zone_revision"] = 1UL, ["zone_corrupt"] = false, ["cartesian_zone_count"] = _violatedZoneId > 0 ? 1 : 0, ["axis_zone_count"] = 0, ["last_zone_verdict"] = _zoneVerdict, ["last_violated_zone_id"] = _violatedZoneId, ["ext_root_4pin_calibrated"] = false, ["ext_root_rms_mm"] = 0.0, ["ext_root_max_err_mm"] = 0.0, ["ext_root_pin_faceplate_mm"] = Arr3(0, 0, 0), ["T_base_posroot"] = Eye16(), ["has_cad_proposal"] = false, ["cad_review_status"] = "none", ["cad_proposal_id"] = "", ["cad_assembly_id"] = "", ["cad_workpiece_frame_id"] = "", ["cad_total_candidates"] = 0, ["cad_accessible_count"] = 0, ["cad_occluded_count"] = 0, ["accepted_seam_count"] = 0, ["multiseam_armed"] = false, ["multiseam_job_id"] = "", ["multiseam_window_count"] = 0, ["multiseam_air_travel_mm"] = 0.0, ["multiseam_max_gravity_deg"] = 0.0, ["last_jog_locked_err_mm"] = 0.0, ["last_jog_max_tcp_mm_s"] = 0.0 };
    private JsonObject BuildWave7Payload() => new() { ["configured"] = true, ["perception_configured"] = true, ["perception_online"] = _percOnline, ["active_tcp_id"] = _tcpId, ["payload_staged"] = false, ["payload_corrupt"] = false, ["payload_verified"] = false, ["payload_gate_ok"] = true, ["payload_status"] = "NOT_FOUND", ["payload_revision"] = 0UL, ["payload_mass_kg"] = 0.0, ["payload_velocity_scale"] = 1.0, ["payload_accel_jerk_scale"] = 1.0, ["user_saf_closed"] = _userSafClosed, ["aut_ext_enabled"] = _autExtEnabled, ["aut_ext_configured"] = _autExtEnabled, ["aut_ext_fault_code"] = _autExtFault, ["peri_rdy"] = _userSafClosed, ["stopmess"] = !_userSafClosed, ["pro_act"] = false, ["pgno_req"] = false, ["decoded_pgno"] = 0, ["selected_job_id"] = "", ["has_groove_proposal"] = false, ["groove_review_status"] = "none", ["groove_proposal_id"] = "", ["groove_seam_id"] = "", ["groove_workpiece_frame_id"] = "", ["groove_pass_count"] = 0, ["groove_arc_length_mm"] = 0.0, ["groove_max_root_gap_mm"] = 0.0, ["spline_multipass_armed"] = false, ["spline_job_id"] = "", ["spline_window_count"] = 0, ["spline_arc_length_mm"] = 0.0, ["can_retrace_or_restart"] = false, ["halted_step"] = 0, ["overlap_step"] = 0, ["backward_warning_acked"] = _bwdWarnAck, ["overlap_ready"] = _overlapReady, ["last_retrace_mm"] = 0.0, ["last_bundle_id"] = "", ["last_bundle_manifest_sha256"] = "" };
    private JsonObject BuildWave8Payload() => new() { ["configured"] = true, ["perception_configured"] = true, ["perception_online"] = _percOnline, ["logbook_corrupt"] = false, ["logbook_size"] = 1, ["logbook_protected_count"] = 0, ["logbook_evicted_count"] = 0UL, ["logbook_overrun_rejected_count"] = 0UL, ["logbook_filter_mask"] = 262143UL, ["logbook_revision"] = 1UL, ["last_logbook_code"] = "MOCK01", ["last_logbook_message"] = "Mock Ready", ["submit_state"] = _submitState, ["submit_rule_count"] = 0, ["rob_stop_latched"] = false, ["latched_stop_mode"] = "NONE", ["submit_has_conflict"] = false, ["submit_conflict_mask64"] = 0UL, ["submit_out_values_mask64"] = _submitOutVals, ["submit_cycle_count"] = _fbSeq, ["cia402_armed"] = false, ["cia402_state"] = "OPERATION_ENABLED", ["cia402_statusword"] = 55, ["cia402_controlword"] = 15, ["cia402_operation_enabled"] = true, ["cia402_fault_latched"] = false, ["host_os"] = "windows-mock", ["preempt_rt_detected"] = false, ["hard_rt_qualified"] = false, ["timing_tier_passed"] = true, ["rt_qual_failure_mask"] = 1UL, ["rt_total_cycles"] = _fbSeq, ["rt_p99_jitter_ns"] = 10_000UL, ["rt_max_jitter_ns"] = 20_000UL, ["has_bead_proposal"] = _hasBeadProposal, ["bead_review_status"] = _beadStatus, ["bead_reject_latched"] = _beadRejectLatched, ["bead_proposal_id"] = _beadPropId, ["bead_seam_id"] = _beadRejectLatched ? "s1" : "", ["bead_workpiece_frame_id"] = _beadRejectLatched ? "wp1" : "", ["bead_quality_class"] = _beadClass, ["bead_rework_permitted"] = false, ["bead_defect_reason"] = _beadReason, ["bead_travel_trim_ratio"] = 0.0, ["bead_wire_trim_ratio"] = 0.0, ["bead_confidence"] = _beadRejectLatched ? 0.92 : 0.0, ["active_skill_id"] = "", ["active_skill_kind"] = "MACHINE_TEND_PICK_PLACE", ["skill_lifecycle_state"] = "IDLE", ["skill_arc_enabled"] = false, ["skill_trim_clamped"] = false, ["skill_total_steps"] = 0, ["skill_max_tcp_speed_mm_s"] = 0.0 };

    private void ClearBstep(string reason) { _bstepMilestones = _bstepCursor = 0; _bstepArrow = "HIDDEN"; _bstepClears++; _lastClear = reason; }
    private static JsonObject SpanJson(SourceSpanDto s) => new() { ["module_id"] = s.ModuleId, ["line_no"] = s.LineNo, ["col_no"] = s.ColNo, ["dialect"] = IpcCodec.ToWireString(s.Dialect), ["flags"] = s.Flags, ["node_id"] = s.NodeId };
    private static JsonObject ProgJson(ProgRec r) => new() { ["program_id"] = r.Id, ["name"] = r.Name, ["dialect"] = r.Dialect, ["saved_revision"] = r.Rev, ["source_sha256"] = r.Sha, ["archived"] = r.Archived, ["deleted"] = r.Deleted, ["updated_ts_ms"] = r.UpdatedTs };
    private static JsonObject RecipeJson(RecipeRec r) => new() { ["slot"] = r.Slot, ["recipe_id"] = r.Id, ["default_weave_id"] = r.DefaultWeave, ["wire_feed_mm_min"] = r.WireFeed, ["voltage_v"] = r.Voltage, ["current_a"] = r.Current, ["travel_speed_mm_s"] = r.Speed, ["crater_wire_feed_mm_min"] = r.CraterWf, ["crater_voltage_v"] = r.CraterV, ["preflow_ns"] = r.PreflowNs, ["ignition_timeout_ns"] = r.IgnNs, ["crater_fill_ns"] = r.CraterNs, ["postflow_ns"] = r.PostflowNs, ["saved_revision"] = r.Rev, ["deleted"] = r.Deleted };
    private static JsonObject WeaveJson(WeaveRec w) => new() { ["slot"] = w.Slot, ["weave_id"] = w.Id, ["weave_type"] = w.Type, ["pattern"] = w.Pattern, ["amplitude_mm"] = w.Amp, ["wavelength_mm"] = w.Wl, ["lateral_dir_base"] = Arr3(w.Lat[0], w.Lat[1], w.Lat[2]), ["figure8_ratio"] = w.Fig8, ["saved_revision"] = w.Rev, ["deleted"] = w.Deleted };
    private static string ProgSha(ProgRec r) => Sha256Hex(r.Dialect == "SKILL_FLOW_JSON" ? r.SkillJson : (r.Dat + "\n---\n" + r.Src));
    private static string Sha256Hex(string s) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(s))).ToLowerInvariant();
    private static JsonArray Arr3(double a, double b, double c) => new(a, b, c);
    private static JsonArray Eye16() => new(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    private static string Str(JsonObject o, string k, string d) => o[k] is JsonValue v && v.TryGetValue<string>(out var s) && s is not null ? s : d;
    private static bool Bool(JsonObject o, string k, bool d) => o[k] is JsonValue v && v.TryGetValue(out bool b) ? b : d;
    private static int Int(JsonObject o, string k, int d) => o[k] is JsonValue v && (v.TryGetValue(out int i) ? (d = i) == i : (v.TryGetValue(out long l) && l is >= int.MinValue and <= int.MaxValue && (d = (int)l) == (int)l) || (v.TryGetValue(out uint u) && u <= int.MaxValue && (d = (int)u) == (int)u) || (v.TryGetValue(out ulong ul) && ul <= int.MaxValue && (d = (int)ul) == (int)ul)) ? d : d;
    private static ulong U64(JsonObject o, string k, ulong d) => o[k] is JsonValue v && (v.TryGetValue(out ulong u) ? (d = u) == u : (v.TryGetValue(out long l) && l >= 0 && (d = (ulong)l) == (ulong)l) || (v.TryGetValue(out int i) && i >= 0 && (d = (ulong)i) == (ulong)i) || (v.TryGetValue(out uint ui) && (d = ui) == ui)) ? d : d;
    private static bool NumNode(JsonNode? n, out double val) { val = 0; if (n is not JsonValue v) return false; return (v.TryGetValue(out val) || (v.TryGetValue(out int i) && (val = i) == i) || (v.TryGetValue(out long l) && (val = l) == l) || (v.TryGetValue(out uint ui) && (val = ui) == ui) || (v.TryGetValue(out ulong ul) && (val = ul) == ul) || (v.TryGetValue(out float f) && (val = f) == f) || (v.TryGetValue(out decimal dm) && (val = (double)dm) == (double)dm)) && double.IsFinite(val); }
    private static bool Num(JsonObject o, string k, out double val) => NumNode(o[k], out val);
    private static bool OptLat(JsonObject o, ref double[] lat)
    {
        if (!o.ContainsKey("lateral_dir_base")) return true;
        if (o["lateral_dir_base"] is not JsonArray a || a.Count != 3 || !NumNode(a[0], out double x) || !NumNode(a[1], out double y) || !NumNode(a[2], out double z)) return false;
        double n = Math.Sqrt(x * x + y * y + z * z); if (!double.IsFinite(n) || n <= 1e-6) return false;
        lat = [x, y, z]; return true;
    }
    private static double Dbl(JsonObject o, string k, double d) => Num(o, k, out double v) ? v : d;
}
