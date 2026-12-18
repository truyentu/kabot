using System.Diagnostics;
using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Station;
using RobotController.UI.Hmi.Workspace;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

[Collection("Live3ProcessE2E")]
public sealed class KukaWorkspaceAndStationBridgeU2Tests
{
    private const string Ma2010D500Yaml =
        "name: ma2010_d500_8axis\n" +
        "kinematics:\n" +
        "  convention: standard_dh\n" +
        "  ik_solver: auto\n" +
        "  wrist_type: spherical\n" +
        "  tcp_xyz_mm: [0, 0, 100]\n" +
        "  tcp_rpy_deg: [0, 0, 0]\n" +
        "  home_position_deg: [0, -20, 35, 0, -75, 0]\n" +
        "  joints:\n" +
        "    - name: j1\n" +
        "      revolute: true\n" +
        "      dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}\n" +
        "      limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}\n" +
        "    - name: j2\n" +
        "      revolute: true\n" +
        "      dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}\n" +
        "      limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}\n" +
        "    - name: j3\n" +
        "      revolute: true\n" +
        "      dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}\n" +
        "      limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}\n" +
        "    - name: j4\n" +
        "      revolute: true\n" +
        "      dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}\n" +
        "      limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}\n" +
        "    - name: j5\n" +
        "      revolute: true\n" +
        "      dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}\n" +
        "      limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}\n" +
        "    - name: j6\n" +
        "      revolute: true\n" +
        "      dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}\n" +
        "      limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}\n" +
        "external_axes:\n" +
        "  base_xyz_mm: [-980, 0, 840]\n" +
        "  base_rpy_deg: [0, 0, 0]\n" +
        "  faceplate_xyz_mm: [0, 0, 120]\n" +
        "  faceplate_rpy_deg: [0, 0, 0]\n" +
        "  joints:\n" +
        "    - name: E1\n" +
        "      type: rotary\n" +
        "      origin_xyz_mm: [0, 0, 260]\n" +
        "      origin_rpy_deg: [0, 0, 0]\n" +
        "      axis: [0, -1, 0]\n" +
        "      home_deg: 0\n" +
        "      limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}\n" +
        "    - name: E2\n" +
        "      type: rotary\n" +
        "      origin_xyz_mm: [0, 0, 0]\n" +
        "      origin_rpy_deg: [0, 0, 0]\n" +
        "      axis: [0, 0, -1]\n" +
        "      home_deg: 0\n" +
        "      limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}\n" +
        "safety:\n" +
        "  cycle_ns: 1000000\n" +
        "  stale_feedback_ns: 5000000\n" +
        "  stale_command_ns: 2000000\n" +
        "  strictness: hard_reject\n" +
        "  check_velocity: true\n" +
        "  check_acceleration: true\n" +
        "  check_cartesian: true\n" +
        "  check_singularity: true\n" +
        "  check_process: true\n" +
        "  workspace_x_min: -3000\n" +
        "  workspace_x_max: 3000\n" +
        "  workspace_y_min: -3000\n" +
        "  workspace_y_max: 3000\n" +
        "  workspace_z_min: -3000\n" +
        "  workspace_z_max: 3000\n" +
        "  sigma_min_threshold: 0.001\n" +
        "  jacobian_linear_scale_mm: 1000\n" +
        "  torch_angle_max_deg: 150\n" +
        "  travel_speed_max_mm_s: 1500\n" +
        "  wire_feed_max_mm_min: 12000\n" +
        "  work_normal: [0, 0, -1]\n";

    private sealed class StatefulWorkspaceStationTransport : IHmiIpcTransport
    {
        private readonly InMemoryMockTransport _inner;
        private ulong _zoneRev;
        private JsonArray _cartZones = new();
        private JsonArray _axisZones = new();
        private string _calibPhase = "IDLE", _calibState = "IDLE";
        private int _ptsRec, _ptsReq;
        private bool _baseCal, _wpCal, _verified;
        private ulong _calibRev;
        private double _e1Rad, _e2Rad;

        public List<(string Type, JsonObject? Payload)> Recorded { get; } = [];
        public bool Is8Axis { get; set; }
        public bool ZonesCorrupt { get; set; }
        public bool InjectUnknownZoneMode { get; set; }
        public bool InjectInvalidExtLimits { get; set; }
        public bool FailNextGetWorkspaceZones { get; set; }
        public bool FailConfigureWorkspaceZones { get; set; }
        public bool FailConfigureWithPostCommitLogError { get; set; }
        public bool CorruptExternalCalib { get; set; }
        public string? FailExternalAxesError { get; set; }
        public string? OverrideCalibState { get; set; }
        public bool OmitCalibState { get; set; }
        public string? ForceJobState { get; set; }
        public double LiveE1Rad { get => _e1Rad; set => _e1Rad = value; }
        public double LiveE2Rad { get => _e2Rad; set => _e2Rad = value; }

        public StatefulWorkspaceStationTransport(bool is8Axis = false, bool startHomed = true)
        {
            Is8Axis = is8Axis;
            _inner = new InMemoryMockTransport(new MockServerOptions(
                StartHomed: startHomed, ActiveJoints: is8Axis ? 8 : 6, ArmDof: 6, InitialTcpId: "welding_torch"));
        }

        public bool IsConnected => _inner.IsConnected;
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => _inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);

        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            Recorded.Add((type, payload is null ? null : (JsonObject)payload.DeepClone()));
            static IpcEnvelopeDto Ok(string t, string c, JsonObject b) { b["ok"] = true; return new(IpcCodec.SchemaV11, t, c, 200, b); }
            static IpcEnvelopeDto Err(string c, string ec, string det) => new(IpcCodec.SchemaV11, "ERROR", c, 200, new JsonObject { ["ok"] = false, ["error_code"] = ec, ["detail"] = det });

            if (type == "GET_STATUS" && !string.IsNullOrEmpty(ForceJobState))
            {
                var st = _inner.SendRequest(type, cid, payload, timeoutMs);
                st.Payload["job_state"] = ForceJobState;
                return st;
            }
            if (type == "GET_JOINT_POSITIONS")
            {
                int aj = Is8Axis ? 8 : 6;
                var q11 = new double[11];
                q11[1] = -0.35; q11[2] = 0.55; q11[4] = -0.80;
                if (Is8Axis) { q11[6] = _e1Rad; q11[7] = _e2Rad; }
                return Ok("JOINT_POSITIONS", cid, new JsonObject
                {
                    ["q_rad"] = Arr(q11[..6]), ["qd_rad_s"] = Arr(new double[6]),
                    ["active_joints"] = aj, ["arm_dof"] = 6, ["joint_kind_mask11"] = 0,
                    ["q11"] = Arr(q11), ["qd11"] = Arr(new double[11]),
                    ["q_min11"] = Arr([-3.14, -2.09, -2.62, -3.14, -2.09, -6.28, -2.356194490192345, -3.490658503988659, 0, 0, 0]),
                    ["q_max11"] = Arr([3.14, 2.09, 2.62, 3.14, 2.09, 6.28, 2.356194490192345, 3.490658503988659, 0, 0, 0]),
                    ["tcp_id"] = "welding_torch", ["frame_id"] = "base",
                    ["tcp_xyz_mm"] = Arr([650.0, 20.0, 520.0]), ["tcp_rpy_rad"] = Arr([0.0, 0.0, 0.0])
                });
            }
            if (type == "GET_WORKSPACE_ZONES")
            {
                if (FailNextGetWorkspaceZones) { FailNextGetWorkspaceZones = false; return Err(cid, "IO_ERROR", "zones_read_fail"); }
                var cz = (JsonArray)_cartZones.DeepClone();
                if (InjectUnknownZoneMode)
                {
                    cz = new JsonArray(new JsonObject
                    {
                        ["id"] = 1, ["mode"] = "MAGIC_MODE", ["check_flange_and_wrist"] = true,
                        ["origin_xyz_mm"] = Arr([0, 0, 0]), ["origin_rpy_rad"] = Arr([0, 0, 0]),
                        ["min_xyz_mm"] = Arr([-10, -10, -10]), ["max_xyz_mm"] = Arr([10, 10, 10])
                    });
                }
                return Ok("WORKSPACE_ZONES_STATE", cid, new JsonObject
                {
                    ["configured"] = true, ["revision"] = _zoneRev, ["corrupt"] = ZonesCorrupt,
                    ["cartesian_zones"] = cz, ["axis_zones"] = (JsonArray)_axisZones.DeepClone()
                });
            }
            if (type == "CONFIGURE_WORKSPACE_ZONES")
            {
                if (FailConfigureWorkspaceZones) return Err(cid, "PREFLIGHT_FAILED", "zone_save_rejected");
                _cartZones = payload?["cartesian_zones"] is JsonArray ca ? (JsonArray)ca.DeepClone() : new JsonArray();
                _axisZones = payload?["axis_zones"] is JsonArray aa ? (JsonArray)aa.DeepClone() : new JsonArray();
                _zoneRev++;
                if (FailConfigureWithPostCommitLogError) { FailConfigureWithPostCommitLogError = false; return Err(cid, "LOG_ERROR", "operator_event_log_failed"); }
                return Ok("WORKSPACE_ZONES_CONFIGURED", cid, new JsonObject
                {
                    ["revision"] = _zoneRev, ["cartesian_count"] = _cartZones.Count, ["axis_count"] = _axisZones.Count
                });
            }
            if (type == "GET_EXTERNAL_AXES")
            {
                if (!string.IsNullOrEmpty(FailExternalAxesError)) return Err(cid, FailExternalAxesError, "ext_axes_fail");
                var axes = new JsonArray();
                if (Is8Axis)
                {
                    double e1Min = InjectInvalidExtLimits ? 1.0 : HmiUnits.DegToRad(-135.0);
                    double e1Max = InjectInvalidExtLimits ? -1.0 : HmiUnits.DegToRad(135.0);
                    axes.Add(new JsonObject { ["index"] = 6, ["name"] = "E1", ["type"] = "rotary", ["q_rad"] = _e1Rad, ["qd_rad_s"] = 0.0, ["q_deg"] = HmiUnits.RadToDeg(_e1Rad), ["q_mm"] = 0.0, ["q_min_rad"] = e1Min, ["q_max_rad"] = e1Max });
                    axes.Add(new JsonObject { ["index"] = 7, ["name"] = "E2", ["type"] = "rotary", ["q_rad"] = _e2Rad, ["qd_rad_s"] = 0.0, ["q_deg"] = HmiUnits.RadToDeg(_e2Rad), ["q_mm"] = 0.0, ["q_min_rad"] = HmiUnits.DegToRad(-200.0), ["q_max_rad"] = HmiUnits.DegToRad(200.0) });
                }
                var extPayload = new JsonObject
                {
                    ["configured"] = true, ["ext_axis_count"] = axes.Count, ["axes"] = axes,
                    ["calib_phase"] = _calibPhase, ["calib_corrupt"] = CorruptExternalCalib,
                    ["points_recorded"] = _ptsRec, ["points_required"] = _ptsReq,
                    ["base_calibrated"] = _baseCal, ["workpiece_calibrated"] = _wpCal, ["verified"] = _verified,
                    ["max_verify_deviation_mm"] = 0.12, ["calib_revision"] = _calibRev,
                    ["rtcp_job_state"] = "EMPTY", ["rtcp_job_id"] = ""
                };
                if (!OmitCalibState) extPayload["calib_state"] = OverrideCalibState ?? _calibState;
                return Ok("EXTERNAL_AXES_STATE", cid, extPayload);
            }
            if (type == "CALIBRATE_EXTERNAL_ROOT_4PIN")
            {
                _baseCal = true; _wpCal = false; _verified = false; _calibRev++;
                return Ok("EXTERNAL_ROOT_4PIN_CALIBRATED", cid, new JsonObject
                {
                    ["base_xyz_mm"] = Arr([-955.0, -55.0, 815.0]), ["base_rpy_rad"] = Arr([0.04, -0.05, 2.356]),
                    ["pin_faceplate_mm"] = Arr([125.0, -90.0, 35.0]),
                    ["T_base_posroot"] = Arr([1, 0, 0, -955, 0, 1, 0, -55, 0, 0, 1, 815, 0, 0, 0, 1]),
                    ["rms_error_mm"] = 0.012, ["max_error_mm"] = 0.025, ["condition_number"] = 4.2,
                    ["sample_count"] = 6, ["calib_revision"] = _calibRev
                });
            }
            if (type == "START_POSITIONER_CALIB")
            {
                _calibPhase = payload!["phase"]!.GetValue<string>();
                _calibState = "IN_PROGRESS"; _ptsRec = 0; _ptsReq = 3;
                return Ok("POSITIONER_CALIB_STARTED", cid, new JsonObject { ["phase"] = _calibPhase, ["points_required"] = _ptsReq, ["verify_tolerance_mm"] = 1.0 });
            }
            if (type == "RECORD_POSITIONER_POINT")
            {
                _ptsRec++;
                double e1 = payload?["e1_rad"]?.GetValue<double>() ?? _e1Rad;
                double e2 = payload?["e2_rad"]?.GetValue<double>() ?? _e2Rad;
                return Ok("POSITIONER_POINT_RECORDED", cid, new JsonObject
                {
                    ["phase"] = _calibPhase, ["points_recorded"] = _ptsRec, ["points_required"] = _ptsReq,
                    ["tcp_base_mm"] = Arr([100.0, 200.0, 300.0]), ["e1_rad"] = e1, ["e2_rad"] = e2
                });
            }
            if (type == "FINISH_POSITIONER_CALIB")
            {
                _calibState = "COMPLETED"; _calibRev++;
                if (_calibPhase == "POSITIONER_BASE") _baseCal = true;
                else if (_calibPhase == "WORKPIECE_FRAME") _wpCal = true;
                else if (_calibPhase == "VERIFICATION") _verified = true;
                return Ok("POSITIONER_CALIB_FINISHED", cid, new JsonObject
                {
                    ["phase"] = _calibPhase, ["base_calibrated"] = _baseCal, ["workpiece_calibrated"] = _wpCal,
                    ["verified"] = _verified, ["max_verify_deviation_mm"] = 0.08, ["avg_verify_deviation_mm"] = 0.04, ["calib_revision"] = _calibRev
                });
            }
            if (type == "SET_POSITIONER_ANGLE")
            {
                _e1Rad = payload!["e1_rad"]!.GetValue<double>();
                _e2Rad = payload["e2_rad"]!.GetValue<double>();
                return Ok("POSITIONER_ANGLE_SET", cid, new JsonObject { ["e1_rad"] = _e1Rad, ["e2_rad"] = _e2Rad, ["moving"] = true });
            }
            if (type == "SELECT_ROBOT_MODEL")
            {
                string mid = payload!["model_id"]!.GetValue<string>();
                Is8Axis = mid.Contains("8axis", StringComparison.OrdinalIgnoreCase);
                _calibPhase = "IDLE"; _calibState = "IDLE"; _ptsRec = 0; _ptsReq = 0;
                return Ok("ROBOT_MODEL_SELECTED", cid, new JsonObject { ["model_id"] = mid });
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }

        private static JsonArray Arr(IEnumerable<double> vals) { var a = new JsonArray(); foreach (var v in vals) a.Add(v); return a; }
    }

    private static HmiLaunchOptions TestOpts() => new(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "inproc://rep", "inproc://pub");
    private static void AssertHex64(string? value) { Assert.NotNull(value); Assert.Equal(64, value.Length); Assert.True(value.All(Uri.IsHexDigit)); }

    [Fact]
    public async Task Sync_HydratesWorkspaceAndStation_ZeroSteadyStateExtraRpc_And8AxisPositionerProjection()
    {
        using var transport = new StatefulWorkspaceStationTransport(is8Axis: true);
        using var adapter = new GenericDaemonIpcAdapter(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
        using var session = new HmiSessionContext(adapter, TestOpts(), a => a());
        await session.ConnectAsync();

        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh);
        var facts = session.Runtime.Facts!.Value;

        Assert.True(WorkspaceValidation.TryParse(facts.GetProperty("workspace"), out var wsSnap, out var wsErr), wsErr);
        Assert.NotNull(wsSnap);
        Assert.Equal(WorkspaceQuality.Valid, wsSnap.Quality);
        Assert.Equal("", wsSnap.Error);
        AssertHex64(wsSnap.CatalogRevision);
        AssertHex64(wsSnap.GeometryRevision);
        AssertHex64(wsSnap.SignalsRevision);
        AssertHex64(wsSnap.ReteachRevision);
        Assert.Equal(3, new[] { wsSnap.GeometryRevision, wsSnap.SignalsRevision, wsSnap.ReteachRevision }.Distinct().Count());
        Assert.Equal(8, wsSnap.Capabilities.Axes.Length);
        Assert.Contains(wsSnap.Capabilities.Axes, a => a.Name == "E1" && a.Slot == 6 && a.Type == "rotary" && a.Unit == "deg");
        Assert.Contains(wsSnap.Capabilities.Axes, a => a.Name == "E2" && a.Slot == 7 && a.Type == "rotary" && a.Unit == "deg");
        Assert.True(facts.GetProperty("workspace").GetProperty("capabilities").GetProperty("reteach_external_supported").GetBoolean());
        Assert.False(facts.GetProperty("workspace").GetProperty("capabilities").GetProperty("runtime_monitoring").GetBoolean());
        Assert.False(facts.GetProperty("workspace").GetProperty("capabilities").GetProperty("safety_rated").GetBoolean());
        Assert.False(facts.GetProperty("start_held").GetBoolean());

        // StationWorkspaceViewModel hydrates directly from SYNC.station without exceptions
        using var stationVm = new StationWorkspaceViewModel(session.Runtime);
        Assert.Single(stationVm.Units);
        Assert.Equal("positioner_d500", stationVm.SelectedUnit?.Id);
        Assert.Equal(2, stationVm.SelectedUnit!.Axes.Count);
        Assert.Equal(-135.0, stationVm.SelectedUnit.Axes[0].Min, 6);
        Assert.Equal(135.0, stationVm.SelectedUnit.Axes[0].Max, 6);
        Assert.Equal(-200.0, stationVm.SelectedUnit.Axes[1].Min, 6);
        Assert.Equal(200.0, stationVm.SelectedUnit.Axes[1].Max, 6);
        Assert.Contains("positioner_d500", stationVm.Groups);
        AssertHex64(stationVm.SavedRevision);
        Assert.Equal(stationVm.SavedRevision, stationVm.AppliedRevision);

        // Steady-state 20 Hz SYNC must emit ZERO extra GET_WORKSPACE_ZONES or GET_EXTERNAL_AXES RPCs
        // while still projecting live E1/E2 joint positions from 20 Hz telemetry.
        int wsReadsBefore = transport.Recorded.Count(r => r.Type == "GET_WORKSPACE_ZONES");
        int extReadsBefore = transport.Recorded.Count(r => r.Type == "GET_EXTERNAL_AXES");
        transport.LiveE1Rad = HmiUnits.DegToRad(22.5);
        transport.LiveE2Rad = HmiUnits.DegToRad(-40.0);
        for (int i = 0; i < 4; i++) await session.Runtime.SyncAsync();
        Assert.Equal(wsReadsBefore, transport.Recorded.Count(r => r.Type == "GET_WORKSPACE_ZONES"));
        Assert.Equal(extReadsBefore, transport.Recorded.Count(r => r.Type == "GET_EXTERNAL_AXES"));

        var extAxes = session.Runtime.Facts!.Value.GetProperty("station").GetProperty("external_axes").GetProperty("axes");
        Assert.Equal(22.5, extAxes[0].GetProperty("q_deg").GetDouble(), 4);
        Assert.Equal(-40.0, extAxes[1].GetProperty("q_deg").GetDouble(), 4);
    }

    [Fact]
    public async Task WorkspaceViewModel_SaveGeometry_RoundTripComplete_CasConflict_SignalOnlyFailClosed_AndUnsupportedRefusals()
    {
        using var transport = new StatefulWorkspaceStationTransport(is8Axis: false);
        using var adapter = new GenericDaemonIpcAdapter(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
        using var session = new HmiSessionContext(adapter, TestOpts(), a => a());
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();
        await session.Runtime.SendAsync("SET_MODE", new() { ["role"] = "Expert", ["passcode"] = "kuka_expert" });
        await session.Runtime.SyncAsync();

        using var vm = new WorkspaceViewModel(session);
        Assert.True(vm.CanEdit, $"Expected WorkspaceViewModel.CanEdit=true, got DisabledReason={vm.DisabledReason}");
        string initialGeoRev = vm.Confirmed!.GeometryRevision;
        string initialCatRev = vm.Confirmed!.CatalogRevision;

        // 1) Full WorkspaceViewModel edit -> validate -> SaveGeometryAsync -> Complete (Cartesian + AxisSpecific)
        vm.SelectedVariant = WorkspaceVariant.Cartesian;
        vm.SelectedRegion = 1;
        vm.BeginEdit();
        vm.Name = "Weld Cell Guard";
        vm.Mode = "INSIDE_STOP";
        vm.X = "500"; vm.Y = "100"; vm.Z = "300";
        vm.A = "15"; vm.B = "-5"; vm.C = "10";
        vm.XMin = "-80"; vm.XMax = "80"; vm.YMin = "-90"; vm.YMax = "90"; vm.ZMin = "-50"; vm.ZMax = "50";
        vm.SelectedVariant = WorkspaceVariant.AxisSpecific;
        vm.SelectedRegion = 2;
        vm.Name = "J1 Safety Envelope";
        vm.Mode = "OUTSIDE_STOP";
        vm.Axes[0].Min = "-90";
        vm.Axes[0].Max = "90";
        vm.Validate();
        Assert.Empty(vm.ValidationErrors);
        Assert.Equal(WorkspaceEditState.Validated, vm.State);

        await vm.SaveGeometryAsync();
        Assert.Equal(WorkspaceEditState.Complete, vm.State);
        Assert.NotEqual(initialGeoRev, vm.Confirmed!.GeometryRevision);
        Assert.Equal(initialCatRev, vm.Confirmed!.CatalogRevision);
        Assert.Single(vm.Confirmed.Geometry.Cartesian);
        Assert.Equal("Weld Cell Guard", vm.Confirmed.Geometry.Cartesian[0].Name);
        Assert.Single(vm.Confirmed.Geometry.AxisSpecific);
        Assert.Equal("J1 Safety Envelope", vm.Confirmed.Geometry.AxisSpecific[0].Name);

        // Verify exact SI radians sent to daemon CONFIGURE_WORKSPACE_ZONES (A=rz, B=ry, C=rx)
        var cfgCall = transport.Recorded.Last(r => r.Type == "CONFIGURE_WORKSPACE_ZONES");
        var cz0 = cfgCall.Payload!["cartesian_zones"]!.AsArray()[0]!.AsObject();
        Assert.Equal("INSIDE_STOP", cz0["mode"]!.GetValue<string>());
        Assert.Equal(HmiUnits.DegToRad(10.0), cz0["origin_rpy_rad"]!.AsArray()[0]!.GetValue<double>(), 6);
        Assert.Equal(HmiUnits.DegToRad(-5.0), cz0["origin_rpy_rad"]!.AsArray()[1]!.GetValue<double>(), 6);
        Assert.Equal(HmiUnits.DegToRad(15.0), cz0["origin_rpy_rad"]!.AsArray()[2]!.GetValue<double>(), 6);
        var az0 = cfgCall.Payload!["axis_zones"]!.AsArray()[0]!.AsObject();
        Assert.Equal(1, az0["axis_mask"]!.GetValue<int>());
        Assert.Equal(HmiUnits.DegToRad(-90.0), az0["min_rad"]!.AsArray()[0]!.GetValue<double>(), 6);

        // 2) Signal-only mode ("INSIDE") fails closed with accepted=false -> WorkspaceViewModel transitions to Rejected
        int cfgCountBefore = transport.Recorded.Count(r => r.Type == "CONFIGURE_WORKSPACE_ZONES");
        vm.SelectedVariant = WorkspaceVariant.Cartesian;
        vm.SelectedRegion = 1;
        vm.BeginEdit();
        vm.Mode = "INSIDE";
        vm.Validate();
        await vm.SaveGeometryAsync();
        Assert.Equal(WorkspaceEditState.Rejected, vm.State);
        Assert.Contains("UNSUPPORTED_WORKSPACE_MODE_SIGNAL_ONLY", vm.Notice);
        Assert.Equal(cfgCountBefore, transport.Recorded.Count(r => r.Type == "CONFIGURE_WORKSPACE_ZONES"));
        vm.Cancel();

        // 3) CAS mismatch + mandatory catalog_revision -> explicit refusal, zero daemon write
        var missingCat = (await adapter.SendHmiRequestAsync("HMI_SIM", new
        {
            op = "WORKSPACE_SAVE_GEOMETRY",
            expected_revision = vm.Confirmed!.GeometryRevision,
            geometry = new { cartesian = Array.Empty<object>(), axis_specific = Array.Empty<object>() }
        }))!.Payload;
        Assert.False(missingCat.GetProperty("success").GetBoolean());
        Assert.False(missingCat.GetProperty("accepted").GetBoolean());
        Assert.Equal("INVALID_CATALOG_REVISION", missingCat.GetProperty("error").GetString());

        var staleReply = (await adapter.SendHmiRequestAsync("HMI_SIM", new
        {
            op = "WORKSPACE_SAVE_GEOMETRY",
            catalog_revision = initialCatRev,
            expected_revision = initialGeoRev, // stale
            geometry = new { cartesian = Array.Empty<object>(), axis_specific = Array.Empty<object>() }
        }))!.Payload;
        Assert.False(staleReply.GetProperty("success").GetBoolean());
        Assert.False(staleReply.GetProperty("accepted").GetBoolean());
        Assert.StartsWith("Workspace session/context/catalog/domain revision changed;", staleReply.GetProperty("error").GetString());
        Assert.Equal(cfgCountBefore, transport.Recorded.Count(r => r.Type == "CONFIGURE_WORKSPACE_ZONES"));

        // 3b) Active JobState="PAUSED" blocks WORKSPACE_SAVE_GEOMETRY fail-closed with 0 daemon writes
        transport.ForceJobState = "PAUSED";
        var pausedBlock = (await adapter.SendHmiRequestAsync("HMI_SIM", new
        {
            op = "WORKSPACE_SAVE_GEOMETRY",
            catalog_revision = initialCatRev,
            expected_revision = vm.Confirmed!.GeometryRevision,
            geometry = new { cartesian = Array.Empty<object>(), axis_specific = Array.Empty<object>() }
        }))!.Payload;
        Assert.False(pausedBlock.GetProperty("success").GetBoolean());
        Assert.Equal("ACTIVE_JOB_OR_ARC_FORBIDS_CONFIG", pausedBlock.GetProperty("error").GetString());
        Assert.Equal(cfgCountBefore, transport.Recorded.Count(r => r.Type == "CONFIGURE_WORKSPACE_ZONES"));
        transport.ForceJobState = null;

        // 4) WORKSPACE_SAVE_SIGNALS and RETEACH_POLICY_SAVE fail closed (0 fake persistence)
        vm.SelectedVariant = WorkspaceVariant.Signals;
        vm.BeginEdit();
        vm.Validate();
        await vm.SaveSignalsAsync();
        Assert.Equal(WorkspaceEditState.Rejected, vm.State);
        Assert.Contains("UNSUPPORTED_DAEMON_IPC:WORKSPACE_SAVE_SIGNALS", vm.Notice);
        vm.Cancel();

        vm.SelectedVariant = WorkspaceVariant.Reteach;
        vm.BeginEdit();
        vm.Validate();
        await vm.SavePolicyAsync();
        Assert.Equal(WorkspaceEditState.Rejected, vm.State);
        Assert.Contains("UNSUPPORTED_DAEMON_IPC:RETEACH_POLICY_SAVE", vm.Notice);
        vm.Cancel();

        // 5) Daemon post-commit LOG_ERROR MUST report UNKNOWN (no accepted=false), never false Rejected
        vm.SelectedVariant = WorkspaceVariant.Cartesian;
        vm.SelectedRegion = 1;
        vm.BeginEdit();
        vm.Name = "PostCommitLogErr";
        vm.Mode = "OUTSIDE_STOP";
        vm.Validate();
        transport.FailConfigureWithPostCommitLogError = true;
        await vm.SaveGeometryAsync();
        Assert.Equal(WorkspaceEditState.Unknown, vm.State);
        Assert.True(vm.NeedsReadback);
        await vm.ReadbackAsync();
        vm.Discard();

        // 6) Post-commit readback failure MUST report UNKNOWN (no accepted=false), never false Rejected
        vm.SelectedVariant = WorkspaceVariant.Cartesian;
        vm.SelectedRegion = 1;
        vm.BeginEdit();
        vm.Name = "CommitReadbackFail";
        vm.Mode = "INSIDE_STOP";
        vm.Validate();
        transport.FailNextGetWorkspaceZones = true;
        await vm.SaveGeometryAsync();
        Assert.Equal(WorkspaceEditState.Unknown, vm.State);
        Assert.True(vm.NeedsReadback);
    }

    [Fact]
    public async Task PositionerOps_Preconditions_T1SpeedScale_UnitConversion_AndUnsupportedFailClosedMatrix()
    {
        using var transport = new StatefulWorkspaceStationTransport(is8Axis: true);
        using var adapter = new GenericDaemonIpcAdapter(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
        using var session = new HmiSessionContext(adapter, TestOpts(), a => a());
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();

        // 1) EXT_ROOT_4PIN succeeds with tcp_samples_base_mm + ext_samples_rad and updates SYNC.station root pose
        var rootRes = await session.Runtime.SendAsync("EXT_ROOT_4PIN", new()
        {
            ["tcp_samples_base_mm"] = new[] { new[] { 100.0, 0.0, 200.0 }, new[] { 150.0, 40.0, 210.0 }, new[] { 80.0, -60.0, 220.0 }, new[] { 120.0, 70.0, 190.0 } },
            ["ext_samples_rad"] = new[] { new[] { 0.0, 0.0 }, new[] { 0.3, 0.5 }, new[] { -0.3, -0.5 }, new[] { 0.2, 1.0 } },
            ["max_rms_mm"] = 1.5
        });
        Assert.True(rootRes.GetProperty("rms_error_mm").GetDouble() < 0.05);
        Assert.True(session.Runtime.Facts!.Value.GetProperty("station").GetProperty("external_axes").GetProperty("base_calibrated").GetBoolean());
        Assert.Equal(JsonValueKind.Array, session.Runtime.Facts!.Value.GetProperty("station").GetProperty("saved").GetProperty("frames").GetProperty("positioner_d500").GetProperty("root").ValueKind);

        // Reject mixed joint8 + tcp_samples_base_mm fail-closed
        var mixErr = (await adapter.SendHmiRequestAsync("HMI_SIM", new
        {
            op = "EXT_ROOT_4PIN",
            joint8_samples_rad = new[] { new double[8], new double[8], new double[8], new double[8] },
            tcp_samples_base_mm = new[] { new double[3], new double[3], new double[3], new double[3] }
        }))!.Payload;
        Assert.False(mixErr.GetProperty("success").GetBoolean());
        Assert.Equal("INVALID_EXT_ROOT_4PIN_SAMPLES", mixErr.GetProperty("error").GetString());

        // 2) POSITIONER_CALIB_START / RECORD (deg -> rad) / FINISH
        var stStart = await session.Runtime.SendAsync("POSITIONER_CALIB_START", new() { ["phase"] = "WORKPIECE_FRAME" });
        Assert.Equal("WORKPIECE_FRAME", stStart.GetProperty("phase").GetString());
        var rec1 = await session.Runtime.SendAsync("POSITIONER_CALIB_RECORD", new() { ["tcp_base_mm"] = new[] { 100.0, 0.0, 200.0 }, ["e1_deg"] = 15.0, ["e2_deg"] = -25.0 });
        Assert.Equal(HmiUnits.DegToRad(15.0), rec1.GetProperty("e1_rad").GetDouble(), 6);
        Assert.Equal(HmiUnits.DegToRad(-25.0), rec1.GetProperty("e2_rad").GetDouble(), 6);
        // Reject mutually exclusive e1_rad + e1_deg
        var bothErr = (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "POSITIONER_CALIB_RECORD", e1_rad = 0.1, e1_deg = 5.0 }))!.Payload;
        Assert.False(bothErr.GetProperty("success").GetBoolean());
        Assert.Equal("INVALID_EXT_ANGLES", bothErr.GetProperty("error").GetString());
        var fin = await session.Runtime.SendAsync("POSITIONER_CALIB_FINISH", new());
        Assert.True(fin.GetProperty("workpiece_calibrated").GetBoolean());
        Assert.Equal("WORKPIECE_COUPLED", session.Runtime.Facts!.Value.GetProperty("station").GetProperty("saved").GetProperty("policy").GetString());

        // 2b) Re-calibrating POSITIONER_BASE via 3-phase flow MUST clear stale 4-pin cached root pose
        await session.Runtime.SendAsync("POSITIONER_CALIB_START", new() { ["phase"] = "POSITIONER_BASE" });
        await session.Runtime.SendAsync("POSITIONER_CALIB_FINISH", new());
        Assert.Equal(JsonValueKind.Null, session.Runtime.Facts!.Value.GetProperty("station").GetProperty("saved").GetProperty("frames").GetProperty("positioner_d500").GetProperty("root").ValueKind);

        // 3) POSITIONER_ANGLE_SET requires Focus + VirtualEnable + T1 + IDLE + !JobActive + speed_scale <= 0.25
        adapter.SetWindowFocus(false);
        var noFocus = (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "POSITIONER_ANGLE_SET", e1_deg = 10.0, e2_deg = -10.0 }))!.Payload;
        Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", noFocus.GetProperty("error").GetString());

        adapter.SetWindowFocus(true);
        await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = true });
        transport.ForceJobState = "PAUSED";
        var jobBlocked = (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "POSITIONER_ANGLE_SET", e1_deg = 10.0, e2_deg = -10.0 }))!.Payload;
        Assert.Equal("ACTIVE_JOB_OR_ARC_FORBIDS_POSITIONER_MOVE", jobBlocked.GetProperty("error").GetString());
        transport.ForceJobState = null;
        var overSpeed = (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "POSITIONER_ANGLE_SET", e1_deg = 10.0, e2_deg = -10.0, speed_scale = 0.30 }))!.Payload;
        Assert.Equal("T1_SPEED_SCALE_EXCEEDED", overSpeed.GetProperty("error").GetString());

        var moveOk = await session.Runtime.SendAsync("POSITIONER_ANGLE_SET", new() { ["e1_deg"] = 18.0, ["e2_deg"] = -30.0, ["speed_scale"] = 0.20 });
        Assert.True(moveOk.GetProperty("moving").GetBoolean());
        Assert.Equal(HmiUnits.DegToRad(18.0), moveOk.GetProperty("e1_rad").GetDouble(), 6);
        Assert.Equal(HmiUnits.DegToRad(-30.0), moveOk.GetProperty("e2_rad").GetDouble(), 6);

        // 4) Full fail-closed matrix for unsupported Station & ExtCal ops (0 fake local persistence)
        string[] unsupported =
        [
            "STATION_SAVE", "STATION_APPLY", "STATION_ROOT_SAVE", "STATION_OFFSET_SAVE",
            "EXT_CAL_BEGIN", "EXT_CAL_CAPTURE", "EXT_CAL_RETAKE", "EXT_CAL_SOLVE",
            "EXT_CAL_SAVE", "EXT_CAL_CANCEL", "EXT_CAL_NUMERIC_SAVE", "EXT_CAL_PIN_SAVE", "EXT_CAL_SIM_SAMPLE"
        ];
        int recordedBefore = transport.Recorded.Count;
        foreach (var op in unsupported)
        {
            var r = (await adapter.SendHmiRequestAsync("HMI_SIM", new { op }))!.Payload;
            Assert.False(r.GetProperty("success").GetBoolean());
            Assert.False(r.GetProperty("accepted").GetBoolean());
            Assert.Equal($"UNSUPPORTED_DAEMON_IPC:{op}", r.GetProperty("error").GetString());
        }
        Assert.Equal(recordedBefore, transport.Recorded.Count);
    }

    [Fact]
    public async Task AdversarialFailClosed_CorruptZones_UnknownMode_InvalidLimits_ModelReset_AndConcurrentDisconnectStress()
    {
        using var transport = new StatefulWorkspaceStationTransport(is8Axis: true);
        using var adapter = new GenericDaemonIpcAdapter(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
        using var session = new HmiSessionContext(adapter, TestOpts(), a => a());
        await session.ConnectAsync();

        // 1) Corrupt zone registry -> SYNC.workspace quality=UNKNOWN and non-empty error
        transport.ZonesCorrupt = true;
        await session.Runtime.SyncAsync();
        Assert.True(WorkspaceValidation.TryParse(session.Runtime.Facts!.Value.GetProperty("workspace"), out var corruptSnap, out var err1), err1);
        Assert.Equal(WorkspaceQuality.Unknown, corruptSnap!.Quality);
        Assert.NotEmpty(corruptSnap.Error);

        // 2) Unknown daemon zone mode MUST fail closed UNKNOWN (never downgrade to OFF)
        transport.ZonesCorrupt = false;
        transport.InjectUnknownZoneMode = true;
        await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "ma2010_d500_8axis" });
        await session.Runtime.SyncAsync();
        Assert.True(WorkspaceValidation.TryParse(session.Runtime.Facts!.Value.GetProperty("workspace"), out var badModeSnap, out var err2), err2);
        Assert.Equal(WorkspaceQuality.Unknown, badModeSnap!.Quality);

        // 3) Invalid daemon external axis limits MUST report station error (never fabricate -180..180)
        transport.InjectUnknownZoneMode = false;
        transport.InjectInvalidExtLimits = true;
        await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "ma2010_d500_8axis" });
        await session.Runtime.SyncAsync();
        Assert.Equal("INVALID_DAEMON_EXTERNAL_AXIS_LIMITS", session.Runtime.Facts!.Value.GetProperty("station").GetProperty("error").GetString());
        Assert.Equal(0, session.Runtime.Facts!.Value.GetProperty("station").GetProperty("units").GetArrayLength());

        // 4) MODEL switch to 6-DOF robot resets capabilities to 6 axes and clears station units
        transport.InjectInvalidExtLimits = false;
        await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "kuka_kr10r1420" });
        await session.Runtime.SyncAsync();
        Assert.True(WorkspaceValidation.TryParse(session.Runtime.Facts!.Value.GetProperty("workspace"), out var sixSnap, out var err3), err3);
        Assert.Equal(WorkspaceQuality.Valid, sixSnap!.Quality);
        Assert.Equal(6, sixSnap.Capabilities.Axes.Length);
        Assert.Equal(0, session.Runtime.Facts!.Value.GetProperty("station").GetProperty("units").GetArrayLength());

        // 5) 8-iteration concurrent Disconnect() vs WORKSPACE_SAVE_GEOMETRY / POSITIONER_CALIB_START stress test (0 AB-BA deadlock)
        for (int iter = 0; iter < 8; iter++)
        {
            await adapter.ConnectAsync("inproc://rep", "inproc://pub");
            await session.Runtime.SyncAsync();
            var wsFacts = session.Runtime.Facts!.Value.GetProperty("workspace");
            string catRev = wsFacts.GetProperty("catalog_revision").GetString()!;
            string geoRev = wsFacts.GetProperty("geometry_revision").GetString()!;
            var t1 = Task.Run(() => adapter.Disconnect());
            var t2 = Task.Run(async () =>
            {
                try
                {
                    if ((iter & 1) == 0)
                        await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WORKSPACE_SAVE_GEOMETRY", catalog_revision = catRev, expected_revision = geoRev, geometry = new { cartesian = Array.Empty<object>(), axis_specific = Array.Empty<object>() } });
                    else
                        await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "POSITIONER_CALIB_START", phase = "WORKPIECE_FRAME" });
                }
                catch { }
            });
            await Task.WhenAll(t1, t2).WaitAsync(TimeSpan.FromSeconds(2));
        }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task Live3Process_RealDaemon_WorkspaceZoneMonitor1kHz_And8DofPositionerCalibAndMove()
    {
        string? daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE");
        string? realDir = Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR");
        bool requireLive = string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal);
        if (string.IsNullOrWhiteSpace(daemonExe) || !File.Exists(daemonExe) ||
            string.IsNullOrWhiteSpace(percExe) || !File.Exists(percExe) ||
            string.IsNullOrWhiteSpace(realDir) || !Directory.Exists(realDir))
        {
            Assert.False(requireLive, "ROBOTHMI_E2E_REQUIRE_LIVE=1 but live daemon executables or config/robots directory not found.");
            return;
        }

        string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_b24_u2_live_{Guid.NewGuid():N}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs");
        string toolsDir = Path.Combine(runRoot, "tools"), dataRoot = Path.Combine(runRoot, "data");
        string pinDir = Path.Combine(runRoot, "sim_pins"), hmiWs = Path.Combine(runRoot, "hmi_ws");
        string percDir = Path.Combine(dataRoot, "sessions", "sess_b24_u2_perc");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, pinDir, hmiWs, percDir }) Directory.CreateDirectory(d);
        foreach (var yf in Directory.GetFiles(realDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));
        File.WriteAllText(Path.Combine(localPkg, "ma2010_d500_8axis.yaml"), Ma2010D500Yaml);

        Process? percProc = null, daemonProc = null;
        int percPid = -1, daemonPid = -1;
        try
        {
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" })
                percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to start perception daemon.");
            percPid = percProc.Id;
            string percEp = WaitReadyJsonField(percReady, percProc, percProc.StandardError.ReadToEndAsync(), "rep_endpoint", 8000);

            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "ma2010_d500_8axis", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", "sess_b24_u2", "--operator-id", "op_kuka", "--ready-file", readyFile,
                "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500",
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            daemonPid = daemonProc.Id;
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "pub_endpoint", 8000);

            using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 2000);
            var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, hmiWs, repEp, pubEp);
            using var session = new HmiSessionContext(adapter, opts, a => a());
            await session.ConnectAsync();
            Assert.True(adapter.Client.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 }, 2000).IsOk);
            await WaitHomedIdleAsync(adapter);
            await session.Runtime.SyncAsync();
            Assert.True(session.Runtime.Fresh);

            // 1) Verify 0.000 mm FK parity on ma2010_d500_8axis + SYNC.workspace (8 axes) + SYNC.station (positioner_d500)
            var pkg8 = RobotPackageAndMeshLoader.LoadRobotYaml(localPkg, "ma2010_d500_8axis.yaml");
            var jp = adapter.LastSnapshot.JointPositions!;
            double fkErrMm = (NdofKinematics3D.ComputeFk(pkg8, jp.Q11!).WorldTcp.P - new Vec3d(jp.TcpXyzMm![0], jp.TcpXyzMm[1], jp.TcpXyzMm[2])).Length;
            Assert.True(fkErrMm <= 1e-3, $"FK parity drift: {fkErrMm:E3} mm");

            var facts = session.Runtime.Facts!.Value;
            Assert.True(WorkspaceValidation.TryParse(facts.GetProperty("workspace"), out var wsSnap, out var wsErr), wsErr);
            Assert.Equal(WorkspaceQuality.Valid, wsSnap!.Quality);
            Assert.Equal(8, wsSnap.Capabilities.Axes.Length);
            using var stationVm = new StationWorkspaceViewModel(session.Runtime);
            Assert.Equal("positioner_d500", stationVm.SelectedUnit?.Id);

            // 2) Live WORKSPACE_SAVE_GEOMETRY -> CONFIGURE_WORKSPACE_ZONES -> real 1 kHz WorkspaceZoneMonitor stops jog!
            double tx = jp.TcpXyzMm[0], ty = jp.TcpXyzMm[1], tz = jp.TcpXyzMm[2];
            var saveZone = await session.Runtime.SendAsync("WORKSPACE_SAVE_GEOMETRY", new()
            {
                ["catalog_revision"] = wsSnap.CatalogRevision,
                ["expected_revision"] = wsSnap.GeometryRevision,
                ["geometry"] = new
                {
                    cartesian = new[]
                    {
                        new
                        {
                            id = 1, name = "Live Z+ Stop Box", mode = "INSIDE_STOP", frame = "WORLD",
                            pose = new[] { tx, ty, tz + 60.0, 0.0, 0.0, 0.0 },
                            units = new { xyz = "mm", abc = "deg" },
                            bounds = new { x = new { min = -150.0, max = 150.0 }, y = new { min = -150.0, max = 150.0 }, z = new { min = -55.0, max = 55.0 } },
                            check_flange_and_wrist = false
                        }
                    },
                    axis_specific = Array.Empty<object>()
                }
            });
            string newGeoRev = saveZone.GetProperty("revision").GetString()!;
            AssertHex64(newGeoRev);
            Assert.NotEqual(wsSnap.GeometryRevision, newGeoRev);

            // Jog +Z into the stop box -> real 1 kHz daemon monitor halts motion and records violation on zone 1
            adapter.SetWindowFocus(true);
            await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = true });
            var jogResp = (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", axis = 2, direction = 1, step_mm = 40.0, speed_scale = 0.20 }))!.Payload;
            if (jogResp.GetProperty("success").GetBoolean())
            {
                await WaitHomedIdleAsync(adapter);
                await session.Runtime.SendAsync("JOG_STOP", new());
            }
            var zRead = await session.Runtime.SendAsync("ZONE_READ", new());
            var zData = zRead.GetProperty("data");
            Assert.Equal(1, zData.GetProperty("cartesian_zone_count").GetInt32());
            Assert.NotEqual("CLEAR", zData.GetProperty("last_zone_verdict").GetString());
            Assert.Equal(1, zData.GetProperty("last_violated_zone_id").GetInt32());

            // Clear zone before positioner calibration & move
            await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = false });
            await session.Runtime.SyncAsync();
            string curGeoRev = session.Runtime.Facts!.Value.GetProperty("workspace").GetProperty("geometry_revision").GetString()!;
            await session.Runtime.SendAsync("WORKSPACE_SAVE_GEOMETRY", new()
            {
                ["catalog_revision"] = wsSnap.CatalogRevision,
                ["expected_revision"] = curGeoRev,
                ["geometry"] = new { cartesian = Array.Empty<object>(), axis_specific = Array.Empty<object>() }
            });

            // 3) Live EXT_ROOT_4PIN + POSITIONER_CALIB_* (WORKPIECE_FRAME) on real 8-DOF daemon
            var trueBase = RigidTransform3d.FromXyzRpy(new Vec3d(-955.0, -55.0, 815.0), new Vec3d(HmiUnits.DegToRad(2.5), HmiUnits.DegToRad(-3.0), HmiUnits.DegToRad(135.0)));
            var pinFp = new Vec3d(125.0, -90.0, 35.0);
            (double E1Deg, double E2Deg)[] postures = [(0, 0), (25, 40), (-25, -55), (32, -95), (-30, 85), (18, 130)];
            var tcpSamples = new List<double[]>();
            var extSamples = new List<double[]>();
            foreach (var (e1d, e2d) in postures)
            {
                double e1r = HmiUnits.DegToRad(e1d), e2r = HmiUnits.DegToRad(e2d);
                var pW = PositionerFaceplateWorld(trueBase, e1r, e2r).TransformPoint(pinFp);
                tcpSamples.Add([pW.X, pW.Y, pW.Z]);
                extSamples.Add([e1r, e2r]);
            }
            var root4 = await session.Runtime.SendAsync("EXT_ROOT_4PIN", new() { ["tcp_samples_base_mm"] = tcpSamples, ["ext_samples_rad"] = extSamples });
            double rms4 = root4.GetProperty("rms_error_mm").GetDouble();
            Assert.True(rms4 < 0.05, $"Expected EXT_ROOT_4PIN RMS < 0.05 mm, got {rms4}");
            Assert.True(session.Runtime.Facts!.Value.GetProperty("station").GetProperty("external_axes").GetProperty("base_calibrated").GetBoolean());

            await session.Runtime.SendAsync("POSITIONER_CALIB_START", new() { ["phase"] = "WORKPIECE_FRAME" });
            var trueMount = RigidTransform3d.FromXyzRpy(new Vec3d(40.0, -25.0, 65.0), new Vec3d(HmiUnits.DegToRad(5.0), HmiUnits.DegToRad(-4.0), HmiUnits.DegToRad(30.0)));
            Vec3d[] wpPts = [new(0, 0, 0), new(120, 0, 0), new(40, 90, 0)];
            (double E1Deg, double E2Deg)[] wpExt = [(15, -25), (-20, 40), (25, 75)];
            for (int k = 0; k < 3; k++)
            {
                double e1r = HmiUnits.DegToRad(wpExt[k].E1Deg), e2r = HmiUnits.DegToRad(wpExt[k].E2Deg);
                var pW = PositionerFaceplateWorld(trueBase, e1r, e2r).Multiply(trueMount).TransformPoint(wpPts[k]);
                await session.Runtime.SendAsync("POSITIONER_CALIB_RECORD", new() { ["tcp_base_mm"] = new[] { pW.X, pW.Y, pW.Z }, ["e1_rad"] = e1r, ["e2_rad"] = e2r });
            }
            var wpFin = await session.Runtime.SendAsync("POSITIONER_CALIB_FINISH", new());
            Assert.True(wpFin.GetProperty("workpiece_calibrated").GetBoolean());
            Assert.Equal("WORKPIECE_COUPLED", session.Runtime.Facts!.Value.GetProperty("station").GetProperty("saved").GetProperty("policy").GetString());

            // 4) Live POSITIONER_ANGLE_SET: reject over-speed & no-enable, then move E1=12 deg, E2=-15 deg cleanly
            Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "POSITIONER_ANGLE_SET", e1_deg = 12.0, e2_deg = -15.0 }))!.Payload.GetProperty("error").GetString());
            await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = true });
            Assert.Equal("T1_SPEED_SCALE_EXCEEDED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "POSITIONER_ANGLE_SET", e1_deg = 12.0, e2_deg = -15.0, speed_scale = 0.30 }))!.Payload.GetProperty("error").GetString());
            var moved = await session.Runtime.SendAsync("POSITIONER_ANGLE_SET", new() { ["e1_deg"] = 12.0, ["e2_deg"] = -15.0, ["speed_scale"] = 0.20 });
            Assert.True(moved.GetProperty("moving").GetBoolean());
            await WaitHomedIdleAsync(adapter);
            await session.Runtime.SyncAsync();
            var liveExt = session.Runtime.Facts!.Value.GetProperty("station").GetProperty("external_axes").GetProperty("axes");
            Assert.InRange(liveExt[0].GetProperty("q_deg").GetDouble(), 11.8, 12.2);
            Assert.InRange(liveExt[1].GetProperty("q_deg").GetDouble(), -15.2, -14.8);

            // 5) F058 sudden kill <= 250 ms
            var sw = Stopwatch.StartNew();
            daemonProc.Kill(entireProcessTree: true); daemonProc.WaitForExit(1000);
            var dead = await adapter.GetStatusAsync();
            sw.Stop();
            Assert.Null(dead); Assert.False(adapter.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 reaction exceeded 250 ms: {sw.Elapsed.TotalMilliseconds:F2} ms");
            Console.WriteLine($"LIVE_B24_U2_WS_STATION_PASS fk_err_mm={fkErrMm:E3} root4_rms_mm={rms4:F4} e1_deg={liveExt[0].GetProperty("q_deg").GetDouble():F2} e2_deg={liveExt[1].GetProperty("q_deg").GetDouble():F2} f058_ms={sw.Elapsed.TotalMilliseconds:F2}");
        }
        finally
        {
            CleanupProcess(daemonProc, stopFile); CleanupProcess(percProc, percStop);
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
            if (daemonPid > 0) Assert.False(IsPidAlive(daemonPid), $"Leaked controller daemon PID {daemonPid}");
            if (percPid > 0) Assert.False(IsPidAlive(percPid), $"Leaked perception daemon PID {percPid}");
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public async Task FullHmiShell_ConnectAndSync_NoCrash_AndStationExecutionReadyFailClosed(bool is8Axis)
    {
        var wsRoot = Path.Combine(Path.GetTempPath(), "kuka_shell_sync_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(wsRoot);
        try
        {
            using var transport = new StatefulWorkspaceStationTransport(is8Axis: is8Axis);
            using var adapter = new GenericDaemonIpcAdapter(transport, staleTimeoutMs: 500, requestTimeoutMs: 1500);
            var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, wsRoot, "inproc://rep", "inproc://pub");
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var shell = new HmiShellViewModel(session, opts);

            await session.ConnectAsync();
            await session.Runtime.SyncAsync();
            Assert.True(session.Runtime.Fresh);

            var st = session.Runtime.Facts!.Value.GetProperty("station");
            Assert.Equal("CONFIG_SIM", st.GetProperty("adapter").GetString());
            Assert.True(st.GetProperty("execution_ready").GetBoolean());
            Assert.Equal("CELL_SIM_01", st.GetProperty("saved").GetProperty("station_id").GetString());

            // Must NEVER throw KeyNotFoundException on Programs.CanRun / StationExecutionReady or any routed workspace
            Assert.True(shell.Programs.StationExecutionReady);
            _ = shell.Programs.CanRun;
            foreach (var screen in new[] { "UI01-HOME-R03", "UI05-TOOL-BASE-R08/tool", "UI05-TOOL-BASE-R08/base", "E05A-WORKSPACE-R01", "UI06-STATION-R09", "UI07-PROCESS-R10", "UI03-PROGRAM-R06", "UI08-SERVICE-R12", "E05B-MONITORING-R01/warmup", "E05C-COMMISSIONING-R01/limits", "E05D1-CALIBRATION-R01/abc-world", "E05D3-EXTCALIB-R01/ext-root" })
            {
                shell.Router.Navigate(new HmiRouteContext(screen));
                await session.Runtime.SyncAsync();
                _ = shell.Programs.CanRun;
            }
            Assert.NotNull(shell.Workspace.Confirmed);
            Assert.Equal(WorkspaceQuality.Valid, shell.Workspace.Confirmed!.Quality);

            // Fail-closed execution_ready=false when positioner calibration is IN_PROGRESS
            if (is8Axis)
            {
                await session.Runtime.SendAsync("SET_MODE", new() { ["role"] = "Expert", ["passcode"] = "kuka_expert" });
                await session.Runtime.SyncAsync();
                await session.Runtime.SendAsync("POSITIONER_CALIB_START", new() { ["phase"] = "POSITIONER_BASE" });
                await session.Runtime.SyncAsync();
                Assert.False(shell.Programs.StationExecutionReady);
                Assert.False(shell.Programs.CanRun);
            }

            // Fail-closed execution_ready=false when calib_state == "CALIB_ERROR" (even with calib_corrupt=false)
            transport.OverrideCalibState = "CALIB_ERROR";
            await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = is8Axis ? "ma2010_d500_8axis" : "kuka_kr10r1420" });
            await session.Runtime.SyncAsync();
            Assert.False(shell.Programs.StationExecutionReady);
            Assert.False(shell.Programs.CanRun);

            // Fail-closed execution_ready=false when calib_state is omitted/missing from daemon payload
            transport.OverrideCalibState = null;
            transport.OmitCalibState = true;
            await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = is8Axis ? "ma2010_d500_8axis" : "kuka_kr10r1420" });
            await session.Runtime.SyncAsync();
            Assert.False(shell.Programs.StationExecutionReady);
            Assert.False(shell.Programs.CanRun);

            // Fail-closed execution_ready=false when GET_EXTERNAL_AXES reports calib_corrupt=true (independent of calib_state=IDLE)
            transport.OmitCalibState = false;
            transport.FailExternalAxesError = null;
            transport.CorruptExternalCalib = true;
            await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = is8Axis ? "ma2010_d500_8axis" : "kuka_kr10r1420" });
            await session.Runtime.SyncAsync();
            Assert.False(shell.Programs.StationExecutionReady);
            Assert.False(shell.Programs.CanRun);

            // Fail-closed execution_ready=false when GET_EXTERNAL_AXES fails
            transport.CorruptExternalCalib = false;
            transport.FailExternalAxesError = "IO_ERROR";
            await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = is8Axis ? "ma2010_d500_8axis" : "kuka_kr10r1420" });
            await session.Runtime.SyncAsync();
            Assert.False(shell.Programs.StationExecutionReady);
            Assert.False(shell.Programs.CanRun);
        }
        finally
        {
            try { if (Directory.Exists(wsRoot)) Directory.Delete(wsRoot, true); } catch { }
        }
    }

    private static RigidTransform3d PositionerFaceplateWorld(RigidTransform3d baseTf, double e1Rad, double e2Rad)
    {
        // Matches ma2010_d500_8axis.yaml: E1 origin=(0,0,260) axis=(0,-1,0), E2 origin=(0,0,0) axis=(0,0,-1), faceplate=(0,0,120).
        var tE1Origin = new RigidTransform3d(Mat3d.Identity, new Vec3d(0, 0, 260));
        var rE1 = new RigidTransform3d(Mat3d.FromRpy(new Vec3d(0, -e1Rad, 0)), Vec3d.Zero);
        var rE2 = new RigidTransform3d(Mat3d.FromRpy(new Vec3d(0, 0, -e2Rad)), Vec3d.Zero);
        var tFp = new RigidTransform3d(Mat3d.Identity, new Vec3d(0, 0, 120));
        return baseTf.Multiply(tE1Origin).Multiply(rE1).Multiply(rE2).Multiply(tFp);
    }

    private static async Task WaitHomedIdleAsync(GenericDaemonIpcAdapter adapter)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 15000) { if (await adapter.GetStatusAsync() is { Homed: true, State: "IDLE" }) return; await Task.Delay(30); }
        throw new TimeoutException("Daemon did not reach Homed+IDLE in time.");
    }

    private static string WaitReadyJsonField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited early ({proc.ExitCode}): {errTask.GetAwaiter().GetResult()}");
            if (File.Exists(readyFile))
            {
                try { using var doc = JsonDocument.Parse(File.ReadAllText(readyFile)); if (doc.RootElement.TryGetProperty(field, out var v) && v.ValueKind == JsonValueKind.String && !string.IsNullOrEmpty(v.GetString())) return v.GetString()!; }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for {readyFile}:{field}");
    }

    private static void CleanupProcess(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try { if (!proc.HasExited) { try { File.WriteAllText(stopFile, "stop"); } catch { } if (!proc.WaitForExit(1500)) { try { proc.Kill(entireProcessTree: true); proc.WaitForExit(1500); } catch { } } } }
        finally { proc.Dispose(); }
    }

    private static bool IsPidAlive(int pid) { try { using var p = Process.GetProcessById(pid); return !p.HasExited; } catch { return false; } }
}
