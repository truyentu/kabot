using System.Diagnostics;
using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Calibration;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Frames;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

[Collection("Live3ProcessE2E")]
public sealed class KukaFramesAndCalibBridgeU1Tests
{
    private sealed class StatefulCalibTransport : IHmiIpcTransport
    {
        private readonly InMemoryMockTransport _inner;
        private readonly Dictionary<string, (string FrameId, string Desc, double[] Xyz, double[] Rpy, bool OrientKnown, ulong ToolRev)> _tools = new(StringComparer.Ordinal);
        private readonly Dictionary<string, (string ParentId, double[] Tf16)> _bases = new(StringComparer.Ordinal);
        private ulong _toolRev = 1, _frameRev = 1, _calRev = 0;
        private string _activeTcp = "welding_torch", _calDigest = new string('0', 64);
        private readonly string _bindingKey = new string('1', 64), _cellDigest = new string('2', 64);

        public List<(string Type, JsonObject? Payload)> Recorded { get; } = [];
        public MockFaultInjector Faults => _inner.Faults;
        public bool ForceNextSolveBadQuality { get; set; }
        public bool FailNextGetToolList { get; set; }
        public bool FailNextGetCalibState { get; set; }
        public bool InjectBadParentAndNonOrthoFrames { get; set; }
        public int ActiveJointsOverride { get; set; } = 6;
        public bool ForceJobRunning { get; set; }
        public double[] LiveQ6 { get; set; } = [0.0, -0.35, 0.55, 0.0, -0.80, 0.0];
        public double[] LiveTcpXyz { get; set; } = [650.0, 20.0, 520.0];
        public double[] LiveTcpRpy { get; set; } = [0.0, 0.0, 0.0];

        public StatefulCalibTransport(bool startHomed = true)
        {
            _inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: startHomed, ActiveJoints: 6, ArmDof: 6, InitialTcpId: "welding_torch"));
            _tools["welding_torch"] = ("base", "Welding Torch", [0, 0, 150], [0, 0, 0], true, 1UL);
            _tools["tool_cal"] = ("base", "Spare Tool", [10, -5, 120], [0.1, -0.2, 0.3], true, 1UL);
            _bases["table_01"] = ("base", [1, 0, 0, 500, 0, 1, 0, 100, 0, 0, 1, 200, 0, 0, 0, 1]);
            _bases["table_02"] = ("base", [1, 0, 0, 800, 0, 1, 0, -50, 0, 0, 1, 300, 0, 0, 0, 1]);
        }
        private static string Sha64(string s) => Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(System.Text.Encoding.UTF8.GetBytes(s))).ToLowerInvariant();
        private string ToolSha(string id, (string FrameId, string Desc, double[] Xyz, double[] Rpy, bool OrientKnown, ulong ToolRev) v) =>
            Sha64($"{id}|{v.FrameId}|{v.Desc}|{string.Join(',', v.Xyz)}|{string.Join(',', v.Rpy)}|{v.OrientKnown}");
        private string CatalogSha() => Sha64(string.Join(";", _tools.OrderBy(k => k.Key, StringComparer.Ordinal).Select(k => $"{k.Key}:{ToolSha(k.Key, k.Value)}")));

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

            if (type == "GET_STATUS" && ForceJobRunning)
            {
                var st = _inner.SendRequest(type, cid, payload, timeoutMs);
                st.Payload["job_state"] = "RUNNING";
                return st;
            }
            if (type == "GET_JOINT_POSITIONS")
            {
                int aj = ActiveJointsOverride;
                var qShort = new JsonArray(); var qdShort = new JsonArray();
                for (int i = 0; i < 6; i++) { qShort.Add(i < aj ? LiveQ6[i] : 0.0); qdShort.Add(0.0); }
                var q11 = new JsonArray(); var qd11 = new JsonArray();
                for (int i = 0; i < 11; i++) { q11.Add(i < aj && i < 6 ? LiveQ6[i] : 0.0); qd11.Add(0.0); }
                return Ok("JOINT_POSITIONS", cid, new JsonObject
                {
                    ["q_rad"] = qShort, ["qd_rad_s"] = qdShort, ["active_joints"] = aj, ["arm_dof"] = aj, ["joint_kind_mask11"] = 0,
                    ["q11"] = q11, ["qd11"] = qd11,
                    ["q_min11"] = Arr([-3.14, -3.14, -3.14, -3.14, -3.14, -3.14, 0, 0, 0, 0, 0]),
                    ["q_max11"] = Arr([3.14, 3.14, 3.14, 3.14, 3.14, 3.14, 0, 0, 0, 0, 0]),
                    ["tcp_id"] = _activeTcp, ["frame_id"] = "base",
                    ["tcp_xyz_mm"] = Arr(LiveTcpXyz), ["tcp_rpy_rad"] = Arr(LiveTcpRpy)
                });
            }
            if (type == "GET_TOOL_LIST")
            {
                if (FailNextGetToolList) { FailNextGetToolList = false; return Err(cid, "IO_ERROR", "tool_catalog_io_fail"); }
                var arr = new JsonArray();
                foreach (var (id, v) in _tools)
                    arr.Add(new JsonObject
                    {
                        ["tcp_id"] = id, ["frame_id"] = v.FrameId, ["description"] = v.Desc,
                        ["tcp_xyz_mm"] = Arr(v.Xyz), ["tcp_rpy_rad"] = Arr(v.Rpy),
                        ["is_active"] = id == _activeTcp, ["compatible_with_active_robot"] = true,
                        ["tool_revision"] = v.ToolRev, ["tool_content_sha256"] = ToolSha(id, v), ["orientation_known"] = v.OrientKnown
                    });
                return Ok("TOOL_LIST", cid, new JsonObject { ["revision"] = _toolRev, ["content_sha256"] = CatalogSha(), ["binding_key_sha256"] = _bindingKey, ["active_tcp_id"] = _activeTcp, ["tools"] = arr });
            }
            if (type == "UPSERT_TOOL")
            {
                if (payload?["expected_revision"] is JsonValue er && er.GetValue<ulong>() != _toolRev) return Err(cid, "PREFLIGHT_STALE", "REVISION_CONFLICT");
                if (payload?["expected_content_sha256"] is JsonValue es && es.GetValue<string>() != CatalogSha()) return Err(cid, "PREFLIGHT_STALE", "REVISION_CONFLICT");
                string id = payload!["tcp_id"]!.GetValue<string>();
                string fid = payload["frame_id"]?.GetValue<string>() ?? "base";
                string desc = payload["description"]?.GetValue<string>() ?? id;
                bool okOrient = payload["orientation_known"] is JsonValue ov ? ov.GetValue<bool>() : true;
                ulong nextTRev = _tools.TryGetValue(id, out var prev) ? prev.ToolRev + 1UL : 1UL;
                _tools[id] = (fid, desc, ReadArr(payload["tcp_xyz_mm"]!.AsArray(), 3), ReadArr(payload["tcp_rpy_rad"]!.AsArray(), 3), okOrient, nextTRev);
                _toolRev++;
                return Ok("TOOL_SAVED", cid, new JsonObject { ["tcp_id"] = id, ["revision"] = _toolRev, ["tool_revision"] = nextTRev, ["content_sha256"] = CatalogSha(), ["tool_content_sha256"] = ToolSha(id, _tools[id]), ["idempotent_replay"] = false });
            }
            if (type == "GET_ACTIVE_CELL_SNAPSHOT")
            {
                return Ok("ACTIVE_CELL_SNAPSHOT", cid, new JsonObject
                {
                    ["schema"] = "robotcontroller.active_cell_snapshot/1", ["controller_boot_id"] = "boot-0123456789abcdef0123456789abcdef",
                    ["telemetry_epoch"] = 1UL, ["staging_revision"] = 0UL, ["robot_config_revision"] = 1UL, ["cell_id"] = "cell_default", ["cell_revision"] = 1UL,
                    ["cell_digest"] = _cellDigest, ["binding_key_sha256"] = _bindingKey, ["cell_context_sha256"] = new string('3', 64),
                    ["robot_instance_id"] = "robot_0", ["active_model_id"] = "kuka_kr10r1420", ["motion_group_id"] = "arm_6r", ["active_tcp_id"] = _activeTcp,
                    ["tool_catalog_revision"] = _toolRev, ["tool_catalog_sha256"] = CatalogSha(),
                    ["calibration_revision"] = _calRev, ["calibration_digest"] = _calDigest,
                    ["frame_revision"] = _frameRev, ["setup_revision"] = 1UL, ["maintenance_revision"] = 0UL,
                    ["runner_state"] = "IDLE", ["mastership_active"] = false, ["hardware_validated"] = false, ["live_arc_execution_authorized"] = false
                });
            }
            if (type == "SOLVE_TCP_XYZ_PROPOSAL")
            {
                if (ForceNextSolveBadQuality) { ForceNextSolveBadQuality = false; return Err(cid, "PREFLIGHT_FAILED", "DEGENERATE_POSES"); }
                var qs = payload!["joint_samples_rad"]!.AsArray();
                if (qs.Count < 4) return Err(cid, "PREFLIGHT_FAILED", "INSUFFICIENT_POINTS");
                string tid = payload["tcp_id"]!.GetValue<string>();
                double[] solved = [14.25, -7.5, 148.75];
                var pp = new JsonObject { ["subject_id"] = tid, ["frame_id"] = "base", ["translation_mm"] = Arr(solved), ["rms_error_mm"] = 0.04, ["max_error_mm"] = 0.07, ["sample_count"] = (ulong)qs.Count };
                string psha = Sha64(pp.ToJsonString());
                return Ok("TCP_XYZ_PROPOSAL", cid, new JsonObject
                {
                    ["persisted"] = false, ["calibration_kind"] = "TCP_XYZ_4PT", ["mount_frame"] = "flange",
                    ["proposal_id"] = "prop-xyz-" + psha[..16], ["proposal_content_sha256"] = psha, ["proposal_payload"] = pp,
                    ["tcp_id"] = tid, ["tcp_xyz_mm"] = Arr(solved), ["rms_residual_mm"] = 0.04, ["max_residual_mm"] = 0.07, ["condition_number"] = 2.1,
                    ["base_tool_found"] = _tools.ContainsKey(tid), ["orientation_known"] = false
                });
            }
            if (type == "SOLVE_TCP_ABC_PROPOSAL")
            {
                if (ForceNextSolveBadQuality) { ForceNextSolveBadQuality = false; return Err(cid, "PREFLIGHT_FAILED", "ANGLE_TOO_SMALL"); }
                string id = payload!["tcp_id"]!.GetValue<string>();
                double[] xyz = payload["preserved_tcp_xyz_mm"] is JsonArray pa ? ReadArr(pa, 3) : _tools[id].Xyz;
                double[] rpy = [HmiUnits.DegToRad(15.0), HmiUnits.DegToRad(-10.0), HmiUnits.DegToRad(30.0)];
                var pp = new JsonObject { ["subject_id"] = id, ["frame_id"] = "base", ["translation_mm"] = Arr(xyz), ["rpy_rad"] = Arr(rpy), ["sample_count"] = 3UL };
                string psha = Sha64(pp.ToJsonString());
                return Ok("TCP_ABC_PROPOSAL", cid, new JsonObject
                {
                    ["persisted"] = false, ["calibration_kind"] = "TCP_ABC_ORIENT", ["mount_frame"] = "flange",
                    ["proposal_id"] = "prop-abc-" + psha[..16], ["proposal_content_sha256"] = psha, ["proposal_payload"] = pp,
                    ["tcp_id"] = id, ["preserved_tcp_xyz_mm"] = Arr(xyz), ["tcp_rpy_rad"] = Arr(rpy), ["baseline_x_mm"] = 45.0, ["baseline_y_mm"] = 42.0, ["xy_angle_deg"] = 88.5
                });
            }
            if (type == "SOLVE_BASE_3PT_PROPOSAL")
            {
                if (ForceNextSolveBadQuality) { ForceNextSolveBadQuality = false; return Err(cid, "PREFLIGHT_FAILED", "DEGENERATE_POSES"); }
                string fid = payload!["frame_id"]!.GetValue<string>();
                var pts = payload["points_base_mm"]!.AsArray();
                if (pts.Count != 3) return Err(cid, "PREFLIGHT_FAILED", "three_base_points_required");
                var p0Arr = ReadArr(pts[0]!.AsArray(), 3); var p1Arr = ReadArr(pts[1]!.AsArray(), 3); var p2Arr = ReadArr(pts[2]!.AsArray(), 3);
                var p0 = new Vec3d(p0Arr[0], p0Arr[1], p0Arr[2]);
                var exRaw = new Vec3d(p1Arr[0], p1Arr[1], p1Arr[2]) - p0; var ex = exRaw * (1.0 / exRaw.Length);
                var ezRaw = Vec3d.Cross(ex, new Vec3d(p2Arr[0], p2Arr[1], p2Arr[2]) - p0); var ez = ezRaw * (1.0 / ezRaw.Length);
                var ey = Vec3d.Cross(ez, ex);
                double[] tf16 = [ex.X, ey.X, ez.X, p0.X, ex.Y, ey.Y, ez.Y, p0.Y, ex.Z, ey.Z, ez.Z, p0.Z, 0, 0, 0, 1];
                var r = new Mat3d(ex.X, ey.X, ez.X, ex.Y, ey.Y, ez.Y, ex.Z, ey.Z, ez.Z).ToRpy();
                var pp = new JsonObject { ["subject_id"] = fid, ["frame_id"] = "base", ["translation_mm"] = Arr([p0.X, p0.Y, p0.Z]), ["rpy_rad"] = Arr([r.X, r.Y, r.Z]), ["sample_count"] = 3UL };
                string psha = Sha64(pp.ToJsonString());
                return Ok("BASE_3PT_PROPOSAL", cid, new JsonObject
                {
                    ["persisted"] = false, ["calibration_kind"] = "BASE_4PT", ["mount_frame"] = "flange",
                    ["proposal_id"] = "prop-b3-" + psha[..16], ["proposal_content_sha256"] = psha, ["proposal_payload"] = pp,
                    ["frame_id"] = fid, ["parent_id"] = "base", ["transform_parent_to_frame"] = Arr(tf16)
                });
            }
            if (type == "SOLVE_BASE_4PT_PROPOSAL")
            {
                if (ForceNextSolveBadQuality) { ForceNextSolveBadQuality = false; return Err(cid, "PREFLIGHT_FAILED", "HIGH_RESIDUAL"); }
                string fid = payload!["frame_id"]!.GetValue<string>();
                double[] tf16 = [0, -1, 0, 620, 1, 0, 0, -120, 0, 0, 1, 410, 0, 0, 0, 1];
                var r = new Mat3d(0, -1, 0, 1, 0, 0, 0, 0, 1).ToRpy();
                var pp = new JsonObject { ["subject_id"] = fid, ["frame_id"] = "base", ["translation_mm"] = Arr([620, -120, 410]), ["rpy_rad"] = Arr([r.X, r.Y, r.Z]), ["sample_count"] = 4UL };
                string psha = Sha64(pp.ToJsonString());
                return Ok("BASE_4PT_PROPOSAL", cid, new JsonObject
                {
                    ["persisted"] = false, ["calibration_kind"] = "BASE_4PT", ["mount_frame"] = "flange",
                    ["proposal_id"] = "prop-b4-" + psha[..16], ["proposal_content_sha256"] = psha, ["proposal_payload"] = pp,
                    ["frame_id"] = fid, ["parent_id"] = "base", ["transform_parent_to_frame"] = Arr(tf16),
                    ["rms_error_mm"] = 0.002, ["max_error_mm"] = 0.004, ["condition_number"] = 1.8
                });
            }
            if (type == "PUBLISH_CALIBRATION_SET")
            {
                if (payload!["expected_revision"]!.GetValue<ulong>() != _calRev || payload["expected_content_sha256"]!.GetValue<string>() != _calDigest)
                    return Err(cid, "PREFLIGHT_STALE", "REVISION_CONFLICT");
                string kind = payload["calibration_kind"]!.GetValue<string>();
                var pp = payload["proposal_payload"]!.AsObject();
                string sid = pp["subject_id"]!.GetValue<string>();
                double[] xyz = ReadArr(pp["translation_mm"]!.AsArray(), 3);
                if (kind == "TCP_XYZ_4PT")
                {
                    (string FrameId, string Desc, double[] Xyz, double[] Rpy, bool OrientKnown, ulong ToolRev) prev =
                        _tools.TryGetValue(sid, out var ex) ? ex : ("base", sid, [0, 0, 0], [0, 0, 0], false, 0UL);
                    _tools[sid] = (prev.FrameId, prev.Desc, xyz, prev.Rpy, false, prev.ToolRev + 1UL);
                    _toolRev++;
                }
                else if (kind == "TCP_ABC_ORIENT")
                {
                    double[] rpy = ReadArr(pp["rpy_rad"]!.AsArray(), 3);
                    (string FrameId, string Desc, double[] Xyz, double[] Rpy, bool OrientKnown, ulong ToolRev) prev =
                        _tools.TryGetValue(sid, out var ex) ? ex : ("base", sid, xyz, rpy, true, 0UL);
                    _tools[sid] = (prev.FrameId, prev.Desc, xyz, rpy, true, prev.ToolRev + 1UL);
                    _toolRev++;
                }
                else if (kind == "BASE_4PT")
                {
                    double[] rpy = ReadArr(pp["rpy_rad"]!.AsArray(), 3);
                    var tf = RigidTransform3d.FromXyzRpy(new Vec3d(xyz[0], xyz[1], xyz[2]), new Vec3d(rpy[0], rpy[1], rpy[2]));
                    double[] m = [tf.R.M00, tf.R.M01, tf.R.M02, tf.P.X, tf.R.M10, tf.R.M11, tf.R.M12, tf.P.Y, tf.R.M20, tf.R.M21, tf.R.M22, tf.P.Z, 0, 0, 0, 1];
                    _bases[sid] = ("base", m);
                    _frameRev++;
                }
                _calRev++;
                _calDigest = Sha64($"{_calRev}|{kind}|{pp.ToJsonString()}");
                return Ok("CALIBRATION_SET_PUBLISHED", cid, new JsonObject
                {
                    ["idempotent_replay"] = false, ["binding_key_sha256"] = _bindingKey, ["revision"] = _calRev,
                    ["content_sha256"] = _calDigest, ["artifact_sha256"] = Sha64(pp.ToJsonString()),
                    ["tool_catalog_revision"] = _toolRev, ["tool_catalog_sha256"] = CatalogSha()
                });
            }
            if (type == "SELECT_ACTIVE_TOOL")
            {
                string id = payload!["tcp_id"]!.GetValue<string>();
                if (!_tools.ContainsKey(id)) return Err(cid, "NOT_FOUND", "unknown_tcp");
                _activeTcp = id; var v = _tools[id];
                return Ok("ACTIVE_TOOL_SELECTED", cid, new JsonObject { ["tcp_id"] = id, ["frame_id"] = v.FrameId, ["tcp_xyz_mm"] = Arr(v.Xyz), ["tcp_rpy_rad"] = Arr(v.Rpy) });
            }
            if (type == "GET_CALIBRATION_STATE")
            {
                if (FailNextGetCalibState) { FailNextGetCalibState = false; return Err(cid, "IO_ERROR", "calib_state_io_fail"); }
                var arr = new JsonArray();
                foreach (var (fid, v) in _bases)
                    arr.Add(new JsonObject { ["frame_id"] = fid, ["parent_id"] = v.ParentId, ["transform_parent_to_frame"] = Arr(v.Tf16) });
                if (InjectBadParentAndNonOrthoFrames)
                {
                    arr.Add(new JsonObject { ["frame_id"] = "bad_parent_num", ["parent_id"] = 123, ["transform_parent_to_frame"] = Arr([1, 0, 0, 10, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]) });
                    arr.Add(new JsonObject { ["frame_id"] = "bad_non_ortho", ["parent_id"] = "base", ["transform_parent_to_frame"] = Arr([2, 0, 0, 10, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]) });
                }
                return Ok("CALIBRATION_STATE", cid, new JsonObject { ["configured"] = true, ["frame_revision"] = _frameRev, ["frames"] = arr });
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }

        private static JsonArray Arr(IEnumerable<double> vals) { var a = new JsonArray(); foreach (var v in vals) a.Add(v); return a; }
        private static double[] ReadArr(JsonArray a, int n) { var r = new double[n]; for (int i = 0; i < n; i++) r[i] = a[i]!.GetValue<double>(); return r; }
    }

    private static HmiLaunchOptions Opts(string req = "inmem://rep", string sub = "inmem://pub")
    {
        string ws = Path.Combine(Path.GetTempPath(), "kuka_u1_frames_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(ws);
        return new(HmiMode.Approved, HmiBackendKind.CoreSim, ws, req, sub);
    }

    private static void AssertHex64(string? rev)
    {
        Assert.NotNull(rev); Assert.Equal(64, rev!.Length);
        Assert.True(rev.All(Uri.IsHexDigit), $"Not 64-hex: {rev}");
    }

    [Fact]
    public async Task Sync_Hydrates64HexCatalogs_ZeroSteadyStateExtraRpc_ContentAddressedCas_AndNoFalseStale()
    {
        using var tr = new StatefulCalibTransport();
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, Opts(), a => a());
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh);

        var facts = session.Runtime.Facts!.Value;
        string origTorchRev = facts.GetProperty("active_tool_revision").GetString()!;
        AssertHex64(origTorchRev);
        AssertHex64(facts.GetProperty("active_base_revision").GetString());
        Assert.False(facts.GetProperty("active_tool_stale").GetBoolean());
        Assert.False(facts.GetProperty("active_base_stale").GetBoolean());
        Assert.NotNull(HmiActiveFrames.Read(session.Runtime));
        Assert.NotNull(CalibrationPolicySnapshot.TryRead(facts));

        // Steady-state SYNC must NOT spam GET_TOOL_LIST or GET_CALIBRATION_STATE
        int toolCallsBefore = tr.Recorded.Count(r => r.Type == "GET_TOOL_LIST");
        int calCallsBefore = tr.Recorded.Count(r => r.Type == "GET_CALIBRATION_STATE");
        for (int i = 0; i < 3; i++) await session.Runtime.SyncAsync();
        Assert.Equal(toolCallsBefore, tr.Recorded.Count(r => r.Type == "GET_TOOL_LIST"));
        Assert.Equal(calCallsBefore, tr.Recorded.Count(r => r.Type == "GET_CALIBRATION_STATE"));

        // Saving a SIBLING tool (tool_cal) MUST NOT mutate active welding_torch revision or set active_tool_stale=true!
        var sibSave = await session.Runtime.SendAsync("FRAME_SAVE", new()
        {
            ["kind"] = "tool", ["id"] = "tool_cal", ["name"] = "Sibling Updated",
            ["pose"] = new[] { 22.0, -4.0, 130.0, 10.0, 5.0, -15.0 }, ["name_only"] = false
        });
        AssertHex64(sibSave.GetProperty("revision").GetString());
        Assert.Equal(origTorchRev, session.Runtime.Facts!.Value.GetProperty("active_tool_revision").GetString());
        Assert.False(session.Runtime.Facts!.Value.GetProperty("active_tool_stale").GetBoolean());

        // FRAME_SAVE on active tool updates catalog ONLY (no context_revision / active_tool_revision bump -> active_tool_stale=true)
        string ctxBefore = session.Runtime.CaptureContext!;
        var saveRes = await session.Runtime.SendAsync("FRAME_SAVE", new()
        {
            ["kind"] = "tool", ["id"] = "welding_torch", ["expected_revision"] = origTorchRev,
            ["name"] = "Torch Updated", ["pose"] = new[] { 10.5, -20.25, 155.0, 45.125, -12.5, 179.75 }, ["name_only"] = false
        });
        string newTorchRev = saveRes.GetProperty("revision").GetString()!;
        AssertHex64(newTorchRev);
        Assert.NotEqual(origTorchRev, newTorchRev);
        Assert.Equal(ctxBefore, session.Runtime.CaptureContext);
        Assert.Equal(origTorchRev, session.Runtime.Facts!.Value.GetProperty("active_tool_revision").GetString());
        Assert.True(session.Runtime.Facts!.Value.GetProperty("active_tool_stale").GetBoolean());

        // Exact A=rz, B=ry, C=rx conversion into UPSERT_TOOL
        var upsert = tr.Recorded.Last(r => r.Type == "UPSERT_TOOL").Payload!;
        Assert.InRange(Math.Abs(upsert["tcp_rpy_rad"]![0]!.GetValue<double>() - HmiUnits.DegToRad(179.75)), 0, 1e-9);
        Assert.InRange(Math.Abs(upsert["tcp_rpy_rad"]![1]!.GetValue<double>() - HmiUnits.DegToRad(-12.5)), 0, 1e-9);
        Assert.InRange(Math.Abs(upsert["tcp_rpy_rad"]![2]!.GetValue<double>() - HmiUnits.DegToRad(45.125)), 0, 1e-9);

        // Stale CAS revision rejected; Base numeric save fail-closed
        var casFail = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "welding_torch", expected_revision = origTorchRev, name = "Conflict", pose = new[] { 0.0, 0.0, 150.0, 0.0, 0.0, 0.0 } });
        Assert.Equal("REVISION_CONFLICT", casFail!.Payload.GetProperty("error").GetString());
        var baseSaveFail = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "base", id = "table_01", name = "Table", pose = new[] { 500.0, 100.0, 200.0, 0.0, 0.0, 0.0 } });
        Assert.False(baseSaveFail!.Payload.GetProperty("success").GetBoolean());
        Assert.False(baseSaveFail.Payload.GetProperty("accepted").GetBoolean());
        Assert.Equal("BASE_NUMERIC_SAVE_UNSUPPORTED_BY_DAEMON", baseSaveFail.Payload.GetProperty("error").GetString());

        // FRAME_USE applies new revision, bumps context_revision, clears stale flag
        var useRes = await session.Runtime.SendAsync("FRAME_USE", new() { ["kind"] = "tool", ["id"] = "welding_torch", ["expected_revision"] = newTorchRev });
        Assert.Equal(newTorchRev, useRes.GetProperty("revision").GetString());
        Assert.NotEqual(ctxBefore, session.Runtime.CaptureContext);
        Assert.False(session.Runtime.Facts!.Value.GetProperty("active_tool_stale").GetBoolean());

        // Activate table_01, then calibrate sibling table_02 -> active_base_stale MUST stay false!
        await session.Runtime.SendAsync("FRAME_USE", new() { ["kind"] = "base", ["id"] = "table_01" });
        string activeBaseRev = session.Runtime.Facts!.Value.GetProperty("active_base_revision").GetString()!;
        var bSib = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "base", ["method"] = "BASE_3PT", ["id"] = "table_02" });
        string tSib = bSib.GetProperty("token").GetString()!;
        double[][] pts = [[700, 10, 100], [820, 10, 100], [700, 150, 100]];
        for (int i = 0; i < 3; i++) await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tSib, ["index"] = i, ["point_base_mm"] = pts[i] });
        var sSib = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tSib });
        await session.Runtime.SendAsync("CAL_SAVE", new() { ["token"] = tSib, ["result_token"] = sSib.GetProperty("result").GetProperty("result_token").GetString(), ["name"] = "Table 02 Cal" });
        Assert.Equal(activeBaseRev, session.Runtime.Facts!.Value.GetProperty("active_base_revision").GetString());
        Assert.False(session.Runtime.Facts!.Value.GetProperty("active_base_stale").GetBoolean());
    }

    [Fact]
    public async Task FrameWorkspaceViewModel_NumericSave_Rename_Xyz4Pt_BackNext_PostSolveRetake_Rollback_AndBase3Pt()
    {
        using var tr = new StatefulCalibTransport();
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, Opts(), a => a());
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();
        await session.Runtime.SendAsync("CONTEXT", new() { ["role"] = "Expert", ["passcode"] = "kuka_expert" });
        await session.Runtime.SyncAsync();

        using var vm = new FrameWorkspaceViewModel(session.Runtime);
        vm.Selected = vm.Rows.First(r => r.Id == "tool_cal");

        // 1) Numeric Save + Rename (preserving exact name including whitespace tolerance & pose SequenceEqual)
        vm.NumericCommand.Execute(null);
        vm.RecordName = "Tool Numeric Saved";
        vm.X = "12.5"; vm.Y = "-8.25"; vm.Z = "142.5"; vm.A = "35.5"; vm.B = "-15.25"; vm.C = "110.75";
        await vm.NextCommand.ExecuteAsync(null);
        await vm.SaveCommand.ExecuteAsync(null);
        Assert.False(vm.Editing, $"Numeric Save failed: {vm.Notice}");
        Assert.Equal("Tool Numeric Saved", vm.Selected!.Name);

        vm.RenameCommand.Execute(null);
        vm.RecordName = " Tool Renamed ";
        await vm.NextCommand.ExecuteAsync(null);
        await vm.SaveCommand.ExecuteAsync(null);
        Assert.False(vm.Editing, $"Rename failed: {vm.Notice}");
        Assert.Equal(" Tool Renamed ", vm.Selected!.Name);
        Assert.Equal(12.5, vm.Selected.Pose.X);

        // 2) XYZ_4PT: capture 4 -> Solve -> Back -> Next (re-solve idempotent even after daemon closed tcp_calib_active_!) -> Retake post-solve (restores exact PreSessionRevision, NO draft invalidation!) -> re-capture -> Solve -> Save
        string preCalRev = vm.Selected.Revision;
        await vm.BeginMeasuredCommand.ExecuteAsync(null);
        vm.RecordName = "Tool XYZ4 Cal";
        await vm.NextCommand.ExecuteAsync(null); // Identity -> Collect
        for (int i = 0; i < 4; i++)
        {
            tr.LiveQ6 = [0.15 * i, -0.30, 0.50, -0.2 * i, -0.75, 0.2 * i];
            await session.Runtime.SyncAsync();
            vm.CalibrateCommand.Execute(null);
            await vm.ConfirmCaptureCommand.ExecuteAsync(null);
        }
        await vm.NextCommand.ExecuteAsync(null); // CAL_SOLVE #1 (daemon sets _tcpCalActive=false!)
        Assert.True(vm.CalibrationResult);
        Assert.False(vm.DraftInvalidated);
        Assert.Equal(preCalRev, vm.Selected!.Revision);

        // Result -> Back -> Next MUST succeed idempotently!
        vm.BackCommand.Execute(null);
        Assert.True(vm.CalibrationCollect);
        await vm.NextCommand.ExecuteAsync(null); // CAL_SOLVE #2
        Assert.True(vm.CalibrationResult, $"Result->Back->Next failed: {vm.Notice}");
        Assert.True(vm.CanSave);

        // Post-solve Retake on point index 2: rolls back tool to exact PreSessionRevision so draft stays VALID!
        vm.MeasurementPointsCommand.Execute(null);
        vm.SelectedMeasurement = 2;
        await vm.RetakeCommand.ExecuteAsync(null);
        Assert.Equal(2, vm.CapturedCount);
        Assert.False(vm.DraftInvalidated, $"Post-solve retake invalidated draft: {vm.Notice}");
        Assert.Equal(preCalRev, vm.Selected!.Revision);

        for (int i = 2; i < 4; i++)
        {
            tr.LiveQ6 = [0.18 * i, -0.28, 0.52, -0.22 * i, -0.72, 0.25 * i];
            await session.Runtime.SyncAsync();
            vm.CalibrateCommand.Execute(null);
            await vm.ConfirmCaptureCommand.ExecuteAsync(null);
        }
        await vm.NextCommand.ExecuteAsync(null); // CAL_SOLVE #3
        Assert.True(vm.CanSave);
        await vm.SaveCommand.ExecuteAsync(null); // CAL_SAVE
        Assert.False(vm.Editing, $"XYZ4 Save failed: {vm.Notice}");
        Assert.Equal("Tool XYZ4 Cal", vm.Selected!.Name);
        Assert.True(vm.Selected.XyzKnown);
        Assert.False(vm.Selected.AbcKnown);
        Assert.False(vm.CanUse);
        Assert.Equal("TOOL_ABC_UNKNOWN", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "tool", id = "tool_cal" }))!.Payload.GetProperty("error").GetString());

        // 3) 06-E R3-D2: CAL_CANCEL after CAL_SOLVE performs 0 daemon mutations (rolled_back=false, persisted=false, 0 UPSERT_TOOL/PUBLISH writes!)
        string revBeforeCancel = vm.Selected.Revision;
        int writesBeforeCancel = tr.Recorded.Count(r => r.Type is "UPSERT_TOOL" or "PUBLISH_CALIBRATION_SET");
        var beginRb = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["id"] = "tool_cal", ["expected_revision"] = revBeforeCancel });
        string tokRb = beginRb.GetProperty("token").GetString()!;
        for (int i = 0; i < 4; i++)
            await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tokRb, ["index"] = i, ["q_rad"] = new[] { 0.1 * i, -0.3, 0.5, 0.2 * i, -0.7, 0.0 } });
        await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tokRb });
        var cancelRes = await session.Runtime.SendAsync("CAL_CANCEL", new() { ["token"] = tokRb });
        Assert.False(cancelRes.GetProperty("rolled_back").GetBoolean());
        Assert.False(cancelRes.GetProperty("persisted").GetBoolean());
        Assert.Equal(writesBeforeCancel, tr.Recorded.Count(r => r.Type is "UPSERT_TOOL" or "PUBLISH_CALIBRATION_SET"));
        Assert.Equal(revBeforeCancel, vm.Selected!.Revision);

        // 4) CAL_BEGIN replacing SolvedPendingSave session checks CAS and discards local draft without daemon mutation; local CAL_RETAKE truncates cleanly
        var bRep1 = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["id"] = "tool_cal", ["expected_revision"] = revBeforeCancel });
        string tokRep1 = bRep1.GetProperty("token").GetString()!;
        for (int i = 0; i < 4; i++)
            await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tokRep1, ["index"] = i, ["q_rad"] = new[] { 0.1 * i, -0.3, 0.5, 0.2 * i, -0.7, 0.0 } });
        await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tokRep1 });
        var bRep2 = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["id"] = "tool_cal", ["expected_revision"] = revBeforeCancel });
        string tokRep2 = bRep2.GetProperty("token").GetString()!;
        Assert.NotEqual(tokRep1, tokRep2);
        for (int i = 0; i < 3; i++)
            await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tokRep2, ["index"] = i, ["q_rad"] = new[] { 0.1 * i, -0.3, 0.5, 0.2 * i, -0.7, 0.0 } });
        var retOk = await session.Runtime.SendAsync("CAL_RETAKE", new() { ["token"] = tokRep2, ["index"] = 2 });
        Assert.Equal(2, retOk.GetProperty("count").GetInt32());
        await session.Runtime.SyncAsync();
        Assert.Equal(2, session.Runtime.Facts!.Value.GetProperty("calibration").GetProperty("samples").GetArrayLength());
        await session.Runtime.SendAsync("CAL_CANCEL", new() { ["token"] = tokRep2 });

        // 5) Base 3-point + Back -> Next + Save + UseAsync
        vm.SwitchKindCommand.Execute("base");
        vm.Selected = vm.Rows.First(r => r.Id == "table_01");
        await vm.BeginMeasuredCommand.ExecuteAsync(null);
        vm.RecordName = "Table 3Pt Cal";
        await vm.NextCommand.ExecuteAsync(null);
        double[][] bPts = [[520, 120, 210], [640, 120, 210], [520, 260, 210]];
        for (int i = 0; i < 3; i++)
        {
            tr.LiveTcpXyz = bPts[i];
            await session.Runtime.SyncAsync();
            vm.CalibrateCommand.Execute(null);
            await vm.ConfirmCaptureCommand.ExecuteAsync(null);
        }
        await vm.NextCommand.ExecuteAsync(null); // Solve #1
        vm.BackCommand.Execute(null);
        await vm.NextCommand.ExecuteAsync(null); // Solve #2 (idempotent!)
        Assert.True(vm.CanSave);
        await vm.SaveCommand.ExecuteAsync(null);
        Assert.False(vm.Editing, $"Base3 Save failed: {vm.Notice}");
        await vm.UseCommand.ExecuteAsync(null);
        Assert.Equal("table_01", session.Runtime.Facts!.Value.GetProperty("active_base_id").GetString());
    }

    [Fact]
    public async Task CalibrationExtensionsViewModel_Abc2Point_BaseIndirect_MixedSampleGuard_AndUnsupportedFailClosed()
    {
        using var tr = new StatefulCalibTransport();
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, Opts(), a => a());
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();
        await session.Runtime.SendAsync("CONTEXT", new() { ["role"] = "Expert", ["passcode"] = "kuka_expert" });
        await session.Runtime.SyncAsync();

        using var extVm = new CalibrationExtensionsViewModel(session);
        Assert.True(extVm.ConfirmedPolicy!.Initialized);

        // 1) ABC 2-Point (BAD_POLICY -> Retake -> GOOD_POLICY -> Save)
        extVm.SelectedVariant = CalibrationExtVariant.Abc2Point;
        extVm.SelectedTargetTool = extVm.ToolOptions.First(t => t.Id == "tool_cal");
        await extVm.BeginMethodAsync();
        for (int i = 0; i < 3; i++)
        {
            tr.LiveQ6 = [0.2 * i, -0.35 + 0.05 * i, 0.55, 0.0, -0.8, 0.1 * i];
            await session.Runtime.SyncAsync();
            extVm.CalibratePointCommand.Execute(null);
            await extVm.ConfirmCaptureAsync();
        }
        tr.ForceNextSolveBadQuality = true;
        await extVm.SolveMethodAsync();
        Assert.True(extVm.MethodQualityFailed);
        Assert.False(extVm.CanSaveMethod);

        extVm.SelectedMeasurementIndex = 2;
        await extVm.RetakePointAsync();
        tr.LiveQ6 = [0.45, -0.25, 0.55, 0.0, -0.8, 0.25];
        await session.Runtime.SyncAsync();
        extVm.CalibratePointCommand.Execute(null);
        await extVm.ConfirmCaptureAsync();
        await extVm.SolveMethodAsync();
        Assert.True(extVm.MethodQualityPass);
        extVm.MethodRecordName = "Tool ABC 2Pt";
        await extVm.SaveMethodAsync(handoffToAbcWorld: false);
        Assert.Contains(extVm.ToolOptions, t => t.Id == "tool_cal" && t.Name == "Tool ABC 2Pt" && t.AbcKnown);

        // 2) Base Indirect 4 CAD correspondences + mixed q_rad / point_base_mm guard (0 NRE!)
        var bMix = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "base", ["method"] = "BASE_INDIRECT", ["id"] = "table_01" });
        string tMix = bMix.GetProperty("token").GetString()!;
        await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tMix, ["index"] = 0, ["cad_point"] = new[] { 0.0, 0.0, 0.0 }, ["q_rad"] = new[] { 0.0, -0.3, 0.5, 0.0, -0.8, 0.0 } });
        var mixErr = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_CAPTURE", token = tMix, index = 1, cad_point = new[] { 100.0, 0.0, 0.0 }, point_base_mm = new[] { 620.0, -20.0, 410.0 } });
        Assert.False(mixErr!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("CALIB_MIXED_SAMPLE_SOURCES", mixErr.Payload.GetProperty("error").GetString());
        await session.Runtime.SendAsync("CAL_CANCEL", new() { ["token"] = tMix });

        extVm.SelectedVariant = CalibrationExtVariant.BaseIndirect;
        extVm.SelectedTargetBase = extVm.BaseOptions.First(b => b.Id == "table_01");
        await extVm.BeginMethodAsync();
        double[][] measured = [[620, -120, 410], [620, 30, 410], [440, 30, 410], [440, -80, 500]];
        for (int i = 0; i < 4; i++)
        {
            tr.LiveTcpXyz = measured[i];
            await session.Runtime.SyncAsync();
            extVm.CalibratePointCommand.Execute(null);
            await extVm.ConfirmCaptureAsync();
        }
        await extVm.SolveMethodAsync();
        Assert.True(extVm.MethodQualityPass);
        Assert.All(extVm.IndirectCadRows, r => Assert.NotNull(r.ErrorMm));
        extVm.MethodRecordName = "Table Indirect 4Pt";
        await extVm.SaveMethodAsync(handoffToAbcWorld: false);
        Assert.Contains(extVm.BaseOptions, b => b.Id == "table_01" && b.Name == "Table Indirect 4Pt");

        // 3) Unsupported methods & policy/sim ops fail closed transparently
        foreach (var badMethod in new[] { "ABC_WORLD_5D", "ABC_WORLD_6D", "XYZ_REFERENCE" })
        {
            var r = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal", method = badMethod });
            Assert.False(r!.Payload.GetProperty("success").GetBoolean());
            Assert.False(r.Payload.GetProperty("accepted").GetBoolean());
            Assert.Equal($"UNSUPPORTED_CALIB_METHOD_BY_DAEMON:{badMethod}", r.Payload.GetProperty("error").GetString());
        }
        foreach (var badOp in new[] { "CAL_POLICY_SAVE", "CAL_SIM_SAMPLE" })
        {
            var r = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = badOp });
            Assert.False(r!.Payload.GetProperty("success").GetBoolean());
            Assert.False(r.Payload.GetProperty("accepted").GetBoolean());
            Assert.Equal($"UNSUPPORTED_DAEMON_IPC:{badOp}", r.Payload.GetProperty("error").GetString());
        }
    }

    [Fact]
    public async Task AdversarialValidation_SafetyPreconditions_RefreshFailClosed_AndModelReset()
    {
        using var tr = new StatefulCalibTransport();
        tr.InjectBadParentAndNonOrthoFrames = true;
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, Opts(), a => a());
        await session.ConnectAsync();

        // Fail initial GET_CALIBRATION_STATE: must NOT lock bases to only [world] or pin stale revision; recovers on next SYNC
        tr.FailNextGetCalibState = true;
        await session.Runtime.SyncAsync();
        Assert.Single(session.Runtime.Facts!.Value.GetProperty("bases").EnumerateArray());
        await session.Runtime.SyncAsync();
        var basesList = session.Runtime.Facts!.Value.GetProperty("bases").EnumerateArray().Select(b => b.GetProperty("id").GetString()).ToArray();
        Assert.Contains("table_01", basesList);
        Assert.DoesNotContain("bad_parent_num", basesList);
        Assert.DoesNotContain("bad_non_ortho", basesList);

        // Strict optional JSON parsing: empty/non-string expected_revision, method, name_only, path traversal, DOS names, out-of-range pose, name_only on missing ID
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_cal", name = "X", expected_revision = "", pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_cal", name = "X", expected_revision = 123, pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_cal", name = "X", name_only = "true", pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("TOOL_NOT_FOUND", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "nonexistent_t", name = "X", name_only = true, pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("error").GetString());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "../evil", name = "X", pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "CON", name = "X", pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_cal", name = "X", pose = new[] { 200000.0, 0.0, 0.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_cal", name = "X", pose = new[] { 0.0, 0.0, 0.0, 400.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "tool", id = "../evil" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "tool" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal", method = 123 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal", method = "ABC_2POINT", preserved_tcp_xyz_mm = new[] { 6000.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());

        // Refresh readback failure on FRAME_SAVE / FRAME_USE fails closed (never returns Ok with stale cache!)
        tr.FailNextGetToolList = true;
        Assert.Equal("TOOL_CATALOG_UNAVAILABLE", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_cal", name = "FailRead", pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("error").GetString());
        tr.FailNextGetCalibState = true;
        Assert.Equal("CALIB_STATE_UNAVAILABLE", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "base", id = "table_01" }))!.Payload.GetProperty("error").GetString());

        // CAL_CANCEL rejects empty/wrong token
        var bTok = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["id"] = "tool_cal" });
        string tok = bTok.GetProperty("token").GetString()!;
        Assert.Equal("CALIB_TOKEN_MISMATCH", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_CANCEL", token = "" }))!.Payload.GetProperty("error").GetString());
        Assert.Equal("CALIB_TOKEN_MISMATCH", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_CANCEL", token = 0 }))!.Payload.GetProperty("error").GetString());
        Assert.Equal("INVALID_SAMPLE_ID", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_CAPTURE", token = tok, sample_id = "" }))!.Payload.GetProperty("error").GetString());

        // 5-DOF robot (< 6 joints) MUST fail closed on live XYZ_4PT capture (0 silent zero-fill!)
        tr.ActiveJointsOverride = 5;
        Assert.Equal("JOINT_POSITIONS_UNAVAILABLE", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_CAPTURE", token = tok }))!.Payload.GetProperty("error").GetString());
        tr.ActiveJointsOverride = 6;
        await session.Runtime.SendAsync("CAL_CANCEL", new() { ["token"] = tok });

        // Safety preconditions: Active Job, Non-T1 modes, Jogging active, E-stop / MotionLocked, Unhomed
        tr.ForceJobRunning = true;
        Assert.Equal("JOB_ACTIVE_BLOCKED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal" }))!.Payload.GetProperty("error").GetString());
        Assert.Equal("JOB_ACTIVE_BLOCKED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "base", id = "table_01" }))!.Payload.GetProperty("error").GetString());
        tr.ForceJobRunning = false;

        foreach (var badMode in new[] { "T2", "AUT", "AUT_EXT" })
        {
            await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = badMode });
            Assert.Equal("MODE_FORBIDDEN_REQUIRES_T1", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal" }))!.Payload.GetProperty("error").GetString());
        }
        await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = "T1" });

        // Active jog blocks FRAME_USE kind="base" & CAL_BEGIN
        await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = true });
        await session.Runtime.SendAsync("JOG_BEGIN", new() { ["axis"] = 0, ["direction"] = 1, ["speed"] = 1.0 });
        Assert.Equal("MOTION_ACTIVE_CALIB_BLOCKED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "base", id = "table_01" }))!.Payload.GetProperty("error").GetString());
        Assert.Equal("MOTION_ACTIVE_CALIB_BLOCKED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal" }))!.Payload.GetProperty("error").GetString());
        await session.Runtime.SendAsync("JOG_STOP", new());
        await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = false });

        // E-stop MotionLocked blocks FRAME_USE kind="base", FRAME_SAVE, CAL_BEGIN
        tr.Faults.Inject(MockFaultScenario.EstopActive);
        Assert.Equal("SAFETY_MOTION_LOCKED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "base", id = "table_01" }))!.Payload.GetProperty("error").GetString());
        Assert.Equal("SAFETY_MOTION_LOCKED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_cal", name = "Blocked", pose = new[] { 0.0, 0.0, 100.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("error").GetString());
        Assert.Equal("SAFETY_MOTION_LOCKED", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal" }))!.Payload.GetProperty("error").GetString());
        tr.Faults.Clear();

        // MODEL switch & Disconnect/Reconnect reset active base + cache cleanly, and concurrent Disconnect never deadlocks (leaf lock invariant)
        await session.Runtime.SyncAsync();
        await session.Runtime.SendAsync("FRAME_USE", new() { ["kind"] = "base", ["id"] = "table_01" });
        Assert.Equal("table_01", session.Runtime.Facts!.Value.GetProperty("active_base_id").GetString());
        await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "default_6dof" });
        Assert.Equal("world", session.Runtime.Facts!.Value.GetProperty("active_base_id").GetString());
        await session.Runtime.SendAsync("FRAME_USE", new() { ["kind"] = "base", ["id"] = "table_01" });
        session.Disconnect();
        Assert.False(session.State.IsConnected);
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();
        Assert.Equal("world", session.Runtime.Facts!.Value.GetProperty("active_base_id").GetString());

        // Stress concurrent Disconnect() vs HMI_SIM FRAME_USE / CAL_BEGIN / SYNC to verify zero AB-BA deadlock
        var stressSw = Stopwatch.StartNew();
        for (int iter = 0; iter < 8; iter++)
        {
            var t1 = Task.Run(async () =>
            {
                await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "base", id = "table_01" });
                await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal" });
            });
            var t2 = Task.Run(() => adapter.Disconnect());
            await Task.WhenAll(t1, t2).WaitAsync(TimeSpan.FromSeconds(2));
            Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
        }
        Assert.True(stressSw.ElapsedMilliseconds < 5000);

        // Unhomed robot rejects CAL_BEGIN
        using var trUnhomed = new StatefulCalibTransport(startHomed: false);
        using var adUnhomed = new GenericDaemonIpcAdapter(trUnhomed, staleTimeoutMs: 250);
        Assert.True(await adUnhomed.ConnectAsync("inmem://rep", "inmem://pub"));
        Assert.Equal("ROBOT_NOT_READY_OR_UNHOMED", (await adUnhomed.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_BEGIN", kind = "tool", id = "tool_cal" }))!.Payload.GetProperty("error").GetString());
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_FramesAndCalibBridge_RealControllerAndPerceptionDaemons()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string realDir = Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(realDir), $"ROBOTHMI_REAL_ROBOTS_DIR not found: {realDir}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_b24_u1_live_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins"), hmiWs = Path.Combine(runRoot, "hmi_ws");
        string percDir = Path.Combine(dataRoot, "sessions", "sess_b24_u1_perc");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, pinDir, hmiWs, percDir }) Directory.CreateDirectory(d);
        foreach (var yf in Directory.GetFiles(realDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));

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
                "--initial-model", "kuka_kr10r1420", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", "sess_b24_u1", "--operator-id", "op_kuka", "--ready-file", readyFile,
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
            Assert.True(await adapter.AcquireMastershipAsync());
            await session.Runtime.SyncAsync();
            Assert.True(session.Runtime.Fresh);

            // 1) 0.000 mm FK parity + 64-hex catalog revisions
            var kukaPkg = RobotPackageAndMeshLoader.LoadRobotYaml(localPkg, "kuka_kr10r1420.yaml");
            var jp = adapter.LastSnapshot.JointPositions!;
            var qRef = jp.QRad ?? jp.Q11!;
            double fkErrMm = (NdofKinematics3D.ComputeFk(kukaPkg, qRef).WorldTcp.P - new Vec3d(jp.TcpXyzMm![0], jp.TcpXyzMm[1], jp.TcpXyzMm[2])).Length;
            Assert.True(fkErrMm <= 1e-3, $"FK parity drift: {fkErrMm:E3} mm");
            string activeTorchRev = session.Runtime.Facts!.Value.GetProperty("active_tool_revision").GetString()!;
            AssertHex64(activeTorchRev);

            // 2) Secondary tool save MUST keep active_tool_stale == false; certified active TCP mismatch & base numeric save fail-closed
            var saveSec = await session.Runtime.SendAsync("FRAME_SAVE", new() { ["kind"] = "tool", ["id"] = "tool_u1_sec", ["name"] = "Secondary MIG", ["pose"] = new[] { 15.0, -10.0, 140.0, 20.0, -5.0, 10.0 }, ["name_only"] = false });
            string secRev = saveSec.GetProperty("revision").GetString()!;
            AssertHex64(secRev);
            Assert.False(session.Runtime.Facts!.Value.GetProperty("active_tool_stale").GetBoolean());
            Assert.Equal(activeTorchRev, session.Runtime.Facts!.Value.GetProperty("active_tool_revision").GetString());
            Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = jp.TcpId, name = "Tamper", pose = new[] { 99.0, 99.0, 99.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("success").GetBoolean());
            Assert.Equal("BASE_NUMERIC_SAVE_UNSUPPORTED_BY_DAEMON", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "base", id = "wp_u1_num", name = "No Base Numeric", pose = new[] { 500.0, 0.0, 300.0, 0.0, 0.0, 0.0 } }))!.Payload.GetProperty("error").GetString());

            // 3) Real XYZ_4PT with live CAL_RETAKE replay + idempotent 2nd CAL_SOLVE + TOOL_ABC_UNKNOWN block before ABC_2POINT
            double[][] wristPoses =
            [
                [qRef[0], qRef[1], qRef[2],  0.0,  0.2,  0.0],
                [qRef[0], qRef[1], qRef[2],  0.7,  0.5, -0.4],
                [qRef[0], qRef[1], qRef[2], -0.7,  0.4,  0.6],
                [qRef[0], qRef[1], qRef[2],  0.3, -0.5,  0.8]
            ];
            var bXyz = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["method"] = "XYZ_4PT", ["id"] = "tool_u1_xyz4" });
            string tXyz = bXyz.GetProperty("token").GetString()!;
            await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tXyz, ["index"] = 0, ["q_rad"] = wristPoses[0] });
            await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tXyz, ["index"] = 1, ["q_rad"] = wristPoses[1] });
            var rtLive = await session.Runtime.SendAsync("CAL_RETAKE", new() { ["token"] = tXyz, ["index"] = 1 });
            Assert.Equal(1, rtLive.GetProperty("count").GetInt32());
            for (int i = 1; i < 4; i++)
                await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tXyz, ["index"] = i, ["q_rad"] = wristPoses[i] });
            var sXyz1 = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tXyz });
            Assert.Equal("GOOD_SIM", sXyz1.GetProperty("result").GetProperty("quality").GetString());
            Assert.True(sXyz1.GetProperty("result").GetProperty("rms_mm").GetDouble() < 0.05);
            // Live idempotent re-solve after daemon closed tcp_calib_active_ (Result -> Back -> Next)
            var sXyz2 = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tXyz });
            Assert.Equal(sXyz1.GetProperty("result").GetProperty("result_token").GetString(), sXyz2.GetProperty("result").GetProperty("result_token").GetString());
            var svXyz = await session.Runtime.SendAsync("CAL_SAVE", new() { ["token"] = tXyz, ["result_token"] = sXyz1.GetProperty("result").GetProperty("result_token").GetString(), ["name"] = "Live XYZ4 Tool" });
            AssertHex64(svXyz.GetProperty("revision").GetString());
            Assert.Equal("TOOL_ABC_UNKNOWN", (await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "tool", id = "tool_u1_xyz4" }))!.Payload.GetProperty("error").GetString());

            // 4) Live 06-E R3-D2: CAL_CANCEL after CAL_SOLVE performs 0 daemon mutations (rolled_back=false, exact PreSessionRevision intact)
            var bCancel = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["method"] = "XYZ_4PT", ["id"] = "tool_u1_sec", ["expected_revision"] = secRev });
            string tCancel = bCancel.GetProperty("token").GetString()!;
            for (int i = 0; i < 4; i++) await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tCancel, ["index"] = i, ["q_rad"] = wristPoses[i] });
            await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tCancel });
            var cancelLive = await session.Runtime.SendAsync("CAL_CANCEL", new() { ["token"] = tCancel });
            Assert.False(cancelLive.GetProperty("rolled_back").GetBoolean());
            Assert.False(cancelLive.GetProperty("persisted").GetBoolean());
            string secRevAfterCancel = session.Runtime.Facts!.Value.GetProperty("tools").EnumerateArray().First(t => t.GetProperty("id").GetString() == "tool_u1_sec").GetProperty("revision").GetString()!;
            Assert.Equal(secRev, secRevAfterCancel);

            // 5) Real ABC_2POINT on tool_u1_xyz4
            var bAbc = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["method"] = "ABC_2POINT", ["id"] = "tool_u1_xyz4" });
            string tAbc = bAbc.GetProperty("token").GetString()!;
            double[][] abcQs = [[qRef[0], qRef[1], qRef[2], qRef[3], qRef[4], qRef[5]], [qRef[0] + 0.18, qRef[1], qRef[2], qRef[3], qRef[4], qRef[5]], [qRef[0], qRef[1] + 0.15, qRef[2], qRef[3], qRef[4], qRef[5]]];
            for (int i = 0; i < 3; i++) await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tAbc, ["index"] = i, ["q_rad"] = abcQs[i] });
            var sAbc = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tAbc });
            Assert.Equal("GOOD_POLICY", sAbc.GetProperty("result").GetProperty("quality").GetString());
            AssertHex64((await session.Runtime.SendAsync("CAL_SAVE", new() { ["token"] = tAbc, ["result_token"] = sAbc.GetProperty("result").GetProperty("result_token").GetString(), ["name"] = "Live 6D Tool" })).GetProperty("revision").GetString());

            // 6) Real BASE_3PT + BASE_INDIRECT 4-point + FRAME_USE activation
            var bBase3 = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "base", ["method"] = "BASE_3PT", ["id"] = "wp_u1_3pt" });
            string tB3 = bBase3.GetProperty("token").GetString()!;
            double[][] b3Pts = [[500, 100, 200], [650, 100, 200], [500, 280, 200]];
            for (int i = 0; i < 3; i++) await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tB3, ["index"] = i, ["point_base_mm"] = b3Pts[i] });
            var sB3 = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tB3 });
            Assert.Equal("GOOD_SIM", sB3.GetProperty("result").GetProperty("quality").GetString());
            AssertHex64((await session.Runtime.SendAsync("CAL_SAVE", new() { ["token"] = tB3, ["result_token"] = sB3.GetProperty("result").GetProperty("result_token").GetString(), ["name"] = "Live Base 3Pt" })).GetProperty("revision").GetString());

            var bInd = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "base", ["method"] = "BASE_INDIRECT", ["id"] = "wp_u1_ind4" });
            string tInd = bInd.GetProperty("token").GetString()!;
            var tfTrue = RigidTransform3d.FromXyzRpy(new Vec3d(620, -120, 410), new Vec3d(0.05, -0.04, 0.20));
            double[][] cad4 = [[0, 0, 0], [120, 0, 0], [0, 90, 0], [40, 35, 45]];
            for (int i = 0; i < 4; i++)
            {
                var p = tfTrue.TransformPoint(new Vec3d(cad4[i][0], cad4[i][1], cad4[i][2]));
                await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tInd, ["index"] = i, ["cad_point"] = cad4[i], ["point_base_mm"] = new[] { p.X, p.Y, p.Z } });
            }
            var sInd = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tInd });
            Assert.Equal("GOOD_POLICY", sInd.GetProperty("result").GetProperty("quality").GetString());
            Assert.True(sInd.GetProperty("result").GetProperty("rms_mm").GetDouble() < 1e-3);
            string revInd = (await session.Runtime.SendAsync("CAL_SAVE", new() { ["token"] = tInd, ["result_token"] = sInd.GetProperty("result").GetProperty("result_token").GetString(), ["name"] = "Live Base Indirect" })).GetProperty("revision").GetString()!;
            AssertHex64(revInd);
            var useInd = await session.Runtime.SendAsync("FRAME_USE", new() { ["kind"] = "base", ["id"] = "wp_u1_ind4", ["expected_revision"] = revInd });
            Assert.Equal(revInd, useInd.GetProperty("revision").GetString());
            Assert.Equal("wp_u1_ind4", session.Runtime.Facts!.Value.GetProperty("active_base_id").GetString());
            Assert.False(session.Runtime.Facts!.Value.GetProperty("active_base_stale").GetBoolean());

            // 7) F058 sudden kill <= 250 ms
            var sw = Stopwatch.StartNew();
            daemonProc.Kill(entireProcessTree: true); daemonProc.WaitForExit(1000);
            var dead = await adapter.GetStatusAsync();
            sw.Stop();
            Assert.Null(dead); Assert.False(adapter.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 reaction exceeded 250 ms: {sw.Elapsed.TotalMilliseconds:F2} ms");
            Console.WriteLine($"LIVE_B24_U1_FRAMES_CALIB_PASS fk_err_mm={fkErrMm:E3} f058_ms={sw.Elapsed.TotalMilliseconds:F2}");
        }
        finally
        {
            CleanupProcess(daemonProc, stopFile); CleanupProcess(percProc, percStop);
            if (daemonPid > 0) Assert.False(IsPidAlive(daemonPid), $"Leaked controller daemon PID {daemonPid}");
            if (percPid > 0) Assert.False(IsPidAlive(percPid), $"Leaked perception daemon PID {percPid}");
        }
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
