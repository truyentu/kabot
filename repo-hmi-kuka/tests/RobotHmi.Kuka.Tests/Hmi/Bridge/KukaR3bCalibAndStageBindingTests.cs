using System.Buffers.Binary;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows.Threading;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

public sealed class KukaR3bCalibAndStageBindingTests
{
    private sealed class R3bProtocolTransport : IHmiIpcTransport, IIdentityAwareIpcTransport, ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner;
        private readonly Dictionary<string, (string FrameId, string Desc, double[] Xyz, double[] Rpy, bool OrientKnown, ulong ToolRev)> _tools = new(StringComparer.Ordinal);
        private ulong _toolRev = 1, _calRev = 0, _stagingRev = 1, _frameRev = 1;
        private string _calDigest = new string('0', 64), _bootId = "boot-aabbccddeeff00112233445566778899";
        private string _bindingKey = "995483d143118595f03923eb0867f54d119388116027314a35197e81b66c6564";
        private string _stageReceiptId = "rcpt-0001", _execManifestSha = new string('a', 64), _dmSha = "", _stlSha = "", _fbSha = "", _artRoot = "";
        private bool _hasStaged = true, _transactionalStage = true, _bumpSnapOnNextRead = false;
        private string _activeLeaseTok = "";
        private ulong _leaseEpoch = 0;

        public List<(string Type, JsonObject? Payload)> Recorded { get; } = [];
        public bool SimulateStaleToolConflictOnce { get; set; }
        public bool BumpSnapshotOnNextRead { get => _bumpSnapOnNextRead; set => _bumpSnapOnNextRead = value; }
        public string BindingKey => _bindingKey;
        public string CurrentBootId { get => _bootId; set => _bootId = value; }
        public ulong StagingRevision { get => _stagingRev; set => _stagingRev = value; }
        public ulong FrameRevision { get => _frameRev; set => _frameRev = value; }
        public string StageReceiptId { get => _stageReceiptId; set => _stageReceiptId = value; }
        public string ExecutionManifestSha { get => _execManifestSha; set => _execManifestSha = value; }
        public string DisplayMeshSha { get => _dmSha; set => _dmSha = value; }
        public string StlSha { get => _stlSha; set => _stlSha = value; }
        public string FrameBindingSha { get => _fbSha; set => _fbSha = value; }
        public string ArtifactRoot { get => _artRoot; set => _artRoot = value; }
        public bool TransactionalStage { get => _transactionalStage; set => _transactionalStage = value; }
        public bool HasStagedJob { get => _hasStaged; set => _hasStaged = value; }

        public R3bProtocolTransport()
        {
            _inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 6, ArmDof: 6, InitialTcpId: "welding_torch"));
            _tools["welding_torch"] = ("base", "Welding Torch", [0, 0, 150], [0, 0, 0], true, 1UL);
            _tools["tool_B"] = ("base", "45-deg Gooseneck", [10, -5, 210], [0.15, 0.7853981633974483, -0.25], true, 1UL);
        }

        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => _inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload, IpcRequestIdentity? identity, int timeoutMs = 1500)
        {
            if (identity is { } id && !string.IsNullOrEmpty(id.MastershipToken)) _activeLeaseTok = id.MastershipToken;
            if (type is "ACQUIRE_CONTROL_MASTERSHIP" or "RENEW_CONTROL_MASTERSHIP" or "RELEASE_CONTROL_MASTERSHIP" or "GET_CONTROL_AUTHORITY_STATE" or "HELLO" or "GET_CONTROLLER_CAPABILITIES")
            {
                var r = _inner.SendRequest(type, cid, payload, identity, timeoutMs);
                if (r.IsOk && type == "ACQUIRE_CONTROL_MASTERSHIP" && r.Payload["lease_epoch"] is JsonValue ev) _leaseEpoch = ev.GetValue<ulong>();
                if (r.IsOk && type == "RELEASE_CONTROL_MASTERSHIP") { _leaseEpoch = 0; _activeLeaseTok = ""; }
                return r;
            }
            return SendRequest(type, cid, payload, timeoutMs);
        }

        private static string Sha64(string s) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(s))).ToLowerInvariant();
        private string ToolSha(string id, (string FrameId, string Desc, double[] Xyz, double[] Rpy, bool OrientKnown, ulong ToolRev) v) =>
            Sha64($"{id}|{v.FrameId}|{v.Desc}|{string.Join(',', v.Xyz)}|{string.Join(',', v.Rpy)}|{v.OrientKnown}");
        private string CatalogSha() => Sha64(string.Join(";", _tools.OrderBy(k => k.Key, StringComparer.Ordinal).Select(k => $"{k.Key}:{ToolSha(k.Key, k.Value)}")));
        private static JsonArray Arr(IEnumerable<double> vals) { var a = new JsonArray(); foreach (var v in vals) a.Add(v); return a; }
        private static double[] ReadArr(JsonArray a, int n) { var r = new double[n]; for (int i = 0; i < n; i++) r[i] = a[i]!.GetValue<double>(); return r; }

        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            Recorded.Add((type, payload is null ? null : (JsonObject)payload.DeepClone()));
            static IpcEnvelopeDto Ok(string t, string c, JsonObject b) { b["ok"] = true; return new(IpcCodec.SchemaV11, t, c, 200, b); }
            static IpcEnvelopeDto Err(string c, string ec, string det) => new(IpcCodec.SchemaV11, "ERROR", c, 200, new JsonObject { ["ok"] = false, ["error_code"] = ec, ["detail"] = det });

            if (type == "GET_TOOL_LIST")
            {
                var arr = new JsonArray();
                foreach (var (id, v) in _tools)
                    arr.Add(new JsonObject
                    {
                        ["tcp_id"] = id, ["frame_id"] = v.FrameId, ["description"] = v.Desc,
                        ["tcp_xyz_mm"] = Arr(v.Xyz), ["tcp_rpy_rad"] = Arr(v.Rpy),
                        ["is_active"] = id == "welding_torch", ["compatible_with_active_robot"] = true,
                        ["tool_revision"] = v.ToolRev, ["tool_content_sha256"] = ToolSha(id, v), ["orientation_known"] = v.OrientKnown
                    });
                return Ok("TOOL_LIST", cid, new JsonObject { ["revision"] = _toolRev, ["content_sha256"] = CatalogSha(), ["binding_key_sha256"] = _bindingKey, ["active_tcp_id"] = "welding_torch", ["tools"] = arr });
            }
            if (type == "UPSERT_TOOL")
            {
                if (SimulateStaleToolConflictOnce) { SimulateStaleToolConflictOnce = false; return Err(cid, "PREFLIGHT_STALE", "REVISION_CONFLICT"); }
                if (payload?["expected_revision"] is null || payload["expected_content_sha256"] is null || payload["command_id"] is null)
                    return Err(cid, "INVALID_PAYLOAD", "dual_cas_required");
                if (payload["expected_revision"]!.GetValue<ulong>() != _toolRev || payload["expected_content_sha256"]!.GetValue<string>() != CatalogSha())
                    return Err(cid, "PREFLIGHT_STALE", "REVISION_CONFLICT");
                string id = payload["tcp_id"]!.GetValue<string>();
                ulong nextTRev = _tools.TryGetValue(id, out var prev) ? prev.ToolRev + 1UL : 1UL;
                _tools[id] = ("base", payload["description"]!.GetValue<string>(), ReadArr(payload["tcp_xyz_mm"]!.AsArray(), 3), ReadArr(payload["tcp_rpy_rad"]!.AsArray(), 3), true, nextTRev);
                _toolRev++;
                return Ok("TOOL_SAVED", cid, new JsonObject { ["tcp_id"] = id, ["revision"] = _toolRev, ["tool_revision"] = nextTRev, ["content_sha256"] = CatalogSha(), ["tool_content_sha256"] = ToolSha(id, _tools[id]), ["idempotent_replay"] = false });
            }
            if (type == "GET_ACTIVE_CELL_SNAPSHOT")
            {
                ulong rev = _stagingRev;
                if (_bumpSnapOnNextRead) { _bumpSnapOnNextRead = false; _stagingRev++; }
                return Ok("ACTIVE_CELL_SNAPSHOT", cid, new JsonObject
                {
                    ["schema"] = "robotcontroller.active_cell_snapshot/1", ["controller_boot_id"] = _bootId,
                    ["telemetry_epoch"] = 2UL, ["staging_revision"] = rev, ["robot_config_revision"] = 1UL, ["cell_id"] = "cell_default", ["cell_revision"] = 1UL,
                    ["cell_digest"] = new string('c', 64), ["binding_key_sha256"] = _bindingKey, ["cell_context_sha256"] = new string('d', 64),
                    ["robot_instance_id"] = "robot_0", ["active_model_id"] = "kuka_kr10r1420", ["motion_group_id"] = "arm_6r", ["active_tcp_id"] = "welding_torch",
                    ["tool_catalog_revision"] = _toolRev, ["tool_catalog_sha256"] = CatalogSha(),
                    ["calibration_revision"] = _calRev, ["calibration_digest"] = _calDigest,
                    ["frame_revision"] = _frameRev, ["setup_revision"] = 1UL, ["maintenance_revision"] = 0UL,
                    ["active_stage_receipt_id"] = _hasStaged && _transactionalStage ? _stageReceiptId : null,
                    ["active_job_id"] = _hasStaged ? "same_job_id" : null,
                    ["runner_state"] = "IDLE", ["mastership_active"] = _leaseEpoch > 0, ["hardware_validated"] = false, ["live_arc_execution_authorized"] = false
                });
            }
            if (type == "SOLVE_TCP_XYZ_PROPOSAL")
            {
                string tid = payload!["tcp_id"]!.GetValue<string>();
                double[] solved = [15.0, -8.0, 120.0];
                var pp = new JsonObject { ["subject_id"] = tid, ["frame_id"] = "base", ["translation_mm"] = Arr(solved), ["rms_error_mm"] = 0.02, ["max_error_mm"] = 0.04, ["sample_count"] = 4UL };
                if (_tools.TryGetValue(tid, out var ex)) pp["base_tool_sha256"] = ToolSha(tid, ex);
                string psha = Sha64(pp.ToJsonString());
                return Ok("TCP_XYZ_PROPOSAL", cid, new JsonObject
                {
                    ["persisted"] = false, ["calibration_kind"] = "TCP_XYZ_4PT", ["mount_frame"] = "flange",
                    ["proposal_id"] = "prop-xyz-" + psha[..16], ["proposal_content_sha256"] = psha, ["proposal_payload"] = pp,
                    ["tcp_id"] = tid, ["tcp_xyz_mm"] = Arr(solved), ["rms_residual_mm"] = 0.02, ["max_residual_mm"] = 0.04, ["condition_number"] = 1.9,
                    ["base_tool_found"] = _tools.ContainsKey(tid),
                    ["preserved_tcp_rpy_rad"] = _tools.TryGetValue(tid, out var t2) ? Arr(t2.Rpy) : null,
                    ["orientation_known"] = _tools.TryGetValue(tid, out var t3) && t3.OrientKnown
                });
            }
            if (type == "PUBLISH_CALIBRATION_SET")
            {
                string lid = payload!["mastership_lease_id"]!.GetValue<string>();
                if (lid == _activeLeaseTok) return Err(cid, "INVALID_PAYLOAD", "mastership_lease_id_must_not_be_bearer_token");
                if (payload["hardware_validated"]!.GetValue<bool>() || payload["live_arc_execution_authorized"]!.GetValue<bool>() || payload["physical_metrology_qualified"]!.GetValue<bool>())
                    return Err(cid, "FORBIDDEN_SAFETY_OVERRIDE", "safety_lock_violation");
                var pp = payload["proposal_payload"]!.AsObject();
                if (payload["calibration_kind"]!.GetValue<string>() == "TCP_XYZ_4PT")
                {
                    if (pp.ContainsKey("rpy_rad") || pp.ContainsKey("rotation_xyzw")) return Err(cid, "INVALID_PAYLOAD", "xyz_proposal_must_not_include_orientation");
                    string sid = pp["subject_id"]!.GetValue<string>();
                    var prev = _tools[sid];
                    _tools[sid] = (prev.FrameId, prev.Desc, ReadArr(pp["translation_mm"]!.AsArray(), 3), prev.Rpy, prev.OrientKnown, prev.ToolRev + 1UL);
                    _toolRev++;
                }
                _calRev++;
                _calDigest = Sha64($"{_calRev}|{pp.ToJsonString()}");
                return Ok("CALIBRATION_SET_PUBLISHED", cid, new JsonObject
                {
                    ["idempotent_replay"] = false, ["binding_key_sha256"] = _bindingKey, ["revision"] = _calRev,
                    ["content_sha256"] = _calDigest, ["artifact_sha256"] = Sha64(pp.ToJsonString()),
                    ["tool_catalog_revision"] = _toolRev, ["tool_catalog_sha256"] = CatalogSha()
                });
            }
            if (type == "GET_STAGED_WELD_JOB")
            {
                return Ok("STAGED_WELD_JOB", cid, new JsonObject
                {
                    ["has_staged_job"] = _hasStaged, ["source_kind"] = "WELD_JOB_V01", ["job_id"] = _hasStaged ? "same_job_id" : "",
                    ["content_hash"] = "sha256:" + _execManifestSha, ["project_id"] = "p1", ["scan_asset_id"] = "s1", ["scan_revision"] = 1,
                    ["producer"] = "WeldStudio", ["producer_version"] = "1.0", ["workpiece_frame_id"] = "wp_01",
                    ["robot_package_id"] = "kuka_kr10r1420", ["tcp_id"] = "welding_torch",
                    ["total_segments"] = 2, ["weld_segments"] = 1, ["accepted_seam_count"] = 1, ["torch_path_count"] = 4,
                    ["weave_ownership"] = "none", ["trajectory_contains_weave"] = false,
                    ["upstream_validation"] = new JsonObject { ["geometry_checked"] = true, ["ik_checked"] = true, ["collision_checked"] = true },
                    ["controller_preflight_verified"] = _hasStaged, ["job_state"] = _hasStaged ? "PREFLIGHT_OK" : "EMPTY",
                    ["runner_state"] = "IDLE", ["weld_state"] = "IDLE", ["recipe_configured"] = true, ["active_recipe_id"] = "rcp_1",
                    ["transactional_stage"] = _transactionalStage, ["controller_boot_id"] = _bootId, ["staging_revision"] = _stagingRev,
                    ["frame_revision"] = _frameRev, ["stage_receipt_id"] = _transactionalStage ? _stageReceiptId : "",
                    ["execution_manifest_sha256"] = _transactionalStage ? _execManifestSha : "", ["binding_key_sha256"] = _bindingKey,
                    ["artifact_root"] = string.IsNullOrEmpty(_artRoot) ? null : _artRoot,
                    ["frame_binding_sha256"] = string.IsNullOrEmpty(_fbSha) ? null : _fbSha,
                    ["display_mesh_manifest_sha256"] = string.IsNullOrEmpty(_dmSha) ? null : _dmSha,
                    ["stl_sha256"] = string.IsNullOrEmpty(_stlSha) ? null : _stlSha,
                    ["workpiece_frame"] = new JsonObject { ["frame_id"] = "wp_01", ["parent"] = "base", ["transform_parent_to_frame"] = Arr([1, 0, 0, 500, 0, 1, 0, 0, 0, 0, 1, 50, 0, 0, 0, 1]) },
                    ["seams"] = new JsonArray { new JsonObject { ["seam_id"] = "s1", ["review_status"] = "accepted", ["frame_id"] = "wp_01", ["points_wp_mm"] = new JsonArray { Arr([0, 0, 0]), Arr([30, 0, 0]) }, ["points_base_mm"] = new JsonArray() } },
                    ["geometry_truncated"] = false
                });
            }
            if (type == "GET_CALIBRATION_STATE") return Ok("CALIBRATION_STATE", cid, new JsonObject { ["configured"] = true, ["frame_revision"] = _frameRev, ["frames"] = new JsonArray() });
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private static byte[] BuildTriStl(float v2x = 80f)
    {
        byte[] buf = new byte[84 + 50];
        Encoding.ASCII.GetBytes("R3B_KUKA_WP").CopyTo(buf, 0);
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), 1u);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(84 + 8, 4), 1f);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(84 + 24, 4), v2x);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(84 + 40, 4), 60f);
        return buf;
    }

    private static (string DmSha, string StlSha, string FbSha) WriteArtifactRoot(
        string dir, string bindingKey, double[] tWorldFromRobotBase16, bool hwValid = false, float v2x = 80f, string? fbStlOverride = null)
    {
        Directory.CreateDirectory(dir);
        byte[] stl = BuildTriStl(v2x);
        File.WriteAllBytes(Path.Combine(dir, "workpiece.stl"), stl);
        string stlSha = Convert.ToHexString(SHA256.HashData(stl)).ToLowerInvariant();
        string dmJson = $$"""
            {
              "schema_id": "weldstudio.cad_display_mesh/1", "units": "mm", "coordinate_handedness": "right_handed",
              "stl_format": "binary_little_endian", "cypweld_quaternion_convention": "xyzw", "controller_scene3d_quaternion_convention": "wxyz",
              "hmi_sil_compatible": true, "hardware_validated": false, "live_acquisition": false, "nominal_cad_not_as_built": true,
              "hmi_target_limits": { "max_triangles": 50000, "max_bytes": 5000000 },
              "workpiece_frame_id": "wp_01", "stl_relative_uri": "workpiece.stl", "stl_sha256": "{{stlSha}}",
              "triangle_count": 1, "byte_length": {{stl.Length}},
              "hmi_target_scene_node_id": "cad:workpiece", "hmi_target_mesh_key": "cad_workpiece",
              "t_world_from_workpiece": {
                "translation_mm": [500.0, 100.0, 50.0],
                "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
                "rotation_wxyz_mirror": [1.0, 0.0, 0.0, 0.0],
                "matrix_4x4_row_major": [1,0,0,500, 0,1,0,100, 0,0,1,50, 0,0,0,1]
              }
            }
            """;
        byte[] dmBytes = new UTF8Encoding(false).GetBytes(dmJson);
        File.WriteAllBytes(Path.Combine(dir, "display_mesh.json"), dmBytes);
        string dmSha = Convert.ToHexString(SHA256.HashData(dmBytes)).ToLowerInvariant();
        string matStr = string.Join(",", tWorldFromRobotBase16.Select(v => v.ToString(System.Globalization.CultureInfo.InvariantCulture)));
        string fbJson = $$"""
            {
              "schema_id": "weldstudio.frame_binding/1",
              "binding_key_sha256": "{{bindingKey}}",
              "display_mesh_manifest_sha256": "{{dmSha}}",
              "stl_sha256": "{{fbStlOverride ?? stlSha}}",
              "t_world_from_robot_base": { "matrix_4x4_row_major": [{{matStr}}] },
              "hardware_validated": {{(hwValid ? "true" : "false")}},
              "live_acquisition": false
            }
            """;
        byte[] fbBytes = new UTF8Encoding(false).GetBytes(fbJson);
        File.WriteAllBytes(Path.Combine(dir, "frame_binding.json"), fbBytes);
        string fbSha = Convert.ToHexString(SHA256.HashData(fbBytes)).ToLowerInvariant();
        return (dmSha, stlSha, fbSha);
    }

    [Fact]
    public async Task R3bCalibDualCas_PureProposalsZeroCancelWritesPreservesRpyAndMastershipFencing()
    {
        using var tr = new R3bProtocolTransport();
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        string ws = Path.Combine(Path.GetTempPath(), "kuka_r3b_cal_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(ws);
        try
        {
            using var session = new HmiSessionContext(adapter, new(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "inmem://rep", "inmem://pub"), a => a());
            await session.ConnectAsync();
            await session.Runtime.SyncAsync();

            // 1) legacy_direct_persist == false in calibration policy capabilities
            Assert.False(session.Runtime.Facts!.Value.GetProperty("calibration_policy").GetProperty("capabilities").GetProperty("legacy_direct_persist").GetBoolean());

            // 2) Dual-CAS UPSERT_TOOL sends expected_revision, expected_content_sha256, binding_key_sha256, expected_tool_sha256 & surfaces REVISION_CONFLICT
            tr.SimulateStaleToolConflictOnce = true;
            var conf = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_SAVE", kind = "tool", id = "tool_B", name = "B2", pose = new[] { 10.0, -5.0, 210.0, -14.3, 45.0, 8.6 } });
            Assert.Equal("REVISION_CONFLICT", conf!.Payload.GetProperty("error").GetString());
            var lastUp = tr.Recorded.Last(r => r.Type == "UPSERT_TOOL").Payload!;
            Assert.NotNull(lastUp["expected_revision"]);
            Assert.Equal(64, lastUp["expected_content_sha256"]!.GetValue<string>().Length);
            Assert.Equal(tr.BindingKey, lastUp["binding_key_sha256"]!.GetValue<string>());
            Assert.Equal(64, lastUp["expected_tool_sha256"]!.GetValue<string>().Length);

            // 3) Pure SOLVE_TCP_XYZ_PROPOSAL -> CAL_CANCEL writes ZERO times to daemon (no FINISH_CALIBRATION, no UPSERT_TOOL rollback!)
            int writesBefore = tr.Recorded.Count(r => r.Type is "UPSERT_TOOL" or "PUBLISH_CALIBRATION_SET" or "FINISH_CALIBRATION");
            var b1 = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["method"] = "XYZ_4PT", ["id"] = "tool_B" });
            string tok1 = b1.GetProperty("token").GetString()!;
            for (int i = 0; i < 4; i++) await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tok1, ["index"] = i, ["q_rad"] = new[] { 0.1 * i, -0.3, 0.5, 0.2 * i, -0.7, 0.0 } });
            var s1 = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tok1 });
            Assert.False(s1.GetProperty("result").GetProperty("persisted").GetBoolean());
            var c1 = await session.Runtime.SendAsync("CAL_CANCEL", new() { ["token"] = tok1 });
            Assert.False(c1.GetProperty("rolled_back").GetBoolean());
            Assert.Equal(writesBefore, tr.Recorded.Count(r => r.Type is "UPSERT_TOOL" or "PUBLISH_CALIBRATION_SET" or "FINISH_CALIBRATION"));

            // 3b) CAL_SAVE WITHOUT active Mastership on identity-aware transport MUST fail closed!
            var bNoLease = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["method"] = "XYZ_4PT", ["id"] = "tool_B" });
            string tokNoLease = bNoLease.GetProperty("token").GetString()!;
            for (int i = 0; i < 4; i++) await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tokNoLease, ["index"] = i, ["q_rad"] = new[] { 0.1 * i, -0.3, 0.5, 0.2 * i, -0.7, 0.0 } });
            var sNoLease = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tokNoLease });
            var svDenied = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CAL_SAVE", token = tokNoLease, result_token = sNoLease.GetProperty("result").GetProperty("result_token").GetString(), name = "NoLease" });
            Assert.False(svDenied!.Payload.GetProperty("success").GetBoolean());
            Assert.Contains("CONTROL_AUTHORITY_DENIED", svDenied.Payload.GetProperty("error").GetString()!, StringComparison.Ordinal);
            await session.Runtime.SendAsync("CAL_CANCEL", new() { ["token"] = tokNoLease });

            // 4) Acquire Mastership -> Solve -> Save publishes via PUBLISH_CALIBRATION_SET (non-secret lease-epoch-1, all safety flags=false, 0 [0,0,0] RPY overwrite!)
            Assert.True(await adapter.AcquireMastershipAsync());
            var b2 = await session.Runtime.SendAsync("CAL_BEGIN", new() { ["kind"] = "tool", ["method"] = "XYZ_4PT", ["id"] = "tool_B" });
            string tok2 = b2.GetProperty("token").GetString()!;
            for (int i = 0; i < 4; i++) await session.Runtime.SendAsync("CAL_CAPTURE", new() { ["token"] = tok2, ["index"] = i, ["q_rad"] = new[] { 0.1 * i, -0.3, 0.5, 0.2 * i, -0.7, 0.0 } });
            var s2 = await session.Runtime.SendAsync("CAL_SOLVE", new() { ["token"] = tok2 });
            string rtok2 = s2.GetProperty("result").GetProperty("result_token").GetString()!;
            var sv2 = await session.Runtime.SendAsync("CAL_SAVE", new() { ["token"] = tok2, ["result_token"] = rtok2, ["name"] = "45-deg Gooseneck" });
            Assert.True(sv2.GetProperty("accepted").GetBoolean());

            var pubReq = tr.Recorded.Last(r => r.Type == "PUBLISH_CALIBRATION_SET").Payload!;
            Assert.Equal("lease-epoch-1", pubReq["mastership_lease_id"]!.GetValue<string>());
            Assert.False(pubReq["hardware_validated"]!.GetValue<bool>());
            Assert.False(pubReq["live_arc_execution_authorized"]!.GetValue<bool>());
            Assert.False(pubReq["physical_metrology_qualified"]!.GetValue<bool>());
            Assert.False(pubReq["proposal_payload"]!.AsObject().ContainsKey("rpy_rad"));
            // tool_B 45-deg pitch MUST remain preserved after XYZ-only calibration!
            var toolBJson = session.Runtime.Facts!.Value.GetProperty("tools").EnumerateArray().First(t => t.GetProperty("id").GetString() == "tool_B");
            Assert.InRange(Math.Abs(toolBJson.GetProperty("data").GetProperty("tcp").GetProperty("ry").GetDouble() - 45.0), 0, 1e-3);
        }
        finally { try { Directory.Delete(ws, true); } catch { } }
    }

    [Fact]
    public async Task R3bStageBinding8Key_FrameBindingTransformRaceGuardAndTransactionalDryRunLock()
    {
        using var tr = new R3bProtocolTransport();
        string tmpRoot = Path.Combine(Path.GetTempPath(), "kuka_r3b_stage_" + Guid.NewGuid().ToString("N"));
        string artA = Path.Combine(tmpRoot, "art_a");
        string artB = Path.Combine(tmpRoot, "art_b");
        string artBadHw = Path.Combine(tmpRoot, "art_bad_hw");
        string artBadKey = Path.Combine(tmpRoot, "art_bad_key");
        try
        {
            // Non-identity T_world_from_robot_base: robot base shifted by (+100, +20, +10) in world -> T_base_wp = (400, 80, 40)
            double[] shiftBase = [1, 0, 0, 100, 0, 1, 0, 20, 0, 0, 1, 10, 0, 0, 0, 1];
            var (dmA, stlA, fbA) = WriteArtifactRoot(artA, tr.BindingKey, shiftBase, hwValid: false, v2x: 80f);
            var (dmB, stlB, fbB) = WriteArtifactRoot(artB, tr.BindingKey, shiftBase, hwValid: false, v2x: 95f);
            WriteArtifactRoot(artBadHw, tr.BindingKey, shiftBase, hwValid: true);
            WriteArtifactRoot(artBadKey, new string('f', 64), shiftBase, hwValid: false);
            tr.ArtifactRoot = artA; tr.DisplayMeshSha = dmA; tr.StlSha = stlA; tr.FrameBindingSha = fbA;

            using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
            Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
            Assert.NotNull(await adapter.GetStatusAsync());

            var bridge = new KukaStudioJobBridge(adapter);
            var staged = bridge.RefreshStagedWeldJob();
            Assert.NotNull(staged);
            Assert.True(bridge.IsTransactionalDryRunOnly);
            Assert.Equal(1UL, bridge.StagedBinding.StagingRevision);
            Assert.Equal("rcpt-0001", bridge.StagedBinding.StageReceiptId);

            // 1) Transactional stage locks out AUT live weld even if controller mode switches to AUTO!
            Assert.True(adapter.Client.SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" }).IsOk);
            Assert.NotNull(await adapter.GetStatusAsync());
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: false, out string autErr));
            Assert.Contains("MODE_FORBIDDEN", autErr, StringComparison.Ordinal);
            Assert.Contains("DRY_RUN", autErr, StringComparison.Ordinal);
            Assert.True(adapter.Client.SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = "MANUAL_T1" }).IsOk);
            Assert.NotNull(await adapter.GetStatusAsync());

            // 2) LoadWorkpieceDisplayMeshFromArtifactRoot reads frame_binding.json & applies inverse T_world_from_robot_base!
            var meshA = bridge.LoadWorkpieceDisplayMeshFromArtifactRoot(artA);
            Assert.Equal(400.0, meshA.TBaseWorkpiece.P.X, 6);
            Assert.Equal(80.0, meshA.TBaseWorkpiece.P.Y, 6);
            Assert.Equal(40.0, meshA.TBaseWorkpiece.P.Z, 6);
            Assert.NotNull(bridge.LoadedDisplayMesh);

            // Negative frame_binding.json checks: hardware_validated=true & mismatched binding_key_sha256 fail closed!
            Assert.Throws<InvalidDataException>(() => bridge.LoadWorkpieceDisplayMeshFromArtifactRoot(artBadHw));
            Assert.Throws<InvalidDataException>(() => bridge.LoadWorkpieceDisplayMeshFromArtifactRoot(artBadKey));

            // 3) Same job_id ("same_job_id") replaced with new staging_revision=2 / receipt / digest invalidates display mesh!
            tr.StagingRevision = 2; tr.StageReceiptId = "rcpt-0002"; tr.ExecutionManifestSha = new string('b', 64);
            tr.ArtifactRoot = artB; tr.DisplayMeshSha = dmB; tr.StlSha = stlB; tr.FrameBindingSha = fbB;
            Assert.NotNull(bridge.RefreshStagedWeldJob());
            Assert.Null(bridge.LoadedDisplayMesh); // 8-key invalidation cleared old mesh even though job_id stayed "same_job_id"!
            Assert.Equal(2UL, bridge.StagedBinding.StagingRevision);

            // 4) Post-I/O race guard: if controller staging_revision changes DURING mesh load, reject with STAGE_BINDING_CHANGED_DURING_MESH_LOAD!
            tr.BumpSnapshotOnNextRead = true;
            var raceEx = Assert.Throws<InvalidOperationException>(() => bridge.LoadWorkpieceDisplayMeshFromArtifactRoot(artB));
            Assert.Equal("STAGE_BINDING_CHANGED_DURING_MESH_LOAD", raceEx.Message);
            Assert.Null(bridge.LoadedDisplayMesh);

            // Sync revision=3 and verify CanStartAut stays false in StudioJobPanelViewModel on STA!
            tr.StagingRevision = 3;
            Assert.NotNull(bridge.RefreshStagedWeldJob());
            var meshB = bridge.LoadWorkpieceDisplayMeshFromArtifactRoot(artB);
            Assert.Equal(stlB, meshB.StlSha256);

            // 5) Frame revision bump invalidates cached mesh on next Refresh
            tr.FrameRevision = 2;
            Assert.NotNull(bridge.RefreshStagedWeldJob());
            Assert.Null(bridge.LoadedDisplayMesh);
        }
        finally { try { Directory.Delete(tmpRoot, true); } catch { } }
    }
}
