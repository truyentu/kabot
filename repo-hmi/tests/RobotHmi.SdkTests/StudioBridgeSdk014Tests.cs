using System.Buffers.Binary;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.SdkTests;

public static class StudioBridgeSdk014Tests
{
    public static void RunAll()
    {
        TestStagedWeldJobCodecFailClosedAndRoundTrip();
        TestClientAndMockServerLifecycleAndSafetyGates();
        TestMockServerJointTelemetryStudioAliases();
        TestWeldStudioDisplayMeshLoaderFailClosedAndValid();
        Console.WriteLine("[SDK-014-STUDIO-BRIDGE] ALL PASSED");
    }

    private static JsonObject MakeValidStagedPayload() => new()
    {
        ["ok"] = true, ["has_staged_job"] = true, ["source_kind"] = "WELD_JOB_V01",
        ["job_id"] = "j1", ["content_hash"] = "sha256:abc", ["total_segments"] = 4, ["weld_segments"] = 1,
        ["weave_ownership"] = "none", ["controller_preflight_verified"] = true,
        ["job_state"] = "PREFLIGHT_OK", ["runner_state"] = "IDLE", ["weld_state"] = "IDLE",
        ["recipe_configured"] = true, ["active_recipe_id"] = "r1",
        ["workpiece_frame"] = new JsonObject
        {
            ["frame_id"] = "wp1", ["parent"] = "base",
            ["transform_parent_to_frame"] = new JsonArray(1, 0, 0, 100, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
        },
        ["seams"] = new JsonArray(new JsonObject
        {
            ["seam_id"] = "s1", ["review_status"] = "accepted", ["frame_id"] = "wp1",
            ["points_wp_mm"] = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(10.0, 0.0, 0.0)),
            ["points_base_mm"] = new JsonArray(new JsonArray(100.0, 0.0, 0.0), new JsonArray(110.0, 0.0, 0.0))
        })
    };

    private static void TestStagedWeldJobCodecFailClosedAndRoundTrip()
    {
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(null) is null, "null payload must fail closed");
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(new JsonObject()) is null, "missing fields must fail closed");
        Assert(StagedWeldJobCodec.BuildImportWeldJobPayload("") is null, "empty json must fail closed");
        Assert(StagedWeldJobCodec.BuildImportWeldJobPayload("{\"schema_version\":\"bad\"}") is null, "wrong schema must fail closed");
        Assert(StagedWeldJobCodec.BuildImportWeldJobPayload("{\"schema_version\":\"weld-job/0.1\",\"a\":1,\"a\":2}") is null, "duplicate keys must fail closed");
        Assert(StagedWeldJobCodec.BuildImportWeldJobPayload("{\"schema_version\":\"weld-job/0.1\",\"x\":\"a\0b\"}") is null, "NUL char must fail closed");
        Assert(StagedWeldJobCodec.BuildImportWeldJobPayload("\uFEFF{\"schema_version\":\"weld-job/0.1\"}") is not null, "UTF-8 BOM valid JSON must pass");

        // Post-serialization UTF-8 escape bloat (< expands to \u003C = 6x) must fail closed before SendRaw!
        string escapeBloat = "{\"schema_version\":\"weld-job/0.1\",\"note\":\"" + new string('<', 12000) + "\"}";
        Assert(Encoding.UTF8.GetByteCount(escapeBloat) < 15000, "Raw input < 15 KB");
        Assert(StagedWeldJobCodec.BuildImportWeldJobPayload(escapeBloat) is null, "Serialized >64KB after \\u003C escaping must fail closed");

        // Baseline valid passes + CONTINUOUS_WELD_JOB passes + in-memory primitive widening passes
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(MakeValidStagedPayload()) is not null, "Baseline valid staged payload must pass");
        var widened = MakeValidStagedPayload();
        widened["total_segments"] = (ushort)4; widened["weld_segments"] = (byte)1; widened["scan_revision"] = (uint)9;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(widened) is { TotalSegments: 4, WeldSegments: 1, ScanRevision: 9 }, "In-memory primitive widening must pass");
        var cont = MakeValidStagedPayload();
        cont["source_kind"] = "CONTINUOUS_WELD_JOB"; cont["workpiece_frame"] = null;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(cont) is { SourceKind: "CONTINUOUS_WELD_JOB", WorkpieceFrame: null }, "CONTINUOUS_WELD_JOB must pass");

        // Negative checks: ok=false, NaN, Inf, non-SE(3) det=-1 / scale / bad bottom row, parent!=base, coord>1e6
        var badOk = MakeValidStagedPayload(); badOk["ok"] = false;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badOk) is null, "ok=false must fail closed");
        var badNan = MakeValidStagedPayload();
        ((JsonArray)((JsonObject)badNan["workpiece_frame"]!)["transform_parent_to_frame"]!)[3] = double.NaN;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badNan) is null, "NaN transform must fail closed");
        var badInf = MakeValidStagedPayload();
        ((JsonArray)((JsonArray)((JsonObject)((JsonArray)badInf["seams"]!)[0]!)["points_wp_mm"]!)[0]!)[0] = double.PositiveInfinity;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badInf) is null, "Infinity point must fail closed");
        var badReflect = MakeValidStagedPayload();
        ((JsonObject)badReflect["workpiece_frame"]!)["transform_parent_to_frame"] = new JsonArray(-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1);
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badReflect) is null, "Reflection det=-1 must fail closed");
        var badScale = MakeValidStagedPayload();
        ((JsonObject)badScale["workpiece_frame"]!)["transform_parent_to_frame"] = new JsonArray(2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1);
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badScale) is null, "Scaled matrix must fail closed");
        var badParent = MakeValidStagedPayload();
        ((JsonObject)badParent["workpiece_frame"]!)["parent"] = "world";
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badParent) is null, "parent != base must fail closed");
        var hugeCoord = MakeValidStagedPayload();
        ((JsonArray)((JsonArray)((JsonObject)((JsonArray)hugeCoord["seams"]!)[0]!)["points_wp_mm"]!)[0]!)[0] = 2e6;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(hugeCoord) is null, "coord > 1e6 mm must fail closed");

        // Consistency & cap checks: weld_segments > total_segments, has_staged_job contradiction, null array, total points > 512, bad TryReadWeldJobImported
        var badSegs = MakeValidStagedPayload(); badSegs["weld_segments"] = 5;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badSegs) is null, "weld_segments > total_segments must fail closed");
        var badEmpty = MakeValidStagedPayload(); badEmpty["has_staged_job"] = false;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badEmpty) is null, "has_staged_job=false with seams/source_kind must fail closed");
        var badNullPts = MakeValidStagedPayload();
        ((JsonObject)((JsonArray)badNullPts["seams"]!)[0]!)["points_wp_mm"] = null;
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(badNullPts) is null, "explicit null points_wp_mm must fail closed");
        var tooManyPts = MakeValidStagedPayload();
        var bigSeams = new JsonArray();
        for (int s = 0; s < 4; s++)
        {
            var pts = new JsonArray();
            for (int k = 0; k < 200; k++) pts.Add(new JsonArray((double)k, 0.0, 0.0));
            bigSeams.Add(new JsonObject { ["seam_id"] = $"s{s}", ["points_wp_mm"] = pts, ["points_base_mm"] = pts.DeepClone() });
        }
        tooManyPts["seams"] = bigSeams; // 800 > 512
        Assert(StagedWeldJobCodec.TryReadStagedWeldJob(tooManyPts) is null, "total points > 512 must fail closed");
        Assert(StagedWeldJobCodec.TryReadWeldJobImported(new JsonObject { ["ok"] = false, ["job_id"] = "j", ["total_segments"] = 2, ["weld_segments"] = 1, ["content_hash"] = "h" }) is null, "ImportAck ok=false must fail closed");
        Assert(StagedWeldJobCodec.TryReadWeldJobImported(new JsonObject { ["job_id"] = "j", ["total_segments"] = 2, ["weld_segments"] = 3, ["content_hash"] = "h" }) is null, "ImportAck weld>total must fail closed");
    }

    private static void TestClientAndMockServerLifecycleAndSafetyGates()
    {
        using var tr = new InMemoryMockTransport(new MockServerOptions(StartConfigured: true, StartHomed: true));
        using var cli = new ZmtpIpcV11Client(tr, staleTimeoutMs: 500);
        cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11);

        var empty = cli.GetStagedWeldJob();
        Assert(empty is not null && !empty.HasStagedJob && empty.SourceKind == "NONE" && empty.Seams.Count == 0,
            "Initial staged job should be NONE/empty");

        // Invalid timeoutMs <= 0 must throw ArgumentOutOfRangeException
        bool badToThrew = false;
        try { _ = cli.GetStagedWeldJob(0); } catch (ArgumentOutOfRangeException) { badToThrew = true; }
        Assert(badToThrew, "timeoutMs <= 0 must throw");

        const string sampleWeldJob = """
        {
          "schema_version": "weld-job/0.1",
          "job_id": "studio_sdk014_01",
          "source_provenance": {
            "project_id": "proj_14", "scan_asset_id": "scan_14", "scan_revision": 4,
            "producer": "RobotController.Studio", "producer_version": "1.0.0",
            "content_hash": "sha256:aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
          },
          "units": { "length": "mm", "angle": "rad", "feed": "mm_s" },
          "workpiece_frame": {
            "frame_id": "wp_fixture_01", "parent": "base",
            "transform_parent_to_frame": [0, -1, 0, 500, 1, 0, 0, 100, 0, 0, 1, 50, 0, 0, 0, 1]
          },
          "seams": [
            {
              "seam_id": "seam_wp_01", "review_status": "accepted",
              "geometry": { "type": "polyline3d", "frame_id": "wp_fixture_01", "points": [[0, 0, 0], [20, -10, 5]] }
            },
            {
              "seam_id": "seam_base_02", "review_status": "accepted",
              "geometry": { "type": "polyline3d", "frame_id": "base", "points": [[500, 100, 50], [510, 120, 55]] }
            }
          ],
          "torch_path": {
            "status": "validated", "frame_id": "wp_fixture_01",
            "samples": [
              { "position_mm": [0, 0, 10], "approach": true, "retract": false },
              { "position_mm": [0, 0, 0], "approach": false, "retract": false },
              { "position_mm": [20, -10, 5], "approach": false, "retract": false },
              { "position_mm": [20, -10, 15], "approach": false, "retract": true }
            ]
          },
          "robot_requirements": { "tcp_id": "welding_torch", "robot_package_id": "kuka_kr10r1420", "external_axes": [] },
          "validation": { "geometry_checked": true, "ik_checked": true, "collision_checked": true },
          "weave_ownership": "none",
          "trajectory_contains_weave": false
        }
        """;

        var ack = cli.ImportStagedWeldJobJson(sampleWeldJob);
        Assert(ack is not null && ack.JobId == "studio_sdk014_01" && ack.TotalSegments == 4 && ack.WeldSegments == 1,
            $"ImportStagedWeldJobJson mismatch: {ack}");

        var staged = cli.GetStagedWeldJob();
        Assert(staged is not null && staged.HasStagedJob && staged.SourceKind == "WELD_JOB_V01", "Staged job expected");
        Assert(staged!.ControllerPreflightVerified && staged.WorkpieceFrame is not null && staged.Seams.Count == 2, "Staged preflight/frame/2 seams expected");
        var p1Base = staged.Seams[0].PointsBaseMm[1];
        Assert(Math.Abs(p1Base[0] - 510.0) < 1e-4 && Math.Abs(p1Base[1] - 120.0) < 1e-4 && Math.Abs(p1Base[2] - 55.0) < 1e-4, "Forward SE(3) mismatch");
        var p1WpInv = staged.Seams[1].PointsWpMm[1];
        Assert(Math.Abs(p1WpInv[0] - 20.0) < 1e-4 && Math.Abs(p1WpInv[1] - (-10.0)) < 1e-4 && Math.Abs(p1WpInv[2] - 5.0) < 1e-4, "Inverse SE(3) base->wp mismatch");

        // SAFETY GATE (ISO 10218 T1): Live weld (allowT1DryRun=false) MUST be rejected MODE_FORBIDDEN in MANUAL_T1!
        bool liveT1 = cli.StartStagedWeldJob(allowT1DryRun: false, out string t1Err);
        Assert(!liveT1 && t1Err.Contains("MODE_FORBIDDEN", StringComparison.Ordinal), $"Live weld in T1 must fail MODE_FORBIDDEN, got: {liveT1}/{t1Err}");

        // T1 Dry-Run succeeds
        Assert(cli.StartStagedWeldJob(allowT1DryRun: true, out string dryDet) && dryDet == "studio_sdk014_01", $"T1 dry-run expected OK, got: {dryDet}");

        // Re-import & AUTO live start succeeds
        Assert(cli.ImportStagedWeldJobJson(sampleWeldJob) is not null, "Re-import before AUTO failed");
        Assert(cli.SetOperatingMode(CellOperatingMode.Auto), "Switch to AUTO failed");
        Assert(cli.StartStagedWeldJob(allowT1DryRun: false, out string autoDet), $"AUTO live start expected OK, got: {autoDet}");
        Assert(cli.SetOperatingMode(CellOperatingMode.ManualT1), "Switch back to T1 failed");

        // Fault blocks preflight & start
        Assert(cli.ImportStagedWeldJobJson(sampleWeldJob) is not null, "Re-import before fault failed");
        tr.Faults.Inject(MockFaultScenario.EstopActive);
        Assert(cli.GetStagedWeldJob() is { ControllerPreflightVerified: false }, "E-stop must fail-close controller_preflight_verified");
        Assert(!cli.StartStagedWeldJob(allowT1DryRun: true, out _), "E-stop must block StartStagedWeldJob");
        tr.Faults.Clear();

        // Invalid IMPORT_WELD_JOB clears staged job & resets job_state to EMPTY
        Assert(cli.ImportStagedWeldJobJson(sampleWeldJob) is not null, "Re-import before bad import failed");
        Assert(cli.ImportStagedWeldJobJson("{\"schema_version\":\"weld-job/0.1\",\"job_id\":\"bad\"}") is null, "Invalid weld job must be rejected");
        Assert(cli.GetStagedWeldJob() is { HasStagedJob: false, JobState: "EMPTY", Seams.Count: 0 }, "Failed import must clear staged job and reset job_state to EMPTY");

        // LOAD_JOB clears staged job
        Assert(cli.ImportStagedWeldJobJson(sampleWeldJob) is not null, "Re-import before LOAD_JOB failed");
        Assert(cli.SendRaw("LOAD_JOB", new JsonObject { ["job_id"] = "other_job" }).IsOk, "LOAD_JOB failed");
        Assert(cli.GetStagedWeldJob() is { HasStagedJob: false, Seams.Count: 0 }, "LOAD_JOB must clear staged job");

        // SELECT_ROBOT_MODEL clears staged job & resets job_state to EMPTY
        Assert(cli.ImportStagedWeldJobJson(sampleWeldJob) is not null, "Re-import before SELECT_ROBOT_MODEL failed");
        Assert(cli.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "kuka_kr10r1420" }).IsOk, "SELECT_ROBOT_MODEL failed");
        Assert(cli.GetStagedWeldJob() is { HasStagedJob: false, JobState: "EMPTY", Seams.Count: 0 }, "SELECT_ROBOT_MODEL must clear staged job");
    }

    private static void TestMockServerJointTelemetryStudioAliases()
    {
        var state = new DeterministicMockCellState(new MockServerOptions(StartConfigured: true, StartHomed: true, ActiveJoints: 8, ArmDof: 6));
        var req = new IpcEnvelopeDto(IpcCodec.SchemaV11, "GET_JOINT_POSITIONS", "jp-u3a", 100, new JsonObject());
        var rep = state.HandleRequest(req, out _);
        Assert(rep.IsOk && rep.Payload["joints_rad"] is JsonArray ja && ja.Count == 6, "joints_rad[6] expected");
        Assert(rep.Payload["external_axes_rad"] is JsonArray ea && ea.Count == 2, "external_axes_rad[2] expected");
        Assert(rep.Payload["runner_state"] is JsonValue rv && rv.GetValue<string>() == "IDLE", "runner_state expected");
    }

    private static void TestWeldStudioDisplayMeshLoaderFailClosedAndValid()
    {
        string tmp = Path.Combine(Path.GetTempPath(), "sdk014_mesh_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(tmp);
        try
        {
            byte[] stl = BuildSingleTriangleBinaryStl();
            File.WriteAllBytes(Path.Combine(tmp, "workpiece.stl"), stl);
            string sha = Convert.ToHexString(SHA256.HashData(stl)).ToLowerInvariant();
            // Rz(+90 deg): xyzw=[0,0,sin45,cos45], wxyz=[cos45,0,0,sin45]
            string s45 = "0.7071067811865475";
            string MakeManifest(string relUri = "workpiece.stl", string shaHex = "", string hwVal = "false", string mat = "", string extra = "")
            {
                string useSha = string.IsNullOrEmpty(shaHex) ? sha : shaHex;
                string useMat = string.IsNullOrEmpty(mat) ? "[0,-1,0,500, 1,0,0,100, 0,0,1,50, 0,0,0,1]" : mat;
                return $$"""
                {
                  "schema_id": "weldstudio.cad_display_mesh/1", "units": "mm", "coordinate_handedness": "right_handed",
                  "stl_format": "binary_little_endian", "cypweld_quaternion_convention": "xyzw", "controller_scene3d_quaternion_convention": "wxyz",
                  "hmi_sil_compatible": true, "hardware_validated": {{hwVal}}, "live_acquisition": false, "nominal_cad_not_as_built": true,
                  "hmi_target_limits": { "max_triangles": 50000, "max_bytes": 5000000 },
                  "workpiece_frame_id": "wp_mesh_01", "stl_relative_uri": "{{relUri}}", "stl_sha256": "{{useSha}}",
                  "triangle_count": 1, "byte_length": {{stl.Length}},
                  "hmi_target_scene_node_id": "cad:workpiece", "hmi_target_mesh_key": "cad_workpiece",
                  "t_world_from_workpiece": {
                    "translation_mm": [500.0, 100.0, 50.0],
                    "rotation_xyzw": [0.0, 0.0, {{s45}}, {{s45}}],
                    "rotation_wxyz_mirror": [{{s45}}, 0.0, 0.0, {{s45}}],
                    "matrix_4x4_row_major": {{useMat}}
                  }{{extra}}
                }
                """;
            }

            File.WriteAllText(Path.Combine(tmp, "display_mesh.json"), MakeManifest(), new UTF8Encoding(false));
            var robotBase = RigidTransform3d.FromXyzRpy(new Vec3d(100.0, 50.0, 0.0), Vec3d.Zero);
            var dto = WeldStudioDisplayMeshLoader.Load(tmp, "display_mesh.json", robotBase);
            Assert(dto.WorkpieceFrameId == "wp_mesh_01" && dto.TriangleCount == 1 && dto.NodeId == "cad:workpiece", "Loaded DTO mismatch");
            Assert(Math.Abs(dto.TBaseWorkpiece.P.X - 400.0) < 1e-6 && Math.Abs(dto.TBaseWorkpiece.P.Y - 50.0) < 1e-6 && Math.Abs(dto.TBaseWorkpiece.P.Z - 50.0) < 1e-6,
                "TBaseWorkpiece with non-identity robotBase mismatch");

            void ExpectFail(string name, string content)
            {
                File.WriteAllText(Path.Combine(tmp, name), content, new UTF8Encoding(false));
                bool threw = false;
                try { _ = WeldStudioDisplayMeshLoader.Load(tmp, name); }
                catch (Exception ex) when (ex is InvalidDataException or UnauthorizedAccessException) { threw = true; }
                Assert(threw, $"Expected fail-closed for {name}");
            }

            ExpectFail("bad_sha.json", MakeManifest(shaHex: new string('0', 64)));
            ExpectFail("bad_hw_lock.json", MakeManifest(hwVal: "true"));
            ExpectFail("bad_reflect.json", MakeManifest(mat: "[0,1,0,500, 1,0,0,100, 0,0,1,50, 0,0,0,1]"));
            ExpectFail("bad_trav.json", MakeManifest(relUri: "../escape.stl"));
            ExpectFail("bad_dup.json", MakeManifest(extra: ", \"units\": \"mm\""));
            bool manifestTrav = false;
            try { _ = WeldStudioDisplayMeshLoader.Load(tmp, "../display_mesh.json"); }
            catch (UnauthorizedAccessException) { manifestTrav = true; }
            Assert(manifestTrav, "Manifest path traversal must fail closed");
        }
        finally { try { Directory.Delete(tmp, true); } catch { } }
    }

    private static byte[] BuildSingleTriangleBinaryStl()
    {
        byte[] buf = new byte[84 + 50];
        Encoding.ASCII.GetBytes("SDK014_TEST_MESH").CopyTo(buf, 0);
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), 1u);
        int o = 84;
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 8, 4), 1f);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 24, 4), 100f);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 40, 4), 100f);
        return buf;
    }

    private static void Assert(bool cond, string msg) { if (!cond) throw new Exception($"StudioBridgeSdk014Tests FAIL: {msg}"); }
}
