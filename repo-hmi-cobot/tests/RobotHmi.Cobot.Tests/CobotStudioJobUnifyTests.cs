using System.Buffers.Binary;
using System.Diagnostics;
using System.Numerics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.Threading;
using Avalonia.VisualTree;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

public sealed class CobotStudioJobUnifyTests
{
    private const string SampleStudioWeldJobJson = """
        {
          "schema_version": "weld-job/0.1",
          "job_id": "studio_cobot_job_01",
          "source_provenance": {
            "project_id": "proj_cobot_u3c", "scan_asset_id": "scan_cobot_u3c", "scan_revision": 4,
            "producer": "StudioOffline", "producer_version": "1.0.0",
            "content_hash": "sha256:dddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddd"
          },
          "units": { "length": "mm", "angle": "rad", "feed": "mm_s" },
          "workpiece_frame": {
            "frame_id": "wp_cobot_01", "parent": "base",
            "transform_parent_to_frame": [0, -1, 0, 500, 1, 0, 0, 100, 0, 0, 1, 50, 0, 0, 0, 1]
          },
          "seams": [
            {
              "seam_id": "seam_fillet_cobot", "review_status": "accepted",
              "geometry": { "type": "polyline3d", "frame_id": "wp_cobot_01", "points": [[0, 0, 0], [30, -10, 5]] }
            }
          ],
          "torch_path": {
            "status": "validated", "frame_id": "wp_cobot_01",
            "samples": [
              { "position_mm": [0, 0, 10], "approach": true, "retract": false },
              { "position_mm": [0, 0, 0], "approach": false, "retract": false },
              { "position_mm": [30, -10, 5], "approach": false, "retract": false },
              { "position_mm": [30, -10, 15], "approach": false, "retract": true }
            ]
          },
          "robot_requirements": { "tcp_id": "welding_torch", "robot_package_id": "kuka_kr10r1420", "external_axes": [] },
          "validation": { "geometry_checked": true, "ik_checked": true, "collision_checked": true },
          "weave_ownership": "none",
          "trajectory_contains_weave": false
        }
        """;

    private const string Sample6RWithE1Yaml = """
        name: cobot_u3c_e1_test
        kinematics:
          convention: urdf_ndof
          tcp_xyz_mm: [0, 0, 100]
          tcp_rpy_deg: [0, 0, 0]
          joints:
            - name: j1
              type: revolute
              urdf: {origin_xyz_mm: [0, 0, 300], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j2
              type: revolute
              urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j3
              type: revolute
              urdf: {origin_xyz_mm: [0, 0, 400], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -150, q_max_deg: 150}
            - name: j4
              type: revolute
              urdf: {origin_xyz_mm: [200, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j5
              type: revolute
              urdf: {origin_xyz_mm: [150, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -130, q_max_deg: 130}
            - name: j6
              type: revolute
              urdf: {origin_xyz_mm: [80, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -360, q_max_deg: 360}
        external_axes:
          base_xyz_mm: [900, 0, 0]
          base_rpy_deg: [0, 0, 0]
          faceplate_xyz_mm: [0, 0, 200]
          faceplate_rpy_deg: [0, 0, 0]
          joints:
            - name: e1
              type: rotary
              role: positioner
              urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}
              limits: {q_min_deg: -360, q_max_deg: 360}
        """;

    private static byte[] BuildSingleTriangleBinaryStl(float v2x = 80f, float v3y = 60f, float v3z = 0f)
    {
        byte[] buf = new byte[84 + 50];
        Encoding.ASCII.GetBytes("COBOT_U3C_WP").CopyTo(buf, 0);
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), 1u);
        int o = 84;
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 8, 4), 1f);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 24, 4), v2x);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 40, 4), v3y);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 44, 4), v3z);
        return buf;
    }

    private static string WriteDisplayMeshBundle(
        string dir, out string manifestName, string stlFileName = "workpiece.stl",
        string? stlRelativeUriOverride = null, string? shaOverride = null, bool hardwareValidated = false,
        byte[]? stlBytes = null)
    {
        manifestName = "display_mesh.json";
        byte[] stl = stlBytes ?? BuildSingleTriangleBinaryStl();
        File.WriteAllBytes(Path.Combine(dir, stlFileName), stl);
        string sha = shaOverride ?? Convert.ToHexString(SHA256.HashData(stl)).ToLowerInvariant();
        string rel = stlRelativeUriOverride ?? stlFileName;
        string json = $$"""
            {
              "schema_id": "weldstudio.cad_display_mesh/1", "units": "mm", "coordinate_handedness": "right_handed",
              "stl_format": "binary_little_endian", "cypweld_quaternion_convention": "xyzw", "controller_scene3d_quaternion_convention": "wxyz",
              "hmi_sil_compatible": true, "hardware_validated": {{(hardwareValidated ? "true" : "false")}}, "live_acquisition": false, "nominal_cad_not_as_built": true,
              "hmi_target_limits": { "max_triangles": 50000, "max_bytes": 5000000 },
              "workpiece_frame_id": "wp_cobot_01", "stl_relative_uri": "{{rel}}", "stl_sha256": "{{sha}}",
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
        string full = Path.Combine(dir, manifestName);
        File.WriteAllText(full, json, new UTF8Encoding(false));
        return full;
    }

    [Fact]
    public void BuildSeamTrails_TransformsWpToBaseOrFailsClosed_OnInvalidFrameSe3BoundsOrCorruptBase()
    {
        double[] rotZ90PlusOffset = [0, -1, 0, 500, 1, 0, 0, 100, 0, 0, 1, 50, 0, 0, 0, 1];
        var wpOnlySeam = new StagedWeldSeamDto("s1", "accepted", "wp_cobot_01", [[0, 0, 0], [30, -10, 5]], []);
        var dtoWithFrame = new StagedWeldJobDto(
            true, "WELD_JOB_V01", "job_wp", "sha256:aa", "p", "s", 1, "Studio", "1.0", "wp_cobot_01",
            "kuka_kr10", "torch", 2, 1, 1, 2, "none", false, new(true, true, true), true,
            "PREFLIGHT_OK", "IDLE", "IDLE", true, "r1",
            new StagedWeldFrameDto("wp_cobot_01", "base", rotZ90PlusOffset), [wpOnlySeam], false);

        var transformed = CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame);
        Assert.Single(transformed);
        Assert.Equal("studio:s1", transformed[0].SeamId);
        Assert.Equal("base", transformed[0].FrameId);
        Assert.Equal(500.0, transformed[0].PointsBaseMm[0].X, 6);
        Assert.Equal(100.0, transformed[0].PointsBaseMm[0].Y, 6);
        Assert.Equal(50.0, transformed[0].PointsBaseMm[0].Z, 6);
        Assert.Equal(510.0, transformed[0].PointsBaseMm[1].X, 6);
        Assert.Equal(130.0, transformed[0].PointsBaseMm[1].Y, 6);
        Assert.Equal(55.0, transformed[0].PointsBaseMm[1].Z, 6);

        // Fail-closed negative cases: missing frame, mismatched frame, Parent != "base", non-orthonormal SE(3), NaN, > MaxCoordMm, corrupt PointsBaseMm
        Assert.Empty(CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame with { WorkpieceFrame = null }));
        Assert.Empty(CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame with { Seams = [wpOnlySeam with { FrameId = "other_wp" }] }));
        Assert.Empty(CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame with { WorkpieceFrame = new("wp_cobot_01", "world", rotZ90PlusOffset) }));
        Assert.Empty(CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame with { WorkpieceFrame = new("wp_cobot_01", "base", [2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1]) }));
        Assert.Empty(CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame with { Seams = [wpOnlySeam with { PointsWpMm = [[0, 0, 0], [double.NaN, 0, 0]] }] }));
        Assert.Empty(CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame with { Seams = [wpOnlySeam with { PointsWpMm = [[0, 0, 0], [2_000_000, 0, 0]] }] }));
        Assert.Empty(CobotStudioJobBridge.BuildSeamTrails(dtoWithFrame with { Seams = [wpOnlySeam with { PointsBaseMm = [[0, 0, 0], [double.PositiveInfinity, 0, 0]] }] }));
    }

    [AvaloniaFact]
    public async Task CobotStudioJobBridge_RefreshStartOverlayE1PreservationArcClearAndSafetyGates_WorkEndToEnd()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using (var studioClient = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            studioClient.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
            var ack = studioClient.ImportStagedWeldJobJson(SampleStudioWeldJobJson);
            Assert.NotNull(ack);
            Assert.Equal("studio_cobot_job_01", ack!.JobId);
        }

        string tmpDir = Path.Combine(Path.GetTempPath(), $"cobot_u3c_mesh_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpDir);
        try
        {
            WriteDisplayMeshBundle(tmpDir, out string manifestName);
            File.WriteAllText(Path.Combine(tmpDir, "e1_robot.yaml"), Sample6RWithE1Yaml, new UTF8Encoding(false));

            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
            var snap0 = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, snap0.Freshness);

            var bridge = new CobotStudioJobBridge(client);
            // Before Refresh -> NO_VERIFIED_STAGED_JOB
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string noJobErr));
            Assert.Contains("NO_VERIFIED_STAGED_JOB", noJobErr, StringComparison.Ordinal);

            var staged = bridge.RefreshStagedWeldJob();
            Assert.NotNull(staged);
            Assert.True(staged!.HasStagedJob);
            Assert.Equal("studio_cobot_job_01", staged.JobId);
            Assert.Equal("studio:seam_fillet_cobot", bridge.ActiveSeamTrails[0].SeamId);
            Assert.Equal(510.0, bridge.ActiveSeamTrails[0].PointsBaseMm[1].X, 6);
            Assert.Equal(130.0, bridge.ActiveSeamTrails[0].PointsBaseMm[1].Y, 6);
            Assert.Equal(55.0, bridge.ActiveSeamTrails[0].PointsBaseMm[1].Z, 6);

            // Active jog MUST block StartStagedWeldJob (JOG_ACTIVE)
            client.SetWindowFocus(true);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 2.0, 0.05));
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string jogErr));
            Assert.Contains("JOG_ACTIVE", jogErr, StringComparison.Ordinal);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);

            // E-stop active MUST block StartStagedWeldJob (SAFETY_LOCKED)
            mock.Faults.Inject(MockFaultScenario.EstopActive);
            _ = client.PollNow();
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string estopErr));
            Assert.Contains("SAFETY_LOCKED", estopErr, StringComparison.Ordinal);
            mock.Faults.Clear();
            _ = client.PollNow();

            // Live weld in T1 MUST fail closed (MODE_FORBIDDEN); Dry-run in T1 succeeds
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: false, out string t1Err));
            Assert.Contains("MODE_FORBIDDEN", t1Err, StringComparison.Ordinal);
            Assert.True(bridge.StartStagedWeldJob(allowT1DryRun: true, out string dryOk), dryOk);

            // Re-stage fresh job & test EXT (AUT_EXT) blocking manual start, then normal AUTO permitted
            using (var ctrl = new ZmtpIpcV11Client(staleTimeoutMs: 500))
            {
                ctrl.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                Assert.True(ctrl.SendRaw("STOP_JOB").IsOk);
                Assert.NotNull(ctrl.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
                Assert.True(ctrl.SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = "EXT" }).IsOk);
            }
            _ = client.PollNow();
            Assert.NotNull(bridge.RefreshStagedWeldJob());
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: false, out string extLiveErr));
            Assert.Contains("MODE_FORBIDDEN", extLiveErr, StringComparison.Ordinal);
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string extDryErr));
            Assert.Contains("MODE_FORBIDDEN", extDryErr, StringComparison.Ordinal);

            using (var ctrl = new ZmtpIpcV11Client(staleTimeoutMs: 500))
            {
                ctrl.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                Assert.True(ctrl.SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" }).IsOk);
            }
            _ = client.PollNow();
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string autoDryErr));
            Assert.Contains("MODE_FORBIDDEN", autoDryErr, StringComparison.Ordinal);
            Assert.True(bridge.StartStagedWeldJob(allowT1DryRun: false, out string autoOk), autoOk);
            using (var ctrl = new ZmtpIpcV11Client(staleTimeoutMs: 500))
            {
                ctrl.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                Assert.True(ctrl.SendRaw("STOP_JOB").IsOk);
                Assert.NotNull(ctrl.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
                Assert.True(ctrl.SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = "MANUAL_T1" }).IsOk);
            }
            _ = client.PollNow();
            Assert.NotNull(bridge.RefreshStagedWeldJob());

            // MAJOR-2 regression: E1 Positioner "cad:workpiece" MUST NOT be wiped by ApplyOverlayToScene when LoadedDisplayMesh == null!
            using var vp = new AvaloniaOpenGlViewportAdapter();
            var host = new CobotShellHost(viewportAdapter: vp);
            var sync = new CobotRobotVisualSyncService(vp, host);
            _ = sync.LoadRobotPackage(tmpDir, "e1_robot.yaml");
            var e1Mesh = new TriangleMesh3D("e1_wp.stl", [new(0, 0, 0), new(50, 0, 0), new(0, 50, 0)], [Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitZ], [0, 1, 2], 1, new Vec3d(0, 0, 0), new Vec3d(50, 50, 0));
            Assert.True(sync.TryAttachWorkpieceToE1("e1_wp", e1Mesh, RigidTransform3d.Identity, new Vec3d(25, 25, 10)));
            Assert.True(host.HasAttachedPositionerWorkpiece);
            for (int i = 0; i < 5; i++) bridge.ApplyOverlayToScene(host, vp);
            Assert.True(host.HasAttachedPositionerWorkpiece);

            // Switch back to Studio display mesh + CobotWeldingTechPack isolation + sticky ArcActive clear
            host.SetActiveRobotModel(null);
            var weldPack = new CobotWeldingTechPack();
            host.RegisterTechPack(weldPack, CobotShellHost.DefaultIpcV11Capabilities);
            weldPack.SetPreviewSeam(new WeldSeamTrail3D("weld_pack_local", "base", [new Vec3d(0, 0, 0), new Vec3d(15, 0, 0)], ArcActive: false));

            var meshDto = bridge.LoadWorkpieceDisplayMesh(tmpDir, manifestName);
            Assert.Equal("wp_cobot_01", meshDto.WorkpieceFrameId);
            bridge.ApplyOverlayToScene(host, vp);
            var freshSnap = client.PollNow();
            var graph = await host.ProcessTelemetryTickAsync(freshSnap);
            Assert.Contains(graph.Nodes, n => n.NodeId == WeldStudioDisplayMeshLoader.TargetNodeId);
            Assert.Contains(graph.Nodes, n => n.NodeId == "seam:studio:seam_fillet_cobot");
            Assert.Contains(graph.Nodes, n => n.NodeId == "seam:weld_pack_local");
            Assert.Equal(1, bridge.MeshRegisterCount);

            // Sticky ArcActive regression: seam with ArcActive=true clears to false when live telemetry reports ArcOn=false
            host.SetStudioSeamTrails([new WeldSeamTrail3D("studio:sticky_check", "base", [new Vec3d(0, 0, 0), new Vec3d(10, 0, 0)], ArcActive: true)]);
            var liveOffGraph = await host.ProcessTelemetryTickAsync(freshSnap);
            Assert.False(Assert.Single(liveOffGraph.WeldSeamTrails, s => s.SeamId == "studio:sticky_check").ArcActive);
            host.SetStudioSeamTrails(bridge.ActiveSeamTrails);

            // Repeated 20 Hz ApplyOverlayToScene calls MUST NOT re-register mesh
            for (int i = 0; i < 4; i++) bridge.ApplyOverlayToScene(host, vp);
            Assert.Equal(1, bridge.MeshRegisterCount);

            // Mesh replacement registers once more
            WriteDisplayMeshBundle(tmpDir, out string m2, stlBytes: BuildSingleTriangleBinaryStl(v2x: 80f, v3y: 60f, v3z: 1e-4f));
            bridge.LoadWorkpieceDisplayMesh(tmpDir, m2);
            bridge.ApplyOverlayToScene(host, vp);
            Assert.Equal(2, bridge.MeshRegisterCount);

            // Controller clears staged job (SELECT_ROBOT_MODEL) -> invalidates Studio job/seams without wiping CobotWeldingTechPack
            using (var ctrl2 = new ZmtpIpcV11Client(staleTimeoutMs: 500))
            {
                ctrl2.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                Assert.True(ctrl2.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "default_6dof" }).IsOk);
            }
            _ = client.PollNow();
            bridge.ApplyOverlayToScene(host, vp);
            Assert.Null(bridge.LastStagedJob);
            Assert.Empty(host.ActiveStudioSeamTrails);
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out _));
            var afterModelGraph = await host.ProcessTelemetryTickAsync(client.PollNow());
            Assert.DoesNotContain(afterModelGraph.Nodes, n => n.NodeId == "seam:studio:seam_fillet_cobot");
            Assert.DoesNotContain(afterModelGraph.WeldSeamTrails, s => s.SeamId == "studio:seam_fillet_cobot");
            Assert.Contains(afterModelGraph.Nodes, n => n.NodeId == "seam:weld_pack_local");

            // MAJOR-3 concurrent race test: ApplyOverlayToScene racing with F058 disconnect + ClearOnDisconnectOrStale + reconnect -> 0 zombie seams/mesh!
            using (var studio2 = new ZmtpIpcV11Client(staleTimeoutMs: 500))
            {
                studio2.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                Assert.NotNull(studio2.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
            }
            _ = client.PollNow();
            Assert.NotNull(bridge.RefreshStagedWeldJob());
            bridge.LoadWorkpieceDisplayMesh(tmpDir, manifestName);
            bridge.ApplyOverlayToScene(host, vp);

            using var cts = new CancellationTokenSource();
            var spammer = Task.Run(() => { while (!cts.IsCancellationRequested) bridge.ApplyOverlayToScene(host, vp); });
            var sw = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            var deadSnap = client.PollNow();
            sw.Stop();
            bridge.ClearOnDisconnectOrStale(host);
            cts.Cancel();
            await spammer;

            Assert.NotEqual(ConnectionFreshnessState.ConnectedFresh, deadSnap.Freshness);
            Assert.True(sw.ElapsedMilliseconds <= 250, $"F058 took {sw.ElapsedMilliseconds} ms");
            Assert.Null(bridge.LastStagedJob);
            Assert.Empty(bridge.ActiveSeamTrails);
            Assert.Null(bridge.LoadedDisplayMesh);
            Assert.Empty(host.ActiveStudioSeamTrails);
            _ = host.NotifyDisconnect(wasJogging: false);
            Assert.Equal(0, vp.RenderedNodeCount);

            // Reconnect to fresh session -> stale job/seams/mesh MUST NOT revive
            mock.Faults.Clear();
            Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
            _ = client.PollNow();
            bridge.ApplyOverlayToScene(host, vp);
            var reconGraph = await host.ProcessTelemetryTickAsync(client.PollNow());
            Assert.Null(bridge.LastStagedJob);
            Assert.Null(bridge.LoadedDisplayMesh);
            Assert.Empty(host.ActiveStudioSeamTrails);
            Assert.DoesNotContain(reconGraph.Nodes, n => n.NodeId == WeldStudioDisplayMeshLoader.TargetNodeId);
            Assert.DoesNotContain(reconGraph.WeldSeamTrails, s => s.SeamId.StartsWith("studio:", StringComparison.Ordinal));
        }
        finally { try { Directory.Delete(tmpDir, true); } catch { } }
    }

    [Fact]
    public void CobotStudioJobBridge_DisconnectMidStartJob_ForcesDisconnectAndClearsCachedJob()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();
        using (var studio = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            studio.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
            Assert.NotNull(studio.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
        }
        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1000);
        Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
        _ = client.PollNow();

        var bridge = new CobotStudioJobBridge(client);
        Assert.NotNull(bridge.RefreshStagedWeldJob());

        mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string err));
        Assert.Contains("OFFLINE_F058", err, StringComparison.Ordinal);
        Assert.False(client.IsConnected);
        Assert.Null(bridge.LastStagedJob);
        Assert.Empty(bridge.ActiveSeamTrails);
    }

    [AvaloniaFact]
    public async Task OmniCoreWindow_StudioJobAccessibleInT1AndAuto_Preserves12TilesAnd3Packs_DedupesUi_RejectsTamperedOrOfflineMesh()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();
        using (var studio = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            studio.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
            Assert.NotNull(studio.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
        }

        string tmpDir = Path.Combine(Path.GetTempPath(), $"cobot_u3c_win_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpDir);
        try
        {
            string validManifest = WriteDisplayMeshBundle(tmpDir, out _);
            string badShaManifest = WriteDisplayMeshBundle(tmpDir, out _, shaOverride: new string('0', 64));
            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
            var snap = client.PollNow();

            var win = new OmniCoreMainWindow(daemonClient: client, autoLoadStandardTechPacks: true);
            try
            {
                win.Show();
                Dispatcher.UIThread.RunJobs();
                // Existing contracts preserved strictly: 12 AppTiles, 6 LegacyLauncherButtons, 3 standard TechPacks
                Assert.Equal(12, win.ApplicationLauncher.AppTiles.Count);
                Assert.Equal(6, win.LauncherButtons.Count);
                Assert.Equal(3, win.ShellHost.LoadedTechPacks.Count);

                // Open Studio Job in T1 via HeaderBar.StudioJobButton
                win.HeaderBar.StudioJobButton.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                Dispatcher.UIThread.RunJobs();
                Assert.Equal(StudioJobTransferView.RouteId, win.ShellHost.ActiveRouteId);
                await win.StudioJobView.RefreshAsync();
                Dispatcher.UIThread.RunJobs();
                Assert.Equal("studio_cobot_job_01", win.StudioJobView.DisplayedJobId);
                Assert.True(win.StudioJobView.StartT1DryRunButton.IsEnabled);
                Assert.False(win.StudioJobView.StartAutButton.IsEnabled);

                // MAJOR-1 regression: Switch to AUTO -> operator can open Studio Job via HeaderBar.StudioJobButton and run Start (AUT)!
                Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
                var autoSnap = client.PollNow();
                win.ApplySafetyBanner(client.LastSafetyBanner);
                Dispatcher.UIThread.RunJobs();
                Assert.Equal(PolyScopeMainTab.Operator, win.ActiveMainTab);

                // STUDIO-UNIFY-U3C-DEBT-01 #1 regression: In AUTO on Viewport3D tab, open Studio Job -> Back MUST return to ViewportStage!
                Assert.True(win.SelectMainTab(PolyScopeMainTab.Viewport3D));
                Dispatcher.UIThread.RunJobs();
                Assert.Equal(PolyScopeMainTab.Viewport3D, win.ActiveMainTab);
                win.HeaderBar.StudioJobButton.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                Dispatcher.UIThread.RunJobs();
                Assert.Equal(StudioJobTransferView.RouteId, win.ShellHost.ActiveRouteId);
                var backBtn = FindDescendant<Button>(win.ActiveWorkspaceContent as Avalonia.Visual, b => (b.Content?.ToString() ?? "").Contains("Application", StringComparison.Ordinal));
                Assert.NotNull(backBtn);
                backBtn!.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                Dispatcher.UIThread.RunJobs();
                var mainStage = FindDescendant<ContentControl>(win, c => c.Name == "MainWorkspaceStage");
                Assert.NotNull(mainStage);
                Assert.Same(win.ViewportStage, mainStage!.Content);

                win.HeaderBar.StudioJobButton.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                Dispatcher.UIThread.RunJobs();
                Assert.Equal(StudioJobTransferView.RouteId, win.ShellHost.ActiveRouteId);
                await win.StudioJobView.RefreshAsync();
                win.StudioJobView.ApplyLiveState(client.LastSafetyBanner, CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap);
                Dispatcher.UIThread.RunJobs();
                Assert.True(win.StudioJobView.StartAutButton.IsEnabled);
                Assert.False(win.StudioJobView.StartT1DryRunButton.IsEnabled);
                Assert.True(await win.StudioJobView.StartJobAsync(allowT1DryRun: false));

                // Verify ApplyLiveState deduplicates repeated unchanged 20 Hz ticks (0 extra refreshes)
                var eval = client.LastSafetyBanner;
                win.StudioJobView.ApplyLiveState(eval, CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap);
                int refreshes = 0;
                win.StudioJobView.UiStateRefreshed += (_, _) => refreshes++;
                for (int i = 0; i < 5; i++)
                    win.StudioJobView.ApplyLiveState(eval, CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap);
                Assert.Equal(0, refreshes);

                // Negative CAD Display Mesh tests: bad SHA-256, ../ traversal, hardware_validated=true
                Assert.False(await win.StudioJobView.LoadDisplayMeshFromFileAsync(badShaManifest));
                Assert.Null(win.StudioJobView.LoadedDisplayMesh);

                string travManifest = WriteDisplayMeshBundle(tmpDir, out _, stlRelativeUriOverride: "../workpiece.stl");
                Assert.False(win.StudioJobView.LoadDisplayMeshFromFile(travManifest));
                Assert.Null(win.StudioJobView.LoadedDisplayMesh);

                string hwManifest = WriteDisplayMeshBundle(tmpDir, out _, hardwareValidated: true);
                Assert.False(win.StudioJobView.LoadDisplayMeshFromFile(hwManifest));
                Assert.Null(win.StudioJobView.LoadedDisplayMesh);

                // MINOR-2 regression: loading valid mesh while offline MUST fail-closed (return false, LoadedDisplayMesh == null)
                client.Disconnect();
                Dispatcher.UIThread.RunJobs();
                Assert.False(win.StudioJobView.LoadDisplayMeshFromFile(validManifest));
                Assert.False(await win.StudioJobView.LoadDisplayMeshFromFileAsync(validManifest));
                Assert.Null(win.StudioJobView.LoadedDisplayMesh);
            }
            finally { win.Close(); }
        }
        finally { try { Directory.Delete(tmpDir, true); } catch { } }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public void LiveDaemon_StudioImport_CobotGetStagedWeldJob_DryRun_AndF058()
    {
        if (!string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal))
            return;

        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string fixturesDir = Environment.GetEnvironmentVariable("ROBOTHMI_FIXTURES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(Directory.Exists(fixturesDir), $"ROBOTHMI_FIXTURES_DIR not found: {fixturesDir}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"cobot_u3c_live_{Guid.NewGuid():N}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"), dataDir = Path.Combine(runRoot, "data");
        Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir); Directory.CreateDirectory(dataDir);
        string readyFile = Path.Combine(runRoot, "ready.json"), stopFile = Path.Combine(runRoot, "stop.flag");

        Process? proc = null;
        int pid = 0;
        try
        {
            var psi = new ProcessStartInfo(daemonExe)
            {
                UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true,
                Arguments = $"--rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"{fixturesDir}\" --jobs-dir \"{jobsDir}\" --tools-dir \"{toolsDir}\" --data-root \"{dataDir}\" --initial-model robot_package_e2_valid --ready-file \"{readyFile}\" --stop-file \"{stopFile}\" --cycle-sleep-us 100 --max-runtime-ms 180000"
            };
            proc = Process.Start(psi)!;
            pid = proc.Id;
            var errTask = proc.StandardError.ReadToEndAsync();

            string repEp = WaitReadyField(readyFile, proc, errTask, "rep_endpoint", 10000);
            string pubEp = WaitReadyField(readyFile, proc, errTask, "pub_endpoint", 10000);

            using (var studio = new ZmtpIpcV11Client(staleTimeoutMs: 1000))
            {
                studio.Connect(repEp, pubEp, 2000, IpcCodec.SchemaV11);
                Assert.True(studio.SendRaw("START_HOMING").IsOk);
                bool homed = false;
                for (int i = 0; i < 200 && !homed; i++)
                {
                    var st = studio.SendRaw("GET_STATUS");
                    if (st.IsOk && st.Payload["is_homed"]?.GetValue<bool>() == true) homed = true;
                    else Thread.Sleep(15);
                }
                Assert.True(homed);
                Assert.True(studio.SendRaw("RECORD_WAYPOINT", new JsonObject { ["kind"] = "CARTESIAN", ["speed_scale"] = 0.25 }).IsOk);
                Assert.True(studio.SendRaw("SAVE_TEACH_PATH", new JsonObject { ["job_id"] = "seed_cobot", ["clear_after_save"] = true }).IsOk);

                using var seedDoc = JsonDocument.Parse(File.ReadAllText(Path.Combine(jobsDir, "seed_cobot.json")));
                var wp0 = seedDoc.RootElement.GetProperty("waypoints")[0];
                var p = wp0.GetProperty("pos_mm"); var q = wp0.GetProperty("quat_wxyz");
                double[] hm = [p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()];
                double[] hq = [q[0].GetDouble(), q[1].GetDouble(), q[2].GetDouble(), q[3].GetDouble()];
                string rname = seedDoc.RootElement.GetProperty("robot_name").GetString()!;
                string liveJobJson = BuildReachableLiveWeldJob("studio_live_cobot_01", hm, hq, rname);

                var impAck = studio.ImportStagedWeldJobJson(liveJobJson);
                Assert.NotNull(impAck);
                Assert.Equal("studio_live_cobot_01", impAck!.JobId);
                Assert.True(studio.SendRaw("SET_WELD_RECIPE", new JsonObject
                {
                    ["recipe_id"] = "mig_cobot_live", ["wire_feed_mm_min"] = 6000.0,
                    ["voltage_v"] = 22.0, ["current_a"] = 180.0, ["travel_speed_mm_s"] = 12.0
                }).IsOk);
            }

            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 2000);
            Assert.True(client.Connect(repEp, pubEp));
            _ = client.PollNow();

            var bridge = new CobotStudioJobBridge(client);
            var staged = bridge.RefreshStagedWeldJob();
            Assert.NotNull(staged);
            Assert.True(staged!.HasStagedJob);
            Assert.Equal("WELD_JOB_V01", staged.SourceKind);
            Assert.Equal("studio_live_cobot_01", staged.JobId);
            Assert.True(staged.ControllerPreflightVerified);
            Assert.True(staged.RecipeConfigured);
            Assert.Single(staged.Seams);
            Assert.Single(bridge.ActiveSeamTrails);
            Assert.Equal("studio:seam_live_01", bridge.ActiveSeamTrails[0].SeamId);

            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: false, out string t1Err));
            Assert.Contains("MODE_FORBIDDEN", t1Err, StringComparison.Ordinal);
            Assert.True(bridge.StartStagedWeldJob(allowT1DryRun: true, out string startOk), startOk);

            var sw = Stopwatch.StartNew();
            proc.Kill(entireProcessTree: true);
            Assert.True(proc.WaitForExit(2000));
            var deadSnap = client.PollNow();
            sw.Stop();
            Assert.NotEqual(ConnectionFreshnessState.ConnectedFresh, deadSnap.Freshness);
            Assert.False(client.IsConnected);
            Assert.True(sw.ElapsedMilliseconds <= 250, $"Live Cobot F058 took {sw.ElapsedMilliseconds} ms");
        }
        finally
        {
            if (proc is not null)
            {
                try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop"); if (!proc.WaitForExit(2000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
                proc.Dispose();
            }
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int alive = 0;
        try { using var check = Process.GetProcessById(pid); if (!check.HasExited && check.ProcessName.Contains("robotcontroller_daemon", StringComparison.OrdinalIgnoreCase)) alive = 1; } catch { }
        Assert.Equal(0, alive);
    }

    private static string BuildReachableLiveWeldJob(string jobId, double[] hm, double[] hq, string rname)
    {
        var doc = new JsonObject
        {
            ["schema_version"] = "weld-job/0.1", ["job_id"] = jobId,
            ["source_provenance"] = new JsonObject
            {
                ["project_id"] = "proj_live_cobot", ["scan_asset_id"] = "scan_live", ["scan_revision"] = 1,
                ["producer"] = "StudioLive", ["producer_version"] = "1.0.0",
                ["content_hash"] = "sha256:eeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeee"
            },
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad", ["feed"] = "mm_s" },
            ["workpiece_frame"] = new JsonObject
            {
                ["frame_id"] = "wp_live", ["parent"] = "base",
                ["transform_parent_to_frame"] = new JsonArray(1.0, 0.0, 0.0, hm[0], 0.0, 1.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0)
            },
            ["seams"] = new JsonArray(new JsonObject
            {
                ["seam_id"] = "seam_live_01", ["review_status"] = "accepted",
                ["geometry"] = new JsonObject { ["type"] = "polyline3d", ["frame_id"] = "wp_live", ["points"] = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(0.0, 20.0, 0.0)) }
            }),
            ["torch_path"] = new JsonObject
            {
                ["status"] = "validated", ["frame_id"] = "wp_live",
                ["samples"] = new JsonArray(
                    MakeSample(0.0, 0.0, 10.0, hq, true, false),
                    MakeSample(0.0, 0.0, 0.0, hq, false, false),
                    MakeSample(0.0, 20.0, 0.0, hq, false, false),
                    MakeSample(0.0, 20.0, 10.0, hq, false, true))
            },
            ["robot_requirements"] = new JsonObject { ["tcp_id"] = "welding_torch", ["robot_package_id"] = rname, ["external_axes"] = new JsonArray() },
            ["validation"] = new JsonObject { ["geometry_checked"] = true, ["ik_checked"] = true, ["collision_checked"] = true },
            ["weave_ownership"] = "none", ["trajectory_contains_weave"] = false
        };
        return doc.ToJsonString();
    }

    private static JsonObject MakeSample(double x, double y, double z, double[] hq, bool approach, bool retract) => new()
    {
        ["position_mm"] = new JsonArray(x, y, z),
        ["orientation"] = new JsonObject { ["format"] = "xyzw", ["value"] = new JsonArray(hq[1], hq[2], hq[3], hq[0]) },
        ["approach"] = approach, ["retract"] = retract,
        ["process"] = new JsonObject { ["travel_speed_mm_s"] = 160.0 }
    };

    private static string WaitReadyField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited {proc.ExitCode}: {(errTask.Wait(500) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyFile));
                    if (doc.RootElement.TryGetProperty(field, out var prop) && prop.GetString() is { Length: > 0 } val) return val;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for {field}");
    }

    [AvaloniaFact]
    public async Task CobotStudioJobBridge_AndView_LocalPreChecks_BlockMissingRecipe_UnverifiedPreflight_AndAutoWithAutExt()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new ReplyOverrideTransport(inner);
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        var wjObj = JsonNode.Parse(SampleStudioWeldJobJson)!.AsObject();
        Assert.True(client.SendCommand("IMPORT_WELD_JOB", new JsonObject { ["weld_job"] = wjObj }).Ok);

        var host = new CobotShellHost();
        var bridge = new CobotStudioJobBridge(client);
        var view = new StudioJobTransferView(bridge, host, null);

        // (a) RecipeConfigured == false -> RECIPE_REQUIRED & CanStartT1DryRun == false
        spy.RewriteReply = (type, reply) =>
        {
            if (type == "GET_STAGED_WELD_JOB" && reply.IsOk)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["recipe_configured"] = false;
                pl["active_recipe_id"] = "";
                return reply with { Payload = pl };
            }
            return reply;
        };
        var snap1 = client.PollNow();
        var dtoNoRecipe = bridge.RefreshStagedWeldJob();
        Assert.NotNull(dtoNoRecipe);
        Assert.False(dtoNoRecipe!.RecipeConfigured);
        Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string noRecipeErr));
        Assert.Contains("RECIPE_REQUIRED", noRecipeErr, StringComparison.Ordinal);
        view.ApplyLiveState(client.LastSafetyBanner, CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snap1);
        Assert.False(view.CanStartT1DryRun);

        // (b) ControllerPreflightVerified == false -> NO_VERIFIED_STAGED_JOB & CanStartT1DryRun == false
        spy.RewriteReply = (type, reply) =>
        {
            if (type == "GET_STAGED_WELD_JOB" && reply.IsOk)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["controller_preflight_verified"] = false;
                pl["job_state"] = "REJECTED";
                return reply with { Payload = pl };
            }
            return reply;
        };
        var dtoUnverified = bridge.RefreshStagedWeldJob();
        Assert.NotNull(dtoUnverified);
        Assert.False(dtoUnverified!.ControllerPreflightVerified);
        Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string unverifiedErr));
        Assert.Contains("NO_VERIFIED_STAGED_JOB", unverifiedErr, StringComparison.Ordinal);
        view.ApplyLiveState(client.LastSafetyBanner, CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snap1);
        Assert.False(view.CanStartT1DryRun);

        // (c) OperatingMode == Auto && Wave7.AutExtEnabled == true -> MODE_FORBIDDEN & CanStartAut == false
        spy.RewriteReply = null;
        Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
        spy.RewriteReply = (type, reply) =>
        {
            if (type == "GET_WAVE7_CELL_SPLINE_STATE" && reply.IsOk)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["aut_ext_enabled"] = true;
                pl["aut_ext_configured"] = true;
                return reply with { Payload = pl };
            }
            return reply;
        };
        var autoAutExtSnap = client.PollNow();
        Assert.Equal(CellOperatingMode.Auto, autoAutExtSnap.OperatingMode);
        Assert.True(autoAutExtSnap.Wave7 is { Configured: true, AutExtEnabled: true });
        var dtoAuto = bridge.RefreshStagedWeldJob();
        Assert.NotNull(dtoAuto);
        Assert.True(dtoAuto!.ControllerPreflightVerified && dtoAuto.RecipeConfigured);
        Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: false, out string autExtErr));
        Assert.Contains("MODE_FORBIDDEN", autExtErr, StringComparison.Ordinal);
        view.ApplyLiveState(client.LastSafetyBanner, CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoAutExtSnap);
        Assert.False(view.CanStartAut);
        Assert.False(await view.StartJobAsync(allowT1DryRun: false));
    }

    private static T? FindDescendant<T>(Avalonia.Visual? root, Func<T, bool> predicate) where T : class
    {
        if (root is null) return null;
        foreach (var v in root.GetVisualDescendants())
            if (v is T hit && predicate(hit)) return hit;
        return null;
    }

    private sealed class ReplyOverrideTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        private volatile Func<string, IpcEnvelopeDto, IpcEnvelopeDto>? _rewriteReply;
        public Func<string, IpcEnvelopeDto, IpcEnvelopeDto>? RewriteReply { get => _rewriteReply; set => _rewriteReply = value; }
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var reply = inner.SendRequest(type, correlationId, payload, timeoutMs);
            var rw = _rewriteReply;
            return rw is not null ? rw(type, reply) : reply;
        }
        public void Dispose() => inner.Dispose();
    }
}
