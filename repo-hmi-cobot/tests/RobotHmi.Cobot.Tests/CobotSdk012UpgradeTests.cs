using System.Text;
using Avalonia.Headless.XUnit;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

public sealed class CobotSdk012UpgradeTests
{
    private const string Sample6RWithBaseMeshYaml = """
        name: sdk012_cobot_6r
        base_mesh: meshes/base.stl
        kinematics:
          convention: urdf_ndof
          family: serial_6r
          tcp_xyz_mm: [0, 0, 100]
          tcp_rpy_deg: [0, 0, 0]
          urdf:
            flange_xyz_mm: [100, 0, 0]
            flange_rpy_deg: [0, 0, 0]
          joints:
            - name: j1
              type: revolute
              visual_mesh: meshes/link1.stl
              urdf: {origin_xyz_mm: [0, 0, 400], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j2
              type: revolute
              urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j3
              type: revolute
              urdf: {origin_xyz_mm: [0, 0, 500], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -150, q_max_deg: 150}
            - name: j4
              type: revolute
              urdf: {origin_xyz_mm: [400, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j5
              type: revolute
              urdf: {origin_xyz_mm: [120, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j6
              type: revolute
              urdf: {origin_xyz_mm: [80, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -360, q_max_deg: 360}
        """;

    private const string Sample6RPlusE1Yaml = """
        name: sdk012_cobot_6r_e1
        base_mesh: meshes/base.stl
        kinematics:
          convention: urdf_ndof
          family: serial_6r
          tcp_xyz_mm: [0, 0, 100]
          tcp_rpy_deg: [0, 0, 0]
          urdf:
            flange_xyz_mm: [100, 0, 0]
            flange_rpy_deg: [0, 0, 0]
          joints:
            - name: j1
              type: revolute
              urdf: {origin_xyz_mm: [0, 0, 400], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j2
              type: revolute
              urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j3
              type: revolute
              urdf: {origin_xyz_mm: [0, 0, 500], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -150, q_max_deg: 150}
            - name: j4
              type: revolute
              urdf: {origin_xyz_mm: [400, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j5
              type: revolute
              urdf: {origin_xyz_mm: [120, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j6
              type: revolute
              urdf: {origin_xyz_mm: [80, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -360, q_max_deg: 360}
        external_axes:
          base_xyz_mm: [900, 0, 500]
          base_rpy_deg: [0, 0, 0]
          faceplate_xyz_mm: [0, 0, 100]
          faceplate_rpy_deg: [0, 0, 0]
          joints:
            - name: E1
              type: rotary
              role: positioner
              origin_xyz_mm: [0, 0, 150]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 0, 1]
              home_deg: 0
              limits: {q_min_deg: -180, q_max_deg: 180}
        """;

    private static byte[] CreateMinimalBinaryStl()
    {
        var bytes = new byte[84 + 50];
        BitConverter.GetBytes(1u).CopyTo(bytes, 80);
        BitConverter.GetBytes(0f).CopyTo(bytes, 84);
        BitConverter.GetBytes(0f).CopyTo(bytes, 88);
        BitConverter.GetBytes(1f).CopyTo(bytes, 92);
        BitConverter.GetBytes(0f).CopyTo(bytes, 96);
        BitConverter.GetBytes(0f).CopyTo(bytes, 100);
        BitConverter.GetBytes(0f).CopyTo(bytes, 104);
        BitConverter.GetBytes(50f).CopyTo(bytes, 108);
        BitConverter.GetBytes(0f).CopyTo(bytes, 112);
        BitConverter.GetBytes(0f).CopyTo(bytes, 116);
        BitConverter.GetBytes(0f).CopyTo(bytes, 120);
        BitConverter.GetBytes(50f).CopyTo(bytes, 124);
        BitConverter.GetBytes(0f).CopyTo(bytes, 128);
        return bytes;
    }

    [Fact]
    public void CobotSdk012_AllFourSdkAssemblies_ResolveVersion012()
    {
        var types = new[]
        {
            typeof(IShellHost),
            typeof(IpcCodec),
            typeof(RobotKinematicsModel3D),
            typeof(InMemoryMockTransport)
        };
        foreach (var t in types)
        {
            var v = t.Assembly.GetName().Version;
            Assert.NotNull(v);
            Assert.Equal(0, v!.Major);
            Assert.Equal(1, v.Minor);
            Assert.Equal(6, v.Build);
        }
    }

    [AvaloniaFact]
    public async Task CobotShellHost_F058DisconnectAndStale_ClearsRobotBaseNodeCompletely()
    {
        string tmpDir = Path.Combine(Path.GetTempPath(), $"cobot_sdk012_{Guid.NewGuid():N}");
        string meshDir = Path.Combine(tmpDir, "meshes");
        Directory.CreateDirectory(meshDir);
        try
        {
            File.WriteAllText(Path.Combine(tmpDir, "robot.yaml"), Sample6RWithBaseMeshYaml, Encoding.UTF8);
            var stl = CreateMinimalBinaryStl();
            File.WriteAllBytes(Path.Combine(meshDir, "base.stl"), stl);
            File.WriteAllBytes(Path.Combine(meshDir, "link1.stl"), stl);

            var model = RobotPackageAndMeshLoader.LoadRobotYaml(tmpDir, "robot.yaml");
            Assert.Equal("meshes/base.stl", model.BaseMeshPath);
            var meshes = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(tmpDir, model);
            Assert.Equal(2, meshes.Count);

            using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
            using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
            client.Connect("inmem://rep", "inmem://pub");
            var freshSnap = client.PollTelemetrySnapshot(250, includeWave78: true);
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, freshSnap.Freshness);

            using var vp = new AvaloniaOpenGlViewportAdapter();
            foreach (var kv in meshes) vp.RegisterMesh(kv.Key, kv.Value);
            var host = new CobotShellHost(vp);

            // 1) Fresh tick emits robot:base alongside 6 joints + flange + tcp (9 total)
            var graph1 = await host.ProcessTelemetryTickAsync(freshSnap, model);
            var baseNode = Assert.Single(graph1.Nodes, n => n.NodeId == "robot:base");
            Assert.Equal(SceneNodeKind.RobotLink, baseNode.Kind);
            Assert.Equal("meshes/base.stl", baseNode.MeshKey);
            Assert.Equal("base_link", baseNode.Tag);
            Assert.Equal(9, graph1.Nodes.Count);
            Assert.Equal(9, vp.RenderedNodeCount);

            // 2) F058 Path A: NotifyDisconnect MUST remove robot:base (RenderedNodeCount == 0)
            var discEval = host.NotifyDisconnect(wasJogging: false, waitForTechPacks: true);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, discEval.State);
            Assert.True(discEval.MotionLocked);
            Assert.Equal(0, vp.RenderedNodeCount);

            // 3) F058 Path B: Re-populate then NotifyStaleTelemetry MUST remove robot:base
            var graph2 = await host.ProcessTelemetryTickAsync(freshSnap, model);
            Assert.Contains(graph2.Nodes, n => n.NodeId == "robot:base");
            Assert.Equal(9, vp.RenderedNodeCount);

            var staleEval = host.NotifyStaleTelemetry(wasJogging: false, waitForTechPacks: true);
            Assert.Equal(SafetyBannerState.StaleTelemetry, staleEval.State);
            Assert.True(staleEval.MotionLocked);
            Assert.Equal(0, vp.RenderedNodeCount);

            // 4) F058 Path C: Re-populate then stale ProcessTelemetryTickAsync MUST remove robot:base
            var graph3 = await host.ProcessTelemetryTickAsync(freshSnap, model);
            Assert.Contains(graph3.Nodes, n => n.NodeId == "robot:base");
            Assert.Equal(9, vp.RenderedNodeCount);

            var staleSnap = freshSnap with { Freshness = ConnectionFreshnessState.StaleTelemetry };
            var staleGraph = await host.ProcessTelemetryTickAsync(staleSnap, model);
            Assert.DoesNotContain(staleGraph.Nodes, n => n.NodeId.StartsWith("robot:", StringComparison.Ordinal));
            Assert.Equal(0, vp.RenderedNodeCount);
        }
        finally
        {
            try { if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, true); } catch { }
        }
    }

    [Fact]
    public void CobotScene3D_Sdk012_LoadRobotVisualMeshes_AndPositionerFaceplateWorkpiece_TrackE1()
    {
        string tmpDir = Path.Combine(Path.GetTempPath(), $"cobot_sdk012_e1_{Guid.NewGuid():N}");
        string meshDir = Path.Combine(tmpDir, "meshes");
        Directory.CreateDirectory(meshDir);
        try
        {
            File.WriteAllText(Path.Combine(tmpDir, "robot_e1.yaml"), Sample6RPlusE1Yaml, Encoding.UTF8);
            File.WriteAllBytes(Path.Combine(meshDir, "base.stl"), CreateMinimalBinaryStl());

            var model = RobotPackageAndMeshLoader.LoadRobotYaml(tmpDir, "robot_e1.yaml");
            Assert.Equal("meshes/base.stl", model.BaseMeshPath);
            Assert.True(model.Positioner.Configured);

            var loaded = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(tmpDir, model);
            Assert.Single(loaded);
            Assert.True(loaded.ContainsKey("meshes/base.stl"));

            // Fail-closed traversal rejection
            var badModel = model with { BaseMeshPath = "../escape.stl" };
            Assert.Throws<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(tmpDir, badModel));

            var builder = new Scene3DFrameBuilder();
            var localPose = RigidTransform3d.FromXyzRpy(new Vec3d(120.0, -35.0, 40.0), new Vec3d(0.0, 0.0, 0.25));
            builder.SetAttachedWorkpiece("cad:workpiece", "wp_mesh", localPose, new Vec3d(60, 40, 20), WorkpieceAttachmentFrame.PositionerFaceplate, "workpiece_e1");

            double[] anglesRad = [0.0, Math.PI * 0.5, Math.PI];
            ulong rev = 1;
            foreach (double e1Rad in anglesRad)
            {
                var q = new double[] { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, e1Rad };
                var fk = NdofKinematics3D.ComputeFk(model, q);
                builder.ClearOverlays();
                builder.SetRobotState(model, fk);
                var snap = builder.BuildDiffSnapshot(rev++, 1000L);

                var wpNode = Assert.Single(snap.Nodes, n => n.NodeId == "cad:workpiece");
                var expected = fk.WorldWorkpiece.Multiply(localPose);
                double posErr = (wpNode.WorldTransform.P - expected.P).Length;
                Assert.True(posErr < 1e-9, $"E1 attached workpiece position error {posErr:E3} mm >= 1e-9 mm");
            }

            builder.ClearAttachedWorkpiece("cad:workpiece");
            var afterClear = builder.BuildDiffSnapshot(rev++, 2000L);
            Assert.DoesNotContain(afterClear.Nodes, n => n.NodeId == "cad:workpiece");
        }
        finally
        {
            try { if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, true); } catch { }
        }
    }
}
