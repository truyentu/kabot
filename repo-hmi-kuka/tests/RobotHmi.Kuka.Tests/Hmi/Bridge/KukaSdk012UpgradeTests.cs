using System.IO;
using System.Text;
using System.Windows.Threading;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

public sealed class KukaSdk012UpgradeTests
{
    private const string Sample6RWithBaseMeshYaml = """
        name: sdk012_kuka_6r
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
        name: sdk012_kuka_6r_e1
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
        // Normal (0, 0, 1)
        BitConverter.GetBytes(0f).CopyTo(bytes, 84);
        BitConverter.GetBytes(0f).CopyTo(bytes, 88);
        BitConverter.GetBytes(1f).CopyTo(bytes, 92);
        // Triangle vertices in mm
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

    private static Task RunStaAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var thread = new Thread(() =>
        {
            var disp = Dispatcher.CurrentDispatcher;
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
            var frame = new DispatcherFrame();
            _ = RunBodyAsync();
            if (frame.Continue) Dispatcher.PushFrame(frame);
            disp.InvokeShutdown();
            async Task RunBodyAsync()
            {
                try { await action(); tcs.SetResult(); }
                catch (Exception ex) { tcs.SetException(ex); }
                finally { frame.Continue = false; }
            }
        });
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        return tcs.Task;
    }

    [Fact]
    public void KukaSdk012_AllFourSdkAssemblies_ResolveVersion012()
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

    [Fact]
    public async Task KukaShellHost_AndHelixViewport_RenderBaseMeshNode_AndClearOnF058StaleAndDisconnect()
    {
        string tmpDir = Path.Combine(Path.GetTempPath(), $"kuka_sdk012_{Guid.NewGuid():N}");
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
            Assert.True(meshes.ContainsKey("meshes/base.stl"));
            Assert.True(meshes.ContainsKey("meshes/link1.stl"));

            using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
            using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
            client.Connect("inmem://rep", "inmem://pub");
            var freshSnap = client.PollTelemetrySnapshot(250, includeWave78: true);
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, freshSnap.Freshness);

            await RunStaAsync(async () =>
            {
                using var vp = new HelixScene3DViewportAdapter();
                foreach (var kv in meshes) vp.RegisterMesh(kv.Key, kv.Value);
                var host = new KukaShellHost(viewportAdapter: vp);

                var graph = await host.ProcessTelemetryTickAsync(freshSnap, model);
                var baseNode = Assert.Single(graph.Nodes, n => n.NodeId == "robot:base");
                Assert.Equal(SceneNodeKind.RobotLink, baseNode.Kind);
                Assert.Equal("meshes/base.stl", baseNode.MeshKey);
                Assert.Equal("base_link", baseNode.Tag);
                Assert.Equal(9, graph.Nodes.Count); // 6 joints + robot:base + flange + tcp
                Assert.Equal(9, vp.RenderedNodeCount);

                // F058 StaleTelemetry tick must clear ALL robot:* nodes including robot:base
                var staleSnap = freshSnap with { Freshness = ConnectionFreshnessState.StaleTelemetry };
                var staleGraph = await host.ProcessTelemetryTickAsync(staleSnap, model);
                Assert.DoesNotContain(staleGraph.Nodes, n => n.NodeId.StartsWith("robot:", StringComparison.Ordinal));
                Assert.Equal(0, vp.RenderedNodeCount);

                // Re-populate then F058 Disconnected tick must also clear robot:base
                var fresh2 = await host.ProcessTelemetryTickAsync(freshSnap, model);
                Assert.Contains(fresh2.Nodes, n => n.NodeId == "robot:base");
                Assert.Equal(9, vp.RenderedNodeCount);

                var discSnap = freshSnap with { Freshness = ConnectionFreshnessState.Disconnected };
                var discGraph = await host.ProcessTelemetryTickAsync(discSnap, model);
                Assert.DoesNotContain(discGraph.Nodes, n => n.NodeId.StartsWith("robot:", StringComparison.Ordinal));
                Assert.Equal(0, vp.RenderedNodeCount);
            });
        }
        finally
        {
            try { if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, true); } catch { }
        }
    }

    [Fact]
    public void KukaScene3D_Sdk012_AttachedWorkpieceOnPositionerFaceplate_TracksE1AndSurvivesClearOverlays()
    {
        var model = RobotPackageAndMeshLoader.ParseRobotYaml(Sample6RPlusE1Yaml);
        Assert.Equal("meshes/base.stl", model.BaseMeshPath);
        Assert.True(model.Positioner.Configured);

        // Fail-closed traversal check in LoadRobotVisualMeshes
        string tmpDir = Path.Combine(Path.GetTempPath(), $"kuka_sdk012_trav_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpDir);
        try
        {
            var badModel = model with { BaseMeshPath = "../escape.stl" };
            Assert.Throws<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(tmpDir, badModel));
        }
        finally
        {
            try { if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, true); } catch { }
        }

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
}
