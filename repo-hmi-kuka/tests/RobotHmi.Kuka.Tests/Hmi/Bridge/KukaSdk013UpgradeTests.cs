using System.IO;
using System.Reflection;
using System.Security.Cryptography;
using System.Text;
using System.Windows.Threading;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

/// <summary>
/// Regression tests for AV3D-SDK-U3B:
/// - KUKA consumes exact 4 core HMI SDK v0.1.6 packages with strictly 0 Avalonia references (ADR-012) while keeping AvalonEdit.
/// - Clean STA verification of KukaShellHost + HelixScene3DViewportAdapter robot:base rendering and F058 fail-closed clear.
/// - Separate E1 PositionerFaceplate full RigidTransform3d (position + rotation matrix R) verification.
/// </summary>
public sealed class KukaSdk013UpgradeTests
{
    private const string Sample6RWithBaseMeshYaml = """
        name: kuka_sdk013_6r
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
        name: kuka_sdk013_6r_e1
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
          base_xyz_mm: [950, 150, 320]
          base_rpy_deg: [0, 0, 0]
          faceplate_xyz_mm: [0, 0, 90]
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
        var buf = new byte[84 + 50];
        BitConverter.GetBytes(1u).CopyTo(buf, 80);
        int o = 84;
        void WriteF(float v) { BitConverter.GetBytes(v).CopyTo(buf, o); o += 4; }
        WriteF(0f); WriteF(0f); WriteF(1f);
        WriteF(0f); WriteF(0f); WriteF(0f);
        WriteF(10f); WriteF(0f); WriteF(0f);
        WriteF(0f); WriteF(10f); WriteF(0f);
        return buf;
    }

    private static DirectoryInfo FindKukaRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "RobotHmi.Kuka.sln")))
            dir = dir.Parent;
        Assert.NotNull(dir);
        return dir!;
    }

    private static Task RunStaAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var thread = new Thread(() =>
        {
            Dispatcher? disp = null;
            Exception? captured = null;
            try
            {
                disp = Dispatcher.CurrentDispatcher;
                SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
                var frame = new DispatcherFrame();
                _ = RunBodyAsync();
                if (frame.Continue) Dispatcher.PushFrame(frame);

                async Task RunBodyAsync()
                {
                    try { await action(); }
                    catch (Exception ex) { captured = ex; }
                    finally { frame.Continue = false; }
                }
            }
            catch (Exception ex)
            {
                captured ??= ex;
            }
            finally
            {
                try { disp?.InvokeShutdown(); } catch { }
                if (captured is not null) tcs.TrySetException(captured);
                else tcs.TrySetResult();
            }
        })
        { IsBackground = true };
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        return tcs.Task;
    }

    [Fact]
    public void KukaSdk013_AllFourCoreSdkAssemblies_ResolveVersion013_AndZeroAvaloniaReferences()
    {
        var coreSdkTypes = new[]
        {
            typeof(IShellHost),
            typeof(IpcCodec),
            typeof(RobotKinematicsModel3D),
            typeof(InMemoryMockTransport)
        };

        foreach (var t in coreSdkTypes)
        {
            var v = t.Assembly.GetName().Version;
            Assert.NotNull(v);
            Assert.Equal(new Version(0, 1, 6, 0), v);
            var sdkRefs = t.Assembly.GetReferencedAssemblies().Select(a => a.Name ?? "").ToArray();
            Assert.DoesNotContain(sdkRefs, r => r.Contains("Avalonia", StringComparison.OrdinalIgnoreCase));
        }

        var appAsm = typeof(HmiShellViewModel).Assembly;
        var appRefs = appAsm.GetReferencedAssemblies().Select(a => a.Name ?? "").ToArray();
        Assert.DoesNotContain(appRefs, r => r.Contains("Avalonia", StringComparison.OrdinalIgnoreCase));
        Assert.DoesNotContain(appRefs, r => r.Contains("RobotHmi.MockServer", StringComparison.OrdinalIgnoreCase));

        var contractsRef = Assert.Single(appAsm.GetReferencedAssemblies(), a => string.Equals(a.Name, "RobotHmi.Kuka.Contracts", StringComparison.Ordinal));
        var contractsAsm = Assembly.Load(contractsRef);
        var contractsRefs = contractsAsm.GetReferencedAssemblies().Select(a => a.Name ?? "").ToArray();
        Assert.DoesNotContain(contractsRefs, r => r.Contains("Avalonia", StringComparison.OrdinalIgnoreCase));

        var avaloniaFilesInOutput = Directory.EnumerateFiles(AppContext.BaseDirectory, "*Avalonia*", SearchOption.AllDirectories).ToArray();
        Assert.Empty(avaloniaFilesInOutput);
    }

    [Fact]
    public void KukaSdk013_LocalFeedManifestAndCsproj_PinFourCore013_ZeroAvalonia_KeepAvalonEdit()
    {
        var root = FindKukaRepoRoot();
        string feedDir = Path.Combine(root.FullName, "local-sdk-feed");
        string manifestPath = Path.Combine(feedDir, "SDK_FEED_SHA256.txt");
        Assert.True(File.Exists(manifestPath), "Missing local-sdk-feed/SDK_FEED_SHA256.txt");

        var nupkgs = Directory.GetFiles(feedDir, "*.nupkg", SearchOption.TopDirectoryOnly)
            .Select(Path.GetFileName)
            .OrderBy(n => n, StringComparer.OrdinalIgnoreCase)
            .ToArray();
        Assert.Equal(4, nupkgs.Length);
        Assert.All(nupkgs, n =>
        {
            Assert.NotNull(n);
            Assert.EndsWith(".0.1.6.nupkg", n!, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("Avalonia", n!, StringComparison.OrdinalIgnoreCase);
        });

        var lines = File.ReadAllLines(manifestPath).Where(l => !string.IsNullOrWhiteSpace(l)).ToArray();
        Assert.Equal(4, lines.Length);
        var seen = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        foreach (string line in lines)
        {
            var parts = line.Trim().Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            Assert.Equal(2, parts.Length);
            string expectedHash = parts[0].ToUpperInvariant();
            string pkgName = parts[1];
            Assert.DoesNotContain("\\", pkgName);
            Assert.DoesNotContain("/", pkgName);
            Assert.EndsWith(".0.1.6.nupkg", pkgName, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("Avalonia", pkgName, StringComparison.OrdinalIgnoreCase);
            Assert.True(seen.Add(pkgName), $"Duplicate package in SDK_FEED_SHA256.txt: {pkgName}");
            string fullPath = Path.Combine(feedDir, pkgName);
            Assert.True(File.Exists(fullPath), $"Missing .nupkg: {pkgName}");
            string actualHash = Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(fullPath)));
            Assert.Equal(expectedHash, actualHash);
        }
        Assert.Equal(4, seen.Count);

        string appCsproj = File.ReadAllText(Path.Combine(root.FullName, "src", "RobotHmi.Kuka.App", "RobotHmi.Kuka.App.csproj"));
        string contractsCsproj = File.ReadAllText(Path.Combine(root.FullName, "src", "RobotHmi.Kuka.Contracts", "RobotHmi.Kuka.Contracts.csproj"));
        string testsCsproj = File.ReadAllText(Path.Combine(root.FullName, "tests", "RobotHmi.Kuka.Tests", "RobotHmi.Kuka.Tests.csproj"));

        Assert.Contains("PackageReference Include=\"RobotHmi.Protocol\" Version=\"0.1.6\"", appCsproj);
        Assert.Contains("PackageReference Include=\"RobotHmi.Scene3D.Core\" Version=\"0.1.6\"", appCsproj);
        Assert.Contains("PackageReference Include=\"RobotHmi.Abstractions\" Version=\"0.1.6\"", appCsproj);
        Assert.Contains("PackageReference Include=\"AvalonEdit\" Version=\"6.3.1.120\"", appCsproj);
        Assert.DoesNotContain("RobotHmi.MockServer", appCsproj, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("PackageReference Include=\"RobotHmi.MockServer\" Version=\"0.1.6\"", testsCsproj);

        foreach (var csproj in new[] { appCsproj, contractsCsproj, testsCsproj })
            Assert.DoesNotContain("Avalonia", csproj, StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public async Task KukaSdk013_StaShellHostAndHelixViewport_RendersBaseMesh_AndF058ClearsAllRobotNodes()
    {
        string tmpDir = Path.Combine(Path.GetTempPath(), $"kuka_sdk013_{Guid.NewGuid():N}");
        string meshDir = Path.Combine(tmpDir, "meshes");
        Directory.CreateDirectory(meshDir);
        try
        {
            File.WriteAllText(Path.Combine(tmpDir, "robot.yaml"), Sample6RWithBaseMeshYaml, Encoding.UTF8);
            var stl = CreateMinimalBinaryStl();
            File.WriteAllBytes(Path.Combine(meshDir, "base.stl"), stl);
            File.WriteAllBytes(Path.Combine(meshDir, "link1.stl"), stl);

            var model = RobotPackageAndMeshLoader.LoadRobotYaml(tmpDir, "robot.yaml");
            var meshes = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(tmpDir, model);
            Assert.Equal(2, meshes.Count);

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
                Assert.Single(graph.Nodes, n => n.NodeId == "robot:base");
                Assert.Equal(9, vp.RenderedNodeCount);

                var staleGraph = await host.ProcessTelemetryTickAsync(freshSnap with { Freshness = ConnectionFreshnessState.StaleTelemetry }, model);
                Assert.DoesNotContain(staleGraph.Nodes, n => n.NodeId.StartsWith("robot:", StringComparison.Ordinal));
                Assert.Equal(0, vp.RenderedNodeCount);

                _ = await host.ProcessTelemetryTickAsync(freshSnap, model);
                Assert.Equal(9, vp.RenderedNodeCount);

                var discGraph = await host.ProcessTelemetryTickAsync(freshSnap with { Freshness = ConnectionFreshnessState.Disconnected }, model);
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
    public void KukaSdk013_PositionerFaceplateE1_TracksFullRigidTransformAndClearsCleanly()
    {
        var model = RobotPackageAndMeshLoader.ParseRobotYaml(Sample6RPlusE1Yaml);
        Assert.True(model.Positioner.Configured);

        var builder = new Scene3DFrameBuilder();
        var localPose = RigidTransform3d.FromXyzRpy(new Vec3d(120.0, -35.0, 40.0), new Vec3d(0.15, -0.20, 0.25));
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
            Assert.True(
                wpNode.WorldTransform.ApproxEquals(expected, 1e-9, 1e-9),
                $"E1 attached workpiece transform mismatch at angle={e1Rad:F3} rad (posErr={(wpNode.WorldTransform.P - expected.P).Length:E3} mm)");
        }

        builder.ClearAttachedWorkpiece("cad:workpiece");
        var afterClear = builder.BuildDiffSnapshot(rev++, 2000L);
        Assert.DoesNotContain(afterClear.Nodes, n => n.NodeId == "cad:workpiece");
    }
}
