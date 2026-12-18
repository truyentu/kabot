using System.Diagnostics;
using System.Numerics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.Styling;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Avalonia;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

public sealed class CobotSdk013Scene3dAndFzg1Tests
{
    private const string Sample6RWithE1Yaml = """
        name: cobot_6r_e1_stl_test
        base_mesh: meshes/base.stl
        kinematics:
          convention: urdf_ndof
          tcp_xyz_mm: [0, 0, 120]
          tcp_rpy_deg: [0, 0, 0]
          joints:
            - name: j1
              type: revolute
              visual_mesh: meshes/link1.stl
              urdf: {origin_xyz_mm: [0, 0, 300], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j2
              type: revolute
              visual_mesh: meshes/link2.stl
              urdf: {origin_xyz_mm: [150, 0, 100], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j3
              type: revolute
              visual_mesh: meshes/link3.stl
              urdf: {origin_xyz_mm: [0, 0, 500], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -150, q_max_deg: 150}
            - name: j4
              type: revolute
              visual_mesh: meshes/link4.stl
              urdf: {origin_xyz_mm: [200, 0, 100], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j5
              type: revolute
              visual_mesh: meshes/link5.stl
              urdf: {origin_xyz_mm: [350, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -130, q_max_deg: 130}
            - name: j6
              type: revolute
              visual_mesh: meshes/link6.stl
              urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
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

    private const string Sample6RNoPosYaml = """
        name: cobot_6r_only_test
        base_mesh: meshes/base.stl
        kinematics:
          convention: urdf_ndof
          family: serial_6r
          tcp_xyz_mm: [0, 0, 100]
          tcp_rpy_deg: [0, 0, 0]
          joints:
            - name: j1
              type: revolute
              visual_mesh: meshes/link1.stl
              urdf: {origin_xyz_mm: [0, 0, 250], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j2
              type: revolute
              visual_mesh: meshes/link2.stl
              urdf: {origin_xyz_mm: [100, 0, 100], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j3
              type: revolute
              visual_mesh: meshes/link3.stl
              urdf: {origin_xyz_mm: [0, 0, 400], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -150, q_max_deg: 150}
            - name: j4
              type: revolute
              visual_mesh: meshes/link4.stl
              urdf: {origin_xyz_mm: [150, 0, 80], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j5
              type: revolute
              visual_mesh: meshes/link5.stl
              urdf: {origin_xyz_mm: [250, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -130, q_max_deg: 130}
            - name: j6
              type: revolute
              visual_mesh: meshes/link6.stl
              urdf: {origin_xyz_mm: [80, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -360, q_max_deg: 360}
        """;

    private static byte[] CreateMinimalBinaryStl()
    {
        var b = new byte[84 + 50];
        BitConverter.GetBytes(1u).CopyTo(b, 80);
        BitConverter.GetBytes(0f).CopyTo(b, 84); BitConverter.GetBytes(0f).CopyTo(b, 88); BitConverter.GetBytes(1f).CopyTo(b, 92);
        BitConverter.GetBytes(0f).CopyTo(b, 96); BitConverter.GetBytes(0f).CopyTo(b, 100); BitConverter.GetBytes(0f).CopyTo(b, 104);
        BitConverter.GetBytes(60f).CopyTo(b, 108); BitConverter.GetBytes(0f).CopyTo(b, 112); BitConverter.GetBytes(0f).CopyTo(b, 116);
        BitConverter.GetBytes(0f).CopyTo(b, 120); BitConverter.GetBytes(60f).CopyTo(b, 124); BitConverter.GetBytes(0f).CopyTo(b, 128);
        return b;
    }

    private static TriangleMesh3D CreateSampleWorkpieceMesh() =>
        new("wp.stl", [new(0, 0, 0), new(60, 0, 0), new(0, 60, 0)], [Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitZ], [0, 1, 2], 1, new Vec3d(0, 0, 0), new Vec3d(60, 60, 0));

    private static string CreateTemp7StlDir()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"cobot_u3a_7stl_{Guid.NewGuid():N}");
        string mdir = Path.Combine(dir, "meshes");
        Directory.CreateDirectory(mdir);
        File.WriteAllText(Path.Combine(dir, "robot_6r_e1.yaml"), Sample6RWithE1Yaml, Encoding.UTF8);
        File.WriteAllText(Path.Combine(dir, "robot_6r_only.yaml"), Sample6RNoPosYaml, Encoding.UTF8);
        var stl = CreateMinimalBinaryStl();
        foreach (var n in new[] { "base.stl", "link1.stl", "link2.stl", "link3.stl", "link4.stl", "link5.stl", "link6.stl" })
            File.WriteAllBytes(Path.Combine(mdir, n), stl);
        return dir;
    }

    private static void FlushUi() => Dispatcher.UIThread.RunJobs();
    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent, b));

    private static SafetyBannerEvaluation SafeEval() =>
        new(SafetyBannerState.SafeReady, "SAFE READY", false, false, "SAFE");

    private static SafetyBannerEvaluation StaleEval() =>
        new(SafetyBannerState.StaleTelemetry, SafetyBannerGuard.StaleTelemetryBanner, true, false, "STALE");

    private static TelemetrySnapshotV11 MakeFreshSnap(double[] q, int armDof, ulong seq = 10, long ts = 1000)
    {
        double[] q11 = new double[11];
        Array.Copy(q, q11, Math.Min(q.Length, 11));
        double[] q6 = new double[6];
        Array.Copy(q, q6, Math.Min(q.Length, 6));
        var jp = new JointPositionsDto(q6, new double[6], "torch_1", "base", [400, 0, 300], [0, 0, 0], q.Length, armDof, 0, q11);
        var st = new StatusSnapshotDto(true, true, 0.25, "IDLE", "MANUAL_T1", "IDLE", "", 0, 0, 0, 0);
        var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ACCEPT", 0, false, false);
        return new(IpcCodec.SchemaV11, 1, seq, ts, ConnectionFreshnessState.ConnectedFresh,
            CellOperatingMode.ManualT1, st, null, io, jp, null, null, null, null, false);
    }

    private static string FindRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "RobotHmi.Cobot.sln"))) dir = dir.Parent;
        Assert.NotNull(dir);
        return dir!.FullName;
    }

    [AvaloniaFact]
    public void CobotSdk013_FiveSdkAssemblies_Resolve013_FeedMatches5Sha256_AndAppKeepsLightTheme()
    {
        var types = new[]
        {
            typeof(IShellHost),
            typeof(IpcCodec),
            typeof(RobotKinematicsModel3D),
            typeof(AvaloniaScene3DViewportControl),
            typeof(InMemoryMockTransport)
        };
        foreach (var t in types)
        {
            var v = t.Assembly.GetName().Version;
            Assert.NotNull(v);
            Assert.Equal(new Version(0, 1, 6, 0), v);
        }

        string repoRoot = FindRepoRoot();
        string feedDir = Path.Combine(repoRoot, "local-sdk-feed");
        var nupkgs = Directory.GetFiles(feedDir, "*.nupkg").Select(Path.GetFileName).OrderBy(x => x, StringComparer.Ordinal).ToArray();
        Assert.Equal(5, nupkgs.Length);
        Assert.Contains("RobotHmi.Scene3D.Avalonia.0.1.6.nupkg", nupkgs);
        Assert.DoesNotContain(nupkgs, f => f!.Contains("0.1.5", StringComparison.Ordinal));
        Assert.DoesNotContain(nupkgs, f => f!.Contains("0.1.4", StringComparison.Ordinal));

        var manifestLines = File.ReadAllLines(Path.Combine(feedDir, "SDK_FEED_SHA256.txt"))
            .Where(l => !string.IsNullOrWhiteSpace(l)).ToArray();
        Assert.Equal(5, manifestLines.Length);
        foreach (var line in manifestLines)
        {
            var parts = line.Trim().Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            Assert.Equal(2, parts.Length);
            string actual = Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(Path.Combine(feedDir, parts[1]))));
            Assert.Equal(parts[0].ToUpperInvariant(), actual);
        }

        // Cobot preserves PolyScope X Light Theme (must NOT force Dark Theme)
        var app = new App();
        Assert.NotEqual(ThemeVariant.Dark, app.RequestedThemeVariant);
    }

    [AvaloniaFact]
    public async Task CobotViewport_7StlBlinnPhong_E1Workpiece_ViewCube_And_NonOverlapLabelsAt1280x800()
    {
        string pkgDir = CreateTemp7StlDir();
        var win = new OmniCoreMainWindow();
        try
        {
            win.Show();
            Assert.True(win.SelectMainTab(PolyScopeMainTab.Viewport3D));
            FlushUi();

            var stage = win.ViewportStage;
            var vp = win.Viewport;
            Assert.Equal(8, stage.CameraButtons.Count);
            Assert.Equal(4, stage.LayerChips.Count);
            Assert.True(stage.Render3dToggleButton.MinWidth >= 76 && stage.Render3dToggleButton.MinHeight >= 48);
            Assert.NotNull(stage.RobotVisualSync);

            // 2-row Grid keeps top toolbar above viewport Row 1 so ViewCube is never obscured
            var rootGrid = Assert.IsType<Grid>(stage.Content);
            Assert.Equal(2, rootGrid.RowDefinitions.Count);

            var modelE1 = stage.RobotVisualSync!.LoadRobotPackage(pkgDir, "robot_6r_e1.yaml");
            Assert.Equal(7, stage.RobotVisualSync.LoadedRobotLinkMeshCount);
            Assert.Same(modelE1, win.ShellHost.ActiveRobotModel);

            var wpMesh = CreateSampleWorkpieceMesh();
            Assert.True(stage.RobotVisualSync.TryAttachWorkpieceToE1(
                "cad:workpiece", wpMesh, new RigidTransform3d(Mat3d.Identity, new Vec3d(120, 0, 50)), new Vec3d(40, 40, 40)));
            Assert.True(stage.RobotVisualSync.HasAttachedE1Workpiece);

            // Drive live telemetry through ShellHost with kinematicsModel: null (OmniCoreMainWindow path)
            var snap0 = MakeFreshSnap([0, 0, 0, 0, 0, 0, 0], armDof: 6, seq: 1, ts: 100);
            _ = await win.ShellHost.ProcessTelemetryTickAsync(snap0, kinematicsModel: null);
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var wpPose0));

            var (tris, _) = vp.RebuildSceneBuffersForTest(1136, 584);
            Assert.True(tris.Length > 0 && tris.Length % AvaloniaScene3DViewportControl.VertexFloatStride == 0);
            Assert.Equal(7, vp.RenderedRobotStlLinkCount);
            Assert.True(vp.HasBaseMeshRendered);
            Assert.False(vp.UsingProceduralRobotGeometry);

            // Rotate E1 by +90 deg -> workpiece orbits faceplate Z axis accurately (position AND rotation matrix R)
            var snap90 = MakeFreshSnap([0, 0, 0, 0, 0, 0, Math.PI * 0.5], armDof: 6, seq: 2, ts: 200);
            _ = await win.ShellHost.ProcessTelemetryTickAsync(snap90, kinematicsModel: null);
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var wpPose90));
            Assert.True(Math.Abs((wpPose0.P.X - 900.0) - 120.0) < 1e-4);
            Assert.True(Math.Abs(wpPose0.P.Y) < 1e-4);
            Assert.True(Math.Abs(wpPose90.P.X - 900.0) < 1e-4);
            Assert.True(Math.Abs(wpPose90.P.Y - 120.0) < 1e-4);
            Assert.True(Math.Abs(wpPose90.P.Z - 250.0) < 1e-4);
            Assert.True(wpPose90.R.IsOrthonormal());
            Assert.True(Math.Abs(wpPose90.R.M00) < 1e-4 && Math.Abs(wpPose90.R.M01 + 1.0) < 1e-4 &&
                        Math.Abs(wpPose90.R.M10 - 1.0) < 1e-4 && Math.Abs(wpPose90.R.M22 - 1.0) < 1e-4);

            // Code MAJOR-1 regression: OperatorView.CompactViewport MUST still render procedural arm even after loading real YAML joint names (joint_1_s..joint_6_t)
            string realNamesYaml = Sample6RNoPosYaml.Replace("name: j1", "name: joint_1_s").Replace("name: j2", "name: joint_2_l")
                .Replace("name: j3", "name: joint_3_u").Replace("name: j4", "name: joint_4_r").Replace("name: j5", "name: joint_5_b").Replace("name: j6", "name: joint_6_t");
            File.WriteAllText(Path.Combine(pkgDir, "robot_real_names.yaml"), realNamesYaml, Encoding.UTF8);
            _ = stage.RobotVisualSync.LoadRobotPackage(pkgDir, "robot_real_names.yaml");
            stage.RobotVisualSync.SyncCompactViewport();
            var opSnap = MakeFreshSnap([0.1, -0.2, 0.3, 0, 0.2, 0], armDof: 6, seq: 3, ts: 300);
            win.OperatorView.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in opSnap);
            var (compactTris, _) = win.OperatorView.CompactViewport.RebuildSceneBuffersForTest(500, 600);
            Assert.NotEmpty(compactTris);
            Assert.True(win.OperatorView.CompactViewport.GetRenderedRobotArmChain().Count >= 7);

            // Re-load E1 model for overlay + preset assertions
            _ = stage.RobotVisualSync.LoadRobotPackage(pkgDir, "robot_6r_e1.yaml");
            Assert.True(stage.RobotVisualSync.TryAttachWorkpieceToE1("cad:workpiece", wpMesh, new RigidTransform3d(Mat3d.Identity, new Vec3d(120, 0, 50)), new Vec3d(40, 40, 40)));
            _ = await win.ShellHost.ProcessTelemetryTickAsync(snap0, kinematicsModel: null);

            // Code MINOR-1: ApplyViewPreset(Top/Front) syncs CameraPreset enum cleanly
            vp.ApplyViewPreset(ViewportPreset.Top);
            Assert.Equal(Scene3DCameraPreset.TopXY, vp.CameraPreset);
            vp.ApplyViewPreset(ViewportPreset.Front);
            Assert.Equal(Scene3DCameraPreset.FrontXZ, vp.CameraPreset);
            vp.ApplyViewPreset(ViewportPreset.Iso);

            // Overlay ViewCube + 3D labels layout at FZ-G1 stage size (1136x584): 0 overlap between labels and ViewCube
            vp.Overlay.RebuildLayoutForTest(1136, 584);
            var faces = vp.Overlay.LastViewCubeFaces;
            Assert.NotEmpty(faces);
            Assert.All(faces, f => Assert.Equal(f.NDotV > Scene3DViewportOverlayControl.ViewCubeLabelNormalCutoff, f.ShowLabel));
            var labels = vp.Overlay.LastPlacedLabels;
            Assert.Contains(labels, l => l.Text == "TCP");
            Assert.Contains(labels, l => l.Text == "Workpiece");
            var vcZone = new Rect(1136 - Scene3DViewportOverlayControl.ViewCubeReserveWidth, 0,
                Scene3DViewportOverlayControl.ViewCubeReserveWidth, Scene3DViewportOverlayControl.ViewCubeReserveHeight);
            for (int i = 0; i < labels.Count; i++)
            {
                Assert.False(vcZone.Intersects(labels[i].Bounds), $"Label {labels[i].Text} overlaps ViewCube.");
                for (int j = i + 1; j < labels.Count; j++)
                    Assert.False(labels[i].Bounds.Intersects(labels[j].Bounds), $"Labels {labels[i].Text} and {labels[j].Text} overlap.");
            }
            // Clicking visible ViewCube face changes camera preset
            var topFace = faces.First(f => f.Preset == Scene3DCameraPreset.TopXY);
            var center = new Point(topFace.Polygon.Average(p => p.X), topFace.Polygon.Average(p => p.Y));
            Assert.True(vp.Overlay.InvokeViewCubeClickForTest(center));
            Assert.Equal(Scene3DCameraPreset.TopXY, vp.CameraPreset);

            // Switching to 6R without positioner auto-clears E1 workpiece & fails closed on re-attach
            _ = stage.RobotVisualSync.LoadRobotPackage(pkgDir, "robot_6r_only.yaml");
            Assert.False(stage.RobotVisualSync.HasAttachedE1Workpiece);
            Assert.False(stage.RobotVisualSync.TryAttachWorkpieceToE1(
                "cad:workpiece", wpMesh, RigidTransform3d.Identity, new Vec3d(40, 40, 40)));
        }
        finally
        {
            win.Close();
            try { Directory.Delete(pkgDir, true); } catch { }
        }
    }

    [AvaloniaFact]
    public async Task CobotFzG1_Render3dToggle_SuspendsGpuAndSyncsCompactViewport_PreservingLiveHudAndF058()
    {
        string pkgDir = CreateTemp7StlDir();
        var win = new OmniCoreMainWindow();
        try
        {
            win.Show();
            var stage = win.ViewportStage;
            var vp = win.Viewport;
            _ = stage.RobotVisualSync!.LoadRobotPackage(pkgDir, "robot_6r_e1.yaml");

            var snap = MakeFreshSnap([0.1, -0.2, 0.3, 0, 0.2, 0, 0.1], armDof: 6, seq: 5, ts: 500);
            _ = await win.ShellHost.ProcessTelemetryTickAsync(snap, null);
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);

            Assert.False(vp.RenderingSuspended);
            Assert.False(win.OperatorView.CompactViewport.RenderingSuspended);
            Assert.Equal("3D: ON", stage.Render3dToggleButton.Content);
            Assert.False(stage.Is3dRenderingPaused);

            // Toggle GPU OFF (FZ-G1 battery/thermal saver) -> Viewport3dPausedBadge visible when live & hidden when F058 stale
            var pauseBadge = Assert.IsType<Border>(((Grid)((Grid)stage.Content!).Children[1]).Children.OfType<Border>().Single(b => b.Name == "Viewport3dPausedBadge"));
            Assert.False(pauseBadge.IsVisible);
            Click(stage.Render3dToggleButton);
            Assert.True(vp.RenderingSuspended);
            Assert.True(win.OperatorView.CompactViewport.RenderingSuspended);
            Assert.Equal("3D: OFF", stage.Render3dToggleButton.Content);
            Assert.True(stage.Is3dRenderingPaused);
            Assert.True(pauseBadge.IsVisible);

            var (trisOff, linesOff) = vp.RebuildSceneBuffersForTest(1136, 584);
            Assert.Empty(trisOff);
            Assert.Empty(linesOff);
            vp.Overlay.RebuildLayoutForTest(1136, 584);
            Assert.Empty(vp.Overlay.LastPlacedLabels);
            Assert.Null(vp.PickAtScreenPoint(320, 240, 640, 480));

            // Live HUD continues updating TCP/Cart/Joints while 3D rendering is suspended
            var snap2 = snap with { MonotonicSeq = 6, TimestampMs = 600, JointPositions = snap.JointPositions! with { TcpId = "mig_fzg1" } };
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap2);
            Assert.Contains("mig_fzg1", stage.DisplayedTcpText);
            Assert.False(stage.IsStaleOverlayVisible);
            Assert.True(pauseBadge.IsVisible);

            // F058 stale/disconnect still dominates over _pauseBox and clears 3D scene
            var stale = snap2 with { Freshness = ConnectionFreshnessState.StaleTelemetry };
            _ = await win.ShellHost.ProcessTelemetryTickAsync(stale, null);
            stage.ApplyLive(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in stale);
            Assert.True(stage.IsStaleOverlayVisible);
            Assert.False(pauseBadge.IsVisible);
            Assert.Equal(0, vp.RenderedNodeCount);

            // Toggle back 3D: ON and resume fresh tick -> triangles render again
            Click(stage.Render3dToggleButton);
            Assert.False(vp.RenderingSuspended);
            Assert.False(win.OperatorView.CompactViewport.RenderingSuspended);
            Assert.Equal("3D: ON", stage.Render3dToggleButton.Content);
            _ = await win.ShellHost.ProcessTelemetryTickAsync(snap, null);
            var (trisOn, _) = vp.RebuildSceneBuffersForTest(1136, 584);
            Assert.NotEmpty(trisOn);
        }
        finally
        {
            win.Close();
            try { Directory.Delete(pkgDir, true); } catch { }
        }
    }

    [AvaloniaFact]
    public async Task CobotFacadeAndShellHost_Debt01Item5_AllThreeF058Paths_AndDofMismatchFailClosed()
    {
        string pkgDir = CreateTemp7StlDir();
        using var vp = new AvaloniaOpenGlViewportAdapter();
        var host = new CobotShellHost(vp);
        var sync = new CobotRobotVisualSyncService(vp, host);
        try
        {
            _ = sync.LoadRobotPackage(pkgDir, "robot_6r_e1.yaml");
            Assert.True(sync.TryAttachWorkpieceToE1("cad:workpiece", CreateSampleWorkpieceMesh(), RigidTransform3d.Identity, new Vec3d(30, 30, 30)));

            // Seed 2 workspace zones via single-pass iterator (Code MAJOR-3: UpsertZoneOverlayNodes must iterate once & filter non-zone nodes)
            var zSb = new Scene3DFrameBuilder();
            zSb.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", new Vec3d(200, 0, 300), Vec3d.Zero, new(-100, -100, -100), new(100, 100, 100)));
            zSb.AddObb(SceneObbParser.BuildWorkspaceZoneObb(2, "INSIDE_STOP", new Vec3d(500, 0, 200), Vec3d.Zero, new(-80, -80, -80), new(80, 80, 80)));
            var zNodes = zSb.BuildDiffSnapshot(1, 100).Nodes.Where(n => Scene3DBufferComposer.IsZoneOverlayNode(n.NodeId)).ToList();
            int passCount = 0;
            IEnumerable<SceneNodeSnapshot> SinglePassWithNoise()
            {
                Assert.Equal(1, ++passCount);
                yield return new SceneNodeSnapshot("non_zone_noise", SceneNodeKind.Obstacle, RigidTransform3d.Identity, new(10, 10, 10), null, "noise");
                foreach (var zn in zNodes) yield return zn;
            }
            vp.UpsertZoneOverlayNodes(SinglePassWithNoise());
            Assert.Equal(1, passCount);
            Assert.Equal(2, vp.SyncedObbCount);

            // AV3D-SDK-U1B-DEBT-01 #5: empty live tick (rev>0, ts>0) preserves 2 zones atomically
            var emptyLive = new ImmutableSceneGraphSnapshot(3, 300, 3, [], [], [], [], [], []);
            vp.SyncSceneGraph(in emptyLive);
            Assert.Equal(2, vp.RenderedNodeCount);
            Assert.Equal(2, vp.SyncedObbCount);

            // RemovedNodeIds removes cached zone
            var removeOne = new ImmutableSceneGraphSnapshot(4, 400, 4, [], [], ["obb:WorkspaceZone:zone_1"], [], [], []);
            vp.SyncSceneGraph(in removeOne);
            Assert.Equal(1, vp.RenderedNodeCount);
            Assert.Equal(1, vp.SyncedObbCount);

            // Spec MAJOR-1 + Code MAJOR-4: Verify ALL 4 F058 paths clear 7-STL robot + E1 cad:workpiece + 2 WorkspaceZones AND reset HasAttachedE1Workpiece == false
            var freshSnap = MakeFreshSnap([0, 0, 0, 0, 0, 0, 0], armDof: 6, seq: 10, ts: 1000);
            var wpMesh = CreateSampleWorkpieceMesh();
            async Task SeedCombinedSceneAsync()
            {
                Assert.True(sync.TryAttachWorkpieceToE1("cad:workpiece", wpMesh, RigidTransform3d.Identity, new Vec3d(30, 30, 30)));
                vp.UpsertZoneOverlayNodes(zNodes);
                _ = await host.ProcessTelemetryTickAsync(freshSnap, null);
                Assert.True(vp.RenderedNodeCount >= 12);
                Assert.Equal(2, vp.SyncedObbCount);
                Assert.True(sync.HasAttachedE1Workpiece);
            }

            // F058 Path 1: NotifyDisconnect
            await SeedCombinedSceneAsync();
            _ = host.NotifyDisconnect(false);
            Assert.Equal(0, vp.RenderedNodeCount); Assert.Equal(0, vp.SyncedObbCount); Assert.False(sync.HasAttachedE1Workpiece);

            // F058 Path 2: NotifyStaleTelemetry
            await SeedCombinedSceneAsync();
            _ = host.NotifyStaleTelemetry(false);
            Assert.Equal(0, vp.RenderedNodeCount); Assert.Equal(0, vp.SyncedObbCount); Assert.False(sync.HasAttachedE1Workpiece);

            // F058 Path 3a: ProcessTelemetryTickAsync(StaleTelemetry, seq=99, ts=99999) -> emits (0, 0)
            await SeedCombinedSceneAsync();
            var staleTick = freshSnap with { MonotonicSeq = 99, TimestampMs = 99999, Freshness = ConnectionFreshnessState.StaleTelemetry };
            var clearedStale = await host.ProcessTelemetryTickAsync(staleTick, null);
            Assert.Equal(0UL, clearedStale.SceneRevision); Assert.Equal(0L, clearedStale.TimestampMs);
            Assert.Equal(0, vp.RenderedNodeCount); Assert.Equal(0, vp.SyncedObbCount); Assert.False(sync.HasAttachedE1Workpiece);

            // F058 Path 3b: ProcessTelemetryTickAsync(Disconnected, seq=100, ts=100000) -> emits (0, 0)
            await SeedCombinedSceneAsync();
            var discTick = freshSnap with { MonotonicSeq = 100, TimestampMs = 100000, Freshness = ConnectionFreshnessState.Disconnected };
            var clearedDisc = await host.ProcessTelemetryTickAsync(discTick, null);
            Assert.Equal(0UL, clearedDisc.SceneRevision); Assert.Equal(0L, clearedDisc.TimestampMs);
            Assert.Equal(0, vp.RenderedNodeCount); Assert.Equal(0, vp.SyncedObbCount); Assert.False(sync.HasAttachedE1Workpiece);

            // Code MAJOR-4: Partial clear with 2 E1 workpieces keeps HasAttachedE1Workpiece true until both cleared
            Assert.True(sync.TryAttachWorkpieceToE1("cad:wp1", wpMesh, RigidTransform3d.Identity, new Vec3d(20, 20, 20), "cad:wp1"));
            Assert.True(sync.TryAttachWorkpieceToE1("cad:wp2", wpMesh, RigidTransform3d.Identity, new Vec3d(20, 20, 20), "cad:wp2"));
            sync.ClearAttachedWorkpiece("cad:wp1");
            Assert.True(sync.HasAttachedE1Workpiece);
            sync.ClearAttachedWorkpiece("cad:wp2");
            Assert.False(sync.HasAttachedE1Workpiece);

            // Code MAJOR-2 + MINOR-3: DOF mismatch, ArmDof mismatch (7R vs 6R+E1), M2-DEBT-02 corrupt tail (0.77 & NaN), |q|>1e6, and SetActiveRobotModel(null) all fail closed
            _ = await host.ProcessTelemetryTickAsync(freshSnap, null);
            Assert.True(vp.HasRobotNodes);
            var badDofSnap = MakeFreshSnap([0, 0, 0, 0, 0, 0], armDof: 6, seq: 11, ts: 1100);
            _ = await host.ProcessTelemetryTickAsync(badDofSnap, null);
            Assert.False(vp.HasRobotNodes);

            _ = await host.ProcessTelemetryTickAsync(freshSnap, null);
            var badArmDofSnap = MakeFreshSnap([0, 0, 0, 0, 0, 0, 0.2], armDof: 7, seq: 12, ts: 1200);
            _ = await host.ProcessTelemetryTickAsync(badArmDofSnap, null);
            Assert.False(vp.HasRobotNodes);

            _ = await host.ProcessTelemetryTickAsync(freshSnap, null);
            var corruptTailVal = (double[])freshSnap.JointPositions!.Q11!.Clone(); corruptTailVal[8] = 0.77;
            _ = await host.ProcessTelemetryTickAsync(freshSnap with { MonotonicSeq = 13, TimestampMs = 1300, JointPositions = freshSnap.JointPositions with { Q11 = corruptTailVal } }, null);
            Assert.False(vp.HasRobotNodes);

            _ = await host.ProcessTelemetryTickAsync(freshSnap, null);
            var corruptTailNan = (double[])freshSnap.JointPositions!.Q11!.Clone(); corruptTailNan[9] = double.NaN;
            _ = await host.ProcessTelemetryTickAsync(freshSnap with { MonotonicSeq = 14, TimestampMs = 1400, JointPositions = freshSnap.JointPositions with { Q11 = corruptTailNan } }, null);
            Assert.False(vp.HasRobotNodes);

            _ = await host.ProcessTelemetryTickAsync(freshSnap, null);
            var hugeQ = MakeFreshSnap([2e6, 0, 0, 0, 0, 0, 0], armDof: 6, seq: 15, ts: 1500);
            _ = await host.ProcessTelemetryTickAsync(hugeQ, null);
            Assert.False(vp.HasRobotNodes);

            _ = await host.ProcessTelemetryTickAsync(freshSnap, null);
            Assert.True(vp.HasRobotNodes);
            host.SetActiveRobotModel(null);
            _ = await host.ProcessTelemetryTickAsync(freshSnap with { MonotonicSeq = 16, TimestampMs = 1600 }, null);
            Assert.False(vp.HasRobotNodes);

            // Code MAJOR-3: PreserveWorkspaceZonesOnRobotTick=false with new zone_3 purges zone_1/zone_2 (0 zombie resurrection) & all-invalid snapshot purges _zoneCache
            vp.UpsertZoneOverlayNodes(zNodes);
            Assert.Equal(2, vp.SyncedObbCount);
            vp.PreserveWorkspaceZonesOnRobotTick = false;
            var z3Node = new SceneNodeSnapshot("obb:WorkspaceZone:zone_3", SceneNodeKind.WorkspaceZone, RigidTransform3d.Identity, new(50, 50, 50), "INSIDE_STOP", "zone_3");
            vp.SyncSceneGraph(new ImmutableSceneGraphSnapshot(20, 2000, 20, [z3Node], [], [], [], [], []));
            Assert.Equal(1, vp.SyncedObbCount);
            vp.PreserveWorkspaceZonesOnRobotTick = true;
            vp.SyncSceneGraph(in emptyLive);
            Assert.Equal(1, vp.SyncedObbCount); // only zone_3; zone_1 & zone_2 NEVER resurrect!

            // All-invalid snapshot (rawNodes > 0, validNodes == 0) purges _zoneCache so emptyLive does NOT resurrect zone_3
            var badRot = new SceneNodeSnapshot("bad_rot", SceneNodeKind.Obstacle, new(new Mat3d(2, 0, 0, 0, 0, 0, 0, 0, 1), Vec3d.Zero), new(10, 10, 10), null, "bad");
            vp.SyncSceneGraph(new ImmutableSceneGraphSnapshot(21, 2100, 21, [badRot], [], [], [], [], []));
            Assert.Equal(0, vp.RenderedNodeCount);
            vp.SyncSceneGraph(in emptyLive);
            Assert.Equal(0, vp.RenderedNodeCount);
            Assert.Equal(0, vp.SyncedObbCount);
        }
        finally
        {
            try { Directory.Delete(pkgDir, true); } catch { }
        }
    }

    [AvaloniaFact]
    public void CobotLaunchOptions_And_VisualSync_CliValidation_Sandbox_And_ModelActivation()
    {
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--robot-yaml", "foo.yaml"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--packages-dir"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--packages-dir", "--robot-yaml", "foo.yaml"]));
        var opt = CobotLaunchOptions.Parse([null!, "--packages-dir", "C:\\robots", "--robot-yaml=yaskawa_ma2010.yaml"]);
        Assert.Equal("C:\\robots", opt.PackagesDir);
        Assert.Equal("yaskawa_ma2010.yaml", opt.RobotYamlPath);

        Assert.Throws<UnauthorizedAccessException>(() => CobotRobotVisualSyncService.DiscoverRobotPackages(@"\\evil-host\share\robots"));
        Assert.Throws<UnauthorizedAccessException>(() => CobotRobotVisualSyncService.DiscoverRobotPackages("bad\0path"));

        string pkgDir = CreateTemp7StlDir();
        var win = new OmniCoreMainWindow();
        try
        {
            Assert.False(App.ApplyLaunchOptionsSafe(win, new CobotLaunchOptions(@"\\evil-host\share", null), out var err));
            Assert.NotEmpty(err);

            // Code MINOR-2: failed ConfigurePackagesDirectory with traversal initialRobotYaml must NOT clobber ActivePackagesDir
            Assert.False(App.ApplyLaunchOptionsSafe(win, new CobotLaunchOptions(pkgDir, "../escape.yaml"), out var escErr));
            Assert.NotEmpty(escErr);
            Assert.Null(win.ViewportStage.RobotVisualSync!.ActivePackagesDir);

            Assert.True(App.ApplyLaunchOptionsSafe(win, new CobotLaunchOptions(pkgDir, "robot_6r_e1.yaml"), out var okErr));
            Assert.Equal("", okErr);
            Assert.Equal("cobot_6r_e1_stl_test", win.Viewport.ActiveRobotModelName);
            Assert.Equal(7, win.ViewportStage.RobotVisualSync!.LoadedRobotLinkMeshCount);

            // TryActivateModelById switches active robot & rejects traversal
            Assert.False(win.ViewportStage.RobotVisualSync.TryActivateModelById("../evil"));
            Assert.True(win.ViewportStage.RobotVisualSync.TryActivateModelById("robot_6r_only"));
            Assert.Equal("cobot_6r_only_test", win.Viewport.ActiveRobotModelName);
            Assert.Equal("cobot_6r_only_test", win.ShellHost.ActiveRobotModel!.Name);
        }
        finally
        {
            win.Close();
            try { Directory.Delete(pkgDir, true); } catch { }
        }
    }

    [AvaloniaFact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_Cobot_ThreeRealRobots_21Stls_0MmFkParity_E1Workpiece_AndGpuToggle()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string realPkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR") ?? "";
        if (string.IsNullOrWhiteSpace(realPkgDir)) realPkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(realPkgDir), $"Real robot packages dir not found: {realPkgDir}");

        string[] realRobots = ["kuka_kr10r1420", "yaskawa_ma2010", "yaskawa_gp110"];
        foreach (var r in realRobots)
            Assert.True(File.Exists(Path.Combine(realPkgDir, $"{r}.yaml")), $"Missing real robot YAML: {r}.yaml in {realPkgDir}");

        // Yield cleanly if sibling Live3ProcessE2E tests run in parallel so LEAKED_PROCESSES == 0 never collides
        await Task.Delay(300);
        string dName = Path.GetFileNameWithoutExtension(daemonExe), pName = Path.GetFileNameWithoutExtension(percExe);
        var waitSw = Stopwatch.StartNew();
        while (waitSw.ElapsedMilliseconds < 35000 &&
               (Process.GetProcessesByName(dName).Length > 0 || Process.GetProcessesByName(pName).Length > 0))
            await Task.Delay(120);

        string cobotExe = Path.Combine(FindRepoRoot(), "src", "RobotHmi.Cobot.App", "bin", "Release", "net8.0", "win-x64", "RobotHmi.Cobot.exe");
        Assert.True(File.Exists(cobotExe), $"Built RobotHmi.Cobot.exe not found: {cobotExe}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"cobot_u3a_real3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"), dataDir = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins");
        Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir); Directory.CreateDirectory(dataDir); Directory.CreateDirectory(pinDir);
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        string ctlReady = Path.Combine(runRoot, "ctl_ready.json"), ctlStop = Path.Combine(runRoot, "ctl.stop");
        Process? percProc = null, daemonProc = null;
        try
        {
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" }) percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to start perception daemon.");
            var percErr = percProc.StandardError.ReadToEndAsync();
            string percEp = WaitReadyJsonField(percReady, percProc, percErr, "rep_endpoint", 8000);

            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", realPkgDir,
                "--initial-model", "kuka_kr10r1420", "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataDir,
                "--session-id", "sess_u3a_cobot", "--operator-id", "op_u3a", "--ready-file", ctlReady, "--stop-file", ctlStop,
                "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500", "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "pub_endpoint", 8000);

            // 1) Real RobotHmi.Cobot.exe --headless-smoke against live daemon
            var appPsi = new ProcessStartInfo(cobotExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (var a in new[] { "--headless-smoke", $"--rep={repEp}", $"--pub={pubEp}" }) appPsi.ArgumentList.Add(a);
            using (var appProc = Process.Start(appPsi) ?? throw new InvalidOperationException("Failed to start RobotHmi.Cobot.exe."))
            {
                var outTask = appProc.StandardOutput.ReadToEndAsync();
                var errTask = appProc.StandardError.ReadToEndAsync();
                Assert.True(appProc.WaitForExit(15000));
                await Task.WhenAll(outTask, errTask);
                Assert.Equal(0, appProc.ExitCode);
                Assert.Contains("[COBOT_HEADLESS_SMOKE_PASS]", outTask.Result);
            }

            // 2) Live Cobot window + all 3 real robots (21 STLs total) + 0.000E+000 mm FK parity + E1 + GPU OFF + F058 sudden kill
            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 2500);
            Assert.True(client.Connect(repEp, pubEp));
            var win = new OmniCoreMainWindow(daemonClient: client);
            try
            {
                win.Show();
                Assert.True(win.SelectMainTab(PolyScopeMainTab.Viewport3D));
                FlushUi();

                int totalStls = 0;
                double maxFkErrMm = 0.0;
                foreach (var robotId in realRobots)
                {
                    var sel = client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = robotId });
                    Assert.True(sel.Ok, $"SELECT_ROBOT_MODEL {robotId} failed: {sel.ErrorCode} {sel.Detail}");
                    _ = win.ViewportStage.RobotVisualSync!.LoadRobotPackage(realPkgDir, $"{robotId}.yaml");
                    Assert.Equal(7, win.ViewportStage.RobotVisualSync.LoadedRobotLinkMeshCount);

                    TelemetrySnapshotV11 snap = default;
                    for (int attempt = 0; attempt < 25; attempt++)
                    {
                        snap = client.PollNow();
                        if (snap.Freshness == ConnectionFreshnessState.ConnectedFresh &&
                            snap.JointPositions is { } jp && jp.ActiveJoints == win.ShellHost.ActiveRobotModel!.Joints.Count)
                            break;
                        await Task.Delay(30);
                    }
                    Assert.Equal(ConnectionFreshnessState.ConnectedFresh, snap.Freshness);
                    _ = await win.ShellHost.ProcessTelemetryTickAsync(snap, null);
                    var (tris, _) = win.Viewport.RebuildSceneBuffersForTest(1136, 584);
                    Assert.True(tris.Length > 0 && tris.Length % 10 == 0);
                    Assert.Equal(7, win.Viewport.RenderedRobotStlLinkCount);
                    Assert.True(win.Viewport.HasBaseMeshRendered);
                    Assert.False(win.Viewport.UsingProceduralRobotGeometry);
                    totalStls += win.Viewport.RenderedRobotStlLinkCount;

                    var tcpWire = snap.JointPositions!.TcpXyzMm!;
                    var tcpFk = win.ShellHost.LastFk!.WorldTcp.P;
                    double fkErr = (tcpFk - new Vec3d(tcpWire[0], tcpWire[1], tcpWire[2])).Length;
                    maxFkErrMm = Math.Max(maxFkErrMm, fkErr);
                    Assert.True(fkErr <= 1e-4, $"FK parity error on {robotId}: {fkErr:E3} mm");

                    if (robotId == "yaskawa_ma2010")
                    {
                        // 6R serial_6r has no positioner -> E1 workpiece attach MUST fail closed (false)
                        Assert.False(win.ViewportStage.RobotVisualSync.TryAttachWorkpieceToE1(
                            "cad:workpiece", CreateSampleWorkpieceMesh(), new RigidTransform3d(Mat3d.Identity, new Vec3d(0, 0, 50)), new Vec3d(40, 40, 40)));
                        // FZ-G1 GPU saver toggle suspends 7-STL triangle rendering and resumes cleanly
                        win.ViewportStage.ToggleRender3d();
                        Assert.Empty(win.Viewport.RebuildSceneBuffersForTest(1136, 584).Triangles);
                        win.ViewportStage.ToggleRender3d();
                        Assert.NotEmpty(win.Viewport.RebuildSceneBuffersForTest(1136, 584).Triangles);
                    }
                }
                Assert.Equal(21, totalStls);

                // Sudden kill controller daemon -> F058 reaction <= 250 ms & clears 3D scene (Code MAJOR-5)
                var killSw = Stopwatch.StartNew();
                daemonProc.Kill(true);
                Assert.True(daemonProc.WaitForExit(3000));
                bool cleared = false;
                while (killSw.ElapsedMilliseconds < 2500)
                {
                    FlushUi();
                    if (win.ShellHost.LastSafetyBanner.State == SafetyBannerState.UnknownDisconnected &&
                        win.ShellHost.LastSafetyBanner.MotionLocked && win.Viewport.RenderedNodeCount == 0) { cleared = true; break; }
                    await Task.Delay(5);
                }
                double f058Ms = killSw.Elapsed.TotalMilliseconds;
                Assert.True(cleared, $"F058 clear did not trigger after daemon kill (elapsed={f058Ms:F1}ms, nodes={win.Viewport.RenderedNodeCount}).");
                Assert.Equal(SafetyBannerState.UnknownDisconnected, win.ShellHost.LastSafetyBanner.State);
                Assert.True(f058Ms <= 250.0, $"F058 sudden-kill reaction exceeded 250 ms: {f058Ms:F2} ms");
                Console.WriteLine($"[AV3D_COBOT_3PROC_E2E_PASS] robots=3 stls={totalStls} max_fk_err_mm={maxFkErrMm:E3} f058_ms={f058Ms:F2}");
            }
            finally { win.Close(); }
        }
        finally
        {
            StopProcessGracefully(daemonProc, ctlStop);
            StopProcessGracefully(percProc, percStop);
            try { Directory.Delete(runRoot, true); } catch { }
        }

        int leaked = Process.GetProcessesByName(dName).Length + Process.GetProcessesByName(pName).Length;
        Assert.Equal(0, leaked);
    }

    private static void StopProcessGracefully(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop", Encoding.ASCII); if (!proc.WaitForExit(3000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
        proc.Dispose();
    }

    private static string WaitReadyJsonField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited {proc.ExitCode}: {(errTask.Wait(1000) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyFile, Encoding.UTF8));
                    if (doc.RootElement.TryGetProperty(field, out var p) && p.ValueKind == JsonValueKind.String && !string.IsNullOrWhiteSpace(p.GetString()))
                        return p.GetString()!;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for '{field}' in {readyFile}.");
    }
}
