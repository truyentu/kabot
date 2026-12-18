using System.Numerics;
using System.Reflection;
using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;
using System.Text;
using System.Text.RegularExpressions;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Avalonia;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Scene3D.Avalonia.Tests;

public sealed class Scene3DAvaloniaCoreTests
{
    private static TriangleMesh3D MakeUnitTriMesh(string name = "tri") =>
        new(name,
            [new(0f, 0f, 0f), new(100f, 0f, 0f), new(0f, 100f, 0f)],
            [Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitZ],
            [0, 1, 2],
            1,
            new Vec3d(0, 0, 0),
            new Vec3d(100, 100, 0));

    private static Dictionary<string, SceneNodeSnapshot> MakeRealRobotNodes(bool includeBase = true, bool includePositioner = false, bool includeWorkpiece = false)
    {
        var nodes = new Dictionary<string, SceneNodeSnapshot>(StringComparer.Ordinal);
        if (includeBase)
            nodes["robot:base"] = new("robot:base", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(120, 120, 100), "mesh:base", "base_link");
        for (int i = 1; i <= 6; i++)
        {
            var tf = new RigidTransform3d(Mat3d.Identity, new Vec3d(i * 100.0, 0.0, 200.0 + i * 80.0));
            nodes[$"robot:joint:j{i}"] = new($"robot:joint:j{i}", SceneNodeKind.RobotLink, tf, new(60, 60, 60), $"mesh:link_{i}", $"link_{i}");
        }
        nodes["robot:flange"] = new("robot:flange", SceneNodeKind.Flange, new RigidTransform3d(Mat3d.Identity, new Vec3d(680, 0, 700)), new(30, 30, 30), null, "flange");
        nodes["robot:tcp"] = new("robot:tcp", SceneNodeKind.Tcp, new RigidTransform3d(Mat3d.Identity, new Vec3d(760, 0, 700)), new(20, 20, 20), null, "tcp");
        if (includePositioner)
            nodes["robot:positioner:e1"] = new("robot:positioner:e1", SceneNodeKind.PositionerLink, new RigidTransform3d(Mat3d.Identity, new Vec3d(900, 0, 100)), new(160, 160, 40), null, "e1");
        if (includeWorkpiece)
            nodes["cad:workpiece"] = new("cad:workpiece", SceneNodeKind.CustomMesh, new RigidTransform3d(Mat3d.Identity, new Vec3d(900, 0, 140)), new(80, 80, 50), "cad:wp", "workpiece");
        return nodes;
    }

    [Fact]
    public void Palette_ResolvesBrandsAndColors_Deterministically()
    {
        Assert.Equal(RobotVisualBrand.Kuka, RobotMaterialPalette.ResolveBrand("KUKA_KR10_R1420"));
        Assert.Equal(RobotVisualBrand.Kuka, RobotMaterialPalette.ResolveBrand("kr6_r900"));
        Assert.Equal(RobotVisualBrand.YaskawaMotoman, RobotMaterialPalette.ResolveBrand("Yaskawa_GP12"));
        Assert.Equal(RobotVisualBrand.YaskawaMotoman, RobotMaterialPalette.ResolveBrand("Motoman_AR1440"));
        Assert.Equal(RobotVisualBrand.Generic, RobotMaterialPalette.ResolveBrand("kr_invalid"));
        Assert.Equal(RobotVisualBrand.Generic, RobotMaterialPalette.ResolveBrand(null));

        var baseNode = new SceneNodeSnapshot("robot:base", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(50, 50, 50), "mesh:base", "base");
        var armNode = new SceneNodeSnapshot("robot:joint:j2", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(50, 50, 50), "mesh:l2", "link_2");
        var wristNode = new SceneNodeSnapshot("robot:joint:j6", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(30, 30, 30), "mesh:l6", "link_6_t");
        var nullIdNode = new SceneNodeSnapshot(null!, SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(30, 30, 30), null, null);
        var tcpNode = new SceneNodeSnapshot("ghost:tcp", SceneNodeKind.Tcp, RigidTransform3d.Identity, new(16, 16, 16));

        var kukaArm = RobotMaterialPalette.ResolveNodeColor(armNode, "KUKA_KR10_R1420", false, false);
        var yaskawaArm = RobotMaterialPalette.ResolveNodeColor(armNode, "Yaskawa_GP12", false, false);
        Assert.True(kukaArm.X > 0.85f && kukaArm.X > kukaArm.Z);
        Assert.True(yaskawaArm.Z > 0.60f && yaskawaArm.Z > yaskawaArm.X);
        Assert.Equal(kukaArm, RobotMaterialPalette.ResolveNodeColor(nullIdNode, "KUKA_KR10_R1420", false, false));

        var kukaBase = RobotMaterialPalette.ResolveNodeColor(baseNode, "KUKA_KR10_R1420", false, false);
        var kukaWrist = RobotMaterialPalette.ResolveNodeColor(wristNode, "KUKA_KR10_R1420", false, false);
        Assert.True(kukaBase.X < 0.25f && kukaWrist.X < 0.30f);

        Assert.Equal(new Vector3(1f, 0.15f, 0.15f), RobotMaterialPalette.ResolveNodeColor(armNode, "KUKA_KR10_R1420", true, true));
        Assert.Equal(new Vector3(1f, 0.85f, 0.10f), RobotMaterialPalette.ResolveNodeColor(armNode, "KUKA_KR10_R1420", true, false));
        Assert.Equal(RobotMaterialPalette.GhostTcpColor, RobotMaterialPalette.ResolveGhostNodeColor(tcpNode));
        Assert.Equal(RobotMaterialPalette.GhostArmColor, RobotMaterialPalette.ResolveGhostNodeColor(armNode));
        Assert.Throws<ArgumentNullException>(() => RobotMaterialPalette.ResolveNodeColor(null!, "kuka", false, false));
        Assert.Throws<ArgumentNullException>(() => RobotMaterialPalette.ResolveGhostNodeColor(null!));
    }

    [Fact]
    public void CameraRig_PresetsOrbitPanZoomOverlayAndSanitization_WorkFailClosed()
    {
        var cam = new Scene3DCameraRig();
        cam.ApplyPreset(Scene3DCameraPreset.TopXY);
        Assert.Equal(Scene3DCameraPreset.TopXY, cam.Preset);
        Assert.True(cam.PitchRad > 1.4f);

        cam.ApplyPreset(Scene3DCameraPreset.FrontXZ);
        Assert.Equal(Scene3DCameraPreset.FrontXZ, cam.Preset);

        cam.ApplyPreset(Scene3DCameraPreset.SideYZ);
        Assert.InRange(cam.YawRad, 1.55f, 1.59f);

        // Invalid enum cast normalizes to Perspective
        cam.ApplyPreset((Scene3DCameraPreset)999);
        Assert.Equal(Scene3DCameraPreset.Perspective, cam.Preset);

        cam.ApplyPreset(Scene3DCameraPreset.Tcp, tcpPosMm: new Vec3d(700, 120, 650));
        Assert.Equal(650f, cam.DistanceMm);
        Assert.Equal(new Vector3(700f, 120f, 650f), cam.TargetMm);

        cam.FitBounds(new Vec3d(-200, -300, 0), new Vec3d(800, 300, 1000));
        Assert.Equal(Scene3DCameraPreset.Fit, cam.Preset);
        Assert.Equal(new Vector3(300f, 0f, 500f), cam.TargetMm);
        Assert.InRange(cam.DistanceMm, Scene3DCameraRig.MinDistanceMm, Scene3DCameraRig.MaxDistanceMm);

        // Valid PanByPixels shifts target finitely; huge finite pan clamps without NaN/zero reset; overflow 1e308 is ignored
        var prePanTarget = cam.TargetMm;
        cam.PanByPixels(60, -40, 800);
        Assert.NotEqual(prePanTarget, cam.TargetMm);
        var postPanTarget = cam.TargetMm;
        cam.PanByPixels(double.MaxValue, 0, 800);
        Assert.Equal(postPanTarget, cam.TargetMm);
        cam.PanByPixels(1e300, 0, 800);
        Assert.Equal(postPanTarget.Z, cam.TargetMm.Z);
        Assert.InRange(cam.TargetMm.X, -1e5f, 1e5f);
        Assert.InRange(cam.TargetMm.Y, -1e5f, 1e5f);
        cam.TargetMm = postPanTarget;

        float beforeYaw = cam.YawRad, beforeDist = cam.DistanceMm;
        cam.OrbitByPixels(50, -30);
        Assert.NotEqual(beforeYaw, cam.YawRad);
        cam.OrbitByRadians(0.25f, 10.0f);
        Assert.Equal(Scene3DCameraRig.MaxPitchRad, cam.PitchRad);

        cam.ZoomByWheel(2.0);
        Assert.True(cam.DistanceMm < beforeDist);
        float midDist = cam.DistanceMm;
        cam.ZoomByFactor(0.5f);
        Assert.True(cam.DistanceMm < midDist);

        // Fail-closed on NaN/Inf/non-positive/huge inputs
        float safeYaw = cam.YawRad, safePitch = cam.PitchRad, safeDist = cam.DistanceMm;
        Vector3 safeTarget = cam.TargetMm;
        cam.OrbitByPixels(double.NaN, 10);
        cam.OrbitByPixels(1e300, 0);
        cam.OrbitByRadians(float.PositiveInfinity, 0.1f);
        cam.OrbitByRadians(float.MaxValue, 0f);
        cam.PanByPixels(double.NaN, 10, 600);
        cam.ZoomByWheel(double.NaN);
        cam.ZoomByFactor(-1.0f);
        cam.ZoomByFactor(float.NaN);
        Assert.Equal(safeYaw, cam.YawRad);
        Assert.Equal(safePitch, cam.PitchRad);
        Assert.Equal(safeDist, cam.DistanceMm);
        Assert.Equal(safeTarget, cam.TargetMm);

        // Self-recovery when properties are corrupted with NaN
        cam.YawRad = float.NaN; cam.PitchRad = float.NaN; cam.DistanceMm = float.NaN; cam.TargetMm = new(float.NaN, 0, 0);
        var recoveredEye = cam.GetEyePosition();
        Assert.True(float.IsFinite(recoveredEye.X + recoveredEye.Y + recoveredEye.Z));

        cam.ResetDefault();
        Assert.Equal(Scene3DCameraRig.DefaultYawRad, cam.YawRad);
        Assert.Equal(Scene3DCameraRig.DefaultDistanceMm, cam.DistanceMm);

        var (right, up, fwd, vp) = cam.GetOverlayCameraState(1280, 800);
        Assert.InRange(right.Length(), 0.999f, 1.001f);
        Assert.InRange(up.Length(), 0.999f, 1.001f);
        Assert.InRange(fwd.Length(), 0.999f, 1.001f);
        Assert.True(MathF.Abs(Vector3.Dot(right, up)) < 1e-4f);
        Assert.True(MathF.Abs(Vector3.Dot(right, fwd)) < 1e-4f);

        // ProjectToScreen -> BuildWorldPickRay round-trip & behind-camera rejection
        var worldPt = new Vec3d(200, 0, 400);
        Assert.True(cam.ProjectToScreen(worldPt, vp, 1280, 800, out var pt));
        Assert.InRange(pt.X, 0, 1280);
        Assert.InRange(pt.Y, 0, 800);
        var (orig, dir) = cam.BuildWorldPickRay(pt.X, pt.Y, 1280, 800);
        Assert.True(orig.IsFinite && dir.IsFinite);
        Assert.InRange(dir.Length, 0.999, 1.001);
        double rayToPtDist = Vec3d.Cross(worldPt - orig, dir).Length;
        Assert.True(rayToPtDist < 1e-2, $"Pick ray missed projected target by {rayToPtDist} mm");

        var eye = cam.GetEyePosition();
        var behindPt = new Vec3d(eye.X - fwd.X * 500, eye.Y - fwd.Y * 500, eye.Z - fwd.Z * 500);
        Assert.False(cam.ProjectToScreen(behindPt, vp, 1280, 800, out _));
    }

    [Fact]
    public void ProceduralMeshBuilder_ShadingNormalsRotationAndNanGuards_AreCorrect()
    {
        Assert.Equal(10, Scene3DProceduralMeshBuilder.VertexFloatStride);
        Assert.Equal(new Vector3(0.4f, 0.5f, 0.6f), Scene3DProceduralMeshBuilder.EvaluateBlinnPhongShade(Vector3.Zero, new Vector3(0.4f, 0.5f, 0.6f)));

        var lit = Scene3DProceduralMeshBuilder.EvaluateBlinnPhongShade(Vector3.UnitZ, new Vector3(0.9f, 0.4f, 0.1f));
        Assert.InRange(lit.X, 0f, 1f); Assert.InRange(lit.Y, 0f, 1f); Assert.InRange(lit.Z, 0f, 1f);
        Assert.True(lit.X > lit.Z);

        var slow = Scene3DProceduralMeshBuilder.EvaluateSpeedHeatmapColor(5.0);
        var fast = Scene3DProceduralMeshBuilder.EvaluateSpeedHeatmapColor(150.0);
        var nanCol = Scene3DProceduralMeshBuilder.EvaluateSpeedHeatmapColor(double.NaN);
        Assert.True(slow.Z > slow.X && fast.X > fast.Z && float.IsFinite(nanCol.X + nanCol.Y + nanCol.Z));

        var vp = new Scene3DCameraRig().ComputeViewProj(800, 600);
        var tris = new List<float>();
        var lines = new List<float>();
        Scene3DProceduralMeshBuilder.AppendFloorGridAndWorldTriad(lines, vp, true, true);
        Assert.True(lines.Count > 0 && lines.Count % 10 == 0);

        // Verify rotated world normal & +Infinity vertex normal fallback to face normal
        var rotY90 = new RigidTransform3d(Mat3d.FromRpy(new Vec3d(0, Math.PI / 2.0, 0)), Vec3d.Zero);
        var infNormMesh = new TriangleMesh3D("rot",
            [Vector3.Zero, new(100, 0, 0), new(0, 100, 0)],
            [new(float.PositiveInfinity, 0, 0), Vector3.UnitZ, Vector3.UnitZ],
            [0, 1, 2, 0, 1, 99], 2, Vec3d.Zero, new(100, 100, 0));
        Scene3DProceduralMeshBuilder.AppendLitTriangleMesh(tris, infNormMesh, rotY90, vp, Vector3.One);
        Assert.Equal(3 * 10, tris.Count);
        // Local +Z rotated +90 deg around Y becomes world +X (1, 0, 0)
        Assert.InRange(tris[4], 0.999f, 1.001f);
        Assert.InRange(MathF.Abs(tris[5]), 0f, 1e-4f);
        Assert.InRange(MathF.Abs(tris[6]), 0f, 1e-4f);

        // Direct NaN / non-orthonormal guards emit zero vertices
        int preLines = lines.Count, preTris = tris.Count;
        var nanExtNode = new SceneNodeSnapshot("nan", SceneNodeKind.WorkspaceZone, RigidTransform3d.Identity, new(double.NaN, 10, 10));
        var badRotNode = new SceneNodeSnapshot("bad", SceneNodeKind.PositionerLink, new RigidTransform3d(new Mat3d(0, 0, 0, 0, 0, 0, 0, 0, 0), Vec3d.Zero), new(10, 10, 10));
        Scene3DProceduralMeshBuilder.AppendBoxWireframe(lines, nanExtNode, vp, Vector3.One);
        Scene3DProceduralMeshBuilder.AppendProceduralPositioner(tris, lines, badRotNode, false, vp);
        Scene3DProceduralMeshBuilder.AppendLitTriangleMesh(tris, infNormMesh, badRotNode.WorldTransform, vp, Vector3.One);
        Assert.Equal(preLines, lines.Count);
        Assert.Equal(preTris, tris.Count);

        var ghostTris = new List<float>();
        Scene3DProceduralMeshBuilder.AppendProceduralRobotArm(ghostTris, [Vec3d.Zero, new(0, 0, 300), new(400, 0, 500), new(500, 0, 500)], true, true, false, vp, isGhost: true);
        Assert.True(ghostTris.Count > 0 && ghostTris.Count % 30 == 0);
    }

    [Fact]
    public void BufferComposer_RealRobot7StlVsFallback_AndTwoWayCadLinkIsolation()
    {
        var vp = new Scene3DCameraRig().ComputeViewProj(1280, 800);
        var nodes = MakeRealRobotNodes(includeBase: true, includePositioner: true, includeWorkpiece: true);
        var tri = MakeUnitTriMesh();
        var linkMeshes = new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal) { ["mesh:base"] = tri };
        for (int i = 1; i <= 6; i++) linkMeshes[$"mesh:link_{i}"] = tri;
        var cadMeshes = new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal) { ["cad:wp"] = tri };

        Assert.Equal(Scene3DLayerVisibility.Default, new Scene3DLayerVisibility());
        Assert.True(new Scene3DLayerVisibility().ShowRobot);
        Assert.False(new Scene3DLayerVisibility().ShowGhost);

        var inputFull = new Scene3DComposeInput(
            nodes, new Dictionary<string, WeldSeamTrail3D>(), new Dictionary<string, double[]>(),
            cadMeshes, linkMeshes, new HashSet<string>(), null, null, "KUKA_KR10_R1420",
            new Scene3DLayerVisibility(), Scene3DTrailColorMode.ProcessState);
        var full = Scene3DBufferComposer.Compose(in inputFull, vp);
        Assert.Equal(7, full.Metrics.RenderedRobotStlLinkCount);
        Assert.True(full.Metrics.HasBaseMeshRendered);
        Assert.False(full.Metrics.UsingProceduralRobotGeometry);

        // Two-way isolation: CAD never hijacks RobotLink, Link never hijacks CustomMesh, CAD never hijacks WorkspaceZone
        Assert.False(Scene3DBufferComposer.TryGetMeshForNode(nodes["robot:base"], new Dictionary<string, TriangleMesh3D> { ["mesh:base"] = tri }, new Dictionary<string, TriangleMesh3D>(), out _));
        Assert.False(Scene3DBufferComposer.TryGetMeshForNode(nodes["cad:workpiece"], new Dictionary<string, TriangleMesh3D>(), new Dictionary<string, TriangleMesh3D> { ["cad:wp"] = tri }, out _));
        var zoneWithKey = new SceneNodeSnapshot("obb:WorkspaceZone:1", SceneNodeKind.WorkspaceZone, RigidTransform3d.Identity, new(50, 50, 50), "cad:wp");
        Assert.False(Scene3DBufferComposer.TryGetMeshForNode(zoneWithKey, cadMeshes, linkMeshes, out _));

        var fallback = Scene3DBufferComposer.Compose(inputFull with { CadMeshesByKey = new Dictionary<string, TriangleMesh3D> { ["mesh:base"] = tri }, LinkMeshesByKey = new Dictionary<string, TriangleMesh3D>() }, vp);
        Assert.Equal(0, fallback.Metrics.RenderedRobotStlLinkCount);
        Assert.False(fallback.Metrics.HasBaseMeshRendered);
        Assert.True(fallback.Metrics.UsingProceduralRobotGeometry);
    }

    [Fact]
    public void BufferComposer_GhostFkTopologyPositionerTrackAndUrdfNames_PreserveExactOrder()
    {
        // 9-DOF Track + Yaskawa non-digit-suffix arm joints + E1/E2 Positioners
        var pTrack = new Vec3d(100, 0, 0);
        var pJ1 = new Vec3d(100, 0, 200);
        var pJ2 = new Vec3d(250, 0, 500);
        var pJ3 = new Vec3d(450, 0, 600);
        var pE1 = new Vec3d(1200, 500, 100);
        var pE2 = new Vec3d(1200, 500, 200);
        var pFlange = new Vec3d(520, 0, 600);
        var pTcp = new Vec3d(600, 0, 600);

        var fk9 = new FkResult3D(
            new RigidTransform3d(Mat3d.Identity, pFlange),
            new RigidTransform3d(Mat3d.Identity, pTcp),
            RigidTransform3d.Identity, RigidTransform3d.Identity, Vec3d.Zero, Vec3d.Zero,
            [
                new("e1_track", ExternalAxisRole.Track, new RigidTransform3d(Mat3d.Identity, pTrack)),
                new("joint_1_s", ExternalAxisRole.Arm, new RigidTransform3d(Mat3d.Identity, pJ1)),
                new("elbow_joint", ExternalAxisRole.Arm, new RigidTransform3d(Mat3d.Identity, pJ2)),
                new("shoulder_pan_joint", ExternalAxisRole.Arm, new RigidTransform3d(Mat3d.Identity, pJ3)),
                new("e1", ExternalAxisRole.Positioner, new RigidTransform3d(Mat3d.Identity, pE1)),
                new("e2", ExternalAxisRole.Positioner, new RigidTransform3d(Mat3d.Identity, pE2))
            ]);

        var ghosts = Scene3DBufferComposer.BuildGhostNodesFromFk(fk9);
        Assert.Equal(8, ghosts.Count);
        Assert.Equal(SceneNodeKind.RobotLink, ghosts[0].Kind);
        Assert.Equal(SceneNodeKind.PositionerLink, ghosts[4].Kind);
        Assert.Equal(SceneNodeKind.PositionerLink, ghosts[5].Kind);

        var chain = Scene3DBufferComposer.CollectGhostArmChain(ghosts);
        // Exact topological order: Origin -> e1_track -> joint_1_s -> elbow_joint -> shoulder_pan_joint -> flange -> tcp (NO e1/e2 positioner zigzag!)
        Assert.Equal([Vec3d.Zero, pTrack, pJ1, pJ2, pJ3, pFlange, pTcp], chain);

        // Close AV3D-SDK-U1A-DEBT-01 #1: verify Compose with valid GhostNodes & ShowZones vs ShowCollision isolation
        var vp = new Scene3DCameraRig().ComputeViewProj(800, 600);
        var ghostComposeInput = new Scene3DComposeInput(
            new Dictionary<string, SceneNodeSnapshot>(), new Dictionary<string, WeldSeamTrail3D>(),
            new Dictionary<string, double[]>(), new Dictionary<string, TriangleMesh3D>(), new Dictionary<string, TriangleMesh3D>(),
            new HashSet<string>(), ghosts, null, "Yaskawa_GP12",
            new Scene3DLayerVisibility(ShowRobot: false, ShowFloorGrid: false, ShowFrames: false, ShowGhost: true),
            Scene3DTrailColorMode.Off);
        var ghostBuf = Scene3DBufferComposer.Compose(in ghostComposeInput, vp);
        Assert.Equal(8, ghostBuf.Metrics.RenderedGhostNodeCount);
        Assert.True(ghostBuf.Triangles.Length > 0 && ghostBuf.Triangles.Length % 30 == 0);
        Assert.True(ghostBuf.Lines.Length > 0 && ghostBuf.Lines.Length % 20 == 0);

        var zoneOnly = new SceneNodeSnapshot("obb:WorkspaceZone:1", SceneNodeKind.WorkspaceZone, RigidTransform3d.Identity, new(50, 50, 50));
        var obstacleOnly = new SceneNodeSnapshot("obb:Obstacle:1", SceneNodeKind.Obstacle, RigidTransform3d.Identity, new(50, 50, 50));
        Assert.True(Scene3DBufferComposer.IsNodeVisible(zoneOnly, new Scene3DLayerVisibility(ShowZones: true, ShowCollision: false)));
        Assert.False(Scene3DBufferComposer.IsNodeVisible(obstacleOnly, new Scene3DLayerVisibility(ShowZones: true, ShowCollision: false)));
        Assert.False(Scene3DBufferComposer.IsNodeVisible(zoneOnly, new Scene3DLayerVisibility(ShowZones: false, ShowCollision: true)));
        Assert.True(Scene3DBufferComposer.IsNodeVisible(obstacleOnly, new Scene3DLayerVisibility(ShowZones: false, ShowCollision: true)));
    }

    [Fact]
    public void BufferComposer_RaycastInsideObbRotatedAndNonUnitDir_AndBoundsRotation_AreExact()
    {
        // 1. Inside-OBB exit normal (+X face, NOT -Y entry face!)
        var box = new SceneNodeSnapshot("obb:WorkspaceZone:1", SceneNodeKind.WorkspaceZone, RigidTransform3d.Identity, new(100, 100, 100));
        Assert.True(Scene3DBufferComposer.TryIntersectNode(box, new Vec3d(80, 0, 0), new Vec3d(0.6, 0.8, 0), out double distIn, out var ptIn, out var nrmIn));
        Assert.InRange(distIn, 33.33, 33.34);
        Assert.True(ptIn.ApproxEquals(new Vec3d(100, 26.6666667, 0), 1e-4));
        Assert.True(nrmIn.ApproxEquals(new Vec3d(1, 0, 0), 1e-6), $"Expected outward +X normal, got {nrmIn}");

        // 2. Non-unit rayDir (0,0,-2) must still return physical distanceMm = 300.0 (not 150.0!)
        var zone = new SceneNodeSnapshot("obb:WorkspaceZone:2", SceneNodeKind.WorkspaceZone, new RigidTransform3d(Mat3d.Identity, new Vec3d(200, 0, 200)), new(100, 100, 100));
        Assert.True(Scene3DBufferComposer.TryIntersectNode(zone, new Vec3d(200, 0, 600), new Vec3d(0, 0, -2), out double distScaled, out var ptScaled, out var nrmScaled));
        Assert.InRange(distScaled, 299.99, 300.01);
        Assert.True(ptScaled.ApproxEquals(new Vec3d(200, 0, 300), 1e-6));
        Assert.True(nrmScaled.ApproxEquals(new Vec3d(0, 0, 1), 1e-6));

        // 3. Rotated OBB (90 deg around Z: local long X=200 becomes world Y=200)
        var rotBox = new SceneNodeSnapshot("obb:Obstacle:rot", SceneNodeKind.Obstacle, new RigidTransform3d(Mat3d.FromRpy(new Vec3d(0, 0, Math.PI / 2.0)), Vec3d.Zero), new(200, 20, 20));
        Assert.True(Scene3DBufferComposer.TryIntersectNode(rotBox, new Vec3d(0, 500, 0), new Vec3d(0, -1, 0), out double rotDist, out var rotPt, out var rotNrm));
        Assert.InRange(rotDist, 299.99, 300.01);
        Assert.True(rotPt.ApproxEquals(new Vec3d(0, 200, 0), 1e-5));
        Assert.True(rotNrm.ApproxEquals(new Vec3d(0, 1, 0), 1e-5));

        // ComputeSceneBounds accounts for OBB rotation (Y extents reach +/-200, X stays +/-20)
        var bInput = new Scene3DComposeInput(
            new Dictionary<string, SceneNodeSnapshot> { [rotBox.NodeId] = rotBox },
            new Dictionary<string, WeldSeamTrail3D>(), new Dictionary<string, double[]>(),
            new Dictionary<string, TriangleMesh3D>(), new Dictionary<string, TriangleMesh3D>(),
            new HashSet<string>(), null, null, null, new Scene3DLayerVisibility(), Scene3DTrailColorMode.Off);
        var (bMin, bMax) = Scene3DBufferComposer.ComputeSceneBounds(in bInput);
        Assert.True(bMin.HasValue && bMax.HasValue);
        Assert.InRange(bMax.Value.Y, 199.9, 200.1);
        Assert.InRange(bMax.Value.X, 19.9, 20.1);

        // Zero / NaN ray / zero-rotation node fail closed
        Assert.False(Scene3DBufferComposer.TryIntersectNode(zone, new Vec3d(200, 0, 600), Vec3d.Zero, out _, out _, out _));
        Assert.False(Scene3DBufferComposer.TryIntersectNode(zone, new Vec3d(double.NaN, 0, 0), new Vec3d(0, 0, -1), out _, out _, out _));
        var zeroRotNode = new SceneNodeSnapshot("bad", SceneNodeKind.Obstacle, new RigidTransform3d(new Mat3d(0, 0, 0, 0, 0, 0, 0, 0, 0), Vec3d.Zero), new(50, 50, 50));
        Assert.False(Scene3DBufferComposer.TryIntersectNode(zeroRotNode, new Vec3d(0, 0, 500), new Vec3d(0, 0, -1), out _, out _, out _));
    }

    [Fact]
    public void BufferComposer_NullSafetyCorruptRobotNodesLayersAndTrails_WorkFailClosed()
    {
        Assert.True(Scene3DBufferComposer.IsZoneOverlayNode("obb:WorkspaceZone:1"));
        Assert.False(Scene3DBufferComposer.IsZoneOverlayNode("robot:base"));
        Assert.False(Scene3DBufferComposer.IsZoneOverlayNode(null));

        var badRot = new SceneNodeSnapshot("robot:joint:j1", SceneNodeKind.RobotLink, new RigidTransform3d(new Mat3d(2, 0, 0, 0, 1, 0, 0, 0, 1), Vec3d.Zero), new(50, 50, 50));
        var hugeExt = new SceneNodeSnapshot("n_huge", SceneNodeKind.WorkspaceZone, RigidTransform3d.Identity, new(2e6, 50, 50));
        var negExt = new SceneNodeSnapshot("n_neg", SceneNodeKind.WorkspaceZone, RigidTransform3d.Identity, new(-1, 50, 50));
        var farPos = new SceneNodeSnapshot("n_far", SceneNodeKind.WorkspaceZone, new RigidTransform3d(Mat3d.Identity, new Vec3d(2e6, 0, 0)), new(50, 50, 50));
        Assert.False(Scene3DBufferComposer.IsValidFiniteNode(badRot));
        Assert.False(Scene3DBufferComposer.IsValidFiniteNode(hugeExt));
        Assert.False(Scene3DBufferComposer.IsValidFiniteNode(negExt));
        Assert.False(Scene3DBufferComposer.IsValidFiniteNode(farPos));

        // Corrupt RobotLink + invalid robot:tcp + null values in dictionaries must NOT leak into chain or throw NRE
        var corruptNodes = new Dictionary<string, SceneNodeSnapshot>(StringComparer.Ordinal)
        {
            ["nullNode"] = null!,
            ["robot:joint:j1"] = badRot,
            ["robot:tcp"] = new("robot:tcp", SceneNodeKind.Tcp, new RigidTransform3d(Mat3d.Identity, new Vec3d(double.NaN, 0, 0)), new(10, 10, 10))
        };
        Assert.Empty(Scene3DBufferComposer.CollectRobotArmChain(corruptNodes));

        var vp = new Scene3DCameraRig().ComputeViewProj(800, 600);
        var corruptInput = new Scene3DComposeInput(
            corruptNodes,
            new Dictionary<string, WeldSeamTrail3D> { ["nullSeam"] = null! },
            new Dictionary<string, double[]>(),
            new Dictionary<string, TriangleMesh3D> { ["k"] = null! },
            new Dictionary<string, TriangleMesh3D> { ["k"] = null! },
            new HashSet<string>(),
            [null!], null, null,
            new Scene3DLayerVisibility(ShowFloorGrid: false, ShowFrames: false, ShowGhost: true),
            Scene3DTrailColorMode.ProcessState);
        var corruptRes = Scene3DBufferComposer.Compose(in corruptInput, vp);
        Assert.Empty(corruptRes.Triangles);
        Assert.Empty(corruptRes.Lines);
        Assert.False(corruptRes.Metrics.UsingProceduralRobotGeometry);

        // Default struct + explicit chain order + trail modes + span mapping
        var emptyInput = default(Scene3DComposeInput);
        Assert.Empty(Scene3DBufferComposer.Compose(in emptyInput, vp).Triangles);
        Assert.Equal((null, null), Scene3DBufferComposer.ComputeSceneBounds(in emptyInput));

        var realNodes = MakeRealRobotNodes(includeBase: true);
        var orderedChain = Scene3DBufferComposer.CollectRobotArmChain(realNodes, ["robot:joint:j6", "robot:joint:j1"]);
        Assert.Equal(5, orderedChain.Count);
        Assert.Equal(realNodes["robot:joint:j6"].WorldTransform.P, orderedChain[1]);
        Assert.Equal(realNodes["robot:joint:j1"].WorldTransform.P, orderedChain[2]);

        var seams = new Dictionary<string, WeldSeamTrail3D>(StringComparer.Ordinal)
        {
            ["seam:s1"] = new("s1", "base", [new(0, 0, 100), new(100, 0, 100)], false, "dry_run"),
            ["seam:s2"] = new("s2", "base", [new(0, 0, 200), new(100, 0, 200)], false, "completed")
        };
        var seamInput = new Scene3DComposeInput(
            new Dictionary<string, SceneNodeSnapshot>(), seams, new Dictionary<string, double[]> { ["s1"] = [10, 140] },
            new Dictionary<string, TriangleMesh3D>(), new Dictionary<string, TriangleMesh3D>(),
            new HashSet<string>(), null, null, null,
            new Scene3DLayerVisibility(ShowFloorGrid: false, ShowFrames: false),
            Scene3DTrailColorMode.ProcessState);
        var procRes = Scene3DBufferComposer.Compose(in seamInput, vp);
        var mutedRes = Scene3DBufferComposer.Compose(seamInput with { TrailColorMode = Scene3DTrailColorMode.MutedPath }, vp);
        var speedRes = Scene3DBufferComposer.Compose(seamInput with { TrailColorMode = Scene3DTrailColorMode.SpeedHeatmap }, vp);
        var offRes = Scene3DBufferComposer.Compose(seamInput with { TrailColorMode = Scene3DTrailColorMode.Off }, vp);
        Assert.Equal(4 * 10, procRes.Lines.Length);
        Assert.NotEqual(procRes.Lines[7], mutedRes.Lines[7]);
        Assert.Equal(4 * 10, speedRes.Lines.Length);
        Assert.Empty(offRes.Lines);

        var seamNode = new SceneNodeSnapshot("seam:s1", SceneNodeKind.WeldSeam, RigidTransform3d.Identity, new(10, 10, 10));
        var span = Scene3DBufferComposer.BuildSpanForNode(seamNode, seams);
        Assert.NotNull(span);
        Assert.Equal("dry_run", span.Value.NodeId);
        Assert.Equal(SourceSpanDto.FlagInsideSeam, span.Value.Flags);
        Assert.Equal(ScenePickKind.WeldSeam, Scene3DBufferComposer.MapPickKind(SceneNodeKind.WeldSeam));
        Assert.Equal(ScenePickKind.Obstacle, Scene3DBufferComposer.MapPickKind(SceneNodeKind.WorkspaceZone));
    }

    [Fact]
    public void CompiledAssembly_PeMetadata_HasZeroWpfNetMqDesktopUnsafePInvokeOrHostPathLeak()
    {
        string dllPath = typeof(Scene3DBufferComposer).Assembly.Location;
        Assert.True(File.Exists(dllPath));
        byte[] bytes = File.ReadAllBytes(dllPath);

        var winPathRx = new Regex(@"(?<![A-Za-z0-9_])[A-Za-z]:[\\/][^\x00-\x1F""<>|]{2,}", RegexOptions.CultureInvariant);
        var unixPathRx = new Regex(@"(?<![A-Za-z0-9_])/(Users|home)/[^\x00-\x1F""<>|]{2,}", RegexOptions.CultureInvariant);
        string[] views =
        [
            Encoding.ASCII.GetString(bytes),
            Encoding.Unicode.GetString(bytes),
            bytes.Length > 1 ? Encoding.Unicode.GetString(bytes, 1, bytes.Length - 1) : ""
        ];
        foreach (string v in views)
        {
            foreach (string leak in new[] { "DEV_CONTEXT_PROJECTs", "generic_robot_control", @"C:\Users\", @"E:\DEV_", "hmi-u1a-wt" })
                Assert.DoesNotContain(leak, v, StringComparison.OrdinalIgnoreCase);
            Assert.False(winPathRx.IsMatch(v), "Absolute Windows path pattern detected in RobotHmi.Scene3D.Avalonia.dll");
            Assert.False(unixPathRx.IsMatch(v), "Absolute Unix home/Users path pattern detected in RobotHmi.Scene3D.Avalonia.dll");
        }

        string[] forbiddenRefs = ["PresentationFramework", "PresentationCore", "WindowsBase", "System.Windows.Forms", "NetMQ", "RobotHmi.MockServer", "Avalonia.Desktop", "Avalonia.Win32", "Avalonia.X11", "Avalonia.Native", "Avalonia.FreeDesktop"];
        string[] forbiddenAttrs = ["DllImportAttribute", "LibraryImportAttribute", "UnverifiableCodeAttribute", "UnmanagedCallersOnlyAttribute", "NativeLibrary"];

        using var ms = new MemoryStream(bytes, writable: false);
        using var pe = new PEReader(ms);
        MetadataReader mr = pe.GetMetadataReader();
        foreach (var mh in mr.MethodDefinitions)
        {
            var md = mr.GetMethodDefinition(mh);
            Assert.Equal(0, (int)(md.Attributes & MethodAttributes.PinvokeImpl));
            Assert.Equal(0, (int)(md.ImplAttributes & MethodImplAttributes.InternalCall));
            Assert.Equal(0, (int)(md.ImplAttributes & MethodImplAttributes.Unmanaged));
        }
        foreach (var trh in mr.TypeReferences)
        {
            string tn = mr.GetString(mr.GetTypeReference(trh).Name);
            Assert.DoesNotContain(tn, forbiddenAttrs);
        }
        foreach (var arh in mr.AssemblyReferences)
        {
            string an = mr.GetString(mr.GetAssemblyReference(arh).Name);
            foreach (string forb in forbiddenRefs)
                Assert.False(an.StartsWith(forb, StringComparison.OrdinalIgnoreCase), $"Forbidden assembly reference '{an}' in RobotHmi.Scene3D.Avalonia.dll");
        }
    }
}
