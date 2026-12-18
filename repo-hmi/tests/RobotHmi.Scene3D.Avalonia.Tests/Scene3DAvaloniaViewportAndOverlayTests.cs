using System.Numerics;
using Avalonia;
using Avalonia.Headless.XUnit;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Scene3D.Avalonia.Tests;

public sealed class Scene3DAvaloniaViewportAndOverlayTests
{
    private static TriangleMesh3D MakeTriMesh(string name = "tri") =>
        new(name,
            [new(0f, 0f, 0f), new(120f, 0f, 0f), new(0f, 120f, 0f)],
            [Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitZ],
            [0, 1, 2], 1, Vec3d.Zero, new(120, 120, 0));

    private static ImmutableSceneGraphSnapshot MakeRobotSnapshot(ulong seq = 1, ulong rev = 1, bool includeZone = false)
    {
        var nodes = new List<SceneNodeSnapshot>
        {
            new("robot:base", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(100, 100, 80), "mesh:base", "base_link")
        };
        for (int i = 1; i <= 6; i++)
            nodes.Add(new($"robot:joint:j{i}", SceneNodeKind.RobotLink, new RigidTransform3d(Mat3d.Identity, new Vec3d(i * 90, 0, 200 + i * 70)), new(50, 50, 50), $"mesh:l{i}", $"link_{i}"));
        nodes.Add(new("robot:flange", SceneNodeKind.Flange, new RigidTransform3d(Mat3d.Identity, new Vec3d(600, 0, 650)), new(25, 25, 25), null, "flange"));
        nodes.Add(new("robot:tcp", SceneNodeKind.Tcp, new RigidTransform3d(Mat3d.Identity, new Vec3d(680, 0, 650)), new(20, 20, 20), null, "tcp"));
        nodes.Add(new("cad:workpiece", SceneNodeKind.CustomMesh, new RigidTransform3d(Mat3d.Identity, new Vec3d(700, 0, 100)), new(80, 80, 50), "cad:wp", "workpiece"));
        var obbs = new List<SceneObb3D>();
        if (includeZone)
        {
            nodes.Add(new("obb:WorkspaceZone:1", SceneNodeKind.WorkspaceZone, new RigidTransform3d(Mat3d.Identity, new Vec3d(200, 0, 200)), new(120, 120, 120), "VIOLATION", "zone_1"));
            obbs.Add(new("1", "WorkspaceZone", "INSIDE_STOP", new Vec3d(200, 0, 200), new Vec3d(120, 120, 120), Mat3d.Identity, true));
        }
        var seams = new List<WeldSeamTrail3D>
        {
            new("seam_1", "base", [new(500, 0, 120), new(650, 0, 120)], true, "node_seam_1"),
            new("live_tcp_trail", "base", [new(400, 0, 120), new(450, 0, 120)], false, "dry_run")
        };
        return new ImmutableSceneGraphSnapshot(seq, 1000L + (long)seq, rev, nodes, [], [], obbs, seams, []);
    }

    [AvaloniaFact]
    public void Viewport_RealRobot7StlFallbackAndRenderingSuspendedOff_WorkDeterministically()
    {
        using var vp = new AvaloniaScene3DViewportControl();
        var snap = MakeRobotSnapshot();
        var tri = MakeTriMesh();
        var links = new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal) { ["mesh:base"] = tri };
        for (int i = 1; i <= 6; i++) links[$"mesh:l{i}"] = tri;

        vp.SetRobotVisualProfile("KUKA_KR10_R1420");
        vp.RegisterCadMesh("cad:wp", tri);
        vp.SetRobotLinkMeshes(links);
        vp.SyncSceneGraph(in snap);

        var (tris, lines) = vp.RebuildSceneBuffersForTest(1280, 800);
        Assert.Equal(7, vp.RenderedRobotStlLinkCount);
        Assert.True(vp.HasBaseMeshRendered);
        Assert.False(vp.UsingProceduralRobotGeometry);
        Assert.True(tris.Length > 0 && lines.Length > 0);
        Assert.Equal(8, vp.RegisteredMeshCount);

        // GPU OFF suspend mode for FZ-G1 skips buffer rebuild and picking while preserving live state
        int viewChangedCount = 0;
        vp.ViewChanged += (_, _) => viewChangedCount++;
        vp.RenderingSuspended = true;
        Assert.True(vp.RenderingSuspended);
        Assert.Equal(1, viewChangedCount);
        var (suspTris, suspLines) = vp.RebuildSceneBuffersForTest(1280, 800);
        Assert.Empty(suspTris);
        Assert.Empty(suspLines);
        Assert.Null(vp.PickAtScreenPoint(640, 400, 1280, 800));

        // Updates received while suspended are applied immediately on resume
        var snap2 = MakeRobotSnapshot(seq: 2, rev: 2);
        vp.SyncSceneGraph(in snap2);
        Assert.Equal(2UL, vp.LastFrameSequence);

        vp.RenderingSuspended = false;
        var (resTris, resLines) = vp.RebuildSceneBuffersForTest(1280, 800);
        Assert.True(resTris.Length > 0 && resLines.Length > 0);
        Assert.Equal(7, vp.RenderedRobotStlLinkCount);

        // Clearing link meshes falls back cleanly to procedural arm
        vp.SetRobotLinkMeshes(null);
        _ = vp.RebuildSceneBuffersForTest(1280, 800);
        Assert.True(vp.UsingProceduralRobotGeometry);
        Assert.Equal(0, vp.RenderedRobotStlLinkCount);
    }

    [AvaloniaFact]
    public void Viewport_CobotCompatibilityHooksGhostFkZonePreservationAndF058Clear_Work()
    {
        using var vp = new AvaloniaScene3DViewportControl
        {
            MinCameraDistanceMm = 200f,
            PreserveWorkspaceZonesOnRobotTick = true
        };
        vp.ResetCamera(0.65f, 0.42f, 2400f, new Vector3(200f, 0f, 450f));
        Assert.Equal(2400f, vp.DistanceMm);
        vp.ZoomByFactor(0.001f);
        Assert.Equal(200f, vp.DistanceMm);
        vp.OrbitByRadians(0.1f, 0.05f);
        Assert.InRange(vp.YawRad, 0.74f, 0.76f);

        // ShowSeams is an exact bidirectional alias to ShowPath
        vp.ShowSeams = false;
        Assert.False(vp.ShowPath);
        vp.ShowPath = true;
        Assert.True(vp.ShowSeams);

        // UpsertZoneOverlayNodes survives normal robot ticks (graph.Obbs.Count == 0)
        var zone = new SceneNodeSnapshot("obb:WorkspaceZone:1", SceneNodeKind.WorkspaceZone, new RigidTransform3d(Mat3d.Identity, new Vec3d(200, 0, 200)), new(100, 100, 100), "VIOLATION", "zone_1");
        vp.UpsertZoneOverlayNodes([zone]);
        Assert.Equal(1, vp.SyncedObbCount);

        var robotTick = MakeRobotSnapshot(seq: 5, rev: 5, includeZone: false);
        vp.SyncSceneGraph(in robotTick);
        Assert.Equal(1, vp.SyncedObbCount);
        Assert.True(vp.TryGetNodeTransform("obb:WorkspaceZone:1", out _));

        // Ghost FK preview
        var fk = new FkResult3D(
            new RigidTransform3d(Mat3d.Identity, new Vec3d(400, 0, 500)),
            new RigidTransform3d(Mat3d.Identity, new Vec3d(480, 0, 500)),
            RigidTransform3d.Identity, RigidTransform3d.Identity, Vec3d.Zero, Vec3d.Zero,
            [new("j1", ExternalAxisRole.Arm, new RigidTransform3d(Mat3d.Identity, new Vec3d(0, 0, 200))),
             new("e1", ExternalAxisRole.Positioner, new RigidTransform3d(Mat3d.Identity, new Vec3d(900, 0, 100)))]);
        vp.SetGhostFromFk(fk);
        vp.GhostPreviewVisible = true;
        Assert.Equal(4, vp.GhostNodeCount);
        var (gTris, _) = vp.RebuildSceneBuffersForTest(800, 600);
        Assert.True(gTris.Length > 0);
        vp.ClearGhostNodes();
        Assert.Equal(0, vp.GhostNodeCount);

        // F058 fail-closed: empty disconnect snapshot clears robot AND preserved zone overlays EVEN when seq/ts/rev > 0
        var discSnap = new ImmutableSceneGraphSnapshot(99, 99999, 99, [], [], [], [], [], []);
        vp.SyncSceneGraph(in discSnap);
        Assert.Equal(0, vp.RenderedNodeCount);
        Assert.Equal(0, vp.SyncedObbCount);
        Assert.False(vp.HasRobotNodes);

        // MinCameraDistanceMm tightening re-clamps DistanceMm immediately & Dispose is idempotent/safe
        vp.MinCameraDistanceMm = 350f;
        Assert.Equal(350f, vp.DistanceMm);
        vp.Dispose();
        vp.Dispose();
        vp.SyncSceneGraph(in robotTick);
        Assert.Equal(0, vp.RenderedNodeCount);
    }

    [AvaloniaFact]
    public void Viewport_RaycastPickAndHighlightSpan_FireEntityPickedCleanly()
    {
        using var vp = new AvaloniaScene3DViewportControl();
        vp.ResetCamera(0f, 0.05f, 1500f, new Vector3(0f, 0f, 200f));
        var targetBox = new SceneNodeSnapshot("obb:WorkspaceZone:9", SceneNodeKind.WorkspaceZone, new RigidTransform3d(Mat3d.Identity, new Vec3d(0, 0, 200)), new(120, 120, 120), "VIOLATION", "zone_9");
        var snap = new ImmutableSceneGraphSnapshot(1, 100, 1, [targetBox], [], [], [], [], []);
        vp.SyncSceneGraph(in snap);
        vp.SetHighlightSpan(new SourceSpanDto(1, 10, 1, SourceDialectKind.SkillFlowJson, 0, "zone_9"));
        Assert.Contains("obb:WorkspaceZone:9", vp.HighlightedNodeIds);

        ScenePickEventArgs? pickedEvent = null;
        vp.EntityPicked += (_, e) => pickedEvent = e;
        var hit = vp.PickAtScreenPoint(400, 300, 800, 600);
        Assert.NotNull(hit);
        Assert.Equal("obb:WorkspaceZone:9", hit!.NodeId);
        Assert.Equal(ScenePickKind.Obstacle, hit.PickKind);
        Assert.Same(hit, pickedEvent);

        // Adversarial out-of-range coordinates fail closed
        Assert.Null(vp.PickAtScreenPoint(double.NaN, 300, 800, 600));
        Assert.Null(vp.PickAtScreenPoint(400, 300, 2e6, 600));
    }

    [AvaloniaFact]
    public void Overlay_ViewCubeHitTestSpiralLabelsAndSuspendAutoHide_WorkPerD2A()
    {
        using var vp = new AvaloniaScene3DViewportControl();
        var overlay = new Scene3DViewportOverlayControl();
        overlay.Attach(vp);
        var snap = MakeRobotSnapshot(includeZone: true);
        vp.SyncSceneGraph(in snap);

        overlay.RebuildLayoutForTest(1280, 800);
        Assert.NotEmpty(overlay.LastViewCubeFaces);
        Assert.NotEmpty(overlay.LastPlacedLabels);
        // live_tcp_trail must be filtered out of floating labels; TCP, Workpiece, VIOLATION, seam_1 remain
        Assert.DoesNotContain(overlay.LastPlacedLabels, l => l.Text == "live_tcp_trail");
        Assert.Contains(overlay.LastPlacedLabels, l => l.Text == "TCP");

        // Zero pairwise overlap among placed labels & ViewCube reserve zone
        var vcZone = new Rect(1280 - Scene3DViewportOverlayControl.ViewCubeReserveWidth, 0, Scene3DViewportOverlayControl.ViewCubeReserveWidth, Scene3DViewportOverlayControl.ViewCubeReserveHeight);
        var labels = overlay.LastPlacedLabels;
        for (int i = 0; i < labels.Count; i++)
        {
            Assert.False(vcZone.Intersects(labels[i].Bounds));
            for (int j = i + 1; j < labels.Count; j++)
                Assert.False(labels[i].Bounds.Intersects(labels[j].Bounds));
        }

        // HitTest passes clicks outside ViewCube through and triggers preset inside ViewCube
        Assert.False(overlay.HitTest(new Point(20, 20)));
        var topFace = overlay.LastViewCubeFaces[^1];
        double cx = topFace.Polygon.Average(p => p.X), cy = topFace.Polygon.Average(p => p.Y);
        Assert.True(overlay.HitTest(new Point(cx, cy)));
        Scene3DCameraPreset? clickedPreset = null;
        overlay.ViewCubePresetClicked += p => clickedPreset = p;
        Assert.True(overlay.InvokeViewCubeClickForTest(new Point(cx, cy)));
        Assert.Equal(topFace.Preset, clickedPreset);
        Assert.Equal(topFace.Preset, vp.CameraPreset);

        // D2=A: when RenderingSuspended == true, floating 3D labels auto-hide cleanly and return upon resume
        vp.RenderingSuspended = true;
        overlay.RebuildLayoutForTest(1280, 800);
        Assert.Empty(overlay.LastPlacedLabels);

        vp.RenderingSuspended = false;
        overlay.RebuildLayoutForTest(1280, 800);
        Assert.NotEmpty(overlay.LastPlacedLabels);

        overlay.Detach();
        Assert.Empty(overlay.LastViewCubeFaces);
        Assert.Empty(overlay.LastPlacedLabels);
    }
}
