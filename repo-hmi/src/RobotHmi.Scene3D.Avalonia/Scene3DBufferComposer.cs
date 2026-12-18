using System.Numerics;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Scene3D.Avalonia;

public enum Scene3DTrailColorMode { ProcessState, MutedPath, SpeedHeatmap, Off }

public readonly record struct Scene3DLayerVisibility(
    bool ShowRobot = true, bool ShowCad = true, bool ShowZones = true, bool ShowPath = true,
    bool ShowEnvelope = true, bool ShowCollision = true, bool ShowFrames = true, bool ShowFloorGrid = true, bool ShowGhost = false)
{
    public static readonly Scene3DLayerVisibility Default = new(true, true, true, true, true, true, true, true, false);
    public Scene3DLayerVisibility() : this(true, true, true, true, true, true, true, true, false) { }
}

public readonly record struct Scene3DBufferMetrics(int RenderedRobotStlLinkCount, bool HasBaseMeshRendered, bool UsingProceduralRobotGeometry, int RenderedGhostNodeCount);
public readonly record struct Scene3DComposedBuffers(float[] Triangles, float[] Lines, Scene3DBufferMetrics Metrics);

public readonly record struct Scene3DComposeInput(
    IReadOnlyDictionary<string, SceneNodeSnapshot> NodesById, IReadOnlyDictionary<string, WeldSeamTrail3D> SeamsByNodeId,
    IReadOnlyDictionary<string, double[]> TrailSpeedsBySeamId, IReadOnlyDictionary<string, TriangleMesh3D> CadMeshesByKey,
    IReadOnlyDictionary<string, TriangleMesh3D> LinkMeshesByKey, IReadOnlySet<string> HighlightedNodeIds,
    IReadOnlyList<SceneNodeSnapshot>? GhostNodes, IReadOnlyList<string>? RobotChainOrder,
    string? RobotModelName, Scene3DLayerVisibility Layers, Scene3DTrailColorMode TrailColorMode);

/// <summary>Pure deterministic scene-to-buffer composer, scene bounds calculator, and ray-OBB picker for Avalonia 3D viewports.</summary>
public static class Scene3DBufferComposer
{
    public const string WorkspaceZoneNodePrefix = "obb:WorkspaceZone:";

    public static bool IsZoneOverlayNode(string? nodeId) => !string.IsNullOrEmpty(nodeId) && nodeId.StartsWith(WorkspaceZoneNodePrefix, StringComparison.Ordinal);

    public static bool IsValidFiniteNode(SceneNodeSnapshot? node) =>
        node is not null && node.WorldTransform is { IsFinite: true, R: var r, P: var p } && r.IsOrthonormal() &&
        p.Length <= 1e6 && node.HalfExtentsMm is { IsFinite: true, X: >= 0 and <= 1e6, Y: >= 0 and <= 1e6, Z: >= 0 and <= 1e6 };

    public static List<SceneNodeSnapshot> BuildGhostNodesFromFk(FkResult3D fk)
    {
        ArgumentNullException.ThrowIfNull(fk);
        var frames = fk.JointFrames; var list = new List<SceneNodeSnapshot>((frames?.Count ?? 0) + 2);
        if (frames is not null)
            foreach (var j in frames)
                if (j is not null)
                    list.Add(new($"ghost:joint:{j.JointName}", j.Role == ExternalAxisRole.Positioner ? SceneNodeKind.PositionerLink : SceneNodeKind.RobotLink, j.WorldPose, new(36, 36, 36), null, j.JointName));
        list.Add(new("ghost:flange", SceneNodeKind.Flange, fk.WorldFlange, new(28, 28, 28), null, "flange"));
        list.Add(new("ghost:tcp", SceneNodeKind.Tcp, fk.WorldTcp, new(16, 16, 16), null, "tcp"));
        return list;
    }

    public static bool IsNodeVisible(SceneNodeSnapshot? node, in Scene3DLayerVisibility layers) => node is not null && node.Kind switch
    {
        SceneNodeKind.RobotLink or SceneNodeKind.Flange or SceneNodeKind.Tcp or SceneNodeKind.PositionerLink => layers.ShowRobot,
        SceneNodeKind.CustomMesh or SceneNodeKind.WorkpieceFrame => layers.ShowCad,
        SceneNodeKind.WorkspaceZone => layers.ShowZones, SceneNodeKind.Obstacle => layers.ShowCollision,
        SceneNodeKind.WeldSeam => layers.ShowPath, SceneNodeKind.PoseEnvelope => layers.ShowEnvelope, _ => true
    };

    public static bool TryGetMeshForNode(SceneNodeSnapshot? node, IReadOnlyDictionary<string, TriangleMesh3D>? cadMeshes, IReadOnlyDictionary<string, TriangleMesh3D>? linkMeshes, out TriangleMesh3D mesh)
    {
        mesh = null!;
        if (node is null || string.IsNullOrWhiteSpace(node.MeshKey)) return false;
        return node.Kind is SceneNodeKind.RobotLink or SceneNodeKind.PositionerLink
            ? (linkMeshes is not null && linkMeshes.TryGetValue(node.MeshKey, out mesh!) && mesh is not null)
            : (node.Kind == SceneNodeKind.CustomMesh && cadMeshes is not null && cadMeshes.TryGetValue(node.MeshKey, out mesh!) && mesh is not null);
    }

    public static List<Vec3d> CollectRobotArmChain(IReadOnlyDictionary<string, SceneNodeSnapshot>? nodesById, IReadOnlyList<string>? robotChainOrder = null)
    {
        if (nodesById is not { Count: > 0 }) return [];
        var chain = new List<Vec3d>(14) { Vec3d.Zero };
        if (robotChainOrder is { Count: > 0 })
        {
            foreach (var id in robotChainOrder)
                if (id is not null && nodesById.TryGetValue(id, out var n) && IsValidFiniteNode(n)) chain.Add(n.WorldTransform.P);
        }
        else
        {
            foreach (var n in nodesById.Values
                .Where(n => IsValidFiniteNode(n) && n.Kind == SceneNodeKind.RobotLink && !string.Equals(n.NodeId, "robot:base", StringComparison.Ordinal))
                .OrderBy(n => ExtractJointOrder(n.NodeId)).ThenBy(n => n.NodeId, StringComparer.Ordinal))
                chain.Add(n.WorldTransform.P);
        }
        if (chain.Count == 1) return [];
        if (nodesById.TryGetValue("robot:flange", out var fl) && IsValidFiniteNode(fl)) chain.Add(fl.WorldTransform.P);
        if (nodesById.TryGetValue("robot:tcp", out var tcp) && IsValidFiniteNode(tcp)) chain.Add(tcp.WorldTransform.P);
        return chain;
    }

    public static List<Vec3d> CollectGhostArmChain(IReadOnlyList<SceneNodeSnapshot>? ghostNodes)
    {
        if (ghostNodes is not { Count: > 0 }) return [];
        var chain = new List<Vec3d>(14) { Vec3d.Zero }; SceneNodeSnapshot? flange = null, tcp = null;
        foreach (var n in ghostNodes)
        {
            if (!IsValidFiniteNode(n)) continue;
            if (n.Kind == SceneNodeKind.RobotLink && !string.Equals(n.NodeId, "ghost:base", StringComparison.Ordinal)) chain.Add(n.WorldTransform.P);
            else if (n.Kind == SceneNodeKind.Flange) flange = n; else if (n.Kind == SceneNodeKind.Tcp) tcp = n;
        }
        if (chain.Count == 1) return [];
        if (flange is not null) chain.Add(flange.WorldTransform.P);
        if (tcp is not null) chain.Add(tcp.WorldTransform.P);
        return chain;
    }

    public static (Vec3d? Min, Vec3d? Max) ComputeSceneBounds(in Scene3DComposeInput input)
    {
        double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity, x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
        var layers = input.Layers; var cadMeshes = input.CadMeshesByKey; var linkMeshes = input.LinkMeshesByKey;
        void AddPt(Vec3d p) { if (!p.IsFinite) return; x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); z0 = Math.Min(z0, p.Z); x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); z1 = Math.Max(z1, p.Z); }
        void AddNode(SceneNodeSnapshot n, bool checkMeshes)
        {
            if (!IsValidFiniteNode(n)) return;
            if (checkMeshes && TryGetMeshForNode(n, cadMeshes, linkMeshes, out var m))
                for (int i = 0; i < 8; i++) AddPt(n.WorldTransform.TransformPoint(new Vec3d((i & 1) == 0 ? m.BoundsMinMm.X : m.BoundsMaxMm.X, (i & 2) == 0 ? m.BoundsMinMm.Y : m.BoundsMaxMm.Y, (i & 4) == 0 ? m.BoundsMinMm.Z : m.BoundsMaxMm.Z)));
            else
            {
                var r = n.WorldTransform.R; var h = n.HalfExtentsMm;
                var wh = new Vec3d(Math.Abs(r.M00) * h.X + Math.Abs(r.M01) * h.Y + Math.Abs(r.M02) * h.Z, Math.Abs(r.M10) * h.X + Math.Abs(r.M11) * h.Y + Math.Abs(r.M12) * h.Z, Math.Abs(r.M20) * h.X + Math.Abs(r.M21) * h.Y + Math.Abs(r.M22) * h.Z);
                AddPt(n.WorldTransform.P - wh); AddPt(n.WorldTransform.P + wh);
            }
        }
        if (input.NodesById is { Count: > 0 }) foreach (var n in input.NodesById.Values) if (IsValidFiniteNode(n) && IsNodeVisible(n, in layers)) AddNode(n, true);
        if (layers.ShowGhost && input.GhostNodes is { Count: > 0 }) foreach (var g in input.GhostNodes) if (IsValidFiniteNode(g)) AddNode(g, false);
        if (layers.ShowPath && input.TrailColorMode != Scene3DTrailColorMode.Off && input.SeamsByNodeId is { Count: > 0 })
            foreach (var s in input.SeamsByNodeId.Values) if (s is not null && s.PointsBaseMm is not null) foreach (var p in s.PointsBaseMm) AddPt(p);
        return double.IsFinite(x0) ? (new Vec3d(x0, y0, z0), new Vec3d(x1, y1, z1)) : (null, null);
    }

    public static Scene3DComposedBuffers Compose(in Scene3DComposeInput input, Matrix4x4 viewProj)
    {
        var nodesById = input.NodesById; var hlIds = input.HighlightedNodeIds; var layers = input.Layers; long est = 2048;
        if (nodesById is { Count: > 0 })
            foreach (var n in nodesById.Values)
                if (IsValidFiniteNode(n) && IsNodeVisible(n, in layers) && TryGetMeshForNode(n, input.CadMeshesByKey, input.LinkMeshesByKey, out var em))
                    est += (long)Math.Max(0, em.TriangleCount) * 3 * Scene3DProceduralMeshBuilder.VertexFloatStride;

        var lines = new List<float>(512); var tris = new List<float>((int)Math.Clamp(est, 2048L, 8_000_000L));
        Scene3DProceduralMeshBuilder.AppendFloorGridAndWorldTriad(lines, viewProj, layers.ShowFloorGrid, layers.ShowFrames);

        int robotLinksTotal = 0, robotLinksWithStl = 0; bool anyRobotHl = false, baseRendered = false;
        if (nodesById is { Count: > 0 })
            foreach (var node in nodesById.Values)
            {
                if (!IsValidFiniteNode(node) || !IsNodeVisible(node, in layers)) continue;
                bool hl = node.Highlighted || (hlIds is not null && node.NodeId is not null && hlIds.Contains(node.NodeId));
                bool vio = node.Kind is SceneNodeKind.WorkspaceZone or SceneNodeKind.Obstacle && node.MeshKey == "VIOLATION";
                if (node.Kind == SceneNodeKind.RobotLink) { robotLinksTotal++; if (hl) anyRobotHl = true; }
                var col = RobotMaterialPalette.ResolveNodeColor(node, input.RobotModelName, hl, vio);
                if (TryGetMeshForNode(node, input.CadMeshesByKey, input.LinkMeshesByKey, out var mesh))
                {
                    if (node.Kind == SceneNodeKind.RobotLink) { robotLinksWithStl++; if (string.Equals(node.NodeId, "robot:base", StringComparison.Ordinal)) baseRendered = true; }
                    Scene3DProceduralMeshBuilder.AppendLitTriangleMesh(tris, mesh, node.WorldTransform, viewProj, col);
                }
                else if (node.Kind == SceneNodeKind.PositionerLink) Scene3DProceduralMeshBuilder.AppendProceduralPositioner(tris, lines, node, hl, viewProj);
                else if (node.Kind is SceneNodeKind.WorkspaceZone or SceneNodeKind.Obstacle or SceneNodeKind.PoseEnvelope) Scene3DProceduralMeshBuilder.AppendBoxWireframe(lines, node, viewProj, col);
                if (layers.ShowFrames && (node.Kind is SceneNodeKind.Tcp or SceneNodeKind.WorkpieceFrame || node.NodeId == "cad:workpiece"))
                    Scene3DProceduralMeshBuilder.AppendFrameTriad(lines, node.WorldTransform, node.Kind == SceneNodeKind.Tcp ? 110.0 : 130.0, viewProj);
            }

        var chain = layers.ShowRobot && nodesById is { Count: > 0 } ? CollectRobotArmChain(nodesById, input.RobotChainOrder) : [];
        bool usingProcRobot = layers.ShowRobot && chain.Count >= 2 && (robotLinksTotal == 0 || robotLinksWithStl < robotLinksTotal);
        if (usingProcRobot)
            Scene3DProceduralMeshBuilder.AppendProceduralRobotArm(tris, chain, nodesById!.TryGetValue("robot:flange", out var flN) && IsValidFiniteNode(flN), nodesById.TryGetValue("robot:tcp", out var tcpN) && IsValidFiniteNode(tcpN), anyRobotHl, viewProj);

        int ghostRendered = 0;
        if (layers.ShowGhost && input.GhostNodes is { Count: > 0 })
        {
            bool hasGhFl = false, hasGhTcp = false;
            foreach (var g in input.GhostNodes)
            {
                if (!IsValidFiniteNode(g)) continue;
                ghostRendered++;
                if (g.Kind == SceneNodeKind.Flange) hasGhFl = true; else if (g.Kind == SceneNodeKind.Tcp) hasGhTcp = true;
                Scene3DProceduralMeshBuilder.AppendBoxWireframe(lines, g, viewProj, RobotMaterialPalette.ResolveGhostNodeColor(g));
            }
            var ghChain = CollectGhostArmChain(input.GhostNodes);
            if (ghChain.Count >= 2) Scene3DProceduralMeshBuilder.AppendProceduralRobotArm(tris, ghChain, hasGhFl, hasGhTcp, false, viewProj, isGhost: true);
        }

        if (layers.ShowPath && input.TrailColorMode != Scene3DTrailColorMode.Off) EmitTrails(lines, in input, viewProj);
        return new([.. tris], [.. lines], new(robotLinksWithStl, baseRendered, usingProcRobot, ghostRendered));
    }

    public static bool TryIntersectNode(SceneNodeSnapshot? node, Vec3d rayOrigin, Vec3d rayDir, out double distanceMm, out Vec3d hitPointMm, out Vec3d hitNormal)
    {
        distanceMm = double.PositiveInfinity; hitPointMm = Vec3d.Zero; hitNormal = new Vec3d(0, 0, 1);
        double dirLen = rayDir.IsFinite ? rayDir.Length : double.NaN;
        if (!IsValidFiniteNode(node) || !rayOrigin.IsFinite || !double.IsFinite(dirLen) || dirLen <= 1e-12) return false;
        var unitDir = rayDir * (1.0 / dirLen); var inv = node!.WorldTransform.Inverse(); var lo = inv.TransformPoint(rayOrigin); var ld = inv.R.Multiply(unitDir);
        var h = new Vec3d(Math.Clamp(node.HalfExtentsMm.X, 15.0, 20000.0), Math.Clamp(node.HalfExtentsMm.Y, 15.0, 20000.0), Math.Clamp(node.HalfExtentsMm.Z, 15.0, 20000.0));
        double tMin = double.NegativeInfinity, tMax = double.PositiveInfinity; Vec3d lnMin = new(0, 0, 1), lnMax = new(0, 0, 1);
        for (int a = 0; a < 3; a++)
        {
            double o = a == 0 ? lo.X : a == 1 ? lo.Y : lo.Z, d = a == 0 ? ld.X : a == 1 ? ld.Y : ld.Z, ext = a == 0 ? h.X : a == 1 ? h.Y : h.Z;
            if (Math.Abs(d) < 1e-12) { if (Math.Abs(o) > ext) return false; continue; }
            double t1 = (-ext - o) / d, t2 = (ext - o) / d, s = -1.0;
            if (t1 > t2) { (t1, t2) = (t2, t1); s = 1.0; }
            if (t1 > tMin) { tMin = t1; lnMin = a == 0 ? new(s, 0, 0) : a == 1 ? new(0, s, 0) : new(0, 0, s); }
            if (t2 < tMax) { tMax = t2; lnMax = a == 0 ? new(-s, 0, 0) : a == 1 ? new(0, -s, 0) : new(0, 0, -s); }
            if (tMin > tMax || tMax < 0.0) return false;
        }
        double dist = tMin >= 0.0 ? tMin : tMax;
        if (!double.IsFinite(dist) || dist < 0.0) return false;
        var pt = rayOrigin + unitDir * dist; var wn = node.WorldTransform.R.Multiply(tMin >= 0.0 ? lnMin : lnMax); double nl = wn.Length;
        if (!double.IsFinite(nl) || nl <= 1e-12) return false;
        var nrm = wn * (1.0 / nl);
        if (!pt.IsFinite || !nrm.IsFinite) return false;
        distanceMm = dist; hitPointMm = pt; hitNormal = nrm; return true;
    }

    public static ScenePickKind MapPickKind(SceneNodeKind kind) => kind switch
    { SceneNodeKind.WeldSeam => ScenePickKind.WeldSeam, SceneNodeKind.Obstacle or SceneNodeKind.WorkspaceZone => ScenePickKind.Obstacle, SceneNodeKind.CustomMesh => ScenePickKind.MeshEdge, _ => ScenePickKind.Entity };

    public static SourceSpanDto? BuildSpanForNode(SceneNodeSnapshot? node, IReadOnlyDictionary<string, WeldSeamTrail3D>? seamsByNodeId) =>
        node is null ? null :
        node.Kind == SceneNodeKind.WeldSeam && node.NodeId is not null && seamsByNodeId is not null && seamsByNodeId.TryGetValue(node.NodeId, out var t) && t is not null && !string.IsNullOrEmpty(t.SourceSpanNodeId)
            ? new SourceSpanDto(0, 1, 1, SourceDialectKind.SkillFlowJson, SourceSpanDto.FlagInsideSeam, t.SourceSpanNodeId)
            : (string.IsNullOrWhiteSpace(node.Tag) ? null : new SourceSpanDto(0, 1, 1, SourceDialectKind.SkillFlowJson, 0, node.Tag));

    private static void EmitTrails(List<float> lines, in Scene3DComposeInput input, Matrix4x4 vp)
    {
        if (input.SeamsByNodeId is not { Count: > 0 }) return;
        foreach (var kv in input.SeamsByNodeId)
        {
            var trail = kv.Value; if (trail is null) continue;
            var pts = trail.PointsBaseMm; if (pts is null || pts.Count < 2) continue;
            bool hl = input.HighlightedNodeIds is not null && kv.Key is not null && input.HighlightedNodeIds.Contains(kv.Key);
            double[]? speeds = null; if (trail.SeamId is not null) input.TrailSpeedsBySeamId?.TryGetValue(trail.SeamId, out speeds);
            var baseCol = hl ? new Vector3(1.0f, 0.90f, 0.10f) : input.TrailColorMode == Scene3DTrailColorMode.MutedPath ? new Vector3(0.36f, 0.64f, 0.77f) :
                trail.ArcActive ? new Vector3(1.0f, 0.25f, 0.05f) : trail.SourceSpanNodeId == "dry_run" ? new Vector3(0.10f, 0.95f, 0.90f) :
                trail.SourceSpanNodeId == "completed" ? new Vector3(0.76f, 0.42f, 0.22f) : new Vector3(1.0f, 0.38f, 0.10f);
            for (int i = 0; i + 1 < pts.Count; i++)
                if (pts[i].IsFinite && pts[i + 1].IsFinite)
                    Scene3DProceduralMeshBuilder.AppendLine(lines, pts[i].ToVector3(), pts[i + 1].ToVector3(), vp,
                        (!hl && input.TrailColorMode == Scene3DTrailColorMode.SpeedHeatmap && speeds is not null && i + 1 < speeds.Length) ? Scene3DProceduralMeshBuilder.EvaluateSpeedHeatmapColor(speeds[i + 1]) : baseCol);
        }
    }

    private static int ExtractJointOrder(string? nodeId)
    { if (string.IsNullOrEmpty(nodeId)) return int.MaxValue; int end = nodeId.Length; while (end > 0 && char.IsAsciiDigit(nodeId[end - 1])) end--; return end < nodeId.Length && int.TryParse(nodeId.AsSpan(end), out int n) ? n : int.MaxValue; }
}
