using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HelixToolkit.Wpf;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Viewport3D;

/// <summary>
/// Standalone HelixToolkit.Wpf renderer implementing IScene3DViewportAdapter over
/// RobotHmi.Scene3D.Core immutable snapshots (3..11 DOF arm/track/positioner, OBB zones/obstacles,
/// weld seam trails, allowed pose envelopes, SourceSpanDto highlighting, and EntityPicked hit-testing).
/// Contains zero custom FK math and zero custom STL parsing.
/// </summary>
public sealed class HelixScene3DViewportAdapter : IScene3DViewportAdapter, IDisposable
{
    private readonly HelixViewport3D _viewport;
    private readonly ModelVisual3D _sceneRoot = new();
    private readonly Dictionary<string, Visual3D> _visualsByNodeId = new(StringComparer.Ordinal);
    private readonly Dictionary<Visual3D, SceneNodeSnapshot> _nodeByVisual = [];
    private readonly Dictionary<string, SceneNodeSnapshot> _nodesById = new(StringComparer.Ordinal);
    private readonly Dictionary<string, WeldSeamTrail3D> _seamsByNodeId = new(StringComparer.Ordinal);
    private readonly Dictionary<string, TriangleMesh3D> _meshesByKey = new(StringComparer.Ordinal);
    private readonly Dictionary<string, MeshGeometry3D> _geometryByKey = new(StringComparer.Ordinal);
    private readonly HashSet<string> _robotMeshKeys = new(StringComparer.Ordinal);
    private readonly HashSet<string> _highlightedNodeIds = new(StringComparer.Ordinal);
    private readonly List<Vec3d> _trailPoints = [];
    private readonly LinesVisual3D _trailVisual = new() { Thickness = 2.6, Color = Color.FromRgb(0x0E, 0x7C, 0x86) };
    private string _robotProfileName = "", _cameraPreset = "Iso";
    private Point3D _cameraTarget = new(250, 0, 550);
    private bool _renderingSuspended, _trailEnabled = true;
    private SourceSpanDto _activeSpan = SourceSpanDto.Empty;
    private bool _disposed;

    public HelixScene3DViewportAdapter()
    {
        _viewport = new HelixViewport3D
        {
            ShowCoordinateSystem = true, ShowViewCube = true, ZoomExtentsWhenLoaded = false,
            Camera = new PerspectiveCamera(new Point3D(2100, -1850, 1450), new Vector3D(-1850, 1850, -900), new Vector3D(0, 0, 1), 45),
            Background = new SolidColorBrush(Color.FromRgb(0xDF, 0xE9, 0xEC))
        };
        _viewport.Children.Add(new DefaultLights());
        _viewport.Children.Add(new GridLinesVisual3D { Width = 4000, Length = 4000, MinorDistance = 200, MajorDistance = 1000, Thickness = 1.6 });
        _viewport.Children.Add(_trailVisual);
        _viewport.Children.Add(_sceneRoot);
        _viewport.MouseLeftButtonDown += OnViewportMouseLeftButtonDown;
    }

    public HelixViewport3D Viewport => _viewport;
    public ModelVisual3D SceneRoot => _sceneRoot;
    public ulong LastFrameSequence { get; private set; }
    public ulong LastSceneRevision { get; private set; }
    public int RenderedNodeCount => _renderingSuspended ? 0 : _visualsByNodeId.Count;
    public int RenderedRobotStlLinkCount { get; private set; }
    public bool HasBaseMeshRendered { get; private set; }
    public bool UsingProceduralRobotGeometry { get; private set; }
    public Vec3d? LastWorldTcpMm { get; private set; }
    public Vec3d LastWorldBaseMm { get; private set; }
    public string RobotVisualProfile => _robotProfileName;
    public string ActiveCameraPreset => _cameraPreset;
    public bool TrailEnabled => _trailEnabled;
    public int TrailPointCount => _trailPoints.Count;
    public bool RenderingSuspended
    {
        get => _renderingSuspended;
        set
        {
            AssertSta();
            if (_renderingSuspended == value) return;
            _renderingSuspended = value;
            if (value)
            {
                foreach (var id in _visualsByNodeId.Keys.ToList()) RemoveVisualOnly(id);
                _trailVisual.Points = [];
                _viewport.Children.Remove(_sceneRoot); _viewport.Children.Remove(_trailVisual);
                _viewport.Visibility = Visibility.Collapsed;
            }
            else
            {
                _viewport.Visibility = Visibility.Visible;
                if (!_viewport.Children.Contains(_trailVisual)) _viewport.Children.Add(_trailVisual);
                if (!_viewport.Children.Contains(_sceneRoot)) _viewport.Children.Add(_sceneRoot);
                foreach (var node in _nodesById.Values) UpsertVisual(node, null);
                RebuildTrailSegments(); RefreshHighlights();
            }
            UpdateMetricsAndTrail(appendTrail: false);
        }
    }
    public int SyncedObbCount { get; private set; }
    public int SyncedSeamCount { get; private set; }
    public int SyncedEnvelopeCount { get; private set; }
    public SourceSpanDto ActiveHighlightSpan => _activeSpan;
    public IReadOnlyCollection<string> HighlightedNodeIds => _highlightedNodeIds;

    public event EventHandler<ScenePickEventArgs>? EntityPicked;

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        if (_viewport.Dispatcher.CheckAccess())
            _viewport.MouseLeftButtonDown -= OnViewportMouseLeftButtonDown;
    }

    private void AssertSta()
    {
        if (!_viewport.Dispatcher.CheckAccess())
            throw new InvalidOperationException("HelixScene3DViewportAdapter must be accessed on its owning WPF STA thread.");
    }

    public void RegisterMesh(string meshKey, TriangleMesh3D mesh)
    {
        AssertSta();
        if (string.IsNullOrWhiteSpace(meshKey))
            throw new ArgumentException("MeshKey must be non-empty.", nameof(meshKey));
        ArgumentNullException.ThrowIfNull(mesh);
        _meshesByKey[meshKey] = mesh;
        _geometryByKey[meshKey] = ConvertTriangleMesh(mesh);
        foreach (var kv in _nodesById.Where(kv => string.Equals(kv.Value.MeshKey, meshKey, StringComparison.Ordinal)).ToList())
            if (_visualsByNodeId.ContainsKey(kv.Key)) { RemoveVisualOnly(kv.Key); if (!_renderingSuspended) UpsertVisual(kv.Value, null); }
    }

    public void SetRobotVisualProfile(string? robotModelName)
    {
        AssertSta();
        string next = robotModelName?.Trim() ?? "";
        if (string.Equals(_robotProfileName, next, StringComparison.Ordinal)) return;
        _robotProfileName = next; ClearTrail();
        foreach (var kv in _visualsByNodeId)
            if (_nodesById.TryGetValue(kv.Key, out var n)) ApplyHighlightVisual(kv.Value, n, _highlightedNodeIds.Contains(kv.Key));
    }

    public void SetRobotLinkMeshes(IReadOnlyDictionary<string, TriangleMesh3D>? meshes)
    {
        AssertSta();
        foreach (var oldKey in _robotMeshKeys) { _meshesByKey.Remove(oldKey); _geometryByKey.Remove(oldKey); }
        _robotMeshKeys.Clear();
        if (meshes is not null)
            foreach (var kv in meshes) if (!string.IsNullOrWhiteSpace(kv.Key) && kv.Value is not null) { _meshesByKey[kv.Key] = kv.Value; _geometryByKey[kv.Key] = ConvertTriangleMesh(kv.Value); _robotMeshKeys.Add(kv.Key); }
        foreach (var rid in _visualsByNodeId.Keys.Where(id => id.StartsWith("robot:", StringComparison.Ordinal)).ToList()) RemoveVisualOnly(rid);
    }

    public void ApplyCameraPreset(string preset)
    {
        AssertSta();
        if (_viewport.Camera is not PerspectiveCamera cam) return;
        string key = (preset ?? "Iso").Trim();
        var tcp = LastWorldTcpMm ?? new Vec3d(450, 0, 650);
        Point3D tgt = string.Equals(key, "Tcp", StringComparison.OrdinalIgnoreCase) && tcp.IsFinite ? new(tcp.X, tcp.Y, tcp.Z) : new(250, 0, 550);
        var (pos, up, norm) = key.ToUpperInvariant() switch
        {
            "SIDE" => (new Point3D(tgt.X, tgt.Y - 2600, 650), new Vector3D(0, 0, 1), "Side"),
            "TOP" => (new Point3D(tgt.X, tgt.Y, 3100), new Vector3D(0, 1, 0), "Top"),
            "TCP" => (new Point3D(tgt.X + 700, tgt.Y - 700, tgt.Z + 440), new Vector3D(0, 0, 1), "Tcp"),
            _ => (new Point3D(2100, -1850, 1450), new Vector3D(0, 0, 1), "Iso")
        };
        _cameraTarget = tgt; _cameraPreset = norm; cam.Position = pos; cam.LookDirection = tgt - pos; cam.UpDirection = up;
    }

    public void ZoomByFactor(double factor)
    {
        AssertSta();
        if (!double.IsFinite(factor) || factor <= 0.0 || _viewport.Camera is not PerspectiveCamera cam) return;
        Vector3D offset = cam.Position - _cameraTarget; double dist = offset.Length;
        if (!double.IsFinite(dist) || dist <= 1e-3) offset = new(1500, -1500, 1000);
        offset.Normalize();
        Point3D nextPos = _cameraTarget + offset * Math.Clamp((double.IsFinite(dist) && dist > 1e-3 ? dist : 2350.0) * factor, 250.0, 12000.0);
        cam.Position = nextPos; cam.LookDirection = _cameraTarget - nextPos;
    }

    public bool ToggleTrail() { AssertSta(); _trailEnabled = !_trailEnabled; RebuildTrailSegments(); return _trailEnabled; }
    public void ClearTrail() { AssertSta(); _trailPoints.Clear(); _trailVisual.Points = []; }

    public bool TryProjectWorldPointToScreen(Vec3d worldMm, double viewportWidth, double viewportHeight, out Point screenPt)
    {
        screenPt = default;
        if (!worldMm.IsFinite || !double.IsFinite(viewportWidth) || !double.IsFinite(viewportHeight) || viewportWidth < 16 || viewportHeight < 16 || _viewport.Camera is not PerspectiveCamera cam) return false;
        Vector3D f = cam.LookDirection; if (f.LengthSquared <= 1e-9) return false; f.Normalize();
        Vector3D r = Vector3D.CrossProduct(f, cam.UpDirection); if (r.LengthSquared <= 1e-9) return false; r.Normalize();
        Vector3D u = Vector3D.CrossProduct(r, f), d = new Point3D(worldMm.X, worldMm.Y, worldMm.Z) - cam.Position;
        double z = Vector3D.DotProduct(d, f); if (!double.IsFinite(z) || z <= 5.0) return false;
        double tx = Math.Tan(Math.Clamp(cam.FieldOfView, 10.0, 140.0) * (Math.PI / 360.0)), ty = tx * (viewportHeight / viewportWidth);
        double nx = Vector3D.DotProduct(d, r) / (z * tx), ny = Vector3D.DotProduct(d, u) / (z * ty);
        if (!double.IsFinite(nx) || !double.IsFinite(ny) || Math.Abs(nx) > 1.15 || Math.Abs(ny) > 1.15) return false;
        screenPt = new((nx + 1.0) * 0.5 * viewportWidth, (1.0 - ny) * 0.5 * viewportHeight);
        return true;
    }

    public void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph)
    {
        AssertSta();
        LastFrameSequence = graph.FrameSequence;
        LastSceneRevision = graph.SceneRevision;
        SyncedObbCount = graph.Obbs.Count;
        SyncedSeamCount = graph.WeldSeamTrails.Count;
        SyncedEnvelopeCount = graph.PoseEnvelopes.Count;

        _seamsByNodeId.Clear();
        foreach (var trail in graph.WeldSeamTrails)
            _seamsByNodeId[$"seam:{trail.SeamId}"] = trail;

        foreach (var removedId in graph.RemovedNodeIds)
            RemoveNode(removedId);

        var currentIds = new HashSet<string>(StringComparer.Ordinal);
        var changedSet = new HashSet<string>(graph.ChangedNodeIds, StringComparer.Ordinal);
        bool fullRebuild = _visualsByNodeId.Count == 0 && graph.Nodes.Count > 0;

        foreach (var node in graph.Nodes)
        {
            if (!node.WorldTransform.IsFinite || !node.HalfExtentsMm.IsFinite) continue;
            currentIds.Add(node.NodeId);
            bool existed = _nodesById.TryGetValue(node.NodeId, out var prevNode);
            _nodesById[node.NodeId] = node;
            if (!_renderingSuspended && (fullRebuild || changedSet.Contains(node.NodeId) || !_visualsByNodeId.ContainsKey(node.NodeId)))
                UpsertVisual(node, existed ? prevNode : null);
        }

        foreach (var staleId in _visualsByNodeId.Keys.Where(id => !currentIds.Contains(id)).ToList())
            RemoveNode(staleId);
        foreach (var staleMeta in _nodesById.Keys.Where(id => !currentIds.Contains(id)).ToList())
            _nodesById.Remove(staleMeta);

        UpdateMetricsAndTrail(appendTrail: true);
        if (!_renderingSuspended) RefreshHighlights();
    }

    public void SetHighlightSpan(in SourceSpanDto activeSpan)
    {
        AssertSta();
        _activeSpan = activeSpan;
        RefreshHighlights();
    }

    public bool DispatchPickForNode(string nodeId, Vec3d worldPointMm, Vec3d worldNormal, int triangleIndex = 0)
    {
        AssertSta();
        if (string.IsNullOrWhiteSpace(nodeId) || !worldPointMm.IsFinite || !worldNormal.IsFinite || triangleIndex < -1)
            return false;
        if (!_nodesById.TryGetValue(nodeId, out var node))
            return false;
        var pickKind = MapPickKind(node.Kind);
        SourceSpanDto? span = MatchesActiveSpan(node) ? _activeSpan : null;
        EntityPicked?.Invoke(this, new ScenePickEventArgs(node.NodeId, pickKind, worldPointMm, worldNormal, triangleIndex, node.Tag, span));
        return true;
    }

    public static Matrix3D ToWpfMatrix3D(in RigidTransform3d tf)
    {
        var r = tf.R;
        var p = tf.P;
        return new Matrix3D(
            r.M00, r.M10, r.M20, 0.0,
            r.M01, r.M11, r.M21, 0.0,
            r.M02, r.M12, r.M22, 0.0,
            p.X, p.Y, p.Z, 1.0);
    }

    private void OnViewportMouseLeftButtonDown(object sender, MouseButtonEventArgs e)
    {
        var pt = e.GetPosition(_viewport.Viewport);
        VisualTreeHelper.HitTest(
            _viewport.Viewport,
            null,
            result =>
            {
                if (result is not RayMeshGeometry3DHitTestResult meshHit)
                    return HitTestResultBehavior.Continue;
                if (!_nodeByVisual.TryGetValue(meshHit.VisualHit, out var node))
                    return HitTestResultBehavior.Continue;
                var localPt = new Vec3d(meshHit.PointHit.X, meshHit.PointHit.Y, meshHit.PointHit.Z);
                if (!localPt.IsFinite) return HitTestResultBehavior.Stop;
                var worldPt = node.WorldTransform.TransformPoint(localPt);
                if (!worldPt.IsFinite || !TryComputeWorldFaceNormal(meshHit, node.WorldTransform.R, out var worldNormal))
                    return HitTestResultBehavior.Stop;
                int triIdx = FindTriangleIndex(meshHit.MeshHit.TriangleIndices, meshHit.VertexIndex1, meshHit.VertexIndex2, meshHit.VertexIndex3);
                SourceSpanDto? span = MatchesActiveSpan(node) ? _activeSpan : null;
                EntityPicked?.Invoke(this, new ScenePickEventArgs(
                    node.NodeId, MapPickKind(node.Kind), worldPt, worldNormal, triIdx, node.Tag, span));
                return HitTestResultBehavior.Stop;
            },
            new PointHitTestParameters(pt));
    }

    private static bool TryComputeWorldFaceNormal(RayMeshGeometry3DHitTestResult hit, Mat3d worldRot, out Vec3d worldNormal)
    {
        worldNormal = Vec3d.Zero;
        var pos = hit.MeshHit?.Positions;
        if (pos is null || hit.VertexIndex1 < 0 || hit.VertexIndex2 < 0 || hit.VertexIndex3 < 0 ||
            hit.VertexIndex1 >= pos.Count || hit.VertexIndex2 >= pos.Count || hit.VertexIndex3 >= pos.Count)
            return false;
        var p1 = pos[hit.VertexIndex1]; var p2 = pos[hit.VertexIndex2]; var p3 = pos[hit.VertexIndex3];
        var e1 = new Vec3d(p2.X - p1.X, p2.Y - p1.Y, p2.Z - p1.Z);
        var e2 = new Vec3d(p3.X - p1.X, p3.Y - p1.Y, p3.Z - p1.Z);
        var localN = Vec3d.Cross(e1, e2);
        if (!localN.IsFinite || localN.Length <= 1e-12) return false;
        var wn = worldRot.Multiply(localN);
        if (!wn.IsFinite || wn.Length <= 1e-12) return false;
        worldNormal = wn.Normalize();
        return worldNormal.IsFinite;
    }

    private static int FindTriangleIndex(Int32Collection? indices, int v1, int v2, int v3)
    {
        if (indices is null) return -1;
        for (int i = 0; i + 2 < indices.Count; i += 3)
        {
            if (indices[i] == v1 && indices[i + 1] == v2 && indices[i + 2] == v3) return i / 3;
        }
        return -1;
    }

    private void UpsertVisual(SceneNodeSnapshot node, SceneNodeSnapshot? prevNode)
    {
        bool highlighted = node.Highlighted || MatchesActiveSpan(node);
        // Fast path: update transform in-place when mesh shape & key are unchanged.
        if (node.Kind != SceneNodeKind.WeldSeam && prevNode is not null &&
            _visualsByNodeId.TryGetValue(node.NodeId, out var existing) && existing is ModelVisual3D mv &&
            prevNode.Kind == node.Kind && prevNode.HalfExtentsMm.Equals(node.HalfExtentsMm) &&
            string.Equals(prevNode.MeshKey, node.MeshKey, StringComparison.Ordinal))
        {
            mv.Transform = new MatrixTransform3D(ToWpfMatrix3D(node.WorldTransform));
            _nodeByVisual[mv] = node;
            ApplyHighlightVisual(mv, node, highlighted);
            return;
        }
        RemoveVisualOnly(node.NodeId);
        Visual3D visual = node.Kind == SceneNodeKind.WeldSeam
            ? BuildSeamVisual(node, highlighted)
            : BuildMeshVisual(node, highlighted);
        _visualsByNodeId[node.NodeId] = visual;
        _nodeByVisual[visual] = node;
        _sceneRoot.Children.Add(visual);
    }

    private void RemoveVisualOnly(string nodeId)
    {
        if (_visualsByNodeId.Remove(nodeId, out var existing))
        {
            _nodeByVisual.Remove(existing);
            _sceneRoot.Children.Remove(existing);
        }
    }

    private void RemoveNode(string nodeId)
    {
        RemoveVisualOnly(nodeId);
        _nodesById.Remove(nodeId);
        _highlightedNodeIds.Remove(nodeId);
    }

    private void RefreshHighlights()
    {
        var nextHighlighted = new HashSet<string>(StringComparer.Ordinal);
        foreach (var kv in _nodesById)
        {
            bool shouldHighlight = kv.Value.Highlighted || MatchesActiveSpan(kv.Value);
            if (shouldHighlight) nextHighlighted.Add(kv.Key);
            bool wasHighlighted = _highlightedNodeIds.Contains(kv.Key);
            if (shouldHighlight != wasHighlighted && _visualsByNodeId.TryGetValue(kv.Key, out var visual))
                ApplyHighlightVisual(visual, kv.Value, shouldHighlight);
        }
        _highlightedNodeIds.Clear();
        foreach (var id in nextHighlighted) _highlightedNodeIds.Add(id);
    }

    private bool MatchesActiveSpan(SceneNodeSnapshot node)
    {
        if (string.IsNullOrWhiteSpace(_activeSpan.NodeId)) return false;
        if (string.Equals(node.Tag, _activeSpan.NodeId, StringComparison.Ordinal) ||
            string.Equals(node.NodeId, _activeSpan.NodeId, StringComparison.Ordinal))
            return true;
        return _seamsByNodeId.TryGetValue(node.NodeId, out var trail) &&
               string.Equals(trail.SourceSpanNodeId, _activeSpan.NodeId, StringComparison.Ordinal);
    }

    private ModelVisual3D BuildMeshVisual(SceneNodeSnapshot node, bool highlighted)
    {
        MeshGeometry3D geometry = !string.IsNullOrWhiteSpace(node.MeshKey) && _geometryByKey.TryGetValue(node.MeshKey, out var cachedGeo)
            ? cachedGeo
            : (!string.IsNullOrWhiteSpace(node.MeshKey) && _meshesByKey.TryGetValue(node.MeshKey, out var triMesh)
                ? (_geometryByKey[node.MeshKey] = ConvertTriangleMesh(triMesh))
                : BuildPrimitiveGeometry(node));
        var material = CreateMaterial(node, highlighted);
        var model = new GeometryModel3D(geometry, material) { BackMaterial = material };
        return new ModelVisual3D
        {
            Content = model,
            Transform = new MatrixTransform3D(ToWpfMatrix3D(node.WorldTransform))
        };
    }

    private LinesVisual3D BuildSeamVisual(SceneNodeSnapshot node, bool highlighted)
    {
        var pts = new Point3DCollection();
        bool arcActive = false;
        if (_seamsByNodeId.TryGetValue(node.NodeId, out var trail))
        {
            arcActive = trail.ArcActive;
            for (int i = 0; i + 1 < trail.PointsBaseMm.Count; i++)
            {
                var a = trail.PointsBaseMm[i];
                var b = trail.PointsBaseMm[i + 1];
                pts.Add(new Point3D(a.X, a.Y, a.Z));
                pts.Add(new Point3D(b.X, b.Y, b.Z));
            }
        }
        return new LinesVisual3D
        {
            Points = pts,
            Thickness = highlighted ? 5.0 : (arcActive ? 4.0 : 2.5),
            Color = highlighted ? Colors.Yellow : (arcActive ? Colors.OrangeRed : Colors.DeepSkyBlue)
        };
    }

    private void ApplyHighlightVisual(Visual3D visual, SceneNodeSnapshot node, bool highlighted)
    {
        if (visual is ModelVisual3D mv && mv.Content is GeometryModel3D gm)
        {
            var mat = CreateMaterial(node, highlighted);
            gm.Material = mat;
            gm.BackMaterial = mat;
        }
        else if (visual is LinesVisual3D lines)
        {
            bool arcActive = _seamsByNodeId.TryGetValue(node.NodeId, out var t) && t.ArcActive;
            lines.Thickness = highlighted ? 5.0 : (arcActive ? 4.0 : 2.5);
            lines.Color = highlighted ? Colors.Yellow : (arcActive ? Colors.OrangeRed : Colors.DeepSkyBlue);
        }
    }

    private static MeshGeometry3D ConvertTriangleMesh(TriangleMesh3D mesh)
    {
        var positions = new Point3DCollection(mesh.Vertices.Length);
        foreach (var v in mesh.Vertices) positions.Add(new Point3D(v.X, v.Y, v.Z));
        var normals = new Vector3DCollection(mesh.Normals.Length);
        foreach (var n in mesh.Normals) normals.Add(new Vector3D(n.X, n.Y, n.Z));
        var indices = new Int32Collection(mesh.Indices);
        var geo = new MeshGeometry3D { Positions = positions, Normals = normals, TriangleIndices = indices };
        geo.Freeze();
        return geo;
    }

    private static MeshGeometry3D BuildPrimitiveGeometry(SceneNodeSnapshot node)
    {
        var mb = new MeshBuilder(false, false);
        double sx = Math.Max(4.0, node.HalfExtentsMm.X * 2.0);
        double sy = Math.Max(4.0, node.HalfExtentsMm.Y * 2.0);
        double sz = Math.Max(4.0, node.HalfExtentsMm.Z * 2.0);
        if (node.Kind == SceneNodeKind.Tcp)
            mb.AddSphere(new Point3D(0, 0, 0), Math.Max(8.0, node.HalfExtentsMm.X), 12, 8);
        else
            mb.AddBox(new Point3D(0, 0, 0), sx, sy, sz);
        return mb.ToMesh(true);
    }

    private void UpdateMetricsAndTrail(bool appendTrail)
    {
        int stl = 0, proc = 0; bool hasBase = false; Vec3d? tcp = null; Vec3d baseOrig = Vec3d.Zero;
        foreach (var n in _nodesById.Values)
        {
            if (n.NodeId == "robot:tcp") tcp = n.WorldTransform.P;
            else if (n.NodeId == "robot:base") { baseOrig = n.WorldTransform.P; hasBase = !_renderingSuspended && !string.IsNullOrWhiteSpace(n.MeshKey) && _meshesByKey.ContainsKey(n.MeshKey); }
            if (n.Kind == SceneNodeKind.RobotLink && !_renderingSuspended) { if (!string.IsNullOrWhiteSpace(n.MeshKey) && _meshesByKey.ContainsKey(n.MeshKey)) stl++; else proc++; }
        }
        RenderedRobotStlLinkCount = stl; HasBaseMeshRendered = hasBase; UsingProceduralRobotGeometry = proc > 0; LastWorldBaseMm = baseOrig; LastWorldTcpMm = tcp;
        if (tcp is null) { ClearTrail(); return; }
        if (appendTrail && (_trailPoints.Count == 0 || (_trailPoints[^1] - tcp.Value).Length >= 2.0))
        {
            if (_trailPoints.Count >= 512) _trailPoints.RemoveAt(0);
            _trailPoints.Add(tcp.Value);
            if (_trailEnabled && !_renderingSuspended) RebuildTrailSegments();
        }
        if (appendTrail && _cameraPreset == "Tcp" && !_renderingSuspended) ApplyCameraPreset("Tcp");
    }

    private void RebuildTrailSegments()
    {
        if (!_trailEnabled || _trailPoints.Count < 2) { _trailVisual.Points = []; return; }
        var pts = new Point3DCollection((_trailPoints.Count - 1) * 2);
        for (int i = 0; i + 1 < _trailPoints.Count; i++) { var a = _trailPoints[i]; var b = _trailPoints[i + 1]; pts.Add(new(a.X, a.Y, a.Z)); pts.Add(new(b.X, b.Y, b.Z)); }
        _trailVisual.Points = pts;
    }

    private Material CreateMaterial(SceneNodeSnapshot node, bool highlighted)
    {
        if (highlighted) return MaterialHelper.CreateMaterial(Color.FromArgb(230, 255, 215, 0));
        if (node.Kind == SceneNodeKind.RobotLink) return MaterialHelper.CreateMaterial(ResolveIndustrialRobotLinkColor(node, _robotProfileName));
        Color c = node.Kind switch
        {
            SceneNodeKind.PositionerLink => Color.FromRgb(0x52, 0x67, 0x74),
            SceneNodeKind.Flange => Color.FromRgb(0x3A, 0x4B, 0x54),
            SceneNodeKind.Tcp => Color.FromRgb(0xD6, 0x2E, 0x24),
            SceneNodeKind.WorkpieceFrame => Color.FromRgb(0x1E, 0x88, 0x7A),
            SceneNodeKind.WorkspaceZone => string.Equals(node.MeshKey, "VIOLATION", StringComparison.Ordinal)
                ? Color.FromArgb(140, 220, 38, 38)
                : string.Equals(node.MeshKey, "INSIDE_PERMITTED", StringComparison.Ordinal)
                    ? Color.FromArgb(70, 34, 197, 94) : Color.FromArgb(90, 245, 158, 11),
            SceneNodeKind.Obstacle => Color.FromArgb(150, 71, 85, 105),
            SceneNodeKind.PoseEnvelope => Color.FromArgb(85, 14, 165, 233),
            _ => Color.FromRgb(0x64, 0x74, 0x8B)
        };
        return MaterialHelper.CreateMaterial(c);
    }

    public static Color ResolveIndustrialRobotLinkColor(SceneNodeSnapshot node, string? profileName)
    {
        string s = profileName?.Trim() ?? "";
        bool ysk = s.Contains("yaskawa", StringComparison.OrdinalIgnoreCase) || s.Contains("motoman", StringComparison.OrdinalIgnoreCase) || s.Contains("ma2010", StringComparison.OrdinalIgnoreCase) || s.Contains("gp110", StringComparison.OrdinalIgnoreCase);
        bool kuk = !ysk && (s.Contains("kuka", StringComparison.OrdinalIgnoreCase) || (s.Length >= 3 && s.StartsWith("kr", StringComparison.OrdinalIgnoreCase) && char.IsAsciiDigit(s[2])));
        if (node.NodeId == "robot:base") return kuk ? Color.FromRgb(0x29, 0x30, 0x3B) : ysk ? Color.FromRgb(0x33, 0x3D, 0x4A) : Color.FromRgb(0x3B, 0x4D, 0x57);
        string tag = string.IsNullOrWhiteSpace(node.Tag) ? node.NodeId : node.Tag;
        bool w6 = tag.EndsWith("_6_t", StringComparison.OrdinalIgnoreCase) || tag.EndsWith("_a6", StringComparison.OrdinalIgnoreCase) || tag.EndsWith("_6", StringComparison.OrdinalIgnoreCase) || string.Equals(tag, "j6", StringComparison.OrdinalIgnoreCase);
        if ((kuk || ysk) && w6) return kuk ? Color.FromRgb(0x3B, 0x45, 0x52) : Color.FromRgb(0x3D, 0x47, 0x57);
        return ysk ? Color.FromRgb(0x1F, 0x5C, 0xAD) : kuk ? Color.FromRgb(0xF2, 0x66, 0x19) : Color.FromRgb(0xEB, 0x6B, 0x0D);
    }

    private static ScenePickKind MapPickKind(SceneNodeKind kind) => kind switch
    {
        SceneNodeKind.WeldSeam => ScenePickKind.WeldSeam,
        SceneNodeKind.Obstacle or SceneNodeKind.WorkspaceZone => ScenePickKind.Obstacle,
        _ => ScenePickKind.Entity
    };
}
