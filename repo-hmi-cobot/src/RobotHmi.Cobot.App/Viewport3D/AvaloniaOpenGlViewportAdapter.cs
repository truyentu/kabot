using System.Numerics;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Avalonia;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Cobot.Viewport3D;

public enum ViewportPreset { Iso, Top, Front, FitAll }

/// <summary>Thin Avalonia facade over shared RobotHmi.Scene3D.Avalonia (7-STL Blinn-Phong, ViewCube, 3D labels, GPU OFF, F058).</summary>
public sealed class AvaloniaOpenGlViewportAdapter : UserControl, IScene3DViewportAdapter, IDisposable
{
    private const float DefYaw = 0.65f, DefPitch = 0.42f, DefDist = 2400f, MinDist = 200f, MaxDist = 20000f;
    private static readonly Vector3 DefTarget = new(200f, 0f, 450f);
    private readonly object _zoneSync = new();
    private readonly Dictionary<string, SceneNodeSnapshot> _zoneCache = new(StringComparer.Ordinal);
    private bool _drag, _moved;
    private Point _d0, _d1;
    private volatile bool _disposed;

    public AvaloniaScene3DViewportControl Inner { get; }
    public Scene3DViewportOverlayControl Overlay { get; }
    public float YawRad { get => Inner.YawRad; set => Inner.YawRad = value; }
    public float PitchRad { get => Inner.PitchRad; set => Inner.PitchRad = value; }
    public float DistanceMm { get => Inner.DistanceMm; set => Inner.DistanceMm = value; }
    public Vector3 CameraTargetMm { get => Inner.CameraTargetMm; set => Inner.CameraTargetMm = value; }
    public Scene3DCameraPreset CameraPreset => Inner.CameraPreset;
    public ulong LastFrameSequence => Inner.LastFrameSequence;
    public ulong LastSceneRevision => Inner.LastSceneRevision;
    public int RenderedNodeCount => Inner.RenderedNodeCount;
    public int GhostNodeCount => Inner.GhostNodeCount;
    public int SyncedObbCount => Inner.SyncedObbCount;
    public int SyncedSeamCount => Inner.SyncedSeamCount;
    public int SyncedEnvelopeCount => Inner.SyncedEnvelopeCount;
    public SourceSpanDto ActiveHighlightSpan => Inner.ActiveHighlightSpan;
    public IReadOnlyCollection<string> HighlightedNodeIds => Inner.HighlightedNodeIds;
    public bool IsOpenGlInitialized => Inner.IsOpenGlInitialized;
    public bool RenderingSuspended { get => Inner.RenderingSuspended; set => Inner.RenderingSuspended = value; }
    public bool PreserveWorkspaceZonesOnRobotTick { get => Inner.PreserveWorkspaceZonesOnRobotTick; set => Inner.PreserveWorkspaceZonesOnRobotTick = value; }
    public bool ShowViewCube { get => Overlay.ShowViewCube; set => Overlay.ShowViewCube = value; }
    public bool ShowLabels { get => Overlay.ShowLabels; set => Overlay.ShowLabels = value; }
    public bool GhostPreviewVisible { get => Inner.GhostPreviewVisible; set => Inner.GhostPreviewVisible = value; }
    public bool ShowZones { get => Inner.ShowZones; set => Inner.ShowZones = value; }
    public bool ShowSeams { get => Inner.ShowSeams; set => Inner.ShowSeams = value; }
    public bool ShowEnvelope { get => Inner.ShowEnvelope; set => Inner.ShowEnvelope = value; }
    public bool ShowCollision { get => Inner.ShowCollision; set => Inner.ShowCollision = value; }
    public bool ShowRobot { get => Inner.ShowRobot; set => Inner.ShowRobot = value; }
    public bool ShowCad { get => Inner.ShowCad; set => Inner.ShowCad = value; }
    public bool ShowFrames { get => Inner.ShowFrames; set => Inner.ShowFrames = value; }
    public bool ShowFloorGrid { get => Inner.ShowFloorGrid; set => Inner.ShowFloorGrid = value; }
    public Scene3DTrailColorMode TrailColorMode { get => Inner.TrailColorMode; set => Inner.TrailColorMode = value; }
    public string? ActiveRobotModelName => Inner.ActiveRobotModelName;
    public int RenderedRobotStlLinkCount => Inner.RenderedRobotStlLinkCount;
    public bool HasBaseMeshRendered => Inner.HasBaseMeshRendered;
    public bool UsingProceduralRobotGeometry => Inner.UsingProceduralRobotGeometry;
    public int RegisteredMeshCount => Inner.RegisteredMeshCount;
    public int LastTriangleVertexCount => Inner.LastTriangleVertexCount;
    public int LastLineVertexCount => Inner.LastLineVertexCount;
    public bool HasRobotNodes => Inner.HasRobotNodes;
    public event EventHandler<ScenePickEventArgs>? EntityPicked;

    public AvaloniaOpenGlViewportAdapter()
    {
        Focusable = true; ClipToBounds = true; MinWidth = 240; MinHeight = 180;
        Inner = new AvaloniaScene3DViewportControl { MinWidth = 0, MinHeight = 0, MinCameraDistanceMm = MinDist };
        Inner.ResetCamera(DefYaw, DefPitch, DefDist, DefTarget);
        Overlay = new Scene3DViewportOverlayControl();
        Overlay.Attach(Inner);
        Inner.EntityPicked += OnInnerEntityPicked;
        Content = new Grid { Children = { Inner, Overlay } };
    }

    public void Dispose()
    {
        lock (_zoneSync) { if (_disposed) return; _disposed = true; _zoneCache.Clear(); }
        Inner.EntityPicked -= OnInnerEntityPicked; Overlay.Detach(); Inner.Dispose();
    }

    public void RegisterMesh(string meshKey, TriangleMesh3D mesh) => Inner.RegisterMesh(meshKey, mesh);
    public void SetRobotLinkMeshes(IReadOnlyDictionary<string, TriangleMesh3D>? meshes) => Inner.SetRobotLinkMeshes(meshes);
    public void SetRobotVisualProfile(string? robotModelName) => Inner.SetRobotVisualProfile(robotModelName);
    public void SetRobotChainOrder(IReadOnlyList<string>? jointNodeIds) => Inner.SetRobotChainOrder(jointNodeIds);
    public (float[] Triangles, float[] Lines) RebuildSceneBuffersForTest(double width, double height) => Inner.RebuildSceneBuffersForTest(width, height);
    public bool TryGetNodeTransform(string nodeId, out RigidTransform3d transform) => Inner.TryGetNodeTransform(nodeId, out transform);
    public IReadOnlyList<Vec3d> GetRenderedRobotArmChain() => Inner.GetRenderedRobotArmChain();
    public void SetHighlightSpan(in SourceSpanDto activeSpan) => Inner.SetHighlightSpan(in activeSpan);
    public ScenePickEventArgs? PickAtScreenPoint(double x, double y, double w, double h) => Inner.PickAtScreenPoint(x, y, w, h);
    public void SetGhostNodes(IEnumerable<SceneNodeSnapshot>? ns) => Inner.SetGhostNodes(ns);
    public void ClearGhostNodes() => Inner.ClearGhostNodes();
    public void SetGhostFromFk(FkResult3D? fk) => Inner.SetGhostFromFk(fk);
    public void ZoomBy(float f) => Inner.ZoomByFactor(f);
    public void OrbitBy(float dy, float dp) => Inner.OrbitByRadians(dy, dp);
    internal static bool IsZ(string id) => Scene3DBufferComposer.IsZoneOverlayNode(id);
    private void OnInnerEntityPicked(object? sender, ScenePickEventArgs e) => EntityPicked?.Invoke(this, e);

    public void UpsertZoneOverlayNodes(IEnumerable<SceneNodeSnapshot>? zs)
    {
        lock (_zoneSync)
        {
            if (_disposed) return;
            _zoneCache.Clear();
            if (zs is not null)
                foreach (var z in zs)
                    if (Scene3DBufferComposer.IsValidFiniteNode(z) && IsZ(z.NodeId)) _zoneCache[z.NodeId] = z;
            Inner.UpsertZoneOverlayNodes(_zoneCache.Count > 0 ? _zoneCache.Values : null);
        }
    }

    public void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph)
    {
        lock (_zoneSync)
        {
            if (_disposed) return;
            if (graph.RemovedNodeIds is not null)
                foreach (var rem in graph.RemovedNodeIds) if (!string.IsNullOrEmpty(rem)) _zoneCache.Remove(rem);
            int rawNodes = graph.Nodes?.Count ?? 0, obbCount = graph.Obbs?.Count ?? 0;
            bool preserve = Inner.PreserveWorkspaceZonesOnRobotTick;
            if (obbCount > 0 || !preserve) _zoneCache.Clear();
            if (rawNodes > 0)
            {
                int validNodes = 0;
                foreach (var n in graph.Nodes!)
                {
                    if (!Scene3DBufferComposer.IsValidFiniteNode(n) || string.IsNullOrEmpty(n.NodeId)) continue;
                    validNodes++;
                    if (IsZ(n.NodeId)) _zoneCache[n.NodeId] = n;
                }
                if (validNodes == 0) _zoneCache.Clear();
                Inner.SyncSceneGraph(in graph); return;
            }
            bool isClear = obbCount == 0 && graph.TimestampMs == 0 && graph.SceneRevision == 0;
            if (isClear || !preserve || obbCount > 0 || _zoneCache.Count == 0)
            { if (isClear) _zoneCache.Clear(); Inner.SyncSceneGraph(in graph); return; }
            var merged = graph with { Nodes = [.. _zoneCache.Values] };
            Inner.SyncSceneGraph(in merged);
        }
    }

    public void ApplyViewPreset(ViewportPreset p)
    {
        if (_disposed) return;
        if (p == ViewportPreset.Top) { Inner.ResetCamera(0f, 1.50f, 2600f, Inner.CameraTargetMm); Inner.SetCameraPreset(Scene3DCameraPreset.TopXY); return; }
        if (p == ViewportPreset.Front) { Inner.ResetCamera(0f, 0.05f, DefDist, Inner.CameraTargetMm); Inner.SetCameraPreset(Scene3DCameraPreset.FrontXZ); return; }
        if (p == ViewportPreset.FitAll)
        {
            Inner.SetCameraPreset(Scene3DCameraPreset.Fit);
            float d = Inner.DistanceMm; var t = Inner.CameraTargetMm;
            if (!float.IsFinite(d) || d < MinDist || d > MaxDist || !float.IsFinite(t.X + t.Y + t.Z) ||
                (Inner.RenderedNodeCount == 0 && (!Inner.GhostPreviewVisible || Inner.GhostNodeCount == 0)))
                Inner.ResetCamera(DefYaw, DefPitch, DefDist, DefTarget);
            return;
        }
        Inner.ResetCamera(DefYaw, DefPitch, DefDist, DefTarget);
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    { base.OnPointerPressed(e); if (!ReferenceEquals(e.Source, this)) return; _drag = true; _moved = false; _d0 = _d1 = e.GetPosition(this); }
    protected override void OnPointerMoved(PointerEventArgs e)
    { base.OnPointerMoved(e); if (!ReferenceEquals(e.Source, this) || !_drag) return; var p = e.GetPosition(this); var v = p - _d0;
      if (!_moved && v.X * v.X + v.Y * v.Y > 16) _moved = true; if (_moved) OrbitBy((float)((_d1.X - p.X) * 0.008), (float)((p.Y - _d1.Y) * 0.008)); _d1 = p; }
    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    { base.OnPointerReleased(e); if (!ReferenceEquals(e.Source, this)) return; bool ok = _drag && !_moved; _drag = _moved = false;
      if (ok && Bounds is { Width: > 1, Height: > 1 }) { var p = e.GetPosition(this); _ = PickAtScreenPoint(p.X, p.Y, Bounds.Width, Bounds.Height); } }
    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e) { base.OnPointerCaptureLost(e); if (ReferenceEquals(e.Source, this)) _drag = _moved = false; }
    protected override void OnPointerWheelChanged(PointerWheelEventArgs e) { base.OnPointerWheelChanged(e); if (ReferenceEquals(e.Source, this) && e.Delta.Y != 0) ZoomBy(e.Delta.Y > 0 ? 0.88f : 1.14f); }
}
