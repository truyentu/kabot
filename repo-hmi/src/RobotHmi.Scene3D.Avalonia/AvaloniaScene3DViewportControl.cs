using System.Numerics;
using System.Runtime.InteropServices;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Immutable;
using Avalonia.OpenGL;
using Avalonia.OpenGL.Controls;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Scene3D.Avalonia;

/// <summary>
/// Shared cross-platform Avalonia OpenGL 3D Digital Twin viewport implementing IScene3DViewportAdapter over RobotHmi.Scene3D.Core.
/// Supports OpenGL 150 + GLES 300 Blinn-Phong 7-STL robots, E1 positioner, CAD workpiece, Ghost FK preview,
/// workspace zone overlay preservation (F058 fail-closed clear on disconnect), GPU OFF suspend mode, 2D fallback, and 0 unsafe / 0 P/Invoke.
/// </summary>
public sealed class AvaloniaScene3DViewportControl : OpenGlControlBase, IScene3DViewportAdapter, IDisposable
{
    public const int VertexFloatStride = Scene3DProceduralMeshBuilder.VertexFloatStride;
    private const int GlLines = 0x0001, GlDynamicDraw = 0x88E8;
    private static readonly IImmutableBrush FallbackBg = new ImmutableSolidColorBrush(Color.FromRgb(0x12, 0x17, 0x20));
    private static readonly ImmutablePen NodePen = new(new ImmutableSolidColorBrush(Color.FromRgb(0x38, 0xBD, 0xF8)), 2.0);
    private static readonly ImmutablePen EnvPen = new(new ImmutableSolidColorBrush(Color.FromRgb(0x22, 0xD3, 0xEE)), 2.5);
    private static readonly ImmutablePen HlPen = new(new ImmutableSolidColorBrush(Color.FromRgb(0xFF, 0xB7, 0x03)), 3.0);
    private static readonly ImmutablePen GhostPen = new(new ImmutableSolidColorBrush(Color.FromRgb(0x38, 0xDA, 0xF5)), 2.5);
    private static readonly ImmutablePen SeamPen = new(Brushes.OrangeRed, 2.0);
    private static readonly ImmutablePen BonePen = new(new ImmutableSolidColorBrush(Color.FromRgb(0xEB, 0x6A, 0x0A)), 3.0);

    private readonly object _sync = new();
    private readonly Scene3DCameraRig _camera = new();
    private readonly Dictionary<string, SceneNodeSnapshot> _nodesById = new(StringComparer.Ordinal);
    private readonly Dictionary<string, WeldSeamTrail3D> _seamsByNodeId = new(StringComparer.Ordinal);
    private readonly Dictionary<string, double[]> _trailSpeedsBySeamId = new(StringComparer.Ordinal);
    private readonly Dictionary<string, TriangleMesh3D> _meshesByKey = new(StringComparer.Ordinal);
    private readonly Dictionary<string, TriangleMesh3D> _linkMeshesByKey = new(StringComparer.Ordinal);
    private readonly HashSet<string> _highlightedNodeIds = new(StringComparer.Ordinal);
    private readonly List<SceneNodeSnapshot> _ghostNodes = [];
    private string[]? _robotChainOrder;
    private string? _robotModelName;
    private SourceSpanDto _activeSpan = SourceSpanDto.Empty;
    private Scene3DLayerVisibility _layers = Scene3DLayerVisibility.Default;
    private Scene3DTrailColorMode _trailColorMode = Scene3DTrailColorMode.ProcessState;
    private float[] _triBuffer = [], _lineBuffer = [];
    private int _shaderProgram, _vao, _vbo, _lastGlWidth, _lastGlHeight, _stlRobotLinks, _syncedObbCount, _syncedSeamCount, _syncedEnvCount;
    private ulong _lastFrameSeq, _lastSceneRev;
    private float _lastYaw, _lastPitch, _lastDist;
    private Vector3 _lastTarget;
    private bool _glDirty = true, _dragging, _dragMoved, _dragPan, _dragPick, _usingProcRobot, _hasBaseMesh, _preserveZonesOnRobotTick = true;
    private Point _dragStart, _dragLast;
    private volatile bool _glReady, _renderingSuspended, _disposed;

    public Scene3DCameraPreset CameraPreset => Read(() => _camera.Preset);
    public float YawRad { get => Read(() => _camera.YawRad); set => Mutate(() => _camera.YawRad = value, notify: true); }
    public float PitchRad { get => Read(() => _camera.PitchRad); set => Mutate(() => _camera.PitchRad = value, notify: true); }
    public float DistanceMm { get => Read(() => _camera.DistanceMm); set => Mutate(() => _camera.DistanceMm = value, notify: true); }
    public Vector3 CameraTargetMm { get => Read(() => _camera.TargetMm); set => Mutate(() => _camera.TargetMm = value, notify: true); }
    public float MinCameraDistanceMm { get => Read(() => _camera.MinDistanceMmOverride); set => Mutate(() => { _camera.MinDistanceMmOverride = value; _camera.ZoomByFactor(1f); }, notify: true); }
    public bool ShowRobot { get => Read(() => _layers.ShowRobot); set => MutateLayer(l => l with { ShowRobot = value }); }
    public bool ShowCad { get => Read(() => _layers.ShowCad); set => MutateLayer(l => l with { ShowCad = value }); }
    public bool ShowZones { get => Read(() => _layers.ShowZones); set => MutateLayer(l => l with { ShowZones = value }); }
    public bool ShowPath { get => Read(() => _layers.ShowPath); set => MutateLayer(l => l with { ShowPath = value }); }
    public bool ShowSeams { get => ShowPath; set => ShowPath = value; }
    public bool ShowEnvelope { get => Read(() => _layers.ShowEnvelope); set => MutateLayer(l => l with { ShowEnvelope = value }); }
    public bool ShowCollision { get => Read(() => _layers.ShowCollision); set => MutateLayer(l => l with { ShowCollision = value }); }
    public bool ShowFrames { get => Read(() => _layers.ShowFrames); set => MutateLayer(l => l with { ShowFrames = value }); }
    public bool ShowFloorGrid { get => Read(() => _layers.ShowFloorGrid); set => MutateLayer(l => l with { ShowFloorGrid = value }); }
    public bool GhostPreviewVisible { get => Read(() => _layers.ShowGhost); set => MutateLayer(l => l with { ShowGhost = value }); }
    public bool PreserveWorkspaceZonesOnRobotTick { get => Read(() => _preserveZonesOnRobotTick); set { lock (_sync) if (!_disposed) _preserveZonesOnRobotTick = value; } }
    public bool RenderingSuspended
    {
        get => _renderingSuspended;
        set { lock (_sync) { if (_disposed || _renderingSuspended == value) return; _renderingSuspended = value; _glDirty = true; } RequestRedrawSafe(true); NotifyViewChanged(); }
    }
    public Scene3DTrailColorMode TrailColorMode
    {
        get => Read(() => _trailColorMode);
        set { if (!Enum.IsDefined(value)) return; lock (_sync) { if (_disposed || _trailColorMode == value) return; _trailColorMode = value; _glDirty = true; } RequestRedrawSafe(); NotifyViewChanged(); }
    }
    public bool IsOpenGlInitialized => _glReady;
    public int LastTriangleVertexCount => Read(() => _triBuffer.Length / VertexFloatStride);
    public int LastLineVertexCount => Read(() => _lineBuffer.Length / VertexFloatStride);
    public bool UsingProceduralRobotGeometry => Read(() => _usingProcRobot);
    public string? ActiveRobotModelName => Read(() => _robotModelName);
    public int RenderedRobotStlLinkCount => Read(() => _stlRobotLinks);
    public bool HasBaseMeshRendered => Read(() => _hasBaseMesh);
    public ulong LastFrameSequence => Read(() => _lastFrameSeq);
    public ulong LastSceneRevision => Read(() => _lastSceneRev);
    public int RenderedNodeCount => Read(() => _nodesById.Count);
    public int GhostNodeCount => Read(() => _ghostNodes.Count);
    public int RegisteredMeshCount => Read(() => _meshesByKey.Count + _linkMeshesByKey.Count);
    public int SyncedObbCount => Read(() => _syncedObbCount);
    public int SyncedSeamCount => Read(() => _syncedSeamCount);
    public int SyncedEnvelopeCount => Read(() => _syncedEnvCount);
    public bool HasRobotNodes => Read(() => _nodesById.Keys.Any(k => k.StartsWith("robot:", StringComparison.Ordinal)));
    public SourceSpanDto ActiveHighlightSpan => Read(() => _activeSpan);
    public IReadOnlyCollection<string> HighlightedNodeIds => Read<IReadOnlyCollection<string>>(() => [.. _highlightedNodeIds]);
    public event EventHandler<ScenePickEventArgs>? EntityPicked;
    public event EventHandler? ViewChanged;

    public AvaloniaScene3DViewportControl() { Focusable = true; ClipToBounds = true; MinWidth = 240; MinHeight = 180; }

    public void SetCameraPreset(Scene3DCameraPreset preset) => Mutate(() =>
    { Vec3d? tcp = _nodesById.TryGetValue("robot:tcp", out var t) ? t.WorldTransform.P : null; var (bMin, bMax) = preset == Scene3DCameraPreset.Fit ? Scene3DBufferComposer.ComputeSceneBounds(BuildComposeInputLocked()) : (null, null); _camera.ApplyPreset(preset, tcp, bMin, bMax); }, notify: true);
    public void ResetCamera(float yawRad = Scene3DCameraRig.DefaultYawRad, float pitchRad = Scene3DCameraRig.DefaultPitchRad, float distanceMm = Scene3DCameraRig.DefaultDistanceMm, Vector3? targetMm = null) =>
        Mutate(() => _camera.ResetTo(yawRad, pitchRad, distanceMm, targetMm ?? Scene3DCameraRig.DefaultTargetMm), notify: true);
    public void OrbitByPixels(double dx, double dy) => Mutate(() => _camera.OrbitByPixels(dx, dy), notify: true);
    public void OrbitByRadians(float deltaYawRad, float deltaPitchRad) => Mutate(() => _camera.OrbitByRadians(deltaYawRad, deltaPitchRad), notify: true);
    public void PanByPixels(double dx, double dy, double viewportHeight) => Mutate(() => _camera.PanByPixels(dx, dy, viewportHeight), notify: true);
    public void ZoomByWheel(double deltaY) => Mutate(() => _camera.ZoomByWheel(deltaY), notify: true);
    public void ZoomByFactor(float factor) => Mutate(() => _camera.ZoomByFactor(factor), notify: true);

    public void RegisterCadMesh(string meshKey, TriangleMesh3D mesh)
    { if (string.IsNullOrWhiteSpace(meshKey)) throw new ArgumentException("MeshKey required.", nameof(meshKey)); ArgumentNullException.ThrowIfNull(mesh); Mutate(() => _meshesByKey[meshKey] = mesh); }
    public void RegisterMesh(string meshKey, TriangleMesh3D mesh) => RegisterCadMesh(meshKey, mesh);
    public void SetRobotLinkMeshes(IReadOnlyDictionary<string, TriangleMesh3D>? meshes) => Mutate(() =>
    {
        _linkMeshesByKey.Clear();
        if (meshes is null) return;
        foreach (var kv in meshes)
            if (!string.IsNullOrWhiteSpace(kv.Key) && kv.Value is not null) _linkMeshesByKey[kv.Key] = kv.Value;
    });
    public void SetRobotVisualProfile(string? robotModelName) => Mutate(() => _robotModelName = string.IsNullOrWhiteSpace(robotModelName) ? null : robotModelName.Trim());
    public void SetRobotChainOrder(IReadOnlyList<string>? jointNodeIds) => Mutate(() => _robotChainOrder = jointNodeIds is { Count: > 0 } ? [.. jointNodeIds] : null, redraw: false);
    public void SetTrailSpeeds(string seamId, IReadOnlyList<double>? speedsMmPerSec)
    { if (!string.IsNullOrWhiteSpace(seamId)) Mutate(() => { if (speedsMmPerSec is null || speedsMmPerSec.Count == 0) _trailSpeedsBySeamId.Remove(seamId); else _trailSpeedsBySeamId[seamId] = [.. speedsMmPerSec]; }, redraw: false); }
    public void SetGhostNodes(IEnumerable<SceneNodeSnapshot>? nodes) => Mutate(() =>
    {
        _ghostNodes.Clear();
        if (nodes is null) return;
        var seen = new Dictionary<string, int>(StringComparer.Ordinal);
        foreach (var n in nodes)
        {
            if (!Scene3DBufferComposer.IsValidFiniteNode(n) || string.IsNullOrEmpty(n.NodeId)) continue;
            if (seen.TryGetValue(n.NodeId, out int idx)) _ghostNodes[idx] = n;
            else { seen[n.NodeId] = _ghostNodes.Count; _ghostNodes.Add(n); }
        }
    }, notify: true);
    public void ClearGhostNodes() => SetGhostNodes(null);
    public void SetGhostFromFk(FkResult3D? fk) => SetGhostNodes(fk is null ? null : Scene3DBufferComposer.BuildGhostNodesFromFk(fk));
    public void UpsertZoneOverlayNodes(IEnumerable<SceneNodeSnapshot>? zoneNodes) => Mutate(() =>
    {
        foreach (var k in _nodesById.Keys.Where(Scene3DBufferComposer.IsZoneOverlayNode).ToList()) _nodesById.Remove(k);
        if (zoneNodes is not null)
            foreach (var z in zoneNodes)
                if (Scene3DBufferComposer.IsValidFiniteNode(z) && !string.IsNullOrEmpty(z.NodeId)) _nodesById[z.NodeId] = z;
        _syncedObbCount = CountObbNodesLocked();
        RecomputeHighlightsLocked();
    }, notify: true);

    public void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph)
    {
        var g = graph;
        Mutate(() =>
        {
            _lastFrameSeq = g.FrameSequence; _lastSceneRev = g.SceneRevision; _syncedEnvCount = g.PoseEnvelopes?.Count ?? 0;
            _seamsByNodeId.Clear();
            if (g.WeldSeamTrails is not null)
                foreach (var t in g.WeldSeamTrails)
                    if (t is not null && !string.IsNullOrEmpty(t.SeamId) && t.PointsBaseMm is { Count: >= 2 }) _seamsByNodeId[$"seam:{t.SeamId}"] = t;
            _syncedSeamCount = _seamsByNodeId.Count;
            if (g.RemovedNodeIds is not null)
                foreach (var rem in g.RemovedNodeIds) if (!string.IsNullOrEmpty(rem)) _nodesById.Remove(rem);
            var activeIds = new HashSet<string>(StringComparer.Ordinal);
            if (g.Nodes is not null)
                foreach (var n in g.Nodes)
                    if (Scene3DBufferComposer.IsValidFiniteNode(n) && !string.IsNullOrEmpty(n.NodeId)) { activeIds.Add(n.NodeId); _nodesById[n.NodeId] = n; }
            int obbCount = g.Obbs?.Count ?? 0;
            bool keepZones = _preserveZonesOnRobotTick && obbCount == 0 && activeIds.Count > 0;
            foreach (var stale in _nodesById.Keys.Where(id => !activeIds.Contains(id) && !(keepZones && Scene3DBufferComposer.IsZoneOverlayNode(id))).ToList())
                _nodesById.Remove(stale);
            _syncedObbCount = obbCount > 0 ? obbCount : CountObbNodesLocked();
            RecomputeHighlightsLocked();
        }, notify: true);
    }
    public void SetHighlightSpan(in SourceSpanDto activeSpan) { var s = activeSpan; Mutate(() => { _activeSpan = s; RecomputeHighlightsLocked(); }, notify: true); }

    public ScenePickEventArgs? PickAtScreenPoint(double screenX, double screenY, double viewportWidth, double viewportHeight)
    {
        if (!double.IsFinite(screenX + screenY + viewportWidth + viewportHeight) ||
            viewportWidth is <= 1.0 or > 1e6 || viewportHeight is <= 1.0 or > 1e6 || Math.Abs(screenX) > 1e6 || Math.Abs(screenY) > 1e6) return null;
        ScenePickEventArgs? best = null; double bestDist = double.PositiveInfinity;
        lock (_sync)
        {
            if (_disposed || _renderingSuspended) return null;
            var (rayOrigin, rayDir) = _camera.BuildWorldPickRay(screenX, screenY, viewportWidth, viewportHeight);
            var layers = _layers;
            foreach (var node in _nodesById.Values)
            {
                if (!Scene3DBufferComposer.IsValidFiniteNode(node) || !Scene3DBufferComposer.IsNodeVisible(node, in layers) ||
                    !Scene3DBufferComposer.TryIntersectNode(node, rayOrigin, rayDir, out double dist, out var hitPt, out var hitNrm) || dist >= bestDist) continue;
                bestDist = dist;
                best = new ScenePickEventArgs(node.NodeId, Scene3DBufferComposer.MapPickKind(node.Kind), hitPt, hitNrm, -1, node.Tag, Scene3DBufferComposer.BuildSpanForNode(node, _seamsByNodeId));
            }
        }
        if (best is not null) EntityPicked?.Invoke(this, best);
        return best;
    }

    public (float[] Triangles, float[] Lines) RebuildSceneBuffersForTest(double width, double height)
    {
        double w = double.IsFinite(width) && width > 1.0 ? width : 800.0, h = double.IsFinite(height) && height > 1.0 ? height : 600.0;
        lock (_sync)
        {
            if (_disposed || _renderingSuspended) return ([], []);
            RebuildProjectedBuffersLocked(_camera.ComputeViewProj(w, h)); _glDirty = false;
            return ([.. _triBuffer], [.. _lineBuffer]);
        }
    }
    public IReadOnlyList<Vec3d> GetRenderedRobotArmChain() => Read<IReadOnlyList<Vec3d>>(() => _disposed ? [] : Scene3DBufferComposer.CollectRobotArmChain(_nodesById, _robotChainOrder));
    public bool TryGetNodeTransform(string nodeId, out RigidTransform3d transform)
    {
        if (!string.IsNullOrEmpty(nodeId)) { lock (_sync) if (!_disposed && _nodesById.TryGetValue(nodeId, out var n)) { transform = n.WorldTransform; return true; } }
        transform = default; return false;
    }
    public (Vector3 Right, Vector3 Up, Vector3 Forward, Matrix4x4 ViewProj) GetOverlayCameraState(double width, double height) => Read(() => _camera.GetOverlayCameraState(width, height));
    public bool ProjectWorldPoint(Vec3d worldPt, Matrix4x4 vp, double width, double height, out Point screen) => _camera.ProjectToScreen(worldPt, vp, width, height, out screen);

    public IReadOnlyList<ViewportLabelAnchor3D> GetLabelAnchorsSnapshot()
    {
        var list = new List<ViewportLabelAnchor3D>(16);
        lock (_sync)
        {
            if (_disposed || _renderingSuspended) return list;
            if (_layers.ShowRobot && _layers.ShowFrames && _nodesById.TryGetValue("robot:tcp", out var tcp)) list.Add(new(tcp.WorldTransform.P, "TCP", Color.FromRgb(0x38, 0xBD, 0xF8), tcp.NodeId));
            if (_layers.ShowCad && _nodesById.TryGetValue("cad:workpiece", out var wp)) list.Add(new(wp.WorldTransform.P, "Workpiece", Color.FromRgb(0xE2, 0xE8, 0xF0), wp.NodeId));
            if (_layers.ShowZones || _layers.ShowCollision)
            {
                int vCnt = 0;
                foreach (var n in _nodesById.Values.OrderBy(x => x.NodeId, StringComparer.Ordinal))
                    if (Scene3DBufferComposer.IsNodeVisible(n, in _layers) && n.Kind is SceneNodeKind.WorkspaceZone or SceneNodeKind.Obstacle && n.MeshKey == "VIOLATION")
                    { list.Add(new(n.WorldTransform.P, $"VIOLATION:{n.NodeId}", Color.FromRgb(0xFF, 0x52, 0x52), n.NodeId)); if (++vCnt >= 4) break; }
            }
            if (_layers.ShowPath && _trailColorMode != Scene3DTrailColorMode.Off)
            {
                int sCnt = 0;
                foreach (var kv in _seamsByNodeId.OrderBy(k => k.Value.SeamId, StringComparer.Ordinal))
                {
                    if (string.Equals(kv.Value.SeamId, "live_tcp_trail", StringComparison.Ordinal) || kv.Value.PointsBaseMm.Count == 0) continue;
                    list.Add(new(kv.Value.PointsBaseMm[kv.Value.PointsBaseMm.Count / 2], kv.Value.SeamId, kv.Value.ArcActive ? Color.FromRgb(0xFF, 0x6B, 0x35) : Color.FromRgb(0xFD, 0xBA, 0x74), kv.Key));
                    if (++sCnt >= 12) break;
                }
            }
        }
        return list;
    }

    public void Dispose()
    {
        lock (_sync) { if (_disposed) return; _disposed = true; _nodesById.Clear(); _seamsByNodeId.Clear(); _trailSpeedsBySeamId.Clear(); _meshesByKey.Clear(); _linkMeshesByKey.Clear(); _highlightedNodeIds.Clear(); _ghostNodes.Clear(); _robotModelName = null; _activeSpan = SourceSpanDto.Empty; _stlRobotLinks = _syncedObbCount = _syncedSeamCount = _syncedEnvCount = 0; _hasBaseMesh = _usingProcRobot = false; _triBuffer = []; _lineBuffer = []; }
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e); var p = e.GetCurrentPoint(this).Properties;
        _dragging = p.IsLeftButtonPressed || p.IsRightButtonPressed || p.IsMiddleButtonPressed;
        _dragMoved = false; _dragPan = p.IsMiddleButtonPressed || e.KeyModifiers.HasFlag(KeyModifiers.Shift); _dragPick = p.IsLeftButtonPressed && !_dragPan;
        _dragStart = _dragLast = e.GetPosition(this); if (_dragging) e.Pointer.Capture(this);
    }
    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e); if (!_dragging) return;
        var p = e.GetCurrentPoint(this).Properties; if (!p.IsLeftButtonPressed && !p.IsRightButtonPressed && !p.IsMiddleButtonPressed) { _dragging = false; return; }
        var pt = e.GetPosition(this); double ox = pt.X - _dragStart.X, oy = pt.Y - _dragStart.Y;
        if (!_dragMoved && ox * ox + oy * oy > 9.0) _dragMoved = true;
        if (_dragMoved) { double dx = pt.X - _dragLast.X, dy = pt.Y - _dragLast.Y; if (_dragPan) PanByPixels(dx, dy, Math.Max(1.0, Bounds.Height)); else OrbitByPixels(dx, dy); }
        _dragLast = pt;
    }
    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e); bool pick = _dragging && !_dragMoved && _dragPick; _dragging = false;
        if (ReferenceEquals(e.Pointer.Captured, this)) e.Pointer.Capture(null);
        if (pick && Bounds.Width > 1.0 && Bounds.Height > 1.0) { var pt = e.GetPosition(this); _ = PickAtScreenPoint(pt.X, pt.Y, Bounds.Width, Bounds.Height); }
    }
    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e) { base.OnPointerCaptureLost(e); _dragging = false; }
    protected override void OnPointerWheelChanged(PointerWheelEventArgs e) { base.OnPointerWheelChanged(e); ZoomByWheel(e.Delta.Y); e.Handled = true; }

    protected override void OnOpenGlInit(GlInterface gl)
    {
        base.OnOpenGlInit(gl);
        bool es = gl.ContextInfo.Version.Type == GlProfileType.OpenGLES;
        string vsHdr = es ? "#version 300 es\n" : "#version 150\n", fsHdr = es ? "#version 300 es\nprecision mediump float;\n" : "#version 150\n";
        const string vsBody = "in vec4 aPos;in vec3 aNrm;in vec3 aCol;out vec3 vNrm;out vec3 vCol;void main(){gl_Position=aPos;vNrm=aNrm;vCol=aCol;}\n";
        const string fsBody = "in vec3 vNrm;in vec3 vCol;out vec4 fragColor;void main(){float nl=length(vNrm);if(nl<0.01){fragColor=vec4(vCol,1.0);return;}vec3 n=vNrm/nl;vec3 l1=normalize(vec3(0.42,0.55,0.72));vec3 l2=normalize(vec3(-0.55,-0.40,0.50));float ndl1=dot(n,l1);float d1=max(ndl1,0.0)+0.30*max(-ndl1,0.0);float d2=max(dot(n,l2),0.0);vec3 h1=normalize(l1+vec3(0.0,0.0,1.0));float sp=pow(max(dot(n,h1),0.0),28.0)*0.22;fragColor=vec4(clamp(vCol*(0.32+0.58*d1+0.22*d2)+vec3(sp),0.0,1.0),1.0);}\n";
        int vs = gl.CreateShader(GlConsts.GL_VERTEX_SHADER), fs = gl.CreateShader(GlConsts.GL_FRAGMENT_SHADER);
        if (!string.IsNullOrEmpty(gl.CompileShaderAndGetError(vs, vsHdr + vsBody)) || !string.IsNullOrEmpty(gl.CompileShaderAndGetError(fs, fsHdr + fsBody))) { gl.DeleteShader(vs); gl.DeleteShader(fs); return; }
        int prog = gl.CreateProgram(); gl.AttachShader(prog, vs); gl.AttachShader(prog, fs);
        gl.BindAttribLocationString(prog, 0, "aPos"); gl.BindAttribLocationString(prog, 1, "aNrm"); gl.BindAttribLocationString(prog, 2, "aCol");
        string? err = gl.LinkProgramAndGetError(prog); gl.DeleteShader(vs); gl.DeleteShader(fs);
        if (!string.IsNullOrEmpty(err)) { gl.DeleteProgram(prog); return; }
        _shaderProgram = prog; _vbo = gl.GenBuffer();
        if (gl.IsGenVertexArraysAvailable && gl.IsBindVertexArrayAvailable) _vao = gl.GenVertexArray();
        _glReady = true;
    }
    protected override void OnOpenGlDeinit(GlInterface gl)
    {
        if (_vbo != 0) { gl.DeleteBuffer(_vbo); _vbo = 0; }
        if (_vao != 0 && gl.IsDeleteVertexArraysAvailable) { gl.DeleteVertexArray(_vao); _vao = 0; }
        if (_shaderProgram != 0) { gl.DeleteProgram(_shaderProgram); _shaderProgram = 0; }
        _glReady = false; lock (_sync) _glDirty = true; base.OnOpenGlDeinit(gl);
    }
    protected override void OnOpenGlRender(GlInterface gl, int fb)
    {
        double scale = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1.0;
        int w = Math.Max(1, (int)Math.Round(Bounds.Width * scale)), h = Math.Max(1, (int)Math.Round(Bounds.Height * scale));
        gl.Viewport(0, 0, w, h); gl.ClearColor(0.08f, 0.10f, 0.14f, 1.0f); gl.Clear(GlConsts.GL_COLOR_BUFFER_BIT | GlConsts.GL_DEPTH_BUFFER_BIT);
        if (!_glReady || _shaderProgram == 0 || _vbo == 0 || _disposed) return;
        float[] tris, lines;
        lock (_sync)
        {
            if (_disposed || _renderingSuspended) return;
            if (_glDirty || w != _lastGlWidth || h != _lastGlHeight || _camera.YawRad != _lastYaw || _camera.PitchRad != _lastPitch || _camera.DistanceMm != _lastDist || _camera.TargetMm != _lastTarget)
            {
                RebuildProjectedBuffersLocked(_camera.ComputeViewProj(w, h));
                _lastGlWidth = w; _lastGlHeight = h; _lastYaw = _camera.YawRad; _lastPitch = _camera.PitchRad; _lastDist = _camera.DistanceMm; _lastTarget = _camera.TargetMm; _glDirty = false;
            }
            tris = _triBuffer; lines = _lineBuffer;
        }
        gl.Enable(GlConsts.GL_DEPTH_TEST); gl.DepthFunc(GlConsts.GL_LESS); gl.UseProgram(_shaderProgram);
        if (_vao != 0 && gl.IsBindVertexArrayAvailable) gl.BindVertexArray(_vao);
        gl.BindBuffer(GlConsts.GL_ARRAY_BUFFER, _vbo);
        DrawManagedVertexArray(gl, GlConsts.GL_TRIANGLES, tris); DrawManagedVertexArray(gl, GlLines, lines);
    }

    public override void Render(DrawingContext context)
    {
        base.Render(context);
        if (_glReady || Bounds.Width <= 1.0 || Bounds.Height <= 1.0) return;
        context.FillRectangle(FallbackBg, new Rect(Bounds.Size));
        lock (_sync)
        {
            if (_disposed || _renderingSuspended) return;
            var vp = _camera.ComputeViewProj(Bounds.Width, Bounds.Height);
            void DrawSeg(Vec3d p0, Vec3d p1, IPen pen) { if (_camera.ProjectToScreen(p0, vp, Bounds.Width, Bounds.Height, out var a) && _camera.ProjectToScreen(p1, vp, Bounds.Width, Bounds.Height, out var b)) context.DrawLine(pen, a, b); }
            var chain = _layers.ShowRobot ? Scene3DBufferComposer.CollectRobotArmChain(_nodesById, _robotChainOrder) : [];
            for (int i = 0; i + 1 < chain.Count; i++) DrawSeg(chain[i], chain[i + 1], BonePen);
            foreach (var n in _nodesById.Values)
                if (Scene3DBufferComposer.IsNodeVisible(n, in _layers) && _camera.ProjectToScreen(n.WorldTransform.P, vp, Bounds.Width, Bounds.Height, out var p2))
                { var pen = _highlightedNodeIds.Contains(n.NodeId) ? HlPen : (n.Kind == SceneNodeKind.PoseEnvelope ? EnvPen : NodePen); context.DrawEllipse(pen.Brush, pen, p2, 5.0, 5.0); }
            if (_layers.ShowGhost)
                foreach (var g in _ghostNodes)
                    if (_camera.ProjectToScreen(g.WorldTransform.P, vp, Bounds.Width, Bounds.Height, out var pg)) context.DrawEllipse(GhostPen.Brush, GhostPen, pg, 5.5, 5.5);
            if (_layers.ShowPath && _trailColorMode != Scene3DTrailColorMode.Off)
                foreach (var kv in _seamsByNodeId)
                {
                    var pen = _highlightedNodeIds.Contains(kv.Key) ? HlPen : (kv.Value.SourceSpanNodeId == "dry_run" && !kv.Value.ArcActive ? EnvPen : SeamPen);
                    for (int i = 0; i + 1 < kv.Value.PointsBaseMm.Count; i++) DrawSeg(kv.Value.PointsBaseMm[i], kv.Value.PointsBaseMm[i + 1], pen);
                }
        }
    }

    private static void DrawManagedVertexArray(GlInterface gl, int mode, float[] data)
    {
        if (data.Length < VertexFloatStride) return;
        const int stride = VertexFloatStride * sizeof(float);
        var pin = GCHandle.Alloc(data, GCHandleType.Pinned);
        try
        {
            gl.BufferData(GlConsts.GL_ARRAY_BUFFER, (IntPtr)(data.Length * sizeof(float)), pin.AddrOfPinnedObject(), GlDynamicDraw);
            gl.EnableVertexAttribArray(0); gl.VertexAttribPointer(0, 4, GlConsts.GL_FLOAT, 0, stride, IntPtr.Zero);
            gl.EnableVertexAttribArray(1); gl.VertexAttribPointer(1, 3, GlConsts.GL_FLOAT, 0, stride, (IntPtr)(4 * sizeof(float)));
            gl.EnableVertexAttribArray(2); gl.VertexAttribPointer(2, 3, GlConsts.GL_FLOAT, 0, stride, (IntPtr)(7 * sizeof(float)));
            gl.DrawArrays(mode, 0, (IntPtr)(data.Length / VertexFloatStride));
        }
        finally { pin.Free(); }
    }

    private Scene3DComposeInput BuildComposeInputLocked() => new(_nodesById, _seamsByNodeId, _trailSpeedsBySeamId, _meshesByKey, _linkMeshesByKey, _highlightedNodeIds, _ghostNodes, _robotChainOrder, _robotModelName, _layers, _trailColorMode);
    private void RebuildProjectedBuffersLocked(Matrix4x4 vp) { var input = BuildComposeInputLocked(); var c = Scene3DBufferComposer.Compose(in input, vp); _triBuffer = c.Triangles; _lineBuffer = c.Lines; _stlRobotLinks = c.Metrics.RenderedRobotStlLinkCount; _hasBaseMesh = c.Metrics.HasBaseMeshRendered; _usingProcRobot = c.Metrics.UsingProceduralRobotGeometry; }
    private int CountObbNodesLocked() => _nodesById.Values.Count(n => n.Kind is SceneNodeKind.WorkspaceZone or SceneNodeKind.Obstacle);
    private void RecomputeHighlightsLocked() { _highlightedNodeIds.Clear(); string nid = _activeSpan.NodeId ?? ""; foreach (var n in _nodesById.Values) if (n.Highlighted || (!string.IsNullOrEmpty(nid) && string.Equals(n.Tag, nid, StringComparison.Ordinal))) _highlightedNodeIds.Add(n.NodeId); }
    private T Read<T>(Func<T> getter) { lock (_sync) return getter(); }
    private void Mutate(Action action, bool redraw = true, bool notify = false) { lock (_sync) { if (_disposed) return; action(); _glDirty = true; } if (redraw) RequestRedrawSafe(); if (notify) NotifyViewChanged(); }
    private void MutateLayer(Func<Scene3DLayerVisibility, Scene3DLayerVisibility> update) { lock (_sync) { if (_disposed) return; var next = update(_layers); if (_layers == next) return; _layers = next; _glDirty = true; } RequestRedrawSafe(); NotifyViewChanged(); }
    private void NotifyViewChanged() { if (!_disposed) ViewChanged?.Invoke(this, EventArgs.Empty); }
    private void RequestRedrawSafe(bool forceEvenIfSuspended = false)
    { if (_disposed || (!forceEvenIfSuspended && _renderingSuspended)) return; if (Dispatcher.UIThread.CheckAccess()) RequestNextFrameRendering(); else Dispatcher.UIThread.Post(() => { if (!_disposed && (forceEvenIfSuspended || !_renderingSuspended)) RequestNextFrameRendering(); }); }
}
