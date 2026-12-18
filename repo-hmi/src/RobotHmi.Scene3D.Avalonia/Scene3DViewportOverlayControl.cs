using System.Globalization;
using System.Numerics;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Immutable;
using Avalonia.Rendering;
using Avalonia.Threading;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Scene3D.Avalonia;

public readonly record struct ViewportLabelAnchor3D(Vec3d WorldPosMm, string Text, Color Color, string NodeId);
public readonly record struct PlacedViewportLabel(Rect Bounds, string Text, Color Color, string NodeId);
public readonly record struct ViewCubeFaceHit(Scene3DCameraPreset Preset, string Label, Color Fill, Point[] Polygon, double NDotV, bool ShowLabel);

/// <summary>
/// Pure Avalonia 2D high-DPI overlay above AvaloniaScene3DViewportControl (win-x64 + linux-x64, 0 WPF, 0 unsafe):
/// 1) Normal-culled interactive ViewCube (hides grazing labels nDotV <= 0.28; ICustomHitTest passes outside clicks through),
/// 2) Deterministic spiral AABB anti-overlap 3D pill labels avoiding ViewCube overlap and auto-hiding when viewport RenderingSuspended is true (D2=A).
/// </summary>
public sealed class Scene3DViewportOverlayControl : Control, ICustomHitTest
{
    public const double ViewCubeRadiusPx = 23.0, ViewCubeLabelNormalCutoff = 0.28, ViewCubeReserveWidth = 96.0, ViewCubeReserveHeight = 92.0;
    private static readonly IImmutableBrush LabelBg = new ImmutableSolidColorBrush(Color.FromArgb(0xE0, 0x10, 0x18, 0x24));
    private static readonly ImmutablePen LabelBorderPen = new(new ImmutableSolidColorBrush(Color.FromArgb(0x99, 0x64, 0x74, 0x8B)), 1.0);
    private static readonly ImmutablePen CubeBorderPen = new(new ImmutableSolidColorBrush(Color.FromRgb(0x97, 0xB0, 0xC0)), 1.1);
    private static readonly Typeface BoldFace = new(FontFamily.Default, FontStyle.Normal, FontWeight.Bold);
    private static readonly Vector3[] CubeVerts = [new(-1, -1, -1), new(1, -1, -1), new(1, 1, -1), new(-1, 1, -1), new(-1, -1, 1), new(1, -1, 1), new(1, 1, 1), new(-1, 1, 1)];
    private static readonly (int[] Idx, string Lbl, Scene3DCameraPreset Preset, Vector3 N, Color Fill)[] CubeFaces =
    [
        ([4, 5, 6, 7], "TOP", Scene3DCameraPreset.TopXY, Vector3.UnitZ, Color.FromRgb(0x4E, 0x64, 0x73)),
        ([0, 3, 2, 1], "BTM", Scene3DCameraPreset.Perspective, -Vector3.UnitZ, Color.FromRgb(0x2B, 0x36, 0x3F)),
        ([1, 2, 6, 5], "FRT", Scene3DCameraPreset.FrontXZ, Vector3.UnitX, Color.FromRgb(0x3E, 0x51, 0x5E)),
        ([3, 0, 4, 7], "BCK", Scene3DCameraPreset.FrontXZ, -Vector3.UnitX, Color.FromRgb(0x32, 0x40, 0x4B)),
        ([2, 3, 7, 6], "RGT", Scene3DCameraPreset.SideYZ, Vector3.UnitY, Color.FromRgb(0x37, 0x48, 0x54)),
        ([0, 1, 5, 4], "LFT", Scene3DCameraPreset.SideYZ, -Vector3.UnitY, Color.FromRgb(0x2F, 0x3D, 0x47))
    ];

    private readonly object _layoutLock = new();
    private volatile AvaloniaScene3DViewportControl? _viewport;
    private ViewCubeFaceHit[] _viewCubeHits = [];
    private PlacedViewportLabel[] _placedLabels = [];
    private volatile bool _showViewCube = true, _showLabels = true;
    private bool _pressedOnCube;

    public bool ShowViewCube { get => _showViewCube; set { if (_showViewCube == value) return; _showViewCube = value; if (!value) { lock (_layoutLock) _viewCubeHits = []; _pressedOnCube = false; } InvalidateSafe(); } }
    public bool ShowLabels { get => _showLabels; set { if (_showLabels == value) return; _showLabels = value; if (!value) lock (_layoutLock) _placedLabels = []; InvalidateSafe(); } }
    public IReadOnlyList<ViewCubeFaceHit> LastViewCubeFaces { get { lock (_layoutLock) return [.. _viewCubeHits]; } }
    public IReadOnlyList<PlacedViewportLabel> LastPlacedLabels { get { lock (_layoutLock) return [.. _placedLabels]; } }
    public event Action<Scene3DCameraPreset>? ViewCubePresetClicked;

    public Scene3DViewportOverlayControl() { ClipToBounds = true; IsHitTestVisible = true; }

    public void Attach(AvaloniaScene3DViewportControl viewport)
    { ArgumentNullException.ThrowIfNull(viewport); Detach(); _viewport = viewport; viewport.ViewChanged += OnViewportChanged; InvalidateSafe(); }

    public void Detach()
    {
        var prev = Interlocked.Exchange(ref _viewport, null);
        if (prev is not null) prev.ViewChanged -= OnViewportChanged;
        lock (_layoutLock) { _viewCubeHits = []; _placedLabels = []; }
        _pressedOnCube = false;
    }

    public bool HitTest(Point point) => _showViewCube && TryHitViewCube(point, out _);

    public bool TryHitViewCube(Point point, out Scene3DCameraPreset preset)
    {
        preset = Scene3DCameraPreset.Perspective;
        if (!_showViewCube || !double.IsFinite(point.X + point.Y)) return false;
        ViewCubeFaceHit[] hits; lock (_layoutLock) hits = _viewCubeHits;
        for (int i = hits.Length - 1; i >= 0; i--)
            if (PointInPolygon(point, hits[i].Polygon)) { preset = hits[i].Preset; return true; }
        return false;
    }

    public bool InvokeViewCubeClickForTest(Point point)
    {
        if (!TryHitViewCube(point, out var preset)) return false;
        _viewport?.SetCameraPreset(preset);
        ViewCubePresetClicked?.Invoke(preset);
        return true;
    }

    public void RebuildLayoutForTest(double width, double height) => RebuildLayout(width, height);

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    { base.OnPointerPressed(e); if (e.GetCurrentPoint(this).Properties.IsLeftButtonPressed && TryHitViewCube(e.GetPosition(this), out _)) { _pressedOnCube = true; e.Pointer.Capture(this); e.Handled = true; } }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    { base.OnPointerReleased(e); if (!_pressedOnCube) return; _pressedOnCube = false; if (ReferenceEquals(e.Pointer.Captured, this)) e.Pointer.Capture(null); InvokeViewCubeClickForTest(e.GetPosition(this)); e.Handled = true; }

    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e) { base.OnPointerCaptureLost(e); _pressedOnCube = false; }
    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e) { base.OnDetachedFromVisualTree(e); _pressedOnCube = false; }

    public override void Render(DrawingContext context)
    {
        base.Render(context);
        RebuildLayout(Bounds.Width, Bounds.Height);
        PlacedViewportLabel[] labels; ViewCubeFaceHit[] faces;
        lock (_layoutLock) { labels = _placedLabels; faces = _viewCubeHits; }
        if (_showLabels)
            foreach (var box in labels)
            {
                context.DrawRectangle(LabelBg, LabelBorderPen, box.Bounds, 3, 3);
                context.DrawText(new FormattedText(box.Text, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, BoldFace, 10.0, new ImmutableSolidColorBrush(box.Color)), new Point(box.Bounds.X + 5, box.Bounds.Y + 2));
            }
        if (_showViewCube)
            foreach (var face in faces)
            {
                var geo = new StreamGeometry();
                using (var gctx = geo.Open()) { gctx.BeginFigure(face.Polygon[0], true); for (int i = 1; i < face.Polygon.Length; i++) gctx.LineTo(face.Polygon[i]); gctx.EndFigure(true); }
                context.DrawGeometry(new ImmutableSolidColorBrush(face.Fill), CubeBorderPen, geo);
                if (!face.ShowLabel) continue;
                double mx = 0, my = 0; foreach (var p in face.Polygon) { mx += p.X; my += p.Y; }
                var ft = new FormattedText(face.Label, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, BoldFace, 8.5, Brushes.White);
                context.DrawText(ft, new Point(mx / face.Polygon.Length - ft.Width * 0.5, my / face.Polygon.Length - ft.Height * 0.5));
            }
    }

    public static List<ViewCubeFaceHit> BuildViewCubeFaces(Vector3 right, Vector3 up, Vector3 forward, double cx, double cy, double radius = ViewCubeRadiusPx)
    {
        float rl2 = right.LengthSquared(), ul2 = up.LengthSquared(), fl2 = forward.LengthSquared();
        if (!double.IsFinite(cx + cy + radius) || radius <= 2.0 || !float.IsFinite(rl2 + ul2 + fl2) || rl2 < 1e-6f || ul2 < 1e-6f || fl2 < 1e-6f)
            return [];
        var r = Vector3.Normalize(right); var u = Vector3.Normalize(up); var f = Vector3.Normalize(forward);
        var proj = new (Point Pt, double Z)[CubeVerts.Length];
        for (int i = 0; i < CubeVerts.Length; i++)
        {
            var v = CubeVerts[i];
            proj[i] = (new Point(cx + Vector3.Dot(v, r) * radius, cy - Vector3.Dot(v, u) * radius), -Vector3.Dot(v, f));
        }
        var list = new List<(ViewCubeFaceHit Hit, double ZAvg)>(6);
        foreach (var def in CubeFaces)
        {
            double nDotV = -Vector3.Dot(def.N, f);
            if (!(nDotV > 0.03)) continue;
            var poly = new Point[def.Idx.Length]; double zAvg = 0;
            for (int k = 0; k < def.Idx.Length; k++) { poly[k] = proj[def.Idx[k]].Pt; zAvg += proj[def.Idx[k]].Z; }
            list.Add((new ViewCubeFaceHit(def.Preset, def.Lbl, def.Fill, poly, nDotV, nDotV > ViewCubeLabelNormalCutoff), zAvg / def.Idx.Length));
        }
        list.Sort((a, b) => a.ZAvg.CompareTo(b.ZAvg));
        return list.ConvertAll(x => x.Hit);
    }

    public static List<PlacedViewportLabel> PlaceLabelsWithoutOverlap(
        IReadOnlyList<(Point Anchor, string Text, Color Color, string NodeId)> candidates,
        double viewportWidth, double viewportHeight, bool reserveViewCube = true)
    {
        ArgumentNullException.ThrowIfNull(candidates);
        var placed = new List<PlacedViewportLabel>(candidates.Count);
        if (!double.IsFinite(viewportWidth + viewportHeight) || viewportWidth < 40.0 || viewportHeight < 40.0) return placed;
        const double th = 17.0, stepY = 23.0;
        var vcZone = new Rect(Math.Max(0, viewportWidth - ViewCubeReserveWidth), 0, ViewCubeReserveWidth, ViewCubeReserveHeight);
        foreach (var item in candidates)
        {
            if (!double.IsFinite(item.Anchor.X + item.Anchor.Y) || string.IsNullOrWhiteSpace(item.Text)) continue;
            string txt = item.Text.Length > 32 ? item.Text[..32] : item.Text;
            double tw = Math.Max(32.0, txt.Length * 6.5 + 12.0), stepX = Math.Max(52.0, tw + 10.0);
            double maxX = Math.Max(6.0, viewportWidth - tw - 6.0), maxY = Math.Max(8.0, viewportHeight - th - 6.0);
            var best = new Rect(Math.Clamp(item.Anchor.X - 4, 6, maxX), Math.Clamp(item.Anchor.Y - 12, 8, maxY), tw, th);
            bool found = false;
            for (int ring = 0; ring <= 4 && !found; ring++)
                for (int dy = -ring; dy <= ring && !found; dy++)
                    for (int dx = -ring; dx <= ring && !found; dx++)
                    {
                        if (ring > 0 && Math.Abs(dx) != ring && Math.Abs(dy) != ring) continue;
                        var cand = new Rect(Math.Clamp(item.Anchor.X + dx * stepX - 4, 6, maxX), Math.Clamp(item.Anchor.Y + dy * stepY - 12, 8, maxY), tw, th);
                        var pad = new Rect(cand.X - 3, cand.Y - 2, cand.Width + 6, cand.Height + 4);
                        if ((!reserveViewCube || !vcZone.Intersects(pad)) && !placed.Any(p => p.Bounds.Intersects(pad))) { best = cand; found = true; }
                    }
            if (!found)
            {
                if (reserveViewCube && vcZone.Intersects(best))
                {
                    var leftTry = new Rect(Math.Max(6.0, vcZone.Left - tw - 6.0), best.Y, tw, th);
                    best = !vcZone.Intersects(leftTry) ? leftTry : new Rect(best.X, Math.Min(maxY, vcZone.Bottom + 4.0), tw, th);
                }
                if ((reserveViewCube && vcZone.Intersects(best)) || placed.Any(p => p.Bounds.Intersects(best))) continue;
            }
            placed.Add(new PlacedViewportLabel(best, txt, item.Color, item.NodeId));
        }
        return placed;
    }

    private void RebuildLayout(double width, double height)
    {
        var vpCtrl = _viewport;
        if (vpCtrl is null || !double.IsFinite(width + height) || width < 80.0 || height < 80.0)
        { lock (_layoutLock) { _viewCubeHits = []; _placedLabels = []; } return; }
        var (r, u, f, vp) = vpCtrl.GetOverlayCameraState(width, height);
        var faces = _showViewCube ? BuildViewCubeFaces(r, u, f, width - 48.0, 44.0, ViewCubeRadiusPx) : [];
        var labels = new List<PlacedViewportLabel>();
        if (_showLabels && !vpCtrl.RenderingSuspended)
        {
            var raw = new List<(Point, string, Color, string)>();
            foreach (var a in vpCtrl.GetLabelAnchorsSnapshot())
                if (vpCtrl.ProjectWorldPoint(a.WorldPosMm, vp, width, height, out var pt)) raw.Add((pt, a.Text, a.Color, a.NodeId));
            labels = PlaceLabelsWithoutOverlap(raw, width, height, _showViewCube);
        }
        lock (_layoutLock) { _viewCubeHits = [.. faces]; _placedLabels = [.. labels]; }
    }

    private static bool PointInPolygon(Point pt, Point[] poly)
    {
        if (poly.Length < 3) return false;
        bool inside = false;
        for (int i = 0, j = poly.Length - 1; i < poly.Length; j = i++)
        {
            if ((poly[i].Y > pt.Y) == (poly[j].Y > pt.Y)) continue;
            double denom = poly[j].Y - poly[i].Y;
            if (Math.Abs(denom) > 1e-9 && pt.X < (poly[j].X - poly[i].X) * (pt.Y - poly[i].Y) / denom + poly[i].X) inside = !inside;
        }
        return inside;
    }

    private void OnViewportChanged(object? sender, EventArgs e) => InvalidateSafe();
    private void InvalidateSafe() { if (Dispatcher.UIThread.CheckAccess()) InvalidateVisual(); else Dispatcher.UIThread.Post(InvalidateVisual); }
}
