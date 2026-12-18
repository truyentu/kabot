using System.Globalization;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Media;
using RobotController.UI.Hmi.Shell;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Viewport3D;

/// <summary>
/// 16:10 Split-Shell 3D Digital Twin observer pane (696 px: 28 header + 632 stage + 36 footer)
/// wrapping HelixScene3DViewportAdapter over RobotHmi.Scene3D.Core v0.1.4 with camera presets, TCP trail,
/// WORLD/BASE/TOOL callouts, HUD card, Shopfloor 0% GPU suspend, and F058 (&lt;= 250 ms) lockout badge.
/// </summary>
public sealed class KukaTwinObserverView : UserControl
{
    private readonly HelixScene3DViewportAdapter _adapter = new();
    private readonly Canvas _calloutCanvas = new() { IsHitTestVisible = false };
    private readonly TextBlock _hudModelText = new() { Text = "KR10 R1420" };
    private readonly Border _hudModelBadge, _offlineBadge, _lblWorld, _lblBase, _lblTool;
    private readonly TextBlock _hudModelBadgeText = new() { Text = "STANDBY", Foreground = Brushes.White, FontSize = 9.5, FontWeight = FontWeights.Bold };
    private readonly TextBlock _hudStationText = new() { Text = "Station: No station (6-Axis)", Margin = new(0, 2, 0, 0) };
    private readonly TextBlock _hudModeText = new() { Text = "Mode: LOCKED · F058 OFFLINE", Margin = new(0, 2, 0, 0) };
    private readonly StackPanel _hudTrailRow;
    private readonly TextBlock _hudTrailCountText = new() { Text = "0 pts", FontSize = 10 };
    private readonly TextBlock _offlineBadgeText = new() { Text = "F058 LOCKOUT · TELEMETRY OFFLINE", Foreground = Brushes.White, FontWeight = FontWeights.Bold };
    private readonly TextBlock _tcpFooterText = new() { Text = "TCP: UNKNOWN · F058 OFFLINE", FontWeight = FontWeights.SemiBold, VerticalAlignment = VerticalAlignment.Center };
    private readonly TextBlock _feedFooterText = new() { Text = "Feed: OFFLINE (0 Motion Cmd Out)", VerticalAlignment = VerticalAlignment.Center, HorizontalAlignment = HorizontalAlignment.Right, TextTrimming = TextTrimming.CharacterEllipsis };
    private readonly Button _btnTrailToggle;
    private HmiShellViewModel? _vm;

    public KukaTwinObserverView()
    {
        MinWidth = 340; Height = 696; Background = Rgb(0xCE, 0xDA, 0xDD); BorderBrush = Rgb(0x5B, 0x71, 0x78);
        BorderThickness = new(0, 0, 2, 0); FontFamily = new("Tahoma"); FontSize = 11; Foreground = Rgb(0x10, 0x24, 0x2C);
        SnapsToDevicePixels = true; UseLayoutRounding = true;
        AutomationProperties.SetName(this, "3D Cell Digital Twin");

        var root = new Grid();
        root.RowDefinitions.Add(new() { Height = new(28) });
        root.RowDefinitions.Add(new() { Height = new(632) });
        root.RowDefinitions.Add(new() { Height = new(36) });

        var headerDock = new DockPanel { LastChildFill = true };
        var camBar = new StackPanel { Orientation = Orientation.Horizontal, VerticalAlignment = VerticalAlignment.Center, Margin = new(4, 0, 0, 0) };
        DockPanel.SetDock(camBar, Dock.Right);
        BtnIso = MakeCamBtn("ISO", "Set ISO 3D camera", () => ApplyPreset("Iso"));
        BtnSide = MakeCamBtn("SIDE", "Set SIDE 3D camera", () => ApplyPreset("Side"));
        BtnTop = MakeCamBtn("TOP", "Set TOP 3D camera", () => ApplyPreset("Top"));
        BtnTcp = MakeCamBtn("TCP", "Focus 3D camera on TCP", () => ApplyPreset("Tcp"));
        BtnZoomOut = MakeCamBtn("−", "Zoom 3D camera out", () => { _adapter.ZoomByFactor(1.25); RefreshCallouts(); }, 20);
        BtnZoomIn = MakeCamBtn("+", "Zoom 3D camera in", () => { _adapter.ZoomByFactor(0.80); RefreshCallouts(); }, 20);
        _btnTrailToggle = MakeCamBtn("PATH", "Toggle 3D TCP trail", () => { _btnTrailToggle!.Content = _adapter.ToggleTrail() ? "PATH" : "NO TRL"; UpdateFromShellState(); }, 46);
        BtnTrailClear = MakeCamBtn("CLR", "Clear 3D TCP trail", () => { _adapter.ClearTrail(); UpdateFromShellState(); });
        BtnOff = MakeCamBtn("OFF", "Turn 3D Cell View off", () => _vm?.SetTwin3dOpen(false));
        BtnOff.Foreground = Rgb(0x6B, 0x1E, 0x1A);
        foreach (var b in new[] { BtnIso, BtnSide, BtnTop, BtnTcp, BtnZoomOut, BtnZoomIn, _btnTrailToggle, BtnTrailClear, BtnOff }) camBar.Children.Add(b);
        headerDock.Children.Add(camBar);

        var leftTitle = new StackPanel { Orientation = Orientation.Horizontal, VerticalAlignment = VerticalAlignment.Center };
        leftTitle.Children.Add(new Border { Background = Rgb(0xFF, 0x7F, 0x2C), CornerRadius = new(2), Padding = new(5, 1, 5, 1), Child = new TextBlock { Text = "3D CELL", Foreground = Brushes.White, FontSize = 9.5, FontWeight = FontWeights.Bold } });
        leftTitle.Children.Add(new TextBlock { Text = "Digital Twin · Read-Only", Margin = new(5, 0, 0, 0), FontWeight = FontWeights.Bold, VerticalAlignment = VerticalAlignment.Center, TextTrimming = TextTrimming.CharacterEllipsis });
        headerDock.Children.Add(leftTitle);
        root.Children.Add(new Border { BorderBrush = Rgb(0x5E, 0x74, 0x7A), BorderThickness = new(0, 0, 0, 1), Padding = new(6, 0, 6, 0), Background = new LinearGradientBrush(Color.FromRgb(0xCF, 0xDC, 0xDD), Color.FromRgb(0x9C, 0xB1, 0xB5), 90), Child = headerDock });

        var stage = new Grid { ClipToBounds = true, Background = new LinearGradientBrush(Color.FromRgb(0xE4, 0xEE, 0xF1), Color.FromRgb(0xC4, 0xD3, 0xD9), 90) };
        Grid.SetRow(stage, 1); stage.SizeChanged += (_, _) => RefreshCallouts();
        stage.Children.Add(_adapter.Viewport);
        _lblWorld = MakePill("WORLD", Color.FromRgb(0x1B, 0x3A, 0x44));
        _lblBase = MakePill("BASE", Color.FromRgb(0x2B, 0x5B, 0x6C));
        _lblTool = MakePill("TOOL", Color.FromRgb(0xD9, 0x61, 0x16));
        _calloutCanvas.Children.Add(_lblWorld); _calloutCanvas.Children.Add(_lblBase); _calloutCanvas.Children.Add(_lblTool);
        stage.Children.Add(_calloutCanvas);

        _hudModelBadge = new Border { Background = Rgb(0x5B, 0x71, 0x78), CornerRadius = new(2), Padding = new(4, 0, 4, 0), Margin = new(5, 0, 0, 0), Child = _hudModelBadgeText };
        var modelRow = new StackPanel { Orientation = Orientation.Horizontal };
        modelRow.Children.Add(new TextBlock { Text = "Model: ", FontWeight = FontWeights.Bold });
        modelRow.Children.Add(_hudModelText); modelRow.Children.Add(_hudModelBadge);
        _hudTrailRow = new StackPanel { Orientation = Orientation.Horizontal, Margin = new(0, 3, 0, 0) };
        _hudTrailRow.Children.Add(new TextBlock { Text = "Trail: ", FontWeight = FontWeights.Bold, FontSize = 10 });
        _hudTrailRow.Children.Add(new Border { Width = 36, Height = 3, CornerRadius = new(1), Margin = new(2, 0, 4, 0), VerticalAlignment = VerticalAlignment.Center, Background = Rgb(0x0E, 0x7C, 0x86) });
        _hudTrailRow.Children.Add(_hudTrailCountText);

        var hudStack = new StackPanel();
        hudStack.Children.Add(modelRow); hudStack.Children.Add(_hudStationText); hudStack.Children.Add(_hudModeText); hudStack.Children.Add(_hudTrailRow);
        stage.Children.Add(new Border { HorizontalAlignment = HorizontalAlignment.Left, VerticalAlignment = VerticalAlignment.Top, Margin = new(8, 8, 0, 0), Background = new SolidColorBrush(Color.FromArgb(0xE6, 0xF8, 0xFC, 0xFD)), BorderBrush = Rgb(0x6E, 0x85, 0x8D), BorderThickness = new(1), CornerRadius = new(3), Padding = new(8, 5, 8, 5), IsHitTestVisible = false, Child = hudStack });
        _offlineBadge = new Border { HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Top, Margin = new(0, 8, 8, 0), Background = Rgb(0x8B, 0x23, 0x1E), BorderBrush = Rgb(0xFF, 0xC4, 0xBD), BorderThickness = new(1), CornerRadius = new(2), Padding = new(8, 4, 8, 4), IsHitTestVisible = false, Child = _offlineBadgeText };
        stage.Children.Add(_offlineBadge);
        root.Children.Add(stage);

        var footerDock = new DockPanel { LastChildFill = true };
        DockPanel.SetDock(_tcpFooterText, Dock.Left);
        footerDock.Children.Add(_tcpFooterText); footerDock.Children.Add(_feedFooterText);
        var footer = new Border { Background = Rgb(0xC8, 0xD6, 0xD9), BorderBrush = Rgb(0x6A, 0x80, 0x86), BorderThickness = new(0, 1, 0, 0), Padding = new(8, 0, 8, 0), Child = footerDock };
        Grid.SetRow(footer, 2); root.Children.Add(footer);
        Content = root;
    }

    public HelixScene3DViewportAdapter Adapter => _adapter;
    public Button BtnIso { get; } public Button BtnSide { get; } public Button BtnTop { get; } public Button BtnTcp { get; }
    public Button BtnZoomOut { get; } public Button BtnZoomIn { get; } public Button BtnTrailToggle => _btnTrailToggle; public Button BtnTrailClear { get; } public Button BtnOff { get; }
    public string HudModelLabel => _hudModelText.Text; public string HudBadgeLabel => _hudModelBadgeText.Text;
    public string HudStationLabel => _hudStationText.Text; public string HudModeLabel => _hudModeText.Text;
    public string TcpFooterLabel => _tcpFooterText.Text; public string OfflineBadgeLabel => _offlineBadgeText.Text;
    public bool IsOfflineBadgeVisible => _offlineBadge.Visibility == Visibility.Visible;
    public IReadOnlyList<string> VisibleCalloutLabels => new[] { (_lblWorld, "WORLD"), (_lblBase, "BASE"), (_lblTool, "TOOL") }.Where(x => x.Item1.Visibility == Visibility.Visible).Select(x => x.Item2).ToArray();

    public void AttachShell(HmiShellViewModel vm)
    {
        ArgumentNullException.ThrowIfNull(vm);
        _vm = vm; vm.TechPackHost.ViewportAdapter = _adapter; vm.RobotVisualSync.AttachViewport(_adapter);
        vm.RobotVisualSync.RobotPackageLoaded += OnPackageLoaded;
        vm.TwinTelemetryUpdated += UpdateFromShellState; vm.Twin3dStateChanged += OnTwin3dStateChanged;
        _adapter.RenderingSuspended = !vm.Twin3dOpen; UpdateFromShellState();
    }

    public void DetachAndDispose()
    {
        if (_vm is not null)
        {
            _vm.RobotVisualSync.RobotPackageLoaded -= OnPackageLoaded;
            _vm.TwinTelemetryUpdated -= UpdateFromShellState; _vm.Twin3dStateChanged -= OnTwin3dStateChanged;
            if (ReferenceEquals(_vm.TechPackHost.ViewportAdapter, _adapter)) _vm.TechPackHost.ViewportAdapter = null;
            _vm.RobotVisualSync.AttachViewport(null); _vm = null;
        }
        _adapter.Dispose();
    }

    public void UpdateFromShellState()
    {
        if (!Dispatcher.CheckAccess()) { Dispatcher.BeginInvoke(UpdateFromShellState); return; }
        var sync = _vm?.RobotVisualSync; var model = sync?.ActiveRobotModel ?? _vm?.ActiveKinematicsModel;
        _hudModelText.Text = model?.Name ?? (string.IsNullOrWhiteSpace(sync?.ActiveModelId) ? "Unconfigured" : sync.ActiveModelId);
        int rev = sync?.AppliedRevision ?? 0;
        _hudModelBadgeText.Text = rev > 0 ? $"APPLIED r{rev}" : "STANDBY";
        _hudModelBadge.Background = rev > 0 ? Rgb(0x1E, 0x7E, 0x45) : Rgb(0x5B, 0x71, 0x78);
        _hudStationText.Text = model is { ExtDof: > 0 } ? $"Station: E1..E{model.ExtDof} ({model.ArmDof}+{model.ExtDof} DOF)" : "Station: No station (6-Axis)";

        var host = _vm?.TechPackHost; var banner = host?.LastSafetyBanner;
        bool fresh = host?.ConnectionFreshness == ConnectionFreshnessState.ConnectedFresh && banner?.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry);
        if (fresh && _vm is not null)
        {
            _hudModeText.Text = $"Mode: {_vm.Mode} · {_vm.Session.Status?.State ?? "IDLE"}";
            Vec3d? tcp = host!.LastFk?.WorldTcp.P ?? _adapter.LastWorldTcpMm ?? (_vm.Session.Status?.TcpPosition is { Count: >= 3 } tp ? new Vec3d(tp[0], tp[1], tp[2]) : null);
            _tcpFooterText.Text = tcp is { IsFinite: true } p ? string.Format(CultureInfo.InvariantCulture, "TCP: X {0:F1} · Y {1:F1} · Z {2:F1} mm", p.X, p.Y, p.Z) : "TCP: Awaiting valid FK sample";
            _feedFooterText.Text = $"Feed: ipc/1.1 ({_adapter.RenderedRobotStlLinkCount} STL · 0 Motion Cmd Out)";
            bool faulted = banner is not null && banner.State != SafetyBannerState.SafeReady;
            _offlineBadge.Visibility = faulted ? Visibility.Visible : Visibility.Collapsed;
            if (faulted) _offlineBadgeText.Text = banner!.BannerText;
        }
        else
        {
            _hudModeText.Text = "Mode: LOCKED · F058 OFFLINE"; _tcpFooterText.Text = "TCP: UNKNOWN · F058 OFFLINE";
            _feedFooterText.Text = "Feed: OFFLINE (0 Motion Cmd Out)"; _offlineBadgeText.Text = "F058 LOCKOUT · TELEMETRY OFFLINE";
            _offlineBadge.Visibility = Visibility.Visible;
        }
        _hudTrailRow.Visibility = _adapter.TrailEnabled ? Visibility.Visible : Visibility.Collapsed;
        _hudTrailCountText.Text = $"{_adapter.TrailPointCount} pts";
        RefreshCallouts(fresh);
    }

    private void ApplyPreset(string p) { _adapter.ApplyCameraPreset(p); RefreshCallouts(); }
    private void OnPackageLoaded(object? s, RobotKinematicsModel3D e) => UpdateFromShellState();
    private void OnTwin3dStateChanged(bool open) { _adapter.RenderingSuspended = !open; UpdateFromShellState(); }

    private void RefreshCallouts(bool? freshOverride = null)
    {
        if (_adapter.RenderingSuspended) { _lblWorld.Visibility = _lblBase.Visibility = _lblTool.Visibility = Visibility.Collapsed; return; }
        double w = _calloutCanvas.ActualWidth > 16 ? _calloutCanvas.ActualWidth : (ActualWidth > 16 ? ActualWidth : 630);
        double h = _calloutCanvas.ActualHeight > 16 ? _calloutCanvas.ActualHeight : 632;
        bool fresh = freshOverride ?? (_vm?.TechPackHost.ConnectionFreshness == ConnectionFreshnessState.ConnectedFresh);
        bool hasW = PlacePill(_lblWorld, Vec3d.Zero, w, h, 0, 0);
        _ = PlacePill(_lblBase, _adapter.LastWorldBaseMm, w, h, 10, hasW && (_adapter.LastWorldBaseMm - Vec3d.Zero).Length < 25.0 ? 20.0 : 0.0);
        if (fresh && _adapter.LastWorldTcpMm is { IsFinite: true } tcp) _ = PlacePill(_lblTool, tcp, w, h, 8, -18);
        else _lblTool.Visibility = Visibility.Collapsed;
    }

    private bool PlacePill(Border pill, Vec3d worldMm, double w, double h, double dx, double dy)
    {
        if (!_adapter.TryProjectWorldPointToScreen(worldMm, w, h, out var pt)) { pill.Visibility = Visibility.Collapsed; return false; }
        Canvas.SetLeft(pill, Math.Clamp(pt.X + dx, 6, Math.Max(6, w - 58))); Canvas.SetTop(pill, Math.Clamp(pt.Y + dy, 6, Math.Max(6, h - 22)));
        pill.Visibility = Visibility.Visible; return true;
    }

    private static Button MakeCamBtn(string text, string name, Action onClick, double width = double.NaN)
    {
        var b = new Button { Content = text, Height = 21, Width = width, Padding = double.IsNaN(width) ? new(5, 0, 5, 0) : new(0), Margin = new(2, 0, 0, 0), FontSize = 10, FontWeight = FontWeights.Bold, Foreground = Rgb(0x10, 0x24, 0x2C), BorderBrush = Rgb(0x58, 0x6E, 0x74), BorderThickness = new(1), Background = new LinearGradientBrush(Color.FromRgb(0xE8, 0xF0, 0xF1), Color.FromRgb(0xB2, 0xC5, 0xC8), 90) };
        AutomationProperties.SetName(b, name); b.Click += (_, _) => onClick(); return b;
    }

    private static Border MakePill(string label, Color bg) => new() { Background = new SolidColorBrush(Color.FromArgb(0xDC, bg.R, bg.G, bg.B)), BorderBrush = Brushes.White, BorderThickness = new(1), CornerRadius = new(2), Padding = new(4, 1, 4, 1), IsHitTestVisible = false, Child = new TextBlock { Text = label, Foreground = Brushes.White, FontSize = 9.5, FontWeight = FontWeights.Bold } };
    private static SolidColorBrush Rgb(byte r, byte g, byte b) => new(Color.FromRgb(r, g, b));
}
