using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace RobotHmi.Cobot.DesignSystem;

/// <summary>UR PolyScope X design tokens &amp; touch-pendant primitives (1280x800 &amp; 1920x1080; zero Shell deps).</summary>
public static class PolyScopeXTokens
{
    public const double TargetWidth = 1280, TargetHeight = 800, MinWindowWidth = 1024, MinWindowHeight = 680;
    public const double F058StripHeight = 44, HeaderHeight = 52, FooterHeight = 60;
    public const double LeftNavWidth = 72, RightRailWidth = 72, SplitMinWidth = 380, SplitMaxWidth = 560;
    public const double MinHitTargetPx = 44, StandardHitTargetPx = 48, MenuHitTargetPx = 52;
    public const double NavTileWidth = 64, NavTileHeight = 68, RailTileSize = 64;

    public static readonly IBrush CanvasBg = Brush(0xF4, 0xF6, 0xF8), SurfaceBg = Brush(0xFF, 0xFF, 0xFF);
    public static readonly IBrush SubtleBg = Brush(0xEE, 0xF2, 0xF6), BorderLine = Brush(0xD6, 0xDF, 0xE8);
    public static readonly IBrush TextPrimary = Brush(0x0F, 0x17, 0x2A), TextMuted = Brush(0x47, 0x55, 0x69);
    public static readonly IBrush AccentBlue = Brush(0x00, 0x72, 0xCE), AccentBlueTint = Brush(0xDC, 0xEB, 0xFA);
    public static readonly IBrush FooterNavy = Brush(0x0B, 0x22, 0x39), FooterSurface = Brush(0x16, 0x32, 0x4F);
    public static readonly IBrush SafeGreen = Brush(0x1B, 0x6B, 0x3A), FaultRed = Brush(0xB9, 0x1C, 0x1C);
    public static readonly IBrush DisconnectedCrimson = Brush(0x9E, 0x2A, 0x2B), WarningAmber = Brush(0xEA, 0xB3, 0x08);
    public static readonly IBrush AmberTint = Brush(0xFE, 0xF3, 0xC7), AmberText = Brush(0x92, 0x40, 0x0E);
    public static readonly IBrush ErrorTint = Brush(0xFE, 0xE2, 0xE2);

    public const string IconMenu = "M3,6 H21 V8 H3 Z M3,11 H21 V13 H3 Z M3,16 H21 V18 H3 Z";
    public const string IconApps = "M3,3 H10 V10 H3 Z M14,3 H21 V10 H14 Z M3,14 H10 V21 H3 Z M14,14 H21 V21 H14 Z";
    public const string IconProgram = "M4,5 H20 V7 H4 Z M4,11 H16 V13 H4 Z M4,17 H18 V19 H4 Z";
    public const string IconCube3D = "M12,2 L21,7 V17 L12,22 L3,17 V7 Z M12,4.3 L5,8.2 V15.8 L12,19.7 L19,15.8 V8.2 Z";
    public const string IconOperator = "M12,3 A4,4 0 1,1 12,11 A4,4 0 1,1 12,3 Z M4,20 C4,15.6 7.6,13 12,13 C16.4,13 20,15.6 20,20 Z";
    public const string IconMode = "M12,2 L20,6 V12 C20,17 16.5,20.5 12,22 C7.5,20.5 4,17 4,12 V6 Z";
    public const string IconMove = "M12,2 L15,6 H13 V11 H18 V9 L22,12 L18,15 V13 H13 V18 H15 L12,22 L9,18 H11 V13 H6 V15 L2,12 L6,9 V11 H11 V6 H9 Z";
    public const string IconStructure = "M4,4 H10 V8 H4 Z M14,4 H20 V8 H14 Z M14,10 H20 V14 H14 Z M14,16 H20 V20 H14 Z M10,6 H14 M7,8 V18 H14";
    public const string IconLogbook = "M5,3 H19 V21 H5 Z M8,7 H16 V9 H8 Z M8,11 H16 V13 H8 Z M8,15 H13 V17 H8 Z";
    public const string IconDiagnostics = "M3,12 H7 L10,5 L14,19 L17,12 H21";
    public const string IconLock = "M7,10 V7 A5,5 0 0,1 17,7 V10 H19 V21 H5 V10 Z M9,10 H15 V7 A3,3 0 0,0 9,7 Z";

    public static SolidColorBrush Brush(byte r, byte g, byte b) => new(Color.FromRgb(r, g, b));

    public static TextBlock MakeText(string text, double size, IBrush fg, FontWeight weight = FontWeight.Normal, bool wrap = false) => new()
    {
        Text = text, FontSize = size, Foreground = fg, FontWeight = weight,
        TextWrapping = wrap ? TextWrapping.Wrap : TextWrapping.NoWrap, VerticalAlignment = VerticalAlignment.Center
    };

    public static PathIcon CreateIcon(string pathData, IBrush fg, double size = 18) => new()
    {
        Data = Geometry.Parse(pathData), Foreground = fg, Width = size, Height = size,
        HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center
    };

    public static Border CreatePill(string text, IBrush bg, IBrush fg, out TextBlock label, IBrush? border = null)
    {
        label = MakeText(text, 12, fg, FontWeight.SemiBold);
        return new Border
        {
            Background = bg, BorderBrush = border ?? BorderLine, BorderThickness = new Thickness(1),
            CornerRadius = new CornerRadius(6), Padding = new Thickness(8, 4), VerticalAlignment = VerticalAlignment.Center, Child = label
        };
    }

    public static Button CreateTouchButton(
        string name, object content, double minW = StandardHitTargetPx, double minH = StandardHitTargetPx, IBrush? bg = null, IBrush? fg = null) => new()
        {
            Name = name, Content = content, MinWidth = minW, MinHeight = minH, Background = bg ?? SurfaceBg, Foreground = fg ?? TextPrimary,
            BorderBrush = BorderLine, BorderThickness = new Thickness(1), CornerRadius = new CornerRadius(8),
            HorizontalContentAlignment = HorizontalAlignment.Center, VerticalContentAlignment = VerticalAlignment.Center
        };

    public static Button CreateLauncherTile(string routeId, string title, string subtitle, Action onClick)
    {
        var content = new StackPanel { Spacing = 4, Children = { MakeText(title, 14, TextPrimary, FontWeight.Bold, true), MakeText(subtitle, 11, TextMuted, wrap: true) } };
        var btn = CreateTouchButton("Tile_" + routeId.Replace('/', '_').Replace('-', '_'), content, 180, 88);
        btn.Width = 214; btn.Height = 96; btn.Margin = new Thickness(6); btn.Padding = new Thickness(12, 8);
        btn.HorizontalContentAlignment = HorizontalAlignment.Left; AutomationProperties.SetName(btn, title); btn.Click += (_, _) => onClick();
        return btn;
    }

    public static Border CreateRouteCard(string title, string detail, string routeTag) => new()
    {
        Name = "RouteView_" + routeTag.Replace('/', '_').Replace('-', '_'), Tag = routeTag, Background = SurfaceBg,
        BorderBrush = BorderLine, BorderThickness = new Thickness(1), CornerRadius = new CornerRadius(10), Padding = new Thickness(16), Margin = new Thickness(8),
        Child = new StackPanel { Spacing = 8, Children = { MakeText(title, 16, TextPrimary, FontWeight.Bold), MakeText(detail, 13, TextMuted, wrap: true) } }
    };
}
