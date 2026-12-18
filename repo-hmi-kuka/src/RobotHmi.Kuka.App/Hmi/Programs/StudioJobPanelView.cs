using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Media;

namespace RobotController.UI.Hmi.Programs;

/// <summary>
/// KUKA 16:10 SmartHMI workspace view displaying staged Studio weld-job/0.1 metadata,
/// optional CAD display mesh loader, and controller-gated T1 Dry-Run / AUT Start actions.
/// </summary>
public sealed class StudioJobPanelView : UserControl
{
    public StudioJobPanelView()
    {
        Background = Rgb(0xE5, 0xEC, 0xEB); FontFamily = new("Tahoma"); FontSize = 11.5; Foreground = Rgb(0x13, 0x29, 0x31);
        AutomationProperties.SetName(this, "Studio Job Workspace");
        var root = new DockPanel { LastChildFill = true };

        var hdrDock = new DockPanel();
        var closeBtn = new Button { Content = "Close", Padding = new(10, 2, 10, 2), FontWeight = FontWeights.Bold, Background = Rgb(0x45, 0x5B, 0x64), Foreground = Brushes.White, BorderBrush = Rgb(0x70, 0x86, 0x8C) };
        closeBtn.SetBinding(Button.CommandProperty, new Binding("CloseWorkspaceCommand"));
        AutomationProperties.SetName(closeBtn, "Close Studio Job Workspace");
        DockPanel.SetDock(closeBtn, Dock.Right);
        hdrDock.Children.Add(closeBtn); hdrDock.Children.Add(Badge("STUDIO OLP", Rgb(0xFF, 0x7F, 0x2C)));
        hdrDock.Children.Add(BindText("HeaderTitle", Brushes.White, FontWeights.Bold, new(8, 0, 8, 0)));
        var hdr = new Border { Background = Rgb(0x27, 0x3C, 0x45), Padding = new(10, 7, 10, 7), Child = hdrDock };
        DockPanel.SetDock(hdr, Dock.Top); root.Children.Add(hdr);

        var bar = new WrapPanel { Margin = new(8, 6, 8, 8) };
        bar.Children.Add(MakeBtn("Refresh Job", "RefreshCommand", false));
        bar.Children.Add(MakeBtn("Load CAD Mesh...", "LoadDisplayMeshCommand", false));
        bar.Children.Add(MakeBtn("Clear Mesh", "ClearDisplayMeshCommand", false));
        bar.Children.Add(MakeBtn("Dry-Run (T1)", "StartT1DryRunCommand", true));
        bar.Children.Add(MakeBtn("Start (AUT)", "StartAutCommand", true));
        var bottomWrap = new Border { Background = Rgb(0xCE, 0xDA, 0xDD), BorderBrush = Rgb(0x70, 0x86, 0x8C), BorderThickness = new(0, 1, 0, 0), Child = bar };
        DockPanel.SetDock(bottomWrap, Dock.Bottom); root.Children.Add(bottomWrap);

        var content = new StackPanel { Margin = new(10, 10, 10, 8) };
        content.Children.Add(new Border { Background = Brushes.White, BorderBrush = Rgb(0x7B, 0x91, 0x98), BorderThickness = new(1), CornerRadius = new(2), Padding = new(10, 8, 10, 8), Child = BuildMetadataGrid() });
        content.Children.Add(new Border { Margin = new(0, 8, 0, 0), Background = Rgb(0xF4, 0xF8, 0xF9), BorderBrush = Rgb(0x88, 0x9E, 0xA4), BorderThickness = new(1), CornerRadius = new(2), Padding = new(8, 6, 8, 6), Child = BindText("Notice", Rgb(0x16, 0x32, 0x3B), FontWeights.SemiBold, new(0), wrap: true) });
        root.Children.Add(new ScrollViewer { VerticalScrollBarVisibility = ScrollBarVisibility.Auto, Content = content });
        Content = root;
    }

    private static Grid BuildMetadataGrid()
    {
        var g = new Grid();
        g.ColumnDefinitions.Add(new() { Width = new(140) });
        g.ColumnDefinitions.Add(new() { Width = new(1, GridUnitType.Star) });
        var rows = new (string Label, string BindingPath)[]
        {
            ("Source Kind:", "SourceKindText"), ("Job ID:", "JobIdText"), ("Producer:", "ProducerText"),
            ("Workpiece Frame:", "WorkpieceFrameText"), ("Robot / TCP:", "RobotTcpText"), ("Segments:", "SegmentsText"),
            ("3D Seam Overlay:", "SeamsSummaryText"), ("Controller Preflight:", "PreflightText"), ("Weld Recipe:", "RecipeText"),
            ("Content Hash:", "ContentHashText"), ("CAD Display Mesh:", "DisplayMeshText")
        };
        for (int i = 0; i < rows.Length; i++)
        {
            g.RowDefinitions.Add(new() { Height = GridLength.Auto });
            var lbl = new TextBlock { Text = rows[i].Label, FontWeight = FontWeights.Bold, Margin = new(0, 3, 8, 3), Foreground = Rgb(0x36, 0x4E, 0x57) };
            Grid.SetRow(lbl, i); Grid.SetColumn(lbl, 0);
            var val = BindText(rows[i].BindingPath, Rgb(0x10, 0x24, 0x2C), FontWeights.Normal, new(0, 3, 0, 3), wrap: true);
            Grid.SetRow(val, i); Grid.SetColumn(val, 1);
            g.Children.Add(lbl); g.Children.Add(val);
        }
        return g;
    }

    private static Border Badge(string text, Brush bg)
    {
        var b = new Border { Background = bg, CornerRadius = new(2), Padding = new(6, 2, 6, 2), Child = new TextBlock { Text = text, Foreground = Brushes.White, FontSize = 10, FontWeight = FontWeights.Bold } };
        DockPanel.SetDock(b, Dock.Left); return b;
    }

    private static TextBlock BindText(string path, Brush fg, FontWeight weight, Thickness margin, bool wrap = false)
    {
        var tb = new TextBlock { Foreground = fg, FontWeight = weight, Margin = margin, TextWrapping = wrap ? TextWrapping.Wrap : TextWrapping.NoWrap, TextTrimming = wrap ? TextTrimming.None : TextTrimming.CharacterEllipsis };
        tb.SetBinding(TextBlock.TextProperty, new Binding(path)); return tb;
    }

    private static Button MakeBtn(string caption, string cmdPath, bool accent)
    {
        var b = new Button { Content = caption, Margin = new(0, 0, 6, 4), Padding = new(10, 5, 10, 5), FontWeight = FontWeights.Bold, Background = accent ? Rgb(0xFF, 0x7F, 0x2C) : Rgb(0xE1, 0xEC, 0xED), Foreground = accent ? Brushes.White : Rgb(0x10, 0x24, 0x2C), BorderBrush = Rgb(0x4E, 0x64, 0x6B) };
        b.SetBinding(Button.CommandProperty, new Binding(cmdPath)); return b;
    }

    private static SolidColorBrush Rgb(byte r, byte g, byte b) => new(Color.FromRgb(r, g, b));
}
