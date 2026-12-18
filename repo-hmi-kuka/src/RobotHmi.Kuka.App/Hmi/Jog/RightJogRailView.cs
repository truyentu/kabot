using System.ComponentModel;
using System.Globalization;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using RobotController.UI.Hmi.Shell;

namespace RobotController.UI.Hmi.Jog;

public sealed class RightJogRailView : UserControl
{
    private static readonly string[] CartAxisNames = ["X", "Y", "Z", "A", "B", "C"];
    private sealed record AxisCellParts(
        Border Container, TextBlock Name, TextBlock MinusGlyph, TextBlock PlusGlyph,
        TextBlock Value, Border? BarFill, TextBlock? SubLabel, TextBlock? LockBadge, Border MinusHit, Border PlusHit);

    private readonly Border _statusHeader = new() { Background = Brush(0x8B, 0x23, 0x1E) };
    private readonly TextBlock _statusHeaderText = new() { Text = "F058 LOCK", Foreground = Brush(0xFF, 0xE5, 0xE0), FontSize = 9.5, FontWeight = FontWeights.Bold, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };
    private readonly Button _deadmanButton;
    private readonly TextBlock _deadmanText = new() { FontSize = 9.5, FontWeight = FontWeights.ExtraBold, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };
    private readonly AxisCellParts[] _cells = new AxisCellParts[7];
    private HmiShellViewModel? _vm;
    private bool _renderQueued;

    public RightJogRailView()
    {
        Width = 92; Height = 750; Background = Brush(0x18, 0x36, 0x40);
        FontFamily = new FontFamily("Tahoma"); Foreground = Brush(0xEF, 0xF7, 0xFA);
        SnapsToDevicePixels = true; UseLayoutRounding = true;
        AutomationProperties.SetName(this, "1:1 Physical Jog HUD Rail");

        var grid = new Grid();
        foreach (int h in new[] { 17, 100, 100, 100, 100, 100, 100, 36, 97 })
            grid.RowDefinitions.Add(new RowDefinition { Height = new GridLength(h) });
        _statusHeader.Child = _statusHeaderText;
        AutomationProperties.SetName(_statusHeader, "Right Jog Rail Status Lamp");
        grid.Children.Add(_statusHeader);
        for (int i = 0; i < 6; i++)
        {
            var box = new Border { BorderBrush = Brush(0x38, 0x59, 0x64), BorderThickness = new Thickness(0, 0, 0, 1) };
            Grid.SetRow(box, i + 1);
            _cells[i] = BuildAxisCell(box, i + 1, isE1: false);
            grid.Children.Add(box);
        }
        _deadmanButton = new Button { Margin = new Thickness(4, 3, 4, 3), Padding = new Thickness(2, 0, 2, 0), Background = Brush(0xDC, 0xE6, 0xE8), BorderBrush = Brush(0x4C, 0x63, 0x69), BorderThickness = new Thickness(1), Cursor = Cursors.Hand, Content = _deadmanText };
        AutomationProperties.SetName(_deadmanButton, "T1 Deadman Enable");
        _deadmanButton.Click += async (_, _) => { try { if (_vm is { } vm) await vm.ToggleDeadmanEnableAsync(); } catch { } };
        var gapBar = new Border { Background = Brush(0x84, 0xA1, 0xA6), BorderBrush = Brush(0x4C, 0x63, 0x69), BorderThickness = new Thickness(0, 1, 0, 1), Child = _deadmanButton };
        Grid.SetRow(gapBar, 7); grid.Children.Add(gapBar);
        var e1Box = new Border(); Grid.SetRow(e1Box, 8); _cells[6] = BuildAxisCell(e1Box, 7, isE1: true); grid.Children.Add(e1Box);
        Content = new Border { BorderBrush = Brush(0x4D, 0x68, 0x70), BorderThickness = new Thickness(1, 0, 0, 0), Child = grid };
        DataContextChanged += OnDataContextChanged; Loaded += (_, _) => Render();
        Unloaded += async (_, _) => { try { if (_vm is { } vm) await vm.StopRightRailJogAsync(); } catch { } };
    }

    public Border StatusHeader => _statusHeader;
    public TextBlock StatusHeaderText => _statusHeaderText;
    public Button DeadmanButton => _deadmanButton;
    public TextBlock DeadmanText => _deadmanText;
    public Border GetAxisCell(int slot) => _cells[ValidateSlot(slot)].Container;
    public Border GetMinusHit(int slot) => _cells[ValidateSlot(slot)].MinusHit;
    public Border GetPlusHit(int slot) => _cells[ValidateSlot(slot)].PlusHit;
    public string GetAxisValueText(int slot) => _cells[ValidateSlot(slot)].Value.Text;
    public string GetAxisNameText(int slot) => _cells[ValidateSlot(slot)].Name.Text;
    public string GetAxisBadgeText(int slot) { var c = _cells[ValidateSlot(slot)]; return c.SubLabel is not null ? c.SubLabel.Text : (c.LockBadge is { Visibility: Visibility.Visible } ? c.LockBadge.Text : ""); }
    public bool IsSlotHitTestable(int slot) { var c = _cells[ValidateSlot(slot)]; return c.MinusHit.IsHitTestVisible && c.PlusHit.IsHitTestVisible; }
    private static int ValidateSlot(int slot) => slot is >= 1 and <= 7 ? slot - 1 : throw new ArgumentOutOfRangeException(nameof(slot));
    public async Task PressHoldSlotAsync(int slot, int direction) { int axis = ValidateSlot(slot); if (_vm is null) return; await _vm.BeginRightRailJogAsync(axis, direction < 0 ? -1 : 1); Render(); }
    public async Task ReleaseSlotAsync() { if (_vm is null) return; await _vm.StopRightRailJogAsync(); Render(); }
    private void OnDataContextChanged(object sender, DependencyPropertyChangedEventArgs e)
    {
        if (_vm is { } prev) { prev.PropertyChanged -= OnVmPropertyChanged; prev.TwinTelemetryUpdated -= RenderSafe; _ = prev.StopRightRailJogAsync(); }
        _vm = e.NewValue as HmiShellViewModel;
        if (_vm is not null) { _vm.PropertyChanged += OnVmPropertyChanged; _vm.TwinTelemetryUpdated += RenderSafe; Render(); }
    }
    private void OnVmPropertyChanged(object? s, PropertyChangedEventArgs e)
    { if (e.PropertyName is null or "" or nameof(HmiShellViewModel.RightRailSubHeader) or nameof(HmiShellViewModel.IsDeadmanHeld) or nameof(HmiShellViewModel.IsRightRailLocked) or nameof(HmiShellViewModel.CanEngageDeadman) or nameof(HmiShellViewModel.JogFrameLabel) or nameof(HmiShellViewModel.IsCartesianJogMode)) RenderSafe(); }
    private void RenderSafe() { if (_renderQueued) return; _renderQueued = true; _ = Dispatcher.BeginInvoke(() => { _renderQueued = false; Render(); }, System.Windows.Threading.DispatcherPriority.Render); }
    public void Render()
    {
        if (_vm is null) return;
        _statusHeaderText.Text = _vm.RightRailSubHeader;
        if (_vm.IsCellSetupLocked) { _statusHeader.Background = Brush(0xA2, 0x2C, 0x23); _statusHeaderText.Foreground = Brush(0xFF, 0xE5, 0xE0); }
        else if (_vm.IsRightRailLocked)
        {
            _statusHeader.Background = _vm.CanEngageDeadman ? Brush(0x5A, 0x46, 0x18) : Brush(0x8B, 0x23, 0x1E);
            _statusHeaderText.Foreground = _vm.CanEngageDeadman ? Brush(0xFF, 0xF3, 0xD1) : Brush(0xFF, 0xE5, 0xE0);
        }
        else { _statusHeader.Background = Brush(0x1E, 0x7E, 0x45); _statusHeaderText.Foreground = Brush(0xEF, 0xF7, 0xFA); }

        bool dm = _vm.IsDeadmanHeld;
        string jov = _vm.JogOverride == "—" ? "30" : _vm.JogOverride;
        bool canToggleDm = _vm.CanEngageDeadman || dm;
        _deadmanText.Text = dm ? $"EN ON · {jov}%" : $"EN OFF · {jov}%";
        _deadmanText.Foreground = dm ? Brushes.White : Brush(0x10, 0x26, 0x2E);
        _deadmanButton.Background = dm ? Brush(0x1E, 0x7E, 0x45) : Brush(0xDC, 0xE6, 0xE8);
        _deadmanButton.IsEnabled = canToggleDm; _deadmanButton.Opacity = canToggleDm ? 1.0 : 0.48;

        var proj = _vm.Session.Runtime.ProjectKuka8DisplayView();
        int heldAxis = _vm.Jog.HeldAxis, heldDir = _vm.Jog.HeldDirection;
        bool railUnlocked = !_vm.IsRightRailLocked, cartMode = _vm.IsCartesianJogMode, cartHold = _vm.Jog.IsCartesianHold;
        double[] tcpPose = [];
        bool hasTcp = cartMode && _vm.TryGetRightRailTcpPose(out tcpPose);

        for (int i = 0; i < 7; i++)
        {
            var cell = _cells[i];
            if (i < 6 && cartMode)
            {
                bool isOri = i >= 3;
                cell.Name.Text = CartAxisNames[i];
                if (hasTcp)
                {
                    double v = isOri ? tcpPose[8 - i] : tcpPose[i];
                    cell.Value.Text = v.ToString("F1", CultureInfo.InvariantCulture) + (isOri ? "°" : " mm");
                    if (cell.BarFill is not null)
                        cell.BarFill.Width = isOri ? 0.0 : Math.Round(78.0 * Math.Clamp((v + 2000.0) / 4000.0, 0.05, 1.0), 1);
                }
                else { cell.Value.Text = "—"; if (cell.BarFill is not null) cell.BarFill.Width = 0.0; }
                if (cell.LockBadge is not null) { cell.LockBadge.Text = "ORI LOCK"; cell.LockBadge.Visibility = isOri ? Visibility.Visible : Visibility.Collapsed; }
                bool canJogAxis = railUnlocked && !isOri && hasTcp;
                bool heldMinus = !isOri && cartHold && heldAxis == i && heldDir < 0;
                bool heldPlus = !isOri && cartHold && heldAxis == i && heldDir > 0;
                bool held = heldMinus || heldPlus;
                cell.MinusGlyph.Foreground = isOri ? Brush(0x8C, 0x52, 0x52) : (heldMinus ? Brush(0xFF, 0x94, 0x47) : Brush(0x83, 0xA5, 0xB0));
                cell.PlusGlyph.Foreground = isOri ? Brush(0x8C, 0x52, 0x52) : (heldPlus ? Brush(0xFF, 0x94, 0x47) : Brush(0x83, 0xA5, 0xB0));
                cell.Container.Background = isOri ? Brush(0x2A, 0x1E, 0x24) : (held ? Brush(0x26, 0x4F, 0x5E) : Brushes.Transparent);
                cell.Container.BorderBrush = held ? Brush(0xFF, 0x7F, 0x2C) : (isOri ? Brush(0x75, 0x35, 0x32) : Brush(0x38, 0x59, 0x64));
                cell.Container.BorderThickness = held ? new Thickness(2) : new Thickness(0, 0, 0, 1);
                cell.Container.Opacity = canJogAxis ? 1.0 : (isOri ? 0.78 : (hasTcp ? 0.72 : 0.48));
                cell.MinusHit.IsHitTestVisible = canJogAxis; cell.PlusHit.IsHitTestVisible = canJogAxis;
                continue;
            }
            var p = i < proj.Count ? proj[i] : new("E1", false, null, "—", "—");
            bool activeAxis = p.Configured && i < _vm.ActiveJointCount;
            bool jHeldMinus = !cartHold && heldAxis == i && heldDir < 0, jHeldPlus = !cartHold && heldAxis == i && heldDir > 0, jHeld = jHeldMinus || jHeldPlus;
            cell.Name.Text = i < 6 ? $"J{i + 1}" : "E1";
            if (cell.LockBadge is not null) cell.LockBadge.Visibility = Visibility.Collapsed;
            if (p.Configured && p.Value is { } jv)
            {
                cell.Value.Text = jv.ToString("F1", CultureInfo.InvariantCulture) + (p.Unit == "mm" ? " mm" : "°");
                double span = p.Unit == "mm" ? 1000.0 : 180.0;
                if (cell.BarFill is not null) cell.BarFill.Width = Math.Round(78.0 * Math.Clamp((jv + span) / (2.0 * span), 0.05, 1.0), 1);
            }
            else { cell.Value.Text = "—"; if (cell.BarFill is not null) cell.BarFill.Width = 0.0; }
            if (cell.SubLabel is not null) cell.SubLabel.Text = activeAxis ? $"EXT · {p.Unit.ToUpperInvariant()}" : "LOCKED · NO E1";

            bool jCanJog = railUnlocked && activeAxis;
            cell.MinusGlyph.Foreground = jHeldMinus ? Brush(0xFF, 0x94, 0x47) : Brush(0x83, 0xA5, 0xB0);
            cell.PlusGlyph.Foreground = jHeldPlus ? Brush(0xFF, 0x94, 0x47) : Brush(0x83, 0xA5, 0xB0);
            cell.Container.Background = jHeld ? Brush(0x26, 0x4F, 0x5E) : Brushes.Transparent;
            cell.Container.BorderBrush = jHeld ? Brush(0xFF, 0x7F, 0x2C) : Brush(0x38, 0x59, 0x64);
            cell.Container.BorderThickness = jHeld ? new Thickness(2) : new Thickness(0, 0, 0, i == 6 ? 0 : 1);
            cell.Container.Opacity = jCanJog ? 1.0 : (activeAxis ? 0.72 : 0.48);
            cell.MinusHit.IsHitTestVisible = jCanJog; cell.PlusHit.IsHitTestVisible = jCanJog;
        }
    }
    private AxisCellParts BuildAxisCell(Border container, int slot, bool isE1)
    {
        var root = new Grid();
        root.ColumnDefinitions.Add(new ColumnDefinition()); root.ColumnDefinitions.Add(new ColumnDefinition());
        var stack = new StackPanel { Margin = new Thickness(6) };
        var top = new Grid();
        var minus = new TextBlock { Text = "−", FontSize = 12, FontWeight = FontWeights.ExtraBold, Foreground = Brush(0x83, 0xA5, 0xB0) };
        var name = new TextBlock { Text = isE1 ? "E1" : $"J{slot}", FontSize = 13, FontWeight = FontWeights.Bold, Foreground = Brushes.White, HorizontalAlignment = HorizontalAlignment.Center };
        var plus = new TextBlock { Text = "+", FontSize = 12, FontWeight = FontWeights.ExtraBold, Foreground = Brush(0x83, 0xA5, 0xB0), HorizontalAlignment = HorizontalAlignment.Right };
        top.Children.Add(minus); top.Children.Add(name); top.Children.Add(plus); stack.Children.Add(top);
        var val = new TextBlock { Text = "—", FontSize = isE1 ? 12.5 : 12, FontWeight = FontWeights.Bold, Foreground = Brush(0xE8, 0xF5, 0xFA), HorizontalAlignment = HorizontalAlignment.Center, Margin = new Thickness(0, isE1 ? 16 : 14, 0, 0) };
        stack.Children.Add(val);
        Border? barFill = null; TextBlock? subLabel = null, lockBadge = null;
        if (isE1)
        {
            subLabel = new TextBlock { Text = "LOCKED · NO E1", FontSize = 8.5, Foreground = Brush(0xA6, 0xC5, 0xD0), HorizontalAlignment = HorizontalAlignment.Center, Margin = new Thickness(0, 14, 0, 0), IsHitTestVisible = false };
            stack.Children.Add(subLabel);
        }
        else
        {
            barFill = new Border { Height = 5, Width = 0, HorizontalAlignment = HorizontalAlignment.Left, Background = Brush(0x49, 0xC6, 0xE5) };
            stack.Children.Add(new Border { Height = 5, Margin = new Thickness(0, 14, 0, 0), CornerRadius = new CornerRadius(2), Background = Brush(0x0E, 0x22, 0x29), ClipToBounds = true, Child = barFill });
            lockBadge = new TextBlock { Text = "ORI LOCK", FontSize = 8.5, FontWeight = FontWeights.Bold, Foreground = Brush(0xFF, 0xB4, 0xA8), HorizontalAlignment = HorizontalAlignment.Center, Margin = new Thickness(0, 5, 0, 0), Visibility = Visibility.Collapsed, IsHitTestVisible = false };
            stack.Children.Add(lockBadge);
        }
        Grid.SetColumnSpan(stack, 2); root.Children.Add(stack);
        var minusHit = MakeHitTarget($"Jog slot {slot} minus", 0, slot - 1, -1);
        var plusHit = MakeHitTarget($"Jog slot {slot} plus", 1, slot - 1, +1);
        root.Children.Add(minusHit); root.Children.Add(plusHit);
        container.Child = root;
        return new AxisCellParts(container, name, minus, plus, val, barFill, subLabel, lockBadge, minusHit, plusHit);
    }
    private Border MakeHitTarget(string automationName, int col, int axisIdx, int dir)
    {
        var hit = new Border { Background = Brushes.Transparent, Cursor = Cursors.Hand };
        Stylus.SetIsPressAndHoldEnabled(hit, false);
        AutomationProperties.SetName(hit, automationName); Grid.SetColumn(hit, col);
        hit.PreviewMouseLeftButtonDown += async (_, e) =>
        {
            if (_vm is not { } vm || !vm.CanJogRightRailSlot(axisIdx) || !hit.CaptureMouse()) return;
            e.Handled = true;
            try { await vm.BeginRightRailJogAsync(axisIdx, dir); if (!hit.IsMouseCaptured) await vm.StopRightRailJogAsync(); Render(); } catch { }
        };
        hit.PreviewMouseLeftButtonUp += async (_, e) => { e.Handled = true; if (hit.IsMouseCaptured) hit.ReleaseMouseCapture(); try { if (_vm is { } vm) await vm.StopRightRailJogAsync(); Render(); } catch { } };
        hit.LostMouseCapture += async (_, _) => { try { if (_vm is { } vm) await vm.StopRightRailJogAsync(); Render(); } catch { } };
        return hit;
    }
    private static SolidColorBrush Brush(byte r, byte g, byte b) { var br = new SolidColorBrush(Color.FromRgb(r, g, b)); br.Freeze(); return br; }
}
