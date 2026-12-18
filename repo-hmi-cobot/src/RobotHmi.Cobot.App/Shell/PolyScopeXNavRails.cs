using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.Shell;

public enum PolyScopeMainTab { Application, Program, Viewport3D, Operator }
public enum MultitaskSidebarTab { None, Mode, Move, Structure, Logbook, Diagnostics }

/// <summary>UR PolyScope X Left Main Nav (ADR-010 RBAC + lock icons), Right Multitask Rail, and 4-zone layout builder.</summary>
public sealed class PolyScopeXNavRails
{
    private readonly Dictionary<PolyScopeMainTab, Button> _mainButtons = [];
    private readonly Dictionary<PolyScopeMainTab, Control> _mainLocks = [];
    private readonly Dictionary<MultitaskSidebarTab, Button> _railButtons = [];
    private readonly Border _programValidationBadge, _logbookAlertBadge;
    private readonly TextBlock _programValidationText, _logbookAlertText;
    private CellOperatingMode _mode = CellOperatingMode.ManualT1;
    private HmiUserRole _role = HmiUserRole.Operator;

    public Control LeftRail { get; }
    public Control RightRail { get; }
    public PolyScopeMainTab ActiveMainTab { get; private set; } = PolyScopeMainTab.Application;
    public MultitaskSidebarTab ActiveSidebarTab { get; private set; } = MultitaskSidebarTab.None;
    public int ValidationErrorCount { get; private set; }
    public int LogbookAlertCount { get; private set; }
    public IReadOnlyDictionary<PolyScopeMainTab, Button> MainTabButtons => _mainButtons;
    public IReadOnlyDictionary<MultitaskSidebarTab, Button> SidebarRailButtons => _railButtons;
    public event EventHandler<PolyScopeMainTab>? MainTabSelected;
    public event EventHandler<MultitaskSidebarTab>? SidebarTabChanged;
    public event EventHandler? MoveSidebarDeactivating;

    public PolyScopeXNavRails()
    {
        _programValidationText = PolyScopeXTokens.MakeText("", 10, PolyScopeXTokens.TextPrimary, FontWeight.Bold);
        _programValidationBadge = MakeCornerBadge(PolyScopeXTokens.WarningAmber, _programValidationText);
        _logbookAlertText = PolyScopeXTokens.MakeText("", 10, Brushes.White, FontWeight.Bold);
        _logbookAlertBadge = MakeCornerBadge(PolyScopeXTokens.FaultRed, _logbookAlertText);

        var leftStack = new StackPanel { Spacing = 6, Margin = new Thickness(4, 8) };
        foreach (var (tab, lbl, icon, badge) in new (PolyScopeMainTab, string, string, Control?)[]
        {
            (PolyScopeMainTab.Application, "App", PolyScopeXTokens.IconApps, null),
            (PolyScopeMainTab.Program, "Program", PolyScopeXTokens.IconProgram, _programValidationBadge),
            (PolyScopeMainTab.Viewport3D, "3D", PolyScopeXTokens.IconCube3D, null),
            (PolyScopeMainTab.Operator, "Operator", PolyScopeXTokens.IconOperator, null)
        })
        {
            var lockIcon = MakeLockBadge();
            var btn = BuildRailButton($"NavTab_{tab}", lbl, icon, PolyScopeXTokens.NavTileWidth, PolyScopeXTokens.NavTileHeight, badge, lockIcon);
            btn.Click += (_, _) => SelectMainTab(tab); _mainButtons[tab] = btn; _mainLocks[tab] = lockIcon; leftStack.Children.Add(btn);
        }
        LeftRail = MakeRailBorder("PolyScopeXLeftNav", PolyScopeXTokens.LeftNavWidth, leftStack, true);

        var rightStack = new StackPanel { Spacing = 6, Margin = new Thickness(4, 8) };
        foreach (var (tab, lbl, icon, badge) in new (MultitaskSidebarTab, string, string, Control?)[]
        {
            (MultitaskSidebarTab.Mode, "Mode", PolyScopeXTokens.IconMode, null),
            (MultitaskSidebarTab.Move, "Move", PolyScopeXTokens.IconMove, null),
            (MultitaskSidebarTab.Structure, "Struct", PolyScopeXTokens.IconStructure, null),
            (MultitaskSidebarTab.Logbook, "Logbook", PolyScopeXTokens.IconLogbook, _logbookAlertBadge),
            (MultitaskSidebarTab.Diagnostics, "Diag", PolyScopeXTokens.IconDiagnostics, null)
        })
        {
            var btn = BuildRailButton($"RailTab_{tab}", lbl, icon, PolyScopeXTokens.RailTileSize, PolyScopeXTokens.RailTileSize, badge, null);
            btn.Click += (_, _) => ToggleSidebarTab(tab); _railButtons[tab] = btn; rightStack.Children.Add(btn);
        }
        RightRail = MakeRailBorder("PolyScopeXRightRail", PolyScopeXTokens.RightRailWidth, rightStack, false);
        UpdateAccessGates(_mode, _role);
    }

    public static Border CreateDefaultLauncherStage(Dictionary<string, Button> launcherButtons, out TextBlock titleText, out TextBlock activeRouteText, Action<string> onTileClick)
    {
        titleText = PolyScopeXTokens.MakeText("Ứng dụng (PolyScope X · 0 Stubs)", 18, PolyScopeXTokens.TextPrimary, FontWeight.Bold);
        activeRouteText = PolyScopeXTokens.MakeText("Active Route: cobot/skill-program", 12, PolyScopeXTokens.TextMuted);
        var grid = new WrapPanel { Orientation = Orientation.Horizontal, Margin = new Thickness(4) };
        foreach (var tile in CobotShellHost.DefaultLauncherTiles)
        {
            string rid = tile.RouteId;
            var btn = PolyScopeXTokens.CreateLauncherTile(rid, tile.DisplayTitle, tile.Subtitle, () => onTileClick(rid));
            launcherButtons[rid] = btn; grid.Children.Add(btn);
        }
        return new Border { Name = "ApplicationLauncherStage", Padding = new Thickness(16), Background = PolyScopeXTokens.CanvasBg, Child = new StackPanel { Spacing = 10, Children = { titleText, grid, activeRouteText } } };
    }

    public static Border CreateOperatorStage() => new() { Name = "OperatorAutonomyStage", Padding = new Thickness(20), Background = PolyScopeXTokens.CanvasBg,
        Child = PolyScopeXTokens.CreateRouteCard("Operator Screen — ADR-010 Bounded Autonomy", "Read-only Operator mode. Full 8-gate (G1..G8) & Bead Recovery console wires in CI-U10.", "cobot/operator") };

    public static void PopulateDefaultRouteViews(Dictionary<string, Control> routeViews, Control polyScopePanel)
    {
        routeViews["cobot/skill-program"] = polyScopePanel;
        routeViews["cobot/jog-teach"] = PolyScopeXTokens.CreateRouteCard("Jog & Teach (3..11 DOF)", "Touch Deadman + T1 jog controls. Motion locks immediately on focus/deadman loss.", "cobot/jog-teach");
        routeViews["cobot/weld-assistant"] = PolyScopeXTokens.CreateRouteCard("Weld Assistant (URCap)", "Configure ArcStart / WeaveSet / ArcEnd blocks via CobotWeldingTechPack.", "cobot/weld-assistant");
        routeViews["cobot/machine-tending"] = PolyScopeXTokens.CreateRouteCard("Machine Tending (E7 — Arc Off)", "Runs MACHINE_TEND_PICK_PLACE strictly enforcing ArcOn == false.", "cobot/machine-tending");
        routeViews["cobot/frames-zones"] = PolyScopeXTokens.CreateRouteCard("Workcell Frames & Safety Zones", "Expert T1 view for TCP, Base frames, and WorkspaceZone OBBs.", "cobot/frames-zones");
        routeViews["cobot/logbook-safety"] = PolyScopeXTokens.CreateRouteCard("Logbook & Safety (F058)", "Fail-closed telemetry watchdog (<= 250 ms) and audit status.", "cobot/logbook-safety");
    }

    public Grid BuildShellLayout(Control header, Control mainStage, Control drawerContent, Control footer, out Border drawerBorder)
    {
        drawerBorder = new Border { Name = "MultitaskSplitDrawer", MinWidth = PolyScopeXTokens.SplitMinWidth, MaxWidth = PolyScopeXTokens.SplitMaxWidth, Width = 460,
            Background = PolyScopeXTokens.SurfaceBg, BorderBrush = PolyScopeXTokens.BorderLine, BorderThickness = new Thickness(1, 0, 0, 0), Padding = new Thickness(12), IsVisible = false, Child = drawerContent };
        var splitGrid = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        Grid.SetColumn(mainStage, 0); splitGrid.Children.Add(mainStage); Grid.SetColumn(drawerBorder, 1); splitGrid.Children.Add(drawerBorder);
        var bodyGrid = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,*,Auto") };
        Grid.SetColumn(LeftRail, 0); bodyGrid.Children.Add(LeftRail); Grid.SetColumn(splitGrid, 1); bodyGrid.Children.Add(splitGrid); Grid.SetColumn(RightRail, 2); bodyGrid.Children.Add(RightRail);
        var rootGrid = new Grid { RowDefinitions = new RowDefinitions("Auto,*,Auto") };
        Grid.SetRow(header, 0); rootGrid.Children.Add(header); Grid.SetRow(bodyGrid, 1); rootGrid.Children.Add(bodyGrid); Grid.SetRow(footer, 2); rootGrid.Children.Add(footer);
        return rootGrid;
    }

    public bool SelectMainTab(PolyScopeMainTab tab)
    {
        if (!IsMainTabAllowed(tab, _mode, _role)) return false;
        ActiveMainTab = tab; RefreshVisualSelection(); MainTabSelected?.Invoke(this, tab); return true;
    }

    public bool ToggleSidebarTab(MultitaskSidebarTab tab)
    {
        if (tab != MultitaskSidebarTab.None && !IsSidebarTabAllowed(tab, _mode)) return false;
        bool wasMove = ActiveSidebarTab == MultitaskSidebarTab.Move;
        var next = ActiveSidebarTab == tab ? MultitaskSidebarTab.None : tab;
        ActiveSidebarTab = next; // Mutate BEFORE event to prevent re-entrancy recursion
        if (wasMove && next != MultitaskSidebarTab.Move) MoveSidebarDeactivating?.Invoke(this, EventArgs.Empty);
        RefreshVisualSelection(); SidebarTabChanged?.Invoke(this, ActiveSidebarTab); return true;
    }

    public void UpdateAccessGates(CellOperatingMode mode, HmiUserRole role)
    {
        _mode = mode; _role = role;
        foreach (var (tab, btn) in _mainButtons) { bool ok = IsMainTabAllowed(tab, mode, role); btn.IsEnabled = ok; btn.Opacity = ok ? 1.0 : 0.45; _mainLocks[tab].IsVisible = !ok; ToolTip.SetTip(btn, ok ? null : "Requires T1 + Expert"); }
        foreach (var (tab, btn) in _railButtons) { bool ok = IsSidebarTabAllowed(tab, mode); btn.IsEnabled = ok; btn.Opacity = ok ? 1.0 : 0.42; ToolTip.SetTip(btn, ok ? null : "Requires Manual T1"); }
        if (!IsMainTabAllowed(ActiveMainTab, mode, role)) { ActiveMainTab = PolyScopeMainTab.Operator; MainTabSelected?.Invoke(this, ActiveMainTab); }
        if (ActiveSidebarTab != MultitaskSidebarTab.None && !IsSidebarTabAllowed(ActiveSidebarTab, mode))
        {
            bool wasMove = ActiveSidebarTab == MultitaskSidebarTab.Move;
            ActiveSidebarTab = MultitaskSidebarTab.None; // Mutate BEFORE event to prevent stack overflow
            if (wasMove) MoveSidebarDeactivating?.Invoke(this, EventArgs.Empty);
            SidebarTabChanged?.Invoke(this, ActiveSidebarTab);
        }
        RefreshVisualSelection();
    }

    public void SetValidationErrorCount(int count) { ValidationErrorCount = Math.Max(0, count); _programValidationBadge.IsVisible = ValidationErrorCount > 0;
        _programValidationText.Text = ValidationErrorCount > 99 ? "99+" : ValidationErrorCount.ToString(); }
    public void SetLogbookAlertCount(int count) { LogbookAlertCount = Math.Max(0, count); _logbookAlertBadge.IsVisible = LogbookAlertCount > 0;
        _logbookAlertText.Text = LogbookAlertCount > 99 ? "99+" : LogbookAlertCount.ToString(); }
    public bool IsMainTabLocked(PolyScopeMainTab tab) => _mainLocks.TryGetValue(tab, out var l) && l.IsVisible;

    private static bool IsMainTabAllowed(PolyScopeMainTab tab, CellOperatingMode mode, HmiUserRole role) => Enum.IsDefined(tab) && tab switch
    {
        PolyScopeMainTab.Operator or PolyScopeMainTab.Viewport3D => true,
        PolyScopeMainTab.Application => mode == CellOperatingMode.ManualT1,
        PolyScopeMainTab.Program => mode == CellOperatingMode.ManualT1 && role >= HmiUserRole.Expert,
        _ => false
    };

    private static bool IsSidebarTabAllowed(MultitaskSidebarTab tab, CellOperatingMode mode) =>
        Enum.IsDefined(tab) && (tab is not (MultitaskSidebarTab.Move or MultitaskSidebarTab.Structure) || mode == CellOperatingMode.ManualT1);

    private static Border MakeRailBorder(string name, double w, Control child, bool isLeft) => new() { Name = name, Width = w, Background = PolyScopeXTokens.SurfaceBg,
        BorderBrush = PolyScopeXTokens.BorderLine, BorderThickness = isLeft ? new Thickness(0, 0, 1, 0) : new Thickness(1, 0, 0, 0), Child = child };

    private static Button BuildRailButton(string name, string label, string iconPath, double w, double h, Control? badge, Control? lockIcon)
    {
        var stack = new StackPanel { Spacing = 3, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center,
            Children = { PolyScopeXTokens.CreateIcon(iconPath, PolyScopeXTokens.TextPrimary, 19), PolyScopeXTokens.MakeText(label, 11, PolyScopeXTokens.TextPrimary, FontWeight.SemiBold) } };
        var host = new Grid(); host.Children.Add(stack); if (badge is not null) host.Children.Add(badge); if (lockIcon is not null) host.Children.Add(lockIcon);
        var btn = PolyScopeXTokens.CreateTouchButton(name, host, w, h, Brushes.Transparent);
        btn.Width = w; btn.Height = h; btn.Padding = new Thickness(2); btn.BorderThickness = new Thickness(0); AutomationProperties.SetName(btn, label); return btn;
    }

    private void RefreshVisualSelection()
    {
        foreach (var (tab, btn) in _mainButtons) StyleSelection(btn, tab == ActiveMainTab, true);
        foreach (var (tab, btn) in _railButtons) StyleSelection(btn, tab == ActiveSidebarTab, false);
    }

    private static void StyleSelection(Button btn, bool active, bool isLeft)
    {
        btn.Background = active ? PolyScopeXTokens.AccentBlueTint : Brushes.Transparent; btn.BorderBrush = active ? PolyScopeXTokens.AccentBlue : Brushes.Transparent;
        btn.BorderThickness = active ? (isLeft ? new Thickness(3, 0, 0, 0) : new Thickness(0, 0, 3, 0)) : new Thickness(0);
    }
    private static Border MakeCornerBadge(IBrush bg, TextBlock txt) => new() { Background = bg, CornerRadius = new CornerRadius(8), Padding = new Thickness(4, 1),
        HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Top, Margin = new Thickness(0, 2, 2, 0), IsVisible = false, Child = txt };
    private static Border MakeLockBadge() => new() { HorizontalAlignment = HorizontalAlignment.Left, VerticalAlignment = VerticalAlignment.Top, Margin = new Thickness(3, 3, 0, 0),
        IsVisible = false, Child = PolyScopeXTokens.CreateIcon(PolyScopeXTokens.IconLock, PolyScopeXTokens.TextMuted, 11) };
}
