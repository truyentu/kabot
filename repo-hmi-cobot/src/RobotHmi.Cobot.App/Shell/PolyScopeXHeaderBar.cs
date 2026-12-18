using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.Shell;

/// <summary>UR PolyScope X top chrome (44 px F058 strip + 52 px header + M2-06 menu).</summary>
public sealed class PolyScopeXHeaderBar : UserControl
{
    public const string DefaultRepEndpoint = "tcp://127.0.0.1:5555", DefaultPubEndpoint = "tcp://127.0.0.1:5556";
    private static readonly IBrush RtQualifiedTint = PolyScopeXTokens.Brush(0xDC, 0xFC, 0xE7);

    private readonly Border _f058Strip, _dofPill, _rtPill;
    private readonly TextBlock _bannerText, _backendBadgeText, _modeBadgeText, _roleBadgeText, _mastershipBadgeText;
    private readonly TextBlock _dofBadgeText, _programNameText, _rtBadgeText, _checksumText, _menuStatusText, _aboutText;
    private readonly TextBox _repEndpointBox, _pubEndpointBox;
    private readonly Button _ackFaultBtn, _modePillBtn, _mastershipPillBtn, _hamburgerBtn, _programBtn, _checksumBtn, _studioJobBtn, _langBtn;
    private string _language = "VI";

    public ControlMastershipPopoverView MastershipPopover { get; } = new();
    public string DisplayedSafetyBanner => _bannerText.Text ?? "";
    public string DisplayedBackendBadge => _backendBadgeText.Text ?? "";
    public string DisplayedModeBadge => _modeBadgeText.Text ?? "";
    public string DisplayedRoleBadge => _roleBadgeText.Text ?? "";
    public string DisplayedMastershipBadge => _mastershipBadgeText.Text ?? "";
    public string DisplayedDofBadge => _dofBadgeText.Text ?? "";
    public string DisplayedRtBadge => _rtBadgeText.Text ?? "";
    public string DisplayedProgramName => _programNameText.Text ?? "";
    public string DisplayedChecksum => _checksumText.Text ?? "";
    public string MenuStatusMessage => _menuStatusText.Text ?? "";
    public string RepEndpoint => _repEndpointBox.Text?.Trim() ?? DefaultRepEndpoint;
    public string PubEndpoint => _pubEndpointBox.Text?.Trim() ?? DefaultPubEndpoint;
    public string ActiveLanguage => _language;
    public Button AckFaultButton => _ackFaultBtn;
    public Button ModePillButton => _modePillBtn;
    public Button MastershipPillButton => _mastershipPillBtn;
    public Button HamburgerButton => _hamburgerBtn;
    public Button ProgramNameButton => _programBtn;
    public Button ChecksumButton => _checksumBtn;
    public Button StudioJobButton => _studioJobBtn;

    public event EventHandler? AckFaultRequested, ModeDrawerRequested, ProgramManagerRequested, SafetyOverviewRequested, SafeDisconnectRequested, StudioJobRequested;
    public event EventHandler<(string Rep, string Pub)>? ReconnectRequested;
    public event EventHandler<string>? LanguageChanged;

    public PolyScopeXHeaderBar()
    {
        _bannerText = PolyScopeXTokens.MakeText(SafetyBannerGuard.UnknownDisconnectedBanner, 14, Brushes.White, FontWeight.Bold);
        _bannerText.Name = "F058BannerText";
        _ackFaultBtn = PolyScopeXTokens.CreateTouchButton("HeaderAckFaultBtn", "ACK Fault", 96, PolyScopeXTokens.MinHitTargetPx, PolyScopeXTokens.SurfaceBg, PolyScopeXTokens.FaultRed);
        _ackFaultBtn.FontWeight = FontWeight.Bold; _ackFaultBtn.IsVisible = false; _ackFaultBtn.IsEnabled = false;
        _ackFaultBtn.Click += (_, _) => AckFaultRequested?.Invoke(this, EventArgs.Empty);

        _modeBadgeText = PolyScopeXTokens.MakeText("MODE: ManualT1 | LOCKED", 12, Brushes.White, FontWeight.SemiBold);
        _modePillBtn = PolyScopeXTokens.CreateTouchButton("HeaderModePillBtn", _modeBadgeText, 120, PolyScopeXTokens.MinHitTargetPx, PolyScopeXTokens.FooterSurface, Brushes.White);
        _modePillBtn.Padding = new Thickness(8, 4); _modePillBtn.BorderThickness = new Thickness(0);
        _modePillBtn.Click += (_, _) => ModeDrawerRequested?.Invoke(this, EventArgs.Empty);
        AutomationProperties.SetName(_modePillBtn, "Operating Mode");
        _mastershipBadgeText = PolyScopeXTokens.MakeText("AUTH: OFFLINE", 11.5, Brushes.White, FontWeight.Bold);
        _mastershipPillBtn = PolyScopeXTokens.CreateTouchButton("HeaderMastershipPillBtn", _mastershipBadgeText, 96, PolyScopeXTokens.MinHitTargetPx, PolyScopeXTokens.FooterSurface, Brushes.White);
        _mastershipPillBtn.Padding = new Thickness(8, 4); _mastershipPillBtn.BorderThickness = new Thickness(0);
        var mastershipFlyout = new Flyout { Placement = PlacementMode.BottomEdgeAlignedRight, Content = MastershipPopover };
        mastershipFlyout.Closed += (_, _) => MastershipPopover.ClearSensitiveInputs();
        _mastershipPillBtn.Flyout = mastershipFlyout;
        AutomationProperties.SetName(_mastershipPillBtn, "Control Mastership");
        var rolePill = PolyScopeXTokens.CreatePill("ROLE: OPERATOR", PolyScopeXTokens.FooterSurface, Brushes.White, out _roleBadgeText, Brushes.Transparent);
        var backendPill = PolyScopeXTokens.CreatePill(CobotShellHost.BadgeDisconnected, PolyScopeXTokens.FooterSurface, PolyScopeXTokens.AmberTint, out _backendBadgeText, PolyScopeXTokens.WarningAmber);
        var rightBadges = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, VerticalAlignment = VerticalAlignment.Center, Children = { _ackFaultBtn, _mastershipPillBtn, _modePillBtn, rolePill, backendPill } };
        var stripDock = new DockPanel { LastChildFill = true };
        DockPanel.SetDock(rightBadges, Dock.Right); stripDock.Children.Add(rightBadges); stripDock.Children.Add(_bannerText);
        _f058Strip = new Border { Name = "F058SafetyStrip", MinHeight = PolyScopeXTokens.F058StripHeight, Background = PolyScopeXTokens.DisconnectedCrimson, Padding = new Thickness(12, 2), Child = stripDock };

        _repEndpointBox = new TextBox { Name = "MenuRepEndpointBox", Text = DefaultRepEndpoint, Watermark = "REP Endpoint (tcp://...:5555)", MinHeight = 44 };
        _pubEndpointBox = new TextBox { Name = "MenuPubEndpointBox", Text = DefaultPubEndpoint, Watermark = "PUB Endpoint (tcp://...:5556)", MinHeight = 44 };
        _menuStatusText = PolyScopeXTokens.MakeText("", 11, PolyScopeXTokens.TextMuted, wrap: true);
        _aboutText = PolyScopeXTokens.MakeText($"About: RobotHmi SDK {CobotBackendAndCapabilities.SdkVersionDisplay} | Schema: —", 11, PolyScopeXTokens.TextMuted);
        _langBtn = PolyScopeXTokens.CreateTouchButton("MenuLangToggleBtn", "Ngôn ngữ: Tiếng Việt (VI/EN)", 250, PolyScopeXTokens.MenuHitTargetPx);
        _langBtn.Click += (_, _) => SetLanguage(_language == "VI" ? "EN" : "VI");

        _hamburgerBtn = PolyScopeXTokens.CreateTouchButton("HeaderHamburgerBtn", PolyScopeXTokens.CreateIcon(PolyScopeXTokens.IconMenu, PolyScopeXTokens.TextPrimary, 20), 48, 48, Brushes.Transparent);
        _hamburgerBtn.BorderThickness = new Thickness(0); _hamburgerBtn.Flyout = BuildHamburgerFlyout(); AutomationProperties.SetName(_hamburgerBtn, "Menu");
        _dofPill = PolyScopeXTokens.CreatePill("UNKNOWN · — DOF", PolyScopeXTokens.ErrorTint, PolyScopeXTokens.FaultRed, out _dofBadgeText);
        var leftGroup = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, VerticalAlignment = VerticalAlignment.Center, Children = { _hamburgerBtn, _dofPill } };

        _programNameText = PolyScopeXTokens.MakeText("Program: — (Offline)", 14, PolyScopeXTokens.TextPrimary, FontWeight.SemiBold);
        _programBtn = PolyScopeXTokens.CreateTouchButton("HeaderProgramBtn", _programNameText, 220, 48, PolyScopeXTokens.SubtleBg);
        _programBtn.Padding = new Thickness(12, 4); _programBtn.HorizontalAlignment = HorizontalAlignment.Center;
        _programBtn.Click += (_, _) => ProgramManagerRequested?.Invoke(this, EventArgs.Empty);

        _rtPill = PolyScopeXTokens.CreatePill("RT: UNKNOWN", PolyScopeXTokens.ErrorTint, PolyScopeXTokens.FaultRed, out _rtBadgeText);
        _checksumText = PolyScopeXTokens.MakeText("---- / ----", 12, PolyScopeXTokens.TextPrimary, FontWeight.Bold);
        _checksumText.FontFamily = new FontFamily("Consolas, Monospace");
        _checksumBtn = PolyScopeXTokens.CreateTouchButton("HeaderChecksumBtn", _checksumText, 92, 48, PolyScopeXTokens.SubtleBg);
        _checksumBtn.Click += (_, _) => SafetyOverviewRequested?.Invoke(this, EventArgs.Empty);

        _studioJobBtn = PolyScopeXTokens.CreateTouchButton("HeaderStudioJobBtn", "Studio Job", 104, 48, PolyScopeXTokens.AccentBlue, Brushes.White);
        _studioJobBtn.FontWeight = FontWeight.Bold;
        _studioJobBtn.Click += (_, _) => StudioJobRequested?.Invoke(this, EventArgs.Empty);
        var rightHeader = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, VerticalAlignment = VerticalAlignment.Center, Children = { _studioJobBtn, _rtPill, _checksumBtn } };
        var headerGrid = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,*,Auto"), VerticalAlignment = VerticalAlignment.Center };
        Grid.SetColumn(leftGroup, 0); Grid.SetColumn(_programBtn, 1); Grid.SetColumn(rightHeader, 2);
        headerGrid.Children.Add(leftGroup); headerGrid.Children.Add(_programBtn); headerGrid.Children.Add(rightHeader);
        var whiteHeader = new Border { Name = "PolyScopeXWhiteHeader", MinHeight = PolyScopeXTokens.HeaderHeight, Background = PolyScopeXTokens.SurfaceBg,
            BorderBrush = PolyScopeXTokens.BorderLine, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(8, 2), Child = headerGrid };
        Content = new StackPanel { Children = { _f058Strip, whiteHeader } };
    }

    public void ApplyLiveState(
        SafetyBannerEvaluation eval, string backendBadge, CellOperatingMode mode, HmiUserRole role, bool connected,
        in TelemetrySnapshotV11 snap, string fallbackProgramId, string? schemaVersion, int zoneRevision = 0,
        CobotControlAuthoritySnapshot? authority = null)
    {
        bool offline = eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry;
        int activeJoints = connected ? (snap.JointPositions?.ActiveJoints ?? 0) : 0;
        bool hwPinActive = !connected || snap.IoState is not { Configured: true } || snap.IoState.EstopActive
                           || snap.IoState.DriveFaultPinActive || string.Equals(eval.Reason, "ESTOP_ACTIVE", StringComparison.Ordinal);
        string rtBadge = Wave8SupervisionFormatter.FormatRtBadge(!offline && connected, snap.Wave8);
        string progName = !string.IsNullOrWhiteSpace(snap.Status?.JobId) ? snap.Status.JobId : fallbackProgramId;
        string checksumHex = connected ? ComputeSafetyChecksumHex(in snap, zoneRevision) : "---- / ----";

        _bannerText.Text = eval.BannerText; _backendBadgeText.Text = backendBadge;
        bool autExt = connected && (mode == CellOperatingMode.AutExt || (mode == CellOperatingMode.Auto && snap.Wave7 is { Configured: true, AutExtEnabled: true }));
        _modeBadgeText.Text = $"MODE: {(autExt ? "AUT_EXT" : mode.ToString())} | {(eval.MotionLocked ? "LOCKED" : "READY")}";
        _roleBadgeText.Text = $"ROLE: {role.ToString().ToUpperInvariant()}";
        ApplyMastershipPill(offline ? null : authority, !offline && connected);
        _f058Strip.Background = eval.State switch { SafetyBannerState.SafeReady => PolyScopeXTokens.SafeGreen, SafetyBannerState.FaultOrEstop => PolyScopeXTokens.FaultRed, _ => PolyScopeXTokens.DisconnectedCrimson };
        _ackFaultBtn.IsVisible = eval.State == SafetyBannerState.FaultOrEstop;
        _ackFaultBtn.IsEnabled = eval.State == SafetyBannerState.FaultOrEstop && !hwPinActive && (authority?.CanDispatchMutators ?? true);

        bool dofUnknown = offline || activeJoints <= 0;
        _dofBadgeText.Text = dofUnknown ? "UNKNOWN · — DOF" : $"{activeJoints} DOF · ADR-009";
        _dofPill.Background = dofUnknown ? PolyScopeXTokens.ErrorTint : PolyScopeXTokens.AccentBlueTint;
        _dofBadgeText.Foreground = dofUnknown ? PolyScopeXTokens.FaultRed : PolyScopeXTokens.AccentBlue;

        bool rtUnknown = offline || string.IsNullOrWhiteSpace(rtBadge) || rtBadge.Contains("UNKNOWN", StringComparison.OrdinalIgnoreCase);
        bool rtQualified = !rtUnknown && rtBadge.Contains("QUALIFIED", StringComparison.OrdinalIgnoreCase);
        _rtBadgeText.Text = offline ? "RT: UNKNOWN" : rtBadge;
        _rtPill.Background = rtUnknown ? PolyScopeXTokens.ErrorTint : rtQualified ? RtQualifiedTint : PolyScopeXTokens.AmberTint;
        _rtBadgeText.Foreground = rtUnknown ? PolyScopeXTokens.FaultRed : rtQualified ? PolyScopeXTokens.SafeGreen : PolyScopeXTokens.AmberText;

        _checksumText.Text = offline ? "---- / ----" : checksumHex;
        _programNameText.Text = offline ? "Program: — (Offline)" : $"Program (skill-flow/1.0): {(string.IsNullOrWhiteSpace(progName) ? "unnamed" : progName.Trim())}";
        _aboutText.Text = $"About: RobotHmi SDK {CobotBackendAndCapabilities.SdkVersionDisplay} | Schema: {(offline || string.IsNullOrWhiteSpace(schemaVersion) ? "—" : schemaVersion)}";
    }

    public static string ComputeSafetyChecksumHex(in TelemetrySnapshotV11 snap, int zoneRevision = 0)
    {
        if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh || snap.Status is not { Configured: true } || snap.JointPositions is not { ActiveJoints: > 0 } jp)
            return "---- / ----";
        uint h = 2166136261u;
        h = (h ^ (uint)jp.ActiveJoints) * 16777619u; h = (h ^ jp.JointKindMask11) * 16777619u;
        h = (h ^ (uint)(snap.Status.IsHomed ? 1 : 0)) * 16777619u; h = (h ^ (uint)snap.OperatingMode) * 16777619u;
        h = (h ^ (uint)(snap.Wave7?.PayloadRevision ?? 0UL)) * 16777619u;
        h = (h ^ (uint)(snap.Wave8?.Cia402Armed == true ? 1 : 0)) * 16777619u;
        h = (h ^ (uint)zoneRevision) * 16777619u;
        return $"{(h >> 24) & 0xFF:x2} {(h >> 16) & 0xFF:x2} / {(h >> 8) & 0xFF:x2} {h & 0xFF:x2}";
    }

    public void SetMenuStatus(string message) => _menuStatusText.Text = message ?? "";
    public void SetEndpoints(string rep, string pub) { _repEndpointBox.Text = rep; _pubEndpointBox.Text = pub; }

    public void BindMastership(CobotDaemonClient? client, Action? onUpdated = null) => MastershipPopover.BindDaemon(client, onUpdated);
    public void ClearSensitiveInputs() => MastershipPopover.ClearSensitiveInputs();

    private void ApplyMastershipPill(CobotControlAuthoritySnapshot? a, bool live)
    {
        _mastershipBadgeText.Text = !live ? "AUTH: OFFLINE" : a switch
        {
            null or { Supported: false } => "AUTH: LEGACY", { IsLocalHolder: true } => "MASTER",
            { HeldByOther: true } => $"HELD: {(a.HolderClientKind.StartsWith("HMI_", StringComparison.Ordinal) ? a.HolderClientKind[4..] : a.HolderClientKind)}",
            { StrictMode: true } => "REQ MASTER", _ => "COMPAT"
        };
        _mastershipPillBtn.Background = !live ? PolyScopeXTokens.FooterSurface : a switch
        {
            null or { Supported: false } => PolyScopeXTokens.Brush(0x3B, 0x55, 0x60), { IsLocalHolder: true } => PolyScopeXTokens.SafeGreen,
            { HeldByOther: true } => PolyScopeXTokens.Brush(0xB4, 0x53, 0x09), { StrictMode: true } => PolyScopeXTokens.FaultRed, _ => PolyScopeXTokens.Brush(0x22, 0x46, 0x52)
        };
        MastershipPopover.ApplyLiveState(a, live);
    }

    public bool TryReconnectDaemon(CobotDaemonClient? client, string repEndpoint, string pubEndpoint, CobotShellHost? host = null)
    {
        if (client is null) { SetMenuStatus("Reconnect unavailable: no daemon client attached."); return false; }
        if (!client.Connect(repEndpoint, pubEndpoint)) { SetMenuStatus($"Connect failed: {repEndpoint}"); return false; }
        if (client.ControlAuthority.CanDispatchMutators) _ = client.SwitchUserRole(HmiUserRole.Operator, "");
        host?.SetUserRole(HmiUserRole.Operator);
        _ = client.PollNow(); SetMenuStatus($"Connected ({client.NegotiatedSchemaVersion})"); return true;
    }

    public bool TryAckSafetyFault(CobotDaemonClient? client)
    {
        if (client is not { IsConnected: true }) return false;
        var res = client.SendCommand("ACKNOWLEDGE_SAFETY_FAULT", new JsonObject { ["operator_confirmed"] = true });
        _ = client.PollNow(); SetMenuStatus(res.Ok ? "Safety fault acknowledged." : $"ACK rejected: {res.ErrorCode}"); return res.Ok;
    }

    public void SetLanguage(string langCode)
    {
        _language = string.Equals(langCode, "EN", StringComparison.OrdinalIgnoreCase) ? "EN" : "VI";
        _langBtn.Content = _language == "VI" ? "Ngôn ngữ: Tiếng Việt (VI/EN)" : "Language: English (EN/VI)";
        LanguageChanged?.Invoke(this, _language);
    }

    private Flyout BuildHamburgerFlyout()
    {
        var reconnectBtn = PolyScopeXTokens.CreateTouchButton("MenuReconnectBtn", "Reconnect Daemon (ipc/1.2)", 250, PolyScopeXTokens.MenuHitTargetPx);
        reconnectBtn.Click += (_, _) => { _hamburgerBtn.Flyout?.Hide(); ReconnectRequested?.Invoke(this, (RepEndpoint, PubEndpoint)); };
        var sep = new Border { Height = 1, Background = PolyScopeXTokens.BorderLine, Margin = new Thickness(0, 4) };
        var disconnectBtn = PolyScopeXTokens.CreateTouchButton("MenuSafeDisconnectBtn", "Safe Disconnect (Drain JOG_STOP)", 250, PolyScopeXTokens.MenuHitTargetPx, PolyScopeXTokens.ErrorTint, PolyScopeXTokens.FaultRed);
        disconnectBtn.FontWeight = FontWeight.SemiBold;
        disconnectBtn.Click += (_, _) => { _hamburgerBtn.Flyout?.Hide(); SafeDisconnectRequested?.Invoke(this, EventArgs.Empty); };
        var unitsNote = PolyScopeXTokens.MakeText("Units (ADR-009 Locked): REV=deg | LIN=mm", 11, PolyScopeXTokens.TextMuted);
        var panel = new StackPanel { Spacing = 6, Margin = new Thickness(6), Width = 260,
            Children = { _langBtn, unitsNote, _repEndpointBox, _pubEndpointBox, reconnectBtn, _aboutText, _menuStatusText, sep, disconnectBtn } };
        return new Flyout { Placement = PlacementMode.BottomEdgeAlignedLeft, Content = panel };
    }
}
