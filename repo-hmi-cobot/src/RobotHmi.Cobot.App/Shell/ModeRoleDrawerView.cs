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

/// <summary>M1-08 (UP-03) Mode Selection &amp; Role Auth Drawer: T1/AUTO/AUT_EXT (T2 locked B24-DEBT-01), workcell confirmation, and zero-hardcoded passcode auth.</summary>
public sealed class ModeRoleDrawerView : UserControl
{
    private const string OfflineHint = "Offline — Mode & Role switching locked (F058).";
    private readonly Border _confirmPanel, _passcodePanel;
    private readonly TextBlock _confirmPromptText, _passcodeTitleText, _statusText;
    private readonly Button _toggleMaskBtn, _cancelModeBtn, _cancelRoleBtn;
    private bool _pendingAutExt, _canSwitchMode, _connectedFresh, _daemonBound;
    private HmiUserRole _pendingRole = HmiUserRole.Operator;

    public Button ManualT1Button { get; }
    public Button ManualT2Button { get; }
    public Button AutoButton { get; }
    public Button AutExtButton { get; }
    public Button OperatorRoleButton { get; }
    public Button ExpertRoleButton { get; }
    public Button SafetyAdminRoleButton { get; }
    public Button LockSessionButton { get; }
    public Button ConfirmModeButton { get; }
    public Button ConfirmRoleButton { get; }
    public TextBox PasscodeInputBox { get; }
    public bool IsModeConfirmVisible => _confirmPanel.IsVisible;
    public bool IsPasscodePanelVisible => _passcodePanel.IsVisible;
    public string StatusMessage => _statusText.Text ?? "";

    public event EventHandler<CellOperatingMode>? ModeSwitchRequested;
    public event EventHandler<bool>? AutExtRequested;
    public event EventHandler<(HmiUserRole Role, string Passcode)>? RoleSwitchRequested;

    public ModeRoleDrawerView()
    {
        ManualT1Button = MakeModeCard("ModeCard_T1", "Manual T1\n<= 250 mm/s", "Manual T1");
        ManualT1Button.Click += (_, _) => { ClearPendingConfirm(); ModeSwitchRequested?.Invoke(this, CellOperatingMode.ManualT1); };
        ManualT2Button = MakeModeCard("ModeCard_T2", "Manual T2\nLOCKED (B24-DEBT-01)", "Manual T2 Locked");
        ManualT2Button.IsEnabled = false; ManualT2Button.Opacity = 0.45; ToolTip.SetTip(ManualT2Button, "UNSUPPORTED_MODE (B24-DEBT-01 — locked fail-closed)");
        AutoButton = MakeModeCard("ModeCard_AUTO", "Automatic\n(AUTO)", "Automatic Mode");
        AutoButton.Click += (_, _) => PromptClearAreaConfirm(autExt: false);
        AutExtButton = MakeModeCard("ModeCard_AUT_EXT", "External PLC\n(AUT_EXT)", "External PLC Mode");
        AutExtButton.Click += (_, _) => PromptClearAreaConfirm(autExt: true);

        var modeGrid = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*"), RowDefinitions = new RowDefinitions("Auto,8,Auto") };
        Grid.SetRow(ManualT1Button, 0); Grid.SetColumn(ManualT1Button, 0); modeGrid.Children.Add(ManualT1Button);
        Grid.SetRow(ManualT2Button, 0); Grid.SetColumn(ManualT2Button, 2); modeGrid.Children.Add(ManualT2Button);
        Grid.SetRow(AutoButton, 2); Grid.SetColumn(AutoButton, 0); modeGrid.Children.Add(AutoButton);
        Grid.SetRow(AutExtButton, 2); Grid.SetColumn(AutExtButton, 2); modeGrid.Children.Add(AutExtButton);

        _confirmPromptText = PolyScopeXTokens.MakeText("Đảm bảo khu vực làm việc trống người trước khi chuyển sang AUTO/AUT_EXT.", 12, PolyScopeXTokens.AmberText, FontWeight.SemiBold, true);
        _cancelModeBtn = PolyScopeXTokens.CreateTouchButton("ModeConfirmCancelBtn", "Cancel", 104, 48); _cancelModeBtn.Click += (_, _) => ClearPendingConfirm();
        ConfirmModeButton = PolyScopeXTokens.CreateTouchButton("ModeConfirmOkBtn", "Confirm", 120, 48, PolyScopeXTokens.AccentBlue, Brushes.White);
        ConfirmModeButton.FontWeight = FontWeight.Bold; ConfirmModeButton.Click += (_, _) => CommitPendingModeConfirm();
        _confirmPanel = MakePanel("ModeSafetyConfirmPanel", PolyScopeXTokens.AmberTint, PolyScopeXTokens.WarningAmber,
            _confirmPromptText, new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Children = { _cancelModeBtn, ConfirmModeButton } });

        OperatorRoleButton = MakeRoleBtn("RoleCard_Operator", "Operator (OP)"); OperatorRoleButton.Click += (_, _) => { ClearSensitiveInputs(); RoleSwitchRequested?.Invoke(this, (HmiUserRole.Operator, "")); };
        ExpertRoleButton = MakeRoleBtn("RoleCard_Expert", "Expert (EXP)"); ExpertRoleButton.Click += (_, _) => OpenPasscodePrompt(HmiUserRole.Expert);
        SafetyAdminRoleButton = MakeRoleBtn("RoleCard_SafetyAdmin", "SafetyAdmin (ADM)"); SafetyAdminRoleButton.Click += (_, _) => OpenPasscodePrompt(HmiUserRole.SafetyAdmin);
        var roleRow = new Grid { ColumnDefinitions = new ColumnDefinitions("*,6,*,6,*") };
        Grid.SetColumn(OperatorRoleButton, 0); Grid.SetColumn(ExpertRoleButton, 2); Grid.SetColumn(SafetyAdminRoleButton, 4);
        roleRow.Children.Add(OperatorRoleButton); roleRow.Children.Add(ExpertRoleButton); roleRow.Children.Add(SafetyAdminRoleButton);

        _passcodeTitleText = PolyScopeXTokens.MakeText("Nhập passcode xác thực:", 12, PolyScopeXTokens.TextPrimary, FontWeight.SemiBold);
        PasscodeInputBox = new TextBox { Name = "RolePasscodeBox", PasswordChar = '•', Watermark = "Passcode (daemon-verified)", MinHeight = 44, MaxLength = 64 };
        _toggleMaskBtn = PolyScopeXTokens.CreateTouchButton("RoleToggleMaskBtn", "Show", 64, 44);
        _toggleMaskBtn.Click += (_, _) => { bool m = PasscodeInputBox.PasswordChar != '\0'; PasscodeInputBox.PasswordChar = m ? '\0' : '•'; _toggleMaskBtn.Content = m ? "Hide" : "Show"; };
        var passRow = new DockPanel { LastChildFill = true }; DockPanel.SetDock(_toggleMaskBtn, Dock.Right); passRow.Children.Add(_toggleMaskBtn); passRow.Children.Add(PasscodeInputBox);

        _cancelRoleBtn = PolyScopeXTokens.CreateTouchButton("RolePassCancelBtn", "Cancel", 104, 48); _cancelRoleBtn.Click += (_, _) => ClearSensitiveInputs();
        ConfirmRoleButton = PolyScopeXTokens.CreateTouchButton("RolePassConfirmBtn", "Confirm", 120, 48, PolyScopeXTokens.AccentBlue, Brushes.White);
        ConfirmRoleButton.FontWeight = FontWeight.Bold; ConfirmRoleButton.Click += (_, _) => SubmitPasscode();
        _passcodePanel = MakePanel("RolePasscodePanel", PolyScopeXTokens.CanvasBg, PolyScopeXTokens.BorderLine,
            _passcodeTitleText, passRow, new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Children = { _cancelRoleBtn, ConfirmRoleButton } });

        LockSessionButton = PolyScopeXTokens.CreateTouchButton("ModeLockSessionBtn", "Lock Session (→ Operator)", 240, 48, PolyScopeXTokens.SubtleBg, PolyScopeXTokens.TextPrimary);
        LockSessionButton.FontWeight = FontWeight.SemiBold; LockSessionButton.HorizontalAlignment = HorizontalAlignment.Stretch;
        LockSessionButton.BorderBrush = PolyScopeXTokens.BorderLine; LockSessionButton.BorderThickness = new Thickness(1);
        LockSessionButton.Click += (_, _) => { ClearSensitiveInputs(); RoleSwitchRequested?.Invoke(this, (HmiUserRole.Operator, "")); };

        _statusText = PolyScopeXTokens.MakeText(OfflineHint, 12, PolyScopeXTokens.TextMuted, wrap: true);
        Content = new ScrollViewer
        {
            Content = new StackPanel
            {
                Spacing = 10,
                Children = { PolyScopeXTokens.MakeText("Mode Selection & Role Auth (UP-03)", 15, PolyScopeXTokens.TextPrimary, FontWeight.Bold), modeGrid, _confirmPanel,
                    PolyScopeXTokens.MakeText("User Role (ADR-010 RBAC)", 13, PolyScopeXTokens.TextPrimary, FontWeight.Bold), roleRow, _passcodePanel, LockSessionButton, _statusText }
            }
        };
    }

    public void BindDaemon(CobotDaemonClient? client, CobotShellHost host, Action onUpdated)
    {
        if (_daemonBound) return;
        _daemonBound = true;
        ModeSwitchRequested += (_, mode) => HandleModeCommand(client?.SwitchOperationMode(mode), client, $"Mode {mode}", onUpdated);
        AutExtRequested += (_, enabled) => HandleModeCommand(client?.ConfigureAutExtMode(enabled), client, "AUT_EXT", onUpdated);
        RoleSwitchRequested += (_, req) =>
        {
            if (client is not { IsConnected: true }) { _statusText.Text = "Role switch unavailable: disconnected."; return; }
            var res = client.SwitchUserRole(req.Role, req.Passcode);
            if (res.Ok) { host.SetUserRole(req.Role); _ = client.PollNow(); _passcodePanel.IsVisible = false; _statusText.Text = $"Role switched: {req.Role}"; onUpdated(); }
            else _statusText.Text = $"{res.ErrorCode}: {res.Detail}";
        };
    }

    public void ApplyLiveState(SafetyBannerEvaluation eval, CellOperatingMode mode, HmiUserRole role, bool connected, in TelemetrySnapshotV11 snap, bool canDispatchMutators = true)
    {
        bool offline = !connected || eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry;
        _connectedFresh = !offline && snap.Status is { Configured: true };
        bool postflow = snap.BurstStatus?.PostflowGasActive ?? false;
        bool idle = _connectedFresh && canDispatchMutators && string.Equals(snap.Status!.RunnerState, "IDLE", StringComparison.OrdinalIgnoreCase) &&
                    !RobotStatePopoverView.IsBurstOrJobActive(snap.Status, snap.BurstStatus) && !postflow;
        bool safeIdle = idle && eval.State == SafetyBannerState.SafeReady;
        _canSwitchMode = safeIdle;
        ManualT1Button.IsEnabled = idle; AutoButton.IsEnabled = safeIdle; AutExtButton.IsEnabled = safeIdle;
        ManualT2Button.IsEnabled = false; // Always locked per B24-DEBT-01
        OperatorRoleButton.IsEnabled = ExpertRoleButton.IsEnabled = SafetyAdminRoleButton.IsEnabled = LockSessionButton.IsEnabled = _connectedFresh && canDispatchMutators;

        bool autExtActive = _connectedFresh && (mode == CellOperatingMode.AutExt || (mode == CellOperatingMode.Auto && snap.Wave7 is { Configured: true, AutExtEnabled: true }));
        HighlightCard(ManualT1Button, _connectedFresh && mode == CellOperatingMode.ManualT1);
        HighlightCard(AutoButton, _connectedFresh && mode == CellOperatingMode.Auto && !autExtActive);
        HighlightCard(AutExtButton, autExtActive);
        HighlightCard(OperatorRoleButton, role == HmiUserRole.Operator);
        HighlightCard(ExpertRoleButton, role == HmiUserRole.Expert);
        HighlightCard(SafetyAdminRoleButton, role == HmiUserRole.SafetyAdmin);
        if (offline) { ClearSensitiveInputs(); _statusText.Text = OfflineHint; }
        else if (!canDispatchMutators) { ClearSensitiveInputs(); _statusText.Text = "Mastership required before switching mode or role (ICD-07)."; }
        else if (_statusText.Text is OfflineHint or "Mastership required before switching mode or role (ICD-07).") _statusText.Text = "";
    }

    public void ClearSensitiveInputs()
    {
        PasscodeInputBox.Text = ""; PasscodeInputBox.PasswordChar = '•'; _toggleMaskBtn.Content = "Show";
        _passcodePanel.IsVisible = false; ClearPendingConfirm();
    }
    public void SetStatus(string message) => _statusText.Text = message ?? "";

    private void PromptClearAreaConfirm(bool autExt)
    {
        if (!_canSwitchMode) return;
        _pendingAutExt = autExt;
        _confirmPromptText.Text = autExt
            ? "Đảm bảo khu vực làm việc trống người trước khi kích hoạt External PLC (AUT_EXT qua CONFIGURE_AUT_EXT_CELL + AUTO)."
            : "Đảm bảo khu vực làm việc trống người trước khi chuyển sang Automatic (AUTO).";
        _confirmPanel.IsVisible = true;
    }
    private void CommitPendingModeConfirm()
    {
        bool autExt = _pendingAutExt; ClearPendingConfirm();
        if (!_canSwitchMode) return;
        if (autExt) AutExtRequested?.Invoke(this, true); else ModeSwitchRequested?.Invoke(this, CellOperatingMode.Auto);
    }
    private void ClearPendingConfirm() { _pendingAutExt = false; _confirmPanel.IsVisible = false; }
    private void OpenPasscodePrompt(HmiUserRole role)
    {
        if (!_connectedFresh) return;
        _pendingRole = role; _passcodeTitleText.Text = $"Nhập passcode xác thực {role}:";
        PasscodeInputBox.Text = ""; PasscodeInputBox.PasswordChar = '•'; _toggleMaskBtn.Content = "Show"; _passcodePanel.IsVisible = true;
    }
    private void SubmitPasscode()
    {
        string raw = PasscodeInputBox.Text ?? "";
        PasscodeInputBox.Text = ""; PasscodeInputBox.PasswordChar = '•'; _toggleMaskBtn.Content = "Show";
        if (!_connectedFresh) { _passcodePanel.IsVisible = false; return; }
        RoleSwitchRequested?.Invoke(this, (_pendingRole, raw));
    }
    private void HandleModeCommand(CobotCommandResult? res, CobotDaemonClient? client, string label, Action onUpdated)
    {
        if (res is null) { _statusText.Text = $"{label}: offline"; return; }
        if (client is { IsConnected: true }) _ = client.PollNow();
        _statusText.Text = res.Ok ? $"{label} applied." : $"{res.ErrorCode}: {res.Detail}";
        if (res.Ok) onUpdated();
    }
    private static Button MakeModeCard(string name, string text, string a11yName)
    {
        var btn = PolyScopeXTokens.CreateTouchButton(name, PolyScopeXTokens.MakeText(text, 12, PolyScopeXTokens.TextPrimary, FontWeight.SemiBold, true), 124, 56);
        btn.HorizontalAlignment = HorizontalAlignment.Stretch; btn.HorizontalContentAlignment = HorizontalAlignment.Left;
        btn.Padding = new Thickness(10, 8); AutomationProperties.SetName(btn, a11yName); return btn;
    }
    private static Button MakeRoleBtn(string name, string text)
    {
        var btn = PolyScopeXTokens.CreateTouchButton(name, text, 96, 48);
        btn.HorizontalAlignment = HorizontalAlignment.Stretch; btn.HorizontalContentAlignment = HorizontalAlignment.Center;
        btn.FontSize = 11.5; btn.FontWeight = FontWeight.SemiBold; AutomationProperties.SetName(btn, text); return btn;
    }
    private static Border MakePanel(string name, IBrush bg, IBrush border, params Control[] children)
    {
        var stack = new StackPanel { Spacing = 8 }; foreach (var c in children) stack.Children.Add(c);
        return new Border { Name = name, Background = bg, BorderBrush = border, BorderThickness = new Thickness(1), CornerRadius = new CornerRadius(8), Padding = new Thickness(10), IsVisible = false, Child = stack };
    }
    private static void HighlightCard(Button btn, bool active)
    {
        btn.Background = active ? PolyScopeXTokens.AccentBlueTint : PolyScopeXTokens.SurfaceBg;
        btn.BorderBrush = active ? PolyScopeXTokens.AccentBlue : PolyScopeXTokens.BorderLine;
        btn.BorderThickness = new Thickness(active ? 2 : 1);
    }
}
