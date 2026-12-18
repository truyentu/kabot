using System.Globalization;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Controls.Shapes;
using Avalonia.Layout;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Protocol;
using M = RobotHmi.Protocol.CellOperatingMode;
using S = RobotHmi.Abstractions.SafetyBannerState;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;

namespace RobotHmi.Cobot.Shell;

/// <summary>UR PolyScope X Dark Navy Footer (60 px): M1-05 Robot State popover, M1-06 Play/Pause/Step/Stop/BCO/Dry-Run, M1-07 Speed Override.</summary>
public sealed class PolyScopeXFooterBar : UserControl
{
    private static readonly IBrush DisabledFg = new SolidColorBrush(Color.Parse("#94A3B8")), DisabledBg = new SolidColorBrush(Color.Parse("#1E2F44"));
    private static readonly IBrush DarkBorder = new SolidColorBrush(Color.Parse("#334155")), HoverBg = new SolidColorBrush(Color.Parse("#293D54"));

    private readonly Ellipse _stateDot;
    private readonly TextBlock _stateLabel, _bcoText, _noticeText, _speedText, _capText;
    private readonly Border _bcoPill, _capPill;
    private double _overrideFrac = double.NaN;
    private bool _isPaused, _burstDryRun, _online, _daemonBound, _keypadOpen;
    private string _stepMode = "GO", _rpcNotice = "";
    private M _liveMode = M.ManualT1;
    private S _liveBanner = S.UnknownDisconnected;
    private TouchNumericKeypadDialog? _activeKeypad;

    public RobotStatePopoverView Popover { get; } = new();
    public Button RobotStateButton { get; }
    public Button PlayButton { get; }
    public Button PauseButton { get; }
    public Button StepButton { get; }
    public Button StopButton { get; }
    public Button DryRunButton { get; }
    public Button SpeedMinusButton { get; }
    public Button SpeedValueButton { get; }
    public Button SpeedPlusButton { get; }
    public Button StepGoMenuButton { get; }
    public Button StepMstepMenuButton { get; }
    public Button StepIstepMenuButton { get; }
    public string DisplayedRobotState => _stateLabel.Text ?? "";
    public string DisplayedSpeedText => _speedText.Text ?? "";
    public string DisplayedBcoText => _bcoText.Text ?? "";
    public string DisplayedCapText => _capText.Text ?? "";
    public string DisplayedNotice => _noticeText.Text ?? "";
    public string ActiveStepMode => _stepMode;
    public double CurrentOverrideFraction => _overrideFrac;

    public event EventHandler<(bool IsPaused, bool AllowT1DryRun)>? PlayOrResumeRequested;
    public event EventHandler? PauseRequested, StopRequested;
    public event EventHandler<string>? StepModeRequested;
    public event EventHandler<bool>? DryRunToggleRequested;
    public event EventHandler<double>? SpeedOverrideRequested, SpeedKeypadRequested;

    public PolyScopeXFooterBar()
    {
        _stateDot = new Ellipse { Width = 12, Height = 12, Fill = T.DisconnectedCrimson, VerticalAlignment = VerticalAlignment.Center };
        _stateLabel = T.MakeText("Disconnected", 12, Brushes.White, FontWeight.SemiBold);
        RobotStateButton = T.CreateTouchButton("FooterRobotStateBtn", MakeRow(8, _stateDot, _stateLabel), 152, 48, T.FooterSurface, Brushes.White);
        RobotStateButton.BorderBrush = T.AccentBlue; RobotStateButton.Padding = new Thickness(10, 4);
        RobotStateButton.Flyout = new Flyout { Placement = PlacementMode.TopEdgeAlignedLeft, Content = Popover };
        AutomationProperties.SetName(RobotStateButton, "Robot State");

        PlayButton = MakeDarkBtn("FooterPlayBtn", "▶", 48, 48, T.SafeGreen, "Play or Resume", 13, 10, false);
        PlayButton.Click += (_, _) => PlayOrResumeRequested?.Invoke(this, (_isPaused, _burstDryRun));
        PauseButton = MakeDarkBtn("FooterPauseBtn", "❚❚", 48, 48, T.FooterSurface, "Pause", 13, 10, false);
        PauseButton.Click += (_, _) => PauseRequested?.Invoke(this, EventArgs.Empty);

        StepGoMenuButton = T.CreateTouchButton("StepModeGoBtn", "#GO (Continuous)", 172, 48);
        StepMstepMenuButton = T.CreateTouchButton("StepModeMstepBtn", "#MSTEP (Motion Step · T1)", 172, 48);
        StepIstepMenuButton = T.CreateTouchButton("StepModeIstepBtn", "#ISTEP (Instruction · T1)", 172, 48);
        StepGoMenuButton.Click += (_, _) => PickStepMode("GO"); StepMstepMenuButton.Click += (_, _) => PickStepMode("MSTEP"); StepIstepMenuButton.Click += (_, _) => PickStepMode("ISTEP");
        StepButton = MakeDarkBtn("FooterStepBtn", "▶| #GO", 74, 48, T.FooterSurface, "Step Mode", 13, 10, false);
        StepButton.Flyout = new Flyout { Placement = PlacementMode.Top, Content = new StackPanel { Spacing = 6, Children = { StepGoMenuButton, StepMstepMenuButton, StepIstepMenuButton } } };

        StopButton = MakeDarkBtn("FooterEmergencyStopBtn", "■ STOP", 82, 48, T.FaultRed, "Emergency Stop Job", 13, 10, true);
        StopButton.BorderBrush = Brushes.White; StopButton.BorderThickness = new Thickness(1.5); StopButton.Margin = new Thickness(16, 0, 6, 0);
        StopButton.Click += (_, _) => StopRequested?.Invoke(this, EventArgs.Empty);

        _bcoPill = T.CreatePill("BCO: —", T.FooterSurface, Brushes.White, out _bcoText, Brushes.Transparent);
        DryRunButton = MakeDarkBtn("FooterDryRunBtn", "DRY", 58, 44, T.FooterSurface, "Dry Run Arc Off", 12, 8, false);
        DryRunButton.Click += (_, _) => DryRunToggleRequested?.Invoke(this, !_burstDryRun);
        _noticeText = T.MakeText("", 11, T.AmberTint, FontWeight.SemiBold);
        _noticeText.MaxWidth = 220; _noticeText.TextTrimming = TextTrimming.CharacterEllipsis;
        var centerRow = MakeRow(8, PlayButton, PauseButton, StepButton, StopButton, _bcoPill, DryRunButton, _noticeText);
        centerRow.HorizontalAlignment = HorizontalAlignment.Center;

        SpeedMinusButton = MakeDarkBtn("FooterSpeedMinusBtn", "−", 44, 44, T.FooterSurface, "Decrease Speed Override", 18, 8, false);
        SpeedMinusButton.Click += (_, _) => StepOverride(-5.0);
        _speedText = T.MakeText("— %", 16, Brushes.White, FontWeight.Bold);
        SpeedValueButton = MakeDarkBtn("FooterSpeedValueBtn", _speedText, 68, 44, T.FooterSurface, "Speed Override Percent", 16, 8, false);
        SpeedValueButton.Click += (_, _) => { if (_online) SpeedKeypadRequested?.Invoke(this, double.IsFinite(_overrideFrac) ? Math.Round(_overrideFrac * 100.0, 1) : 25.0); };
        SpeedPlusButton = MakeDarkBtn("FooterSpeedPlusBtn", "+", 44, 44, T.FooterSurface, "Increase Speed Override", 18, 8, false);
        SpeedPlusButton.Click += (_, _) => StepOverride(5.0);
        _capPill = T.CreatePill("Cap (F058): UNKNOWN", T.FooterSurface, Brushes.White, out _capText, Brushes.Transparent);
        var rightRow = MakeRow(6, SpeedMinusButton, SpeedValueButton, SpeedPlusButton, _capPill);

        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,*,Auto"), VerticalAlignment = VerticalAlignment.Center };
        Grid.SetColumn(RobotStateButton, 0); Grid.SetColumn(centerRow, 1); Grid.SetColumn(rightRow, 2);
        grid.Children.Add(RobotStateButton); grid.Children.Add(centerRow); grid.Children.Add(rightRow);
        var footer = new Border { Name = "PolyScopeXFooterBar", MinHeight = T.FooterHeight, Background = T.FooterNavy, Padding = new Thickness(10, 6), Child = grid };
        footer.Resources["ButtonForegroundDisabled"] = DisabledFg; footer.Resources["ButtonBackgroundDisabled"] = DisabledBg;
        footer.Resources["ButtonBorderBrushDisabled"] = DarkBorder; footer.Resources["ButtonForegroundPointerOver"] = Brushes.White;
        footer.Resources["ButtonBackgroundPointerOver"] = HoverBg; Content = footer;
    }

    public void BindDaemon(CobotDaemonClient? client, Func<bool> ackFault, Window owner, Func<bool> isClosed)
    {
        if (_daemonBound) return;
        _daemonBound = true;
        PlayOrResumeRequested += (_, req) => Exec(client?.StartOrResumeJob(req.IsPaused, req.AllowT1DryRun), client, "Start/Resume");
        PauseRequested += (_, _) => Exec(client?.SendCommand("PAUSE_JOB"), client, "Pause");
        StepModeRequested += (_, mode) => Exec(client?.SetStepMode(mode), client, $"Step #{mode}");
        StopRequested += (_, _) => Exec(client?.SendCommand("STOP_JOB"), client, "Stop", pollAfter: false);
        DryRunToggleRequested += (_, dry) => Exec(client?.SetWeldDryRun(dry), client, dry ? "Dry-Run ON" : "Dry-Run OFF");
        SpeedOverrideRequested += (_, frac) => Exec(client?.SetSpeedOverride(frac), client, "Speed Override");
        SpeedKeypadRequested += (_, pct) => _ = OpenSpeedKeypadAsync(owner, client, pct, isClosed);
        Popover.StartHomingRequested += (_, _) => ExecPopover(client?.StartHoming(), client, "Start Homing");
        Popover.StopHomingRequested += (_, _) => ExecPopover(client?.StopHoming(), client, "Stop Homing", pollAfter: false);
        Popover.Cia402StepRequested += (_, cw) => ExecPopover(client?.StepCia402DriveState(cw), client, $"CiA-402 0x{cw:X4}");
        Popover.AckFaultRequested += (_, _) => Popover.SetStatus(ackFault() ? "Safety fault acknowledged." : "Fault ACK rejected or hardware pin active.");
    }

    public bool ApplySpeedOverridePercent(CobotDaemonClient? client, double percent)
    {
        if (client is not { IsConnected: true } || !TryComputeOverrideFraction(percent, out double frac)) return false;
        var res = client.SetSpeedOverride(frac);
        _rpcNotice = res.Ok ? "" : $"{res.ErrorCode}: {res.Detail}";
        SetNoticeDisplay(_rpcNotice); _ = client.PollNow(); return res.Ok;
    }

    private async Task OpenSpeedKeypadAsync(Window owner, CobotDaemonClient? client, double currentPct, Func<bool> isClosed)
    {
        if (_keypadOpen || isClosed() || !_online || client is not { IsConnected: true }) return;
        _keypadOpen = true; long epoch = client.SessionEpoch; var mode = _liveMode;
        try
        {
            _activeKeypad = new TouchNumericKeypadDialog("Speed Override", "%", currentPct, 0.0, 100.0);
            double? res = await _activeKeypad.ShowDialog<double?>(owner);
            if (!isClosed() && _online && _liveBanner == S.SafeReady && client.IsConnected && client.SessionEpoch == epoch && _liveMode == mode && res is { } pct)
                ApplySpeedOverridePercent(client, pct);
        }
        catch { }
        finally { _activeKeypad = null; _keypadOpen = false; }
    }

    public void ApplyLiveState(SafetyBannerEvaluation eval, M mode, bool connected, in TelemetrySnapshotV11 snap, bool canDispatchMutators = true, string? backendBadge = null)
    {
        Popover.ApplyLiveState(eval, mode, connected, in snap, canDispatchMutators, backendBadge);
        bool offline = !connected || eval.State is S.UnknownDisconnected or S.StaleTelemetry;
        _liveMode = mode; _liveBanner = eval.State; _online = !offline && snap.Status is { Configured: true };
        StopButton.IsEnabled = true; // G-NEG-03: STOP is NEVER disabled
        if (offline || eval.State == S.FaultOrEstop || !canDispatchMutators) _activeKeypad?.Close(null);
        if (!_online)
        {
            _overrideFrac = double.NaN; _isPaused = false; _burstDryRun = false; _rpcNotice = "";
            _stateDot.Fill = T.DisconnectedCrimson; _stateLabel.Text = eval.State == S.StaleTelemetry ? "Stale (>250 ms)" : "Disconnected";
            PlayButton.IsEnabled = PauseButton.IsEnabled = StepButton.IsEnabled = DryRunButton.IsEnabled = false; PlayButton.Content = "▶";
            SpeedMinusButton.IsEnabled = SpeedValueButton.IsEnabled = SpeedPlusButton.IsEnabled = false;
            _speedText.Text = "— %"; _bcoText.Text = "BCO: —"; _bcoPill.Background = T.FooterSurface;
            _capText.Text = "Cap (F058): UNKNOWN"; SetNoticeDisplay(""); return;
        }

        var st = snap.Status!; var bs = snap.BurstStatus; var w8 = snap.Wave8;
        bool homing = string.Equals(st.RunnerState, "HOMING", StringComparison.OrdinalIgnoreCase);
        bool running = st.RunnerState is "TRAJECTORY_ACTIVE" or "HOMING" or "JOGGING" or "STOPPING_HOLD" ||
                       st.JobState is "RUNNING" or "PAUSING" or "STOPPING" ||
                       bs?.OrchestratorState is "RUNNING_BURST" or "WAITING_IO" or "ISR_BRAKING" or "ISR_ACTIVE";
        _isPaused = st.JobState == "PAUSED" || bs?.OrchestratorState == "PAUSED";
        _burstDryRun = bs?.BurstDryRun ?? snap.BurstWeldState?.DryRun ?? snap.WeldState?.DryRun ?? false;
        _stepMode = string.IsNullOrWhiteSpace(bs?.StepMode) ? "GO" : bs.StepMode.TrimStart('#');
        _overrideFrac = double.IsFinite(st.SpeedOverride) ? Math.Clamp(st.SpeedOverride, 0.0, 1.0) : double.NaN;
        _stateDot.Fill = eval.State == S.FaultOrEstop ? T.FaultRed : homing ? T.AccentBlue : T.SafeGreen;
        _stateLabel.Text = eval.State == S.FaultOrEstop ? "Fault / E-Stop" : homing ? "Homing..." : running ? "Running" : _isPaused ? "Paused" : "Ready (Idle)";

        bool ciaBlocked = w8 is { Configured: true, Cia402Armed: true, Cia402OperationEnabled: false };
        bool servoOk = st.Configured && st.IsHomed && !ciaBlocked &&
                       snap.IoState is { Configured: true, EstopActive: false, DriveFaultActive: false, DriveFaultLatched: false, DriveFaultPinActive: false };
        bool bcoRequired = bs is not null && !bs.BcoComplete && bs.OrchestratorState is "LOADED_BCO_REQUIRED" or "READY" or "PAUSED";
        bool pausedInSeamNeedsAck = (bs?.PausedInSeam ?? false) &&
            (!(bs?.WeldInterruptAcked ?? false) || (!_burstDryRun && !(bs?.SeamOverlapRestartReady ?? false)));

        PlayButton.IsEnabled = canDispatchMutators && IsPlayOrResumePermitted(eval.State, servoOk, !bcoRequired, _overrideFrac, w8?.BeadRejectLatched ?? false, pausedInSeamNeedsAck, running);
        PlayButton.Content = _isPaused ? "▶ RES" : (_burstDryRun ? "▶ DRY" : "▶");
        PauseButton.IsEnabled = canDispatchMutators && running && eval.State == S.SafeReady;
        StepButton.IsEnabled = canDispatchMutators && eval.State == S.SafeReady; StepButton.Content = $"▶| #{_stepMode}";
        StepGoMenuButton.IsEnabled = canDispatchMutators; StepMstepMenuButton.IsEnabled = StepIstepMenuButton.IsEnabled = canDispatchMutators && mode == M.ManualT1;
        _bcoText.Text = bcoRequired ? "BCO: REQ" : "BCO: OK"; _bcoPill.Background = bcoRequired ? T.AmberText : T.SafeGreen;
        DryRunButton.IsEnabled = canDispatchMutators && mode == M.ManualT1 && !running && !_isPaused && eval.State == S.SafeReady;
        DryRunButton.Background = _burstDryRun ? T.AccentBlue : T.FooterSurface;

        SpeedMinusButton.IsEnabled = SpeedValueButton.IsEnabled = SpeedPlusButton.IsEnabled = canDispatchMutators;
        _speedText.Text = double.IsFinite(_overrideFrac) ? string.Format(CultureInfo.InvariantCulture, "{0:0}%", Math.Round(_overrideFrac * 100.0)) : "— %";
        bool autExt = mode == M.AutExt || (mode == M.Auto && snap.Wave7 is { Configured: true, AutExtEnabled: true });
        _capText.Text = mode == M.ManualT1 ? "T1 <= 250 mm/s · T2 LOCK" : (autExt ? "AUT_EXT · T2 LOCK" : $"{mode} · T2 LOCK");

        bool arcZeroWarn = double.IsFinite(_overrideFrac) && _overrideFrac <= 0.0 &&
            (bs?.ArcEnableCmd == true || snap.BurstWeldState?.ArcOn == true || snap.BurstWeldState?.ArcCmd == true || snap.WeldState?.ArcOn == true || snap.WeldState?.ArcCmd == true);
        SetNoticeDisplay(ciaBlocked ? "CIA402_NOT_OP_ENABLED"
            : !canDispatchMutators ? "MASTERSHIP LOCKED"
            : arcZeroWarn ? "0% Speed — Pause Triggered"
            : pausedInSeamNeedsAck ? "Paused in seam — Ack Weld Interrupt / Seam Overlap (M8-03)"
            : double.IsFinite(_overrideFrac) && _overrideFrac <= 0.0 && _isPaused ? "Speed 0% — raise override to Resume" : _rpcNotice);
    }

    public void SetNotice(string message) { _rpcNotice = message ?? ""; SetNoticeDisplay(_rpcNotice); }
    public static bool IsPlayOrResumePermitted(S state, bool servoOk, bool bcoOk, double overrideFraction, bool beadRejectLatched, bool pausedInSeamNeedsAck, bool alreadyRunning) =>
        state == S.SafeReady && servoOk && bcoOk && double.IsFinite(overrideFraction) &&
        overrideFraction > 0.0 && !beadRejectLatched && !pausedInSeamNeedsAck && !alreadyRunning;
    public static bool TryComputeOverrideFraction(double percent, out double fraction)
    {
        fraction = double.NaN;
        if (!double.IsFinite(percent) || percent is < 0.0 or > 100.0) return false;
        double f = Math.Clamp(percent / 100.0, 0.0, 1.0); fraction = f == 0.0 ? 0.0 : f; return true;
    }

    private void StepOverride(double deltaPct)
    {
        if (!_online || !double.IsFinite(_overrideFrac)) return;
        if (TryComputeOverrideFraction(Math.Clamp(Math.Round(_overrideFrac * 100.0) + deltaPct, 0.0, 100.0), out double frac)) SpeedOverrideRequested?.Invoke(this, frac);
    }
    private void PickStepMode(string mode) { StepButton.Flyout?.Hide(); StepModeRequested?.Invoke(this, mode); }
    private void SetNoticeDisplay(string msg) { _noticeText.Text = msg; ToolTip.SetTip(_noticeText, string.IsNullOrEmpty(msg) ? null : msg); }
    private void Exec(CobotCommandResult? res, CobotDaemonClient? client, string label, bool pollAfter = true)
    {
        if (res is null) { SetNotice($"{label}: offline"); return; }
        _rpcNotice = res.Ok ? "" : $"{res.ErrorCode}: {res.Detail}"; SetNoticeDisplay(_rpcNotice);
        if (pollAfter && client is { IsConnected: true }) _ = client.PollNow();
    }
    private void ExecPopover(CobotCommandResult? res, CobotDaemonClient? client, string label, bool pollAfter = true)
    {
        if (res is null) { Popover.SetStatus($"{label}: offline"); return; }
        if (pollAfter && client is { IsConnected: true }) _ = client.PollNow();
        Popover.SetStatus(res.Ok ? $"{label} OK." : $"{label} rejected: {res.ErrorCode}");
    }
    private static StackPanel MakeRow(double spacing, params Control[] items)
    {
        var p = new StackPanel { Orientation = Orientation.Horizontal, Spacing = spacing, VerticalAlignment = VerticalAlignment.Center };
        foreach (var c in items) p.Children.Add(c); return p;
    }
    private static Button MakeDarkBtn(string name, object content, double w, double h, IBrush bg, string a11y, double fontSize, double radius, bool enabled)
    {
        var btn = T.CreateTouchButton(name, content, w, h, bg, Brushes.White);
        btn.FontWeight = FontWeight.Bold; btn.FontSize = fontSize; btn.CornerRadius = new CornerRadius(radius);
        btn.IsEnabled = enabled; btn.BorderBrush = DarkBorder; btn.BorderThickness = new Thickness(1);
        AutomationProperties.SetName(btn, a11y); return btn;
    }
}
