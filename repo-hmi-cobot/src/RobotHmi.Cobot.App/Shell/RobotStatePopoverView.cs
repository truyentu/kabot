using System.Globalization;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.Shell;

/// <summary>M1-05 Robot State popover: Status/Io/CiA-402/Payload telemetry + Homing, CiA-402 Step Enable, and fail-closed ACK Fault.</summary>
public sealed class RobotStatePopoverView : UserControl
{
    private readonly TextBlock _runnerText, _ioText, _cia402Text, _payloadText, _statusText;
    private ushort _nextCia402Cw = 0x0006;

    public Button StartHomingButton { get; }
    public Button StopHomingButton { get; }
    public Button Cia402StepButton { get; }
    public Button AckFaultButton { get; }
    public string DisplayedRunnerSummary => _runnerText.Text ?? "";
    public string DisplayedIoSummary => _ioText.Text ?? "";
    public string DisplayedCia402Summary => _cia402Text.Text ?? "";
    public string DisplayedPayloadSummary => _payloadText.Text ?? "";
    public string ActionStatusMessage => _statusText.Text ?? "";
    public ushort NextCia402Controlword => _nextCia402Cw;

    public event EventHandler? StartHomingRequested, StopHomingRequested, AckFaultRequested;
    public event EventHandler<ushort>? Cia402StepRequested;

    public RobotStatePopoverView()
    {
        _runnerText = PolyScopeXTokens.MakeText("Runner: UNKNOWN | Homed: UNKNOWN", 12, PolyScopeXTokens.TextPrimary, FontWeight.SemiBold, true);
        _ioText = PolyScopeXTokens.MakeText("Drive: UNKNOWN | E-Stop: UNKNOWN | Fault: UNKNOWN", 12, PolyScopeXTokens.TextMuted, wrap: true);
        _cia402Text = PolyScopeXTokens.MakeText("CiA-402: UNKNOWN", 12, PolyScopeXTokens.TextMuted, wrap: true);
        _payloadText = PolyScopeXTokens.MakeText(Wave7CellSplineSupervisionFormatter.UnknownPayloadBadge, 12, PolyScopeXTokens.TextMuted, wrap: true);
        _statusText = PolyScopeXTokens.MakeText("", 11, PolyScopeXTokens.TextMuted, wrap: true);

        StartHomingButton = MakeBtn("PopoverStartHomingBtn", "Start Homing", 148, PolyScopeXTokens.AccentBlue, Brushes.White, false, true, () => StartHomingRequested?.Invoke(this, EventArgs.Empty));
        StopHomingButton = MakeBtn("PopoverStopHomingBtn", "Stop Homing", 148, PolyScopeXTokens.Brush(0xC2, 0x41, 0x0C), Brushes.White, true, true, () => StopHomingRequested?.Invoke(this, EventArgs.Empty));
        Cia402StepButton = MakeBtn("PopoverCia402StepBtn", "CiA-402 Step Enable", 156, PolyScopeXTokens.AmberTint, PolyScopeXTokens.AmberText, false, false, () => Cia402StepRequested?.Invoke(this, _nextCia402Cw));
        AckFaultButton = MakeBtn("PopoverAckFaultBtn", "Ack Safety Fault", 148, PolyScopeXTokens.ErrorTint, PolyScopeXTokens.FaultRed, false, false, () => AckFaultRequested?.Invoke(this, EventArgs.Empty));

        var infoCard = new Border
        {
            Background = PolyScopeXTokens.CanvasBg, BorderBrush = PolyScopeXTokens.BorderLine, BorderThickness = new Thickness(1),
            CornerRadius = new CornerRadius(8), Padding = new Thickness(10),
            Child = new StackPanel { Spacing = 4, Children = { _runnerText, _ioText, _cia402Text, _payloadText } }
        };
        Content = new StackPanel
        {
            MinWidth = 376, Spacing = 10, Margin = new Thickness(4),
            Children =
            {
                PolyScopeXTokens.MakeText("Robot State · Power / Homing / CiA-402", 14, PolyScopeXTokens.TextPrimary, FontWeight.Bold), infoCard,
                new StackPanel { Orientation = Orientation.Horizontal, Spacing = 12, Children = { StartHomingButton, StopHomingButton } },
                new StackPanel { Orientation = Orientation.Horizontal, Spacing = 12, Children = { Cia402StepButton, AckFaultButton } }, _statusText
            }
        };
    }

    public void ApplyLiveState(SafetyBannerEvaluation eval, CellOperatingMode mode, bool connected, in TelemetrySnapshotV11 snap, bool canDispatchMutators = true, string? backendBadge = null)
    {
        bool offline = !connected || eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry;
        if (offline || snap.Status is not { Configured: true } st)
        {
            _runnerText.Text = eval.State == SafetyBannerState.StaleTelemetry ? "Runner: STALE (>250 ms) | Homed: UNKNOWN" : "Runner: DISCONNECTED | Homed: UNKNOWN";
            _ioText.Text = "Drive: UNKNOWN | E-Stop: UNKNOWN | Fault: UNKNOWN";
            _cia402Text.Text = "CiA-402: UNKNOWN"; _cia402Text.Foreground = PolyScopeXTokens.FaultRed;
            _payloadText.Text = Wave7CellSplineSupervisionFormatter.UnknownPayloadBadge;
            StartHomingButton.IsEnabled = false; StopHomingButton.IsEnabled = eval.State == SafetyBannerState.StaleTelemetry;
            Cia402StepButton.IsVisible = Cia402StepButton.IsEnabled = AckFaultButton.IsVisible = AckFaultButton.IsEnabled = false;
            return;
        }

        _runnerText.Text = $"Runner: {st.RunnerState} | Homed: {(st.IsHomed ? "YES" : "NO")} | Mode: {mode}";
        bool ioOk = snap.IoState is { Configured: true };
        bool estop = !ioOk || snap.IoState!.EstopActive;
        bool hwPin = estop || snap.IoState!.DriveFaultPinActive || string.Equals(eval.Reason, "ESTOP_ACTIVE", StringComparison.Ordinal);
        string faultLabel = !ioOk ? "UNKNOWN" : (snap.IoState!.DriveFaultPinActive ? "HW_PIN_ACTIVE" : snap.IoState.DriveFaultLatched ? "LATCHED" : snap.IoState.DriveFaultActive ? "ACTIVE" : "CLEAR");
        _ioText.Text = ioOk
            ? $"Drive: {(snap.IoState!.DriveRunning ? "RUNNING" : "IDLE")} | E-Stop: {(estop ? "ACTIVE" : "CLEAR")} | Fault: {faultLabel}"
            : "Drive: UNKNOWN | E-Stop: UNKNOWN | Fault: UNKNOWN";

        var w8 = snap.Wave8;
        if (w8 is { Configured: true, Cia402Armed: true })
        {
            string ciaFlag = w8.Cia402OperationEnabled ? "OP_ENABLED" : "CIA402_NOT_OP_ENABLED";
            _cia402Text.Text = string.Format(CultureInfo.InvariantCulture, "CiA-402: {0} [{1}] SW=0x{2:X4} CW=0x{3:X4}", w8.Cia402State, ciaFlag, w8.Cia402Statusword, w8.Cia402Controlword);
            _cia402Text.Foreground = w8.Cia402OperationEnabled ? PolyScopeXTokens.SafeGreen : PolyScopeXTokens.FaultRed;
            _nextCia402Cw = ComputeNextCia402Controlword(w8);
            Cia402StepButton.IsVisible = true; Cia402StepButton.IsEnabled = canDispatchMutators && !hwPin && !w8.Cia402OperationEnabled;
            Cia402StepButton.Content = $"CiA-402 Step (0x{_nextCia402Cw:X4})";
        }
        else
        {
            _cia402Text.Text = string.IsNullOrWhiteSpace(backendBadge) ? "CiA-402: UNARMED" : $"CiA-402: UNARMED {backendBadge}"; _cia402Text.Foreground = PolyScopeXTokens.TextMuted;
            Cia402StepButton.IsVisible = Cia402StepButton.IsEnabled = false;
        }

        string plGate = snap.Wave7 is { Configured: true } w7 ? (w7.PayloadGateOk ? "GATE OK" : $"BLOCKED ({w7.PayloadStatus})") : "UNKNOWN";
        _payloadText.Text = $"{Wave7CellSplineSupervisionFormatter.FormatPayloadBadge(true, snap.Wave7)} | {plGate}";
        bool burstActive = IsBurstOrJobActive(st, snap.BurstStatus);
        StartHomingButton.IsEnabled = canDispatchMutators && eval.State == SafetyBannerState.SafeReady && mode == CellOperatingMode.ManualT1 && !burstActive;
        StopHomingButton.IsEnabled = true;
        AckFaultButton.IsVisible = eval.State == SafetyBannerState.FaultOrEstop;
        AckFaultButton.IsEnabled = canDispatchMutators && eval.State == SafetyBannerState.FaultOrEstop && !hwPin;
    }

    public void SetStatus(string message) => _statusText.Text = message ?? "";

    public static ushort ComputeNextCia402Controlword(Wave8CellOpsStateDto? w8)
    {
        if (w8 is null) return 0x0006;
        string st = (w8.Cia402State ?? "").ToUpperInvariant();
        if (st == "FAULT_REACTION_ACTIVE") return 0x0000;
        if (w8.Cia402FaultLatched || st == "FAULT") return (w8.Cia402Controlword & 0x0080) != 0 ? (ushort)0x0000 : (ushort)0x0080;
        return st switch { "READY_TO_SWITCH_ON" => 0x0007, "SWITCHED_ON" or "OPERATION_ENABLED" => 0x000F, _ => 0x0006 };
    }

    public static bool IsBurstOrJobActive(StatusSnapshotDto? st, BurstStatusExtensionDto? bs) =>
        st?.RunnerState is "TRAJECTORY_ACTIVE" or "HOMING" or "JOGGING" or "STOPPING_HOLD" ||
        st?.JobState is "RUNNING" or "PAUSED" or "PAUSING" or "STOPPING" ||
        bs?.OrchestratorState is "RUNNING_BURST" or "PAUSED" or "WAITING_IO" or "ISR_BRAKING" or "ISR_ACTIVE" ||
        (bs?.PausedInSeam ?? false);

    private static Button MakeBtn(string name, string text, double w, IBrush bg, IBrush fg, bool enabled, bool visible, Action onClick)
    {
        var btn = PolyScopeXTokens.CreateTouchButton(name, text, w, 48, bg, fg);
        btn.FontWeight = FontWeight.Bold; btn.IsEnabled = enabled; btn.IsVisible = visible;
        AutomationProperties.SetName(btn, text); btn.Click += (_, _) => onClick(); return btn;
    }
}
