using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using RobotHmi.Protocol;
using RobotHmi.Studio.Replay;

namespace RobotHmi.Studio.Flywheel;

/// <summary>
/// Avalonia Multimodal Replay D1..D10 panel (&lt; 1 ms scrubber + 11-axis joint &amp; D3/D7/D8/D9/D10 readouts).
/// </summary>
public sealed class SessionReplayPanel : StackPanel
{
    private readonly Slider _scrubber;
    private readonly TextBlock _syncStatusText, _jointReadoutText, _streamSummaryText;
    private bool _detached;

    public SessionReplayEngine Engine { get; }
    public string DisplayedSyncStatus => _syncStatusText.Text ?? "";
    public string DisplayedJointReadout => _jointReadoutText.Text ?? "";
    public string DisplayedStreamSummary => _streamSummaryText.Text ?? "";
    public event EventHandler<ReplayFrameSnapshot>? FrameSelected;

    public SessionReplayPanel(SessionReplayEngine? engine = null)
    {
        Engine = engine ?? new SessionReplayEngine();
        Spacing = 8;
        Margin = new Thickness(8);

        _syncStatusText = new TextBlock { Text = "Replay: No session loaded", FontWeight = FontWeight.Bold, Foreground = Brushes.Orange };
        _scrubber = new Slider { Minimum = 0.0, Maximum = 1.0, Value = 0.0, IsEnabled = false };
        _scrubber.PropertyChanged += (_, e) => { if (e.Property == Avalonia.Controls.Primitives.RangeBase.ValueProperty) ScrubTo(_scrubber.Value); };
        _jointReadoutText = new TextBlock { Text = "11-Axis Q: —", Foreground = Brushes.LightCyan, TextWrapping = TextWrapping.Wrap };
        _streamSummaryText = new TextBlock { Text = "D3/D7/D8/D9/D10: —", Foreground = Brushes.LightGray, TextWrapping = TextWrapping.Wrap };

        Children.Add(new TextBlock { Text = "Multimodal Session Replay (D1..D10, Sync < 1 ms)", FontWeight = FontWeight.Bold, Foreground = Brushes.White });
        Children.Add(_syncStatusText);
        Children.Add(_scrubber);
        Children.Add(_jointReadoutText);
        Children.Add(_streamSummaryText);
    }

    protected override void OnAttachedToVisualTree(VisualTreeAttachmentEventArgs e) { _detached = false; base.OnAttachedToVisualTree(e); }
    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e) { _detached = true; base.OnDetachedFromVisualTree(e); }

    public ReplayLoadResult LoadSession(string sessionDir, string? perceptionDataDir = null, string? allowedRoot = null)
    {
        var res = Engine.LoadSession(sessionDir, perceptionDataDir, allowedRoot);
        if (!Dispatcher.UIThread.CheckAccess())
        {
            Dispatcher.UIThread.Post(() => { if (!_detached) ApplyLoadResultUi(res); });
            return res;
        }
        if (!_detached) ApplyLoadResultUi(res);
        return res;
    }

    public ReplayFrameSnapshot? ScrubTo(double normalized01)
    {
        var frame = Engine.SeekNormalized(normalized01);
        if (frame is null) return null;
        if (!Dispatcher.UIThread.CheckAccess())
        {
            Dispatcher.UIThread.Post(() => { if (!_detached) ApplyFrameUi(frame); });
            return frame;
        }
        if (!_detached) ApplyFrameUi(frame);
        return frame;
    }

    private void ApplyLoadResultUi(ReplayLoadResult res)
    {
        _scrubber.IsEnabled = res.Ok;
        if (!res.Ok)
        {
            _syncStatusText.Text = $"Replay Load Failed: {res.ErrorCode} ({res.Detail})";
            _syncStatusText.Foreground = Brushes.IndianRed;
            _jointReadoutText.Text = "11-Axis Q: —";
            _streamSummaryText.Text = "D3/D7/D8/D9/D10: —";
            _scrubber.Value = 0.0;
            return;
        }
        _scrubber.Value = 0.0;
        var first = Engine.SeekNormalized(0.0);
        if (first is not null) ApplyFrameUi(first);
    }

    private void ApplyFrameUi(ReplayFrameSnapshot frame)
    {
        double skewUs = frame.D1SkewNs / 1000.0;
        _syncStatusText.Text = string.Create(CultureInfo.InvariantCulture,
            $"ts={frame.TargetTsNs} ns | D1 skew={skewUs:F1} us | Sync<1ms={(frame.Within1MsSync ? "PASS" : "WARN")} | ActiveJoints={frame.D1.ActiveJoints}");
        _syncStatusText.Foreground = frame.Within1MsSync ? Brushes.LightGreen : Brushes.Orange;
        _jointReadoutText.Text = "Q11: " + string.Join(", ",
            Enumerable.Range(0, 11).Select(i =>
            {
                if (i >= frame.D1.ActiveJoints) return $"A{i + 1}=—";
                bool prism = ((frame.D1.JointKindMask11 >> i) & 1) != 0;
                double si = frame.D1.Q11[i];
                double disp = prism ? HmiUnits.MetersToMm(si) : HmiUnits.RadToDeg(si);
                return prism
                    ? string.Create(CultureInfo.InvariantCulture, $"A{i + 1}={si:F3} m ({disp:F1} mm)")
                    : string.Create(CultureInfo.InvariantCulture, $"A{i + 1}={si:F3} rad ({disp:F2} deg)");
            }));
        string d3 = frame.D3 is { } w ? $"D3={w.State}(Arc={(w.ArcOn ? "ON" : "OFF")})" : "D3=—";
        string d7 = frame.D7 is { } o ? $"D7={o.Event}" : "D7=—";
        string d8 = frame.D8 is { } u ? $"D8={u.Event}" : "D8=—";
        string d9 = frame.D9 is { } a ? string.Create(CultureInfo.InvariantCulture, $"D9={a.Role}:{a.Model}@{a.ModelVersion}(d={a.DeltaMm:F2}mm/{a.DeltaDeg:F2}deg)") : "D9=—";
        string d10 = frame.D10 is { } s ? $"D10={s.Severity}:{s.Violation}" : "D10=CLEAN";
        _streamSummaryText.Text = $"{d3} | {d7} | {d8} | {d9} | {d10}";
        FrameSelected?.Invoke(this, frame);
    }
}

/// <summary>
/// Avalonia Data Flywheel &amp; Shadow Canary Governance dashboard panel.
/// </summary>
public sealed class FlywheelCanaryPanel : StackPanel
{
    private readonly TextBlock _dataPlaneBadgeText, _registryReadoutText, _shadowModeText, _divergenceText;
    private bool _detached;

    public FlywheelCanaryController Controller { get; }
    public string DisplayedDataPlaneBadge => _dataPlaneBadgeText.Text ?? "";
    public string DisplayedShadowMode => _shadowModeText.Text ?? "";
    public string DisplayedDivergence => _divergenceText.Text ?? "";

    public FlywheelCanaryPanel(FlywheelCanaryController? controller = null)
    {
        Controller = controller ?? new FlywheelCanaryController();
        Spacing = 8;
        Margin = new Thickness(8);

        _dataPlaneBadgeText = new TextBlock { Text = "DATA PLANE: UNKNOWN", FontWeight = FontWeight.Bold, Foreground = Brushes.Orange };
        _registryReadoutText = new TextBlock { Text = "MODEL: UNKNOWN", Foreground = Brushes.LightSkyBlue, TextWrapping = TextWrapping.Wrap };
        _shadowModeText = new TextBlock { Text = Controller.FormatShadowModeLabel(), FontWeight = FontWeight.Bold, Foreground = Brushes.LightGreen };
        _divergenceText = new TextBlock { Text = "Active vs Canary (D9): 0 shadow samples", Foreground = Brushes.LightGray, TextWrapping = TextWrapping.Wrap };

        Children.Add(new TextBlock { Text = "Data Flywheel & Shadow Canary Governance", FontWeight = FontWeight.Bold, Foreground = Brushes.White });
        Children.Add(_dataPlaneBadgeText);
        Children.Add(_registryReadoutText);
        Children.Add(_shadowModeText);
        Children.Add(_divergenceText);
        Children.Add(new TextBlock
        {
            Text = "Governance: REGISTER_CANARY_MODEL -> Default SHADOW_CANARY -> Review D9 Divergence -> 2-Step T1 Expert PROMOTE / ROLLBACK",
            Foreground = Brushes.LightGray, TextWrapping = TextWrapping.Wrap
        });
    }

    protected override void OnAttachedToVisualTree(VisualTreeAttachmentEventArgs e) { _detached = false; base.OnAttachedToVisualTree(e); }
    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e) { _detached = true; base.OnDetachedFromVisualTree(e); }

    public void RefreshView(bool isConnected)
    {
        if (!Dispatcher.UIThread.CheckAccess())
        {
            Dispatcher.UIThread.Post(() => { if (!_detached) RefreshView(isConnected); });
            return;
        }
        if (_detached) return;
        _dataPlaneBadgeText.Text = Controller.FormatDataPlaneBadge(isConnected);
        _registryReadoutText.Text = Controller.FormatDataPlaneReadout(isConnected);
        _shadowModeText.Text = Controller.FormatShadowModeLabel();
        var d = Controller.LastDivergence;
        _divergenceText.Text = d.ShadowCanaryCount == 0
            ? $"Active vs Canary (D9): 0 shadow samples (total D9={d.TotalD9Count})"
            : string.Create(CultureInfo.InvariantCulture,
                $"Active vs Canary (D9): n={d.ShadowCanaryCount} | dPos mean={d.MeanDeltaMm:F3} mm (max={d.MaxDeltaMm:F3} mm) | dRot mean={d.MeanDeltaDeg:F3} deg (max={d.MaxDeltaDeg:F3} deg) | lat max={d.MaxLatencyMs:F2} ms | overBudget={d.BudgetExceededCount} | nonOk={d.NonOkCount}");
    }
}
