using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Support;

/// <summary>Help > Info screen (UI09-HELP-INFO-R01 B01). 0 implicit IPC on OpenPage.</summary>
public sealed partial class HelpInfoViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private bool _busy, _disposed;
    private string? _page;
    private string _infoTab = "Info";
    private string? _notice;
    private string _bundleLabel = "diag_bundle_01";
    private string? _bundleLabelError;

    public SupportInfo? SupportInfoData { get; private set; }
    public CycleTimingData? CycleTiming { get; private set; }
    public BundleReceipt? LatestBundleReceipt { get; private set; }

    public HelpInfoViewModel(HmiSessionContext session)
    {
        _session = session;
        NavigateCommand = new RelayCommand<string>(
            id => { if (!Busy && id != null) NavigationRequested?.Invoke(id); },
            _ => !Busy);
        RefreshCommand = new AsyncRelayCommand(
            ExecuteRefreshAsync,
            () => !Busy && _session.State.IsConnected && _session.Runtime.Fresh);
        ResetCycleCountersCommand = new AsyncRelayCommand(
            ExecuteResetCycleAsync,
            () => !Busy && IsExpert && Connected && Fresh);
        ExportBundleCommand = new AsyncRelayCommand(
            ExecuteExportBundleAsync,
            () => !Busy && Connected && Fresh && BundleLabelError == null
                && !string.IsNullOrEmpty(BundleLabel));
        TabSwitchCommand = new RelayCommand<string>(
            tab => { if (tab is "Info" or "Robot" or "Cycle" or "Bundle") InfoTab = tab; });
        session.Changed += Refresh;
        session.Runtime.Changed += Refresh;
    }

    public event Action<string>? NavigationRequested;
    public bool Busy => _busy;
    public string Page => _page ?? "info";
    public string Title => "Help / Info";
    public string Breadcrumb => _page switch
    {
        "bundle" => "Help  ▸  Info  ▸  Support bundle",
        "cycle" => "Help  ▸  Info  ▸  Cycle timing",
        "robot" => "Help  ▸  Info  ▸  Robot / Station",
        _ => "Help  ▸  Info"
    };

    public string InfoTab
    {
        get => _infoTab;
        set
        {
            if (value is "Info" or "Robot" or "Cycle" or "Bundle" && _infoTab != value)
            { _infoTab = value; OnPropertyChanged(); Refresh(); }
        }
    }

    public bool IsInfoTab => _infoTab == "Info";
    public bool IsRobotTab => _infoTab == "Robot";
    public bool IsCycleTab => _infoTab == "Cycle";
    public bool IsBundleTab => _infoTab == "Bundle";
    public bool HasBundleError => !string.IsNullOrEmpty(BundleLabelError);
    public bool HasBundleValid => string.IsNullOrEmpty(BundleLabelError) && !string.IsNullOrEmpty(BundleLabel);
    public bool HasBundleReceipt => LatestBundleReceipt != null;

    public string? Notice { get => _notice; private set => SetProperty(ref _notice, value); }

    public string BundleLabel
    {
        get => _bundleLabel;
        set
        {
            if (SetProperty(ref _bundleLabel, value))
            {
                var v = SupportBundleValidation.ValidateSafeBundleLabel(value);
                BundleLabelError = v.Ok ? null : v.Error;
                OnPropertyChanged(nameof(HasBundleError));
                OnPropertyChanged(nameof(HasBundleValid));
                OnPropertyChanged(nameof(BundleTargetPreview));
            }
        }
    }

    public string? BundleLabelError
    {
        get => _bundleLabelError;
        private set
        {
            SetProperty(ref _bundleLabelError, value);
            OnPropertyChanged(nameof(HasBundleError));
            OnPropertyChanged(nameof(HasBundleValid));
            ExportBundleCommand.NotifyCanExecuteChanged();
        }
    }

    public string BundleTargetPreview => $"Label valid · target: <workspace>/SupportBundles/<utc>_{BundleLabel}/";

    private bool Connected => _session.State.IsConnected;
    private bool Fresh => _session.Runtime.Fresh;
    private bool IsExpert => Fresh && _session.Runtime.Facts is { } f
        && f.GetProperty("role").GetString() == "Expert";

    public IRelayCommand<string> NavigateCommand { get; }
    public IRelayCommand<string> TabSwitchCommand { get; }
    public IAsyncRelayCommand RefreshCommand { get; }
    public IAsyncRelayCommand ResetCycleCountersCommand { get; }
    public IAsyncRelayCommand ExportBundleCommand { get; }

    public string QualityBadge => Fresh ? "FRESH SYNC" : Connected ? "STALE" : "OFFLINE";
    public string QualityColor => Fresh ? "#22C55E" : Connected ? "#EAB308" : "#DC2626";

    public string SessionDisplay => _session.State.IsConnected
        ? $"{_session.State.SourceSession} · " +
          (Fresh && _session.Runtime.Facts is { } f
              ? $"{f.GetProperty("role").GetString()} · {f.GetProperty("sim_mode").GetString()}"
              : "UNKNOWN")
        : "DISCONNECTED";

    public string RtHonestyBannerText
    {
        get
        {
            var p = CycleTiming?.Platform;
            var os = string.IsNullOrEmpty(p?.HostOs) ? "Windows" : p.HostOs;
            var kern = string.IsNullOrEmpty(p?.KernelVersion) ? "Windows-NT" : p.KernelVersion;
            var rt = p?.PreemptRtDetected == true ? "TRUE" : "FALSE";
            var ml = p?.MlockallActive == true ? "TRUE" : "FALSE";
            var cert = p?.HardRealtimeCertified == true ? "TRUE" : "FALSE";
            return $"Platform RT Honesty Badge (BUG#10 / M27-G05): Host = {os} ({kern} Non-RT) · " +
                $"preempt_rt_detected = {rt} · mlockall_active = {ml} · hard_realtime_certified = {cert}. " +
                "Phase-locked sleep_until eliminates drift; hard-RT requires Linux PREEMPT_RT IPC.";
        }
    }

    public string TargetPeriodSummary
    {
        get
        {
            var us = CycleTiming?.TargetPeriodUs ?? 20000;
            var ms = (us / 1000.0).ToString("F2", CultureInfo.InvariantCulture);
            return $"Nominal Target Period: {us} µs ({ms} ms) · Zero-heap ring capacity: 4096";
        }
    }

    public IReadOnlyList<SupportChecklistRow> InfoRows
    {
        get
        {
            var si = SupportInfoData;
            return [
                new("Controller / Core Version", si?.CoreVersion is { Length: > 0 } cv ? cv : "— (Press Refresh)", "SUPPORT_INFO_READ"),
                new("SmartHMI / Pendant Build", "0.9.0-stageB-wpf", "Local WPF Assembly"),
                new("ZMQ Wire Protocol", si != null ? $"{si.ProtocolVersion} (major={si.ProtocolMajor}, minor={si.ProtocolMinor}, hmi_api={si.HmiApi})" : "—", "PING/PONG COMPATIBLE"),
                new("Active Motion Driver", si != null ? $"{si.DriverName} (simulation={si.SimulationMode.ToString().ToLowerInvariant()})" : "—", "Runtime Driver Contract"),
                new("Host OS / Kernel", si != null && !string.IsNullOrEmpty(si.HostOs) ? $"{si.HostOs} ({si.KernelVersion})" : "Windows (Windows-NT)", "CycleTimingCollector::probe"),
                new("Session / Role / Mode", SessionDisplay, "HmiSessionContext"),
                new("Vendor WES7 / .KOP / KSS", "EXCLUDED BY ARCHITECTURE", "Standalone IPC + Pendant (M28-A1)")
            ];
        }
    }

    public IReadOnlyList<SupportChecklistRow> RobotRows
    {
        get
        {
            var si = SupportInfoData;
            var axes = si?.ExternalAxes is { Length: > 0 } ax ? string.Join(" · ", ax) : "None configured";
            return [
                new("Manipulator Model", si?.ModelId is { Length: > 0 } m ? m : "—", "RobotCatalog"),
                new("External Axes (Station R09)", axes, "hmiStation SYNC"),
                new("Active Tool / Base", si != null ? $"TOOL: {si.ActiveToolId} ({si.ActiveToolRevision})\nBASE: {si.ActiveBaseId} ({si.ActiveBaseRevision})" : "—", "R08 Frame Authority"),
                new("Robot / Submit State", si?.ProIpSummary ?? "—", "HmiSubmitManager + Executor"),
                new("Declared / Active Interrupts", si?.InterruptsSummary ?? "—", "INTERRUPTS_READ"),
                new("Hardware Serials & $ROBRUNTIME", "NOT AVAILABLE (SIM)", "Uncommissioned hardware (M05-G14)"),
                new("Positionally Accurate Robot (RDC)", "NOT ESTABLISHED", "Nominal DH/URDF only (M06-G05)")
            ];
        }
    }

    public IReadOnlyList<CycleTimingRow> CycleRows
    {
        get
        {
            if (CycleTiming is not { } ct) return [];
            static CycleTimingRow ToRow(string name, CycleDomain d, bool showWork) => new(
                name, $"{d.TotalCount} / {d.SampleCount}",
                d.MinUs.ToString(CultureInfo.InvariantCulture),
                d.MedianUs.ToString(CultureInfo.InvariantCulture),
                d.P95Us.ToString(CultureInfo.InvariantCulture),
                d.P99Us.ToString(CultureInfo.InvariantCulture),
                d.MaxUs.ToString(CultureInfo.InvariantCulture),
                $"{d.JitterP99Us} µs",
                showWork ? $"{d.MaxWorkUs} µs" : "—",
                d.OverrunCount.ToString(CultureInfo.InvariantCulture));
            return [
                ToRow("control_cycle", ct.ControlCycle, true),
                ToRow("motion_dispatch", ct.MotionDispatch, false)
            ];
        }
    }

    public void OpenPage(string? selectionId)
    {
        /* 0 implicit IPC */
        _page = selectionId;
        InfoTab = selectionId switch
        {
            "robot" => "Robot",
            "cycle" => "Cycle",
            "bundle" => "Bundle",
            _ => "Info"
        };
        Refresh();
    }

    public void Refresh()
    {
        if (_disposed) return;
        OnPropertyChanged(string.Empty);
        NavigateCommand.NotifyCanExecuteChanged();
        RefreshCommand.NotifyCanExecuteChanged();
        ResetCycleCountersCommand.NotifyCanExecuteChanged();
        ExportBundleCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _session.Changed -= Refresh;
        _session.Runtime.Changed -= Refresh;
    }
}
