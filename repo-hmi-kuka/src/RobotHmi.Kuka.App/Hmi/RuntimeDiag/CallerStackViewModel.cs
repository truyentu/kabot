using System.Collections.ObjectModel;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.RuntimeDiag;

/// <summary>Caller frame from PRO_IP_READ result.</summary>
public sealed record CallerFrame(
    string Level, string Interrupt, string CalledFrom,
    string RoutineName, int Sno, string SourceLine)
{
    public bool IsIsr => !string.IsNullOrEmpty(Interrupt)
        && Interrupt is not ("None" or "0");
}

/// <summary>PRO_IP snapshot parsed from core response.</summary>
public sealed record ProIpSnapshot(
    string Name, int Snr, string NameC, int SnrC,
    bool IExecuted, bool PArrived,
    IReadOnlyList<CallerFrame> CallerStack);

public sealed class CallerStackViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private bool _busy, _disposed;
    private CallerFrame? _selectedFrame;
    private ProIpSnapshot? _proIp;
    private string _notice = "Press Refresh to query PRO_IP_READ (0 implicit IPC)";

    public CallerStackViewModel(HmiSessionContext session)
    {
        _session = session;
        RefreshCommand = new AsyncRelayCommand(
            ExecuteRefreshAsync,
            () => !Busy && _session.Runtime.Fresh
                && _session.State.IsConnected);
        ShowCommand = new RelayCommand(
            ExecuteShow,
            () => Allowed && SelectedFrame != null
                && _session.State.IsConnected);
        NavigateCommand = new RelayCommand<string>(
            id => { if (!Busy && id != null) NavigationRequested?.Invoke(id); },
            _ => !Busy);
        session.Changed += Refresh;
        session.Runtime.Changed += Refresh;
    }

    public event Action<string>? NavigationRequested;
    public event Action<string, int>? ShowInEditorRequested;

    public bool Busy => _busy;
    public string Title => "Diagnosis / Caller stack";
    public string Breadcrumb => "Diagnosis  ▸  Caller stack";
    public string Notice { get => _notice; set => SetProperty(ref _notice, value); }

    public string QualityBadge => _session.Runtime.Fresh ? "FRESH SYNC"
        : _session.State.IsConnected ? "STALE" : "OFFLINE";
    public string QualityBg => _session.Runtime.Fresh ? "#D1FAE5"
        : _session.State.IsConnected ? "#FEF3C7" : "#FEE2E2";
    public string QualityFg => _session.Runtime.Fresh ? "#065F46"
        : _session.State.IsConnected ? "#92400E" : "#991B1B";

    public bool Allowed
    {
        get
        {
            if (!_session.Runtime.Fresh
                || _session.Runtime.Facts is not { } f)
                return false;
            if (f.GetProperty("role").GetString() != "Expert") return false;
            return f.TryGetProperty("loaded", out var loaded)
                && loaded.ValueKind == JsonValueKind.Object;
        }
    }

    public bool NotAllowed => !Allowed;

    public bool ProgramSelected =>
        _session.Runtime.Fresh
        && _session.Runtime.Facts is { } f
        && f.TryGetProperty("loaded", out var l)
        && l.ValueKind == JsonValueKind.Object;

    public string ProIpName => _proIp?.Name ?? "—";
    public int ProIpSnr => _proIp?.Snr ?? 0;
    public int ProIpSnrC => _proIp?.SnrC ?? 0;
    public string ProIpIExec => _proIp?.IExecuted == true ? "TRUE" : "FALSE";
    public string ProIpPArr => _proIp?.PArrived == true ? "TRUE" : "FALSE";
    public string ProIpStrip =>
        _proIp != null
            ? $"$PRO_IP: name={_proIp.Name} · SNR={_proIp.Snr}"
              + $" · SNR_C={_proIp.SnrC}"
              + $" · I_EXEC={ProIpIExec} · P_ARR={ProIpPArr}"
            : "$PRO_IP: name=— · SNR=0 · SNR_C=0"
              + " · I_EXEC=FALSE · P_ARR=FALSE";

    public ObservableCollection<CallerFrame> Frames { get; } = new();

    public CallerFrame? SelectedFrame
    {
        get => _selectedFrame;
        set
        {
            if (SetProperty(ref _selectedFrame, value))
            {
                ShowCommand.NotifyCanExecuteChanged();
                OnPropertyChanged(nameof(DetailText));
            }
        }
    }

    public string DetailText
    {
        get
        {
            if (SelectedFrame is not { } sel)
                return "No active caller frame selected\n"
                    + "Select a program in Expert mode and press"
                    + " Refresh to query PRO_IP_READ.";
            return $"{sel.Level} · called from /R1/{sel.CalledFrom}"
                + $" ({sel.RoutineName}) · Interrupt: {sel.Interrupt}\n"
                + $"Sourceline: {sel.SourceLine}\n"
                + "SNo. matches Editor line only when Detail view"
                + " (ASCII mode) is active & all Point PLCs are open"
                + " (§13.2 Item 3).";
        }
    }

    public IAsyncRelayCommand RefreshCommand { get; }
    public IRelayCommand ShowCommand { get; }
    public IRelayCommand<string> NavigateCommand { get; }

    private async Task ExecuteRefreshAsync()
    {
        if (_busy || !_session.Runtime.Fresh) return;
        _busy = true;
        OnPropertyChanged(nameof(Busy));
        NavigateCommand.NotifyCanExecuteChanged();
        try
        {
            var res = await _session.Runtime.SendAsync(
                "PRO_IP_READ", syncAfter: false);
            ApplyProIp(res);
            Notice = $"PRO_IP_READ fresh · {Frames.Count} active frame(s)";
        }
        catch (Exception ex) { Notice = ex.Message; }
        finally
        {
            _busy = false;
            OnPropertyChanged(nameof(Busy));
            NavigateCommand.NotifyCanExecuteChanged();
            RefreshCommand.NotifyCanExecuteChanged();
            ShowCommand.NotifyCanExecuteChanged();
        }
    }

    private void ApplyProIp(JsonElement res)
    {
        if (!res.TryGetProperty("pro_ip", out var pip)
            || pip.ValueKind != JsonValueKind.Object)
            return;
        var name = pip.TryGetProperty("name", out var nv) ? nv.GetString() ?? "—" : "—";
        var snr = pip.TryGetProperty("snr", out var sv) && sv.TryGetInt32(out var si) ? si : 0;
        var nameC = pip.TryGetProperty("name_c", out var ncv) ? ncv.GetString() ?? "—" : "—";
        var snrC = pip.TryGetProperty("snr_c", out var scv) && scv.TryGetInt32(out var sci) ? sci : 0;
        var iExec = pip.TryGetProperty("i_executed", out var iev) && iev.ValueKind == JsonValueKind.True;
        var pArr = pip.TryGetProperty("p_arrived", out var pav) && pav.ValueKind == JsonValueKind.True;
        var frames = new List<CallerFrame>();
        if (pip.TryGetProperty("caller_stack", out var stack)
            && stack.ValueKind == JsonValueKind.Array)
        {
            int idx = 0;
            foreach (var item in stack.EnumerateArray())
            {
                idx++;
                var interrupt = item.TryGetProperty("interrupt", out var iv)
                    ? iv.GetString() ?? "None" : "None";
                var calledFrom = item.TryGetProperty("called_from", out var cf)
                    ? cf.GetString() ?? "" : "";
                var routine = item.TryGetProperty("routine_name", out var rn)
                    ? rn.GetString() ?? "" : "";
                var sno = item.TryGetProperty("sno", out var sn) && sn.TryGetInt32(out var sni)
                    ? sni : 0;
                var srcLine = item.TryGetProperty("source_line", out var sl)
                    ? sl.GetString() ?? "" : "";
                bool isIsr = !string.IsNullOrEmpty(interrupt)
                    && interrupt is not ("None" or "0");
                var level = $"SI{idx:D2}" + (isIsr ? " (ISR)" : "");
                frames.Add(new CallerFrame(
                    level, interrupt, calledFrom, routine, sno, srcLine));
            }
        }
        _proIp = new ProIpSnapshot(name, snr, nameC, snrC, iExec, pArr, frames);
        Frames.Clear();
        foreach (var f in frames) Frames.Add(f);
        _selectedFrame = Frames.LastOrDefault();
        OnPropertyChanged(string.Empty);
    }

    private void ExecuteShow()
    {
        if (SelectedFrame is not { } frame) return;
        ShowInEditorRequested?.Invoke(frame.CalledFrom, frame.Sno);
    }

    public void OpenPage()
    {
        /* 0 implicit IPC */
        Refresh();
    }

    public void Refresh()
    {
        if (_disposed) return;
        OnPropertyChanged(string.Empty);
        NavigateCommand.NotifyCanExecuteChanged();
        RefreshCommand.NotifyCanExecuteChanged();
        ShowCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _session.Changed -= Refresh;
        _session.Runtime.Changed -= Refresh;
    }
}
