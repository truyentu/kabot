using System.Collections.ObjectModel;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.RuntimeDiag;

/// <summary>Single interrupt diagnostic row.</summary>
public sealed record InterruptRow(
    string Status, int Prio, string Range, string Type,
    int Line, string Module, string? Expr = null)
{
    public string Badge => InterruptMonitorViewModel.StatusBadge(Status);
    public string BadgeLetter => Status switch
    {
        "ENABLED" => "E",
        "DISABLED" => "D",
        "OFF" => "",
        _ => "?"
    };
    public string BadgeBg => InterruptMonitorViewModel.StatusColor(Status);
    public string BadgeFg => Status == "DISABLED" ? "White" : "#0F172A";
    public string DisplayExpr => !string.IsNullOrEmpty(Expr)
        ? Expr!
        : (string.IsNullOrEmpty(Module) ? "—" : $"{Module}:{Line}");
}

public sealed class InterruptMonitorViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private bool _busy, _disposed;
    private string _interpreterTarget = "Robot";
    private InterruptRow? _selectedInterrupt;
    private string _notice = "Press Refresh to query INTERRUPTS_READ (0 implicit IPC)";

    private List<InterruptRow> _robotRows = new();
    private List<InterruptRow> _submitRows = new();
    private int _robotDeclared, _robotActive;
    private int _submitDeclared, _submitActive;
    private int _maxDeclared = 32, _maxActive = 16;

    public InterruptMonitorViewModel(HmiSessionContext session)
    {
        _session = session;
        RefreshCommand = new AsyncRelayCommand(
            ExecuteRefreshAsync,
            () => !Busy && _session.State.IsConnected && _session.Runtime.Fresh);
        ToggleInterpreterCommand = new RelayCommand(
            () =>
            {
                InterpreterTarget =
                    InterpreterTarget == "Robot" ? "Submit" : "Robot";
                RefreshRows();
                SelectedInterrupt = Rows.FirstOrDefault();
                if (_notice.StartsWith("INTERRUPTS_READ", StringComparison.Ordinal))
                    _notice = $"INTERRUPTS_READ ({InterpreterTarget}) · {PoolSummary}";
                OnPropertyChanged(string.Empty);
            });
        NavigateCommand = new RelayCommand<string>(
            id => { if (!Busy && id != null) NavigationRequested?.Invoke(id); },
            _ => !Busy);
        session.Changed += Refresh;
        session.Runtime.Changed += Refresh;
    }

    public event Action<string>? NavigationRequested;

    public bool Busy => _busy;
    public string Notice { get => _notice; set => SetProperty(ref _notice, value); }
    public string InterpreterTarget
    {
        get => _interpreterTarget;
        set => SetProperty(ref _interpreterTarget, value);
    }

    public string Title => $"Diagnosis / Interrupts: {InterpreterTarget}";
    public string Breadcrumb => "Diagnosis  ▸  Interrupts";
    public string ToggleLabel => InterpreterTarget == "Robot" ? "Submit" : "Robot";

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
            if (!_session.Runtime.Fresh || _session.Runtime.Facts is not { } f)
                return false;
            return f.GetProperty("role").GetString() == "Expert";
        }
    }

    public bool NotAllowed => !Allowed;

    public string PoolSummary
    {
        get
        {
            if (!_session.Runtime.Fresh) return "UNKNOWN (STALE)";
            var (active, declared) = InterpreterTarget == "Robot"
                ? (_robotActive, _robotDeclared)
                : (_submitActive, _submitDeclared);
            return $"Pool: {active}/{_maxActive} active · {declared}/{_maxDeclared} declared";
        }
    }

    public ObservableCollection<InterruptRow> Rows { get; } = new();

    public InterruptRow? SelectedInterrupt
    {
        get => _selectedInterrupt;
        set
        {
            if (SetProperty(ref _selectedInterrupt, value))
                OnPropertyChanged(nameof(DetailText));
        }
    }

    public string DetailText
    {
        get
        {
            if (SelectedInterrupt is not { } sel)
                return "No interrupt row visible\n"
                    + "Switch to Expert user group to inspect"
                    + " Robot and Submit interrupt tables.";
            var status = _session.Runtime.Fresh ? sel.Status : "STALE / UNKNOWN";
            return $"Line: {sel.Line},  Module: {sel.Module}"
                + $"  ·  Status: {status}\n"
                + $"Declaration: {sel.DisplayExpr}\n"
                + "12 ms arming window + rising-edge FALSE→TRUE"
                + " only (§11.10.3). Normalized English Type/Range.";
        }
    }

    public static string StatusBadge(string? status) => status switch
    {
        "ENABLED" => "[E]",
        "DISABLED" => "[D]",
        "OFF" => "[ ]",
        _ => "[?]"
    };

    public static string StatusColor(string? status) => status switch
    {
        "ENABLED" => "#22C55E",
        "DISABLED" => "#DC2626",
        "OFF" => "#CBD5E1",
        _ => "#F59E0B"
    };

    public IAsyncRelayCommand RefreshCommand { get; }
    public IRelayCommand ToggleInterpreterCommand { get; }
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
                "INTERRUPTS_READ", syncAfter: false);
            ApplyInterrupts(res);
            Notice = $"INTERRUPTS_READ ({InterpreterTarget}) · {PoolSummary}";
        }
        catch (Exception ex) { Notice = ex.Message; }
        finally
        {
            _busy = false;
            OnPropertyChanged(nameof(Busy));
            NavigateCommand.NotifyCanExecuteChanged();
            RefreshCommand.NotifyCanExecuteChanged();
        }
    }

    private void ApplyInterrupts(JsonElement res)
    {
        if (!res.TryGetProperty("interrupts", out var ints)
            || ints.ValueKind != JsonValueKind.Object)
            return;
        _robotRows = ParseRows(ints, "robot");
        _submitRows = ParseRows(ints, "submit");
        _robotDeclared = ints.TryGetProperty("robot_declared_count", out var rd) ? rd.GetInt32() : 0;
        _robotActive = ints.TryGetProperty("robot_active_count", out var ra) ? ra.GetInt32() : 0;
        _submitDeclared = ints.TryGetProperty("submit_declared_count", out var sd) ? sd.GetInt32() : 0;
        _submitActive = ints.TryGetProperty("submit_active_count", out var sa) ? sa.GetInt32() : 0;
        _maxDeclared = ints.TryGetProperty("max_declared", out var md) ? md.GetInt32() : 32;
        _maxActive = ints.TryGetProperty("max_active", out var ma) ? ma.GetInt32() : 16;
        RefreshRows();
        _selectedInterrupt = Rows.FirstOrDefault();
        OnPropertyChanged(string.Empty);
    }

    private static List<InterruptRow> ParseRows(JsonElement ints, string key)
    {
        var list = new List<InterruptRow>();
        if (!ints.TryGetProperty(key, out var arr) || arr.ValueKind != JsonValueKind.Array)
            return list;
        foreach (var item in arr.EnumerateArray())
        {
            var status = item.TryGetProperty("status", out var s) ? s.GetString() ?? "OFF" : "OFF";
            var prio = item.TryGetProperty("prio", out var p) ? p.GetInt32() : 0;
            var range = item.TryGetProperty("range", out var r) ? r.GetString() ?? "global" : "global";
            var type = item.TryGetProperty("type", out var t) ? t.GetString() ?? "Standard" : "Standard";
            int line = 0;
            string? expr = item.TryGetProperty("expr", out var e)
                && e.ValueKind == JsonValueKind.String ? e.GetString() : null;
            if (item.TryGetProperty("line", out var l))
            {
                if (l.ValueKind == JsonValueKind.Number && l.TryGetInt32(out var ln)) line = ln;
                else if (l.ValueKind == JsonValueKind.String) expr ??= l.GetString();
            }
            var module = item.TryGetProperty("module", out var m)
                && m.ValueKind == JsonValueKind.String ? m.GetString() ?? "" : "";
            list.Add(new InterruptRow(status, prio, range, type, line, module, expr));
        }
        return list;
    }

    private void RefreshRows()
    {
        var source = InterpreterTarget == "Robot" ? _robotRows : _submitRows;
        Rows.Clear();
        foreach (var r in source) Rows.Add(r);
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
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _session.Changed -= Refresh;
        _session.Runtime.Changed -= Refresh;
    }
}
