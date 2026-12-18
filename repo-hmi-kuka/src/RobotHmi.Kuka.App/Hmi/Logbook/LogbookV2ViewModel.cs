using System.Collections.ObjectModel;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Logbook;

/// <summary>Logbook v2 6×3 state machine (UI08-LOG-R11 B02).</summary>
public sealed partial class LogbookV2ViewModel : ObservableObject, IDisposable
{
    internal readonly HmiSessionContext _session;
    private bool _busy, _disposed, _dialogOpen;
    private string? _page;
    private string _logTab = "Log";
    private string _logRevision = "";
    private long _selectedSeq;

    public LogbookFilterState Filter { get; } = new();
    public LogbookConfigState Config { get; } = new();
    public LogbookConfigDraft ConfigDraft { get; } = new();
    public LogbookOverrunState Overrun { get; } = new();
    public LogbookExportReceipt? ExportReceipt { get; internal set; }
    public ObservableCollection<LogbookEntry> Entries { get; } = [];
    public ObservableCollection<LogbookFilterOption> FilterTypeItems { get; } = [];
    public ObservableCollection<LogbookFilterOption> FilterClassItems { get; } = [];
    public IReadOnlyList<string> FilterModes { get; } = ["All", "User-defined"];
    public string? Notice { get; internal set; }

    public LogbookV2ViewModel(HmiSessionContext session)
    {
        _session = session;
        InitFilterOptions();
        NavigateCommand = new RelayCommand<string>(
            id => { if (!Busy && !DialogOpen && id != null) NavigationRequested?.Invoke(id); },
            _ => !Busy && !DialogOpen);
        SelectTabCommand = new RelayCommand<string>(
            t => { if (t is "Log" or "Filter") LogTab = t; });
        UpdateCommand = new AsyncRelayCommand(ExecuteUpdateAsync, () => !Busy && Connected && Fresh);
        SaveFilterCommand = new AsyncRelayCommand(
            ExecuteSaveFilterAsync, () => !Busy && Connected && Fresh);
        CancelFilterDraftCommand = new RelayCommand(ExecuteCancelFilterDraft);
        ToggleAllDraftFiltersCommand = new RelayCommand(ExecuteToggleAllDraftFilters);
        OpenConfigCommand = new RelayCommand(
            ExecuteOpenConfig,
            () => !Busy && IsExpertT1 && Connected && Fresh);
        SaveConfigCommand = new AsyncRelayCommand(
            ExecuteSaveConfigAsync,
            () => !Busy && ConfigDialogOpen && IsExpertT1);
        CancelConfigCommand = new RelayCommand(
            () => { ConfigDialogOpen = false; DialogOpen = false; Refresh(); });
        ExportCommand = new AsyncRelayCommand(
            ExecuteExportAsync,
            () => !Busy && Connected && Fresh && !DialogOpen);
        CloseExportReceiptCommand = new RelayCommand(
            () => { ExportReceipt = null; DialogOpen = false; Refresh(); });
        session.Changed += Refresh;
        session.Runtime.Changed += SyncFromFacts;
    }

    private void InitFilterOptions()
    {
        foreach (var t in LogbookV2Constants.FilterTypes)
        {
            var key = t;
            FilterTypeItems.Add(new LogbookFilterOption(
                key, LogbookV2Constants.GlyphForType(key), "#1F2937", "Glyph",
                Filter.DraftTypes.Contains(key),
                on => SetDraftFilter("type", key, on)));
        }
        foreach (var c in LogbookV2Constants.FilterClasses)
        {
            var key = c;
            FilterClassItems.Add(new LogbookFilterOption(
                key, "", LogbookV2Constants.ColorForClass(key),
                LogbookV2Constants.ShapeForClass(key),
                Filter.DraftClasses.Contains(key),
                on => SetDraftFilter("class", key, on)));
        }
    }

    public event Action<string>? NavigationRequested;
    public bool Busy { get => _busy; internal set => SetProperty(ref _busy, value); }
    public bool DialogOpen { get => _dialogOpen; internal set => SetProperty(ref _dialogOpen, value); }
    public bool ConfigDialogOpen { get; internal set; }
    public bool HasExportReceipt => ExportReceipt != null;
    public bool HasConfigError => !string.IsNullOrEmpty(ConfigDraft.Error);
    public bool HasNotice => !string.IsNullOrEmpty(Notice);
    public string Page => _page ?? "log";
    public string LogTab { get => _logTab; set { _logTab = value; Refresh(); } }
    public bool IsLogTab => _logTab == "Log";
    public bool IsFilterTab => _logTab == "Filter";
    public bool IsUserDefinedMode => Filter.UserDefinedMode;
    public string LogRevision => _logRevision;
    public long SelectedSeq { get => _selectedSeq; set { _selectedSeq = value; Refresh(); } }

    public string Title => "Diagnosis / Logbook";
    public string Breadcrumb => _page == "config"
        ? "Diagnosis  ▸  Logbook  ▸  Configuration"
        : "Diagnosis  ▸  Logbook";

    public string QualityBadge => Fresh ? "FRESH SYNC" : Connected ? "STALE" : "OFFLINE";
    public string QualityBg => Fresh ? "#D1FAE5" : Connected ? "#FEF3C7" : "#FEE2E2";
    public string QualityFg => Fresh ? "#065F46" : Connected ? "#92400E" : "#991B1B";
    public string StatusSummary => !string.IsNullOrEmpty(Notice)
        ? Notice!
        : $"LOGBOOK_V2 · {Filter.ConfirmedTypes.Count}/6 types × {Filter.ConfirmedClasses.Count}/3 classes " +
          $"({VisibleEntries.Count} visible / {Entries.Count} persisted)";

    public string ToolbarSummary =>
        $"{VisibleEntries.Count} visible / {Entries.Count} persisted" +
        (string.IsNullOrEmpty(_logRevision) ? "" : $" · {_logRevision}");
    public string FilterHeaderText =>
        Filter.Dirty ? "User-defined 6×3 Filter (Fig. 13-2) · Draft modified"
                     : "User-defined 6×3 Filter (Fig. 13-2) · Synced";
    public string ActiveTypesGlyphStrip => string.Join("  ",
        LogbookV2Constants.FilterTypes
            .Where(t => !Filter.UserDefinedMode || Filter.ConfirmedTypes.Contains(t))
            .Select(LogbookV2Constants.GlyphForType));
    public bool ActiveInfoClass => !Filter.UserDefinedMode || Filter.ConfirmedClasses.Contains("Information");
    public bool ActiveWarnClass => !Filter.UserDefinedMode || Filter.ConfirmedClasses.Contains("Warning");
    public bool ActiveErrClass => !Filter.UserDefinedMode || Filter.ConfirmedClasses.Contains("Error");
    public string EntryCountLabel => $"{VisibleEntries.Count} Entries";
    public bool IsEmptyVisible => VisibleEntries.Count == 0;

    public string SelectedFilterMode
    {
        get => Filter.UserDefinedMode ? "User-defined" : "All";
        set
        {
            var next = value == "User-defined";
            if (Filter.UserDefinedMode == next) return;
            Filter.UserDefinedMode = next;
            Refresh();
            if (Connected && Fresh && !Busy) _ = ExecuteSaveFilterModeAsync(next);
        }
    }

    public bool OverrunBannerVisible => Overrun.GrayIndicator && Overrun.HasOverrun;
    public string OverrunBannerText =>
        $"[BUFFER OVERRUN · GRAY] Evicted sequences " +
        $"#{Overrun.FirstEvictedSeq}..#{Overrun.LastEvictedSeq} ({Overrun.EvictedCount} deleted)";

    internal bool Connected => _session.State.IsConnected;
    internal bool Fresh => _session.Runtime.Fresh;
    internal bool IsExpertT1 =>
        _session.Runtime.Fresh
        && _session.Runtime.Facts is { } f
        && f.GetProperty("role").GetString() == "Expert"
        && f.GetProperty("sim_mode").GetString() == "T1";

    public IRelayCommand<string> NavigateCommand { get; }
    public IRelayCommand<string> SelectTabCommand { get; }
    public IAsyncRelayCommand UpdateCommand { get; }
    public IAsyncRelayCommand SaveFilterCommand { get; }
    public IRelayCommand CancelFilterDraftCommand { get; }
    public IRelayCommand ToggleAllDraftFiltersCommand { get; }
    public IRelayCommand OpenConfigCommand { get; }
    public IAsyncRelayCommand SaveConfigCommand { get; }
    public IRelayCommand CancelConfigCommand { get; }
    public IAsyncRelayCommand ExportCommand { get; }
    public IRelayCommand CloseExportReceiptCommand { get; }

    public IReadOnlyList<LogbookEntry> VisibleEntries
    {
        get
        {
            if (!Filter.UserDefinedMode) return Entries;
            return Entries.Where(e =>
                Filter.ConfirmedTypes.Contains(e.FilterType)
                && Filter.ConfirmedClasses.Contains(e.FilterClass))
                .ToList();
        }
    }

    public LogbookEntry? SelectedEntry
    {
        get => VisibleEntries.FirstOrDefault(e => e.Sequence == _selectedSeq)
            ?? VisibleEntries.FirstOrDefault();
        set
        {
            var next = value?.Sequence ?? 0;
            if (_selectedSeq == next) return;
            _selectedSeq = next;
            OnPropertyChanged();
            OnPropertyChanged(nameof(SelectedSeq));
            OnPropertyChanged(nameof(DetailLine1));
            OnPropertyChanged(nameof(DetailLine2));
            OnPropertyChanged(nameof(DetailLine3));
        }
    }

    public string DetailLine1 => SelectedEntry?.EntryText ?? "Select a log entry to view details";
    public string DetailLine2 => SelectedEntry is { } e
        ? $"Time: {e.KukaTime} · Type: {e.FilterType} · Class: {e.FilterClass}" : "";
    public string DetailLine3 => SelectedEntry is { } e
        ? $"Module: {e.Module} · Message number: {e.MessageNumber} · Session: {e.SourceSession}" : "";

    public void ToggleDraftFilter(string kind, string value)
    {
        var set = kind == "type" ? Filter.DraftTypes : Filter.DraftClasses;
        if (set.Contains(value)) set.Remove(value); else set.Add(value);
        Filter.Dirty = true;
        Refresh();
    }

    private void SetDraftFilter(string kind, string value, bool enabled)
    {
        var set = kind == "type" ? Filter.DraftTypes : Filter.DraftClasses;
        if (enabled) set.Add(value); else set.Remove(value);
        Filter.Dirty = true;
        Refresh();
    }

    private void ExecuteToggleAllDraftFilters()
    {
        bool allOn = Filter.DraftTypes.Count == LogbookV2Constants.FilterTypes.Length
            && Filter.DraftClasses.Count == LogbookV2Constants.FilterClasses.Length;
        if (allOn)
        {
            Filter.DraftTypes.Clear();
            Filter.DraftClasses.Clear();
        }
        else
        {
            Filter.DraftTypes = new(LogbookV2Constants.FilterTypes);
            Filter.DraftClasses = new(LogbookV2Constants.FilterClasses);
        }
        Filter.Dirty = true;
        Refresh();
    }

    private void ExecuteCancelFilterDraft()
    {
        Filter.DraftTypes = new(Filter.ConfirmedTypes);
        Filter.DraftClasses = new(Filter.ConfirmedClasses);
        Filter.Dirty = false;
        _logTab = "Log";
        Refresh();
    }

    private void ExecuteOpenConfig()
    {
        if (!IsExpertT1 || !Connected || !Fresh)
        {
            Notice = "Logbook configuration requires fresh SIM Expert / T1";
            Refresh();
            return;
        }
        ConfigDraft.ApplyFilterOnExport = Config.ApplyFilterOnExport;
        ConfigDraft.ExportFilename = Config.ExportFilename;
        ConfigDraft.ShowMessagesAfterBufferOverrun = Config.ShowMessagesAfterBufferOverrun;
        ConfigDraft.MaxEntries = Config.MaxEntries;
        ConfigDraft.Error = null;
        ConfigDialogOpen = true;
        DialogOpen = true;
        Refresh();
    }

    internal void SyncFromFacts()
    {
        if (_disposed) return;
        if (_session.Runtime.Facts is not { } f
            || !f.TryGetProperty("logbook_v2", out var lb)
            || lb.ValueKind != JsonValueKind.Object) { Refresh(); return; }
        ApplyLogbookJson(lb);
        Refresh();
    }

    public void OpenPage(string? selectionId)
    {
        /* 0 implicit IPC on open */
        _page = selectionId;
        Notice = null;
        if (selectionId == "config" && !ConfigDialogOpen)
        {
            if (IsExpertT1 && Connected && Fresh) ExecuteOpenConfig();
            else Notice = "Logbook configuration requires fresh SIM Expert / T1";
        }
        Refresh();
    }

    public void Refresh()
    {
        if (_disposed) return;
        foreach (var opt in FilterTypeItems) opt.SyncChecked(Filter.DraftTypes.Contains(opt.Name));
        foreach (var opt in FilterClassItems) opt.SyncChecked(Filter.DraftClasses.Contains(opt.Name));
        OnPropertyChanged(string.Empty);
        NavigateCommand.NotifyCanExecuteChanged();
        UpdateCommand.NotifyCanExecuteChanged();
        SaveFilterCommand.NotifyCanExecuteChanged();
        OpenConfigCommand.NotifyCanExecuteChanged();
        SaveConfigCommand.NotifyCanExecuteChanged();
        ExportCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _session.Changed -= Refresh;
        _session.Runtime.Changed -= SyncFromFacts;
    }
}
