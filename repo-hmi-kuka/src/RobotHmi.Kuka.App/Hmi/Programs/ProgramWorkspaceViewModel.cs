using System.Collections.ObjectModel;
using System.IO;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Submit;

namespace RobotController.UI.Hmi.Programs;

public partial class ProgramWorkspaceViewModel : ObservableObject, IDisposable
{
    private readonly string _workspace;
    private readonly ProgramPairStore _store;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly SubmitRuntimeService? _submit;
    private readonly IIpcClientService? _ipc;

    public event Action<bool>? EditorEntryRequested;
    public event Action<string>? NavigationRequested;

    public ObservableCollection<ProgramPairSnapshot> Modules { get; } = [];
    [ObservableProperty] private ProgramPairSnapshot? _selectedModule;
    [ObservableProperty] private ProgramDocumentSession? _document;
    [ObservableProperty] private string _name = "SIM_DEMO";
    [ObservableProperty] private string _pointName = "P1";
    [ObservableProperty] private string _speed = "20";
    [ObservableProperty] private string _notice = "Saved pair / loaded executor are independent";
    [ObservableProperty] private string _source = "";
    [ObservableProperty] private bool _formOpen;
    [ObservableProperty] private bool _resetPending;

    private string? _resetContext, _resetToken;
    private bool _updating;
    private string? _formContext;

    public string ExecutionText =>
        _runtime.Fresh ? $"{ExecutionStateText} · {ExecutionCaption}" : "Execution UNKNOWN";

    public string RevisionText => EditorIsSpsSub
        ? $"Protected Fold Lock (§12.4) · Editable: USER INIT & USER PLC · Rev: {(_submit?.Revision is { Length: > 0 } r ? r : "default")}"
        : IsInterpreterSubView
            ? $"Read-only Submit view ($INTERPRETER == 0 · /R1/SPS()) · Rev: {(_submit?.Revision is { Length: > 0 } r2 ? r2 : "default")}"
            : Document is { } d
                ? $"draft {(d.Dirty ? "modified" : "clean")} · saved r{d.Saved.Revision} · loaded r{d.Loaded?.Revision.ToString() ?? "—"}"
                : "No open module";

    public bool StationExecutionReady =>
        _runtime.Facts is not { } stationFacts
        || !stationFacts.TryGetProperty("station", out var station)
        || station.GetProperty("execution_ready").GetBoolean();

    public bool CanRun =>
        StationExecutionReady && Document?.CanStart == true
        && _runtime.Fresh && _runtime.Facts is { } f
        && f.GetProperty("loaded_usable").GetBoolean()
        && f.GetProperty("sim_mode").GetString() == "AUT"
        && (f.GetProperty("execution_state").GetString() == "PAUSED"
            || f.GetProperty("execution_state").GetString() == "IDLE"
               && !f.GetProperty("worker_active").GetBoolean())
        && !FormOpen && !ResetPending
        && f.GetProperty("pose_valid").GetBoolean()
        && f.GetProperty("loaded").GetProperty("loaded_token").GetString() == Document.LoadedToken
        && f.GetProperty("loaded").GetProperty("program_id").GetString() == Document.Saved.ModuleId
        && f.GetProperty("loaded").GetProperty("saved_revision").GetInt64() == Document.Saved.Revision
        && f.GetProperty("loaded").GetProperty("source_sha256").GetString() == Document.Loaded!.Sha256
        && f.GetProperty("loaded").GetProperty("context_revision").GetUInt64() ==
           f.GetProperty("hmi_meta").GetProperty("context_revision").GetUInt64();

    public ProgramWorkspaceViewModel(
        string workspace,
        HmiSimRuntimeClient runtime,
        SubmitRuntimeService? submitService = null,
        IIpcClientService? ipc = null)
    {
        _workspace = workspace;
        _store = new(Path.Combine(workspace, "HmiPrograms"));
        _runtime = runtime;
        _submit = submitService;
        _ipc = ipc;
        foreach (var module in _store.List()) Modules.Add(module);
        RebuildNavigator();
        _runtime.Changed += Refresh;
        if (_submit != null) _submit.PropertyChanged += OnSubmitChanged;
    }

    partial void OnSourceChanged(string value)
    {
        if (!_updating)
        {
            Document?.EditSource(value);
            ClearBackwardTraceSilently("LINE_EDIT");
            Refresh();
        }
    }

    private void ShowDocument(ProgramPairSnapshot pair)
    {
        if (Document?.Dirty == true)
            throw new InvalidOperationException("Save the current draft before switching modules");
        Document = new(pair);
        _updating = true;
        Source = pair.Source;
        _updating = false;
        FormOpen = false;
        Refresh();
    }

    private void Guard(Action action)
    {
        try { action(); }
        catch (Exception ex) { Notice = ex.Message; }
        Refresh();
    }

    private async Task GuardAsync(Func<Task> action)
    {
        try { await action(); }
        catch (Exception ex) { Notice = ex.Message; }
        Refresh();
    }

    [RelayCommand] private void New() => Guard(RequestNavigatorNew);
    [RelayCommand] private void Open() => RequestNavigatorOpen();

    [RelayCommand]
    private async Task SaveAsync()
    {
        if (EditorIsSpsSub) { await GuardAsync(SaveSpsSubAsync); return; }
        Guard(SaveNavigatorDocument);
    }

    [RelayCommand]
    private async Task SelectAsync() => await GuardAsync(async () =>
    {
        if (NavigatorFolder == "System" && SelectedSystemRow?.Name == "SPS")
        {
            if (_submit == null) throw new InvalidOperationException("Submit runtime unavailable");
            await _submit.SelectStartAsync();
            Notice = $"SUBMIT_MGR_SELECT_START accepted -> S={_submit.IconColor}.";
            return;
        }
        if (!PrepareNavigatorSelect()) return;
        if (Document is not { } d) throw new InvalidOperationException("Open a saved module first");
        var artifact = d.PrepareSelect();
        d.InvalidateLoaded();
        var result = await _runtime.SendAsync("SELECT", new()
        {
            ["source"] = artifact.Source,
            ["identity"] = new
            {
                program_id = artifact.ModuleId,
                saved_revision = artifact.Revision,
                source_sha256 = artifact.Sha256,
                source_map = artifact.Map,
                point_frames = artifact.PointFrames
            }
        });
        if (!_runtime.Fresh || _runtime.Facts is not { } f
            || !f.GetProperty("loaded_usable").GetBoolean()
            || f.GetProperty("loaded").ValueKind != JsonValueKind.Object)
            throw new InvalidOperationException("Select accepted; loaded readback UNKNOWN");
        var loaded = f.GetProperty("loaded");
        if (!result.TryGetProperty("loaded", out var accepted)
            || accepted.GetProperty("loaded_token").GetString() != loaded.GetProperty("loaded_token").GetString()
            || loaded.GetProperty("program_id").GetString() != artifact.ModuleId
            || loaded.GetProperty("saved_revision").GetInt64() != artifact.Revision
            || loaded.GetProperty("source_sha256").GetString() != artifact.Sha256
            || !d.ConfirmSelect(artifact, loaded.GetProperty("loaded_token").GetString()!))
            throw new InvalidOperationException("Loaded identity does not match the saved pair");
        SeedBackwardTraceFromSource(artifact.Source);
        Notice = "Saved revision Selected in core. No Start was sent.";
        ConfirmNavigatorSelected();
    });

    [RelayCommand] private void InsertPtp() => Guard(() => BeginInline("PTP"));

    [RelayCommand]
    private void OpenWeldingSeamWorkspace()
    {
        CommandsOpen = false;
        NavigationRequested?.Invoke("UI07-INLINE-R10");
    }

    [RelayCommand]
    private void CancelForm()
    {
        CancelInline();
        Notice = "Inline form cancelled; draft unchanged";
    }

    [RelayCommand] private void CommitPtp() => Guard(CommitInlineCore);

    [RelayCommand(CanExecute = nameof(CanRun))]
    private async Task RunAsync() => await GuardAsync(async () =>
    {
        _isBackwardModeActive = false;
        _backwardPhaseOverride = "";
        _backwardPointerLineOverride = 0;
        if (Document?.Loaded is { } art && BackwardTrace.Count == 0)
            SeedBackwardTraceFromSource(art.Source);
        var facts = _runtime.Facts!.Value;
        await _runtime.SendAsync("RUN", new()
        {
            ["loaded_token"] = Document!.LoadedToken,
            ["stop_fence"] = facts.GetProperty("stop_fence").GetUInt64(),
            ["run_token"] = facts.GetProperty("run_token").GetString()
        });
        Notice = "Start accepted — monitor authoritative core execution/block feedback";
    });

    [RelayCommand]
    private async Task StopAsync() => await GuardAsync(async () =>
    {
        await BackwardHold.ReleaseHoldAsync();
        await _runtime.SendAsync("STOP");
        Notice = "Stop accepted — terminal state requires core readback";
    });

    [RelayCommand]
    private Task ResetAsync()
    {
        Guard(() =>
        {
            if (!_runtime.Fresh || Document?.LoadedToken is not { } token
                || _runtime.Facts is not { } f
                || !f.GetProperty("loaded_usable").GetBoolean()
                || f.GetProperty("loaded").GetProperty("loaded_token").GetString() != token)
                throw new InvalidOperationException("A fresh selected program is required for Reset");
            _resetContext = _runtime.CaptureContext;
            _resetToken = token;
            ResetPending = true;
            Notice = "Confirm Reset of the selected executor? No Start will be sent.";
        });
        return Task.CompletedTask;
    }

    [RelayCommand]
    private void CancelReset()
    {
        ResetPending = false;
        Notice = "Reset cancelled";
    }

    [RelayCommand]
    private async Task ConfirmResetAsync() => await GuardAsync(async () =>
    {
        if (!ResetPending || !_runtime.Fresh
            || _resetContext != _runtime.CaptureContext
            || Document?.LoadedToken != _resetToken)
            throw new InvalidOperationException("Reset context changed; request confirmation again");
        ResetPending = false;
        await _runtime.SendAsync("RESET", new() { ["loaded_token"] = _resetToken });
        ClearBackwardTraceSilently("RESET");
        Notice = "Reset accepted; backward buffer cleared silently. No Start sent.";
    });

    public void Refresh()
    {
        if (NavigatorFolder == "System" && !ShowSystemFolder) NavigatorFolder = "Program";
        RebuildSystemAndSubRows();
        CloseCommand.NotifyCanExecuteChanged();
        OnPropertyChanged(nameof(CanClose));
        RefreshEditorFromDocument();
        RefreshPointList();
        RefreshExecution();
        RefreshPresentation();
        OnPropertyChanged(nameof(ShowSystemFolder));
        OnPropertyChanged(nameof(InterpreterSwitch));
        OnPropertyChanged(nameof(HasUserSubRows));
        OnPropertyChanged(nameof(ShowSystemFiles));
        OnPropertyChanged(nameof(RevisionText));
        OnPropertyChanged(nameof(ExecutionText));
        OnPropertyChanged(nameof(CanRun));
        OnPropertyChanged(nameof(SpeedUnit));
        OnPropertyChanged(nameof(PointNameEditable));
        RunCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        _runtime.Changed -= Refresh;
        if (_submit != null) _submit.PropertyChanged -= OnSubmitChanged;
    }
}
