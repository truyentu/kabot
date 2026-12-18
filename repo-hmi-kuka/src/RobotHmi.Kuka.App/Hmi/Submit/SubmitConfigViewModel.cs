using System.ComponentModel;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Submit;

/// <summary>
/// ViewModel for UI07-SUBMIT-CONFIG-R10 3-tab workspace.
/// Tabs: Lifecycle, Folds, Conflicts. Zero IPC on open/tab switch.
/// </summary>
public sealed partial class SubmitConfigViewModel
    : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private string _selectedTab = "Lifecycle";
    private string _notice =
        "CORE_SIM · Click Refresh to query SUBMIT_MGR_SYNC & ROB_STOP_READ.";
    private string _draftUserInit = "";
    private string _draftUserPlc = "";
    private string _foldError = "";
    private bool _foldDirty;
    private bool _syncingDraft;

    public SubmitRuntimeService Submit { get; }
    public event Action<string>? NavigationRequested;

    public SubmitConfigViewModel(
        HmiSessionContext session,
        SubmitRuntimeService submit)
    {
        _session = session;
        Submit = submit;
        Submit.PropertyChanged += OnSubmitChanged;
        RefreshCommand = new AsyncRelayCommand(RefreshAsync);
        SelectStartCommand = new AsyncRelayCommand(
            SelectStartAsync, () => CanSelectStart);
        StopCommand = new AsyncRelayCommand(
            StopAsync, () => CanStop);
        DeselectCommand = new AsyncRelayCommand(
            DeselectAsync, () => CanDeselect);
        SaveSpsCommand = new AsyncRelayCommand(
            SaveSpsAsync, () => CanSaveSps);
        RevertFoldsCommand = new RelayCommand(
            RevertFolds, () => FoldDirty);
        ToggleInterpreterCommand = new RelayCommand(() =>
        {
            Submit.ToggleInterpreterVar();
            Notice = $"$INTERPRETER toggled locally to " +
                     $"{Submit.InterpreterVar} (0 IPC).";
            Refresh();
        });
        TabSwitchCommand = new RelayCommand<string>(tab =>
        {
            if (!string.IsNullOrWhiteSpace(tab)) SelectedTab = tab;
        });
        NavigateCommand = new RelayCommand<string>(route =>
        {
            if (!string.IsNullOrWhiteSpace(route))
                NavigationRequested?.Invoke(route);
        });
        LoadDraftsFromSource();
    }

    public string SelectedTab
    {
        get => _selectedTab;
        set
        {
            if (SetProperty(ref _selectedTab, value))
            {
                OnPropertyChanged(nameof(IsLifecycleTab));
                OnPropertyChanged(nameof(IsFoldsTab));
                OnPropertyChanged(nameof(IsConflictsTab));
            }
        }
    }

    public bool IsLifecycleTab => _selectedTab == "Lifecycle";
    public bool IsFoldsTab => _selectedTab == "Folds";
    public bool IsConflictsTab => _selectedTab == "Conflicts";

    public string Notice
    {
        get => _notice;
        set => SetProperty(ref _notice, value);
    }

    public string DraftUserInit
    {
        get => _draftUserInit;
        set
        {
            if (SetProperty(ref _draftUserInit, value) && !_syncingDraft)
            {
                FoldDirty = true;
                FoldError = "";
                RevertFoldsCommand.NotifyCanExecuteChanged();
            }
        }
    }

    public string DraftUserPlc
    {
        get => _draftUserPlc;
        set
        {
            if (SetProperty(ref _draftUserPlc, value) && !_syncingDraft)
            {
                FoldDirty = true;
                FoldError = "";
                RevertFoldsCommand.NotifyCanExecuteChanged();
            }
        }
    }

    public string FoldError
    {
        get => _foldError;
        set
        {
            if (SetProperty(ref _foldError, value))
            {
                OnPropertyChanged(nameof(HasFoldError));
                OnPropertyChanged(nameof(HasAlertBanner));
            }
        }
    }

    public bool HasFoldError => !string.IsNullOrEmpty(_foldError);

    public bool Busy =>
        RefreshCommand.IsRunning || SelectStartCommand.IsRunning
        || StopCommand.IsRunning || DeselectCommand.IsRunning
        || SaveSpsCommand.IsRunning;

    public bool FoldDirty
    {
        get => _foldDirty;
        private set => SetProperty(ref _foldDirty, value);
    }

    public IAsyncRelayCommand RefreshCommand { get; }
    public IAsyncRelayCommand SelectStartCommand { get; }
    public IAsyncRelayCommand StopCommand { get; }
    public IAsyncRelayCommand DeselectCommand { get; }
    public IAsyncRelayCommand SaveSpsCommand { get; }
    public IRelayCommand RevertFoldsCommand { get; }
    public IRelayCommand ToggleInterpreterCommand { get; }
    public IRelayCommand<string> TabSwitchCommand { get; }
    public IRelayCommand<string> NavigateCommand { get; }

    public bool CanSelectStart => Submit.CanSelectStart;
    public bool CanStop => Submit.CanStop;
    public bool CanDeselect => Submit.CanDeselect;
    public bool CanSaveSps => Submit.CanSaveSps;
    public bool FoldsReadOnly => !CanSaveSps;

    public bool IsFreshSynced =>
        Submit.Fresh && Submit.IconColor != SubmitIconColor.Unknown;

    public string QualityBadge =>
        IsFreshSynced ? "FRESH SYNC" : "OFFLINE / STALE";

    public string QualityBadgeColor =>
        IsFreshSynced ? "#16A34A" : "#64748B";

    public bool HasAlertBanner =>
        HasFoldError || Submit.ConfigDatErrorDeselected || HasRobStopLatch;

    public string FoldEditBadge => CanSaveSps
        ? "EDITABLE (Stopped/Deselected)"
        : "READ-ONLY (Stop S / Expert T1-T2)";

    public string ConflictsHeader =>
        $"Shared $OUT Conflicts ({Submit.SharedOutputConflicts.Count})";

    public string ConflictsBadgeText =>
        $"{Submit.SharedOutputConflicts.Count} CONFLICT(S)";

    public bool HasNoConflicts =>
        Submit.SharedOutputConflicts.Count == 0;

    public bool HasRobStopLatch =>
        Submit.RobStop.SubmitLatched || Submit.RobStop.PlcLatched;

    public string CpuWarning =>
        "WARNING (§12.1 p453): Submit interpreter shares CPU with " +
        "higher-priority Robot interpreter and is NOT executed at " +
        "deterministic 12 ms IPO rate.";

    public string OvProWarning =>
        Submit.Mode is "T1" or "T2"
            ? "§12.6 WARNING: Writing $OV_PRO from Submit interpreter " +
              "is PROHIBITED in T1/T2 test modes."
            : "";

    public void OpenPage(string? selectionId = null)
    {
        SelectedTab = selectionId switch
        {
            "folds" => "Folds",
            "conflicts" => "Conflicts",
            _ => "Lifecycle"
        };
        if (!FoldDirty) LoadDraftsFromSource();
        Refresh();
    }

    public void Refresh()
    {
        if (!FoldDirty && !string.IsNullOrEmpty(Submit.Source))
            LoadDraftsFromSource();
        OnPropertyChanged(string.Empty);
        SelectStartCommand.NotifyCanExecuteChanged();
        StopCommand.NotifyCanExecuteChanged();
        DeselectCommand.NotifyCanExecuteChanged();
        SaveSpsCommand.NotifyCanExecuteChanged();
        RevertFoldsCommand.NotifyCanExecuteChanged();
    }

    private void LoadDraftsFromSource()
    {
        var (init, plc) = SubmitValidation.ExtractUserSections(
            Submit.Source);
        _syncingDraft = true;
        _draftUserInit = init;
        _draftUserPlc = plc;
        _syncingDraft = false;
        FoldDirty = false;
        OnPropertyChanged(nameof(DraftUserInit));
        OnPropertyChanged(nameof(DraftUserPlc));
    }

    private void OnSubmitChanged(
        object? sender, PropertyChangedEventArgs e) => Refresh();

    public void Dispose() =>
        Submit.PropertyChanged -= OnSubmitChanged;
}
