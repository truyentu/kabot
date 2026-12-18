using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Backward;

/// <summary>
/// Single retained CORE_SIM / CONFIG_SIM owner for E05F-BACKWARD-R01 B01 covering
/// M10-G01, M10-G15, M10-G16 and Wave B5 M15 (#BSTEP runtime trace, V8.3.6+ sysvars, BCO rules).
/// </summary>
public sealed partial class BackwardMotionViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;

    private BackwardConfigSnapshot? _observedSnapshot;
    private BackwardMotionVariant _variant = BackwardMotionVariant.Config;
    private string? _draftContext;
    private long _draftGeneration;
    private bool _disposed, _editing, _resetToDefaultsDraft, _inputsInitialized;
    private bool _readbackReady, _refreshing, _reading, _syncingInputs, _leaveAfterDiscard;

    private bool _enableInput = true;
    private string _movementsInput = "30";
    private bool _backwardWarningInput;

    public BackwardMotionViewModel(
        HmiSessionContext session,
        HmiTransactionCoordinator? coordinator = null,
        Func<long>? clock = null)
    {
        _session = session;
        _runtime = session.Runtime;
        _coordinator = coordinator ?? new(clock);

        SaveConfigCommand = new(SaveConfigAsync, () => CanSaveConfig);
        ReloadColdStartSimCommand = new(ReloadColdStartSimAsync, () => CanReloadColdStartSim);
        ApplyFig620PresetCommand = new(ApplyFig620Preset, () => CanEditConfig);
        RestoreDefaultsCommand = new(RestoreDefaults, () => CanRestoreDefaults);
        CancelDraftCommand = new(CancelDraft, () => CanCancelDraft);
        MarkForwardCycleSimCommand = new(MarkForwardCycleSimAsync, () => CanMarkForwardCycleSim);
        DryRunPrecheckCommand = new(DryRunPrecheckAsync, () => CanDryRunPrecheck);
        AcknowledgeWarningCommand = new(AcknowledgeWarningAsync, () => CanAcknowledgeWarning);
        OpenExecutionFlowCommand = new(() =>
        {
            if (RequestLeaveIfCleanForHandoff())
                NavigationRequested?.Invoke("UI04-EXECUTION-FLOW-R07");
        });
        OpenMessagesCommand = new(() =>
        {
            if (RequestLeaveIfCleanForHandoff())
                NavigationRequested?.Invoke("UI08-MESSAGES-R11");
        });
        ReadbackCommand = new(ReadbackAsync, () => CanReadback);
        BackCommand = new(() => RequestLeave());
        KeepCommand = new(Keep);
        DiscardCommand = new(DiscardAsync, () => CanDiscard);
        SimulateClearBufferCommand = new(reason => TriggerSimulatedBufferClear(reason ?? "DELETE_BACKWARD_BUFFER()"));

        InitM15Defaults();
        _session.Changed += Refresh;
        _runtime.Changed += Refresh;
        _session.State.Changed += Refresh;
        Refresh();
    }

    public IReadOnlyList<BackwardMotionVariant> Variants { get; } = Enum.GetValues<BackwardMotionVariant>();

    public IReadOnlyList<BackwardChoiceOption> BooleanOptions { get; } =
    [
        new("TRUE", "TRUE (Active)"),
        new("FALSE", "FALSE (Off)")
    ];

    public ObservableCollection<BackwardFenceReasonRow> FenceRows { get; } = [];

    public BackwardMotionVariant SelectedVariant
    {
        get => _variant;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _variant == value) return;
            if ((IsEditing || Pending || NeedsReadback) && value != _variant)
            {
                Notice = "Save or Cancel the active BACKWARD_STEP draft before switching tabs";
                Notify();
                return;
            }
            _variant = value;
            Notify();
        }
    }

    public BackwardConfigSnapshot? ConfirmedSnapshot { get; private set; }
    public BackwardEditState State { get; private set; } = BackwardEditState.Draft;

    public bool IsEditing => _editing;
    public bool IsPending => Pending;
    public bool NeedsReadback { get; private set; }
    public bool BlocksStart => IsEditing || IsPending || NeedsReadback;
    public bool LeavePrompt { get; private set; }
    public bool PresentationHidden { get; private set; }

    public string ProvenanceBanner =>
        "CONFIG_SIM backward_config.yaml | SAVED != COLD-RELOAD | T1 #BSTEP UNLOCKED (250 ms) | CD=OFF";
    public string Notice { get; private set; } =
        "CONFIG_SIM backward_config.yaml | T1 #BSTEP UNLOCKED (250 ms Lease · Motion-Only 0..60 · CD=OFF)";
    public IReadOnlyList<BackwardValidationError> ValidationErrors { get; private set; } = [];

    public bool EnableInput
    {
        get => _enableInput;
        set { if (_enableInput != value) { _enableInput = value; _resetToDefaultsDraft = false; OnDraftEdited(); } }
    }

    public string EnableCode
    {
        get => _enableInput ? "TRUE" : "FALSE";
        set
        {
            bool next = value == "TRUE";
            if (_enableInput != next) { _enableInput = next; _resetToDefaultsDraft = false; OnDraftEdited(); }
        }
    }

    public string MovementsInput
    {
        get => _movementsInput;
        set { if (_movementsInput != value) { _movementsInput = value; _resetToDefaultsDraft = false; OnDraftEdited(); } }
    }

    public bool BackwardWarningInput
    {
        get => _backwardWarningInput;
        set { if (_backwardWarningInput != value) { _backwardWarningInput = value; _resetToDefaultsDraft = false; OnDraftEdited(); } }
    }

    public string BackwardWarningCode
    {
        get => _backwardWarningInput ? "TRUE" : "FALSE";
        set
        {
            bool next = value == "TRUE";
            if (_backwardWarningInput != next) { _backwardWarningInput = next; _resetToDefaultsDraft = false; OnDraftEdited(); }
        }
    }

    public AsyncRelayCommand SaveConfigCommand { get; }
    public AsyncRelayCommand ReloadColdStartSimCommand { get; }
    public RelayCommand ApplyFig620PresetCommand { get; }
    public RelayCommand RestoreDefaultsCommand { get; }
    public RelayCommand CancelDraftCommand { get; }
    public AsyncRelayCommand MarkForwardCycleSimCommand { get; }
    public AsyncRelayCommand DryRunPrecheckCommand { get; }
    public AsyncRelayCommand AcknowledgeWarningCommand { get; }
    public RelayCommand OpenExecutionFlowCommand { get; }
    public RelayCommand OpenMessagesCommand { get; }
    public AsyncRelayCommand ReadbackCommand { get; }
    public RelayCommand BackCommand { get; }
    public RelayCommand KeepCommand { get; }
    public AsyncRelayCommand DiscardCommand { get; }
    public RelayCommand<string> SimulateClearBufferCommand { get; }

    public event Action? LeaveRequested;
    public event Action<string>? NavigationRequested;

    public void OpenPage(string? selectionId = null)
    {
        if (_disposed) return;
        PresentationHidden = false;
        LeavePrompt = false;
        if (!IsEditing && !Pending && !NeedsReadback)
        {
            _variant = selectionId?.ToLowerInvariant() switch
            {
                "warning" => BackwardMotionVariant.Warning,
                "boundary" or "trace" => BackwardMotionVariant.Boundary,
                "sysvars" or "bco" => BackwardMotionVariant.SysVarsBco,
                _ => BackwardMotionVariant.Config
            };
        }
        Notify();
    }

    private bool RequestLeaveIfCleanForHandoff()
    {
        if (Pending || NeedsReadback || IsEditing)
        {
            Notice = "Save, Cancel, or Readback active backward draft/transaction before leaving";
            Notify();
            return false;
        }
        return true;
    }

    public bool RequestLeave()
    {
        if (_disposed) return true;
        if (Pending || NeedsReadback)
        {
            Notice = NeedsReadback
                ? "Readback and Discard required before leaving STICKY UNKNOWN state"
                : "Wait for in-flight backward configuration transaction to complete";
            Notify();
            return false;
        }
        if (IsEditing)
        {
            LeavePrompt = true;
            _leaveAfterDiscard = true;
            Notify();
            return false;
        }
        return true;
    }

    private void Keep()
    {
        LeavePrompt = false;
        _leaveAfterDiscard = false;
        Notice = "Kept local BACKWARD_STEP draft on screen.";
        Notify();
    }

    private void Notify()
    {
        OnPropertyChanged(string.Empty);
        SaveConfigCommand.NotifyCanExecuteChanged();
        ReloadColdStartSimCommand.NotifyCanExecuteChanged();
        ApplyFig620PresetCommand.NotifyCanExecuteChanged();
        RestoreDefaultsCommand.NotifyCanExecuteChanged();
        CancelDraftCommand.NotifyCanExecuteChanged();
        MarkForwardCycleSimCommand.NotifyCanExecuteChanged();
        DryRunPrecheckCommand.NotifyCanExecuteChanged();
        AcknowledgeWarningCommand.NotifyCanExecuteChanged();
        ReadbackCommand.NotifyCanExecuteChanged();
        DiscardCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        DetachPrograms();
        _session.Changed -= Refresh;
        _runtime.Changed -= Refresh;
        _session.State.Changed -= Refresh;
    }
}
