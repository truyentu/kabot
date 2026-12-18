using System.Collections.ObjectModel;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.AutExt;

public sealed record AutExtFieldChoice(string Key, string Label);

public sealed partial class AutExtConfigViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private AutExtConfigTab _tab = AutExtConfigTab.Inputs;
    private AutExtOutputGroup _outGroup = AutExtOutputGroup.Start;
    private string _selectedFieldKey = "pgno_type";
    private string _editValueText = "1";
    private AutExtPolicyRecord _draft = AutExtPolicyRecord.Default;
    private bool _dirty, _leavePrompt, _leaveAfterDiscard, _disposed;
    private string _validationError = "";
    private string _notice = "CONFIG_SIM — motion_dispatched = FALSE · UI08-IO-R11 (SIM-map-r1) untouched.";

    public AutExtRuntimeService Service { get; }
    public event Action? LeaveRequested;
    public event Action<string>? NavigationRequested;

    public ObservableCollection<AutExtConfigRow> InputRows { get; } = [];
    public ObservableCollection<AutExtConfigRow> OutputRows { get; } = [];

    public AutExtConfigViewModel(HmiSessionContext session, AutExtRuntimeService service)
    {
        _session = session;
        Service = service;
        Service.PropertyChanged += OnServiceChanged;

        SyncCommand = new AsyncRelayCommand(SyncFromCoreAsync);
        StageValueCommand = new RelayCommand(StageSelectedField, () => CanEdit);
        ToggleChckMovenaCommand = new RelayCommand(ToggleChckMovena, () => CanEdit);
        SaveConfigCommand = new AsyncRelayCommand(SaveConfigAsync, () => CanSave);
        CancelDraftCommand = new RelayCommand(CancelDraft, () => IsDirty);
        SelectTabCommand = new RelayCommand<string>(SelectTab);
        SelectOutputGroupCommand = new RelayCommand<string>(SelectOutputGroup);
        SelectFieldCommand = new RelayCommand<string>(SelectField);
        OpenMonitorCommand = new RelayCommand(() =>
        {
            if (RequestLeave()) NavigationRequested?.Invoke("E06-AUTEXT-MONITOR-R01");
        });
        OpenDigitalIoCommand = new RelayCommand(() =>
        {
            if (RequestLeave()) NavigationRequested?.Invoke("UI08-IO-R11");
        });
        KeepCommand = new RelayCommand(() =>
        {
            _leavePrompt = false;
            _leaveAfterDiscard = false;
            Notice = "Kept local Automatic External draft on screen (0 IPC).";
            NotifyAll();
        });
        DiscardCommand = new RelayCommand(() =>
        {
            bool leave = _leaveAfterDiscard;
            RevertToConfirmed();
            Notice = "Discarded local draft; confirmed aut_ext_config.yaml unchanged.";
            NotifyAll();
            if (leave) LeaveRequested?.Invoke();
        });

        RebuildRows();
    }

    public AutExtPolicyRecord DraftPolicy => _draft;
    public bool IsDirty => _dirty;
    public bool LeavePrompt => _leavePrompt;
    public bool Busy => SyncCommand.IsRunning || SaveConfigCommand.IsRunning;
    public bool BlocksStart => IsDirty || Busy || LeavePrompt;
    public bool CanEdit => !Busy && (!Service.Fresh || Service.CanWriteConfig);
    public bool CanSave => IsDirty && !HasValidationError && !Busy && Service.CanWriteConfig;
    public bool HasValidationError => !string.IsNullOrEmpty(_validationError);
    public string ValidationError => _validationError;
    public bool Move1025Blocked => _draft.MoveEnableInput == 1025 && _draft.ChckMovena;

    public bool IsInputsTab => _tab == AutExtConfigTab.Inputs;
    public bool IsOutputsTab => _tab == AutExtConfigTab.Outputs;
    public bool IsCellP00Tab => _tab == AutExtConfigTab.CellP00;

    public bool IsOutStart => _outGroup == AutExtOutputGroup.Start;
    public bool IsOutProgram => _outGroup == AutExtOutputGroup.Program;
    public bool IsOutPosition => _outGroup == AutExtOutputGroup.Position;
    public bool IsOutMode => _outGroup == AutExtOutputGroup.Mode;

    public string TitleText => "Configuration > Inputs/outputs > Automatic External";
    public string RevisionShort =>
        Service.Revision.Length > 15 ? Service.Revision[..15] : Service.Revision;
    public string ProvenanceBanner =>
        "CONFIG_SIM — No PLC Fieldbus · motion_dispatched = FALSE · UI08-IO-R11 Untouched";
    public string AuthoritySummary =>
        $"Authority: {Service.RoleText} / {Service.ModeText} · <workspace>/HmiAutExt/aut_ext_config.yaml · $IN[1025]=TRUE, $IN[1026]=FALSE";
    public string WindowHeaderTitle => _tab switch
    {
        AutExtConfigTab.Inputs => "Automatic External — Inputs (Fig. 6-21)",
        AutExtConfigTab.Outputs => $"Automatic External — Outputs (Fig. 6-22 · {_outGroup})",
        _ => "Automatic External — CELL.SRC & P00.DAT (§6.17.1, §6.17.3)"
    };
    public string DirtyBadgeText => IsDirty ? "UNSAVED DRAFT" : "SAVED";
    public string ChckMovenaButtonText => $"$CHCK_MOVENA={(_draft.ChckMovena ? "TRUE" : "FALSE")}";

    public string PolicyStatusBadgeText => HasValidationError
        ? "INVALID DRAFT"
        : Move1025Blocked ? "$IN[1025] BLOCKED" : "VALID POLICY";
    public string PolicyStatusBadgeBg => HasValidationError
        ? "#FEE2E2"
        : Move1025Blocked ? "#FEF3C7" : "#DCFCE7";
    public string PolicyStatusBadgeFg => HasValidationError
        ? "#991B1B"
        : Move1025Blocked ? "#92400E" : "#166534";

    public string GuidanceBannerText => HasValidationError
        ? $"§6.17.2 Validation Blocked: {_validationError}"
        : Move1025Blocked
            ? "§6.17.2 Commissioning Guard: $MOVE_ENABLE = $IN[1025] with $CHCK_MOVENA = TRUE blocks external start with 'GENERAL MOTION ENABLE'."
            : "NOTICE (§6.17.2 p194): No BCO run in Automatic External. CONFIG_SIM persists YAML only (motion_dispatched = FALSE).";

    public string CellSrcPreview => AutExtValidation.FormatCellSrcPreview(_draft);
    public string P00DatPreview => AutExtValidation.FormatP00DatPreview(_draft);

    public string SelectedFieldKey
    {
        get => _selectedFieldKey;
        set
        {
            if (!string.IsNullOrWhiteSpace(value) && SetProperty(ref _selectedFieldKey, value))
            {
                _editValueText = ReadFieldValue(_draft, _selectedFieldKey).ToString(CultureInfo.InvariantCulture);
                RebuildRows();
                OnPropertyChanged(nameof(EditValueText));
            }
        }
    }

    public string EditValueText
    {
        get => _editValueText;
        set => SetProperty(ref _editValueText, value);
    }

    public string Notice
    {
        get => _notice;
        private set => SetProperty(ref _notice, value);
    }

    public IAsyncRelayCommand SyncCommand { get; }
    public IRelayCommand StageValueCommand { get; }
    public IRelayCommand ToggleChckMovenaCommand { get; }
    public IAsyncRelayCommand SaveConfigCommand { get; }
    public IRelayCommand CancelDraftCommand { get; }
    public IRelayCommand<string> SelectTabCommand { get; }
    public IRelayCommand<string> SelectOutputGroupCommand { get; }
    public IRelayCommand<string> SelectFieldCommand { get; }
    public IRelayCommand OpenMonitorCommand { get; }
    public IRelayCommand OpenDigitalIoCommand { get; }
    public IRelayCommand KeepCommand { get; }
    public IRelayCommand DiscardCommand { get; }

    public void OpenPage(string? selectionId = null)
    {
        if (_disposed) return;
        _leavePrompt = false;
        _leaveAfterDiscard = false;
        if (!IsDirty)
        {
            _tab = selectionId?.ToLowerInvariant() switch
            {
                "outputs" => AutExtConfigTab.Outputs,
                "cell" or "p00" => AutExtConfigTab.CellP00,
                _ => AutExtConfigTab.Inputs
            };
        }
        NotifyAll();
    }

    public bool RequestLeave()
    {
        if (_disposed || !IsDirty) return true;
        _leavePrompt = true;
        _leaveAfterDiscard = true;
        NotifyAll();
        return false;
    }

    public void StageFieldValue(string fieldKey, string rawValue)
    {
        SelectedFieldKey = fieldKey;
        EditValueText = rawValue;
        StageSelectedField();
    }

    private void StageSelectedField()
    {
        if (_session.Runtime.Fresh && !Service.CanWriteConfig)
        {
            Notice = "Configuring Automatic External requires Expert + T1/T2 + system idle (§6.17.2).";
            NotifyAll();
            return;
        }
        if (!int.TryParse(_editValueText.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out int parsed))
        {
            _dirty = true;
            _validationError = $"{_selectedFieldKey} must be an integer channel/code.";
            Notice = _validationError;
            NotifyAll();
            return;
        }
        _draft = WriteFieldValue(_draft, _selectedFieldKey, parsed);
        _dirty = true;
        var res = AutExtValidation.ValidatePolicy(_draft);
        _validationError = res.IsValid ? "" : res.Error;
        Notice = res.IsValid
            ? $"Staged {_selectedFieldKey} = {parsed} locally (0 IPC until Save YAML)."
            : res.Error;
        RebuildRows();
        NotifyAll();
    }

    private void ToggleChckMovena()
    {
        if (_session.Runtime.Fresh && !Service.CanWriteConfig)
        {
            Notice = "Toggling $CHCK_MOVENA requires Expert + T1/T2 + system idle.";
            NotifyAll();
            return;
        }
        _draft = _draft with { ChckMovena = !_draft.ChckMovena };
        _dirty = true;
        var res = AutExtValidation.ValidatePolicy(_draft);
        _validationError = res.IsValid ? "" : res.Error;
        Notice = $"Staged $CHCK_MOVENA = {(_draft.ChckMovena ? "TRUE" : "FALSE")} locally (0 IPC until Save YAML).";
        RebuildRows();
        NotifyAll();
    }

    private async Task SyncFromCoreAsync()
    {
        try
        {
            await Service.SyncAsync();
            if (!IsDirty) RevertToConfirmed();
            Notice = $"Synced AUT_EXT_SYNC ({Service.Revision} · motion_dispatched = FALSE).";
        }
        catch (Exception ex) { Notice = "AUT_EXT_SYNC error: " + ex.Message; }
        NotifyAll();
    }

    private async Task SaveConfigAsync()
    {
        if (!CanSave) return;
        try
        {
            var rev = await Service.SavePolicyAsync(_draft, Service.Fresh ? Service.Revision : "");
            RevertToConfirmed();
            Notice = $"AUT_EXT_SAVE committed (<workspace>/HmiAutExt/aut_ext_config.yaml · {rev} · motion_dispatched = FALSE).";
        }
        catch (Exception ex)
        {
            _validationError = ex.Message;
            Notice = "AUT_EXT_SAVE rejected: " + ex.Message;
        }
        NotifyAll();
    }

    private void CancelDraft()
    {
        RevertToConfirmed();
        Notice = "Reverted local draft to confirmed Automatic External policy.";
        NotifyAll();
    }

    private void RevertToConfirmed()
    {
        _draft = Service.ConfirmedPolicy;
        _dirty = false;
        _validationError = "";
        _leavePrompt = false;
        _leaveAfterDiscard = false;
        _editValueText = ReadFieldValue(_draft, _selectedFieldKey).ToString(CultureInfo.InvariantCulture);
        RebuildRows();
    }

    private void NotifyAll()
    {
        OnPropertyChanged(string.Empty);
        StageValueCommand.NotifyCanExecuteChanged();
        ToggleChckMovenaCommand.NotifyCanExecuteChanged();
        SaveConfigCommand.NotifyCanExecuteChanged();
        CancelDraftCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        Service.PropertyChanged -= OnServiceChanged;
    }
}
