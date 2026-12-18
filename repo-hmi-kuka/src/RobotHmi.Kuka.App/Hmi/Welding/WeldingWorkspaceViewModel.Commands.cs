using System.Globalization;
using CommunityToolkit.Mvvm.Input;

namespace RobotController.UI.Hmi.Welding;

public sealed partial class WeldingWorkspaceViewModel
{
    public bool CanEditLinSpeed => CanMutate && !InlineOpen && !HasModalDialog;
    public bool CanOpenCommandsMenu => CanMutate && !InlineOpen && !HasModalDialog;
    public bool CanSaveProgram => CanMutate && !InlineOpen && !HasModalDialog;
    public bool CanSelectProgram =>
        CanMutate && !Dirty && !InlineOpen && !HasModalDialog && Adapter.Saved.HasArcStart && Adapter.Saved.HasArcEnd;
    public bool CanPreflight =>
        CanMutate && !InlineOpen && !HasModalDialog && Adapter.Program == WeldProgramState.Ready && Adapter.Loaded != null;
    public bool CanDeselect =>
        !Busy && !ProcessActive && !UnknownState && !InlineOpen && !HasModalDialog &&
        Adapter.Program is not (WeldProgramState.Error or WeldProgramState.Stopped) &&
        Adapter.Loaded != null && ContextBinding.CanMutate;
    public bool CanStop => !Busy && ProcessActive && !UnknownState && !LeavePrompt;
    public bool CanSimStart =>
        CanMutate && Adapter.Program == WeldProgramState.Ready && PreflightEligible &&
        Adapter.IsLoadedMatching && Adapter.IsLoadedSpeedConsistent && !InlineOpen && !HasModalDialog;
    public bool CanSimReadbackIdle => ContextBinding.Connected && ContextBinding.Fresh && !Busy && !LeavePrompt;

    public WeldWeaveInlineMode SelectedInlineWeaveMode
    {
        get => Adapter.Inline?.WeaveMode ?? WeldWeaveInlineMode.Default;
        set
        {
            if (Adapter.Inline == null || Adapter.Inline.WeaveMode == value) return;
            if (Adapter.SetInlineWeaveMode(value)) Notify();
        }
    }

    public WeldWeaveInlineMode? SelectedInlineWeaveModeBox
    {
        get => SelectedInlineWeaveMode;
        set { if (value.HasValue) SelectedInlineWeaveMode = value.Value; }
    }

    public IReadOnlyList<WeldChoiceItem<WeldWeaveInlineMode>> InlineWeaveModeOptions =>
    [
        new(WeldWeaveInlineMode.Default, $"Default (recipe={ActiveInlineRecipeDefaultWeaveId})"),
        new(WeldWeaveInlineMode.SuppressOff, "Weave_ID := 0 (Suppress)"),
        new(WeldWeaveInlineMode.Explicit, $"Weave_ID := {ActiveInlineWeaveId} (Explicit)")
    ];

    public IRelayCommand OpenCommandsMenuCommand { get; private set; } = null!;
    public IRelayCommand CloseCommandsMenuCommand { get; private set; } = null!;
    public IRelayCommand BeginArcStartCommand { get; private set; } = null!;
    public IRelayCommand BeginArcSwitchCommand { get; private set; } = null!;
    public IRelayCommand BeginArcEndCommand { get; private set; } = null!;
    public IRelayCommand BeginWeaveStartCommand { get; private set; } = null!;
    public IRelayCommand BeginWeaveEndCommand { get; private set; } = null!;
    public IRelayCommand OpenJobCatalogCommand { get; private set; } = null!;
    public IRelayCommand CloseJobCatalogCommand { get; private set; } = null!;
    public IRelayCommand<string> ChooseJobCommand { get; private set; } = null!;
    public IRelayCommand OpenWeavePickerCommand { get; private set; } = null!;
    public IRelayCommand CloseWeavePickerCommand { get; private set; } = null!;
    public IRelayCommand<string> PickWeaveSlotCommand { get; private set; } = null!;
    public IRelayCommand ConfirmInlineCommand { get; private set; } = null!;
    public IRelayCommand CancelInlineCommand { get; private set; } = null!;
    public IRelayCommand InspectParametersCommand { get; private set; } = null!;

    public IRelayCommand SetLinSpeedCommand { get; private set; } = null!;
    public IRelayCommand SyncLinSpeedToRecipeCommand { get; private set; } = null!;
    public IRelayCommand OpenRecipeEditorCommand { get; private set; } = null!;
    public IRelayCommand OpenWeaveTabCommand { get; private set; } = null!;
    public IRelayCommand OpenRecipeCatalogCommand { get; private set; } = null!;
    public IRelayCommand CloseRecipeCatalogCommand { get; private set; } = null!;
    public IRelayCommand<string> SelectCatalogRecipeCommand { get; private set; } = null!;
    public IRelayCommand NewRecipeSlotCommand { get; private set; } = null!;
    public IRelayCommand UpsertCatalogRecipeCommand { get; private set; } = null!;
    public IRelayCommand DeleteCatalogRecipeCommand { get; private set; } = null!;
    public IRelayCommand<string> SelectRecipeTabCommand { get; private set; } = null!;
    public IRelayCommand<string> NudgeRecipeFieldCommand { get; private set; } = null!;
    public IRelayCommand SaveRecipeCommand { get; private set; } = null!;
    public IRelayCommand CancelRecipeDialogCommand { get; private set; } = null!;
    public IRelayCommand<string> SelectWeaveSlotCommand { get; private set; } = null!;
    public IRelayCommand NewWeaveSlotCommand { get; private set; } = null!;
    public IRelayCommand<string> NudgeWeaveFieldCommand { get; private set; } = null!;
    public IRelayCommand UpsertWeaveCommand { get; private set; } = null!;
    public IRelayCommand DeleteWeaveCommand { get; private set; } = null!;

    public IRelayCommand OpenContextCommand { get; private set; } = null!;
    public IRelayCommand OpenProcessMonitorCommand { get; private set; } = null!;
    public IRelayCommand BackToEditorCommand { get; private set; } = null!;
    public IRelayCommand DeselectCommand { get; private set; } = null!;
    public IRelayCommand ToggleDryRunCommand { get; private set; } = null!;
    public IRelayCommand InjectRuntimeFaultCommand { get; private set; } = null!;
    public IRelayCommand AckInterruptCommand { get; private set; } = null!;

    public IRelayCommand SaveProgramCommand { get; private set; } = null!;
    public IRelayCommand SelectCommand { get; private set; } = null!;
    public IRelayCommand PreflightCommand { get; private set; } = null!;
    public IRelayCommand CloseCommand { get; private set; } = null!;
    public IRelayCommand StopCommand { get; private set; } = null!;
    public IRelayCommand KeepCommand { get; private set; } = null!;
    public IRelayCommand DiscardCommand { get; private set; } = null!;

    public IRelayCommand SimAckCommand { get; private set; } = null!;
    public IRelayCommand SimRejectCommand { get; private set; } = null!;
    public IRelayCommand SimTimeoutCommand { get; private set; } = null!;
    public IRelayCommand SimLateAckCommand { get; private set; } = null!;
    public IRelayCommand SimStartCommand { get; private set; } = null!;
    public IRelayCommand SimNextEventCommand { get; private set; } = null!;
    public IRelayCommand SimFaultArcLostCommand { get; private set; } = null!;
    public IRelayCommand SimReadbackIdleCommand { get; private set; } = null!;

    private void InitializeCommands()
    {
        bool CanStageInline(WeldInlineKind kind) =>
            CanMutate && !RecipeDialogOpen && !JobCatalogOpen && !WeavePickerOpen && !RecipeCatalogOpen && !LeavePrompt &&
            Adapter.Inline?.Kind != kind;

        OpenCommandsMenuCommand = new RelayCommand(OpenCommandsMenu, () => CanOpenCommandsMenu);
        CloseCommandsMenuCommand = new RelayCommand(() => { CommandsMenuOpen = false; Notify(); });
        BeginArcStartCommand = new RelayCommand(() => BeginInline(WeldInlineKind.Start), () => CanStageInline(WeldInlineKind.Start));
        BeginArcSwitchCommand = new RelayCommand(() => BeginInline(WeldInlineKind.Switch), () => CanStageInline(WeldInlineKind.Switch));
        BeginArcEndCommand = new RelayCommand(() => BeginInline(WeldInlineKind.End), () => CanStageInline(WeldInlineKind.End));
        BeginWeaveStartCommand = new RelayCommand(() => BeginInline(WeldInlineKind.WeaveStart), () => CanStageInline(WeldInlineKind.WeaveStart));
        BeginWeaveEndCommand = new RelayCommand(() => BeginInline(WeldInlineKind.WeaveEnd), () => CanStageInline(WeldInlineKind.WeaveEnd));
        OpenJobCatalogCommand = new RelayCommand(OpenJobCatalog, () => CanPickInlineJob);
        CloseJobCatalogCommand = new RelayCommand(() => { JobCatalogOpen = false; Notify(); });
        ChooseJobCommand = new RelayCommand<string>(ChooseJob);
        OpenWeavePickerCommand = new RelayCommand(OpenWeavePicker, () => !Busy && !LeavePrompt && (InlineShowsWeavePicker || !InlineOpen));
        CloseWeavePickerCommand = new RelayCommand(() => { WeavePickerOpen = false; Notify(); });
        PickWeaveSlotCommand = new RelayCommand<string>(PickWeaveSlot);
        ConfirmInlineCommand = new RelayCommand(ConfirmInline, () => InlineOpen && CanMutate && !HasModalDialog);
        CancelInlineCommand = new RelayCommand(CancelInline, () => InlineOpen && !Busy && !HasModalDialog);
        InspectParametersCommand = new RelayCommand(InspectParameters, () => InlineOpen && !Busy && !HasModalDialog);

        SetLinSpeedCommand = new RelayCommand(ApplyLinSpeedDraft, () => CanEditLinSpeed);
        SyncLinSpeedToRecipeCommand = new RelayCommand(SyncLinSpeedToRecipe, () => CanSyncLinSpeedToRecipe);
        OpenRecipeEditorCommand = new RelayCommand(OpenRecipeEditorFromSidebar, () => CanOpenQuickCatalog && !InlineOpen && !JobCatalogOpen);
        OpenWeaveTabCommand = new RelayCommand(OpenWeaveTabFromAnywhere, () => CanOpenWeaveQuickTab);
        OpenRecipeCatalogCommand = new RelayCommand(OpenRecipeCatalogModal, () => CanOpenQuickCatalog);
        CloseRecipeCatalogCommand = new RelayCommand(CloseRecipeCatalogModal, () => RecipeCatalogOpen && !Busy);
        SelectCatalogRecipeCommand = new RelayCommand<string>(SelectCatalogRecipe);
        NewRecipeSlotCommand = new RelayCommand(BeginNewRecipeSlot, () => CanMutateCatalog);
        UpsertCatalogRecipeCommand = new AsyncRelayCommand(UpsertCatalogRecipeAsync, () => CanMutateCatalog);
        DeleteCatalogRecipeCommand = new AsyncRelayCommand(DeleteCatalogRecipeAsync, () => CanDeleteCatalogRecipe);
        SelectRecipeTabCommand = new RelayCommand<string>(SelectRecipeTab, _ => !Busy && !LeavePrompt);
        NudgeRecipeFieldCommand = new RelayCommand<string>(NudgeRecipeField, _ => RecipeEditable && !LeavePrompt);
        SaveRecipeCommand = new AsyncRelayCommand(CommitRecipeSaveAsync, () => RecipeEditable && !LeavePrompt);
        CancelRecipeDialogCommand = new RelayCommand(CloseOrCancelRecipeDialog, () => RecipeDialogOpen && !Busy && !LeavePrompt);
        SelectWeaveSlotCommand = new RelayCommand<string>(SelectWeaveSlot);
        NewWeaveSlotCommand = new RelayCommand(BeginNewWeaveSlot, () => CanMutateCatalog);
        NudgeWeaveFieldCommand = new RelayCommand<string>(NudgeWeaveField, _ => CanEditWeaveFields);
        UpsertWeaveCommand = new AsyncRelayCommand(UpsertWeaveAsync, () => CanMutateCatalog);
        DeleteWeaveCommand = new AsyncRelayCommand(DeleteWeaveAsync, () => CanDeleteWeave);

        OpenContextCommand = new RelayCommand(() =>
        {
            _weldingEngaged = true;
            ShowContextSheet = true;
            CloseTransientModals();
            Notify();
        }, () => !Busy && !InlineOpen && !HasModalDialog);
        OpenProcessMonitorCommand = new RelayCommand(() =>
        {
            _weldingEngaged = true;
            ShowContextSheet = false;
            ForceMonitorDeck = true;
            CloseTransientModals();
            Notify();
        }, () => !Busy && !LeavePrompt);
        BackToEditorCommand = new RelayCommand(() => { ShowContextSheet = false; Notify(); }, () => !Busy && !HasModalDialog);
        DeselectCommand = new AsyncRelayCommand(ExecuteDeselectAsync, () => CanDeselect);
        ToggleDryRunCommand = new AsyncRelayCommand(ToggleDryRunAsync, () => CanToggleDryRun);
        InjectRuntimeFaultCommand = new AsyncRelayCommand(InjectRuntimeFaultAsync, () => CanInjectRuntimeFault);
        AckInterruptCommand = new AsyncRelayCommand(AckInterruptAsync, () => CanAckInterrupt);

        SaveProgramCommand = new AsyncRelayCommand(ExecuteSaveProgramAsync, () => CanSaveProgram);
        SelectCommand = new AsyncRelayCommand(ExecuteSelectProgramAsync, () => CanSelectProgram);
        PreflightCommand = new AsyncRelayCommand(ExecutePreflightAsync, () => CanPreflight);
        CloseCommand = new RelayCommand(() => RequestLeave(), () => !LeavePrompt);
        StopCommand = new AsyncRelayCommand(ExecuteStopAsync, () => CanStop);
        KeepCommand = new RelayCommand(KeepDraft);
        DiscardCommand = new RelayCommand(DiscardDraft, () => !Busy);

        SimAckCommand = new RelayCommand(SimAck, () => Busy && !CoreWeldAvailable);
        SimRejectCommand = new RelayCommand(SimReject, () => Busy && !CoreWeldAvailable);
        SimTimeoutCommand = new RelayCommand(SimTimeout);
        SimLateAckCommand = new RelayCommand(SimLateAck);
        SimStartCommand = new AsyncRelayCommand(SimStartAsync, () => CanSimStart);
        SimNextEventCommand = new AsyncRelayCommand(SimNextEventAsync, () => Adapter.NextExpectedEvent() != null && !Busy && !UnknownState);
        SimFaultArcLostCommand = new AsyncRelayCommand(SimFaultArcLostAsync, () => ProcessActive && !Busy && !UnknownState);
        SimReadbackIdleCommand = new AsyncRelayCommand(SimReadbackIdleAsync, () => CanSimReadbackIdle);
    }

    private void OpenCommandsMenu()
    {
        if (!CanOpenCommandsMenu) return;
        CommandsMenuOpen = true;
        JobCatalogOpen = false;
        WeavePickerOpen = false;
        Notify();
    }

    private void BeginInline(WeldInlineKind kind)
    {
        _weldingEngaged = true;
        CloseTransientModals();
        ShowContextSheet = false;
        ForceMonitorDeck = false;
        if (Adapter.OpenInline(kind))
        {
            _caretLine = kind switch
            {
                WeldInlineKind.Start => 5,
                WeldInlineKind.Switch => Math.Max(6, WeldDialectCodec.FindLine(Adapter.RenderedSource, "LIN P2")),
                WeldInlineKind.WeaveStart => 5,
                _ => Math.Max(6, WeldDialectCodec.FindLine(Adapter.RenderedSource, "LIN P2"))
            };
        }
        Notify();
    }

    private void OpenJobCatalog()
    {
        if (!CanPickInlineJob) return;
        JobCatalogOpen = true;
        Notify();
    }

    private void ChooseJob(string? jobText)
    {
        if (!int.TryParse(jobText, NumberStyles.Integer, CultureInfo.InvariantCulture, out var jobId)) return;
        Adapter.PickJob(jobId);
        JobCatalogOpen = false;
        Notify();
    }

    private void OpenWeavePicker()
    {
        if (Busy || LeavePrompt) return;
        CommandsMenuOpen = false;
        JobCatalogOpen = false;
        WeavePickerOpen = true;
        Notify();
    }

    private void PickWeaveSlot(string? weaveText)
    {
        if (!int.TryParse(weaveText, NumberStyles.Integer, CultureInfo.InvariantCulture, out var weaveId)) return;
        if (Adapter.Inline != null) Adapter.PickWeave(weaveId);
        else if (Adapter.Weaves.ContainsKey(weaveId)) LoadWeaveDraftFromAdapter(weaveId);
        WeavePickerOpen = false;
        Notify();
    }

    private void ConfirmInline()
    {
        JobCatalogOpen = false;
        WeavePickerOpen = false;
        Adapter.ConfirmInline();
        SyncInputsFromDraftAndRecipe();
        Notify();
    }

    private void CancelInline()
    {
        JobCatalogOpen = false;
        WeavePickerOpen = false;
        Adapter.CancelInline();
        Notify();
    }

    private void InspectParameters()
    {
        JobCatalogOpen = false;
        WeavePickerOpen = false;
        if (Adapter.OpenRecipeInspection())
        {
            SelectedRecipeTab = WeldRecipeTab.Start;
            SyncRecipeInputs(Adapter.GetRecipe(Adapter.RecipeInspectionJobId!.Value));
        }
        Notify();
    }

    private void ApplyLinSpeedDraft()
    {
        if (!WeldRecipeValidation.TryParseFinite(_linSpeedInput, out var speed))
        {
            Adapter.SetLinSpeed(double.NaN);
            Notify();
            return;
        }
        if (Adapter.SetLinSpeed(speed)) _linSpeedInput = FormatNumber(speed);
        Notify();
    }

    private bool CanOpenQuickCatalog =>
        !Busy && !LeavePrompt && !ProcessActive && !Adapter.RuntimeWeld.ArcActive &&
        !(HasLiveProgramMonitor && LiveProgramExecState is "RUNNING" or "ERROR") &&
        Adapter.RuntimeWeld.SessionState is not ("PRE_FLOW" or "ARC_START" or "WELDING" or "WELDING_DRY_RUN"
            or "CRATER_FILL" or "ARC_END" or "BURN_BACK" or "POST_FLOW" or "FAULT");

    private bool CanOpenWeaveQuickTab =>
        !Busy && !LeavePrompt && !ProcessActive &&
        !Adapter.RuntimeWeld.ArcActive && !Adapter.RuntimeWeld.WeaveActive &&
        !(HasLiveProgramMonitor && LiveProgramExecState is "RUNNING" or "ERROR") &&
        Adapter.RuntimeWeld.SessionState is not ("PRE_FLOW" or "ARC_START" or "WELDING" or "WELDING_DRY_RUN"
            or "CRATER_FILL" or "ARC_END" or "BURN_BACK");

    private bool CanSyncLinSpeedToRecipe =>
        CanMutate && !ProcessActive && !Adapter.RuntimeWeld.ArcActive && !HasLiveProgramMonitor &&
        !WeldRecipeValidation.IsSpeedConsistent(SafeRecipe(Adapter.Draft.JobId).TravelSpeedMmPerS, Adapter.Draft.LinSpeedMmPerS);

    private void SyncLinSpeedToRecipe()
    {
        var speed = SafeRecipe(Adapter.Draft.JobId).TravelSpeedMmPerS;
        if (Adapter.SetLinSpeed(speed)) _linSpeedInput = FormatNumber(speed);
        Notify();
    }

    private int ActiveInlineRecipeDefaultWeaveId =>
        Adapter.Recipes.TryGetValue(Adapter.Inline?.JobId ?? Adapter.Draft.JobId, out var r) ? r.DefaultWeaveId : 0;

    private int ActiveInlineWeaveId => Adapter.Inline?.WeaveId is >= 1 and <= 99 ? Adapter.Inline.WeaveId : 1;

    private void Notify()
    {
        OnPropertyChanged(string.Empty);
        IRelayCommand[] all =
        [
            OpenCommandsMenuCommand, CloseCommandsMenuCommand, BeginArcStartCommand, BeginArcSwitchCommand,
            BeginArcEndCommand, BeginWeaveStartCommand, BeginWeaveEndCommand, OpenJobCatalogCommand,
            CloseJobCatalogCommand, ChooseJobCommand, OpenWeavePickerCommand, CloseWeavePickerCommand,
            PickWeaveSlotCommand, ConfirmInlineCommand, CancelInlineCommand, InspectParametersCommand,
            SetLinSpeedCommand, SyncLinSpeedToRecipeCommand, OpenRecipeEditorCommand, OpenWeaveTabCommand, OpenRecipeCatalogCommand,
            CloseRecipeCatalogCommand, SelectCatalogRecipeCommand, NewRecipeSlotCommand, UpsertCatalogRecipeCommand,
            DeleteCatalogRecipeCommand, SelectRecipeTabCommand, NudgeRecipeFieldCommand, SaveRecipeCommand,
            CancelRecipeDialogCommand, SelectWeaveSlotCommand, NewWeaveSlotCommand, NudgeWeaveFieldCommand,
            UpsertWeaveCommand, DeleteWeaveCommand, OpenContextCommand, OpenProcessMonitorCommand,
            BackToEditorCommand, DeselectCommand, ToggleDryRunCommand, InjectRuntimeFaultCommand,
            AckInterruptCommand, SaveProgramCommand, SelectCommand, PreflightCommand, CloseCommand,
            StopCommand, KeepCommand, DiscardCommand, SimAckCommand, SimRejectCommand, SimTimeoutCommand,
            SimLateAckCommand, SimStartCommand, SimNextEventCommand, SimFaultArcLostCommand, SimReadbackIdleCommand
        ];
        foreach (var cmd in all) cmd.NotifyCanExecuteChanged();
    }
}
