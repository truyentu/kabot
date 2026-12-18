using System.ComponentModel;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;

namespace RobotController.UI.Hmi.Welding;

/// <summary>
/// Single retained owner for UI07-INLINE-R10, UI07-RECIPE-R10, UI07-CONTEXT-R10, and UI07-PROCESS-R10 (B01 + B02).
/// Observes CORE_SIM context from HmiSessionContext without sending controller/welding commands on navigation.
/// </summary>
public sealed partial class WeldingWorkspaceViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiLaunchOptions _options;
    private ProgramWorkspaceViewModel? _programs;
    private bool _disposed;
    private bool _previewMode;
    private bool _weldingEngaged;
    private bool _coreWeldLatched;
    private bool _coreTransactionActive;
    private string? _lastCoreSyncSignature;
    private string? _lastProgramMonitorSig;
    private long _lastStaleRequestId;
    private string _currentRoute = "UI07-INLINE-R10";
    private bool _showContextSheet;
    private bool _forceMonitorDeck;
    private bool _commandsMenuOpen;
    private bool _jobCatalogOpen;
    private bool _weavePickerOpen;
    private bool _recipeCatalogOpen;
    private WeldRecipeTab _selectedRecipeTab = WeldRecipeTab.Start;
    private bool _leavePrompt;
    private bool _presentationHidden;
    private int _caretLine = 5;
    private string _catalogValidationError = "";
    private string _diagnosticOverride = "";
    private string _selectedRuntimeFaultCode = "ARC_LOST";
    private string _lastAckedInterruptReason = "";

    private string _linSpeedInput = "20";
    private string _preFlowInput = "0.3";
    private string _arcTimeoutInput = "0.5";
    private string _currentInput = "180";
    private string _voltageInput = "22";
    private string _wireSpeedInput = "8";
    private string _travelSpeedInput = "20";
    private string _craterFillInput = "0.5";
    private string _postFlowInput = "0.5";
    private string _burnBackInput = "0.05";
    private int _recipeDefaultWeaveId;

    private int _catalogSelectedJobId = 1;
    private bool _catalogRecipeIsNew;
    private string _catalogJobIdInput = "1";
    private string _catalogRecipeIdInput = "RCP-MAG-01";
    private string _catalogRecipeNameInput = "Steel 1.0";
    private string _catalogSynergicInput = "17";
    private string _catalogTravelSpeedInput = "20";
    private string _catalogCurrentInput = "180";
    private string _catalogVoltageInput = "22";
    private int _catalogDefaultWeaveId;

    private int _selectedWeaveId = 1;
    private bool _weaveIsNew;
    private string _weaveIdInput = "1";
    private string _weaveNameInput = "Sine Standard";
    private PendelWeaveType _weaveType = PendelWeaveType.Sine;
    private bool _weaveIsMove = true;
    private string _weaveFreqInput = "2";
    private string _weaveAmpInput = "3";
    private int _weaveInitDirection;
    private string _weaveHorizDegInput = "0";
    private string _weaveVertDegInput = "0";
    private string _weaveUpStandInput = "0";
    private string _weaveDownStandInput = "0";

    public WeldingWorkspaceViewModel(HmiSessionContext session, HmiLaunchOptions options, Func<long>? clockMs = null)
    {
        _session = session;
        _options = options;
        Adapter = new FeatureSimWeldAdapter(clockMs, initialContext: ReadSessionContext());
        InitializeCommands();

        _session.Changed += OnSessionChanged;
        _session.State.Changed += OnSessionChanged;
        _session.Runtime.Changed += OnSessionChanged;
        SyncContextFromSession();
        SyncInputsFromDraftAndRecipe();
        LoadCatalogRecipeDraft(1);
        LoadWeaveDraftFromAdapter(1);
    }

    public FeatureSimWeldAdapter Adapter { get; }
    public event Action? LeaveRequested;

    public bool CoreWeldAvailable =>
        !_previewMode &&
        _options.Backend == HmiBackendKind.CoreSim &&
        (_coreWeldLatched || TryReadLiveCoreWeld(out _));

    public string CurrentRoute => _currentRoute;
    public WeldContextBinding ContextBinding => Adapter.Context;
    public WeldLoadedSnapshot? LoadedSnapshot => Adapter.Loaded;
    public WeldProgramState ProgramState => Adapter.Program;
    public WeldProcessPhase ProcessPhase => Adapter.Phase;

    public bool ShowContextSheet { get => _showContextSheet; private set => SetProperty(ref _showContextSheet, value); }
    public bool ForceMonitorDeck { get => _forceMonitorDeck; private set => SetProperty(ref _forceMonitorDeck, value); }
    public bool CommandsMenuOpen { get => _commandsMenuOpen; private set => SetProperty(ref _commandsMenuOpen, value); }
    public bool JobCatalogOpen { get => _jobCatalogOpen; private set => SetProperty(ref _jobCatalogOpen, value); }
    public bool WeavePickerOpen { get => _weavePickerOpen; private set => SetProperty(ref _weavePickerOpen, value); }
    public bool RecipeCatalogOpen { get => _recipeCatalogOpen; private set => SetProperty(ref _recipeCatalogOpen, value); }
    public bool LeavePrompt { get => _leavePrompt; private set => SetProperty(ref _leavePrompt, value); }
    public bool PresentationHidden { get => _presentationHidden; private set => SetProperty(ref _presentationHidden, value); }

    public WeldRecipeTab SelectedRecipeTab
    {
        get => _selectedRecipeTab;
        set
        {
            if (Busy || _selectedRecipeTab == value) return;
            _selectedRecipeTab = value;
            _catalogValidationError = "";
            if (value == WeldRecipeTab.Weave && !_weaveIsNew && Adapter.Weaves.ContainsKey(_selectedWeaveId))
                LoadWeaveDraftFromAdapter(_selectedWeaveId);
            Notify();
        }
    }

    public int CaretLine
    {
        get => _caretLine;
        set
        {
            if (_caretLine == value) return;
            _caretLine = value;
            Notify();
        }
    }

    public string LinSpeedInput { get => _linSpeedInput; set { if (SetProperty(ref _linSpeedInput, value)) Notify(); } }

    public bool CanMutate => Adapter.IsWritable;
    public bool Busy => Adapter.Pending != null;
    public bool ProcessActive => Adapter.IsProcessActive;
    public bool UnknownState => Adapter.UnknownState;
    public bool Dirty => Adapter.Dirty;
    public bool HasUnsentEdits => Adapter.HasUnsentEdits;
    public bool PreflightEligible => Adapter.PreflightEligible;
    public bool InlineOpen => Adapter.Inline != null;
    public bool IsArcStartInline => Adapter.Inline is { Kind: WeldInlineKind.Start };
    public bool IsArcSwitchInline => Adapter.Inline is { Kind: WeldInlineKind.Switch };
    public bool IsArcEndInline => Adapter.Inline is { Kind: WeldInlineKind.End };
    public bool IsWeaveStartInline => Adapter.Inline is { Kind: WeldInlineKind.WeaveStart };
    public bool IsWeaveEndInline => Adapter.Inline is { Kind: WeldInlineKind.WeaveEnd };
    public bool InlineShowsJobPicker => Adapter.Inline is { Kind: WeldInlineKind.Start or WeldInlineKind.Switch };
    public bool InlineShowsWeaveMode => Adapter.Inline is { Kind: WeldInlineKind.Start or WeldInlineKind.Switch };
    public bool InlineShowsWeavePicker => Adapter.Inline is { Kind: WeldInlineKind.Start or WeldInlineKind.Switch or WeldInlineKind.WeaveStart };
    public bool HasModalDialog => CommandsMenuOpen || JobCatalogOpen || WeavePickerOpen || RecipeCatalogOpen || RecipeDialogOpen || LeavePrompt;
    public bool CanPickInlineJob => InlineShowsJobPicker && CanMutate && !HasModalDialog;
    public bool CanPickInlineWeave => InlineShowsWeavePicker && CanMutate && !HasModalDialog;
    public bool RecipeDialogOpen => Adapter.RecipeDraft != null || Adapter.RecipeInspectionJobId != null;
    public bool RecipeEditable => Adapter.RecipeDraft != null && CanMutate && Adapter.Loaded == null && !LeavePrompt;
    public bool RecipeInspectionOnly => Adapter.RecipeInspectionJobId != null && Adapter.RecipeDraft == null;
    public bool IsRecipeStartTab => SelectedRecipeTab == WeldRecipeTab.Start;
    public bool IsRecipeWeldTab => SelectedRecipeTab == WeldRecipeTab.Weld;
    public bool IsRecipeEndTab => SelectedRecipeTab == WeldRecipeTab.End;
    public bool IsRecipeWeaveTab => SelectedRecipeTab == WeldRecipeTab.Weave;
    public bool ShowRecipeParamsTabs => !IsRecipeWeaveTab;

    public bool ShowMonitorDeck =>
        !ShowContextSheet &&
        (ForceMonitorDeck ||
         ProcessActive ||
         UnknownState ||
         Adapter.Program is WeldProgramState.Stopped or WeldProgramState.Error or WeldProgramState.Completed);

    public bool ShowInlineDeck => !ShowContextSheet && !ShowMonitorDeck;
    public bool ShowEditorUpperDeck => !ShowContextSheet;

    public bool HasBlockingOverlay => HasModalDialog || InlineOpen;
    public bool BlocksIntraWeldingNavigation =>
        Busy || InlineOpen || RecipeEditable || CommandsMenuOpen || JobCatalogOpen ||
        WeavePickerOpen || RecipeCatalogOpen || LeavePrompt;
    public bool BlocksShellStart => HasBlockingOverlay || HasUnsentEdits || Busy || ProcessActive || (_weldingEngaged && UnknownState);

    public void OpenPage(string screenId)
    {
        if (_disposed) return;
        _previewMode = false;
        _weldingEngaged = true;
        _diagnosticOverride = "";
        _catalogValidationError = "";
        PresentationHidden = false;
        LeavePrompt = false;
        CommandsMenuOpen = false;
        JobCatalogOpen = false;
        WeavePickerOpen = false;
        RecipeCatalogOpen = false;
        SyncContextFromSession();

        if (screenId != "UI07-RECIPE-R10" && RecipeInspectionOnly)
            Adapter.CloseRecipeInspection();
        if (!HasUnsentEdits && !Busy)
            SyncInputsFromDraftAndRecipe();

        _currentRoute = screenId;
        switch (screenId)
        {
            case "UI07-CONTEXT-R10":
                ShowContextSheet = true;
                ForceMonitorDeck = false;
                break;
            case "UI07-PROCESS-R10":
                ShowContextSheet = false;
                ForceMonitorDeck = true;
                break;
            case "UI07-RECIPE-R10":
                ShowContextSheet = false;
                ForceMonitorDeck = false;
                if (!RecipeDialogOpen) OpenRecipeDialogOrReadOnly(Adapter.Draft.JobId, WeldRecipeTab.Start);
                break;
            default:
                _currentRoute = "UI07-INLINE-R10";
                ShowContextSheet = false;
                ForceMonitorDeck = false;
                break;
        }
        Notify();
    }

    public bool RequestLeave()
    {
        if (_disposed) return true;
        if (ProcessActive)
        {
            Adapter.CheckTimeout();
            if (ProcessActive) Adapter.RejectLeaveWhileActive();
            Notify();
            return false;
        }
        if (Busy || UnknownState)
        {
            CloseTransientModals();
            _presentationHidden = true;
            LeaveRequested?.Invoke();
            Notify();
            return true;
        }
        if (HasUnsentEdits)
        {
            CloseTransientModals();
            _leavePrompt = true;
            Notify();
            return false;
        }
        CloseTransientModals();
        Adapter.CloseRecipeInspection();
        SyncInputsFromDraftAndRecipe();
        LeaveRequested?.Invoke();
        Notify();
        return true;
    }

    public void KeepDraft()
    {
        if (_disposed) return;
        _leavePrompt = false;
        Notify();
    }

    public void DiscardDraft()
    {
        if (_disposed || Busy) return;
        var resumeLeave = _leavePrompt;
        Adapter.DiscardUnsentEdits();
        _leavePrompt = false;
        CloseTransientModals();
        SyncInputsFromDraftAndRecipe();
        Notify();
        if (resumeLeave) LeaveRequested?.Invoke();
    }

    public void TickTimeout()
    {
        if (_disposed) return;
        if (Adapter.Pending is { } p) _lastStaleRequestId = p.Id;
        if (Adapter.CheckTimeout()) Notify();
    }

    private void CloseTransientModals()
    {
        CommandsMenuOpen = false;
        JobCatalogOpen = false;
        WeavePickerOpen = false;
        RecipeCatalogOpen = false;
    }

    private static string FormatNumber(double value) =>
        value.ToString("0.######", CultureInfo.InvariantCulture);

    public void AttachPrograms(ProgramWorkspaceViewModel programs)
    {
        if (_programs != null) _programs.PropertyChanged -= OnProgramsChanged;
        _programs = programs;
        _programs.PropertyChanged += OnProgramsChanged;
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        if (_programs != null) _programs.PropertyChanged -= OnProgramsChanged;
        _session.Changed -= OnSessionChanged;
        _session.State.Changed -= OnSessionChanged;
        _session.Runtime.Changed -= OnSessionChanged;
    }
}
