using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Load;

/// <summary>
/// Single retained CORE_SIM / CONFIG_SIM owner for E05D2-LOAD-R01 covering M08
/// Tool Payload Data + Embedded OLDC (Fig. 5-35), Supplementary Load A1-A3 (§5.11.4),
/// and Multilingual Long Texts Export/Import (Figs. 5-36/5-37).
/// </summary>
public sealed partial class LoadLongTextViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;

    private LoadDataSnapshot? _observedLoad;
    private LongTextSnapshot? _observedLongTexts;
    private LoadLongTextVariant _variant = LoadLongTextVariant.Payload;
    private LongTextSubTab _longTextSubTab = LongTextSubTab.Export;
    private string? _draftContext;
    private long _draftGeneration;
    private bool _disposed, _payloadEditing, _suppEditing, _defaultDraftActive, _readbackReady, _refreshing, _reading, _syncingInputs, _preflighting;
    private string _draftProvenance = "MANUAL_CONFIG";

    // Payload & OLDC tab fields
    private string _selectedToolId = "welding_torch";
    private string _payloadMassInput = "—";
    private string _payloadCogXInput = "—";
    private string _payloadCogYInput = "—";
    private string _payloadCogZInput = "—";
    private string _payloadAInput = "—";
    private string _payloadBInput = "—";
    private string _payloadCInput = "—";
    private string _payloadJxInput = "—";
    private string _payloadJyInput = "—";
    private string _payloadJzInput = "—";
    private bool _oldcEnabled;
    private string _oldcOverloadReaction = "#NONE";
    private string _oldcUnderloadReaction = "#NONE";

    // Supplementary A1-A3 tab fields
    private string _selectedSuppAxis = "A1";
    private string _suppMassInput = "—";
    private string _suppCogXInput = "—";
    private string _suppCogYInput = "—";
    private string _suppCogZInput = "—";
    private string _suppAInput = "—";
    private string _suppBInput = "—";
    private string _suppCInput = "—";
    private string _suppJxInput = "—";
    private string _suppJyInput = "—";
    private string _suppJzInput = "—";

    // Long Texts Export/Import tab fields
    private string _selectedExportTargetId = "workspace_exchange";
    private string _exportFileName = "my_testfile";
    private string _selectedExportLanguage = "de";
    private string _selectedExportFormat = "csv";

    private string _selectedImportSourceId = "workspace_exchange";
    private string _importFileName = "line2_labels";
    private string _selectedImportLanguage = "de";
    private string _selectedImportFormat = "csv";
    private bool _deleteExisting;
    private LongTextImportPreview? _importPreview;
    private bool _deleteConfirmOpen;

    public LoadLongTextViewModel(HmiSessionContext session, HmiTransactionCoordinator? coordinator = null, Func<long>? clock = null)
    {
        _session = session;
        _runtime = session.Runtime;
        _coordinator = coordinator ?? new(clock);

        RestoreDefaultPayloadCommand = new(RestoreDefaultPayload, () => CanRestoreDefaultPayload);
        SavePayloadCommand = new(SavePayloadAsync, () => CanSavePayload);
        CancelDraftCommand = new(CancelDraft, () => CanCancelDraft);
        SelectSuppAxisCommand = new(SelectSuppAxis, _ => !_suppEditing && !Pending && !NeedsReadback);
        RestoreDefaultSupplementaryCommand = new(RestoreDefaultSupplementary, () => CanRestoreDefaultSupplementary);
        SaveSupplementaryCommand = new(SaveSupplementaryAsync, () => CanSaveSupplementary);
        ExportLongTextsCommand = new(ExportLongTextsAsync, () => CanExportLongTexts);
        PreflightImportCommand = new(PreflightImportAsync, () => CanPreflightImport);
        RequestImportCommitCommand = new(RequestImportCommitAsync, () => CanCommitImport);
        ConfirmDeleteAndCommitImportCommand = new(ConfirmDeleteAndCommitImportAsync, () => _deleteConfirmOpen && !Pending && !NeedsReadback && WriteGuardReason() == "");
        CancelDeleteConfirmCommand = new(CancelDeleteConfirm, () => _deleteConfirmOpen && !Pending);
        ReadbackCommand = new(ReadbackAsync, () => CanReadback);
        BackCommand = new(() => RequestLeave());
        KeepCommand = new(Keep);
        DiscardCommand = new(DiscardAsync, () => CanDiscard);

        _session.Changed += Refresh;
        _runtime.Changed += Refresh;
        _session.State.Changed += Refresh;
        Refresh();
    }

    public IReadOnlyList<LoadLongTextVariant> Variants { get; } = Enum.GetValues<LoadLongTextVariant>();
    public IReadOnlyList<LoadChoiceOption> OldcReactionOptions { get; } =
    [
        new("#NONE", "None (#NONE)"),
        new("#WARNONLY", "Warning (#WARNONLY)"),
        new("#STOPROBOT", "Stop the robot (#STOPROBOT)")
    ];
    public IReadOnlyList<LoadChoiceOption> LanguageOptions { get; } =
    [
        new("en", "English (en)"),
        new("de", "Deutsch (de)"),
        new("vi", "Tiếng Việt (vi)"),
        new("all", "All languages (all)")
    ];
    public IReadOnlyList<LoadChoiceOption> FormatOptions { get; } =
    [
        new("csv", "csv (UTF-8 comma)"),
        new("txt", "txt (UTF-8 tab)")
    ];

    public ObservableCollection<ToolLoadItemSnapshot> ToolItems { get; } = [];
    public ObservableCollection<SupplementaryLoadItemSnapshot> SupplementaryItems { get; } = [];
    public ObservableCollection<LongTextTargetOption> Targets { get; } = [];
    public ObservableCollection<LongTextCatalogPreviewRow> CatalogPreviewRows { get; } = [];
    public ObservableCollection<LongTextDiffRow> ImportDiffRows { get; } = [];

    public LoadLongTextVariant SelectedVariant
    {
        get => _variant;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _variant == value) return;
            if ((IsEditing || Pending || NeedsReadback) && value != _variant)
            {
                Notice = "Save or Cancel the active unsaved draft / confirmation before switching tabs";
                Notify();
                return;
            }
            _variant = value;
            Notify();
        }
    }

    public LongTextSubTab SelectedLongTextSubTab
    {
        get => _longTextSubTab;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _longTextSubTab == value) return;
            if ((_deleteConfirmOpen || Pending || NeedsReadback) && value != _longTextSubTab)
            {
                Notice = "Complete or cancel active Long texts confirmation/transaction before switching sub-tabs";
                Notify();
                return;
            }
            _longTextSubTab = value;
            Notify();
        }
    }

    public LoadDataSnapshot? ConfirmedLoad { get; private set; }
    public LongTextSnapshot? ConfirmedLongTexts { get; private set; }
    public LoadEditState State { get; private set; } = LoadEditState.Draft;
    public string StateCaption => !IsEditing && !NeedsReadback && State == LoadEditState.Draft ? "Confirmed" : State.ToString();

    public bool IsPayloadEditing => _payloadEditing;
    public bool IsSupplementaryEditing => _suppEditing;
    public bool IsDefaultDraft => _defaultDraftActive;
    public bool DeleteConfirmOpen => _deleteConfirmOpen;
    public bool IsEditing => _payloadEditing || _suppEditing || _deleteConfirmOpen;
    public bool IsPending => Pending || _preflighting;
    public bool BlocksStart => IsEditing || IsPending || NeedsReadback;
    public bool NeedsReadback { get; private set; }
    public bool LeavePrompt { get; private set; }
    public bool PresentationHidden { get; private set; }
    public string Notice { get; private set; } = "CONFIG_SIM load & long texts | $LDC_LOADED=FALSE | KUKA.Load / STOP 2 UNAVAILABLE | R11 I/O bits untouched";
    public IReadOnlyList<LoadValidationError> ValidationErrors { get; private set; } = [];

    public string Title => SelectedVariant switch
    {
        LoadLongTextVariant.Payload => "Tool Payload Data & OLDC · Start-up ▸ Calibrate ▸ Tool ▸ Payload data",
        LoadLongTextVariant.Supplementary => "Supplementary Load Data · Start-up ▸ Calibrate ▸ Supplementary load",
        _ => "Long Texts · Start-up ▸ Service ▸ Long texts"
    };

    public string ProvenanceBanner => "CONFIG_SIM load & long texts | $LDC_LOADED=FALSE | KUKA.Load / STOP 2 UNAVAILABLE | R11 I/O bits untouched";

    // --- Tab 1: Tool Payload & OLDC ---
    public ToolLoadItemSnapshot? SelectedTool
    {
        get => ToolItems.FirstOrDefault(t => t.ToolId == _selectedToolId) ?? ToolItems.FirstOrDefault();
        set
        {
            if (value == null || value.ToolId == _selectedToolId) return;
            if (_payloadEditing || Pending || NeedsReadback)
            {
                Notice = "Save or Cancel the active Tool Payload draft before switching Tool records";
                Notify();
                return;
            }
            _selectedToolId = value.ToolId;
            SyncPayloadInputsFromConfirmed();
            Notify();
        }
    }

    public bool IsSelectedToolReadOnly => SelectedTool?.ReadOnly == true;
    public bool IsSelectedToolEditable => SelectedTool != null && !SelectedTool.ReadOnly;
    public bool CanEditPayload => IsSelectedToolEditable && !Pending && !NeedsReadback && WriteGuardReason() == "";
    public bool CanRestoreDefaultPayload => CanEditPayload;
    public bool CanSavePayload => _payloadEditing && IsSelectedToolEditable && !Pending && !NeedsReadback &&
                                  ValidationErrors.Count == 0 && WriteGuardReason() == "";
    public bool CanCancelDraft => (IsEditing || NeedsReadback) && !Pending;

    public string PayloadMassInput { get => _payloadMassInput; set { if (_payloadMassInput != value) { _payloadMassInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadCogXInput { get => _payloadCogXInput; set { if (_payloadCogXInput != value) { _payloadCogXInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadCogYInput { get => _payloadCogYInput; set { if (_payloadCogYInput != value) { _payloadCogYInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadCogZInput { get => _payloadCogZInput; set { if (_payloadCogZInput != value) { _payloadCogZInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadAInput { get => _payloadAInput; set { if (_payloadAInput != value) { _payloadAInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadBInput { get => _payloadBInput; set { if (_payloadBInput != value) { _payloadBInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadCInput { get => _payloadCInput; set { if (_payloadCInput != value) { _payloadCInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadJxInput { get => _payloadJxInput; set { if (_payloadJxInput != value) { _payloadJxInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadJyInput { get => _payloadJyInput; set { if (_payloadJyInput != value) { _payloadJyInput = value; OnPayloadFieldEdited(); } } }
    public string PayloadJzInput { get => _payloadJzInput; set { if (_payloadJzInput != value) { _payloadJzInput = value; OnPayloadFieldEdited(); } } }

    public bool OldcEnabled
    {
        get => _oldcEnabled;
        set { if (_oldcEnabled != value) { _oldcEnabled = value; OnPayloadFieldEdited(); } }
    }

    public string OldcOverloadReaction
    {
        get => _oldcOverloadReaction;
        set { if (!string.IsNullOrEmpty(value) && _oldcOverloadReaction != value) { _oldcOverloadReaction = value; OnPayloadFieldEdited(); } }
    }

    public string OldcUnderloadReaction
    {
        get => _oldcUnderloadReaction;
        set { if (!string.IsNullOrEmpty(value) && _oldcUnderloadReaction != value) { _oldcUnderloadReaction = value; OnPayloadFieldEdited(); } }
    }

    public string PayloadBadgeText => NeedsReadback ? "STICKY UNKNOWN"
        : IsSelectedToolReadOnly ? "READ-ONLY · NULLFRAME"
        : ValidationErrors.Count > 0 && _payloadEditing ? "VALIDATION BLOCKED"
        : _defaultDraftActive && _payloadEditing ? "DEFAULT DRAFT (UNSAVED)"
        : _payloadEditing ? "LOCAL DRAFT"
        : SelectedTool is { LoadKnown: true } t ? $"CONFIRMED · {t.Provenance} · r{ConfirmedLoad?.Version ?? 1}"
        : $"UNSET (—) · r{ConfirmedLoad?.Version ?? 1}";

    public string PayloadConfirmedLine => SelectedTool is { } t
        ? (t.ReadOnly
            ? $"Confirmed state: UNSET (locked) · rev r{ConfirmedLoad?.Version ?? 1} ({ShortHash(ConfirmedLoad?.Revision)})"
            : $"Confirmed state: load_known={(t.LoadKnown ? "true" : "false")} ({t.Provenance}) · rev r{ConfirmedLoad?.Version ?? 1} ({ShortHash(ConfirmedLoad?.Revision)})")
        : "Confirmed state: UNKNOWN";

    public string SelectedToolTcpSummary => SelectedTool?.TcpSummary ?? "TCP kept: —";

    public bool SelectedToolAdvisoryOverRated => SelectedTool?.AdvisoryOverRated == true ||
        (LoadLongTextValidation.TryParseFinite(_payloadMassInput, out var m) && m > (ConfirmedLoad?.RatedPayloadKg ?? 10.0));

    public string RatedPayloadAdvisoryCaption =>
        $"MA2010 rated: {(ConfirmedLoad?.RatedPayloadKg ?? 10.0):0.#} kg{(SelectedToolAdvisoryOverRated ? " (OVER · ADVISORY ONLY)" : "")}";

    public string OldcResultCaption => SelectedTool?.Oldc.LdcResult is { Length: > 0 } res
        ? $"{res} · No torque/load dynamics (STOP 2 unavailable · BUG#16)"
        : "#NONE · No torque/load dynamics (STOP 2 unavailable · BUG#16)";

    public string PayloadCapabilityNote => NeedsReadback
        ? "Sticky UNKNOWN: context drifted before newer SYNC readback. Confirmed load data preserved; press Readback then Discard."
        : IsSelectedToolReadOnly
            ? "Source Exception (PDF 151 · M08-G06): Source NULLFRAME forces Overload = STOP 2 & Underload = Warning. Target locks tool_default read-only without equating tool_default to hardware KUKA NULLFRAME (STOP 2 unavailable · BUG#16)."
            : ValidationErrors.Count > 0 && _payloadEditing
                ? "No silent clamping (M08-A1): " + string.Join("; ", ValidationErrors.Take(2).Select(e => $"{e.Field}: {e.Message}"))
                : _defaultDraftActive && _payloadEditing
                    ? "Default ≠ Save (0 IPC): Default loaded ROBOT_DEFAULT (UNVERIFIED) into unsaved local draft only. Press Save to commit atomically."
                    : "Capability Honesty (M08-G04): CONFIG_SIM persistence only (HmiLoad/load_data.yaml). Does not certify KUKA.Load suitability, run LoadDataDetermination (locked), or alter trajectory dynamics. ToolManager TCP/CoG/mesh untouched.";

    // --- Tab 2: Supplementary A1-A3 ---
    public string SelectedSuppAxis
    {
        get => _selectedSuppAxis;
        set => SelectSuppAxis(value);
    }

    public SupplementaryLoadItemSnapshot? SelectedSupplementary =>
        SupplementaryItems.FirstOrDefault(s => s.MountAxis == _selectedSuppAxis);

    public string SuppA1Caption => SupplementaryItems.FirstOrDefault(s => s.MountAxis == "A1")?.ButtonCaption ?? "A1 (UNSET —)";
    public string SuppA2Caption => SupplementaryItems.FirstOrDefault(s => s.MountAxis == "A2")?.ButtonCaption ?? "A2 (UNSET —)";
    public string SuppA3Caption => SupplementaryItems.FirstOrDefault(s => s.MountAxis == "A3")?.ButtonCaption ?? "A3 (UNSET —)";
    public bool IsSuppA1Selected => _selectedSuppAxis == "A1";
    public bool IsSuppA2Selected => _selectedSuppAxis == "A2";
    public bool IsSuppA3Selected => _selectedSuppAxis == "A3";

    public string SuppHeaderTitle => SelectedSupplementary is { } s
        ? $"{s.MountAxis} Load Parameters (rel. {s.ReferenceFrame})"
        : $"{_selectedSuppAxis} Load Parameters";

    public string SuppBadgeText => NeedsReadback ? "STICKY UNKNOWN"
        : ValidationErrors.Count > 0 && _suppEditing ? "VALIDATION BLOCKED"
        : _defaultDraftActive && _suppEditing ? $"{_selectedSuppAxis} · DEFAULT DRAFT (UNSAVED)"
        : _suppEditing ? $"{_selectedSuppAxis} · LOCAL DRAFT"
        : SelectedSupplementary is { LoadKnown: true } ? $"{_selectedSuppAxis} · CONFIRMED r{ConfirmedLoad?.Version ?? 1}"
        : $"{_selectedSuppAxis} · UNSET (—)";

    public bool CanEditSupplementary => !Pending && !NeedsReadback && WriteGuardReason() == "";
    public bool CanRestoreDefaultSupplementary => CanEditSupplementary;
    public bool CanSaveSupplementary => _suppEditing && !Pending && !NeedsReadback &&
                                        ValidationErrors.Count == 0 && WriteGuardReason() == "";

    public string SuppMassInput { get => _suppMassInput; set { if (_suppMassInput != value) { _suppMassInput = value; OnSuppFieldEdited(); } } }
    public string SuppCogXInput { get => _suppCogXInput; set { if (_suppCogXInput != value) { _suppCogXInput = value; OnSuppFieldEdited(); } } }
    public string SuppCogYInput { get => _suppCogYInput; set { if (_suppCogYInput != value) { _suppCogYInput = value; OnSuppFieldEdited(); } } }
    public string SuppCogZInput { get => _suppCogZInput; set { if (_suppCogZInput != value) { _suppCogZInput = value; OnSuppFieldEdited(); } } }
    public string SuppAInput { get => _suppAInput; set { if (_suppAInput != value) { _suppAInput = value; OnSuppFieldEdited(); } } }
    public string SuppBInput { get => _suppBInput; set { if (_suppBInput != value) { _suppBInput = value; OnSuppFieldEdited(); } } }
    public string SuppCInput { get => _suppCInput; set { if (_suppCInput != value) { _suppCInput = value; OnSuppFieldEdited(); } } }
    public string SuppJxInput { get => _suppJxInput; set { if (_suppJxInput != value) { _suppJxInput = value; OnSuppFieldEdited(); } } }
    public string SuppJyInput { get => _suppJyInput; set { if (_suppJyInput != value) { _suppJyInput = value; OnSuppFieldEdited(); } } }
    public string SuppJzInput { get => _suppJzInput; set { if (_suppJzInput != value) { _suppJzInput = value; OnSuppFieldEdited(); } } }

    // --- Tab 3: Long Texts Export / Import ---
    public string SelectedExportTargetId
    {
        get => _selectedExportTargetId;
        set { if (!string.IsNullOrEmpty(value) && _selectedExportTargetId != value) { _selectedExportTargetId = value; Notify(); } }
    }

    public string ExportFileName
    {
        get => _exportFileName;
        set { if (_exportFileName != value) { _exportFileName = value; Notify(); } }
    }

    public string SelectedExportLanguage
    {
        get => _selectedExportLanguage;
        set { if (!string.IsNullOrEmpty(value) && _selectedExportLanguage != value) { _selectedExportLanguage = value; RebuildCatalogPreviewRows(); Notify(); } }
    }

    public string SelectedExportFormat
    {
        get => _selectedExportFormat;
        set { if (!string.IsNullOrEmpty(value) && _selectedExportFormat != value) { _selectedExportFormat = value; Notify(); } }
    }

    public string DerivedExportFullFileName => LoadLongTextValidation.DeriveFullFileName(_exportFileName, _selectedExportLanguage, _selectedExportFormat);
    public string SelectedExportLangHeader => _selectedExportLanguage == "all" ? "de (Sample)" : $"{_selectedExportLanguage} (Selected)";
    public string ExportTargetWarning => Targets.FirstOrDefault(t => t.Id == _selectedExportTargetId) is { Available: false } opt
        ? opt.Reason
        : LoadLongTextValidation.ValidateFileName(_exportFileName);

    public bool CanExportLongTexts => !Pending && !NeedsReadback && WriteGuardReason() == "" &&
        Targets.FirstOrDefault(t => t.Id == _selectedExportTargetId)?.Available == true &&
        string.IsNullOrEmpty(LoadLongTextValidation.ValidateFileName(_exportFileName));

    public string SelectedImportSourceId
    {
        get => _selectedImportSourceId;
        set { if (!string.IsNullOrEmpty(value) && _selectedImportSourceId != value) { _selectedImportSourceId = value; InvalidateImportPreview(); Notify(); } }
    }

    public string ImportFileName
    {
        get => _importFileName;
        set { if (_importFileName != value) { _importFileName = value; InvalidateImportPreview(); Notify(); } }
    }

    public string SelectedImportLanguage
    {
        get => _selectedImportLanguage;
        set { if (!string.IsNullOrEmpty(value) && _selectedImportLanguage != value) { _selectedImportLanguage = value; InvalidateImportPreview(); Notify(); } }
    }

    public string SelectedImportFormat
    {
        get => _selectedImportFormat;
        set { if (!string.IsNullOrEmpty(value) && _selectedImportFormat != value) { _selectedImportFormat = value; InvalidateImportPreview(); Notify(); } }
    }

    public bool DeleteExisting
    {
        get => _deleteExisting;
        set { if (_deleteExisting != value) { _deleteExisting = value; InvalidateImportPreview(); Notify(); } }
    }

    public string DerivedImportFullFileName => LoadLongTextValidation.DeriveFullFileName(_importFileName, _selectedImportLanguage, _selectedImportFormat);
    public LongTextImportPreview? ImportPreview => _importPreview;

    public string ImportSourceWarning => Targets.FirstOrDefault(t => t.Id == _selectedImportSourceId) is { Available: false } opt
        ? opt.Reason
        : LoadLongTextValidation.ValidateFileName(_importFileName);

    public bool CanPreflightImport => !Pending && !_preflighting && !NeedsReadback &&
        _runtime.Fresh && _session.Quality == HmiSourceQuality.Valid &&
        Targets.FirstOrDefault(t => t.Id == _selectedImportSourceId)?.Available == true &&
        string.IsNullOrEmpty(LoadLongTextValidation.ValidateFileName(_importFileName));

    public bool CanCommitImport => !Pending && !_preflighting && !NeedsReadback && !_deleteConfirmOpen &&
        _importPreview != null && ConfirmedLongTexts != null &&
        _importPreview.CatalogRevision == ConfirmedLongTexts.Revision &&
        WriteGuardReason() == "";

    public string LongTextBadgeText => NeedsReadback ? "STICKY UNKNOWN"
        : _deleteConfirmOpen ? "DESTRUCTIVE REPLACE"
        : _longTextSubTab == LongTextSubTab.Import && _importPreview != null ? "PREFLIGHT PASS"
        : ConfirmedLongTexts is { } lt ? $"CATALOG r{lt.Version} · {lt.Catalog.Count}×{lt.Languages.Count}"
        : "UNKNOWN";

    public string ImportDiffBadge => _importPreview is { } p
        ? (p.DeleteExisting ? $"DEL {p.DeleteCount} · APPLY {p.IncomingCount}" : $"OVR {p.OverwriteCount} · ADD {p.AddCount} · KEEP {p.RetainCount}")
        : "PREFLIGHT REQUIRED";

    public string DeleteConfirmScopeText => _importPreview?.Language switch
    {
        "en" => "English (en) ONLY (de / vi preserved)",
        "de" => "Deutsch (de) ONLY (en / vi preserved)",
        "vi" => "Tiếng Việt (vi) ONLY (en / de preserved)",
        "all" => "ALL LANGUAGES (en / de / vi)",
        _ => _selectedImportLanguage
    };

    public string DeleteConfirmExistingText => _importPreview is { } p ? $"{p.ExistingScopeCount} entries" : "0 entries";
    public string DeleteConfirmIncomingText => _importPreview is { } p ? $"{p.IncomingCount} entries (schema & index PASS)" : "0 entries";
    public string DeleteConfirmNetText => _importPreview is { } p ? $"{p.NetRemoved} entries" : "0 entries";

    public bool CanReadback => NeedsReadback && !_reading;
    public bool CanDiscard => !Pending && (!NeedsReadback || _readbackReady);

    public string ValidationSummary => ValidationErrors.Count == 0
        ? "Validation: OK (finite M>=0, JX/JY/JZ>=0 · zero silent clamping · R11 I/O untouched)"
        : string.Join("; ", ValidationErrors.Select(e => $"{e.Field}: {e.Message}"));

    public string ActiveGuardNote => WriteGuardReason();
    public string SourceSummary => $"{_session.Quality} / {(_runtime.Fresh ? "VALID" : "UNKNOWN")} · {_session.State.SourceSession ?? "—"} · gen {_session.State.Generation}";

    public RelayCommand RestoreDefaultPayloadCommand { get; }
    public AsyncRelayCommand SavePayloadCommand { get; }
    public RelayCommand CancelDraftCommand { get; }
    public RelayCommand<string?> SelectSuppAxisCommand { get; }
    public RelayCommand RestoreDefaultSupplementaryCommand { get; }
    public AsyncRelayCommand SaveSupplementaryCommand { get; }
    public AsyncRelayCommand ExportLongTextsCommand { get; }
    public AsyncRelayCommand PreflightImportCommand { get; }
    public AsyncRelayCommand RequestImportCommitCommand { get; }
    public AsyncRelayCommand ConfirmDeleteAndCommitImportCommand { get; }
    public RelayCommand CancelDeleteConfirmCommand { get; }
    public AsyncRelayCommand ReadbackCommand { get; }
    public RelayCommand BackCommand { get; }
    public RelayCommand KeepCommand { get; }
    public AsyncRelayCommand DiscardCommand { get; }

    public event Action? LeaveRequested;

    public void OpenPage(string? selectionId = null)
    {
        if (_disposed) return;
        PresentationHidden = false;
        LeavePrompt = false;
        if (!IsEditing && !Pending && !NeedsReadback)
        {
            _variant = selectionId?.ToLowerInvariant() switch
            {
                "supplementary" => LoadLongTextVariant.Supplementary,
                "long-texts" or "longtexts" => LoadLongTextVariant.LongTexts,
                _ => LoadLongTextVariant.Payload
            };
        }
        Notify();
    }

    public bool RequestLeave()
    {
        if (_disposed) return true;
        if (Pending || NeedsReadback)
        {
            PresentationHidden = true;
            LeavePrompt = false;
            Notice = NeedsReadback
                ? "Load/Long-text transaction UNKNOWN; reopen from Start-up / Recent to Readback before Discard"
                : "Pending Load/Long-text transaction retained in background";
            Notify();
            return true;
        }
        if (IsEditing)
        {
            LeavePrompt = true;
            Notify();
            return false;
        }
        LeaveRequested?.Invoke();
        return true;
    }

    private void Keep() { LeavePrompt = false; Notify(); }

    private void CancelDraft()
    {
        if (Pending) return;
        if (NeedsReadback)
        {
            if (CanDiscard) _ = DiscardAsync();
            else { Notice = "Explicit Readback is required before Discard while UNKNOWN"; Notify(); }
            return;
        }
        if (_deleteConfirmOpen)
        {
            CancelDeleteConfirm();
            return;
        }
        if (IsEditing) { LeavePrompt = true; Notify(); }
    }

    private void CancelDeleteConfirm()
    {
        _deleteConfirmOpen = false;
        Notice = "Destructive replace cancelled; existing long-text labels preserved (0 mutations).";
        Notify();
    }

    private void SelectSuppAxis(string? axis)
    {
        if (axis is not ("A1" or "A2" or "A3") || axis == _selectedSuppAxis) return;
        if (_suppEditing || Pending || NeedsReadback)
        {
            Notice = "Save or Cancel the active Supplementary Load draft before switching A1/A2/A3";
            Notify();
            return;
        }
        _selectedSuppAxis = axis;
        SyncSuppInputsFromConfirmed();
        Notify();
    }

    private void RestoreDefaultPayload()
    {
        if (!CanRestoreDefaultPayload || ConfirmedLoad == null) return;
        BeginPayloadDraftIfNeeded();
        var def = ConfirmedLoad.RobotDefault;
        _syncingInputs = true;
        _payloadMassInput = def.MassKg.ToString("0.00", CultureInfo.InvariantCulture);
        _payloadCogXInput = def.CogXMm.ToString("0.00", CultureInfo.InvariantCulture);
        _payloadCogYInput = def.CogYMm.ToString("0.00", CultureInfo.InvariantCulture);
        _payloadCogZInput = def.CogZMm.ToString("0.00", CultureInfo.InvariantCulture);
        _payloadAInput = def.InertiaADeg.ToString("0.0", CultureInfo.InvariantCulture);
        _payloadBInput = def.InertiaBDeg.ToString("0.0", CultureInfo.InvariantCulture);
        _payloadCInput = def.InertiaCDeg.ToString("0.0", CultureInfo.InvariantCulture);
        _payloadJxInput = def.InertiaJxKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        _payloadJyInput = def.InertiaJyKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        _payloadJzInput = def.InertiaJzKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        _oldcEnabled = false;
        _oldcOverloadReaction = "#NONE";
        _oldcUnderloadReaction = "#NONE";
        _syncingInputs = false;
        _defaultDraftActive = true;
        _draftProvenance = "ROBOT_DEFAULT_SIM";
        ValidatePayloadDraft();
        Notice = "Default loaded MA2010 ROBOT_DEFAULT (UNVERIFIED) into LOCAL UNSAVED DRAFT (0 IPC). Press Save to commit.";
        Notify();
    }

    private void RestoreDefaultSupplementary()
    {
        if (!CanRestoreDefaultSupplementary || ConfirmedLoad == null) return;
        BeginSuppDraftIfNeeded();
        var def = ConfirmedLoad.SupplementaryDefault;
        _syncingInputs = true;
        _suppMassInput = def.MassKg.ToString("0.00", CultureInfo.InvariantCulture);
        _suppCogXInput = def.CogXMm.ToString("0.00", CultureInfo.InvariantCulture);
        _suppCogYInput = def.CogYMm.ToString("0.00", CultureInfo.InvariantCulture);
        _suppCogZInput = def.CogZMm.ToString("0.00", CultureInfo.InvariantCulture);
        _suppAInput = def.InertiaADeg.ToString("0.0", CultureInfo.InvariantCulture);
        _suppBInput = def.InertiaBDeg.ToString("0.0", CultureInfo.InvariantCulture);
        _suppCInput = def.InertiaCDeg.ToString("0.0", CultureInfo.InvariantCulture);
        _suppJxInput = def.InertiaJxKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        _suppJyInput = def.InertiaJyKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        _suppJzInput = def.InertiaJzKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        _syncingInputs = false;
        _defaultDraftActive = true;
        _draftProvenance = "ROBOT_DEFAULT_SIM";
        ValidateSuppDraft();
        Notice = $"Default loaded zero-mass template for {_selectedSuppAxis} into LOCAL UNSAVED DRAFT (0 IPC). Press Save to commit.";
        Notify();
    }

    private void BeginPayloadDraftIfNeeded()
    {
        if (_payloadEditing) return;
        _payloadEditing = true;
        _draftContext = _runtime.CaptureContext;
        _draftGeneration = _session.State.Generation;
        State = LoadEditState.Draft;
    }

    private void BeginSuppDraftIfNeeded()
    {
        if (_suppEditing) return;
        _suppEditing = true;
        _draftContext = _runtime.CaptureContext;
        _draftGeneration = _session.State.Generation;
        State = LoadEditState.Draft;
    }

    private void OnPayloadFieldEdited()
    {
        if (_syncingInputs || _disposed || !CanEditPayload) return;
        BeginPayloadDraftIfNeeded();
        _defaultDraftActive = false;
        _draftProvenance = "MANUAL_CONFIG";
        ValidatePayloadDraft();
        Notify();
    }

    private void OnSuppFieldEdited()
    {
        if (_syncingInputs || _disposed || !CanEditSupplementary) return;
        BeginSuppDraftIfNeeded();
        _defaultDraftActive = false;
        _draftProvenance = "MANUAL_CONFIG";
        ValidateSuppDraft();
        Notify();
    }

    private void ValidatePayloadDraft()
    {
        ValidationErrors = LoadLongTextValidation.ValidateLoadInputs(
            _payloadMassInput, _payloadCogXInput, _payloadCogYInput, _payloadCogZInput,
            _payloadAInput, _payloadBInput, _payloadCInput,
            _payloadJxInput, _payloadJyInput, _payloadJzInput, out _);
        if (!Pending && !NeedsReadback && _payloadEditing)
        {
            State = ValidationErrors.Count == 0 ? LoadEditState.Validated : LoadEditState.Draft;
        }
    }

    private void ValidateSuppDraft()
    {
        ValidationErrors = LoadLongTextValidation.ValidateLoadInputs(
            _suppMassInput, _suppCogXInput, _suppCogYInput, _suppCogZInput,
            _suppAInput, _suppBInput, _suppCInput,
            _suppJxInput, _suppJyInput, _suppJzInput, out _);
        if (!Pending && !NeedsReadback && _suppEditing)
        {
            State = ValidationErrors.Count == 0 ? LoadEditState.Validated : LoadEditState.Draft;
        }
    }

    private void InvalidateImportPreview()
    {
        _importPreview = null;
        _deleteConfirmOpen = false;
        ImportDiffRows.Clear();
    }

    private void SyncPayloadInputsFromConfirmed()
    {
        var tool = SelectedTool;
        _syncingInputs = true;
        if (tool is { LoadKnown: true, Params: { } p } && !tool.ReadOnly)
        {
            _payloadMassInput = p.MassKg.ToString("0.00", CultureInfo.InvariantCulture);
            _payloadCogXInput = p.CogXMm.ToString("0.00", CultureInfo.InvariantCulture);
            _payloadCogYInput = p.CogYMm.ToString("0.00", CultureInfo.InvariantCulture);
            _payloadCogZInput = p.CogZMm.ToString("0.00", CultureInfo.InvariantCulture);
            _payloadAInput = p.InertiaADeg.ToString("0.0", CultureInfo.InvariantCulture);
            _payloadBInput = p.InertiaBDeg.ToString("0.0", CultureInfo.InvariantCulture);
            _payloadCInput = p.InertiaCDeg.ToString("0.0", CultureInfo.InvariantCulture);
            _payloadJxInput = p.InertiaJxKgm2.ToString("0.000", CultureInfo.InvariantCulture);
            _payloadJyInput = p.InertiaJyKgm2.ToString("0.000", CultureInfo.InvariantCulture);
            _payloadJzInput = p.InertiaJzKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        }
        else
        {
            _payloadMassInput = "—";
            _payloadCogXInput = "—";
            _payloadCogYInput = "—";
            _payloadCogZInput = "—";
            _payloadAInput = "—";
            _payloadBInput = "—";
            _payloadCInput = "—";
            _payloadJxInput = "—";
            _payloadJyInput = "—";
            _payloadJzInput = "—";
        }
        _oldcEnabled = tool?.Oldc.Enabled ?? false;
        _oldcOverloadReaction = tool?.Oldc.OverloadReaction ?? "#NONE";
        _oldcUnderloadReaction = tool?.Oldc.UnderloadReaction ?? "#NONE";
        _syncingInputs = false;
    }

    private void SyncSuppInputsFromConfirmed()
    {
        var supp = SelectedSupplementary;
        _syncingInputs = true;
        if (supp is { LoadKnown: true, Params: { } p })
        {
            _suppMassInput = p.MassKg.ToString("0.00", CultureInfo.InvariantCulture);
            _suppCogXInput = p.CogXMm.ToString("0.00", CultureInfo.InvariantCulture);
            _suppCogYInput = p.CogYMm.ToString("0.00", CultureInfo.InvariantCulture);
            _suppCogZInput = p.CogZMm.ToString("0.00", CultureInfo.InvariantCulture);
            _suppAInput = p.InertiaADeg.ToString("0.0", CultureInfo.InvariantCulture);
            _suppBInput = p.InertiaBDeg.ToString("0.0", CultureInfo.InvariantCulture);
            _suppCInput = p.InertiaCDeg.ToString("0.0", CultureInfo.InvariantCulture);
            _suppJxInput = p.InertiaJxKgm2.ToString("0.000", CultureInfo.InvariantCulture);
            _suppJyInput = p.InertiaJyKgm2.ToString("0.000", CultureInfo.InvariantCulture);
            _suppJzInput = p.InertiaJzKgm2.ToString("0.000", CultureInfo.InvariantCulture);
        }
        else
        {
            _suppMassInput = "—";
            _suppCogXInput = "—";
            _suppCogYInput = "—";
            _suppCogZInput = "—";
            _suppAInput = "—";
            _suppBInput = "—";
            _suppCInput = "—";
            _suppJxInput = "—";
            _suppJyInput = "—";
            _suppJzInput = "—";
        }
        _syncingInputs = false;
    }

    private void RebuildCollectionsFromConfirmed()
    {
        if (ConfirmedLoad is { } ld)
        {
            if (!ld.Tools.SequenceEqual(ToolItems))
            {
                ToolItems.Clear();
                foreach (var t in ld.Tools) ToolItems.Add(t);
                if (!ToolItems.Any(t => t.ToolId == _selectedToolId))
                {
                    _selectedToolId = ToolItems.FirstOrDefault(t => !t.ReadOnly)?.ToolId
                                      ?? ToolItems.FirstOrDefault()?.ToolId ?? "";
                }
            }
            if (!ld.SupplementaryLoads.SequenceEqual(SupplementaryItems))
            {
                SupplementaryItems.Clear();
                foreach (var s in ld.SupplementaryLoads) SupplementaryItems.Add(s);
            }
        }
        if (ConfirmedLongTexts is { } lt)
        {
            if (!lt.Targets.SequenceEqual(Targets))
            {
                Targets.Clear();
                foreach (var tg in lt.Targets) Targets.Add(tg);
            }
            RebuildCatalogPreviewRows();
        }
    }

    private void RebuildCatalogPreviewRows()
    {
        if (ConfirmedLongTexts == null)
        {
            if (CatalogPreviewRows.Count > 0) CatalogPreviewRows.Clear();
            return;
        }
        var displayLang = _selectedExportLanguage == "all" ? "de" : _selectedExportLanguage;
        var incoming = ConfirmedLongTexts.Catalog
            .Select(row => new LongTextCatalogPreviewRow(
                row.Category, row.Index, row.En ?? "—", row.TextFor(displayLang), row.R11Owner))
            .ToArray();
        if (incoming.SequenceEqual(CatalogPreviewRows)) return;
        CatalogPreviewRows.Clear();
        foreach (var item in incoming) CatalogPreviewRows.Add(item);
    }

    private void ClearAllDrafts()
    {
        _payloadEditing = false;
        _suppEditing = false;
        _defaultDraftActive = false;
        _deleteConfirmOpen = false;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        State = LoadEditState.Draft;
        SyncPayloadInputsFromConfirmed();
        SyncSuppInputsFromConfirmed();
    }

    private string WriteGuardReason()
    {
        if (!_runtime.Fresh || _session.Quality != HmiSourceQuality.Valid || _runtime.Facts is not { } f)
            return "Fresh CORE_SIM snapshot required";
        if (ConfirmedLoad == null || !ConfirmedLoad.Initialized)
            return "Load data snapshot unavailable";
        if (!string.IsNullOrEmpty(ConfirmedLoad.Error))
            return ConfirmedLoad.Error;
        if (ConfirmedLongTexts == null || !ConfirmedLongTexts.Initialized)
            return "Long texts snapshot unavailable";
        if (!string.IsNullOrEmpty(ConfirmedLongTexts.Error))
            return ConfirmedLongTexts.Error;
        if (f.GetProperty("role").GetString() != "Expert")
            return "Operator is read-only; switch to Expert/T1";
        if (f.GetProperty("sim_mode").GetString() != "T1")
            return "Writes require T1 mode";
        if (f.GetProperty("loaded").ValueKind != JsonValueKind.Null)
            return "Deselect program before modifying load data or long texts";
        if (f.GetProperty("worker_active").GetBoolean() || f.GetProperty("jog_moving").GetBoolean() ||
            (f.TryGetProperty("virtual_enable", out var en) && en.ValueKind == JsonValueKind.True) ||
            (f.TryGetProperty("start_held", out var sh) && sh.ValueKind == JsonValueKind.True) ||
            f.GetProperty("execution_state").GetString() is not ("IDLE" or "STOPPED" or "COMPLETED" or "ERROR"))
            return "Stop motion/execution and release Enable";
        return "";
    }

    private static string ShortHash(string? hash) =>
        string.IsNullOrEmpty(hash) ? "—" : hash.Length > 10 ? hash[..10] : hash;

    private void Notify()
    {
        if (_disposed) return;
        OnPropertyChanged(string.Empty);
        RestoreDefaultPayloadCommand.NotifyCanExecuteChanged();
        SavePayloadCommand.NotifyCanExecuteChanged();
        CancelDraftCommand.NotifyCanExecuteChanged();
        SelectSuppAxisCommand.NotifyCanExecuteChanged();
        RestoreDefaultSupplementaryCommand.NotifyCanExecuteChanged();
        SaveSupplementaryCommand.NotifyCanExecuteChanged();
        ExportLongTextsCommand.NotifyCanExecuteChanged();
        PreflightImportCommand.NotifyCanExecuteChanged();
        RequestImportCommitCommand.NotifyCanExecuteChanged();
        ConfirmDeleteAndCommitImportCommand.NotifyCanExecuteChanged();
        CancelDeleteConfirmCommand.NotifyCanExecuteChanged();
        ReadbackCommand.NotifyCanExecuteChanged();
        DiscardCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _session.Changed -= Refresh;
        _runtime.Changed -= Refresh;
        _session.State.Changed -= Refresh;
    }
}
