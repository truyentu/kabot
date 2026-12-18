using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.SystemConfig;

/// <summary>
/// Single retained CORE_SIM / CONFIG_SIM owner for E05E-SYSTEM-R01 covering M09:
/// Tab 1: Variable Overview Configuration (Fig. 6-7) + Read-Only Live Monitor
/// Tab 2: Target HP IPC + Intel i350 Network Topology & Red-Frame Validation (Figs. 6-1..6-4)
/// Tab 3: Safety Configuration (Fig. 6-5) & I/O Driver Reconfigure Capability Honesty
/// Tab 4: $ECO_LEVEL (§6.10) & R12 / G10 Password / Auth Boundary
/// </summary>
public sealed partial class SystemConfigViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;

    private VariableOverviewSnapshot? _observedVariables;
    private NetworkConfigSnapshot? _observedNetwork;
    private SystemHonestySnapshot? _observedHonesty;

    private SystemConfigVariant _variant = SystemConfigVariant.Variables;
    private VariableSubMode _varSubMode = VariableSubMode.Configuration;
    private string? _draftContext;
    private long _draftGeneration;
    private bool _disposed, _varEditing, _netEditing, _readbackReady, _refreshing, _reading, _syncingInputs, _refreshingMonitor, _leaveAfterDiscard;
    private int _nextGeneratedId = 1;

    // Variable Overview working copy
    private readonly List<MutableVariableGroup> _workingGroups = [];
    private int _selectedGroupIndex;
    private int _selectedConfigRowIndex;
    private string _editRowNameInput = "";
    private string _editRowPathInput = "";
    private bool _editRowAutoRefresh = true;
    private string _editGroupNameInput = "";
    private string _editColWidthMmInput = "100";
    private string _editRowHeightMmInput = "40";
    private string _editEditableRole = "Expert";
    private string _editVisibleRole = "Operator";

    // Network working copy
    private string _netAddressType = "FIXED";
    private string _ip0 = "192", _ip1 = "168", _ip2 = "50", _ip3 = "10";
    private string _mask0 = "255", _mask1 = "255", _mask2 = "255", _mask3 = "0";
    private string _gw0 = "192", _gw1 = "168", _gw2 = "50", _gw3 = "1";
    private string _dns0 = "0", _dns1 = "0", _dns2 = "0", _dns3 = "0";
    private bool _showReservedSubnets;
    private IReadOnlyList<string> _collidingRoles = [];

    public SystemConfigViewModel(HmiSessionContext session, HmiTransactionCoordinator? coordinator = null, Func<long>? clock = null)
    {
        _session = session;
        _runtime = session.Runtime;
        _coordinator = coordinator ?? new(clock);

        SwitchToMonitorCommand = new(SwitchToMonitor, () => !_varEditing && !Pending && !NeedsReadback);
        SwitchToConfigCommand = new(SwitchToConfig, () => !Pending && !NeedsReadback);
        InsertRowBelowCommand = new(InsertRowBelow, () => CanModifyVariableStructure && CurrentWorkingGroup is { Rows.Count: < 25 });
        InsertGroupAfterCommand = new(InsertGroupAfter, () => CanModifyVariableStructure && _workingGroups.Count < 10);
        DeleteSelectedRowCommand = new(DeleteSelectedRow, () => CanModifyVariableStructure && CurrentWorkingGroup is { Rows.Count: > 0 });
        DeleteCurrentGroupCommand = new(DeleteCurrentGroup, () => CanModifyVariableStructure && _workingGroups.Count > 1);
        PrevGroupCommand = new(PrevGroup, () => VarGroups.Count > 1 && !Pending && !NeedsReadback);
        NextGroupCommand = new(NextGroup, () => VarGroups.Count > 1 && !Pending && !NeedsReadback);
        SelectGroupCommand = new(SelectGroupByIndex, _ => !Pending && !NeedsReadback);
        RefreshMonitorNowCommand = new(RefreshMonitorNowAsync, () => !_refreshingMonitor && !Pending && !NeedsReadback && _runtime.Fresh);
        SaveVariablesCommand = new(SaveVariablesAsync, () => CanSaveVariables);
        SaveNetworkCommand = new(SaveNetworkAsync, () => CanSaveNetwork);
        ToggleSubnetsCommand = new(() => { ShowReservedSubnets = !ShowReservedSubnets; });
        OpenR11DiagnosticsCommand = new(() => { if (RequestLeaveIfCleanForHandoff()) NavigationRequested?.Invoke("UI08-DIAGNOSTICS-R11"); });
        OpenUsersGroupCommand = new(() => { if (RequestLeaveIfCleanForHandoff()) NavigationRequested?.Invoke("UI08-USERS-R12"); });
        CancelDraftCommand = new(CancelDraft, () => CanCancelDraft);
        ReadbackCommand = new(ReadbackAsync, () => CanReadback);
        BackCommand = new(() => RequestLeave());
        KeepCommand = new(Keep);
        DiscardCommand = new(DiscardAsync, () => CanDiscard);

        _session.Changed += Refresh;
        _runtime.Changed += Refresh;
        _session.State.Changed += Refresh;
        Refresh();
    }

    public IReadOnlyList<SystemConfigVariant> Variants { get; } = Enum.GetValues<SystemConfigVariant>();

    public IReadOnlyList<SystemChoiceOption> RoleOptions { get; } =
    [
        new("Operator", "Operator"),
        new("Expert", "Expert")
    ];

    public IReadOnlyList<SystemChoiceOption> RefreshModeOptions { get; } =
    [
        new("AUTO", "AUTO (Poll 1 Hz)"),
        new("MAN", "MAN (Manual)")
    ];

    public IReadOnlyList<SystemChoiceOption> AddressTypeOptions { get; } =
    [
        new("FIXED", "Fixed IP address (no Real-time IP)"),
        new("DHCP", "Dynamic IP address (DHCP)")
    ];

    public ObservableCollection<VariableGroupItem> VarGroups { get; } = [];
    public ObservableCollection<VariableRowItem> VarConfigRows { get; } = [];
    public ObservableCollection<VariableMonitorRowItem> VarMonitorRows { get; } = [];
    public ObservableCollection<NetworkNicRowItem> NetworkNics { get; } = [];
    public ObservableCollection<ReservedSubnetRowItem> ReservedSubnets { get; } = [];
    public ObservableCollection<SafetyReferenceParamRow> SafetyReferenceRows { get; } = [];
    public ObservableCollection<EcoApplicabilityRow> EcoMatrixRows { get; } = [];

    public SystemConfigVariant SelectedVariant
    {
        get => _variant;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _variant == value) return;
            if ((IsEditing || Pending || NeedsReadback) && value != _variant)
            {
                Notice = "Save or Cancel the active unsaved draft before switching tabs";
                Notify();
                return;
            }
            _variant = value;
            Notify();
        }
    }

    public VariableSubMode SelectedVarSubMode
    {
        get => _varSubMode;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _varSubMode == value) return;
            if (value == VariableSubMode.Monitor && _varEditing)
            {
                Notice = "Save or Cancel the active Variable Overview draft before entering Monitor mode";
                Notify();
                return;
            }
            _varSubMode = value;
            RebuildVariableCollections();
            Notify();
        }
    }

    public bool IsVarConfigSubMode => _varSubMode == VariableSubMode.Configuration;
    public bool IsVarMonitorSubMode => _varSubMode == VariableSubMode.Monitor;

    public VariableOverviewSnapshot? ConfirmedVariables { get; private set; }
    public NetworkConfigSnapshot? ConfirmedNetwork { get; private set; }
    public SystemHonestySnapshot? ConfirmedHonesty { get; private set; }
    public SystemEditState State { get; private set; } = SystemEditState.Draft;

    public bool IsVarEditing => _varEditing;
    public bool IsNetEditing => _netEditing;
    public bool IsEditing => _varEditing || _netEditing;
    public bool IsPending => Pending || _refreshingMonitor;
    public bool BlocksStart => IsEditing || IsPending || NeedsReadback;
    public bool NeedsReadback { get; private set; }
    public bool LeavePrompt { get; private set; }
    public bool PresentationHidden { get; private set; }

    public string ProvenanceBanner => "CONFIG_SIM vars/net | SAFETY UNKNOWN | NIC APPLY / RECONF / $ECO_LEVEL LOCKED | R11 untouched";
    public string Notice { get; private set; } = "CONFIG_SIM vars/net | SAFETY UNKNOWN | NIC APPLY / RECONF / $ECO_LEVEL LOCKED | R11 untouched";
    public IReadOnlyList<SystemValidationError> ValidationErrors { get; private set; } = [];
    public IReadOnlyList<string> CollidingRoles => _collidingRoles;

    public string Title => SelectedVariant switch
    {
        SystemConfigVariant.Variables => _varSubMode == VariableSubMode.Monitor
            ? "Variable Overview — Monitor · Display ▸ Variable"
            : "Variable Overview — Configuration · Display ▸ Variable",
        SystemConfigVariant.Network => "Network Configuration · Start-up ▸ Network configuration",
        SystemConfigVariant.Safety => "Safety Configuration & I/O Reconfigure · Configuration",
        _ => "ECO Mode & Auth Boundary · Configuration ▸ Miscellaneous"
    };

    // --- Tab 1: Variable Overview Configuration & Read-Only Monitor ---
    private MutableVariableGroup? CurrentWorkingGroup =>
        _selectedGroupIndex >= 0 && _selectedGroupIndex < _workingGroups.Count
            ? _workingGroups[_selectedGroupIndex]
            : null;

    private MutableVariableRow? CurrentWorkingRow =>
        CurrentWorkingGroup is { } g && _selectedConfigRowIndex >= 0 && _selectedConfigRowIndex < g.Rows.Count
            ? g.Rows[_selectedConfigRowIndex]
            : null;

    public bool CanModifyVariableStructure => !Pending && !NeedsReadback && WriteGuardReason(forVariables: true) == "";
    public bool CanEditSelectedRow => CanModifyVariableStructure && CurrentWorkingRow != null;
    public bool CanSaveVariables => _varEditing && !Pending && !NeedsReadback &&
                                    ValidationErrors.Count == 0 && WriteGuardReason(forVariables: true) == "";

    public int SelectedGroupIndex
    {
        get => _selectedGroupIndex;
        set
        {
            if (value < 0 || value >= _workingGroups.Count || value == _selectedGroupIndex) return;
            _selectedGroupIndex = value;
            _selectedConfigRowIndex = _workingGroups[_selectedGroupIndex].Rows.Count > 0 ? 0 : -1;
            RebuildVariableCollections();
            SyncVarEditorInputsFromWorking();
            Notify();
        }
    }

    public int SelectedConfigRowIndex
    {
        get => _selectedConfigRowIndex;
        set
        {
            if (value == _selectedConfigRowIndex) return;
            var max = CurrentWorkingGroup?.Rows.Count ?? 0;
            if (value < -1 || value >= max) return;
            _selectedConfigRowIndex = value;
            SyncVarRowEditorFromWorking();
            Notify();
        }
    }

    public string EditRowNameInput
    {
        get => _editRowNameInput;
        set { if (_editRowNameInput != value) { _editRowNameInput = value; OnVarRowEdited(); } }
    }

    public string EditRowPathInput
    {
        get => _editRowPathInput;
        set { if (_editRowPathInput != value) { _editRowPathInput = value; OnVarRowEdited(); } }
    }

    public bool EditRowAutoRefresh
    {
        get => _editRowAutoRefresh;
        set { if (_editRowAutoRefresh != value) { _editRowAutoRefresh = value; OnVarRowEdited(); } }
    }

    public string EditRowRefreshCode
    {
        get => _editRowAutoRefresh ? "AUTO" : "MAN";
        set
        {
            bool next = value == "AUTO";
            if (_editRowAutoRefresh != next) { _editRowAutoRefresh = next; OnVarRowEdited(); }
        }
    }

    public string EditGroupNameInput
    {
        get => _editGroupNameInput;
        set { if (_editGroupNameInput != value) { _editGroupNameInput = value; OnVarGroupEdited(); } }
    }

    public string EditColWidthMmInput
    {
        get => _editColWidthMmInput;
        set { if (_editColWidthMmInput != value) { _editColWidthMmInput = value; OnVarGroupEdited(); } }
    }

    public string EditRowHeightMmInput
    {
        get => _editRowHeightMmInput;
        set { if (_editRowHeightMmInput != value) { _editRowHeightMmInput = value; OnVarGroupEdited(); } }
    }

    public string EditEditableRole
    {
        get => _editEditableRole;
        set { if (!string.IsNullOrEmpty(value) && _editEditableRole != value) { _editEditableRole = value; OnVarGroupEdited(); } }
    }

    public string EditVisibleRole
    {
        get => _editVisibleRole;
        set { if (!string.IsNullOrEmpty(value) && _editVisibleRole != value) { _editVisibleRole = value; OnVarGroupEdited(); } }
    }

    public string VarConfigBadgeText => NeedsReadback ? "STICKY UNKNOWN"
        : ValidationErrors.Count > 0 && _varEditing ? "VALIDATION BLOCKED"
        : _varEditing ? $"DRAFT · {_workingGroups.Count}/10 GRPS"
        : $"CONFIRMED r{ConfirmedVariables?.Version ?? 1} · {_workingGroups.Count}/10 GRPS";

    public string RowPathStatusBadge => CurrentWorkingRow == null ? "NO ROW"
        : string.IsNullOrEmpty(SystemConfigValidation.ValidateVariablePath(_editRowPathInput)) ? "PATH GRAMMAR OK" : "INVALID PATH";

    public string CurrentGroupHeaderBadge => CurrentWorkingGroup is { } g ? $"Group: {g.Name}" : "Group: —";

    public string MonitorBadgeText => !_runtime.Fresh ? "STALE / UNKNOWN" : "POLL 1 Hz · FRESH";

    public string MonitorGroupAccessCaption => CurrentWorkingGroup is { } g
        ? $"Visible: {g.VisibleRole} · Write: LOCKED"
        : "Visible: Operator · Write: LOCKED";

    public string MonitorProgramCaption => ConfirmedVariables is { } cv
        ? $"{(string.IsNullOrEmpty(cv.LoadedProgramId) ? (string.IsNullOrEmpty(cv.ExecutorProgramName) ? "NONE" : cv.ExecutorProgramName) : cv.LoadedProgramId)} · {cv.ExecutionState} · rev r{cv.Version} ({ShortHash(cv.Revision)})"
        : "NONE · IDLE";

    // --- Tab 2: Network Configuration ---
    public bool CanEditNetwork => !Pending && !NeedsReadback && WriteGuardReason(forVariables: false) == "";
    public bool IsFixedIpMode => _netAddressType == "FIXED";
    public bool IsDhcpMode => _netAddressType == "DHCP";
    public bool CanEditFixedIpFields => CanEditNetwork && IsFixedIpMode;
    public bool CanSaveNetwork => _netEditing && !Pending && !NeedsReadback &&
                                  ValidationErrors.Count == 0 && WriteGuardReason(forVariables: false) == "";

    public bool ShowReservedSubnets
    {
        get => _showReservedSubnets || (_netEditing && (HasMaskError || _collidingRoles.Count > 0));
        set { if (_showReservedSubnets != value) { _showReservedSubnets = value; Notify(); } }
    }

    public string NetAddressType
    {
        get => _netAddressType;
        set { if (!string.IsNullOrEmpty(value) && _netAddressType != value) { _netAddressType = value; OnNetFieldEdited(); } }
    }

    public string Ip0Input { get => _ip0; set { if (_ip0 != value) { _ip0 = value; OnNetFieldEdited(); } } }
    public string Ip1Input { get => _ip1; set { if (_ip1 != value) { _ip1 = value; OnNetFieldEdited(); } } }
    public string Ip2Input { get => _ip2; set { if (_ip2 != value) { _ip2 = value; OnNetFieldEdited(); } } }
    public string Ip3Input { get => _ip3; set { if (_ip3 != value) { _ip3 = value; OnNetFieldEdited(); } } }

    public string Mask0Input { get => _mask0; set { if (_mask0 != value) { _mask0 = value; OnNetFieldEdited(); } } }
    public string Mask1Input { get => _mask1; set { if (_mask1 != value) { _mask1 = value; OnNetFieldEdited(); } } }
    public string Mask2Input { get => _mask2; set { if (_mask2 != value) { _mask2 = value; OnNetFieldEdited(); } } }
    public string Mask3Input { get => _mask3; set { if (_mask3 != value) { _mask3 = value; OnNetFieldEdited(); } } }

    public string Gw0Input { get => _gw0; set { if (_gw0 != value) { _gw0 = value; OnNetFieldEdited(); } } }
    public string Gw1Input { get => _gw1; set { if (_gw1 != value) { _gw1 = value; OnNetFieldEdited(); } } }
    public string Gw2Input { get => _gw2; set { if (_gw2 != value) { _gw2 = value; OnNetFieldEdited(); } } }
    public string Gw3Input { get => _gw3; set { if (_gw3 != value) { _gw3 = value; OnNetFieldEdited(); } } }

    public string Dns0Input { get => _dns0; set { if (_dns0 != value) { _dns0 = value; OnNetFieldEdited(); } } }
    public string Dns1Input { get => _dns1; set { if (_dns1 != value) { _dns1 = value; OnNetFieldEdited(); } } }
    public string Dns2Input { get => _dns2; set { if (_dns2 != value) { _dns2 = value; OnNetFieldEdited(); } } }
    public string Dns3Input { get => _dns3; set { if (_dns3 != value) { _dns3 = value; OnNetFieldEdited(); } } }

    public bool HasIpError => _netEditing && ValidationErrors.Any(e => e.Field == "ip");
    public bool HasMaskError => _netEditing && ValidationErrors.Any(e => e.Field == "subnet_mask");
    public bool HasGatewayError => _netEditing && ValidationErrors.Any(e => e.Field == "gateway");
    public bool HasDnsError => _netEditing && ValidationErrors.Any(e => e.Field == "dns");
    public bool HasNetValidationError => _netEditing && ValidationErrors.Count > 0;

    public string NetworkBadgeText => NeedsReadback ? "STICKY UNKNOWN"
        : HasNetValidationError ? "RED-FRAME BLOCKED"
        : _netEditing ? "LOCAL DRAFT"
        : $"SAVED · r{ConfirmedNetwork?.Version ?? 1}";

    public string ActiveTransportSummary => ConfirmedNetwork is { } nc
        ? $"Loopback SIM {nc.ActiveTransport.BindAddress}:{nc.ActiveTransport.RepPort}/{nc.ActiveTransport.PubPort} (Windows host NIC untouched)"
        : "Loopback SIM 127.0.0.1 (Windows host NIC untouched)";

    public string SavedConfigSummary => ConfirmedNetwork is { } nc
        ? $"rev r{nc.Version} ({(nc.ServiceHmi.AddressType == "DHCP" ? $"DHCP + DNS {nc.ServiceHmi.Dns}" : $"{nc.ServiceHmi.Ip} / {nc.ServiceHmi.SubnetMask}")}) · pending Linux IPC reboot/apply"
        : "UNKNOWN";

    public string DraftStateSummary => NeedsReadback ? "Frozen under STICKY UNKNOWN (Readback required before Discard)"
        : _netEditing ? (HasNetValidationError ? "Unsaved draft · BLOCKED by red-frame validation" : "Unsaved local draft (press Save to write network_config.yaml)")
        : $"Clean (matches saved rev r{ConfirmedNetwork?.Version ?? 1} · {ShortHash(ConfirmedNetwork?.Revision)})";

    public string NetworkNoteText => NeedsReadback
        ? "STICKY UNKNOWN: Network/Variable commit outcome unconfirmed due to session/context drift. Press Readback before Discard unlocks (0 replay)."
        : HasNetValidationError
            ? string.Join(" | ", ValidationErrors.Take(2).Select(e => e.Message))
            : IsDhcpMode
                ? "KSS 8.3 §6.1.1 Step 3: IP/Mask/Gateway deactivated under DHCP; DNS optional (0.0.0.0 ignored). Active loopback SIM unchanged."
                : "M09-A1 / M09-A2: 0.0.0.0 is admissible & ignored for Gateway/DNS (PDF 157). EtherCAT & Scanner ports are locked against HMI rebind.";

    // --- Tab 3 & Tab 4: Safety/I/O & ECO/Auth Honesty ---
    public string SafetyChecksumCaption => ConfirmedHonesty is { } h && !string.IsNullOrEmpty(h.ChecksumSourceDiscrepancy)
        ? $"{h.ChecksumStatus} (≠ source SHA / ≠ backup · src: {h.ChecksumSourceDiscrepancy})"
        : "UNKNOWN (≠ source SHA / ≠ backup · src: SGTLCRC.XML vs SCTLCRC.XML)";

    public string AuthContextSummary => _runtime.Fresh && _runtime.Facts is { } f
        ? $"{f.GetProperty("role").GetString()} / {f.GetProperty("sim_mode").GetString()} (HMI_SIM CONTEXT test switch — NOT crypto auth)"
        : "UNKNOWN (HMI_SIM CONTEXT test switch — NOT crypto auth)";

    public bool CanCancelDraft => (IsEditing || NeedsReadback) && !Pending;
    public bool CanReadback => NeedsReadback && !_reading;
    public bool CanDiscard => !Pending && (!NeedsReadback || _readbackReady);

    public string ValidationSummary => ValidationErrors.Count == 0
        ? "Validation: OK (zero silent clamping · OS NIC & R11 SIM-map-r1 untouched)"
        : string.Join("; ", ValidationErrors.Take(2).Select(e => $"{e.Field}: {e.Message}"));

    public RelayCommand SwitchToMonitorCommand { get; }
    public RelayCommand SwitchToConfigCommand { get; }
    public RelayCommand InsertRowBelowCommand { get; }
    public RelayCommand InsertGroupAfterCommand { get; }
    public RelayCommand DeleteSelectedRowCommand { get; }
    public RelayCommand DeleteCurrentGroupCommand { get; }
    public RelayCommand PrevGroupCommand { get; }
    public RelayCommand NextGroupCommand { get; }
    public RelayCommand<int> SelectGroupCommand { get; }
    public AsyncRelayCommand RefreshMonitorNowCommand { get; }
    public AsyncRelayCommand SaveVariablesCommand { get; }
    public AsyncRelayCommand SaveNetworkCommand { get; }
    public RelayCommand ToggleSubnetsCommand { get; }
    public RelayCommand OpenR11DiagnosticsCommand { get; }
    public RelayCommand OpenUsersGroupCommand { get; }
    public RelayCommand CancelDraftCommand { get; }
    public AsyncRelayCommand ReadbackCommand { get; }
    public RelayCommand BackCommand { get; }
    public RelayCommand KeepCommand { get; }
    public AsyncRelayCommand DiscardCommand { get; }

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
                "network" => SystemConfigVariant.Network,
                "safety" => SystemConfigVariant.Safety,
                "eco-auth" or "ecoauth" => SystemConfigVariant.EcoAuth,
                _ => SystemConfigVariant.Variables
            };
        }
        Notify();
    }

    private bool RequestLeaveIfCleanForHandoff()
    {
        if (Pending || NeedsReadback || IsEditing)
        {
            Notice = "Save, Cancel, or Readback active draft/transaction before leaving";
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
            PresentationHidden = true;
            LeavePrompt = false;
            Notice = NeedsReadback
                ? "System config transaction UNKNOWN; reopen from Recent / Menu to Readback before Discard"
                : "Pending System config transaction retained in background";
            Notify();
            return true;
        }
        if (IsEditing)
        {
            _leaveAfterDiscard = true;
            LeavePrompt = true;
            Notify();
            return false;
        }
        LeaveRequested?.Invoke();
        return true;
    }

    private void Keep() { _leaveAfterDiscard = false; LeavePrompt = false; Notify(); }

    private void CancelDraft()
    {
        if (Pending) return;
        if (NeedsReadback)
        {
            if (CanDiscard) _ = DiscardAsync();
            else { Notice = "Explicit Readback is required before Discard while UNKNOWN"; Notify(); }
            return;
        }
        if (IsEditing) { _leaveAfterDiscard = false; LeavePrompt = true; Notify(); }
    }

    private void SwitchToMonitor()
    {
        SelectedVarSubMode = VariableSubMode.Monitor;
        if (_varSubMode == VariableSubMode.Monitor)
        {
            Notice = "Monitor mode active (Read-Only CORE_SIM · POLL 1 Hz · 0 write commands).";
            Notify();
        }
    }

    private void SwitchToConfig()
    {
        SelectedVarSubMode = VariableSubMode.Configuration;
        Notice = "Variable Overview Configuration mode (KSS 8.3 Fig. 6-7 · max 10×25).";
        Notify();
    }

    private void PrevGroup()
    {
        if (_workingGroups.Count <= 1) return;
        SelectedGroupIndex = (_selectedGroupIndex - 1 + _workingGroups.Count) % _workingGroups.Count;
    }

    private void NextGroup()
    {
        if (_workingGroups.Count <= 1) return;
        SelectedGroupIndex = (_selectedGroupIndex + 1) % _workingGroups.Count;
    }

    private void SelectGroupByIndex(int index)
    {
        if (index >= 0 && index < _workingGroups.Count) SelectedGroupIndex = index;
    }

    private void BeginVarDraftIfNeeded()
    {
        if (_varEditing) return;
        _varEditing = true;
        _draftContext = _runtime.CaptureContext;
        _draftGeneration = _session.State.Generation;
        State = SystemEditState.Draft;
    }

    private void BeginNetDraftIfNeeded()
    {
        if (_netEditing) return;
        _netEditing = true;
        _draftContext = _runtime.CaptureContext;
        _draftGeneration = _session.State.Generation;
        State = SystemEditState.Draft;
    }

    private void InsertRowBelow()
    {
        if (!CanModifyVariableStructure || CurrentWorkingGroup is not { } g || g.Rows.Count >= 25) return;
        BeginVarDraftIfNeeded();
        var insertAt = (_selectedConfigRowIndex >= 0 && _selectedConfigRowIndex < g.Rows.Count)
            ? _selectedConfigRowIndex + 1
            : g.Rows.Count;
        var id = $"row_new_{_nextGeneratedId++}";
        g.Rows.Insert(insertAt, new MutableVariableRow
        {
            Id = id,
            Name = $"Var {insertAt + 1}",
            Path = "$OV_PRO",
            AutoRefresh = true
        });
        _selectedConfigRowIndex = insertAt;
        RebuildVariableCollections();
        SyncVarRowEditorFromWorking();
        ValidateVarDraft();
        Notice = $"Inserted configuration row #{insertAt + 1} in '{g.Name}' (local draft · 0 IPC).";
        Notify();
    }

    private void InsertGroupAfter()
    {
        if (!CanModifyVariableStructure || _workingGroups.Count >= 10) return;
        BeginVarDraftIfNeeded();
        var insertAt = (_selectedGroupIndex >= 0 && _selectedGroupIndex < _workingGroups.Count)
            ? _selectedGroupIndex + 1
            : _workingGroups.Count;
        var n = _nextGeneratedId++;
        var name = $"Group{insertAt + 1}";
        while (_workingGroups.Any(x => string.Equals(x.Name, name, StringComparison.OrdinalIgnoreCase)))
            name = $"Group{++n}";

        _workingGroups.Insert(insertAt, new MutableVariableGroup
        {
            Id = $"grp_new_{n}",
            Name = name,
            VisibleRole = "Operator",
            EditableRole = "Expert",
            ColWidthMmText = "100",
            RowHeightMmText = "40"
        });
        _selectedGroupIndex = insertAt;
        _selectedConfigRowIndex = -1;
        RebuildVariableCollections();
        SyncVarEditorInputsFromWorking();
        ValidateVarDraft();
        Notice = $"Inserted group '{name}' ({_workingGroups.Count}/10 · local draft).";
        Notify();
    }

    private void DeleteSelectedRow()
    {
        if (!CanModifyVariableStructure || CurrentWorkingGroup is not { } g || g.Rows.Count == 0) return;
        if (_selectedConfigRowIndex < 0 || _selectedConfigRowIndex >= g.Rows.Count)
            _selectedConfigRowIndex = g.Rows.Count - 1;
        BeginVarDraftIfNeeded();
        var removed = g.Rows[_selectedConfigRowIndex];
        g.Rows.RemoveAt(_selectedConfigRowIndex);
        if (_selectedConfigRowIndex >= g.Rows.Count)
            _selectedConfigRowIndex = g.Rows.Count - 1;
        RebuildVariableCollections();
        SyncVarRowEditorFromWorking();
        ValidateVarDraft();
        Notice = $"Deleted monitor config row '{removed.Name}' (config only · 0 runtime variable mutation).";
        Notify();
    }

    private void DeleteCurrentGroup()
    {
        if (!CanModifyVariableStructure || _workingGroups.Count <= 1 || CurrentWorkingGroup is not { } g) return;
        BeginVarDraftIfNeeded();
        var removedName = g.Name;
        _workingGroups.RemoveAt(_selectedGroupIndex);
        if (_selectedGroupIndex >= _workingGroups.Count)
            _selectedGroupIndex = _workingGroups.Count - 1;
        _selectedConfigRowIndex = _workingGroups[_selectedGroupIndex].Rows.Count > 0 ? 0 : -1;
        RebuildVariableCollections();
        SyncVarEditorInputsFromWorking();
        ValidateVarDraft();
        Notice = $"Deleted group '{removedName}' (config only · 0 runtime variable mutation).";
        Notify();
    }

    private void OnVarRowEdited()
    {
        if (_syncingInputs || _disposed || !CanModifyVariableStructure || CurrentWorkingRow is not { } r) return;
        BeginVarDraftIfNeeded();
        r.Name = _editRowNameInput;
        r.Path = _editRowPathInput;
        r.AutoRefresh = _editRowAutoRefresh;
        RebuildVariableCollections();
        ValidateVarDraft();
        Notify();
    }

    private void OnVarGroupEdited()
    {
        if (_syncingInputs || _disposed || !CanModifyVariableStructure || CurrentWorkingGroup is not { } g) return;
        BeginVarDraftIfNeeded();
        g.Name = _editGroupNameInput;
        g.ColWidthMmText = _editColWidthMmInput;
        g.RowHeightMmText = _editRowHeightMmInput;
        g.EditableRole = _editEditableRole;
        g.VisibleRole = _editVisibleRole;
        RebuildVariableCollections();
        ValidateVarDraft();
        Notify();
    }

    private void OnNetFieldEdited()
    {
        if (_syncingInputs || _disposed || !CanEditNetwork) return;
        BeginNetDraftIfNeeded();
        ValidateNetDraft();
        RebuildReservedSubnetRows();
        Notify();
    }

    private void ValidateVarDraft()
    {
        ValidationErrors = SystemConfigValidation.ValidateVariableGroups(_workingGroups);
        if (!Pending && !NeedsReadback && _varEditing)
        {
            State = ValidationErrors.Count == 0 ? SystemEditState.Validated : SystemEditState.Draft;
        }
    }

    private void ValidateNetDraft()
    {
        ValidationErrors = SystemConfigValidation.ValidateNetworkDraft(
            "nic_hmi",
            _netAddressType,
            [_ip0, _ip1, _ip2, _ip3],
            [_mask0, _mask1, _mask2, _mask3],
            [_gw0, _gw1, _gw2, _gw3],
            [_dns0, _dns1, _dns2, _dns3],
            out _,
            out _collidingRoles);
        if (!Pending && !NeedsReadback && _netEditing)
        {
            State = ValidationErrors.Count == 0 ? SystemEditState.Validated : SystemEditState.Draft;
        }
    }

    private void SyncWorkingGroupsFromConfirmed()
    {
        _workingGroups.Clear();
        if (ConfirmedVariables is { } cv)
        {
            foreach (var g in cv.Groups)
            {
                var mg = new MutableVariableGroup
                {
                    Id = g.Id,
                    Name = g.Name,
                    VisibleRole = g.VisibleRole,
                    EditableRole = g.EditableRole,
                    ColWidthMmText = g.ColWidthMm.ToString(CultureInfo.InvariantCulture),
                    RowHeightMmText = g.RowHeightMm.ToString(CultureInfo.InvariantCulture)
                };
                foreach (var r in g.Rows)
                {
                    mg.Rows.Add(new MutableVariableRow
                    {
                        Id = r.Id,
                        Name = r.Name,
                        Path = r.Path,
                        AutoRefresh = r.AutoRefresh
                    });
                }
                _workingGroups.Add(mg);
            }
        }
        if (_selectedGroupIndex >= _workingGroups.Count)
            _selectedGroupIndex = Math.Max(0, _workingGroups.Count - 1);
        var rowCount = CurrentWorkingGroup?.Rows.Count ?? 0;
        if (_selectedConfigRowIndex >= rowCount || (_selectedConfigRowIndex < 0 && rowCount > 0))
            _selectedConfigRowIndex = rowCount > 0 ? 0 : -1;

        RebuildVariableCollections();
        SyncVarEditorInputsFromWorking();
    }

    private void SyncVarEditorInputsFromWorking()
    {
        _syncingInputs = true;
        if (CurrentWorkingGroup is { } g)
        {
            _editGroupNameInput = g.Name;
            _editColWidthMmInput = g.ColWidthMmText;
            _editRowHeightMmInput = g.RowHeightMmText;
            _editEditableRole = g.EditableRole;
            _editVisibleRole = g.VisibleRole;
        }
        else
        {
            _editGroupNameInput = "";
            _editColWidthMmInput = "100";
            _editRowHeightMmInput = "40";
            _editEditableRole = "Expert";
            _editVisibleRole = "Operator";
        }
        _syncingInputs = false;
        SyncVarRowEditorFromWorking();
    }

    private void SyncVarRowEditorFromWorking()
    {
        _syncingInputs = true;
        if (CurrentWorkingRow is { } r)
        {
            _editRowNameInput = r.Name;
            _editRowPathInput = r.Path;
            _editRowAutoRefresh = r.AutoRefresh;
        }
        else
        {
            _editRowNameInput = "";
            _editRowPathInput = "";
            _editRowAutoRefresh = true;
        }
        _syncingInputs = false;
    }

    private void SyncNetInputsFromConfirmed()
    {
        if (ConfirmedNetwork is not { } nc) return;
        _syncingInputs = true;
        _netAddressType = nc.ServiceHmi.AddressType;
        var ip = SystemConfigValidation.SplitOctets(nc.ServiceHmi.Ip);
        var mask = SystemConfigValidation.SplitOctets(nc.ServiceHmi.SubnetMask);
        var gw = SystemConfigValidation.SplitOctets(nc.ServiceHmi.Gateway);
        var dns = SystemConfigValidation.SplitOctets(nc.ServiceHmi.Dns);
        (_ip0, _ip1, _ip2, _ip3) = (ip[0], ip[1], ip[2], ip[3]);
        (_mask0, _mask1, _mask2, _mask3) = (mask[0], mask[1], mask[2], mask[3]);
        (_gw0, _gw1, _gw2, _gw3) = (gw[0], gw[1], gw[2], gw[3]);
        (_dns0, _dns1, _dns2, _dns3) = (dns[0], dns[1], dns[2], dns[3]);
        _collidingRoles = [];
        _syncingInputs = false;
    }

    private void RebuildVariableCollections()
    {
        var groupItems = _workingGroups.Select((g, idx) =>
        {
            int.TryParse(g.ColWidthMmText, NumberStyles.Integer, CultureInfo.InvariantCulture, out var cw);
            int.TryParse(g.RowHeightMmText, NumberStyles.Integer, CultureInfo.InvariantCulture, out var rh);
            return new VariableGroupItem(idx, g.Id, g.Name, g.VisibleRole, g.EditableRole, cw, rh, g.Rows.Count, idx == _selectedGroupIndex);
        }).ToArray();

        if (!groupItems.SequenceEqual(VarGroups))
        {
            VarGroups.Clear();
            foreach (var item in groupItems) VarGroups.Add(item);
        }

        var cfgRows = CurrentWorkingGroup is { } cg
            ? cg.Rows.Select((r, i) => new VariableRowItem(i + 1, r.Id, r.Name, r.Path, r.AutoRefresh)).ToArray()
            : [];
        if (!cfgRows.SequenceEqual(VarConfigRows))
        {
            var keepIdx = _selectedConfigRowIndex;
            VarConfigRows.Clear();
            foreach (var r in cfgRows) VarConfigRows.Add(r);
            _selectedConfigRowIndex = (keepIdx >= 0 && keepIdx < VarConfigRows.Count) ? keepIdx : (VarConfigRows.Count > 0 ? 0 : -1);
        }

        if (ConfirmedVariables is { } cv && _selectedGroupIndex >= 0 && _selectedGroupIndex < cv.Groups.Count)
        {
            var gSnap = cv.Groups[_selectedGroupIndex];
            var monRows = gSnap.Rows.Select((r, i) => new VariableMonitorRowItem(
                i + 1,
                r.Id,
                r.AutoRefresh ? "AUTO" : "MAN",
                r.Name,
                r.Path,
                r.ResolvedDisplay,
                r.ResolvedStatus,
                r.ResolvedReason)).ToArray();
            if (!monRows.SequenceEqual(VarMonitorRows))
            {
                VarMonitorRows.Clear();
                foreach (var r in monRows) VarMonitorRows.Add(r);
            }
        }
        else if (VarMonitorRows.Count > 0)
        {
            VarMonitorRows.Clear();
        }
    }

    private void RebuildNetworkAndHonestyCollections()
    {
        if (ConfirmedNetwork is { } nc)
        {
            if (!nc.Nics.SequenceEqual(NetworkNics))
            {
                NetworkNics.Clear();
                foreach (var n in nc.Nics) NetworkNics.Add(n);
            }
            RebuildReservedSubnetRows();
        }
        if (ConfirmedHonesty is { } sh)
        {
            if (!sh.SafetyRefRows.SequenceEqual(SafetyReferenceRows))
            {
                SafetyReferenceRows.Clear();
                foreach (var r in sh.SafetyRefRows) SafetyReferenceRows.Add(r);
            }
            if (!sh.EcoMatrixRows.SequenceEqual(EcoMatrixRows))
            {
                EcoMatrixRows.Clear();
                foreach (var r in sh.EcoMatrixRows) EcoMatrixRows.Add(r);
            }
        }
    }

    private void RebuildReservedSubnetRows()
    {
        if (ConfirmedNetwork is not { } nc) return;
        var updated = nc.ReservedSubnets
            .Select(r => r with { IsColliding = _netEditing && _collidingRoles.Contains(r.Id) })
            .ToArray();
        if (!updated.SequenceEqual(ReservedSubnets))
        {
            ReservedSubnets.Clear();
            foreach (var r in updated) ReservedSubnets.Add(r);
        }
    }

    private void ClearAllDrafts()
    {
        _varEditing = false;
        _netEditing = false;
        _collidingRoles = [];
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        _leaveAfterDiscard = false;
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        State = SystemEditState.Draft;
        SyncWorkingGroupsFromConfirmed();
        SyncNetInputsFromConfirmed();
        RebuildReservedSubnetRows();
    }

    private string WriteGuardReason(bool forVariables)
    {
        if (!_runtime.Fresh || _session.Quality != HmiSourceQuality.Valid || _runtime.Facts is not { } f)
            return "Fresh CORE_SIM snapshot required";
        if (forVariables)
        {
            if (ConfirmedVariables == null || !ConfirmedVariables.Initialized)
                return "Variable overview snapshot unavailable";
            if (!string.IsNullOrEmpty(ConfirmedVariables.Error))
                return ConfirmedVariables.Error;
        }
        else
        {
            if (ConfirmedNetwork == null || !ConfirmedNetwork.Initialized)
                return "Network configuration snapshot unavailable";
            if (!string.IsNullOrEmpty(ConfirmedNetwork.Error))
                return ConfirmedNetwork.Error;
        }
        if (f.GetProperty("role").GetString() != "Expert" || f.GetProperty("sim_mode").GetString() != "T1")
            return "Expert / T1 required (Operator / AUT is read-only)";
        var execState = f.GetProperty("execution_state").GetString();
        if (f.GetProperty("worker_active").GetBoolean() ||
            execState is "RUNNING" or "PAUSED" or "STEPPING" or "STOPPING" ||
            f.GetProperty("jog_moving").GetBoolean() ||
            (f.TryGetProperty("virtual_enable", out var ve) && ve.ValueKind == JsonValueKind.True) ||
            (f.TryGetProperty("start_held", out var sh) && sh.ValueKind == JsonValueKind.True))
            return "Stopped robot with Enable/Start released required";
        if (f.TryGetProperty("loaded", out var ld) && ld.ValueKind != JsonValueKind.Null)
            return "Deselected program required before configuration write";
        return "";
    }

    private static string ShortHash(string? rev) =>
        string.IsNullOrEmpty(rev) ? "—" : rev[..Math.Min(10, rev.Length)];

    private void Notify()
    {
        if (_disposed) return;
        OnPropertyChanged(string.Empty);
        SwitchToMonitorCommand.NotifyCanExecuteChanged();
        SwitchToConfigCommand.NotifyCanExecuteChanged();
        InsertRowBelowCommand.NotifyCanExecuteChanged();
        InsertGroupAfterCommand.NotifyCanExecuteChanged();
        DeleteSelectedRowCommand.NotifyCanExecuteChanged();
        DeleteCurrentGroupCommand.NotifyCanExecuteChanged();
        PrevGroupCommand.NotifyCanExecuteChanged();
        NextGroupCommand.NotifyCanExecuteChanged();
        SelectGroupCommand.NotifyCanExecuteChanged();
        RefreshMonitorNowCommand.NotifyCanExecuteChanged();
        SaveVariablesCommand.NotifyCanExecuteChanged();
        SaveNetworkCommand.NotifyCanExecuteChanged();
        CancelDraftCommand.NotifyCanExecuteChanged();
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
