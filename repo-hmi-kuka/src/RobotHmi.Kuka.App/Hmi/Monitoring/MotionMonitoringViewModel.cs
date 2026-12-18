using System.Collections.Immutable;
using System.Collections.ObjectModel;
using System.Collections.Specialized;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Monitoring;

/// <summary>Single retained CONFIG_SIM owner for E05B-MONITORING-R01 (Warm-up, Collision CD, Legacy Torque).</summary>
public sealed partial class MotionMonitoringViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;
    private MonitoringSnapshot? _observed;
    private MonitoringSnapshot? _draftBaseline;
    private MonitoringVariant _variant = MonitoringVariant.Warmup;
    private string? _draftDomain;
    private string? _draftContext;
    private long _draftGeneration;
    private bool _disposed, _editing, _readbackReady, _refreshing, _reading, _updatingTorqueCollection;

    // Warm-up local draft
    private bool _warmupEnabled;
    private string _warmupTimeInput = "30";
    private string _warmupCooldownInput = "120";
    private string _warmupCurrentLimitInput = "95";
    private string _warmupMinFactorInput = "60";
    private string _warmupSlewRateInput = "5";
    private ImmutableArray<string> _draftWarmupOutOfRange = [];

    // Collision local draft (orange-pinned block)
    private string? _selectedBlockTmId;
    private string? _pinnedBlockTmId;
    private string _collisionTorqueOffsetInput = "20";
    private string _collisionImpactOffsetInput = "30";
    private bool _collisionOffsetDirty;

    // Legacy Torque local draft
    private string _torqueTimeMsInput = "0";
    private bool _torqueCollEnable = true;
    private bool _torqueMutexConflict;

    public MotionMonitoringViewModel(HmiSessionContext session, HmiTransactionCoordinator? coordinator = null, Func<long>? clock = null)
    {
        _session = session;
        _runtime = session.Runtime;
        _coordinator = coordinator ?? new(clock);
        TorqueAxisInputs = ["200", "200", "200", "200", "200", "200"];
        TorqueAxisInputs.CollectionChanged += OnTorqueAxisInputsChanged;

        EditCommand = new(BeginEdit, () => CanEdit);
        ValidateCommand = new(Validate, () => CanValidate);
        SaveWarmupCommand = new(SaveWarmupAsync, () => CanSaveWarmup);
        SaveCollisionOffsetsCommand = new(SaveCollisionOffsetsAsync, () => CanSaveCollisionOffsets);
        ToggleCollisionKcpCommand = new(ToggleCollisionKcpAsync, () => CanToggleCollisionKcp);
        SaveTorqueCommand = new(SaveTorqueAsync, () => CanSaveTorque);
        SetTorqueDefaultCommand = new(SetTorqueDefault, () => CanSetTorqueDefault);
        IncrementTorqueCommand = new(() => StepCollisionOffset(isTorque: true, delta: 1), () => CanAdjustCollisionOffset);
        DecrementTorqueCommand = new(() => StepCollisionOffset(isTorque: true, delta: -1), () => CanAdjustCollisionOffset);
        IncrementImpactCommand = new(() => StepCollisionOffset(isTorque: false, delta: 1), () => CanAdjustCollisionOffset);
        DecrementImpactCommand = new(() => StepCollisionOffset(isTorque: false, delta: -1), () => CanAdjustCollisionOffset);
        CancelCommand = new(Cancel, () => CanCancel);
        ReadbackCommand = new(ReadbackAsync, () => CanReadback);
        BackCommand = new(() => RequestLeave());
        KeepCommand = new(Keep);
        DiscardCommand = new(Discard, () => CanDiscard);

        _session.Changed += Refresh;
        _runtime.Changed += Refresh;
        _session.State.Changed += Refresh;
        Refresh();
    }

    public IReadOnlyList<MonitoringVariant> Variants { get; } = Enum.GetValues<MonitoringVariant>();

    public MonitoringVariant SelectedVariant
    {
        get => _variant;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _variant == value) return;
            if (IsEditing && Domain(value) != _draftDomain)
            {
                Notice = "Save or Cancel the current domain draft before switching domains";
                Notify();
                return;
            }
            _variant = value;
            LoadFromConfirmedIfClean();
            Notify();
        }
    }

    public MonitoringSnapshot? Confirmed { get; private set; }
    public MonitoringSnapshot? Observed => _observed;
    public MonitoringEditState State { get; private set; } = MonitoringEditState.Draft;
    public bool IsEditing => _editing;
    public bool IsPending => Pending;
    public bool BlocksStart => IsEditing || Pending || NeedsReadback;
    public bool NeedsReadback { get; private set; }
    public bool LeavePrompt { get; private set; }
    public bool PresentationHidden { get; private set; }
    public string Notice { get; private set; } = "CONFIG_SIM policy · current/torque sensors UNAVAILABLE · STOP1 & safety rating UNAVAILABLE";
    public IReadOnlyList<MonitoringValidationError> ValidationErrors { get; private set; } = [];

    // Titles & provenance
    public string Title => SelectedVariant switch
    {
        MonitoringVariant.Warmup => "Warm-up monitoring · Policy & Telemetry",
        MonitoringVariant.Collision => "Collision detection · Option Window (Fig. 6-16)",
        _ => "Torque monitoring · Legacy TORQMON Policy"
    };

    public string SafetyBanner => "CONFIG_SIM policy · current/torque sensors UNAVAILABLE · STOP1 & safety rating UNAVAILABLE";

    public string SourceSummary => $"{_session.Quality} / {(_runtime.Fresh ? "VALID" : "UNKNOWN")} · {_session.State.SourceSession ?? "—"} · gen {_session.State.Generation}";
    public string RevisionsSummary => Confirmed is { } s
        ? $"Warm-up {ShortHash(s.WarmupRevision)} · Collision {ShortHash(s.CollisionRevision)} · Torque {ShortHash(s.TorqueRevision)}"
        : "No confirmed monitoring snapshot";
    public string ValidationSummary => ValidationErrors.Count == 0
        ? (State == MonitoringEditState.Validated ? "Validated local draft" : "No validation errors")
        : string.Join("\n", ValidationErrors.Select(e => $"{e.Field}: {e.Message}"));

    // Warm-up bindings
    public bool WarmupEnabled { get => _warmupEnabled; set { if (!EditableDomain("warmup")) return; _warmupEnabled = value; OnWarmupEdited(); } }
    public string WarmupTimeInput { get => _warmupTimeInput; set { if (!EditableDomain("warmup")) return; _warmupTimeInput = value; OnWarmupEdited(); } }
    public string WarmupCooldownInput { get => _warmupCooldownInput; set { if (!EditableDomain("warmup")) return; _warmupCooldownInput = value; OnWarmupEdited(); } }
    public string WarmupCurrentLimitInput { get => _warmupCurrentLimitInput; set { if (!EditableDomain("warmup")) return; _warmupCurrentLimitInput = value; OnWarmupEdited(); } }
    public string WarmupMinFactorInput { get => _warmupMinFactorInput; set { if (!EditableDomain("warmup")) return; _warmupMinFactorInput = value; OnWarmupEdited(); } }
    public string WarmupSlewRateInput { get => _warmupSlewRateInput; set { if (!EditableDomain("warmup")) return; _warmupSlewRateInput = value; OnWarmupEdited(); } }
    public bool CanEditWarmupFields => EditableDomain("warmup");
    public bool HasWarmupOutOfRange => IsEditing && _draftDomain == "warmup"
        ? _draftWarmupOutOfRange.Length > 0
        : (Confirmed?.WarmupTelemetry.OutOfRangeFields.Length ?? 0) > 0;
    public string WarmupEffectiveBadge => IsEditing && _draftDomain == "warmup"
        ? (_draftWarmupOutOfRange.Length > 0 ? "INACTIVE · OUT OF RANGE (NO CLAMP)" : State == MonitoringEditState.Validated ? "VALIDATED DRAFT" : "LOCAL DRAFT")
        : (Confirmed?.WarmupTelemetry.EffectiveState ?? "UNKNOWN");
    public string WarmupPovCaption => Confirmed is { } s ? $"{s.WarmupTelemetry.DisplayedPovPct} % (unchanged)" : "—";
    public string WarmupColdResetCaption => Confirmed?.WarmupTelemetry.ColdResetRequired == true ? "TRUE (FALSE → TRUE cold reset armed)" : "FALSE";
    public string WarmupOutOfRangeCaption => HasWarmupOutOfRange
        ? "Out-of-range (KSS 8.3 p179 — no clamp): " + string.Join(", ", IsEditing && _draftDomain == "warmup" ? _draftWarmupOutOfRange : Confirmed!.WarmupTelemetry.OutOfRangeFields)
        : "All warm-up bounds within KSS 8.3 permissible ranges; live override retiming disabled (BUG#16)";
    public IReadOnlyList<WarmupEventEntry> WarmupEvents => Confirmed?.WarmupTelemetry.Events ?? [];

    // Collision bindings (Fig. 6-16)
    public string? SelectedBlockTmId
    {
        get => _selectedBlockTmId;
        set
        {
            if (_disposed || _selectedBlockTmId == value) return;
            if (IsCollisionOffsetDirty && _pinnedBlockTmId != value)
            {
                Notice = $"Block {_pinnedBlockTmId} is pinned ORANGE; Save offsets or Cancel before editing another TMx";
                Notify();
                return;
            }
            _selectedBlockTmId = value;
            LoadSelectedCollisionBlockOffsets();
            Notify();
        }
    }
    public string? PinnedBlockTmId => _pinnedBlockTmId;
    public bool IsCollisionOffsetDirty => _collisionOffsetDirty;
    public bool ShowCollisionActivateButton => !IsCollisionOffsetDirty && !NeedsReadback;
    public string MotionPointerBadgeText => NeedsReadback ? "UNKNOWN" : IsCollisionOffsetDirty ? "ORANGE PINNED" : "RED · NO DYNAMICS";
    public string DisplayedBlockCaption
    {
        get
        {
            var tm = IsCollisionOffsetDirty ? _pinnedBlockTmId : (_selectedBlockTmId ?? Confirmed?.Collision.CurrentPointerTmId);
            if (string.IsNullOrEmpty(tm) || Confirmed is null) return "NONE (no selected program)";
            var b = Confirmed.Collision.Blocks.FirstOrDefault(x => x.TmId == tm);
            return b == null ? tm : $"{b.TmId} · {b.PointName}{(IsCollisionOffsetDirty ? " (pinned)" : "")}";
        }
    }
    public string CurrentPointerCaption
    {
        get
        {
            if (Confirmed is null || string.IsNullOrEmpty(Confirmed.Collision.ProgramId)) return "NONE";
            var ptr = Confirmed.Collision.CurrentPointerTmId;
            return string.IsNullOrEmpty(ptr)
                ? $"Line {Confirmed.Collision.CurrentLine} (no CD block)"
                : $"{ptr} (line {Confirmed.Collision.CurrentLine})";
        }
    }
    public string CollisionProgramSummary => Confirmed is { } s && !string.IsNullOrEmpty(s.Collision.ProgramId)
        ? $"{s.Collision.ProgramId} · {ShortHash(s.Collision.ProgramSha256)} · {s.Collision.InvalidationState}"
        : "No selected program (Select a KRL program first)";
    public string PlcMonCaption => NeedsReadback ? "UNKNOWN" : (Confirmed?.Collision.PlcMonState == "UNKNOWN_PENDING_M11" ? "UNKNOWN (AUT EXT · M11)" : "GRAY (outside AUT EXT)");
    public string KcpMonCaption => Confirmed?.Collision.KcpMonState ?? "MonOff";
    public string CollisionActivateCaption => Confirmed?.Collision.KcpMonState == "MonOn" ? "Set MonOff" : "Set MonOn";
    public string CollisionTorqueOffsetInput
    {
        get => _collisionTorqueOffsetInput;
        set
        {
            if (_disposed || _collisionTorqueOffsetInput == value) return;
            if (!EnsureCollisionOffsetDraft()) return;
            _collisionTorqueOffsetInput = value;
            ValidateCollisionDraftLive();
        }
    }
    public string CollisionImpactOffsetInput
    {
        get => _collisionImpactOffsetInput;
        set
        {
            if (_disposed || _collisionImpactOffsetInput == value) return;
            if (!EnsureCollisionOffsetDraft()) return;
            _collisionImpactOffsetInput = value;
            ValidateCollisionDraftLive();
        }
    }
    public bool CanAdjustCollisionOffset => !NeedsReadback && !Pending && HasEditableCollisionBlock && ProgramGuardReason() == "" && (!IsEditing || _draftDomain == "collision");
    private bool HasEditableCollisionBlock => Confirmed != null && !string.IsNullOrEmpty(ResolveTargetTmId());

    public IReadOnlyList<CollisionBlockDisplayRow> CollisionBlocks
    {
        get
        {
            if (Confirmed == null) return [];
            var activeTm = _selectedBlockTmId ?? Confirmed.Collision.CurrentPointerTmId;
            return Confirmed.Collision.Blocks.Select(b =>
            {
                var pinned = IsCollisionOffsetDirty && !string.IsNullOrEmpty(b.TmId) && b.TmId == _pinnedBlockTmId;
                var offsets = !b.CdEnabled
                    ? "N.A. / N.A."
                    : pinned
                        ? $"{_collisionTorqueOffsetInput}* / {_collisionImpactOffsetInput}*"
                        : $"{b.TorqueOffset} / {b.ImpactOffset}";
                var state = !b.CdEnabled
                    ? b.BlockState
                    : pinned
                        ? "ORANGE DRAFT"
                        : "UNMONITORED";
                return new CollisionBlockDisplayRow(
                    string.IsNullOrEmpty(b.TmId) ? "—" : b.TmId,
                    b.Line,
                    $"L{b.Line} · {b.MotionKind} {b.PointName}",
                    b.PointName,
                    b.CdEnabled ? "TRUE" : "FALSE",
                    offsets,
                    state,
                    b.CdEnabled,
                    !string.IsNullOrEmpty(b.TmId) && b.TmId == activeTm,
                    pinned);
            }).ToArray();
        }
    }

    // Legacy Torque bindings (Figs. 6-17 / 6-18)
    public ObservableCollection<string> TorqueAxisInputs { get; }
    public string TorqueA1Input { get => TorqueAxisInputs[0]; set => SetTorqueAxisInput(0, value); }
    public string TorqueA2Input { get => TorqueAxisInputs[1]; set => SetTorqueAxisInput(1, value); }
    public string TorqueA3Input { get => TorqueAxisInputs[2]; set => SetTorqueAxisInput(2, value); }
    public string TorqueA4Input { get => TorqueAxisInputs[3]; set => SetTorqueAxisInput(3, value); }
    public string TorqueA5Input { get => TorqueAxisInputs[4]; set => SetTorqueAxisInput(4, value); }
    public string TorqueA6Input { get => TorqueAxisInputs[5]; set => SetTorqueAxisInput(5, value); }
    public string TorqueTimeMsInput { get => _torqueTimeMsInput; set { if (!EditableDomain("torque")) return; _torqueTimeMsInput = value; ValidateTorqueDraftLive(); } }
    public bool TorqueCollEnable { get => _torqueCollEnable; set { if (!EditableDomain("torque")) return; _torqueCollEnable = value; ValidateTorqueDraftLive(); } }
    public bool CanEditTorqueFields => EditableDomain("torque");
    public bool IsTorqueMutexConflict => _torqueMutexConflict || (Confirmed?.Torque.CdConflictActive == true && !IsEditing);
    public string TorqueBadgeText => IsTorqueMutexConflict ? "CONFLICT BLOCKED" : (IsEditing && _draftDomain == "torque" ? "DRAFT · SetLimits" : "CONFIRMED · TORQMON");
    public string TorqueProgramSummary => Confirmed is { } s && !string.IsNullOrEmpty(s.Torque.ProgramId)
        ? $"{s.Torque.ProgramId} · Reset reason: {s.Torque.LastResetReason}"
        : "No selected program (Select a KRL program first)";
    public string TorqueConfirmedAxisSummary => Confirmed is { } s
        ? $"Confirmed: [{string.Join(", ", s.Torque.AxisLimitsPct)}]% · Active runtime: [{string.Join(", ", s.Torque.RuntimeActiveLimitsPct)}]%"
        : "No confirmed torque policy";
    public string TorqueDiffSummary => "A1..A6 max ($TORQ_DIFF[1..6]): UNKNOWN (no torque sensor · never 0% · Reset=0 LOCKED)";

    // Command guards
    public bool CanEdit => !_disposed && !IsEditing && !NeedsReadback && !Pending && CurrentVariantGuardReason() == "";
    public bool CanValidate => EditableDomain(_draftDomain);
    public bool CanSaveWarmup => EditableDomain("warmup") && State == MonitoringEditState.Validated;
    public bool CanSaveCollisionOffsets => EditableDomain("collision") && IsCollisionOffsetDirty && ValidationErrors.Count == 0 && !string.IsNullOrEmpty(_pinnedBlockTmId);
    public bool CanToggleCollisionKcp => !_disposed && ShowCollisionActivateButton && !IsEditing && !Pending && !NeedsReadback &&
        ProgramGuardReason() == "" &&
        Confirmed != null &&
        !(Confirmed.Collision.KcpMonState == "MonOff" && Confirmed.Torque.HasActiveLimits);
    public bool CanSaveTorque => EditableDomain("torque") && ValidationErrors.Count == 0 && !_torqueMutexConflict;
    public bool CanSetTorqueDefault => !_disposed && !NeedsReadback && !Pending && ProgramGuardReason() == "" && (!IsEditing || _draftDomain == "torque");
    public bool CanCancel => !_disposed && IsEditing && !Pending && !NeedsReadback;
    public bool CanDiscard => CanCancel || (!_disposed && IsEditing && NeedsReadback && _readbackReady && !Pending);
    public bool CanReadback => !_disposed && _session.State.IsConnected && !_reading && State != MonitoringEditState.Requested;

    public string DisabledReason => NeedsReadback
        ? "Outcome/context UNKNOWN: explicit Readback, then Discard required"
        : Pending
            ? "Request pending; wait for correlated ACK and newer SYNC readback"
            : CurrentVariantGuardReason();

    public RelayCommand EditCommand { get; }
    public RelayCommand ValidateCommand { get; }
    public AsyncRelayCommand SaveWarmupCommand { get; }
    public AsyncRelayCommand SaveCollisionOffsetsCommand { get; }
    public AsyncRelayCommand ToggleCollisionKcpCommand { get; }
    public AsyncRelayCommand SaveTorqueCommand { get; }
    public RelayCommand SetTorqueDefaultCommand { get; }
    public RelayCommand IncrementTorqueCommand { get; }
    public RelayCommand DecrementTorqueCommand { get; }
    public RelayCommand IncrementImpactCommand { get; }
    public RelayCommand DecrementImpactCommand { get; }
    public RelayCommand CancelCommand { get; }
    public AsyncRelayCommand ReadbackCommand { get; }
    public RelayCommand BackCommand { get; }
    public RelayCommand KeepCommand { get; }
    public RelayCommand DiscardCommand { get; }
    public event Action? LeaveRequested;

    public void OpenPage(string? selectionId = null)
    {
        if (_disposed) return;
        PresentationHidden = false;
        if (!IsEditing && selectionId is "warmup" or "collision" or "torque")
        {
            _variant = selectionId switch
            {
                "collision" => MonitoringVariant.Collision,
                "torque" => MonitoringVariant.Torque,
                _ => MonitoringVariant.Warmup
            };
        }
        Refresh();
    }

    public void BeginEdit()
    {
        if (!CanEdit) { Notice = DisabledReason; Notify(); return; }
        StartDraft(Domain(SelectedVariant));
        if (_draftDomain == "collision")
        {
            _pinnedBlockTmId = ResolveTargetTmId();
            _selectedBlockTmId = _pinnedBlockTmId;
            LoadSelectedCollisionBlockOffsets();
        }
        else if (_draftDomain == "torque")
        {
            ValidateTorqueDraftLive();
        }
        Notice = "Local unsent draft";
        Notify();
    }

    public void Validate()
    {
        if (!CanValidate) { Notice = DisabledReason; Notify(); return; }
        if (_draftDomain == "warmup")
        {
            ValidationErrors = MotionMonitoringValidation.ValidateWarmup(
                _warmupTimeInput, _warmupCooldownInput, _warmupCurrentLimitInput,
                _warmupMinFactorInput, _warmupSlewRateInput, _warmupEnabled,
                out _, out _draftWarmupOutOfRange);
            State = ValidationErrors.Count == 0 ? MonitoringEditState.Validated : MonitoringEditState.Draft;
            Notice = ValidationErrors.Count == 0
                ? (_draftWarmupOutOfRange.Length > 0
                    ? "Validated finite draft (OUT OF RANGE -> INACTIVE_OUT_OF_RANGE without clamping)"
                    : "Validated local warm-up draft")
                : "Warm-up validation failed";
        }
        else if (_draftDomain == "collision")
        {
            ValidateCollisionDraftLive();
            return;
        }
        else if (_draftDomain == "torque")
        {
            ValidateTorqueDraftLive();
            return;
        }
        Notify();
    }

    public void Cancel()
    {
        if (!CanCancel) return;
        ClearDraft();
        Notice = "Unsent edits discarded";
        Notify();
    }

    public bool RequestLeave()
    {
        if (_disposed) return true;
        if (Pending || NeedsReadback)
        {
            PresentationHidden = true;
            Notice = "Presentation hidden; correlation and unknown outcome retained";
            LeaveRequested?.Invoke();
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

    public void Keep()
    {
        if (_disposed) return;
        LeavePrompt = false;
        Notify();
    }

    public void Discard()
    {
        if (!CanDiscard) return;
        var leave = LeavePrompt;
        ClearDraft();
        NeedsReadback = false;
        _readbackReady = false;
        LeavePrompt = false;
        Notice = "Draft discarded; start a new draft before saving";
        Notify();
        if (leave) LeaveRequested?.Invoke();
    }

    private void StartDraft(string domain)
    {
        _draftBaseline = Confirmed!;
        _draftContext = _runtime.CaptureContext;
        _draftGeneration = _session.State.Generation;
        _draftDomain = domain;
        _editing = true;
        State = MonitoringEditState.Draft;
        ValidationErrors = [];
        LoadFromSnapshot(Confirmed!);
    }

    private bool EnsureCollisionOffsetDraft()
    {
        if (NeedsReadback || Pending || ProgramGuardReason() != "") return false;
        var targetTm = ResolveTargetTmId();
        if (string.IsNullOrEmpty(targetTm)) return false;
        if (!IsEditing)
        {
            StartDraft("collision");
            _selectedBlockTmId = targetTm;
            LoadSelectedCollisionBlockOffsets();
        }
        else if (_draftDomain != "collision")
        {
            return false;
        }
        if (string.IsNullOrEmpty(_pinnedBlockTmId)) _pinnedBlockTmId = targetTm;
        _collisionOffsetDirty = true;
        return true;
    }

    private void StepCollisionOffset(bool isTorque, int delta)
    {
        if (!EnsureCollisionOffsetDraft()) return;
        var curText = isTorque ? _collisionTorqueOffsetInput : _collisionImpactOffsetInput;
        var fallback = isTorque ? 20 : 30;
        var curVal = int.TryParse(curText, NumberStyles.Integer, CultureInfo.InvariantCulture, out var parsed) ? parsed : fallback;
        var nextVal = Math.Clamp(curVal + delta, 1, 200);
        if (isTorque) _collisionTorqueOffsetInput = nextVal.ToString(CultureInfo.InvariantCulture);
        else _collisionImpactOffsetInput = nextVal.ToString(CultureInfo.InvariantCulture);
        ValidateCollisionDraftLive();
    }

    private void ValidateCollisionDraftLive()
    {
        ValidationErrors = MotionMonitoringValidation.ValidateCollisionOffset(
            _collisionTorqueOffsetInput, _collisionImpactOffsetInput, out _, out _);
        State = ValidationErrors.Count == 0 ? MonitoringEditState.Validated : MonitoringEditState.Draft;
        Notice = ValidationErrors.Count == 0
            ? $"Pinned ORANGE draft on {_pinnedBlockTmId} ({_collisionTorqueOffsetInput}/{_collisionImpactOffsetInput}); Activate hidden until Save offsets or Cancel"
            : ValidationSummary;
        Notify();
    }

    private void SetTorqueDefault()
    {
        if (!CanSetTorqueDefault) return;
        if (!IsEditing) StartDraft("torque");
        _updatingTorqueCollection = true;
        try
        {
            for (var i = 0; i < 6; i++) TorqueAxisInputs[i] = "200";
        }
        finally { _updatingTorqueCollection = false; }
        ValidateTorqueDraftLive();
        Notice = "SetDefault staged 200% in local draft only (zero IPC); press Save torque to commit";
        Notify();
    }

    private void SetTorqueAxisInput(int index, string value)
    {
        if (!EditableDomain("torque") || index is < 0 or > 5) return;
        if (TorqueAxisInputs[index] == value) return;
        TorqueAxisInputs[index] = value;
    }

    private void OnTorqueAxisInputsChanged(object? sender, NotifyCollectionChangedEventArgs e)
    {
        if (_disposed || _updatingTorqueCollection) return;
        if (IsEditing && _draftDomain == "torque") ValidateTorqueDraftLive();
    }

    private void ValidateTorqueDraftLive()
    {
        var cdMonOn = _draftBaseline?.Collision.KcpMonState == "MonOn" || Confirmed?.Collision.KcpMonState == "MonOn";
        ValidationErrors = MotionMonitoringValidation.ValidateTorque(
            TorqueAxisInputs, _torqueTimeMsInput, _torqueCollEnable, cdMonOn,
            out _, out _, out _torqueMutexConflict);
        State = ValidationErrors.Count == 0 ? MonitoringEditState.Validated : MonitoringEditState.Draft;
        if (_torqueMutexConflict) Notice = "CONFLICT BLOCKED (M10-A7): Collision Detection (CD) is enabled on this program";
        Notify();
    }

    private void OnWarmupEdited()
    {
        if (_disposed) return;
        State = MonitoringEditState.Draft;
        ValidationErrors = [];
        MotionMonitoringValidation.ValidateWarmup(
            _warmupTimeInput, _warmupCooldownInput, _warmupCurrentLimitInput,
            _warmupMinFactorInput, _warmupSlewRateInput, _warmupEnabled,
            out _, out _draftWarmupOutOfRange);
        Notify();
    }

    private void ClearDraft()
    {
        _editing = false;
        _draftDomain = null;
        _draftBaseline = null;
        _draftContext = null;
        _pinnedBlockTmId = null;
        _collisionOffsetDirty = false;
        _torqueMutexConflict = false;
        _draftWarmupOutOfRange = [];
        _transaction = null;
        State = MonitoringEditState.Draft;
        ValidationErrors = [];
        LoadFromConfirmedIfClean();
    }

    private void LoadFromConfirmedIfClean()
    {
        if (!IsEditing && Confirmed != null) LoadFromSnapshot(Confirmed);
    }

    private void LoadFromSnapshot(MonitoringSnapshot snap)
    {
        _warmupEnabled = snap.Warmup.Enabled;
        _warmupTimeInput = snap.Warmup.WarmupTimeMin.ToString("R", CultureInfo.InvariantCulture);
        _warmupCooldownInput = snap.Warmup.CooldownTimeMin.ToString("R", CultureInfo.InvariantCulture);
        _warmupCurrentLimitInput = snap.Warmup.CurrentLimitPct.ToString("R", CultureInfo.InvariantCulture);
        _warmupMinFactorInput = snap.Warmup.MinFactorPct.ToString("R", CultureInfo.InvariantCulture);
        _warmupSlewRateInput = snap.Warmup.SlewRatePctPerS.ToString("R", CultureInfo.InvariantCulture);
        _draftWarmupOutOfRange = snap.WarmupTelemetry.OutOfRangeFields;

        var cdBlocks = snap.Collision.Blocks.Where(b => b.CdEnabled).ToArray();
        if (string.IsNullOrEmpty(_selectedBlockTmId) || cdBlocks.All(b => b.TmId != _selectedBlockTmId))
        {
            _selectedBlockTmId = !string.IsNullOrEmpty(snap.Collision.CurrentPointerTmId)
                ? snap.Collision.CurrentPointerTmId
                : cdBlocks.FirstOrDefault()?.TmId;
        }
        LoadSelectedCollisionBlockOffsets(snap);

        _updatingTorqueCollection = true;
        try
        {
            for (var i = 0; i < 6; i++)
                TorqueAxisInputs[i] = snap.Torque.AxisLimitsPct[i].ToString(CultureInfo.InvariantCulture);
        }
        finally { _updatingTorqueCollection = false; }
        _torqueTimeMsInput = snap.Torque.TorqmonTimeMs.ToString(CultureInfo.InvariantCulture);
        _torqueCollEnable = snap.Torque.CollEnable;
        _torqueMutexConflict = false;
    }

    private void LoadSelectedCollisionBlockOffsets(MonitoringSnapshot? source = null)
    {
        var snap = source ?? (IsEditing ? _draftBaseline : Confirmed);
        var tm = ResolveTargetTmId(snap);
        var block = snap?.Collision.Blocks.FirstOrDefault(b => b.TmId == tm && b.CdEnabled);
        _collisionTorqueOffsetInput = (block?.TorqueOffset ?? 20).ToString(CultureInfo.InvariantCulture);
        _collisionImpactOffsetInput = (block?.ImpactOffset ?? 30).ToString(CultureInfo.InvariantCulture);
    }

    private string? ResolveTargetTmId(MonitoringSnapshot? source = null)
    {
        var snap = source ?? (IsEditing ? _draftBaseline : Confirmed);
        if (snap == null) return null;
        if (!string.IsNullOrEmpty(_pinnedBlockTmId)) return _pinnedBlockTmId;
        if (!string.IsNullOrEmpty(_selectedBlockTmId) && snap.Collision.Blocks.Any(b => b.CdEnabled && b.TmId == _selectedBlockTmId))
            return _selectedBlockTmId;
        if (!string.IsNullOrEmpty(snap.Collision.CurrentPointerTmId) && snap.Collision.Blocks.Any(b => b.CdEnabled && b.TmId == snap.Collision.CurrentPointerTmId))
            return snap.Collision.CurrentPointerTmId;
        return snap.Collision.Blocks.FirstOrDefault(b => b.CdEnabled)?.TmId;
    }

    private static string Domain(MonitoringVariant v) => v switch
    {
        MonitoringVariant.Warmup => "warmup",
        MonitoringVariant.Collision => "collision",
        _ => "torque"
    };

    private bool Pending => State is MonitoringEditState.Requested or MonitoringEditState.Accepted;
    private bool EditableDomain(string? domain) => !_disposed && IsEditing && domain != null && domain == _draftDomain && !NeedsReadback && !Pending && GuardReasonForDomain(domain) == "" && _draftContext == _runtime.CaptureContext;

    private string CurrentVariantGuardReason() => GuardReasonForDomain(Domain(SelectedVariant));

    private string GuardReasonForDomain(string domain) => domain == "warmup" ? WarmupGuardReason() : ProgramGuardReason();

    private string BaseGuardReason()
    {
        if (!_runtime.Fresh || _runtime.Facts is not { } f) return "Fresh global source/context required; explicit SYNC";
        if (_observed is not { Quality: MonitoringQuality.Valid, Error: "" })
            return "Monitoring UNKNOWN: " + (_observed?.Error ?? "missing or malformed monitoring snapshot");
        if (f.GetProperty("role").GetString() != "Expert") return "Expert role required; Operator is read-only";
        if (f.GetProperty("sim_mode").GetString() != "T1") return "T1 mode required";
        if (f.GetProperty("execution_state").GetString() is not ("IDLE" or "STOPPED" or "COMPLETED" or "ERROR"))
            return "Stopped execution required";
        if (f.GetProperty("worker_active").GetBoolean() || f.GetProperty("jog_moving").GetBoolean())
            return "Release Jog and wait for worker to stop";
        if (!f.TryGetProperty("virtual_enable", out var enable) || enable.ValueKind != JsonValueKind.False)
            return "Release virtual Enable";
        if (!f.TryGetProperty("start_held", out var held) || held.ValueKind != JsonValueKind.False)
            return "Start released state must be explicitly confirmed (start_held=false)";
        return "";
    }

    private string WarmupGuardReason()
    {
        var baseErr = BaseGuardReason();
        if (baseErr != "") return baseErr;
        if (_runtime.Facts!.Value.GetProperty("loaded").ValueKind != JsonValueKind.Null)
            return "Warm-up policy is machine-wide; deselect loaded program before editing";
        return "";
    }

    private string ProgramGuardReason()
    {
        var baseErr = BaseGuardReason();
        if (baseErr != "") return baseErr;
        if (_runtime.Facts!.Value.GetProperty("loaded").ValueKind != JsonValueKind.Object ||
            _observed == null || string.IsNullOrEmpty(_observed.Collision.ProgramId))
            return "Select a KRL program before editing Collision / Legacy Torque policy";
        return "";
    }

    private static string ShortHash(string hash) => hash.Length >= 12 ? hash[..12] : hash;

    private void Notify()
    {
        OnPropertyChanged(string.Empty);
        EditCommand.NotifyCanExecuteChanged();
        ValidateCommand.NotifyCanExecuteChanged();
        SaveWarmupCommand.NotifyCanExecuteChanged();
        SaveCollisionOffsetsCommand.NotifyCanExecuteChanged();
        ToggleCollisionKcpCommand.NotifyCanExecuteChanged();
        SaveTorqueCommand.NotifyCanExecuteChanged();
        SetTorqueDefaultCommand.NotifyCanExecuteChanged();
        IncrementTorqueCommand.NotifyCanExecuteChanged();
        DecrementTorqueCommand.NotifyCanExecuteChanged();
        IncrementImpactCommand.NotifyCanExecuteChanged();
        DecrementImpactCommand.NotifyCanExecuteChanged();
        CancelCommand.NotifyCanExecuteChanged();
        ReadbackCommand.NotifyCanExecuteChanged();
        DiscardCommand.NotifyCanExecuteChanged();
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        TorqueAxisInputs.CollectionChanged -= OnTorqueAxisInputsChanged;
        _session.Changed -= Refresh;
        _runtime.Changed -= Refresh;
        _session.State.Changed -= Refresh;
    }
}
