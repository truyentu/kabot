using System.Collections.Immutable;
using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Commissioning;

/// <summary>Single retained CONFIG_SIM owner for E05C-COMMISSIONING-R01 (Software limits, Mastering &amp; EMD, Reference, Unmaster).</summary>
public sealed partial class CommissioningViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;
    private CommissioningSnapshot? _observed;
    private CommissioningSnapshot? _draftBaseline;
    private CommissioningVariant _variant = CommissioningVariant.Limits;
    private string? _draftDomain;
    private string? _draftContext;
    private long _draftGeneration;
    private bool _disposed, _editing, _readbackReady, _refreshing, _reading, _syncingRows;
    private bool _draftFromEndActive;
    private string _selectedMasteringAxis = "A1";
    private string _selectedUnmasterAxis = "A4";
    private bool _unmasterConfirmOpen;

    public CommissioningViewModel(HmiSessionContext session, HmiTransactionCoordinator? coordinator = null, Func<long>? clock = null)
    {
        _session = session;
        _runtime = session.Runtime;
        _coordinator = coordinator ?? new(clock);

        EditCommand = new(BeginLimitsEdit, () => CanEditLimits);
        ValidateCommand = new(ValidateLimitsDraft, () => CanValidateLimits);
        SaveLimitsCommand = new(SaveLimitsAsync, () => CanSaveLimits);
        StartAutoDetectionCommand = new(StartAutoDetectionAsync, () => CanStartAutoDetection);
        EndAutoDetectionCommand = new(EndAutoDetectionAsync, () => CanEndAutoDetection);
        CancelAutoDetectionCommand = new(CancelAutoDetectionAsync, () => CanCancelAutoDetection);
        RequestUnmasterCommand = new(OpenUnmasterConfirm, () => CanRequestUnmaster);
        ConfirmUnmasterCommand = new(ConfirmUnmasterAsync, () => CanConfirmUnmaster);
        CancelUnmasterCommand = new(CloseUnmasterConfirm, () => _unmasterConfirmOpen && !Pending);
        HardwareMasterLockedCommand = new(() => { Notice = "Hardware probe/RDC capability UNAVAILABLE in CONFIG_SIM; Master/Learn/Check locked"; Notify(); }, () => false);
        CancelCommand = new(Cancel, () => CanCancel);
        ReadbackCommand = new(ReadbackAsync, () => CanReadback);
        BackCommand = new(() => RequestLeave());
        KeepCommand = new(Keep);
        DiscardCommand = new(Discard, () => CanDiscard);
        SwitchToUnmasterCommand = new(() => SelectedVariant = CommissioningVariant.Unmaster);
        SwitchToLimitsCommand = new(() => SelectedVariant = CommissioningVariant.Limits);
        SwitchToMasteringCommand = new(() => SelectedVariant = CommissioningVariant.Mastering);

        _session.Changed += Refresh;
        _runtime.Changed += Refresh;
        _session.State.Changed += Refresh;
        Refresh();
    }

    public IReadOnlyList<CommissioningVariant> Variants { get; } = Enum.GetValues<CommissioningVariant>();
    public ObservableCollection<AxisLimitRowModel> LimitRows { get; } = [];

    public CommissioningVariant SelectedVariant
    {
        get => _variant;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _variant == value) return;
            if (IsEditing && !Pending && !NeedsReadback && Domain(value) != _draftDomain)
            {
                Notice = "Save or Cancel the unsent draft before switching Commissioning tabs";
                Notify();
                return;
            }
            _unmasterConfirmOpen = false;
            _variant = value;
            Notify();
        }
    }

    public CommissioningSnapshot? Confirmed { get; private set; }
    public CommissioningSnapshot? Observed => _observed;
    public CommissioningEditState State { get; private set; } = CommissioningEditState.Draft;
    public string StateCaption => !IsEditing && !NeedsReadback && State == CommissioningEditState.Draft ? "Confirmed" : State.ToString();
    public bool IsEditing => _editing;
    public bool IsPending => Pending;
    public bool BlocksStart => IsEditing || Pending || NeedsReadback || _unmasterConfirmOpen;
    public bool NeedsReadback { get; private set; }
    public bool LeavePrompt { get; private set; }
    public bool PresentationHidden { get; private set; }
    public bool UnmasterConfirmOpen => _unmasterConfirmOpen;
    public bool IsAutoRunning => Confirmed?.AutoDetection.State == "RUNNING";
    public bool IsDraftFromEnd => _draftFromEndActive;
    public bool IsIncompleteAutoCapture => Confirmed?.AutoDetection.State == "INCOMPLETE_DRAFT";
    public string Notice { get; private set; } = "CONFIG_SIM commissioning | EMD / X32 / safety bypass UNAVAILABLE | Limits stay active";
    public IReadOnlyList<CommissioningValidationError> ValidationErrors { get; private set; } = [];

    public string Title => SelectedVariant switch
    {
        CommissioningVariant.Limits => "Software limit switch · Manual & Auto Detection",
        CommissioningVariant.Mastering => "Master · Axis Lifecycle & EMD LEDs (Fig. 5-6/5-13)",
        CommissioningVariant.Reference => "Reference mastering · Maintenance $MAMES & A6",
        _ => "Unmaster · No-Motion Reference Invalidation"
    };

    public string SafetyBanner => "CONFIG_SIM commissioning | EMD / X32 / safety bypass UNAVAILABLE | Limits stay active";
    public string LimitsCol1Header => IsAutoRunning ? "Minimum" : "Negative";
    public string LimitsCol3Header => IsAutoRunning ? "Maximum" : "Positive";
    public string LimitsHeaderCaption => Confirmed is { } s
        ? $"Axis Limits · Model {(string.IsNullOrEmpty(s.ModelId) ? "MA2010" : s.ModelId.ToUpperInvariant())}{(s.LimitsAxes.Length > 6 ? " + Station E1/E2" : " (6-axis)")}"
        : "Axis Limits · UNKNOWN";
    public string LimitsBadgeText => NeedsReadback ? "UNKNOWN"
        : IsAutoRunning ? "AUTO RUNNING"
        : ValidationErrors.Count > 0 ? "VALIDATION BLOCKED"
        : IsIncompleteAutoCapture && _draftFromEndActive ? "INCOMPLETE CAPTURE"
        : _draftFromEndActive ? "DRAFT FROM END (UNSAVED)"
        : State == CommissioningEditState.Validated ? "DRAFT VALID"
        : IsEditing ? "LOCAL DRAFT"
        : "CONFIRMED";
    public string AutoStatusCaption => Confirmed is { } s
        ? s.AutoDetection.State switch
        {
            "RUNNING" => $"RUNNING ({s.AutoDetection.SampleTicks} ticks · {s.AutoDetection.MotionTicks} moving · {s.AutoDetection.CompletedRuns} runs)",
            "ENDED_DRAFT" => $"ENDED → UNSAVED DRAFT ({s.AutoDetection.MotionTicks} moving · {s.AutoDetection.CompletedRuns} runs)",
            "INCOMPLETE_DRAFT" => $"INCOMPLETE CAPTURE (0 motion ticks — verify before Save)",
            _ => "IDLE (measures executed SIM motion, not static parse)"
        }
        : "UNKNOWN";
    public string LimitsExternalScopeCaption => Confirmed is { } s && s.LimitsAxes.Length > 6
        ? "External axes (R09): " + string.Join(", ", s.LimitsAxes.Where(a => a.Slot >= 6).Select(a => $"{a.Name} [{a.Unit}]")) + " · E3–E6 N/A"
        : "External axes (R09): none applied (Robot A1..A6 only · E3–E6 N/A)";
    public string LimitsGuidanceNote => NeedsReadback
        ? "Sticky UNKNOWN: context changed before newer SYNC readback. Confirmed limits preserved; press Readback then Discard."
        : ValidationErrors.Count > 0
            ? "No silent clamping (M06-A5): " + FormatCompactErrors(ValidationErrors)
            : IsAutoRunning
                ? "Fig. 5-20 Auto detection running: execute program(s) fully then press End to transfer Min/Max into unsaved draft (Save locked until End)."
                : _draftFromEndActive
                    ? "End ≠ Save (PDF 124): extrema copied into draft only. KSS 8.3 p122 ±5° margin applies to rotary axes only (never blind 5 mm linear, never beyond mech bounds)."
                    : "Manual editing (Fig. 5-19): persists commissioning.yaml via ACK + newer SYNC readback. Ordinary limits are NOT safety-rated monitoring.";

    public string SourceSummary => $"{_session.Quality} / {(_runtime.Fresh ? "VALID" : "UNKNOWN")} · {_session.State.SourceSession ?? "—"} · gen {_session.State.Generation}";
    public string RevisionsSummary => Confirmed is { } s
        ? $"Limits {ShortHash(s.LimitsRevision)} · Mastering {ShortHash(s.MasteringRevision)} · Audit {s.AuditLog.Length}"
        : "No confirmed commissioning snapshot";
    public string ValidationSummary => ValidationErrors.Count == 0
        ? (State == CommissioningEditState.Validated ? "Validated local draft" : "No validation errors")
        : string.Join("\n", ValidationErrors.Select(FormatSingleError));

    private static string FormatSingleError(CommissioningValidationError e) =>
        e.Message.StartsWith(e.Field + ":", StringComparison.Ordinal) ? e.Message : $"{e.Field}: {e.Message}";

    private static string FormatCompactErrors(IReadOnlyList<CommissioningValidationError> errors)
    {
        if (errors.Count <= 2) return string.Join("; ", errors.Select(FormatSingleError));
        return string.Join("; ", errors.Take(2).Select(FormatSingleError)) + $" (+{errors.Count - 2} more)";
    }

    public bool HardwareProbeAvailable => Confirmed?.Capabilities is { SemdAvailable: true } or { MemdAvailable: true } or { DialAvailable: true };
    public bool MamesHardwareVerified => Confirmed?.Capabilities.MamesHardwareVerified == true;
    public string EmdConnectionCaption => HardwareProbeAvailable ? "Green: Probe connected to X32" : "Red: Probe not connected to X32";
    public string EmdRangeCaption => Confirmed is { } s
        ? $"Gray: {s.Capabilities.EmdRangeState} · Fig. 5-6: \"{s.Capabilities.EmdRangeFigureLabel}\" / Table: \"{s.Capabilities.EmdRangeTableLabel}\""
        : "Gray: DISCONNECTED · Fig. 5-6: \"EMD in reference notch\"";
    public string PoseValidSeparationCaption => Confirmed is { } s
        ? $"Model pose_valid: {(s.PoseValid ? "TRUE" : "FALSE")} (≠ mastered) · Legacy START_HOMING: IGNORED (stub)"
        : "Model pose_valid: UNKNOWN · Legacy START_HOMING: IGNORED";
    public string LoadOffsetDeviationCaption => Confirmed?.Capabilities.LoadOffsetDeviationDeg is { } deg
        ? $"{deg:0.###} deg"
        : "UNKNOWN (deg / inc · never fake 0°)";

    public string SelectedMasteringAxis
    {
        get => _selectedMasteringAxis;
        set { if (_selectedMasteringAxis != value && !string.IsNullOrEmpty(value)) { _selectedMasteringAxis = value; Notify(); } }
    }

    public string SelectedUnmasterAxis
    {
        get => _selectedUnmasterAxis;
        set
        {
            if (_selectedUnmasterAxis == value || string.IsNullOrEmpty(value) || Pending) return;
            _selectedUnmasterAxis = value;
            _unmasterConfirmOpen = false;
            Notify();
        }
    }

    public ImmutableArray<string> SelectedUnmasterCascade => CommissioningValidation.PredictUnmasterCascade(_selectedUnmasterAxis);

    public string UnmasterConfirmText => SelectedUnmasterCascade.Length > 0
        ? $"Confirm No-Motion Unmaster of {_selectedUnmasterAxis}? Cascades to {string.Join(", ", SelectedUnmasterCascade)} (KSS 8.3 mechanical wrist rule ≠ R09 Station coupling). Zero joint motion; software limits STAY ACTIVE."
        : $"Confirm No-Motion Unmaster of {_selectedUnmasterAxis}? Independent axis (no cascade). Zero joint motion; software limits STAY ACTIVE.";

    public IReadOnlyList<MasteringAxisDisplayRow> MasteringRows
    {
        get
        {
            if (Confirmed == null) return [];
            var cascade = SelectedUnmasterCascade;
            return Confirmed.MasteringAxes.Select(a =>
            {
                var isExt = a.Slot >= 6;
                var label = isExt ? $"External axis {a.Slot - 5} ({a.Name})" : $"Robot axis {a.Slot + 1} ({a.Name})";
                var rawExt = a.SourceScope.Replace("STATION_R09:", "");
                var compactExt = rawExt.Contains("d500", StringComparison.OrdinalIgnoreCase) ? "R09 D500"
                    : rawExt.Length > 9 ? "R09 " + rawExt[..5] : "R09 " + rawExt;
                var src = isExt ? compactExt : a.Provenance switch
                {
                    "SIM_POLICY_BASELINE" => "SIM base",
                    "MANUAL_UNMASTER" => "Manual",
                    "WRIST_CASCADE" => $"Casc {a.CascadeParent}",
                    _ => a.Provenance
                };
                var ownCasc = CommissioningValidation.PredictUnmasterCascade(a.Name);
                var cascText = a.Name == _selectedUnmasterAxis && ownCasc.Length > 0
                    ? $"{a.Name} + {string.Join(" + ", ownCasc)} (wrist)"
                    : cascade.Contains(a.Name)
                        ? $"Invalidated by {_selectedUnmasterAxis}"
                        : ownCasc.Length > 0
                            ? $"{a.Name} → {string.Join("/", ownCasc)}"
                            : $"{a.Name} independent";
                return new MasteringAxisDisplayRow(
                    a.Name,
                    label,
                    a.State,
                    src,
                    cascText,
                    "STAY ACTIVE",
                    isExt,
                    SelectedVariant == CommissioningVariant.Unmaster ? a.Name == _selectedUnmasterAxis : a.Name == _selectedMasteringAxis,
                    SelectedVariant == CommissioningVariant.Unmaster && cascade.Contains(a.Name),
                    a.State is "UNMASTERED" or "INVALIDATED_UNMASTER" or "INVALIDATED_CASCADE");
            }).ToArray();
        }
    }

    public IReadOnlyList<MasteringAxisDisplayRow> ReferencePendingRows =>
        MasteringRows.Where(r => r.IsInvalidated || r.Name == "A6").ToArray();

    public bool CanEditLimitFields => !_disposed && !NeedsReadback && !Pending && !IsAutoRunning && LimitsGuardReason() == "" && (!IsEditing || _draftDomain == "limits");
    public bool CanEditLimits => !NeedsReadback && !Pending && !IsEditing && !IsAutoRunning && LimitsGuardReason() == "";
    public bool CanValidateLimits => IsEditing && _draftDomain == "limits" && !NeedsReadback && !Pending && !IsAutoRunning && LimitsGuardReason() == "";
    public bool CanSaveLimits => IsEditing && _draftDomain == "limits" && !NeedsReadback && !Pending && !IsAutoRunning && ValidationErrors.Count == 0 && LimitsGuardReason() == "";
    public bool CanStartAutoDetection => !NeedsReadback && !Pending && !IsAutoRunning && AutoGuardReason() == "";
    public bool CanEndAutoDetection => !NeedsReadback && !Pending && IsAutoRunning && AutoGuardReason() == "";
    public bool CanCancelAutoDetection => !NeedsReadback && !Pending && (IsAutoRunning || _draftFromEndActive) && AutoGuardReason() == "";
    public bool CanRequestUnmaster => !NeedsReadback && !Pending && !IsEditing && UnmasterGuardReason() == "" && Confirmed?.MasteringAxes.Any(a => a.Name == _selectedUnmasterAxis) == true;
    public bool CanConfirmUnmaster => _unmasterConfirmOpen && !NeedsReadback && !Pending && UnmasterGuardReason() == "";
    public bool CanCancel => (IsEditing || _unmasterConfirmOpen) && !Pending && !NeedsReadback;
    public bool CanReadback => !_disposed && !_reading && !Pending;
    public bool CanDiscard => !_disposed && !Pending && (NeedsReadback ? _readbackReady : IsEditing);

    public string DisabledReason => NeedsReadback
        ? "Outcome UNKNOWN: explicit Readback required before Discard; no automatic retry"
        : Pending
            ? "Request in flight; wait for correlated ACK and newer SYNC readback"
            : SelectedVariant switch
            {
                CommissioningVariant.Limits => IsAutoRunning ? "Auto detection running; press End before editing or saving limits" : LimitsGuardReason(),
                CommissioningVariant.Unmaster => UnmasterGuardReason(),
                CommissioningVariant.Reference => "Reference ($MAMES) locked: hardware RDC/$MAMES unverified (never use for commissioning)",
                _ => "EMD / Dial hardware probe UNAVAILABLE in CONFIG_SIM (Master/Learn/Check locked)"
            };

    public RelayCommand EditCommand { get; }
    public RelayCommand ValidateCommand { get; }
    public AsyncRelayCommand SaveLimitsCommand { get; }
    public AsyncRelayCommand StartAutoDetectionCommand { get; }
    public AsyncRelayCommand EndAutoDetectionCommand { get; }
    public AsyncRelayCommand CancelAutoDetectionCommand { get; }
    public RelayCommand RequestUnmasterCommand { get; }
    public AsyncRelayCommand ConfirmUnmasterCommand { get; }
    public RelayCommand CancelUnmasterCommand { get; }
    public RelayCommand HardwareMasterLockedCommand { get; }
    public RelayCommand CancelCommand { get; }
    public AsyncRelayCommand ReadbackCommand { get; }
    public RelayCommand BackCommand { get; }
    public RelayCommand KeepCommand { get; }
    public RelayCommand DiscardCommand { get; }
    public RelayCommand SwitchToUnmasterCommand { get; }
    public RelayCommand SwitchToLimitsCommand { get; }
    public RelayCommand SwitchToMasteringCommand { get; }
    public event Action? LeaveRequested;

    public void OpenPage(string? selectionId = null)
    {
        if (_disposed) return;
        PresentationHidden = false;
        if (!string.IsNullOrWhiteSpace(selectionId) && !IsEditing && !Pending && !NeedsReadback)
        {
            _variant = selectionId.ToLowerInvariant() switch
            {
                "limits" => CommissioningVariant.Limits,
                "mastering" => CommissioningVariant.Mastering,
                "reference" => CommissioningVariant.Reference,
                "unmaster" => CommissioningVariant.Unmaster,
                _ => _variant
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
            Notice = "Commissioning transaction retained while hidden; Start remains blocked until resolved";
            Notify();
            return true;
        }
        if (IsEditing)
        {
            LeavePrompt = true;
            Notify();
            return false;
        }
        _unmasterConfirmOpen = false;
        LeaveRequested?.Invoke();
        return true;
    }

    public void Keep() { LeavePrompt = false; Notify(); }

    public void Discard()
    {
        if (!CanDiscard) return;
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        PresentationHidden = false;
        _draftFromEndActive = false;
        _unmasterConfirmOpen = false;
        ClearDraft();
        Notice = "Discarded local commissioning draft; confirmed values retained";
        Notify();
        LeaveRequested?.Invoke();
    }

    public void Cancel()
    {
        if (!CanCancel) return;
        LeavePrompt = false;
        _draftFromEndActive = false;
        _unmasterConfirmOpen = false;
        ClearDraft();
        Notice = "Cancelled local draft; confirmed values unchanged";
        Notify();
    }

    private void BeginLimitsEdit()
    {
        if (!CanEditLimits) return;
        StartDraft("limits");
        Notice = "Editing software limits locally; validate bounds (no silent clamping) then Save limits";
        Notify();
    }

    private void OnLimitRowEdited(AxisLimitRowModel row)
    {
        if (_disposed || _syncingRows) return;
        if (!IsEditing)
        {
            if (LimitsGuardReason() != "" || IsAutoRunning || NeedsReadback || Pending) return;
            StartDraft("limits");
        }
        else if (_draftDomain != "limits")
        {
            return;
        }
        row.IsDirty = true;
        ValidateLimitsDraftLive();
    }

    private void ValidateLimitsDraft()
    {
        if (!CanValidateLimits) return;
        ValidateLimitsDraftLive();
    }

    private void ValidateLimitsDraftLive()
    {
        if (_draftBaseline == null) return;
        var drafts = LimitRows.Select(r => (r.Name, r.Unit, r.NegativeInput, r.PositiveInput)).ToArray();
        ValidationErrors = CommissioningValidation.ValidateLimits(_draftBaseline.LimitsAxes, drafts, out _);
        var errAxes = ValidationErrors.Select(e => e.Field).ToHashSet(StringComparer.Ordinal);
        foreach (var row in LimitRows)
        {
            row.HasError = errAxes.Contains(row.Name);
        }
        State = ValidationErrors.Count == 0 ? CommissioningEditState.Validated : CommissioningEditState.Draft;
        Notice = ValidationErrors.Count == 0
            ? (_draftFromEndActive ? "End-transferred limits validated (UNSAVED); press Save limits to commit" : "Validated local software limits draft; press Save limits to commit")
            : ValidationSummary;
        Notify();
    }

    private void OpenUnmasterConfirm()
    {
        if (!CanRequestUnmaster) return;
        _unmasterConfirmOpen = true;
        Notice = UnmasterConfirmText;
        Notify();
    }

    private void CloseUnmasterConfirm()
    {
        _unmasterConfirmOpen = false;
        Notice = "Cancelled Unmaster confirmation; mastering state unchanged";
        Notify();
    }

    private void StartDraft(string domain)
    {
        _draftBaseline = Confirmed;
        _draftDomain = domain;
        _draftContext = _runtime.CaptureContext;
        _draftGeneration = _session.State.Generation;
        _editing = true;
        _readbackReady = false;
        State = CommissioningEditState.Draft;
        ValidationErrors = [];
    }

    private void ClearDraft()
    {
        _editing = false;
        _draftDomain = null;
        _draftBaseline = null;
        _draftContext = null;
        _draftFromEndActive = false;
        _transaction = null;
        State = CommissioningEditState.Draft;
        ValidationErrors = [];
        SyncRowsFromConfirmed();
    }

    private void SyncRowsFromConfirmed()
    {
        if (Confirmed == null) return;
        _syncingRows = true;
        try
        {
            var axes = Confirmed.LimitsAxes;
            var auto = Confirmed.AutoDetection;
            var running = auto.State == "RUNNING";
            var sameShape = LimitRows.Count == axes.Length &&
                            Enumerable.Range(0, axes.Length).All(i => LimitRows[i].Name == axes[i].Name && LimitRows[i].Unit == axes[i].Unit && Math.Abs(LimitRows[i].MechMin - axes[i].MechMin) < 1e-9 && Math.Abs(LimitRows[i].MechMax - axes[i].MechMax) < 1e-9);
            if (!sameShape)
            {
                LimitRows.Clear();
                foreach (var a in axes)
                {
                    LimitRows.Add(new AxisLimitRowModel(a, OnLimitRowEdited));
                }
            }
            for (var i = 0; i < axes.Length; i++)
            {
                var a = axes[i];
                var row = LimitRows[i];
                row.CurrentCaption = a.Current.ToString("0.00", CultureInfo.InvariantCulture);
                row.IsAutoRunning = running;
                if (running && i < auto.RunningExtrema.Length)
                {
                    row.MinCaption = auto.RunningExtrema[i].Min.ToString("0.00", CultureInfo.InvariantCulture);
                    row.MaxCaption = auto.RunningExtrema[i].Max.ToString("0.00", CultureInfo.InvariantCulture);
                }
                if (!IsEditing)
                {
                    row.SetDraftSilent(
                        a.Negative.ToString("0.##", CultureInfo.InvariantCulture),
                        a.Positive.ToString("0.##", CultureInfo.InvariantCulture),
                        dirty: false);
                    row.HasError = false;
                }
            }
        }
        finally
        {
            _syncingRows = false;
        }
    }

    private void PopulateDraftFromEnd(CommissioningSnapshot snap)
    {
        if (snap.AutoDetection.DraftFromEnd.Length != snap.LimitsAxes.Length) return;
        StartDraft("limits");
        _draftFromEndActive = true;
        _syncingRows = true;
        try
        {
            for (var i = 0; i < snap.LimitsAxes.Length; i++)
            {
                var ext = snap.AutoDetection.DraftFromEnd[i];
                var neg = ext.Min;
                var pos = ext.Max;
                // Keep exact observed extrema (never fake margin or clamp); if zero motion (min == max), leave exact numbers so validation flags Negative < Positive!
                LimitRows[i].SetDraftSilent(
                    neg.ToString("0.##", CultureInfo.InvariantCulture),
                    pos.ToString("0.##", CultureInfo.InvariantCulture),
                    dirty: true);
                LimitRows[i].IsAutoRunning = false;
            }
        }
        finally
        {
            _syncingRows = false;
        }
        ValidateLimitsDraftLive();
    }

    private static string Domain(CommissioningVariant v) => v == CommissioningVariant.Limits ? "limits" : "mastering";
    private bool Pending => State is CommissioningEditState.Requested or CommissioningEditState.Accepted;

    private string BaseFreshAndValid()
    {
        if (!_runtime.Fresh || _runtime.Facts is not { } f) return "Fresh global source/context required; explicit SYNC";
        if (_observed is not { Quality: CommissioningQuality.Valid, Error: "" })
            return "Commissioning UNKNOWN: " + (_observed?.Error ?? "missing or malformed commissioning snapshot");
        if (f.GetProperty("role").GetString() != "Expert") return "Expert role required; Operator is read-only";
        return "";
    }

    private string AutoGuardReason()
    {
        var err = BaseFreshAndValid();
        if (err != "") return err;
        var mode = _runtime.Facts!.Value.GetProperty("sim_mode").GetString();
        if (mode is not ("T1" or "AUT")) return "T1 or AUT mode required for Auto detection";
        return "";
    }

    private string LimitsGuardReason()
    {
        var err = BaseFreshAndValid();
        if (err != "") return err;
        var f = _runtime.Facts!.Value;
        if (f.GetProperty("sim_mode").GetString() != "T1") return "T1 mode required for saving software limits";
        if (f.GetProperty("execution_state").GetString() is not ("IDLE" or "STOPPED" or "COMPLETED" or "ERROR"))
            return "Stopped execution required";
        if (f.GetProperty("worker_active").GetBoolean() || f.GetProperty("jog_moving").GetBoolean())
            return "Release Jog and wait for worker to stop";
        if (!f.TryGetProperty("virtual_enable", out var enable) || enable.ValueKind != JsonValueKind.False)
            return "Release virtual Enable";
        if (!f.TryGetProperty("start_held", out var held) || held.ValueKind != JsonValueKind.False)
            return "Start released state must be confirmed (start_held=false)";
        return "";
    }

    private string UnmasterGuardReason()
    {
        var err = LimitsGuardReason();
        if (err != "") return err;
        if (_runtime.Facts!.Value.GetProperty("loaded").ValueKind != JsonValueKind.Null)
            return "Deselect loaded program before Unmaster";
        return "";
    }

    private static string ShortHash(string hash) => hash.Length >= 12 ? hash[..12] : hash;

    private void Notify()
    {
        OnPropertyChanged(string.Empty);
        EditCommand.NotifyCanExecuteChanged();
        ValidateCommand.NotifyCanExecuteChanged();
        SaveLimitsCommand.NotifyCanExecuteChanged();
        StartAutoDetectionCommand.NotifyCanExecuteChanged();
        EndAutoDetectionCommand.NotifyCanExecuteChanged();
        CancelAutoDetectionCommand.NotifyCanExecuteChanged();
        RequestUnmasterCommand.NotifyCanExecuteChanged();
        ConfirmUnmasterCommand.NotifyCanExecuteChanged();
        CancelUnmasterCommand.NotifyCanExecuteChanged();
        HardwareMasterLockedCommand.NotifyCanExecuteChanged();
        CancelCommand.NotifyCanExecuteChanged();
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
