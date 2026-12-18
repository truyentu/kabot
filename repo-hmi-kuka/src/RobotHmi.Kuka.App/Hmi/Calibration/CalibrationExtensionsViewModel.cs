using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Calibration;

/// <summary>
/// Single retained CORE_SIM / CONFIG_SIM owner for E05D1-CALIBRATION-R01 and frozen UI05-ABC-WORLD-R08.
/// Owns Calibration Tolerances (M10-G14, Fig. 6-19) and four Tool/Base methods
/// (ABC World 5D/6D, ABC 2-point, XYZ Reference, Base Indirect 4 CAD correspondences).
/// </summary>
public sealed partial class CalibrationExtensionsViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;

    private CalibrationPolicySnapshot? _observedPolicy;
    private CalibrationPolicySnapshot? _policyDraftBaseline;
    private CalibrationExtVariant _variant = CalibrationExtVariant.Tolerances;
    private string? _draftContext;
    private long _draftGeneration;
    private bool _disposed, _policyEditing, _defaultDraftActive, _readbackReady, _refreshing, _reading, _syncingInputs;

    private string _minToolDistanceInput = "8.00";
    private string _minBaseDistanceInput = "50.00";
    private string _minAngleInput = "2.50";
    private string _maxErrorInput = "5.00";

    // Calibration method session state (Tabs 2..5)
    private string? _methodToken;
    private string _activeMethodCode = "";
    private string? _methodDraftContext;
    private string? _pendingSampleId;
    private JsonElement? _methodResult;
    private bool _methodActive, _methodBusy, _methodInvalidated, _captureConfirmOpen;
    private bool _abcWorldIs6D = true;
    private bool _alignmentAck;
    private bool _swapAck;
    private int _capturedCount;
    private int _selectedMeasurementIndex;
    private string _methodRecordName = "";
    private CalibrationFrameOption? _selectedTargetTool;
    private CalibrationFrameOption? _selectedRefTool;
    private CalibrationFrameOption? _selectedTargetBase;

    public CalibrationExtensionsViewModel(HmiSessionContext session, HmiTransactionCoordinator? coordinator = null, Func<long>? clock = null)
    {
        _session = session;
        _runtime = session.Runtime;
        _coordinator = coordinator ?? new(clock);

        IndirectCadRows =
        [
            new IndirectCadPointRow(0, 0, 0, 0, OnIndirectCadEdited),
            new IndirectCadPointRow(1, 150, 0, 0, OnIndirectCadEdited),
            new IndirectCadPointRow(2, 150, 180, 0, OnIndirectCadEdited),
            new IndirectCadPointRow(3, 40, 180, 90, OnIndirectCadEdited)
        ];

        RestoreDefaultTolerancesCommand = new(RestoreDefaultTolerances, () => CanRestoreDefaultTolerances);
        SavePolicyCommand = new(SavePolicyAsync, () => CanSavePolicy);
        CancelPolicyCommand = new(CancelPolicy, () => CanCancelPolicy);
        ReadbackCommand = new(ReadbackAsync, () => CanReadback);
        BackCommand = new(() => RequestLeave());
        KeepCommand = new(Keep);
        DiscardCommand = new(DiscardAsync, () => CanDiscard);

        BeginMethodCommand = new(BeginMethodAsync, () => CanBeginMethod);
        FeedMethodSyntheticCommand = new(FeedMethodSyntheticAsync, _ => CanFeedMethodSynthetic);
        CalibratePointCommand = new(PinCurrentSample, () => CanCalibratePoint);
        ConfirmCaptureCommand = new(ConfirmCaptureAsync, () => CanConfirmCapture);
        RejectCaptureCommand = new(RejectCapture, () => _captureConfirmOpen && !_methodBusy);
        RetakePointCommand = new(RetakePointAsync, () => CanRetakePoint);
        SolveMethodCommand = new(SolveMethodAsync, () => CanSolveMethod);
        SaveMethodCommand = new(() => SaveMethodAsync(handoffToAbcWorld: false), () => CanSaveMethod);
        SaveAndOpenAbcWorldCommand = new(() => SaveMethodAsync(handoffToAbcWorld: true), () => CanSaveAndOpenAbcWorld);
        CancelMethodCommand = new(CancelMethod, () => CanCancelMethod);

        _session.Changed += Refresh;
        _runtime.Changed += Refresh;
        _session.State.Changed += Refresh;
        Refresh();
    }

    public IReadOnlyList<CalibrationExtVariant> Variants { get; } = Enum.GetValues<CalibrationExtVariant>();
    public ObservableCollection<CalibrationFrameOption> ToolOptions { get; } = [];
    public ObservableCollection<CalibrationFrameOption> RefToolOptions { get; } = [];
    public ObservableCollection<CalibrationFrameOption> BaseOptions { get; } = [];
    public ObservableCollection<IndirectCadPointRow> IndirectCadRows { get; }
    public ObservableCollection<string> CapturedMeasurements { get; } = [];

    public CalibrationExtVariant SelectedVariant
    {
        get => _variant;
        set
        {
            if (_disposed || !Enum.IsDefined(value) || _variant == value) return;
            if ((_policyEditing || Pending || NeedsReadback || _methodActive) && value != _variant)
            {
                Notice = "Save or Cancel the active draft/session before switching calibration tabs";
                Notify();
                return;
            }
            _variant = value;
            SyncMethodRecordNameFromSelection();
            Notify();
        }
    }

    public CalibrationPolicySnapshot? ConfirmedPolicy { get; private set; }
    public CalibrationPolicySnapshot? ObservedPolicy => _observedPolicy;
    public CalibrationExtEditState State { get; private set; } = CalibrationExtEditState.Draft;
    public string StateCaption => !IsEditing && !NeedsReadback && State == CalibrationExtEditState.Draft ? "Confirmed" : State.ToString();

    public bool IsPolicyEditing => _policyEditing;
    public bool IsDefaultDraft => _defaultDraftActive;
    public bool IsMethodActive => _methodActive;
    public bool IsMethodInvalidated => _methodInvalidated;
    public bool CaptureConfirmOpen => _captureConfirmOpen;
    public bool IsEditing => _policyEditing || _methodActive;
    public bool IsPending => Pending || _methodBusy;
    public bool BlocksStart => IsEditing || IsPending || NeedsReadback || _captureConfirmOpen;
    public bool NeedsReadback { get; private set; }
    public bool LeavePrompt { get; private set; }
    public bool PresentationHidden { get; private set; }
    public string Notice { get; private set; } = "CORE_SIM calibration | KUKA ZYX (Rz·Ry·Rx) | M10-G14 policy active | Fixed/Rail/ExtTool DEFERRED";
    public IReadOnlyList<CalibrationExtValidationError> ValidationErrors { get; private set; } = [];

    public string Title => SelectedVariant switch
    {
        CalibrationExtVariant.Tolerances => "Measurement - Tolerances · Start-up ▸ Calibrate ▸ Tolerances",
        CalibrationExtVariant.AbcWorld => "Tool · ABC World 5D/6D (UI05-ABC-WORLD-R08)",
        CalibrationExtVariant.Abc2Point => "Tool · ABC 2-Point Orientation (Fig. 5-24)",
        CalibrationExtVariant.XyzReference => "Tool · XYZ Reference Position (Fig. 5-23)",
        _ => "Base · Indirect 4 CAD Correspondences (Fig. 5-26)"
    };

    public string ProvenanceBanner => "CORE_SIM calibration | KUKA ZYX (Rz·Ry·Rx) | M10-G14 policy active | Fixed/Rail/ExtTool DEFERRED";

    public string MinToolDistanceInput
    {
        get => _minToolDistanceInput;
        set { if (_minToolDistanceInput != value) { _minToolDistanceInput = value; OnPolicyFieldChanged(); } }
    }

    public string MinBaseDistanceInput
    {
        get => _minBaseDistanceInput;
        set { if (_minBaseDistanceInput != value) { _minBaseDistanceInput = value; OnPolicyFieldChanged(); } }
    }

    public string MinAngleInput
    {
        get => _minAngleInput;
        set { if (_minAngleInput != value) { _minAngleInput = value; OnPolicyFieldChanged(); } }
    }

    public string MaxErrorInput
    {
        get => _maxErrorInput;
        set { if (_maxErrorInput != value) { _maxErrorInput = value; OnPolicyFieldChanged(); } }
    }

    public bool CanEditPolicyFields => !Pending && !NeedsReadback && PolicyWriteGuardReason() == "";
    public bool CanRestoreDefaultTolerances => CanEditPolicyFields && !_defaultDraftActive;
    public bool CanSavePolicy => _policyEditing && !Pending && !NeedsReadback && ValidationErrors.Count == 0 && PolicyWriteGuardReason() == "";
    public bool CanCancelPolicy => (_policyEditing || NeedsReadback) && !Pending;
    public bool CanReadback => NeedsReadback && !_reading;
    public bool CanDiscard => !Pending && (!NeedsReadback || _readbackReady);

    public string PolicyBadgeText => NeedsReadback ? "STICKY UNKNOWN"
        : ValidationErrors.Count > 0 ? "VALIDATION BLOCKED"
        : _defaultDraftActive ? "DEFAULT DRAFT (UNSAVED)"
        : _policyEditing ? "LOCAL DRAFT"
        : ConfirmedPolicy is { } p ? $"CONFIRMED · r{p.Version}"
        : "UNKNOWN";

    public string ConfirmedPolicySummary => ConfirmedPolicy is { } p
        ? $"r{p.Version} ({ShortHash(p.Revision)}) · Tool ≥{p.Tolerances.MinToolDistanceMm:0.##} · Base ≥{p.Tolerances.MinBaseDistanceMm:0.##} · Ang ≥{p.Tolerances.MinAngleDeg:0.##}° · Max ≤{p.Tolerances.MaxErrorMm:0.##} mm"
        : "No confirmed M10-G14 policy snapshot";

    public string PolicyGuidanceNote => NeedsReadback
        ? "Sticky UNKNOWN: context changed before newer SYNC readback. Confirmed tolerances preserved; press Readback then Discard."
        : ValidationErrors.Count > 0
            ? "No silent clamping (M10-G14): " + string.Join("; ", ValidationErrors.Take(2).Select(e => $"{e.Field}: {e.Message}")) + (ValidationErrors.Count > 2 ? $" (+{ValidationErrors.Count - 2} more)" : "")
            : _defaultDraftActive
                ? "Default ≠ Save (PDF 188, M10-A8): Default restored 8.00 / 50.00 / 2.50° / 5.00 into local unsaved draft (0 IPC). Press OK to commit."
                : "KSS 8.3 §6.15 (PDF 187–188): Only modify default values in exceptional cases. Ranges 0..200 mm / 0..360° enforced without clamping.";

    // Method selection & inputs
    public CalibrationFrameOption? SelectedTargetTool
    {
        get => _selectedTargetTool;
        set
        {
            if (_selectedTargetTool == value || _methodActive) return;
            _selectedTargetTool = value;
            RebuildRefToolOptions();
            SyncMethodRecordNameFromSelection();
            Notify();
        }
    }

    public CalibrationFrameOption? SelectedRefTool
    {
        get => _selectedRefTool;
        set { if (_selectedRefTool != value && !_methodActive) { _selectedRefTool = value; Notify(); } }
    }

    public CalibrationFrameOption? SelectedTargetBase
    {
        get => _selectedTargetBase;
        set
        {
            if (_selectedTargetBase == value || _methodActive) return;
            _selectedTargetBase = value;
            SyncMethodRecordNameFromSelection();
            Notify();
        }
    }

    public bool AbcWorldIs6D
    {
        get => _abcWorldIs6D;
        set { if (_abcWorldIs6D != value && !_methodActive) { _abcWorldIs6D = value; Notify(); } }
    }

    public bool AbcWorldIs5D
    {
        get => !_abcWorldIs6D;
        set { if (value) AbcWorldIs6D = false; }
    }

    public bool AlignmentAck
    {
        get => _alignmentAck;
        set { if (_alignmentAck != value && !_methodBusy) { _alignmentAck = value; Notify(); } }
    }

    public bool SwapAck
    {
        get => _swapAck;
        set { if (_swapAck != value && !_methodBusy) { _swapAck = value; Notify(); } }
    }

    public string MethodRecordName
    {
        get => _methodRecordName;
        set { if (_methodRecordName != value) { _methodRecordName = value; Notify(); } }
    }

    public int CapturedCount => _capturedCount;
    public int SelectedMeasurementIndex
    {
        get => _selectedMeasurementIndex;
        set { if (_selectedMeasurementIndex != value) { _selectedMeasurementIndex = value; Notify(); } }
    }

    public int RequiredMethodPoints => SelectedVariant switch
    {
        CalibrationExtVariant.AbcWorld => 1,
        CalibrationExtVariant.XyzReference => 2,
        CalibrationExtVariant.Abc2Point => 3,
        CalibrationExtVariant.BaseIndirect => 4,
        _ => 0
    };

    public string ExpectedMethodCode => SelectedVariant switch
    {
        CalibrationExtVariant.AbcWorld => _abcWorldIs6D ? "ABC_WORLD_6D" : "ABC_WORLD_5D",
        CalibrationExtVariant.Abc2Point => "ABC_2POINT",
        CalibrationExtVariant.XyzReference => "XYZ_REFERENCE",
        CalibrationExtVariant.BaseIndirect => "BASE_INDIRECT",
        _ => ""
    };

    public string MethodStatusBadge => NeedsReadback ? "STICKY UNKNOWN"
        : _methodInvalidated ? "CONTEXT LOCKED"
        : _methodResult is { } r
            ? (r.TryGetProperty("quality", out var q) && q.GetString() == "GOOD_POLICY" ? "GOOD_POLICY" : "BAD · POLICY BLOCKED")
        : _methodActive ? $"CAPTURING {_capturedCount}/{RequiredMethodPoints}"
        : "READY";

    public bool MethodQualityPass => _methodResult is { } r &&
        r.TryGetProperty("quality", out var q) && q.GetString() == "GOOD_POLICY";

    public bool MethodQualityFailed => _methodResult is { } r &&
        r.TryGetProperty("quality", out var q) && q.GetString() == "BAD_POLICY";

    public string ActiveMountedToolCaption => _runtime.Facts is { } f
        ? $"Mounted Tool: {f.GetProperty("active_tool_name").GetString()} [{f.GetProperty("active_tool_id").GetString()}]"
        : "Mounted Tool: UNKNOWN";

    public string CurrentSampleCaption => _methodActive && CurrentCalibrationSample is { } s
        ? $"{s.GetProperty("source")} · {s.GetProperty("frame")} · " +
          string.Join(" / ", s.GetProperty("pose").EnumerateArray().Take(3).Select(v => v.GetDouble().ToString("0.##", CultureInfo.InvariantCulture))) + " mm"
        : "Start session to observe authoritative FLANGE/TCP sample (E1=E2=0)";

    public string MethodInstruction => SelectedVariant switch
    {
        CalibrationExtVariant.AbcWorld => _abcWorldIs6D
            ? "6D: Align +X_TOOL ∥ −Z_WORLD, +Y_TOOL ∥ +Y_WORLD, +Z_TOOL ∥ +X_WORLD (+X tool dir fixed). Tick alignment ack, Calibrate → Yes, Solve, Save."
            : "5D: Align +X_TOOL ∥ −Z_WORLD (+X tool dir fixed; roll system-assigned). Tick alignment ack, Calibrate → Yes, Solve, Save.",
        CalibrationExtVariant.Abc2Point => _capturedCount switch
        {
            0 => "P1/3: Move TCP to reference pin (FLANGE_IN_WORLD), press Calibrate → Yes.",
            1 => "P2/3: Move tool so pin has negative X on X_TOOL (dX ≥ min tool dist), press Calibrate → Yes.",
            2 => "P3/3: Move tool so pin lies in XY plane with negative Y (angle ≥ min angle), press Calibrate → Yes.",
            _ => "3/3 points captured. Press Solve to compute KUKA ZYX ABC (preserves XYZ; RMS = —)."
        },
        CalibrationExtVariant.XyzReference => _capturedCount switch
        {
            0 => "P1/2: Mount calibrated Reference Tool, touch fixed pin, press Calibrate → Yes.",
            1 => "P2/2: Remove Reference Tool, mount target Tool, tick Swap confirmed, touch same pin, press Calibrate → Yes.",
            _ => "2/2 poses captured. Press Solve to compute new XYZ (ABC stays —; Save before ABC World)."
        },
        CalibrationExtVariant.BaseIndirect => _capturedCount < 4
            ? $"P{_capturedCount + 1}/4: Verify CAD [X,Y,Z] row P{_capturedCount + 1}, move mounted known TCP to physical point, press Calibrate → Yes."
            : "4/4 CAD↔TCP_IN_WORLD pairs captured. Press Solve for proper-rotation Kabsch/SVD (det=+1) vs M10-G14.",
        _ => ""
    };

    public string MethodResultSummary
    {
        get
        {
            if (_methodResult is not { } r)
                return "No solved result yet. Exact-pose methods report RMS = — (never fake 0.0).";
            var quality = r.TryGetProperty("quality", out var q) ? q.GetString() ?? "UNKNOWN" : "UNKNOWN";
            var mode = r.TryGetProperty("abc_mode", out var m) ? m.GetString() ?? "NONE" : "NONE";
            var poseText = "—";
            if (r.TryGetProperty("pose", out var p) && p.ValueKind == JsonValueKind.Array && p.GetArrayLength() == 6)
            {
                string Fmt(int idx) => p[idx].ValueKind == JsonValueKind.Number
                    ? p[idx].GetDouble().ToString("0.##", CultureInfo.InvariantCulture)
                    : "—";
                poseText = $"XYZ ({Fmt(0)}, {Fmt(1)}, {Fmt(2)}) mm | ABC ({Fmt(3)}, {Fmt(4)}, {Fmt(5)}) deg";
            }
            var rms = OptNum(r, "rms_mm", " mm");
            var maxE = OptNum(r, "max_error_mm", " mm");
            var minD = OptNum(r, "min_distance_mm", " mm");
            var ang = OptNum(r, "angle_deg", "°");
            var det = r.TryGetProperty("det_r", out var dr) && dr.ValueKind == JsonValueKind.Number
                ? dr.GetDouble().ToString("0.######", CultureInfo.InvariantCulture) : "—";
            var errNote = r.TryGetProperty("error", out var er) && er.ValueKind == JsonValueKind.String && !string.IsNullOrEmpty(er.GetString())
                ? "\nGate: " + er.GetString() : "";
            return $"{quality} · {mode} · det(R)={det}\n{poseText}\nRMS: {rms} · Max err: {maxE} · Min dist: {minD} · Angle: {ang}{errNote}";
        }
    }

    public string MethodTargetSummary => SelectedVariant == CalibrationExtVariant.BaseIndirect
        ? (SelectedTargetBase is { } b ? $"Target: {b.DisplayLabel} (rev {b.ShortRevision}) · XYZ {b.XyzText}" : "Select editable Base")
        : (SelectedTargetTool is { } t ? $"Target: {t.DisplayLabel} (rev {t.ShortRevision}) · XYZ {t.XyzText} · ABC {t.AbcText}" : "Select editable Tool");

    public bool CanBeginMethod
    {
        get
        {
            if (SelectedVariant == CalibrationExtVariant.Tolerances || _methodActive || _methodBusy || NeedsReadback) return false;
            if (MethodContextGuardReason() != "") return false;
            return SelectedVariant switch
            {
                CalibrationExtVariant.AbcWorld or CalibrationExtVariant.Abc2Point => SelectedTargetTool is { XyzKnown: true },
                CalibrationExtVariant.XyzReference => SelectedTargetTool != null && SelectedRefTool is { XyzKnown: true } && SelectedRefTool.Id != SelectedTargetTool.Id,
                CalibrationExtVariant.BaseIndirect => SelectedTargetBase != null && ActiveToolIsFullyKnown(),
                _ => false
            };
        }
    }

    public bool CanFeedMethodSynthetic => _methodActive && !_methodBusy && !_methodInvalidated && !_captureConfirmOpen &&
        _capturedCount < RequiredMethodPoints && MethodContextGuardReason() == "";

    public bool CanCalibratePoint
    {
        get
        {
            if (!_methodActive || _methodBusy || _methodInvalidated || _captureConfirmOpen || _capturedCount >= RequiredMethodPoints) return false;
            if (CurrentCalibrationSample == null || MethodContextGuardReason() != "") return false;
            if (SelectedVariant == CalibrationExtVariant.AbcWorld && !_alignmentAck) return false;
            if (SelectedVariant == CalibrationExtVariant.XyzReference && _capturedCount == 1 && !_swapAck) return false;
            if (SelectedVariant == CalibrationExtVariant.BaseIndirect && !IndirectCadRows[_capturedCount].TryParse(out _)) return false;
            return true;
        }
    }

    public bool CanConfirmCapture => _methodActive && !_methodBusy && !_methodInvalidated && _captureConfirmOpen && MethodContextGuardReason() == "";
    public bool CanRetakePoint => _methodActive && !_methodBusy && !_methodInvalidated && !_captureConfirmOpen &&
        _selectedMeasurementIndex >= 0 && _selectedMeasurementIndex < _capturedCount;
    public bool CanSolveMethod => _methodActive && !_methodBusy && !_methodInvalidated && !_captureConfirmOpen &&
        _capturedCount == RequiredMethodPoints && MethodContextGuardReason() == "";
    public bool CanSaveMethod => _methodActive && !_methodBusy && !_methodInvalidated && !_captureConfirmOpen &&
        MethodQualityPass && !string.IsNullOrWhiteSpace(_methodRecordName) && MethodContextGuardReason() == "";
    public bool CanSaveAndOpenAbcWorld => SelectedVariant == CalibrationExtVariant.XyzReference && CanSaveMethod;
    public bool CanCancelMethod => _methodActive && !_methodBusy;

    public string ValidationSummary => ValidationErrors.Count == 0
        ? "Validation: OK (0..200 mm / 0..360° · no silent clamping)"
        : string.Join("; ", ValidationErrors.Select(e => $"{e.Field}: {e.Message}"));

    public string ActiveGuardNote => SelectedVariant == CalibrationExtVariant.Tolerances
        ? PolicyWriteGuardReason()
        : MethodContextGuardReason();

    public string PendingCapturePrompt =>
        $"Save measured point P{_capturedCount + 1}/{RequiredMethodPoints} ({ExpectedMethodCode})?";

    public string SourceSummary => $"{_session.Quality} / {(_runtime.Fresh ? "VALID" : "UNKNOWN")} · {_session.State.SourceSession ?? "—"} · gen {_session.State.Generation}";

    public RelayCommand RestoreDefaultTolerancesCommand { get; }
    public AsyncRelayCommand SavePolicyCommand { get; }
    public RelayCommand CancelPolicyCommand { get; }
    public AsyncRelayCommand ReadbackCommand { get; }
    public RelayCommand BackCommand { get; }
    public RelayCommand KeepCommand { get; }
    public AsyncRelayCommand DiscardCommand { get; }

    public AsyncRelayCommand BeginMethodCommand { get; }
    public AsyncRelayCommand<string?> FeedMethodSyntheticCommand { get; }
    public RelayCommand CalibratePointCommand { get; }
    public AsyncRelayCommand ConfirmCaptureCommand { get; }
    public RelayCommand RejectCaptureCommand { get; }
    public AsyncRelayCommand RetakePointCommand { get; }
    public AsyncRelayCommand SolveMethodCommand { get; }
    public AsyncRelayCommand SaveMethodCommand { get; }
    public AsyncRelayCommand SaveAndOpenAbcWorldCommand { get; }
    public RelayCommand CancelMethodCommand { get; }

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
                "abc-world" or "tool" => CalibrationExtVariant.AbcWorld,
                "abc-2point" => CalibrationExtVariant.Abc2Point,
                "xyz-reference" => CalibrationExtVariant.XyzReference,
                "base-indirect" => CalibrationExtVariant.BaseIndirect,
                _ => CalibrationExtVariant.Tolerances
            };
            SyncMethodRecordNameFromSelection();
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
                ? "Calibration transaction UNKNOWN; reopen from Calibrate / Recent to Readback before Discard"
                : "Pending calibration transaction retained in background";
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

    private void CancelPolicy()
    {
        if (Pending) return;
        if (NeedsReadback)
        {
            if (CanDiscard) _ = DiscardAsync();
            else { Notice = "Explicit Readback is required before Discard while UNKNOWN"; Notify(); }
            return;
        }
        if (_policyEditing) { LeavePrompt = true; Notify(); }
    }

    private void CancelMethod()
    {
        if (_methodBusy) return;
        if (_methodActive) { LeavePrompt = true; Notify(); }
    }

    private void RestoreDefaultTolerances()
    {
        if (!CanRestoreDefaultTolerances || ConfirmedPolicy == null) return;
        BeginPolicyDraftIfNeeded();
        var def = ConfirmedPolicy.Defaults;
        _syncingInputs = true;
        _minToolDistanceInput = def.MinToolDistanceMm.ToString("0.00", CultureInfo.InvariantCulture);
        _minBaseDistanceInput = def.MinBaseDistanceMm.ToString("0.00", CultureInfo.InvariantCulture);
        _minAngleInput = def.MinAngleDeg.ToString("0.00", CultureInfo.InvariantCulture);
        _maxErrorInput = def.MaxErrorMm.ToString("0.00", CultureInfo.InvariantCulture);
        _syncingInputs = false;
        _defaultDraftActive = true;
        ValidatePolicyDraft();
        Notice = "Default restored (8.00 / 50.00 / 2.50° / 5.00 mm) into local UNSAVED draft (0 IPC). Press OK to save.";
        Notify();
    }

    private void BeginPolicyDraftIfNeeded()
    {
        if (_policyEditing || ConfirmedPolicy == null) return;
        _policyDraftBaseline = ConfirmedPolicy;
        _policyEditing = true;
        _draftContext = _runtime.CaptureContext;
        _draftGeneration = _session.State.Generation;
        State = CalibrationExtEditState.Draft;
    }

    private void OnPolicyFieldChanged()
    {
        if (_syncingInputs || _disposed) return;
        if (!CanEditPolicyFields) return;
        BeginPolicyDraftIfNeeded();
        _defaultDraftActive = false;
        ValidatePolicyDraft();
        Notify();
    }

    private void ValidatePolicyDraft()
    {
        ValidationErrors = CalibrationExtensionsValidation.ValidateTolerances(
            _minToolDistanceInput, _minBaseDistanceInput, _minAngleInput, _maxErrorInput, out _);
        if (!Pending && !NeedsReadback && _policyEditing)
        {
            State = ValidationErrors.Count == 0 ? CalibrationExtEditState.Validated : CalibrationExtEditState.Draft;
        }
    }

    private void OnIndirectCadEdited()
    {
        if (_disposed) return;
        Notify();
    }

    private void SyncPolicyInputsFromConfirmed()
    {
        if (ConfirmedPolicy == null) return;
        _syncingInputs = true;
        _minToolDistanceInput = ConfirmedPolicy.Tolerances.MinToolDistanceMm.ToString("0.00", CultureInfo.InvariantCulture);
        _minBaseDistanceInput = ConfirmedPolicy.Tolerances.MinBaseDistanceMm.ToString("0.00", CultureInfo.InvariantCulture);
        _minAngleInput = ConfirmedPolicy.Tolerances.MinAngleDeg.ToString("0.00", CultureInfo.InvariantCulture);
        _maxErrorInput = ConfirmedPolicy.Tolerances.MaxErrorMm.ToString("0.00", CultureInfo.InvariantCulture);
        _syncingInputs = false;
    }

    private void ClearPolicyDraft()
    {
        _policyEditing = false;
        _defaultDraftActive = false;
        _policyDraftBaseline = null;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        State = CalibrationExtEditState.Draft;
        SyncPolicyInputsFromConfirmed();
    }

    private void ClearMethodSession()
    {
        _methodActive = false;
        _methodBusy = false;
        _methodInvalidated = false;
        _captureConfirmOpen = false;
        _methodToken = null;
        _activeMethodCode = "";
        _methodDraftContext = null;
        _pendingSampleId = null;
        _methodResult = null;
        _alignmentAck = false;
        _swapAck = false;
        _capturedCount = 0;
        _selectedMeasurementIndex = 0;
        CapturedMeasurements.Clear();
        foreach (var row in IndirectCadRows)
        {
            row.Captured = false;
            row.ErrorMm = null;
            row.Failed = false;
        }
        LeavePrompt = false;
    }

    private JsonElement? CalibrationFacts => _runtime.Facts is { } f &&
        f.TryGetProperty("calibration", out var c) && c.ValueKind == JsonValueKind.Object ? c : null;

    private JsonElement? CurrentCalibrationSample => CalibrationFacts is { } c &&
        c.TryGetProperty("current_sample", out var s) && s.ValueKind == JsonValueKind.Object ? s : null;

    private bool ActiveToolIsFullyKnown()
    {
        if (_runtime.Facts is not { } f) return false;
        var activeId = f.TryGetProperty("active_tool_id", out var aid) ? aid.GetString() : null;
        if (string.IsNullOrEmpty(activeId) || !f.TryGetProperty("tools", out var tools) || tools.ValueKind != JsonValueKind.Array)
            return false;
        foreach (var t in tools.EnumerateArray())
        {
            if (t.GetProperty("id").GetString() == activeId)
            {
                return (!t.TryGetProperty("xyz_known", out var xk) || xk.GetBoolean()) &&
                       (!t.TryGetProperty("abc_known", out var ak) || ak.GetBoolean());
            }
        }
        return false;
    }

    private string PolicyWriteGuardReason()
    {
        if (!_runtime.Fresh || _session.Quality != HmiSourceQuality.Valid || _runtime.Facts is not { } f)
            return "Fresh CORE_SIM snapshot required";
        if (ConfirmedPolicy == null || !ConfirmedPolicy.Initialized)
            return "Calibration policy snapshot unavailable";
        if (!string.IsNullOrEmpty(ConfirmedPolicy.Error))
            return ConfirmedPolicy.Error;
        if (f.GetProperty("role").GetString() != "Expert")
            return "Operator is read-only; switch to Expert/T1";
        if (f.GetProperty("sim_mode").GetString() != "T1")
            return "Saving tolerances requires T1 mode";
        if (f.GetProperty("loaded").ValueKind != JsonValueKind.Null)
            return "Deselect program before modifying calibration tolerances";
        if (f.GetProperty("worker_active").GetBoolean() || f.GetProperty("jog_moving").GetBoolean() ||
            (f.TryGetProperty("virtual_enable", out var en) && en.ValueKind == JsonValueKind.True) ||
            (f.TryGetProperty("start_held", out var sh) && sh.ValueKind == JsonValueKind.True) ||
            f.GetProperty("execution_state").GetString() is not ("IDLE" or "STOPPED" or "COMPLETED" or "ERROR"))
            return "Stop motion/execution and release Enable";
        return "";
    }

    private string MethodContextGuardReason()
    {
        var baseReason = PolicyWriteGuardReason();
        if (baseReason != "") return baseReason;
        if (_runtime.Facts is not { } f) return "Fresh CORE_SIM snapshot required";
        if (!f.TryGetProperty("pose_valid", out var pv) || pv.ValueKind != JsonValueKind.True)
            return "Commission robot model (pose_valid) before calibration";
        if (f.TryGetProperty("joints", out var j) && j.ValueKind == JsonValueKind.Array && j.GetArrayLength() >= 8)
        {
            if (Math.Abs(j[6].GetDouble()) >= 1e-8 || Math.Abs(j[7].GetDouble()) >= 1e-8)
                return "Robot-flange calibration requires E1=0 and E2=0 (nonzero E deferred)";
        }
        return "";
    }

    private void RebuildFrameCatalogOptions(JsonElement f)
    {
        var tools = ReadFrameOptions(f, "tools", isTool: true);
        var bases = ReadFrameOptions(f, "bases", isTool: false);

        if (!tools.SequenceEqual(ToolOptions))
        {
            var prevId = _selectedTargetTool?.Id;
            ToolOptions.Clear();
            foreach (var item in tools) ToolOptions.Add(item);
            _selectedTargetTool = ToolOptions.FirstOrDefault(t => t.Id == prevId)
                ?? ToolOptions.FirstOrDefault(t => t.Id == "gripper_2finger")
                ?? ToolOptions.FirstOrDefault();
            RebuildRefToolOptions();
        }
        if (!bases.SequenceEqual(BaseOptions))
        {
            var prevId = _selectedTargetBase?.Id;
            BaseOptions.Clear();
            foreach (var item in bases) BaseOptions.Add(item);
            _selectedTargetBase = BaseOptions.FirstOrDefault(b => b.Id == prevId)
                ?? BaseOptions.FirstOrDefault(b => b.Id == "welding_table")
                ?? BaseOptions.FirstOrDefault();
        }
        if (!_methodActive && string.IsNullOrWhiteSpace(_methodRecordName))
            SyncMethodRecordNameFromSelection();
    }

    private void RebuildRefToolOptions()
    {
        var prevRef = _selectedRefTool?.Id;
        var candidates = ToolOptions.Where(t => t.XyzKnown && t.Id != _selectedTargetTool?.Id).ToArray();
        if (!candidates.SequenceEqual(RefToolOptions))
        {
            RefToolOptions.Clear();
            foreach (var c in candidates) RefToolOptions.Add(c);
        }
        _selectedRefTool = RefToolOptions.FirstOrDefault(t => t.Id == prevRef)
            ?? RefToolOptions.FirstOrDefault(t => t.Id == "welding_torch")
            ?? RefToolOptions.FirstOrDefault();
    }

    private void SyncMethodRecordNameFromSelection()
    {
        if (_methodActive) return;
        _methodRecordName = SelectedVariant == CalibrationExtVariant.BaseIndirect
            ? (_selectedTargetBase?.Name ?? "")
            : (_selectedTargetTool?.Name ?? "");
    }

    private static List<CalibrationFrameOption> ReadFrameOptions(JsonElement facts, string arrayKey, bool isTool)
    {
        var list = new List<CalibrationFrameOption>();
        if (!facts.TryGetProperty(arrayKey, out var arr) || arr.ValueKind != JsonValueKind.Array)
            return list;
        foreach (var item in arr.EnumerateArray())
        {
            try
            {
                var id = item.GetProperty("id").GetString() ?? "";
                if (id is "" or "tool_default" or "world" or "robroot") continue;
                var rev = item.GetProperty("revision").GetString() ?? "";
                if (rev.Length != 64) continue;
                var poseNode = isTool ? item.GetProperty("data").GetProperty("tcp") : item.GetProperty("frame");
                var x = poseNode.GetProperty("x").GetDouble();
                var y = poseNode.GetProperty("y").GetDouble();
                var z = poseNode.GetProperty("z").GetDouble();
                var rx = poseNode.GetProperty("rx").GetDouble();
                var ry = poseNode.GetProperty("ry").GetDouble();
                var rz = poseNode.GetProperty("rz").GetDouble();
                if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z) ||
                    !double.IsFinite(rx) || !double.IsFinite(ry) || !double.IsFinite(rz)) continue;
                list.Add(new CalibrationFrameOption(
                    id,
                    item.GetProperty("name").GetString() ?? id,
                    rev,
                    item.TryGetProperty("provenance", out var prov) ? prov.GetString() ?? "UNKNOWN" : "UNKNOWN",
                    x, y, z, rz, ry, rx,
                    !item.TryGetProperty("xyz_known", out var xk) || xk.GetBoolean(),
                    !item.TryGetProperty("abc_known", out var ak) || ak.GetBoolean()));
            }
            catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
            {
                // Ignore incomplete record
            }
        }
        return list;
    }

    private static string OptNum(JsonElement el, string key, string suffix) =>
        el.TryGetProperty(key, out var v) && v.ValueKind == JsonValueKind.Number && v.TryGetDouble(out var n) && double.IsFinite(n)
            ? n.ToString("0.###", CultureInfo.InvariantCulture) + suffix
            : "—";

    private static string ShortHash(string hash) =>
        string.IsNullOrEmpty(hash) ? "—" : hash.Length > 12 ? hash[..12] : hash;

    private void Notify()
    {
        if (_disposed) return;
        OnPropertyChanged(string.Empty);
        RestoreDefaultTolerancesCommand.NotifyCanExecuteChanged();
        SavePolicyCommand.NotifyCanExecuteChanged();
        CancelPolicyCommand.NotifyCanExecuteChanged();
        ReadbackCommand.NotifyCanExecuteChanged();
        DiscardCommand.NotifyCanExecuteChanged();
        BeginMethodCommand.NotifyCanExecuteChanged();
        FeedMethodSyntheticCommand.NotifyCanExecuteChanged();
        CalibratePointCommand.NotifyCanExecuteChanged();
        ConfirmCaptureCommand.NotifyCanExecuteChanged();
        RejectCaptureCommand.NotifyCanExecuteChanged();
        RetakePointCommand.NotifyCanExecuteChanged();
        SolveMethodCommand.NotifyCanExecuteChanged();
        SaveMethodCommand.NotifyCanExecuteChanged();
        SaveAndOpenAbcWorldCommand.NotifyCanExecuteChanged();
        CancelMethodCommand.NotifyCanExecuteChanged();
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
