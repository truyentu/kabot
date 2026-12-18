using System.Collections.ObjectModel;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.ExternalCalibration;

/// <summary>
/// Single retained CORE_SIM / CONFIG_SIM owner for E05D3-EXTCALIB-R01 covering remaining M07 gaps:
/// Tab 1: Fixed Tool (5D/6D & Numeric WORLD) + Carried Workpiece Direct (3-Pt) & Indirect (4-CAD) (M07-G09)
/// Tab 2: External Kinematic 4-Pin ROOT ($ETx_TPINFL, M07-G12), Nonzero-E Offset 3-Pt (M07-G13/G14), External Tool (M07-G15)
/// Tab 3: Linear Unit ROBROOT ($ETx_TFLA3 3-Touch & Numeric ERSYSROOT, M07-G11)
/// Tab 4: Immutable Global $TOOL_DIRECTION = #X (M07-G02) & Active M10-G14 Policy Summary
/// </summary>
public sealed partial class ExternalCalibrationViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;

    private ExternalCalibrationSnapshot? _observedSnapshot;
    private ExternalCalibVariant _variant = ExternalCalibVariant.FixedAndWorkpiece;
    private FixedSubMode _fixedSubMode = FixedSubMode.FixedTcp;
    private ExternalSubMode _extSubMode = ExternalSubMode.Root4Pin;
    private LinearSubMode _linearSubMode = LinearSubMode.Rail3Touch;

    private string? _draftContext;
    private long _draftGeneration;
    private bool _disposed, _numericEditing, _pinEditing, _readbackReady, _refreshing, _reading, _syncingInputs, _sessionBusy, _leaveAfterDiscard, _inputsInitialized;

    private string _selectedFixedToolId = "fixed_tool_1";
    private string _selectedWorkpieceId = "workpiece_flange_1";
    private string _selectedExtToolId = "ext_tool_1";
    private string _selectedRotaryUnitId = "positioner_d500";
    private string _selectedRefToolId = "welding_torch";
    private int _selectedRailSign = 1;
    private bool _use6dOrientation = true;
    private bool _alignmentAckChecked = true;
    private string _selectedSimScenario = "ideal";
    private string _measuredNameInput = "Calibrated Frame";

    // Numeric pose inputs
    private string _numNameInput = "Stationary Torch 1";
    private string _numXInput = "800.00", _numYInput = "-150.00", _numZInput = "420.00";
    private string _numAInput = "90.00", _numBInput = "0.00", _numCInput = "0.00";

    // $ETx_TPINFL reference pin inputs
    private string _pinXInput = "250.00", _pinYInput = "0.00", _pinZInput = "120.00";

    // 4-Point CAD correspondence inputs for WORKPIECE_INDIRECT
    private string _cad1X = "0.0", _cad1Y = "0.0", _cad1Z = "0.0";
    private string _cad2X = "150.0", _cad2Y = "0.0", _cad2Z = "0.0";
    private string _cad3X = "150.0", _cad3Y = "180.0", _cad3Z = "0.0";
    private string _cad4X = "40.0", _cad4Y = "180.0", _cad4Z = "95.0";

    public ExternalCalibrationViewModel(HmiSessionContext session, HmiTransactionCoordinator? coordinator = null, Func<long>? clock = null)
    {
        _session = session;
        _runtime = session.Runtime;
        _coordinator = coordinator ?? new(clock);

        RotaryUnitOptions.Add(new("positioner_d500", "D500 Positioner (E1/E2)"));
        RotaryUnitOptions.Add(new("turntable_1", "Turntable 1-Axis (E1)"));

        SimScenarioOptions =
        [
            new("ideal", "SIM Ideal (Exact SE(3))"),
            new("noisy", "SIM Noisy (> Max Error)"),
            new("collinear", "SIM Collinear / Short Span")
        ];

        RailSignOptions =
        [
            new("1", "+1 (+E1 along +X ERSYS)"),
            new("-1", "-1 (+E1 opposes +X ERSYS)")
        ];

        ToolDirectionRows =
        [
            new("SPLINE (SLIN / SCIRC / SPTP)", "$TOOL_DIRECTION (#X)", "SPLINE UNSUPPORTED IN SIM"),
            new("Classic LIN / CIRC / C_DIS", "Always +X_TOOL (KSS §5.10.1)", "FIXED BY SPEC"),
            new("Per-tool / Post-calib change", "Forbidden (KSS §5.10.1)", "IMMUTABLE #X")
        ];

        SelectSubModeCommand = new(sub => { if (!string.IsNullOrEmpty(sub)) OpenPage(sub); });
        BeginSessionCommand = new(BeginSessionAsync, () => CanBeginSession);
        LoadSimSampleCommand = new(LoadSimSampleAsync, () => CanLoadSimSample);
        CapturePointCommand = new(CapturePointAsync, () => CanCapturePoint);
        RetakePointCommand = new(RetakeLastPointAsync, () => CanRetakePoint);
        SolveSessionCommand = new(SolveSessionAsync, () => CanSolveSession);
        CancelSessionCommand = new(CancelSessionAsync, () => CanCancelSession);
        CommitMeasuredCommand = new(CommitMeasuredSaveAsync, () => CanCommitMeasured);
        SaveNumericCommand = new(SaveNumericAsync, () => CanSaveNumeric);
        SavePinCommand = new(SavePinAsync, () => CanSavePin);

        OpenStationR09Command = new(() => { if (RequestLeaveIfCleanForHandoff()) NavigationRequested?.Invoke("UI06-STATION-R09"); });
        OpenLimitsE05CCommand = new(() => { if (RequestLeaveIfCleanForHandoff()) NavigationRequested?.Invoke("E05C-COMMISSIONING-R01/limits"); });
        OpenTolerancesE05D1Command = new(() => { if (RequestLeaveIfCleanForHandoff()) NavigationRequested?.Invoke("E05D1-CALIBRATION-R01/tolerances"); });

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

    public IReadOnlyList<ExternalCalibVariant> Variants { get; } = Enum.GetValues<ExternalCalibVariant>();
    public IReadOnlyList<ExternalChoiceOption> SimScenarioOptions { get; }
    public IReadOnlyList<ExternalChoiceOption> RailSignOptions { get; }
    public IReadOnlyList<ToolDirectionScopeRow> ToolDirectionRows { get; }

    public ObservableCollection<ExternalChoiceOption> FixedToolSlots { get; } = [];
    public ObservableCollection<ExternalChoiceOption> WorkpieceSlots { get; } = [];
    public ObservableCollection<ExternalChoiceOption> ExternalToolSlots { get; } = [];
    public ObservableCollection<ExternalChoiceOption> RotaryUnitOptions { get; } = [];
    public ObservableCollection<ExternalChoiceOption> WristToolOptions { get; } = [];
    public ObservableCollection<CaptureStepRowItem> SessionStepRows { get; } = [];

    public ExternalCalibrationSnapshot? ConfirmedSnapshot { get; private set; }
    public ExternalCalibEditState State { get; private set; } = ExternalCalibEditState.Draft;

    public bool IsEditing => _numericEditing || _pinEditing;
    public bool HasActiveMeasuredSession => ConfirmedSnapshot?.Session is { Valid: true };
    public bool IsPending => Pending || _sessionBusy;
    public bool BlocksStart => IsEditing || HasActiveMeasuredSession || IsPending || NeedsReadback;
    public bool NeedsReadback { get; private set; }
    public bool LeavePrompt { get; private set; }
    public bool PresentationHidden { get; private set; }

    public string ProvenanceBanner => "CORE_SIM SE(3) | #IPO_MODE=#TCP & EXT JOG UNAVAIL | $TOOL_DIRECTION=#X LOCKED | R08/R09/R11 OK";
    public string Notice { get; private set; } = "Select an E05-D3 Fixed Tool, Carried Workpiece, External Kinematic, or Linear Unit calibration workflow.";
    public IReadOnlyList<ExternalValidationError> ValidationErrors { get; private set; } = [];

    public ExternalCalibVariant SelectedVariant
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
            SyncInputsFromConfirmed();
            Notify();
        }
    }

    public FixedSubMode SelectedFixedSubMode
    {
        get => _fixedSubMode;
        set
        {
            if (_fixedSubMode == value) return;
            if (IsEditing || Pending || NeedsReadback)
            {
                Notice = "Save or Cancel active draft before switching sub-mode";
                Notify();
                return;
            }
            _fixedSubMode = value;
            SyncInputsFromConfirmed();
            Notify();
        }
    }

    public ExternalSubMode SelectedExternalSubMode
    {
        get => _extSubMode;
        set
        {
            if (_extSubMode == value) return;
            if (IsEditing || Pending || NeedsReadback)
            {
                Notice = "Save or Cancel active draft before switching sub-mode";
                Notify();
                return;
            }
            _extSubMode = value;
            SyncInputsFromConfirmed();
            Notify();
        }
    }

    public LinearSubMode SelectedLinearSubMode
    {
        get => _linearSubMode;
        set
        {
            if (_linearSubMode == value) return;
            if (IsEditing || Pending || NeedsReadback)
            {
                Notice = "Save or Cancel active draft before switching sub-mode";
                Notify();
                return;
            }
            _linearSubMode = value;
            SyncInputsFromConfirmed();
            Notify();
        }
    }

    public string Title => SelectedVariant switch
    {
        ExternalCalibVariant.FixedAndWorkpiece => _fixedSubMode switch
        {
            FixedSubMode.FixedNumeric => "Fixed Tool Numeric (WORLD) · Calibrate ▸ Fixed tool",
            FixedSubMode.WorkpieceDirect => "Carried Workpiece Direct (3-Pt) · Fixed tool ▸ Workpiece",
            FixedSubMode.WorkpieceIndirect => "Carried Workpiece Indirect (4-CAD) · Fixed tool ▸ Workpiece",
            _ => "Fixed Tool Calibration (5D/6D) · Calibrate ▸ Fixed tool"
        },
        ExternalCalibVariant.ExternalKinematics => _extSubMode switch
        {
            ExternalSubMode.Offset3Pt => "External Offset (3-Pt Nonzero E) · Calibrate ▸ Ext. kin.",
            ExternalSubMode.ExternalTool => "External Tool on Mechanism (5D/6D) · Fixed tool ▸ Ext. offset",
            ExternalSubMode.ExternalToolNumeric => "External Tool Numeric (EXTERNAL_FLANGE) · Fixed tool",
            _ => "External Kinematic Root (4-Pin $ETx_TPINFL) · Calibrate ▸ Ext. kin."
        },
        ExternalCalibVariant.LinearUnit => _linearSubMode == LinearSubMode.RailNumeric
            ? "Linear Unit Numeric ($ERSYSROOT) · Calibrate ▸ Ext. kin."
            : "Linear Unit ROBROOT ($ETx_TFLA3 3-Touch) · Calibrate ▸ Ext. kin.",
        _ => "Tool Direction ($TOOL_DIRECTION = #X) & M10-G14 Policy · Calibrate"
    };

    public bool IsNumericSubMode =>
        (SelectedVariant == ExternalCalibVariant.FixedAndWorkpiece && SelectedFixedSubMode == FixedSubMode.FixedNumeric) ||
        (SelectedVariant == ExternalCalibVariant.ExternalKinematics && SelectedExternalSubMode == ExternalSubMode.ExternalToolNumeric) ||
        (SelectedVariant == ExternalCalibVariant.LinearUnit && SelectedLinearSubMode == LinearSubMode.RailNumeric);

    public bool IsMeasuredSubMode => SelectedVariant != ExternalCalibVariant.DirectionAndPolicy && !IsNumericSubMode;

    public bool ShowOrientationModeToggle =>
        (SelectedVariant == ExternalCalibVariant.FixedAndWorkpiece && SelectedFixedSubMode == FixedSubMode.FixedTcp) ||
        (SelectedVariant == ExternalCalibVariant.ExternalKinematics && SelectedExternalSubMode == ExternalSubMode.ExternalTool);

    public bool ShowPinEditorCard =>
        SelectedVariant == ExternalCalibVariant.ExternalKinematics && SelectedExternalSubMode == ExternalSubMode.Root4Pin;

    public bool ShowCadEditorCard =>
        SelectedVariant == ExternalCalibVariant.FixedAndWorkpiece && SelectedFixedSubMode == FixedSubMode.WorkpieceIndirect;

    public string ActiveMeasuredMethodCode => SelectedVariant switch
    {
        ExternalCalibVariant.FixedAndWorkpiece => SelectedFixedSubMode switch
        {
            FixedSubMode.FixedTcp => _use6dOrientation ? "FIXED_TCP_6D" : "FIXED_TCP_5D",
            FixedSubMode.WorkpieceDirect => "WORKPIECE_DIRECT",
            FixedSubMode.WorkpieceIndirect => "WORKPIECE_INDIRECT",
            _ => ""
        },
        ExternalCalibVariant.ExternalKinematics => SelectedExternalSubMode switch
        {
            ExternalSubMode.Root4Pin => "EXT_ROOT_4PIN",
            ExternalSubMode.Offset3Pt => "EXT_OFFSET_3PT",
            ExternalSubMode.ExternalTool => _use6dOrientation ? "EXT_TOOL_6D" : "EXT_TOOL_5D",
            _ => ""
        },
        ExternalCalibVariant.LinearUnit => SelectedLinearSubMode == LinearSubMode.Rail3Touch ? "RAIL_3TOUCH" : "",
        _ => ""
    };

    public string ActiveParentFrameBadge => SelectedVariant switch
    {
        ExternalCalibVariant.FixedAndWorkpiece => SelectedFixedSubMode is FixedSubMode.WorkpieceDirect or FixedSubMode.WorkpieceIndirect
            ? "PARENT: ROBOT_FLANGE"
            : "PARENT: WORLD",
        ExternalCalibVariant.ExternalKinematics => SelectedExternalSubMode == ExternalSubMode.Root4Pin
            ? "PARENT: WORLD (STATION SAVED)"
            : "PARENT: EXTERNAL_FLANGE",
        ExternalCalibVariant.LinearUnit => "PARENT: ERSYSROOT ($ET1_TFLA3)",
        _ => "$TOOL_DIRECTION = #X (IMMUTABLE)"
    };

    public string SelectedFixedToolId
    {
        get => _selectedFixedToolId;
        set
        {
            if (!string.IsNullOrEmpty(value) && _selectedFixedToolId != value && !IsEditing)
            {
                _selectedFixedToolId = value;
                SyncInputsFromConfirmed();
                Notify();
            }
        }
    }

    public string SelectedWorkpieceId
    {
        get => _selectedWorkpieceId;
        set
        {
            if (!string.IsNullOrEmpty(value) && _selectedWorkpieceId != value && !IsEditing)
            {
                _selectedWorkpieceId = value;
                SyncInputsFromConfirmed();
                Notify();
            }
        }
    }

    public string SelectedExtToolId
    {
        get => _selectedExtToolId;
        set
        {
            if (!string.IsNullOrEmpty(value) && _selectedExtToolId != value && !IsEditing)
            {
                _selectedExtToolId = value;
                SyncInputsFromConfirmed();
                Notify();
            }
        }
    }

    public string SelectedRotaryUnitId
    {
        get => _selectedRotaryUnitId;
        set
        {
            if (!string.IsNullOrEmpty(value) && _selectedRotaryUnitId != value && !IsEditing)
            {
                _selectedRotaryUnitId = value;
                SyncInputsFromConfirmed();
                Notify();
            }
        }
    }

    public string SelectedRefToolId
    {
        get => _selectedRefToolId;
        set { if (!string.IsNullOrEmpty(value) && _selectedRefToolId != value) { _selectedRefToolId = value; Notify(); } }
    }

    public int SelectedRailSign => _selectedRailSign;

    public string SelectedRailSignCode
    {
        get => _selectedRailSign.ToString(CultureInfo.InvariantCulture);
        set
        {
            if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out var s) && (s == 1 || s == -1) && _selectedRailSign != s)
            {
                _selectedRailSign = s;
                if (IsNumericSubMode) OnNumericEdited();
                else Notify();
            }
        }
    }

    public bool Use6dOrientation
    {
        get => _use6dOrientation;
        set { if (_use6dOrientation != value) { _use6dOrientation = value; Notify(); } }
    }

    public bool AlignmentAckChecked
    {
        get => _alignmentAckChecked;
        set { if (_alignmentAckChecked != value) { _alignmentAckChecked = value; Notify(); } }
    }

    public string SelectedSimScenario
    {
        get => _selectedSimScenario;
        set { if (!string.IsNullOrEmpty(value) && _selectedSimScenario != value) { _selectedSimScenario = value; Notify(); } }
    }

    public string MeasuredNameInput
    {
        get => _measuredNameInput;
        set { if (_measuredNameInput != value) { _measuredNameInput = value; Notify(); } }
    }

    public string NumNameInput { get => _numNameInput; set { if (_numNameInput != value) { _numNameInput = value; OnNumericEdited(); } } }
    public string NumXInput { get => _numXInput; set { if (_numXInput != value) { _numXInput = value; OnNumericEdited(); } } }
    public string NumYInput { get => _numYInput; set { if (_numYInput != value) { _numYInput = value; OnNumericEdited(); } } }
    public string NumZInput { get => _numZInput; set { if (_numZInput != value) { _numZInput = value; OnNumericEdited(); } } }
    public string NumAInput { get => _numAInput; set { if (_numAInput != value) { _numAInput = value; OnNumericEdited(); } } }
    public string NumBInput { get => _numBInput; set { if (_numBInput != value) { _numBInput = value; OnNumericEdited(); } } }
    public string NumCInput { get => _numCInput; set { if (_numCInput != value) { _numCInput = value; OnNumericEdited(); } } }

    public string PinXInput { get => _pinXInput; set { if (_pinXInput != value) { _pinXInput = value; OnPinEdited(); } } }
    public string PinYInput { get => _pinYInput; set { if (_pinYInput != value) { _pinYInput = value; OnPinEdited(); } } }
    public string PinZInput { get => _pinZInput; set { if (_pinZInput != value) { _pinZInput = value; OnPinEdited(); } } }

    public string Cad1X { get => _cad1X; set { if (_cad1X != value) { _cad1X = value; Notify(); } } }
    public string Cad1Y { get => _cad1Y; set { if (_cad1Y != value) { _cad1Y = value; Notify(); } } }
    public string Cad1Z { get => _cad1Z; set { if (_cad1Z != value) { _cad1Z = value; Notify(); } } }
    public string Cad2X { get => _cad2X; set { if (_cad2X != value) { _cad2X = value; Notify(); } } }
    public string Cad2Y { get => _cad2Y; set { if (_cad2Y != value) { _cad2Y = value; Notify(); } } }
    public string Cad2Z { get => _cad2Z; set { if (_cad2Z != value) { _cad2Z = value; Notify(); } } }
    public string Cad3X { get => _cad3X; set { if (_cad3X != value) { _cad3X = value; Notify(); } } }
    public string Cad3Y { get => _cad3Y; set { if (_cad3Y != value) { _cad3Y = value; Notify(); } } }
    public string Cad3Z { get => _cad3Z; set { if (_cad3Z != value) { _cad3Z = value; Notify(); } } }
    public string Cad4X { get => _cad4X; set { if (_cad4X != value) { _cad4X = value; Notify(); } } }
    public string Cad4Y { get => _cad4Y; set { if (_cad4Y != value) { _cad4Y = value; Notify(); } } }
    public string Cad4Z { get => _cad4Z; set { if (_cad4Z != value) { _cad4Z = value; Notify(); } } }

    public string CurrentConfirmedRecordSummary
    {
        get
        {
            if (ConfirmedSnapshot == null) return "Confirmed state: UNKNOWN";
            if (SelectedVariant == ExternalCalibVariant.FixedAndWorkpiece)
            {
                if (SelectedFixedSubMode is FixedSubMode.WorkpieceDirect or FixedSubMode.WorkpieceIndirect)
                {
                    var wp = ConfirmedSnapshot.CarriedWorkpieces.FirstOrDefault(w => w.Id == _selectedWorkpieceId);
                    if (wp == null) return "Workpiece: —";
                    return $"{wp.Name} ({wp.Id}) · {ExternalCalibrationSnapshot.FormatPose(wp.XyzKnown ? wp.Pose : null)} · FixedTCP Dep: {(wp.FixedToolValid ? "VALID" : "STALE/UNSET")}";
                }
                var ft = ConfirmedSnapshot.FixedTools.FirstOrDefault(t => t.Id == _selectedFixedToolId);
                return ft == null ? "Fixed Tool: —" : $"{ft.Name} ({ft.Id}) · {ExternalCalibrationSnapshot.FormatPose(ft.XyzKnown ? ft.Pose : null)} · {ft.Provenance}";
            }
            if (SelectedVariant == ExternalCalibVariant.ExternalKinematics)
            {
                ConfirmedSnapshot.StationFrames.TryGetValue(_selectedRotaryUnitId, out var stf);
                if (SelectedExternalSubMode is ExternalSubMode.ExternalTool or ExternalSubMode.ExternalToolNumeric)
                {
                    var et = ConfirmedSnapshot.ExternalTools.FirstOrDefault(t => t.Id == _selectedExtToolId);
                    return et == null ? "External Tool: —" : $"{et.Name} ({et.UnitId}) · {ExternalCalibrationSnapshot.FormatPose(et.XyzKnown ? et.Pose : null)} · ROOT Dep: {(et.RootValid ? "VALID" : "STALE/UNSET")}";
                }
                if (SelectedExternalSubMode == ExternalSubMode.Offset3Pt)
                {
                    return $"{_selectedRotaryUnitId} Offset · {ExternalCalibrationSnapshot.FormatPose(stf?.OffsetPose)} · OffsetValid={(stf?.OffsetValid == true ? "YES" : "NO")} · {(ConfirmedSnapshot.StationSavedRevision == ConfirmedSnapshot.StationAppliedRevision ? "Saved == Applied" : "Saved != Applied (Apply on R09)")}";
                }
                return $"{_selectedRotaryUnitId} ROOT · {ExternalCalibrationSnapshot.FormatPose(stf?.RootPose)} · Prov={stf?.RootProvenance ?? "—"} · OffsetValid={(stf?.OffsetValid == true ? "YES" : "NO")}";
            }
            if (SelectedVariant == ExternalCalibVariant.LinearUnit)
            {
                var lu = ConfirmedSnapshot.LinearUnit;
                return $"{lu.Sysvar} ({lu.UnitId}, sign {(lu.RailSign >= 0 ? "+1" : "-1")}) · {ExternalCalibrationSnapshot.FormatPose(lu.PoseTfla3)} · {lu.Provenance} · Base0={lu.Base0Status}";
            }
            return $"$TOOL_DIRECTION = {ConfirmedSnapshot.ToolDirection} (Immutable) · Policy rev {ShortHash(ConfirmedSnapshot.PolicyRevision)}";
        }
    }

    public string CurrentLiveSampleSummary
    {
        get
        {
            if (ConfirmedSnapshot?.Session?.CurrentSample is not { } cur)
                return "Active session sample: Begin session then Load SIM Sample (or jog live robot in T1)";
            return string.Create(CultureInfo.InvariantCulture,
                $"{cur.Source} [{cur.Frame}] · X={cur.Pose[0]:F1} Y={cur.Pose[1]:F1} Z={cur.Pose[2]:F1} · E1={cur.ExtAxes[0]:F1} E2={cur.ExtAxes[1]:F1}");
        }
    }

    public string SolvedResultBadgeText => ConfirmedSnapshot?.Session?.Result switch
    {
        null => "NOT SOLVED",
        { Quality: "GOOD_POLICY" } => "GOOD POLICY (SAVE READY)",
        _ => "BAD POLICY (SAVE BLOCKED)"
    };

    public bool HasSolvedBadPolicy => ConfirmedSnapshot?.Session?.Result is { Quality: not "GOOD_POLICY" };

    public string SolvedResultDetailsText
    {
        get
        {
            if (ConfirmedSnapshot?.Session?.Result is not { } r)
                return "Capture all ordered points and press Solve to inspect SE(3) pose & M10-G14 residuals.";
            var rms = r.RmsMm.HasValue ? r.RmsMm.Value.ToString("F3", CultureInfo.InvariantCulture) + " mm" : "—";
            var mx = r.MaxErrorMm.HasValue ? r.MaxErrorMm.Value.ToString("F3", CultureInfo.InvariantCulture) + " mm" : "—";
            var errNote = string.IsNullOrEmpty(r.Error) ? "" : $" · {r.Error}";
            return $"{ExternalCalibrationSnapshot.FormatPose(r.Pose)} · RMS={rms} · MaxErr={mx}{errNote}";
        }
    }

    public string PolicyThresholdsSummary => ConfirmedSnapshot is { } s
        ? string.Create(CultureInfo.InvariantCulture, $"MinToolDist >= {s.MinToolDistanceMm:F1} mm · MinBaseDist >= {s.MinBaseDistanceMm:F1} mm · MinAngle >= {s.MinAngleDeg:F1}° · MaxError <= {s.MaxErrorMm:F2} mm")
        : "MinToolDist >= 8.0 mm · MinBaseDist >= 50.0 mm · MinAngle >= 2.5° · MaxError <= 5.00 mm";

    public bool CanEditInputs => !Pending && !NeedsReadback && WriteGuardReason() == "";
    public bool CanBeginSession => IsMeasuredSubMode && !_sessionBusy && !Pending && !NeedsReadback && WriteGuardReason() == "";
    public bool CanLoadSimSample => IsMeasuredSubMode && !_sessionBusy && !Pending && !NeedsReadback &&
                                    ConfirmedSnapshot?.Session is { Valid: true } s && s.Samples.Count < s.Required;
    public bool CanCapturePoint => IsMeasuredSubMode && !_sessionBusy && !Pending && !NeedsReadback &&
                                   ConfirmedSnapshot?.Session is { Valid: true, CurrentSample: not null } s && s.Samples.Count < s.Required;
    public bool CanRetakePoint => IsMeasuredSubMode && !_sessionBusy && !Pending && !NeedsReadback &&
                                  ConfirmedSnapshot?.Session is { Valid: true } s && s.Samples.Count > 0;
    public bool CanSolveSession => IsMeasuredSubMode && !_sessionBusy && !Pending && !NeedsReadback &&
                                   ConfirmedSnapshot?.Session is { Valid: true } s && s.Samples.Count == s.Required;
    public bool CanCancelSession => !_sessionBusy && !Pending && !NeedsReadback && ConfirmedSnapshot?.Session != null;
    public bool CanCommitMeasured => IsMeasuredSubMode && !_sessionBusy && !Pending && !NeedsReadback &&
                                     ConfirmedSnapshot?.Session is { Valid: true, Result: { Valid: true, QualityPass: true, Quality: "GOOD_POLICY" } } &&
                                     WriteGuardReason() == "";

    public bool CanSaveNumeric => IsNumericSubMode && _numericEditing && !Pending && !NeedsReadback &&
                                  ValidationErrors.Count == 0 && WriteGuardReason() == "";
    public bool CanSavePin => ShowPinEditorCard && _pinEditing && !Pending && !NeedsReadback &&
                              ValidationErrors.Count == 0 && WriteGuardReason() == "";

    public bool CanCancelDraft => (IsEditing || NeedsReadback) && !Pending;
    public bool CanReadback => NeedsReadback && !_reading;
    public bool CanDiscard => !Pending && (!NeedsReadback || _readbackReady);

    public RelayCommand<string> SelectSubModeCommand { get; }
    public AsyncRelayCommand BeginSessionCommand { get; }
    public AsyncRelayCommand LoadSimSampleCommand { get; }
    public AsyncRelayCommand CapturePointCommand { get; }
    public AsyncRelayCommand RetakePointCommand { get; }
    public AsyncRelayCommand SolveSessionCommand { get; }
    public AsyncRelayCommand CancelSessionCommand { get; }
    public AsyncRelayCommand CommitMeasuredCommand { get; }
    public AsyncRelayCommand SaveNumericCommand { get; }
    public AsyncRelayCommand SavePinCommand { get; }
    public RelayCommand OpenStationR09Command { get; }
    public RelayCommand OpenLimitsE05CCommand { get; }
    public RelayCommand OpenTolerancesE05D1Command { get; }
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
            switch (selectionId?.ToLowerInvariant())
            {
                case "fixed-numeric":
                    _variant = ExternalCalibVariant.FixedAndWorkpiece;
                    _fixedSubMode = FixedSubMode.FixedNumeric;
                    break;
                case "workpiece-direct":
                    _variant = ExternalCalibVariant.FixedAndWorkpiece;
                    _fixedSubMode = FixedSubMode.WorkpieceDirect;
                    break;
                case "workpiece-indirect":
                    _variant = ExternalCalibVariant.FixedAndWorkpiece;
                    _fixedSubMode = FixedSubMode.WorkpieceIndirect;
                    break;
                case "ext-root":
                    _variant = ExternalCalibVariant.ExternalKinematics;
                    _extSubMode = ExternalSubMode.Root4Pin;
                    break;
                case "ext-offset":
                    _variant = ExternalCalibVariant.ExternalKinematics;
                    _extSubMode = ExternalSubMode.Offset3Pt;
                    break;
                case "ext-tool":
                    _variant = ExternalCalibVariant.ExternalKinematics;
                    _extSubMode = ExternalSubMode.ExternalTool;
                    break;
                case "ext-tool-numeric":
                    _variant = ExternalCalibVariant.ExternalKinematics;
                    _extSubMode = ExternalSubMode.ExternalToolNumeric;
                    break;
                case "linear-unit":
                    _variant = ExternalCalibVariant.LinearUnit;
                    _linearSubMode = LinearSubMode.Rail3Touch;
                    break;
                case "linear-numeric":
                    _variant = ExternalCalibVariant.LinearUnit;
                    _linearSubMode = LinearSubMode.RailNumeric;
                    break;
                case "tool-direction":
                    _variant = ExternalCalibVariant.DirectionAndPolicy;
                    break;
                default:
                    _variant = ExternalCalibVariant.FixedAndWorkpiece;
                    _fixedSubMode = FixedSubMode.FixedTcp;
                    break;
            }
            SyncInputsFromConfirmed();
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
                ? "External calibration transaction UNKNOWN; reopen from Recent / Menu to Readback before Discard"
                : "Pending External calibration transaction retained in background";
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

    private void OnNumericEdited()
    {
        if (_syncingInputs || _disposed || !CanEditInputs || !IsNumericSubMode) return;
        if (!_numericEditing)
        {
            _numericEditing = true;
            _draftContext = _runtime.CaptureContext;
            _draftGeneration = _session.State.Generation;
        }
        bool isRail = SelectedVariant == ExternalCalibVariant.LinearUnit && SelectedLinearSubMode == LinearSubMode.RailNumeric;
        ValidationErrors = ExternalCalibrationValidation.ValidatePoseInputs(
            _numNameInput,
            [_numXInput, _numYInput, _numZInput, _numAInput, _numBInput, _numCInput],
            requireName: !isRail,
            out _);
        State = ValidationErrors.Count == 0 ? ExternalCalibEditState.Validated : ExternalCalibEditState.Draft;
        Notify();
    }

    private void OnPinEdited()
    {
        if (_syncingInputs || _disposed || !CanEditInputs || !ShowPinEditorCard) return;
        if (!_pinEditing)
        {
            _pinEditing = true;
            _draftContext = _runtime.CaptureContext;
            _draftGeneration = _session.State.Generation;
        }
        ValidationErrors = ExternalCalibrationValidation.ValidatePinInputs(_pinXInput, _pinYInput, _pinZInput, out _);
        State = ValidationErrors.Count == 0 ? ExternalCalibEditState.Validated : ExternalCalibEditState.Draft;
        Notify();
    }

    private void ClearLocalDrafts()
    {
        _numericEditing = false;
        _pinEditing = false;
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        _leaveAfterDiscard = false;
        State = ExternalCalibEditState.Draft;
        SyncInputsFromConfirmed();
    }

    private void SyncInputsFromConfirmed()
    {
        if (ConfirmedSnapshot is not { } snap) return;
        _syncingInputs = true;
        _inputsInitialized = true;

        double[] pose = [0, 0, 0, 0, 0, 0];
        string nm = "Calibrated Frame";

        if (SelectedVariant == ExternalCalibVariant.FixedAndWorkpiece)
        {
            if (SelectedFixedSubMode is FixedSubMode.WorkpieceDirect or FixedSubMode.WorkpieceIndirect)
            {
                if (snap.CarriedWorkpieces.FirstOrDefault(w => w.Id == _selectedWorkpieceId) is { } wp)
                {
                    nm = wp.Name;
                    pose = wp.Pose;
                }
            }
            else if (snap.FixedTools.FirstOrDefault(f => f.Id == _selectedFixedToolId) is { } ft)
            {
                nm = ft.Name;
                pose = ft.Pose;
            }
        }
        else if (SelectedVariant == ExternalCalibVariant.ExternalKinematics)
        {
            if (SelectedExternalSubMode is ExternalSubMode.ExternalTool or ExternalSubMode.ExternalToolNumeric)
            {
                if (snap.ExternalTools.FirstOrDefault(t => t.Id == _selectedExtToolId) is { } et)
                {
                    nm = et.Name;
                    pose = et.Pose;
                }
            }
        }
        else if (SelectedVariant == ExternalCalibVariant.LinearUnit)
        {
            nm = snap.LinearUnit.Name;
            pose = snap.LinearUnit.PoseTfla3;
            _selectedRailSign = snap.LinearUnit.RailSign;
        }

        _numNameInput = nm;
        _measuredNameInput = nm;
        _numXInput = pose[0].ToString("F2", CultureInfo.InvariantCulture);
        _numYInput = pose[1].ToString("F2", CultureInfo.InvariantCulture);
        _numZInput = pose[2].ToString("F2", CultureInfo.InvariantCulture);
        _numAInput = pose[3].ToString("F2", CultureInfo.InvariantCulture);
        _numBInput = pose[4].ToString("F2", CultureInfo.InvariantCulture);
        _numCInput = pose[5].ToString("F2", CultureInfo.InvariantCulture);

        if (snap.PinConfigs.TryGetValue(_selectedRotaryUnitId, out var pinCfg))
        {
            _pinXInput = pinCfg.PinMm[0].ToString("F2", CultureInfo.InvariantCulture);
            _pinYInput = pinCfg.PinMm[1].ToString("F2", CultureInfo.InvariantCulture);
            _pinZInput = pinCfg.PinMm[2].ToString("F2", CultureInfo.InvariantCulture);
        }

        _syncingInputs = false;
    }

    private void RebuildSlotAndSessionCollections(ExternalCalibrationSnapshot snap)
    {
        static void SyncChoices(ObservableCollection<ExternalChoiceOption> target, IReadOnlyList<ExternalChoiceOption> desired)
        {
            if (target.SequenceEqual(desired)) return;
            target.Clear();
            foreach (var d in desired) target.Add(d);
        }

        SyncChoices(FixedToolSlots, snap.FixedTools.Select(f => new ExternalChoiceOption(f.Id, $"#{f.Slot}: {f.Name} ({f.Id})")).ToArray());
        SyncChoices(WorkpieceSlots, snap.CarriedWorkpieces.Select(w => new ExternalChoiceOption(w.Id, $"#{w.Slot}: {w.Name} ({w.Id})")).ToArray());
        SyncChoices(ExternalToolSlots, snap.ExternalTools.Select(e => new ExternalChoiceOption(e.Id, $"#{e.Slot}: {e.Name} ({e.Id})")).ToArray());
        SyncChoices(WristToolOptions, snap.WristTools);

        var stepRows = BuildStepRows(snap.Session);
        if (!SessionStepRows.SequenceEqual(stepRows))
        {
            SessionStepRows.Clear();
            foreach (var r in stepRows) SessionStepRows.Add(r);
        }
    }

    private IReadOnlyList<CaptureStepRowItem> BuildStepRows(ExternalSessionSnapshot? sess)
    {
        string method = sess?.Method ?? ActiveMeasuredMethodCode;
        string[] titles = method switch
        {
            "FIXED_TCP_5D" or "FIXED_TCP_6D" =>
                ["P1: Touch Fixed TCP with wrist ref tool", "P2: Align flange (+X || -Z_FL, +Y || +Y_FL)"],
            "WORKPIECE_DIRECT" =>
                ["P1: Workpiece Origin at Fixed TCP", "P2: Workpiece +X axis at Fixed TCP", "P3: Workpiece XY (+Y) plane at Fixed TCP"],
            "WORKPIECE_INDIRECT" =>
                ["P1: Touch CAD Pt 1 at Fixed TCP", "P2: Touch CAD Pt 2 at Fixed TCP", "P3: Touch CAD Pt 3 at Fixed TCP", "P4: Touch CAD Pt 4 at Fixed TCP"],
            "EXT_ROOT_4PIN" =>
                ["P1: Touch $ETx_TPINFL at posture #1", "P2: Touch $ETx_TPINFL at posture #2", "P3: Touch $ETx_TPINFL at posture #3", "P4: Touch $ETx_TPINFL at posture #4"],
            "EXT_OFFSET_3PT" =>
                ["P1: Ext. Workpiece Origin (nonzero E)", "P2: Ext. Workpiece +X (nonzero E)", "P3: Ext. Workpiece XY +Y (nonzero E)"],
            "EXT_TOOL_5D" or "EXT_TOOL_6D" =>
                ["P1: Touch Ext. Tool tip (nonzero E)", "P2: Align flange to Ext. Tool (nonzero E)"],
            "RAIL_3TOUCH" =>
                ["P1: Rail pos #1 touch fixed world pin", "P2: Rail pos #2 (>=200mm span)", "P3: Rail pos #3 (>=200mm span)"],
            _ => []
        };

        var list = new List<CaptureStepRowItem>(titles.Length);
        int count = sess?.Samples.Count ?? 0;
        for (int i = 0; i < titles.Length; i++)
        {
            if (sess != null && i < count)
            {
                var smp = sess.Samples[i];
                list.Add(new CaptureStepRowItem(
                    i + 1,
                    titles[i],
                    "CAPTURED",
                    string.Create(CultureInfo.InvariantCulture, $"X={smp.Pose[0]:F1} Z={smp.Pose[2]:F1} · E1={smp.ExtAxes[0]:F1}"),
                    true,
                    false));
            }
            else
            {
                bool isNext = sess is { Valid: true } && i == count;
                list.Add(new CaptureStepRowItem(
                    i + 1,
                    titles[i],
                    isNext ? "NEXT" : "PENDING",
                    isNext ? "Ready for Capture" : "—",
                    false,
                    isNext));
            }
        }
        return list;
    }

    private string[][] GetCadRowStrings() =>
    [
        [_cad1X, _cad1Y, _cad1Z],
        [_cad2X, _cad2Y, _cad2Z],
        [_cad3X, _cad3Y, _cad3Z],
        [_cad4X, _cad4Y, _cad4Z]
    ];

    private string WriteGuardReason()
    {
        if (!_runtime.Fresh || _session.Quality != HmiSourceQuality.Valid || _runtime.Facts is not { } f)
            return "Fresh authoritative CORE_SIM connection required";
        if (ConfirmedSnapshot is { Error.Length: > 0 } cs)
            return cs.Error;
        var role = f.TryGetProperty("role", out var r) ? r.GetString() : "";
        var mode = f.TryGetProperty("sim_mode", out var m) ? m.GetString() : "";
        if (role != "Expert" || mode != "T1")
            return "External/Fixed calibration writes require Expert role in T1 mode";
        if (f.TryGetProperty("loaded", out var ld) && ld.ValueKind != System.Text.Json.JsonValueKind.Null)
            return "Deselect active program before modifying External/Fixed calibration data";
        var exec = f.TryGetProperty("execution_state", out var es) ? es.GetString() : "IDLE";
        bool moving = (f.TryGetProperty("worker_active", out var wa) && wa.GetBoolean()) ||
                      (f.TryGetProperty("jog_moving", out var jm) && jm.GetBoolean()) ||
                      (f.TryGetProperty("virtual_enable", out var ve) && ve.GetBoolean()) ||
                      exec is "RUNNING" or "PAUSED" or "STEPPING";
        if (moving)
            return "Stop execution/Jog and release virtual Enable before calibration";
        return "";
    }

    private static string ShortHash(string? rev) =>
        string.IsNullOrEmpty(rev) ? "—" : (rev.Length <= 8 ? rev : rev[..8]);

    private void Notify()
    {
        OnPropertyChanged(string.Empty);
        BeginSessionCommand.NotifyCanExecuteChanged();
        LoadSimSampleCommand.NotifyCanExecuteChanged();
        CapturePointCommand.NotifyCanExecuteChanged();
        RetakePointCommand.NotifyCanExecuteChanged();
        SolveSessionCommand.NotifyCanExecuteChanged();
        CancelSessionCommand.NotifyCanExecuteChanged();
        CommitMeasuredCommand.NotifyCanExecuteChanged();
        SaveNumericCommand.NotifyCanExecuteChanged();
        SavePinCommand.NotifyCanExecuteChanged();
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
