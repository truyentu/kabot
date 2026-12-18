using System.Collections.Immutable;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;

namespace RobotController.UI.Hmi.Commissioning;

public enum CommissioningVariant { Limits, Mastering, Reference, Unmaster }
public enum CommissioningQuality { Valid, Unknown }
public enum CommissioningEditState { Draft, Validated, Requested, Accepted, Complete, Unknown, Rejected }

public sealed record AxisLimitInfo(
    string Name,
    int Slot,
    string Type,
    string Unit,
    string SourceScope,
    double MechMin,
    double MechMax,
    double Negative,
    double Positive,
    double Current);

public sealed record AutoExtremaEntry(
    string Name,
    int Slot,
    string Unit,
    double Min,
    double Max,
    double Current);

public sealed record AutoDetectionSnapshot(
    string State,
    long SampleTicks,
    long MotionTicks,
    long CompletedRuns,
    ImmutableArray<string> ObservedPrograms,
    ImmutableArray<AutoExtremaEntry> RunningExtrema,
    ImmutableArray<AutoExtremaEntry> DraftFromEnd);

public sealed record MasteringAxisInfo(
    string Name,
    int Slot,
    string Type,
    string Unit,
    string SourceScope,
    string State,
    string Provenance,
    string CascadeParent);

public sealed record UnmasterAuditEntry(
    int Seq,
    string Axis,
    ImmutableArray<string> CascadedAxes,
    bool LimitsKeptActive,
    bool ZeroMotion,
    string Role,
    string Mode);

public sealed record CommissioningCapabilities(
    bool EmdConnected,
    string EmdRangeState,
    string EmdRangeFigureLabel,
    string EmdRangeTableLabel,
    bool SemdAvailable,
    bool MemdAvailable,
    bool DialAvailable,
    bool X32EthercatAvailable,
    bool MamesHardwareVerified,
    bool A6LineMarkApplicable,
    double? LoadOffsetDeviationDeg,
    double? LoadOffsetDeviationInc,
    bool LegacyHomingIgnored,
    bool PoseValidSeparateFromMastering,
    bool SoftwareLimitsStayActiveWhenUnmastered,
    bool StartupSafetyBypassAvailable,
    bool ProfisafeAvailable);

public sealed record CommissioningSnapshot(
    string ModelId,
    bool PoseValid,
    string LimitsRevision,
    string MasteringRevision,
    bool SoftwareLimitsActive,
    bool SoftwareLimitsSafetyRated,
    ImmutableArray<AxisLimitInfo> LimitsAxes,
    AutoDetectionSnapshot AutoDetection,
    ImmutableArray<MasteringAxisInfo> MasteringAxes,
    ImmutableArray<UnmasterAuditEntry> AuditLog,
    CommissioningCapabilities Capabilities,
    CommissioningQuality Quality,
    string Error)
{
    public string Revision(string domain) => domain switch
    {
        "limits" => LimitsRevision,
        "mastering" => MasteringRevision,
        _ => throw new ArgumentException("Unknown commissioning domain: " + domain)
    };
}

public sealed record CommissioningValidationError(string Field, string Message);

public sealed record AxisLimitCandidate(string Name, string Unit, double Negative, double Positive);

public sealed class AxisLimitRowModel : ObservableObject
{
    private readonly Action<AxisLimitRowModel> _onEdited;
    private string _negativeInput;
    private string _positiveInput;
    private string _currentCaption;
    private string _minCaption;
    private string _maxCaption;
    private bool _isDirty;
    private bool _hasError;
    private bool _isAutoRunning;

    public AxisLimitRowModel(AxisLimitInfo info, Action<AxisLimitRowModel> onEdited)
    {
        _onEdited = onEdited;
        Name = info.Name;
        Slot = info.Slot;
        Unit = info.Unit;
        SourceScope = info.SourceScope;
        MechMin = info.MechMin;
        MechMax = info.MechMax;
        _negativeInput = info.Negative.ToString("0.##", System.Globalization.CultureInfo.InvariantCulture);
        _positiveInput = info.Positive.ToString("0.##", System.Globalization.CultureInfo.InvariantCulture);
        _currentCaption = info.Current.ToString("0.00", System.Globalization.CultureInfo.InvariantCulture);
        _minCaption = _currentCaption;
        _maxCaption = _currentCaption;
    }

    public string Name { get; }
    public int Slot { get; }
    public string Unit { get; }
    public string SourceScope { get; }
    public double MechMin { get; }
    public double MechMax { get; }
    public string AxisCaption => $"{Name} [{(Unit == "deg" ? "°" : Unit)}]";
    public string MechBoundCaption => Slot >= 6
        ? $"{SourceScope.Replace("STATION_R09:", "")} [{MechMin:0}, {MechMax:0}]"
        : $"[{MechMin:0}, {MechMax:0}]";
    public bool IsExternal => Slot >= 6;

    public string NegativeInput
    {
        get => _negativeInput;
        set
        {
            if (_negativeInput == value) return;
            _negativeInput = value;
            OnPropertyChanged();
            _onEdited(this);
        }
    }

    public string PositiveInput
    {
        get => _positiveInput;
        set
        {
            if (_positiveInput == value) return;
            _positiveInput = value;
            OnPropertyChanged();
            _onEdited(this);
        }
    }

    public void SetDraftSilent(string neg, string pos, bool dirty)
    {
        _negativeInput = neg;
        _positiveInput = pos;
        _isDirty = dirty;
        OnPropertyChanged(nameof(NegativeInput));
        OnPropertyChanged(nameof(PositiveInput));
        OnPropertyChanged(nameof(IsDirty));
    }

    public string CurrentCaption
    {
        get => _currentCaption;
        set => SetProperty(ref _currentCaption, value);
    }

    public string MinCaption
    {
        get => _minCaption;
        set => SetProperty(ref _minCaption, value);
    }

    public string MaxCaption
    {
        get => _maxCaption;
        set => SetProperty(ref _maxCaption, value);
    }

    public bool IsDirty
    {
        get => _isDirty;
        set => SetProperty(ref _isDirty, value);
    }

    public bool HasError
    {
        get => _hasError;
        set => SetProperty(ref _hasError, value);
    }

    public bool IsAutoRunning
    {
        get => _isAutoRunning;
        set => SetProperty(ref _isAutoRunning, value);
    }
}

public sealed record MasteringAxisDisplayRow(
    string Name,
    string DisplayLabel,
    string State,
    string SourceCaption,
    string CascadeCaption,
    string LimitsCaption,
    bool IsExternal,
    bool IsSelected,
    bool IsCascaded,
    bool IsInvalidated);

public static class CommissioningDocuments
{
    public static JsonElement Limits(IEnumerable<AxisLimitCandidate> axes) =>
        JsonSerializer.SerializeToElement(
            axes.Select(a => new
            {
                name = a.Name,
                unit = a.Unit,
                negative = a.Negative,
                positive = a.Positive
            }));

    public static JsonElement LimitsEvidence(CommissioningSnapshot snapshot) =>
        Limits(snapshot.LimitsAxes.Select(a => new AxisLimitCandidate(a.Name, a.Unit, a.Negative, a.Positive)));

    public static JsonElement UnmasterTarget(string axis, IReadOnlyList<string> cascadedAxes) =>
        JsonSerializer.SerializeToElement(new
        {
            axis,
            cascaded = cascadedAxes
        });

    public static JsonElement UnmasterEvidence(CommissioningSnapshot snapshot, string axis, IReadOnlyList<string> cascadedAxes)
    {
        var primary = snapshot.MasteringAxes.FirstOrDefault(a => a.Name == axis);
        var okPrimary = primary?.State == "INVALIDATED_UNMASTER";
        var okCascaded = cascadedAxes.All(c =>
            snapshot.MasteringAxes.FirstOrDefault(a => a.Name == c) is { State: "INVALIDATED_CASCADE" } m &&
            m.CascadeParent == axis);
        return JsonSerializer.SerializeToElement(new
        {
            axis = okPrimary ? axis : "",
            cascaded = okCascaded ? cascadedAxes : Array.Empty<string>()
        });
    }
}
