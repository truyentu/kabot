using System.Collections.Immutable;
using System.Globalization;
using System.Text.Json;
using System.Text.Json.Nodes;
using CommunityToolkit.Mvvm.ComponentModel;

namespace RobotController.UI.Hmi.Calibration;

public enum CalibrationExtVariant
{
    Tolerances,
    AbcWorld,
    Abc2Point,
    XyzReference,
    BaseIndirect
}

public enum CalibrationExtEditState
{
    Draft,
    Validated,
    Requested,
    Accepted,
    Complete,
    Rejected,
    Unknown
}

public sealed record CalibrationExtValidationError(string Field, string Message);

public sealed record CalibrationToleranceValues(
    double MinToolDistanceMm,
    double MinBaseDistanceMm,
    double MinAngleDeg,
    double MaxErrorMm);

public sealed record CalibrationPolicyCapabilities(
    bool ConfigSimOnly,
    bool PhysicalMetrologyCertified,
    bool FixedToolSupported,
    bool RailRobrootSupported,
    bool MeasuredRootSupported,
    bool ExternalToolSupported,
    bool NonzeroECaptureSupported,
    bool LegacySixPointAliased,
    bool LegacyFourPointAliased);

public sealed record CalibrationPolicySnapshot(
    string Adapter,
    bool Initialized,
    string Error,
    long Version,
    string Revision,
    CalibrationToleranceValues Tolerances,
    CalibrationToleranceValues Defaults,
    double DistanceMinMm,
    double DistanceMaxMm,
    double AngleMinDeg,
    double AngleMaxDeg,
    CalibrationPolicyCapabilities Capabilities)
{
    public static CalibrationPolicySnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("calibration_policy", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var rev = root.GetProperty("revision").GetString() ?? "";
            if (rev.Length != 64 || !rev.All(Uri.IsHexDigit)) return null;
            var tol = ReadValues(root.GetProperty("tolerances"));
            var def = ReadValues(root.GetProperty("defaults"));
            if (tol == null || def == null) return null;
            var rng = root.GetProperty("ranges");
            var cap = root.GetProperty("capabilities");
            return new CalibrationPolicySnapshot(
                root.TryGetProperty("adapter", out var ad) ? ad.GetString() ?? "CONFIG_SIM" : "CONFIG_SIM",
                root.TryGetProperty("initialized", out var init) && init.GetBoolean(),
                root.TryGetProperty("error", out var err) ? err.GetString() ?? "" : "",
                root.GetProperty("version").GetInt64(),
                rev,
                tol,
                def,
                rng.GetProperty("distance_min_mm").GetDouble(),
                rng.GetProperty("distance_max_mm").GetDouble(),
                rng.GetProperty("angle_min_deg").GetDouble(),
                rng.GetProperty("angle_max_deg").GetDouble(),
                new CalibrationPolicyCapabilities(
                    cap.TryGetProperty("config_sim_only", out var c1) && c1.GetBoolean(),
                    cap.TryGetProperty("physical_metrology_certified", out var c2) && c2.GetBoolean(),
                    cap.TryGetProperty("fixed_tool_supported", out var c3) && c3.GetBoolean(),
                    cap.TryGetProperty("rail_robroot_supported", out var c4) && c4.GetBoolean(),
                    cap.TryGetProperty("measured_root_supported", out var c5) && c5.GetBoolean(),
                    cap.TryGetProperty("external_tool_supported", out var c6) && c6.GetBoolean(),
                    cap.TryGetProperty("nonzero_e_capture_supported", out var c7) && c7.GetBoolean(),
                    cap.TryGetProperty("legacy_six_point_aliased", out var c8) && c8.GetBoolean(),
                    cap.TryGetProperty("legacy_four_point_aliased", out var c9) && c9.GetBoolean()));
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }

    private static CalibrationToleranceValues? ReadValues(JsonElement el)
    {
        if (el.ValueKind != JsonValueKind.Object) return null;
        var a = el.GetProperty("min_tool_distance_mm").GetDouble();
        var b = el.GetProperty("min_base_distance_mm").GetDouble();
        var c = el.GetProperty("min_angle_deg").GetDouble();
        var d = el.GetProperty("max_error_mm").GetDouble();
        if (!double.IsFinite(a) || !double.IsFinite(b) || !double.IsFinite(c) || !double.IsFinite(d))
            return null;
        return new(a, b, c, d);
    }
}

public sealed record CalibrationFrameOption(
    string Id,
    string Name,
    string Revision,
    string Provenance,
    double X,
    double Y,
    double Z,
    double A,
    double B,
    double C,
    bool XyzKnown,
    bool AbcKnown)
{
    public string DisplayLabel => $"{Name} [{Id}]";
    public string ShortRevision => Revision.Length > 10 ? Revision[..10] : Revision;
    public string XyzText => XyzKnown ? $"{X:0.##} / {Y:0.##} / {Z:0.##}" : "— / — / —";
    public string AbcText => AbcKnown ? $"{A:0.##} / {B:0.##} / {C:0.##}" : "— / — / —";
}

public sealed class IndirectCadPointRow : ObservableObject
{
    private readonly Action _onEdited;
    private string _xInput;
    private string _yInput;
    private string _zInput;
    private bool _captured;
    private double? _errorMm;
    private bool _failed;

    public IndirectCadPointRow(int index, double x, double y, double z, Action onEdited)
    {
        Index = index;
        _onEdited = onEdited;
        _xInput = x.ToString("0.##", CultureInfo.InvariantCulture);
        _yInput = y.ToString("0.##", CultureInfo.InvariantCulture);
        _zInput = z.ToString("0.##", CultureInfo.InvariantCulture);
    }

    public int Index { get; }
    public string Label => $"P{Index + 1}";

    public string XInput
    {
        get => _xInput;
        set { if (SetProperty(ref _xInput, value)) _onEdited(); }
    }

    public string YInput
    {
        get => _yInput;
        set { if (SetProperty(ref _yInput, value)) _onEdited(); }
    }

    public string ZInput
    {
        get => _zInput;
        set { if (SetProperty(ref _zInput, value)) _onEdited(); }
    }

    public bool Captured
    {
        get => _captured;
        set
        {
            if (SetProperty(ref _captured, value))
            {
                OnPropertyChanged(nameof(StatusText));
                OnPropertyChanged(nameof(IsEditable));
            }
        }
    }

    public bool IsEditable => !Captured;

    public double? ErrorMm
    {
        get => _errorMm;
        set { if (SetProperty(ref _errorMm, value)) OnPropertyChanged(nameof(ErrorText)); }
    }

    public bool Failed
    {
        get => _failed;
        set { if (SetProperty(ref _failed, value)) OnPropertyChanged(nameof(StatusText)); }
    }

    public string ErrorText => ErrorMm is { } e ? e.ToString("0.###", CultureInfo.InvariantCulture) : "—";
    public string StatusText => Failed ? "FAIL" : Captured ? "ACK" : "WAIT";

    public bool TryParse(out double[] xyz)
    {
        if (CalibrationExtensionsValidation.TryParseFinite(XInput, out var x) &&
            CalibrationExtensionsValidation.TryParseFinite(YInput, out var y) &&
            CalibrationExtensionsValidation.TryParseFinite(ZInput, out var z))
        {
            xyz = [x, y, z];
            return true;
        }
        xyz = [];
        return false;
    }
}

public static class CalibrationExtensionsDocuments
{
    public static JsonElement Tolerances(CalibrationToleranceValues v)
    {
        var obj = new JsonObject
        {
            ["min_tool_distance_mm"] = v.MinToolDistanceMm,
            ["min_base_distance_mm"] = v.MinBaseDistanceMm,
            ["min_angle_deg"] = v.MinAngleDeg,
            ["max_error_mm"] = v.MaxErrorMm
        };
        return JsonDocument.Parse(obj.ToJsonString()).RootElement.Clone();
    }

    public static bool Matches(CalibrationToleranceValues a, CalibrationToleranceValues b) =>
        Math.Abs(a.MinToolDistanceMm - b.MinToolDistanceMm) < 1e-9 &&
        Math.Abs(a.MinBaseDistanceMm - b.MinBaseDistanceMm) < 1e-9 &&
        Math.Abs(a.MinAngleDeg - b.MinAngleDeg) < 1e-9 &&
        Math.Abs(a.MaxErrorMm - b.MaxErrorMm) < 1e-9;
}
