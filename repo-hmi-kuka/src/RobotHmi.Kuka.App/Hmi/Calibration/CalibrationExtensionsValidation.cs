using System.Globalization;

namespace RobotController.UI.Hmi.Calibration;

public static class CalibrationExtensionsValidation
{
    public const double DefaultMinToolDistanceMm = 8.0;
    public const double DefaultMinBaseDistanceMm = 50.0;
    public const double DefaultMinAngleDeg = 2.5;
    public const double DefaultMaxErrorMm = 5.0;

    public const double DistanceMinMm = 0.0;
    public const double DistanceMaxMm = 200.0;
    public const double AngleMinDeg = 0.0;
    public const double AngleMaxDeg = 360.0;

    public static bool TryParseFinite(string? raw, out double value)
    {
        value = 0;
        if (string.IsNullOrWhiteSpace(raw)) return false;
        return double.TryParse(raw.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out value) &&
               double.IsFinite(value);
    }

    public static IReadOnlyList<CalibrationExtValidationError> ValidateTolerances(
        string? minToolRaw,
        string? minBaseRaw,
        string? minAngleRaw,
        string? maxErrorRaw,
        out CalibrationToleranceValues? parsed)
    {
        parsed = null;
        var errors = new List<CalibrationExtValidationError>();

        double minTool = 0, minBase = 0, minAngle = 0, maxError = 0;

        if (!TryParseFinite(minToolRaw, out minTool))
            errors.Add(new("Minimum Distance (TOOL)", "Must be a finite number (use '.' decimal)"));
        else if (minTool < DistanceMinMm || minTool > DistanceMaxMm)
            errors.Add(new("Minimum Distance (TOOL)", $"Must be within {DistanceMinMm:0}..{DistanceMaxMm:0} mm (no clamping)"));

        if (!TryParseFinite(minBaseRaw, out minBase))
            errors.Add(new("Minimum Distance (BASE)", "Must be a finite number (use '.' decimal)"));
        else if (minBase < DistanceMinMm || minBase > DistanceMaxMm)
            errors.Add(new("Minimum Distance (BASE)", $"Must be within {DistanceMinMm:0}..{DistanceMaxMm:0} mm (no clamping)"));

        if (!TryParseFinite(minAngleRaw, out minAngle))
            errors.Add(new("Minimum Angle", "Must be a finite number (use '.' decimal)"));
        else if (minAngle < AngleMinDeg || minAngle > AngleMaxDeg)
            errors.Add(new("Minimum Angle", $"Must be within {AngleMinDeg:0}..{AngleMaxDeg:0} deg (no clamping)"));

        if (!TryParseFinite(maxErrorRaw, out maxError))
            errors.Add(new("Maximum error", "Must be a finite number (use '.' decimal)"));
        else if (maxError < DistanceMinMm || maxError > DistanceMaxMm)
            errors.Add(new("Maximum error", $"Must be within {DistanceMinMm:0}..{DistanceMaxMm:0} mm (no clamping)"));

        if (errors.Count == 0)
            parsed = new CalibrationToleranceValues(minTool, minBase, minAngle, maxError);

        return errors;
    }

    public static CalibrationToleranceValues DefaultTolerances() =>
        new(DefaultMinToolDistanceMm, DefaultMinBaseDistanceMm, DefaultMinAngleDeg, DefaultMaxErrorMm);
}
