using System.Globalization;

namespace RobotController.UI.Hmi.Load;

public static class LoadLongTextValidation
{
    public const int MaxFileNameLength = 64;

    private static readonly string[] ForbiddenSuffixes = [".csv", ".txt", ".en", ".de", ".vi", ".all"];

    public static bool TryParseFinite(string? raw, out double value)
    {
        value = double.NaN;
        if (string.IsNullOrWhiteSpace(raw)) return false;
        var trimmed = raw.Trim();
        if (trimmed is "—" or "-") return false;
        if (!double.TryParse(trimmed, NumberStyles.Float, CultureInfo.InvariantCulture, out var parsed))
            return false;
        if (!double.IsFinite(parsed)) return false;
        value = parsed;
        return true;
    }

    public static IReadOnlyList<LoadValidationError> ValidateLoadInputs(
        string? mass, string? cogX, string? cogY, string? cogZ,
        string? a, string? b, string? c,
        string? jx, string? jy, string? jz,
        out LoadInertiaValues? parsed)
    {
        parsed = null;
        var errors = new List<LoadValidationError>();

        double CheckNonNeg(string field, string? raw, string label)
        {
            if (!TryParseFinite(raw, out var val))
            {
                errors.Add(new(field, $"{label} must be a finite number (UNSET '—' not allowed on save)"));
                return double.NaN;
            }
            if (val < 0.0)
            {
                errors.Add(new(field, $"{label} must be >= 0 (no silent clamping)"));
                return double.NaN;
            }
            return val;
        }

        double CheckFinite(string field, string? raw, string label)
        {
            if (!TryParseFinite(raw, out var val))
            {
                errors.Add(new(field, $"{label} must be a finite number"));
                return double.NaN;
            }
            return val;
        }

        var mv = CheckNonNeg("M", mass, "Mass M [kg]");
        var xv = CheckFinite("X", cogX, "CoG X [mm]");
        var yv = CheckFinite("Y", cogY, "CoG Y [mm]");
        var zv = CheckFinite("Z", cogZ, "CoG Z [mm]");
        var av = CheckFinite("A", a, "Principal Inertia A [deg]");
        var bv = CheckFinite("B", b, "Principal Inertia B [deg]");
        var cv = CheckFinite("C", c, "Principal Inertia C [deg]");
        var jxv = CheckNonNeg("JX", jx, "Inertia JX [kg*m^2]");
        var jyv = CheckNonNeg("JY", jy, "Inertia JY [kg*m^2]");
        var jzv = CheckNonNeg("JZ", jz, "Inertia JZ [kg*m^2]");

        if (errors.Count == 0)
        {
            parsed = new LoadInertiaValues(mv, xv, yv, zv, av, bv, cv, jxv, jyv, jzv);
        }
        return errors;
    }

    public static bool IsValidReaction(string? reaction) =>
        reaction is "#NONE" or "#WARNONLY" or "#STOPROBOT";

    public static string ValidateFileName(string? fileName)
    {
        if (string.IsNullOrWhiteSpace(fileName))
            return "File name is required (without language or extension suffix)";
        var trimmed = fileName.Trim();
        if (trimmed.Length > MaxFileNameLength)
            return "File name exceeds 64 characters";
        if (trimmed.Contains("..", StringComparison.Ordinal) ||
            trimmed.Contains('/') || trimmed.Contains('\\') || trimmed.Contains(':'))
            return "Path traversal and directory separators are forbidden outside sandbox exchange/";
        if (trimmed.StartsWith('.') || trimmed.EndsWith('.'))
            return "File name cannot start or end with a dot";
        foreach (var ch in trimmed)
        {
            var ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                     (ch >= '0' && ch <= '9') || ch is '_' or '-' or '.';
            if (!ok)
                return "File name allows only ASCII letters, digits, '_', '-', and '.'";
        }
        foreach (var suffix in ForbiddenSuffixes)
        {
            if (trimmed.EndsWith(suffix, StringComparison.OrdinalIgnoreCase))
                return "Provide file name without language/format suffix (suffix is appended automatically)";
        }
        return "";
    }

    public static string DeriveFullFileName(string? fileName, string language, string format)
    {
        var stem = string.IsNullOrWhiteSpace(fileName) ? "<file_name>" : fileName.Trim();
        return $"exchange/{stem}.{language}.{format}";
    }
}
