using System.Text.RegularExpressions;
using RobotController.UI.Hmi.Logbook;

namespace RobotController.UI.Hmi.Support;

public static class SupportBundleValidation
{
    public static ValidationResult ValidateSafeBundleLabel(string label)
    {
        if (string.IsNullOrEmpty(label) || label.Length < 1 || label.Length > 48)
            return new(false, "Bundle label must be 1..48 characters");
        if (!Regex.IsMatch(label, @"^[A-Za-z0-9_-]+$"))
            return new(false,
                "Bundle label permits only [A-Za-z0-9_-] (path separators forbidden)");
        return new(true, null);
    }
}
