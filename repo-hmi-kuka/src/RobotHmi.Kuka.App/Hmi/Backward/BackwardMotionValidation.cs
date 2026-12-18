using System.Globalization;

namespace RobotController.UI.Hmi.Backward;

public static class BackwardMotionValidation
{
    public const int MinMovements = 0;
    public const int MaxMovements = 60;
    public const int DefaultMovements = 30;

    public static IReadOnlyList<BackwardValidationError> ValidateDraft(
        bool enable,
        string? movementsText,
        bool backwardWarning,
        out int parsedMovements)
    {
        _ = enable;
        _ = backwardWarning;
        parsedMovements = DefaultMovements;

        var trimmed = (movementsText ?? "").Trim();
        if (string.IsNullOrEmpty(trimmed) ||
            !int.TryParse(trimmed, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out var val) ||
            val < MinMovements || val > MaxMovements)
        {
            return
            [
                new BackwardValidationError(
                    "movements",
                    "MOVEMENTS must be an integer in 0..60 (no silent clamping; 0 = zero buffered motions).")
            ];
        }

        parsedMovements = val;
        return [];
    }

    public static string FormatKrcXmlPreview(bool enable, int movements, bool backwardWarning) =>
        $"<BACKWARD_STEP ENABLE=\"{(enable ? "true" : "false")}\" MOVEMENTS=\"{movements}\" BACKWARD_WARNING=\"{(backwardWarning ? "true" : "false")}\"/>";
}
