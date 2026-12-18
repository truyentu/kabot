namespace RobotController.UI.Hmi.Logbook;

public readonly record struct ValidationResult(bool Ok, string? Error);

public static class LogbookV2Validation
{
    public static ValidationResult ValidateExportFilename(string filename)
    {
        if (string.IsNullOrEmpty(filename) || filename.Length < 5 || filename.Length > 128)
            return new(false, "Invalid export filename length (must end with .txt)");
        if (filename.Contains(".."))
            return new(false, "Path traversal is forbidden in export filename");
        foreach (var ch in filename)
        {
            if (ch < 0x20 || "/\\:<>\"|?*".IndexOf(ch) >= 0)
                return new(false,
                    "Export filename must be a plain file name without directory separators");
        }
        if (!filename.EndsWith(".txt", StringComparison.OrdinalIgnoreCase))
            return new(false, "Export filename must have .txt extension");
        return new(true, null);
    }

    public static ValidationResult ValidateMaxEntries(int value)
    {
        if (value < 10 || value > 10000)
            return new(false, "Max entries must be between 10 and 10000");
        return new(true, null);
    }
}
