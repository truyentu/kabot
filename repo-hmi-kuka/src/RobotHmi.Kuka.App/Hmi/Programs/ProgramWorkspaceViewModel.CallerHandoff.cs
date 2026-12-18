namespace RobotController.UI.Hmi.Programs;

/// <summary>Read-only Caller Stack -> Editor handoff (KSS 8.3 §13.2, 0 IPC).</summary>
public partial class ProgramWorkspaceViewModel
{
    public void InspectCallerFrameReadOnly(string moduleOrRoutine, int lineNo)
    {
        var safeLine = Math.Max(1, lineNo);
        var cleanMod = moduleOrRoutine.Replace("/R1/", "", StringComparison.OrdinalIgnoreCase).Trim();
        var loadedMod = _runtime.Facts is { } f
            && f.TryGetProperty("loaded", out var ld)
            && ld.ValueKind == System.Text.Json.JsonValueKind.Object
            && ld.TryGetProperty("program_id", out var pid)
            ? pid.GetString()
            : null;
        if (Document == null || Document.Dirty == false)
        {
            var match = Modules.FirstOrDefault(m =>
                    string.Equals(m.ModuleId, cleanMod, StringComparison.OrdinalIgnoreCase) ||
                    string.Equals(m.Name, cleanMod, StringComparison.OrdinalIgnoreCase))
                ?? (loadedMod != null
                    ? Modules.FirstOrDefault(m =>
                        string.Equals(m.ModuleId, loadedMod, StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(m.Name, loadedMod, StringComparison.OrdinalIgnoreCase))
                    : null);
            if (match != null && Document?.Saved.ModuleId != match.ModuleId)
                ShowDocument(match);
        }
        EditorFileKind = ProgramFileKind.Source;
        EditorSelected = true;
        FormOpen = false;
        CaretLine = safeLine;
        Notice = $"Caller stack frame {moduleOrRoutine}:{safeLine} (read-only · 0 IPC)";
        Refresh();
    }
}
