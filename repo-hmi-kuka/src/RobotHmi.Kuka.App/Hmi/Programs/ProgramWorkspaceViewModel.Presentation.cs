using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;

namespace RobotController.UI.Hmi.Programs;

public partial class ProgramWorkspaceViewModel
{
    [ObservableProperty] private bool _commandsOpen;
    [RelayCommand] private void OpenCommands() => CommandsOpen = true;

    public string EditorPath => IsSpsEditorMode
        ? @"SIM:\R1\SYSTEM\SPS.SUB"
        : InterpreterVar == 0
            ? @"SIM:\R1\SYSTEM\SPS.SUB ($INTERPRETER=0)"
            : Document is { } d
                ? $@"SIM:\R1\PROGRAM\{d.Saved.Name}.{(EditorFileKind == ProgramFileKind.Data ? "DAT" : "SRC")}"
                : "—";

    public string CaretText => $"Ln {CaretLine}";

    public string EditorPointerText => IsSpsEditorMode
        ? "FOLD-LOCK"
        : InterpreterVar == 0
            ? "READ-ONLY"
            : EditorSelected ? "↔" : "";

    public string MotionDataLabel => MotionKind == "LIN" ? "CPDAT1" : "PDAT1";

    partial void OnMotionKindChanged(string value)
    {
        OnPropertyChanged(nameof(MotionDataLabel));
        OnPropertyChanged(nameof(SpeedUnit));
    }

    partial void OnCaretLineChanged(int value) => OnPropertyChanged(nameof(CaretText));

    private string ExecutionFact(string key) =>
        _runtime.Fresh && _runtime.Facts is { } f && f.TryGetProperty(key, out var value)
            ? value.ToString()
            : "—";

    public string ExecutionContextText => _isBackwardModeActive
        ? $"Editor · SIM · {ExecutionFact("sim_mode")} / {ExecutionFact("role")} · #BSTEP (250 ms · CD=OFF)"
        : $"Editor · SIM · {ExecutionFact("sim_mode")} / {ExecutionFact("role")}";

    public string ExecutionStateText
    {
        get
        {
            if (!_runtime.Fresh || _runtime.Facts is not { } f) return "UNKNOWN";
            var state = ExecutionFact("execution_state");
            if (state != "IDLE") return state;
            return f.TryGetProperty("loaded_usable", out var usable) && usable.ValueKind == JsonValueKind.True
                ? "READY"
                : f.TryGetProperty("loaded", out var loaded) && loaded.ValueKind == JsonValueKind.Object
                    ? "RESELECT REQUIRED"
                    : "NO PROGRAM";
        }
    }

    public string ExecutionStateBrush => ExecutionStateText switch
    {
        "READY" => "#FFDD35",
        "RUNNING" or "STEPPING" => "#64EA42",
        "PAUSED" or "STOPPED" => "#EB2222",
        "COMPLETED" => "#181818",
        "ERROR" => "#AC1F19",
        _ => "#777777"
    };

    public string ExecutionPhaseCode =>
        !string.IsNullOrEmpty(_backwardPhaseOverride)
            ? _backwardPhaseOverride
            : ExecutionPhaseText;

    public string ExecutionPhaseText => _backwardPhaseOverride switch
    {
        "BWD_APPROACHING" => "Backward approaching (Fig. 8-7)",
        "BWD_REACHED" => "Backward exact stop (Fig. 8-8)",
        "BWD_AUX_APPROACHING" => "Backward aux approaching (Fig. 8-9)",
        "BWD_AUX_REACHED" => "Backward aux reached (Fig. 8-10)",
        _ => ExecutionFact("phase") switch
        {
            "APPROACHING" => "Approaching point",
            "REACHED" => "Point reached",
            "NONE" or "IDLE" => "Control record",
            _ => "Phase UNKNOWN"
        }
    };

    public string ExecutionMessage => _backwardWarningLatched
        ? "Caution! Robot is moving backwards. (Acknowledge warning first, then press Start backwards again)"
        : _backwardBcoCompletedBanner
            ? "Programmed path reached (BCO) — release & press Start backwards again to step back."
            : _isBackwardModeActive && Notice.Contains("8.12.2.4", StringComparison.Ordinal)
                ? Notice
                : ExecutionStateText switch
            {
                "UNKNOWN" => "Source UNKNOWN — Start unavailable. Explicit fresh feedback required.",
                "NO PROGRAM" => "No program selected.",
                "RESELECT REQUIRED" => "Loaded context changed. Select a saved revision explicitly.",
                "COMPLETED" => "Program completed · END",
                "STOPPING" => "Stop requested — waiting for terminal feedback.",
                "ERROR" => $"Program error · {ExecutionFact("execution_error")}",
                _ => $"Program SIM · {ExecutionStateText}"
            };

    public string ExecutionProgramText => Document?.Loaded is { } loaded
        ? $"{Document.Saved.Name}.SRC · Selected · saved r{Document.Saved.Revision} / loaded r{loaded.Revision}"
        : "No local selected program";

    internal bool MatchingMonitor
    {
        get
        {
            if (!_runtime.Fresh || _runtime.Facts is not { } f || Document?.Loaded is not { } artifact ||
                !f.TryGetProperty("loaded", out var loaded) || loaded.ValueKind != JsonValueKind.Object)
                return false;
            bool Matches(string key, string? expected) =>
                expected != null && loaded.TryGetProperty(key, out var value)
                && value.ValueKind == JsonValueKind.String && value.GetString() == expected;
            return Matches("loaded_token", Document.LoadedToken)
                   && Matches("program_id", artifact.ModuleId)
                   && Matches("source_sha256", artifact.Sha256)
                   && loaded.TryGetProperty("saved_revision", out var revision)
                   && revision.TryGetInt64(out var number) && number == artifact.Revision;
        }
    }

    public int ExecutionMonitorLine => _backwardPointerLineOverride > 0
        ? _backwardPointerLineOverride
        : MatchingMonitor && _runtime.Facts is { } f
            ? Document!.Loaded!.Map.FirstOrDefault(
                m => m.MergedLine == f.GetProperty("current_line").GetInt32()
                     && m.File.EndsWith(".src", StringComparison.OrdinalIgnoreCase))?.OriginalLine ?? 0
            : 0;

    private ProgramSourceArtifact? _monitorArtifact;
    private string _monitorText = "";

    public string ExecutionMonitorText
    {
        get
        {
            if (_runtime.Fresh && !MatchingMonitor) return "";
            var artifact = Document?.Loaded;
            if (ReferenceEquals(artifact, _monitorArtifact)) return _monitorText;
            _monitorArtifact = artifact;
            if (artifact == null) return _monitorText = "";
            var lines = artifact.Source.Split('\n');
            return _monitorText = string.Join(
                "\n",
                artifact.Map
                    .Where(m => m.File.EndsWith(".src", StringComparison.OrdinalIgnoreCase))
                    .OrderBy(m => m.OriginalLine)
                    .Select(m => lines[m.MergedLine - 1]));
        }
    }

    public string ExecutionCaption =>
        $"Block {(ExecutionMonitorLine > 0 ? ExecutionMonitorLine.ToString() : "—")} · {ExecutionPhaseText} · Caret {CaretLine} (independent)";

    public string ExecutionDetails =>
        $"{ExecutionProgramText}\n{Notice}\nT1: Enable + hold Start / Start backwards (#BSTEP 250ms). AUT Go: press Start.\n{ExecutionPhaseText}";

    private void RefreshPresentation()
    {
        string[] props =
        [
            nameof(EditorPath),
            nameof(CaretText),
            nameof(EditorPointerText),
            nameof(ExecutionContextText),
            nameof(ExecutionStateText),
            nameof(ExecutionStateBrush),
            nameof(ExecutionPhaseCode),
            nameof(ExecutionPhaseText),
            nameof(ExecutionMessage),
            nameof(ExecutionProgramText),
            nameof(ExecutionMonitorLine),
            nameof(ExecutionMonitorText),
            nameof(ExecutionCaption),
            nameof(ExecutionDetails),
            nameof(BackwardStatusSummary),
            nameof(BackwardWarningLatched),
            nameof(BackwardBcoCompletedBanner),
            nameof(IsBackwardModeActive),
            nameof(RunModeText)
        ];
        foreach (var property in props) OnPropertyChanged(property);
    }
}
