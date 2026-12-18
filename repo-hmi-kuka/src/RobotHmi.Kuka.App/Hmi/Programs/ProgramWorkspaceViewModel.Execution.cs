using System.Text.Json;
using System.Text.RegularExpressions;
using CommunityToolkit.Mvvm.Input;

namespace RobotController.UI.Hmi.Programs;

public partial class ProgramWorkspaceViewModel
{
    public bool CanDeselect =>
        _runtime.Fresh && _runtime.Facts is { } f
        && f.GetProperty("loaded").ValueKind == JsonValueKind.Object
        && !f.GetProperty("worker_active").GetBoolean()
        && !f.GetProperty("jog_moving").GetBoolean()
        && !VirtualEnable
        && f.GetProperty("execution_state").GetString() is "IDLE" or "STOPPED" or "COMPLETED" or "ERROR"
        && !FormOpen && !ResetPending;

    [RelayCommand(CanExecute = nameof(CanDeselect))]
    private async Task DeselectAsync() => await GuardAsync(async () =>
    {
        await _runtime.SendAsync("DESELECT", new()
        {
            ["loaded_token"] = _runtime.Facts!.Value.GetProperty("loaded").GetProperty("loaded_token").GetString()
        });
        if (!_runtime.Fresh || _runtime.Facts is not { } f
            || f.GetProperty("loaded").ValueKind != JsonValueKind.Null
            || f.GetProperty("loaded_usable").GetBoolean())
            throw new InvalidOperationException("Deselect accepted; readback UNKNOWN");
        Document?.InvalidateLoaded();
        EditorSelected = false;
        ClearBackwardTraceSilently("DESELECT");
        Notice = "Program deselected. Saved program and points retained.";
    });

    private ProgramStartHoldController? _startHold;
    public ProgramStartHoldController StartHold => _startHold ??= new(_runtime);

    public bool VirtualEnable =>
        _runtime.Fresh && _runtime.Facts is { } f
        && f.TryGetProperty("virtual_enable", out var e)
        && e.ValueKind == JsonValueKind.True;

    public bool CanStartT1 =>
        StationExecutionReady && Document?.CanStart == true && EditorSelected
        && _runtime.Fresh && _runtime.Facts is { } f
        && f.GetProperty("sim_mode").GetString() == "T1"
        && VirtualEnable && !FormOpen && !ResetPending && !StartHold.HasIntent
        && f.GetProperty("loaded_usable").GetBoolean()
        && f.GetProperty("loaded").GetProperty("loaded_token").GetString() == Document.LoadedToken
        && (f.GetProperty("execution_state").GetString() == "PAUSED"
            || f.GetProperty("execution_state").GetString() == "IDLE"
               && !f.GetProperty("worker_active").GetBoolean());

    public bool CanHoldStartT1 => StartHold.HasIntent || CanStartT1;

    public string RunModeText => _isBackwardModeActive
        ? "#BSTEP"
        : _runtime.Fresh && _runtime.Facts is { } f && f.TryGetProperty("run_mode", out var mode)
            ? mode.GetString() ?? "—"
            : "—";

    private bool CanSetRunMode(string mode) =>
        !_isBackwardModeActive
        && _runtime.Fresh && _runtime.Facts is { } f
        && !f.GetProperty("worker_active").GetBoolean()
        && !f.GetProperty("jog_moving").GetBoolean()
        && f.GetProperty("execution_state").GetString() is "IDLE" or "STOPPED" or "COMPLETED" or "ERROR"
        && (mode == "#GO"
            || f.GetProperty("sim_mode").GetString() == "T1"
               && (mode == "#MSTEP" || mode == "#ISTEP" && f.GetProperty("role").GetString() == "Expert"));

    [RelayCommand(CanExecute = nameof(CanSetRunMode))]
    private async Task SetRunModeAsync(string mode) => await GuardAsync(async () =>
    {
        await _runtime.SendAsync("RUNMODE", new() { ["mode"] = mode });
        if (RunModeText != mode)
            throw new InvalidOperationException("Run mode accepted; matching readback UNKNOWN");
        _priorForwardRunMode = mode;
        Notice = "Run mode confirmed. No Start sent.";
    });

    [RelayCommand]
    private async Task ToggleEnableAsync() => await GuardAsync(async () =>
    {
        await StartHold.ReleaseAsync();
        await BackwardHold.ReleaseHoldAsync();
        var next = !VirtualEnable;
        await _runtime.SendAsync("ENABLE", new() { ["enabled"] = next });
        if (VirtualEnable != next)
            throw new InvalidOperationException("SIM Enable accepted; matching readback UNKNOWN");
        Notice = next
            ? "Virtual SIM Enable confirmed. Hold Start or Start backwards in T1."
            : "Virtual SIM Enable released.";
    });

    public async Task StartT1Async()
    {
        if (!CanStartT1)
        {
            Notice = "T1 Start requires clean selected revision, virtual Enable and fresh idle/paused core";
            return;
        }
        _isBackwardModeActive = false;
        _backwardPhaseOverride = "";
        _backwardPointerLineOverride = 0;
        if (Document?.Loaded is { } art && BackwardTrace.Count == 0)
            SeedBackwardTraceFromSource(art.Source);
        await StartHold.BeginAsync(Document!.LoadedToken!);
        Notice = StartHold.Error ?? "SIM Start hold requested; monitor core feedback";
        Refresh();
    }

    public async Task ReleaseStartAsync()
    {
        if (_startHold != null) await _startHold.ReleaseAsync();
        Refresh();
    }

    private void RefreshExecution()
    {
        ExecutionSourceLine = 0;
        if (MatchingMonitor && _runtime.Facts is { } f && Document?.Loaded is { } artifact)
        {
            var merged = f.GetProperty("current_line").GetInt32();
            var map = artifact.Map.FirstOrDefault(m => m.MergedLine == merged);
            if (map != null
                && map.File.EndsWith(EditorFileKind == ProgramFileKind.Data ? ".dat" : ".src", StringComparison.OrdinalIgnoreCase)
                && Document.Saved.Revision == artifact.Revision && !Document.Dirty)
            {
                ExecutionSourceLine = map.OriginalLine;
            }
        }
        ErrorSourceLine = 0;
        var error = Regex.Match(Notice, @"(?i)\b([A-Za-z][A-Za-z0-9_]*\.(src|dat)):(\d+)");
        if (error.Success && Document is { } d
            && error.Groups[1].Value.Equals(
                d.Saved.Name + (EditorFileKind == ProgramFileKind.Data ? ".dat" : ".src"),
                StringComparison.OrdinalIgnoreCase))
        {
            ErrorSourceLine = int.Parse(error.Groups[3].Value);
        }
        OnPropertyChanged(nameof(VirtualEnable));
        OnPropertyChanged(nameof(CanStartT1));
        OnPropertyChanged(nameof(CanHoldStartT1));
        OnPropertyChanged(nameof(RunModeText));
        SetRunModeCommand.NotifyCanExecuteChanged();
        DeselectCommand.NotifyCanExecuteChanged();
        OnPropertyChanged(nameof(CanDeselect));
    }
}
