using System.Collections.ObjectModel;
using System.Text.Json;
using System.Text.RegularExpressions;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Backward;

namespace RobotController.UI.Hmi.Programs;

public partial class ProgramWorkspaceViewModel
{
    private ProgramBackwardHoldController? _backwardHold;
    private bool _isBackwardModeActive;
    private string _priorForwardRunMode = "#GO";
    private string _backwardPhaseOverride = "";
    private bool _backwardWarningLatched;
    private bool _backwardWarningAcked;
    private bool _backwardOffPathBcoPending;
    private bool _backwardBcoCompletedBanner;
    private int _backwardPointerLineOverride;
    private string _lastSilentClearReason = "NONE";
    private string _lastSeededBackwardSource = "";

    public ProgramBackwardHoldController BackwardHold =>
        _backwardHold ??= new(_runtime, _ipc);

    public ObservableCollection<BackwardRuntimeTraceEntry> BackwardTrace { get; } = [];

    public bool IsBackwardModeActive => _isBackwardModeActive;
    public string PriorForwardRunMode => _priorForwardRunMode;
    public string BackwardPhaseOverride => _backwardPhaseOverride;
    public bool BackwardWarningLatched => _backwardWarningLatched;
    public bool BackwardOffPathBcoPending
    {
        get => _backwardOffPathBcoPending;
        set
        {
            _backwardOffPathBcoPending = value;
            RefreshPresentation();
        }
    }
    public bool BackwardBcoCompletedBanner => _backwardBcoCompletedBanner;
    public string LastSilentClearReason => _lastSilentClearReason;

    public string BackwardStatusSummary
    {
        get
        {
            var (_, cap, _) = ReadColdReloadedBackwardPolicy();
            string lease = BackwardHold.IsHeld
                ? $"LEASE {BackwardHold.LeaseRemainingMs}ms"
                : IsBackwardModeActive ? "#BSTEP PAUSED" : "READY (T1)";
            return $"Trace: {BackwardTrace.Count}/{cap} · {lease} · CD=OFF · $OUT Kept";
        }
    }

    public string BackwardNonRestoreSummary =>
        "$OUT & KRL vars NOT restored on #BSTEP (§8.12.2)";

    private (bool Enable, int Movements, bool Warning) ReadColdReloadedBackwardPolicy()
    {
        if (_runtime.Fresh && _runtime.Facts is { } f &&
            BackwardConfigSnapshot.TryRead(f) is { } snap)
        {
            return (snap.Reloaded.Enable, snap.Reloaded.Movements, snap.Reloaded.BackwardWarning);
        }
        return (true, 30, false);
    }

    public void SeedBackwardTraceFromSource(string? source)
    {
        BackwardTrace.Clear();
        _backwardWarningAcked = false;
        _backwardWarningLatched = false;
        _backwardBcoCompletedBanner = false;
        _lastSeededBackwardSource = source ?? "";
        if (string.IsNullOrWhiteSpace(source)) return;

        var (enable, cap, _) = ReadColdReloadedBackwardPolicy();
        if (!enable || cap <= 0) return;

        var rawLines = source.Replace("\r\n", "\n").Split('\n');
        int startIdx = 0;
        if (rawLines.Length > 0 && rawLines[0].TrimStart().StartsWith("DEFDAT", StringComparison.OrdinalIgnoreCase))
        {
            for (int k = 1; k < rawLines.Length; k++)
            {
                if (rawLines[k].Trim().Equals("ENDDAT", StringComparison.OrdinalIgnoreCase))
                {
                    startIdx = k + 1;
                    break;
                }
            }
        }
        var lines = rawLines[startIdx..];
        _lastSeededBackwardSource = string.Join("\n", lines);
        var candidates = new List<BackwardRuntimeTraceEntry>();
        var motionRx = new Regex(
            @"^\s*(PTP_REL|LIN_REL|PTP|LIN|CIRC|SPLINE|SPTP|SLIN|SCIRC)\b(.*)$",
            RegexOptions.IgnoreCase);

        for (int i = 0; i < lines.Length; i++)
        {
            var raw = lines[i].Trim();
            if (raw.Length == 0 || raw.StartsWith(';')) continue;
            var m = motionRx.Match(raw);
            if (!m.Success) continue; // Strictly excludes $OUT, WAIT, COUNTER=..., IF, etc.
            string kind = m.Groups[1].Value.ToUpperInvariant();
            bool fullCoords = !kind.EndsWith("_REL", StringComparison.Ordinal);
            bool hasAux = kind is "CIRC" or "SCIRC";
            candidates.Add(new(0, i + 1, kind, raw, HasAux: hasAux, FwdStoppedAtAux: kind == "SCIRC", FullCoords: fullCoords));
        }

        foreach (var item in candidates.TakeLast(cap).Select((e, idx) => e with { Slot = idx + 1 }))
            BackwardTrace.Add(item);

        RefreshPresentation();
    }

    public void ClearBackwardTraceSilently(string reason)
    {
        BackwardTrace.Clear();
        _lastSilentClearReason = reason;
        _backwardPhaseOverride = "";
        _backwardPointerLineOverride = 0;
        _backwardBcoCompletedBanner = false;
        _backwardOffPathBcoPending = false;
        if (_isBackwardModeActive)
        {
            _isBackwardModeActive = false;
        }
        _ = BackwardHold.ReleaseHoldAsync();
        OnPropertyChanged(nameof(LastSilentClearReason));
        OnPropertyChanged(nameof(IsBackwardModeActive));
        OnPropertyChanged(nameof(RunModeText));
        SetRunModeCommand.NotifyCanExecuteChanged();
        RefreshPresentation();
    }

    [RelayCommand]
    public async Task AcknowledgeBackwardWarningAsync()
    {
        _backwardWarningLatched = false;
        _backwardWarningAcked = true;
        await BackwardHold.ReleaseHoldAsync();
        if (_runtime.Fresh && _runtime.Facts is { } f &&
            BackwardConfigSnapshot.TryRead(f) is { WarningDryRun.WarningLatchState: "WARNING_LATCHED_PENDING_ACK" })
        {
            try
            {
                await _runtime.SendAsync("BACKWARD_WARNING_ACK", new()
                {
                    ["request_id"] = Guid.NewGuid().ToString("N")
                });
            }
            catch
            {
                // Local latch cleared; zero motion, zero replay.
            }
        }
        Notice = "Warning acknowledged (0 motion · 0 replay). Press Start backwards again (§6.16).";
        Refresh();
    }

    [RelayCommand]
    public async Task StepBackwardAsync()
    {
        await BackwardHold.ReleaseHoldAsync();
        var (en, cap, warn) = ReadColdReloadedBackwardPolicy();
        int available = BackwardTrace.Count + (_backwardOffPathBcoPending ? 1 : 0);

        bool started = await BackwardHold.BeginHoldAsync(
            en, cap, warn, _backwardWarningAcked, available);
        if (!started)
        {
            if (warn && !_backwardWarningAcked && en && cap > 0 && VirtualEnable)
                _backwardWarningLatched = true;
            Notice = BackwardHold.LastError ?? "Start backwards rejected";
            Refresh();
            return;
        }

        if (!_isBackwardModeActive)
        {
            var curMode = _runtime.Fresh && _runtime.Facts is { } mf && mf.TryGetProperty("run_mode", out var rm)
                ? rm.GetString() ?? "#GO"
                : "#GO";
            if (curMode != "#BSTEP") _priorForwardRunMode = curMode;
            _isBackwardModeActive = true;
        }

        if (_backwardOffPathBcoPending)
        {
            if (BackwardTrace.Count > 0)
                _backwardPointerLineOverride = BackwardTrace[^1].SourceLine;
            _backwardPhaseOverride = "BWD_APPROACHING";
            RefreshPresentation();
            _backwardOffPathBcoPending = false;
            _backwardBcoCompletedBanner = true;
            _backwardPhaseOverride = "BWD_REACHED";
            BackwardHold.CompleteExactStop();
            await BackwardHold.ReleaseHoldAsync();
            Notice = "Programmed path reached (BCO) — release & press Start backwards again to step back.";
            Refresh();
            return;
        }

        var top = BackwardTrace[^1];
        _backwardPointerLineOverride = top.SourceLine;
        _backwardPhaseOverride = top.HasAux && top.FwdStoppedAtAux
            ? "BWD_AUX_APPROACHING"
            : "BWD_APPROACHING";
        RefreshPresentation();

        if (_ipc != null && _runtime.Fresh)
        {
            var bwdRes = await _ipc.BackwardStepAsync();
            if (bwdRes is { Success: true })
            {
                await Task.Delay(35);
                await _runtime.SyncAsync();
                if (bwdRes.CurrentLine > 0 && Document?.Loaded == null)
                    _backwardPointerLineOverride = bwdRes.CurrentLine;
            }
        }

        BackwardTrace.RemoveAt(BackwardTrace.Count - 1);
        _backwardBcoCompletedBanner = false;
        _backwardPhaseOverride = top.HasAux && top.FwdStoppedAtAux
            ? "BWD_AUX_REACHED"
            : "BWD_REACHED";
        BackwardHold.CompleteExactStop();
        await BackwardHold.ReleaseHoldAsync();

        Notice =
            $"#BSTEP exact stop at line {_backwardPointerLineOverride} ({top.MotionKind}) · " +
            $"trace {BackwardTrace.Count}/{cap} · $OUT & KRL vars preserved.";
        Refresh();
    }

    [RelayCommand]
    public async Task SwitchBackwardToForwardAsync()
    {
        int targetLine = _backwardPointerLineOverride > 0 ? _backwardPointerLineOverride : ExecutionMonitorLine;
        if (targetLine > 0)
        {
            var srcText = !string.IsNullOrEmpty(ExecutionMonitorText)
                ? ExecutionMonitorText
                : !string.IsNullOrEmpty(Source) ? Source : _lastSeededBackwardSource;
            var lines = srcText.Replace("\r\n", "\n").Split('\n');
            if (targetLine <= lines.Length)
            {
                var raw = lines[targetLine - 1].Trim();
                if (Regex.IsMatch(raw, @"^\s*(PTP_REL|LIN_REL)\b", RegexOptions.IgnoreCase))
                {
                    Notice =
                        $"Cannot switch backwards -> forwards on line {targetLine} (PTP_REL/LIN_REL): " +
                        "first conventional motion must have complete coordinates (§8.12.2.4).";
                    Refresh();
                    return;
                }
            }
        }

        await BackwardHold.ReleaseHoldAsync();
        _isBackwardModeActive = false;
        _backwardPhaseOverride = "";
        _backwardPointerLineOverride = 0;
        _backwardBcoCompletedBanner = false;
        _backwardWarningAcked = false;
        Notice = $"Switched backwards -> forwards: restored prior run mode {_priorForwardRunMode}.";
        Refresh();
    }

    [RelayCommand]
    private void OpenBackwardConfig() => NavigationRequested?.Invoke("E05F-BACKWARD-R01");

    public async Task ReleaseBackwardHoldAsync()
    {
        if (_backwardHold != null)
            await _backwardHold.ReleaseHoldAsync();
        Refresh();
    }
}
