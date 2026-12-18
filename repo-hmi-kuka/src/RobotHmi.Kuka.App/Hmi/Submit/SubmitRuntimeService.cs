using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Submit;

/// <summary>
/// Shared Submit interpreter runtime state owned by HmiShellViewModel.
/// Passive adoption from Facts/replies + explicit user IPC commands only.
/// Zero implicit IPC on navigation, view open, or tab switching.
/// </summary>
public sealed partial class SubmitRuntimeService : ObservableObject
{
    private readonly HmiSessionContext _session;
    private long _syncedGeneration = -1;
    private bool _hasExplicitSync;
    private string _lastRefreshKey = "";
    [ObservableProperty] private SubmitIconColor _iconColor = SubmitIconColor.Unknown;
    [ObservableProperty] private SubmitState _state = SubmitState.Deselected;
    [ObservableProperty] private int _currentIp;
    [ObservableProperty] private string _revision = "";
    [ObservableProperty] private string _source = "";
    [ObservableProperty] private string _spsPath = @"R1\System\SPS.SUB";
    [ObservableProperty] private string _proIo = "/R1/SPS()";
    [ObservableProperty] private string _lastError = "";
    [ObservableProperty] private bool _configDatErrorDeselected;
    [ObservableProperty] private bool _hasStartedSinceLoad;
    [ObservableProperty] private RobStopStatus _robStop = new(false, false, "NONE");
    [ObservableProperty] private IReadOnlyList<ConflictEntry> _sharedOutputConflicts = [];
    private int _interpreterVar = 1;

    public SubmitRuntimeService(HmiSessionContext session)
    {
        _session = session;
        session.Changed += Refresh;
        session.Runtime.Changed += Refresh;
    }

    public int InterpreterVar
    {
        get => _interpreterVar;
        set
        {
            var v = value == 0 ? 0 : 1;
            if (SetProperty(ref _interpreterVar, v))
                OnPropertyChanged(nameof(InterpreterLabel));
        }
    }

    public string InterpreterLabel => InterpreterVar == 0
        ? "$INTERPRETER = 0 (/R1/SPS())"
        : "$INTERPRETER = 1 (Motion)";

    public void ToggleInterpreterVar() =>
        InterpreterVar = InterpreterVar == 1 ? 0 : 1;

    public string Role => _session.Runtime.Fresh
        && _session.Runtime.Facts is { } f
        && f.TryGetProperty("role", out var r)
            ? r.GetString() ?? "—" : "—";

    public string Mode => _session.Runtime.Fresh
        && _session.Runtime.Facts is { } f
        && f.TryGetProperty("sim_mode", out var m)
            ? m.GetString() ?? "—" : "—";

    public bool Connected => _session.State.IsConnected;
    public bool Fresh => _session.Runtime.Fresh;

    public bool CanOperate =>
        Connected && Fresh && Role == "Expert" && Mode is "T1" or "T2";

    public bool CanSelectStart =>
        CanOperate && !ConfigDatErrorDeselected
        && State is not (SubmitState.Running or SubmitState.Error);

    public bool CanStop => CanOperate && State == SubmitState.Running;

    public bool CanDeselect =>
        CanOperate && State != SubmitState.Deselected;

    public bool CanSaveSps =>
        CanOperate
        && State is SubmitState.Stopped or SubmitState.Deselected;

    public string StatusLabel => IconColor switch
    {
        SubmitIconColor.Green or SubmitIconColor.Red
            or SubmitIconColor.Yellow or SubmitIconColor.Gray => "S",
        _ => "?"
    };

    public string StatusSubLabel => IconColor switch
    {
        SubmitIconColor.Green => "RUN",
        SubmitIconColor.Yellow => "SEL",
        SubmitIconColor.Red => "STOP",
        SubmitIconColor.Gray => "OFF",
        _ => "?"
    };

    public string ConflictSummary => SharedOutputConflicts.Count == 0
        ? "0 channels"
        : string.Join(", ",
            SharedOutputConflicts.Select(c => $"$OUT[{c.Channel}]"))
          + " (concurrent #R_INT/#S_INT)";

    public string RobStopSummary =>
        RobStop.SubmitLatched || RobStop.PlcLatched
            ? $"ACTIVE ({RobStop.StopMode}, " +
              $"Submit={(RobStop.SubmitLatched ? 1 : 0)}, " +
              $"PLC={(RobStop.PlcLatched ? 1 : 0)})"
            : "RELEASED (Submit=0, PLC=0)";

    public string StatusDetail
    {
        get
        {
            if (!Connected || !Fresh)
                return "S · UNKNOWN\nIPC disconnected/stale.";
            var color = SubmitValidation.NormalizeColor(
                IconColor.ToString());
            var ip = CurrentIp > 0 ? $" IP={CurrentIp}" : "";
            var rev = string.IsNullOrEmpty(Revision) ? "—" : Revision;
            return $"S · {color.ToUpperInvariant()} " +
                   $"({State.ToString().ToUpperInvariant()}{ip})\n" +
                   $"$PRO_I_O[] = \"{ProIo}\" · Path: {SpsPath}\n" +
                   $"Revision: {rev}\n" +
                   $"ROB_STOP: {RobStopSummary} · " +
                   $"$OUT conflicts: {ConflictSummary}";
        }
    }

    private string ComputeRefreshKey() =>
        $"{Connected}|{Fresh}|{Role}|{Mode}|{State}|{IconColor}|{CurrentIp}|{Revision}|{ConfigDatErrorDeselected}|{SharedOutputConflicts.Count}|{RobStop}";

    public void Refresh()
    {
        if (!Connected || !Fresh
            || _session.Runtime.Facts is not { } facts)
        {
            _hasExplicitSync = false;
            _syncedGeneration = -1;
            IconColor = SubmitIconColor.Unknown;
            var offlineKey = ComputeRefreshKey();
            if (_lastRefreshKey != offlineKey)
            {
                _lastRefreshKey = offlineKey;
                OnPropertyChanged(string.Empty);
            }
            return;
        }

        var gen = _session.State.Generation;
        if (_syncedGeneration != gen) _hasExplicitSync = false;

        if (facts.TryGetProperty("submit_manager", out var sm)
            && sm.ValueKind == JsonValueKind.Object)
        {
            AdoptSnapshot(sm);
            _hasExplicitSync = true;
            _syncedGeneration = gen;
        }
        else if (facts.TryGetProperty("submit_status", out var ss)
                 && ss.ValueKind == JsonValueKind.Object)
        {
            AdoptSnapshot(ss);
            _hasExplicitSync = true;
            _syncedGeneration = gen;
        }
        else if (!_hasExplicitSync)
        {
            IconColor = SubmitIconColor.Unknown;
        }

        var key = ComputeRefreshKey();
        if (_lastRefreshKey != key)
        {
            _lastRefreshKey = key;
            OnPropertyChanged(string.Empty);
        }
    }

    public void AdoptReply(JsonElement reply)
    {
        if (reply.ValueKind != JsonValueKind.Object) return;
        var target = reply.TryGetProperty("submit_manager", out var sm)
                     && sm.ValueKind == JsonValueKind.Object
            ? sm : reply;
        AdoptSnapshot(target);
        _hasExplicitSync = true;
        _syncedGeneration = _session.State.Generation;
        _lastRefreshKey = ComputeRefreshKey();
        OnPropertyChanged(string.Empty);
    }

    public void AdoptRobStop(JsonElement reply)
    {
        if (reply.ValueKind != JsonValueKind.Object) return;
        var rs = reply.TryGetProperty("rob_stop", out var inner)
                 && inner.ValueKind == JsonValueKind.Object
            ? inner : reply;
        var sub = Bool(rs, "submit_active") || Bool(rs, "submit_latched");
        var plc = Bool(rs, "plc_active") || Bool(rs, "plc_latched");
        var mode = Str(rs, "stop_mode");
        if (string.IsNullOrEmpty(mode))
            mode = sub ? Str(rs, "submit_mode")
                : plc ? Str(rs, "plc_mode") : "NONE";
        RobStop = new(sub, plc, string.IsNullOrEmpty(mode) ? "NONE" : mode);
        _lastRefreshKey = ComputeRefreshKey();
        OnPropertyChanged(string.Empty);
    }

    // Explicit IPC operations in SubmitRuntimeService.Ipc.cs

    private void AdoptSnapshot(JsonElement sm)
    {
        State = Str(sm, "state") switch
        {
            "DESELECTED" => SubmitState.Deselected,
            "RUNNING" => SubmitState.Running,
            "STOPPED" => SubmitState.Stopped,
            "ERROR" => SubmitState.Error,
            _ => SubmitState.Deselected
        };
        var rawColor = Str(sm, "icon_color");
        if (string.IsNullOrEmpty(rawColor))
            rawColor = Str(sm, "status_icon_color");
        var norm = SubmitValidation.NormalizeColor(rawColor);
        HasStartedSinceLoad = State is SubmitState.Running
            or SubmitState.Error
            || (State == SubmitState.Stopped && norm == "Red");
        IconColor = norm switch
        {
            "Green" => SubmitIconColor.Green,
            "Red" => SubmitIconColor.Red,
            "Yellow" => SubmitIconColor.Yellow,
            "Gray" => SubmitIconColor.Gray,
            _ => SubmitValidation.ComputeIconColor(
                State, HasStartedSinceLoad, Connected, Fresh)
        };
        CurrentIp = Int(sm, "current_ip");
        Revision = Str(sm, "revision");
        if (sm.TryGetProperty("source", out var sp)
            && sp.ValueKind == JsonValueKind.String)
            Source = sp.GetString() ?? "";
        var path = Str(sm, "sps_path");
        if (!string.IsNullOrEmpty(path)) SpsPath = path;
        var pro = Str(sm, "pro_i_o");
        if (!string.IsNullOrEmpty(pro)) ProIo = pro;
        LastError = Str(sm, "last_error");
        ConfigDatErrorDeselected = Bool(sm, "config_dat_error_deselected");
        if (sm.TryGetProperty("shared_output_conflicts", out var arr)
            && arr.ValueKind == JsonValueKind.Array)
            SharedOutputConflicts = ParseConflicts(arr);
    }

    private static List<ConflictEntry> ParseConflicts(JsonElement arr)
    {
        var list = new List<ConflictEntry>();
        foreach (var c in arr.EnumerateArray())
        {
            if (c.ValueKind == JsonValueKind.Number
                && c.TryGetInt32(out var ch))
                list.Add(new(ch, $"$OUT[{ch}]", "#R_INT (Robot)",
                    "#S_INT (SPS.SUB)", "Concurrent $OUT", "WARNING"));
            else if (c.ValueKind == JsonValueKind.Object)
                list.Add(new(Int(c, "channel"), Str(c, "signal_name"),
                    Str(c, "robot_writer"), Str(c, "submit_writer"),
                    Str(c, "write_kind"), Str(c, "severity")));
        }
        return list;
    }

    private static string Str(JsonElement e, string key) =>
        e.TryGetProperty(key, out var v)
        && v.ValueKind == JsonValueKind.String
            ? v.GetString() ?? "" : "";

    private static int Int(JsonElement e, string key) =>
        e.TryGetProperty(key, out var v)
        && v.ValueKind == JsonValueKind.Number
        && v.TryGetInt32(out var n) ? n : 0;

    private static bool Bool(JsonElement e, string key) =>
        e.TryGetProperty(key, out var v)
        && v.ValueKind == JsonValueKind.True;

    public void Detach()
    {
        _session.Changed -= Refresh;
        _session.Runtime.Changed -= Refresh;
    }
}
