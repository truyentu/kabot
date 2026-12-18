using CommunityToolkit.Mvvm.ComponentModel;

namespace RobotController.UI.Hmi.Shell;

public sealed record HmiMenuItem(string Label, string? Child=null, string? Route=null);
public sealed record HmiMenuColumn(string Id, string Label, IReadOnlyList<HmiMenuItem> Items);

/// <summary>R04 tap hierarchy. Navigation is local and never owns controller commands.</summary>
public sealed class MainMenuModel(HmiRouter router) : ObservableObject
{
    private readonly List<string> _path=[];
    private bool _isOpen;
    public bool IsOpen { get=>_isOpen; private set=>SetProperty(ref _isOpen,value); }
    public IReadOnlyList<string> Path => _path.AsReadOnly();
    public IReadOnlyList<HmiMenuColumn> Columns => new[]{"root"}.Concat(_path).TakeLast(3).Select(id=>Tree[id]).ToArray();
    public IReadOnlyList<string> Recent => router.Recent;
    public static readonly IReadOnlyDictionary<string,HmiMenuColumn> Tree = new Dictionary<string,HmiMenuColumn>
    {
        ["root"]=new("root","Main menu",[new("File","file"),new("Configuration","configuration"),
            new("Display","display"),new("Diagnosis","diagnosis"),new("Start-up","startup"),new("Shutdown"),new("Help","help")]),
        ["file"]=new("file","File",[new("Navigator",Route:"UI03-NAVIGATOR-R05"),new("Studio Job (OLP)",Route:"UI06-STUDIO-JOB-16X10"),new("Backup Manager",Route:"UI08-BACKUP-R12"),new("Restore from…",Route:"UI08-RESTORE-R12")]),
        ["configuration"]=new("configuration","Configuration",[
            new("Inputs/outputs","config-io"),
            new("SUBMIT interpreter","submit-interpreter"),
            new("Status keys","status"),new("User group",Route:"UI08-USERS-R12"),
            new("Miscellaneous","misc"),new("Safety configuration",Route:"E05E-SYSTEM-R01/safety"),
            new("External axes","external-axes"),new("ArcTech welding","config-welding")]),
        ["config-welding"]=new("config-welding","ArcTech welding",[new("Seam / inline editor",Route:"UI07-INLINE-R10"),new("Recipe editor",Route:"UI07-RECIPE-R10"),new("Program context",Route:"UI07-CONTEXT-R10")]),
        ["external-axes"]=new("external-axes","External axes",[new("Station",Route:"UI06-STATION-R09"),new("Coupling",Route:"UI06-COUPLING-R09"),new("Jog groups",Route:"UI06-EXT-JOG-R09")]),
        ["display"]=new("display","Display",[
            new("Actual position",Route:"UI02-POSITION-R04"),new("Inputs/outputs","display-io"),
            new("Variable",Route:"E05E-SYSTEM-R01/variables"),new("Timers"),
            new("Counters"),new("ArcTech welding","display-welding")]),
        ["display-welding"]=new("display-welding","ArcTech welding",[new("Process monitor",Route:"UI07-PROCESS-R10"),new("Program context",Route:"UI07-CONTEXT-R10")]),
        ["config-io"]=new("config-io","Inputs/outputs",[
            new("I/O configuration"),new("I/O drivers"),
            new("Automatic External",Route:"E06-AUTEXT-CONFIG-R01")]),
        ["display-io"]=new("display-io","Inputs/outputs",[
            new("Digital I/O",Route:"UI08-IO-R11"),new("Analog I/O"),
            new("Automatic External",Route:"E06-AUTEXT-MONITOR-R01")]),
        ["status"]=new("status","Status keys",[new("Configuration")]),
        ["misc"]=new("misc","Miscellaneous",[
            new("Workspace monitoring","workspace-monitoring"),
            new("Warm-up monitoring",Route:"E05B-MONITORING-R01/warmup"),
            new("Collision detection",Route:"E05B-MONITORING-R01/collision"),
            new("Torque monitoring",Route:"E05B-MONITORING-R01/torque"),
            new("ECO / Auth status",Route:"E05E-SYSTEM-R01/eco-auth"),
            new("Backward motion","backward-motion")]),
        ["backward-motion"]=new("backward-motion","Backward motion",[
            new("Configuration (BACKWARD_STEP)",Route:"E05F-BACKWARD-R01/config"),
            new("Warning & #BSTEP gate",Route:"E05F-BACKWARD-R01/warning"),
            new("Motion trace & V8.3.6",Route:"E05F-BACKWARD-R01/boundary")]),
        ["workspace-monitoring"]=new("workspace-monitoring","Workspace monitoring",[new("Configuration",Route:"E05A-WORKSPACE-R01")]),
        ["diagnosis"]=new("diagnosis","Diagnosis",[
            new("Diagnostics",Route:"UI08-DIAGNOSTICS-R11"),
            new("Messages",Route:"UI08-MESSAGES-R11"),
            new("Logbook",Route:"UI08-LOG-R11"),
            new("Logbook config",Route:"UI08-LOG-R11/config"),
            new("Caller stack",Route:"UI08-CALLER-STACK-R11"),
            new("Interrupts",Route:"UI08-INTERRUPTS-R11"),
            new("Support bundle",Route:"UI09-HELP-INFO-R01/bundle")]),
        ["startup"]=new("startup","Start-up",[new("Calibrate","calibrate"),new("Service","service"),new("Master","master"),new("Network configuration",Route:"E05E-SYSTEM-R01/network"),new("Cell & robot package",Route:"UI06-CELL-PACKAGE-16X10")]),
        ["service"]=new("service","Service",[
            new("Maintenance handbook",Route:"UI08-MAINTENANCE-R12"),
            new("Software limit switch",Route:"E05C-COMMISSIONING-R01/limits"),
            new("Long texts",Route:"E05D2-LOAD-R01/long-texts"),
            new("Load data determination")]),
        ["master"]=new("master","Master",[new("Mastering & EMD",Route:"E05C-COMMISSIONING-R01/mastering"),new("Reference ($MAMES)",Route:"E05C-COMMISSIONING-R01/reference"),new("Unmaster",Route:"E05C-COMMISSIONING-R01/unmaster")]),
        ["calibrate"]=new("calibrate","Calibrate",[
            new("Tool","calibrate-tool"),new("Base","calibrate-base"),
            new("External kinematic system","calibrate-external"),
            new("Tolerances",Route:"E05D1-CALIBRATION-R01/tolerances"),
            new("Supplementary load data",Route:"E05D2-LOAD-R01/supplementary"),
            new("Fixed tool","calibrate-fixed"),
            new("Tool direction (#X)",Route:"E05D3-EXTCALIB-R01/tool-direction")]),
        ["calibrate-tool"]=new("calibrate-tool","Tool",[
            new("Tool data",Route:"UI05-FRAME-CATALOG-R08/tool"),
            new("XYZ 4-point",Route:"UI05-TCP-XYZ4-R08/tool"),
            new("XYZ Reference",Route:"E05D1-CALIBRATION-R01/xyz-reference"),
            new("ABC World",Route:"UI05-ABC-WORLD-R08/tool"),
            new("ABC 2-point",Route:"E05D1-CALIBRATION-R01/abc-2point"),
            new("Numeric input",Route:"UI05-FRAME-NUMERIC-R08/tool"),
            new("Payload data",Route:"E05D2-LOAD-R01/payload")]),
        ["calibrate-base"]=new("calibrate-base","Base",[
            new("Base data",Route:"UI05-FRAME-CATALOG-R08/base"),
            new("3-point",Route:"UI05-BASE3-R08/base"),
            new("Indirect",Route:"E05D1-CALIBRATION-R01/base-indirect"),
            new("Numeric input",Route:"UI05-FRAME-NUMERIC-R08/base")]),
        ["calibrate-fixed"]=new("calibrate-fixed","Fixed tool",[
            new("Tool (5D/6D)",Route:"E05D3-EXTCALIB-R01/fixed-tcp"),
            new("Numeric input (WORLD)",Route:"E05D3-EXTCALIB-R01/fixed-numeric"),
            new("Workpiece","calibrate-fixed-wp"),
            new("External kinematic offset",Route:"E05D3-EXTCALIB-R01/ext-tool"),
            new("External tool (numeric)",Route:"E05D3-EXTCALIB-R01/ext-tool-numeric")]),
        ["calibrate-fixed-wp"]=new("calibrate-fixed-wp","Workpiece",[new("Direct calibration",Route:"E05D3-EXTCALIB-R01/workpiece-direct"),new("Indirect calibration",Route:"E05D3-EXTCALIB-R01/workpiece-indirect")]),
        ["calibrate-external"]=new("calibrate-external","External kinematic system",[
            new("Root point (4-pin)",Route:"E05D3-EXTCALIB-R01/ext-root"),
            new("Root numeric",Route:"UI06-ROOT-R09"),
            new("Offset (3-point)",Route:"E05D3-EXTCALIB-R01/ext-offset"),
            new("Offset numeric",Route:"UI06-OFFSET-R09"),
            new("Linear unit (3-touch)",Route:"E05D3-EXTCALIB-R01/linear-unit"),
            new("Linear unit (numeric)",Route:"E05D3-EXTCALIB-R01/linear-numeric")]),
        ["submit-interpreter"]=new("submit-interpreter",
            "SUBMIT interpreter",[
            new("Lifecycle (S · Start/Stop)",
                Route:"UI07-SUBMIT-CONFIG-R10"),
            new("SPS.SUB Protected folds",
                Route:"UI07-SUBMIT-CONFIG-R10/folds"),
            new("Shared $OUT conflict audit",
                Route:"UI07-SUBMIT-CONFIG-R10/conflicts"),
            new("System Navigator (SPS.SUB)",
                Route:"UI03-NAVIGATOR-R05/system")]),
        ["help"]=new("help","Help",[
            new("Info",Route:"UI09-HELP-INFO-R01"),
            new("Help detail")])
    };

    public void Open() => IsOpen=true;
    public void Close() => IsOpen=false; // Retain path on close.
    public void Home() { _path.Clear(); OnPropertyChanged(nameof(Columns)); }
    public bool Back()
    {
        if (_path.Count==0) return false;
        _path.RemoveAt(_path.Count-1); OnPropertyChanged(nameof(Columns)); return true;
    }
    public bool IsEnabled(HmiMenuItem item) => item.Child is { } child && Tree.ContainsKey(child) ||
        item.Route is { } route && router.IsAvailable(route);
    public bool Choose(string from, HmiMenuItem item)
    {
        if (!Columns.Any(c=>c.Id==from && c.Items.Contains(item)) || !IsEnabled(item)) return false;
        if (item.Child is { } child)
        {
            var index=_path.IndexOf(from);
            if (from=="root") _path.Clear();
            else if (index>=0) _path.RemoveRange(index+1,_path.Count-index-1);
            _path.Add(child); OnPropertyChanged(nameof(Columns)); return true;
        }
        if (item.Route is { } route && router.Navigate(new(route)))
        { Close(); OnPropertyChanged(nameof(Recent)); return true; }
        return false;
    }
}
