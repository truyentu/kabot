using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;

namespace RobotController.UI.Hmi.Programs;

public sealed record FrameOption(string Id,string Name,string Revision);
public partial class ProgramWorkspaceViewModel
{
    public ObservableCollection<FrameOption> PointTools {get;}=[];
    public ObservableCollection<FrameOption> PointBases {get;}=[];
    public ObservableCollection<string> AvailablePoints {get;}=[];
    [ObservableProperty] private FrameOption? _selectedPointTool;
    [ObservableProperty] private FrameOption? _selectedPointBase;
    [ObservableProperty] private string _selectedPointName="";
    [ObservableProperty] private string _motionKind="PTP";
    [ObservableProperty] private bool _changingPoint;
    [ObservableProperty] private bool _pointFramesOpen;
    [ObservableProperty] private bool _touchUpPending;
    private PointCaptureSnapshot? _stagedCapture;
    private PointCaptureSnapshot? _pendingCapture;
    private string? _pointDocumentId;
    private string? _pointOriginalSource,_pointOriginalData;
    public string SpeedUnit=>MotionKind=="LIN"?"mm/s":"%";
    public bool PointNameEditable=>!ChangingPoint;
    private void RequirePointContext()
    {
        if(Document is {} document) ProgramEditPolicy.RequireWritable(document.Saved);
        if(Document is not {} d || d.Loaded==null || EditorFileKind==ProgramFileKind.Data || !EditorSelected || !_runtime.Fresh || _runtime.Facts is not {} f ||
            f.GetProperty("role").GetString()!="Expert" || f.GetProperty("sim_mode").GetString()!="T1" || f.GetProperty("execution_state").GetString()!="IDLE" || f.GetProperty("worker_active").GetBoolean() || f.GetProperty("jog_moving").GetBoolean())
            throw new InvalidOperationException("Inline editing requires Selected SRC and fresh stopped SIM Expert/T1");
    }
    private void BeginInline(string kind)
    {
        RequirePointContext();if(FormOpen || ResetPending) throw new InvalidOperationException("Close the current form first");
        RefreshPointCatalog();_formContext=_runtime.CaptureContext;_pointDocumentId=Document!.Saved.ModuleId;
        _pointOriginalSource=Document.Source;_pointOriginalData=Document.Data;
        MotionKind=kind;ChangingPoint=false;Speed=kind=="LIN"?"100":"20";
        var names=PointProgramCodec.Read(Document.Saved with {Source=Document.Source,Data=Document.Data}).Select(p=>p.Name).ToHashSet(StringComparer.OrdinalIgnoreCase);
        var i=1;while(names.Contains("P"+i) || System.Text.RegularExpressions.Regex.IsMatch(Document.Data,@"\bP"+i+@"\b",System.Text.RegularExpressions.RegexOptions.IgnoreCase)) i++;
        PointName="P"+i;_stagedCapture=null;_pendingCapture=null;TouchUpPending=false;PointFramesOpen=false;FormOpen=true;
    }
    private void RefreshPointCatalog()
    {
        if(_runtime.Facts is not {} f) return;
        foreach(var (key,list) in new[]{("tools",PointTools),("bases",PointBases)})
        {
            var items=f.GetProperty(key).EnumerateArray().Where(t=>t.TryGetProperty("revision",out var r) && r.ValueKind==JsonValueKind.String)
                .Select(t=>new FrameOption(t.GetProperty("id").GetString()!,t.GetProperty("name").GetString()!,t.GetProperty("revision").GetString()!)).ToArray();
            if(!items.SequenceEqual(list)) {list.Clear();foreach(var item in items) list.Add(item);}
        }
        SelectedPointTool=PointTools.FirstOrDefault(t=>t.Id==f.GetProperty("active_tool_id").GetString());
        SelectedPointBase=PointBases.FirstOrDefault(t=>t.Id==f.GetProperty("active_base_id").GetString());
    }
    partial void OnSelectedPointToolChanged(FrameOption? value) {_stagedCapture=null;_pendingCapture=null;TouchUpPending=false;}
    partial void OnSelectedPointBaseChanged(FrameOption? value) {_stagedCapture=null;_pendingCapture=null;TouchUpPending=false;}
    private void ValidateForm()
    {
        RequirePointContext();
        if(!FormOpen || Document!.Saved.ModuleId!=_pointDocumentId || Document.Source!=_pointOriginalSource || Document.Data!=_pointOriginalData || _formContext!=_runtime.CaptureContext)
            throw new InvalidOperationException("Document/session/model/active frame changed; cancel and reopen the inline form");
    }
    private PointCaptureSnapshot CapturePoint()
    {
        ValidateForm();var f=_runtime.Facts!.Value;
        if(!f.GetProperty("pose_valid").GetBoolean() || f.GetProperty("sample_frame").GetString()!="TCP_IN_BASE" || SelectedPointTool is not {} tool || SelectedPointBase is not {} baseFrame ||
            f.GetProperty("active_tool_id").GetString()!=tool.Id || f.GetProperty("active_base_id").GetString()!=baseFrame.Id)
            throw new InvalidOperationException("Fresh pose matching the selected point Tool/Base required; this SIM supports capture in the active frame only");
        var currentTool=f.GetProperty("tools").EnumerateArray().Single(t=>t.GetProperty("id").GetString()==tool.Id);
        var currentBase=f.GetProperty("bases").EnumerateArray().Single(t=>t.GetProperty("id").GetString()==baseFrame.Id);
        if(currentTool.GetProperty("revision").GetString()!=tool.Revision || currentBase.GetProperty("revision").GetString()!=baseFrame.Revision)
            throw new InvalidOperationException("Point Tool/Base data revision changed; reopen the form");
        var meta=f.GetProperty("hmi_meta");
        return new(meta.GetProperty("source_session").GetString()!,meta.GetProperty("source_seq").GetInt64(),f.GetProperty("model_id").GetString()!,tool.Id,tool.Revision,baseFrame.Id,baseFrame.Revision,
            f.GetProperty("tcp_in_base").EnumerateArray().Select(v=>v.GetDouble()).ToArray(),f.GetProperty("joints").EnumerateArray().Select(v=>v.GetDouble()).ToArray());
    }
    [RelayCommand] private void InsertLin()=>Guard(()=>BeginInline("LIN"));
    [RelayCommand] private void ChangeInline()=>Guard(()=>
    {
        RequirePointContext();var point=PointProgramCodec.AtCaret(Document!.Saved with {Source=Document.Source,Data=Document.Data},CaretLine);
        BeginInline(point.Kind);ChangingPoint=true;PointName=point.Name;Speed=point.Speed.ToString(CultureInfo.InvariantCulture);
        SelectedPointTool=PointTools.FirstOrDefault(t=>t.Id==point.Sample.ToolId && t.Revision==point.Sample.ToolRevision);
        SelectedPointBase=PointBases.FirstOrDefault(t=>t.Id==point.Sample.BaseId && t.Revision==point.Sample.BaseRevision);
    });
    [RelayCommand] private void OpenPointFrames()=>Guard(()=>{ValidateForm();PointFramesOpen=true;});
    [RelayCommand] private void ClosePointFrames()=>PointFramesOpen=false;
    [RelayCommand] private void TouchUp()=>Guard(()=>{if(!ChangingPoint) throw new InvalidOperationException("Touch Up is available for Change only");_pendingCapture=CapturePoint();TouchUpPending=true;});
    [RelayCommand] private void ConfirmTouchUp()=>Guard(()=>{ValidateForm();if(!TouchUpPending || _pendingCapture==null) throw new InvalidOperationException("No Touch Up sample");_stagedCapture=_pendingCapture;_pendingCapture=null;TouchUpPending=false;Notice="Touch Up staged only. Cmd OK commits to draft.";});
    [RelayCommand] private void RejectTouchUp() {_pendingCapture=null;TouchUpPending=false;Notice="Touch Up rejected; draft unchanged";}
    [RelayCommand] private void CommitInline()=>Guard(CommitInlineCore);
    private void CommitInlineCore()
    {
        ValidateForm();if(TouchUpPending) throw new InvalidOperationException("Confirm or reject Touch Up first");
        if(!double.TryParse(Speed,NumberStyles.Float,CultureInfo.InvariantCulture,out var speed)) throw new ArgumentException("Invalid speed");
        var d=Document!;
        if(ChangingPoint)
        {
            var original=PointProgramCodec.Read(d.Saved with {Source=d.Source,Data=d.Data}).Single(p=>p.Name==PointName);
            if(_stagedCapture==null && (SelectedPointTool?.Id!=original.Sample.ToolId || SelectedPointTool.Revision!=original.Sample.ToolRevision || SelectedPointBase?.Id!=original.Sample.BaseId || SelectedPointBase.Revision!=original.Sample.BaseRevision))
                throw new InvalidOperationException("Changing point Frames requires fresh Touch Up and Yes before Cmd OK");
            if(_stagedCapture is {} sample)
            {
                var current=CapturePoint();if(current.ToolRevision!=sample.ToolRevision || current.BaseRevision!=sample.BaseRevision) throw new InvalidOperationException("Touch Up frame revision changed");
            }
            d.ChangePoint(PointName,speed,_stagedCapture);
        }
        else
        {
            var text=PointProgramCodec.Create(PointName,MotionKind,speed,CapturePoint());
            d.CommitInstruction(PointName,text.Declaration,text.Instruction);
        }
        _updating=true;Source=d.Source;_updating=false;CancelInline();Notice="Point and instruction committed to draft. Save then Select before Run.";Refresh();
    }
    private void CancelInline() {FormOpen=false;PointFramesOpen=false;TouchUpPending=false;_stagedCapture=null;_pendingCapture=null;}
    private void RefreshPointList()
    {
        try
        {
            var names=Document is {} d?PointProgramCodec.Read(d.Saved with {Source=d.Source,Data=d.Data}).Select(p=>p.Name).ToArray():[];
            if(!names.SequenceEqual(AvailablePoints)) {AvailablePoints.Clear();foreach(var n in names) AvailablePoints.Add(n);SelectedPointName=AvailablePoints.FirstOrDefault()??"";}
        }
        catch(System.IO.InvalidDataException) {AvailablePoints.Clear();}
    }
}
