using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Frames;
public sealed record FrameCatalogRow(string Id,string Name,string Revision,string Provenance,FramePose Pose,bool XyzKnown=true,bool AbcKnown=true,string? CalibrationReport=null)
{
    public string Caption=>$"{Name}\n{Id} · {Provenance}";
}

/// <summary>R08 single owner. Draft, committed catalog and applied frame are distinct.</summary>
public sealed partial class FrameWorkspaceViewModel : ObservableObject,IDisposable
{
    private readonly HmiSimRuntimeClient _runtime;
    private readonly object _refreshLock = new();
    private string? _draftContext,_draftRevision,_draftId;
    private FrameCatalogRow? _draftRecord;
    private FramePose? _previewPose;
    private bool _saving,_refreshing;
    private string _kind="tool";
    public string Kind=>_kind;
    public ObservableCollection<FrameCatalogRow> Rows {get;}=[];
    [ObservableProperty] private FrameCatalogRow? _selected;
    [ObservableProperty] private string _x="",_y="",_z="",_a="",_b="",_c="",_recordName="";
    [ObservableProperty] private bool _editing,_preview,_discardPending,_busy,_renaming,_draftInvalidated;
    [ObservableProperty] private string _notice="Chọn Tool/Base. Save và Use là hai bước riêng.";
    public event Action? OpenMenu;
    public string Title=>"Tool/Base · SIM";
    public string Breadcrumb=>$"Start-up  ▸  Calibrate  ▸  {(_kind=="tool"?"Tool":"Base")}{(Editing?CalibrationActive?"  ▸  "+CalibrationMethod:Renaming?"  ▸  Change name":"  ▸  Numeric input":"")}";
    public string Parent=>_kind=="tool"?"TOOL so với FLANGE":"BASE so với WORLD";
    private FrameCatalogRow? DisplayRecord=>Editing?_draftRecord:Selected;
    public string RecordTitle=>DisplayRecord is {} r?$"{(Preview?RecordName:r.Name)} [{r.Id}] · {(Editing?CalibrationActive?CalibrationMethod:Renaming?"Change name":"Numeric input":"saved")}{(Preview?" · Result":"")}":"Chưa chọn record";
    public string NamePreview=>$"Tên: {RecordName} · {(DraftInvalidated?"draft bị khóa":"sẵn sàng lưu")}";
    public string FirstMeasuredLabel=>_kind=="tool"?"XYZ 4-point":"3-point";
    public string SecondMeasuredLabel=>_kind=="tool"?"ABC World":"Indirect";
    public string PreviewCaption=>Renaming?"Name: coordinates unchanged":"Numeric ≠ measurement";
    public string SavedRevision=>DisplayRecord is {} r?"Saved revision: "+r.Revision:"Saved revision: —";
    public string Quality=>CalibrationActive?CalibrationQuality:!_runtime.Fresh?"Catalog UNKNOWN · sync lại trước khi dùng dữ liệu":Editing?(Renaming?"Đổi tên · giữ nguyên tọa độ và nguồn dữ liệu":"NUMERIC · XYZ/ABC đã nhập · không có measured quality / RMS"):CatalogQuality;
    public string ActiveSummary
    {
        get
        {
            var frames=HmiActiveFrames.Read(_runtime);if(frames==null)return "Active Tool/Base UNKNOWN";
            var stale=frames.Tool.Stale || frames.Base.Stale ||
                (_runtime.Facts is {} f && new[]{("tools","tool",frames.Tool),("bases","base",frames.Base)}.Any(t=>
                    f.GetProperty(t.Item1).EnumerateArray().Any(r=>r.GetProperty("id").GetString()==t.Item3.Id &&
                        r.TryGetProperty("revision",out var rev) && rev.GetString()!=t.Item3.Revision)));
            return $"Jog: {frames.Tool.Name} / {frames.Base.Name}"+(stale?" · saved changed; Use required":"");
        }
    }
    public IReadOnlyList<string[]> PoseRows=>CalibrationActive && Preview?CalibrationPoseRows:
        (Editing && Preview?_previewPose:DisplayRecord?.Pose) is {} p?
        new[]{"X","Y","Z","A","B","C"}.Select((n,i)=>new[]{n,!Editing && (i<3?DisplayRecord?.XyzKnown:DisplayRecord?.AbcKnown)==false?"—":p.Values[i].ToString("0.###",CultureInfo.InvariantCulture),i<3?"mm":"deg"}).ToArray():[];
    private bool Writable=>_runtime.Fresh && _runtime.Facts is {} f && f.GetProperty("role").GetString()=="Expert" &&
        f.GetProperty("sim_mode").GetString()=="T1" && f.GetProperty("loaded").ValueKind==JsonValueKind.Null &&
        !f.GetProperty("worker_active").GetBoolean() && !f.GetProperty("jog_moving").GetBoolean() &&
        f.TryGetProperty("virtual_enable",out var enable) && enable.ValueKind==JsonValueKind.False &&
        f.GetProperty("execution_state").GetString() is "IDLE" or "STOPPED" or "COMPLETED" or "ERROR";
    public bool CanEdit=>Writable && !Busy && !Editing && Selected is {} r && r.Id is not ("tool_default" or "world" or "robroot");
    public bool CanUse=>Writable && !Busy && !Editing && Selected is { XyzKnown:true,AbcKnown:true };
    private bool DraftWritable=>Writable && !Busy && Editing && !DraftInvalidated && _draftContext==_runtime.CaptureContext &&
        Selected?.Id==_draftId && Selected?.Revision==_draftRevision;
    public bool CanSave=>DraftWritable && Preview && _previewPose!=null && !string.IsNullOrWhiteSpace(RecordName) && (!CalibrationActive || CalibrationGood);
    public bool CanNext=>DraftWritable && !Preview && (!CalibrationActive || !CapturePending && (CalibrationStage=="Identity" || CalibrationStage=="Collect" && CapturedCount==RequiredCount));
    public bool CanBack=>DraftWritable && (CalibrationActive?CalibrationStage is "Collect" or "Result" or "History":Preview);
    public bool InputsReadOnly=>Busy || DraftInvalidated || Preview;

    public FrameWorkspaceViewModel(HmiSimRuntimeClient runtime) {_runtime=runtime;runtime.Changed+=Refresh;Refresh();}
    partial void OnSelectedChanged(FrameCatalogRow? value) {if(!_refreshing)RefreshCommands();}
    private void FieldChanged() {if(Preview){Preview=false;_previewPose=null;}RefreshCommands();}
    partial void OnXChanged(string value)=>FieldChanged();partial void OnYChanged(string value)=>FieldChanged();partial void OnZChanged(string value)=>FieldChanged();
    partial void OnAChanged(string value)=>FieldChanged();partial void OnBChanged(string value)=>FieldChanged();partial void OnCChanged(string value)=>FieldChanged();
    partial void OnRecordNameChanged(string value)=>FieldChanged();
    [RelayCommand] private void SwitchKind(string kind)
    {
        if(Editing || Busy || kind is not ("tool" or "base"))return;
        if(_kind!=kind){_kind=kind;Selected=null;}Refresh();
    }
    [RelayCommand(CanExecute=nameof(CanEdit))] private void Numeric()=>Begin(false);
    [RelayCommand(CanExecute=nameof(CanEdit))] private void Rename()=>Begin(true);
    private void Begin(bool rename)
    {
        if(!CanEdit){Notice="Cần Expert/T1, stopped, Deselect và nhả Enable trước khi sửa frame.";return;}var r=Selected!;_draftContext=_runtime.CaptureContext;_draftRevision=r.Revision;_draftId=r.Id;_draftRecord=r;DraftInvalidated=false;
        RecordName=r.Name;var v=r.Pose.Values.Select(n=>n.ToString("R",CultureInfo.InvariantCulture)).ToArray();
        X=v[0];Y=v[1];Z=v[2];A=v[3];B=v[4];C=v[5];Editing=true;Renaming=rename;Preview=false;DiscardPending=false;
        Notice="Đang soạn · saved, active và chương trình chưa đổi.";RefreshCommands();
    }
    [RelayCommand(CanExecute=nameof(CanNext))] private async Task NextAsync()
    {
        if(!CanNext)return;
        if(CalibrationActive){await CalibrationNextAsync();return;}
        if(!FramePose.TryParse([X,Y,Z,A,B,C],out _previewPose) || string.IsNullOrWhiteSpace(RecordName))
        {Notice="Nhập đủ sáu số hữu hạn, dấu thập phân '.', và tên record.";Preview=false;RefreshCommands();return;}
        Preview=true;Notice=(Renaming?"Name preview":"NUMERIC preview")+" · Save chỉ lưu catalog; Use là bước riêng.";RefreshCommands();
    }
    [RelayCommand(CanExecute=nameof(CanBack))] private void Back() {if(CanBack){if(CalibrationActive)CalibrationBack();else Preview=false;RefreshCommands();}}
    [RelayCommand] private void Cancel() {if(Editing && !Busy){DiscardPending=true;RefreshCommands();}}
    [RelayCommand] private void Keep() {DiscardPending=false;RefreshCommands();}
    [RelayCommand] private async Task DiscardAsync()
    {
        if(Busy)return;var token=_calibrationToken;var cancelled=false;
        if(token!=null && _runtime.Fresh)
        {
            Busy=true;RefreshCommands();
            try{await _runtime.SendAsync("CAL_CANCEL",new(){["token"]=token});cancelled=true;}
            catch(Exception){/* Discard never replays an uncertain capture/save. A new Begin replaces the transient token. */}
            finally{Busy=false;}
        }
        EndDraft();Notice="Đã bỏ draft cục bộ. Saved/active không đổi."+(token!=null && !cancelled?" Kết thúc token core chưa xác nhận; mở mới để tạo phiên khác.":"");Refresh();
    }
    [RelayCommand] private void Menu()=>OpenMenu?.Invoke();
    [RelayCommand(CanExecute=nameof(CanSave))] private async Task SaveAsync()
    {
        if(!CanSave)return;
        if(CalibrationActive){await SaveCalibrationAsync();return;}
        var id=_draftId!;var revision=_draftRevision!;var pose=_previewPose!;var name=RecordName;var context=_draftContext;
        Busy=true;_saving=true;Notice="Đang chờ Save và readback từ core…";RefreshCommands();
        try
        {
            var result=await _runtime.SendAsync("FRAME_SAVE",new(){["kind"]=_kind,["id"]=id,["expected_revision"]=revision,["name"]=name,["pose"]=pose.Values,["name_only"]=Renaming});
            if(!_runtime.Fresh || context!=_runtime.CaptureContext || Selected is not {} saved || saved.Id!=id || saved.Name!=name ||
                saved.Revision!=result.GetProperty("revision").GetString() || !saved.Pose.Values.SequenceEqual(pose.Values))
                throw new InvalidOperationException("Save outcome UNKNOWN; sync and reopen record before another write");
            EndDraft();Notice="Đã lưu catalog. Active Jog giữ revision trước; chọn Use để áp dụng.";
        }
        catch(Exception ex) {if(!Equals(ex.Data["HmiDefinitiveRejection"],true))InvalidateDraft(ex.Message+" · Draft bị khóa; hãy kiểm tra catalog và bỏ draft trước khi mở lại.");else Notice=ex.Message;}
        finally {_saving=false;Busy=false;Refresh();}
    }
    [RelayCommand(CanExecute=nameof(CanUse))] private async Task UseAsync()
    {
        if(!CanUse)return;var row=Selected!;var kind=_kind;Busy=true;Notice="Đang chờ Use và active readback…";RefreshCommands();
        try
        {
            var result=await _runtime.SendAsync("FRAME_USE",new(){["kind"]=kind,["id"]=row.Id,["expected_revision"]=row.Revision});
            if(!_runtime.Fresh || _runtime.Facts is not {} f || f.GetProperty("active_"+kind+"_id").GetString()!=row.Id ||
                f.GetProperty("active_"+kind+"_revision").GetString()!=row.Revision || result.GetProperty("revision").GetString()!=row.Revision)
                throw new InvalidOperationException("Use outcome UNKNOWN; explicit sync required");
            Notice="Use đã xác nhận từ core. Chương trình/điểm đã lưu không đổi.";
        }
        catch(Exception ex){Notice=ex.Message;}
        finally {Busy=false;Refresh();}
    }
    private void InvalidateDraft(string reason) {if(DraftInvalidated)return;DraftInvalidated=true;Notice=reason;}
    private void EndDraft() {ClearCalibration();Editing=false;Preview=false;DiscardPending=false;Renaming=false;DraftInvalidated=false;_previewPose=null;_draftContext=null;_draftId=null;_draftRevision=null;_draftRecord=null;}
    public void Refresh()
    {
        lock (_refreshLock)
        {
            if (Editing && !_saving && (!(CalibrationActive ? CalibrationContextReady : Writable)
                || _draftContext != _runtime.CaptureContext))
                InvalidateDraft("Frame context lost/changed; draft bị khóa. Cancel → Yes để bỏ draft trước khi mở lại.");
            if (_runtime.Fresh && _runtime.Facts is { } f)
            {
                var incoming = new List<FrameCatalogRow>();
                foreach (var r in f.GetProperty(_kind == "tool" ? "tools" : "bases").EnumerateArray())
                {
                    try
                    {
                        var pose = FramePose.Read(_kind == "tool"
                            ? r.GetProperty("data").GetProperty("tcp")
                            : r.GetProperty("frame"));
                        var rev = r.GetProperty("revision").GetString()!;
                        if (rev.Length != 64 || !rev.All(Uri.IsHexDigit)
                            || pose.Values.Any(v => !double.IsFinite(v)))
                            continue;
                        incoming.Add(new(
                            r.GetProperty("id").GetString()!,
                            r.GetProperty("name").GetString()!,
                            rev,
                            r.TryGetProperty("provenance", out var p) ? p.GetString() ?? "UNKNOWN" : "UNKNOWN",
                            pose,
                            !r.TryGetProperty("xyz_known", out var xk) || xk.GetBoolean(),
                            !r.TryGetProperty("abc_known", out var ak) || ak.GetBoolean(),
                            r.TryGetProperty("calibration_report", out var report)
                                && report.ValueKind == JsonValueKind.Object ? report.GetRawText() : null));
                    }
                    catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
                    {
                    }
                }
                if (!incoming.SequenceEqual(Rows))
                {
                    var id = Selected?.Id;
                    _refreshing = true;
                    Rows.Clear();
                    foreach (var r in incoming) Rows.Add(r);
                    var activeId = f.GetProperty("active_" + _kind + "_id").GetString();
                    Selected = Rows.FirstOrDefault(r => r.Id == id)
                        ?? Rows.FirstOrDefault(r => r.Id == activeId)
                        ?? Rows.FirstOrDefault();
                    _refreshing = false;
                }
                var fallbackActiveId = f.GetProperty("active_" + _kind + "_id").GetString();
                Selected ??= Rows.FirstOrDefault(r => r.Id == fallbackActiveId) ?? Rows.FirstOrDefault();
                if (Editing && !_saving && (Selected?.Id != _draftId || Selected?.Revision != _draftRevision))
                    InvalidateDraft("Saved record changed; draft bị khóa. Cancel → Yes để bỏ draft trước khi mở lại.");
            }
            RefreshCalibration();
            RefreshCommands();
        }
    }
    private void RefreshCommands()
    {
        OnPropertyChanged(string.Empty);NumericCommand.NotifyCanExecuteChanged();RenameCommand.NotifyCanExecuteChanged();SaveCommand.NotifyCanExecuteChanged();UseCommand.NotifyCanExecuteChanged();NextCommand.NotifyCanExecuteChanged();BackCommand.NotifyCanExecuteChanged();CalibrationCommandsChanged();
    }
    public void Dispose()=>_runtime.Changed-=Refresh;
}
