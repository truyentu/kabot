using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
namespace RobotController.UI.Hmi.Frames;

public sealed partial class FrameWorkspaceViewModel
{
    private string? _calibrationToken,_pendingSampleId;
    private JsonElement? _calibrationResult;
    private string _historyReturn="Collect";
    [ObservableProperty] private bool _calibrationActive,_capturePending;
    [ObservableProperty] private string _calibrationStage="Identity";
    [ObservableProperty] private int _capturedCount,_selectedMeasurement;
    public ObservableCollection<string> Measurements {get;}=[];
    public string CalibrationMethod=>_kind=="tool"?"XYZ 4-point":"ABC 3-point";
    public int RequiredCount=>_kind=="tool"?4:3;
    public bool CalibrationIdentity=>CalibrationActive && CalibrationStage=="Identity";
    public bool CalibrationCollect=>CalibrationActive && CalibrationStage=="Collect";
    public bool CalibrationHistory=>CalibrationActive && CalibrationStage=="History";
    public bool CalibrationResult=>CalibrationActive && CalibrationStage=="Result";
    public bool CalibrationBase=>CalibrationActive && _kind=="base";
    public bool CalibrationXyz=>CalibrationActive && _kind=="tool";
    public int FooterColumns=>CalibrationXyz?7:6;
    public string CurrentSampleDescription=>CurrentCalibrationSample is {} sample?$"{sample.GetProperty("source")} · {sample.GetProperty("frame")}\n"+string.Join(" / ",sample.GetProperty("pose").EnumerateArray().Select(v=>v.GetDouble().ToString("0.###",CultureInfo.InvariantCulture)))+" [mm / deg]":"Chưa có mẫu hợp lệ";
    public string CaptureInstruction=>_kind=="tool"?$"Chạm cùng điểm chuẩn từ hướng {Math.Min(CapturedCount+1,4)}/4.":
        "Chạm TCP: "+new[]{"Origin","+X point","XY plane (+Y)","Đủ 3 điểm"}[Math.Min(CapturedCount,3)];
    public string CaptureSummary=>$"Đã ghi {CapturedCount}/{RequiredCount} · {(_kind=="tool"?"FLANGE_IN_WORLD":"TCP_IN_WORLD")}\nE1/E2 cố định 0 · "+CurrentSampleSource;
    public string CalibrationMethodNote=>_kind=="tool"?"XYZ4 chỉ xác định vị trí; ABC cần bước riêng.":"Base3 dùng TCP của mounted Tool đã biết XYZ/ABC; lấy điểm theo Origin, +X, XY (+Y).";
    public string MountedTool=>_runtime.Facts is {} f?$"Mounted Tool: {f.GetProperty("active_tool_name")} · {f.GetProperty("active_tool_id")}":"Mounted Tool: —";
    private JsonElement? CalibrationFacts=>_runtime.Facts is {} f && f.TryGetProperty("calibration",out var c) && c.ValueKind==JsonValueKind.Object?c:null;
    private JsonElement? CurrentCalibrationSample=>CalibrationFacts is {} c && c.TryGetProperty("current_sample",out var sample) && sample.ValueKind==JsonValueKind.Object?sample:null;
    private string CurrentSampleSource=>CurrentCalibrationSample is {} s?s.GetProperty("source").GetString()??"UNKNOWN":"UNKNOWN";
    private bool CalibrationContextReady=>_runtime.Fresh && _runtime.Facts is {} f && f.GetProperty("role").GetString()=="Expert" && f.GetProperty("sim_mode").GetString()=="T1" &&
        f.GetProperty("loaded").ValueKind==JsonValueKind.Null && !f.GetProperty("worker_active").GetBoolean() && f.GetProperty("execution_state").GetString() is "IDLE" or "STOPPED" or "COMPLETED" or "ERROR";
    private bool CalibrationGood=>_calibrationResult is {} r && r.TryGetProperty("quality",out var q) && q.GetString()=="GOOD_SIM";
    public bool CanCalibrate=>DraftWritable && CalibrationCollect && !CapturePending && CapturedCount<RequiredCount && CurrentCalibrationSample!=null;
    public bool CanConfirmCapture=>DraftWritable && CapturePending;
    public bool CanMeasurements=>DraftWritable && CalibrationActive && CapturedCount>0 && !CalibrationHistory && !CapturePending;
    public bool CanRetake=>DraftWritable && CalibrationHistory && SelectedMeasurement>=0 && SelectedMeasurement<CapturedCount;
    public bool CanFeedSynthetic=>DraftWritable && CalibrationCollect && CapturedCount<RequiredCount;
    private static string Metric(JsonElement result,string key)=>result.TryGetProperty(key,out var v) && v.ValueKind==JsonValueKind.Number && v.TryGetDouble(out var n)?n.ToString("0.#########",CultureInfo.InvariantCulture):"—";
    private string FormatCalibrationQuality(JsonElement r)=>
        $"{r.GetProperty("quality")} · SIM_EXACT_V1 · {r.GetProperty("source")}\n"+(_kind=="tool"?
            $"RMS {Metric(r,"rms_mm")} mm · max {Metric(r,"max_error_mm")} mm\nCondition {Metric(r,"condition_number")} · equation RMS {Metric(r,"equation_rms_mm")} mm\nXYZ đã tính; ABC chưa xác định, cần bước riêng.":
            $"Baseline nhỏ nhất {Metric(r,"min_baseline_mm")} mm · sin(angle) {Metric(r,"sin_angle")}\nRMS: — (3 điểm định nghĩa, không có đo kiểm độc lập).");
    public string CalibrationQuality=>_calibrationResult is {} r?FormatCalibrationQuality(r):"Đang thu mẫu · chưa có kết quả/chất lượng. Ngưỡng SIM không xác nhận độ chính xác robot thực.";
    private string CatalogQuality
    {
        get
        {
            if(Selected?.CalibrationReport is {} text)
            {
                try{using var report=JsonDocument.Parse(text);return FormatCalibrationQuality(report.RootElement);}catch(JsonException){}catch(KeyNotFoundException){}
            }
            return "XYZ/ABC từ catalog · "+(Selected?.Provenance??"UNKNOWN");
        }
    }
    private IReadOnlyList<string[]> CalibrationPoseRows=>_calibrationResult is {} r && r.TryGetProperty("pose",out var pose) && pose.ValueKind==JsonValueKind.Array?
        new[]{"X","Y","Z","A","B","C"}.Select((n,i)=>new[]{n,pose[i].ValueKind==JsonValueKind.Null?"—":pose[i].GetDouble().ToString("0.###",CultureInfo.InvariantCulture),i<3?"mm":"deg"}).ToArray():[];
    [RelayCommand(CanExecute=nameof(CanEdit))] private async Task BeginMeasuredAsync()
    {
        if(!CanEdit)return;Begin(false);CalibrationActive=true;CalibrationStage="Identity";Busy=true;RefreshCommands();
        try
        {
            var response=await _runtime.SendAsync("CAL_BEGIN",new(){["kind"]=_kind,["id"]=_draftId,["expected_revision"]=_draftRevision});
            var token=response.GetProperty("token").GetString();
            if(_draftContext!=_runtime.CaptureContext || CalibrationFacts is not {} facts || facts.GetProperty("token").GetString()!=token || !facts.GetProperty("valid").GetBoolean())throw new InvalidOperationException("Calibration begin UNKNOWN; reopen required");
            _calibrationToken=token;Notice="Number giữ nguyên; đặt tên rồi Next để bắt đầu thu mẫu.";
        }
        catch(Exception ex){InvalidateDraft(ex.Message);}
        finally{Busy=false;Refresh();}
    }
    private async Task CalibrationNextAsync()
    {
        if(string.IsNullOrWhiteSpace(RecordName)){Notice="Tên record không được trống.";return;}
        if(CalibrationIdentity){CalibrationStage="Collect";Notice="Calibrate ghim mẫu; Yes mới gửi capture. Không phát lệnh chuyển động.";RefreshCommands();return;}
        await CalibrationActionAsync(async()=>
        {
            var response=await _runtime.SendAsync("CAL_SOLVE",new(){["token"]=_calibrationToken});var result=response.GetProperty("result");
            if(CalibrationFacts is not {} facts || facts.GetProperty("result").GetProperty("result_token").GetString()!=result.GetProperty("result_token").GetString())throw new InvalidOperationException("Solve readback UNKNOWN");
            _calibrationResult=result.Clone();Preview=true;CalibrationStage="Result";
            if(result.GetProperty("pose").ValueKind==JsonValueKind.Array)
            {
                var values=_draftRecord!.Pose.Values.ToArray();for(int i=0;i<6;++i)if(result.GetProperty("pose")[i].ValueKind==JsonValueKind.Number && result.GetProperty("pose")[i].TryGetDouble(out var n))values[i]=n;
                FramePose.TryParse(values.Select(v=>v.ToString("R",CultureInfo.InvariantCulture)).ToArray(),out _previewPose);
            }
            Notice=CalibrationGood?"Đạt điều kiện lưu (SIM). Save chỉ lưu catalog; không đổi active.":"Kết quả không đạt điều kiện SIM. Meas.points → Retake để đo lại.";
        });
    }
    private void CalibrationBack()
    {
        CapturePending=false;_pendingSampleId=null;
        CalibrationStage=CalibrationHistory?_historyReturn:CalibrationResult?"Collect":"Identity";
        Preview=CalibrationStage=="Result";
    }
    [RelayCommand(CanExecute=nameof(CanCalibrate))] private void Calibrate()
    {
        if(!CanCalibrate)return;_pendingSampleId=CurrentCalibrationSample!.Value.GetProperty("id").GetString();CapturePending=true;
        Notice="Ghi mẫu hiện tại? Yes gửi capture, No không thêm điểm.";RefreshCommands();
    }
    [RelayCommand] private void RejectCapture(){CapturePending=false;_pendingSampleId=null;Notice="Không ghi mẫu.";RefreshCommands();}
    [RelayCommand(CanExecute=nameof(CanConfirmCapture))] private async Task ConfirmCaptureAsync()
    {
        if(!CanConfirmCapture)return;var sample=CurrentCalibrationSample;
        if(sample==null || sample.Value.GetProperty("id").GetString()!=_pendingSampleId){RejectCapture();Notice="Mẫu thay đổi trước Yes; Calibrate lại.";return;}
        var id=_pendingSampleId;var index=CapturedCount;CapturePending=false;
        await CalibrationActionAsync(async()=>
        {
            var response=await _runtime.SendAsync("CAL_CAPTURE",new(){["token"]=_calibrationToken,["index"]=index,["sample_id"]=id,["frame"]=sample.Value.GetProperty("frame").GetString()});
            if(response.GetProperty("count").GetInt32()!=index+1 || response.GetProperty("sample_id").GetString()!=id || CalibrationFacts is not {} facts ||
                facts.GetProperty("samples").GetArrayLength()!=index+1 || facts.GetProperty("samples")[index].GetProperty("id").GetString()!=id)throw new InvalidOperationException("Capture ACK/readback UNKNOWN");
            _pendingSampleId=null;_calibrationResult=null;Preview=false;Notice=$"Đã xác nhận mẫu {index+1}/{RequiredCount}.";
        });
    }
    [RelayCommand(CanExecute=nameof(CanMeasurements))] private void MeasurementPoints(){_historyReturn=CalibrationStage;CalibrationStage="History";Preview=false;SelectedMeasurement=0;RefreshCommands();}
    partial void OnSelectedMeasurementChanged(int value)=>RefreshCommands();
    [RelayCommand(CanExecute=nameof(CanRetake))] private async Task RetakeAsync()
    {
        if(!CanRetake)return;int index=SelectedMeasurement;
        await CalibrationActionAsync(async()=>
        {
            var response=await _runtime.SendAsync("CAL_RETAKE",new(){["token"]=_calibrationToken,["index"]=index});
            if(response.GetProperty("count").GetInt32()!=index || CalibrationFacts is not {} facts || facts.GetProperty("samples").GetArrayLength()!=index || facts.GetProperty("result").ValueKind!=JsonValueKind.Null)throw new InvalidOperationException("Retake readback UNKNOWN");
            _calibrationResult=null;_previewPose=null;Preview=false;CalibrationStage="Collect";Notice="Đã bỏ điểm được chọn và các điểm sau; kết quả cũ hết hiệu lực.";
        });
    }
    [RelayCommand(CanExecute=nameof(CanFeedSynthetic))] private async Task FeedSyntheticAsync(string? scenario)
    {
        if(!CanFeedSynthetic)return;
        await CalibrationActionAsync(async()=>{await _runtime.SendAsync("CAL_SIM_SAMPLE",new(){["token"]=_calibrationToken,["index"]=CapturedCount,["scenario"]=scenario??"ideal"});Notice="SYNTHETIC fixture · không đổi joints hoặc live pose. Calibrate → Yes để ghi mẫu.";});
    }
    private async Task SaveCalibrationAsync()
    {
        var token=_calibrationResult!.Value.GetProperty("result_token").GetString();var context=_draftContext;var name=RecordName;
        _saving=true;
        await CalibrationActionAsync(async()=>
        {
            var response=await _runtime.SendAsync("CAL_SAVE",new(){["token"]=_calibrationToken,["result_token"]=token,["name"]=name});
            if(!_runtime.Fresh || context!=_runtime.CaptureContext || Selected is not {} row || row.Id!=_draftId || row.Name!=name || row.Revision!=response.GetProperty("revision").GetString() ||
                _previewPose is not {} expected || !row.Pose.Values.SequenceEqual(expected.Values) || !row.XyzKnown || row.AbcKnown!=(_kind=="base"))throw new InvalidOperationException("Calibration Save outcome UNKNOWN; check catalog before reopen");
            var isTool=_kind=="tool";EndDraft();Notice="Đã lưu calibration vào catalog. Active giữ nguyên; "+(isTool?"XYZ4 cần thiết lập ABC trước Use.":"chọn Use để áp dụng Base mới.");
        });
        _saving=false;Refresh();
    }
    private async Task CalibrationActionAsync(Func<Task> action)
    {
        Busy=true;RefreshCommands();
        try{await action();}
        catch(Exception ex){if(Equals(ex.Data["HmiDefinitiveRejection"],true))Notice=ex.Message;else InvalidateDraft(ex.Message+" · draft bị khóa, không tự gửi lại.");}
        finally{Busy=false;Refresh();}
    }
    private void RefreshCalibration()
    {
        if(!CalibrationActive || _saving || Busy || _calibrationToken==null || DraftInvalidated)return;
        if(CalibrationFacts is not {} facts || facts.GetProperty("token").GetString()!=_calibrationToken || !facts.GetProperty("valid").GetBoolean()){InvalidateDraft("Calibration session/context mất hiệu lực; draft giữ lại và bị khóa.");return;}
        var samples=facts.GetProperty("samples");CapturedCount=samples.GetArrayLength();
        var lines=samples.EnumerateArray().Select((s,i)=>$"P{i+1} · {s.GetProperty("source")} · {s.GetProperty("frame")}\n"+string.Join(" / ",s.GetProperty("pose").EnumerateArray().Select(v=>v.GetDouble().ToString("0.###",CultureInfo.InvariantCulture)))+" [mm / deg]").ToArray();
        if(!Measurements.SequenceEqual(lines)){Measurements.Clear();foreach(var line in lines)Measurements.Add(line);}
        if(CapturePending && CurrentCalibrationSample?.GetProperty("id").GetString()!=_pendingSampleId){CapturePending=false;_pendingSampleId=null;Notice="Mẫu thay đổi trước Yes; Calibrate lại.";}
    }
    private void ClearCalibration(){CalibrationActive=false;CapturePending=false;CalibrationStage="Identity";_calibrationToken=null;_pendingSampleId=null;_calibrationResult=null;CapturedCount=0;Measurements.Clear();}
    private void CalibrationCommandsChanged(){BeginMeasuredCommand.NotifyCanExecuteChanged();CalibrateCommand.NotifyCanExecuteChanged();ConfirmCaptureCommand.NotifyCanExecuteChanged();MeasurementPointsCommand.NotifyCanExecuteChanged();RetakeCommand.NotifyCanExecuteChanged();FeedSyntheticCommand.NotifyCanExecuteChanged();}
}
