using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Frames;

namespace RobotController.UI.Hmi.Station;

public sealed record StationAxis(int Slot,string Name,string Type,string Unit,double Min,double Max)
{
    public string Limits=>FormattableString.Invariant($"{Min:0.###} … {Max:0.###}");
}
public sealed class StationUnit(string id,string name,string type,bool registryActive,bool supported,IReadOnlyList<StationAxis> axes) : ObservableObject
{
    // Mutable presentation state must not participate in record equality/hash:
    // WPF indexes Items by hash and otherwise loses selection after notifications.
    public string Id {get;}=id;
    public string Name {get;}=name;
    public string Type {get;}=type;
    public bool RegistryActive {get;}=registryActive;
    public bool Supported {get;}=supported;
    public IReadOnlyList<StationAxis> Axes {get;}=axes;
    public string Caption=>$"{Name}\n{Type}";
    public string AxisCaption=>string.Join("\n",Axes.Select(a=>$"{a.Name}   slot {a.Slot}   {a.Unit}   {a.Min:0.###} … {a.Max:0.###}"));
    public string SupportLabel=>Supported?"":"UNSUPPORTED · inspection only";
    public string StateLine {get;private set;}="";
    public void UpdateInclusion(bool draft,bool applied)
    {
        var line=$"Draft {(draft?"included":"excluded")} · applied {(applied?"included":"excluded")}";
        if(StateLine==line)return;StateLine=line;OnPropertyChanged(nameof(StateLine));
    }
}
public static class StationAxisMap
{
    public static string Validate(IEnumerable<StationUnit> catalog,IEnumerable<string> included)
    {
        var units=catalog.ToDictionary(u=>u.Id);var ids=new HashSet<string>();var slots=new HashSet<int>();
        foreach(var id in included)
        {
            if(!ids.Add(id) || !units.TryGetValue(id,out var u))return "Unknown/duplicate unit ID";
            if(!u.Supported)return "Unit/profile chưa hỗ trợ";
            foreach(var a in u.Axes)
            {
                if(a.Slot is <6 or >7)return "Chỉ hỗ trợ E1/E2 (slot 6/7)";
                if(!slots.Add(a.Slot))return $"E{a.Slot-5}/slot{a.Slot} conflict · không tự renumber";
                if(a.Type is not ("rotary" or "linear") || a.Unit!=(a.Type=="rotary"?"deg":"mm") || !double.IsFinite(a.Min) || !double.IsFinite(a.Max) || a.Min>=a.Max)return "Axis type/unit/limits invalid";
            }
        }
        return "";
    }
}

/// <summary>R09 configuration owner. CONFIG_SIM snapshots never activate physical units.</summary>
public sealed partial class StationWorkspaceViewModel : ObservableObject,IDisposable
{
    private readonly HmiSimRuntimeClient _runtime;
    private readonly Func<bool> _programOpen;
    private JsonElement? _station;
    private readonly HashSet<string> _included=[];
    private string? _draftContext,_draftRevision,_draftCatalog,_draftUnit,_draftRoot;
    private string _editKind="station",_unitFingerprint="";
    private bool _refreshing,_saving;
    [ObservableProperty] private StationUnit? _selectedUnit;
    [ObservableProperty] private string _page="Station",_policy="INDEPENDENT",_boundUnit="",_selectedGroup="Robot";
    [ObservableProperty] private string _x="",_y="",_z="",_a="",_b="",_c="";
    [ObservableProperty] private bool _editing,_preview,_busy,_draftInvalidated,_discardPending,_needsReadback;
    [ObservableProperty] private string _notice="Chọn unit để xem; Save và Apply SIM riêng. Chưa có external motion adapter.";
    public ObservableCollection<StationUnit> Units {get;}=[];
    public ObservableCollection<string> Groups {get;}=["Robot","External axes"];
    public IReadOnlyList<string> Policies {get;}=["INDEPENDENT","TIME_SYNCHRONIZED","WORKPIECE_COUPLED"];
    public bool IsIndependent {get=>Policy=="INDEPENDENT";set {if(value)Policy="INDEPENDENT";}}
    public bool IsTimed {get=>Policy=="TIME_SYNCHRONIZED";set {if(value)Policy="TIME_SYNCHRONIZED";}}
    public bool IsWorkpiece {get=>Policy=="WORKPIECE_COUPLED";set {if(value)Policy="WORKPIECE_COUPLED";}}
    public event Action<string>? NavigationRequested;
    public event Action? GroupChanged;
    private static string Short(string? value)=>string.IsNullOrEmpty(value)?"—":value[..Math.Min(8,value.Length)];
    public string SavedRevision=>_station?.GetProperty("saved_revision").GetString()??"";
    public string AppliedRevision=>_station?.GetProperty("applied_revision").GetString()??"";
    private JsonElement? Saved=>_station is {} s?s.GetProperty("saved"):null;
    private JsonElement? Applied=>_station is {} s?s.GetProperty("applied"):null;
    public string Title=>ShowNumeric || ShowProcedure?"External kinematic system":Page switch {"Coupling"=>"Station · motion policy","Jog"=>"Jogging Options",_=>"Station configuration"};
    public string Breadcrumb=>ShowNumeric || ShowProcedure?"Start-up  ▸  Calibrate  ▸  External kinematic system":ShowJog?"Options  ▸  Jog  ▸  Keys":"Configuration  ▸  External axes  ▸  "+Page;
    public string ContextText=>_runtime.Fresh && _runtime.Facts is {} f?$"SIM · {f.GetProperty("role")} / {f.GetProperty("sim_mode")} / {f.GetProperty("execution_state")}":"UNKNOWN · explicit readback required";
    public string DisplayNotice=>!_runtime.Fresh || NeedsReadback?
        "Station UNKNOWN · explicit readback cần fresh source."+(Editing?" Draft giữ lại nhưng khóa.":""):
        _station is {} s && s.GetProperty("error").GetString() is {Length:>0} error?error:ShowJog?GroupDetails:Notice;
    public string Summary=>$"Station CELL_SIM_01 · {(Editing?"draft":"saved")} · saved {Short(SavedRevision)} / applied SIM {Short(AppliedRevision)}\n"+
        (_station is {} s && s.GetProperty("last_selected_binding").ValueKind==JsonValueKind.Object?$"Last Select: {Short(s.GetProperty("last_selected_binding").GetProperty("station_revision").GetString())}":"Last Select: —")+" · Tool/Base và điểm chương trình giữ riêng";
    public bool ShowStation=>Page=="Station";public bool ShowCoupling=>Page=="Coupling";
    public bool ShowNumeric=>Page is "Root" or "Offset";public bool ShowJog=>Page=="Jog";
    public bool ShowProcedure=>Page is "RootProcedure" or "OffsetProcedure" or "RailProcedure";
    public string ProcedureTitle=>Page switch {"RootProcedure"=>"Root point (measured) · DEFERRED","OffsetProcedure"=>"Workpiece offset (measured) · DEFERRED",_=>"Linear unit / Linear unit (numeric) · DEFERRED"};
    public string ProcedureText=>Page switch {
        "RootProcedure"=>"1. Machine data, calibrated Tool và pin đã biết so với FLANGE.\n\n2. Chạm cùng pin ở bốn vị trí external axes khác nhau; nguồn dùng Calibrate → Next.\n\n3. Project chưa có solver đo ROOT được kiểm chứng.\n\nChỉ đối chiếu procedure KSS83 physical142–144; không capture, solver, quality hoặc Save.",
        "OffsetProcedure"=>"1. ROOT và calibrated Tool đã biết.\n\n2. Chạm Origin, +X, XY (+Y) trên phôi; nguồn dùng Calibrate → Next từng điểm.\n\n3. Project chưa có solver measured offset được kiểm chứng.\n\nChỉ đối chiếu procedure KSS83 physical145–146; không dùng Base3 tĩnh thay cho external offset.",
        _=>"Rail thay đổi robot ROOT, dùng calibration riêng.\n\n1. Machine data + calibrated Tool; T1, không Open/Selected.\n\n2. Ba lần tới cùng mốc, rail ở ba vị trí đủ xa; xác định dấu trục.\n\n3. KUKA có bước sửa điểm đã teach Base0; migration project chưa được duyệt.\n\nKSS83 physical139–141: chỉ procedure; không solver/mẫu/quality/Save, không dùng thuật toán ROOT positioner cho rail."};
    public string UnitDetails=>SelectedUnit is {} u?$"{u.Name} · {u.Id}\n{u.AxisCaption}\nRegistry: {(u.RegistryActive?"active":"inactive")} (readback riêng)":"Chọn unit";
    public string Inclusion=>SelectedUnit is {} u?$"Draft: {(_included.Contains(u.Id)?"included":"excluded")} · applied SIM: {(Applied is {} a && a.GetProperty("included").EnumerateArray().Any(i=>i.GetString()==u.Id)?"included":"excluded")}":"—";
    public string PolicyDetails=>$"Draft: {Policy}\nSaved: {Saved?.GetProperty("policy").GetString()??"—"}\nApplied SIM: {Applied?.GetProperty("policy").GetString()??"—"}\nExplicit unit: {(string.IsNullOrEmpty(BoundUnit)?"—":BoundUnit)}\nPlanner: UNAVAILABLE · không có eligible/Run";
    public string FrameDetails
    {
        get
        {
            if(Saved is not {} saved || SelectedUnit is not {} u || !saved.GetProperty("frames").TryGetProperty(u.Id,out var f))return "ROOT/offset: UNKNOWN";
            return $"ROOT {Short(f.GetProperty("root_revision").GetString())} · relative WORLD\nOffset: {(f.GetProperty("offset").ValueKind==JsonValueKind.Null?"UNKNOWN":f.GetProperty("offset_valid").GetBoolean()?"known · current ROOT":"stale · reconfirm required")} · relative external FLANGE";
        }
    }
    public string NumericTitle=>(Page=="Root"?"Root point (numeric)":"Workpiece offset (numeric)")+(Preview?" · Review":" · Enter data");
    public string NumericImpact=>Page=="Root"?"Save tăng ROOT revision. Offset phụ thuộc ROOT cũ mất hiệu lực đến khi xác nhận lại.\n\nSaved station đổi; applied SIM và chương trình đã Select giữ nguyên.":"Offset là WORKPIECE so với external FLANGE.\n\nSave ghim ROOT revision hiện hành. Known zero phải được nhập/xác nhận rõ; unknown không tự thành identity.";
    public string MappingIssue=>StationAxisMap.Validate(Units,_included);
    public string MappingStatus=>MappingIssue.Length==0?"Mapping E1/E2 hợp lệ · không tự renumber.":MappingIssue;
    public string GroupDetails=>SelectedGroup=="Robot"?"Robot J1…J6 · adapter joint Jog SIM hiện có.":
        !GroupAvailable?"UNAVAILABLE · group không có trong applied SIM; không chuyển ngầm về Robot.":"External group · chỉ xem mapping. Jog adapter UNAVAILABLE; Keys Sync khác coupling.";
    public bool GroupAvailable=>SelectedGroup=="Robot" || Applied is {} a && (SelectedGroup=="External axes"?a.GetProperty("included").GetArrayLength()>0:a.GetProperty("included").EnumerateArray().Any(i=>i.GetString()==SelectedGroup));
    public bool RobotGroup=>SelectedGroup=="Robot";
    public IEnumerable<StationAxis> GroupAxes=>RobotGroup || !GroupAvailable || Applied is not {} applied?[]:
        Units.Where(u=>applied.GetProperty("included").EnumerateArray().Any(i=>i.GetString()==u.Id) &&
            (SelectedGroup=="External axes" || u.Id==SelectedGroup)).SelectMany(u=>u.Axes).OrderBy(a=>a.Slot);
    private bool ContextReady=>_runtime.Fresh && !NeedsReadback && _station is {} s && s.GetProperty("error").GetString()=="" && !_programOpen() &&
        _runtime.Facts is {} f && f.GetProperty("role").GetString()=="Expert" && f.GetProperty("sim_mode").GetString()=="T1" && f.GetProperty("loaded").ValueKind==JsonValueKind.Null &&
        !f.GetProperty("worker_active").GetBoolean() && !f.GetProperty("jog_moving").GetBoolean() && !f.GetProperty("virtual_enable").GetBoolean() &&
        f.GetProperty("execution_state").GetString() is "IDLE" or "STOPPED" or "COMPLETED" or "ERROR";
    public bool CanBegin=>ContextReady && !Busy && !Editing;
    public bool CanPolicyInput=>CanBegin || DraftWritable && _editKind=="station";
    private bool DraftWritable=>ContextReady && Editing && !Busy && !DraftInvalidated && _draftContext==_runtime.CaptureContext && SavedRevision==_draftRevision;
    public bool CanToggle=>(CanBegin || DraftWritable && _editKind=="station") && SelectedUnit is {Supported:true};
    public bool CanNumeric=>CanBegin && SelectedUnit?.Id=="positioner_d500";
    public bool CanNext=>DraftWritable && ShowNumeric && !Preview && FramePose.TryParse([X,Y,Z,A,B,C],out _);
    public bool CanBack=>DraftWritable && ShowNumeric && Preview;
    private bool PolicyValid=>Policy=="INDEPENDENT" || !string.IsNullOrEmpty(BoundUnit) && _included.Contains(BoundUnit) && BoundUnit=="positioner_d500" &&
        (Policy!="WORKPIECE_COUPLED" || Saved is {} saved && saved.GetProperty("frames").GetProperty(BoundUnit).GetProperty("offset_valid").GetBoolean());
    public bool CanSave=>DraftWritable && MappingIssue.Length==0 && (_editKind=="station"?PolicyValid:Preview);
    public bool CanApply=>CanBegin && SavedRevision!=AppliedRevision && Saved is {} saved && (saved.GetProperty("policy").GetString()!="WORKPIECE_COUPLED" ||
        saved.GetProperty("frames").GetProperty(saved.GetProperty("unit_id").GetString()!).GetProperty("offset_valid").GetBoolean());
    public bool CanReselect=>!Editing && !Busy && !NeedsReadback && _runtime.Fresh && SavedRevision==AppliedRevision;
    public bool InputsReadOnly=>Busy || DraftInvalidated || Preview || !Editing;

    public StationWorkspaceViewModel(HmiSimRuntimeClient runtime,Func<bool>? programOpen=null)
    {_runtime=runtime;_programOpen=programOpen??(()=>false);runtime.Changed+=Refresh;Refresh();}
    public void OpenPage(string page)
    {
        if(Editing || Busy)return;Page=page;
        if(page is "Root" or "Offset")BeginNumeric(page);Notify();
    }
    partial void OnSelectedUnitChanged(StationUnit? value){if(!_refreshing)Notify();}
    partial void OnSelectedGroupChanged(string value){if(!_refreshing){GroupChanged?.Invoke();Notify();}}
    partial void OnPolicyChanged(string value){if(!_refreshing){if(CanBegin)Begin("station");Notify();}}
    partial void OnBoundUnitChanged(string value){if(!_refreshing){if(CanBegin && !string.IsNullOrEmpty(value))Begin("station");Notify();}}
    private void NumericChanged(){if(!_refreshing && Editing && ShowNumeric){Preview=false;Notify();}}
    partial void OnXChanged(string value)=>NumericChanged();partial void OnYChanged(string value)=>NumericChanged();partial void OnZChanged(string value)=>NumericChanged();
    partial void OnAChanged(string value)=>NumericChanged();partial void OnBChanged(string value)=>NumericChanged();partial void OnCChanged(string value)=>NumericChanged();
    private void Begin(string kind)
    {
        _editKind=kind;_draftContext=_runtime.CaptureContext;_draftRevision=SavedRevision;_draftCatalog=_station?.GetProperty("catalog_revision").GetString();
        _draftUnit=SelectedUnit?.Id;Editing=true;DraftInvalidated=false;Preview=false;DiscardPending=false;Notice="Draft · chưa Save/Apply SIM.";
    }
    [RelayCommand(CanExecute=nameof(CanToggle))] private void ToggleInclude()
    {
        if(!CanToggle)return;if(!Editing)Begin("station");if(!_included.Add(SelectedUnit!.Id)){_included.Remove(SelectedUnit.Id);if(BoundUnit==SelectedUnit.Id)BoundUnit="";}Notify();
    }
    [RelayCommand(CanExecute=nameof(CanBegin))] private void EditPolicy(){if(CanBegin){Begin("station");Page="Coupling";Notify();}}
    public void BeginNumeric(string page)
    {
        if(!CanNumeric){X=Y=Z=A=B=C="";Notice="Numeric external frame cần D500, Expert/T1, no Open/Selected và nhả Enable. Rail/measured commissioning deferred.";Notify();return;}
        Begin(page=="Root"?"root":"offset");Page=page;
        var f=Saved!.Value.GetProperty("frames").GetProperty(_draftUnit!);_draftRoot=f.GetProperty("root_revision").GetString();
        var pose=f.GetProperty(_editKind=="root"?"root":"offset");var values=pose.ValueKind==JsonValueKind.Array?pose.EnumerateArray().Select(n=>n.GetDouble().ToString("R",CultureInfo.InvariantCulture)).ToArray():Enumerable.Repeat("",6).ToArray();
        X=values[0];Y=values[1];Z=values[2];A=values[3];B=values[4];C=values[5];Notify();
    }
    [RelayCommand(CanExecute=nameof(CanNext))] private void Next()
    {if(!FramePose.TryParse([X,Y,Z,A,B,C],out _)){Notice="Nhập đủ sáu số hữu hạn, mm/deg; dấu thập phân '.'";return;}Preview=true;Notice="Review numeric · kiểm tra sáu giá trị và ảnh hưởng trước Save.";Notify();}
    [RelayCommand(CanExecute=nameof(CanBack))] private void Back(){Preview=false;Notify();}
    [RelayCommand] private void Cancel(){if(Editing && !Busy){DiscardPending=true;Notify();}}
    [RelayCommand] private void Keep(){DiscardPending=false;Notify();}
    [RelayCommand] private void Discard()
    {
        if(Busy || !DiscardPending)return;
        Editing=false;Preview=false;DraftInvalidated=false;DiscardPending=false;Page="Station";
        _draftContext=_draftRevision=_draftCatalog=_draftUnit=_draftRoot=null;
        Notice="Discarded local draft · saved/applied/Last Select giữ nguyên.";Refresh();
    }
    [RelayCommand(CanExecute=nameof(CanSave))] private async Task SaveAsync()
    {
        if(!CanSave)return;
        var payload=new Dictionary<string,object?>{["expected_revision"]=_draftRevision,["catalog_revision"]=_draftCatalog};
        var op="STATION_SAVE";
        if(_editKind=="station"){payload["included"]=_included.Order().ToArray();payload["policy"]=Policy;payload["unit_id"]=BoundUnit??"";}
        else{
            if(!FramePose.TryParse([X,Y,Z,A,B,C],out var pose))return;
            op=_editKind=="root"?"STATION_ROOT_SAVE":"STATION_OFFSET_SAVE";payload["unit_id"]=_draftUnit;payload["pose"]=pose!.Values;payload["root_revision"]=_draftRoot;
        }
        await Transaction(op,payload,"saved_revision",()=>{Editing=false;Preview=false;Page="Station";Notice="Saved · applied SIM chưa đổi; Apply là bước riêng.";});
    }
    [RelayCommand(CanExecute=nameof(CanApply))] private async Task ApplyAsync()
    {
        if(!CanApply)return;
        await Transaction("STATION_APPLY",new(){["expected_revision"]=SavedRevision,["catalog_revision"]=_station?.GetProperty("catalog_revision").GetString()},"applied_revision",
            ()=>Notice="Applied CONFIG_SIM snapshot · không Activate registry, không cho phép external Run. Select lại chương trình là bước riêng.");
    }
    private async Task Transaction(string op,Dictionary<string,object?> payload,string key,Action confirmed)
    {
        var context=_runtime.CaptureContext;Busy=true;_saving=true;Notify();
        try{
            var response=await _runtime.SendAsync(op,payload);
            if(context!=_runtime.CaptureContext || !_runtime.Fresh || _runtime.Facts is not {} facts || !facts.TryGetProperty("station",out var s) || !response.TryGetProperty(key,out var revision) || s.GetProperty(key).GetString()!=revision.GetString())
                throw new InvalidOperationException("Station outcome UNKNOWN; matching ACK/readback required");
            _station=s.Clone();
            confirmed();
        }catch(Exception ex){
            Notice=ex.Message;if(!ex.Data.Contains("HmiDefinitiveRejection")){NeedsReadback=true;DraftInvalidated=Editing;}
        }finally{_saving=false;Busy=false;Refresh();}
    }
    [RelayCommand] private async Task ReadbackAsync()
    {
        if(Busy)return;Busy=true;Notify();
        try{await _runtime.SyncAsync();if(!_runtime.Fresh || _runtime.Facts is not {} f || !f.TryGetProperty("station",out var s) || s.ValueKind!=JsonValueKind.Object)throw new InvalidOperationException("Station readback UNKNOWN");NeedsReadback=false;Notice="Readback nhận từ core; không Apply/Activate/Select."+(Editing && DraftInvalidated?" Draft đã khóa cần Cancel → discard/reopen.":"");}
        catch(Exception ex){NeedsReadback=true;Notice=ex.Message;}
        finally{Busy=false;Refresh();}
    }
    [RelayCommand(CanExecute=nameof(CanReselect))] private void Reselect(){Notice="Navigator: chọn chương trình rồi Select để ghim applied station. Không tự chạy.";NavigationRequested?.Invoke("UI03-NAVIGATOR-R05");}
    [RelayCommand] private void Navigate(string id){if(!Busy)NavigationRequested?.Invoke(id);}
    [RelayCommand] private void Menu(){if(!Busy)NavigationRequested?.Invoke("menu");}
    [RelayCommand] private void ReleaseIntent()=>GroupChanged?.Invoke();
    public void Refresh()
    {
        _refreshing=true;
        try{
            if(!NeedsReadback && !(Busy && _saving) && _runtime.Fresh && _runtime.Facts is {} facts && facts.TryGetProperty("station",out var station) && station.ValueKind==JsonValueKind.Object){
                _station=station.Clone();var id=SelectedUnit?.Id;
                var rows=station.GetProperty("units").EnumerateArray().Select(u=>new StationUnit(u.GetProperty("id").GetString()!,u.GetProperty("name").GetString()!,u.GetProperty("type").GetString()!,u.GetProperty("registry_active").GetBoolean(),u.GetProperty("config_supported").GetBoolean(),u.GetProperty("axes").EnumerateArray().Select(a=>new StationAxis(a.GetProperty("slot").GetInt32(),a.GetProperty("name").GetString()!,a.GetProperty("type").GetString()!,a.GetProperty("unit").GetString()!,a.GetProperty("min").GetDouble(),a.GetProperty("max").GetDouble())).ToArray())).ToArray();
                var fingerprint=station.GetProperty("units").GetRawText();
                if(fingerprint!=_unitFingerprint){_unitFingerprint=fingerprint;Units.Clear();foreach(var u in rows)Units.Add(u);SelectedUnit=Units.FirstOrDefault(u=>u.Id==id)??Units.FirstOrDefault(u=>u.Id=="positioner_d500")??Units.FirstOrDefault();}
                if(!Editing){_included.Clear();foreach(var v in station.GetProperty("saved").GetProperty("included").EnumerateArray())_included.Add(v.GetString()!);Policy=station.GetProperty("saved").GetProperty("policy").GetString()!;BoundUnit=station.GetProperty("saved").GetProperty("unit_id").GetString()!;}
                var groups=new[]{"Robot","External axes"}.Concat(station.GetProperty("applied").GetProperty("included").EnumerateArray().Select(i=>i.GetString()!)).Concat(SelectedGroup is "Robot" or "External axes"?[]:new[]{SelectedGroup}).Distinct().ToArray();
                if(!groups.SequenceEqual(Groups)){var selectedGroup=SelectedGroup;Groups.Clear();foreach(var g in groups)Groups.Add(g);SelectedGroup=selectedGroup;}
            }
            if(Editing && !DraftInvalidated && (_draftContext!=_runtime.CaptureContext || !ContextReady || !_saving && _draftRevision!=SavedRevision))
            {DraftInvalidated=true;Notice="Station context/revision lost · draft giữ lại nhưng bị khóa; Cancel để kết thúc.";}
        }finally{_refreshing=false;Notify();}
    }
    private void Notify()
    {
        RefreshPresentation();
        OnPropertyChanged(string.Empty);ToggleIncludeCommand.NotifyCanExecuteChanged();EditPolicyCommand.NotifyCanExecuteChanged();
        NextCommand.NotifyCanExecuteChanged();BackCommand.NotifyCanExecuteChanged();SaveCommand.NotifyCanExecuteChanged();ApplyCommand.NotifyCanExecuteChanged();ReselectCommand.NotifyCanExecuteChanged();
    }
    public void Dispose()=>_runtime.Changed-=Refresh;
}
