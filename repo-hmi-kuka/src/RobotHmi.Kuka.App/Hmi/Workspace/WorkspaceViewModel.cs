using System.Collections.Immutable;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Workspace;

/// <summary>CONFIG_SIM page owner. Opening and navigation observe the shared session without commands.</summary>
public sealed partial class WorkspaceViewModel : ObservableObject,IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly HmiSimRuntimeClient _runtime;
    private readonly HmiTransactionCoordinator _coordinator;
    private readonly Dictionary<(WorkspaceVariant,int),WorkspaceRegionEditor> _editors=[];
    private WorkspaceSnapshot? _observed,_draftBaseline;
    private WorkspaceSignals? _draftSignals;
    private WorkspaceRegionEditor? _editor;
    private IReadOnlyList<ReteachExternalAxisEditor> _reteachExternalAxes=[];
    private WorkspaceVariant _variant;
    private int _region=1;
    private string? _draftDomain,_draftContext;
    private long _draftGeneration;
    private bool _disposed,_editing,_readbackReady,_refreshing,_policyEnabled,_reading;
    private string _radius="1",_angle="0",_signalType="CARTESIAN";
    private WorkspaceSignalIdentity _identity=WorkspaceSignalIdentity.Unassigned;

    public WorkspaceViewModel(HmiSessionContext session,HmiTransactionCoordinator? coordinator=null,Func<long>? clock=null)
    {
        _session=session;_runtime=session.Runtime;_coordinator=coordinator??new(clock);
        EditCommand=new(BeginEdit,()=>CanEdit);ValidateCommand=new(Validate,()=>CanValidate);
        SaveGeometryCommand=new(SaveGeometryAsync,()=>CanSaveGeometry);SaveSignalsCommand=new(SaveSignalsAsync,()=>CanSaveSignals);SavePolicyCommand=new(SavePolicyAsync,()=>CanSavePolicy);
        CancelCommand=new(Cancel,()=>CanCancel);ReadbackCommand=new(ReadbackAsync,()=>CanReadback);
        BackCommand=new(()=>RequestLeave());KeepCommand=new(Keep);DiscardCommand=new(Discard,()=>CanDiscard);
        _session.Changed+=Refresh;_runtime.Changed+=Refresh;_session.State.Changed+=Refresh;Refresh();
    }
    public IReadOnlyList<WorkspaceVariant> Variants {get;}=Enum.GetValues<WorkspaceVariant>();
    public IReadOnlyList<int> Regions {get;}=Enumerable.Range(1,8).ToArray();
    public WorkspaceVariant SelectedVariant
    {
        get=>_variant;set
        {
            if(_disposed || !Enum.IsDefined(value)||_variant==value)return;
            if(IsEditing && Domain(value)!=_draftDomain){Notice="Save or Cancel the current domain draft before switching domains";Notify();return;}
            _variant=value;LoadEditor();Notify();
        }
    }
    public int SelectedRegion {get=>_region;set {if(_disposed||value is <1 or >8||value==_region)return;_region=value;LoadEditor();Notify();}}
    public WorkspaceSnapshot? Confirmed {get;private set;}
    public WorkspaceSnapshot? Observed=>_observed;
    public WorkspaceGeometry? DraftGeometry=>_draftDomain=="geometry"?BuildGeometry():null;
    public WorkspaceSignals? DraftSignals=>_draftSignals;
    public IReadOnlyList<ReteachExternalAxisEditor> ReteachExternalAxes=>_reteachExternalAxes;
    public ReteachPolicy DraftPolicy=>new(PolicyEnabled,WorkspaceRegionEditor.Number(RadiusMm),WorkspaceRegionEditor.Number(AngleDeg),
        _reteachExternalAxes.Where(a=>a.Supported).Select(a=>a.ToLimit()).ToImmutableArray());
    public WorkspaceEditState State {get;private set;}=WorkspaceEditState.Draft;
    public bool IsEditing=>_editing;
    public bool IsPending=>Pending;
    public bool BlocksStart=>IsEditing||Pending||NeedsReadback;
    public bool CanEditFields=>EditableDomain(_draftDomain);
    public bool NeedsReadback {get;private set;}
    public bool LeavePrompt {get;private set;}
    public bool PresentationHidden {get;private set;}
    public string Notice {get;private set;}="CONFIG_SIM configuration; runtime monitoring and safety rating are unavailable";
    public IReadOnlyList<WorkspaceValidationError> ValidationErrors {get;private set;}=[];
    public string ValidationSummary=>ValidationErrors.Count==0?State==WorkspaceEditState.Validated?"Validated local draft":"No validated draft":string.Join("\n",ValidationErrors.Select(e=>e.Field+": "+e.Message));
    public string SourceSummary=>$"{_session.Quality} / {(_runtime.Fresh?"VALID":"UNKNOWN")} · {_session.State.SourceSession??"—"} · generation {_session.State.Generation}";
    public string ContextSummary=>_runtime.CaptureContext??"Context UNKNOWN";
    public string RevisionsSummary=>Confirmed is {} s?$"Catalog {s.CatalogRevision}\nGeometry {s.GeometryRevision}\nSignals {s.SignalsRevision}\nReteach {s.ReteachRevision}":"No confirmed workspace";
    public string ConfirmedSummary=>Confirmed is {} s?$"{s.Geometry.Cartesian.Length} Cartesian · {s.Geometry.AxisSpecific.Length} axis-specific · {s.Signals.Bindings.Length} signal bindings · stored reteach {(s.Reteach.Enabled?"enabled":"disabled")}":"No confirmed workspace";
    public WorkspaceRegion? ConfirmedRegion=>(SelectedVariant==WorkspaceVariant.Cartesian?Confirmed?.Geometry.Cartesian:SelectedVariant==WorkspaceVariant.AxisSpecific?Confirmed?.Geometry.AxisSpecific:null)?.FirstOrDefault(r=>r.Id==SelectedRegion);
    public WorkspaceSignal? ConfirmedSignal=>Confirmed?.Signals.Bindings.FirstOrDefault(b=>b.WorkspaceType==SignalWorkspaceType&&b.WorkspaceId==SelectedRegion);
    public ReteachPolicy? ConfirmedPolicy=>Confirmed?.Reteach;
    public string ConfirmedValueSummary
    {
        get
        {
            if(Confirmed==null)return "No confirmed values";
            if(SelectedVariant==WorkspaceVariant.Reteach)
            {
                var extText=Confirmed.Reteach.NormalizedExternalAxes.IsEmpty?"":"; "+string.Join(", ",Confirmed.Reteach.NormalizedExternalAxes.Select(a=>$"{a.Name} {WorkspaceRegionEditor.Format(a.Limit)} {a.Unit}"));
                return $"Stored policy: enabled={Confirmed.Reteach.Enabled}; sphere {WorkspaceRegionEditor.Format(Confirmed.Reteach.XyzRadiusMm)} mm; ABC {WorkspaceRegionEditor.Format(Confirmed.Reteach.AbcLimitDeg)} deg{extText}";
            }
            if(SelectedVariant==WorkspaceVariant.Signals)return ConfirmedSignal is {} signal?$"{signal.WorkspaceType} [{signal.WorkspaceId}] · {signal.Identity.Caption}":"No confirmed binding for this region";
            if(ConfirmedRegion is not {} r)return "No confirmed record for this region";
            if(SelectedVariant==WorkspaceVariant.AxisSpecific)return $"[{r.Id}] {r.Name} · {r.Mode}\n"+string.Join("\n",r.Axes.Select(a=>$"{a.Name} · {a.Type} · {WorkspaceRegionEditor.Format(a.Min)} .. {WorkspaceRegionEditor.Format(a.Max)} {a.Unit}{(a.Excluded?" · excluded":"")}"));
            return $"[{r.Id}] {r.Name} · {r.Mode} · {r.Frame}\nXYZ mm / ABC deg: {string.Join(", ",r.Pose.Select(WorkspaceRegionEditor.Format))}\nX {r.X.Min} .. {r.X.Max} mm · Y {r.Y.Min} .. {r.Y.Max} mm · Z {r.Z.Min} .. {r.Z.Max} mm";
        }
    }
    public string ExternalScopeCaption=>_reteachExternalAxes.Any(a=>a.Supported)?"External axes: E1/E2":"External axis: unsupported";
    public string ExternalReteachReason=>_reteachExternalAxes.Any(a=>a.Supported)?"Confirmed Station E1/E2 limits active (rotary deg / linear mm; 0=forbid); stored policy does not enforce TouchUp points":"External reteach is unsupported until Station confirms E1/E2; stored policy does not enforce TouchUp points";
    public IReadOnlyList<string> Modes=>_observed?.Capabilities.Modes??[];
    public IReadOnlyList<WorkspaceAxisEditor> Axes=>_editor?.Axes??[];
    public IReadOnlyList<WorkspaceSignalIdentity> SignalChoices=>_observed is {} s?new[]{WorkspaceSignalIdentity.Unassigned}.Concat(s.Capabilities.Signals).ToArray():[WorkspaceSignalIdentity.Unassigned];
    public string SignalAssignmentReason=>SignalChoices.Count==1?"No confirmed CONFIG_SIM output mapping; use explicit UNASSIGNED":"Only confirmed CONFIG_SIM output identities are supported";
    public string SignalWorkspaceType {get=>_signalType;set {if(value is not ("CARTESIAN" or "AXIS_SPECIFIC")||!EditableDomain("signals"))return;_signalType=value;LoadSignal();Notify();}}
    public WorkspaceSignalIdentity SignalIdentity {get=>_identity;set {if(!EditableDomain("signals")||!SignalChoices.Contains(value))return;_identity=value;StoreSignal();Edited();}}
    public bool PolicyEnabled {get=>_policyEnabled;set {if(!EditableDomain("reteach"))return;_policyEnabled=value;Edited();}}
    public string RadiusMm {get=>_radius;set {if(!EditableDomain("reteach"))return;_radius=value;Edited();}}
    public string AngleDeg {get=>_angle;set {if(!EditableDomain("reteach"))return;_angle=value;Edited();}}
    public string Name {get=>Field(nameof(Name));set=>Field(nameof(Name),value);}
    public string Mode {get=>Field(nameof(Mode));set=>Field(nameof(Mode),value);}
    public string X {get=>Field(nameof(X));set=>Field(nameof(X),value);} public string Y {get=>Field(nameof(Y));set=>Field(nameof(Y),value);} public string Z {get=>Field(nameof(Z));set=>Field(nameof(Z),value);}
    public string A {get=>Field(nameof(A));set=>Field(nameof(A),value);} public string B {get=>Field(nameof(B));set=>Field(nameof(B),value);} public string C {get=>Field(nameof(C));set=>Field(nameof(C),value);}
    public string XMin {get=>Field(nameof(XMin));set=>Field(nameof(XMin),value);} public string XMax {get=>Field(nameof(XMax));set=>Field(nameof(XMax),value);}
    public string YMin {get=>Field(nameof(YMin));set=>Field(nameof(YMin),value);} public string YMax {get=>Field(nameof(YMax));set=>Field(nameof(YMax),value);}
    public string ZMin {get=>Field(nameof(ZMin));set=>Field(nameof(ZMin),value);} public string ZMax {get=>Field(nameof(ZMax));set=>Field(nameof(ZMax),value);}
    public string Frame=>"WORLD";
    public bool CanEdit=>!_disposed&&!IsEditing&&!NeedsReadback&&!Pending&&GuardReason()=="";
    public bool CanValidate=>EditableDomain(_draftDomain);
    public bool CanSaveGeometry=>CanSave("geometry");public bool CanSaveSignals=>CanSave("signals");public bool CanSavePolicy=>CanSave("reteach");
    public bool CanCancel=>!_disposed&&IsEditing&&!Pending&&!NeedsReadback;
    public bool CanDiscard=>CanCancel||!_disposed&&IsEditing&&NeedsReadback&&_readbackReady&&!Pending;
    public bool CanReadback=>!_disposed&&_session.State.IsConnected&&!_reading&&State!=WorkspaceEditState.Requested;
    public string DisabledReason=>NeedsReadback?"Outcome/context UNKNOWN: explicit Readback, then Discard and revalidate required":Pending?"Request pending; wait for correlated ACK and newer readback":GuardReason();
    public RelayCommand EditCommand {get;} public RelayCommand ValidateCommand {get;}
    public AsyncRelayCommand SaveGeometryCommand {get;} public AsyncRelayCommand SaveSignalsCommand {get;} public AsyncRelayCommand SavePolicyCommand {get;}
    public RelayCommand CancelCommand {get;} public AsyncRelayCommand ReadbackCommand {get;}
    public RelayCommand BackCommand {get;} public RelayCommand KeepCommand {get;} public RelayCommand DiscardCommand {get;}
    public event Action? LeaveRequested;
    public void OpenPage(){if(_disposed)return;PresentationHidden=false;Refresh();}
    public void BeginEdit()
    {
        if(!CanEdit){Notice=DisabledReason;Notify();return;}
        _draftBaseline=Confirmed!;_draftContext=_runtime.CaptureContext;_draftGeneration=_session.State.Generation;_draftDomain=Domain(SelectedVariant);_editing=true;
        _editors.Clear();_draftSignals=Confirmed!.Signals;_policyEnabled=Confirmed.Reteach.Enabled;_radius=WorkspaceRegionEditor.Format(Confirmed.Reteach.XyzRadiusMm);_angle=WorkspaceRegionEditor.Format(Confirmed.Reteach.AbcLimitDeg);
        RebuildReteachExternalAxes(Confirmed!);
        State=WorkspaceEditState.Draft;ValidationErrors=[];LoadEditor();if(_editor!=null)_editor.Active=true;
        if(_draftDomain=="signals")StoreSignal(); // Explicit selected-region UNASSIGNED works even when it is the only ComboBox choice.
        Notice="Local unsent draft";Notify();
    }
    public void Validate()
    {
        if(!CanValidate){Notice=DisabledReason;Notify();return;}
        ValidationErrors=_draftDomain switch {"geometry"=>WorkspaceValidation.Geometry(BuildGeometry(),_draftBaseline!.Capabilities),"signals"=>WorkspaceValidation.Signals(_draftSignals!,_draftBaseline!.Capabilities),_=>WorkspaceValidation.Policy(DraftPolicy,_draftBaseline!.Capabilities)};
        State=ValidationErrors.Count==0?WorkspaceEditState.Validated:WorkspaceEditState.Draft;Notify();
    }
    public void Cancel(){if(!CanCancel)return;ClearDraft();Notice="Unsent edits discarded";Notify();}
    public bool RequestLeave()
    {
        if(_disposed)return true;
        if(Pending||NeedsReadback){PresentationHidden=true;Notice="Presentation hidden; correlation and unknown outcome retained";LeaveRequested?.Invoke();Notify();return true;}
        if(IsEditing){LeavePrompt=true;Notify();return false;}
        LeaveRequested?.Invoke();return true;
    }
    public void Keep(){if(_disposed)return;LeavePrompt=false;Notify();}
    public void Discard()
    {
        if(!CanDiscard)return;var leave=LeavePrompt;ClearDraft();NeedsReadback=false;_readbackReady=false;LeavePrompt=false;Notice="Draft discarded; start a new draft and validate before saving";Notify();if(leave)LeaveRequested?.Invoke();
    }
    private void ClearDraft(){_editing=false;_draftDomain=null;_draftBaseline=null;_draftSignals=null;_draftContext=null;_editors.Clear();_editor=null;_transaction=null;State=WorkspaceEditState.Draft;ValidationErrors=[];LoadEditor();}
    private static string Domain(WorkspaceVariant variant)=>variant switch {WorkspaceVariant.Cartesian or WorkspaceVariant.AxisSpecific=>"geometry",WorkspaceVariant.Signals=>"signals",_=>"reteach"};
    private bool Pending=>State is WorkspaceEditState.Requested or WorkspaceEditState.Accepted;
    private bool EditableDomain(string? domain)=>!_disposed&&IsEditing&&domain!=null&&domain==_draftDomain&&!NeedsReadback&&!Pending&&GuardReason()==""&&_draftContext==_runtime.CaptureContext;
    private bool CanSave(string domain)=>EditableDomain(domain)&&State==WorkspaceEditState.Validated;
    private string GuardReason()
    {
        if(!_runtime.Fresh||_runtime.Facts is not {} f)return "Fresh global source/context required; explicit SYNC";
        if(_observed is not {Quality:WorkspaceQuality.Valid,Error:""})return "Workspace UNKNOWN: "+(_observed?.Error??"missing or malformed snapshot");
        if(f.GetProperty("role").GetString()!="Expert")return "Expert role required; Operator is read-only";
        if(f.GetProperty("sim_mode").GetString()!="T1")return "T1 mode required";
        if(f.GetProperty("execution_state").GetString() is not ("IDLE" or "STOPPED" or "COMPLETED" or "ERROR"))return "Stopped execution required";
        if(f.GetProperty("loaded").ValueKind!=System.Text.Json.JsonValueKind.Null)return "Deselect the loaded program before editing Workspace";
        if(f.GetProperty("worker_active").GetBoolean()||f.GetProperty("jog_moving").GetBoolean())return "Release Jog and wait for worker to stop";
        if(!f.TryGetProperty("virtual_enable",out var enable)||enable.ValueKind!=System.Text.Json.JsonValueKind.False)return "Release virtual Enable";
        if(!f.TryGetProperty("start_held",out var held)||held.ValueKind!=System.Text.Json.JsonValueKind.False)return "Start released state must be explicitly confirmed (start_held=false)";
        return "";
    }
    private string Field(string name)=>_editor?.Fields.GetValueOrDefault(name)??"";
    private void Field(string name,string value){if(!EditableDomain("geometry")||_editor==null)return;_editor.Fields[name]=value;_editor.Active=true;Edited();}
    private void Edited(){if(_disposed)return;State=WorkspaceEditState.Draft;ValidationErrors=[];Notify();}
    private WorkspaceGeometry BuildGeometry()
    {
        var baseline=_draftBaseline!.Geometry;
        ImmutableArray<WorkspaceRegion> Merge(ImmutableArray<WorkspaceRegion> list,WorkspaceVariant variant)=>list.Where(r=>!_editors.ContainsKey((variant,r.Id))).Concat(_editors.Values.Where(e=>e.Variant==variant&&e.Active).Select(e=>e.ToRegion())).OrderBy(r=>r.Id).ToImmutableArray();
        return new(Merge(baseline.Cartesian,WorkspaceVariant.Cartesian),Merge(baseline.AxisSpecific,WorkspaceVariant.AxisSpecific));
    }
    private void LoadEditor()
    {
        _editor=null;var snapshot=IsEditing?_draftBaseline:Confirmed;
        if(snapshot==null)return;
        if(SelectedVariant is WorkspaceVariant.Cartesian or WorkspaceVariant.AxisSpecific)
        {
            if(IsEditing&&_editors.TryGetValue((SelectedVariant,SelectedRegion),out _editor))return;
            var list=SelectedVariant==WorkspaceVariant.Cartesian?snapshot.Geometry.Cartesian:snapshot.Geometry.AxisSpecific;
            var record=list.FirstOrDefault(r=>r.Id==SelectedRegion);
            _editor=new(record??(SelectedVariant==WorkspaceVariant.Cartesian?WorkspaceRegion.Cartesian(SelectedRegion):WorkspaceRegion.AxisSpecific(SelectedRegion)),snapshot.Capabilities,record!=null,Edited,()=>EditableDomain("geometry"));
            if(IsEditing)_editors[(SelectedVariant,SelectedRegion)]=_editor;
        }
        else if(SelectedVariant==WorkspaceVariant.Signals)LoadSignal();
        if(!IsEditing){_policyEnabled=snapshot.Reteach.Enabled;_radius=WorkspaceRegionEditor.Format(snapshot.Reteach.XyzRadiusMm);_angle=WorkspaceRegionEditor.Format(snapshot.Reteach.AbcLimitDeg);RebuildReteachExternalAxes(snapshot);}
    }
    private void RebuildReteachExternalAxes(WorkspaceSnapshot snapshot)
    {
        _reteachExternalAxes=new[]{(Name:"E1",Slot:6),(Name:"E2",Slot:7)}.Select(spec=>
            new ReteachExternalAxisEditor(spec.Name,spec.Slot,
                snapshot.Capabilities.Axes.FirstOrDefault(a=>a.Slot==spec.Slot),
                snapshot.Reteach.NormalizedExternalAxes.FirstOrDefault(a=>a.Slot==spec.Slot),
                Edited,()=>EditableDomain("reteach"))).ToArray();
    }
    private void LoadSignal()=>_identity=(_draftSignals??Confirmed?.Signals)?.Bindings.FirstOrDefault(b=>b.WorkspaceType==_signalType&&b.WorkspaceId==SelectedRegion)?.Identity??WorkspaceSignalIdentity.Unassigned;
    private void StoreSignal()=>_draftSignals=new(_draftSignals!.Bindings.Where(b=>b.WorkspaceType!=_signalType||b.WorkspaceId!=SelectedRegion).Append(new(_signalType,SelectedRegion,_identity)).OrderBy(b=>b.WorkspaceType).ThenBy(b=>b.WorkspaceId).ToImmutableArray());
    private void Notify()
    {
        OnPropertyChanged(string.Empty);EditCommand.NotifyCanExecuteChanged();ValidateCommand.NotifyCanExecuteChanged();SaveGeometryCommand.NotifyCanExecuteChanged();SaveSignalsCommand.NotifyCanExecuteChanged();SavePolicyCommand.NotifyCanExecuteChanged();CancelCommand.NotifyCanExecuteChanged();ReadbackCommand.NotifyCanExecuteChanged();DiscardCommand.NotifyCanExecuteChanged();
        foreach(var axis in Axes)axis.Refresh();
        foreach(var ext in _reteachExternalAxes)ext.Refresh();
    }
    public void Dispose(){if(_disposed)return;_disposed=true;_session.Changed-=Refresh;_runtime.Changed-=Refresh;_session.State.Changed-=Refresh;}
}
