using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.Common.Services;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;
using System.Collections.ObjectModel;
using System.Diagnostics;
using System.Globalization;

namespace RobotController.UI.Hmi.Diagnostics;

public sealed class MonitorWorkspaceViewModel : ObservableObject,IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly IIpcClientService _ipc;
    private readonly Func<long> _clock;
    private bool _disposed,_busy,_diagnostics,_needsReadback;
    private System.Text.Json.JsonElement? _cycleTiming;
    private string _tab="Inputs",_module="IPC",_dialog="",_notice="Explicit Refresh required; physical verification UNKNOWN",_goTo="";
    private string? _draftContext;
    private int _selected=6;
    private bool? _target;
    private HmiIoWriteRequest? _waiting;
    private long _waitDeadline,_waitGeneration;
    private string? _waitContext;
    private double? _rtt;
    private long _rttGeneration;
    private int _sent,_received,_errors;
    public MonitorWorkspaceViewModel(HmiSessionContext session):this(session,session.Ipc){}
    public MonitorWorkspaceViewModel(HmiSessionContext session,IIpcClientService ipc,Func<long>? clock=null)
    {
        _session=session;_ipc=ipc;_clock=clock??(()=> (long)Stopwatch.GetElapsedTime(0).TotalMilliseconds);Io=new(session.State);
        RefreshCommand=new AsyncRelayCommand(ReadAsync,()=>!_disposed && _session.State.IsConnected && !Busy);
        SendOutputCommand=new AsyncRelayCommand(SendAsync,()=>DialogMode=="output" && Target.HasValue && CanWrite && _draftContext==Context);
        BeginOutputCommand=new RelayCommand(()=>{if(!CanWrite)return;_dialog="output";_draftContext=Context;Target=null;Refresh();},()=>CanWrite && !DialogOpen);
        GoToCommand=new RelayCommand(()=>{if(Busy || Tab=="Analog")return;_dialog="goto";GoToText=SelectedIndex.ToString(CultureInfo.InvariantCulture);Refresh();},()=>!Busy && Tab!="Analog");
        ConfirmGoToCommand=new RelayCommand(()=>
        {
            if(Busy || DialogMode!="goto")return;
            if(!int.TryParse(GoToText,NumberStyles.None,CultureInfo.InvariantCulture,out var index) || index is <0 or >15)
            {Notice="Go to requires a whole digital index0..15";return;}
            SelectedIndex=index;Notice=$"Selected digital index{index}; source values unchanged";CloseDraft();Refresh();
        },()=>!Busy && DialogMode=="goto");
        CancelDialogCommand=new RelayCommand(()=>{if(Busy)return;CloseDraft();Refresh();},()=>!Busy && DialogOpen);
        TabCommand=new RelayCommand<string>(t=>{if(!Busy && t is "Inputs" or "Outputs" or "Analog"){CloseDraft();Tab=t;}});
        TargetCommand=new RelayCommand<string>(t=>{if(!Busy && DialogMode=="output")Target=t switch {"TRUE"=>true,"FALSE"=>false,_=>null};});
        NavigateCommand=new RelayCommand<string>(id=>{if(Busy || id==null)return;CloseDraft();NavigationRequested?.Invoke(id);Refresh();},id=>!Busy && id is "menu" or "close" or "UI08-IO-R11" or "UI08-DIAGNOSTICS-R11" or "UI08-MESSAGES-R11" or "UI08-LOG-R11" or "UI09-HELP-INFO-R01" or "UI08-CALLER-STACK-R11");
        _session.Changed+=Refresh;_session.Runtime.Changed+=Refresh;Refresh();
    }
    public IoSnapshotAdapter Io {get;}
    public event Action<string>? NavigationRequested;
    public string Tab {get=>_tab;set {if(Busy || value is not ("Inputs" or "Outputs" or "Analog") || _tab==value)return;_tab=value;CloseDraft();Refresh();}}
    public string Module {get=>_module;set {if(value is not ("IPC" or "Firmware" or "Cycle timing"))return;_module=value;Refresh();}}
    public IReadOnlyList<string> Modules {get;}=["IPC","Firmware","Cycle timing"];
    public int SelectedIndex {get=>_selected;set {if(value is <0 or >15 || Busy)return;_selected=value;OnPropertyChanged();OnPropertyChanged(nameof(SelectedRow));Refresh();}}
    public IoRow? SelectedRow {get=>Rows.FirstOrDefault(r=>r.Index==SelectedIndex);set {if(value!=null && value.Index!=SelectedIndex)SelectedIndex=value.Index;}}
    public bool? Target {get=>_target;set {if(Busy)return;SetProperty(ref _target,value);OnPropertyChanged(nameof(TargetText));SendOutputCommand?.NotifyCanExecuteChanged();}}
    public bool DialogOpen=>_dialog.Length>0;
    public string DialogMode=>_dialog;
    public bool OutputDialog=>_dialog=="output";
    public bool GoToDialog=>_dialog=="goto";
    public string DialogTitle=>OutputDialog?"Set output · explicit target":"Go to";
    public string TargetText=>Target is {} v?"Requested target: "+(v?"TRUE":"FALSE"):"Choose TRUE or FALSE explicitly";
    public bool Busy=>_busy;
    public bool WaitingReadback=>_waiting!=null;
    public bool NeedsReadback=>_needsReadback;
    public string Notice {get=>_notice;private set=>SetProperty(ref _notice,value);}
    public string GoToText {get=>_goTo;set=>SetProperty(ref _goTo,value);}
    public bool ShowIo=>!_diagnostics;
    public bool ShowDiagnostics=>_diagnostics;
    public bool Digital=>Tab!="Analog";
    public bool Analog=>!Digital;
    public string Title=>ShowIo?"Inputs / outputs":"Diagnostic monitor";
    public string Breadcrumb=>ShowIo?"Display  ▸  Inputs/outputs  ▸  Digital I/O":"Diagnosis  ▸  Diagnostic monitor";
    public string SourceText=>$"IPC {(_session.State.IsConnected?"CONNECTED":"DISCONNECTED")} · I/O {Io.Quality.ToString().ToUpperInvariant()} · physical UNKNOWN";
    public string SourceDetails=>Io.Cached is {} s?$"{s.Driver} · seq{s.Sequence} · {s.MapRevision} · {s.Metadata?.SourceSession}":"Source / sequence / map UNKNOWN · explicit Refresh required";
    private string? Context=>_session.Runtime.Fresh && _session.Runtime.Facts is {} f
        ? string.Join("|",_session.Runtime.CaptureContext,f.GetProperty("role"),f.GetProperty("sim_mode"),f.GetProperty("execution_state"),
            f.GetProperty("worker_active"),f.GetProperty("jog_moving"),f.GetProperty("virtual_enable"),f.GetProperty("loaded")) : null;
    private bool PolicyReady=>_session.Runtime.Fresh && _session.Runtime.Facts is {} f && f.GetProperty("role").GetString()=="Expert" &&
        f.GetProperty("sim_mode").GetString()=="T1" && f.GetProperty("execution_state").GetString()=="IDLE" &&
        f.GetProperty("loaded").ValueKind==System.Text.Json.JsonValueKind.Null && !f.GetProperty("worker_active").GetBoolean() &&
        !f.GetProperty("jog_moving").GetBoolean() && !f.GetProperty("virtual_enable").GetBoolean();
    public bool CanWrite=>!Busy && !WaitingReadback && !NeedsReadback && Tab=="Outputs" && SelectedIndex==13 &&
        Io.Quality==HmiSourceQuality.Valid && Io.Cached is {WritePermitted:true,ProgramState:"IDLE",ProcessState:"IDLE"} && PolicyReady;
    public IReadOnlyList<DiagnosticMetric> Metrics=>DiagnosticsSourceAdapter.Read(_session,Io,Module,_rtt,
        _rttGeneration==_session.State.Generation,_sent,_received,_errors,_cycleTiming);
    public ObservableCollection<IoRow> Rows {get;}=[];
    public sealed record IoRow(int Index,string Lamp,string State,string Name,string Color);
    public string SelectionDetails
    {
        get
        {
            if(ShowDiagnostics)return $"Module: {Module} · read only\nVersion / compatibility: UNKNOWN · physical verification UNKNOWN\nExplicit Refresh only; IPC RTT does not establish Linux cycle timing.";
            if(Analog)return "Analog UNSUPPORTED · channel/range/unit unknown; no voltage or Name control";
            var s=Io.Cached;var rows=Tab=="Outputs"?s?.OutputChannels:s?.InputChannels;var row=rows?[SelectedIndex];
            var bit=Io.Bit(Tab=="Outputs",SelectedIndex);var cached=s==null?(bool?)null:((((Tab=="Outputs"?s.Outputs:s.Inputs)!.Value)&(1<<SelectedIndex))!=0);
            return $"{(Tab=="Outputs"?"DO":"DI")}[{SelectedIndex}] · {row?.Name??"name UNKNOWN"} · owner {row?.Owner??"UNKNOWN"}\n"+
                $"Readback: {(bit.HasValue?(bit.Value?"TRUE":"FALSE"):"UNKNOWN")}"+(bit==null && cached!=null?$" (cached {(cached.Value?"TRUE":"FALSE")})":"")+
                $" · request: {(Busy?"PENDING":WaitingReadback?"ACCEPTED / waiting readback":"—")} · physical UNKNOWN\n"+
                "Inputs/SYS/process/14/15 read-only; only Spare13 SIM under fresh Expert/T1 idle guards.";
        }
    }
    public IAsyncRelayCommand RefreshCommand {get;}
    public IAsyncRelayCommand SendOutputCommand {get;}
    public IRelayCommand CancelDialogCommand {get;}
    public IRelayCommand BeginOutputCommand {get;}
    public IRelayCommand GoToCommand {get;}
    public IRelayCommand ConfirmGoToCommand {get;}
    public IRelayCommand<string> TabCommand {get;}
    public IRelayCommand<string> TargetCommand {get;}
    public IRelayCommand<string> NavigateCommand {get;}

    private void CloseDraft(){_dialog="";_target=null;_draftContext=null;}
    public void OpenPage(bool diagnostics){if(Busy)return;CloseDraft();_diagnostics=diagnostics;Refresh();}
    public void LeavePage(){if(Busy)return;CloseDraft();Refresh();}
    private void Unknown(string message)
    {_waiting=null;_needsReadback=true;_session.State.Invalidate("io");Notice=message+" · outcome UNKNOWN; explicit Refresh required; no replay";}
    private async Task ReadAsync()
    {
        if(Busy || !_session.State.IsConnected || _disposed)return;
        _busy=true;var generation=_session.State.Generation;var source=_session.State.SourceSession;var started=_clock();_sent++;Refresh();
        try
        {
            var snapshot=await _ipc.GetIoStateAsync();
            if(_disposed)return;
            if(generation!=_session.State.Generation || source!=_session.State.SourceSession){Unknown("Read context changed");return;}
            if(snapshot==null || !Io.Accept(snapshot)){_errors++;Unknown("Readback rejected/missing source");return;}
            _received++;_rtt=Math.Max(0,_clock()-started);_rttGeneration=generation;_needsReadback=false;
            // B02: Query CYCLE_TIMING_READ when inspecting Diagnostics Cycle timing
            if(_diagnostics && _module=="Cycle timing")
            {
                try
                {
                    if(!_session.Runtime.Fresh && _session.State.IsConnected)
                    {
                        var st=await _ipc.GetStatusAsync();
                        if(st?.HmiMeta!=null)_session.State.Accept("status",st.HmiMeta,System.Text.Json.JsonSerializer.SerializeToElement(st),true);
                        await _session.Runtime.SyncAsync();
                    }
                    if(_session.Runtime.Fresh && _session.Runtime.Facts!=null)
                        _cycleTiming=await _session.Runtime.SendAsync("CYCLE_TIMING_READ",syncAfter:false);
                }
                catch{/* gracefully ignore unmocked/unavailable */}
            }
            if(_waiting is {} wait && snapshot.Sequence>wait.ExpectedSequence && snapshot.Metadata?.SourceSession==wait.SourceSession &&
                snapshot.Metadata.ContextRevision==wait.ContextRevision && snapshot.MapRevision==wait.MapRevision)
            {
                _waiting=null;Notice=Io.Bit(true,13)==wait.Value?"SIM readback matches request · physical UNKNOWN":"SIM readback mismatch · physical UNKNOWN";
            }
            else Notice="Fresh SIM I/O snapshot · physical verification UNKNOWN";
        }
        catch(Exception ex){if(!_disposed){_errors++;Unknown(ex.Message);}}
        finally {if(!_disposed){_busy=false;Refresh();}}
    }
    private async Task SendAsync()
    {
        if(!CanWrite || Target is not {} target || DialogMode!="output" || _draftContext!=Context || Io.Cached is not {} sample)return;
        var request=new HmiIoWriteRequest("DO",13,target,sample.Metadata!.SourceSession,sample.Metadata.ContextRevision,sample.MapRevision,sample.Sequence);
        var generation=_session.State.Generation;var context=Context;_busy=true;_sent++;Notice="Output request PENDING; confirmed readback unchanged";Refresh();
        try
        {
            var ack=await _ipc.SetIoOutputAsync(request);
            if(_disposed)return;
            if(generation!=_session.State.Generation || context!=Context || !PolicyReady || Io.Quality!=HmiSourceQuality.Valid)
            {Unknown("Output context changed");return;}
            if(ack?.Metadata?.IsValid!=true || ack.Metadata.SourceSession!=request.SourceSession || ack.Metadata.ContextRevision!=request.ContextRevision)
            {Unknown("Missing/foreign output ACK");return;}
            _received++;
            if(ack.Success==false){Notice="Output rejected: "+ack.Error+" · readback unchanged";return;}
            if(ack.Success!=true || ack.Accepted!=true || ack.Index!=13 || ack.Value!=target || ack.MapRevision!=request.MapRevision || ack.BaseSequence!=request.ExpectedSequence)
            {Unknown("Mismatched output ACK");return;}
            _waiting=request;_waitGeneration=generation;_waitContext=context;_waitDeadline=_clock()+5000;
            Notice="Request accepted; waiting for newer SIM readback · physical UNKNOWN";
        }
        catch(Exception ex){if(!_disposed){_errors++;Unknown(ex.Message);}}
        finally {if(!_disposed){_busy=false;CloseDraft();Refresh();}}
    }
    public void Refresh()
    {
        if(_disposed)return;
        if(_waiting!=null && (_waitGeneration!=_session.State.Generation || _waitContext!=Context || _clock()>=_waitDeadline))Unknown("Waiting readback expired/context changed");
        if(OutputDialog && !Busy && (_draftContext!=Context || Io.Quality!=HmiSourceQuality.Valid))
        {CloseDraft();Notice="Output draft discarded: stale/context changed; explicit Refresh required";}
        var channels=Tab=="Outputs"?Io.Cached?.OutputChannels:Io.Cached?.InputChannels;
        var incoming=Enumerable.Range(0,16).Select(i=>
        {
            var value=Io.Bit(Tab=="Outputs",i);var c=channels?[i];
            return new IoRow(i,value is true?"●":value is false?"○":"?",c?.Owner=="SPARE"?"SIM":c?.Owner??"UNKNOWN",c?.Name??"UNKNOWN",value is true?"#C7251D":"#637079");
        }).ToArray();
        if(!Rows.SequenceEqual(incoming)){Rows.Clear();foreach(var r in incoming)Rows.Add(r);}
        OnPropertyChanged(string.Empty);
        RefreshCommand?.NotifyCanExecuteChanged();SendOutputCommand?.NotifyCanExecuteChanged();BeginOutputCommand?.NotifyCanExecuteChanged();
        CancelDialogCommand?.NotifyCanExecuteChanged();GoToCommand?.NotifyCanExecuteChanged();ConfirmGoToCommand?.NotifyCanExecuteChanged();NavigateCommand?.NotifyCanExecuteChanged();
    }
    public void Disconnect(){_cycleTiming=null;}
    public void Dispose(){if(_disposed)return;_disposed=true;_cycleTiming=null;_session.Changed-=Refresh;_session.Runtime.Changed-=Refresh;}
}
