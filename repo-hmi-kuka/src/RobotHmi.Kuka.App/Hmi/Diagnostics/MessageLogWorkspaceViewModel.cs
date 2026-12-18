using System.Collections.ObjectModel;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Diagnostics;

public sealed class MessageLogWorkspaceViewModel:ObservableObject,IDisposable
{
 private readonly HmiSessionContext _session;
 private bool _busy,_disposed,_log,_expanded=true,_filter,_help,_waiting;
 private string? _selectedAlarm,_selectedEvent,_helpId;
 private AlarmOccurrence? _helpOccurrence;
 private string _notice="Explicit Refresh required; RAM SIM source only";
 private long _generation,_ackBase;
 private string? _context;
 public MessageLogSnapshot? Snapshot{get;private set;}
 public AlarmOccurrenceStore Alarms{get;}=new();
 public EventLogStore Log{get;}=new();
 public LogExportPreview? Preview{get;private set;}
 public ObservableCollection<AlarmOccurrence> ActiveRows{get;}=[];
 public ObservableCollection<MonitorEvent> VisibleEvents{get;}=[];
 public MessageLogWorkspaceViewModel(HmiSessionContext session)
 {
  _session=session;
  RefreshCommand=new AsyncRelayCommand(ReadAsync,()=>!Busy && session.State.IsConnected);
  OkCommand=new AsyncRelayCommand(()=>AckAsync(false),()=>!Busy && !DialogOpen && !WaitingReadback && Fresh && SelectedOccurrence?.Eligible==true);
  AllOkCommand=new AsyncRelayCommand(()=>AckAsync(true),()=>!Busy && !DialogOpen && !WaitingReadback && Fresh && Alarms.Eligible().Count>0);
  ExpandCommand=new RelayCommand(()=>{_expanded=!_expanded;Refresh();},()=>!Busy);
  HelpCommand=new RelayCommand(()=>{if(SelectedOccurrence is not {} a)return;_helpOccurrence=a;_helpId=a.Id;_help=true;Refresh();},()=>SelectedOccurrence!=null && !Busy);
  BackCommand=new RelayCommand(()=>{_help=false;_selectedAlarm=_helpId;Refresh();},()=>!Busy);
  HomeCommand=new RelayCommand(()=>{_help=false;_expanded=true;_selectedAlarm=_helpId;Refresh();},()=>!Busy);
  FilterCommand=new RelayCommand(()=>{if(UserDefined)_filter=!_filter;Refresh();},()=>!Busy && UserDefined);
  CloseFilterCommand=new RelayCommand(()=>{_filter=false;Refresh();});
  ExportCommand=new RelayCommand(()=>{if(Snapshot!=null && !DialogOpen && !Busy)Preview=Log.Export(Snapshot);Refresh();},()=>Snapshot!=null && !Busy && !DialogOpen);
  ClosePreviewCommand=new RelayCommand(()=>{Preview=null;Refresh();});
  NavigateCommand=new RelayCommand<string>(id=>{if(!Busy && !DialogOpen && id!=null)NavigationRequested?.Invoke(id);},_=>!Busy && !DialogOpen);
  FixtureCommand=new AsyncRelayCommand<string>(FixtureAsync,_=>CanFixture);
  session.Changed+=Refresh;session.Runtime.Changed+=Refresh;Refresh();
 }
 public event Action<string>? NavigationRequested;
 public bool Busy=>_busy;
 public bool WaitingReadback=>_waiting;
 public bool DialogOpen=>Preview!=null;
 public bool ShowLog=>_log;
 public bool ShowMessages=>!_log;
 public bool ShowList=>!_log && !_help && _expanded;
 public bool ShowCollapsed=>!_log && !_help && !_expanded;
 public bool ShowHelp=>!_log && _help;
 public bool ShowEvents=>_log && !_filter;
 public bool ShowEmpty=>ShowEvents && VisibleEvents.Count==0;
 public string EmptyText=>Snapshot==null?"No query source · explicit Refresh required":$"No matches in this {(Fresh?"fresh":"cached / stale")} RAM query.\nFilters do not remove source records.";
 public string StripTitle=>_log?"LogViewer":CountText;
 public bool ShowFilter=>_log && _filter && UserDefined;
 public bool ShowPreview=>_log && Preview!=null;
 public bool UserDefined{get=>Log.UserDefined;set{if(Log.UserDefined==value)return;Log.UserDefined=value;if(!value)_filter=false;Refresh();}}
 public int LogModeIndex{get=>UserDefined?1:0;set=>UserDefined=value==1;}
 public bool SystemType{get=>Log.Types.Contains("System");set=>SetFilter(Log.Types,"System",value);}
 public bool ProcessType{get=>Log.Types.Contains("Process");set=>SetFilter(Log.Types,"Process",value);}
 public bool UserType{get=>Log.Types.Contains("User action");set=>SetFilter(Log.Types,"User action",value);}
 public bool InfoClass{get=>Log.Classes.Contains("Info");set=>SetFilter(Log.Classes,"Info",value);}
 public bool WarningClass{get=>Log.Classes.Contains("Warning");set=>SetFilter(Log.Classes,"Warning",value);}
 public bool ErrorClass{get=>Log.Classes.Contains("Error");set=>SetFilter(Log.Classes,"Error",value);}
 private void SetFilter(HashSet<string> set,string key,bool add){if(add?set.Add(key):set.Remove(key))Refresh();}
 public AlarmOccurrence? SelectedOccurrence{get=>Alarms.Rows.FirstOrDefault(a=>a.Id==_selectedAlarm);set{if(value==null || value.Id==_selectedAlarm)return;_selectedAlarm=value.Id;Refresh();}}
 public MonitorEvent? SelectedEvent{get=>Log.VisibleSelection(_selectedEvent);set{if(value==null || value.Id==_selectedEvent)return;_selectedEvent=value.Id;Refresh();}}
 public string Title=>_log?"Diagnosis / Logbook":"Messages";
 public string Breadcrumb=>_log?"Diagnosis  ▸  Logbook":"Diagnosis  ▸  Active messages";
 private long? CurrentContext=>new[]{_session.State.Snapshot("status"),_session.State.Snapshot("hmi")}.Where(s=>s!=null && s.Generation==_session.State.Generation && s.Metadata.SourceSession==_session.State.SourceSession).Select(s=>(long?)s!.Metadata.ContextRevision).Max();
 public HmiSourceQuality Quality=>Snapshot!=null && Snapshot.Metadata?.ContextRevision!=CurrentContext?HmiSourceQuality.Unknown:_session.State.Quality("messageslog",2000);
 public bool Fresh=>Quality==HmiSourceQuality.Valid && _session.Runtime.Fresh;
 public string SourceText=>$"IPC {(_session.State.IsConnected?"CONNECTED":"DISCONNECTED")} · Messages/log {Quality.ToString().ToUpperInvariant()} · RAM SIM";
 public string SourceDetails=>Snapshot==null?"No occurrence/query source · explicit Refresh required":$"{Snapshot.Metadata?.SourceSession} · read{Snapshot.ReadId} · {Snapshot.Coverage} · missing [{string.Join(",",Snapshot.Missing??[])}] · persisted:false";
 public string CountText=>Fresh?$"Active: {Alarms.Rows.Count(a=>a.Active==true)} · ACK eligible: {Alarms.Eligible().Count}":$"Active UNKNOWN · cached {Alarms.Rows.Count(a=>a.Active==true)} · {Quality}";
 public string ActiveCountText=>Fresh?Alarms.Rows.Count(a=>a.Active==true).ToString():"—";
 public string LogCountText=>Fresh?Log.Events.Count.ToString():"—";
 public string SelectedDetails=>SelectedOccurrence is {} a?$"{a.Id} · rev{a.Revision} · {a.Module}\n{a.State}\nACK never clears condition or resets/starts program/process.":"No selected occurrence · no implicit acknowledgement";
 public string EventDetails=>SelectedEvent is {} e?$"{e.Text}\nEvent {e.Id} · {e.Session} · {e.Severity}\n{e.TimeBasis}":"No visible selection · filtering does not remove source records";
 public string LogSummary=>$"{VisibleEvents.Count} visible / {Log.Events.Count} RAM events · {(UserDefined?"User-defined":"All")}";
 public string HelpTitle=>"Message help · "+(_helpOccurrence?.Code??"UNKNOWN");
 public string HelpText=>_helpOccurrence is {} a?$"{a.Id} · rev{a.Revision} · {a.Module}\n\nEffect\n{a.Text}\n\nFollow-up message\nACK records operator acknowledgement only; source determines condition-clear.\n\nPossible cause(s)\nUNKNOWN. This SIM occurrence is not commissioned diagnostic guidance.\nHelp is read only; Back returns the same occurrence.":"No help context";
 public string PreviewSummary=>Preview is {} p?$"{p.Events.Count} filtered events · {p.Session} · {p.Coverage}":"";
 public string PreviewProvenance=>Preview is {} p?$"SIM RAM only · read{p.ReadId} · persisted:false\nMissing sequences: [{string.Join(",",p.Missing)}] · {p.TimeBasis}\nFilter: {p.Filter}":"";
 public string PreviewText=>Preview is {} p?(p.Events.Count==0?"No events in this captured filter.":string.Join("\n\n",p.Events.Select(e=>$"{e.Id} · {e.Time} · {e.Severity}\n{e.Text}"))):"";
 public string Notice{get=>_notice;private set=>SetProperty(ref _notice,value);}
 private bool CanFixture=>!Busy && _session.Runtime.Fresh && _session.Runtime.Facts is {} f &&
  f.GetProperty("role").GetString()=="Expert" && f.GetProperty("sim_mode").GetString()=="T1" && f.GetProperty("execution_state").GetString()=="IDLE" && f.GetProperty("loaded").ValueKind==JsonValueKind.Null &&
  !f.GetProperty("worker_active").GetBoolean() && !f.GetProperty("jog_moving").GetBoolean() && !f.GetProperty("virtual_enable").GetBoolean();
 public IAsyncRelayCommand RefreshCommand{get;}
 public IAsyncRelayCommand OkCommand{get;}
 public IAsyncRelayCommand AllOkCommand{get;}
 public IRelayCommand ExpandCommand{get;}
 public IRelayCommand HelpCommand{get;}
 public IRelayCommand BackCommand{get;}
 public IRelayCommand HomeCommand{get;}
 public IRelayCommand FilterCommand{get;}
 public IRelayCommand CloseFilterCommand{get;}
 public IRelayCommand ExportCommand{get;}
 public IRelayCommand ClosePreviewCommand{get;}
 public IRelayCommand<string> NavigateCommand{get;}
 public IAsyncRelayCommand<string> FixtureCommand{get;}
 public void OpenPage(bool log){if(Busy || DialogOpen)return;_log=log;Refresh();}
 private async Task<JsonElement> Request(string op,Dictionary<string,object?>? payload=null)
 {
  if(!_session.Runtime.Fresh || _session.Runtime.Facts is not {} facts)throw new InvalidOperationException("Fresh SIM sync required");
  var meta=facts.GetProperty("hmi_meta").Deserialize<HmiMetadata>()!;
  var generation=_session.State.Generation;var context=_session.Runtime.CaptureContext;
  payload??=new();payload["op"]=op;payload["source_session"]=meta.SourceSession;payload["context_revision"]=meta.ContextRevision;
  var r=await _session.Ipc.SendHmiRequestAsync("HMI_SIM",payload);
  if(_disposed || generation!=_session.State.Generation || context!=_session.Runtime.CaptureContext || r?.Type!="HMI_SIM")throw new InvalidOperationException("Source/context changed or missing reply");
  var data=r.Payload;var feedback=data.TryGetProperty("hmi_meta",out var m)?m.Deserialize<HmiMetadata>():null;
  if(feedback?.IsValid!=true || feedback.SourceSession!=meta.SourceSession || feedback.ContextRevision!=meta.ContextRevision)throw new InvalidOperationException("Foreign/missing source identity");
  if(!data.TryGetProperty("success",out var ok) || ok.ValueKind!=JsonValueKind.True)throw new InvalidOperationException(data.TryGetProperty("error",out var e)?e.ToString():"Incomplete monitor reply");
  return data.Clone();
 }
 private async Task ReadAsync()
 {
  if(Busy || !_session.State.IsConnected)return;_busy=true;Refresh();
  try
  {
   var data=await Request(_log?"LOG_READ":"MESSAGES_READ");var s=data.Deserialize<MessageLogSnapshot>();
   if(!Valid(s) || !Continuous(s!) || s!.Metadata!.ContextRevision!=CurrentContext || Snapshot?.Metadata?.SourceSession==s.Metadata.SourceSession && s.ReadId<=Snapshot.ReadId ||
      !_session.State.Accept("messageslog",s.Metadata,data))throw new InvalidOperationException("Invalid/old occurrence/event query snapshot");
   Snapshot=s;Alarms.Replace(s.Occurrences!);Log.Replace(s.Events!);
   if(_waiting && s.ReadId>_ackBase)_waiting=false;
   Notice="Fresh SIM source readback; ACKED and ACTIVE are independent";
  }
  catch(Exception e){Unknown(e.Message);}
  finally{_busy=false;Refresh();}
 }
 private async Task AckAsync(bool all)
 {
  if(Busy || DialogOpen || WaitingReadback || !Fresh || Snapshot==null)return;
  var eligible=all?Alarms.Eligible():SelectedOccurrence is {Eligible:true} a?[a]:Array.Empty<AlarmOccurrence>();
  if(eligible.Count==0)return;
  var targets=eligible.Select(a=>new{id=a.Id,revision=a.Revision}).ToArray();var baseId=Snapshot.ReadId;
  _busy=true;Notice="Acknowledgement PENDING · source records unchanged";Refresh();
  try
  {
   var r=await Request("MESSAGES_ACK",new(){{"read_id",baseId},{"occurrences",targets}});
   if(!r.TryGetProperty("accepted",out var ok) || ok.ValueKind!=JsonValueKind.True || !r.TryGetProperty("base_read_id",out var b) || !b.TryGetInt64(out var id) || id!=baseId ||
      !r.TryGetProperty("acknowledged",out var acked) || acked.ValueKind!=JsonValueKind.Array || acked.GetArrayLength()>targets.Length || acked.EnumerateArray().Any(x=>!targets.Any(t=>x.ValueKind==JsonValueKind.Object && x.TryGetProperty("id",out var aid) && aid.ValueKind==JsonValueKind.String && aid.GetString()==t.id && x.TryGetProperty("revision",out var rev) && rev.TryGetInt64(out var rr) && rr==t.revision)) || acked.EnumerateArray().Select(x=>x.GetProperty("id").GetString()).Distinct().Count()!=acked.GetArrayLength())throw new InvalidOperationException("Mismatched ACK receipt");
   _waiting=true;_generation=_session.State.Generation;_context=_session.Runtime.CaptureContext;_ackBase=baseId;
   Notice="ACK accepted; explicit Refresh required · active condition unchanged";
  }
  catch(Exception e){Unknown(e.Message);}
  finally{_busy=false;Refresh();}
 }
 private async Task FixtureAsync(string? action)
 {
  if(!CanFixture || action is not ("LOAD" or "ARRIVE" or "REVISE" or "CLEAR"))return;
  _busy=true;Refresh();try{await Request("MESSAGE_FIXTURE",new(){{"action",action}});Unknown("Explicit SIM source fixture accepted; readback pending");}
  catch(Exception e){Unknown(e.Message);}finally{_busy=false;Refresh();}
 }
 private void Unknown(string message){_waiting=false;_session.State.Invalidate("messageslog");Notice=message+" · source UNKNOWN; explicit Refresh; no replay";}
 private bool Continuous(MessageLogSnapshot next)
 {
  if(Snapshot?.Metadata?.SourceSession!=next.Metadata?.SourceSession)return true;
  var events=next.Events!.ToDictionary(e=>e.Id,StringComparer.Ordinal);
  if(Log.Events.Any(e=>!events.TryGetValue(e.Id,out var newer) || newer!=e))return false;
  var occurrences=next.Occurrences!.ToDictionary(a=>a.Id,StringComparer.Ordinal);
  return Alarms.Rows.All(a=>occurrences.TryGetValue(a.Id,out var newer) && newer.Revision>=a.Revision &&
   (newer.Revision>a.Revision || newer with{Acked=a.Acked}==a && !(a.Acked==true && newer.Acked!=true)));
 }
 private static bool Valid(MessageLogSnapshot? s)
 {
  if(s is not {Success:true,Api:1,SimulationOnly:true,Persisted:false} || s.ReadId<1 || s.Metadata?.IsValid!=true || s.Occurrences==null || s.Events==null || s.Missing==null ||
   s.Occurrences.Length>128 || s.Events.Length>10000 || s.Coverage is not ("PARTIAL" or "RAM_SESSION_ONLY") || string.IsNullOrWhiteSpace(s.TimeBasis))return false;
  return s.Occurrences.Select(a=>a?.Id).Distinct().Count()==s.Occurrences.Length && s.Occurrences.All(a=>a!=null && !string.IsNullOrWhiteSpace(a.Id) && a.Revision>0 && !string.IsNullOrWhiteSpace(a.Code) && a.Severity is "Info" or "Warning" or "Error" && a.Module is "System" or "Process" or "User action" && a.Active!=null && a.Ackable!=null && a.Acked!=null) &&
   s.Events.Select(e=>e?.Id).Distinct().Count()==s.Events.Length && s.Events.Select(e=>e?.Sequence).Distinct().Count()==s.Events.Length &&
   s.Events.All(e=>e!=null && !string.IsNullOrWhiteSpace(e.Id) && e.Sequence>0 && e.Session==s.Metadata.SourceSession && e.TimeMs>=0 && e.TimeMs<=253402300799999 && e.Type is "System" or "Process" or "User action" && e.Severity is "Info" or "Warning" or "Error" && !string.IsNullOrWhiteSpace(e.TimeBasis)) && s.Missing.All(n=>n>0) &&
   (s.Coverage!="PARTIAL" || s.Missing.Length>0) && !s.Events.Any(e=>s.Missing.Contains(e.Sequence));
 }
 public void Refresh()
 {
  if(_disposed)return;
  if(_waiting && (_generation!=_session.State.Generation || _context!=_session.Runtime.CaptureContext)){_waiting=false;_session.State.Invalidate("messageslog");Notice="ACK context lost · UNKNOWN; no replay";}
  var alarms=Alarms.Rows.Where(a=>a.Active==true).ToArray();if(!ActiveRows.SequenceEqual(alarms)){ActiveRows.Clear();foreach(var a in alarms)ActiveRows.Add(a);}
  var events=Log.Visible.OrderByDescending(e=>e.Sequence).ToArray();if(!VisibleEvents.SequenceEqual(events)){VisibleEvents.Clear();foreach(var e in events)VisibleEvents.Add(e);}
  OnPropertyChanged(string.Empty);RefreshCommand?.NotifyCanExecuteChanged();OkCommand?.NotifyCanExecuteChanged();AllOkCommand?.NotifyCanExecuteChanged();HelpCommand?.NotifyCanExecuteChanged();FilterCommand?.NotifyCanExecuteChanged();ExportCommand?.NotifyCanExecuteChanged();FixtureCommand?.NotifyCanExecuteChanged();NavigateCommand?.NotifyCanExecuteChanged();
 }
 public void Dispose(){if(_disposed)return;_disposed=true;_session.Changed-=Refresh;_session.Runtime.Changed-=Refresh;}
}
