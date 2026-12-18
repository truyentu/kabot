using System.ComponentModel;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Submit;
using RobotHmi.Protocol;
namespace RobotController.UI.Hmi.Shell;

/// <summary>Read-only status owners, Submit lifecycle popover, and SIM override drafts.</summary>
public sealed class StatusPopoverViewModel : ObservableObject, IDisposable
{
 private readonly HmiSessionContext session;
 private readonly SubmitRuntimeService submit;
 private readonly bool ownsSubmit;
 private readonly Func<bool> jogHeld;
 private readonly Func<long> clock;
 private readonly long requestTimeout;
 private long requestedAt;
 private string? lockedDomain;
 private readonly Func<string,bool> routeAvailable;
 private string? slot, context, requestId;
 private int? draft;
 private long pinnedRevision, pinnedSequence;
 private string domain="program", outcome="NONE", notice="", submitNotice="", mastershipNotice="";
 private bool accepted, mastershipBusy;
 private (bool Connected,bool Local,bool Other,bool Strict,ulong Epoch) _authNoticeSig;
 private readonly Dictionary<string,int?> confirmed=new();
 public event Action<string>? Navigate;
 public event Action? Closed;
 public StatusPopoverViewModel(
  HmiSessionContext session,Func<bool>? jogHeld=null,
  Func<string,bool>? routeAvailable=null,
  Func<long>? monotonicMs=null,long requestTimeoutMs=5000,
  SubmitRuntimeService? submitService=null)
 {
  clock=monotonicMs??(()=>Environment.TickCount64);requestTimeout=Math.Max(1,requestTimeoutMs);
  this.session=session;this.jogHeld=jogHeld??(()=>false);this.routeAvailable=routeAvailable??(_=>false);
  ownsSubmit=submitService==null;submit=submitService??new SubmitRuntimeService(session);
  CloseCommand=new RelayCommand(Close);OpenDomainCommand=new RelayCommand<string>(OpenDomain);
  AdjustDomainCommand=new RelayCommand<string>(p=> {var parts=p?.Split(':');if(parts?.Length!=2)return;OpenDomain(parts[0]);Adjust(parts[1]=="+"?1:-1);});
  MinusCommand=new RelayCommand(()=>Adjust(-1),()=>CanEdit);PlusCommand=new RelayCommand(()=>Adjust(1),()=>CanEdit);
  SyncCommand=new AsyncRelayCommand(SyncAsync,()=>!Pending && ApplyCommand?.IsRunning!=true && session.State.IsConnected);
  ApplyCommand=new AsyncRelayCommand(ApplyAsync,()=>CanEdit && DraftValue is >=1 and <=100 && DraftValue!=Confirmed(domain));
  SubmitSelectStartCommand=new AsyncRelayCommand(SubmitSelectStartAsync,()=>submit.CanSelectStart);
  SubmitStopCommand=new AsyncRelayCommand(SubmitStopAsync,()=>submit.CanStop);
  SubmitDeselectCommand=new AsyncRelayCommand(SubmitDeselectAsync,()=>submit.CanDeselect);
  SubmitRefreshCommand=new AsyncRelayCommand(SubmitRefreshAsync,()=>session.State.IsConnected && session.Runtime.Fresh);
  AcquireMastershipCommand=new AsyncRelayCommand(AcquireMastershipAsync,()=>CanAcquireMastership);
  ReleaseMastershipCommand=new AsyncRelayCommand(ReleaseMastershipAsync,()=>CanReleaseMastership);
  RefreshAuthorityCommand=new AsyncRelayCommand(RefreshAuthorityAsync,()=>CanRefreshAuthority);
  RouteCommand=new RelayCommand<string>(id=> {if(id!=null && Routes.Any(r=>r.ScreenId==id && r.IsAvailable)){Close();Navigate?.Invoke(id);}});
  session.Changed+=Refresh;session.Runtime.Changed+=Refresh;submit.PropertyChanged+=OnSubmitChanged;Refresh();
 }
 public SubmitRuntimeService Submit=>submit;
 public IRelayCommand CloseCommand {get;}
 public IRelayCommand<string> OpenDomainCommand {get;}
 public IRelayCommand<string> AdjustDomainCommand {get;}
 public IRelayCommand MinusCommand {get;}
 public IRelayCommand PlusCommand {get;}
 public IAsyncRelayCommand ApplyCommand {get;}
 public IAsyncRelayCommand SyncCommand {get;}
 public IAsyncRelayCommand SubmitSelectStartCommand {get;}
 public IAsyncRelayCommand SubmitStopCommand {get;}
 public IAsyncRelayCommand SubmitDeselectCommand {get;}
 public IAsyncRelayCommand SubmitRefreshCommand {get;}
 public IAsyncRelayCommand AcquireMastershipCommand {get;}
 public IAsyncRelayCommand ReleaseMastershipCommand {get;}
 public IAsyncRelayCommand RefreshAuthorityCommand {get;}
 public IRelayCommand<string> RouteCommand {get;}
 public bool IsOpen=>slot!=null;
 public string? Slot=>slot;
 public bool IsIdentity=>slot=="identity";
 public bool IsOverride=>slot=="override";
 public bool IsMotionConditions=>slot=="drive";
 public bool IsSubmit=>slot=="submit";
 public bool ShowDetails=>!IsMotionConditions && !IsSubmit;
 public string Domain {get=>domain;set {if(value is not ("program" or "jog" or "manual") || Pending)return;domain=value;PinDraft();Refresh();}}
 public string[] Domains {get;}=["program","jog","manual"];
 public int? DraftValue {get=>draft;set {if(Pending)return;draft=value.HasValue?Math.Clamp(value.Value,1,100):null;RefreshProperties();}}
 public bool CanChooseDomain=>!Pending;
 public bool Pending=>outcome is "REQUESTED" or "ACCEPTED";
 public string Outcome=>outcome;
 public string CloseLabel=>Pending?"Hide":"Close";
 public string ConfirmedText=>$"Last confirmed · Program {Display(Confirmed("program"))} % · Jog {Display(Confirmed("jog"))} % · Manual/T1 {Display(Confirmed("manual"))} %";
 public string TransactionText=>$"Request: {requestId??"—"} · {outcome}. ACK is not confirmation. {notice}";
 public string Title=>slot switch {"identity"=>"Robot / controller information",
  "program"=>"Selected program","submit"=>"Submit interpreter (S)",
  "drive"=>"Motion conditions","interpreter"=>"Robot interpreter",
  "mode"=>"Operating mode","override"=>"Overrides","runmode"=>"Program run mode",
  "frames"=>"Act. Tool/Base","increment"=>"Incremental jogging",_=>"Status"};
 public string SubmitBadgeHex=>submit.IconColor switch {
  SubmitIconColor.Green=>"#2DB84A",SubmitIconColor.Yellow=>"#E8B800",
  SubmitIconColor.Red=>"#D63230",SubmitIconColor.Gray=>"#8FA0A6",_=>"#94A3B8"};
 public string SubmitColorLabel=>submit.IconColor switch {
  SubmitIconColor.Green=>"Green · Selected & Running (§12.3 p455)",
  SubmitIconColor.Yellow=>"Yellow · Selected at Line 1 (§12.3 p455)",
  SubmitIconColor.Red=>"Red · Stopped / Error (§12.2 p454, norm. \"rot\")",
  SubmitIconColor.Gray=>"Gray · Deselected (§12.2 p454, norm. \"grau\")",
  _=>"UNKNOWN / STALE · Disconnected"};
 public string SubmitAuthorityText=>$"{submit.Role} · Mode {submit.Mode} " +
  (!submit.Connected || !submit.Fresh ? "(Locked · Disconnected/Stale)"
   : submit.CanOperate ? "(Authorized)" : "(Locked · Expert + T1/T2)");
 public string SubmitStateIpText=>submit.CurrentIp>0
  ? $"{submit.State.ToString().ToUpperInvariant()} · Line IP = {submit.CurrentIp}"
  : $"{submit.State.ToString().ToUpperInvariant()} · Unloaded";
 public bool HasSubmitConflicts=>submit.SharedOutputConflicts.Count>0;
 public string SubmitWarningText=>HasSubmitConflicts
  ? $"§12.6 Shared $OUT Warning: {submit.ConflictSummary}"
  : !string.IsNullOrEmpty(submitNotice) ? submitNotice
  : "§12.2–12.3: Stop pauses at IP; Select/Start resumes at IP (or line 1 when Deselected). Non-RT 12 ms scan (§12.1).";
 private JsonElement? Facts=>session.Runtime.Facts;
 private bool IsFalse(string key)=>session.Runtime.Fresh && Facts is {} f && f.TryGetProperty(key,out var v) && v.ValueKind==JsonValueKind.False;
 private string Fact(string key)=>session.Runtime.Fresh && Facts is {} f && f.TryGetProperty(key,out var v)?v.ToString():"—";
 private KukaControlAuthoritySnapshot? Authority=>session.ControlAuthority;
 public bool CanAcquireMastership=>!mastershipBusy && session.State.IsConnected && session.Ipc is GenericDaemonIpcAdapter && Authority is {Connected:true,Supported:true,IdentityAwareTransport:true,IsLocalHolder:false,HeldByOther:false};
 public bool CanReleaseMastership=>!mastershipBusy && session.State.IsConnected && session.Ipc is GenericDaemonIpcAdapter && Authority is {Connected:true,Supported:true,IsLocalHolder:true};
 public bool CanForceTakeover=>!mastershipBusy && session.State.IsConnected && session.Ipc is GenericDaemonIpcAdapter && Authority is {Connected:true,Supported:true,IdentityAwareTransport:true,HeldByOther:true};
 public bool CanRefreshAuthority=>!mastershipBusy && session.State.IsConnected && session.Ipc is GenericDaemonIpcAdapter && Authority is {Connected:true,Supported:true};
 public string MastershipBadgeHex=>Authority switch {
  {Connected:false}=>"#64748B",{Supported:false}=>"#475569",{IsLocalHolder:true}=>"#1E7E34",
  {HeldByOther:true}=>"#B45309",{StrictMode:true}=>"#A22C23",_=>"#2B5968"};
 public string MastershipHeadline=>Authority switch {
  null or {Connected:false}=>"OFFLINE · No control authority",{Supported:false}=>"LEGACY DAEMON · Mastership lease unsupported",
  {IsLocalHolder:true} a=>$"MASTER (THIS KUKA) · Epoch #{a.LeaseEpoch}",{HeldByOther:true} a=>$"HELD BY OTHER · {a.HolderClientId} ({a.HolderClientKind})",
  {StrictMode:true}=>"STRICT MODE · Explicit Acquire required",_=>"COMPAT MODE · No active mastership lease"};
 public string MastershipSummaryText=>Authority is {Connected:true,Supported:true} a
  ? $"Policy: {ControlAuthorityCodec.ToWireString(a.PolicyMode)} · Client: {a.LocalClientId} (HMI_KUKA)" +
    (a.MastershipActive ? $" · TTL: {a.RemainingTtlMs}/{a.LeaseTtlMs} ms" : " · Mutators: " + (a.CanDispatchMutators ? "ALLOWED (compat)" : "LOCKED"))
  : "Emergency Stop (6 commands) remains unconditional regardless of mastership.";
 public string MastershipNoticeText=>!string.IsNullOrEmpty(mastershipNotice) ? mastershipNotice
  : Authority is {LastErrorCode.Length:>0} a ? $"{a.LastErrorCode}{(string.IsNullOrEmpty(a.LastErrorDetail) ? "" : ": " + a.LastErrorDetail)}"
  : "ICD-07: Connect never auto-acquires. Release/expiry cuts motion & resets role to OPERATOR. 6 E-Stop commands stay unconditional.";
 public string QualityText=>session.State.Snapshot("hmi") is {} s
  ? $"{(session.Quality==HmiSourceQuality.Valid ? session.BackendDisplayBadge : "CORE_SIM")} · {session.State.Quality("hmi").ToString().ToUpperInvariant()} · {s.Metadata.SourceSession} · seq {s.Metadata.SourceSequence} · context {s.Metadata.ContextRevision}"
  : $"{(session.Quality==HmiSourceQuality.Valid ? session.BackendDisplayBadge : "CORE_SIM")} · UNKNOWN · no valid source";
 private string FormatIdentityDetails()
 {
  var lines=new List<string>(6)
  {
   $"Controller: {session.Status?.DriverName ?? Fact("driver_name")}",
   $"Model: {Fact("model_id")} · User: {Fact("role")} · Session: {session.State.SourceSession??"—"}"
  };
  if(session.Ipc is GenericDaemonIpcAdapter ad && ad.IsConnected)
  {
   if(!string.IsNullOrEmpty(ad.NegotiatedSchemaVersion))
    lines.Add($"Protocol: {ad.NegotiatedSchemaVersion} · Badge: {session.BackendDisplayBadge}");
   if(session.DriverFamily is not null || session.ExecutionModel is not null)
    lines.Add($"Backend: {session.Status?.BackendKind ?? session.BackendKind ?? "—"} / {session.DriverFamily ?? "—"} / {session.ExecutionModel ?? "—"} (hardware_validated={session.HardwareValidated.ToString().ToLowerInvariant()})");
   if(ad.LastCapabilities is {} caps)
   {
    bool enforced=Authority is {Connected:true,Supported:true} ca ? (ca.StrictMode || ca.MastershipActive) : caps.ControlAuthority.ExclusiveMastershipEnforced;
    string roleModel=enforced ? ControlAuthorityConstants.RoleModelLeaseScoped : caps.ControlAuthority.RoleModel;
    lines.Add($"Morphology: {(caps.Morphology.Configured ? caps.Morphology.ActiveModelId : "UNCONFIGURED")} ({caps.Morphology.KinematicsFamily}, arm={caps.Morphology.ArmDof}, ext={caps.Morphology.NumExternalAxes})");
    lines.Add($"Authority: {roleModel} (mastership={enforced.ToString().ToLowerInvariant()}, live_arc={caps.Process.LiveArcExecutionAuthorized.ToString().ToLowerInvariant()})");
   }
  }
  return string.Join("\n",lines);
 }
 public string Details=>slot switch
 {
  "identity"=>FormatIdentityDetails(),
  "program"=>$"Selected / loaded program:\n{LoadedText}\nSelection: {(Fact("loaded_usable").ToLowerInvariant() switch {"true"=>"valid","false"=>"invalid · explicit Select required",_=>"UNKNOWN"})}\nExecution: {Fact("execution_state")} · line {Fact("current_line")}\nEditor draft and loaded revision are separate.",
  "submit"=>submit.StatusDetail,
  "drive"=>"Physical safety inputs: UNKNOWN\nDrive permission: UNSUPPORTED\nEnable / Reset / Start unavailable.",
  "mode"=>$"SIM operating mode: {Fact("sim_mode")}\nPhysical selector: UNSUPPORTED\nMode changes belong to the approved context owner.",
  "interpreter"=>$"R · {Fact("execution_state")}\nProgram: {LoadedText}\nCurrent line: {Fact("current_line")}\nPhase: {Fact("phase")}\nReset workflow opens its owner; no reset is dispatched here.",
  "override"=>"Independent program, jog and manual/T1 domains. Input edits RAM only; explicit Apply sends one SIM request.",
  "runmode"=>$"Reported $PRO_MODE: {Fact("run_mode")}\nGO / MSTEP / ISTEP changes belong to General.\nOpening a view never starts execution.",
  "frames"=>$"{HmiActiveFrames.Read(session.Runtime)?.Details ?? "Active Tool/Base UNKNOWN · fresh IDs and revisions required"}\nUse in Jog is explicit in the active frames owner. Saved/draft/active frames remain separate.",
  "increment"=>"Robot joint Jog: Continuous\nSupported core lease: 250 ms · hold to move\n0.1 / 1 / 10 incremental: UNSUPPORTED\nCartesian / external axes: UNSUPPORTED\nKeys owns the supported continuous operation.",_=>"UNKNOWN"
 };
 private string LoadedText=>HmiProgramPresentation.Loaded(session.Runtime);
 public sealed record Route(string Label,string ScreenId,bool IsAvailable=true,string? UnavailableReason=null);
 private IReadOnlyList<Route> OwnerRoutes=>slot switch
 {
  "identity"=>[new("Controller information…","UI08-DIAGNOSTICS-R11"),new("Main menu…","UI01-MENU-R04")],
  "program"=>[new("Selected program…","UI03-EDITOR-SELECTED-R06")],
  "interpreter"=>[new("Reset workflow…","UI04-INTERPRETER-R07")],
  "frames"=>[new("Use in Jog…","UI05-FRAME-FLOW-R08"),new("Options…","UI02-JOG-GENERAL-R04")],
  "increment"=>[new("Keys…","UI02-JOG-KEYS-R04"),new("Options…","UI02-JOG-GENERAL-R04")],
  "runmode"=>[new("Run mode…","UI04-RUNMODE-R07")],
  "override"=>[new("Options…","UI02-JOG-GENERAL-R04")],
  "submit"=>[new("SUBMIT config…","UI07-SUBMIT-CONFIG-R10"),new("System Navigator…","UI03-NAVIGATOR-R05/system")],_=>[]
 };
 private IReadOnlyList<Route> routes=[];
 public IReadOnlyList<Route> Routes
 {
  get
  {
   var current=OwnerRoutes.Select(r=>r with {IsAvailable=routeAvailable(r.ScreenId),
    UnavailableReason=routeAvailable(r.ScreenId)?null:"Approved destination not implemented in this application."}).ToArray();
   if(!current.SequenceEqual(routes)) routes=current;
   return routes;
  }
 }
 private static string Display(int? v)=>v?.ToString()??"—";
 private bool Overrides(out JsonElement data) {data=default;return Facts is {} f && f.TryGetProperty("overrides",out data) && data.ValueKind==JsonValueKind.Object;}
 public int? Confirmed(string key)=>confirmed.GetValueOrDefault(key);
 private int? RawValue(string key)=>Overrides(out var o)&&o.TryGetProperty(key,out var v)&&v.ValueKind==JsonValueKind.Number&&v.TryGetInt32(out var n)&&n is >=1 and <=100?n:null;
 private long Revision=>Overrides(out var o)&&o.TryGetProperty("revision",out var v)&&v.ValueKind==JsonValueKind.Number&&v.TryGetInt64(out var n)?n:-1;
 public bool CanEdit=>IsOverride && !Pending && outcome!="UNKNOWN" && session.CanDispatchMutators && session.Runtime.Fresh && session.Runtime.CaptureContext==context && Revision==pinnedRevision && Confirmed(domain)!=null && Fact("sim_mode")=="T1" && (Fact("role") is "Expert" or "Operator") && Fact("execution_state")=="IDLE" && IsFalse("jog_moving") && IsFalse("worker_active") && IsFalse("virtual_enable") && !jogHeld();
 public static int AdjacentPreset(int value,int direction) {int[] presets=[1,3,10,30,50,75,100];return direction<0?presets.LastOrDefault(p=>p<value,1):presets.FirstOrDefault(p=>p>value,100);}
 private void Adjust(int direction){if(CanEdit && draft is {} v){draft=AdjacentPreset(v,direction);RefreshProperties();}}
 private void PinDraft(){context=session.Runtime.CaptureContext;pinnedRevision=Revision;pinnedSequence=session.State.Snapshot("hmi")?.Metadata.SourceSequence??-1;draft=Confirmed(domain);}
 public void Open(string? target){if(slot==target){Close();return;}if(!Pending)draft=null;slot=target;if(IsOverride && !Pending)PinDraft();RefreshProperties();}
 public void OpenDomain(string? target){if(target is not ("program" or "jog" or "manual"))return;slot="override";if(!Pending){domain=target;PinDraft();}RefreshProperties();}
 public void Close(){slot=null;if(!Pending)draft=null;RefreshProperties();Closed?.Invoke();}
 private async Task SubmitSelectStartAsync()
 {try {await submit.SelectStartAsync();submitNotice=$"Select/Start accepted -> S={submit.IconColor}, IP={submit.CurrentIp}.";}
  catch(Exception ex){submitNotice=ex.Message;}RefreshProperties();}
 private async Task SubmitStopAsync()
 {try {await submit.StopAsync();submitNotice=$"Stop accepted at IP={submit.CurrentIp} -> S={submit.IconColor}.";}
  catch(Exception ex){submitNotice=ex.Message;}RefreshProperties();}
 private async Task SubmitDeselectAsync()
 {try {await submit.DeselectAsync();submitNotice=$"Deselect accepted -> S={submit.IconColor}.";}
  catch(Exception ex){submitNotice=ex.Message;}RefreshProperties();}
 private async Task SubmitRefreshAsync()
 {try {await submit.SyncSubmitAsync();submitNotice=$"SUBMIT_MGR_SYNC fresh: S={submit.IconColor} ({submit.State}).";}
  catch(Exception ex){submitNotice=ex.Message;}RefreshProperties();}
 private Task AcquireMastershipAsync()=>RunMastershipActionAsync(CanAcquireMastership,"Acquiring HMI_KUKA mastership lease…",
  async ad=>await ad.AcquireMastershipAsync() ? $"Mastership acquired (Epoch #{ad.ControlAuthority.LeaseEpoch}, TTL {ad.ControlAuthority.LeaseTtlMs} ms)." : FormatAuthorityFailure(ad.ControlAuthority,"Acquire rejected."));
 public async Task<bool> ForceTakeoverMastershipAsync(string adminPasscode)
 {
  if(!CanForceTakeover || session.Ipc is not GenericDaemonIpcAdapter)return false;
  if(string.IsNullOrEmpty(adminPasscode)){mastershipNotice="ADMIN passcode is required for force takeover.";RefreshProperties();return false;}
  bool ok=false;
  await RunMastershipActionAsync(true,"Requesting ADMIN force takeover…",
   async ad=> {ok=await ad.ForceTakeoverMastershipAsync(adminPasscode);return ok ? $"ADMIN takeover confirmed (Epoch #{ad.ControlAuthority.LeaseEpoch}). Previous holder evicted." : FormatAuthorityFailure(ad.ControlAuthority,"ADMIN takeover rejected.");});
  return ok;
 }
 private Task ReleaseMastershipAsync()=>RunMastershipActionAsync(CanReleaseMastership,"Releasing mastership lease…",
  async ad=>await ad.ReleaseMastershipAsync() ? "Mastership released; motion cut & daemon role reset to OPERATOR." : FormatAuthorityFailure(ad.ControlAuthority,"Release rejected."));
 private Task RefreshAuthorityAsync()=>RunMastershipActionAsync(CanRefreshAuthority,"",
  async ad=> {var st=await ad.RefreshControlAuthorityAsync();return $"Authority synced: {st.LastTransitionReason} (epoch #{st.LeaseEpoch}).";});
 private (bool,bool,bool,bool,ulong) AuthNoticeSig()=>Authority is {} a?(a.Connected,a.IsLocalHolder,a.HeldByOther,a.StrictMode,a.LeaseEpoch):default;
 private async Task RunMastershipActionAsync(bool allowed,string pendingNote,Func<GenericDaemonIpcAdapter,Task<string>> action)
 {
  if(!allowed || session.Ipc is not GenericDaemonIpcAdapter ad)return;
  mastershipBusy=true;if(pendingNote.Length>0)mastershipNotice=pendingNote;RefreshProperties();
  try {mastershipNotice=await action(ad);}
  catch(Exception ex){mastershipNotice=ex.Message;}
  finally {_authNoticeSig=AuthNoticeSig();mastershipBusy=false;RefreshProperties();}
 }
 private static string FormatAuthorityFailure(KukaControlAuthoritySnapshot a,string fallback)=>
  string.IsNullOrEmpty(a.LastErrorCode) ? fallback : $"{a.LastErrorCode}{(string.IsNullOrEmpty(a.LastErrorDetail) ? "" : ": " + a.LastErrorDetail)}";
 private async Task ApplyAsync()
 {
  if(!ApplyCommand.CanExecute(null)||draft is not {} value)return;
  var requestedDomain=domain;var requestedContext=context;var revision=pinnedRevision;var seq=pinnedSequence;
  requestedAt=clock();lockedDomain=domain;requestId=Guid.NewGuid().ToString("N");outcome="REQUESTED";accepted=false;RefreshProperties();
  try
  {
   await session.Runtime.SendAsync("OVERRIDE",new(){["domain"]=requestedDomain,["value"]=value,["request_id"]=requestId,["expected_revision"]=revision});
   if(outcome!="REQUESTED" || requestedContext!=session.Runtime.CaptureContext)throw new InvalidOperationException("Context changed; outcome UNKNOWN");
   accepted=true;outcome="ACCEPTED";
   pinnedSequence=Math.Max(seq,session.State.Snapshot("hmi")?.Metadata.SourceSequence??seq);
   await session.Runtime.SyncAsync();
  }
  catch(Exception ex){outcome="UNKNOWN";notice=ex.Message;draft=null;}
  Refresh();
 }
 public void Refresh()
 {
  var sig=AuthNoticeSig();
  if(sig!=_authNoticeSig){_authNoticeSig=sig;if(!mastershipBusy)mastershipNotice="";}
  if(Pending && clock()-requestedAt>=requestTimeout){outcome="UNKNOWN";draft=null;notice="Readback deadline expired; no replay or rollback inferred.";}
  if(Pending && (context!=session.Runtime.CaptureContext || !session.Runtime.Fresh)){outcome="UNKNOWN";draft=null;notice="Source/context lost; no retry or rollback inferred.";}
  if(Pending && accepted && session.State.Snapshot("hmi") is {} s && s.Metadata.SourceSequence>pinnedSequence
   && Overrides(out var o) && Revision>pinnedRevision
   && o.TryGetProperty("last_request_id",out var r) && r.ValueKind==JsonValueKind.String && r.GetString()==requestId
   && o.TryGetProperty("last_domain",out var d) && d.ValueKind==JsonValueKind.String && d.GetString()==domain
   && RawValue(domain)==draft)
  {outcome="CONFIRMED";notice="Matching newer source readback.";draft=null;}
  if(!Pending && draft!=null && context!=session.Runtime.CaptureContext)draft=null;
  if(!Pending && draft!=null && Revision!=pinnedRevision){draft=null;notice="Newer source discarded unsent draft.";}
  if(session.Runtime.Fresh)foreach(var key in Domains)if(key!=lockedDomain || outcome is "NONE" or "CONFIRMED")confirmed[key]=RawValue(key);
  RefreshProperties();
 }
 private async Task SyncAsync()
 {
  try
  {
   await session.Runtime.SyncAsync();
   if(!session.Runtime.Fresh)throw new InvalidOperationException("Fresh source readback unavailable");
   outcome="NONE";lockedDomain=null;requestId=null;accepted=false;notice="Explicit source sync; current values adopted. Prior write outcome remains unproven.";
   Refresh();if(IsOverride)PinDraft();
  }
  catch(Exception ex){notice=ex.Message;}
  RefreshProperties();
 }
 private void OnSubmitChanged(object? s,PropertyChangedEventArgs e)=>RefreshProperties();
 private void RefreshProperties()
 {
  OnPropertyChanged(string.Empty);
  ApplyCommand.NotifyCanExecuteChanged();MinusCommand.NotifyCanExecuteChanged();
  PlusCommand.NotifyCanExecuteChanged();SyncCommand.NotifyCanExecuteChanged();
  SubmitSelectStartCommand.NotifyCanExecuteChanged();SubmitStopCommand.NotifyCanExecuteChanged();
  SubmitDeselectCommand.NotifyCanExecuteChanged();SubmitRefreshCommand.NotifyCanExecuteChanged();
  AcquireMastershipCommand.NotifyCanExecuteChanged();ReleaseMastershipCommand.NotifyCanExecuteChanged();
  RefreshAuthorityCommand.NotifyCanExecuteChanged();
 }
 public void Dispose()
 {
  session.Changed-=Refresh;session.Runtime.Changed-=Refresh;
  submit.PropertyChanged-=OnSubmitChanged;
  if(ownsSubmit) submit.Detach();
 }
}
