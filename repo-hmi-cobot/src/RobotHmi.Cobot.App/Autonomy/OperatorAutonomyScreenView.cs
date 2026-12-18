using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell; using RobotHmi.Cobot.TechPacks; using RobotHmi.Cobot.Viewport3D; using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.Autonomy;
using ACR = AutonomyCycleReportDto; using AH = AutonomyHelpers; using B = Button; using BA = BoundedAutonomyCodec;
using CF = ConnectionFreshnessState; using DC = CobotDaemonClient; using DF = DataFlywheelFormatter; using FW = FontWeight;
using JO = JsonObject; using M = CellOperatingMode; using MT = PolyScopeMainTab; using MW = OmniCoreMainWindow;
using RS = RobotStatePopoverView; using SB = SafetyBannerState; using STC = SkillTemplateContextPinDto; using STR = SkillTemplateRecordDto;
using STS = SkillTemplateStateDto; using T = DesignSystem.PolyScopeXTokens; using TB = TextBlock; using TS = TelemetrySnapshotV11; using U = ApplicationLauncherView; using UR = HmiUserRole;
/// <summary>M8-01 (ADR-010): Operator Autonomy Console.</summary>
public sealed class OperatorAutonomyScreenView : UserControl {
  const string Frz="APPROVED_FROZEN", Drf="TEMPLATE_CONTEXT_DRIFT", Mf="MODE_FORBIDDEN", Ne="NOT_EVALUATED", Dsc="DISCONNECTED";
  static readonly string[] GL=["G1 Ctx","G2 Env","G3 Perc","G4 Trim","G5 Pre","G6 BeadQA","G7 Budget","G8 Shield"];
  static readonly string[] PL=["dX mm","dY mm","dZ mm","dRoll °","dPitch °","dYaw °"];
  static readonly IBrush StopR=T.Brush(0xDC,0x26,0x26), OkT=T.Brush(0xDC,0xFC,0xE7), VeilB=new SolidColorBrush(Color.FromArgb(195,127,29,29));
  readonly DC? _dc; readonly MW _w; readonly Func<bool> _cl; readonly int[] _pl=[0];
  readonly Border[] _gL=new Border[8]; readonly TB[] _gT=new TB[8], _pT=new TB[6]; readonly ProgressBar[] _pB=new ProgressBar[6];
  readonly Border _latB, _veil; readonly TB _latT, _pasT, _shaT, _pinT, _audT, _st, _err; readonly Dictionary<string, JO> _raw=new(Ord);
  readonly ListBox _tplL; readonly B _refB, _recB, _runB, _stpB;
  Action? _unsub; bool _fr, _sy; SafetyBannerEvaluation _ev=OffEval; M _md=M.ManualT1; UR _rl=UR.Operator; TS _sn;
  STS? _ts; STR? _sel; ACR? _rep; ulong _pas, _cyc, _seq, _sg; uint _rw; string _seam="—";
  public BeadRejectRecoveryModal BeadRecoveryModal { get; } public WeldAssistantView WeldView { get; }
  public MachineTendingE7View TendingView { get; } public Vision6dAndBeadQaView VisionView { get; }
  public AvaloniaOpenGlViewportAdapter CompactViewport { get; }=new() { Name="OperatorCompact3DViewport" };
  public ListBox TemplateListBox=>_tplL; public B RefreshButton=>_refB; public B RecoverLatchButton=>_recB;
  public B RunAutonomousCycleButton=>_runB; public B EmergencyStopButton=>_stpB;
  public IReadOnlyList<Border> GateLamps=>_gL; public IReadOnlyList<TB> GateLabels=>_gT; public IReadOnlyList<ProgressBar> PoseDeviationBars=>_pB;
  public STS? CurrentTemplateState=>_ts; public STR? SelectedTemplate=>_sel; public ACR? LastCycleReport=>_rep;
  public bool IsBeadRejectLatched=>_fr&&((_ts?.BeadRejectLatched??false)||(_sn.Wave8?.BeadRejectLatched??false));
  public bool IsBeadRejectBannerVisible=>_latB.IsVisible; public bool IsStaleOverlayVisible=>_veil.IsVisible;
  public bool IsContextPinMatched { get; private set; } public string ContextDriftReason { get; private set; }="";
  public string DisplayedPasses=>_pasT.Text??""; public string DisplayedContextPin=>_pinT.Text??"";
  public string DisplayedAudit=>_audT.Text??""; public string DisplayedStatus=>_st.Text??"";
  public string LastErrorCode { get; private set; }="";
  OperatorAutonomyScreenView(MW w, DC? dc, Func<bool> cl, Action onMut) {
    _w=w; _dc=dc; _cl=cl; Margin=new(8); var (sg,fr,tm,wh)=(T.SafeGreen,T.FaultRed,T.TextMuted,Brushes.White);
    WeldView=new(dc,()=>_w,cl,Pk<CobotWeldingTechPack>); TendingView=new(dc,()=>_w,cl,Pk<CobotMachineTendingTechPack>,w.PolyScopePanel,onMut);
    BeadRecoveryModal=new(dc,w.ShellHost,OnRec);
    VisionView=new(dc,w.ShellHost,()=>_w,cl,Pk<CobotVision6DTechPack>,()=>{ _=_w.SelectMainTab(MT.Operator); OpenRecoveryModal(); },c=>{ _rw=c; Ru(); });
    _refB=U.Btn("OpRefreshBtn","Refresh",92,48,RefreshStateBg);
    _recB=U.Btn("OpRecoverLatchBtn","Recover / Unlock Latch",196,48,OpenRecoveryModal,wh,fr);
    _latT=Tx("BEAD REJECT LATCHED — T1 Expert.",wh,12); _latB=U.Card(U.DockEnd(_recB,_latT,Dock.Right),fr,wh,vis:false);
    _pasT=Mn("Passes: — / —",sz:12); _shaT=Mn("TemplateSha256: —",tm,10); _pinT=Mn("ContextPin: OFFLINE"); _audT=Mn("Trim:— RW:— Audit:—");
    _st=T.MakeText("Offline.",11,tm,FW.SemiBold,true); _err=Tx("",fr,11); _tplL=Lst("OpTemplatesList",112,OnTplSel);
    WrapPanel gw = new(), pw = new();
    for (int i=0; i<8; i++) { _gT[i]=Tx($"{GL[i]}\n{Ne}",T.TextPrimary,10);
      var b = U.Card(_gT[i],T.SubtleBg,T.BorderLine); b.Name=$"OpGate_{i+1}"; b.MinWidth=104; b.MinHeight=52; b.Padding=new(6,4); b.Margin=new(0,0,6,6); _gL[i]=b; gw.Children.Add(b); }
    for (int i=0; i<6; i++) { _pT[i]=Mn($"{PL[i]}: —",sz:10); _pB[i]=new(){Name=$"OpPoseBar_{i}",Minimum=0,Maximum=100,Height=12,Width=148,Foreground=sg};
      pw.Children.Add(new Border{Margin=new(0,0,8,6),Child=U.Col(2,_pT[i],_pB[i])}); }
    _runB = U.Btn("OpRunAutonomousBtn","RUN AUTONOMOUS CYCLE",220,64,()=>_=RunAutonomousCycle(),sg,wh); _runB.FontWeight=FW.Bold;
    _stpB = U.Btn("OpEmergencyStopBtn","Stop ■",140,64,()=>_=DispatchEmergencyStop(),StopR,wh); _stpB.FontWeight=FW.Bold; _stpB.Margin=new(28,0,0,0);
    var roP = T.CreatePill("Frozen in Studio — Read-Only on Pendant",T.AccentBlueTint,T.AccentBlue,out _,T.AccentBlue);
    var left = new ScrollViewer { Content = U.Col(8, U.Card(Wrap(U.H("Operator Autonomy",15),roP,_pasT,_refB)), _latB, _st, _err,
      C4("Approved Templates (ADR-010)",_tplL,_shaT), C4("ContextPin (7-Pin + PayloadVerified)",_pinT),
      C4("Bounded Autonomy Gates (G1..G8)",gw), C4("Pose Envelope Deviation & Audit",pw,_audT), U.Card(U.Row(0,_runB,_stpB))) };
    var sc = U.Card(Tx("3D STALE / DISCONNECTED (F058)",wh,14),T.DisconnectedCrimson,wh);
    sc.HorizontalAlignment=HorizontalAlignment.Center; sc.VerticalAlignment=VerticalAlignment.Center;
    _veil = new(){Name="OpViewportStaleVeil",Background=VeilB,IsHitTestVisible=false,IsVisible=true,Child=sc};
    var right = U.Card(new Grid{Children={CompactViewport,_veil}}); right.Margin=new(8,0,0,0);
    Content = new Grid{Children={Cols("1.25*,1*",left,right),BeadRecoveryModal}}; Ru(); }
  public static OperatorAutonomyScreenView MountAll(MW w, DC? dc, Dictionary<string, Control> rv, Func<bool> cl, Action back, Action onMut) {
    var op = new OperatorAutonomyScreenView(w,dc,cl,onMut);
    rv["cobot/weld-assistant"] = rv["techpack/cobot-welding"] = U.WrapWithBackBar("Weld Assistant",op.WeldView,back);
    rv["cobot/machine-tending"] = rv["techpack/cobot-machine-tending"] = U.WrapWithBackBar("Machine Tending (E7)",op.TendingView,back);
    rv["cobot/vision6d"] = rv["techpack/cobot-vision6d"] = U.WrapWithBackBar("Vision 6D & Bead QA",op.VisionView,back);
    EventHandler<string> rt = (_,r)=>{ if (r.Contains("weld")) op.WeldView.RefreshCatalogsBg(); else if (r.Contains("vision6d")) op.VisionView.RefreshFromDaemonBg(); };
    EventHandler<MT> tb = (_,t)=>{ if (t==MT.Operator) op.RefreshStateBg(); }; EventHandler sd=(_,_)=>op.CloseModals(), cld=(_,_)=>op.OnClosed();
    var (sh,nr,hb) = (w.ShellHost,w.NavRails,w.HeaderBar); sh.ActiveRouteChanged+=rt; nr.MainTabSelected+=tb; hb.SafeDisconnectRequested+=sd; w.Closed+=cld;
    op._unsub = ()=>{ sh.ActiveRouteChanged-=rt; nr.MainTabSelected-=tb; hb.SafeDisconnectRequested-=sd; w.Closed-=cld; }; return op; }
  public void OnTele(in TS s) { bool c=_dc?.IsConnected??false; OnLive(_dc?.LastSafetyBanner??_ev,c&&s.Freshness==CF.ConnectedFresh?s.OperatingMode:_w.ShellHost.CurrentMode,_w.ShellHost.CurrentRole,c,in s); }
  public void OnLive(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TS sn) {
    bool was=_fr; _ev=ev; _md=md; _rl=rl; _sn=sn; _fr=IsFresh(conn,ev,in sn); string bdg=_dc?.BackendDisplayBadge??_w.ShellHost.BackendDisplayBadge;
    if (_fr && !Emp(sn.Wave8?.BeadSeamId)) _seam = sn.Wave8!.BeadSeamId;
    WeldView.ApplyLiveState(ev,md,rl,conn,in sn); TendingView.ApplyLiveState(ev,md,rl,conn,in sn); VisionView.ApplyLiveState(ev,md,rl,conn,in sn,bdg);
    if (!_fr) {
      _sg++; if (was||_ts!=null||_rep!=null) { _rep=null; _pas=_cyc=0; _seam="—"; SetRw(0); ClrTpl(); }
      Clear3D(); _st.Text="Offline / Stale (Stop ■ <=50ms).";
    } else { if (!was) _st.Text=$"Online ({md}·{rl})."; Update3D(in sn); }
    BeadRecoveryModal.ApplyLive(ev,md,rl,conn,in sn,LatchRsn,_rw,_seam,_sel?.WorkpieceFrameId); Ru(); }
  public void CloseModals() { BeadRecoveryModal.Close(); WeldView.CloseActiveKeypad(); TendingView.CloseActiveKeypad(); VisionView.CloseConfirm(); VisionView.CloseActiveKeypad(); }
  public void OnClosed() { CloseModals(); _unsub?.Invoke(); _unsub=null; CompactViewport.Dispose(); }
  public void OpenRecoveryModal() => BeadRecoveryModal.Open(LatchRsn,_rw,_seam,_sel?.WorkpieceFrameId);
  public bool SelectTemplate(string id) { if (_ts?.Templates.FirstOrDefault(t=>Eq(t.TemplateId,id)) is not {} t) return false;
    _sg++; if (_rep!=null&&!Eq(_rep.TemplateId,t.TemplateId)) _rep=null; _sel=t; SyncEnv(); Ru(); return true; }
  public void RefreshStateBg() { ulong g=_sg; string? wf=_sel?.WorkpieceFrameId; PollBg(_dc,_pl,_cl,()=>AH.FetchTpl(_dc!,wf),r=>{ if (g==_sg) ApplySt(r.Dto,r.Raw,r.Err); }); }
  public bool RefreshState() { if (!_fr||_dc is not { IsConnected:true }) return false; _sg++; var r=AH.FetchTpl(_dc,_sel?.WorkpieceFrameId); ApplySt(r.Dto,r.Raw,r.Err); return r.Dto!=null; }
  public CobotCommandResult DispatchEmergencyStop() {
    if (_dc==null) { Fail(Dsc); return new(false,Dsc,"no_client"); }
    var r=_dc.SendCommand("STOP_JOB"); if (r.Ok) { LastErrorCode=_err.Text=""; _st.Text="STOP ■ sent."; } else Fail(r.ErrorCode,r.Detail); Ru(); return r; }
  public ACR? RunAutonomousCycle() {
    if (!_fr||_dc is not { IsConnected:true }) return FailN(Dsc); if (IsBeadRejectLatched) return FailN("BEAD_REJECT_LATCHED_T1_REQUIRED");
    if (_sel is not {} t) return FailN("NO_TEMPLATE_SELECTED"); if (t.Status=="INVALIDATED_DRIFT") return FailN(Drf,t.Status);
    if (t.Status!=Frz) return FailN(Mf,"not_frozen"); if (!DF.IsValidSha256(t.TemplateSha256)) return FailN(Drf,"bad_sha");
    if (!IsContextPinMatched) return FailN(ContextDriftReason.Length>0?ContextDriftReason:Drf);
    if (_md is not (M.Auto or M.AutExt)||AH.Dry(in _sn)) return FailN(Mf,AH.Dry(in _sn)?"dry_run":"auto_req");
    var db=_dc.LastSafetyBanner; if (!CanRun) return FailN("SAFETY_MOTION_LOCKED",db.State!=SB.SafeReady?db.Reason:_ev.Reason);
    var res=_dc.SendCommand("RUN_APPROVED_SKILL_AUTONOMOUS",new(){["template_id"]=t.TemplateId,["max_cycle_ticks"]=25000UL}); var pl=res.Envelope?.Payload; _sg++;
    var rep=BA.TryReadAutonomyCycleReport(pl?["autonomy_report"] as JO); bool idOk=rep!=null&&Eq(rep.TemplateId,t.TemplateId)&&Eq(rep.TemplateSha256,t.TemplateSha256);
    if (res.Ok) {
      if (res.Envelope is not { Type:"APPROVED_SKILL_AUTONOMOUS_RESULT" }||!idOk||rep is not { Status:"OK", BeadRejectLatched:false }
        ||AH.ReadU64(pl?["autonomous_passes"]) is not {} ap||AH.ReadU64(pl?["total_cycles"]) is not {} tc||ap>tc) { _rep=null; Fail("INVALID_AUTONOMY_REPORT"); }
      else { _rep=rep; SetRw(rep.ReworkPassesUsed); _pas=ap; _cyc=tc; LastErrorCode=_err.Text=""; _st.Text=$"Cycle PASS ({t.TemplateId})."; }
    } else { _rep=res.Envelope is { Type:"ERROR" }&&idOk&&rep!.Status!="OK"?rep:null; if (_rep!=null) SetRw(_rep.ReworkPassesUsed);
      Fail(Emp(res.ErrorCode)?(_rep?.InterventionCode??"AUTONOMY_FAILED"):res.ErrorCode,_rep?.Detail??res.Detail); }
    string ec=LastErrorCode, et=_err.Text??""; _=_dc.PollNow(); _=RefreshState(); if (ec!="") { LastErrorCode=ec; _err.Text=et; } Ru(); return _rep; }
  public static double ComputeDeviationPct(double d, double m) => AH.DevPct(d,m);
  public static bool CheckContextPinMatch(STR? tpl, STC? p, JO? r, out string rsn) => AH.PinMatch(tpl,p,r,out rsn);
  static bool Eq(string? a, string? b) => Ord.Equals(a,b);
  static Border C4(string h, params Control[] c) => U.Card(U.Col(4,[U.H(h,13),..c]));
  static TB Tx(string s, IBrush c, double sz) => T.MakeText(s,sz,c,FW.Bold,true);
  static TB Mn(string s, IBrush? c = null, double sz = 11) => U.Mono(s,c??T.TextPrimary,sz);
  static string Tr(double v) => F($"{v:+0.00;-0.00;0.00}");
  TP? Pk<TP>() where TP : class => _w.TechPackLoader.LoadedPacks.OfType<TP>().FirstOrDefault();
  void OnTplSel(int i) { if (!_sy&&_ts is not null&&i<_ts.Templates.Count&&SelectTemplate(_ts.Templates[i].TemplateId)&&!Eq(_sel!.WorkpieceFrameId,_ts.ContextPin.WorkpieceFrameId)) RefreshStateBg(); }
  string LatchRsn => !Emp(_ts?.BeadRejectReason)&&!Eq(_ts!.BeadRejectReason,"NONE")?_ts.BeadRejectReason
    :!Emp(_sn.Wave8?.BeadDefectReason)&&!Eq(_sn.Wave8!.BeadDefectReason,"NONE")?_sn.Wave8.BeadDefectReason:!Emp(_rep?.Detail)?_rep!.Detail:"BEAD_REJECT_LATCHED";
  bool CanRun=>_fr&&AH.SafeBnr(_dc)&&_ev.State==SB.SafeReady&&!_ev.MotionLocked&&_md is M.Auto or M.AutExt&&!AH.Dry(in _sn)&&AH.ServoOk(in _sn)
    &&!RS.IsBurstOrJobActive(_sn.Status,_sn.BurstStatus)&&_rl>=UR.Operator&&!IsBeadRejectLatched&&_sel is { Status:Frz } t&&DF.IsValidSha256(t.TemplateSha256)&&IsContextPinMatched;
  void SetRw(uint c) { _rw=c; VisionView.SetReworkPassesUsed(c); }
  void ClrTpl() { _ts=null; _sel=null; _raw.Clear(); _sy=true; _tplL.ItemsSource=Array.Empty<Control>(); _tplL.SelectedIndex=-1; _sy=false; SyncEnv(); if (_fr) Update3D(in _sn); }
  void OnRec(STS? d, JO? r, TS s2) {
    _sg++; _sn=s2; if (_rep?.BeadRejectLatched==true) _rep=null; if (d!=null) ApplySt(d,r); else ClrTpl(); SetRw(0); LastErrorCode=_err.Text=""; _st.Text="Latch cleared."; Ru(); }
  void ApplySt(STS? dto, JO? raw, string err="") {
    if (!_fr) return; if (dto==null) { ClrTpl(); Fail(Emp(err)?"INVALID_TEMPLATE_STATE":err); Ru(); return; }
    _ts=dto; _pas=dto.AutonomousPasses; _cyc=dto.TotalCycles; _raw.Clear();
    if (raw?["templates"] is JsonArray arr) foreach (var n in arr) if (n is JO o&&JStr(o["template_id"]) is {} id) _raw[id]=o;
    _sel=_sel!=null&&dto.Templates.FirstOrDefault(t=>Eq(t.TemplateId,_sel.TemplateId)) is {} k?k:dto.Templates.FirstOrDefault(t=>t.Status==Frz)??dto.Templates.FirstOrDefault();
    _sy=true; _tplL.ItemsSource=dto.Templates.Select(t=>{ bool ok=t.Status==Frz;
      var tb=T.MakeText($"{(ok?"✓":"🔒")} {t.TemplateId} [{t.Status}] r{t.SavedRevision}",11,ok?T.SafeGreen:T.TextMuted,ok?FW.Bold:FW.Normal,true); tb.Opacity=ok?1.0:0.48; return (Control)tb; }).ToList();
    _tplL.SelectedIndex=_sel==null?-1:dto.Templates.ToList().FindIndex(t=>Eq(t.TemplateId,_sel.TemplateId)); _sy=false; SyncEnv(); Ru(); }
  void SyncEnv()=>Pk<CobotVision6DTechPack>()?.SetPoseEnvelope(_fr&&_sel is {} t?AH.MkEnv(t):null);
  void Push3D(Scene3DFrameBuilder sb, ulong s, long t) { var g=sb.BuildDiffSnapshot(s,t); CompactViewport.SyncSceneGraph(in g); }
  void Clear3D() { _veil.IsVisible=true; Push3D(new(),0,0); SyncEnv(); }
  void Update3D(in TS s) { _veil.IsVisible=false; var sb=new Scene3DFrameBuilder(); AH.FillRobot(sb,in s,_sel); Push3D(sb,++_seq,Math.Max(1L,s.TimestampMs)); }
  void Fail(string c, string d="") { LastErrorCode=c; _err.Text=Emp(d)?c:$"{c}: {d}"; }
  ACR? FailN(string c, string d="") { Fail(c,d); Ru(); return null; }
  void Ru() {
    var (sg,fr,tm,wa,sb,wh)=(T.SafeGreen,T.FaultRed,T.TextMuted,T.WarningAmber,T.SubtleBg,Brushes.White);
    bool lat=IsBeadRejectLatched; _latB.IsVisible=lat; if (lat) _latT.Text=$"⛔ BEAD REJECT LATCHED — {LatchRsn} (T1 Expert)";
    _pasT.Text=_fr?$"Passes: {_pas} / {_cyc}":"Passes: — / —"; _refB.IsEnabled=_fr; _stpB.IsEnabled=true;
    _shaT.Text=!_fr||_sel==null?"TemplateSha256: —":$"[{_sel.Status}] SHA:{_sel.TemplateSha256}\nFlow:{_sel.SkillFlowCanonicalSha256}"; _shaT.Foreground=_fr&&_sel?.Status==Frz?sg:tm;
    var p=_fr?_ts?.ContextPin:null; string drf="OFFLINE_STALE"; JO? ro=_sel!=null&&_raw.TryGetValue(_sel.TemplateId,out var o)?o:null;
    IsContextPinMatched=_fr&&CheckContextPinMatch(_sel,p,ro,out drf); ContextDriftReason=_fr?drf:"OFFLINE_STALE";
    string ms=p!=null&&p.ActivePerceptionModelSha256.Length>12?p.ActivePerceptionModelSha256[..12]+"…":(p?.ActivePerceptionModelSha256??"");
    string p1=p==null?"":$"{p.RobotModelId} TCP:{p.TcpId}@{p.TcpRevision} F:{p.WorkpieceFrameId}@{p.WorkpieceFrameRevision} C:{p.SensorCalibrationId}@{p.SensorCalibRevision}";
    _pinT.Text=p==null?"ContextPin: OFFLINE / STALE (F058)":$"{p1}\nZ@{p.WorkspaceZonesRevision} P:{p.PayloadId}@{p.PayloadRevision}(Ver={p.PayloadVerified}) M:{ms}|{(IsContextPinMatched?"OK":drf)}";
    _pinT.Foreground=p==null?tm:IsContextPinMatched?sg:fr;
    for (int i=0; i<8; i++) { string st=_fr&&_rep is { Gates.Count:8 }?_rep.Gates[i]:Ne; bool p8=st=="PASS", f8=st=="FAIL";
      _gL[i].Background=p8?OkT:f8?fr:sb; _gL[i].BorderBrush=p8?sg:f8?fr:T.BorderLine;
      _gT[i].Foreground=f8?wh:p8?sg:tm; _gT[i].Text=f8&&!Emp(_rep?.InterventionCode)?$"{GL[i]}\nFAIL:{_rep!.InterventionCode}":$"{GL[i]}\n{st}"; }
    var d=_fr?_rep?.MeasuredPoseDelta:null; var e=_fr?_sel?.Envelope:null;
    double[] dv=d==null?[0,0,0,0,0,0]:[d.DxMm,d.DyMm,d.DzMm,d.DrollDeg,d.DpitchDeg,d.DyawDeg], mv=e==null?[0,0,0,0,0,0]:[e.DxMaxMm,e.DyMaxMm,e.DzMaxMm,e.DrollMaxDeg,e.DpitchMaxDeg,e.DyawMaxDeg];
    for (int i=0; i<6; i++) { double pct=d==null||e==null?0:ComputeDeviationPct(dv[i],mv[i]); _pB[i].Value=pct; _pB[i].Foreground=!_fr||d==null?tm:pct>=99.9?fr:pct>=80?wa:sg;
      _pT[i].Text=!_fr||e==null?$"{PL[i]}: —":d==null?F($"{PL[i]}:—/{mv[i]:0.#}"):F($"{PL[i]}:{dv[i]:+0.0;-0.0;0.0}/{mv[i]:0.#}({pct:F0}%)"); }
    _audT.Text=!_fr?"Trim:— RW:— Audit:—":_rep==null?$"Trim:—(|<=0.20|) RW:{_rw}/1 Audit:—"
      :F($"Trim:{Tr(_rep.AppliedWireFeedTrim)}/{Tr(_rep.AppliedVoltageTrim)}/{Tr(_rep.AppliedTravelSpeedTrim)} RW:{_rw}/1 Audit:{_rep.LogbookAuditUs:F1}µs Ts:{_rep.AuditTsNs}");
    _runB.IsEnabled=CanRun; _runB.Background=CanRun?sg:sb; _runB.Foreground=CanRun?wh:tm; }
}
