using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Media; using Avalonia.Threading; using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Autonomy; using RobotHmi.Cobot.Shell; using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.TechPacks;
using AH=AutonomyHelpers; using APE=AllowedPoseEnvelopeDto; using B=Button; using CF=ConnectionFreshnessState; using DC=Bridge.CobotDaemonClient;
using FW=FontWeight; using JO=JsonObject; using M=CellOperatingMode; using RS=RobotStatePopoverView; using SB=SafetyBannerState; using SH=CobotShellHost;
using ST=SeamTrackingSupervisionFormatter; using STD=SeamTrackingStateDto; using T=DesignSystem.PolyScopeXTokens; using TB=TextBlock;
using TH=TechPackUiHelpers; using TS=TelemetrySnapshotV11; using TSP=ITwoStepSafetyPrompt; using U=ApplicationLauncherView; using UR=HmiUserRole;
using W6=Workcell6dSupervisionFormatter; using W6D=Workcell6dStateDto; using W8=Wave8CellOpsStateDto;
public sealed class Vision6dAndBeadQaView : M4AppViewBase {
  const string RevC="REVIEW_BEAD_INSPECTION", Hec="hand_eye_corrupt", Dsc="DISCONNECTED", Stl="SCENE_STALE", Pid="proposal_id", Wpk="workpiece_frame_id";
  const string SimE="SIM_PRESET_FORBIDDEN_ON_HW", Rwc="REWORK_CAP_PROPOSAL", Rjd="REJECT_DEFECT", Irr="INVALID_REVIEW_RESPONSE", Dec="decision";
  const M T1=M.ManualT1; const UR Exp=UR.Expert; const CF OkF=CF.ConnectedFresh;
  public static readonly string[] BeadQaPresets=["iso5817_pass","underfill_rework","undercut_reject","cold_lap_reject"];
  static readonly string[] CadL=["CAD L","CAD W","CAD H"];
  readonly SH _host; readonly Func<CobotVision6DTechPack?> _pk; readonly Action<uint>? _onRw;
  readonly double[] _cad=[120,80,60]; readonly B[] _cadB=new B[3],_b;
  readonly Border _offB,_corB,_simP,_isoC,_cfP; readonly TB _heT,_psT,_mtT,_bdT,_trT,_cfT;
  readonly TextBox _wpB,_smB; readonly ComboBox _prC; readonly CheckBox _r3C,_cfC;
  bool _busy,_stP,_heC,_heK,_rig,_wOff,_pRw; string _bdg=SH.BadgeDisconnected,_lPid="",_pPid="";
  ulong _heRv,_sg; double _heRm,_heRt; uint _rwU; long _pGen; W6D? _w6; STD? _trk; APE? _env;
  public TextBox WorkpieceFrameBox=>_wpB; public TextBox SeamIdBox=>_smB; public ComboBox BeadQaPresetComboBox=>_prC;
  public Control SimParamsPanel=>_simP; public CheckBox Reviewed3dCheckBox=>_r3C;
  public Control BeadConfirmPanel=>_cfP; public CheckBox BeadConfirmCheckBox=>_cfC;
  public B BeadConfirmButton=>_b[10]; public B BeadConfirmCancelButton=>_b[11]; public B RefreshButton=>_b[0];
  public B Locate6dButton=>_b[1]; public B AcceptPoseButton=>_b[2]; public B RejectPoseButton=>_b[3];
  public B InspectBeadButton=>_b[4]; public B AcceptReworkButton=>_b[5]; public B RejectBeadButton=>_b[6];
  public B AckDefectButton=>_b[7]; public B OpenBeadRecoveryButton=>_b[8]; public B ResetSeamTrackingButton=>_b[9];
  public IReadOnlyList<B> CadDimensionButtons=>_cadB;
  public bool IsPerceptionOfflineVisible=>_offB.IsVisible; public bool IsHandEyeCorruptVisible=>_corB.IsVisible;
  public bool IsSimModeActive=>Bridge.CobotBackendAndCapabilities.IsSimBackendAllowed(_fr,_bdg,_dc?.BackendDisplayBadge,_host.BackendDisplayBadge,in _sn);
  public bool IsProposalSceneStale=>_stP; public bool IsRigidMatrixValid=>_rig;
  public string DisplayedHandEye=>_heT.Text??""; public string DisplayedPose=>_psT.Text??"";
  public string DisplayedMatrix=>_mtT.Text??""; public string DisplayedBeadQa=>_bdT.Text??"";
  public string DisplayedSeamTracking=>_trT.Text??""; public string DisplayedBeadCardClass { get; private set; }="NONE";
  public APE? ActivePoseEnvelope=>_env;
  public Vision6dAndBeadQaView(DC? dc, SH host, Func<Window?> w, Func<bool> cl, Func<CobotVision6DTechPack?> pk, Action openRec, Action<uint>? onRw = null) : base(dc,w,cl,null,"Offline.") {
    _host=host; _pk=pk; _onRw=onRw; Margin=new(8); var (at,wa,fr,wh)=(T.AmberTint,T.WarningAmber,T.FaultRed,Brushes.White);
    TB Mt(string s, IBrush c) => T.MakeText(s,11,c,FW.Bold,true); TB Mn(string s) => U.Mono(s,T.TextPrimary,11);
    _offB=U.Card(Mt("⚠ PERCEPTION_OFFLINE (F068)",T.AmberText),at,wa,vis:false); _corB=U.Card(Mt("⛔ hand_eye_corrupt",wh),fr,wh,vis:false);
    _b=[Bt("V6_0","Refresh",108,0,RefreshFromDaemonBg),Bt("V6_1","Locate 6D",114,1,()=>LocateWorkpiece6d()),Bt("V6_2","Accept Pose",128,3,()=>ReviewWorkpiecePose(true)),
      Bt("V6_3","Reject Pose",124,5,()=>ReviewWorkpiecePose(false)),Bt("V6_4","Inspect Bead",132,1,()=>InspectPostWeldBead()),Bt("V6_5","Accept Rework (<=1)",162,4,()=>BeginCf(true)),
      Bt("V6_6","Reject",86,5,()=>RejectBeadProposal()),Bt("V6_7","Ack Defect (T1)",134,5,()=>BeginCf(false)),Bt("V6_8","Open Recovery (M8-02)",174,5,openRec),
      Bt("V6_9","Reset Tracking",142,4,()=>ResetSeamTracking()),Bt("V6_A","Confirm 2-Step",138,1,()=>_=Bead2StepAsync(_pRw,null)),Bt("V6_B","Cancel",90,0,CloseConfirm)];
    _b[7].Background=_b[8].Background=fr; _b[7].Foreground=_b[8].Foreground=wh;
    _wpB=U.Box("V6Wp","workpiece",152,64); _wpB.Text="workpiece"; _smB=U.Box("V6Sm","weld_seam_01",152,64); _smB.Text="weld_seam_01";
    for (int i=0; i<3; i++) { int ix=i; _cadB[i]=U.Btn($"V6C{i}",CadL[i],116,48,()=>OpenCad(ix),T.SurfaceBg,T.TextPrimary); }
    CheckBox Chk(string n, string l, double h) { var c=new CheckBox{Name=n,MinHeight=h,IsChecked=false,Content=T.MakeText(l,11,T.TextPrimary,FW.SemiBold,true)}; c.IsCheckedChanged+=(_,_)=>Ru(); return c; }
    _r3C=Chk("V6R3","Reviewed 3D pose",44); _cfC=Chk("V6Cf","Confirm T1 Expert Bead QA",48);
    _cfT=U.Mono("2-Step Confirm",T.AmberText,11); _cfP=U.Card(U.Col(4,_cfT,_cfC,Wp(_b[10],_b[11])),at,wa,vis:false);
    _prC=new(){Name="V6Pr",ItemsSource=BeadQaPresets,SelectedIndex=0,MinHeight=44,Width=172};
    _simP=U.Card(Wp(Mt("[SIM ONLY] bead_qa_preset:",T.AmberText),_prC),at,wa,vis:false);
    _heT=Mn("Hand-Eye: —"); _psT=Mn("6D Pose: —"); _mtT=U.Mono("SO(3): —",T.TextMuted,11); _bdT=Mn("ISO 5817: —"); _isoC=U.Card(_bdT,T.SubtleBg,T.BorderLine); _trT=Mn(ST.UnknownReadout);
    Content=new ScrollViewer{Content=U.Col(6,U.Card(Wp(U.H("Vision 6D & Post-Weld Bead QA",15),_b[0])),_offB,_corB,_st,_err,C6("Hand-Eye",_heT),
      C6("6D Pose",Wp(_wpB,_cadB[0],_cadB[1],_cadB[2],_b[1]),_psT,_mtT,_r3C,Wp(_b[2],_b[3])),
      C6("Bead QA (ISO 5817)",Wp(_smB,_b[4]),_simP,_isoC,Wp(_b[5],_b[6],_b[7],_b[8]),_cfP),C6("Seam Tracking",_trT,_b[9]))}; Ru(); }
  public void SetReworkPassesUsed(uint count) { _rwU=count; Ru(); }
  public bool SetCadDimensionMm(int i, double v) { if (i is <0 or >2||!Fin(v)||v is <20 or >1000) return Er("INVALID_LOCATE_ARGS"); _cad[i]=v; Ru(); return true; }
  public bool SetSimulationBeadQaPreset(string p) => !IsSimModeActive?Er(SimE):!BeadQaPresets.Contains(p,Ord)?Er("INVALID_BEAD_QA_PRESET"):Done($"SIM:{(_prC.SelectedItem=p)}");
  public bool BeginBeadReworkConfirm() => BeginCf(true); public bool BeginBeadDefectConfirm() => BeginCf(false);
  public void CloseConfirm() { var d=Dispatcher.UIThread; if (!d.CheckAccess()) { d.Post(CloseConfirm); return; } _pGen++; _pPid=""; _cfC.IsChecked=false; _cfP.IsVisible=false; Ru(); }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TS sn, string? bdg=null) {
    UpdateLive(ev,md,rl,conn,in sn); _bdg=bdg??_dc?.BackendDisplayBadge??_host.BackendDisplayBadge;
    if (!_fr) { _sg++; CloseActiveKeypad(); CloseConfirm(); _w6=null; _trk=null; _heC=_heK=_stP=_rig=_wOff=false; _heRv=0; _heRm=_heRt=_rwU=0; _lPid=""; _r3C.IsChecked=false; ClrEnv(); _st.Text="Offline."; }
    else { if (!IsSimModeActive) _prC.SelectedIndex=0; bool off=sn.Wave8 is { Configured:true, PerceptionOnline:false };
      if (_wOff&&!off&&_w6 is { PerceptionOnline:false }) RefreshFromDaemonBg(); _wOff=off;
      if (_cfP.IsVisible&&!_busy&&(_md!=T1||_rl<Exp||!AH.NoE(in sn)||!Eq(sn.Wave8?.BeadProposalId,_pPid))) CloseConfirm(); } Ru(); }
  public void RefreshFromDaemonBg() { ulong g=_sg; PollBg(_dc,_pl,_cl,()=>TH.FetchVision(_dc!),r=>{ if (g==_sg) ApplyF(r.W6,r.He,r.Trk); }); }
  public bool RefreshFromDaemon() { if (!Con) return false; _sg++; var r=TH.FetchVision(_dc!); ApplyF(r.W6,r.He,r.Trk); return r.W6!=null||r.He!=null||r.Trk!=null; }
  public bool LocateWorkpiece6d() {
    string wpf=Tx(_wpB); if (!W6.IsValidLocate6dArgs(wpf,_cad[0],_cad[1],_cad[2],.10)) return Er("INVALID_LOCATE_ARGS"); if (!VisReady()) return false;
    var pl=new JO{[Wpk]=wpf,["cad_length_mm"]=_cad[0],["cad_width_mm"]=_cad[1],["cad_height_mm"]=_cad[2]}; if (IsSimModeActive) pl["specular_outlier_ratio"]=.10;
    if (!Cmd("LOCATE_WORKPIECE_6D",pl,out _)) return false; _stP=false; _r3C.IsChecked=false; _=RefreshFromDaemon(); SyncPoseEnv(); return Done($"Located '{wpf}'."); }
  public bool ReviewWorkpiecePose(bool acc) {
    if (!Con) return Er(Dsc); if (_w6 is not { HasPoseProposal:true } w6||Blank(w6.PoseProposalId)) return Er("NO_POSE_PROPOSAL");
    if (acc&&(HeCor||_stP||w6.LastCollisionVerdict==Stl||!_rig||!Ch(_r3C)||!SafeOk||_bz))
      return Er(HeCor?Hec:_stP||w6.LastCollisionVerdict==Stl?Stl:!_rig?"INVALID_RIGID_MATRIX":!Ch(_r3C)?"REVIEW_3D_REQUIRED":_bz?"BUSY":"SAFETY_MOTION_LOCKED",_ev.Reason);
    var r=_dc!.SendCommand("REVIEW_WORKPIECE_POSE",new(){[Pid]=w6.PoseProposalId,[Dec]=acc?"accept":"reject"});
    if (!r.Ok) { if (r.ErrorCode is "PREFLIGHT_STALE" or Stl||r.Detail.ToUpperInvariant().Contains("STALE")) { _sg++; _stP=true; ClrEnv(); } return Er(r.ErrorCode,r.Detail); }
    _r3C.IsChecked=false; if (!acc) ClrEnv(); _=RefreshFromDaemon(); return Done(acc?"OK.":"No."); }
  public bool InspectPostWeldBead(string? simOv=null) {
    string wpf=Tx(_wpB), sid=Tx(_smB); if (!SafeNonBase(wpf)||!ScanSupervisionFormatter.IsSafeNonBaseId(sid,true)) return Er("INVALID_INSPECT_ARGS");
    if (simOv!=null&&!IsSimModeActive) return Er(SimE); if (!VisReady()) return false;
    var pl=new JO{[Wpk]=wpf,["seam_id"]=sid,["station_count"]=7,["seam_length_mm"]=120.0};
    if (IsSimModeActive) { string pr=simOv??(_prC.SelectedItem as string??BeadQaPresets[0]);
      if (!BeadQaPresets.Contains(pr,Ord)) return Er("INVALID_BEAD_QA_PRESET"); pl["bead_preset"]=pr; pl["spatter_outlier_ratio"]=.10; pl["noise_sigma_mm"]=.03; }
    if (!Cmd("INSPECT_POSTWELD_BEAD",pl,out _)) return false; CloseConfirm(); _=_dc!.PollNow(); return Done("Inspected."); }
  public Task<bool> AcceptBeadReworkAsync(TSP? ov=null)=>Bead2StepAsync(true,ov); public Task<bool> AckBeadDefectAsync(TSP? ov=null)=>Bead2StepAsync(false,ov);
  public bool RejectBeadProposal() {
    if (!Con||_sn.Wave8 is not { HasBeadProposal:true } w8||Blank(w8.BeadProposalId)) return Er("NO_BEAD_PROPOSAL");
    if (!Cmd(RevC,new(){[Pid]=w8.BeadProposalId,[Dec]="reject"},out var r)) return false;
    if (!AH.BeadRevOk(r.Envelope,w8.BeadProposalId,"reject")) return Er(Irr); CloseConfirm(); _=_dc!.PollNow(); return Done("Rejected."); }
  public bool ResetSeamTracking() {
    if (!Con||!Cmd("RESET_SEAM_TRACKING",null,out var r)) return !Con&&Er(Dsc);
    _sg++; if (IpcCodec.TryReadSeamTrackingState(r.Envelope?.Payload) is {} st) _trk=st; else _=RefreshFromDaemon(); return Done("Reset."); }
  public static bool IsTrimWithin20Pct(W8? w8)=>AH.IsTrim20(w8);
  bool BeginCf(bool rw) {
    var w8=_fr?_sn.Wave8:null; string pid=w8?.BeadProposalId??""; if (!PreOk(rw,w8,pid,_md,_rl,AH.NoE(in _sn),SafeOk&&!_bz)) return false;
    _pGen++; _pRw=rw; _pPid=pid; _cfC.IsChecked=false; _cfP.IsVisible=true; _cfT.Text="2-Step "+Sum(rw,pid,w8!); Clr(); Ru(); return true; }
  bool PreOk(bool rw, W8? w8, string pid, M md, UR rl, bool noE, bool sf)=>!Con?Er(Dsc):!noE?Er("ESTOP_ACTIVE")
    :rw?(HeCor?Er(Hec):_rwU>=1?Er("REWORK_BUDGET_EXHAUSTED"):!RwProp(w8)||Blank(pid)?Er("NO_REWORK_PROPOSAL"):!AH.IsTrim20(w8)?Er("TRIM_EXCEEDS_20PCT"):!sf?Er(_bz?"BUSY":"SAFETY_MOTION_LOCKED",_ev.Reason):MOk(md,rl))
    :(w8 is not { BeadRejectLatched:true }||Blank(pid)?Er("NO_DEFECT_LATCH"):MOk(md,rl));
  bool MOk(M md, UR rl)=>md!=T1?Er("T1_MODE_REQUIRED"):rl<Exp?Er("INSUFFICIENT_ROLE"):true;
  bool BnrOk=>AH.SafeBnr(_dc);
  bool RwOk(W8? w)=>_rwU<1&&!HeCor&&RwProp(w)&&AH.IsTrim20(w);
  async Task<bool> Bead2StepAsync(bool rw, TSP? ov) {
    if (_busy) return Er("REVIEW_IN_PROGRESS"); if (!Con) return Er(Dsc); var dc=_dc!;
    var s0=dc.LastSnapshot; if (s0.Freshness!=OkF) return Er(Dsc);
    var w8=s0.Wave8??_sn.Wave8; string pid=w8?.BeadProposalId??""; var r0=AH.Wr(in s0,_rl);
    if (!PreOk(rw,w8,pid,_md==T1&&s0.OperatingMode==T1?T1:M.Auto,r0<_rl?r0:_rl,AH.NoE(in s0),SafeOk&&!_bz&&BnrOk)) return false;
    bool uPin=ov==null&&_host.UsesDefaultSafetyPrompt; long ep=dc.SessionEpoch, pg=_pGen;
    bool PinOk()=>_cfP.IsVisible&&Ch(_cfC)&&_pRw==rw&&Eq(_pPid,pid)&&!Blank(_pPid)&&_pGen==pg;
    _busy=true; Ru();
    try {
      var v=await AH.Prompt(_host,ov,uPin&&PinOk()).RequestConfirmationAsync(new(RevC,rw?"Accept Rework":"Ack Defect",Sum(rw,pid,w8!),Exp,true,true),s0.OperatingMode,r0);
      if (!v.Approved||!v.OperatorConfirmedCheckmark) return Er(Blank(v.Reason)?(rw?"REWORK_BLOCKED":"ACK_BLOCKED"):v.Reason);
      var s1=dc.PollNow(); var nw8=s1.Wave8; if (!dc.IsConnected||dc.SessionEpoch!=ep||s1.Freshness!=OkF) return Er(Dsc);
      bool bad=!AH.NoE(in s1)||_md!=T1||s1.OperatingMode!=T1||_rl<Exp||AH.Wr(in s1,_rl)<Exp||(uPin&&!PinOk())||nw8?.BeadProposalId!=pid
        ||(rw?(!RwOk(nw8)||!BnrOk||RS.IsBurstOrJobActive(s1.Status,s1.BurstStatus)):nw8 is not { BeadRejectLatched:true });
      if (bad) return Er("TOCTOU_ABORTED");
      string dec=rw?"accept":"ack_defect"; var pl=new JO{[Pid]=pid,[Dec]=dec}; if (!rw) pl["operator_confirmed"]=true;
      if (!Cmd(RevC,pl,out var r)) return false; if (!AH.BeadRevOk(r.Envelope,pid,dec)) return Er(Irr);
      var s2=dc.PollNow(); var w2=s2.Wave8; if (!rw) { if (!dc.IsConnected||s2.Freshness!=OkF) return Er(Dsc);
        if (w2 is not { Configured:true, BeadRejectLatched:false }) return Er(w2?.BeadRejectLatched==true?"LATCH_STILL_ACTIVE":"LATCH_VERIFY_UNAVAILABLE"); }
      CloseConfirm(); if (rw) { _rwU++; _onRw?.Invoke(_rwU); } return Done(rw?$"RW({_rwU}/1).":"Acked.");
    } catch (Exception ex) { return Er("REVIEW_ERROR",ex.Message); } finally { _busy=false; Ru(); } }
  bool Cmd(string t, JO? p, out Bridge.CobotCommandResult r) { r=_dc!.SendCommand(t,p); return r.Ok||Er(r.ErrorCode,r.Detail); }
  static bool Eq(string? a, string? b)=>Ord.Equals(a,b); static bool Ch(CheckBox c)=>c.IsChecked==true;
  static string Tx(TextBox b)=>(b.Text??"").Trim(); static Border C6(string h, params Control[] c)=>U.Card(U.Col(6,[U.H(h,13),..c]));
  static string Sum(bool rw, string p, W8 w)=>rw?F($"RW {p} {w.BeadTravelTrimRatio:F2}/{w.BeadWireTrimRatio:F2}"):$"Ack {p}: {w.BeadDefectReason}";
  static bool RwProp(W8? w)=>w is { HasBeadProposal:true, BeadQualityClass:Rwc, BeadReworkPermitted:true, BeadRejectLatched:false };
  static bool PoseRig(W6D? s)=>s!=null&&(s.HasPoseProposal||s.PoseReviewStatus=="accepted")&&W6.IsValidRigid16(s.TBaseWorkpiece);
  void OpenCad(int i)=>OpenKp(new(CadL[i],"mm",_cad[i],20,1000),d=>{if(d.ConfirmedValue is {} v&&d.UnitLabel=="mm") SetCadDimensionMm(i,v);},()=>_fr&&!_bz);
  bool Con=>_fr&&_dc is { IsConnected:true }; bool SafeOk=>Con&&_ev.State==SB.SafeReady&&!_ev.MotionLocked;
  bool PercOn=>(_sn.Wave8 is { Configured:true }||_w6!=null)&&!(_sn.Wave8 is { Configured:true, PerceptionOnline:false })&&(_w6?.PerceptionOnline??true);
  bool HeCor=>_heC||(_w6?.HandEyeCorrupt??false);
  bool VisReady()=>!Con?Er(Dsc):!PercOn?Er("PERCEPTION_OFFLINE"):HeCor?Er(Hec):(SafeOk&&!_bz)||Er("SAFETY_MOTION_LOCKED",_ev.Reason);
  void ApplyF(W6D? w6, JO? he, STD? trk) {
    if (!_fr) return; if (w6==null) { _w6=null; _lPid=""; _stP=false; _r3C.IsChecked=false; if (he==null) _heK=false; Err("WORKCELL_6D_UNAVAILABLE"); }
    else { _w6=w6; if (w6.LastCollisionVerdict==Stl) _stP=true; else if (!Eq(w6.PoseProposalId,_lPid)) { _stP=false; _r3C.IsChecked=false; } _lPid=w6.PoseProposalId; }
    if (he!=null) TH.ReadHe(he,ref _heC,ref _heK,ref _heRv,ref _heRm,ref _heRt); if (trk!=null) _trk=trk; SyncPoseEnv(); Ru(); }
  void SyncPoseEnv() { if (_fr&&!HeCor&&!_stP&&PoseRig(_w6)&&TH.TryBuildEnv(_w6!.WorkpieceFrameId,_w6.TBaseWorkpiece,_cad) is {} e) { _env=e; _pk()?.SetPoseEnvelope(e); return; } ClrEnv(); }
  void ClrEnv() { _env=null; _pk()?.SetPoseEnvelope(null); } bool Done(string m) { Ok(m); Ru(); return true; } bool Er(string c, string d="") { Err(c,d); Ru(); return false; }
  void Ru() {
    var (sg,fr,tm)=(T.SafeGreen,T.FaultRed,T.TextMuted); bool po=PercOn, cor=HeCor, sim=IsSimModeActive, t1e=_md==T1&&_rl>=Exp&&AH.NoE(in _sn), ok=SafeOk&&!_bz, vis=ok&&po&&!cor; var w6=_w6;
    _offB.IsVisible=_fr&&!po; _corB.IsVisible=_fr&&cor; _simP.IsVisible=sim; _prC.IsEnabled=sim; _b[0].IsEnabled=_b[9].IsEnabled=_fr; En(_fr&&!_bz,_wpB,_smB);
    for (int i=0; i<3; i++) { TH.SetBtn(_cadB[i],F($"{CadL[i]}:{_cad[i]:F0}mm ✎")); _cadB[i].IsEnabled=_fr&&!_bz; }
    (_heT.Text,_psT.Text)=TH.FmtVis(_fr,po,cor,_heK,w6,_heRv,_heRm,_heRt,_stP);
    bool hp=_fr&&w6?.HasPoseProposal==true; _rig=_fr&&PoseRig(w6);
    (_mtT.Text,_mtT.Foreground)=_rig?(TH.FmtMat(w6!.TBaseWorkpiece),sg):(hp?"INVALID_RIGID_MATRIX":"SO(3): —",hp?fr:tm);
    _b[1].IsEnabled=vis; _r3C.IsEnabled=hp&&!_stP&&!cor; _b[3].IsEnabled=_fr&&hp; _b[2].IsEnabled=ok&&hp&&!cor&&!_stP&&w6?.LastCollisionVerdict!=Stl&&_rig&&Ch(_r3C);
    var w8=_fr?_sn.Wave8:null; string qc=w8?.BeadQualityClass??"NONE"; DisplayedBeadCardClass=qc; bool bl=w8?.BeadRejectLatched==true;
    (_isoC.Background,_isoC.BorderBrush)=qc switch{"PASS_QUALITY"=>(T.Brush(0xDC,0xFC,0xE7),sg),Rwc=>(T.AmberTint,T.WarningAmber),Rjd=>(T.ErrorTint,fr),_=>(T.SubtleBg,T.BorderLine)};
    _bdT.Text=TH.IsoLine(w8,_rwU); _b[4].IsEnabled=vis&&!bl; _b[6].IsEnabled=_fr&&w8?.HasBeadProposal==true&&!bl;
    bool rwOk=!_busy&&ok&&t1e&&RwOk(w8), adOk=!_busy&&_fr&&t1e&&bl&&!Blank(w8!.BeadProposalId);
    _b[5].IsEnabled=rwOk; _b[7].IsEnabled=adOk; _b[10].IsEnabled=_cfP.IsVisible&&Ch(_cfC)&&(_pRw?rwOk:adOk); _b[8].IsVisible=_fr&&(bl||qc==Rjd);
    _trT.Text=!_fr||_trk==null?ST.UnknownReadout:$"{ST.FormatReadout(true,_trk)} Env={_trk.ClampedEnvelope} 20%={_trk.Clamped20Pct}"; }
}
