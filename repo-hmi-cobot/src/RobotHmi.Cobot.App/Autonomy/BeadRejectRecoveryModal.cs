using System.Text.Json; using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.Shell; using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.Autonomy;
using AH = AutonomyHelpers; using B = Button; using BA = BoundedAutonomyCodec; using CF = ConnectionFreshnessState; using DC = CobotDaemonClient;
using EAR = ExternalAxisRole; using FW = FontWeight; using JMK = JointMotionKind; using JO = JsonObject; using M = CellOperatingMode;
using STR = SkillTemplateRecordDto; using STS = SkillTemplateStateDto; using T = DesignSystem.PolyScopeXTokens; using TB = TextBlock;
using TS = TelemetrySnapshotV11; using TSP = ITwoStepSafetyPrompt; using U = ApplicationLauncherView; using UR = HmiUserRole;
public sealed class BeadRejectRecoveryModal : UserControl {
  internal const string CmdAck="ACK_AUTONOMY_BEAD_REJECT", TplCmd="GET_SKILL_TEMPLATE_STATE";
  const string Dsc="DISCONNECTED", Lsa="LATCH_STILL_ACTIVE", Lvu="LATCH_VERIFY_UNAVAILABLE", Its="INVALID_TEMPLATE_STATE", Iar="INVALID_ACK_RESPONSE", Ad="ack_defect", Uns="UNSUPPORTED_COMMAND";
  const M T1=M.ManualT1; const UR Exp=UR.Expert; const CF OkF=CF.ConnectedFresh; static readonly IBrush RedOrg=T.Brush(0xC2,0x41,0x0C), DimBg=new SolidColorBrush(Color.FromArgb(180,15,23,42));
  readonly DC? _dc; readonly CobotShellHost _host; readonly Action<STS?,JO?,TS>? _onRec;
  readonly TB _rsn,_rw,_sm,_gd,_er; readonly CheckBox _c1,_c2; readonly B _rstB,_canB;
  bool _fr,_busy; long _og; M _md=T1; UR _rl=UR.Operator; TS _sn; uint _rwU; string _r0="BEAD_REJECT_LATCHED",_s0="—",_wpf="";
  public bool IsOpen=>IsVisible; public CheckBox VisualInspectionCheckBox=>_c1; public CheckBox OperatorResetCheckBox=>_c2;
  public B ResetLatchButton=>_rstB; public B CancelButton=>_canB; public string LastErrorCode { get; private set; }="";
  public string DisplayedReason=>_rsn.Text??""; public string DisplayedReworkText=>_rw.Text??""; public string DisplayedSeamId=>_sm.Text??"";
  public string DisplayedGuidance=>_gd.Text??""; public string DisplayedError=>_er.Text??"";
  public BeadRejectRecoveryModal(DC? dc, CobotShellHost host, Action<STS?,JO?,TS>? onRec=null) {
    _dc=dc; _host=host??throw new ArgumentNullException(nameof(host)); _onRec=onRec; IsVisible=false; var fr=T.FaultRed;
    _rsn=U.Mono("BeadRejectReason: —",fr,12); _rw=U.Mono("ReworkPassesUsed: 0 / 1",T.TextPrimary,12); _sm=U.Mono("SeamId: —",T.TextPrimary,12);
    _gd=T.MakeText("",11,T.AmberText,FW.SemiBold,true); _er=T.MakeText("",11,fr,FW.Bold,true);
    _c1=MkChk("BeadVisualInspectChk","Đã kiểm tra trực quan mối hàn lỗi trên phôi"); _c2=MkChk("BeadOperatorResetChk","Xác nhận đặt lại chốt khóa lỗi để tiếp tục");
    _rstB=U.Btn("ResetBeadRejectLatchBtn","Reset Bead Reject Latch",220,52,()=>_=ResetLatchAsync(),RedOrg,Brushes.White); _canB=U.Btn("CancelBeadRecoveryBtn","Cancel",110,52,Close);
    var card=U.Card(U.Col(8,T.MakeText("BEAD REJECT LATCH — 2-STEP T1 EXPERT RECOVERY",15,fr,FW.Bold,true),U.Card(U.Col(4,_rsn,_rw,_sm),T.ErrorTint,fr),_c1,_c2,_gd,_er,U.Row(12,_canB,_rstB)),T.SurfaceBg,fr);
    card.MaxWidth=640; card.Padding=new(16); card.HorizontalAlignment=HorizontalAlignment.Center; card.VerticalAlignment=VerticalAlignment.Center;
    Content=new Border{Name="BeadRejectRecoveryBackdrop",Background=DimBg,Child=card}; Ru(); }
  public void Open(string? rsn, uint rw, string? sm, string? wpf=null) {
    _og++; _r0=Emp(rsn)?"BEAD_REJECT_LATCHED":rsn!.Trim(); _rwU=rw; _s0=Emp(sm)?"—":sm!.Trim(); if (!Emp(wpf)) _wpf=wpf!.Trim();
    Unchk(); LastErrorCode=_er.Text=""; Sync(); IsVisible=true; Ru(); }
  public void Close() { if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(Close); return; } _og++; Unchk(); _er.Text=""; IsVisible=false; Ru(); }
  public void ApplyLive(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TS sn, string? rsn=null, uint? rw=null, string? sm=null, string? wpf=null) {
    _fr=IsFresh(conn,ev,in sn); _md=md; _rl=rl; _sn=sn; if (!Emp(wpf)) _wpf=wpf!.Trim(); if (!_fr) { Unchk(); _wpf=""; }
    if (IsVisible) { if (!Emp(rsn)) _r0=rsn!.Trim(); if (rw is {} u) _rwU=u; if (!Emp(sm)) _s0=sm!.Trim(); Sync(); } Ru(); }
  public async Task<bool> ResetLatchAsync(TSP? ov=null) {
    if (_busy) return Fail("RECOVERY_IN_PROGRESS"); if (!IsVisible) return Fail("MODAL_CLOSED");
    if (!_fr||_dc is not { IsConnected:true }) return Fail(Dsc,"offline");
    var s0=_dc.LastSnapshot; var r0=AH.Wr(in s0,_rl);
    if (s0.Freshness!=OkF) return Fail(Dsc); if (!AH.NoE(in s0)) return Fail("ESTOP_ACTIVE");
    if (_md!=T1||s0.OperatingMode!=T1) return Fail("T1_MODE_REQUIRED","t1");
    if (_rl<Exp||r0<Exp) return Fail("INSUFFICIENT_ROLE","expert"); if (!Both) return Fail("CHECKMARK_REQUIRED","both");
    long ep=_dc.SessionEpoch, og=_og; _busy=true; Ru();
    bool OkR(CobotCommandResult r)=>r.Ok||Fail(Emp(r.ErrorCode)?"ACK_FAILED":r.ErrorCode,r.Detail);
    try {
      var v=await AH.Prompt(_host,ov,IsVisible&&Both).RequestConfirmationAsync(new(CmdAck,"Reset Bead Reject Latch",$"R:{_r0}|S:{_s0}|RW:{_rwU}/1",Exp,true,true),s0.OperatingMode,r0);
      if (!v.Approved||!v.OperatorConfirmedCheckmark) return Fail(Emp(v.Reason)?"ACK_BLOCKED":v.Reason);
      var s1=_dc.PollNow(); var r1=AH.Wr(in s1,_rl);
      if (!_dc.IsConnected||_dc.SessionEpoch!=ep||s1.Freshness!=OkF) return Fail(Dsc,"lost");
      if (!IsVisible||_og!=og||_md!=T1||s1.OperatingMode!=T1||_rl<Exp||r1<Exp||!AH.NoE(in s1)||!Both) return Fail("TOCTOU_ABORTED","changed");
      if (s1.Wave8 is not { Configured:true } w1) return Fail(Lvu);
      var (d1,_,er1)=AH.FetchTpl(_dc,_wpf); bool sup=er1!=Uns;
      if (er1!=""&&sup) return Fail(er1); if (sup&&d1==null) return Fail(Its);
      bool wL=w1.BeadRejectLatched, aL=d1?.BeadRejectLatched==true; if (!wL&&!aL) return Fail("NO_DEFECT_LATCH");
      if (wL) { var pid=w1.BeadProposalId; if (Emp(pid)) return Fail("NO_DEFECT_PROPOSAL");
        var wr=_dc.SendCommand("REVIEW_BEAD_INSPECTION",new(){["proposal_id"]=pid,["decision"]=Ad,["operator_confirmed"]=true});
        if (!OkR(wr)) return false; if (!AH.BeadRevOk(wr.Envelope,pid,Ad)) return Fail(Iar); }
      if (aL) { var res=_dc.SendCommand(CmdAck,new(){["visual_inspection_confirmed"]=true,["operator_reset_confirmed"]=true});
        if (!OkR(res)) return false; if (res.Envelope is not { Type:"AUTONOMY_BEAD_REJECT_ACKED" } re) return Fail(Iar);
        if (re.Payload["bead_reject_latched"] is not JsonValue bv||!bv.TryGetValue(out bool st)||st) return Fail(Lsa); }
      var s2=_dc.PollNow(); if (!_dc.IsConnected||_dc.SessionEpoch!=ep||s2.Freshness!=OkF) return Fail(Dsc,"verify");
      var w2=s2.Wave8; if (w2 is not { Configured:true, BeadRejectLatched:false }) return Fail(w2?.BeadRejectLatched==true?Lsa:Lvu);
      if (!sup) _onRec?.Invoke(null,null,s2);
      else { var (d2,raw2,er2)=AH.FetchTpl(_dc,_wpf); if (er2!="") return Fail(er2==Uns?Lvu:er2);
        if (d2==null) return Fail(Its); if (d2.BeadRejectLatched) return Fail(Lsa); _onRec?.Invoke(d2,raw2,s2); }
      LastErrorCode=""; Close(); return true;
    } catch (Exception ex) { return Fail("ACK_ERROR",ex.Message); } finally { _busy=false; Ru(); } }
  bool Both=>_c1.IsChecked==true&&_c2.IsChecked==true; void Unchk()=>_c1.IsChecked=_c2.IsChecked=false;
  CheckBox MkChk(string n, string t) { var c=new CheckBox{Name=n,MinHeight=52,IsChecked=false,Content=T.MakeText(t,12,T.TextPrimary,FW.SemiBold,true)}; c.IsCheckedChanged+=(_,_)=>Ru(); return c; }
  void Sync() { _rsn.Text=$"BeadRejectReason: {_r0}"; _rw.Text=$"ReworkPassesUsed: {_rwU} / 1"; _sm.Text=$"SeamId: {_s0}"; } bool Fail(string c, string d="") { LastErrorCode=c; _er.Text=Emp(d)?c:$"{c}: {d}"; return false; }
  void Ru() { bool noE=AH.NoE(in _sn); _rstB.IsEnabled=!_busy&&_fr&&_md==T1&&_rl>=Exp&&noE&&Both;
    _gd.Text=!_fr?"DISCONNECTED / STALE — Fail-Closed.":!noE?"E-STOP active.":_md!=T1||_rl<Exp?"Switch to MANUAL_T1 & Expert.":!Both?"Check both confirmations.":"Ready for T1 Expert reset."; }
}
internal static class AutonomyHelpers {
  const string Drf="TEMPLATE_CONTEXT_DRIFT:", Tpl=BeadRejectRecoveryModal.TplCmd, Wk="workpiece_frame_id", StT="SKILL_TEMPLATE_STATE", Frz="APPROVED_FROZEN";
  internal static bool NoE(in TS s)=>s.IoState is { Configured:true, EstopActive:false }; internal static bool SafeBnr(DC? d)=>d is { IsConnected:true, LastSafetyBanner:{ State:SafetyBannerState.SafeReady, MotionLocked:false } };
  internal static bool IsTrim20(Wave8CellOpsStateDto? w)=>w!=null&&double.IsFinite(w.BeadTravelTrimRatio+w.BeadWireTrimRatio)&&Math.Abs(w.BeadTravelTrimRatio)<=.20+1e-9&&Math.Abs(w.BeadWireTrimRatio)<=.20+1e-9;
  internal static bool BeadRevOk(IpcEnvelopeDto? e, string pid, string dec)=>e is { Type:"BEAD_INSPECTION_REVIEWED" }&&Ord.Equals(JStr(e.Payload["proposal_id"]),pid)&&Ord.Equals(JStr(e.Payload["decision"]),dec);
  internal static bool Dry(in TS s)=>s.BurstStatus?.BurstDryRun==true||s.WeldState?.DryRun==true||s.BurstWeldState?.DryRun==true;
  internal static bool ServoOk(in TS s)=>s.Wave8 is not { Configured:true, Cia402Armed:true, Cia402OperationEnabled:false }&&NoE(in s)
    &&s.IoState is { DriveFaultActive:false, DriveFaultLatched:false, DriveFaultPinActive:false }&&s.Status is { Configured:true, IsHomed:true };
  internal static UR Wr(in TS s, UR fb)=>s.BurstStatus is {} b?HmiUserRoleMapper.FromWire(b.UserRole):fb;
  internal static TSP Prompt(CobotShellHost h, TSP? ov, bool uiOk)=>ov??(h.UsesDefaultSafetyPrompt&&uiOk?new FailClosedTwoStepSafetyPrompt((_,_)=>new((true,true))):h.SafetyPrompt);
  internal static ulong? ReadU64(JsonNode? n)=>n is JsonValue j?(j.TryGetValue(out JsonElement e)?(e.ValueKind==JsonValueKind.Number&&e.TryGetUInt64(out ulong eu)?eu:null)
    :j.TryGetValue(out ulong u)?u:j.TryGetValue(out uint ui)?ui:j.TryGetValue(out long l)&&l>=0?(ulong)l:j.TryGetValue(out int i)&&i>=0?(ulong)i:null):null;
  static string? Ms(JO r, string k, string v, string t)=>JStr(r[k]) is {} s&&Ord.Equals(s,v)?null:t;
  static string? Mu(JO r, string k, ulong v, string t)=>ReadU64(r[k]) is >0UL and var u&&u==v?null:t;
  internal static double DevPct(double d, double m)=>(!double.IsFinite(d)||!double.IsFinite(m)||m<0)?100.0:m<=1e-9?(Math.Abs(d)<=1e-9?0.0:100.0):Math.Clamp(Math.Abs(d)/m*100.0,0.0,100.0);
  internal static bool PinMatch(STR? tpl, SkillTemplateContextPinDto? p, JO? r, out string rsn) {
    string? h=p?.ActivePerceptionModelSha256, d=tpl==null||p==null?"CONTEXT_UNKNOWN":!p.PayloadVerified?"PAYLOAD_UNVERIFIED"
      :!Ord.Equals(tpl.WorkpieceFrameId,p.WorkpieceFrameId)?Drf+"workpiece_frame"
      :!DataFlywheelFormatter.IsValidSha256(h!)||!tpl.ApprovedPerceptionModelHashes.Contains(h!,Ord)?Drf+"model_hash":r==null?Drf+"manifest_pins_missing"
      :(Ms(r,"robot_model_id",p.RobotModelId,"robot")??Ms(r,"tcp_id",p.TcpId,"tcp")??Ms(r,"sensor_calibration_id",p.SensorCalibrationId,"sensor")??Ms(r,"payload_id",p.PayloadId,"payload")
        ??Mu(r,"tcp_revision",p.TcpRevision,"tcp_rev")??Mu(r,"workpiece_frame_revision",p.WorkpieceFrameRevision,"wp_rev")??Mu(r,"sensor_calib_revision",p.SensorCalibRevision,"sensor_rev")
        ??Mu(r,"workspace_zones_revision",p.WorkspaceZonesRevision,"zones_rev")??Mu(r,"payload_revision",p.PayloadRevision,"payload_rev")) is {} x?Drf+x:null;
    rsn=d??""; return d==null; }
  internal static (STS? Dto, JO? Raw, string Err) FetchTpl(DC d, string? wpf) {
    var pl=new JO(); if (!Emp(wpf)) pl[Wk]=wpf; var r=d.SendCommand(Tpl,pl);
    if (!r.Ok) return (null,null,r.ErrorCode); if (r.Envelope is not { Type:StT }) return (null,null,"INVALID_TEMPLATE_STATE");
    var raw=r.Envelope.Payload; var dto=BA.TryReadSkillTemplateState(raw);
    string? pf=!Emp(wpf)?null:dto!=null?(dto.Templates.FirstOrDefault(t=>t.Status==Frz)??dto.Templates.FirstOrDefault())?.WorkpieceFrameId
      :raw?["templates"] is JsonArray a?a.OfType<JO>().OrderByDescending(o=>JStr(o["status"])==Frz).Select(o=>JStr(o[Wk])).FirstOrDefault(x=>!Emp(x)):null;
    if (!Emp(pf)&&(dto==null||!Ord.Equals(pf,dto.ContextPin.WorkpieceFrameId))) {
      var r2=d.SendCommand(Tpl,new(){[Wk]=pf});
      return !r2.Ok?(null,null,r2.ErrorCode):r2.Envelope is not { Type:StT }?(null,null,"INVALID_TEMPLATE_STATE"):(BA.TryReadSkillTemplateState(r2.Envelope.Payload),r2.Envelope.Payload,""); }
    return (dto,raw,""); }
  static double R(double d)=>HmiUnits.DegToRad(d); internal static AllowedPoseEnvelopeDto MkEnv(STR t) { var e=t.Envelope;
    return new($"tpl_{t.TemplateId}",t.WorkpieceFrameId,new(450,0,260),new(Math.Max(1,e.DxMaxMm),Math.Max(1,e.DyMaxMm),Math.Max(1,e.DzMaxMm)),Mat3d.Identity,new(R(e.DrollMaxDeg),R(e.DpitchMaxDeg),R(e.DyawMaxDeg))); }
  internal static void FillRobot(Scene3DFrameBuilder sb, in TS s, STR? sel) {
    if (s.JointPositions is { ActiveJoints:>=3 and <=11 and var n } jp&&(jp.Q11??jp.QRad) is {} q&&q.Length>=n&&CobotAxisProjection.TryProjectAxes(q,n,jp.JointKindMask11,out _)) {
      int arm=Math.Clamp(jp.ArmDof,3,Math.Min(7,n)), ext=n-arm, trk=0; ushort mk=jp.JointKindMask11; var z=Vec3d.Zero;
      while (trk<ext&&((mk>>(arm+trk))&1)!=0) trk++;
      List<JointSpec3D> js=new(n); for (int i=0; i<n; i++) { bool pr=((mk>>i)&1)!=0;
        Vec3d ax=pr?(i%3==0?new(1,0,0):i%3==1?new(0,1,0):new(0,0,1)):(i%2==0?new(0,0,1):new(0,1,0));
        js.Add(new(i<arm?$"j{i+1}":$"e{i-arm+1}",pr?JMK.Prismatic:JMK.Revolute,i<arm?EAR.Arm:i<arm+trk?EAR.Track:EAR.Positioner,0,-100,100,null,new(new(0,0,i<arm?180:0),z,ax,1))); }
      var km=new RobotKinematicsModel3D("op",KinematicsConventionKind.UrdfNdof,arm,ext,trk,new(0,0,80),z,new(0,0,100),z,ext>trk?new(true,new(800,0,0),z,new(0,0,150),z,RigidTransform3d.Identity):PositionerConfig3D.Empty,js);
      try { sb.SetRobotState(km,NdofKinematics3D.ComputeFk(km,q.AsSpan(0,n))); } catch { } }
    if (sel is {} t) { sb.AddAllowedPoseEnvelope(MkEnv(t));
      sb.AddWeldSeamTrail(new($"op_seam_{t.TemplateId}",t.WorkpieceFrameId,[new(400,-30,250),new(450,0,250),new(500,30,250)],s.WeldState?.ArcOn==true||s.BurstWeldState?.ArcOn==true)); } }
}
