using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Media; using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Autonomy; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.PolyScope;
using RobotHmi.Protocol; using RobotHmi.Scene3D.Core; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.TechPacks;
using AH = AutonomyHelpers; using AP = CobotAxisProjection; using B = Button; using DC = CobotDaemonClient;
using FW = FontWeight; using IC = IpcCodec; using JO = JsonObject; using KP = DesignSystem.TouchNumericKeypadDialog;
using M = CellOperatingMode; using SB = SafetyBannerState; using T = DesignSystem.PolyScopeXTokens;
using TB = TextBlock; using TH = TechPackUiHelpers; using TS = TelemetrySnapshotV11; using U = ApplicationLauncherView; using UR = HmiUserRole; using W6 = Workcell6dSupervisionFormatter;
/// <summary>M8-04: Machine Tending (E7) — ARC OFF ENFORCED, 3..11 DOF.</summary>
public sealed class MachineTendingE7View : M4AppViewBase {
  readonly Func<CobotMachineTendingTechPack?> _pk; readonly CobotMachineTendingTechPack _fb = new();
  readonly PolyScopeWorkspacePanel _poly; readonly List<double[]> _knots = [new double[11], new double[11], new double[11]];
  readonly B[] _doB = new B[8]; readonly Border _arcP; readonly TB _arcT, _doT;
  readonly TextBox _sB; readonly B _spB, _c0, _c1, _c2, _addB, _remB, _runB, _obbB, _insB; readonly ListBox _kL;
  bool _arcOff,_morphOk; int _actJ=6,_arm=6; ushort _mask11; double _spd=.25; ulong _doM; SceneObb3D? _obb; string _rk="";
  public TextBox SkillIdBox=>_sB; public B SpeedScaleButton=>_spB;
  public B CaptureStartButton=>_c0; public B CapturePickButton=>_c1; public B CapturePlaceButton=>_c2;
  public B AddKnotButton=>_addB; public B RemoveKnotButton=>_remB; public B RunPickPlaceButton=>_runB;
  public B SyncFixtureObbButton=>_obbB; public B InsertSkillFlowButton=>_insB; public ListBox KnotListBox=>_kL;
  public IReadOnlyList<B> DigitalOutButtons=>_doB; public IReadOnlyList<double[]> KnotsSi11=>_knots;
  public double SpeedScale=>_spd; public ulong DigitalOutMask64=>_doM; public bool IsArcOffVerified=>_fr&&_arcOff;
  public bool IsMorphologyValid=>_morphOk; public string DisplayedArcBadge=>_arcT.Text??""; public SceneObb3D? ActiveFixtureObb=>_obb;
  public MachineTendingE7View(DC? dc, Func<Window?> w, Func<bool> cl, Func<CobotMachineTendingTechPack?> pk, PolyScopeWorkspacePanel poly, Action onMut)
      : base(dc, w, cl, onMut, "Offline.") {
    _pk=pk; _poly=poly; Margin=new(8); _knots[1][0]=.12; _knots[2][0]=-.08;
    var (ab,at,wh,fr)=(T.AccentBlue,T.AccentBlueTint,Brushes.White,T.FaultRed);
    var e7=T.CreatePill("ARC OFF ENFORCED (E7)",ab,wh,out _,ab);
    _arcP=T.CreatePill("ARC ACTIVE / UNKNOWN — LOCKED",fr,wh,out _arcT,fr);
    _sB=U.Box("TendSkillIdBox","tend_pick_place_01",210,64); _sB.Text="tend_pick_place_01";
    _spB=U.Btn("TendSpeedScaleBtn","Speed: 0.25 ✎",156,48,()=>OpenKp(CreateSpeedKeypad(),d=>CommitSpeedKeypad(d),()=>_fr&&!_bz),T.SurfaceBg,T.TextPrimary);
    _doT=U.Mono("DO Mask: 0x0000000000000000",T.TextMuted,11);
    for (int i=0; i<8; i++) { int b=i; _doB[i]=U.Btn($"TendDo_{i+1}",$"DO {i+1}",64,44,()=>{ _doM^=1UL<<b; Ru(); }); }
    B Cap(string n, string l, int ix)=>U.Btn(n,l,148,48,()=>CaptureKnot(ix),at,ab);
    _c0=Cap("TendCapStartBtn","Capture Start",0); _c1=Cap("TendCapPickBtn","Capture Pick",1); _c2=Cap("TendCapPlaceBtn","Capture Place",2);
    _addB=U.Btn("TendAddKnotBtn","+ Knot",86,48,()=>{ if (_fr&&!_bz&&_knots.Count<16) { _knots.Add([.._knots[^1]]); Ru(); } });
    _remB=U.Btn("TendRemKnotBtn","- Knot",86,48,()=>{ if (_fr&&!_bz&&_knots.Count>3) { _knots.RemoveAt(_knots.Count-1); Ru(); } });
    _kL=new(){ Name="TendKnotsList", MinHeight=130 };
    _runB=U.Btn("TendRunPickPlaceBtn","Run Pick & Place",240,56,()=>_=RunPickPlace(),fr,wh); _runB.FontWeight=FW.Bold;
    _obbB=U.Btn("TendSyncObbBtn","Sync Fixture OBB",156,48,()=>SyncFixtureObb(),at,ab);
    _insB=U.Btn("TendInsertBlocksBtn","+ Insert Gripper + WaitInput",216,48,()=>InsertGripperAndWaitIntoProgram(),ab,wh);
    Content=new ScrollViewer { Content=U.Col(8, U.Card(Wp(U.H("Machine Tending (E7)",15),e7,_arcP)), _st, _err,
      U.Card(U.Col(6,Wp(T.MakeText("skill_id:",12,T.TextPrimary,FW.SemiBold),_sB,_spB),_doT,Wp(_doB))),
      U.Card(U.Col(6,U.H("Knots (Start / Pick / Place · 3..11 DOF ADR-009)",13),Wp(_c0,_c1,_c2,_addB,_remB),_kL)),
      U.Card(Wp(_runB,_obbB,_insB))) }; Ru(); }
  public KP CreateSpeedKeypad() => new("Speed Scale","ratio",_spd,.01,1);
  public bool CommitSpeedKeypad(KP? kp) => kp?.ConfirmedValue is { } v && kp.UnitLabel=="ratio" && SetSpeedScale(v);
  public bool SetSpeedScale(double v) { if (!Fin(v)||v is <.01 or >1) return Err(Inv); _spd=v; Ru(); return true; }
  public bool SetDigitalOutMask64(ulong mask) { _doM=mask; Ru(); return true; }
  public bool SetKnotSi11(int idx, double[] q11) { if (idx<0||idx>=_knots.Count||q11 is not { Length:11 }||!q11.All(Fin)) return Err(Inv);
    for (int i=_actJ; i<11; i++) if (q11[i]!=0.0) return Err("NON_ZERO_INACTIVE_TAIL"); _knots[idx]=[..q11]; Ru(); return true; }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TS sn) {
    UpdateLive(ev,md,rl,conn,in sn); _arcOff=_fr&&DC.IsArcOff(in sn); _morphOk=false;
    if (!_fr||_bz) CloseActiveKeypad();
    if (!_fr) ClrObb();
    else if (sn.JointPositions is { ActiveJoints:>=3 and <=11 } jp && AP.TryProjectAxes(jp.Q11??jp.QRad,jp.ActiveJoints,jp.JointKindMask11,out _)) {
      _morphOk=true; if (_actJ!=jp.ActiveJoints||_mask11!=jp.JointKindMask11) foreach (var k in _knots) for (int i=jp.ActiveJoints; i<11; i++) k[i]=0.0;
      _actJ=jp.ActiveJoints; _arm=Math.Clamp(jp.ArmDof,3,Math.Min(7,_actJ)); _mask11=jp.JointKindMask11; }
    if (!_fr||ev.State!=SB.SafeReady) ClrObb(); Ru(); }
  public bool CaptureKnot(int idx) { if (idx<0||idx>=_knots.Count) return Err("INVALID_KNOT_INDEX");
    if (!_fr||_ev.State!=SB.SafeReady||_ev.MotionLocked||_md!=M.ManualT1||_bz) return Err("CAPTURE_LOCKED");
    var jp=_sn.JointPositions; double[]? raw=jp?.Q11??jp?.QRad; if (jp is null||!AP.TryProjectAxes(raw,jp.ActiveJoints,jp.JointKindMask11,out _)) return Err(BadT);
    double[] k11=new double[11]; for (int i=0; i<jp.ActiveJoints; i++) k11[i]=raw![i]; _knots[idx]=k11; Ru(); return Ok($"Captured {KLbl(idx)}."); }
  public CobotCommandResult RunPickPlace() {
    string sid=(_sB.Text??"").Trim(); if (!SafeId(sid)||_knots.Count<2||!Fin(_spd)||_spd is <.01 or >1) return FailR(Inv,"e7_args");
    if (!_fr||_dc is not { IsConnected:true }) return FailR("DISCONNECTED","offline"); if (!_morphOk) return FailR(BadT,"morph");
    foreach (var k in _knots) if (k.Length!=11||!k.All(Fin)||!AP.TryProjectAxes(k,_actJ,_mask11,out _)) return FailR(Inv,"tail");
    if (!IsArcOffVerified) return FailR("ARC_ACTIVE_FORBIDS_MACHINE_TEND","arc_on"); if (!CanRun) return FailR(_bz?"BUSY":"SAFETY_MOTION_LOCKED",_ev.Reason);
    var res=_knots.Count==3?Pack.ExecutePickPlace(_dc,sid,_knots[0],_knots[1],_knots[2],_spd,_doM):Pack.ExecutePickPlace(_dc,sid,_knots,_spd,_doM);
    if (!res.Ok) { ClrObb(); Err(res.ErrorCode,res.Detail); Ru(); return res; } SyncFixtureObb(); Ok($"E7 '{sid}' ok."); Ru(); return res; }
  public bool SyncFixtureObb(Vec3d? cMm = null, Vec3d? hMm = null) { if (!_fr) { ClrObb(); return false; }
    var c=cMm??new Vec3d(480,120,140); var h=hMm??new Vec3d(140,100,80); if (!c.IsFinite||!h.IsFinite||h.X<=0||h.Y<=0||h.Z<=0) return Err("INVALID_OBB");
    _obb=new("e7_fixture","WorldObstacle","fixture",c,h,Mat3d.Identity,false); Pack.SetFixtureOverlay(_obb); return Ok("OBB synced."); }
  public bool InsertGripperAndWaitIntoProgram() {
    var eng=_poly.EditorEngine; if (_md!=M.ManualT1||_rl<UR.Expert||_bz||!eng.IsMainProgramEditable) return Err("INSERT_LOCKED","t1_expert");
    int pin=_doM!=0UL?Math.Min(64,System.Numerics.BitOperations.TrailingZeroCount(_doM)+1):2, n=1;
    while (eng.TreeModel.FindNode($"sf_e7_grip_{n}") is not null||eng.TreeModel.FindNode($"sf_e7_wait_{n}") is not null) n++;
    var r1=eng.InsertAfterSelected(new(){NodeId=$"sf_e7_grip_{n}",Kind=SkillFlowNodeKind.GripperAction,Label=$"Gripper DO{pin}",IoPin=pin,IoValue=true}); if (!r1.Ok) return Err(r1.Code);
    var r2=eng.InsertAfterSelected(new(){NodeId=$"sf_e7_wait_{n}",Kind=SkillFlowNodeKind.WaitInput,Label="Wait Fixture DI3",IoPin=3,IoValue=true,TimeoutSec=5.0});
    if (!r2.Ok) { eng.Undo(); return Err(r2.Code); } if (_poly.BurstBar.CompileState==BurstCompileState.CompiledOk) _poly.BurstBar.MarkModifiedRecompileRequired();
    _poly.RefreshTreeDisplay(); _poly.RefreshStructureSidebar(); _om?.Invoke(); return Ok("Inserted Gripper+Wait."); }
  CobotMachineTendingTechPack Pack => _pk() ?? _fb;
  bool CanRun=>_fr&&AH.SafeBnr(_dc)&&_morphOk&&_ev.State==SB.SafeReady&&!_ev.MotionLocked&&AH.ServoOk(in _sn)&&IsArcOffVerified&&!_bz&&_rl>=UR.Operator;
  void ClrObb() { _obb=null; Pack.SetFixtureOverlay(null); } CobotCommandResult FailR(string c, string d) { Err(c,d); Ru(); return new(false,c,d); }
  static string KLbl(int i) => i switch { 0=>"Start", 1=>"Pick", 2=>"Place", _=>$"Knot#{i+1}" };
  void Ru() {
    bool ao=IsArcOffVerified, run=CanRun, ke=_fr&&!_bz, cap=ke&&_morphOk&&_ev.State==SB.SafeReady&&!_ev.MotionLocked&&_md==M.ManualT1;
    _arcP.Background=_arcP.BorderBrush=ao?T.SafeGreen:T.FaultRed; _arcT.Text=ao?"ArcOn = FALSE Verified":"ARC ACTIVE / UNKNOWN — LOCKED";
    _runB.IsEnabled=run; _runB.Background=run?T.SafeGreen:T.FaultRed;
    TH.SetBtn(_runB,run?"Run Pick & Place (ArcOn = FALSE Verified)":"LOCKED (ARC ACTIVE / NOT READY)");
    En(cap,_c0,_c1,_c2); En(ke,_sB,_spB,_obbB); _addB.IsEnabled=ke&&_knots.Count<16; _remB.IsEnabled=ke&&_knots.Count>3;
    _insB.IsEnabled=_md==M.ManualT1&&_rl>=UR.Expert&&!_bz&&_poly.EditorEngine.IsMainProgramEditable;
    TH.SetBtn(_spB,F($"Speed: {_spd:0.##} ratio ✎")); _doT.Text=$"DO Mask: 0x{_doM:X16}";
    for (int i=0; i<8; i++) { _doB[i].IsEnabled=ke; Sel(_doB[i],((_doM>>i)&1UL)!=0); }
    List<string> rows=[];
    for (int k=0; k<_knots.Count; k++) rows.Add(!_fr||!_morphOk?$"{KLbl(k)}: UNKNOWN / STALE (—)"
      :AP.TryProjectAxes(_knots[k],_actJ,_mask11,out var sl)?$"{KLbl(k)}: {string.Join(" ",Enumerable.Range(0,_actJ).Select(j=>$"{(j<_arm?$"J{j+1}":$"E{j-_arm+1}")}={sl[j].DisplayText}"))}{(_actJ<11?$" | Tail={sl[_actJ].DisplayText}":"")}"
      :$"{KLbl(k)}: INVALID / NON-ZERO TAIL");
    string rk=string.Join("\n",rows); if (!Ord.Equals(_rk,rk)) { _rk=rk; _kL.ItemsSource=rows; } }
}
internal static class TechPackUiHelpers {
  internal static void SetBtn(B b, string t) { if (!Equals(b.Content,t)) b.Content=t; }
  internal static (WeldRecipeCatalogDto? R, WeldWeaveCatalogDto? W) FetchWeld(DC d) { var p = new JO { ["include_deleted"]=true };
    return (d.SendCommand("WELD_RECIPE_CATALOG_LIST",p) is {Ok:true} r ? IC.TryReadWeldRecipeCatalog(r.Envelope?.Payload) : null,
      d.SendCommand("WELD_WEAVE_CATALOG_LIST",p) is {Ok:true} w ? IC.TryReadWeldWeaveCatalog(w.Envelope?.Payload) : null); }
  internal static WeldSeamTrail3D BuildSeamPreview(in TS sn, int slot, string pat, double ampMm, double wlMm) {
    var p0 = sn.JointPositions?.TcpXyzMm is { Length:3 } t && t.All(double.IsFinite) ? new Vec3d(t[0],t[1],t[2]) : new Vec3d(450,0,320);
    double amp = pat=="NONE"?0:Math.Clamp(ampMm,0,25), wl = Math.Clamp(wlMm,2,500);
    var pts = Enumerable.Range(0,17).Select(i => new Vec3d(p0.X+i*7.5, p0.Y+(amp>0?amp*Math.Sin(2*Math.PI*i*7.5/wl):0), p0.Z)).ToList();
    return new($"weld_preview_{slot}","base",pts,(sn.WeldState?.ArcOn??false)||(sn.BurstWeldState?.ArcOn??false)); }
  internal static (string Mon, string Rm, string Flt) FmtWeldMon(bool fr, in TS sn) {
    var ws=fr?sn.WeldState:null; var bw=fr?sn.BurstWeldState:null; if (!fr||(ws is null&&bw is null)) return ("WELD: UNKNOWN","REQ:— | MEAS:—","");
    static string P(double wf,double v,double a,double? sp) => sp is { } s?F($"{wf:F0}mm/m {v:F1}V {a:F0}A {s:F1}mm/s"):F($"{wf:F0}mm/m {v:F1}V {a:F0}A");
    bool ao=ws?.ArcOn??bw!.ArcOn, ac=ws?.ArcCmd??bw!.ArcCmd, pf=ws?.PowerSourceFault??false, lo=sn.BurstStatus?.PowerSourceLockedOff==true, flt=ws?.WeldState=="FAULT_LATCHED"||bw?.WeldState=="FAULT_LATCHED";
    string gS=ws is not null?ws.GasPressureOk.ToString():"—";
    string req=ws is not null?P(ws.RequestedWireFeedMmMin,ws.RequestedVoltageV,ws.RequestedCurrentA,ws.RequestedTravelSpeedMmS):P(bw!.RequestedWireFeedMmMin,bw.RequestedVoltageV,bw.RequestedCurrentA,bw.RequestedTravelSpeedMmS);
    return ($"State:{ws?.WeldState??bw!.WeldState} ArcOn:{ao} ArcCmd:{ac} GasOk:{gS} PwrFlt:{pf} LockOff:{lo}",$"REQ:{req}\nMEAS:"+(ws is not null?P(ws.MeasuredWireFeedMmMin,ws.MeasuredVoltageV,ws.MeasuredCurrentA,null):"—"),
      ws is { GasPressureOk:false }||pf||flt?$"⚠ WELD_FAULT_LATCHED (Gas={gS} Pwr={pf} {ws?.FaultCode??bw!.FaultCode})":""); }
  internal static (Workcell6dStateDto? W6, JO? He, SeamTrackingStateDto? Trk) FetchVision(DC d) =>
    (Rd(d,"GET_WORKCELL_6D_STATE",IC.TryReadWorkcell6dState),d.SendCommand("GET_HAND_EYE_STATE") is { Ok:true, Envelope:{ Type:"HAND_EYE_STATE" } } h?h.Envelope.Payload:null,Rd(d,"GET_SEAM_TRACKING_STATE",IC.TryReadSeamTrackingState));
  internal static AllowedPoseEnvelopeDto? TryBuildEnv(string fid, double[] m, double[] cad) { var r = new Mat3d(m[0],m[1],m[2],m[4],m[5],m[6],m[8],m[9],m[10]);
    return r.IsOrthonormal() ? new($"vision6d_{fid}",fid,new(m[3],m[7],m[11]),new(cad[0]*.5,cad[1]*.5,cad[2]*.5),r,new(.15,.15,.15)) : null; }
  internal static string FmtMat(double[] m) { var r=new Mat3d(m[0],m[1],m[2],m[4],m[5],m[6],m[8],m[9],m[10]).ToRpy();
    return F($"SO(3) OK XYZ({m[3]:F1},{m[7]:F1},{m[11]:F1}) RPY({HmiUnits.RadToDeg(r.X):F1},{HmiUnits.RadToDeg(r.Y):F1},{HmiUnits.RadToDeg(r.Z):F1})°"); }
  internal static void ReadHe(JO h, ref bool cor, ref bool cal, ref ulong rev, ref double rms, ref double rot) {
    if (h["corrupt"] is JsonValue c&&c.TryGetValue(out bool cb)) cor=cb; if (h["calibrated"] is JsonValue l&&l.TryGetValue(out bool lb)) cal=lb;
    if (AH.ReadU64(h["revision"]) is { } rv) rev=rv; if (W6.TryJsonDouble(h["rms_residual_mm"],out double rm)) rms=rm; if (W6.TryJsonDouble(h["max_rot_residual_deg"],out double rt)) rot=rt; }
  internal static string IsoLine(Wave8CellOpsStateDto? w, uint rw) => w is null?"ISO 5817: OFFLINE"
    :F($"ISO 5817:{w.BeadQualityClass}({w.BeadReviewStatus}) {w.BeadConfidence*100:F0}% Trim:{w.BeadTravelTrimRatio:F2}/{w.BeadWireTrimRatio:F2} RW:{rw}/1 {w.BeadDefectReason}");
  internal static (string He, string Ps) FmtVis(bool fr, bool po, bool cor, bool cal, Workcell6dStateDto? w, ulong rev, double rms, double rot, bool st) {
    string hs=cor?"hand_eye_corrupt":(cal||w?.HandEyeCalibrated==true)?"CALIBRATED":"UNCALIBRATED", ss=st||w?.LastCollisionVerdict=="SCENE_STALE"?" [SCENE_STALE]":"";
    return (!fr?"Hand-Eye: UNKNOWN":F($"Perc:{(po?"ONLINE":"OFFLINE (F068)")} HE:{hs} RMS:{(w?.HandEyeRmsMm??rms):F2}mm Rot:{(w?.HandEyeRotDeg??rot):F2}° Rev:{Math.Max(rev,w?.HandEyeRevision??0)}"),
      !fr||w is null?"6D Pose: NONE":F($"Status:{w.PoseReviewStatus} F:{w.WorkpieceFrameId} RMS:{w.PoseRmsMm:F2}mm Inl:{w.PoseInlierRatio*100:F0}% Conf:{w.PoseConfidence*100:F0}%{ss}")); }
}
