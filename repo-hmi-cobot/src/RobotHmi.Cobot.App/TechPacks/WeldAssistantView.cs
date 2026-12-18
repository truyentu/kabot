using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Media; using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Autonomy; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.PolyScope;
using RobotHmi.Protocol; using RobotHmi.Scene3D.Core; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.TechPacks;
using B = Button; using DC = CobotDaemonClient; using FW = FontWeight; using IC = IpcCodec; using JO = JsonObject;
using KP = DesignSystem.TouchNumericKeypadDialog; using M = CellOperatingMode; using SB = SafetyBannerState;
using T = DesignSystem.PolyScopeXTokens; using TB = TextBlock; using TH = TechPackUiHelpers; using TS = TelemetrySnapshotV11;
using U = ApplicationLauncherView; using UR = HmiUserRole; using WF = WeldSupervisionFormatter;
using WRS = NabotRecipeSlotDto; using WWS = NabotWeaveSlotDto;
/// <summary>M8-03: Weld Assistant TechPack (1..99 Catalog, 7 Weaves, Dry-Run, Overlap, Stale ARC STOP).</summary>
public sealed class WeldAssistantView : M4AppViewBase {
  readonly record struct Fld(string K, string L, string U, double Mn, double Mx, double D);
  const string PR = "WELD_RECIPE_", PW = "WELD_WEAVE_", CAT = "CATALOG_";
  public static readonly string[] WeavePatterns = ["NONE","TRIANGULAR","SINUSOIDAL","LINEAR","CIRCULAR","FIGURE8","CRESCENT"];
  static readonly IBrush StopR = T.Brush(0xDC,0x26,0x26), DryT = T.Brush(0x0D,0x94,0x88);
  static readonly Fld[] RFs = [new("r_slot","Slot","#",1,99,1),new("wire_feed","WireFeed","mm/min",100,25000,5500),new("voltage","Voltage","V",5,60,20.5),
    new("current","Current","A",10,600,175),new("travel_speed","Travel","mm/s",.5,200,14),new("crater_wf","CraterWF","mm/min",0,25000,0),
    new("crater_v","CraterV","V",0,60,0),new("preflow_ms","Preflow","ms",0,10000,50),new("crater_ms","Crater","ms",0,60000,0),new("postflow_ms","Postflow","ms",0,30000,60)];
  static readonly Fld[] WFs = [new("w_slot","Slot","#",1,99,1),new("amp_mm","Amp","mm",0,25,1.5),new("wl_mm","WaveLen","mm",.1,500,10),
    new("fig8_ratio","Fig8","ratio",0,1,.5),new("lat_x","LatX","u",-10,10,0),new("lat_y","LatY","u",-10,10,1),new("lat_z","LatZ","u",-10,10,0)];
  readonly Dictionary<int, WRS> _r = []; readonly Dictionary<int, WWS> _wm = []; readonly Func<CobotWeldingTechPack?> _pk;
  readonly Dictionary<int, ulong> _rr = [], _wr = []; readonly List<int> _ro = [], _wo = [];
  readonly Dictionary<string, B> _n = new(Ord), _a = new(Ord); readonly double[] _rv = new double[10], _wv = new double[7];
  readonly ContentControl _sub = new(){Name="WeldSubHost"}; readonly Control _pR, _pW;
  readonly Border _dryP, _arcP; readonly TB _arcT, _mon, _rm, _flt; WeldSeamTrail3D? _prv; ulong _sg;
  readonly B _stpB; readonly ListBox _rL, _wL; readonly TextBox _rB, _dB, _wB; readonly ComboBox _pC;
  public B ArcStopButton=>_stpB; public B DryRunToggleButton=>_a["dry"]; public B AckInterruptButton=>_a["ack"];
  public B OverlapRestartButton=>_a["ovl"]; public B ArcStartButton=>_a["start"];
  public B SaveRecipeButton=>_a["rsav"]; public B DeleteRecipeButton=>_a["rdel"]; public B ActivateRecipeButton=>_a["ract"];
  public B SaveWeaveButton=>_a["wsav"]; public B DeleteWeaveButton=>_a["wdel"]; public B ApplyWeaveButton=>_a["wact"];
  public ListBox RecipeListBox=>_rL; public ListBox WeaveListBox=>_wL; public ComboBox WeavePatternComboBox=>_pC;
  public TextBox RecipeIdBox=>_rB; public TextBox DefaultWeaveIdBox=>_dB; public TextBox WeaveIdBox=>_wB;
  public bool IsDryRunBadgeVisible=>_dryP.IsVisible; public int ActiveSubTab { get; private set; }
  public IReadOnlyDictionary<string, B> NumericFieldButtons=>_n; public IReadOnlyDictionary<string, B> ActionButtons=>_a;
  public IReadOnlyDictionary<int, WRS> Recipes=>_r; public IReadOnlyDictionary<int, WWS> Weaves=>_wm;
  public string DisplayedMonitor=>_mon.Text??""; public string DisplayedReqVsMeas=>_rm.Text??"";
  public WeldSeamTrail3D? CurrentPreviewSeam=>_prv;
  public WeldAssistantView(DC? dc, Func<Window?> w, Func<bool> cl, Func<CobotWeldingTechPack?> pk) : base(dc,w,cl,null,"Offline.") {
    _pk=pk; Margin=new(6);
    _stpB=U.Btn("WeldArcStopPinnedBtn","■ WELD ARC STOP",156,52,()=>_=DispatchArcStop(),StopR,Brushes.White); _stpB.FontWeight=FW.Bold;
    _dryP=T.CreatePill("DRY-RUN ACTIVE",DryT,Brushes.White,out _,DryT); _dryP.IsVisible=false; _arcP=T.CreatePill(WF.UnknownBadge,T.SubtleBg,T.TextMuted,out _arcT);
    Ab(_a,"Wld_",("t0","Recipes (1..99)",138,0,()=>SelectSubTab(0)),("t1","Weaves (1..99)",138,0,()=>SelectSubTab(1)),
      ("ref","Refresh",86,0,RefreshCatalogsBg),("dry","Toggle Dry-Run",136,2,()=>ToggleDryRun()),
      ("ack","Ack Interrupt",128,4,()=>AcknowledgeWeldInterrupt()),("ovl","Overlap Restart",140,2,()=>PrepareSeamOverlapRestart()),
      ("start","WELD ARC START",148,3,()=>StartManualArc()),("rsav","Save Slot",104,1,()=>SaveRecipeSlot()),
      ("rdel","Delete Slot",104,5,()=>DeleteSelectedRecipeSlot()),("ract","Set Active",104,3,()=>ActivateSelectedRecipe()),
      ("wsav","Save Weave",108,1,()=>SaveWeaveSlot()),("wdel","Delete Weave",112,5,()=>DeleteSelectedWeaveSlot()),("wact","Apply Weave",108,3,()=>ApplySelectedWeave()));
    _mon=U.Mono("WELD: UNKNOWN",T.TextPrimary,11); _rm=U.Mono("REQ/MEAS:—",T.TextMuted,11); _flt=T.MakeText("",11,T.FaultRed,FW.Bold,true);
    _rL=Lst("WeldRecipeList",140,i=>{ if (!_sy&&i<_ro.Count) SelectRecipeSlot(_ro[i]); });
    _wL=Lst("WeldWeaveList",140,i=>{ if (!_sy&&i<_wo.Count) SelectWeaveSlot(_wo[i]); });
    _rB=U.Box("WeldRecId","mig_steel",160,64); _rB.Text="mig_steel"; _dB=U.Box("WeldDefWv","default_weave_id",150,64);
    _wB=U.Box("WeldWvId","wv_tri_1",160,64); _wB.Text="wv_tri_1";
    _pC=new(){Name="WeldWvPat",ItemsSource=WeavePatterns,SelectedIndex=1,MinHeight=44,Width=152};
    _pC.SelectionChanged+=(_,_)=>{ if (!_sy) { if (!WvOk) Err("INVALID_WEAVE_ARGS",Pat=="FIGURE8"&&_wv[3]<=0?"fig8<=0":"bounds"); else Clr(); SyncPrv(); Ru(); } };
    Control[] MkN(Fld[] fs, double[] vs, double bw) {
      var a=new Control[fs.Length]; for (int i=0; i<fs.Length; i++) { string k=fs[i].K; vs[i]=fs[i].D; a[i]=_n[k]=U.Btn("WN_"+k,fs[i].L,bw,48,()=>OpenN(k),T.SurfaceBg,T.TextPrimary); } return a; }
    _pR=Cols("1*,1.65*",C4(U.H("Recipes 1..99",13),_rL),C4(Wp(_rB,_dB),Wp(MkN(RFs,_rv,124)),Wp(_a["rsav"],_a["rdel"],_a["ract"])));
    _pW=Cols("1*,1.65*",C4(U.H("Weaves 1..99",13),_wL),C4(Wp(_wB,_pC),Wp(MkN(WFs,_wv,136)),Wp(_a["wsav"],_a["wdel"],_a["wact"])));
    Content=U.DockEnd(U.Col(4,U.Card(U.DockEnd(_stpB,Wp(U.H("Weld Assistant",15),_dryP,_arcP,_a["ref"]),Dock.Right)),_st,_err),
      new ScrollViewer{Content=U.Col(6,U.Card(U.Col(4,_mon,_rm,_flt,Wp(_a["dry"],_a["ack"],_a["ovl"],_a["start"]))),Wp(_a["t0"],_a["t1"]),_sub)},Dock.Top); SelectSubTab(0); Ru(); }
  public void SelectSubTab(int i) { ActiveSubTab=i==1?1:0; _sub.Content=ActiveSubTab==1?_pW:_pR; Sel(_a["t0"],ActiveSubTab==0); Sel(_a["t1"],ActiveSubTab==1); }
  public KP? CreateKeypadForField(string k) => FindF(k) is ({ } f, var v) ? new(f.L,f.U,v,k=="fig8_ratio"&&Pat=="FIGURE8"?.01:f.Mn,f.Mx) : null;
  public bool CommitKeypadResult(string k, KP? kp) => kp?.ConfirmedValue is { } v && SetNumericField(k,v,kp.UnitLabel);
  public bool SetNumericField(string k, double v, string? u = null) {
    if (!Fin(v)) return Er("INVALID_NUMBER"); int ri=Array.FindIndex(RFs,x=>x.K==k), wi=ri<0?Array.FindIndex(WFs,x=>x.K==k):-1;
    if (ri>=0) { if ((u is not null&&u!=RFs[ri].U)||v<RFs[ri].Mn||v>RFs[ri].Mx) return Er("INVALID_RECIPE_ARGS"); _rv[ri]=ri==0?Math.Round(v):v; Clr(); Ru(); return true; }
    if (wi>=0) { if ((u is not null&&u!=WFs[wi].U)||v<WFs[wi].Mn||v>WFs[wi].Mx||(k=="fig8_ratio"&&Pat=="FIGURE8"&&v<=0)) return Er("INVALID_WEAVE_ARGS"); _wv[wi]=wi==0?Math.Round(v):v; Clr(); SyncPrv(); Ru(); return true; }
    return false; }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TS sn) {
    UpdateLive(ev,md,rl,conn,in sn); if (!_fr) { _sg++; CloseActiveKeypad(); ClrPrv(); if (!conn&&(_r.Count>0||_wm.Count>0)) { _r.Clear(); _wm.Clear(); _rr.Clear(); _wr.Clear(); Rebuild(); } }
    else if (!CanEdit) CloseActiveKeypad(); Ru(); }
  public void RefreshCatalogsBg() { ulong g=_sg; PollBg(_dc,_pl,_cl,()=>TH.FetchWeld(_dc!),r=>{ if (g==_sg) ApplyC(r.R,r.W); }); }
  public bool RefreshCatalogs() { if (!Con) return false; _sg++; var r=TH.FetchWeld(_dc!); ApplyC(r.R,r.W); return r.R is not null||r.W is not null; }
  public CobotCommandResult DispatchArcStop() { ClrPrv(); if (_dc is null) { Er("DISCONNECTED"); return new(false,"DISCONNECTED","no_client"); }
    var r=_dc.SendCommand("WELD_ARC_STOP"); if (r.Ok) Done("WELD_ARC_STOP sent."); else Er(r.ErrorCode,r.Detail); return r; }
  public bool ToggleDryRun(bool? tg = null) {
    if (!Con) return Er("DISCONNECTED"); if (_md!=M.ManualT1) return Er("MODE_FORBIDDEN","t1_req");
    if (_rl<UR.Expert) return Er("INSUFFICIENT_ROLE"); if (Hold||!DC.IsArcOff(in _sn)) return Er("BUSY","active");
    return !SafeOk?Er("SAFETY_MOTION_LOCKED",_ev.Reason):RunP(_dc!.SetWeldDryRun(tg??!IsDry),$"Dry:{((tg??!IsDry)?"ON":"OFF")}"); }
  public bool AcknowledgeWeldInterrupt() =>
    !Con?Er("DISCONNECTED"):!CanAck?Er("INVALID_STATE"):RunP(_dc!.SendCommand("WELD_ACK_INTERRUPT",new(){["operator_confirmed"]=true,["prepare_overlap_restart"]=false}),"Acked.");
  public bool PrepareSeamOverlapRestart()=>!Con?Er("DISCONNECTED"):!CanOvl?Er("WELD_INTERRUPT_ACK_REQUIRED"):RunP(SkillFlowPreflightRules.SendOverlapRestart(_dc!),"Overlap ready.");
  public bool StartManualArc() {
    if (!Con) return Er("DISCONNECTED"); if (_md!=M.Auto) return Er("MODE_FORBIDDEN","auto_req");
    if (_rl<UR.Expert) return Er("INSUFFICIENT_ROLE"); if (IsDry||_sn.BurstStatus?.PowerSourceLockedOff==true) return Er("ARC_START_LOCKED","dry_or_locked");
    if (_sn.WeldState is not { Configured:true, GasPressureOk:true, PowerSourceFault:false } ws||ws.WeldState=="FAULT_LATCHED"||_sn.BurstWeldState?.WeldState=="FAULT_LATCHED") return Er("WELD_FAULT_LATCHED","fault");
    return !CanStart?Er("ARC_START_LOCKED"):RunP(_dc!.SendCommand("WELD_ARC_START",new(){["dry_run"]=false}),"Arc start."); }
  public bool SelectRecipeSlot(int sl) { if (!_r.TryGetValue(sl,out var r)) return false;
    _rB.Text=r.RecipeId; _dB.Text=r.DefaultWeaveId;
    new[]{r.Slot,r.WireFeedMmMin,r.VoltageV,r.CurrentA,r.TravelSpeedMmS,r.CraterWireFeedMmMin,r.CraterVoltageV,r.PreflowNs/1e6,r.CraterFillNs/1e6,r.PostflowNs/1e6}.CopyTo(_rv,0); SyncPrv(); Ru(); return true; }
  public bool SelectWeaveSlot(int sl) { if (!_wm.TryGetValue(sl,out var w)) return false;
    _sy=true; _wB.Text=w.WeaveId; _pC.SelectedItem=w.Pattern; _sy=false;
    new[]{w.Slot,w.AmplitudeMm,w.WavelengthMm,w.Figure8Ratio,w.LateralDirBase[0],w.LateralDirBase[1],w.LateralDirBase[2]}.CopyTo(_wv,0); SyncPrv(); Ru(); return true; }
  public bool SaveRecipeSlot(ulong? er = null) {
    int sl=(int)Math.Round(_rv[0]); string rid=Tx(_rB), dw=Tx(_dB);
    if (sl is <1 or >99||!SafeId(rid)||(dw.Length>0&&!SafeId(dw))||!RecOk||_rv[7]>10000||_rv[9]>30000) return Er("INVALID_RECIPE_ARGS");
    var pl=RecObj(rid); pl["slot"]=sl; pl["default_weave_id"]=dw; pl["preflow_ms"]=(ulong)Math.Round(_rv[7]);
    pl["postflow_ms"]=(ulong)Math.Round(_rv[9]); pl["expected_revision"]=er??_rr.GetValueOrDefault(sl,0UL);
    return Upsert(PR+CAT+"UPSERT",PR+"UPSERTED",pl,sl,p=>{ if (IC.TryReadNabotRecipeSlot(p) is not { } d||d.Slot!=sl) return false; _r[sl]=d; _rr[sl]=d.SavedRevision; return true; }); }
  public bool DeleteSelectedRecipeSlot(ulong? er = null) => Del((int)Math.Round(_rv[0]),_r,_rr,PR+CAT+"DELETE",PR+"DELETED",er);
  public bool ActivateSelectedRecipe() {
    string rid=Tx(_rB); if (!SafeId(rid)||!RecOk) return Er("INVALID_RECIPE_ARGS"); if (!CanEdit) return Er("EDIT_LOCKED");
    var pl=RecObj(rid); pl["preflow_ms"]=_rv[7]; pl["crater_fill_ms"]=_rv[8]; pl["postflow_ms"]=_rv[9];
    return RunP(_dc!.SendCommand("SET_WELD_RECIPE",pl),$"Active:{rid}")&&SyncR(); }
  public bool SaveWeaveSlot(ulong? er = null) {
    int sl=(int)Math.Round(_wv[0]); string wid=Tx(_wB), pat=Pat; if (sl is <1 or >99||!SafeId(wid)||!WvOk) return Er("INVALID_WEAVE_ARGS");
    var pl=WvObj(pat); pl["slot"]=sl; pl["weave_id"]=wid; pl["weave_type"]=pat=="NONE"?0:pat=="SINUSOIDAL"?2:1; pl["expected_revision"]=er??_wr.GetValueOrDefault(sl,0UL);
    return Upsert(PW+CAT+"UPSERT",PW+"UPSERTED",pl,sl,p=>{ if (IC.TryReadNabotWeaveSlot(p) is not { } d||d.Slot!=sl) return false; _wm[sl]=d; _wr[sl]=d.SavedRevision; return true; }); }
  public bool DeleteSelectedWeaveSlot(ulong? er = null) => Del((int)Math.Round(_wv[0]),_wm,_wr,PW+CAT+"DELETE",PW+"DELETED",er);
  public bool ApplySelectedWeave() => !WvOk?Er("INVALID_WEAVE_ARGS"):!CanEdit?Er("EDIT_LOCKED"):RunP(_dc!.SendCommand("WEAVE_CONFIG",WvObj(Pat)),$"Weave:{Pat}")&&SyncR();
  bool Upsert(string c, string et, JO p, int s, Func<JO?, bool> ok) {
    if (!CanEdit) return Er("EDIT_LOCKED"); var r=_dc!.SendCommand(c,p); if (!r.Ok) return Er(r.ErrorCode,r.Detail);
    if (r.Envelope?.Type!=et||!ok(r.Envelope.Payload)) return Er("INVALID_CATALOG_RESPONSE"); _sg++; Rebuild(); SyncPrv(); return Done($"Saved #{s}."); }
  bool Del<TI>(int s, Dictionary<int,TI> m, Dictionary<int,ulong> rv, string c, string et, ulong? ov) {
    if (s is <1 or >99||!m.ContainsKey(s)) return Er("SLOT_NOT_FOUND"); if (!CanEdit) return Er("EDIT_LOCKED");
    var r=_dc!.SendCommand(c,new(){["slot"]=s,["expected_revision"]=ov??rv.GetValueOrDefault(s,0UL)}); if (!r.Ok) return Er(r.ErrorCode,r.Detail);
    if (r.Envelope?.Type!=et||IC.TryReadCatalogSlotDeleted(r.Envelope.Payload) is not { Deleted:true } d||d.Slot!=s) return Er("INVALID_CATALOG_RESPONSE");
    _sg++; m.Remove(s); rv[s]=d.SavedRevision; Rebuild(); return Done($"Deleted #{s}."); }
  static string Tx(TextBox b) => (b.Text??"").Trim(); static Border C4(params Control[] c) => U.Card(U.Col(4,c));
  string Pat => _pC.SelectedItem as string ?? "NONE";
  bool RecOk => WF.IsValidRecipeArgs(_rv[1],_rv[2],_rv[3],_rv[4],_rv[7],_rv[8],_rv[9],_rv[5],_rv[6]);
  bool WvOk => WF.IsValidWeaveArgs(Pat,_wv[1],_wv[2],[_wv[4],_wv[5],_wv[6]],_wv[3]);
  bool Con=>_fr&&_dc is { IsConnected:true }; bool IsDry=>_fr&&AutonomyHelpers.Dry(in _sn); bool SafeOk=>_fr&&AutonomyHelpers.SafeBnr(_dc)&&_ev.State==SB.SafeReady&&!_ev.MotionLocked;
  bool Hold => _fr&&(_bz||_sn.BurstStatus is { ArcEnableCmd:true } or { PostflowGasActive:true }||(_sn.WeldState?.WeldState??_sn.BurstWeldState?.WeldState) is "PREFLOW" or "IGNITING" or "ARC_ACTIVE" or "CRATER_FILL" or "POSTFLOW");
  bool CanEdit => SafeOk&&_md==M.ManualT1&&_rl>=UR.Expert&&!Hold&&DC.IsArcOff(in _sn);
  bool CanAck => SafeOk&&DC.IsArcOff(in _sn)&&_md is M.ManualT1 or M.Auto&&_sn.BurstStatus is { PausedInSeam:true, WeldInterruptAcked:false };
  bool CanOvl => SafeOk&&DC.IsArcOff(in _sn)&&_md is M.ManualT1 or M.Auto&&_sn.BurstStatus is { PausedInSeam:true, WeldInterruptAcked:true, SeamOverlapRestartReady:false };
  bool CanStart => SafeOk&&_md==M.Auto&&_rl>=UR.Expert&&!Hold&&DC.IsArcOff(in _sn)&&!IsDry&&_sn.BurstStatus?.PowerSourceLockedOff!=true
    &&_sn.WeldState is { Configured:true, GasPressureOk:true, PowerSourceFault:false, ArcOn:false } ws&&ws.WeldState!="FAULT_LATCHED"&&_sn.BurstWeldState?.WeldState!="FAULT_LATCHED";
  JO RecObj(string id) => new(){["recipe_id"]=id,["wire_feed_mm_min"]=_rv[1],["voltage_v"]=_rv[2],["current_a"]=_rv[3],["travel_speed_mm_s"]=_rv[4],["crater_wire_feed_mm_min"]=_rv[5],["crater_voltage_v"]=_rv[6]};
  JO WvObj(string p) => new(){["pattern"]=p,["amplitude_mm"]=_wv[1],["wavelength_mm"]=_wv[2],["figure8_ratio"]=_wv[3],["lateral_dir_base"]=Ja(_wv[4],_wv[5],_wv[6])};
  (Fld F, double V)? FindF(string k) { int i=Array.FindIndex(RFs,x=>x.K==k); return i>=0?(RFs[i],_rv[i]):(i=Array.FindIndex(WFs,x=>x.K==k))>=0?(WFs[i],_wv[i]):null; }
  void ApplyC(WeldRecipeCatalogDto? r, WeldWeaveCatalogDto? w) {
    if (!_fr) return;
    if (r is not null) { _r.Clear(); _rr.Clear(); foreach (var s in r.Recipes) { _rr[s.Slot]=s.SavedRevision; if (!s.Deleted) _r[s.Slot]=s; } }
    if (w is not null) { _wm.Clear(); _wr.Clear(); foreach (var s in w.Weaves) { _wr[s.Slot]=s.SavedRevision; if (!s.Deleted) _wm[s.Slot]=s; } }
    Rebuild(); Ru(); }
  void Rebuild() {
    _sy=true; _ro.Clear(); _ro.AddRange(_r.Keys.OrderBy(k=>k)); _wo.Clear(); _wo.AddRange(_wm.Keys.OrderBy(k=>k));
    _rL.ItemsSource=_ro.Select(s=>F($"#{s:D2} {_r[s].RecipeId} {_r[s].WireFeedMmMin:F0} {_r[s].VoltageV:F1}V")).ToList();
    _wL.ItemsSource=_wo.Select(s=>F($"#{s:D2} {_wm[s].WeaveId} {_wm[s].Pattern} A={_wm[s].AmplitudeMm:F1}")).ToList(); _sy=false; }
  void SyncPrv() { if (!_fr) ClrPrv(); else _pk()?.SetPreviewSeam(_prv=TH.BuildSeamPreview(in _sn,(int)_rv[0],Pat,_wv[1],_wv[2])); }
  bool SyncR() { SyncPrv(); return true; } void ClrPrv() { _prv=null; _pk()?.SetPreviewSeam(null); }
  void OpenN(string k) => OpenKp(CreateKeypadForField(k),d=>CommitKeypadResult(k,d),()=>CanEdit);
  bool RunP(CobotCommandResult r, string m) { if (!r.Ok) return Er(r.ErrorCode,r.Detail); _=_dc!.PollNow(); return Done(m); }
  bool Done(string m) { Ok(m); Ru(); return true; } bool Er(string c, string d="") { Err(c,d); Ru(); return false; }
  void Ru() {
    bool ed=CanEdit; _dryP.IsVisible=IsDry; var ws=_fr?_sn.WeldState:null; var bw=_fr?_sn.BurstWeldState:null;
    bool flt=ws?.WeldState=="FAULT_LATCHED"||bw?.WeldState=="FAULT_LATCHED";
    _arcT.Text=ws is not null?WF.FormatArcBadge(true,ws):bw is not null?(bw.ArcOn?"ARC ON (BURST)":$"ARC OFF ({bw.WeldState})"):WF.UnknownBadge;
    _arcP.Background=flt?T.FaultRed:(ws?.ArcOn==true||bw?.ArcOn==true)?T.WarningAmber:T.SubtleBg; _arcT.Foreground=flt?Brushes.White:T.TextPrimary;
    (_mon.Text,_rm.Text,_flt.Text)=TH.FmtWeldMon(_fr,in _sn);
    _stpB.IsEnabled=true; _a["dry"].IsEnabled=ed; _a["ack"].IsEnabled=CanAck; _a["ovl"].IsEnabled=CanOvl; _a["start"].IsEnabled=CanStart; _a["ref"].IsEnabled=_fr;
    En(ed,_rB,_dB,_wB,_pC,_a["rdel"],_a["wdel"]); _a["rsav"].IsEnabled=_a["ract"].IsEnabled=ed&&RecOk; _a["wsav"].IsEnabled=_a["wact"].IsEnabled=ed&&WvOk;
    void Up(Fld[] fs, double[] vs) { for (int i=0; i<fs.Length; i++) { var b=_n[fs[i].K]; TH.SetBtn(b,F($"{fs[i].L}:{vs[i]:0.##} {fs[i].U} ✎")); b.IsEnabled=ed; } }
    Up(RFs,_rv); Up(WFs,_wv); }
}
