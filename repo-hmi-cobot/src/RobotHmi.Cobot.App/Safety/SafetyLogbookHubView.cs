using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Shell; using RobotHmi.Cobot.Viewport3D; using RobotHmi.Protocol;
using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.Safety;
using B = Button; using DC = Bridge.CobotDaemonClient; using M = CellOperatingMode; using MT = PolyScopeMainTab; using MW = OmniCoreMainWindow; using RD = RuntimeDiagAndSupportView;
using ST = MultitaskSidebarTab; using T = DesignSystem.PolyScopeXTokens; using TB = TextBlock; using TS = TelemetrySnapshotV11;
using U = ApplicationLauncherView; using UR = HmiUserRole; using VG = Viewport3DHudOverlay; using ZV = SafetyZoneValidation;

public sealed class SafetyLogbookHubView : UserControl {
  const string RS = "cobot/logbook-safety", RY = "cobot/system-info", CE = "CORRUPT_WORKSPACE_ZONE_REGISTRY", UE = "UNLOCK_PRECONDITION_FAILED", CWZ = "CONFIGURE_WORKSPACE_ZONES", AB = "APPLY_BLOCKED";
  DC? _dc; MW _w; CobotShellHost _h; Func<bool> _cl; SafetyWorkspaceZonesView _zv; StructuredLogbookView _lg;
  int[] _rp = [0]; Dictionary<string, B> _bt = new(Ord); B[] _nv = new B[5];
  ContentControl _sh = new() { Name = "SafetyHubStage", Margin = new(6, 0, 0, 0) }; Control _kp, _sp; Border _lp, _pp, _ap, _lvp, _op;
  TB _lt, _ct, _st, _et, _kt, _s2, _as, _ot; TextBox _up; CheckBox _ac;
  Action? _lv; bool _fr, _un, _bs; SafetyBannerEvaluation _ev = OffEval; M _md = M.ManualT1; UR _rl = UR.Operator; TS _sn; string _rob = "Offline", _ppl = "", _ec = ""; long _pm; int _sec;

  public SafetyWorkspaceZonesView ZonesView => _zv; public StructuredLogbookView LogbookView => _lg; public RD DiagView { get; private set; } = null!;
  public Control LogbookSidebarControl => _lg.SidebarControl; public IReadOnlyList<JointLimitRowInfo> JointLimitRows => _zv.JointLimitRows;
  public int ActiveSectionIndex => _sec; public bool IsUnlocked => _un; public bool IsPasscodePromptVisible => _pp.IsVisible; public bool IsApplyPromptVisible => _ap.IsVisible;
  public bool IsLeavePromptVisible => _lvp.IsVisible; public bool IsSafetyOverviewVisible => _op.IsVisible; public IReadOnlyDictionary<string, B> ActionButtons => _bt;
  public B UnlockLockButton => _bt["ul"]; public B ApplyButton => _bt["ap"]; public IReadOnlyList<B> NavTreeButtons => _nv;
  public TextBox UnlockPasscodeBox => _up; public CheckBox ApplyConfirmCheckBox => _ac; public string DisplayedChecksum => _ct.Text ?? "";
  public string DisplayedOverviewText => _ot.Text ?? ""; public string DisplayedStatus => _st.Text ?? ""; public string LastErrorCode => _ec;

  SafetyLogbookHubView(DC? dc, MW w, Func<bool> cl, VG sg, Func<string, bool> hn, Func<string, bool> jn) {
    _dc = dc; _w = w; _h = w.ShellHost; _cl = cl; Margin = new(10); _zv = new(dc, () => w, cl, sg, OnZ, () => SelectSection(3)); _lg = new(dc, cl, hn, jn);
    var (tp, tm, fr, wa, ab) = (T.TextPrimary, T.TextMuted, T.FaultRed, T.WarningAmber, T.AccentBlue);
    static StackPanel R(params Control[] c) => U.Row(8, c);
    _lp = T.CreatePill("", T.SubtleBg, tm, out _lt); _ct = U.Mono("", tp, 12); _st = Tx("Safety LOCKED (RO).", tm); _et = Tx("", fr, true);
    _up = U.Box("SafetyAdminPasscodeBox", "Passcode", max: 64); _up.PasswordChar = '•';
    Ab(_bt, "Saf_", ("ul","Unlock Safety",128,1,OnUl), ("ap","Apply Zones",120,3,PromptApplyZones), ("ds","Discard",86,0,()=>{ _zv.DiscardDrafts(); _st.Text="Discarded."; }),
      ("cu","Verify & Unlock",134,1,()=>TryUnlockWithPasscode(_up.Text??"")), ("ca","Execute Apply",134,3,()=>_=ApplyZonesWithPromptAsync()), ("st","Stay",84,1,Clv), ("dl","Discard & Leave",140,5,Dd));
    _pp = Pop(T.AmberTint, wa, U.H("SafetyAdmin Unlock", 12), _up, R(Bt("SPc","Cancel",80,0,Wp), _bt["cu"]));
    _as = U.Mono("", tp, 11); _ac = new() { Name = "SafetyApplyConfirmChk", Content = "Confirm Apply Zones.", MinHeight = 48 };
    _ac.IsCheckedChanged += (_, _) => _bt["ca"].IsEnabled = _un && _ac.IsChecked == true && _ppl != "" && Ed && !_bs;
    _ap = Pop(T.ErrorTint, fr, U.H("2-Step Apply", 12), _as, _ac, R(Bt("SAc","Cancel",80,0,CnA), _bt["ca"]));
    _lvp = Pop(T.AmberTint, wa, Tx("Unsaved zones — Stay or Discard.", T.AmberText, true), R(_bt["st"], _bt["dl"]));
    _ot = U.Mono("", tp, 12);
    _op = Pop(T.SurfaceBg, ab, U.H("Safety Overview (RO)", 14), _ot, R(Bt("SOe","Safety Settings",140,1,Co), Bt("SOc","Close",80,0,Co)));
    _op.Name = "SafetyOverviewModalOverlay"; _kt = U.Mono("", tp, 11); _s2 = U.Mono("", tp, 11);
    _kp = Sc(C6(U.H("Kernel Limits (RO)", 14), Tx("Shield 1 kHz HARD_REJECT (RO · No Bypass)", T.AmberText), _kt));
    _sp = Sc(C6(U.H("Safety I/O (RO)", 14), _s2, Bt("SCm","Communication I/O",172,2,()=>TryLeaveSafety(()=>_h.NavigateTo("cobot/communication")))));
    var tr = U.Col(6); string[] nl = ["Kernel Limits", "Joint Limits", "Safety I/O", "Workspace Zones", "Logbook (6x3)"];
    for (int i = 0; i < 5; i++) { int x = i; _nv[i] = Bt($"SafetyNav_{i}", nl[i], 158, 0, () => SelectSection(x)); _nv[i].HorizontalAlignment = HorizontalAlignment.Stretch; }
    tr.Children.AddRange(_nv);
    Content = U.DockEnd(U.Col(6, U.Card(Wrap(_lp,_ct,_bt["ul"],_bt["ap"],_bt["ds"])), _st, _et, _pp, _ap, _lvp, _op), Cols("178,*", U.Card(tr), _sh), Dock.Top);
    SelectSection(0); Su();
  }

  public static SafetyLogbookHubView MountAll(VG sg, DC? dc, MW w, Dictionary<string, Control> rv, Func<bool> cl, Action back, out Action unsub) {
    var pp = w.PolyScopePanel; bool Hn(string id) => !Emp(id) && pp.TreeModel.FindNode(id) is not null;
    bool Jn(string id) { if (!Hn(id) || !w.SelectMainTab(MT.Program)) return false;
      if (pp.EditorEngine.ActiveIsrName is not null) { pp.EditorEngine.ActiveIsrName = null; pp.RefreshTreeDisplay(); pp.StructureSidebarView.RefreshFromEngine(); }
      return pp.SelectNodeById(id); }
    var hub = new SafetyLogbookHubView(dc, w, cl, sg, Hn, Jn); var si = w.ModelBackupView.SystemInfoSection;
    if (si.Parent is Panel op) op.Children.Remove(si); else if (si.Parent is ContentControl oc) oc.Content = null;
    hub.DiagView = new(dc, si, () => w, cl, Jn);
    rv[RS] = U.WrapWithBackBar("Safety & Logbook", hub, () => hub.TryLeaveSafety(back)); rv[RY] = U.WrapWithBackBar("System Info", hub.DiagView, back);
    void Pk(object? s, ScenePickEventArgs e) => hub._zv.SelectZoneByViewportNodeId(e.NodeId);
    void Rt(object? s, string r) { if (r != RS) hub.OnHostNavigatedAway(); } void Tb(object? s, MT t) => hub.OnHostNavigatedAway();
    sg.Viewport.EntityPicked += Pk; hub._h.ActiveRouteChanged += Rt; w.NavRails.MainTabSelected += Tb;
    unsub = () => { sg.Viewport.EntityPicked -= Pk; hub._h.ActiveRouteChanged -= Rt; w.NavRails.MainTabSelected -= Tb; }; return hub;
  }

  public void SelectSection(int i) { _sec = Math.Clamp(i, 0, 4); _sh.Content = _sec switch { 1 => _zv.JointLimitsPanel, 2 => _sp, 3 => _zv.ZonesPanel, 4 => _lg, _ => _kp };
    for (int k = 0; k < 5; k++) Sel(_nv[k], k == _sec); if (_sec == 1) _zv.Rj(); else if (_fr && _sec == 4) _lg.RefreshFromDaemonBg(); }
  public void ShowOverview() { Su(); _op.IsVisible = true; } public void CloseOverview() => Co();
  public void OnRoute(string r) { if (r == RS) { _zv.RefreshFromDaemonBg(); _lg.RefreshFromDaemonBg(); FRob(); } else if (r == RY) DiagView?.RefreshAllBg(); }
  public void ShowSidebar(ST t, ContentControl h) {
    if (t == ST.Logbook) { h.Content = LogbookSidebarControl; _lg.RefreshFromDaemonBg(); }
    else if (t == ST.Diagnostics && DiagView is not null) { h.Content = DiagView.DiagnosticsSidebarControl; DiagView.RefreshDiagnosticsBg(); } }
  public void TryLeaveSafety(Action leave) { if (!_zv.HasUnsavedChanges) { Lock("Left"); Co(); leave(); return; } _lv = leave; _lvp.IsVisible = true; }
  public void OnHostNavigatedAway() { if (_un) Lock("Left"); Co(); Wp(); CnA(); Clv(); }
  public void CloseModals() { var ui = Dispatcher.UIThread; if (!ui.CheckAccess()) { ui.Post(CloseModals); return; }
    Lock("Closed"); Co(); _zv.CloseActiveKeypad(); _lg.CloseDetailsModal(); }
  public void ApplyLive(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TS sn) {
    bool pf = _fr; _ev = ev; _md = md; _rl = rl; _sn = sn; _fr = IsFresh(conn, ev, in sn); if (!_fr) _rob = "Offline";
    _zv.ApplyLiveState(ev, conn, in sn); _lg.ApplyLiveState(ev, md, rl, conn, in sn); DiagView?.ApplyLiveState(ev, md, rl, conn, in sn);
    if (_un && !Ed) Lock(!_fr ? "Offline" : _zv.ZoneCorrupt ? "Corrupt" : _md != M.ManualT1 ? "Mode" : _rl != UR.SafetyAdmin ? "Role" : "Busy");
    else if (!Ed && _pp.IsVisible) Wp(); if (!pf && _fr && _h.ActiveRouteId == RS) FRob(); Su();
  }
  public bool TryUnlockWithPasscode(string pc) { Wp();
    string? er = _rl != UR.SafetyAdmin ? "INSUFFICIENT_ROLE" : _zv.ZoneCorrupt ? CE : (!Ed || _dc is not { IsConnected: true }) ? UE : string.IsNullOrEmpty(pc) ? "PASSCODE_REQUIRED" : null;
    if (er is not null) return Fl(er); var r = _dc!.SwitchUserRole(UR.SafetyAdmin, pc); if (!r.Ok) return Fl(r.ErrorCode, r.Detail);
    _dc.PollNow(); if (!La(null) || _zv.ZoneCorrupt) return Fl(UE);
    _un = true; _ec = _et.Text = ""; _zv.SetUnlocked(true); _st.Text = "Safety UNLOCKED (SafetyAdmin T1)."; Su(); return true;
  }
  public void Lock(string r = "Locked") { _un = false; Wp(); CnA(); _zv.SetUnlocked(false); _st.Text = $"Safety LOCKED ({r})."; Su(); }
  public void PromptApplyZones() { if (!_un || !_zv.HasUnsavedChanges || !Ed) return; if (!_zv.TryBuildApplyPayload(out var pl, out var ec)) { Fl(ec); return; }
    _ppl = pl!.ToJsonString(); _pm = _zv.MutSeq; _as.Text = _zv.BuildChangeSummary(); _ac.IsChecked = false; _bt["ca"].IsEnabled = false; _ap.IsVisible = true; }
  public async Task<bool> ApplyZonesWithPromptAsync(ITwoStepSafetyPrompt? ov = null) {
    var z = _zv; string? er = _bs ? "APPLY_IN_PROGRESS" : !_un ? "SAFETY_LOCKED" : !z.HasUnsavedChanges ? "NO_UNSAVED_CHANGES" : z.ZoneCorrupt ? CE : !La(null) ? "PRECONDITION_FAILED" : null;
    if (er is not null) { if (!_bs) CnA(); return Fl(er); } if (!z.TryBuildApplyPayload(out var pl, out var ec)) { CnA(); return Fl(ec); }
    bool up = ov is null && _h.UsesDefaultSafetyPrompt; string sj = pl!.ToJsonString();
    bool Pin() => !up || (_ap.IsVisible && _ac.IsChecked == true && _ppl != "" && sj == _ppl);
    if (!Pin()) { CnA(); return Fl(AB); } var dc = _dc!; long ep = dc.SessionEpoch, m0 = z.MutSeq; _bs = true; _bt["ca"].IsEnabled = false;
    try {
      var pr = ov ?? (up ? new FailClosedTwoStepSafetyPrompt((_, _) => new((true, true))) : _h.SafetyPrompt);
      var ls = dc.LastSnapshot; var v = await pr.RequestConfirmationAsync(new(CWZ, "Apply Zones", z.BuildChangeSummary(), UR.SafetyAdmin, true, true), ls.OperatingMode, Wr(in ls));
      if (!v.Approved || !v.OperatorConfirmedCheckmark) return Fl(AB, v.Reason);
      dc.PollNow(); if (!_un || z.ZoneCorrupt || !Pin() || z.MutSeq != m0 || !La(ep) || !z.TryBuildApplyPayload(out var p2, out _) || p2!.ToJsonString() != sj) { Lock("TOCTOU"); return Fl("TOCTOU_ABORTED"); }
      var res = dc.SendCommand(CWZ, p2); if (!res.Ok) return Fl(res.ErrorCode, res.Detail);
      if (res.Envelope?.Type != "WORKSPACE_ZONES_CONFIGURED" || ZV.J64(res.Envelope.Payload?["revision"]) is not (> 0UL and var rev)) return Fl("INVALID_ZONE_ACK");
      dc.PollNow(); z.MarkApplied(rev); z.RefreshFromDaemon(); if (_un) Lock($"Applied Rev {rev}");
      if (!_cl()) _w.ApplySafetyBanner(dc.LastSafetyBanner); return true;
    } catch (Exception e) { return Fl("APPLY_ERROR", e.Message); } finally { _bs = false; CnA(); Su(); }
  }
  void OnZ() { if (_un && !Ed) Lock(_zv.ZoneCorrupt ? "Corrupt" : "Locked"); else if (!Ed && _pp.IsVisible) Wp();
    if (!_bs && _ap.IsVisible && (_ppl == "" || _zv.MutSeq != _pm || !_zv.TryBuildApplyPayload(out var pl, out _) || pl!.ToJsonString() != _ppl)) CnA(); Su(); }
  UR Wr(in TS s) => s.BurstStatus is { } b ? HmiUserRoleMapper.FromWire(b.UserRole) : _rl;
  bool Ed => ZV.ReadyAdm(_fr, _ev, in _sn, _md, _rl) && !_zv.ZoneCorrupt;
  bool La(long? ep) => _dc is { IsConnected: true } d && (ep is null || d.SessionEpoch == ep) && d.LastSnapshot is var s && ZV.ReadyAdm(true, d.LastSafetyBanner, in s, s.OperatingMode, Wr(in s));
  void OnUl() { if (_un) Lock("Manual"); else if (Ed) { _up.Text = ""; _pp.IsVisible = true; } }
  void Co() => _op.IsVisible = false; void Wp() { _up.Text = ""; _pp.IsVisible = false; }
  void CnA() { _ap.IsVisible = false; _ac.IsChecked = false; _ppl = ""; _bt["ca"].IsEnabled = false; }
  void Clv() { _lvp.IsVisible = false; _lv = null; } void Dd() { var a = _lv; Clv(); _zv.DiscardDrafts(); Lock("Discarded"); a?.Invoke(); }
  bool Fl(string c, string d = "") { _ec = c; _et.Text = d == "" ? c : $"{c}: {d}"; return false; }
  void FRob() { if (!_fr) return; PollBg(_dc, _rp, _cl, () => Rd(_dc!, "GET_ACTIVE_ROBOT", p => JStr(p?["model_id"]) is { } m ? $"{m}({ZV.J64(p!["num_joints"]) ?? 0}D)" : null)
    ?? Rd(_dc!, "GET_ROBOT_CATALOG", p => JStr(p?["active_model_id"])), s => { if (_fr && s is not null) { _rob = s; Su(); } }); }
  static ScrollViewer Sc(Control c) => new() { Content = c }; static Border C6(params Control[] c) => U.Card(U.Col(6, c));
  static TB Tx(string s, IBrush c, bool b = false) => T.MakeText(s, 11, c, b ? FontWeight.Bold : FontWeight.SemiBold, true);
  static Border Pop(IBrush bg, IBrush br, params Control[] cs) => U.Card(U.Col(6, cs), bg, br, vis: false);
  void Su() {
    var z = _zv; bool u = _un, dr = z.HasUnsavedChanges && !_bs; string ck = _fr ? PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in _sn, (int)z.ZoneRevision) : "---- / ----";
    _ct.Text = $"Checksum: {ck}"; _lt.Text = u ? "UNLOCKED (SafetyAdmin T1)" : "LOCKED (READ-ONLY)";
    _lp.Background = u ? RD.OkTint : T.SubtleBg; _lt.Foreground = u ? T.SafeGreen : T.TextMuted;
    var ul = _bt["ul"]; ul.Content = u ? "Lock Safety" : "Unlock Safety"; ul.Background = u ? T.WarningAmber : T.AccentBlue; ul.IsEnabled = u || Ed;
    _bt["ap"].IsEnabled = u && dr && Ed; _bt["ds"].IsEnabled = dr;
    (_kt.Text, _s2.Text, _ot.Text) = ZV.FmtHub(_fr, in _sn, _rob, ck, _lt.Text, _md, _rl, _ev.BannerText, z.ZoneRevision, z.CartesianZones.Count, z.AxisZones.Count);
  }
}
