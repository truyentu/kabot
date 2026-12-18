using Avalonia; using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.DesignSystem; using RobotHmi.Cobot.PolyScope; using RobotHmi.Cobot.Shell; using RobotHmi.Protocol;
using B = Avalonia.Controls.Button; using CF = RobotHmi.Cobot.Move.TeachCaptureFormat; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient;
using DM = RobotHmi.Protocol.DeadmanSwitchPosition; using FW = Avalonia.Media.FontWeight; using M = RobotHmi.Protocol.CellOperatingMode;
using MT = RobotHmi.Cobot.Move.MoveSubTab; using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using TB = Avalonia.Controls.TextBlock;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView; using UR = RobotHmi.Abstractions.HmiUserRole;
namespace RobotHmi.Cobot.Move;
public enum MoveSubTab { Move, Joints, Tcp, Positioner }
public enum TeachCaptureFormat { JointSi, CartesianBase }
/// <summary>M5-01 Move Sidebar (4 sub-tabs + pinned 68px 3-pos Touch Deadman) &amp; M5-06 Teach Quick Capture.</summary>
public sealed class MoveSidebarView : UserControl {
  public const double MinDeadmanHeightPx = 68.0, MinDeadmanGapPx = 12.0, OverwriteThresholdMm = 5.0, OverwriteThresholdDeg = 2.0; private const double MaxT1 = JogDeadmanCoordinator.MaxManualT1Scale;
  private const string OvReq = "CONFIRM_OVERWRITE_REQUIRED";
  private static readonly IBrush DmAmber = T.Brush(0xD9, 0x77, 0x06), DmGreen = T.Brush(0x16, 0xA3, 0x4A), DmRed = T.Brush(0xDC, 0x26, 0x26);
  private readonly DC? _dc; private readonly Dictionary<MT, B> _tabs = []; private readonly ContentControl _subHost = new() { Name = "MoveSubTabHost" };
  private readonly TB _dmDiag, _teachSt, _wpCnt, _ovTxt; private readonly Border _ovCard, _dmBox;
  private readonly B _t1B, _fmtB, _recB, _savB, _capB, _dmB, _pnB;
  private OmniCoreMainWindow? _win; private EventHandler? _navEv, _winEv; private Func<bool> _cl = () => false; private PolyScopeWorkspacePanel? _ps; private Action? _onMut, _onFrames; private TouchNumericKeypadDialog? _kp;
  private TelemetrySnapshotV11 _snap; private SafetyBannerEvaluation _eval; private M _mode = M.ManualT1; private UR _role = UR.Operator;
  private CF _fmt = CF.JointSi; private DM _dm = DM.Released; private double _t1 = MaxT1; private int _wp; private bool _fresh, _conn, _burst; private string? _ovNodeId; private (long E, int A, int R, ushort M) _extProbe;
  public MT ActiveSubTab { get; private set; } = MT.Move; public CF CaptureFormat => _fmt;
  public CartesianJogControl CartesianControl { get; } public MixedNdofJointsControl JointsControl { get; } public PositionerRtcpJogControl PositionerControl { get; }
  public IReadOnlyDictionary<MT, B> SubTabButtons => _tabs; public B DeadmanHoldButton => _dmB; public B DeadmanPanicButton => _pnB; public Border DeadmanBarContainer => _dmBox;
  public B T1ScaleButton => _t1B; public B RecordWaypointButton => _recB; public B SaveTeachPathButton => _savB; public TextBox TeachJobIdBox { get; }
  public B CaptureFormatToggleButton => _fmtB; public B CapturePoseToNodeButton => _capB; public B ConfirmOverwriteButton { get; } public B CancelOverwriteButton { get; }
  public double JogT1Scale => _t1; public DM DisplayedDeadmanPosition => _dm;
  public string DisplayedDeadmanDiag => _dmDiag.Text ?? ""; public string DisplayedTeachStatus => _teachSt.Text ?? "";
  public int DisplayedRecordedWaypoints => _wp; public bool IsOverwriteConfirmVisible => _ovCard.IsVisible; public string LastErrorCode { get; private set; } = "";
  public MoveSidebarView(DC? dc = null) {
    _dc = dc; _eval = dc?.LastSafetyBanner ?? new(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "DISCONNECTED");
    Func<double> gs = () => _t1; Func<Window?> gw = () => _win; Func<bool> cl = () => _cl();
    CartesianControl = new(dc, gs, gw, cl); JointsControl = new(dc, gs, gw, cl);
    PositionerControl = new(dc, gs, gw, cl, OnExtCountChanged); PositionerControl.JumpToFramesRequested += (_, _) => _onFrames?.Invoke();
    var tg = MoveUi.BuildSubTabs(_tabs, t => SelectSubTab(t));
    _t1B = CBtn("MoveT1ScaleBtn", "T1: 0.10", 74, () => _ = OpenScaleKpAsync());
    _fmtB = CBtn("TeachFmtToggleBtn", "Joint SI", 74, () => SetCaptureFormat(_fmt == CF.JointSi ? CF.CartesianBase : CF.JointSi), T.AccentBlueTint, T.AccentBlue);
    _recB = CBtn("TeachRecordWpBtn", "Rec WP", 68, () => RecordWaypoint());
    TeachJobIdBox = U.Box("TeachJobIdBox", "teach_job_01", 76, 64); TeachJobIdBox.Text = "teach_job_01";
    _savB = CBtn("TeachSavePathBtn", "Save", 52, () => SaveTeachPath());
    _wpCnt = T.MakeText("WP:0", 11, T.TextMuted, FW.SemiBold); _wpCnt.VerticalAlignment = VerticalAlignment.Center;
    _capB = U.Btn("TeachCaptureNodeBtn", "+ Insert New Move Node at Current Pose", 160, 52, () => CapturePoseToTree(false), T.SafeGreen, Brushes.White);
    _capB.HorizontalAlignment = HorizontalAlignment.Stretch; _ovTxt = T.MakeText("", 11, T.AmberText, FW.Bold, true);
    ConfirmOverwriteButton = U.Btn("TeachConfirmOvBtn", "Overwrite", 90, 44, () => CapturePoseToTree(true), DmRed, Brushes.White);
    CancelOverwriteButton = U.Btn("TeachCancelOvBtn", "Cancel", 68, 44, HideOv);
    _ovCard = U.Card(U.DockEnd(U.Row(4, CancelOverwriteButton, ConfirmOverwriteButton), _ovTxt, Dock.Right), T.AmberTint, T.WarningAmber, vis: false);
    _teachSt = T.MakeText("", 11, T.TextMuted, wrap: true); _teachSt.IsVisible = false;
    var tr = new WrapPanel { Children = { _t1B, _fmtB, _recB, TeachJobIdBox, _savB, _wpCnt } }; foreach (var x in tr.Children) x.Margin = new(0, 0, 2, 2);
    var tc = U.Card(U.Col(4, tr, _capB, _ovCard, _teachSt), T.CanvasBg);
    _dmB = MoveUi.BuildDmBtn(MinDeadmanHeightPx, DmAmber); MoveUi.WireHold(_dmB, () => SetDeadmanPosition(DM.CenterEnabled), OnDmPtrLost);
    _pnB = U.Btn("MoveDeadmanPanicBtn", "PANIC", 68, 44, () => SetDeadmanPosition(DM.PanicPressed), DmRed, Brushes.White);
    MoveUi.WirePress(_pnB, () => SetDeadmanPosition(DM.PanicPressed));
    _dmDiag = U.Mono("HB: 0 | STOP: 0 | Pos: Released", T.TextMuted, 10);
    _dmBox = U.Card(U.Col(4, _dmB, U.DockEnd(_pnB, _dmDiag, Dock.Right)), T.SurfaceBg, T.BorderLine); _dmBox.Margin = new(0, MinDeadmanGapPx, 0, 0);
    Content = U.DockEnd(U.Col(6, tg, tc), U.DockEnd(_dmBox, _subHost, Dock.Bottom), Dock.Top); SelectSubTab(MT.Move); RefreshAllUi();
  }
  public void BindShell(OmniCoreMainWindow w, Func<bool> cl, Action onMut, Func<string, bool> onRoute) {
    UnbindShell(); _win = w; _cl = cl; _ps = w.PolyScopePanel; _onMut = onMut; _onFrames = () => onRoute("cobot/frames-zones");
    JointsControl.BindViewport(w.Viewport); _navEv = (_, _) => OnSidebarDeactivating(); _winEv = (_, _) => OnWindowDeactivated();
    w.NavRails.MoveSidebarDeactivating += _navEv; w.Deactivated += _winEv; RefreshTeachUi(); }
  public void SyncAccessGates(M m, UR r) { _mode = m; _role = r; if (m != M.ManualT1) LockHolds("mode_lock"); RefreshAllUi(); }
  internal void ShowIn(ContentControl host) { if (!ReferenceEquals(host.Content, this)) host.Content = this; OnSidebarActivated(); }
  public bool SelectSubTab(MT tab) {
    if (!Enum.IsDefined(tab) || (tab == MT.Positioner && PositionerControl.ExtAxisCount <= 0)) return false;
    StopImmediate("subtab_switch", DM.Released); CartesianControl.ResetRelativeDelta(); HideOv(); ActiveSubTab = tab;
    _subHost.Content = tab switch { MT.Joints => JointsControl, MT.Tcp => CartesianControl.TcpTabView, MT.Positioner => PositionerControl, _ => CartesianControl };
    foreach (var (k, b) in _tabs) MoveUi.StyleSel(b, k == tab); if (tab == MT.Positioner) PositionerControl.RefreshExternalAxesBg(); return true; }
  public bool SetJogT1Scale(double s) {
    if (!double.IsFinite(s) || s is < 0.01 or > MaxT1) { LastErrorCode = "INVALID_T1_SCALE"; return false; }
    _t1 = s; _t1B.Content = string.Create(MoveUi.Inv, $"T1: {s:0.00}"); LastErrorCode = ""; return true; }
  public void SetCaptureFormat(CF f) { _fmt = f; _fmtB.Content = f == CF.JointSi ? "Joint SI" : "Cart Base"; HideOv(); }
  public void RefreshTeachState() => RefreshTeachUi(); public void ReleaseDeadman(string reason = "released") => StopImmediate(reason, DM.Released);
  public void OnSidebarActivated() { RefreshAllUi(); if (_fresh && _snap.JointPositions is { } jp && jp.ActiveJoints > jp.ArmDof) PositionerControl.RefreshExternalAxesBg(); }
  public void OnSidebarDeactivating() {
    if (!Dispatcher.UIThread.CheckAccess()) { CartesianControl.CancelLoop(); _dc?.OnTouchPointerCanceledOrLost(); Dispatcher.UIThread.Post(OnSidebarDeactivating); return; }
    CloseKeypads(); HideOv(); CartesianControl.ResetRelativeDelta(); StopImmediate("sidebar_deactivating", DM.Released); }
  public void OnWindowDeactivated() => StopImmediate("window_deactivated", DM.Released);
  public void OnWindowClosed() { UnbindShell(); CloseKeypads(); StopImmediate("window_closed", DM.Released); }
  public void SetDeadmanPosition(DM pos) {
    if (pos == DM.CenterEnabled) {
      if (!_fresh || _eval.MotionLocked || _mode != M.ManualT1 || _dc is null || !_dc.WindowHasFocus || !_dc.ControlAuthority.CanDispatchMutators) { RefreshDmUi(); return; }
      _dc.SetTouchDeadmanPosition(DM.CenterEnabled); _dm = _dc.TouchDeadmanHeld ? DM.CenterEnabled : DM.Released; RefreshDmUi(); return; }
    var tgt = pos == DM.PanicPressed ? DM.PanicPressed : DM.Released; StopImmediate(tgt == DM.PanicPressed ? "panic_pressed" : "deadman_released", tgt); }
  protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e) { CloseKeypads(); CartesianControl.ResetRelativeDelta(); StopImmediate("detached", DM.Released); base.OnDetachedFromVisualTree(e); }
  public void ApplyTelemetrySnapshot(in TelemetrySnapshotV11 snap) {
    bool c = _dc?.IsConnected ?? false, fr = c && snap.Freshness == ConnectionFreshnessState.ConnectedFresh;
    ApplyLiveState(_dc?.LastSafetyBanner ?? _eval, fr ? snap.OperatingMode : _mode, _role, c, in snap); }
  public void ApplyLiveState(SafetyBannerEvaluation eval, M mode, UR role, bool conn, in TelemetrySnapshotV11 snap) {
    _eval = eval; _mode = mode; _role = role; _conn = conn; _snap = snap; _fresh = MoveUi.IsFresh(conn, eval, in snap);
    _burst = _fresh && RobotStatePopoverView.IsBurstOrJobActive(snap.Status, snap.BurstStatus); _wp = _fresh ? (snap.Status?.RecordedWaypoints ?? 0) : 0;
    if (!_fresh || eval.MotionLocked || mode != M.ManualT1 || (_dc is not null && !_dc.ControlAuthority.CanDispatchMutators)) { if (!_fresh) _extProbe = default; LockHolds("safety_or_mode_lock"); }
    CartesianControl.ApplyLiveState(eval, mode, conn, in snap); JointsControl.ApplyLiveState(eval, mode, conn, in snap); PositionerControl.ApplyLiveState(eval, mode, conn, in snap);
    if (_fresh && snap.JointPositions is { ActiveJoints: >= 3 and <= 11 } jp && jp.ActiveJoints > Math.Clamp(jp.ArmDof, 3, Math.Min(7, jp.ActiveJoints))) ProbeExtOnce(jp);
    else if (_fresh) { _extProbe = default; PositionerControl.ClearStateForNoExtAxes(); }
    RefreshAllUi(); }
  public bool RecordWaypoint() {
    if (!GuardTeach(out var err, out var jp)) return FailTeach(err);
    if (!MoveUi.ValidTele(jp!, _fmt)) return FailTeach("TELEMETRY_INVALID");
    var r = _dc!.RecordWaypoint(_fmt == CF.JointSi ? "JOINT" : "CARTESIAN"); if (!r.Ok) return FailTeach(r.ErrorCode, r.Detail);
    _ = _dc.PollNow(); _wp = _dc.LastSnapshot.Status?.RecordedWaypoints ?? (_wp + 1);
    LastErrorCode = ""; SetSt($"WP recorded ({_wp}).", T.SafeGreen); RefreshTeachUi(); return true; }
  public bool SaveTeachPath(string? jobId = null) {
    if (!GuardTeach(out var err, out _)) return FailTeach(err);
    string id = (jobId ?? TeachJobIdBox.Text ?? "").Trim(); if (!CobotAxisProjection.IsSafeId(id)) return FailTeach("INVALID_JOB_ID");
    var r = _dc!.SaveTeachPath(id); if (!r.Ok) return FailTeach(r.ErrorCode, r.Detail);
    LastErrorCode = ""; SetSt($"Teach path saved: {id}", T.SafeGreen); return true; }
  public bool CapturePoseToTree(bool confirmedOverwrite = false) {
    if (!GuardTeach(out var err, out var jp)) return FailTeach(err);
    if (_ps is null || !_ps.EditorEngine.IsMainProgramEditable) return FailTeach("EDITOR_LOCKED");
    if (!MoveUi.ValidTele(jp!, _fmt)) return FailTeach("TELEMETRY_INVALID");
    var eng = _ps.EditorEngine; var sel = eng.GetSelectedNode();
    if (sel is not null && MoveUi.IsCapMove(sel.Kind)) {
      if (!confirmedOverwrite && MoveUi.NeedsOvConfirm(sel, jp!, out var dm)) { _ovNodeId = sel.NodeId; _ovTxt.Text = $"Overwrite '{sel.NodeId}' ({dm})?"; _ovCard.IsVisible = true; return FailTeach(OvReq, _ovTxt.Text); }
      if (confirmedOverwrite && _ovNodeId is not null && _ovNodeId != sel.NodeId) { HideOv(); return FailTeach("SELECTION_CHANGED"); }
      HideOv(); var (ok, code) = eng.EditSelectedNode(n => MoveUi.ApplyPose(n, jp!, _fmt)); if (!ok) return FailTeach(code);
      NotifyMut($"Updated '{sel.NodeId}'."); return true; }
    HideOv(); bool js = _fmt == CF.JointSi;
    var nw = new SkillFlowTreeNode { Kind = js ? SkillFlowNodeKind.MoveJ : SkillFlowNodeKind.MoveL, Label = js ? "Taught MoveJ" : "Taught MoveL", SpeedMmS = 100.0, VelScale = 0.25 };
    MoveUi.ApplyPose(nw, jp!, _fmt); var (iOk, iCode) = eng.InsertAfterSelected(nw); if (!iOk) return FailTeach(iCode);
    NotifyMut($"Inserted '{nw.NodeId}'."); return true; }
  private void LockHolds(string r) { CloseKeypads(); HideOv(); if (_dm == DM.CenterEnabled) StopImmediate(r, DM.Released); else EndAllHolds(r); }
  private void OnDmPtrLost() { if (_dm == DM.CenterEnabled || _dc is { TouchDeadmanHeld: true } or { IsJogOrBstepActive: true }) ReleaseDeadman("pointer_lost"); }
  private void ProbeExtOnce(JointPositionsDto jp) { var k = (_dc?.SessionEpoch ?? 0, jp.ActiveJoints, jp.ArmDof, jp.JointKindMask11); if (k != _extProbe) { _extProbe = k; PositionerControl.RefreshExternalAxesBg(); } }
  private void StopImmediate(string r, DM pos) {
    _dm = pos; CartesianControl.CancelLoop(); if (_dc is not null) { if (pos == DM.PanicPressed) _dc.SetTouchDeadmanPosition(DM.PanicPressed); else _dc.OnTouchPointerCanceledOrLost(); }
    _ps?.BurstBar.EndBstepHold(r); EndAllHolds(r); RefreshDmUi(); }
  private void EndAllHolds(string r) { CartesianControl.EndHold(r); JointsControl.EndHold(r); PositionerControl.EndHold(r); }
  private void CloseKeypads() { MoveUi.CloseKp(ref _kp); CartesianControl.CloseActiveKeypad(); JointsControl.CloseActiveKeypad(); PositionerControl.CloseActiveKeypad(); }
  private void OnExtCountChanged(int cnt) { _tabs[MT.Positioner].IsEnabled = _fresh && cnt > 0; if (cnt <= 0 && ActiveSubTab == MT.Positioner) SelectSubTab(MT.Move); }
  private void RefreshAllUi() { _tabs[MT.Positioner].IsEnabled = _fresh && PositionerControl.ExtAxisCount > 0; RefreshDmUi(); RefreshTeachUi(); }
  private void RefreshDmUi() {
    bool authOk = _dc is null || _dc.ControlAuthority.CanDispatchMutators;
    bool lk = !_fresh || _eval.MotionLocked || _mode != M.ManualT1 || !authOk;
    if (_dm == DM.CenterEnabled && (lk || _dc is { TouchDeadmanHeld: false })) _dm = _dc?.TouchDeadmanPosition ?? DM.Released;
    _dmB.IsEnabled = !lk; _pnB.IsEnabled = _dc is not null || _conn;
    (_dmB.Background, _dmB.Content) = !authOk && _fresh ? (T.SubtleBg, "MASTERSHIP LOCKED (ICD-07)")
      : lk ? (T.SubtleBg, "MOTION LOCKED (T1 + SAFE)") : _dm switch {
      DM.CenterEnabled => (DmGreen, "DEADMAN ENGAGED (T1 · 100 ms HB)"), DM.PanicPressed => (DmRed, "PANIC PRESSED — JOG STOPPED"), _ => (DmAmber, "HOLD DEADMAN (T1) · RELEASED") };
    _dmB.Foreground = lk ? T.TextMuted : Brushes.White; _dmDiag.Text = $"HB: {_dc?.KeepaliveSentCount ?? 0} | STOP: {_dc?.JogStopDispatchedCount ?? 0} | Pos: {_dm}"; }
  private void RefreshTeachUi() {
    bool authOk = _dc is null || _dc.ControlAuthority.CanDispatchMutators;
    bool ok = _fresh && authOk && _mode == M.ManualT1 && _role >= UR.Expert && !_burst, mv = _ps?.EditorEngine.GetSelectedNode() is { } s && MoveUi.IsCapMove(s.Kind);
    _recB.IsEnabled = _savB.IsEnabled = TeachJobIdBox.IsEnabled = ok && _dc is not null; _capB.IsEnabled = ok && _ps is { EditorEngine.IsMainProgramEditable: true };
    _capB.Content = mv ? "Capture Pose -> Node" : "+ Insert New Move Node at Current Pose"; _wpCnt.Text = $"WP:{_wp}";
    if (!ok || (_ovNodeId is not null && !string.Equals(_ovNodeId, _ps?.EditorEngine.SelectedNodeId, StringComparison.Ordinal))) HideOv(); }
  private async Task OpenScaleKpAsync() {
    if (_kp is not null || !_fresh || _cl() || _win is null) return; long ep = _dc?.SessionEpoch ?? 0; var kp = _kp = new("Jog T1 Scale", "ratio", _t1, 0.01, MaxT1);
    try { await kp.ShowDialog(_win); } catch { return; } finally { MoveUi.CloseKp(ref _kp, kp); } if (!_cl() && _fresh && (_dc?.SessionEpoch ?? 0) == ep && kp.ConfirmedValue is { } v) SetJogT1Scale(v); }
  private bool GuardTeach(out string err, out JointPositionsDto? jp) => MoveUi.GuardTeach(_fresh, _dc is not null, _mode, _role, _burst, _snap.JointPositions, out err, out jp);
  private void NotifyMut(string m) {
    if (_ps!.BurstBar.CompileState == BurstCompileState.CompiledOk) _ps.BurstBar.MarkModifiedRecompileRequired();
    _ps.RefreshTreeDisplay(); _ps.RefreshStructureSidebar(); _onMut?.Invoke(); LastErrorCode = ""; SetSt(m, T.SafeGreen); RefreshTeachUi(); }
  private bool FailTeach(string c, string? m = null) { LastErrorCode = c; SetSt(m ?? c, T.FaultRed); return false; }
  private void SetSt(string m, IBrush fg) { _teachSt.Text = m; _teachSt.Foreground = fg; _teachSt.IsVisible = !_ovCard.IsVisible && m.Length > 0; }
  private void HideOv() { _ovCard.IsVisible = false; _ovNodeId = null; if (LastErrorCode == OvReq) _teachSt.Text = ""; _teachSt.IsVisible = !string.IsNullOrEmpty(_teachSt.Text); }
  private void UnbindShell() { if (_win is null) return; if (_navEv is not null) _win.NavRails.MoveSidebarDeactivating -= _navEv; if (_winEv is not null) _win.Deactivated -= _winEv; _navEv = _winEv = null; }
  private static B CBtn(string n, string t, double w, Action a, IBrush? bg = null, IBrush? fg = null) { var b = U.Btn(n, t, w, 44, a, bg, fg); b.Padding = new(2, 2); b.FontSize = 12; return b; }
}
internal static partial class MoveUi {
  internal const string DmErr = "Hold Deadman (T1) & keep window focused.";
  private static readonly string[] Viols = ["", "POSITION", "VELOCITY", "ACCELERATION", "CARTESIAN", "SINGULARITY", "STALE_FEEDBACK",
    "SERVO_FAULT", "ESTOP", "PROCESS", "COLLISION", "INVALID_INPUT", "INVALID_CONFIG", "STALE_COMMAND", "INVALID_ABI"];
  internal static string FormatViol(int c) => c > 0 && c < Viols.Length ? "RT_V_" + Viols[c] : $"RT_VIOLATION_{c}";
}
