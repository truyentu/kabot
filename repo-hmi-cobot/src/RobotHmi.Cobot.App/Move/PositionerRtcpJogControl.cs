using Avalonia.Controls; using Avalonia.Input; using Avalonia.Interactivity; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.DesignSystem; using RobotHmi.Cobot.PolyScope; using RobotHmi.Protocol;
using B = Avalonia.Controls.Button; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient; using EA = RobotHmi.Protocol.ExternalAxesStateDto;
using EI = RobotHmi.Protocol.ExternalAxisItemDto; using FW = Avalonia.Media.FontWeight; using K = RobotHmi.Cobot.PolyScope.SkillFlowNodeKind;
using M = RobotHmi.Protocol.CellOperatingMode; using PM = RobotHmi.Cobot.Move.PositionerJogMode; using SB = RobotHmi.Abstractions.SafetyBannerEvaluation;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using TB = Avalonia.Controls.TextBlock; using TS = RobotHmi.Protocol.TelemetrySnapshotV11;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView; using ZS = RobotHmi.Protocol.MultiSeamCadZoneStateDto;
namespace RobotHmi.Cobot.Move;
public enum PositionerJogMode { IndependentAxis, LockedTcpRtcp }
public sealed record PositionerAxisRowHandle(int ExtIndex, int JointIndex, string Name, string Type, B MinusButton, B PlusButton, TB ValueText, TB LimitText);
/// <summary>M5-05 Positioner &amp; Coordinated RTCP Jog (GET_EXTERNAL_AXES, SET_POSITIONER_ANGLE, JOG_RTCP_COORDINATED).</summary>
public sealed class PositionerRtcpJogControl : UserControl {
  private readonly DC? _dc; private readonly Func<double> _getScale; private readonly Func<Window?> _getWin; private readonly Func<bool> _cl;
  private readonly Action<int>? _onExtCnt; private readonly StackPanel _axesPanel = new() { Spacing = 8 }; private readonly List<PositionerAxisRowHandle> _rows = [];
  private readonly TB _calibTxt, _metTxt, _lockTxt, _errTxt; private readonly Border _lockCard; private readonly B _indB, _rtB, _jmpB, _refB, _stpB;
  private TouchNumericKeypadDialog? _kp; private EA? _ext; private ZS? _zn; private PM _mode = PM.IndependentAxis;
  private double[]? _liveQ11; private int _liveActJ, _poll, _holdIdx = -1; private bool _fresh, _canBase; private long _ep, _extGen;
  private bool IsRtcp => _mode == PM.LockedTcpRtcp;
  public PM ActiveMode => _mode; public EA? ExternalAxesState => _ext; public ZS? ZoneState => _zn;
  public int ExtAxisCount => _ext?.ExtAxisCount ?? 0; public B IndependentModeButton => _indB; public B RtcpModeButton => _rtB;
  public B JumpToFramesButton => _jmpB; public B RefreshButton => _refB; public B StepSizeButton => _stpB; public IReadOnlyList<PositionerAxisRowHandle> AxisRows => _rows;
  public string DisplayedCalibSummary => _calibTxt.Text ?? ""; public string DisplayedRtcpMetrics => _metTxt.Text ?? "";
  public string DisplayedLockReason => _lockTxt.Text ?? ""; public string DisplayedError => _errTxt.Text ?? "";
  public string LastErrorCode { get; private set; } = ""; public double JogStepDeg { get; private set; } = 5.0; public double JogStepMm { get; set; } = 20.0;
  public bool IsHoldingJog => _holdIdx >= 0; public event EventHandler? JumpToFramesRequested;
  public PositionerRtcpJogControl(DC? dc, Func<double> getScale, Func<Window?> getWin, Func<bool> cl, Action<int>? onExtCnt = null) {
    _dc = dc; _getScale = getScale; _getWin = getWin; _cl = cl; _onExtCnt = onExtCnt;
    _calibTxt = T.MakeText("Calib: UNKNOWN · No external axes", 12, T.TextPrimary, FW.SemiBold, true);
    _metTxt = U.Mono("RTCP Locked Err: — mm | Max TCP: — mm/s", T.TextMuted, 11);
    _lockTxt = T.MakeText("", 11, T.FaultRed, FW.Bold, true); _errTxt = T.MakeText("", 11, T.FaultRed, FW.SemiBold, true);
    _indB = U.Btn("PosModeIndepBtn", "Independent Axis", 134, 44, () => SetMode(PM.IndependentAxis));
    _rtB = U.Btn("PosModeRtcpBtn", "Locked-TCP RTCP", 134, 44, () => SetMode(PM.LockedTcpRtcp));
    _jmpB = U.Btn("PosJumpFramesBtn", "Open Frames Calib", 148, 44, () => JumpToFramesRequested?.Invoke(this, EventArgs.Empty), T.AccentBlue, Brushes.White);
    _jmpB.IsVisible = false; _refB = U.Btn("PosRefreshBtn", "Refresh", 84, 44, () => RefreshExternalAxesState());
    _stpB = U.Btn("PosStepDegBtn", "Step: 5.0°", 96, 44, () => _ = OpenStepKpAsync());
    _lockCard = U.Card(U.DockEnd(_jmpB, _lockTxt, Dock.Right), T.ErrorTint, T.FaultRed, vis: false);
    Content = new ScrollViewer { Content = U.Col(8, U.Card(U.Col(4, _calibTxt, _metTxt)), _lockCard, U.Row(6, _indB, _rtB), U.Row(6, _stpB, _refB), _axesPanel, _errTxt) };
    SetMode(PM.IndependentAxis);
  }
  public bool SetMode(PM m) { if (!Enum.IsDefined(m)) return false; if (m == PM.LockedTcpRtcp && !RtcpOk(out var why)) { LastErrorCode = why; _errTxt.Text = why; return false; } EndHold("mode"); _mode = m; RefreshBtns(); return true; }
  public bool SetJogStepDeg(double d) { if (!double.IsFinite(d) || d is <= 0.0 or > JogDeadmanCoordinator.MaxJointStepDeg) return false; JogStepDeg = d; _stpB.Content = string.Create(MoveUi.Inv, $"Step: {d:0.#}°"); return true; }
  public void EndHold(string reason = "released") { bool was = _holdIdx >= 0; _holdIdx = -1; if (was) { _dc?.EndJogHold(); if (_fresh && reason == "pos_rel") RefreshExternalAxesBg(); } }
  public void ClearStateForNoExtAxes() { Interlocked.Increment(ref _extGen); if (_ext is not null || _zn is not null || _rows.Count > 0 || IsHoldingJog) ClearState(); }
  public void CloseActiveKeypad() => MoveUi.CloseKp(ref _kp);
  public EA? RefreshExternalAxesState() {
    if (_dc is not { IsConnected: true } d) { ClearState(); return null; }
    long ep = d.SessionEpoch; var ext = d.GetExternalAxesState(); var zn = d.GetMultiSeamCadZoneState();
    if (!d.IsConnected || d.SessionEpoch != ep) { ClearState(); return null; }
    var ls = d.LastSnapshot; if (!_fresh && MoveUi.IsFresh(true, d.LastSafetyBanner, in ls)) _fresh = true; _ep = ep; ApplyExternalAxesState(ext, zn); return ext; }
  public void RefreshExternalAxesBg() {
    if (_dc is not { IsConnected: true } d || Interlocked.Exchange(ref _poll, 1) != 0) return; long ep = d.SessionEpoch, eg = Interlocked.Read(ref _extGen);
    _ = Task.Run(() => {
      try {
        var ext = d.GetExternalAxesState(); var zn = d.GetMultiSeamCadZoneState();
        Dispatcher.UIThread.Post(() => { if (!_cl() && d.IsConnected && d.SessionEpoch == ep && Interlocked.Read(ref _extGen) == eg) ApplyExternalAxesState(ext, zn); });
      } catch { } finally { Volatile.Write(ref _poll, 0); } }); }
  public void ApplyExternalAxesState(EA? ext, ZS? zn) {
    int prev = ExtAxisCount; _ext = _fresh ? ext : null; _zn = _fresh ? zn : null;
    bool same = _fresh && ext is { Configured: true } && _rows.Count == ext.Axes.Count;
    for (int i = 0; same && i < ext!.Axes.Count; i++) { var a = ext.Axes[i]; var r = _rows[i]; same = r.JointIndex == a.Index && r.Name == a.Name && r.Type == a.Type; }
    bool bad = !_fresh || ext is not { Configured: true, ExtAxisCount: > 0 } || ext.CalibCorrupt || _zn is { ZoneCorrupt: true } || (IsRtcp && !RtcpOk(out _));
    if (IsHoldingJog && (!same || bad)) EndHold("clear");
    RebuildUi(same); RefreshBtns(); if (ExtAxisCount != prev) _onExtCnt?.Invoke(ExtAxisCount); }
  public bool BeginAxisHold(int ei, int sign) {
    if (_ext is { CalibCorrupt: true }) return Fail("corrupt_positioner_calib_registry");
    if (_zn is { ZoneCorrupt: true }) return Fail("corrupt_workspace_zone_registry");
    if (!_fresh || !_canBase || _dc is null || _holdIdx >= 0 || sign is not (-1 or 1) || _ext is not { Configured: true } ext || ei < 0 || ei >= ext.Axes.Count) return false;
    if (!_dc.TouchDeadmanHeld || !_dc.WindowHasFocus) return Fail("ENABLE_OR_FOCUS_REQUIRED", MoveUi.DmErr);
    var ax = ext.Axes[ei]; bool pr = ax.Type == "prismatic";
    if (!ValidLim(ax, pr, out double mn, out double mx)) return Fail("positioner_angle_out_of_limits");
    double st = sign * (pr ? JogStepMm : JogStepDeg), tgt = CurDisp(ax, pr) + st;
    if (!double.IsFinite(tgt) || tgt < mn - 1e-6 || tgt > mx + 1e-6) return Fail("positioner_angle_out_of_limits");
    var rot = ext.Axes.Where(a => a.Type != "prismatic").ToList(); int ri = pr ? -1 : rot.FindIndex(a => a.Index == ax.Index);
    if (IsRtcp) {
      if (!RtcpOk(out var why)) return Fail(why); if (pr || ri is < 0 or > 1) return Fail("RTCP_ROTARY_ONLY");
      var r = _dc.BeginRtcpCoordinatedJog(ri == 0 ? st : 0.0, ri == 1 ? st : 0.0, 0.45, _getScale()); if (!r.Ok) return Fail(r.ErrorCode, r.Detail);
    } else if (pr || ri is < 0 or > 1) { if (!_dc.TryBeginMixedJointJog(ax.Index, st, _getScale())) return Fail("JOG_REJECTED", _dc.LastJogError); }
    else {
      double e1 = rot.Count > 0 ? CurDisp(rot[0], false) : 0.0, e2 = rot.Count > 1 ? CurDisp(rot[1], false) : 0.0; if (ri == 0) e1 = tgt; else e2 = tgt;
      var r = _dc.BeginPositionerAngleMove(e1, e2, _getScale()); if (!r.Ok) return Fail(r.ErrorCode, r.Detail); }
    LastErrorCode = ""; _errTxt.Text = ""; _holdIdx = ei; return true; }
  public void ApplyLiveState(SB ev, M mode, bool conn, in TS snap) {
    bool fr = MoveUi.IsFresh(conn, ev, in snap); long ep = _dc?.SessionEpoch ?? 0;
    if (!fr) { _fresh = _canBase = false; _liveQ11 = null; _liveActJ = 0; ClearState(); _ep = 0; return; }
    if (_ep != 0 && ep != _ep) { _liveQ11 = null; _liveActJ = 0; ClearState(); }
    _fresh = true; _ep = ep;
    if (snap.JointPositions is { } jp && (jp.Q11 ?? jp.QRad) is { } qs && CobotAxisProjection.TryProjectAxes(qs, jp.ActiveJoints, jp.JointKindMask11, out _)) { _liveQ11 = qs.ToArray(); _liveActJ = jp.ActiveJoints; }
    else { _liveQ11 = null; _liveActJ = 0; }
    _canBase = ev.State == SafetyBannerState.SafeReady && !ev.MotionLocked && mode == M.ManualT1 && !MoveUi.IsNonJogBusy(in snap, allowTraj: IsHoldingJog);
    if (!_canBase && IsHoldingJog) EndHold("gate_lost"); else if (IsHoldingJog && _dc is not null && (!_dc.TouchDeadmanHeld || !_dc.WindowHasFocus)) EndHold("deadman_lost");
    if (_ext is { Configured: true } ext)
      for (int i = 0; i < _rows.Count && i < ext.Axes.Count; i++) { var a = ext.Axes[i]; bool pr = a.Type == "prismatic"; _rows[i].ValueText.Text = string.Create(MoveUi.Inv, $"{a.Name}: {CurDisp(a, pr):F2} {(pr ? "mm" : "deg")}"); }
    RefreshBtns(); }
  private static bool ValidLim(EI a, bool pr, out double mn, out double mx) {
    mn = mx = 0; if (!double.IsFinite(a.QMinRad) || !double.IsFinite(a.QMaxRad) || a.QMinRad >= a.QMaxRad) return false;
    mn = MoveUi.ToDisp(a.QMinRad, pr); mx = MoveUi.ToDisp(a.QMaxRad, pr); return double.IsFinite(mn) && double.IsFinite(mx) && mn < mx; }
  private double CurDisp(EI ax, bool pr) => _liveQ11 is not null && ax.Index >= 0 && ax.Index < _liveActJ && ax.Index < _liveQ11.Length && double.IsFinite(_liveQ11[ax.Index])
    ? MoveUi.ToDisp(_liveQ11[ax.Index], pr) : (pr ? ax.QMm : ax.QDeg);
  private void ClearState() { Interlocked.Increment(ref _extGen); EndHold("clear"); CloseActiveKeypad(); int p = ExtAxisCount; _ext = null; _zn = null; RebuildUi(false); RefreshBtns(); if (p != 0) _onExtCnt?.Invoke(0); }
  private bool RtcpOk(out string why) {
    why = _ext is not { Configured: true, ExtAxisCount: > 0 } e ? "external_axes_unavailable"
      : e.CalibCorrupt ? "corrupt_positioner_calib_registry" : _zn is { ZoneCorrupt: true } ? "corrupt_workspace_zone_registry" : !e.Verified ? "positioner_not_verified" : "";
    return why.Length == 0; }
  private void RebuildUi(bool same) {
    if (!_fresh || _ext is not { Configured: true } ext) { _rows.Clear(); _axesPanel.Children.Clear(); _calibTxt.Text = "Calib: UNKNOWN (Offline / Stale)"; _metTxt.Text = "RTCP Locked Err: — mm | Max TCP: — mm/s"; return; }
    string ver = ext.CalibCorrupt ? "CORRUPT" : ext.Verified ? string.Create(MoveUi.Inv, $"VERIFIED ({ext.MaxVerifyDeviationMm:F3} mm)") : "UNVERIFIED";
    _calibTxt.Text = $"Ext: {ext.ExtAxisCount} | Base:{(ext.BaseCalibrated ? "OK" : "NO")} · WP:{(ext.WorkpieceCalibrated ? "OK" : "NO")} · {ver} ({ext.CalibState})";
    _metTxt.Text = _zn is { Configured: true } z
      ? string.Create(MoveUi.Inv, $"RTCP Err: {z.LastJogLockedErrMm:F3} mm | Max TCP: {z.LastJogMaxTcpMmS:F1} mm/s | Zones:{(z.ZoneCorrupt ? "CORRUPT" : z.LastZoneVerdict)}") : "RTCP Locked Err: — mm | Max TCP: — mm/s";
    if (!same) { _rows.Clear(); _axesPanel.Children.Clear(); }
    for (int i = 0; i < ext.Axes.Count; i++) {
      int ei = i; var ax = ext.Axes[i]; bool pr = ax.Type == "prismatic", fl = ValidLim(ax, pr, out double mn, out double mx); string u = pr ? "mm" : "deg", tg = pr ? "LIN" : "ROT";
      string vs = string.Create(MoveUi.Inv, $"{ax.Name}: {CurDisp(ax, pr):F2} {u}"), ls = fl ? string.Create(MoveUi.Inv, $"[{tg}] [{mn:F1}..{mx:F1}] {u}") : $"[{tg}] [UNKNOWN]";
      if (same) { _rows[i].ValueText.Text = vs; _rows[i].LimitText.Text = ls; continue; }
      var vt = U.Mono(vs, T.TextPrimary, 12); var lt = T.MakeText(ls, 10, T.TextMuted);
      var mb = MkHold($"PosMinus_{i}", "−", ei, -1); var pb = MkHold($"PosPlus_{i}", "+", ei, +1);
      _rows.Add(new(ei, ax.Index, ax.Name, ax.Type, mb, pb, vt, lt)); _axesPanel.Children.Add(U.Card(U.DockEnd(U.Row(6, mb, pb), U.Col(2, vt, lt), Dock.Right), T.SurfaceBg)); } }
  private void RefreshBtns() {
    bool has = _fresh && _ext is { Configured: true, ExtAxisCount: > 0 }, cor = _ext is { CalibCorrupt: true }, zc = _zn is { ZoneCorrupt: true }, rOk = RtcpOk(out var why);
    if (IsRtcp && !rOk) _mode = PM.IndependentAxis;
    _lockCard.IsVisible = _fresh && (cor || (has && (zc || !_ext!.Verified)));
    _lockTxt.Text = cor ? "corrupt_positioner_calib_registry — Positioner LOCKED" : zc ? "corrupt_workspace_zone_registry — Positioner/RTCP LOCKED" : !rOk ? $"RTCP Locked ({why}) — Calibrate in Frames" : "";
    _jmpB.IsVisible = has && !cor && !_ext!.Verified; _indB.IsEnabled = has && !cor && !zc; _rtB.IsEnabled = has && rOk;
    MoveUi.StyleSel(_indB, !IsRtcp); MoveUi.StyleSel(_rtB, IsRtcp); _stpB.IsEnabled = has && !cor && !zc; _refB.IsEnabled = _fresh;
    bool en = has && _canBase && !cor && !zc && (!IsRtcp || rOk); int rotN = 0;
    foreach (var r in _rows) { bool okAx = !IsRtcp || (r.Type != "prismatic" && rotN++ < 2); r.MinusButton.IsEnabled = r.PlusButton.IsEnabled = en && okAx; } }
  private async Task OpenStepKpAsync() {
    if (_kp is not null || !_fresh || _cl() || _getWin() is not { } ow) return;
    long ep = _dc?.SessionEpoch ?? 0; var kp = _kp = new("Positioner Step", "deg", JogStepDeg, 0.5, JogDeadmanCoordinator.MaxJointStepDeg);
    try { await kp.ShowDialog(ow); } catch { return; } finally { MoveUi.CloseKp(ref _kp, kp); } if (!_cl() && _fresh && (_dc?.SessionEpoch ?? 0) == ep && kp.ConfirmedValue is { } v) SetJogStepDeg(v); }
  private B MkHold(string n, string t, int ei, int s) {
    var b = T.CreateTouchButton(n, t, 50, 50, T.AccentBlueTint, T.AccentBlue); b.FontWeight = FW.Bold; b.FontSize = 18;
    MoveUi.WireHold(b, () => BeginAxisHold(ei, s), () => { if (_holdIdx == ei) EndHold("pos_rel"); }); return b; }
  private bool Fail(string c, string? d = null) { LastErrorCode = c; _errTxt.Text = string.IsNullOrEmpty(d) ? c : $"{c}: {d}"; return false; }
}
internal static partial class MoveUi {
  private const RoutingStrategies HoldRt = RoutingStrategies.Tunnel | RoutingStrategies.Bubble; private const double MaxC = SkillFlowTreeModel.MaxCoordAbs;
  internal static bool IsFresh(bool conn, SB ev, in TS s) => conn && s.Freshness == ConnectionFreshnessState.ConnectedFresh && ev.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry);
  internal static bool IsNonJogBusy(in TS s, bool allowTraj = false) =>
    (s.Status?.RunnerState is "HOMING" or "STOPPING_HOLD" || (!allowTraj && s.Status?.RunnerState == "TRAJECTORY_ACTIVE")) || s.Status?.JobState is "RUNNING" or "PAUSED" or "PAUSING" or "STOPPING" ||
    s.BurstStatus?.OrchestratorState is "RUNNING_BURST" or "PAUSED" or "WAITING_IO" or "ISR_BRAKING" or "ISR_ACTIVE" || (s.BurstStatus?.PausedInSeam ?? false);
  internal static void StyleSel(B b, bool act) { b.Background = act ? T.AccentBlueTint : T.SubtleBg; b.BorderBrush = act ? T.AccentBlue : T.BorderLine; b.Foreground = act ? T.AccentBlue : T.TextPrimary; }
  internal static void WirePress(B b, Action onPress) {
    PointerPressedEventArgs? lp = null;
    b.AddHandler(InputElement.PointerPressedEvent, (_, pe) => { if (ReferenceEquals(lp, pe) || (pe.Pointer.Type == PointerType.Mouse && !pe.GetCurrentPoint(b).Properties.IsLeftButtonPressed)) return; lp = pe; onPress(); }, HoldRt); }
  internal static void WireHold(B b, Action onPress, Action onRelease) {
    PointerReleasedEventArgs? lr = null; WirePress(b, onPress);
    b.AddHandler(InputElement.PointerReleasedEvent, (_, pe) => { if (ReferenceEquals(lr, pe)) return; lr = pe; onRelease(); }, HoldRt);
    b.PointerCaptureLost += (_, _) => onRelease(); b.PointerExited += (_, _) => onRelease(); }
  internal static bool IsCapMove(K k) => k is K.MoveJ or K.MoveL or K.MoveCirc or K.MoveSlin or K.MovePtpSpline;
  internal static bool ValidTele(JointPositionsDto jp, TeachCaptureFormat fmt) => fmt == TeachCaptureFormat.CartesianBase
    ? jp.TcpXyzMm is { Length: 3 } x && jp.TcpRpyRad is { Length: 3 } r && x.Concat(r).All(v => double.IsFinite(v) && Math.Abs(v) <= MaxC)
    : (jp.Q11 ?? jp.QRad) is { } s && CobotAxisProjection.TryProjectAxes(s, jp.ActiveJoints, jp.JointKindMask11, out _) && s.Take(jp.ActiveJoints).All(v => double.IsFinite(v) && Math.Abs(v) <= MaxC);
  internal static void ApplyPose(SkillFlowTreeNode n, JointPositionsDto jp, TeachCaptureFormat fmt) {
    if (fmt == TeachCaptureFormat.CartesianBase) { n.TargetXyzRpyMmRad = [jp.TcpXyzMm[0], jp.TcpXyzMm[1], jp.TcpXyzMm[2], jp.TcpRpyRad[0], jp.TcpRpyRad[1], jp.TcpRpyRad[2]]; n.TargetQRad = n.TargetQDeg = null; return; }
    double[] src = jp.Q11 ?? jp.QRad, q = new double[11]; Array.Copy(src, q, jp.ActiveJoints); n.TargetQRad = q; n.TargetQDeg = n.TargetXyzRpyMmRad = null; }
  internal static bool GuardTeach(bool fr, bool hasDc, M mode, HmiUserRole role, bool burst, JointPositionsDto? src, out string err, out JointPositionsDto? jp) {
    jp = src; err = !fr || !hasDc ? "DISCONNECTED" : mode != M.ManualT1 ? "MODE_FORBIDDEN" : role < HmiUserRole.Expert ? "INSUFFICIENT_ROLE" : burst ? "BUSY" : jp is null ? "TELEMETRY_INVALID" : ""; return err.Length == 0; }
}
