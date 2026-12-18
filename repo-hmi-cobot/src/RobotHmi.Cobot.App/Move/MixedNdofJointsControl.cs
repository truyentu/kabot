using System.Globalization;
using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.DesignSystem; using RobotHmi.Cobot.PolyScope; using RobotHmi.Cobot.Viewport3D; using RobotHmi.Protocol; using RobotHmi.Scene3D.Core;
using AP = RobotHmi.Cobot.Bridge.CobotAxisProjection; using B = Avalonia.Controls.Button; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient;
using FW = Avalonia.Media.FontWeight; using HU = RobotHmi.Protocol.HmiUnits; using M = RobotHmi.Protocol.CellOperatingMode; using MF = RobotHmi.Cobot.Move.MechanicalUnitFilter;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using TB = Avalonia.Controls.TextBlock; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;
namespace RobotHmi.Cobot.Move;
public enum MechanicalUnitFilter { All, Arm, External }
public sealed class JointAxisRowHandle(int index, string label, bool isPrismatic, string unit, string badge, Border card, B valBtn, B minBtn, B plsBtn, ProgressBar bar, TB limTxt) {
  public int Index { get; } = index; public string Label { get; } = label; public bool IsPrismatic { get; } = isPrismatic; public string Unit { get; } = unit; public string BadgeText { get; } = badge;
  public Border RowCard { get; } = card; public B ValueButton { get; } = valBtn; public B MinusButton { get; } = minBtn; public B PlusButton { get; } = plsBtn;
  public ProgressBar LimitBar { get; } = bar; public TB LimitStatusText { get; } = limTxt;
  public bool IsMinusBlocked { get; internal set; } public bool IsPlusBlocked { get; internal set; } public bool IsNearLimit { get; internal set; } public bool IsAtLimit { get; internal set; }
}
/// <summary>M5-03 Dynamic 3..11 DOF mixed REV/LIN Joints tab, Mechanical Unit filter, limit bars, and FK ghost preview.</summary>
public sealed class MixedNdofJointsControl : UserControl {
  private static readonly IBrush LinBg = T.Brush(0xF3, 0xE8, 0xFF), LinFg = T.Brush(0x7E, 0x22, 0xCE);
  private readonly DC? _dc; private readonly Func<double> _getScale; private readonly Func<Window?> _getWin; private readonly Func<bool> _cl;
  private readonly Dictionary<MF, B> _flts = []; private readonly List<JointAxisRowHandle> _rows = [];
  private readonly StackPanel _rowsPanel = new() { Spacing = 8 }; private readonly TB _banner, _err, _ghostTxt, _noExt; private readonly Border _ghostCard;
  private AvaloniaOpenGlViewportAdapter? _vp; private RobotKinematicsModel3D? _model; private TouchNumericKeypadDialog? _kp;
  private double[]? _q11, _qMin11, _qMax11, _ghostQ; private int _actJ, _armDof, _holdIdx = -1, _lastViol; private ushort _mask; private bool _ok, _canJog, _vpGhost; private MF _flt = MF.All;
  public MF ActiveFilter => _flt; public IReadOnlyDictionary<MF, B> FilterButtons => _flts; public IReadOnlyList<JointAxisRowHandle> AxisRows => _rows;
  public bool IsTelemetryValid => _ok; public string DisplayedStatusBanner => _banner.Text ?? ""; public string DisplayedError => _err.Text ?? "";
  public bool HasGhostPreview => LastGhostFk is not null; public FkResult3D? LastGhostFk { get; private set; } public double[]? GhostTargetQSi => _ghostQ?.ToArray();
  public string DisplayedGhostSummary => _ghostTxt.Text ?? ""; public B ClearGhostButton { get; }
  public double RevoluteStepDeg { get; set; } = 5.0; public double PrismaticStepMm { get; set; } = 20.0; public bool IsHoldingJog => _holdIdx >= 0;
  public event EventHandler<FkResult3D?>? GhostPreviewChanged;
  public MixedNdofJointsControl(DC? dc, Func<double> getScale, Func<Window?> getWin, Func<bool> cl) {
    _dc = dc; _getScale = getScale; _getWin = getWin; _cl = cl;
    _banner = T.MakeText("UNKNOWN / STALE", 12, T.FaultRed, FW.Bold, true); _err = T.MakeText("", 11, T.FaultRed, FW.SemiBold, true);
    _noExt = T.MakeText("No external axes configured.", 11, T.TextMuted, wrap: true); _noExt.IsVisible = false;
    _ghostTxt = U.Mono("Ghost FK: Inactive (0 real motion)", T.AmberText, 11);
    ClearGhostButton = U.Btn("JointClearGhostBtn", "Clear Ghost", 100, 44, ClearGhostPreview, T.SurfaceBg, T.AmberText);
    _ghostCard = U.Card(U.DockEnd(ClearGhostButton, _ghostTxt, Dock.Right), T.AmberTint, T.WarningAmber, vis: false);
    var fr = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6 };
    foreach (var (f, l) in new[] { (MF.All, "All"), (MF.Arm, "Arm"), (MF.External, "External") }) { var flt = f; var b = U.Btn("JointFilter_" + flt, l, 84, 44, () => SetFilter(flt)); _flts[flt] = b; fr.Children.Add(b); }
    Content = new ScrollViewer { Content = U.Col(8, _banner, fr, _ghostCard, _noExt, _rowsPanel, _err) }; SetFilter(MF.All);
  }
  public void BindViewport(AvaloniaOpenGlViewportAdapter? vp) => _vp = vp;
  public void SetKinematicsModel(RobotKinematicsModel3D? m) => _model = m;
  public void CloseActiveKeypad() => MoveUi.CloseKp(ref _kp);
  public void EndHold(string reason = "released") { _ = reason; bool was = _holdIdx >= 0; _holdIdx = -1; if (was) _dc?.EndJogHold(); }
  public void SetFilter(MF f) { if (!Enum.IsDefined(f)) return; EndHold("filter"); _flt = f; foreach (var (k, b) in _flts) MoveUi.StyleSel(b, k == f); ApplyVis(); }
  public bool BeginJointHold(int idx, int sign) {
    if (!_ok || !_canJog || _dc is null || _holdIdx >= 0 || sign is not (-1 or 1) || idx < 0 || idx >= _actJ || idx >= _rows.Count) return false;
    var r = _rows[idx];
    if ((sign < 0 && r.IsMinusBlocked) || (sign > 0 && r.IsPlusBlocked)) { _err.Text = $"RT_V_POSITION: {r.Label} at limit."; return false; }
    if (!_dc.TouchDeadmanHeld || !_dc.WindowHasFocus) { _err.Text = MoveUi.DmErr; return false; }
    double d = sign * (r.IsPrismatic ? PrismaticStepMm : RevoluteStepDeg);
    if (!AP.TryConvertDisplayDeltaToSi(d, r.IsPrismatic, out _)) { _err.Text = "INVALID_JOG_DELTA"; return false; }
    if (!_dc.TryBeginMixedJointJog(idx, d, _getScale())) { if (_ok && _dc.IsConnected) _err.Text = string.IsNullOrEmpty(_dc.LastJogError) ? "JOG_JOINT rejected." : _dc.LastJogError; return false; }
    _err.Text = ""; _holdIdx = idx; return true; }
  public bool PreviewJointTargetDisplayValue(int idx, double targetDisp) {
    if (!_ok || _q11 is null || idx < 0 || idx >= _actJ || !double.IsFinite(targetDisp)) return false;
    bool pris = ((_mask >> idx) & 1) != 0; double si = pris ? HU.MmToMeters(targetDisp) : HU.DegToRad(targetDisp);
    if (!double.IsFinite(si) || Math.Abs(si) > SkillFlowTreeModel.MaxCoordAbs) return false;
    if (TryBounds(idx, out double mn, out double mx, out _, out _) && (si < mn - 1e-6 || si > mx + 1e-6)) { _err.Text = "PREVIEW_OUT_OF_LIMITS"; return false; }
    double[] cand = _ghostQ is { Length: var l } && l == _actJ ? [.. _ghostQ] : [.. _q11.Take(_actJ)]; cand[idx] = si;
    bool hasMdl = _model is not null && _model.Joints.Count == _actJ; var mdl = hasMdl ? _model! : BuildFallback(_actJ, _armDof, _mask);
    FkResult3D fk; try { fk = NdofKinematics3D.ComputeFk(mdl, cand.AsSpan(0, _actJ)); } catch { _err.Text = "PREVIEW_FK_ERROR"; return false; }
    var p = fk.WorldTcp.P; var r = fk.WorldTcpRpyRad;
    if (!double.IsFinite(p.X + p.Y + p.Z + r.X + r.Y + r.Z)) { _err.Text = "PREVIEW_FK_ERROR"; return false; }
    double rx = HU.RadToDeg(r.X), ry = HU.RadToDeg(r.Y), rz = HU.RadToDeg(r.Z);
    if (!double.IsFinite(rx + ry + rz)) { _err.Text = "PREVIEW_FK_ERROR"; return false; }
    _ghostQ = cand; LastGhostFk = fk;
    _ghostTxt.Text = string.Create(MoveUi.Inv, $"{(hasMdl ? "Ghost FK" : "[SCHEMATIC] Ghost FK")} (0 motion): ({p.X:F1},{p.Y:F1},{p.Z:F1})mm | ({rx:F1},{ry:F1},{rz:F1})°"); _ghostCard.IsVisible = true;
    if (VpFree()) { var sb = new Scene3DFrameBuilder(); sb.SetRobotState(mdl, fk); sb.SetHighlightedTag("tcp"); var g = sb.BuildDiffSnapshot(0, 0); _vp!.SyncSceneGraph(in g); _vpGhost = true; }
    GhostPreviewChanged?.Invoke(this, fk); return true; }
  public void ClearGhostPreview() {
    bool h = LastGhostFk is not null || _ghostQ is not null; _ghostQ = null; LastGhostFk = null; _ghostCard.IsVisible = false;
    if (_vpGhost && VpFree()) { var g = new Scene3DFrameBuilder().BuildDiffSnapshot(0, 0); _vp!.SyncSceneGraph(in g); }
    _vpGhost = false; if (h) GhostPreviewChanged?.Invoke(this, null); }
  private bool VpFree() => _vp is not null && _vp.SyncedObbCount == 0 && _vp.SyncedSeamCount == 0 && _vp.SyncedEnvelopeCount == 0;
  public void ApplyLiveState(SafetyBannerEvaluation ev, M mode, bool conn, in TelemetrySnapshotV11 snap) {
    bool fr = MoveUi.IsFresh(conn, ev, in snap); var jp = fr ? snap.JointPositions : null; double[]? qSrc = jp?.Q11 ?? jp?.QRad;
    if (!fr || jp is null || !AP.TryProjectAxes(qSrc, jp.ActiveJoints, jp.JointKindMask11, out var slots)) {
      _ok = _canJog = false; _q11 = _qMin11 = _qMax11 = null; EndHold("stale"); CloseActiveKeypad(); ClearGhostPreview(); _err.Text = ""; _lastViol = 0;
      _banner.Text = "UNKNOWN / STALE"; _banner.Foreground = T.FaultRed;
      foreach (var r in _rows) { r.ValueButton.Content = AP.UnconfiguredSlotText; r.ValueButton.IsEnabled = r.MinusButton.IsEnabled = r.PlusButton.IsEnabled = false; } return; }
    _ok = true; _canJog = ev.State == SafetyBannerState.SafeReady && !ev.MotionLocked && mode == M.ManualT1 && !MoveUi.IsNonJogBusy(in snap);
    if (!_canJog && IsHoldingJog) EndHold("gate_lost"); else if (IsHoldingJog && _dc is not null && (!_dc.TouchDeadmanHeld || !_dc.WindowHasFocus)) EndHold("deadman_lost");
    int arm = Math.Clamp(jp.ArmDof, 3, Math.Min(7, jp.ActiveJoints));
    if (_actJ != jp.ActiveJoints || _armDof != arm || _mask != jp.JointKindMask11 || _rows.Count != jp.ActiveJoints)
    { EndHold("morph"); CloseActiveKeypad(); ClearGhostPreview(); _actJ = jp.ActiveJoints; _armDof = arm; _mask = jp.JointKindMask11; RebuildRows(slots); }
    _q11 = qSrc!.ToArray(); _qMin11 = jp.QMin11?.ToArray(); _qMax11 = jp.QMax11?.ToArray();
    _banner.Text = $"{_actJ} DOF ({_armDof} Arm + {_actJ - _armDof} Ext) · ADR-009"; _banner.Foreground = T.TextPrimary;
    for (int i = 0; i < _actJ; i++) UpdateRow(_rows[i], slots[i], _q11[i], mode == M.ManualT1); ApplyVis();
    int viol = snap.Status?.LastViolationCode ?? 0;
    if (viol > 0) _err.Text = MoveUi.FormatViol(viol); else if (!string.IsNullOrEmpty(_dc?.LastJogError)) _err.Text = _dc.LastJogError; else if (_lastViol > 0) _err.Text = "";
    _lastViol = viol; }
  private void RebuildRows(CobotAxisReadout[] slots) {
    _rows.Clear(); _rowsPanel.Children.Clear();
    for (int i = 0; i < _actJ; i++) {
      int idx = i; bool pr = slots[i].IsPrismatic; string lbl = i < _armDof ? $"J{i + 1}" : $"E{i - _armDof + 1}", bgTxt = pr ? "LIN [mm]" : "REV [°]";
      var pill = T.CreatePill(bgTxt, pr ? LinBg : T.AccentBlueTint, pr ? LinFg : T.AccentBlue, out _);
      var vb = U.Btn($"JointVal_{i}", slots[i].DisplayText, 104, 44, () => _ = OpenKpAsync(idx), T.CanvasBg, T.TextPrimary); vb.FontFamily = new("Consolas, Monospace");
      var mb = MkHold($"JointMinus_{i}", "−", idx, -1); var pb = MkHold($"JointPlus_{i}", "+", idx, +1);
      var bar = new ProgressBar { Minimum = 0, Maximum = 100, Value = 50, Height = 8, Foreground = T.AccentBlue, Background = T.SubtleBg }; var lt = T.MakeText("", 10, T.TextMuted);
      var card = U.Card(U.Col(4, U.DockEnd(U.Row(6, mb, vb, pb), U.Row(6, T.MakeText(lbl, 13, T.TextPrimary, FW.Bold), pill), Dock.Right), bar, lt), T.SurfaceBg);
      _rows.Add(new(i, lbl, pr, slots[i].Unit, bgTxt, card, vb, mb, pb, bar, lt)); _rowsPanel.Children.Add(card); } }
  private void UpdateRow(JointAxisRowHandle r, CobotAxisReadout sl, double qSi, bool t1) {
    r.ValueButton.Content = sl.DisplayText; r.ValueButton.IsEnabled = t1;
    if (TryBounds(r.Index, out double mn, out double mx, out double mnD, out double mxD)) {
      double f = Math.Clamp((qSi - mn) / (mx - mn), 0.0, 1.0); bool lo = qSi <= mn + 1e-6, hi = qSi >= mx - 1e-6, nr = !lo && !hi && (f < 0.05 || f > 0.95);
      r.IsMinusBlocked = lo; r.IsPlusBlocked = hi; r.IsAtLimit = lo || hi; r.IsNearLimit = nr; r.LimitBar.Value = f * 100.0; r.LimitBar.Foreground = r.IsAtLimit ? T.FaultRed : nr ? T.WarningAmber : T.AccentBlue;
      r.LimitStatusText.Text = r.IsAtLimit ? string.Create(MoveUi.Inv, $"RT_V_POSITION · [{mnD:F1}..{mxD:F1}] {r.Unit}")
        : nr ? string.Create(MoveUi.Inv, $"NEAR LIMIT (<5%) · [{mnD:F1}..{mxD:F1}] {r.Unit}") : string.Create(MoveUi.Inv, $"[{mnD:F1}..{mxD:F1}] {r.Unit}");
      r.LimitStatusText.Foreground = r.IsAtLimit ? T.FaultRed : nr ? T.AmberText : T.TextMuted; r.MinusButton.IsEnabled = _canJog && !lo; r.PlusButton.IsEnabled = _canJog && !hi;
    } else {
      r.IsMinusBlocked = r.IsPlusBlocked = r.IsAtLimit = r.IsNearLimit = false; r.LimitBar.Value = 50; r.LimitBar.Foreground = T.TextMuted;
      r.LimitStatusText.Text = "Limits: UNKNOWN"; r.LimitStatusText.Foreground = T.TextMuted; r.MinusButton.IsEnabled = r.PlusButton.IsEnabled = _canJog; } }
  private void ApplyVis() {
    int vis = 0; for (int i = 0; i < _rows.Count; i++) { bool v = _flt == MF.All || (_flt == MF.Arm ? i < _armDof : i >= _armDof); _rows[i].RowCard.IsVisible = v; if (v) vis++; }
    _noExt.IsVisible = _flt == MF.External && vis == 0; }
  private bool TryBounds(int i, out double mn, out double mx, out double mnD, out double mxD) {
    mn = mx = mnD = mxD = 0; if (_qMin11 is null || _qMax11 is null || i < 0 || i >= _qMin11.Length || i >= _qMax11.Length) return false;
    mn = _qMin11[i]; mx = _qMax11[i]; double sp = mx - mn; if (!double.IsFinite(mn) || !double.IsFinite(mx) || !double.IsFinite(sp) || sp <= 0.0) return false;
    bool pr = ((_mask >> i) & 1) != 0; mnD = MoveUi.ToDisp(mn, pr); mxD = MoveUi.ToDisp(mx, pr); return double.IsFinite(mnD) && double.IsFinite(mxD) && mnD < mxD; }
  private async Task OpenKpAsync(int idx) {
    if (_kp is not null || !_ok || _q11 is null || idx < 0 || idx >= _rows.Count || _cl() || _getWin() is not { } ow) return;
    long ep = _dc?.SessionEpoch ?? 0; var r = _rows[idx]; double cur = MoveUi.ToDisp(_q11[idx], r.IsPrismatic); if (!double.IsFinite(cur)) return;
    bool hb = TryBounds(idx, out _, out _, out double bMn, out double bMx); double mn = hb ? bMn : (r.IsPrismatic ? -10000 : -360), mx = hb ? bMx : (r.IsPrismatic ? 10000 : 360);
    var kp = _kp = new($"Preview {r.Label}", r.Unit, cur, mn, mx); try { await kp.ShowDialog(ow); } catch { return; } finally { MoveUi.CloseKp(ref _kp, kp); }
    if (!_cl() && _ok && (_dc?.SessionEpoch ?? 0) == ep && idx < _rows.Count && kp.ConfirmedValue is { } v && string.Equals(kp.UnitLabel, _rows[idx].Unit, StringComparison.Ordinal)) PreviewJointTargetDisplayValue(idx, v); }
  private B MkHold(string n, string t, int idx, int sign) {
    var b = T.CreateTouchButton(n, t, 50, 50, T.AccentBlueTint, T.AccentBlue); b.FontWeight = FW.Bold; b.FontSize = 18; MoveUi.WireHold(b, () => BeginJointHold(idx, sign), () => { if (_holdIdx == idx) EndHold("joint_rel"); }); return b; }
  private static RobotKinematicsModel3D BuildFallback(int total, int arm, ushort mask) {
    int ext = total - arm, trk = 0; while (trk < ext && ((mask >> (arm + trk)) & 1) != 0) trk++;
    var js = new List<JointSpec3D>(total);
    for (int i = 0; i < total; i++) {
      bool pr = ((mask >> i) & 1) != 0; var role = i < arm ? ExternalAxisRole.Arm : (i < arm + trk ? ExternalAxisRole.Track : ExternalAxisRole.Positioner);
      var ax = pr ? (i % 3 == 0 ? new Vec3d(1, 0, 0) : i % 3 == 1 ? new Vec3d(0, 1, 0) : new Vec3d(0, 0, 1)) : (i % 2 == 0 ? new Vec3d(0, 0, 1) : new Vec3d(0, 1, 0));
      js.Add(new(i < arm ? $"j{i + 1}" : $"e{i - arm + 1}", pr ? JointMotionKind.Prismatic : JointMotionKind.Revolute, role, 0, -3.14, 3.14, null, new(new Vec3d(0, 0, i < arm ? 180 : 0), Vec3d.Zero, ax, 1.0))); }
    var pos = ext > trk ? new PositionerConfig3D(true, new Vec3d(800, 0, 0), Vec3d.Zero, new Vec3d(0, 0, 150), Vec3d.Zero, RigidTransform3d.Identity) : PositionerConfig3D.Empty;
    return new($"fallback_{total}dof", KinematicsConventionKind.UrdfNdof, arm, ext, trk, new Vec3d(0, 0, 80), Vec3d.Zero, new Vec3d(0, 0, 100), Vec3d.Zero, pos, js); }
}
internal static partial class MoveUi {
  internal static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
  internal static bool NeedsOvConfirm(SkillFlowTreeNode sel, JointPositionsDto jp, out string summary) {
    summary = ""; double mm = 0, dg = 0; bool cmp = false;
    if (sel.TargetXyzRpyMmRad is { Length: 6 } c && jp.TcpXyzMm is { Length: 3 } x && jp.TcpRpyRad is { Length: 3 } r && x.All(double.IsFinite) && r.All(double.IsFinite)) {
      if (!c.All(double.IsFinite)) { summary = "non-finite"; return true; }
      mm = Math.Sqrt(Sq(c[0] - x[0]) + Sq(c[1] - x[1]) + Sq(c[2] - x[2])); for (int i = 0; i < 3; i++) dg = Math.Max(dg, Math.Abs(HU.RadToDeg(c[i + 3] - r[i]))); cmp = true;
    } else if (sel.TargetQRad is { Length: >= 3 } qr && (jp.Q11 ?? jp.QRad) is { } q) {
      if (!qr.All(double.IsFinite)) { summary = "non-finite"; return true; }
      for (int i = 0, n = Math.Min(jp.ActiveJoints, Math.Min(qr.Length, q.Length)); i < n; i++) {
        if (!double.IsFinite(q[i])) { summary = "non-finite"; return true; }
        if (((jp.JointKindMask11 >> i) & 1) != 0) mm = Math.Max(mm, Math.Abs(HU.MetersToMm(qr[i] - q[i]))); else dg = Math.Max(dg, Math.Abs(HU.RadToDeg(qr[i] - q[i]))); }
      cmp = true;
    } else if (sel.TargetQDeg is { Length: >= 3 } qd && (jp.Q11 ?? jp.QRad) is { } q2) {
      if (!qd.All(double.IsFinite)) { summary = "non-finite"; return true; }
      if (qd.Length < jp.ActiveJoints) { summary = "dof-mismatch"; return true; }
      for (int i = 0, n = Math.Min(6, Math.Min(qd.Length, Math.Min(jp.ActiveJoints, q2.Length))); i < n; i++) {
        if (!double.IsFinite(q2[i])) { summary = "non-finite"; return true; }
        if (((jp.JointKindMask11 >> i) & 1) != 0) { summary = "unit-mismatch"; return true; }
        dg = Math.Max(dg, Math.Abs(qd[i] - HU.RadToDeg(q2[i]))); } cmp = true; }
    if (!cmp && (sel.TargetXyzRpyMmRad is not null || sel.TargetQRad is not null || sel.TargetQDeg is not null)) { summary = "uncomparable"; return true; }
    if (mm <= MoveSidebarView.OverwriteThresholdMm && dg <= MoveSidebarView.OverwriteThresholdDeg) return false;
    summary = string.Create(Inv, $"Δ={mm:F1}mm / {dg:F1}°"); return true; }
  private static double Sq(double v) => v * v;
}
