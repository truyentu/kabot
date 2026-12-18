using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.DesignSystem; using RobotHmi.Protocol; using static RobotHmi.Cobot.Move.MoveUi;
using B = Avalonia.Controls.Button; using CI = RobotHmi.Cobot.Move.CartesianIncrementMode; using CL = RobotHmi.Cobot.Move.CartesianControlLayout;
using CTS = System.Threading.CancellationTokenSource; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient; using FW = Avalonia.Media.FontWeight;
using HA = Avalonia.Layout.HorizontalAlignment; using HU = RobotHmi.Protocol.HmiUnits; using IL = System.Threading.Interlocked; using M = RobotHmi.Protocol.CellOperatingMode;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using TB = Avalonia.Controls.TextBlock; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;
namespace RobotHmi.Cobot.Move;
public enum CartesianControlLayout { Stepper, Arrows }
public enum CartesianIncrementMode { Continuous, Fine1Mm, Medium5Mm, Coarse25Mm }
/// <summary>M5-02 Cartesian Move (Base JOG_CARTESIAN, GAP-16) &amp; M5-04 TCP Relative Step.</summary>
public sealed class CartesianJogControl : UserControl {
  public const double ContinuousStepMm = 10.0; public const int ContinuousRepeatMs = 100; private const double MaxStep = JogDeadmanCoordinator.MaxCartesianStepMm; private static readonly string[] AxL = ["dX", "dY", "dZ"];
  private const string Gap = "CONTRACT_GAP — GAP-16", FrmB = "Active Frame: Base (JOG_CARTESIAN) · ", FrmT = "Active Frame: base · ", NoXyz = "X: — | Y: — | Z: — mm", NoRpy = "RX: — | RY: — | RZ: — deg";
  private static readonly (string K, double X, double Y, double Z)[] Dirs = [("X-", -1, 0, 0), ("X+", 1, 0, 0), ("Y-", 0, -1, 0), ("Y+", 0, 1, 0), ("Z-", 0, 0, -1), ("Z+", 0, 0, 1)];
  private readonly DC? _dc; private readonly Func<double> _getScale; private readonly Func<Window?> _getWin; private readonly Func<bool> _cl;
  private readonly Dictionary<CI, B> _incBtns = []; private readonly Dictionary<string, B> _stepBtns = new(StringComparer.Ordinal), _arrowBtns = new(StringComparer.Ordinal), _rotBtns = new(StringComparer.Ordinal);
  private readonly TB _ctx, _err, _tcpErr, _tcpCtx, _tcpXyz, _tcpRpy, _dVal; private readonly StackPanel _stepPanel = new() { Spacing = 8 };
  private readonly Grid _arrGrid = new() { ColumnDefinitions = new("*,*,*"), RowDefinitions = new("Auto,Auto,Auto"), IsVisible = false };
  private readonly double[] _dMm = [0, 0, 0]; private readonly B[] _dBtns = new B[3]; private readonly B _layB, _rstB, _hstB;
  private readonly object _holdSync = new(); private TouchNumericKeypadDialog? _kp; private CTS? _cts;
  private volatile string? _holdDir; private volatile bool _stepHold; private CL _lay = CL.Stepper; private CI _inc = CI.Continuous;
  private bool _fresh, _canJog, _hasMorph; private (int A, int Arm, ushort M) _morph; private long _ep, _holdGen; private int _lastViol;
  public Control TcpTabView { get; } public CL ActiveLayout => _lay; public CI SelectedIncrement => _inc; public B LayoutToggleButton => _layB;
  public IReadOnlyDictionary<CI, B> IncrementButtons => _incBtns; public IReadOnlyDictionary<string, B> StepperButtons => _stepBtns;
  public IReadOnlyDictionary<string, B> ArrowButtons => _arrowBtns; public IReadOnlyDictionary<string, B> LockedRotateButtons => _rotBtns;
  public TB LockedFrameGapLabel { get; } public string DisplayedActiveTcp => _ctx.Text ?? ""; public string DisplayedShieldError => _err.Text ?? "";
  public string DisplayedTcpXyz => _tcpXyz.Text ?? ""; public string DisplayedTcpRpy => _tcpRpy.Text ?? ""; public string DisplayedDeltaValidation => _dVal.Text ?? "";
  public string DisplayedGap16TcpNote { get; } = $"Absolute 6D XYZ/RPY target & client IK preview deferred ({Gap}).";
  public double DeltaXMm => _dMm[0]; public double DeltaYMm => _dMm[1]; public double DeltaZMm => _dMm[2];
  public B DeltaXButton => _dBtns[0]; public B DeltaYButton => _dBtns[1]; public B DeltaZButton => _dBtns[2];
  public B ResetDeltaButton => _rstB; public B HoldStepMoveButton => _hstB; public bool IsHoldingJog => _holdDir is not null || _stepHold;
  public CartesianJogControl(DC? dc, Func<double> getScale, Func<Window?> getWin, Func<bool> cl) {
    _dc = dc; _getScale = getScale; _getWin = getWin; _cl = cl;
    _ctx = T.MakeText(FrmB + "TCP: —", 12, T.TextPrimary, FW.SemiBold, true);
    LockedFrameGapLabel = T.MakeText("Frame View/Flange/TCP & Rotate RX/RY/RZ locked — " + Gap, 11, T.AmberText, FW.SemiBold, true);
    _err = T.MakeText("", 11, T.FaultRed, FW.SemiBold, true); _tcpErr = T.MakeText("", 11, T.FaultRed, FW.SemiBold, true);
    _layB = U.Btn("CartLayoutToggleBtn", "Stepper −/+ ↔ Arrows", 180, 44, () => SetLayout(_lay == CL.Stepper ? CL.Arrows : CL.Stepper), T.AccentBlueTint, T.AccentBlue);
    var incW = new WrapPanel(); string[] incL = ["Continuous", "Fine 1mm", "Med 5mm", "Coarse 25mm"];
    for (int i = 0; i < 4; i++) { var md = (CI)i; var b = U.Btn("CartInc_" + md, incL[i], 84, 44, () => SetIncrement(md)); b.Margin = new(0, 0, 4, 4); b.Padding = new(6, 2); _incBtns[md] = b; incW.Children.Add(b); }
    for (int a = 0; a < 3; a++) {
      string k0 = Dirs[a * 2].K, k1 = Dirs[a * 2 + 1].K;
      var neg = _stepBtns[k0] = MkHold("Step_" + k0, "−", 52, 52, 26, T.AccentBlueTint, T.AccentBlue, k0);
      var pos = _stepBtns[k1] = MkHold("Step_" + k1, "+", 52, 52, 26, T.AccentBlueTint, T.AccentBlue, k1);
      _stepPanel.Children.Add(U.Card(U.DockEnd(U.Row(8, neg, pos), T.MakeText($"Translate {(a == 0 ? "X" : a == 1 ? "Y" : "Z")} (mm)", 12, T.TextPrimary, FW.Bold), Dock.Right), T.SurfaceBg)); }
    foreach (var (k, tx, r, c) in new[] { ("Y+", "▲ Y+", 0, 0), ("Z+", "⬆ Z+", 0, 2), ("X-", "◀ X−", 1, 0), ("X+", "X+ ▶", 1, 2), ("Y-", "▼ Y−", 2, 0), ("Z-", "⬇ Z−", 2, 2) }) {
      var b = MkHold("Arrow_" + k, tx, 56, 56, 10, T.AccentBlue, Brushes.White, k);
      b.Margin = new(4); b.HorizontalAlignment = HA.Stretch; Grid.SetRow(b, r); Grid.SetColumn(b, c); _arrGrid.Children.Add(b); _arrowBtns[k] = b; }
    var rotW = new WrapPanel();
    foreach (var rk in "RX-,RX+,RY-,RY+,RZ-,RZ+".Split(',')) {
      var rb = T.CreateTouchButton("CartLock_" + rk, rk + " 🔒", 64, 44, T.SubtleBg, T.TextMuted);
      rb.IsEnabled = false; rb.Opacity = 0.55; rb.Margin = new(0, 0, 4, 4); ToolTip.SetTip(rb, Gap); _rotBtns[rk] = rb; rotW.Children.Add(rb); }
    var rotC = U.Card(U.Col(4, T.MakeText($"Rotate RX/RY/RZ — Locked ({Gap})", 11, T.AmberText, FW.Bold, true), rotW), T.AmberTint, T.WarningAmber);
    Content = new ScrollViewer { Content = U.Col(8, _ctx, U.Card(LockedFrameGapLabel, T.AmberTint, T.WarningAmber), _layB, incW, _stepPanel, _arrGrid, rotC, _err) };
    _tcpCtx = T.MakeText(FrmT + "Active TCP: —", 12, T.TextPrimary, FW.SemiBold, true);
    _tcpXyz = U.Mono(NoXyz, T.TextPrimary, 12); _tcpRpy = U.Mono(NoRpy, T.TextPrimary, 12);
    var dRow = new Grid { ColumnDefinitions = new("*,6,*,6,*") };
    for (int i = 0; i < 3; i++) {
      int ax = i; var db = U.Btn("TcpDeltaBtn_" + AxL[i], $"{AxL[i]}: 0 mm", 84, 48, () => _ = OpenDeltaKpAsync(ax), T.SurfaceBg, T.TextPrimary);
      db.HorizontalAlignment = HA.Stretch; _dBtns[i] = db; Grid.SetColumn(db, i * 2); dRow.Children.Add(db); }
    _dVal = T.MakeText("Step vector must be in (0 .. 100] mm", 11, T.AmberText, FW.SemiBold, true);
    _rstB = U.Btn("TcpResetDeltaBtn", "Reset Delta (0,0,0)", 148, 48, ResetRelativeDelta);
    _hstB = T.CreateTouchButton("TcpHoldStepMoveBtn", "HOLD STEP MOVE", 160, 52, T.AccentBlue, Brushes.White); _hstB.FontWeight = FW.Bold;
    WireHold(_hstB, () => BeginRelativeStepHold(), () => { if (_stepHold) EndHold("step_released"); });
    var gapC = U.Card(T.MakeText(DisplayedGap16TcpNote, 11, T.AmberText, FW.SemiBold, true), T.AmberTint, T.WarningAmber);
    TcpTabView = new ScrollViewer { Content = U.Col(8, _tcpCtx, U.Card(U.Col(4, _tcpXyz, _tcpRpy)), dRow, _dVal, U.Row(8, _rstB, _hstB), _tcpErr, gapC) };
    SetLayout(CL.Stepper); SetIncrement(CI.Continuous); RefreshDeltaUi();
  }
  public void SetLayout(CL l) {
    if (!Enum.IsDefined(l)) return; EndHold("layout"); _lay = l; _stepPanel.IsVisible = l == CL.Stepper; _arrGrid.IsVisible = l == CL.Arrows;
    _layB.Content = l == CL.Stepper ? "Mode: Stepper −/+ → Arrows" : "Mode: Arrows (PolyScope 5) → Stepper"; }
  public void SetIncrement(CI m) { if (!Enum.IsDefined(m)) return; EndHold("increment"); _inc = m; foreach (var (k, b) in _incBtns) StyleSel(b, k == m); }
  public void NotifyModelChanged() { EndHold("model_changed"); SetIncrement(CI.Fine1Mm); }
  public void ResetRelativeDelta() { _dMm[0] = _dMm[1] = _dMm[2] = 0; RefreshDeltaUi(); } public void CloseActiveKeypad() => CloseKp(ref _kp);
  public bool SetRelativeAxisDelta(int ax, double mm) { if (ax is < 0 or > 2 || !double.IsFinite(mm) || Math.Abs(mm) > MaxStep) return false; _dMm[ax] = mm == 0 ? 0 : mm; RefreshDeltaUi(); return true; }
  public bool SetRelativeDelta(double dx, double dy, double dz) {
    if (!double.IsFinite(dx + dy + dz) || Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz))) > MaxStep) return false;
    _dMm[0] = dx == 0 ? 0 : dx; _dMm[1] = dy == 0 ? 0 : dy; _dMm[2] = dz == 0 ? 0 : dz; RefreshDeltaUi(); return true; }
  public bool BeginDirectionHold(string dirKey) {
    int i = Array.FindIndex(Dirs, d => d.K == dirKey); if (i < 0 || !_canJog || _dc is null || !CheckDm()) return false;
    double st = _inc switch { CI.Fine1Mm => 1.0, CI.Medium5Mm => 5.0, CI.Coarse25Mm => 25.0, _ => ContinuousStepMm };
    double dx = Dirs[i].X * st, dy = Dirs[i].Y * st, dz = Dirs[i].Z * st, sc = _getScale(); long gen = 0, ep = 0; ulong seq = 0; bool cont = false; string? rej = null;
    lock (_holdSync) {
      if (_holdDir is not null || _stepHold) return false;
      if (!_dc.TryBeginCartesianJogCore(dx, dy, dz, sc)) rej = JogErr("JOG_CARTESIAN rejected.");
      else { _holdDir = dirKey; gen = IL.Increment(ref _holdGen); ep = _dc.SessionEpoch; seq = _dc.LastSnapshot.MonotonicSeq; cont = _inc == CI.Continuous; } }
    if (!FinBegin(rej, gen)) return false; if (cont) StartContLoop(dirKey, dx, dy, dz, sc, ep, gen, seq); return true; }
  public bool BeginRelativeStepHold() {
    if (!_canJog || _dc is null || !ValidStepVec(out _) || !CheckDm()) return false; long gen = 0; string? rej = null;
    lock (_holdSync) {
      if (_holdDir is not null || _stepHold) return false;
      if (!_dc.TryBeginCartesianJogCore(_dMm[0], _dMm[1], _dMm[2], _getScale())) rej = JogErr("Relative TCP step rejected."); else { _stepHold = true; gen = IL.Increment(ref _holdGen); } }
    return FinBegin(rej, gen); }
  private bool FinBegin(string? rej, long gen) {
    _dc!.FlushPendingWireDisconnectBanner(); if (rej is not null) { if (_fresh && _dc.IsConnected) SetErr(rej); return false; } if (IL.Read(ref _holdGen) != gen) return false; SetErr(""); return true; }
  internal void CancelLoop() { IL.Increment(ref _holdGen); var c = IL.Exchange(ref _cts, null); try { c?.Cancel(); } catch { } }
  public void EndHold(string reason = "released") {
    _ = reason; CancelLoop(); bool wasSt, any; lock (_holdSync) { wasSt = _stepHold; any = _holdDir is not null || wasSt; if (any) IL.Increment(ref _holdGen); _holdDir = null; _stepHold = false; }
    if (any) _dc?.EndJogHold(); if (wasSt) ResetRelativeDelta(); }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M mode, bool conn, in TelemetrySnapshotV11 snap) {
    bool fr = IsFresh(conn, ev, in snap); long ep = _dc?.SessionEpoch ?? 0;
    if (fr && snap.JointPositions is { } jp) { var m = (jp.ActiveJoints, jp.ArmDof, jp.JointKindMask11); if ((_hasMorph && m != _morph) || (_ep != 0 && ep != _ep)) NotifyModelChanged(); _morph = m; _hasMorph = true; _ep = ep; }
    _fresh = fr; _canJog = fr && ev.State == SafetyBannerState.SafeReady && !ev.MotionLocked && mode == M.ManualT1 && !IsNonJogBusy(in snap);
    if (!_canJog) { if (IsHoldingJog) EndHold("gate_lost"); if (!fr) { CloseActiveKeypad(); ResetRelativeDelta(); SetErr(""); _lastViol = 0; } }
    else if (IsHoldingJog && _dc is not null && (!_dc.TouchDeadmanHeld || !_dc.WindowHasFocus)) EndHold("deadman_lost");
    foreach (var b in _stepBtns.Values.Concat(_arrowBtns.Values)) b.IsEnabled = _canJog;
    foreach (var b in _dBtns) b.IsEnabled = fr && mode == M.ManualT1; _rstB.IsEnabled = fr;
    if (fr && snap.JointPositions is { } j && j.TcpXyzMm is { Length: 3 } x && j.TcpRpyRad is { Length: 3 } r && x.All(double.IsFinite) && r.All(double.IsFinite)) {
      string tcp = string.IsNullOrWhiteSpace(j.TcpId) ? "flange" : j.TcpId;
      _ctx.Text = FrmB + "Active TCP: " + tcp; _tcpCtx.Text = FrmT + "Active TCP: " + tcp;
      _tcpXyz.Text = string.Create(Inv, $"X: {x[0]:F2} | Y: {x[1]:F2} | Z: {x[2]:F2} mm");
      _tcpRpy.Text = string.Create(Inv, $"RX: {HU.RadToDeg(r[0]):F2} | RY: {HU.RadToDeg(r[1]):F2} | RZ: {HU.RadToDeg(r[2]):F2} deg");
    } else { _ctx.Text = FrmB + "TCP: —"; _tcpCtx.Text = FrmT + "Active TCP: —"; _tcpXyz.Text = NoXyz; _tcpRpy.Text = NoRpy; }
    int viol = fr ? (snap.Status?.LastViolationCode ?? 0) : 0;
    if (viol > 0) SetErr(FormatViol(viol)); else if (fr && !string.IsNullOrEmpty(_dc?.LastJogError)) SetErr(_dc.LastJogError); else if (_lastViol > 0) SetErr("");
    _lastViol = viol; RefreshDeltaUi(); }
  private void StartContLoop(string dir, double dx, double dy, double dz, double sc, long ep, long gen, ulong seq) {
    var cts = new CTS(); CTS? prev; lock (_holdSync) { if (IL.Read(ref _holdGen) != gen || _holdDir != dir) { cts.Dispose(); return; } prev = IL.Exchange(ref _cts, cts); }
    try { prev?.Cancel(); } catch { } var ct = cts.Token;
    bool Own() => !ct.IsCancellationRequested && IL.Read(ref _holdGen) == gen && _holdDir == dir;
    bool HoldOk(DC d) => Own() && d.IsConnected && d.SessionEpoch == ep && d.TouchDeadmanHeld && d.WindowHasFocus;
    _ = Task.Run(async () => {
      try { while (_dc is { } d) {
          await Task.Delay(ContinuousRepeatMs, ct).ConfigureAwait(false); bool stop = false; string? err = null; long cg = 0;
          void Cut(string? e = null) { if (d.IsJogOrBstepActive) d.EndJogHoldCore(); _holdDir = null; cg = IL.Increment(ref _holdGen); stop = true; err = e; }
          lock (_holdSync) {
            if (!Own()) break; var ls = d.LastSnapshot;
            bool ok = HoldOk(d) && !d.LastSafetyBanner.MotionLocked && IsFresh(true, d.LastSafetyBanner, in ls) && ls.OperatingMode == M.ManualT1 && _inc == CI.Continuous && !IsNonJogBusy(in ls);
            if (!ok) Cut();
            else if (ls.Status?.RunnerState == "IDLE" && ls.MonotonicSeq > seq) {
              if (d.IsJogOrBstepActive) d.EndJogHoldCore();
              if (!HoldOk(d)) Cut();
              else if (d.TryBeginCartesianJogCore(dx, dy, dz, sc)) { seq = d.LastSnapshot.MonotonicSeq; if (!HoldOk(d)) Cut(); }
              else Cut(JogErr("JOG_CARTESIAN rejected.")); } }
          d.FlushPendingWireDisconnectBanner();
          if (stop) { if (err is not null) Dispatcher.UIThread.Post(() => { if (!_cl() && _fresh && d.IsConnected && IL.Read(ref _holdGen) == cg) SetErr(err); }); break; } }
      } catch (OperationCanceledException) { } finally { IL.CompareExchange(ref _cts, null, cts); cts.Dispose(); } }); }
  private async Task OpenDeltaKpAsync(int ax) {
    if (_kp is not null || !_fresh || _cl() || _getWin() is not { } ow) return;
    long ep = _dc?.SessionEpoch ?? 0; var kp = _kp = new("TCP Step " + AxL[ax], "mm", _dMm[ax], -MaxStep, MaxStep);
    try { await kp.ShowDialog(ow); } catch { return; } finally { CloseKp(ref _kp, kp); } if (!_cl() && _fresh && (_dc?.SessionEpoch ?? 0) == ep && kp.ConfirmedValue is { } v) SetRelativeAxisDelta(ax, v); }
  private bool ValidStepVec(out double n) { n = Math.Sqrt(_dMm[0] * _dMm[0] + _dMm[1] * _dMm[1] + _dMm[2] * _dMm[2]); return _dMm.All(double.IsFinite) && double.IsFinite(n) && n > 0.0 && n <= MaxStep; }
  private bool CheckDm() { if (_dc!.TouchDeadmanHeld && _dc.WindowHasFocus) return true; SetErr(DmErr); return false; }
  private string JogErr(string fb) => string.IsNullOrEmpty(_dc!.LastJogError) ? fb : _dc.LastJogError;
  private void RefreshDeltaUi() {
    for (int i = 0; i < 3; i++) _dBtns[i].Content = string.Create(Inv, $"{AxL[i]}: {_dMm[i]:0.##} mm");
    bool ok = ValidStepVec(out double n); _hstB.IsEnabled = _canJog && ok;
    _dVal.Text = ok ? string.Create(Inv, $"Step ||d|| = {n:F2} mm (<= 100.0 mm) · Ready") : "Step vector must be in (0 .. 100] mm"; _dVal.Foreground = ok ? T.SafeGreen : T.AmberText; }
  private void SetErr(string m) { _err.Text = _tcpErr.Text = m; }
  private B MkHold(string n, string t, double w, double h, double cr, IBrush bg, IBrush fg, string dir) {
    var b = T.CreateTouchButton(n, t, w, h, bg, fg); b.CornerRadius = new(cr); b.FontWeight = FW.Bold; WireHold(b, () => BeginDirectionHold(dir), () => { if (_holdDir == dir) EndHold("dir_released"); }); return b; }
}
internal static partial class MoveUi {
  internal static Grid BuildSubTabs(Dictionary<MoveSubTab, B> tabs, Action<MoveSubTab> onSel) {
    var tg = new Grid { ColumnDefinitions = new("*,4,*,4,*,4,*") };
    foreach (var (t, l, c) in new[] { (MoveSubTab.Move, "Move", 0), (MoveSubTab.Joints, "Joints", 2), (MoveSubTab.Tcp, "TCP", 4), (MoveSubTab.Positioner, "Pos/RTCP", 6) }) {
      var b = U.Btn("MoveSubTab_" + t, l, 64, 44, () => onSel(t));
      b.HorizontalAlignment = HA.Stretch; b.Padding = new(4, 2); Grid.SetColumn(b, c); tg.Children.Add(b); tabs[t] = b; }
    return tg; }
  internal static B BuildDmBtn(double h, IBrush bg) => new() {
    Name = "MoveSidebarDeadmanBtn", Content = "HOLD DEADMAN (T1) · RELEASED", MinHeight = h, Height = h, HorizontalAlignment = HA.Stretch,
    Background = bg, Foreground = Brushes.White, FontSize = 14, FontWeight = FW.Bold, CornerRadius = new(10), HorizontalContentAlignment = HA.Center, VerticalContentAlignment = VerticalAlignment.Center };
  internal static void CloseKp(ref TouchNumericKeypadDialog? s, TouchNumericKeypadDialog? o = null) { if (o is not null) { if (ReferenceEquals(s, o)) s = null; return; } try { s?.Close(); } catch { } s = null; }
  internal static double ToDisp(double si, bool pr) => pr ? HU.MetersToMm(si) : HU.RadToDeg(si);
}
