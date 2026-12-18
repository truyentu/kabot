using System.Globalization; using Avalonia; using Avalonia.Automation; using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media; using Avalonia.Threading;
using AP = RobotHmi.Cobot.Bridge.CobotAxisProjection; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient;
using FM = RobotHmi.Cobot.PolyScope.SkillFlowTreeModel; using HA = Avalonia.Layout.HorizontalAlignment; using HU = RobotHmi.Protocol.HmiUnits;
using K = RobotHmi.Cobot.PolyScope.SkillFlowNodeKind; using N = RobotHmi.Cobot.PolyScope.SkillFlowTreeNode;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;
using SC = System.StringComparer; using FW = Avalonia.Media.FontWeight; using BR = Avalonia.Media.Brushes; using B = Avalonia.Controls.Button; using CB = Avalonia.Controls.ComboBox; using TB = Avalonia.Controls.TextBox;
using KP = RobotHmi.Cobot.DesignSystem.TouchNumericKeypadDialog; using RobotHmi.Protocol;
namespace RobotHmi.Cobot.PolyScope;
public sealed class SkillFlowInspectorView : UserControl {
  private const string NoSel = "Select a SkillFlow block to inspect parameters.";
  private static readonly CultureInfo Inv = CultureInfo.InvariantCulture; private static readonly SC Ord = SC.Ordinal, OrdI = SC.OrdinalIgnoreCase;
  public static readonly IReadOnlyList<(string Id, string Summary)> DefaultRecipes = [
    ("mig_steel_default", "180A/21.5V/6500mm/min"), ("mig_steel_root", "145A/19.2V/4800mm/min"), ("mig_fill_pass", "210A/23.0V/7800mm/min"), ("mig_steel_cap", "170A/20.8V/5900mm/min"), ("mig_steel", "185A/21.8V/6800mm/min")];
  private static readonly string[] Wvs = "NONE,TRIANGULAR,SINUSOIDAL,LINEAR,CIRCULAR,FIGURE8,CRESCENT".Split(','), POps = "LOCATE_6D,ANALYZE_GROOVE,INSPECT_BEAD".Split(',');
  private static readonly string[] WGly = "— None,╱╲ Tri,∿∿ Sine,── Lin,◯◯ Circ,∞∞ Fig8,◡◡ Cres".Split(',');
  private sealed record Spec(string T, string U, double Mn, double Mx, bool I, Func<N, double> G, Action<N, double> S);
  private readonly SkillFlowEditorEngine _e; private readonly Action _mut, _addE; private readonly Func<Window?> _win; private readonly Func<bool> _cl;
  private readonly StackPanel _bd = new() { Spacing = 8 }; private readonly Dictionary<string, B> _bs = new(Ord);
  private readonly Dictionary<string, Spec> _sp = new(Ord); private readonly TextBlock _err = T.MakeText("", 11, T.FaultRed, FW.SemiBold, true);
  private KP? _kp; private JointPositionsDto? _jp; private DigitalIoBankDto? _io; private (bool In, int Pin, string Lbl)? _iu;
  private (string Code, string Detail)? _ce; private bool _fr, _ed, _po; private int _lJ, _ib; private ushort _lM; private N? _cur;
  public string SummaryText { get; private set; } = NoSel; private bool Ed => _e.IsMainProgramEditable;
  public IReadOnlyDictionary<string, B> NumericFieldButtons => _bs; public string LastErrorMessage => _err.Text ?? "";
  public B? CapturePoseButton { get; private set; } public B? CaptureAuxPoseButton { get; private set; }
  public B? IoToggleButton { get; private set; } public B? AddToElseButton { get; private set; } public B? ApplyVisionButton { get; private set; }
  public CB? RecipeComboBox { get; private set; } public CB? WeavePatternComboBox { get; private set; } public CB? PerceptionOpComboBox { get; private set; }
  public TB? TargetIdBox { get; private set; } public TB? FrameIdBox { get; private set; }
  public SkillFlowInspectorView(SkillFlowEditorEngine e, Func<Window?> win, Func<bool> cl, Action mut, Action addE)
  { _e = e; _win = win; _cl = cl; _mut = mut; _addE = addE; Content = new ScrollViewer { Content = U.Card(_bd) }; Refresh(null, null); }
  public void UpdateLiveTelemetry(in TelemetrySnapshotV11 s) {
    _fr = s.Freshness == ConnectionFreshnessState.ConnectedFresh; _jp = _fr && s.JointPositions is { } jp && ValidJp(jp, out _) ? jp : null; if (!_fr) _io = null;
    bool po = _fr && s.Wave8 is { PerceptionOnline: false }, pc = po != _po; _po = po;
    int j = _jp?.ActiveJoints ?? 0; ushort m = _jp?.JointKindMask11 ?? 0; bool ch = j != _lJ || m != _lM; _lJ = j; _lM = m;
    if ((ch && _cur is { TargetQRad: not null }) || (pc && _cur?.Kind == K.LocatePart6D)) { if (ch) CloseActiveKeypad(); Refresh(_cur, _ce); return; }
    if (CapturePoseButton is not null) CapturePoseButton.IsEnabled = Ed && _fr && _jp is not null;
    if (CaptureAuxPoseButton is not null) CaptureAuxPoseButton.IsEnabled = Ed && _fr && _jp is not null; SyncIoBtn(); }
  public void UpdateDigitalIoBank(DigitalIoBankDto? bank) { _io = _fr ? bank : null; SyncIoBtn(); }
  internal bool PollDigitalIoBank(DC? dc) { if (dc is not { IsConnected: true }) { UpdateDigitalIoBank(null); return false; } var b = ReadIo(dc); UpdateDigitalIoBank(b); return b is not null; }
  internal void PollIoBg(DC? dc) {
    if (dc is not { IsConnected: true } || Interlocked.Exchange(ref _ib, 1) != 0) return; long ep = dc.SessionEpoch;
    _ = Task.Run(() => { try { var b = ReadIo(dc); Dispatcher.UIThread.Post(() => { if (!_cl() && dc.IsConnected && dc.SessionEpoch == ep) UpdateDigitalIoBank(b); }); } catch { } finally { Volatile.Write(ref _ib, 0); } }); }
  public void CloseActiveKeypad() { try { _kp?.Close(); } catch { } _kp = null; }
  public void Refresh(N? n, (string Code, string Detail)? err) {
    _bd.Children.Clear(); _bs.Clear(); _sp.Clear(); _err.Text = ""; _cur = n; _ce = err; _iu = null; _ed = Ed;
    CapturePoseButton = CaptureAuxPoseButton = IoToggleButton = AddToElseButton = ApplyVisionButton = null;
    RecipeComboBox = WeavePatternComboBox = PerceptionOpComboBox = null; TargetIdBox = FrameIdBox = null;
    if (n is null) { SummaryText = NoSel; _bd.Children.Add(U.H("Inspector")); Txt(SummaryText, 12); return; }
    SummaryText = string.Create(Inv, $"Block: {n.NodeId} ({n.Kind}) | Speed={n.SpeedMmS:F1} mm/s | Executing={n.IsExecutingHighlighted}");
    _bd.Children.Add(U.DockEnd(T.CreatePill(n.Kind.ToString(), T.AccentBlueTint, T.AccentBlue, out _), U.H(string.IsNullOrWhiteSpace(n.Label) ? n.Kind.ToString() : n.Label), Dock.Right));
    Txt($"{n.NodeId} · {(_ed ? "Edit" : "RO")}");
    if (err is { Code.Length: > 0 } ve) _bd.Children.Add(U.Card(T.MakeText($"⚠ {ve.Code}: {ve.Detail}", 11, T.AmberText, FW.SemiBold, true), T.AmberTint, T.WarningAmber));
    switch (n.Kind) {
      case var mk when FM.IsMotionKind(mk):
        AddNum("speed", "Speed", "mm/s", 1, 1500, false, x => x.SpeedMmS, (x, v) => x.SpeedMmS = v, n.SpeedMmS == 100.0 ? "Profile" : "Override");
        AddNum("vel_scale", "Vel Scale", "ratio", 0.01, 1, false, x => x.VelScale, (x, v) => x.VelScale = v, n.VelScale == 0.25 ? "Profile" : "Override");
        AddNum("c_dis", "Blend", "mm", 0, 200, false, x => x.CDisMm, (x, v) => x.CDisMm = v, n.CDisMm == 0.0 ? "Stop" : "Blend"); AddTargets(_lM);
        if (mk == K.MoveCirc) { AddAux(n); CaptureAuxPoseButton = Wide("InspCapAuxBtn", "Capture Aux Pose", () => CaptureAuxPose(), T.AccentBlue, BR.White, _ed && _fr && _jp is not null); }
        if (mk is K.MoveJ or K.MoveL or K.MoveCirc or K.MoveSlin or K.MovePtpSpline)
          CapturePoseButton = Wide("InspCapBtn", "Capture Current Pose", () => CaptureCurrentPose(), T.SafeGreen, BR.White, _ed && _fr && _jp is not null); break;
      case K.WaitSec: AddNum("wait_sec", "Wait", "s", 0, 3600, false, x => x.WaitSec, (x, v) => x.WaitSec = v, "Local"); break;
      case K.WaitInput: AddIo("DI Pin", "Expected DI", true, false); AddNum("timeout_sec", "Timeout", "s", 0.01, 3600, false, x => x.TimeoutSec, (x, v) => x.TimeoutSec = v, "Local"); break;
      case K.GripperAction: AddIo("DO Pin", "Output", false, false); break;
      case K.IfCondition: AddIo("Cond DI", "Expected DI", true, true); Txt($"Then:{n.Children.Count} · Else:{n.ElseChildren.Count}", 12);
        AddToElseButton = Wide("InspElseBtn", "+ Add to Else", _addE, T.AccentBlueTint, T.AccentBlue, _ed); break;
      case K.WhileBounded: AddIo("Cond DI", "Expected DI", true, true);
        AddNum("max_loop", "Max Iters", "iters", 1, FM.MaxBoundedLoopIter, true, x => x.MaxLoopIterations, (x, v) => x.MaxLoopIterations = (uint)Math.Round(v), "Bounded"); break;
      case K.ArcStart or K.ArcSwitch: BuildRec(); break; case K.ArcEnd: Txt("Closes seam.", 12); break;
      case K.WeaveSet: BuildWv(); break; case K.LocatePart6D: BuildVis(); break; }
    _bd.Children.Add(_err); }
  public KP? CreateKeypadForField(string k) =>
    !string.IsNullOrEmpty(k) && Ed && _e.GetSelectedNode() is { } n && ReferenceEquals(n, _cur) && _sp.TryGetValue(k, out var s) ? new(s.T, s.U, s.G(n), s.Mn, s.Mx) : null;
  public bool CommitKeypadResult(string k, KP? kp) {
    if (string.IsNullOrEmpty(k) || kp?.ConfirmedValue is not { } v || !double.IsFinite(v) || !_sp.TryGetValue(k, out var s)) return false;
    if (!Ed || !ReferenceEquals(_cur, _e.GetSelectedNode()) || v < s.Mn || v > s.Mx || !Ord.Equals(kp.UnitLabel, s.U)) return false;
    if (s.I && Math.Abs(v - Math.Round(v)) > 1e-9) { _err.Text = $"INVALID_INTEGER: {s.T}"; return false; } return Commit(n => s.S(n, v)); }
  public bool CaptureCurrentPose() {
    if (!Ed || !_fr || _jp is not { } jp || _e.GetSelectedNode() is not { Kind: K.MoveJ or K.MoveL or K.MoveCirc or K.MoveSlin or K.MovePtpSpline } sel) return false;
    if (sel.TargetQRad is null && sel.TargetQDeg is null && (sel.TargetXyzRpyMmRad is not null || sel.Kind is K.MoveL or K.MoveCirc or K.MoveSlin))
      return ValidTcp(jp, out var x, out var r) && Commit(n => { n.TargetXyzRpyMmRad = [x[0], x[1], x[2], r[0], r[1], r[2]]; n.TargetQDeg = n.TargetQRad = null; });
    if (!ValidJp(jp, out var src)) return false;
    if (sel.TargetQRad is null && jp.JointKindMask11 == 0 && jp.ActiveJoints == 6) { double[] dg = [.. src.Take(6).Select(HU.RadToDeg)];
      return dg.All(v => Math.Abs(v) <= FM.MaxCoordAbs) && Commit(n => { n.TargetQDeg = dg; n.TargetQRad = n.TargetXyzRpyMmRad = null; }); }
    var q = new double[11]; Array.Copy(src, q, jp.ActiveJoints); return Commit(n => { n.TargetQRad = q; n.TargetQDeg = n.TargetXyzRpyMmRad = null; }); }
  public bool CaptureAuxPose() {
    if (!Ed || !_fr || _jp is not { } jp || _e.GetSelectedNode() is not { Kind: K.MoveCirc } || !ValidTcp(jp, out var x, out var r)) return false;
    return Commit(n => n.AuxXyzRpyMmRad = [x[0], x[1], x[2], r[0], r[1], r[2]]); }
  private static bool ValidTcp(JointPositionsDto jp, out double[] x, out double[] r) {
    x = jp.TcpXyzMm; r = jp.TcpRpyRad;
    return x is { Length: 3 } && r is { Length: 3 } && x.Concat(r).All(v => double.IsFinite(v) && Math.Abs(v) <= FM.MaxCoordAbs); }
  public bool ApplyVisionFields() {
    if (!Ed || TargetIdBox is null || FrameIdBox is null) return false; string t = (TargetIdBox.Text ?? "").Trim(), f = (FrameIdBox.Text ?? "").Trim();
    if (!AP.IsSafeId(t)) { _err.Text = "INVALID_TARGET_ID"; return false; }
    if (!AP.IsSafeId(f)) { _err.Text = "INVALID_FRAME_ID"; return false; } return Commit(x => { x.TargetId = t; x.FrameId = f; }); }
  private static DigitalIoBankDto? ReadIo(DC d) => d.SendCommand("GET_DIGITAL_IO_BANK") is { Ok: true } r ? IpcCodec.TryReadDigitalIoBank(r.Envelope?.Payload) : null;
  private static bool Eq(string? a, string? b) => OrdI.Equals(a, b);
  private void Txt(string s, double sz = 11) => _bd.Children.Add(T.MakeText(s, sz, T.TextMuted, wrap: true));
  private static bool ValidJp(JointPositionsDto jp, out double[] src) {
    src = jp.Q11 ?? jp.QRad; return src is not null && AP.TryProjectAxes(src, jp.ActiveJoints, jp.JointKindMask11, out _) && src.Take(jp.ActiveJoints).All(v => Math.Abs(v) <= FM.MaxCoordAbs); }
  private static double GA(double[]? a, int i) => a is not null && (uint)i < (uint)a.Length ? a[i] : double.NaN;
  private static void SA(double[]? a, int i, double v) { if (a is not null && (uint)i < (uint)a.Length) a[i] = v; }
  private void SyncIoBtn() { if (_iu is { } u && _bs.TryGetValue("io_pin", out var b)) b.Content = $"{u.Lbl}: {u.Pin} # [{LiveIo(u.In, u.Pin)}] ✎"; }
  private void AddIo(string pl, string sl, bool i, bool c) {
    int pin = c ? _cur!.ConditionInPin : _cur!.IoPin; bool v = c ? _cur.ConditionExpectedVal : _cur.IoValue; _iu = (i, pin, pl);
    AddNum("io_pin", pl, "#", 1, 4096, true, x => c ? x.ConditionInPin : x.IoPin, (x, val) => { int p = (int)Math.Round(val); if (c) x.ConditionInPin = p; else x.IoPin = p; }, LiveIo(i, pin));
    Action tg = () => Commit(x => { if (c) x.ConditionExpectedVal = !x.ConditionExpectedVal; else x.IoValue = !x.IoValue; });
    var b = U.Btn("IoTg", v ? "HI (TRUE)" : "LO (FALSE)", 100, 44, tg, v ? T.SafeGreen : T.SubtleBg, v ? BR.White : T.TextPrimary);
    b.IsEnabled = _ed; IoToggleButton = b; _bd.Children.Add(U.DockEnd(b, T.MakeText(sl, 12, T.TextPrimary, FW.SemiBold), Dock.Right)); }
  private B Wide(string n, string t, Action f, IBrush bg, IBrush fg, bool en) { var b = U.Btn(n, t, 140, 48, f, bg, fg); b.HorizontalAlignment = HA.Stretch; b.IsEnabled = en; _bd.Children.Add(b); return b; }
  private async Task OpenKpAsync(string k) {
    if (_kp is not null || _cl() || _win() is not { } ow || _e.GetSelectedNode() is not { } sel || CreateKeypadForField(k) is not { } d) return;
    _kp = d; try { await d.ShowDialog(ow); } catch { return; } finally { _kp = null; } if (!_cl() && ReferenceEquals(_e.GetSelectedNode(), sel)) CommitKeypadResult(k, d); }
  private void AddNum(string k, string t, string u, double mn, double mx, bool i, Func<N, double> g, Action<N, double> s, string tg) {
    _sp[k] = new(t, u, mn, mx, i, g, s); double c = g(_cur!); string v = !double.IsFinite(c) ? "—" : i ? ((long)Math.Round(c)).ToString(Inv) : c.ToString("0.###", Inv);
    var b = Wide("N_" + k, $"{t}: {v} {u} [{tg}] ✎", () => _ = OpenKpAsync(k), T.SurfaceBg, T.TextPrimary, _ed);
    b.HorizontalContentAlignment = HA.Left; b.Padding = new(10, 4); AutomationProperties.SetName(b, t); _bs[k] = b; }
  private void AddTargets(ushort m) { var n = _cur!;
    if (n.TargetQRad is { Length: >= 6 } qr) {
      if (!_fr || _lJ < 3) { _bd.Children.Add(T.CreatePill("⚠ Morphology stale/unknown (F058/ADR-009)", T.AmberTint, T.AmberText, out _)); return; }
      for (int i = 0, c = Math.Min(_lJ, qr.Length); i < c; i++) { int k = i; bool l = ((m >> i) & 1) != 0; AddNum($"target_{i}", i < 6 ? $"J{i + 1}" : $"E{i - 5}", l ? "mm" : "deg", l ? -10000 : -360, l ? 10000 : 360, false,
        x => l ? HU.MetersToMm(GA(x.TargetQRad, k)) : HU.RadToDeg(GA(x.TargetQRad, k)), (x, v) => SA(x.TargetQRad, k, l ? HU.MmToMeters(v) : HU.DegToRad(v)), l ? "LIN" : "REV"); } }
    else if (n.TargetQDeg is { Length: >= 6 }) for (int i = 0; i < 6; i++) { int k = i; AddNum($"target_{i}", $"J{i + 1}", "deg", -360, 360, false, x => GA(x.TargetQDeg, k), (x, v) => SA(x.TargetQDeg, k, v), "REV"); }
    else if (n.TargetXyzRpyMmRad is { Length: 6 }) AddCart("target_", "TCP ", "Base", x => x.TargetXyzRpyMmRad); }
  private void AddAux(N n) {
    if (n.AuxXyzRpyMmRad is { Length: 6 }) AddCart("aux_", "Aux TCP ", "Aux", x => x.AuxXyzRpyMmRad);
    else _bd.Children.Add(T.CreatePill("⚠ BAD_CIRC_AUX: Aux TCP missing", T.AmberTint, T.AmberText, out _)); }
  private void AddCart(string keyPre, string lblPre, string tag, Func<N, double[]?> getArr) {
    string[] lb = ["X", "Y", "Z", "RX", "RY", "RZ"];
    for (int i = 0; i < 6; i++) {
      int k = i; bool a = i >= 3;
      AddNum(keyPre + i, lblPre + lb[i], a ? "deg" : "mm", a ? -180 : -10000, a ? 180 : 10000, false,
        x => a ? HU.RadToDeg(GA(getArr(x), k)) : GA(getArr(x), k), (x, v) => SA(getArr(x), k, a ? HU.DegToRad(v) : v), tag);
    } }
  private CB Combo(string nm, string h, IEnumerable<string> it, int sel, Action<string> pk) {
    var cb = new CB { Name = nm, ItemsSource = it, SelectedIndex = sel, MinHeight = 44, HorizontalAlignment = HA.Stretch, IsEnabled = _ed };
    cb.SelectionChanged += (_, _) => { if (cb.SelectedItem is string s) pk(s); }; _bd.Children.Add(T.MakeText(h, 12, T.TextPrimary, FW.SemiBold)); _bd.Children.Add(cb); return cb; }
  private void BuildRec() {
    var n = _cur!; var src = _e.KnownRecipes is { Count: > 0 } kr
      ? kr.OrderBy(i => i, OrdI).Select(i => (i, DefaultRecipes.FirstOrDefault(d => Eq(d.Id, i)).Summary ?? "Catalog")).ToList() : DefaultRecipes.ToList();
    var it = src.Select(r => $"{r.Item1} ({r.Item2})").ToList(); int s = src.FindIndex(r => Eq(r.Item1, n.RecipeId)); if (s < 0) { it.Insert(0, $"{n.RecipeId} (Custom)"); s = 0; }
    RecipeComboBox = Combo("Rec", "Weld Recipe", it, s, v => { string i = v.Split(' ')[0]; if (i != n.RecipeId) Commit(x => x.RecipeId = i); }); }
  private void BuildWv() {
    var n = _cur!; int s = Array.FindIndex(Wvs, p => Eq(p, n.WeavePattern));
    WeavePatternComboBox = Combo("Wv", "Weave Pattern", Wvs, s, v => { if (!Eq(v, n.WeavePattern)) Commit(x => x.WeavePattern = v); });
    _bd.Children.Add(T.CreatePill(s >= 0 ? WGly[s] : "INVALID", T.AmberTint, T.AmberText, out _));
    AddNum("weave_amp", "Amp", "mm", 0, 25, false, x => x.WeaveAmplitudeMm, (x, v) => x.WeaveAmplitudeMm = v, "Local");
    AddNum("weave_wl", "Wavelength", "mm", 0.5, 100, false, x => x.WeaveWavelengthMm, (x, v) => x.WeaveWavelengthMm = v, "Local"); }
  private void BuildVis() {
    var n = _cur!; if (_po) _bd.Children.Add(T.CreatePill("⚠ PERCEPTION_OFFLINE (F068)", T.AmberTint, T.AmberText, out _));
    PerceptionOpComboBox = Combo("VisOp", "Perception Op", POps, Array.IndexOf(POps, n.PerceptionOp), v => { if (v != n.PerceptionOp) Commit(x => x.PerceptionOp = v); });
    TargetIdBox = U.Box("TgtId", "target_id", max: 64); TargetIdBox.Text = n.TargetId; TargetIdBox.IsEnabled = _ed;
    FrameIdBox = U.Box("FrmId", "frame_id", max: 64); FrameIdBox.Text = n.FrameId; FrameIdBox.IsEnabled = _ed;
    Txt("Target ID"); _bd.Children.Add(TargetIdBox); Txt("Frame ID"); _bd.Children.Add(FrameIdBox);
    ApplyVisionButton = Wide("VisGo", "Apply Vision", () => ApplyVisionFields(), T.AccentBlue, BR.White, _ed); }
  private string LiveIo(bool i, int p) => _fr && _io is not null && p is >= 1 and <= 64
    ? $"{(i ? "DI" : "DO")}: {((((i ? _io.DigitalInMask64 : _io.DigitalOutMask64) >> (p - 1)) & 1UL) != 0 ? "HI" : "LO")}" : (i ? "DI: —" : "DO: —");
  private bool Commit(Action<N> m) { var (ok, _) = _e.EditSelectedNode(m); if (ok) _mut(); return ok; }
}
