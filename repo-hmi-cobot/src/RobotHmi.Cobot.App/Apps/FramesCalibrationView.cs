using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Protocol; using RobotHmi.Scene3D.Core;
using B = Avalonia.Controls.Button; using CS = RobotHmi.Protocol.CalibrationStateSnapshotDto; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient;
using EX = RobotHmi.Protocol.ExternalAxesStateDto; using FW = Avalonia.Media.FontWeight; using KP = RobotHmi.Cobot.DesignSystem.TouchNumericKeypadDialog;
using M = RobotHmi.Protocol.CellOperatingMode; using MZ = RobotHmi.Protocol.MultiSeamCadZoneStateDto; using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;
using TB = Avalonia.Controls.TextBlock; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView; using UR = RobotHmi.Abstractions.HmiUserRole;
using W6 = RobotHmi.Protocol.Workcell6dSupervisionFormatter; using W6D = RobotHmi.Protocol.Workcell6dStateDto;
namespace RobotHmi.Cobot.Apps;
/// <summary>M4-06 Frames &amp; 4 Calibration Wizards (Base3Pt, Base4Pt, Ext4Pin, Pos3Phase).</summary>
public sealed class FramesCalibrationView : M4AppViewBase {
  private const string SB = "START_BASE_CALIBRATION", SP = "START_POSITIONER_CALIB", W3 = "Base3Pt", W4 = "Base4Pt", WE = "Ext4Pin", WP = "Pos3Phase";
  private static readonly string[] BuiltIn = ["world", "base", "flange", "tcp"], Phases = ["POSITIONER_BASE", "WORKPIECE_FRAME", "VERIFICATION"], CadK = ["cad_x", "cad_y", "cad_z"];
  private readonly List<string> _fs = ["world", "base", "flange", "tcp", "workpiece", "posroot"];
  private readonly Dictionary<string, B> _wz = new(Ord), _cd = new(Ord), _a = new(Ord); private readonly Dictionary<string, double[]> _fMats = new(OrdI);
  private readonly List<(double[] C, double[] T)> _b4 = []; private readonly List<(double[] T, double[] E)> _p4 = [];
  private readonly double[] _cp = [0, 0, 0]; private readonly TB _fSum, _wPrg, _rms, _mat; private bool _rig = true; private ulong _fr0, _cr0; private string _wFid = "", _wPh = Phases[0];
  private CS? _cal; private W6D? _w6; private MZ? _mz; private EX? _ex;
  public ListBox FrameListBox { get; } public TextBox FrameNameBox { get; } public ComboBox PosPhaseComboBox { get; }
  public IReadOnlyDictionary<string, B> WizardSelectorButtons => _wz; public IReadOnlyDictionary<string, B> CadPointButtons => _cd; public IReadOnlyDictionary<string, B> ActionButtons => _a;
  public string SelectedFrameId { get; private set; } = "workpiece"; public string SelectedWizardKind { get; private set; } = W3;
  public string ActiveWizardKind { get; private set; } = ""; public bool IsWizardActive => ActiveWizardKind.Length > 0;
  public int PointsRecorded => ActiveWizardKind switch { W4 => _b4.Count, WE => _p4.Count, WP => _ex?.PointsRecorded ?? 0, W3 => _cal?.BasePointsRecorded ?? 0, _ => 0 };
  public ulong FrameRevision => _cal?.FrameRevision ?? 0; public ulong CalibRevision => _ex?.CalibRevision ?? 0; public bool IsRigidMatrixValid => _rig;
  public string DisplayedFrameSummary => _fSum.Text ?? ""; public string DisplayedWizardProgress => _wPrg.Text ?? ""; public string DisplayedRmsSummary => _rms.Text ?? ""; public string DisplayedMatrixSummary => _mat.Text ?? "";
  public FramesCalibrationView(DC? dc, Func<Window?> w, Func<bool> cl, Action om) : base(dc, w, cl, om, "Offline.") {
    M4Ui.Ab(_a, "Frm_", ("new", "+ Frame", 94, 2, () => CreateCustomFrameDraft($"wp_{_fs.Count}")), ("ref", "Refresh", 86, 0, RefreshFromDaemonBg),
      ("st", "Start", 96, 1, () => StartWizard()), ("rec", "Record Pt", 104, 3, () => RecordWizardPoint()),
      ("ret", "Retry", 82, 4, () => RetryLastPoint()), ("fin", "Finish", 88, 2, () => FinishWizard()), ("can", "Cancel", 76, 0, CancelWizard));
    FrameListBox = M4Ui.Lst("FramesTreeList", 220, i => { if (!_sy && !IsWizardActive && i < _fs.Count) SelectFrame(_fs[i]); });
    FrameNameBox = U.Box("FrameNameBox", "workpiece_1", max: 64); FrameNameBox.Text = "workpiece"; List<Control> ws = [], cs = [];
    foreach (var (k, l) in new[] { (W3, "3-Pt Base"), (W4, "4-Pt Indirect"), (WE, "4-Pin Ext"), (WP, "3-Phase Pos") }) { string ky = k; ws.Add(_wz[k] = U.Btn("Wiz_" + k, l, 108, 44, () => SelectWizard(ky))); }
    PosPhaseComboBox = new() { Name = "PosPhaseCombo", ItemsSource = Phases, SelectedIndex = 0, MinHeight = 44, Width = 196 };
    for (int i = 0; i < 3; i++) { int ix = i; string k = CadK[i], l = "CAD " + (char)('X' + i);
      cs.Add(_cd[k] = U.Btn("Frm_" + k, l, 122, 48, () => OpenKp(new(l, "mm", _cp[ix], -1e5, 1e5), d => SetCad(ix, d)), T.SurfaceBg, T.TextPrimary)); }
    _fSum = U.Mono("", T.TextPrimary, 11); _wPrg = U.Mono("", T.AccentBlue, 11); _rms = U.Mono("", T.TextMuted, 11); _mat = U.Mono("", T.TextMuted, 11);
    var c0 = U.Card(U.Col(6, U.H("Frames"), FrameListBox, Wp(_a["new"], _a["ref"])));
    var c1 = U.Card(U.Col(6, U.H("Wizards"), U.Row(8, T.MakeText("Frame:", 12, T.TextPrimary, FW.SemiBold), FrameNameBox), _fSum,
      Wp([.. ws]), PosPhaseComboBox, Wp([.. cs]), _wPrg, Wp(_a["st"], _a["rec"], _a["ret"], _a["fin"], _a["can"]), _rms)); c1.Margin = new(8, 0);
    var c2 = U.Card(U.Col(8, U.H("RGB Axes"), _mat, T.CreatePill("world->base->wp", T.AccentBlueTint, T.AccentBlue, out _)));
    Content = U.DockEnd(U.Col(6, _drf, _st, _err), new ScrollViewer { Content = M4Ui.Cols("1.1*,2.1*,0.95*", c0, c1, c2) }, Dock.Top); Rebuild(); SelectWizard(W3); RefreshUi();
  }
  public bool SetCadPointMm(double x, double y, double z) { if (!Ok3([x, y, z])) return false; _cp[0] = x; _cp[1] = y; _cp[2] = z; SyncCad(); return true; }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TelemetrySnapshotV11 sn) {
    if (!UpdateLive(ev, md, rl, conn, in sn)) { CloseActiveKeypad(); if (IsWizardActive) CancelWizard(); _cal = null; _w6 = null; _mz = null; _ex = null; _fMats.Clear(); _drf.IsVisible = false; _fr0 = _cr0 = 0; }
    else { if (!CanWrite) CloseActiveKeypad(); if (IsWizardActive && md != M.ManualT1) Err(T1E); } RefreshUi(); }
  public void RefreshFromDaemonBg() => M4Ui.PollBg(_dc, _pl, _cl, () => FetchAll(_dc!), r => ApplyFetched(r.c, r.fm, r.w, r.m, r.e));
  public bool RefreshFromDaemon() { if (_dc is not { IsConnected: true }) return false; var r = FetchAll(_dc); ApplyFetched(r.c, r.fm, r.w, r.m, r.e); return r.c is not null || r.w is not null || r.m is not null || r.e is not null; }
  public bool SelectFrame(string id) { if (!_fs.Contains(id, OrdI)) return false; SelectedFrameId = id; FrameNameBox.Text = id; RefreshUi(); return true; }
  public bool CreateCustomFrameDraft(string id) { id = (id ?? "").Trim(); if (!IsSafeCustomFrameId(id)) return Err("INVALID_FRAME_ID"); Add(id); Rebuild(); SelectFrame(id); return Ok($"Draft '{id}'."); }
  public void SelectWizard(string k) { if (_wz.ContainsKey(k) && !IsWizardActive) { SelectedWizardKind = k; RefreshUi(); } }
  public bool StartWizard() {
    if (!Gate()) return false; string fid = (FrameNameBox.Text ?? SelectedFrameId).Trim(), w = SelectedWizardKind; if (w is W3 or W4 && !IsSafeCustomFrameId(fid)) return Err("INVALID_FRAME_ID");
    if (w == W3) { if (!Cmd(SB, new() { ["frame_id"] = fid })) return false; ActiveWizardKind = W3; _wFid = fid; _om?.Invoke(); _ = RefreshFromDaemon(); return Ok($"3-Pt: '{fid}'."); }
    if (w is W4 or WE) { _b4.Clear(); _p4.Clear(); ActiveWizardKind = w; _wFid = fid; _om?.Invoke(); RefreshUi(); return Ok($"{w}: '{fid}'."); }
    string ph = PosPhaseComboBox.SelectedItem as string ?? Phases[0]; if (!PositionerSupervisionFormatter.IsValidPosCalibArgs(ph, 1, 3)) return Err(Inv);
    if (!Cmd(SP, PosPl(ph))) return false; ActiveWizardKind = WP; _wPh = ph; _om?.Invoke(); _ = RefreshFromDaemon(); return Ok($"Pos ({ph}).");
  }
  public bool RecordWizardPoint(double[]? ptBaseMm = null, double[]? extDeg = null) {
    if (!WGate()) return false; double[]? tcp = ptBaseMm ?? _sn.JointPositions?.TcpXyzMm; string w = ActiveWizardKind;
    if (w == W3) { JsonObject? pl = null; if (ptBaseMm is not null) { if (!Ok3(ptBaseMm)) return Err(Inv); pl = new() { ["point_base_mm"] = Ja(ptBaseMm) }; }
      if (!Cmd("RECORD_BASE_POINT", pl)) return false; _ = RefreshFromDaemon(); return Ok($"Base {_cal?.BasePointsRecorded ?? 0}/3."); }
    if (w == W4) { if (!Ok3(tcp)) return Err(BadT); _b4.Add(([.. _cp], [tcp![0], tcp[1], tcp[2]])); RefreshUi(); return Ok($"Pair {_b4.Count}/4."); }
    if (w == WE) { if (!Ok3(tcp)) return Err(BadT); double[]? ex2 = extDeg ?? LiveRotExt(); if (!Ok2(ex2)) return Err(extDeg is null ? BadT : Inv);
      _p4.Add(([tcp![0], tcp[1], tcp[2]], [ex2![0], ex2[1]])); RefreshUi(); return Ok($"Pin {_p4.Count}/4."); }
    var ppl = new JsonObject(); if (ptBaseMm is not null) { if (!Ok3(ptBaseMm)) return Err(Inv); ppl["tcp_base_mm"] = Ja(ptBaseMm); }
    if (extDeg is not null) { if (!Ok2(extDeg)) return Err(Inv); ppl["e1_rad"] = Rad(extDeg[0]); ppl["e2_rad"] = Rad(extDeg[1]); }
    if (!Cmd("RECORD_POSITIONER_POINT", ppl)) return false; _ = RefreshFromDaemon(); return Ok($"Pos {_ex?.PointsRecorded ?? 0}/{_ex?.PointsRequired ?? 3}.");
  }
  public bool RetryLastPoint() { if (!IsWizardActive) return false; Clr(); string w = ActiveWizardKind;
    if (w is W4 or WE) { if (w == W4 && _b4.Count > 0) _b4.RemoveAt(_b4.Count - 1); else if (w == WE && _p4.Count > 0) _p4.RemoveAt(_p4.Count - 1); RefreshUi(); return Ok("Retry ready."); }
    if (!Gate(T1E) || !(w == W3 ? Cmd(SB, new() { ["frame_id"] = _wFid }) : Cmd(SP, PosPl(_wPh)))) return false; _ = RefreshFromDaemon(); return Ok("Restarted."); }
  public bool FinishWizard() {
    if (!WGate()) return false; string fid = _wFid.Length > 0 ? _wFid : (FrameNameBox.Text ?? SelectedFrameId).Trim(), w = ActiveWizardKind; ulong pf = _fr0, pc = _cr0; bool ok;
    if (w == W3) ok = Cmd("FINISH_BASE_CALIBRATION");
    else if (w == W4) { var cad = Map(_b4, p => Ja(p.C)); var tcp = Map(_b4, p => Ja(p.T)); if (!IsSafeCustomFrameId(fid) || !W6.IsValidJsonArrSeq(cad, 3, 4, 64, 1e5)) return Err(Inv);
      ok = Cmd("CALIBRATE_BASE_INDIRECT_4PT", new() { ["frame_id"] = fid, ["cad_points_wp_mm"] = cad, ["tcp_points_base_mm"] = tcp, ["max_error_mm"] = 1.5 }); }
    else if (w == WE) { var tcp = Map(_p4, p => Ja(p.T)); var exD = Map(_p4, p => Ja(p.E)); if (!CadMultiSeamZoneSupervisionFormatter.IsValidExtRoot4PinArgs(null, tcp, exD, 1.5, 3)) return Err(Inv);
      ok = Cmd("CALIBRATE_EXTERNAL_ROOT_4PIN", new() { ["tcp_samples_base_mm"] = tcp, ["ext_samples_rad"] = Map(_p4, p => Ja(Rad(p.E[0]), Rad(p.E[1]))), ["max_rms_mm"] = 1.5, ["max_error_mm"] = 3.0 }); }
    else ok = Cmd("FINISH_POSITIONER_CALIB", new());
    if (!ok) return false; ActiveWizardKind = _wFid = ""; _b4.Clear(); _p4.Clear(); _ = RefreshFromDaemon(); _ = _dc!.PollNow();
    if ((pf > 0 && FrameRevision > pf) || (pc > 0 && CalibRevision > pc)) _drf.IsVisible = true; return Ok($"Done ({FrameRevision}/{CalibRevision}).");
  }
  public void CancelWizard() { ActiveWizardKind = _wFid = ""; _b4.Clear(); _p4.Clear(); Clr(); RefreshUi(); }
  public static bool IsSafeCustomFrameId(string? id) => SafeNonBase(id) && !IsRo(id!);
  public bool ValidateAndDisplayRigidMatrix(double[]? m) {
    _rig = W6.IsValidRigid16(m); if (!_rig) { _mat.Text = "INVALID_RIGID_MATRIX"; _mat.Foreground = T.FaultRed; return false; }
    var rpy = new Mat3d(m![0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]).ToRpy();
    _mat.Text = F($"SO(3) 4x4: OK\nXYZ: ({m[3]:F1},{m[7]:F1},{m[11]:F1})mm\nRPY: ({Deg(rpy.X):F1},{Deg(rpy.Y):F1},{Deg(rpy.Z):F1})°"); _mat.Foreground = T.SafeGreen; return true;
  }
  private bool WGate() => !IsWizardActive ? Err(Inact) : Gate(T1E);
  private double[]? LiveRotExt() {
    var jp = _sn.JointPositions; double[]? q = jp?.Q11 ?? jp?.QRad; if (jp is null || !CobotAxisProjection.TryProjectAxes(q, jp.ActiveJoints, jp.JointKindMask11, out _)) return null;
    int arm = Math.Clamp(jp.ArmDof, 3, Math.Min(7, jp.ActiveJoints)); List<double> r = [];
    for (int i = arm; i < jp.ActiveJoints; i++) if (((jp.JointKindMask11 >> i) & 1) == 0 && Fin(q![i])) r.Add(Deg(q[i])); return r.Count >= 2 ? [r[0], r[1]] : null;
  }
  private static (CS? c, Dictionary<string, double[]> fm, W6D? w, MZ? m, EX? e) FetchAll(DC dc) {
    var cr = dc.SendCommand("GET_CALIBRATION_STATE"); Dictionary<string, double[]> fm = new(OrdI);
    if (cr.Ok && cr.Envelope?.Payload["frames"] is JsonArray fa) foreach (var it in fa)
      if (it is JsonObject o && M4Ui.JStr(o["frame_id"]) is { } fid && o["transform_parent_to_frame"] is JsonArray ta && ta.Count == 16) {
        double[] m16 = new double[16]; bool ok = true; for (int k = 0; k < 16; k++) ok &= W6.TryJsonDouble(ta[k], out m16[k]); if (ok) fm[fid] = m16; }
    return (cr.Ok ? IpcCodec.TryReadCalibrationState(cr.Envelope?.Payload) : null, fm, M4Ui.Rd(dc, "GET_WORKCELL_6D_STATE", IpcCodec.TryReadWorkcell6dState), dc.GetMultiSeamCadZoneState(), dc.GetExternalAxesState());
  }
  private void ApplyFetched(CS? c, Dictionary<string, double[]> fm, W6D? w, MZ? m, EX? e) {
    if (c is not null) { if (_fr0 > 0 && c.FrameRevision > _fr0) _drf.IsVisible = true; _fr0 = c.FrameRevision; _cal = c; Add(c.BaseFrameId); }
    _fMats.Clear(); foreach (var kv in fm) { _fMats[kv.Key] = kv.Value; Add(kv.Key); } if (w is not null) { _w6 = w; Add(w.WorkpieceFrameId); Add(w.LastBase4FrameId); }
    if (m is not null) _mz = m; if (e is not null) { if (_cr0 > 0 && e.CalibRevision > _cr0) _drf.IsVisible = true; _cr0 = e.CalibRevision; _ex = e; } Rebuild(); RefreshUi();
  }
  private void Add(string? id) { if (!Blank(id) && !_fs.Contains(id!, OrdI)) _fs.Add(id!); } private void SetCad(int ix, KP d) { if (d.ConfirmedValue is { } v && Fin(v)) { _cp[ix] = v; SyncCad(); } }
  private void RefreshUi() {
    string sid = SelectedFrameId; bool wr = CanWrite, ro = IsRo(sid); FrameListBox.IsEnabled = !IsWizardActive; FrameNameBox.IsEnabled = wr && !ro && !IsWizardActive;
    En(wr && !IsWizardActive, _a["new"], _a["st"], PosPhaseComboBox); PosPhaseComboBox.IsVisible = SelectedWizardKind == WP;
    foreach (var b in _cd.Values) { b.IsVisible = SelectedWizardKind == W4; b.IsEnabled = wr; } foreach (var (k, b) in _wz) { M4Ui.Sel(b, k == SelectedWizardKind); b.IsEnabled = !IsWizardActive; }
    En(wr && IsWizardActive, _a["rec"], _a["ret"], _a["fin"]); _a["can"].IsEnabled = IsWizardActive;
    string par = sid == "world" ? "—" : sid == "base" ? "world" : sid == "tcp" ? "flange" : "base";
    _fSum.Text = $"Frame: {sid} {(ro ? "[RO]" : "[WP]")} | Parent: {par} | Rev: {FrameRevision}/{CalibRevision}";
    _wPrg.Text = IsWizardActive ? ActiveWizardKind switch { W3 => $"3-Pt: {PointsRecorded}/3", W4 => $"4-Pt: {PointsRecorded}/4+",
      WE => $"4-Pin: {PointsRecorded}/4+", _ => $"Pos ({_ex?.CalibPhase ?? _wPh}): {PointsRecorded}/{_ex?.PointsRequired ?? 3}" } : $"Wizard: IDLE ({SelectedWizardKind})";
    string b4s = _w6 is { LastBase4Valid: true } ? F($"{_w6.LastBase4RmsMm:F3}mm") : "—", p4s = _mz is { ExtRoot4PinCalibrated: true } ? F($"{_mz.ExtRootRmsMm:F3}mm") : "—";
    _rms.Text = $"RMS B4:{b4s} | 4P:{p4s} | Pos:{(_ex is { Verified: true } ? F($"{_ex.MaxVerifyDeviationMm:F3}mm") : "—")}";
    if (!_fr) { _rig = false; _mat.Text = "SO(3): Offline"; _mat.Foreground = T.TextMuted; }
    else if (OrdI.Equals(sid, "posroot") && _mz is { ExtRoot4PinCalibrated: true }) ValidateAndDisplayRigidMatrix(_mz.TBasePosroot);
    else if (_fMats.TryGetValue(sid, out var fm)) ValidateAndDisplayRigidMatrix(fm);
    else if (!ro && _w6 is { HasPoseProposal: true } or { PoseReviewStatus: "accepted" } && OrdI.Equals(_w6.WorkpieceFrameId, sid)) ValidateAndDisplayRigidMatrix(_w6.TBaseWorkpiece);
    else { _rig = true; _mat.Text = "SO(3): Identity/RO"; _mat.Foreground = T.SafeGreen; } SyncCad();
  }
  private void SyncCad() { for (int i = 0; i < 3; i++) _cd[CadK[i]].Content = F($"CAD {(char)('X' + i)}: {_cp[i]:0.##} mm ✎"); }
  private void Rebuild() { _sy = true; FrameListBox.ItemsSource = _fs.Select(f => BuiltIn.Contains(f, OrdI) ? $"[RO] {f}" : OrdI.Equals(f, "posroot") ? "[Pos] posroot" : $"[WP] {f}").ToList();
    FrameListBox.SelectedIndex = _fs.FindIndex(f => OrdI.Equals(f, SelectedFrameId)); _sy = false; }
  private static bool IsRo(string id) => BuiltIn.Contains(id, OrdI) || OrdI.Equals(id, "posroot");
  private static JsonObject PosPl(string ph) => new() { ["phase"] = ph, ["verify_tolerance_mm"] = 1.0, ["verify_points"] = 3 };
  private static JsonArray Map<TX>(List<TX> xs, Func<TX, JsonArray> fn) => new(xs.Select(x => (JsonNode?)fn(x)).ToArray());
  private static bool Ok3(double[]? v) => v is { Length: 3 } && v.All(x => Fin(x) && Math.Abs(x) <= 1e5);
  private static bool Ok2(double[]? v) => v is { Length: 2 } && v.All(x => Fin(x) && Math.Abs(x) <= 720);
}
internal static partial class M4Ui {
  internal static JsonArray JArr(params double[] vs) { var a = new JsonArray(); foreach (var v in vs) a.Add(v); return a; }
  internal static JsonArray Rad6(double[] d) => JArr(d.Select(HmiUnits.DegToRad).ToArray());
  internal static void Read3(JsonNode? n, double[] dst, int o, bool deg) { if (n is JsonArray a && a.Count == 3) for (int i = 0; i < 3; i++) if (W6.TryJsonDouble(a[i], out double v)) dst[o + i] = deg ? HmiUnits.RadToDeg(v) : v; }
  internal static ulong? U64(JsonNode? n) => n is JsonValue j && (j.TryGetValue(out ulong u) ? u : j.TryGetValue(out long l) && l >= 0 ? (ulong)l : (ulong?)null) is { } r ? r : null;
  internal static void PollBg<TRes>(DC? dc, int[] f, Func<bool> cl, Func<TRes> get, Action<TRes> set) {
    if (dc is not { IsConnected: true } || Interlocked.Exchange(ref f[0], 1) != 0) return; long ep = dc.SessionEpoch;
    _ = Task.Run(() => { try { var r = get(); Dispatcher.UIThread.Post(() => { if (!cl() && dc.IsConnected && dc.SessionEpoch == ep) set(r); }); } catch { } finally { Volatile.Write(ref f[0], 0); } });
  }
  internal static async Task KpAsync(Func<bool> cl, Func<Window?> w, DC? dc, Func<bool> ok0, Func<KP?> get, Action<KP?> set, KP? d, Action<KP> ok) {
    if (d is null || get() is not null || cl() || !ok0() || w() is not { } ow) return; long ep = dc?.SessionEpoch ?? 0; set(d);
    try { await d.ShowDialog(ow); } catch { return; } finally { if (ReferenceEquals(get(), d)) set(null); } if (!cl() && ok0() && (dc is null || dc.SessionEpoch == ep)) ok(d);
  }
}
