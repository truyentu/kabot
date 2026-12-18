using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Media;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Protocol;
using B = Avalonia.Controls.Button; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient; using FW = Avalonia.Media.FontWeight;
using KP = RobotHmi.Cobot.DesignSystem.TouchNumericKeypadDialog; using M = RobotHmi.Protocol.CellOperatingMode;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using TB = Avalonia.Controls.TextBlock; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView; using UR = RobotHmi.Abstractions.HmiUserRole;
namespace RobotHmi.Cobot.Apps;
/// <summary>M4-04 Tool/TCP &amp; 4-Pt/ABC Wizards, M4-05 Payload/CoG/Inertia gate (0 GAP-14 stubs).</summary>
public sealed class EndEffectorsTcpPayloadView : M4AppViewBase {
  private const string PfE = "PROTECTED_FLANGE_TOOL", BadId = "INVALID_TOOL_ID", W4 = "TCP_4PT", WA = "TCP_ABC", PlUnk = "PAYLOAD: UNKNOWN (OFFLINE)";
  private static readonly (string K, string T, string U, double Mn, double Mx, double D)[] Fs = [
    ("tcp_x","X","mm",-2e3,2e3,0),("tcp_y","Y","mm",-2e3,2e3,0),("tcp_z","Z","mm",-2e3,2e3,100),("tcp_rx","RX","deg",-180,180,0),("tcp_ry","RY","deg",-180,180,0),
    ("tcp_rz","RZ","deg",-180,180,0),("pl_mass","Mass","kg",0,500,4.5),("pl_cog_x","CoG X","mm",-5e3,5e3,0),("pl_cog_y","CoG Y","mm",-5e3,5e3,0),("pl_cog_z","CoG Z","mm",-5e3,5e3,85),
    ("pl_jx","Jx","kg·m²",0,500,.05),("pl_jy","Jy","kg·m²",0,500,.05),("pl_jz","Jz","kg·m²",0,500,.03),("pl_rmass","Rated","kg",0,1e5,0),("pl_rmom","MaxM","Nm",0,1e5,0),("pl_rin","MaxJ","kg·m²",0,1e5,0)];
  private readonly Action<double[]>? _cg; private readonly Dictionary<string, double[]> _ts = new(OrdI);
  private readonly List<string> _ord = []; private readonly Dictionary<string, B> _num = new(Ord), _a = new(Ord); private readonly Dictionary<string, int> _ix = new(Ord);
  private readonly double[] _v = new double[16]; private readonly double[]?[] _abc = new double[]?[3];
  private readonly ContentControl _h = new() { Name = "EndEffSubHost" }; private readonly Control _p0, _p1;
  private readonly TB _cSum, _pBan; private readonly Border _pBox; private ulong _r0, _tRev; private CalibrationStateSnapshotDto? _cal; private string _wId = ""; private bool _wc, _kpPl;
  public int ActiveSubTab { get; private set; } public string ActiveTcpId { get; private set; } = "flange"; public string SelectedToolId { get; private set; } = "flange";
  public string ActiveWizardKind { get; private set; } = ""; public bool IsWizardActive => ActiveWizardKind.Length > 0;
  public ulong FrameRevision => _cal?.FrameRevision ?? 0; public ulong TcpRevision => _tRev;
  public string DisplayedPayloadBanner => _pBan.Text ?? ""; public string DisplayedCalibSummary => _cSum.Text ?? "";
  public IReadOnlyDictionary<string, B> NumericFieldButtons => _num; public IReadOnlyDictionary<string, B> ActionButtons => _a;
  public ListBox ToolListBox { get; } public TextBox ToolIdBox { get; } public CheckBox LoadVerifiedCheckBox { get; }
  private string CurId => (ToolIdBox.Text ?? SelectedToolId).Trim();
  private bool CanPl => _fr && _md == M.ManualT1 && _rl >= UR.Expert && !_bz && _sn.Wave7?.PayloadCorrupt != true
    && ((_ev.State == SafetyBannerState.SafeReady && !_ev.MotionLocked) || _ev.Reason == "PAYLOAD_GATE_BLOCKED");
  public EndEffectorsTcpPayloadView(DC? dc, Func<Window?> w, Func<bool> cl, Action om, Action<double[]>? cg = null) : base(dc, w, cl, om, "Offline.") {
    _cg = cg;
    M4Ui.Ab(_a, "EE_", ("t0", "Tools", 116, 0, () => SelectSubTab(0)), ("t1", "Payload", 124, 0, () => SelectSubTab(1)), ("ref", "Refresh", 86, 0, RefreshFromDaemonBg),
      ("add", "+ Add", 86, 2, () => AddNewToolDraft(NextId())), ("act", "Activate", 94, 3, () => SetActiveTool()), ("save", "Save", 86, 1, () => SaveSelectedTool()),
      ("tcp4", "4-Pt", 82, 2, () => StartTcp4PtWizard()), ("rec", "Rec (0/4)", 106, 3, () => RecordTcpPoint()), ("fin", "Finish", 86, 1, () => FinishTcpWizard()), ("can", "Cancel", 76, 0, CancelWizard),
      ("abc", "ABC", 76, 2, () => StartAbcWizard()), ("a0", "Ref", 64, 0, () => CaptureAbcPose(0)), ("a1", "-X", 60, 0, () => CaptureAbcPose(1)),
      ("a2", "-Y", 60, 0, () => CaptureAbcPose(2)), ("sol", "Solve", 82, 3, () => SolveAbcOrientation()), ("pl", "Apply", 132, 3, () => ApplyPayload()));
    ToolListBox = M4Ui.Lst("ToolListBox", 200, i => { if (!_sy && !IsWizardActive && i < _ord.Count) SelectTool(_ord[i]); });
    ToolIdBox = U.Box("ToolIdBox", "torch_1", max: 64); _cSum = U.Mono("", T.TextPrimary, 11); List<Control> tf = [], pf = [];
    for (int i = 0; i < Fs.Length; i++) { var f = Fs[i]; _v[i] = f.D; _ix[f.K] = i; string fk = f.K; bool pl = i >= 6; (pl ? pf : tf).Add(_num[fk] = U.Btn("EE_" + fk, f.T, 142, 48, () => OpenNum(fk, pl), T.SurfaceBg, T.TextPrimary)); }
    var c0 = U.Card(U.Col(6, U.H("Tools"), ToolListBox, U.Row(6, _a["add"], _a["act"])));
    var c1 = U.Card(U.Col(6, U.H("TCP"), U.Row(8, ToolIdBox, _a["save"]), Wp([.. tf]), _cSum, Wp(_a["tcp4"], _a["rec"], _a["fin"], _a["can"]), Wp(_a["abc"], _a["a0"], _a["a1"], _a["a2"], _a["sol"]))); c1.Margin = new(8, 0);
    var c2 = U.Card(U.Col(8, U.H("Flange"), U.Mono("+X R|+Y G|+Z B\nflange: RO", T.TextMuted, 11), T.CreatePill("XYZ", T.AccentBlueTint, T.AccentBlue, out _)));
    _p0 = new ScrollViewer { Content = M4Ui.Cols("1.1*,2.1*,0.95*", c0, c1, c2) }; _pBan = T.MakeText(PlUnk, 13, Brushes.White, FW.Bold, true); _pBox = U.Card(_pBan, T.DisconnectedCrimson, T.FaultRed);
    LoadVerifiedCheckBox = new() { Name = "PayloadVerifiedCheck", Content = "Verified", IsChecked = true, MinHeight = 44 };
    _p1 = new ScrollViewer { Content = U.Card(U.Col(8, _pBox, Wp([.. pf]), LoadVerifiedCheckBox, _a["pl"], T.MakeText("Jx+Jy>=Jz; m=0=>J=0", 11, T.TextMuted, wrap: true))) };
    _ts["flange"] = new double[6]; Rebuild(); Content = U.DockEnd(U.Col(6, U.Row(8, _a["t0"], _a["t1"], _a["ref"]), _drf, _st, _err), _h, Dock.Top); SelectSubTab(0); RefreshUi();
  }
  public void SelectSubTab(int i) { ActiveSubTab = i == 1 ? 1 : 0; _h.Content = ActiveSubTab == 1 ? _p1 : _p0; M4Ui.Sel(_a["t0"], ActiveSubTab == 0); M4Ui.Sel(_a["t1"], ActiveSubTab == 1); }
  public KP? CreateKeypadForField(string k) => _ix.TryGetValue(k, out int i) ? new(Fs[i].T, Fs[i].U, _v[i], Fs[i].Mn, Fs[i].Mx) : null;
  public bool CommitKeypadResult(string k, KP? kp) => kp?.ConfirmedValue is { } v && _ix.TryGetValue(k, out int i) && Ord.Equals(kp.UnitLabel, Fs[i].U) && SetNum(i, v);
  public bool SetTcpNumericField(string k, double v) => SetP("tcp_", k, v); public bool SetPayloadNumericField(string k, double v) => SetP("pl_", k, v);
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TelemetrySnapshotV11 sn) {
    if (!UpdateLive(ev, md, rl, conn, in sn)) { CloseActiveKeypad(); ActiveWizardKind = _wId = ""; _wc = false; Array.Clear(_abc); _drf.IsVisible = false; _cal = null; _r0 = _tRev = 0; }
    else { if (!CanPl || (!CanWrite && !_kpPl)) CloseActiveKeypad(); if (IsWizardActive && md != M.ManualT1) Err(T1E); }
    if (_fr && sn.JointPositions is { TcpId.Length: > 0 } jp) ActiveTcpId = jp.TcpId; SyncPl(sn.Wave7); RefreshUi();
  }
  public void RefreshFromDaemonBg() => M4Ui.PollBg(_dc, _pl, _cl, () => (_dc!.SendCommand("GET_TOOL_LIST"), _dc.SendCommand("GET_CALIBRATION_STATE")), r => ApplyDaemon(r.Item1, r.Item2));
  public bool RefreshFromDaemon() { if (_dc is not { IsConnected: true }) return false; var t = _dc.SendCommand("GET_TOOL_LIST"); var c = _dc.SendCommand("GET_CALIBRATION_STATE"); ApplyDaemon(t, c); return t.Ok || c.Ok; }
  public bool SelectTool(string id) { if (!_ts.TryGetValue(id, out var t)) return false; SelectedToolId = id; ToolIdBox.Text = id; Array.Copy(t, 0, _v, 0, 6); RefreshUi(); return true; }
  public bool AddNewToolDraft(string id) { id = (id ?? "").Trim(); if (Prot(id) || !SafeId(id)) return Err(BadId); if (_ts.ContainsKey(id)) return Err("DUPLICATE_TOOL_ID");
    _ts[id] = [0, 0, 100, 0, 0, 0]; Rebuild(); SelectTool(id); return Ok("Draft."); }
  public bool SetActiveTool() { string id = CurId; if (!Gate() || (!SafeId(id) && !Err(BadId)) || !Cmd("SELECT_ACTIVE_TOOL", new() { ["tcp_id"] = id })) return false;
    ActiveTcpId = id; _ = _dc!.PollNow(); return RefOk("Active."); }
  public bool SaveSelectedTool() {
    string id = (ToolIdBox.Text ?? "").Trim(); if (Prot(id)) return Err(PfE); if (!Gate() || (!SafeId(id) && !Err(BadId))) return false;
    if (!_v[..3].All(x => Fin(x) && Math.Abs(x) <= 2e3) || !_v[3..6].All(x => Fin(x) && Math.Abs(x) <= 180)) return Err(Inv);
    var pl = new JsonObject { ["tcp_id"] = id, ["frame_id"] = "base", ["description"] = "TCP", ["tcp_xyz_mm"] = Ja(_v[..3]), ["tcp_rpy_rad"] = Ja(Rad(_v[3]), Rad(_v[4]), Rad(_v[5])) };
    if (!Cmd("UPSERT_TOOL", pl)) return false; SelectedToolId = id; return RefOk("Saved."); }
  public bool StartTcp4PtWizard(double maxRms = 1.0) {
    string id = CurId; if (Prot(id)) return Err(PfE); if (!Gate() || (!ScanSupervisionFormatter.IsValidTcpCalibArgs(id, maxRms) && !Err(Inv))) return false;
    if (!Cmd("START_TCP_CALIBRATION", new() { ["tcp_id"] = id, ["max_rms_mm"] = maxRms })) return false; ActiveWizardKind = W4; _wId = id; _wc = false; _om?.Invoke(); return RefOk("4-Pt."); }
  public bool RecordTcpPoint(double[]? qRad = null) {
    if (!WGate(W4)) return false; JsonObject? pl = null; if (qRad is not null) { if (qRad.Length != 6 || !qRad.All(Fin)) return Err(Inv); pl = new() { ["q_rad"] = Ja(qRad) }; }
    if (!Cmd("RECORD_CALIBRATION_POINT", pl)) return false; _ = RefreshFromDaemon(); return Ok($"Pt {_cal?.TcpPointsRecorded ?? 0}/4."); }
  public bool FinishTcpWizard() { if (!WGate(W4)) return false; ulong pr = _r0, pt = _tRev; if (!Cmd("FINISH_CALIBRATION")) return false;
    ActiveWizardKind = _wId = ""; return DoneCal(pr, pt, F($"4-Pt ({_cal?.LastTcpRmsMm:F3}mm).")); }
  public bool StartAbcWizard() { string id = CurId; if (Prot(id)) return Err(PfE); if (!SafeNonBase(id)) return Err(BadId); if (!Gate()) return false;
    Array.Clear(_abc); ActiveWizardKind = WA; _wId = id; _om?.Invoke(); RefreshUi(); return Ok("ABC."); }
  public bool CaptureAbcPose(int step, double[]? qDeg = null) {
    if (!WGate(WA) || step is < 0 or > 2) return false; double[]? s = qDeg;
    if (s is null) { var q = _sn.JointPositions?.QRad; if (q is not { Length: >= 6 } || !q.Take(6).All(Fin)) return Err(BadT); s = [.. q.Take(6).Select(Deg)]; }
    if (s.Length != 6 || !s.All(v => Fin(v) && Math.Abs(v) <= 720)) return Err(Inv); _abc[step] = [.. s]; RefreshUi(); return Ok($"ABC {step + 1}/3.");
  }
  public bool SolveAbcOrientation() { if (!WGate(WA)) return false; string id = _wId.Length > 0 ? _wId : CurId; if (Prot(id)) return Err(PfE); double[] xyz = _v[..3];
    if (!Workcell6dSupervisionFormatter.IsValidTcpAbcArgs(id, _abc[0], _abc[1], _abc[2], xyz)) return Err(Inv);
    var pl = new JsonObject { ["tcp_id"] = id, ["q_ref_rad"] = M4Ui.Rad6(_abc[0]!), ["q_negx_rad"] = M4Ui.Rad6(_abc[1]!), ["q_negy_rad"] = M4Ui.Rad6(_abc[2]!), ["preserved_tcp_xyz_mm"] = Ja(xyz) };
    ulong pr = _r0, pt = _tRev; if (!Cmd("CALIBRATE_TCP_ORIENTATION_ABC", pl)) return false; ActiveWizardKind = _wId = ""; Array.Clear(_abc); return DoneCal(pr, pt, "ABC done."); }
  public void CancelWizard() { if (ActiveWizardKind == W4) _wc = true; ActiveWizardKind = _wId = ""; Array.Clear(_abc); Clr(); RefreshUi(); }
  public bool ApplyPayload() {
    string? tid = Blank(ActiveTcpId) ? null : ActiveTcpId; double m = _v[6]; double[] cog = _v[7..10], j = _v[10..13];
    double? rm = _v[13] > 0 ? _v[13] : null, rmo = _v[14] > 0 ? _v[14] : null, ri = _v[15] > 0 ? _v[15] : null;
    if (!ValidatePayloadClient(tid, m, cog, j, rm, rmo, ri, out var c, out var d)) return Err(c, d); if (!GatePl()) return false;
    var pl = new JsonObject { ["mass_kg"] = m, ["cog_xyz_mm"] = Ja(cog), ["principal_inertia_kgm2"] = Ja(j), ["load_verified"] = LoadVerifiedCheckBox.IsChecked == true };
    void Put(string k, double? x) { if (x is { } v) pl[k] = v; } if (tid is not null) pl["tcp_id"] = tid; Put("rated_mass_kg", rm); Put("max_static_moment_nm", rmo); Put("max_flange_inertia_kgm2", ri);
    if (!Cmd("CONFIGURE_TOOL_PAYLOAD", pl)) return false; _ = _dc!.PollNow(); _cg?.Invoke(cog); return Ok(F($"Payload: {m:F2} kg."));
  }
  public static bool ValidatePayloadClient(string? tid, double m, double[] cog, double[] j, double? rm, double? rmo, double? ri, out string c, out string d) {
    const double E = 1e-12; bool j3 = j is { Length: 3 } && j.All(v => Fin(v) && v >= 0); d = "";
    if (Fin(m) && m == 0 && j3 && j.Any(v => v > E)) { c = "INVALID_ZERO_MASS_INERTIA"; return false; }
    if (j3 && !(j[0] + j[1] + E >= j[2] && j[1] + j[2] + E >= j[0] && j[2] + j[0] + E >= j[1])) { c = "INVALID_INERTIA_TRIANGLE"; return false; }
    if (!Wave7CellSplineSupervisionFormatter.IsValidToolPayloadArgs(tid, m, cog, j, rm, rmo, ri)) { c = "INVALID_PAYLOAD_ARGS"; return false; } c = ""; return true;
  }
  private bool SetP(string p, string k, double v) => k.StartsWith(p, SC) && _ix.TryGetValue(k, out int i) && SetNum(i, v);
  private bool WGate(string wk) => ActiveWizardKind != wk ? Err(Inact) : Gate(T1E);
  private void OpenNum(string fk, bool pl) { _kpPl = pl; OpenKp(CreateKeypadForField(fk), d => CommitKeypadResult(fk, d), () => pl ? CanPl : (CanWrite && !Prot(CurId) && !IsWizardActive)); }
  private bool DoneCal(ulong pr, ulong pt, string msg) { _ = RefreshFromDaemon(); if ((pr > 0 && FrameRevision > pr) || (pt > 0 && _tRev > pt)) _drf.IsVisible = true; _ = _dc!.PollNow(); return Ok(msg); }
  private bool GatePl() => !_fr || _dc is null ? Err("DISCONNECTED") : _sn.Wave7?.PayloadCorrupt == true ? Err("CORRUPT_REGISTRY")
    : (_ev.MotionLocked || _ev.State != SafetyBannerState.SafeReady) && _ev.Reason != "PAYLOAD_GATE_BLOCKED" ? Err("SAFETY_MOTION_LOCKED", _ev.Reason)
    : _md != M.ManualT1 ? Err("MODE_FORBIDDEN") : _rl < UR.Expert ? Err("INSUFFICIENT_ROLE") : !_bz || Err("BUSY");
  private void ApplyDaemon(CobotCommandResult tr, CobotCommandResult cr) {
    if (tr.Ok && tr.Envelope?.Payload is { } tp) {
      if (M4Ui.JStr(tp["active_tcp_id"]) is { } aid) ActiveTcpId = aid; if (M4Ui.U64(tp["revision"]) is { } trv) { if (_tRev > 0 && trv > _tRev) _drf.IsVisible = true; _tRev = trv; }
      if (tp["tools"] is JsonArray arr) { _ts.Clear(); _ts["flange"] = new double[6];
        foreach (var n in arr) if (n is JsonObject o && M4Ui.JStr(o["tcp_id"]) is { } id) { double[] d = new double[6]; M4Ui.Read3(o["tcp_xyz_mm"], d, 0, false); M4Ui.Read3(o["tcp_rpy_rad"], d, 3, true); _ts[id] = d; }
        Rebuild(); string kp = _ts.ContainsKey(SelectedToolId) && (!Prot(SelectedToolId) || !_ts.ContainsKey(ActiveTcpId)) ? SelectedToolId : ActiveTcpId; if (_ts.ContainsKey(kp)) SelectTool(kp); }
    }
    if (cr.Ok && IpcCodec.TryReadCalibrationState(cr.Envelope?.Payload) is { } cs) {
      if (_r0 > 0 && cs.FrameRevision > _r0) _drf.IsVisible = true; _r0 = cs.FrameRevision; _cal = cs; if (!cs.TcpActive) _wc = false;
      if (cs.TcpActive && !_wc && !IsWizardActive) { ActiveWizardKind = W4; _wId = cs.TcpId; }
    } RefreshUi();
  }
  private void SyncPl(Wave7CellSplineStateDto? w) {
    void SetB(string t, IBrush bg, IBrush fg) { _pBan.Text = t; _pBox.Background = bg; _pBan.Foreground = fg; }
    if (!_fr || w is not { Configured: true }) { SetB(PlUnk, T.DisconnectedCrimson, Brushes.White); return; }
    if (w.PayloadCorrupt || !w.PayloadGateOk) { SetB($"BLOCKED — {(w.PayloadCorrupt ? "CORRUPT_REGISTRY" : w.PayloadStatus)}", T.FaultRed, Brushes.White); return; }
    bool der = w.PayloadVelocityScale < .999 || w.PayloadAccelJerkScale < .999;
    SetB(F($"{(der ? "DERATED" : "OK")} {w.PayloadMassKg:F1}kg Vx{w.PayloadVelocityScale:F2} Ax{w.PayloadAccelJerkScale:F2} {(w.PayloadVerified ? "VER" : "DEF")}"), der ? T.AmberTint : T.SafeGreen, der ? T.AmberText : Brushes.White);
  }
  private void RefreshUi() {
    bool wr = CanWrite, wpl = CanPl, pr = Prot(CurId), w4 = ActiveWizardKind == W4, wa = ActiveWizardKind == WA, tEn = wr && !pr && !IsWizardActive;
    En(tEn, ToolIdBox, _a["save"], _a["tcp4"], _a["abc"]); ToolListBox.IsEnabled = !IsWizardActive; En(wr && !IsWizardActive, _a["act"], _a["add"]); En(wpl, _a["pl"], LoadVerifiedCheckBox);
    En(wr && w4, _a["rec"], _a["fin"]); _a["can"].IsEnabled = IsWizardActive; En(wr && wa, _a["a0"], _a["a1"], _a["a2"]);
    _a["sol"].IsEnabled = wr && wa && !Prot(_wId.Length > 0 ? _wId : CurId) && _abc.All(x => x is not null);
    int pts = _cal?.TcpPointsRecorded ?? 0; _a["rec"].Content = $"Rec ({pts}/4)";
    _cSum.Text = _cal is null ? "IDLE | 0/4 | RMS:—" : F($"{(w4 ? "4-PT" : wa ? "ABC" : "IDLE")} {pts}/4 RMS:{_cal.LastTcpRmsMm:F3} T:{_tRev} F:{_cal.FrameRevision}");
    for (int i = 0; i < Fs.Length; i++) { _num[Fs[i].K].Content = F($"{Fs[i].T}: {_v[i]:0.###} {Fs[i].U} ✎"); _num[Fs[i].K].IsEnabled = i < 6 ? tEn : wpl; }
  }
  private bool SetNum(int i, double v) { if (!Fin(v) || v < Fs[i].Mn || v > Fs[i].Mx) return false; _v[i] = v; RefreshUi(); return true; }
  private string NextId() { int n = 1; while (_ts.ContainsKey($"tcp_{n}")) n++; return $"tcp_{n}"; }
  private void Rebuild() { _sy = true; _ord.Clear(); _ord.AddRange(_ts.Keys.OrderBy(k => Prot(k) ? 0 : 1).ThenBy(k => k, OrdI));
    ToolListBox.ItemsSource = _ord.Select(id => $"{(OrdI.Equals(id, ActiveTcpId) ? "✓ " : "  ")}{id} ({_ts[id][0]:F0},{_ts[id][1]:F0},{_ts[id][2]:F0})").ToList();
    ToolListBox.SelectedIndex = _ord.FindIndex(k => OrdI.Equals(k, SelectedToolId)); _sy = false; }
  private bool RefOk(string m) { _ = RefreshFromDaemon(); return Ok(m); } private static bool Prot(string? id) => OrdI.Equals((id ?? "").Trim(), "flange");
}
internal static partial class M4Ui {
  internal static readonly StringComparer Ord = StringComparer.Ordinal, OrdI = StringComparer.OrdinalIgnoreCase;
  internal static string F(FormattableString s) => FormattableString.Invariant(s); internal static bool Emp(string? s) => string.IsNullOrWhiteSpace(s);
  internal static string? JStr(JsonNode? n) => n is JsonValue j && j.TryGetValue<string>(out var s) && s.Length > 0 ? s : null;
  internal static TRes? Rd<TRes>(DC dc, string c, Func<JsonObject?, TRes?> f) => dc.SendCommand(c) is { Ok: true } r ? f(r.Envelope?.Payload) : default;
}
