using System.Globalization; using System.Text.Json; using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Media;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.Shell; using RobotHmi.Protocol; using RobotHmi.Scene3D.Core;
using static System.Math; using static RobotHmi.Protocol.HmiUnits; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.Safety;
using B = Button; using DC = CobotDaemonClient; using FW = FontWeight; using IC = IpcCodec; using J = JsonObject; using JA = JsonArray;
using M = CellOperatingMode; using T = DesignSystem.PolyScopeXTokens; using TB = TextBlock; using U = ApplicationLauncherView; using UR = HmiUserRole; using W8 = Wave8SupervisionFormatter;

public sealed class RuntimeDiagAndSupportView : UserControl {
  const StringComparison CI = StringComparison.OrdinalIgnoreCase; internal static readonly IBrush OkTint = T.Brush(0xDC, 0xFC, 0xE7);
  DC? _dc; Func<Window?> _w; Func<bool> _cl; Func<string, bool> _jn; B[] _tb = new B[3]; ContentControl _sub = new() { Name = "SysInfoSubHost" };
  Control _t0, _t1, _t2; ListBox _sl, _il, _ssl; Border _rp, _srp, _d10, _sh; ProgressBar _db; B _sr, _bd, _bp, _be, _bc; TextBox _bx;
  TB _rt, _srt, _rm, _srm, _dm, _dt, _d10t, _bt, _et, _se; int[] _pD = [0], _pP = [0];
  CallerStackDto? _cs; IReadOnlyList<InterruptTableEntryDto>? _it; RtQualificationSnapshotDto? _rq; DataPlaneStateDto? _dp;
  bool _fr, _ce, _sy; M _md = M.ManualT1; UR _rl = UR.Operator; long _am, _dg, _pg; int _at; string _bi = "", _bs = "", _cp = "", _ec = "";

  public Control DiagnosticsSidebarControl { get; } public int ActiveSubTab => _at; public IReadOnlyList<B> SubTabButtons => _tb;
  public B RefreshDiagnosticsButton => _bd; public B RefreshDataPlaneButton => _bp; public B ExportSupportBundleButton => _be;
  public B CopyManifestShaButton => _bc; public TextBox BundleIdInputBox => _bx; public CallerStackDto? LastCallerStack => _cs;
  public IReadOnlyList<InterruptTableEntryDto>? LastInterruptTable => _it; public RtQualificationSnapshotDto? LastRtQualification => _rq;
  public DataPlaneStateDto? LastDataPlaneState => _dp; public string DisplayedRtBadge => _rt.Text ?? ""; public string DisplayedRtMetrics => _rm.Text ?? "";
  public string DisplayedDiskStatus => _dt.Text ?? ""; public string DisplayedD10Badge => _d10t.Text ?? ""; public bool IsSheddingWarningVisible => _sh.IsVisible;
  public string LastBundleId => _bi; public string LastBundleManifestSha256 => _bs; public string LastCopiedManifestSha256 => _cp; public string LastErrorCode => _ec;

  public RuntimeDiagAndSupportView(DC? dc, Control sysInfo, Func<Window?> w, Func<bool> cl, Func<string, bool> jmpN) {
    _dc = dc; _w = w; _cl = cl; _jn = jmpN; Margin = new(10); _t0 = sysInfo; var (tm, fr) = (T.TextMuted, T.FaultRed);
    static Border Cd(string h, params Control[] c) => U.Card(U.Col(6, [U.H(h, 13), .. c])); TB Mn(string s, double z = 11) => U.Mono(s, tm, z);
    (string Id, string L, int W)[] td = [("Info","System Info",132), ("Diag","Runtime Diagnostics",172), ("Support","Support & DataPlane",176)];
    for (int i = 0; i < 3; i++) { int x = i; _tb[i] = Bt("SysTab_" + td[i].Id, td[i].L, td[i].W, 0, () => SelectSubTab(x)); }
    _rp = T.CreatePill(W8.UnknownRtBadge, T.ErrorTint, fr, out _rt); _srp = T.CreatePill(W8.UnknownRtBadge, T.ErrorTint, fr, out _srt);
    _rm = Mn("RT: — (Offline)"); _srm = Mn("RT: —", 10); _et = T.MakeText("", 11, fr, FW.Bold, true);
    _bd = Bt("DiagRefreshBtn", "Refresh Now", 120, 0, () => RefreshDiagnostics()); _sr = U.Btn("SbDiagRef", "Refresh Now", 110, 44, () => RefreshDiagnostics());
    _sl = Lst("CallerStackList", 116, i => { if (!_sy) TryJumpStackFrame(i); }); _ssl = Lst("SbCallerStackList", 146, i => { if (!_sy) TryJumpStackFrame(i); });
    _il = new() { Name = "InterruptTableList", MinHeight = 104 };
    _t1 = new ScrollViewer { Content = U.Col(8, U.Row(10, _rp, _bd), _et, U.Card(_rm),
      Cd("Caller Stack (RO · Tap -> Jump T1+Expert)", _sl), Cd("Interrupt Table (RO · 0 GAP-09 ISR Stubs)", _il)) };
    _d10 = T.CreatePill("D10: UNKNOWN", T.SubtleBg, tm, out _d10t); _dt = Mn("DISK: UNKNOWN", 12);
    _db = new() { Name = "DataPlaneDiskBar", Minimum = 0, Maximum = 100, Value = 0, Height = 18 };
    _sh = U.Card(T.MakeText("⚠ Đang tiết giảm D1 (1 kHz), log an toàn D10 vẫn được bảo vệ", 12, T.AmberText, FW.Bold, true), T.AmberTint, T.WarningAmber, vis: false);
    _dm = Mn("DataPlane D1..D10: UNKNOWN (Offline)"); _bx = U.Box("SupportBundleIdBox", "bundle_id (ASCII 1..64)", 230, 64); _bx.Text = "bundle_01";
    _be = U.Btn("ExportSupportBundleBtn", "Export Support Bundle", 210, 52, () => ExportSupportBundle(), T.AccentBlue, Brushes.White);
    _bc = U.Btn("CopyBundleShaBtn", "Copy SHA-256", 132, 52, CopyManifestSha); _bp = Bt("DataPlaneRefreshBtn", "Refresh DataPlane", 152, 0, () => RefreshDataPlane());
    _bt = U.Mono("Last Bundle: —\nManifest SHA-256: —", T.TextPrimary, 11); _se = T.MakeText("", 11, fr, FW.Bold, true);
    _t2 = new ScrollViewer { Content = U.Col(8, U.Row(8, _d10, _bp), _sh, Cd("Disk Health", _dt, _db), Cd("DataPlane (D1..D10)", _dm),
      Cd("Support Bundle Export (M7-06)", Wrap(_bx, _be, _bc), _bt, _se)) };
    DiagnosticsSidebarControl = new UserControl { Name = "SidebarDiagnosticsView",
      Content = new ScrollViewer { Content = U.Col(8, U.H("Runtime Diagnostics (M7-05)", 14), U.Row(8, _srp, _sr), U.Card(_srm), Cd("Caller Stack", _ssl)) } };
    Content = U.DockEnd(Wrap(_tb[0], _tb[1], _tb[2]), _sub, Dock.Top); SelectSubTab(0); RD(null, true); RP();
  }

  public void SelectSubTab(int i) { _at = Clamp(i, 0, 2); _sub.Content = _at switch { 1 => _t1, 2 => _t2, _ => _t0 };
    for (int k = 0; k < 3; k++) Sel(_tb[k], k == _at); if (_fr) { if (_at == 1) BgD(); else if (_at == 2) BgP(); } }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TelemetrySnapshotV11 sn) {
    bool pf = _fr; _fr = IsFresh(conn, ev, in sn); _md = md; _rl = rl; string rs = _fr ? (sn.Status?.RunnerState ?? "") : "";
    _ce = _fr && _rl >= UR.Operator && (rs.Equals("IDLE", CI) || rs.Equals("FAULT_LATCHED", CI));
    if (!_fr) { Bmp(ref _dg); Bmp(ref _pg); _cs = null; _it = null; _rq = null; _dp = null; _bi = _bs = ""; }
    else if (sn.Wave7 is { Configured: true } w7 && w7.LastBundleId != "" && ShaOk(w7.LastBundleManifestSha256)) { _bi = w7.LastBundleId; _bs = w7.LastBundleManifestSha256; }
    RD(_fr ? sn.Wave8 : null, pf != _fr); RP();
    if (_fr && _w() is OmniCoreMainWindow ow) {
      bool sys = ow.ActiveMainTab == PolyScopeMainTab.Application && ow.ShellHost.ActiveRouteId == "cobot/system-info";
      bool dO = (sys && _at == 1) || ow.ActiveSidebarTab == MultitaskSidebarTab.Diagnostics, pO = sys && _at == 2;
      long now = Environment.TickCount64; if ((dO || pO) && now - _am >= 650) { _am = now; if (dO) BgD(); if (pO) BgP(); }
    }
  }
  public void RefreshAllBg() { BgD(); BgP(); }
  public bool RefreshDiagnostics() { if (!On) return false; Bmp(ref _dg); var r = FD(_dc!); AD(r.cs, r.it, r.rt); return r.cs is not null || r.it is not null || r.rt is not null; }
  public void RefreshDiagnosticsBg() => BgD();
  void BgD() { if (_fr) { long g = Interlocked.Read(ref _dg); PollBg(_dc, _pD, _cl, () => FD(_dc!), r => { if (_fr && Interlocked.Read(ref _dg) == g) AD(r.cs, r.it, r.rt); }); } }
  public bool RefreshDataPlane() { if (!On) return false; Bmp(ref _pg); var d = Rd(_dc!, "GET_DATAPLANE_STATE", IC.TryReadDataPlaneState);
    if (d is null) return SE("INVALID_DATAPLANE_PAYLOAD"); _dp = d; _ec = _se.Text = ""; RP(); return true; }
  public void RefreshDataPlaneBg() => BgP();
  void BgP() { if (!_fr) return; long g = Interlocked.Read(ref _pg);
    PollBg(_dc, _pP, _cl, () => Rd(_dc!, "GET_DATAPLANE_STATE", IC.TryReadDataPlaneState), d => { if (_fr && Interlocked.Read(ref _pg) == g && d is not null) { _dp = d; RP(); } }); }
  public bool ExportSupportBundle(string? id = null) {
    string bid = (id ?? _bx.Text ?? "").Trim(); if (!CobotAxisProjection.IsSafeId(bid)) return SE("INVALID_BUNDLE_ID");
    if (!_ce || _dc is not { IsConnected: true }) return SE(_fr ? "BUSY" : "DISCONNECTED");
    var res = _dc.SendCommand("EXPORT_SUPPORT_BUNDLE", new J { ["bundle_id"] = bid }); if (!res.Ok) return SE(res.ErrorCode, res.Detail);
    var p = res.Envelope?.Payload; string rb = JStr(p?["bundle_id"]) ?? "", sha = (JStr(p?["manifest_sha256"]) ?? "").ToLowerInvariant();
    bool ver = p?["manifest_verified"] is JsonValue bv && bv.TryGetValue(out bool vb) && vb;
    if (res.Envelope?.Type != "SUPPORT_BUNDLE_EXPORTED" || !ver || !Ord.Equals(rb, bid) || !ShaOk(sha)) return SE("INVALID_SUPPORT_BUNDLE_ACK");
    _bi = rb; _bs = sha; _ec = _se.Text = ""; _dc.PollNow(); RP(); return true;
  }
  public void CopyManifestSha() { if (!ShaOk(_bs)) return; _cp = _bs; try { _ = TopLevel.GetTopLevel(this)?.Clipboard?.SetTextAsync(_bs); } catch { } }
  public bool TryJumpStackFrame(int i) {
    if (_cs is null || i < 0 || i >= _cs.Frames.Count) return false;
    if (!_fr || _md != M.ManualT1 || _rl < UR.Expert) { _ec = _et.Text = "MODE_OR_ROLE_FORBIDDEN_ADR010"; return false; }
    string nid = _cs.Frames[i].Span.NodeId; if (Emp(nid) || !_jn(nid)) { _ec = _et.Text = "NO_MATCHING_NODE"; return false; }
    _ec = _et.Text = ""; return true;
  }
  bool On => _dc is { IsConnected: true } && _fr; static void Bmp(ref long g) => Interlocked.Increment(ref g);
  static bool ShaOk(string? s) => DataFlywheelFormatter.IsValidSha256(s); bool SE(string c, string d = "") { _ec = c; _se.Text = d == "" ? c : $"{c}: {d}"; return false; }
  static (CallerStackDto? cs, IReadOnlyList<InterruptTableEntryDto>? it, RtQualificationSnapshotDto? rt) FD(DC dc) =>
    (Rd(dc, "GET_CALLER_STACK", IC.TryReadCallerStack), Rd(dc, "GET_INTERRUPT_TABLE", IC.TryReadInterruptTable), Rd(dc, "GET_RT_QUALIFICATION_SNAPSHOT", IC.TryReadRtQualificationSnapshot));
  void AD(CallerStackDto? cs, IReadOnlyList<InterruptTableEntryDto>? it, RtQualificationSnapshotDto? rt) { _cs = cs; _it = it; _rq = rt; RD(_dc?.LastSnapshot.Wave8, true); }
  void RD(Wave8CellOpsStateDto? w8, bool ld) {
    var rt = _rq;
    string bd = !_fr ? W8.UnknownRtBadge : rt is not null ? (rt.HardRtQualified && rt.PreemptRtDetected && rt.TimingTierPassed ? "RT: QUALIFIED [PREEMPT_RT]"
      : $"RT: SIM-{(rt.HostOs.StartsWith("win", CI) ? "WIN" : rt.HostOs.ToUpperInvariant())} [PENDING_LINUX_HW]") : W8.FormatRtBadge(true, w8);
    bool unk = !_fr || bd.Contains("UNKNOWN", CI), q = !unk && bd.Contains("QUALIFIED", CI);
    void Pt(Border p, TB t) { t.Text = bd; p.Background = unk ? T.ErrorTint : q ? OkTint : T.AmberTint; t.Foreground = unk ? T.FaultRed : q ? T.SafeGreen : T.AmberText; }
    Pt(_rp, _rt); Pt(_srp, _srt);
    _rm.Text = !_fr || rt is null ? "Host:— | Kernel:— | PREEMPT_RT:— | mlockall:— | Prio:— | Qual:—\nCycles:— | Ovr:— | P50/P99:—/— ns | Jitter:—/— ns | Work:—/— ns"
      : F($"Host:{rt.HostOs} ({rt.KernelRelease}) | PREEMPT_RT:{rt.PreemptRtDetected} | mlockall:{rt.MlockallActive} | Prio:{rt.RtPriorityActive} | Qual:{rt.HardRtQualified}\n")
        + F($"Cycles:{rt.TotalCycles} (Ovr:{rt.OverrunCycles}) | P50/P99:{rt.P50PeriodNs}/{rt.P99PeriodNs} ns | Jitter:{rt.P99JitterNs}/{rt.MaxJitterNs} ns | Work:{rt.P99WorkNs}/{rt.MaxWorkNs} ns");
    _srm.Text = !_fr || rt is null ? "Cycles:— | Jitter P99/Max:—/— ns" : F($"Cycles:{rt.TotalCycles} Ovr:{rt.OverrunCycles}\nJitter P99/Max:{rt.P99JitterNs}/{rt.MaxJitterNs} ns");
    if (ld) {
      string[] off = ["Offline (F058)"], sr = !_fr ? off : _cs is null || _cs.Frames.Count == 0 ? ["No active execution stack"]
        : [.. _cs.Frames.Select(f => $"{(f.IsIsr ? "[ISR] " : "")}{f.RoutineName} @PC:{f.BlockPc} D{f.DeclDepth} Span:{(f.Span.NodeId.Length > 0 ? f.Span.NodeId : $"L{f.Span.LineNo}")}")];
      string[] ir = !_fr ? off : _it is null || _it.Count == 0 ? ["No interrupts (RO · 0 GAP-09 stubs)"]
        : [.. _it.Select(e => $"P{e.Priority} $IN[{e.InPin}] {(e.EdgeVal ? "RISING" : "FALLING")} Armed:{e.Armed} Pin:{(e.LastPinLevel ? 1 : 0)} -> {e.IsrSubroutine}")];
      _sy = true; _sl.ItemsSource = _ssl.ItemsSource = sr; _il.ItemsSource = ir; _sy = false;
    }
    _bd.IsEnabled = _sr.IsEnabled = _fr;
  }
  void RP() {
    var dp = _dp; bool ok = _fr && dp is { Configured: true }; var (fr, wa, gn, tm) = (T.FaultRed, T.WarningAmber, T.SafeGreen, T.TextMuted);
    _bp.IsEnabled = _fr; _be.IsEnabled = _ce; _bc.IsEnabled = ShaOk(_bs);
    _bt.Text = $"Last Bundle: {(_bi != "" ? _bi : "—")}\nManifest SHA-256: {(_bs != "" ? _bs : "—")}";
    if (!ok) { _d10t.Text = "D10: UNKNOWN"; _d10.Background = T.SubtleBg; _d10t.Foreground = tm; _dt.Text = "DISK: UNKNOWN";
      _db.Value = 0; _db.Foreground = tm; _sh.IsVisible = false; _dm.Text = "DataPlane D1..D10: UNKNOWN (Offline)"; return; }
    var d = dp!; bool p = d.SafetyLoggingProtected; _d10t.Text = p ? "D10 SAFETY LOGGING PROTECTED" : "D10 LOG UNPROTECTED!"; _d10.Background = p ? OkTint : T.ErrorTint; _d10t.Foreground = p ? gn : fr; _sh.IsVisible = d.D1SheddingActive;
    if (!d.DiskProbeValid || d.DiskAlert == "UNKNOWN" || !double.IsFinite(d.DiskUsagePct)) { _dt.Text = "DISK: UNKNOWN (PROBE INVALID — FAIL-CLOSED)"; _db.Value = 0; _db.Foreground = wa; }
    else { _db.Value = Clamp(d.DiskUsagePct, 0, 100); bool sh = d.D1SheddingActive, wn = !sh && (d.DiskUsagePct >= 80 || d.DiskWarningActive || d.DiskAlert == "DISK_WARNING");
      _dt.Text = F($"DISK: {d.DiskUsagePct:F1}% ({(sh ? "DISK_WARNING · D1 SHEDDING" : wn ? "DISK_WARNING" : "OK")})"); _db.Foreground = sh ? fr : wn ? wa : gn; }
    string mod = d.RegistrySynced ? $"{d.ActiveModelId}@{d.ActiveModelVersion} [{d.ActiveModelSha256[..Min(12, d.ActiveModelSha256.Length)]}]" : "UNSYNCED";
    _dm.Text = F($"Session:{(d.SessionOpen ? d.SessionId : "CLOSED")} | D1:{d.D1RecordsWritten} (drop:{d.DroppedD1Records} dec:{d.D1RecordsDecimated})\n")
      + F($"Events Op:{d.OperatorEvents} UI:{d.UiEvents} Safety:{d.SafetyEvents} Interv:{d.Interventions} | Model:{mod} | Canary:{(d.HasCanaryModel ? d.CanaryModelVersion : "NONE")}");
  }
}

public static partial class SafetyZoneValidation {
  internal static bool OkM(string? m) => AllowedModes.Contains(m, Ord); internal static bool Fin(double v) => double.IsFinite(v);
  internal static bool Bv(JsonNode? n, bool d) => n is JsonValue v && v.TryGetValue(out bool b) ? b : d;
  internal static ulong? J64(JsonNode? n) => n is JsonValue j && j.GetValueKind() == JsonValueKind.Number && ulong.TryParse(j.ToJsonString(), NumberStyles.None, CultureInfo.InvariantCulture, out ulong u) ? u : null;
  internal static bool Rd11(JsonNode? n, out double[] a) { a = new double[11]; if (n is not JA { Count: 11 } j) return false;
    for (int i = 0; i < 11; i++) if (!Workcell6dSupervisionFormatter.TryJsonDouble(j[i], out a[i])) return false; return true; }
  internal static J OJ(CartesianZoneDraft z) { var v = z.V; return new() { ["id"] = z.Id, ["mode"] = z.Mode, ["check_flange_and_wrist"] = z.CheckFlangeAndWrist,
    ["origin_xyz_mm"] = JArr(v[0],v[1],v[2]), ["origin_rpy_rad"] = JArr(DegToRad(v[6]),DegToRad(v[7]),DegToRad(v[8])), ["min_xyz_mm"] = JArr(-v[3],-v[4],-v[5]), ["max_xyz_mm"] = JArr(v[3],v[4],v[5]) }; }
  public static string BuildViewportJson(IReadOnlyList<CartesianZoneDraft> ct) { var a = new JA(); foreach (var z in ct) if (z.V is { Length: 9 } v && v.All(Fin) && v[3..6].All(x => x > 0)) a.Add(OJ(z)); return a.ToJsonString(); }
  public static bool ReadyAdm(bool fr, SafetyBannerEvaluation ev, in TelemetrySnapshotV11 s, M md, UR rl) => fr && ev.State == SafetyBannerState.SafeReady && !ev.MotionLocked && DC.IsArcOff(in s)
    && s.Freshness == ConnectionFreshnessState.ConnectedFresh && s.Status is { Configured: true } && OrdI.Equals(s.Status.RunnerState ?? "", "IDLE") && md == M.ManualT1 && rl == UR.SafetyAdmin
    && !RobotStatePopoverView.IsBurstOrJobActive(s.Status, s.BurstStatus) && !(s.BurstStatus?.PostflowGasActive ?? false);
  static bool Hit(string m, double d) => (m == "INSIDE_STOP" && d <= 0) || (m == "OUTSIDE_STOP" && d > 0);
  public static (string Verdict, int ViolatedZoneId) EvaluateLivePreview(IReadOnlyList<CartesianZoneDraft> ct, IReadOnlyList<AxisZoneDraft> ax, double[]? tcp, double[]? q, int aj) {
    const string Ic = "INVALID_CONFIG", Ii = "INVALID_INPUT", Pm = "INSIDE_PERMITTED"; bool hp = false; double bp = double.PositiveInfinity; int pid = 0;
    foreach (var z in ct) { if (z.Mode == Ds) continue;
      if (!OkM(z.Mode) || z.V is not { Length: 9 } v || !v.All(Fin) || v[3..6].Any(x => x <= 0)) return (Ic, z.Id);
      if (tcp is not { Length: 3 } || !tcp.All(Fin)) return (Ii, z.Id);
      var l = Mat3d.FromRpy(new(DegToRad(v[6]), DegToRad(v[7]), DegToRad(v[8]))).Transpose().Multiply(new Vec3d(tcp[0] - v[0], tcp[1] - v[1], tcp[2] - v[2]));
      double d = Max(Max(Abs(l.X) - v[3], Abs(l.Y) - v[4]), Abs(l.Z) - v[5]); if (!Fin(d)) return (Ii, z.Id);
      if (Hit(z.Mode, d)) return ("CARTESIAN_ZONE_VIOLATION", z.Id); if (z.Mode == Pm && (!hp || d < bp)) { hp = true; bp = d; pid = z.Id; } }
    if (hp && bp > 0) return ("CARTESIAN_ZONE_VIOLATION", pid);
    hp = false; bp = double.PositiveInfinity; pid = 0; ushort vm = aj is >= 3 and <= 11 ? (ushort)((1u << aj) - 1u) : (ushort)0;
    foreach (var z in ax) { if (z.Mode == Ds) continue;
      if (vm == 0 || !OkM(z.Mode) || z.AxisMask == 0 || (z.AxisMask & ~vm) != 0 || z.MinSi is not { Length: 11 } mn || z.MaxSi is not { Length: 11 } mx) return (Ic, z.Id);
      for (int u = 0; u < aj; u++) if (((z.AxisMask >> u) & 1) != 0 && (!Fin(mn[u]) || !Fin(mx[u]) || mn[u] >= mx[u])) return (Ic, z.Id);
      if (q is null || q.Length < aj) return (Ii, z.Id); double md = double.NegativeInfinity;
      for (int u = 0; u < aj; u++) if (((z.AxisMask >> u) & 1) != 0) { if (!Fin(q[u])) return (Ii, z.Id); md = Max(md, Max(q[u] - mx[u], mn[u] - q[u])); }
      if (!Fin(md)) return (Ii, z.Id);
      if (Hit(z.Mode, md)) return ("AXIS_ZONE_VIOLATION", z.Id); if (z.Mode == Pm && (!hp || md < bp)) { hp = true; bp = md; pid = z.Id; } }
    return hp && bp > 0 ? ("AXIS_ZONE_VIOLATION", pid) : ("CLEAR", 0);
  }
}
