using System.Text.Json.Nodes; using System.Text.RegularExpressions; using Avalonia.Controls; using Avalonia.Layout; using Avalonia.Media;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Protocol; using RobotHmi.Scene3D.Core;
using static System.Math; using static RobotHmi.Protocol.HmiUnits; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.Safety;
using AZ = AxisZoneDraft; using B = Button; using CZ = CartesianZoneDraft; using DC = Bridge.CobotDaemonClient; using FW = FontWeight;
using HA = HorizontalAlignment; using IC = IpcCodec; using J = JsonObject; using JA = JsonArray; using LE = LogbookEntryDto; using M = CellOperatingMode;
using T = DesignSystem.PolyScopeXTokens; using TB = TextBlock; using U = ApplicationLauncherView; using UR = HmiUserRole;

public sealed class StructuredLogbookView : UserControl {
  public const uint FullFilterMask = 0x3FFFFu;
  public static readonly string[] MessageTypes = ["STATUS","NOTIFICATION","ACKNOWLEDGEMENT","WAIT","DIALOG","ERROR_MSG"];
  public static readonly string[] UserClasses = ["USER","EXPERT","INTERNAL"]; static readonly string[] ST = ["STAT","NOTIF","ACK","WAIT","DLG","ERR"];
  const string Oct = "M7,2 H17 L22,7 V17 L17,22 H7 L2,17 V7 Z", Cir = "M12,2 A10,10 0 1,1 12,22 A10,10 0 1,1 12,2 Z", Sqr = "M3,3 H21 V21 H3 Z";
  static readonly Regex NidRx = new(@"(?:node_id""?\s*[:=]\s*""?)([A-Za-z0-9_-]{1,64})", RegexOptions.Compiled);
  DC? _dc; Func<bool> _cl; Func<string, bool> _hn, _jn; B[,] _fb = new B[6,3]; TB[,] _ft = new TB[6,3]; List<LE> _rs = [];
  ListBox _ls, _sl; Border _cb, _ob, _eb, _do, _sc, _so, _sdo; TB _ot, _sot, _ht, _st, _dh, _et, _sh, _sdh; TextBox _dm, _sdm;
  B _sr, _sj, _sd, _rf, _rsB, _mdB, _jpB; int[] _pl = [0]; uint _fm = FullFilterMask; string _ec = "";
  bool _fr, _co, _sy, _hw; long _qg; ulong _wr; M _md = M.ManualT1; UR _rl = UR.Operator; int _sel = -1;

  public Control SidebarControl { get; } public uint FilterMask => _fm; public IReadOnlyList<LE> Entries => _rs;
  public LE? SelectedEntry => Se; public B[,] FilterMatrixButtons => _fb; public B RefreshButton => _rf;
  public B ResetFilterButton => _rsB; public B MoreDetailsButton => _mdB; public B JumpToNodeButton => _jpB; public TextBox DetailsMessageBox => _dm;
  public bool IsCorruptBannerVisible => _cb.IsVisible; public bool IsOverrunBannerVisible => _ob.IsVisible;
  public bool IsEmptyFilterNoticeVisible => _eb.IsVisible; public bool IsDetailsModalVisible => _do.IsVisible;
  public string LastErrorCode => _ec; public string DisplayedHeader => _ht.Text ?? "";
  LE? Se => _sel >= 0 && _sel < _rs.Count ? _rs[_sel] : null;

  public StructuredLogbookView(DC? dc, Func<bool> cl, Func<string, bool> hasN, Func<string, bool> jmpN) {
    _dc = dc; _cl = cl; _hn = hasN; _jn = jmpN; var (tp,tm,fr,at,wa,ab,wh) = (T.TextPrimary,T.TextMuted,T.FaultRed,T.AmberText,T.WarningAmber,T.AccentBlue,Brushes.White);
    TB Lb(string s, IBrush c, double sz = 10) => T.MakeText(s, sz, c, FW.Bold, true);
    Border Cc(string s, double sz) => U.Card(Lb(s, wh, sz), fr, wh, vis: false); Border Oc(double sz, out TB t) { t = Lb("", at, sz); return U.Card(t, T.AmberTint, wa, vis: false); }
    void Rf() => RefreshFromDaemon(); void Rs() => ResetFilter(); void Dt() => ShowDetailsModal(); void Jp() => TryJumpToSelectedNode();
    _cb = Cc("⚠ LOGBOOK CORRUPT (LOGBOOK_CORRUPT) — LOCKED", 12); _sc = Cc("⚠ LOGBOOK CORRUPT — LOCKED", 11);
    _ob = Oc(11, out _ot); _so = Oc(10, out _sot); _ht = U.Mono("Logbook 6x3 | Mask:0x3FFFF | Offline (F058)", tp, 11); _sh = U.Mono("Logbook | Offline", tp, 11);
    _et = Lb("", fr, 11); _st = T.MakeText("Select entry (SafetyProtected immutable).", 11, tm, wrap: true);
    _rf = Bt("LbRef","Refresh",96,0,Rf); _rsB = Bt("LbRst","Reset 6x3 Filter",138,2,Rs); _mdB = Bt("LbDet","More Details",122,0,Dt); _jpB = Bt("LbJmp","Jump to Node",130,1,Jp);
    _eb = U.Card(U.Row(10, T.MakeText("Không có bản ghi khớp bộ lọc 6×3", 12, at, FW.SemiBold), Bt("LbER","Reset 6x3 Filter",136,1,Rs)), T.AmberTint, wa, vis: false);
    var mg = new Grid { ColumnDefinitions = new("Auto,*,*,*"), RowDefinitions = new("Auto,Auto,Auto,Auto,Auto,Auto,Auto") };
    void Put(Control k, int r, int c) { Grid.SetRow(k, r); Grid.SetColumn(k, c); mg.Children.Add(k); }
    var ch = Lb("Type\\Class", tm); ch.Margin = new(0,0,6,2); Put(ch, 0, 0);
    for (int c = 0; c < 3; c++) { var h = Lb(UserClasses[c], tm); h.HorizontalAlignment = HA.Center; Put(h, 0, c+1); }
    for (int r = 0; r < 6; r++) { var rl = Lb(ST[r], tp); rl.Margin = new(0,0,6,0); Put(rl, r+1, 0);
      for (int c = 0; c < 3; c++) { int ti = r, ci = c; var lt = _ft[r,c] = Lb($"{ST[r]}/{UserClasses[c][0]}", wh);
        var b = T.CreateTouchButton($"LbFlt_{r}_{c}", lt, 66, 44, ab, wh); b.HorizontalAlignment = HA.Stretch;
        b.Click += (_,_) => TryToggleFilterCell(ti, ci); b.Margin = new(2); b.Padding = new(4,2); _fb[r,c] = b; Put(b, r+1, c+1); } }
    _ls = Lst("StructuredLogbookList", 150, i => { if (!_sy) SelectIndex(i); }); _sl = Lst("SidebarLogbookList", 220, i => { if (!_sy) SelectIndex(i); });
    (_do,_dh,_dm) = MD("LbDetOvl","LogbookDetailsMessageBox",CloseDetailsModal); (_sdo,_sdh,_sdm) = MD("SbLbDetOvl","SbLbDetBox",CloseDetailsModal);
    Content = new ScrollViewer { Content = U.Col(6,_cb,_ob,_ht,_et,U.Card(mg),Wrap(_rf,_rsB,_mdB,_jpB),_eb,_do,_ls,U.Card(_st,T.SubtleBg)) };
    _sr = Bt("SbLR","Refresh",84,0,Rf); _sd = Bt("SbLD","Details",84,0,Dt); _sj = Bt("SbLJ","Jump",84,1,Jp);
    SidebarControl = new UserControl { Name = "SidebarLogbookView", Content = U.DockEnd(U.Col(6,U.H("Log Messages (6×3 · Protected)",14),_sc,_so,_sh,Wrap(_sr,_sd,_sj),_sdo), _sl, Dock.Top) };
    SC(); SS();
  }

  public static uint BitFor(int ti, int ci) => ti is >= 0 and < 6 && ci is >= 0 and < 3 ? 1u << (ti * 3 + ci) : 0u;
  public static bool IsValidFilterMask(uint m) => m <= FullFilterMask;
  public static IReadOnlyList<LE>? TryReadLogbookEntriesCompat(J? p) {
    if (IC.TryReadLogbookEntries(p) is { } d) return d; if (p is null || p["entries"] is not JA arr || arr.Count > 256) return null;
    string?[] og = new string?[arr.Count]; bool any = false; var cl = (J)p.DeepClone(); if (cl["entries"] is not JA ca || ca.Count != arr.Count) return null;
    for (int i = 0; i < ca.Count; i++) if (ca[i] is J o && JStr(o["message"]) is { Length: > 240 and <= 1024 } s && s.All(c => c >= ' ' && c != '\x7F'))
      { og[i] = s; o["message"] = s[..240]; any = true; }
    return !any || IC.TryReadLogbookEntries(cl) is not { } ps ? null : ps.Select((e,i) => og[i] is { } om ? e with { Message = om } : e).ToList();
  }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TelemetrySnapshotV11 sn) {
    _fr = IsFresh(conn, ev, in sn); _md = md; _rl = rl; var w8 = _fr ? sn.Wave8 : null; bool ok = _fr && w8 is { Configured: true };
    _co = ok && w8!.LogbookCorrupt; ulong ovr = ok ? w8!.LogbookOverrunRejectedCount : 0UL; bool clr = false;
    if (!_fr) { Bmp(); _hw = false; _wr = 0; clr = _rs.Count > 0; _rs.Clear(); _sel = -1; CloseDetailsModal(); }
    else if (ok && w8!.LogbookFilterMask <= FullFilterMask && (!_hw || w8.LogbookRevision != _wr)) { _hw = true; _wr = w8.LogbookRevision; _fm = w8.LogbookFilterMask; Bmp(); }
    _cb.IsVisible = _sc.IsVisible = _co; _ob.IsVisible = _so.IsVisible = ovr > 0UL;
    _ot.Text = _sot.Text = ovr > 0UL ? $"⚠ LOGBOOK OVERRUN: {ovr} non-protected entries rejected (SafetyProtected intact)." : "";
    _ht.Text = $"Logbook 6x3 | Mask:0x{_fm:X5} | " + (ok ? $"Size:{w8!.LogbookSize}/512 | Prot:{w8.LogbookProtectedCount} | Evict:{w8.LogbookEvictedCount}" : "Offline (F058)");
    _sh.Text = ok ? $"0x{_fm:X5} · {w8!.LogbookSize}/512 ({w8.LogbookProtectedCount}P)" : "Offline (F058)";
    SC(); if (clr) RL(); else _eb.IsVisible = _fr && !_co && _rs.Count == 0; SS();
  }
  public bool TryToggleFilterCell(int ti, int ci) { uint b = BitFor(ti, ci); return b != 0u && ApplyFilterMask(_fm ^ b); }
  public bool ResetFilter() => ApplyFilterMask(FullFilterMask);
  public bool ApplyFilterMask(uint mask) {
    if (!IsValidFilterMask(mask)) return Er("INVALID_FILTER_MASK"); if (_co) return Er("LOGBOOK_CORRUPT"); if (_dc is not null && (!_dc.IsConnected || !_fr)) return Er("DISCONNECTED");
    uint pv = _fm; _fm = mask; _ec = _et.Text = ""; SC(); if (_dc is null) return true;
    var r = _dc.SendCommand("CONFIGURE_LOGBOOK_FILTER", new J { ["enabled_mask"] = (ulong)mask });
    if (!r.Ok) { _fm = pv; SC(); return Er(r.ErrorCode, r.Detail); } _ = RefreshFromDaemon(); return true;
  }
  public bool RefreshFromDaemon() { if (_dc is not { IsConnected: true } || !_fr || _co) return false; Bmp();
    var r = _dc.SendCommand("QUERY_LOGBOOK", QP(_fm)); if (!r.Ok) return Er(r.ErrorCode, r.Detail);
    if (RdL(r.Envelope?.Payload) is not { } rows) return Er("INVALID_LOGBOOK_PAYLOAD"); AR(rows); return true; }
  public void RefreshFromDaemonBg() { if (!_fr || _co) return; long g = Interlocked.Read(ref _qg); uint fm = _fm;
    PollBg(_dc, _pl, _cl, () => _dc!.SendCommand("QUERY_LOGBOOK", QP(fm)),
      r => { if (_fr && !_co && Interlocked.Read(ref _qg) == g && r.Ok && RdL(r.Envelope?.Payload) is { } rows) AR(rows); }); }
  public void SelectIndex(int i) { _sel = i >= 0 && i < _rs.Count ? i : -1; _sy = true; _ls.SelectedIndex = _sl.SelectedIndex = _sel; _sy = false; SS(); }
  public bool ShowDetailsModal() { if (Se is not { } e) return false;
    _dh.Text = _sdh.Text = $"#{e.Seq} · {e.Type} · {e.UserClass} · {e.Code} ({e.ModuleName}){(e.SafetyProtected || e.Type == "ERROR_MSG" ? " [PROTECTED]" : "")}";
    _dm.Text = _sdm.Text = $"{e.KssTimestamp}\n{e.Message}"; _do.IsVisible = _sdo.IsVisible = true; return true; }
  public void CloseDetailsModal() { _do.IsVisible = _sdo.IsVisible = false; }
  public string? ResolveJumpNodeId(LE? e) { if (e is null) return null; if (!Emp(e.ModuleName) && _hn(e.ModuleName)) return e.ModuleName;
    var m = NidRx.Match(e.Message ?? ""); return m.Success && _hn(m.Groups[1].Value) ? m.Groups[1].Value : null; }
  public bool TryJumpToSelectedNode() { if (!_fr || _md != M.ManualT1 || _rl < UR.Expert) return Er("MODE_OR_ROLE_FORBIDDEN_ADR010");
    if (ResolveJumpNodeId(Se) is not { } nid) return Er("NO_MATCHING_NODE"); _ec = _et.Text = ""; return _jn(nid); }
  static IReadOnlyList<LE>? RdL(J? p) => TryReadLogbookEntriesCompat(p);
  static J QP(uint m) => new() { ["max_results"] = 64, ["filter_mask"] = (ulong)m };
  void Bmp() => Interlocked.Increment(ref _qg); bool Er(string c, string d = "") { _ec = c; _et.Text = d.Length == 0 ? c : $"{c}: {d}"; return false; }
  void AR(IReadOnlyList<LE> rows) { _rs.Clear(); _rs.AddRange(rows); _sel = _rs.Count > 0 ? Clamp(_sel, 0, _rs.Count - 1) : -1; _ec = _et.Text = ""; RL(); SS(); }
  void SC() { for (int r = 0; r < 6; r++) for (int c = 0; c < 3; c++) { bool on = (_fm & BitFor(r, c)) != 0u; var b = _fb[r,c];
      b.IsEnabled = !_co; b.Background = on ? T.AccentBlue : T.SubtleBg; _ft[r,c].Foreground = on ? Brushes.White : T.TextPrimary; }
    _rf.IsEnabled = _sr.IsEnabled = _fr && !_co; _rsB.IsEnabled = !_co; }
  void RL() { _sy = true; void L(ListBox b, bool c) { b.ItemsSource = _rs.Select(e => MR(e, c)).ToList(); b.SelectedIndex = _sel; }
    L(_ls, false); L(_sl, true); _eb.IsVisible = _fr && !_co && _rs.Count == 0; _sy = false; }
  void SS() { var e = Se; _mdB.IsEnabled = _sd.IsEnabled = e is not null;
    _jpB.IsEnabled = _sj.IsEnabled = _fr && _md == M.ManualT1 && _rl >= UR.Expert && !Emp(ResolveJumpNodeId(e));
    _st.Text = e is null ? "Select entry (SafetyProtected immutable)." : $"#{e.Seq} [{e.Type}/{e.UserClass}] {e.Code} ({e.ModuleName}) — {(e.Message.Length > 110 ? e.Message[..110] + "…" : e.Message)}"; }
  static (Border, TB, TextBox) MD(string nO, string nM, Action close) { var h = U.H("Logbook Full Audit Details", 12);
    TextBox tb = new() { Name = nM, IsReadOnly = true, TextWrapping = TextWrapping.Wrap, AcceptsReturn = true, MinHeight = 96, MaxHeight = 200, FontFamily = new("Consolas, Monospace"), FontSize = 11 };
    var bx = U.Card(U.Col(6,h,tb,Bt(nO+"_C","Close Details",124,1,close)), T.SurfaceBg, T.AccentBlue, vis: false); bx.Name = nO; bx.Padding = new(10); return (bx,h,tb); }
  static Control MR(LE e, bool cmp) {
    var (fr,wa,ab,tp) = (T.FaultRed,T.WarningAmber,T.AccentBlue,T.TextPrimary); int mx = cmp ? 28 : 84;
    bool er = e.Type == "ERROR_MSG", wn = e.Type is "WAIT" or "DIALOG" or "NOTIFICATION", pr = e.SafetyProtected || er;
    string pv = e.Message.Length > mx ? e.Message[..mx] + "…" : e.Message;
    var row = U.Row(6, T.CreateIcon(er ? Oct : wn ? Cir : Sqr, er ? fr : wn ? wa : ab, 15), U.Mono(e.Code,tp,11), T.CreatePill(e.UserClass,T.SubtleBg,tp,out _), T.CreatePill(e.ModuleName,T.AccentBlueTint,ab,out _));
    if (pr) row.Children.Add(U.Card(U.Row(4, T.CreateIcon(T.IconMode,fr,12), T.MakeText("PROTECTED",10,fr,FW.Bold)), T.ErrorTint, fr));
    if (!cmp) row.Children.Add(U.Mono(e.KssTimestamp,T.TextMuted,10)); row.Children.Add(T.MakeText(pv,11,tp)); return row;
  }
}

public static partial class SafetyZoneValidation {
  const string Ip = "INVALID_PAYLOAD", Ds = "DISABLED";
  internal static (string K, string S, string O) FmtHub(bool fr, in TelemetrySnapshotV11 sn, string rob, string ck, string lk, M md, UR rl, string bn, ulong rev, int oc, int ac) {
    var (io,w7,w8) = fr ? (sn.IoState,sn.Wave7,sn.Wave8) : (null,null,null);
    string us = w7 is { Configured: true } ? (w7.UserSafClosed ? "CLOSED" : "OPEN!") : "UNKNOWN", c4 = w8 is { Configured: true } ? $"0x{w8.Cia402Statusword:X4}" : "UNKNOWN";
    string s = io is { Configured: true } ? $"E-Stop:{(io.EstopActive ? "TRIPPED" : "CLEAR")} | $USER_SAF:{us}\n"
      + $"DrivePin:{(io.DriveFaultPinActive ? "ACTIVE" : "CLEAR")} | V{io.ViolationCode} {io.SafetyVerdict} | CiA-402:{c4}" : "Safety I/O: UNKNOWN";
    return ($"Robot:{rob}\nShield:1kHz HARD_REJECT | T1<=250mm/s | Weld<=0.35rad/10mm | sigma_min\nChecksum:{ck} Rev:{rev}", s,
      $"Checksum: {ck} | {lk}\nMode:{md} Role:{rl} | {bn}\nZones Rev:{rev} ({oc}/8 OBB,{ac}/8 Axis)\nRO robot.yaml (No Bypass)");
  }
  public static bool ValidateAndBuildPayload(IReadOnlyList<CZ>? ct, IReadOnlyList<AZ>? ax, int aj, double[]? qn, double[]? qx, out J? pl, out string ec) { (pl, ec) = Build(ct,ax,aj,qn,qx); return pl is not null; }
  static (J?, string) Build(IReadOnlyList<CZ>? ct, IReadOnlyList<AZ>? ax, int aj, double[]? qn, double[]? qx) {
    if (ct is null || ax is null || aj is < 3 or > 11) return (null, Ip); if (ct.Count > 8 || ax.Count > 8) return (null, "ZONE_CAP_EXCEEDED");
    JA ca = new(), aa = new(); HashSet<int> ci = [], ai = []; ushort vm = (ushort)((1u << aj) - 1u);
    static string? Bz(int? id, string? m, HashSet<int> s) => id is not (>= 1 and <= 255) || !s.Add(id.Value) ? "INVALID_ZONE_ID" : !OkM(m) ? "INVALID_ZONE_MODE" : null;
    foreach (var z in ct) { if (Bz(z?.Id,z?.Mode,ci) is { } e) return (null, e); var v = z!.V; bool a = z.Mode != Ds;
      if (v is not { Length: 9 } || !v.All(Fin) || v[0..3].Any(x => Abs(x) > 1e5) || v[3..6].Any(x => (a ? x <= 0 : x < 0) || x > 2e4) || v[6..9].Any(x => Abs(x) > 180)) return (null, "INVALID_OBB_BOUNDS"); ca.Add(OJ(z)); }
    foreach (var z in ax) { if (Bz(z?.Id,z?.Mode,ai) is { } e) return (null, e); if (z!.MinSi is not { Length: 11 } mn || z.MaxSi is not { Length: 11 } mx) return (null, Ip);
      ushort m = z.AxisMask; bool a = z.Mode != Ds; if (a && (m == 0 || (m & ~vm) != 0)) return (null, "INVALID_AXIS_MASK"); double[] jl = new double[11], jh = new double[11];
      for (int u = 0; u < 11; u++) { double l = u < aj ? mn[u] : 0, h = u < aj ? mx[u] : 0; bool mk = a && ((m >> u) & 1) != 0;
        if (!Fin(l+h) || Abs(l) > 20 || Abs(h) > 20 || l > h || (mk && l >= h)) return (null, "INVALID_AXIS_BOUNDS");
        if (mk && qn?.Length > u && qx?.Length > u && Fin(qn[u]+qx[u]) && qn[u] < qx[u] && (l < qn[u]-1e-6 || h > qx[u]+1e-6)) return (null, "AXIS_ZONE_EXCEEDS_SAFETY_CONFIG"); jl[u] = l; jh[u] = h; }
      aa.Add(new J { ["id"] = z.Id, ["mode"] = z.Mode, ["axis_mask"] = (int)m, ["min_rad"] = JArr(jl), ["max_rad"] = JArr(jh) }); }
    return CadMultiSeamZoneSupervisionFormatter.IsValidWorkspaceZoneArgs(ca, aa) ? (new J { ["cartesian_zones"] = ca, ["axis_zones"] = aa }, "") : (null, Ip);
  }
  public static bool TryParseZonesResponse(J? p, out List<CZ> ct, out List<AZ> ax, out ulong rev, out bool cor) {
    List<CZ> c0 = []; List<AZ> a0 = []; ct = c0; ax = a0; rev = 0; cor = false; bool Bad() { c0.Clear(); a0.Clear(); return false; }
    if (p is null || (p.ContainsKey("ok") && !Bv(p["ok"], false))) return false; rev = J64(p["revision"]) ?? 0; cor = Bv(p["corrupt"], false);
    if (p.TryGetPropertyValue("cartesian_zones", out var cn)) { if (cn is not JA ca || ca.Count > 8) return false; HashSet<int> cids = [];
      try { var obs = SceneObbParser.ParseWorkspaceZoneObbsFromJson(ca.ToJsonString()); if (obs.Count != ca.Count) return false;
        foreach (var s in obs) { if (!s.Id.AsSpan().StartsWith("zone_") || !int.TryParse(s.Id.AsSpan(5), out int id) || id is < 1 or > 255 || !cids.Add(id)) return Bad();
          var co = ca.OfType<J>().FirstOrDefault(o => (J64(o["id"]) ?? 0) == (ulong)id); if (co is null) return Bad();
          var (c,h,r) = (s.CenterBaseMm,s.HalfExtentsMm,s.RotationBase.ToRpy());
          if (!c.IsFinite || !h.IsFinite || !r.IsFinite || (s.ModeOrKind != Ds && Min(h.X, Min(h.Y, h.Z)) <= 0)) return Bad();
          c0.Add(new(id, s.ModeOrKind, Bv(co["check_flange_and_wrist"], true), [c.X,c.Y,c.Z,h.X,h.Y,h.Z,RadToDeg(r.X),RadToDeg(r.Y),RadToDeg(r.Z)])); } } catch { return Bad(); } }
    if (p.TryGetPropertyValue("axis_zones", out var an)) { if (an is not JA aa || aa.Count > 8) return Bad(); HashSet<int> ids = [];
      foreach (var it in aa) { if (it is not J o || J64(o["id"]) is not (>= 1 and <= 255 and var id) || !ids.Add((int)id) || J64(o["axis_mask"]) is not (<= 0x7FF and var mk)
          || JStr(o["mode"]) is not { } m || !OkM(m) || !Rd11(o["min_rad"], out var mn) || !Rd11(o["max_rad"], out var mx)) return Bad();
        for (int u = 0; u < 11; u++) if (Abs(mn[u]) > 1e4 || Abs(mx[u]) > 1e4 || mn[u] > mx[u]) return Bad(); a0.Add(new((int)id, m, (ushort)mk, mn, mx)); } }
    return true;
  }
}
