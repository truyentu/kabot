using System.Collections; using System.Numerics; using System.Text.Json.Nodes;
using Avalonia.Controls; using Avalonia.Media; using Avalonia.Threading; using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Protocol;
using static System.Math; using static RobotHmi.Protocol.HmiUnits; using static RobotHmi.Cobot.Apps.M4Ui;
namespace RobotHmi.Cobot.Safety;
using AP = Bridge.CobotAxisProjection; using AZ = AxisZoneDraft; using B = Button; using CZ = CartesianZoneDraft; using DC = Bridge.CobotDaemonClient;
using IC = IpcCodec; using J = JsonObject; using KP = DesignSystem.TouchNumericKeypadDialog; using T = DesignSystem.PolyScopeXTokens;
using TB = TextBlock; using TS = TelemetrySnapshotV11; using U = ApplicationLauncherView; using VG = Viewport3D.Viewport3DHudOverlay; using ZV = SafetyZoneValidation;

public sealed record JointLimitRowInfo(int Index, string Axis, string Kind, string CurrentText, string BoundsText, string OverrideText, string Status);
public sealed record CartesianZoneDraft(int Id, string Mode, bool CheckFlangeAndWrist, double[] V);
public sealed record AxisZoneDraft(int Id, string Mode, ushort AxisMask, double[] MinSi, double[] MaxSi);
internal sealed record ZonePoll(MultiSeamCadZoneStateDto? Z, ScanStateSnapshotDto? Sc, Workcell6dStateDto? W6, ExternalAxesStateDto? Ex, string? Json);

public static partial class SafetyZoneValidation {
  public const int MaxZones = 8;
  public static readonly string[] AllowedModes = ["DISABLED", "INSIDE_STOP", "OUTSIDE_STOP", "INSIDE_PERMITTED"];
  internal static double ToD(double v, bool p) => p ? MetersToMm(v) : RadToDeg(v); internal static double ToS(double v, bool p) => p ? MmToMeters(v) : DegToRad(v);
}

public sealed class SafetyWorkspaceZonesView {
  static readonly string[] FK = "cx,cy,cz,hx,hy,hz,rx,ry,rz".Split(','), FL = "X,Y,Z,HX,HY,HZ,RX,RY,RZ".Split(',');
  DC? _d; Func<Window?> _w; Func<bool> _c; VG _g; Action _o; Action? _gz;
  List<CZ> _ct = [], _bC = []; List<AZ> _ax = [], _bA = []; List<JointLimitRowInfo> _jr = [];
  (Border C, TB A, Border P, TB K, TB I, ProgressBar R, B Bt)[] _ju = new (Border, TB, Border, TB, TB, ProgressBar, B)[11];
  Dictionary<string, B> _bt = new(Ord), _fb = new(Ord); ListBox _cl, _al; ComboBox _md, _ai;
  CheckBox _fw; Border _cb, _vb; TB _vt, _rt, _ji; StackPanel _oe, _ae; int[] _pl = [0];
  KP? _kp; TS _sn; ulong _rv; long _zg, _ms; string _vd = "CLEAR", _pv = "CLEAR";
  bool _fr, _sy, _ea, _ul, _dr, _co, _df; int _ic = -1, _ia = -1, _aj = 6, _arm = 6, _vi, _pvi; ushort _mk;

  public Control ZonesPanel { get; } public Control JointLimitsPanel { get; } public IReadOnlyList<JointLimitRowInfo> JointLimitRows => _jr;
  public IReadOnlyDictionary<string, B> ActionButtons => _bt; public IReadOnlyDictionary<string, B> FieldButtons => _fb;
  public IReadOnlyList<CZ> CartesianZones => _ct; public IReadOnlyList<AZ> AxisZones => _ax; public bool IsUnlocked => _ul; public bool HasUnsavedChanges => _dr;
  public ulong ZoneRevision => _rv; public bool ZoneCorrupt => _co; public string LastZoneVerdict => _vd; public int LastViolatedZoneId => _vi;
  public string LivePreviewVerdict => _pv; public int LivePreviewViolatedZoneId => _pvi; public int SelectedObbId => Oi(false) ? _ct[_ic].Id : 0;
  public string DisplayedViolationText => _vt.Text ?? ""; public bool IsCorruptBannerVisible => _cb.IsVisible;
  public bool IsViolationBannerVisible => _vb.IsVisible; public bool IsDriftWarningVisible => _df; internal long MutSeq => _ms;

  public SafetyWorkspaceZonesView(DC? d, Func<Window?> w, Func<bool> c, VG g, Action o, Action? goZ = null) {
    _d = d; _w = w; _c = c; _g = g; _o = o; _gz = goZ; var (fr, tm, tp) = (T.FaultRed, T.TextMuted, T.TextPrimary);
    static Border C4(params Control[] x) => U.Card(U.Col(4, x)); ListBox Ls(string n, double h, bool a) => Lst(n, h, i => { if (!_sy) SelectZone(a, i); });
    _cb = U.Card(Tx("corrupt_workspace_zone_registry", true, Brushes.White), fr, Brushes.White, vis: false);
    _vt = Tx("", true, fr); _vb = U.Card(_vt, T.ErrorTint, fr, vis: false); _rt = U.Mono("Rev:—|Offline", tp, 11);
    Ab(_bt, "Zn_", ("add_obb","+OBB",70,2,()=>AddObbZone()), ("rem_obb","Del",62,5,()=>RemoveZone(false)), ("add_axis","+Axis",70,2,()=>AddAxisZone()), ("rem_axis","Del",62,5,()=>RemoveZone(true)));
    _cl = Ls("CartZonesList", 80, false); _al = Ls("AxisZonesList", 68, true);
    _md = Cb("ZoneModeCombo", 148, ZV.AllowedModes, x => SetMode(_ea, x.SelectedItem + "")); _ai = Cb("AxisIndexCombo", 76, null, x => SetAxisIndex(x.SelectedIndex));
    _fw = new() { Name = "ObbFlangeWristChk", Content = "Flange & Wrist", IsChecked = true, MinHeight = 44 };
    _fw.IsCheckedChanged += (_, _) => { if (!_sy && Os(false)) Mut(() => _ct[_ic] = _ct[_ic] with { CheckFlangeAndWrist = _fw.IsChecked == true }); };
    WrapPanel og = new(); for (int i = 0; i < 9; i++) { string k = FK[i]; var b = _fb[k] = Bt("Obb_"+k, FL[i], 88, 0, () => Ok(k)); b.Margin = new(2); og.Children.Add(b); }
    _oe = U.Col(4, _fw, og); Ab(_fb, "Ax_", ("amin","Min",100,0,()=>Ok("amin")), ("amax","Max",100,0,()=>Ok("amax")));
    _ae = U.Col(4, U.Row(6, Tx("Axis:", true), _ai), Wrap(_fb["amin"], _fb["amax"]));
    ZonesPanel = new ScrollViewer { Content = U.Col(6, _cb, _vb, _rt, Cols("1*,1.35*",
      C4(Tx("OBB(8)", true), Wrap(_bt["add_obb"],_bt["rem_obb"]), _cl, Tx("Axis(8)", true), Wrap(_bt["add_axis"],_bt["rem_axis"]), _al),
      C4(U.Row(6, Tx("Mode:", true), _md), _oe, _ae))) };
    var jl = U.Col(4);
    for (int i = 0; i < 11; i++) { int x = i; var ax = Tx($"J{i+1}", true); var pl = T.CreatePill("REV(°)", T.AccentBlueTint, T.AccentBlue, out var kt);
      var inf = U.Mono("—", tm, 11); var bar = new ProgressBar { Maximum = 100, Width = 72, Height = 12 };
      var tb = U.Btn($"TightenAx_{i}", "Tighten", 70, 44, () => { if (AddAxisZone(x)) _gz?.Invoke(); });
      var cd = U.Card(U.Row(6, ax, pl, inf, bar, tb)); _ju[i] = (cd, ax, pl, kt, inf, bar, tb); jl.Children.Add(cd); }
    _ji = Tx("", false, tm); jl.Children.Add(_ji);
    JointLimitsPanel = new ScrollViewer { Content = U.Col(6, U.H("Joint Limits (3..11 DOF)", 14), Tx("RO robot.yaml · Tighten via Axis Zones", false, tm), jl) };
    Se(); Rj();
  }
  public void SetUnlocked(bool v) { _ul = v; if (!v) Ck(); Se(); Rj(); }
  public void CloseActiveKeypad() => Ck();
  void Ck() { if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(Ck); return; } try { _kp?.Close(); } catch { } _kp = null; }
  public void SelectZone(bool a, int i) { if (i < 0 || i >= (a ? _ax.Count : _ct.Count)) return; if (a) _ia = i; else _ic = i; _ea = a; Sa(); }
  public bool AddObbZone(CZ? c = null) => Ca(_ct.Count) && Mut(() => { _ct.Add(c is null ? new(NId(_ct.Select(x => x.Id)), "INSIDE_STOP", true, [450,0,300,120,120,120,0,0,0]) : Cpy(c)); _ic = _ct.Count - 1; _ea = false; });
  public bool AddAxisZone(int ax = 0, AZ? c = null) { if (!Ca(_ax.Count)) return false; int u = Clamp(ax, 0, Max(0, _aj - 1));
    double[] mn = new double[11], mx = new double[11]; (mn[u], mx[u]) = Da(u);
    return Mut(() => { _ax.Add(c is null ? new(NId(_ax.Select(x => x.Id)), "INSIDE_PERMITTED", (ushort)(1u << u), mn, mx) : Cpy(c)); _ia = _ax.Count - 1; _ea = true; }); }
  public bool RemoveZone(bool a) => Os(a) && Mut(() => { if (a) { _ax.RemoveAt(_ia); _ia = Min(_ia, _ax.Count - 1); } else { _ct.RemoveAt(_ic); _ic = Min(_ic, _ct.Count - 1); } });
  public bool SetMode(bool a, string m) => Os(a) && ZV.OkM(m) && Mut(() => { if (a) _ax[_ia] = _ax[_ia] with { Mode = m }; else _ct[_ic] = _ct[_ic] with { Mode = m }; });
  public bool SetAxisIndex(int i) => Os(true) && i >= 0 && i < _aj && Mut(() => { var z = Cpy(_ax[_ia]); if (z.MinSi[i] >= z.MaxSi[i]) (z.MinSi[i], z.MaxSi[i]) = Da(i); _ax[_ia] = z with { AxisMask = (ushort)(1u << i) }; });
  public KP? CreateFieldKeypad(string k) => FM(k) is { } f ? new(f.l, f.u, f.c, f.lo, f.hi) : null;
  public bool CommitFieldKeypad(string k, KP? kp) => kp?.ConfirmedValue is { } v && FM(k) is { } f && kp.UnitLabel == f.u && SetField(k, v);
  public bool SetField(string k, double v) { if (!Ed || !ZV.Fin(v) || FM(k) is not { } f || v < f.lo || v > f.hi) return false;
    if (f.ix < 0) { var z = Cpy(_ax[_ia]); int u = FAx(z.AxisMask); double s = ZV.ToS(v, Pr(u)); return ZV.Fin(s) && Abs(s) <= 20 && Mut(() => { (f.ix == -2 ? z.MaxSi : z.MinSi)[u] = s; _ax[_ia] = z; }); }
    return Mut(() => { var z = Cpy(_ct[_ic]); z.V[f.ix] = v; _ct[_ic] = z; }); }
  public bool SelectZoneByViewportNodeId(string n) { int i = n?.AsSpan().LastIndexOf("zone_") ?? -1, x = i >= 0 && int.TryParse(n!.AsSpan(i + 5), out int id) ? _ct.FindIndex(z => z.Id == id) : -1;
    if (x < 0) return false; SelectZone(false, x); return true; }
  public bool TryBuildApplyPayload(out J? pl, out string ec) => ZV.ValidateAndBuildPayload(_ct, _ax, _aj, Jp?.QMin11, Jp?.QMax11, out pl, out ec);
  public string BuildChangeSummary() => $"OBB:{_ct.Count}/8 Ax:{_ax.Count}/8 R:{_rv}->{_rv + 1}";
  public void DiscardDrafts() { Bmp(); _ms++; Cln(_bC, _bA, _ct, _ax); _dr = false; _ic = Cl(0, _ct.Count); _ia = Cl(0, _ax.Count); Sa(); _o(); }
  public void MarkApplied(ulong r) { Bmp(); if (_rv > 0 && r > _rv) _df = true; _rv = r; _dr = false; Cln(_ct, _ax, _bC, _bA); Sa(); }
  public void ApplyLiveState(SafetyBannerEvaluation ev, bool c, in TS sn) { _sn = sn; _fr = IsFresh(c, ev, in sn);
    if (!_fr) { Bmp(); _rv = 0; _co = _dr = _df = false; _vd = _pv = "CLEAR"; _vi = _pvi = 0; _ct.Clear(); _ax.Clear(); _bC.Clear(); _bA.Clear();
      _ic = _ia = -1; Ck(); _cb.IsVisible = _vb.IsVisible = false; _rt.Text = "Rev:—|Offline"; Se(); Rj(); return; }
    if (Jp is { ActiveJoints: >= 3 and <= 11 } j) { _aj = j.ActiveJoints; _arm = Clamp(j.ArmDof, 3, Min(7, _aj)); _mk = j.JointKindMask11; }
    int p = _pvi; Ep(); if (_pvi != p) S3(); Sb(); Rj(); }
  public bool RefreshFromDaemon() { if (!_fr || _d is not { IsConnected: true }) return false; Bmp(); return Af(FetchZones(_d, true, _rv, _vi)); }
  public void RefreshFromDaemonBg() => PollZonesBg(true);
  internal void PollZonesBg(bool force) { if (!_fr) return; long g = Interlocked.Read(ref _zg); ulong rv = _rv; int vi = _vi;
    PollBg(_d, _pl, _c, () => FetchZones(_d!, force, rv, vi), r => { if (_fr && Interlocked.Read(ref _zg) == g) Af(r); }); }
  internal static void ApplyPoll(VG g, ZonePoll r) { if (g.SafetyHub is { } h) { h.ZonesView.Af(r); return; }
    g.ApplyZoneAndCollisionState(r.Z, r.Sc, r.W6, r.Ex); int vi = r.Z?.LastViolatedZoneId ?? 0;
    if (r.Json is { } j && g.SyncWorkspaceZonesFromJson(j, vi)) g.SetZoneRev(r.Z?.ZoneRevision ?? g.LastSyncedZoneRevision, vi); }
  internal static ZonePoll FetchZones(DC d, bool f, ulong rv, int vi) { var z = d.GetMultiSeamCadZoneState();
    return new(z, Rd(d, "GET_SCAN_STATE", IC.TryReadScanState), Rd(d, "GET_WORKCELL_6D_STATE", IC.TryReadWorkcell6dState), d.GetExternalAxesState(),
      f || (z is { Configured: true } && (z.ZoneRevision != rv || z.LastViolatedZoneId != vi)) ? Rd(d, "GET_WORKSPACE_ZONES", p => p?.ToJsonString()) : null); }
  internal void Rj() {
    _jr.Clear(); var jp = _fr ? Jp : null; string[] sk = ["UNKNOWN","VIOLATION","NEAR_LIMIT","OK"]; IBrush[] sc = [T.TextMuted,T.FaultRed,T.WarningAmber,T.SafeGreen];
    bool ok = AP.TryProjectAxes(jp?.Q11 ?? jp?.QRad, jp?.ActiveJoints ?? 0, jp?.JointKindMask11 ?? 0, out var sl) && jp is not null;
    int aj = ok ? jp!.ActiveJoints : _aj, arm = ok ? Clamp(jp!.ArmDof, 3, Min(7, aj)) : _arm; ushort mk = ok ? jp!.JointKindMask11 : _mk;
    for (int i = 0; i < 11; i++) { var u = _ju[i]; u.C.IsVisible = i < aj; if (i >= aj) continue;
      bool pr = ((mk >> i) & 1) != 0, hb = Kl(i, out var ql, out var qh) && ok;
      string ax = i < arm ? $"J{i+1}" : $"E{i-arm+1}", kd = pr ? "LIN(mm)" : "REV(°)", cur = ok ? sl![i].DisplayText : "—";
      double lo = hb ? ZV.ToD(ql, pr) : double.NaN, hi = hb ? ZV.ToD(qh, pr) : double.NaN, f = hb ? (sl![i].DisplayValue - lo) / (hi - lo) : double.NaN;
      bool vf = hb && ZV.Fin(f); int si = !vf ? 0 : (f <= 0 || f >= 1) ? 1 : (f is < .05 or > .95) ? 2 : 3;
      string bnd = vf ? F($"[{lo:F1}..{hi:F1}] {Uo(pr)}") : "UNKNOWN";
      var az = _ax.FirstOrDefault(a => a.Mode != "DISABLED" && ((a.AxisMask >> i) & 1) != 0);
      string ov = az is null ? "—" : F($"Z#{az.Id} [{ZV.ToD(az.MinSi[i], pr):F1}..{ZV.ToD(az.MaxSi[i], pr):F1}]"); _jr.Add(new(i, ax, kd, cur, bnd, ov, sk[si]));
      u.A.Text = ax; u.K.Text = kd; u.P.Background = pr ? T.AmberTint : T.AccentBlueTint; u.K.Foreground = pr ? T.AmberText : T.AccentBlue;
      u.I.Text = $"{cur} | K:{bnd} | Z:{ov}"; u.I.Foreground = vf ? T.TextPrimary : T.FaultRed; u.Bt.IsEnabled = Ca(_ax.Count);
      u.R.Value = vf ? Clamp(f * 100, 0, 100) : 0; u.R.Foreground = sc[si];
    } _ji.IsVisible = aj < 11; _ji.Text = aj < 11 ? $"Inactive ({aj + 1}..11): —" : "";
  }
  JointPositionsDto? Jp => _sn.JointPositions; bool Ed => _ul && !_co;
  bool Kl(int u, out double lo, out double hi) { lo = hi = double.NaN;
    if (Jp is not { QMin11: { } n, QMax11: { } x } || u < 0 || u >= Min(n.Length, x.Length) || !ZV.Fin(n[u] + x[u]) || n[u] >= x[u]) return false; lo = n[u]; hi = x[u]; return true; }
  bool Af(ZonePoll r) {
    var zz = r.Z is { Configured: true } z ? z : null; bool sy = false; if (zz is not null) { _vd = zz.LastZoneVerdict; _vi = zz.LastViolatedZoneId; }
    if (r.Json is { } j) { try { if (JsonNode.Parse(j) is J jo && ZV.TryParseZonesResponse(jo, out var c, out var a, out ulong rv, out bool cor)) {
      sy = true; _co = (zz?.ZoneCorrupt ?? false) || cor; _rv = rv > 0 ? rv : (zz?.ZoneRevision ?? _rv);
      if (!_dr) { Cln(c, a, _ct, _ax); Cln(c, a, _bC, _bA); _ic = Cl(_ic, _ct.Count); _ia = Cl(_ia, _ax.Count); } } } catch { } if (!sy) _co = true; }
    else if (zz is not null) _co = zz.ZoneCorrupt; if (_co) Ck(); _g.ApplyZoneAndCollisionState(r.Z, r.Sc, r.W6, r.Ex);
    if (sy) Sa(); else { Ep(); Sb(); Se(); Rj(); } _o(); return r.Z is not null || sy;
  }
  void Ep() => (_pv, _pvi) = _fr && !_co ? ZV.EvaluateLivePreview(_ct, _ax, Jp?.TcpXyzMm, Jp?.Q11 ?? Jp?.QRad, _aj) : ("CLEAR", 0);
  void S3() { int v = _pvi != 0 ? _pvi : _vi; _g.SetZoneRev(_rv, v, SelectedObbId); _ = _g.SyncWorkspaceZonesFromJson(ZV.BuildViewportJson(_ct), v); }
  void Sa() { Ep(); S3(); Sb(); Se(); Rj(); }
  void Sb() { _cb.IsVisible = _co; string m = _pv != "CLEAR" ? $"⚠ {_pv} #{_pvi} (PRE-CHECK)" : _g.DisplayedViolationText;
    if (m.Length == 0 && _vd != "CLEAR") m = $"⚠ {_vd} #{_vi}"; _vt.Text = m; _vb.IsVisible = m.Length > 0; int id = _pvi != 0 ? _pvi : _vi;
    _rt.Text = F($"Rev:{_rv}|{_ct.Count}/8 OBB·{_ax.Count}/8 Ax|{(_co ? "CORRUPT" : _pv != "CLEAR" ? _pv : _vd)} #{id}{(_dr ? "*" : "")}{(_df ? "|DRIFT" : "")}"); }
  void Se() { _sy = true; static void Ls(ListBox l, IEnumerable<string> s, int i) { l.ItemsSource = s.ToList(); l.SelectedIndex = i; }
    Ls(_cl, _ct.Select(z => $"#{z.Id} {z.Mode}"), _ic); Ls(_al, _ax.Select(z => $"#{z.Id} {z.Mode} 0x{z.AxisMask:X3}"), _ia);
    _ai.ItemsSource = Enumerable.Range(0, _aj).Select(i => i < _arm ? $"J{i+1}" : $"E{i-_arm+1}").ToList();
    _bt["add_obb"].IsEnabled = Ca(_ct.Count); _bt["rem_obb"].IsEnabled = Os(false); _bt["add_axis"].IsEnabled = Ca(_ax.Count); _bt["rem_axis"].IsEnabled = Os(true);
    bool ed = Ed, hc = !_ea && Oi(false), ha = _ea && Oi(true); _oe.IsVisible = hc; _ae.IsVisible = ha; _md.IsEnabled = ed && (hc || ha);
    if (hc) { var z = _ct[_ic]; _md.SelectedItem = z.Mode; _fw.IsChecked = z.CheckFlangeAndWrist; _fw.IsEnabled = ed;
      for (int i = 0; i < 9; i++) { var b = _fb[FK[i]]; b.Content = F($"{FL[i]}:{z.V[i]:0.#}{(i < 6 ? "mm" : "°")}"); b.IsEnabled = ed; } }
    if (ha) { var z = _ax[_ia]; int a = FAx(z.AxisMask); bool p = Pr(a); string u = Uo(p); _md.SelectedItem = z.Mode; _ai.SelectedIndex = Clamp(a, 0, Max(0, _aj - 1));
      En(ed, _ai, _fb["amin"], _fb["amax"]); _fb["amin"].Content = F($"Min:{ZV.ToD(z.MinSi[a],p):0.##}{u}"); _fb["amax"].Content = F($"Max:{ZV.ToD(z.MaxSi[a],p):0.##}{u}"); } _sy = false; }
  (double lo, double hi) Da(int u) { var (l, h) = Kl(u, out var ql, out var qh) ? (Max(-20, ql), Min(20, qh)) : (-1.5, 1.5); if (l >= h) (l, h) = (-1.5, 1.5); double p = (h - l) * .1; return (l + p, h - p); }
  (int ix, string l, string u, double c, double lo, double hi)? FM(string k) { int ix = k == "amax" ? -2 : k == "amin" ? -1 : Array.IndexOf(FK, k);
    if (ix < 0) { if (k is not ("amin" or "amax") || !Oi(true)) return null; var z = _ax[_ia]; int a = FAx(z.AxisMask); bool p = Pr(a), mx = ix == -2; double h = p ? 2e4 : 1145;
      return (ix, mx ? "Max" : "Min", Uo(p), ZV.ToD((mx ? z.MaxSi : z.MinSi)[a], p), -h, h); }
    return Oi(false) ? (ix, FL[ix], Uo(ix < 6), _ct[_ic].V[ix], ix < 3 ? -1e5 : ix < 6 ? 1 : -180, ix < 3 ? 1e5 : ix < 6 ? 2e4 : 180) : null; }
  void Ok(string k) { if (CreateFieldKeypad(k) is { } kp) _ = KpAsync(_c, _w, _d, () => Os(k is "amin" or "amax"), () => _kp, x => _kp = x, kp, d => CommitFieldKeypad(k, d)); }
  void Bmp() => Interlocked.Increment(ref _zg); bool Ca(int n) => Ed && n < 8; bool Oi(bool a) => a ? _ia >= 0 && _ia < _ax.Count : _ic >= 0 && _ic < _ct.Count;
  bool Os(bool a) => Ed && Oi(a); bool Pr(int u) => ((_mk >> u) & 1) != 0; static string Uo(bool p) => p ? "mm" : "deg";
  bool Mut(Action a) { a(); _ms++; _dr = true; Sa(); _o(); return true; } static int Cl(int i, int n) => n > 0 ? Clamp(i, 0, n - 1) : -1;
  static CZ Cpy(CZ z) => z with { V = [.. z.V] }; static AZ Cpy(AZ z) => z with { MinSi = [.. z.MinSi], MaxSi = [.. z.MaxSi] };
  static void Cln(List<CZ> s1, List<AZ> s2, List<CZ> d1, List<AZ> d2) { d1.Clear(); d1.AddRange(s1.Select(Cpy)); d2.Clear(); d2.AddRange(s2.Select(Cpy)); }
  ComboBox Cb(string n, int w, IEnumerable? s, Action<ComboBox> a) { ComboBox c = new() { Name = n, Width = w, MinHeight = 44, ItemsSource = s, SelectedIndex = 0 }; c.SelectionChanged += (_, _) => { if (!_sy) a(c); }; return c; }
  static TB Tx(string s, bool b = false, IBrush? c = null) => T.MakeText(s, 11, c ?? T.TextPrimary, b ? FontWeight.Bold : FontWeight.Normal, true);
  static int NId(IEnumerable<int> u) { var s = u.ToHashSet(); int i = 1; while (i < 255 && s.Contains(i)) i++; return i; }
  static int FAx(ushort m) => m == 0 ? 0 : Min(10, BitOperations.TrailingZeroCount(m));
}
