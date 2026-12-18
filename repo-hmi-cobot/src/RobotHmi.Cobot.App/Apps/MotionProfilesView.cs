using System.Text.Json.Nodes; using Avalonia.Controls; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.PolyScope; using RobotHmi.Cobot.Shell; using RobotHmi.Protocol;
using B = Avalonia.Controls.Button; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient; using FW = Avalonia.Media.FontWeight;
using KP = RobotHmi.Cobot.DesignSystem.TouchNumericKeypadDialog; using M = RobotHmi.Protocol.CellOperatingMode; using MG = RobotHmi.Cobot.Apps.MotionProfileGroup;
using N = RobotHmi.Cobot.PolyScope.SkillFlowTreeNode; using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using TB = Avalonia.Controls.TextBlock;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView; using UR = RobotHmi.Abstractions.HmiUserRole;
namespace RobotHmi.Cobot.Apps;
public enum MotionProfileGroup { Joint, Linear, Process }
public sealed class MotionProfileItem(string name, MG group, double velScale, double speedMmS, double cDisMm, bool isBuiltIn = false) {
  public string Name { get; set; } = name; public MG Group { get; set; } = group;
  public double VelScale { get; set; } = velScale; public double SpeedMmS { get; set; } = speedMmS; public double CDisMm { get; set; } = cDisMm; public bool IsBuiltIn { get; } = isBuiltIn;
}
public abstract class M4AppViewBase : UserControl {
  protected const string T1E = "calibration_requires_manual_t1", Inv = "INVALID_PAYLOAD", Inact = "WIZARD_INACTIVE", BadT = "TELEMETRY_INVALID";
  protected const StringComparison SC = StringComparison.Ordinal; protected static readonly StringComparer Ord = M4Ui.Ord, OrdI = M4Ui.OrdI;
  protected readonly DC? _dc; protected readonly Func<Window?> _w; protected readonly Func<bool> _cl; protected readonly Action? _om;
  protected readonly int[] _pl = [0]; protected readonly TB _st, _err; protected readonly Border _drf; protected bool _fr, _bz, _sy; protected KP? _kp;
  protected SafetyBannerEvaluation _ev = M4Ui.OffEval; protected M _md = M.ManualT1; protected UR _rl = UR.Operator; protected TelemetrySnapshotV11 _sn;
  public string LastErrorCode { get; protected set; } = ""; public bool IsDriftWarningVisible => _drf.IsVisible; public string DisplayedStatus => _st.Text ?? ""; public string DisplayedError => _err.Text ?? "";
  protected M4AppViewBase(DC? dc, Func<Window?> w, Func<bool> cl, Action? om, string s) {
    _dc = dc; _w = w; _cl = cl; _om = om; Margin = new(10); _st = T.MakeText(s, 12, T.TextMuted, FW.SemiBold, true); _err = T.MakeText("", 11, T.FaultRed, FW.Bold, true);
    _drf = U.Card(T.MakeText("ADR-010 DRIFT", 11, T.AmberText, FW.Bold, true), T.AmberTint, T.WarningAmber, vis: false); }
  public void CloseActiveKeypad() { if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(CloseActiveKeypad); return; } try { _kp?.Close(); } catch { } _kp = null; }
  protected bool CanWrite => _fr && _ev.State == SafetyBannerState.SafeReady && !_ev.MotionLocked && _md == M.ManualT1 && _rl >= UR.Expert && !_bz;
  protected bool UpdateLive(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TelemetrySnapshotV11 sn) {
    _ev = ev; _md = md; _rl = rl; _sn = sn; _fr = M4Ui.IsFresh(conn, ev, in sn); _bz = _fr && RobotStatePopoverView.IsBurstOrJobActive(sn.Status, sn.BurstStatus);
    if (!_fr) _st.Text = "Offline."; else if (_st.Text == "Offline.") _st.Text = $"Online ({md} · {rl})."; return _fr; }
  protected bool Cmd(string c, JsonObject? p = null) { var r = _dc!.SendCommand(c, p); return r.Ok || Err(r.ErrorCode, r.Detail); }
  protected bool Gate(string mc = "MODE_FORBIDDEN") => !_fr || _dc is null ? Err("DISCONNECTED") : (_ev.MotionLocked || _ev.State != SafetyBannerState.SafeReady) ? Err("SAFETY_MOTION_LOCKED", _ev.Reason)
    : _md != M.ManualT1 ? Err(mc, mc) : _rl < UR.Expert ? Err("INSUFFICIENT_ROLE") : !_bz || Err("BUSY");
  protected bool Err(string c, string d = "") { LastErrorCode = c; _err.Text = d.Length == 0 ? c : $"{c}: {d}"; return false; }
  protected bool Ok(string m) { Clr(); _st.Text = m; return true; } protected bool Clr() { LastErrorCode = _err.Text = ""; return true; }
  protected static string F(FormattableString s) => M4Ui.F(s); protected static bool Fin(double v) => double.IsFinite(v); protected static bool Blank(string? s) => M4Ui.Emp(s);
  protected static double Rad(double d) => HmiUnits.DegToRad(d); protected static double Deg(double r) => HmiUnits.RadToDeg(r);
  protected static JsonArray Ja(params double[] v) => M4Ui.JArr(v); protected static WrapPanel Wp(params Control[] c) => M4Ui.Wrap(c); protected static void En(bool v, params Control[] c) => M4Ui.En(v, c);
  protected static bool SafeId(string? s) => CobotAxisProjection.IsSafeId(s); protected static bool SafeNonBase(string? s) => ScanSupervisionFormatter.IsSafeNonBaseId(s, false);
  protected void OpenKp(KP? d, Action<KP> ok, Func<bool>? c = null) => _ = M4Ui.KpAsync(_cl, _w, _dc, c ?? (() => CanWrite), () => _kp, x => _kp = x, d, ok);
}
internal static partial class M4Ui {
  internal static readonly SafetyBannerEvaluation OffEval = new(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "DISCONNECTED");
  private static readonly (IBrush?, IBrush?)[] Sty = [(null,null),(T.AccentBlue,Brushes.White),(T.AccentBlueTint,T.AccentBlue),(T.SafeGreen,Brushes.White),(T.AmberTint,T.AmberText),(T.ErrorTint,T.FaultRed)];
  internal static bool IsFresh(bool c, SafetyBannerEvaluation e, in TelemetrySnapshotV11 s) =>
    c && s.Freshness == ConnectionFreshnessState.ConnectedFresh && e.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry);
  internal static void En(bool v, params Control[] cs) { foreach (var c in cs) c.IsEnabled = v; }
  internal static ListBox Lst(string n, double h, Action<int> s) { var l = new ListBox { Name = n, MinHeight = h }; l.SelectionChanged += (_, _) => { if (l.SelectedIndex >= 0) s(l.SelectedIndex); }; return l; }
  internal static B Bt(string n, string l, double w, int s, Action a) => U.Btn(n, l, w, 48, a, Sty[s].Item1, Sty[s].Item2);
  internal static void Ab(Dictionary<string, B> d, string p, params (string K, string L, double W, int S, Action A)[] xs) { foreach (var (k, l, w, s, a) in xs) d[k] = Bt(p + k, l, w, s, a); }
  internal static WrapPanel Wrap(params Control[] cs) { var p = new WrapPanel(); foreach (var c in cs) { c.Margin = new(0, 0, 6, 6); p.Children.Add(c); } return p; }
  internal static Grid Cols(string d, params Control[] cs) { var g = new Grid { ColumnDefinitions = new(d) }; int i = 0; foreach (var c in cs) { Grid.SetColumn(c, i++); g.Children.Add(c); } return g; }
  internal static void Sel(B b, bool on) { b.Background = on ? T.AccentBlue : T.SubtleBg; b.Foreground = on ? Brushes.White : T.TextPrimary; }
}
/// <summary>M4-07 Motion Profiles App (3 defaults, UP-11 Keypad, affected preview, Undo Apply, safe delete).</summary>
public sealed class MotionProfilesView : M4AppViewBase {
  private static readonly (string K, string T, string U, double Mn, double Mx, string E)[] Ks = [
    ("vel_scale","Vel","ratio",.01,1,"INVALID_VEL_SCALE"),("speed_mm_s","Speed","mm/s",.1,1500,"INVALID_SPEED"),("c_dis_mm","Blend","mm",0,200,"INVALID_BLEND")];
  private readonly PolyScopeWorkspacePanel _pn; private readonly Action _onM;
  private readonly List<MotionProfileItem> _ps = [new("Joint_Safe",MG.Joint,.25,100,0,true),new("Linear_Approach",MG.Linear,.25,100,5,true),new("Process_Weld",MG.Process,.25,12,1,true)];
  private readonly Dictionary<string, string> _np = new(Ord); private readonly Dictionary<string, B> _flt = new(Ord), _num = new(Ord);
  private readonly List<MotionProfileItem> _sh = []; private readonly TB _wn, _ah; private readonly ListBox _al = new() { Name = "ProfileAffectedNodesList", MinHeight = 110 };
  private readonly double[] _v = [.25, 100, 0]; private bool _ed; private MotionProfileItem? _sel; private MG? _f; private string _lp = "";
  public IReadOnlyList<MotionProfileItem> Profiles => _ps; public MotionProfileItem? SelectedProfile => _sel; public MG? ActiveGroupFilter => _f;
  public IReadOnlyDictionary<string, B> GroupFilterButtons => _flt; public IReadOnlyDictionary<string, B> NumericFieldButtons => _num;
  public ListBox ProfileListBox { get; } public TextBox ProfileNameBox { get; } public ComboBox GroupComboBox { get; }
  public B AddProfileButton { get; } public B DuplicateProfileButton { get; } public B DeleteProfileButton { get; }
  public B SaveProfileButton { get; } public B AssignToSelectedNodeButton { get; } public B ApplyToAffectedButton { get; }
  public int AffectedNodeCount { get; private set; } public IReadOnlyList<string> AffectedNodeIds { get; private set; } = []; public string DisplayedLimitWarning => _wn.Text ?? "";
  public MotionProfilesView(PolyScopeWorkspacePanel pn, Func<Window?> w, Func<bool> cl, Action onM) : base(null, w, cl, null, "Compile writes values.") {
    _pn = pn ?? throw new ArgumentNullException(nameof(pn)); _onM = onM; _wn = T.MakeText("", 11, T.AmberText, FW.SemiBold, true); _ah = T.MakeText("", 12, T.TextPrimary, FW.Bold);
    List<Control> fs = [], ns = []; void Flt(string k, MG? g) => fs.Add(_flt[k] = U.Btn("PF_" + k, k, 68, 44, () => SetGroupFilter(g)));
    Flt("All", null); Flt("Joint", MG.Joint); Flt("Linear", MG.Linear); Flt("Process", MG.Process);
    foreach (var f in Ks) { string k = f.K; ns.Add(_num[k] = U.Btn("PN_" + k, f.T, 168, 48, () => OpenKp(CreateKeypadForField(k), d => CommitKeypadResult(k, d), () => _ed), T.SurfaceBg, T.TextPrimary)); }
    ProfileListBox = M4Ui.Lst("MotionProfilesList", 220, i => { if (!_sy && i < _sh.Count) SelectProfile(_sh[i].Name); });
    AddProfileButton = Mb("AddProfileBtn", "+ Add", 80, 2, () => AddProfile()); DuplicateProfileButton = Mb("DupProfileBtn", "Dup", 82, 0, () => DuplicateSelectedProfile());
    DeleteProfileButton = Mb("DelProfileBtn", "Delete", 80, 5, () => DeleteSelectedProfile()); ProfileNameBox = U.Box("ProfileNameBox", "Name", max: 64);
    GroupComboBox = new() { Name = "ProfileGroupCombo", ItemsSource = new[] { MG.Joint, MG.Linear, MG.Process }, SelectedIndex = 0, MinHeight = 44, Width = 148 };
    SaveProfileButton = Mb("SaveProfileBtn", "Save", 104, 1, () => SaveProfile()); AssignToSelectedNodeButton = Mb("AssignNodeProfBtn", "Assign", 118, 2, () => AssignSelectedNodeToCurrentProfile());
    ApplyToAffectedButton = Mb("ApplyProfNodesBtn", "Apply", 136, 3, () => ApplySelectedProfileToAffectedNodes());
    var c0 = U.Card(U.Col(6, U.H("Profiles"), Wp([.. fs]), ProfileListBox, U.Row(6, AddProfileButton, DuplicateProfileButton, DeleteProfileButton)));
    var c1 = U.Card(U.Col(8, U.H("Editor"), U.Row(8, T.MakeText("Name:", 12, T.TextPrimary, FW.SemiBold), ProfileNameBox, GroupComboBox), Wp([.. ns]), _wn,
      Wp(SaveProfileButton, AssignToSelectedNodeButton, ApplyToAffectedButton), _ah, _al)); c1.Margin = new(10, 0, 0, 0);
    Content = U.DockEnd(U.Col(4, _st, _err), new ScrollViewer { Content = M4Ui.Cols("305,*", c0, c1) }, Dock.Top); SetGroupFilter(null); SelectProfile("Joint_Safe"); }
  public string? GetProfileNameForNode(string id) { SyncPid(); return _np.GetValueOrDefault(id); }
  public void ApplyLiveState(M mode, UR role, bool run) { _ed = mode == M.ManualT1 && role >= UR.Expert && !run; if (!_ed) CloseActiveKeypad(); RefreshUi(); }
  public void SetGroupFilter(MG? g) { _f = g; foreach (var (k, b) in _flt) M4Ui.Sel(b, k == (g?.ToString() ?? "All")); Rebuild(); }
  public bool SelectProfile(string name) {
    if (_ps.FirstOrDefault(x => OrdI.Equals(x.Name, name)) is not { } p) return false;
    _sel = p; ProfileNameBox.Text = p.Name; GroupComboBox.SelectedItem = p.Group; _v[0] = p.VelScale; _v[1] = p.SpeedMmS; _v[2] = p.CDisMm; Clr(); Rebuild(); RefreshAffectedPreview(); return true;
  }
  public KP? CreateKeypadForField(string k) => Idx(k) is >= 0 and int i ? new(Ks[i].T, Ks[i].U, _v[i], Ks[i].Mn, Ks[i].Mx) : null;
  public bool CommitKeypadResult(string k, KP? kp) => kp?.ConfirmedValue is { } v && Idx(k) is >= 0 and int i && Ord.Equals(kp.UnitLabel, Ks[i].U) && SetNumericField(k, v);
  public bool SetNumericField(string k, double v) {
    if (!Fin(v)) return Err("INVALID_NUMBER"); int i = Idx(k); if (i < 0) return false;
    if ((i < 2 ? v <= 0 : v < 0) || v > Ks[i].Mx) return Err(Ks[i].E); _v[i] = v; Clr(); RefreshUi(); return true;
  }
  public bool AddProfile(string? name = null, MG? group = null) {
    if (!Ed(false)) return false; MG g = group ?? _f ?? MG.Linear; string n = Blank(name) ? Next($"{g}_Custom") : name!.Trim();
    if (!Valid(n, null)) return false; var it = new MotionProfileItem(n, g, .25, g == MG.Process ? 15 : 100, g == MG.Joint ? 0 : 5); _ps.Add(it); SelectProfile(it.Name); return Ok("Added.");
  }
  public bool DuplicateSelectedProfile() { if (!Ed()) return false; var cp = new MotionProfileItem(Next(_sel!.Name + "_Copy"), _sel.Group, _sel.VelScale, _sel.SpeedMmS, _sel.CDisMm);
    _ps.Add(cp); SelectProfile(cp.Name); return Ok("Dup."); }
  public bool DeleteSelectedProfile() { if (!Ed()) return false; string dn = _sel!.Name; int dg = ReMap(dn, null); _ps.Remove(_sel); _sel = _ps.FirstOrDefault(); Rebuild();
    if (_sel is not null) SelectProfile(_sel.Name); else { ProfileNameBox.Text = ""; RefreshAffectedPreview(); } return Ok($"Deleted ({dg})."); }
  public bool SaveProfile(string? name = null, MG? group = null) { if (!Ed()) return false; string n = (name ?? ProfileNameBox.Text ?? "").Trim(); if (!Valid(n, _sel) || !ParamsOk()) return false;
    string old = _sel!.Name; _sel.Name = n; _sel.Group = group ?? (GroupComboBox.SelectedItem is MG mg ? mg : _sel.Group); _sel.VelScale = _v[0]; _sel.SpeedMmS = _v[1]; _sel.CDisMm = _v[2];
    if (!Ord.Equals(old, n)) ReMap(old, n); Rebuild(); RefreshAffectedPreview(); return Ok("Saved."); }
  public bool AssignSelectedNodeToCurrentProfile() {
    if (!Ed()) return false; var eng = _pn.EditorEngine; var nd = eng.GetSelectedNode();
    if (nd is null || !SkillFlowTreeModel.IsMotionKind(nd.Kind)) return Err("NO_MOTION_NODE_SELECTED"); if (!eng.IsMainProgramEditable) return Err("EDITOR_LOCKED");
    var (ok, c) = eng.EditSelectedNode(n => Apply(n, _sel!)); if (!ok) return Err(c); SyncPid(); _np[nd.NodeId] = _sel!.Name; return Notify("Assigned.");
  }
  public bool ApplySelectedProfileToAffectedNodes() {
    if (!Ed()) return false; var eng = _pn.EditorEngine; if (!eng.IsMainProgramEditable) return Err("EDITOR_LOCKED");
    RefreshAffectedPreview(); if (AffectedNodeIds.Count == 0) return Err("NO_AFFECTED_NODES"); string nm = (ProfileNameBox.Text ?? "").Trim(); if (!Valid(nm, _sel) || !ParamsOk() || !SaveProfile(nm)) return false;
    string? prev = eng.SelectedNodeId; int cnt = 0;
    try { foreach (var id in AffectedNodeIds) { eng.SelectedNodeId = id; var (ok, c) = eng.EditSelectedNode(n => Apply(n, _sel!)); if (!ok) { while (cnt-- > 0) eng.Undo(); return Err(c); } cnt++; } }
    finally { eng.SelectedNodeId = prev; } return Notify($"Applied ({cnt}).");
  }
  public void RefreshAffectedPreview() {
    SyncPid();
    var ms = Collect(_pn.TreeModel.RootNodes); foreach (var k in _np.Keys.ToList()) if (!ms.Any(n => Ord.Equals(n.NodeId, k))) _np.Remove(k);
    List<string> ids = [], disp = [];
    if (_sel is not null) foreach (var n in ms) if (_np.TryGetValue(n.NodeId, out var pn) && OrdI.Equals(pn, _sel.Name))
      { ids.Add(n.NodeId); disp.Add(F($"{n.NodeId} {n.Kind} {n.VelScale:0.##}/{n.SpeedMmS:0.#}/{n.CDisMm:0.#}")); }
    AffectedNodeIds = ids; AffectedNodeCount = ids.Count; _al.ItemsSource = disp; _ah.Text = $"Affected: {AffectedNodeCount}"; ApplyToAffectedButton.Content = $"Apply ({AffectedNodeCount})"; RefreshUi();
  }
  private static B Mb(string n, string l, double w, int s, Action a) => M4Ui.Bt(n, l, w, s, a); private void SyncPid() { var p = _pn.TreeModel.ProgramId ?? ""; if (p != _lp) { _lp = p; _np.Clear(); } }
  private int ReMap(string o, string? n) { int c = 0; foreach (var (k, v) in _np.ToList()) if (OrdI.Equals(v, o)) { if (n is null) _np.Remove(k); else _np[k] = n; c++; } return c; }
  private bool Ed(bool s = true) => (_ed && (!s || _sel is not null)) || Err("EDIT_LOCKED");
  private static int Idx(string k) => k == "vel_scale" ? 0 : k == "speed_mm_s" ? 1 : k == "c_dis_mm" ? 2 : -1;
  private bool Notify(string m) { if (_pn.BurstBar.CompileState == BurstCompileState.CompiledOk) _pn.BurstBar.MarkModifiedRecompileRequired();
    _pn.RefreshTreeDisplay(); _pn.RefreshStructureSidebar(); _onM(); Rebuild(); RefreshAffectedPreview(); return Ok(m); }
  private bool ParamsOk() => (Fin(_v[0] + _v[1] + _v[2]) && _v[0] is > 0 and <= 1 && _v[1] is > 0 and <= 1500 && _v[2] is >= 0 and <= 200) || Err("INVALID_PROFILE_PARAMS");
  private bool Valid(string n, MotionProfileItem? s) => Blank(n) ? Err("EMPTY_PROFILE_NAME") : _ps.Any(p => !ReferenceEquals(p, s) && OrdI.Equals(p.Name, n)) ? Err("DUPLICATE_PROFILE_NAME") : true;
  private string Next(string s) { int i = 1; while (_ps.Any(p => OrdI.Equals(p.Name, $"{s}_{i}"))) i++; return $"{s}_{i}"; }
  private void Rebuild() {
    _sy = true; _sh.Clear(); _sh.AddRange(_f is { } g ? _ps.Where(p => p.Group == g) : _ps);
    ProfileListBox.ItemsSource = _sh.Select(p => F($"[{p.Group.ToString()[0]}] {p.Name} ({p.VelScale:0.##}·{p.SpeedMmS:0.#}·C{p.CDisMm:0.#}) [{_np.Values.Count(v => OrdI.Equals(v, p.Name))}]")).ToList();
    ProfileListBox.SelectedIndex = _sel is null ? -1 : _sh.IndexOf(_sel); _sy = false;
  }
  private void RefreshUi() {
    bool h = _sel is not null; AddProfileButton.IsEnabled = _ed; ApplyToAffectedButton.IsEnabled = _ed && h && AffectedNodeCount > 0;
    En(_ed && h, DuplicateProfileButton, DeleteProfileButton, SaveProfileButton, AssignToSelectedNodeButton, ProfileNameBox, GroupComboBox);
    for (int i = 0; i < 3; i++) { _num[Ks[i].K].Content = F($"{Ks[i].T}: {_v[i]:0.###} {Ks[i].U} ✎"); _num[Ks[i].K].IsEnabled = _ed && h; }
    _wn.Text = _v[1] > 250 ? "⚠ >250 mm/s (P2/Shield)" : "";
  }
  private static void Apply(N n, MotionProfileItem p) { n.VelScale = p.VelScale; n.SpeedMmS = p.SpeedMmS; n.CDisMm = p.CDisMm; }
  private static List<N> Collect(List<N> ls) { List<N> r = []; void W(List<N> l) { foreach (var n in l) { if (SkillFlowTreeModel.IsMotionKind(n.Kind)) r.Add(n); W(n.Children); W(n.ElseChildren); } } W(ls); return r; }
}
