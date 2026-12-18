using System.Text.Json.Nodes; using RobotHmi.Cobot.Bridge; using RobotHmi.Protocol;
using Err = (string Code, string Detail); using FM = RobotHmi.Cobot.PolyScope.SkillFlowTreeModel; using K = RobotHmi.Cobot.PolyScope.SkillFlowNodeKind;
using M = RobotHmi.Protocol.CellOperatingMode; using N = RobotHmi.Cobot.PolyScope.SkillFlowTreeNode; using R = RobotHmi.Abstractions.HmiUserRole;
using Rep = RobotHmi.Cobot.PolyScope.SkillFlowValidationReport; using Res = (bool Ok, string Code); using Row = RobotHmi.Cobot.PolyScope.SkillFlowDisplayRow;
namespace RobotHmi.Cobot.PolyScope;
public sealed record SkillFlowDisplayRow(int LineNumber, int IndentLevel, string BranchTag, N Node, bool IsSuppressed, bool IsInsideSeam, string? ErrorCode, string? ErrorDetail);
public sealed record SkillFlowIsrSubroutine(string Name, string Description, List<N> Nodes);
public sealed record SkillFlowValidationReport(bool Valid, string FirstErrorCode, string FirstErrorDetail, IReadOnlyDictionary<string, Err> NodeErrors, IReadOnlyList<(string Target, string Code, string Detail)> Issues);
public sealed class SkillFlowEditorEngine {
  public const int MaxUndoDepth = 50; private const string Sc = "skill-flow-draft-sidecar/1.0";
  private static readonly StringComparer Ord = StringComparer.Ordinal, OrdI = StringComparer.OrdinalIgnoreCase;
  private static readonly HashSet<string> Wvs = new("NONE,TRIANGULAR,SINUSOIDAL,LINEAR,CIRCULAR,FIGURE8,CRESCENT".Split(','), OrdI);
  private sealed record Snap(string P, string M, List<N> R, HashSet<string> S, string? Sel);
  private sealed record Clip(N R, HashSet<string> S); private sealed record Hit(N N, string? P, bool E, List<N> Sib, int I, int D);
  private readonly FM _m; private readonly List<Snap> _u = [], _r = []; private readonly HashSet<string> _sup = new(Ord);
  private HashSet<string>? _rec; private Clip? _clip; private int _seq; private string _msg = ""; private string? _sel, _isr;
  public FM TreeModel => _m; public List<SkillFlowIsrSubroutine> IsrSubroutines { get; } = [new("isr_arc_fault", "BRAKE+RESUME (Arc-Loss)", [])];
  public string? SelectedNodeId { get => _sel; set => _sel = value; } public string? ActiveIsrName { get => _isr; set => _isr = value; }
  public string LastStatusMessage => _msg; public IReadOnlyCollection<string>? KnownRecipes => _rec;
  public M CurrentMode { get; private set; } = M.ManualT1; public R CurrentRole { get; private set; } = R.Expert;
  public bool IsRunning { get; private set; } public bool CanEdit { get; private set; } = true; public bool IsMainProgramEditable => CanEdit && _isr is null;
  public bool CanUndo => _u.Count > 0; public bool CanRedo => _r.Count > 0; public int UndoCount => _u.Count; public int RedoCount => _r.Count;
  public bool HasClipboard => _clip is not null; public bool HasUnsavedChanges { get; set; } public int SuppressedNodeCount => _sup.Count; public bool HasSuppressedNodes => _sup.Count > 0;
  public SkillFlowEditorEngine(FM? model = null) => _m = model ?? new();
  public bool IsSuppressed(string id) => _sup.Contains(id); public void SetKnownRecipeCatalog(IEnumerable<string>? ids) => _rec = ids is null ? null : new(ids, OrdI);
  public void UpdateEditAccessGates(M m, R r, bool run) { CurrentMode = m; CurrentRole = r; IsRunning = run; CanEdit = m == M.ManualT1 && r >= R.Expert && !run; }
  public List<N> GetDisplayedRootList() => _isr is null ? _m.RootNodes : (IsrSubroutines.FirstOrDefault(i => i.Name == _isr)?.Nodes ?? []);
  public N? GetSelectedNode() => _sel is { Length: > 0 } s ? Loc(GetDisplayedRootList(), s)?.N : null;
  public bool NeedsDeleteConfirmation(string? id) => id is { Length: > 0 } && _m.FindNode(id) is { } n && Box(n) && (n.Children.Count > 0 || n.ElseChildren.Count > 0);
  public bool CanInsertContainerAtSelection() => GetInsertionDepth(_sel) + 1 <= FM.MaxNestingDepth;
  public int GetInsertionDepth(string? id = null) => (id ?? _sel) is { Length: > 0 } t && Loc(_m.RootNodes, t) is { } h ? (Box(h.N) ? h.D + 1 : h.D) : 0;
  public bool CanMoveSelected(int d) => IsMainProgramEditable && _sel is { Length: > 0 } s && Loc(_m.RootNodes, s) is { } h && Math.Clamp(h.I + d, 0, h.Sib.Count - 1) != h.I;
  public Res InsertAfterSelected(N node, bool intoElse = false, bool pairWithArcEnd = false) {
    ArgumentNullException.ThrowIfNull(node);
    return Run(() => { HashSet<string> u = new(Ord);
      Walk(node, x => { if (!FM.IsValidNodeId(x.NodeId) || _m.FindNode(x.NodeId) is not null || !u.Add(x.NodeId)) x.NodeId = NId(Ws(x.NodeId) ? $"sf_{x.Kind}" : x.NodeId, u); });
      return Ins(node, intoElse, (p, i, e) => { if (pairWithArcEnd && node.Kind == K.ArcStart) _m.InsertNode(new() { NodeId = NId("sf_arc_end"), Kind = K.ArcEnd, Label = "Arc End" }, p, i + 1, e); }, "Ins"); }); }
  public Res MoveSelected(int d) => Run(() => _sel is not { Length: > 0 } s || Loc(_m.RootNodes, s) is not { } h ? Fail("NO_SELECTION")
    : Math.Clamp(h.I + d, 0, h.Sib.Count - 1) is var nx && nx == h.I ? (false, "AT_BOUNDARY") : MoveNodeTo(s, h.P, nx, h.E));
  public Res MoveNodeTo(string id, string? pid, int idx, bool intoElse = false) => Run(() => { var s = Cap(); return _m.MoveNode(id, pid, idx, intoElse) ? Done(s, id, $"Mv {id}") : Fail("MOVE_REJECTED", id); });
  public Res ToggleSuppressSelected() => RunSel(n => { var s = Cap(); bool sp = _sup.Add(n.NodeId); if (!sp) _sup.Remove(n.NodeId); return Done(s, n.NodeId, sp ? $"Sup {n.NodeId}" : $"En {n.NodeId}"); });
  public Res CopySelected() => RunSel(n => { HashSet<string> rs = new(Ord); Walk(n, x => { if (_sup.Contains(x.NodeId)) rs.Add(x.NodeId); }); _clip = new(CloneNode(n), rs); _msg = $"Cp {n.NodeId}"; return (true, "OK"); });
  public Res CutSelected() { var cp = CopySelected(); return cp.Ok ? DeleteSelected(true) : cp; }
  public Res PasteAfterSelected(bool intoElse = false) => Run(() => {
    if (_clip is null) return Fail("EMPTY_CLIPBOARD"); var cl = CloneNode(_clip.R); Dictionary<string, string> mp = new(Ord); HashSet<string> u = new(Ord);
    Walk(cl, x => { string o = x.NodeId; x.NodeId = mp[o] = NId(o + "_c", u); });
    return Ins(cl, intoElse, (_, _, _) => { foreach (var o in _clip.S) if (mp.TryGetValue(o, out var nw)) _sup.Add(nw); }, "Pst"); });
  public Res DeleteSelected(bool confirmedForContainer = false) => RunSel(n => {
    if (!confirmedForContainer && NeedsDeleteConfirmation(n.NodeId)) return Fail("CONFIRM_REQUIRED", n.NodeId);
    var s = Cap(); var h = Loc(_m.RootNodes, n.NodeId); string? nx = h is null ? null : h.I + 1 < h.Sib.Count ? h.Sib[h.I + 1].NodeId : h.I > 0 ? h.Sib[h.I - 1].NodeId : h.P;
    Walk(n, x => _sup.Remove(x.NodeId)); _m.RemoveNode(n.NodeId); return Done(s, nx, $"Del {n.NodeId}"); });
  public Res EditSelectedNode(Action<N> mut) { ArgumentNullException.ThrowIfNull(mut); return RunSel(n => { var s = Cap(); try { mut(n); } catch { Rest(s); throw; } return Done(s, n.NodeId, $"Ed {n.NodeId}"); }); }
  public Res UpdateProgramMetadata(string p, string m) => Run(() => {
    p = (p ?? "").Trim(); m = (m ?? "").Trim(); if (!Safe(p)) return Fail("INVALID_PROGRAM_ID"); if (!Safe(m)) return Fail("INVALID_MODULE_NAME");
    if (_m.ProgramId == p && _m.ModuleName == m) return (true, "OK"); var s = Cap(); _m.ProgramId = p; _m.ModuleName = m; return Done(s, _sel, $"Meta {p}/{m}"); });
  public bool Undo() => Swap(_u, _r, "Undo"); public bool Redo() => Swap(_r, _u, "Redo");
  public void ResetForLoadedTree() { _u.Clear(); _r.Clear(); _sup.Clear(); _isr = _sel = null; HasUnsavedChanges = false; _msg = ""; }
  public FM BuildActiveFilteredModel() { FM a = new() { ProgramId = _m.ProgramId, ModuleName = _m.ModuleName }; a.RootNodes.AddRange(Cl(_m.RootNodes, true)); return a; }
  internal FM BuildSysMgrModel() { var r = ValidateDetailed();
    if (r.Valid || (_m.RootNodes.Count == 0 && !HasSuppressedNodes && r.FirstErrorCode == "EMPTY_NODES")) return BuildActiveFilteredModel();
    FM b = new() { ProgramId = _m.ProgramId, ModuleName = _m.ModuleName }; b.RootNodes.Add(new() { NodeId = "", Kind = K.WaitSec, Label = r.FirstErrorCode }); return b; }
  public bool TryExportCompileSkillFlowJson(out string j, out string c, out string d) { j = ""; var r = ValidateDetailed(); if (!r.Valid) { c = r.FirstErrorCode; d = r.FirstErrorDetail; return false; }
    var a = BuildActiveFilteredModel(); (bool ok, c, d) = a.Validate(); if (!ok) return false; j = a.SerializeToSkillFlowJson(); return true; }
  internal bool TryPrepareCompile(out string json, out List<PreflightDiagnosticItem> diags, out string code, out string detail) {
    diags = [];
    if (TryExportCompileSkillFlowJson(out json, out code, out detail)) return true;
    foreach (var (t, ec, dt) in ValidateDetailed().Issues) diags.Add(new(SkillFlowPreflightRules.ClassifyStage(ec), ec, GetCompileLineNumber(t), dt, t));
    if (diags.Count == 0) diags.Add(new(SkillFlowPreflightRules.ClassifyStage(code), code, 0, detail));
    return false;
  }
  internal PreflightDiagnosticItem ResolveDiagnostic(string? errCode, string? detail) {
    SkillFlowPreflightRules.TryParseDiagnosticDetail(errCode, detail, out var it);
    return it with { NodeId = it.LineNo > 0 ? (FindNodeIdByLineNumber(it.LineNo) ?? "") : "" };
  }
  public string SerializeSuppressedSidecarJson(string sha) => new JsonObject { ["schema"] = Sc, ["program_id"] = _m.ProgramId, ["source_sha256"] = sha ?? "",
    ["suppressed_node_ids"] = new JsonArray(_sup.OrderBy(s => s, Ord).Select(s => (JsonNode?)s).ToArray()) }.ToJsonString();
  public bool TryRestoreSuppressedSidecarJson(string j, string p, string h) {
    static string? S(JsonObject o, string k) => o[k] is JsonValue v && v.TryGetValue(out string? s) ? s : null;
    if (Ws(j) || Ws(p) || Ws(h)) return false;
    try { if (JsonNode.Parse(j) is not JsonObject o || S(o, "schema") != Sc || S(o, "program_id") != p || !OrdI.Equals(S(o, "source_sha256"), h) || o["suppressed_node_ids"] is not JsonArray a) return false;
      HashSet<string> nx = new(Ord);
      foreach (var it in a) { if (it is not JsonValue jv || !jv.TryGetValue(out string? id) || id is null) return false; if (_m.FindNode(id) is not null) nx.Add(id); }
      _sup.Clear(); _sup.UnionWith(nx); return true; } catch { return false; } }
  public Rep ValidateDetailed() {
    Dictionary<string, Err> mp = new(Ord); List<(string, string, string)> iss = []; void Add(string k, string c, string d) { iss.Add((k, c, d)); mp.TryAdd(k, (c, d)); }
    string? arc = null; int act = 0; Val(_m.RootNodes, 0, new(Ord), ref arc, ref act, Add, false);
    if (act == 0) Add("_root", "EMPTY_NODES", "Empty"); if (arc is not null) Add(arc, "UNCLOSED_SEAM", arc);
    foreach (var i in IsrSubroutines) if (!ValIsr(i.Nodes, out var ec)) Add($"isr:{i.Name}", ec, i.Name);
    return iss.Count == 0 ? new(true, "OK", "", mp, iss) : new(false, iss[0].Item2, iss[0].Item3, mp, iss); }
  public List<Row> BuildDisplayRows(out Rep report) { report = ValidateDetailed(); List<Row> r = []; bool s = false; Flat(GetDisplayedRootList(), 0, "", report.NodeErrors, ref s, false, r); return r; }
  public int GetCompileLineNumber(string? id) { if (Ws(id)) return 0; int i = 0; return WalkAct(_m.RootNodes, ref i, id, 0, out _); }
  public string? FindNodeIdByLineNumber(int ln) { if (ln < 1) return null; int i = 0; return WalkAct(_m.RootNodes, ref i, null, ln, out var id) > 0 ? id : null; }
  public static N CloneNode(N n) => Cl1(n, null);
  private Res Ins(N n, bool ie, Action<string?, int, bool> af, string v) { var (p, i, e) = Tgt(ie); var s = Cap(); if (!_m.InsertNode(n, p, i, e)) return Fail("MAX_NESTING_DEPTH"); af(p, i, e); return Done(s, n.NodeId, $"{v} {n.NodeId}"); }
  private Res Run(Func<Res> f) => Guard(out var e) ? f() : (false, e);
  private Res RunSel(Func<N, Res> f) => Run(() => _sel is { Length: > 0 } s && _m.FindNode(s) is { } n ? f(n) : Fail("NO_SELECTION"));
  private Res Fail(string c, string? m = null) { _msg = m ?? c; return (false, c); }
  private Res Done(Snap b, string? sel, string m) { _u.Add(b); if (_u.Count > MaxUndoDepth) _u.RemoveAt(0); _r.Clear(); _sel = sel; HasUnsavedChanges = true; _msg = m; return (true, "OK"); }
  private Snap Cap() => new(_m.ProgramId, _m.ModuleName, Cl(_m.RootNodes, false), new(_sup, Ord), _sel);
  private void Rest(Snap t) { string? ex = _m.ActiveExecutingNodeId; _m.ProgramId = t.P; _m.ModuleName = t.M; _m.RootNodes.Clear(); _m.RootNodes.AddRange(Cl(t.R, false));
    _sup.Clear(); _sup.UnionWith(t.S); _sel = t.Sel; if (ex is { Length: > 0 }) _m.ApplyActiveSpan(new(0, 1, 1, SourceDialectKind.SkillFlowJson, 0, ex)); }
  private bool ValIsr(List<N> ns, out string c) { string? a = null, er = null; int k = 0; Val(ns, 0, new(Ord), ref a, ref k, (_, ec, _) => er ??= ec, true);
    c = a is not null || er == "UNCLOSED_SEAM" ? "UNCLOSED_ISR_SEAM" : (er ?? "OK"); return c == "OK"; }
  private bool Guard(out string c) {
    c = _isr is not null ? "ISR_READ_ONLY" : IsRunning ? "BUSY" : CurrentMode != M.ManualT1 ? "MODE_FORBIDDEN" : CurrentRole < R.Expert ? "INSUFFICIENT_ROLE" : "OK";
    if (c == "OK") return true; _msg = c; return false; }
  private bool Swap(List<Snap> s, List<Snap> d, string l) {
    if (!Guard(out _) || s.Count == 0) return false; d.Add(Cap()); if (d.Count > MaxUndoDepth) d.RemoveAt(0);
    var t = s[^1]; s.RemoveAt(s.Count - 1); Rest(t); _msg = $"{l} ({s.Count})"; return true; }
  private (string? P, int I, bool E) Tgt(bool ie) => _sel is not { Length: > 0 } s || Loc(_m.RootNodes, s) is not { } h ? (null, _m.RootNodes.Count, false)
    : Box(h.N) ? (h.N.NodeId, ie && h.N.Kind == K.IfCondition ? h.N.ElseChildren.Count : h.N.Children.Count, ie && h.N.Kind == K.IfCondition) : (h.P, h.I + 1, h.E);
  private bool HasAct(List<N> l, bool ig) => ig ? l.Count > 0 : l.Any(x => !_sup.Contains(x.NodeId));
  private void Val(List<N> l, int d, HashSet<string> s, ref string? a, ref int k, Action<string, string, string> e, bool ig) {
    if (d > FM.MaxNestingDepth) { e("_d", "MAX_NESTING_DEPTH", "D>32"); return; } static bool Pin(int p) => p is < 1 or > 4096;
    foreach (var n in l) {
      string id = n.NodeId; if (!ig && _sup.Contains(id)) continue; k++; void B(bool f, string c, string m) { if (f) e(id, c, m); }
      B(!FM.IsValidNodeId(id), "BAD_NODE_ID", "ID"); B(!s.Add(id), "DUPLICATE_NODE_ID", "Dup");
      switch (n.Kind) {
        case var mk when FM.IsMotionKind(mk):
          B(!Fin(n.SpeedMmS, true) || !Fin(n.CDisMm, false) || !Fin(n.VelScale, true), "BAD_MOTION_PARAM", "Mot");
          B(!HasTgt(n), "MISSING_TARGET", "Tgt");
          if (mk == K.MoveCirc) B(!Arr(n.AuxXyzRpyMmRad, 6), "BAD_CIRC_AUX", "Aux");
          break;
        case K.ArcStart: if (a is not null) e(id, "ARC_STATE_ERR", "Nest"); else a = id; B(_rec is not null && !_rec.Contains(n.RecipeId), "MISSING_RECIPE", n.RecipeId); break;
        case K.ArcEnd: if (a is null) e(id, "ARC_STATE_ERR", "Unm"); else a = null; break;
        case K.ArcSwitch: B(Ws(n.RecipeId), "BAD_ARCSWITCH", "Rec"); B(_rec is not null && !Ws(n.RecipeId) && !_rec.Contains(n.RecipeId), "MISSING_RECIPE", n.RecipeId); break;
        case K.WeaveSet: B(!Wvs.Contains(n.WeavePattern) || !Fin(n.WeaveAmplitudeMm, false) || !Fin(n.WeaveWavelengthMm, true), "BAD_WEAVE", "Wv"); break;
        case K.WaitSec: B(!Fin(n.WaitSec, false), "BAD_WAIT_SEC", "Wt"); break;
        case K.WaitInput or K.GripperAction: B(Pin(n.IoPin), "BAD_IO_PIN", "Pin"); B(!Fin(n.TimeoutSec, true), "BAD_TIMEOUT", "To"); break;
        case K.LocatePart6D: B(n.PerceptionOp is not ("LOCATE_6D" or "ANALYZE_GROOVE" or "INSPECT_BEAD"), "BAD_PERC_OP", "Op"); B(!Safe(n.TargetId) || !Safe(n.FrameId), "BAD_PERC_TARGET", "Tgt"); break;
        case K.WhileBounded:
          B(n.MaxLoopIterations is 0 or > FM.MaxBoundedLoopIter || Pin(n.ConditionInPin), "UNBOUNDED_WHILE", "Wh");
          string? wa = a; Val(n.Children, d + 1, s, ref wa, ref k, e, ig); if ((wa is not null) != (a is not null)) e(wa ?? id, "UNCLOSED_SEAM", "Wh"); break;
        case K.IfCondition:
          B(Pin(n.ConditionInPin), "BAD_IF", "Pin"); string? ta = a, ea = a; Val(n.Children, d + 1, s, ref ta, ref k, e, ig);
          if (HasAct(n.ElseChildren, ig)) {
            Val(n.ElseChildren, d + 1, s, ref ea, ref k, e, ig);
            if ((ta is not null) != (ea is not null)) { e(ta ?? ea ?? id, "UNCLOSED_SEAM", "Br"); a = null; } else a = ta;
          } else if ((ta is not null) != (a is not null)) e(ta ?? id, "UNCLOSED_SEAM", "Br"); break; } } }
  private void Flat(List<N> l, int ind, string br, IReadOnlyDictionary<string, Err> er, ref bool sm, bool anc, List<Row> ds) {
    foreach (var n in l) {
      bool sp = anc || (_isr is null && _sup.Contains(n.NodeId)), ins = !sp && (sm || n.Kind is K.ArcStart or K.ArcEnd);
      if (!sp && n.Kind == K.ArcStart) sm = true; if (!sp && n.Kind == K.ArcEnd) sm = false; Err e = default; if (_isr is null) er.TryGetValue(n.NodeId, out e);
      ds.Add(new(ds.Count + 1, ind, br, n, sp, ins, e.Code, e.Detail));
      if (n.Kind == K.IfCondition) {
        bool ts = !sp && sm, es = !sp && sm; Flat(n.Children, ind + 1, "THEN", er, ref ts, sp, ds); Flat(n.ElseChildren, ind + 1, "ELSE", er, ref es, sp, ds);
        if (!sp) sm = HasAct(n.ElseChildren, _isr is not null) ? ts || es : ts; }
      else if (n.Kind == K.WhileBounded) { bool ws = !sp && sm; Flat(n.Children, ind + 1, "DO", er, ref ws, sp, ds); if (!sp) sm = ws; } } }
  private List<N> Cl(List<N> src, bool sk) => [.. src.Where(n => !sk || !_sup.Contains(n.NodeId)).Select(n => Cl1(n, sk ? _sup : null))];
  private string NId(string pre, HashSet<string>? r = null) {
    string cl = new([.. pre.Where(c => c is >= '!' and <= '~').Take(24)]); if (cl.Length == 0) cl = "sf_n";
    while (true) { string c = $"{cl}_{++_seq}"; if (FM.IsValidNodeId(c) && _m.FindNode(c) is null && (r is null || r.Add(c))) return c; } }
  private static bool Box(N n) => n.Kind is K.IfCondition or K.WhileBounded; private static bool Ws(string? s) => string.IsNullOrWhiteSpace(s); private static bool Safe(string? s) => CobotAxisProjection.IsSafeId(s);
  private static void Walk(N n, Action<N> fn) { fn(n); foreach (var c in n.Children) Walk(c, fn); foreach (var e in n.ElseChildren) Walk(e, fn); }
  private static bool Fin(double v, bool p) => double.IsFinite(v) && (p ? v > 0 : v >= 0) && v <= FM.MaxCoordAbs;
  private static bool Arr(double[]? a, int l1, int l2 = -1) => a is not null && (a.Length == l1 || (l2 > 0 && a.Length == l2)) && a.All(v => double.IsFinite(v) && Math.Abs(v) <= FM.MaxCoordAbs);
  private static bool HasTgt(N n) => n.TargetQRad is not null ? Arr(n.TargetQRad, 6, 11) : n.TargetQDeg is not null ? Arr(n.TargetQDeg, 6) : Arr(n.TargetXyzRpyMmRad, 6);
  private static N Cl1(N n, HashSet<string>? sk) {
    N c = new() { NodeId = n.NodeId, Kind = n.Kind, Label = n.Label, SpeedMmS = n.SpeedMmS, VelScale = n.VelScale, CDisMm = n.CDisMm, RecipeId = n.RecipeId, WeavePattern = n.WeavePattern, WeaveAmplitudeMm = n.WeaveAmplitudeMm,
      WeaveWavelengthMm = n.WeaveWavelengthMm, IoPin = n.IoPin, IoValue = n.IoValue, WaitSec = n.WaitSec, TimeoutSec = n.TimeoutSec, PerceptionOp = n.PerceptionOp, TargetId = n.TargetId, FrameId = n.FrameId,
      MaxLoopIterations = n.MaxLoopIterations, ConditionInPin = n.ConditionInPin, ConditionExpectedVal = n.ConditionExpectedVal,
      TargetQRad = n.TargetQRad?.ToArray(), TargetQDeg = n.TargetQDeg?.ToArray(), TargetXyzRpyMmRad = n.TargetXyzRpyMmRad?.ToArray(),
      AuxXyzRpyMmRad = n.AuxXyzRpyMmRad?.ToArray(), UseRtcp = n.UseRtcp, ExAxIgnoreMask = n.ExAxIgnoreMask };
    void A(List<N> s, List<N> d) { foreach (var x in s) if (sk is null || !sk.Contains(x.NodeId)) d.Add(Cl1(x, sk)); } A(n.Children, c.Children); A(n.ElseChildren, c.ElseChildren); return c; }
  private int WalkAct(List<N> l, ref int i, string? ti, int tl, out string? fid) {
    fid = null;
    foreach (var n in l) {
      if (_sup.Contains(n.NodeId)) continue;
      int c = ++i; if (ti is not null && Ord.Equals(n.NodeId, ti)) return c; if (tl > 0 && c == tl) { fid = n.NodeId; return c; }
      if (n.Kind is K.IfCondition or K.WhileBounded) {
        int r = WalkAct(n.Children, ref i, ti, tl, out fid); if (r > 0) return r;
        if (n.Kind == K.IfCondition) { int er = WalkAct(n.ElseChildren, ref i, ti, tl, out fid); if (er > 0) return er; }
      }
    }
    return 0;
  }
  private static Hit? Loc(List<N> l, string id, string? p = null, bool e = false, int d = 0) {
    for (int i = 0; i < l.Count; i++) { var n = l[i]; if (n.NodeId == id) return new(n, p, e, l, i, d);
      if ((Loc(n.Children, id, n.NodeId, false, d + 1) ?? Loc(n.ElseChildren, id, n.NodeId, true, d + 1)) is { } r) return r; } return null; }
}
