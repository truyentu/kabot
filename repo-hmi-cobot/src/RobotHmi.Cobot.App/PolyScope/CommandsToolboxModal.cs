using System.Globalization;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.Shell; using RobotHmi.Cobot.TechPacks; using RobotHmi.Protocol;
using HA = Avalonia.Layout.HorizontalAlignment; using HU = RobotHmi.Protocol.HmiUnits; using K = RobotHmi.Cobot.PolyScope.SkillFlowNodeKind;
using N = RobotHmi.Cobot.PolyScope.SkillFlowTreeNode; using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;
namespace RobotHmi.Cobot.PolyScope;
public sealed record ToolboxCommandEntry(string Key, string Title, string Category, string? RequiredPackId, K Kind, IBrush Accent, Func<string, N> Factory);
public sealed record ToolboxSelectionResult(ToolboxCommandEntry Entry, bool PairWithArcEnd);
public sealed class CommandsToolboxModal : Window {
  private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
  public static readonly string[] Categories = ["All", "Move", "Logic & I/O", "Welding", "Machine Tending", "Vision 6D"];
  private static readonly IBrush[] Acc = [T.Brush(0x16, 0xA3, 0x4A), T.Brush(0x02, 0x84, 0xC7), T.Brush(0x47, 0x55, 0x69), T.Brush(0x25, 0x63, 0xEB), T.Brush(0xEA, 0x58, 0x0C), T.Brush(0x7C, 0x3A, 0xED), T.Brush(0x08, 0x91, 0xB2)];
  private static readonly string[] Pks = ["", "pack.cobot.welding", "pack.cobot.machine_tending", "pack.cobot.vision6d"];
  private readonly Dictionary<string, Button> _cats = new(StringComparer.Ordinal), _cmds = new(StringComparer.Ordinal);
  private readonly List<ToolboxCommandEntry> _av = []; private readonly WrapPanel _gr = new() { Orientation = Orientation.Horizontal }; private readonly bool _alw;
  public IReadOnlyDictionary<string, Button> CategoryButtons => _cats; public IReadOnlyDictionary<string, Button> CommandButtons => _cmds;
  public IReadOnlyList<ToolboxCommandEntry> AvailableEntries => _av; public string ActiveCategory { get; private set; } = "All";
  public CheckBox PairArcEndCheckBox { get; } public Button CloseButton { get; } public ToolboxSelectionResult? SelectedResult { get; private set; }
  internal static CommandsToolboxModal CreateFor(CobotShellHost? h, CobotDaemonClient? dc, DynamicCobotTechPackLoader? ld, List<PolyScopePaletteBlock> blks, bool box) {
    bool v11 = dc is not { IsConnected: true } || (IpcCodec.TryParseSchemaV1Minor(dc.NegotiatedSchemaVersion, out int sm) && sm >= 1);
    string[] pids = h is not null ? [.. h.LoadedTechPacks.Where(p => v11 || !p.RequiredIpcCapabilities.Contains(IpcCodec.SchemaV11, StringComparer.OrdinalIgnoreCase)).Select(p => p.PackId)] : [.. blks.Select(b => b.PackId).Distinct()];
    return new(pids, box, ld is not null ? ld.AllPaletteBlocks.Concat(blks) : blks); }
  internal static SystemManagerModal CreateSysMgr(PolyScopeWorkspacePanel p, OmniCoreMainWindow w, CobotDaemonClient? c, Func<bool> cl, Func<string, bool> pk) {
    var m = new SystemManagerModal(c, w.ShellHost, w.TechPackLoader, p.EditorEngine.BuildSysMgrModel);
    if (p.EditorEngine.HasSuppressedNodes) m.Title += $" ({p.EditorEngine.SuppressedNodeCount} suppressed omitted)";
    m.ProgramOpened += (_, r) => { if (!cl()) { p.ReplaceTreeContents(r.Model); w.SelectMainTab(PolyScopeMainTab.Program); w.ApplySafetyBanner(c?.LastSafetyBanner ?? w.ShellHost.LastSafetyBanner); } };
    m.TechPackRouteRequested += (_, rid) => { if (!cl() && pk(rid)) m.Close(); }; return m; }
  public CommandsToolboxModal(IReadOnlyCollection<string>? loadedPackIds = null, bool allowNestingContainers = true, IEnumerable<PolyScopePaletteBlock>? dynamicBlocks = null) {
    _alw = allowNestingContainers; BuildCat(new(loadedPackIds ?? [], StringComparer.Ordinal), dynamicBlocks);
    Title = "Commands Toolbox (skill-flow/1.0)"; Width = 820; Height = 560; MinWidth = 740; MinHeight = 480; Background = T.CanvasBg; WindowStartupLocation = WindowStartupLocation.CenterOwner;
    CloseButton = U.Btn("TbClose", "✕", 48, 48, CancelAndClose); AutomationProperties.SetName(CloseButton, "Close");
    PairArcEndCheckBox = new CheckBox { Name = "TbPairChk", Content = T.MakeText("Auto-pair ArcEnd on ArcStart (prevent UNCLOSED_SEAM)", 12, T.TextPrimary), IsChecked = true, MinHeight = 44 };
    var hdr = new Border { Background = T.SurfaceBg, BorderBrush = T.BorderLine, BorderThickness = new(0, 0, 0, 1), Padding = new(12, 8), Child = U.DockEnd(CloseButton, U.H($"Toolbox ({_av.Count} · 0 Stubs)", 16), Dock.Right) };
    var cs = new StackPanel { Spacing = 6, Margin = new(8) };
    foreach (string c in Categories) {
      var b = U.Btn("TbCat_" + c.Replace(" ", "_").Replace("&", "A"), c, 156, 48, () => SelectCategory(c), T.SurfaceBg, T.TextPrimary);
      b.HorizontalContentAlignment = HA.Left; b.Padding = new(12, 4); _cats[c] = b; cs.Children.Add(b); }
    string hm = _alw
        ? "0 stubs · Force/Switch/Script deferred (GAP-03/08/09)."
        : "MAX_NESTING_DEPTH: Depth 32 — containers disabled.";
    var top = U.Col(6, PairArcEndCheckBox, T.MakeText(hm, 11, _alw ? T.TextMuted : T.AmberText, _alw ? FontWeight.Normal : FontWeight.SemiBold, true)); top.Margin = new(12, 10, 12, 4);
    var left = new Border { Width = 176, Background = T.SurfaceBg, BorderBrush = T.BorderLine, BorderThickness = new(0, 0, 1, 0), Child = cs };
    Content = U.DockEnd(hdr, U.Split("Auto,*", left, U.DockEnd(top, new ScrollViewer { Margin = new(12, 4, 12, 12), Content = _gr }, Dock.Top)), Dock.Top);
    AddHandler(KeyDownEvent, (_, e) => { if (e.Key == Key.Escape) { e.Handled = true; CancelAndClose(); } }, RoutingStrategies.Tunnel); SelectCategory("All"); }
  public void SelectCategory(string cat) {
    ActiveCategory = Categories.Contains(cat) ? cat : "All";
    foreach (var (c, b) in _cats) { bool a = c == ActiveCategory; b.Background = a ? T.AccentBlueTint : T.SurfaceBg; b.BorderBrush = a ? T.AccentBlue : T.BorderLine; b.Foreground = a ? T.AccentBlue : T.TextPrimary; }
    _gr.Children.Clear(); _cmds.Clear();
    foreach (var e in _av) {
      if (ActiveCategory != "All" && e.Category != ActiveCategory) continue; bool ok = _alw || e.Kind is not (K.IfCondition or K.WhileBounded);
      var bd = U.Col(2, new Border { Height = 4, Background = e.Accent, CornerRadius = new(3, 3, 0, 0), Margin = new(0, 0, 0, 4) }, U.H(e.Title, 13), T.MakeText(e.Category, 10, T.TextMuted));
      var t = T.CreateTouchButton("TbCmd_" + e.Key, bd, 112, 88, T.SurfaceBg, T.TextPrimary); t.Width = 136; t.Height = 88; t.Margin = new(0, 0, 10, 10); t.Padding = new(8, 6);
      t.HorizontalContentAlignment = HA.Stretch; t.VerticalContentAlignment = VerticalAlignment.Top; t.IsEnabled = ok; t.Opacity = ok ? 1.0 : 0.45;
      AutomationProperties.SetName(t, e.Title); t.Click += (_, _) => Commit(e); _cmds[e.Key] = t; _gr.Children.Add(t); } }
  public bool SelectCommandByKey(string key) => _av.FirstOrDefault(x => x.Key == key) is { } e && (_alw || e.Kind is not (K.IfCondition or K.WhileBounded)) && Commit(e);
  public void CancelAndClose() { SelectedResult = null; Close(null); }
  private bool Commit(ToolboxCommandEntry e) { SelectedResult = new(e, e.Kind == K.ArcStart && PairArcEndCheckBox.IsChecked == true); Close(SelectedResult); return true; }
  private void BuildCat(HashSet<string> packs, IEnumerable<PolyScopePaletteBlock>? dyn) {
    (string k, string t, int ci, int pi, K kind)[] defs = [
      ("MoveJ", "MoveJ", 1, 0, K.MoveJ), ("MoveL", "MoveL", 1, 0, K.MoveL), ("MoveJRel", "MoveJRel", 1, 0, K.MoveJRel), ("MoveLRel", "MoveLRel", 1, 0, K.MoveLRel),
      ("MoveCirc", "MoveC (Circ)", 1, 0, K.MoveCirc), ("MoveSlin", "SLIN", 1, 0, K.MoveSlin), ("MovePtpSpline", "PTP Spline", 1, 0, K.MovePtpSpline),
      ("WaitSec", "Wait Time", 2, 0, K.WaitSec), ("WaitInput", "Wait DI", 2, 0, K.WaitInput), ("SetOut", "Set DO", 2, 0, K.GripperAction), ("IfCondition", "If / Else", 2, 0, K.IfCondition),
      ("WhileBounded", "Bounded Loop", 2, 0, K.WhileBounded), ("ArcStart", "Arc Start", 3, 1, K.ArcStart), ("ArcSwitch", "Arc Switch", 3, 1, K.ArcSwitch), ("ArcEnd", "Arc End", 3, 1, K.ArcEnd),
      ("WeaveSet", "Weave Set", 3, 1, K.WeaveSet), ("GripperAction", "Gripper Action", 4, 2, K.GripperAction), ("WaitFixtureDI", "Wait Fixture DI", 4, 2, K.WaitInput), ("LocatePart6D", "Locate Part 6D", 5, 3, K.LocatePart6D)];
    foreach (var (k, t, ci, pi, kind) in defs) if (pi == 0 || packs.Contains(Pks[pi]))
      _av.Add(new(k, t, Categories[ci], pi == 0 ? null : Pks[pi], kind, KindAccent(kind), k == "WaitFixtureDI" ? MakeFix : id => CreateDefaultNode(kind, id, t)));
    if (dyn is null) return; int di = 0;
    foreach (var b in dyn) { string tt = b.DisplayLabel.TrimStart('+', ' ');
      if (packs.Contains(b.PackId) && !_av.Any(x => x.RequiredPackId == b.PackId && (x.Title.Equals(tt, StringComparison.OrdinalIgnoreCase) || (Pks.Contains(b.PackId) && x.Kind == b.Kind))))
        _av.Add(new($"Dyn_{b.PackId}_{++di}", tt, Categories[CatIdx(b.Kind)], b.PackId, b.Kind, KindAccent(b.Kind), b.CreateNode)); } }
  private static readonly byte[] KCol = [0, 1, 0, 1, 4, 4, 4, 4, 6, 2, 2, 5, 3, 3, 1, 1, 0];
  private static int CatIdx(K k) =>
      SkillFlowTreeModel.IsMotionKind(k) ? 1
      : k is K.ArcStart or K.ArcSwitch or K.ArcEnd or K.WeaveSet ? 3
      : k == K.GripperAction ? 4
      : k == K.LocatePart6D ? 5 : 2;
  internal static IBrush KindAccent(K k) => Acc[(uint)k < KCol.Length ? KCol[(int)k] : 2];
  private static N MakeFix(string id) => new() { NodeId = id, Kind = K.WaitInput, Label = "Wait Fixture DI", IoPin = 3, IoValue = true, TimeoutSec = 5.0 };
  private static readonly (string K, string S)[] EditIcons = [
    ("Up", "M12,4L5,12H9V20H15V12H19Z"), ("Down", "M12,20L19,12H15V4H9V12H5Z"),
    ("Undo", "M12,5A7,7 0 1,1 5,13H7A5,5 0 1,0 12,7V10L7,6L12,2Z"), ("Redo", "M12,5A7,7 0 1,0 19,13H17A5,5 0 1,1 12,7V10L17,6L12,2Z"),
    ("Suppress", "M12,2A10,10 0 1,0 22,12A10,10 0 0,0 12,2M4,12A8,8 0 0,1 17,6L6,17A8,8 0 0,1 4,12M12,20A8,8 0 0,1 7,18L18,7A8,8 0 0,1 12,20Z"),
    ("Copy", "M4,2H15V4H6V16H4ZM8,6H20V22H8ZM10,8V20H18V8Z"), ("Paste", "M5,4H9V2H15V4H19V21H5ZM7,6V19H17V6Z"),
    ("Cut", "M6,5A3,3 0 1,0 9,8A3,3 0 0,0 6,5M6,15A3,3 0 1,0 9,18A3,3 0 0,0 6,15M19,5L12,12L19,19H16L10,13L8,11L16,5Z"),
    ("Delete", "M6,7H18V20H6ZM9,3H15V5H19V6H5V5H9Z")];
  internal static StackPanel BuildEditStrip(Action[] acts, Dictionary<string, Button> map) {
    var sp = new StackPanel { Spacing = 4, Margin = new(4, 8) };
    for (int i = 0; i < acts.Length; i++) {
      var (k, svg) = EditIcons[i]; bool d = i == 8; var fg = d ? T.FaultRed : T.TextPrimary; int idx = i;
      var b = T.CreateTouchButton("Edit_" + k, T.CreateIcon(svg, fg, 18), 48, 48, d ? T.ErrorTint : T.SurfaceBg, fg);
      b.Width = b.Height = 48; if (d) b.Margin = new(0, 22, 0, 0);
      ToolTip.SetTip(b, k); AutomationProperties.SetName(b, k); b.Click += (_, _) => acts[idx]();
      map[k] = b; sp.Children.Add(b);
    }
    return sp;
  }
  internal static WrapPanel BuildPreflightBadges(Dictionary<string, Border> map) {
    string[] lb = "P1 IK/Weave,P2 Vel/T1,P3 $OUT,P4 Coll,P5 Zones,P6 Shield".Split(',');
    var rw = new WrapPanel();
    for (int i = 0; i < 6; i++) {
      var p = T.CreatePill(lb[i], T.SubtleBg, T.TextMuted, out var tb);
      p.Margin = new(0, 0, 4, 2); p.Padding = new(6, 2); tb.FontSize = 10;
      map[SkillFlowPreflightRules.StageOrder[i]] = p; rw.Children.Add(p);
    }
    return rw;
  }
  internal static Button BuildDiagnosticButton(int idx, PreflightDiagnosticItem it, Action<PreflightDiagnosticItem> onClick) {
    string lc = it.LineNo > 0 ? $"L{it.LineNo}" : (it.NodeId.Length > 0 ? it.NodeId : "—");
    string tx = it.Message.Length == 0 ? $"[{it.Stage}] {it.Code} ({lc})" : $"[{it.Stage}] {it.Code} ({lc}): {it.Message}";
    var b = T.CreateTouchButton($"D_{idx}", T.MakeText(tx, 11, T.FaultRed, FontWeight.SemiBold, true), 120, 44, T.ErrorTint, T.FaultRed);
    b.HorizontalAlignment = HA.Stretch; b.HorizontalContentAlignment = HA.Left; b.Padding = new(8, 4);
    b.Click += (_, _) => onClick(it); return b;
  }
  internal static Border BuildPillRow(SkillFlowDisplayRow r, bool sel, ushort mask, int actJ = 6) {
    var n = r.Node; bool inv = !string.IsNullOrEmpty(r.ErrorCode), ex = n.IsExecutingHighlighted;
    var st = new Border { Width = 4, Background = inv ? T.WarningAmber : r.IsInsideSeam ? Acc[4] : Brushes.Transparent, CornerRadius = new(4, 0, 0, 4) };
    string tag = n.Kind switch { K.MoveCirc => "MC", K.MoveSlin => "SL", K.MovePtpSpline => "PS", _ => n.Kind.ToString()[..2] };
    var ic = T.MakeText(tag, 11, Brushes.White, FontWeight.Bold); ic.HorizontalAlignment = HA.Center;
    var tl = T.MakeText(string.IsNullOrWhiteSpace(n.Label) ? n.Kind.ToString() : n.Label, 13, T.TextPrimary, FontWeight.Bold); if (r.IsSuppressed) tl.TextDecorations = TextDecorations.Strikethrough;
    var tr = U.Row(6, tl, T.MakeText(n.NodeId, 11, T.TextMuted));
    void P(string tx, IBrush bg, IBrush fg) => tr.Children.Add(T.CreatePill(tx, bg, fg, out _));
    if (!string.IsNullOrEmpty(r.BranchTag)) P(r.BranchTag, T.SubtleBg, T.TextMuted); if (ex) P("▶ ACTIVE", T.Brush(0xDC, 0xFC, 0xE7), T.SafeGreen); if (r.IsSuppressed) P("[SUPPRESSED]", T.AmberTint, T.AmberText);
    var sub = T.MakeText(inv ? $"⚠ {r.ErrorCode}: {r.ErrorDetail}" : FormatNodeSummary(n, mask, actJ), 11, inv ? T.AmberText : T.TextMuted, inv ? FontWeight.Bold : FontWeight.Normal, true);
    var box = new Border { Width = 28, Height = 28, Background = KindAccent(n.Kind), CornerRadius = new(6), Child = ic };
    var bd = U.Row(8, T.MakeText($"{r.LineNumber}", 11, T.TextMuted, FontWeight.SemiBold), box, U.Col(2, tr, sub)); bd.Margin = new(8, 6);
    var b = new Border { MinHeight = 52, Margin = new(r.IndentLevel * 24, 2, 2, 2), CornerRadius = new(8), Opacity = r.IsSuppressed ? 0.5 : 1.0, Child = U.DockEnd(st, bd, Dock.Left) };
    ApplyPillSelection(b, r, sel); return b; }
  internal static void ApplyPillSelection(Border b, SkillFlowDisplayRow r, bool sel) { bool ex = r.Node.IsExecutingHighlighted;
    b.Background = sel ? T.AccentBlueTint : T.SurfaceBg; b.BorderBrush = ex ? T.SafeGreen : sel ? T.AccentBlue : T.BorderLine; b.BorderThickness = new(ex || sel ? 2 : 1); }
  public static N CreateDefaultNode(K k, string id, string? lbl = null) {
    var n = new N { NodeId = id, Kind = k, Label = lbl ?? k.ToString() };
    switch (k) {
      case K.MoveJ: n.TargetQDeg = [0, -45, 75, -110, -90, 0]; n.SpeedMmS = 120; break; case K.MoveL: n.TargetXyzRpyMmRad = [450, 0, 320, 0, 0, 0]; n.CDisMm = 2.0; break;
      case K.MoveJRel: n.TargetQDeg = [0, 5, 0, 0, 0, 0]; n.SpeedMmS = 80; n.VelScale = 0.2; break; case K.MoveLRel: n.TargetXyzRpyMmRad = [0, 0, 25, 0, 0, 0]; n.SpeedMmS = 60; n.VelScale = 0.2; break;
      case K.MoveCirc: n.TargetXyzRpyMmRad = [500, 50, 320, 0, 0, 0]; n.AuxXyzRpyMmRad = [475, 25, 340, 0, 0, 0]; n.SpeedMmS = 80; break;
      case K.MoveSlin: n.TargetXyzRpyMmRad = [460, 20, 320, 0, 0, 0]; n.SpeedMmS = 90; n.CDisMm = 2.0; break;
      case K.MovePtpSpline: n.TargetQDeg = [0, -40, 70, -105, -90, 0]; n.SpeedMmS = 110; n.VelScale = 0.25; break;
      case K.ArcSwitch: n.RecipeId = "mig_fill_pass"; break; case K.WeaveSet: n.WeavePattern = "TRIANGULAR"; n.WeaveAmplitudeMm = 1.5; break;
      case K.WaitSec: n.WaitSec = 0.5; break; case K.GripperAction: n.IoPin = 2; break; case K.WhileBounded: n.MaxLoopIterations = 10; break; }
    return n; }
  public static string FormatNodeSummary(N n, ushort m = 0, int j = 6) => n.Kind switch {
    K.MoveCirc => string.Create(Inv, $"{FmtTgt(n, m, j)} | {FmtAux(n)} | {n.SpeedMmS:F1} mm/s | {FmtBl(n.CDisMm)}"),
    var mk when SkillFlowTreeModel.IsMotionKind(mk) => string.Create(Inv, $"{FmtTgt(n, m, j)} | {n.SpeedMmS:F1} mm/s | {FmtBl(n.CDisMm)}"),
    K.ArcStart or K.ArcSwitch => $"Recipe: {n.RecipeId}", K.ArcEnd => "Close seam", K.WeaveSet => string.Create(Inv, $"{n.WeavePattern} | A:{n.WeaveAmplitudeMm:F1} WL:{n.WeaveWavelengthMm:F1}mm"),
    K.WaitSec => string.Create(Inv, $"{n.WaitSec:F2} s"), K.WaitInput => string.Create(Inv, $"DI#{n.IoPin}=={(n.IoValue ? "HI" : "LO")} | {n.TimeoutSec:F1}s"),
    K.GripperAction => $"DO#{n.IoPin}={(n.IoValue ? "HI" : "LO")}", K.LocatePart6D => $"{n.PerceptionOp} | {n.TargetId}@{n.FrameId}",
    K.IfCondition => $"IF DI#{n.ConditionInPin}=={(n.ConditionExpectedVal ? "HI" : "LO")} ({n.Children.Count}/{n.ElseChildren.Count})",
    K.WhileBounded => $"WHILE DI#{n.ConditionInPin}=={(n.ConditionExpectedVal ? "HI" : "LO")} | Max:{n.MaxLoopIterations} iters", _ => n.Kind.ToString() };
  private static string FmtBl(double c) => c > 0 ? string.Create(Inv, $"Blend {c:F1} mm") : "Stop";
  private static string FmtAux(N n) => n.AuxXyzRpyMmRad is { Length: 6 } a
      ? string.Create(Inv, $"Aux({a[0]:F1},{a[1]:F1},{a[2]:F1})") : "Aux:—";
  private static string FmtTgt(N n, ushort m, int j) {
    if (n.TargetQRad is { Length: >= 3 } r) return j < 3 ? "Q[— (stale DOF)]"
      : $"Q[{string.Join(",", r.Take(Math.Min(j, r.Length)).Select((v, i) => ((m >> i) & 1) != 0 ? string.Create(Inv, $"{HU.MetersToMm(v):F0}mm") : string.Create(Inv, $"{HU.RadToDeg(v):F1}°")))}]";
    if (n.TargetQDeg is { Length: >= 3 } d) return $"J[{string.Join(",", d.Take(Math.Clamp(j > 0 ? j : d.Length, 3, d.Length)).Select(v => v.ToString("F1", Inv)))}]°";
    if (n.TargetXyzRpyMmRad is { Length: 6 } c) return string.Create(Inv, $"XYZ({c[0]:F1},{c[1]:F1},{c[2]:F1}) RPY({HU.RadToDeg(c[3]):F1},{HU.RadToDeg(c[4]):F1},{HU.RadToDeg(c[5]):F1})°");
    return "Target:—"; }
}
public sealed class ProgramStructureSidebarView : UserControl {
  private readonly SkillFlowEditorEngine _e; private readonly Action _onChg; private readonly TextBlock _meta, _cmpT, _isrH, _st; private readonly Border _cmpP;
  private readonly StackPanel _isrs = new() { Spacing = 6 }; private readonly Dictionary<string, Button> _btns = new(StringComparer.Ordinal); private string _sPid = "", _sMod = "";
  public Button MainProgramButton { get; } public Button ApplyMetadataButton { get; } public TextBox ProgramIdBox { get; } public TextBox ModuleNameBox { get; }
  public string StatusMessage => _st.Text ?? ""; public string CompileStatusSummary => _cmpT.Text ?? ""; public IReadOnlyDictionary<string, Button> IsrButtons => _btns;
  public ProgramStructureSidebarView(SkillFlowEditorEngine e, Action onChg) {
    _e = e; _onChg = onChg; _cmpP = T.CreatePill("Uncompiled", T.AmberTint, T.AmberText, out _cmpT); _meta = T.MakeText("", 11, T.TextMuted, wrap: true);
    MainProgramButton = CardBtn("StructMain", U.Col(2, U.H("Main Program", 13), _meta), 52, T.AccentBlueTint, () => Pick(null));
    _isrH = U.H("ISR Subroutines", 13); ProgramIdBox = U.Box("StructPid", "program_id", max: 64); ModuleNameBox = U.Box("StructMod", "module_name", max: 64);
    ApplyMetadataButton = U.Btn("StructMeta", "Apply Metadata", 180, 48, () => ApplyMetadataChanges(), T.AccentBlue, Brushes.White); ApplyMetadataButton.HorizontalAlignment = HA.Stretch;
    _st = T.MakeText("", 11, T.TextMuted, wrap: true);
    var mc = U.Card(U.Col(6, U.H("Metadata", 13), T.MakeText("program_id", 11, T.TextMuted), ProgramIdBox, T.MakeText("module_name", 11, T.TextMuted), ModuleNameBox, ApplyMetadataButton, _st), T.CanvasBg);
    Content = new ScrollViewer { Content = U.Col(10, U.H("Program Structure", 15), _cmpP, MainProgramButton, _isrH, _isrs, mc, T.MakeText("Before Start/URScript deferred (GAP-09).", 11, T.TextMuted, wrap: true)) }; RefreshFromEngine(); }
  public bool ApplyMetadataChanges() {
    var (ok, c) = _e.UpdateProgramMetadata(ProgramIdBox.Text ?? "", ModuleNameBox.Text ?? "");
    _st.Text = ok ? _e.LastStatusMessage : $"{c}: {_e.LastStatusMessage}"; _st.Foreground = ok ? T.SafeGreen : T.FaultRed;
    if (ok) { RefreshFromEngine(); _onChg(); } return ok; }
  public void RefreshFromEngine() {
    var r = _e.ValidateDetailed(); _meta.Text = $"nodes: {Cnt(_e.TreeModel.RootNodes)} · sup: {_e.SuppressedNodeCount} · {SkillFlowTreeModel.SchemaVersion}";
    MainProgramButton.Background = _e.ActiveIsrName is null ? T.AccentBlueTint : T.SurfaceBg; MainProgramButton.BorderBrush = _e.ActiveIsrName is null ? T.AccentBlue : T.BorderLine;
    _cmpT.Text = r.Valid ? "Validation OK" : $"Errors ({r.Issues.Count}): {r.FirstErrorCode}"; _cmpP.Background = r.Valid ? T.Brush(0xDC, 0xFC, 0xE7) : T.AmberTint; _cmpT.Foreground = r.Valid ? T.SafeGreen : T.AmberText;
    _isrH.Text = $"ISR Subroutines ({_e.IsrSubroutines.Count})"; _isrs.Children.Clear(); _btns.Clear();
    foreach (var i in _e.IsrSubroutines) {
      bool er = r.NodeErrors.TryGetValue($"isr:{i.Name}", out var ie), ac = _e.ActiveIsrName == i.Name;
      string sub = er ? $"⚠ {ie.Code} · {i.Description}" : $"{i.Description} · nodes: {Cnt(i.Nodes)}";
      var b = CardBtn("StructIsr_" + i.Name, U.Col(2, U.H(i.Name, 12), T.MakeText(sub, 11, er ? T.AmberText : T.TextMuted, wrap: true)), 50, ac ? T.AccentBlueTint : T.SurfaceBg, () => Pick(i.Name));
      b.BorderBrush = er ? T.WarningAmber : (ac ? T.AccentBlue : T.BorderLine); _btns[i.Name] = b; _isrs.Children.Add(b); }
    if (_sPid != _e.TreeModel.ProgramId) { _sPid = _e.TreeModel.ProgramId; ProgramIdBox.Text = _sPid; }
    if (_sMod != _e.TreeModel.ModuleName) { _sMod = _e.TreeModel.ModuleName; ModuleNameBox.Text = _sMod; }
    ProgramIdBox.IsEnabled = ModuleNameBox.IsEnabled = ApplyMetadataButton.IsEnabled = _e.IsMainProgramEditable; }
  private void Pick(string? i) { _e.ActiveIsrName = i; _e.SelectedNodeId = null; RefreshFromEngine(); _onChg(); }
  private static Button CardBtn(string n, Control bd, double h, IBrush bg, Action fn) {
    var b = T.CreateTouchButton(n, bd, 180, h, bg, T.TextPrimary); b.HorizontalAlignment = HA.Stretch;
    b.HorizontalContentAlignment = HA.Left; b.Padding = new(10, 6); b.Click += (_, _) => fn(); return b; }
  private static int Cnt(List<N> l) { int c = 0; foreach (var n in l) c += 1 + Cnt(n.Children) + Cnt(n.ElseChildren); return c; } }
