using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.Protocol;
using Avalonia.Controls.Primitives; using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps;
using K = RobotHmi.Cobot.PolyScope.SkillFlowNodeKind; using Row = RobotHmi.Cobot.PolyScope.SkillFlowDisplayRow; using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;

namespace RobotHmi.Cobot.PolyScope;

public sealed class PolyScopeWorkspacePanel : UserControl
{
    private readonly ListBox _treeList;
    private readonly StackPanel _palettePanel;
    private readonly TextBlock _axesText, _st, _emp, _delT, _valT;
    private readonly Button _touchDeadmanButton;
    private readonly CobotDaemonClient? _daemonClient;
    private readonly Border _delB, _isrP, _valP;
    private readonly List<Row> _rows = []; private readonly List<Border> _pills = []; private readonly List<PolyScopePaletteBlock> _blks = [];
    private readonly Dictionary<string, Button> _strip = new(StringComparer.Ordinal);
    private CobotShellHost? _host; private IScene3DViewportAdapter? _vp; private DynamicCobotTechPackLoader? _packs; private Window? _win;
    private Func<bool> _closed = () => false; private Action? _onMut; private EventHandler<ScenePickEventArgs>? _onPick;
    private EventHandler? _onWinDeact; private EventHandler<SafetyBannerEvaluation>? _onHostBan; private CommandsToolboxModal? _dlg;
    private ushort _mask; private int _actJ; private bool _reb, _fromVp, _gInit, _stale, _noInsp;
    private bool _detached;

    public SkillFlowTreeModel TreeModel { get; } public SkillFlowEditorEngine EditorEngine { get; } public SkillFlowInspectorView InspectorView { get; } public ProgramStructureSidebarView StructureSidebarView { get; }
    public BurstExecutionAndBstepBar BurstBar { get; } public PreflightDiagnosticsPanel DiagnosticsPanel => BurstBar.DiagnosticsPanel;
    public Button TouchDeadmanButton => _touchDeadmanButton; public Button AddCommandButton { get; } public Button ConfirmDeleteButton { get; } public Button CancelDeleteButton { get; }
    public IReadOnlyDictionary<string, Button> EditButtons => _strip; public int PaletteButtonCount => _palettePanel.Children.Count;
    public int ValidationErrorCount => EditorEngine.ValidateDetailed().Issues.Count; public string HighlightedNodeLabel => TreeModel.ActiveExecutingNodeId ?? "";
    public string DisplayedInspectorText => InspectorView.SummaryText; public string DisplayedAxesText => _axesText.Text ?? "";
    public string EditorStatusMessage => _st.Text ?? ""; public bool IsDeleteConfirmVisible => _delB.IsVisible; public IReadOnlyList<Row> DisplayedRows => _rows;
    private Row? SelRow => _treeList.SelectedIndex is >= 0 and var i && i < _rows.Count ? _rows[i] : null;

    public PolyScopeWorkspacePanel(SkillFlowTreeModel? model = null, CobotDaemonClient? daemonClient = null, IEnumerable<PolyScopePaletteBlock>? techPackBlocks = null)
    {
        TreeModel = model ?? new SkillFlowTreeModel();
        _daemonClient = daemonClient;
        var e = EditorEngine = new(TreeModel);
        _treeList = new ListBox { Name = "SkillFlowPillTree", MinHeight = 96, ClipToBounds = true, Background = Brushes.Transparent, BorderThickness = new(0) }; _treeList.SelectionChanged += (_, _) => OnTreeSel();
        _palettePanel = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Margin = new(4, 2) };
        _axesText = T.MakeText("Axes: —", 11, T.TextMuted, wrap: true); _axesText.FontFamily = new("Consolas, Monospace"); _st = T.MakeText("", 11, T.TextMuted, wrap: true);
        _emp = T.MakeText("Empty — tap '+' to add (EMPTY_NODES).", 12, T.AmberText, FontWeight.SemiBold, true); _isrP = T.CreatePill("ISR READ-ONLY", T.AmberTint, T.AmberText, out _); _isrP.IsVisible = false;
        _valP = T.CreatePill("OK", T.Brush(0xDC, 0xFC, 0xE7), T.SafeGreen, out _valT); _delT = T.MakeText("", 12, T.FaultRed, FontWeight.Bold, true);
        ConfirmDeleteButton = U.Btn("DelOk", "Confirm Delete", 132, 44, () => RunEdit(() => e.DeleteSelected(true)), T.FaultRed, Brushes.White);
        CancelDeleteButton = U.Btn("DelNo", "Cancel", 80, 44, HideDel); _delB = U.Card(U.DockEnd(U.Row(6, CancelDeleteButton, ConfirmDeleteButton), _delT, Dock.Right), T.ErrorTint, T.FaultRed, vis: false);
        InspectorView = new(e, () => _win, () => _detached || _closed(), OnMut, () => _ = OpenToolboxAsync(true)); StructureSidebarView = new(e, OnMut);
        BurstBar = new(e, daemonClient, () => _win, () => _detached || _closed(), ApplyBurstSpanFromBar);
        BurstBar.DiagnosticsPanel.DiagnosticJumpRequested += (_, d) => JumpToDiagnostic(d);

        _touchDeadmanButton = new Button
        {
            Name = "TouchDeadmanHoldButton",
            Content = "HOLD DEADMAN (T1)",
            MinWidth = 170, MinHeight = 64, Width = 180, Height = 68,
            Background = new SolidColorBrush(Color.FromRgb(0xD9, 0x77, 0x06)), Foreground = Brushes.White,
            FontWeight = FontWeight.Bold, HorizontalContentAlignment = HorizontalAlignment.Center, VerticalContentAlignment = VerticalAlignment.Center
        };
        _touchDeadmanButton.AddHandler(PointerPressedEvent, (_, _) => OnDeadmanPressed(), Avalonia.Interactivity.RoutingStrategies.Tunnel | Avalonia.Interactivity.RoutingStrategies.Bubble);
        _touchDeadmanButton.AddHandler(PointerReleasedEvent, (_, _) => OnDeadmanReleased(), Avalonia.Interactivity.RoutingStrategies.Tunnel | Avalonia.Interactivity.RoutingStrategies.Bubble);
        _touchDeadmanButton.PointerCaptureLost += (_, _) => OnDeadmanReleased();
        _touchDeadmanButton.PointerExited += (_, _) => OnDeadmanReleased();

        AddCommandButton = U.Btn("TreeAddCommandBtn", "+", 48, 48, () => _ = OpenToolboxAsync(false), T.AccentBlue, Brushes.White);
        AddCommandButton.Width = AddCommandButton.Height = 48; AddCommandButton.CornerRadius = new(24); AddCommandButton.FontSize = 22;
        var strip = CommandsToolboxModal.BuildEditStrip([() => RunEdit(() => e.MoveSelected(-1)), () => RunEdit(() => e.MoveSelected(1)), () => { if (e.Undo()) OnMut(); }, () => { if (e.Redo()) OnMut(); },
          () => RunEdit(e.ToggleSuppressSelected), () => { _ = e.CopySelected(); _st.Text = e.LastStatusMessage; RefreshBtns(); }, () => RunEdit(() => e.PasteAfterSelected()), () => RunEdit(e.CutSelected), HandleDel], _strip);
        var top = U.Col(6, U.Row(8, U.H("Program Tree", 15), T.CreatePill("skill-flow/1.0", T.AccentBlueTint, T.AccentBlue, out _), _isrP, _valP), BurstBar, _delB, _st, _emp); top.Margin = new(8, 8, 6, 4);
        var ft = U.DockEnd(AddCommandButton, new ScrollViewer { HorizontalScrollBarVisibility = ScrollBarVisibility.Auto, VerticalScrollBarVisibility = ScrollBarVisibility.Disabled, MaxHeight = 62, Content = _palettePanel }, Dock.Left);
        ft.Margin = new(8, 4, 6, 8);
        var bot = U.Col(4, new Border { Margin = new(8, 2, 6, 2), Child = DiagnosticsPanel }, ft);
        var dm = U.Card(U.Col(6, _touchDeadmanButton, _axesText), T.SurfaceBg); dm.Margin = new(6, 4, 8, 8);
        var mid = new Border { Background = T.SurfaceBg, BorderBrush = T.BorderLine, BorderThickness = new(1, 0), Child = new ScrollViewer { Content = strip } };
        Control[] cs = [U.DockEnd(top, U.DockEnd(bot, _treeList, Dock.Bottom), Dock.Top), mid, U.DockEnd(dm, new Border { Margin = new(6, 8, 8, 4), Child = InspectorView }, Dock.Bottom)];
        var sp = new Grid { ColumnDefinitions = new("1.3*,Auto,1*"), Background = T.CanvasBg }; for (int c = 0; c < 3; c++) { Grid.SetColumn(cs[c], c); sp.Children.Add(cs[c]); } Content = sp;

        if (techPackBlocks is not null) RegisterPaletteBlocks(techPackBlocks);
        RefreshTreeDisplay(); _gInit = true;
    }

  public void BindShell(OmniCoreMainWindow w, Func<bool> c, Action m) => BindShellContext(w.ShellHost, w.Viewport, w.TechPackLoader, w, c, m);
  internal SystemManagerModal CreateFilteredSysMgr(OmniCoreMainWindow w, CobotDaemonClient? c, Func<bool> cl, Func<string, bool> pk) => CommandsToolboxModal.CreateSysMgr(this, w, c, cl, pk);
  public void RefreshStructureSidebar() => StructureSidebarView.RefreshFromEngine(); public bool RefreshDigitalIoBank() => InspectorView.PollDigitalIoBank(_daemonClient);
  public void BindShellContext(CobotShellHost h, IScene3DViewportAdapter? vp, DynamicCobotTechPackLoader? ld, Window? ow, Func<bool>? cl = null, Action? m = null) {
    UnbindShellContext(); _host = h; _vp = vp; _packs = ld; _win = ow; _closed = cl ?? (() => false); _onMut = m;
    if (_vp is not null) { _onPick = (_, e) => OnVpPick(e); _vp.EntityPicked += _onPick; }
    if (_win is not null) { _onWinDeact = (_, _) => BurstBar.EndBstepHold("window_deactivated"); _win.Deactivated += _onWinDeact; }
    _onHostBan = (_, ev) => BurstBar.ApplySafetyBanner(ev); h.SafetyBannerUpdated += _onHostBan;
    BurstBar.BindDaemonEvents(); BurstBar.ApplySafetyBanner(_daemonClient?.LastSafetyBanner ?? h.LastSafetyBanner);
    _gInit = false; SyncGates(h.CurrentMode, h.CurrentRole); }
  public void UnbindShellContext() {
    if (_vp is not null && _onPick is not null) _vp.EntityPicked -= _onPick;
    if (_win is not null && _onWinDeact is not null) _win.Deactivated -= _onWinDeact;
    if (_host is not null && _onHostBan is not null) _host.SafetyBannerUpdated -= _onHostBan;
    _onPick = null; _onWinDeact = null; _onHostBan = null; BurstBar.Unbind(); CloseModals();
    _host = null; _vp = null; _packs = null; _win = null; _onMut = null; }
  public void SyncGates(CellOperatingMode m, HmiUserRole r) {
    if (_daemonClient is { } dc) BurstBar.ApplySafetyBanner(dc.LastSafetyBanner);
    UpdateEditAccessGates(m, r, _daemonClient is { IsConnected: true } d && RobotStatePopoverView.IsBurstOrJobActive(d.LastSnapshot.Status, d.LastSnapshot.BurstStatus)); }
  public void UpdateEditAccessGates(CellOperatingMode m, HmiUserRole r, bool run) { var e = EditorEngine; if (_gInit && m == e.CurrentMode && r == e.CurrentRole && run == e.IsRunning) return;
    _gInit = true; e.UpdateEditAccessGates(m, r, run); BurstBar.SyncAccessGates(m, r, run); if (!e.CanEdit) CloseModals(); RefreshBtns(); StructureSidebarView.RefreshFromEngine(); UpdateInsp(); }
  public bool JumpToDiagnostic(PreflightDiagnosticItem? diag) {
    if (diag is null) return false;
    if (diag.NodeId.StartsWith("isr:", StringComparison.Ordinal)) { EditorEngine.ActiveIsrName = diag.NodeId[4..]; RefreshTreeDisplay(); StructureSidebarView.RefreshFromEngine(); return true; }
    if (EditorEngine.ActiveIsrName is not null) { EditorEngine.ActiveIsrName = null; RefreshTreeDisplay(); StructureSidebarView.RefreshFromEngine(); }
    string? nid = !string.IsNullOrEmpty(diag.NodeId) && TreeModel.FindNode(diag.NodeId) is not null ? diag.NodeId : EditorEngine.FindNodeIdByLineNumber(diag.LineNo);
    return !string.IsNullOrEmpty(nid) && SelectNodeById(nid); }
  public bool TryExportCompileSkillFlowJson(out string j, out string c, out string d) => EditorEngine.TryExportCompileSkillFlowJson(out j, out c, out d);
  public CommandsToolboxModal CreateCommandsToolboxModal(bool intoElse = false) => CommandsToolboxModal.CreateFor(_host, _daemonClient, _packs, _blks, EditorEngine.CanInsertContainerAtSelection());
  public bool ApplyToolboxSelection(ToolboxSelectionResult? r, bool intoElse = false) =>
    r is not null && EditorEngine.IsMainProgramEditable && RunEdit(() => EditorEngine.InsertAfterSelected(r.Entry.Factory(""), intoElse, r.PairWithArcEnd));
  public bool SelectNodeById(string id) { int i = _rows.FindIndex(r => r.Node.NodeId == id); return i >= 0 && SelectDisplayRow(i) is not null; }

    public void RegisterPaletteBlocks(IEnumerable<PolyScopePaletteBlock> blocks)
    {
        foreach (var blk in blocks)
        {
            _blks.Add(blk); var b = MakeTouchBtn(blk.DisplayLabel, () => RunEdit(() => EditorEngine.InsertAfterSelected(blk.CreateNode(""))));
            b.FontSize = 11; b.Padding = new(8, 2); b.MinHeight = b.Height = 48; b.Margin = new(2); b.IsEnabled = EditorEngine.IsMainProgramEditable; _palettePanel.Children.Add(b);
        }
    }

    public void SyncPaletteBlocks(IEnumerable<PolyScopePaletteBlock> blocks)
    {
        ArgumentNullException.ThrowIfNull(blocks);
        if (!Dispatcher.UIThread.CheckAccess())
        {
            var copy = blocks.ToList();
            Dispatcher.UIThread.Post(() => SyncPaletteBlocks(copy));
            return;
        }
        _blks.Clear();
        _palettePanel.Children.Clear();
        RegisterPaletteBlocks(blocks);
    }

    public void ReplaceTreeContents(SkillFlowTreeModel loaded)
    {
        ArgumentNullException.ThrowIfNull(loaded);
        if (!ReferenceEquals(loaded, TreeModel))
        {
            TreeModel.ProgramId = loaded.ProgramId; TreeModel.ModuleName = loaded.ModuleName;
            TreeModel.RootNodes.Clear(); TreeModel.RootNodes.AddRange(loaded.RootNodes);
        }
        CloseModals(); BurstBar.ResetForLoadedTree(); TreeModel.ApplyActiveSpan(SourceSpanDto.Empty); _vp?.SetHighlightSpan(SourceSpanDto.Empty); EditorEngine.ResetForLoadedTree(); _delB.IsVisible = false;
        _reb = true; _treeList.SelectedIndex = -1; _reb = false;
        RefreshTreeDisplay(); StructureSidebarView.RefreshFromEngine(); _onMut?.Invoke();
    }

    public SkillFlowTreeNode? SelectDisplayRow(int index)
    {
        if (index < 0 || index >= _rows.Count) return null;
        _reb = true; _treeList.SelectedIndex = index; _reb = false; CommitSel(index); return _rows[index].Node;
    }

    protected override void OnAttachedToVisualTree(VisualTreeAttachmentEventArgs e)
    {
        _detached = false;
        BurstBar.BindDaemonEvents();
        if (_daemonClient is not null || _host is not null) BurstBar.ApplySafetyBanner(_daemonClient?.LastSafetyBanner ?? _host!.LastSafetyBanner);
        base.OnAttachedToVisualTree(e);
    }

    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e)
    {
        _detached = true;
        BurstBar.Unbind();
        CloseModals();
        base.OnDetachedFromVisualTree(e);
    }

    public void ApplyTelemetrySnapshot(in TelemetrySnapshotV11 snapshot)
    {
        var copy = snapshot;
        bool isFailClosedClear = copy.Freshness != ConnectionFreshnessState.ConnectedFresh;
        if (isFailClosedClear) BurstBar.EndBstepHold("stale_or_disconnected");
        if (!Dispatcher.UIThread.CheckAccess())
        {
            Dispatcher.UIThread.Post(() => { if (!_detached || isFailClosedClear) ApplyTelemetrySnapshotCore(in copy); });
            return;
        }
        if (!_detached || isFailClosedClear) ApplyTelemetrySnapshotCore(in copy);
    }

    private void ApplyTelemetrySnapshotCore(in TelemetrySnapshotV11 snapshot)
    {
        InspectorView.UpdateLiveTelemetry(in snapshot); string? prevActive = TreeModel.ActiveExecutingNodeId; ushort pm = _mask; int pj = _actJ;
        _stale = snapshot.Freshness != ConnectionFreshnessState.ConnectedFresh;
        var bannerEval = _daemonClient?.LastSafetyBanner ?? _host?.LastSafetyBanner ?? SkillFlowPreflightRules.StandaloneBanner(in snapshot);
        if (_stale)
        {
            BurstBar.ApplyLiveState(in snapshot, bannerEval, EditorEngine.CurrentRole);
            _mask = 0; _actJ = 0; TreeModel.ApplyActiveSpan(SourceSpanDto.Empty); _vp?.SetHighlightSpan(SourceSpanDto.Empty);
            if (!string.Equals(prevActive, TreeModel.ActiveExecutingNodeId, StringComparison.Ordinal) || pm != 0 || pj != 0)
                try { _noInsp = true; RefreshTreeDisplay(); } finally { _noInsp = false; }
            _axesText.Text = "Axes: UNKNOWN / STALE";
            return;
        }
        UpdateEditAccessGates(snapshot.OperatingMode, EditorEngine.CurrentRole, RobotStatePopoverView.IsBurstOrJobActive(snapshot.Status, snapshot.BurstStatus));
        BurstBar.ApplyLiveState(in snapshot, bannerEval, EditorEngine.CurrentRole);
        if (snapshot.BurstStatus is { } bs) TreeModel.ApplyActiveSpan(bs.ActiveSpan);
        if (snapshot.JointPositions is { } jp &&
            CobotAxisProjection.TryProjectAxes(jp.Q11 ?? jp.QRad, jp.ActiveJoints, jp.JointKindMask11, out var slots))
        {
            _mask = jp.JointKindMask11; _actJ = jp.ActiveJoints;
            int count = Math.Clamp(Math.Max(6, jp.ActiveJoints), 6, CobotAxisProjection.MaxJoints);
            _axesText.Text = string.Join(" | ", slots.Take(count).Select(s => $"{s.Label}: {s.DisplayText}"));
        }
        else { _mask = 0; _actJ = 0; _axesText.Text = "Axes: UNKNOWN / STALE"; }
        if (!string.Equals(prevActive, TreeModel.ActiveExecutingNodeId, StringComparison.Ordinal) || pm != _mask || pj != _actJ) { try { _noInsp = true; RefreshTreeDisplay(); } finally { _noInsp = false; } }
    }

  public void RefreshTreeDisplay() { var e = EditorEngine; string? sid = e.SelectedNodeId ?? SelRow?.Node.NodeId;
    _rows.Clear(); _rows.AddRange(e.BuildDisplayRows(out var rep)); _emp.IsVisible = _rows.Count == 0; _isrP.IsVisible = e.ActiveIsrName is not null;
    _valT.Text = rep.Valid ? "Valid" : $"Errors: {rep.Issues.Count}"; _valP.Background = rep.Valid ? T.Brush(0xDC, 0xFC, 0xE7) : T.AmberTint; _valT.Foreground = rep.Valid ? T.SafeGreen : T.AmberText;
    _st.Text = e.HasSuppressedNodes ? $"{e.SuppressedNodeCount} suppressed · {e.LastStatusMessage}".TrimEnd(' ', '·') : e.LastStatusMessage;
    int rest = sid is null ? -1 : _rows.FindIndex(r => r.Node.NodeId == sid);
    _pills.Clear(); for (int i = 0; i < _rows.Count; i++) _pills.Add(CommandsToolboxModal.BuildPillRow(_rows[i], i == rest, _mask, _actJ));
    _reb = true; _treeList.ItemsSource = _pills.ToList(); _treeList.SelectedIndex = rest; e.SelectedNodeId = rest >= 0 ? _rows[rest].Node.NodeId : null; _reb = false; if (rest < 0 && !_noInsp) _vp?.SetHighlightSpan(SourceSpanDto.Empty);
    BurstBar.NotifySelectionChanged(e.SelectedNodeId);
    int ex = _rows.FindIndex(r => r.Node.IsExecutingHighlighted); if (ex >= 0 && ex < _pills.Count) _treeList.ScrollIntoView(_pills[ex]); if (!_noInsp) UpdateInsp(); RefreshBtns(); }

    private void OnDeadmanPressed()
    {
        _daemonClient?.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        _touchDeadmanButton.Background = new SolidColorBrush(Color.FromRgb(0x16, 0xA3, 0x4A));
    }

    private void OnDeadmanReleased()
    {
        BurstBar.EndBstepHold("deadman_released");
        _daemonClient?.OnTouchPointerCanceledOrLost();
        _touchDeadmanButton.Background = new SolidColorBrush(Color.FromRgb(0xD9, 0x77, 0x06));
    }

  private void OnTreeSel() { if (!_reb) CommitSel(_treeList.SelectedIndex); }
  private void CommitSel(int i) { HideDel(); var r = i >= 0 && i < _rows.Count ? _rows[i] : null; EditorEngine.SelectedNodeId = r?.Node.NodeId;
    for (int k = 0; k < _pills.Count && k < _rows.Count; k++) CommandsToolboxModal.ApplyPillSelection(_pills[k], _rows[k], k == i);
    if (i >= 0 && i < _pills.Count) _treeList.ScrollIntoView(_pills[i]); UpdateInsp();
    if (r?.Node.Kind is K.WaitInput or K.GripperAction or K.IfCondition or K.WhileBounded) InspectorView.PollIoBg(_daemonClient);
    BurstBar.NotifySelectionChanged(r?.Node.NodeId);
    RefreshBtns(); if (!_fromVp && !_stale) { if (r is not null) SyncVp(r); else _vp?.SetHighlightSpan(SourceSpanDto.Empty); } }
  private void OnVpPick(ScenePickEventArgs e) { if (e.SourceSpan?.NodeId is not { Length: > 0 } id) return;
    void P() { if (!_closed() && !_stale && _dlg is null && EditorEngine.IsMainProgramEditable) { _fromVp = true; try { SelectNodeById(id); } finally { _fromVp = false; } } }
    if (Dispatcher.UIThread.CheckAccess()) P(); else Dispatcher.UIThread.Post(P); }
  private async Task OpenToolboxAsync(bool ie) { if (_dlg is not null || !EditorEngine.IsMainProgramEditable || _closed() || _win is null) return;
    var d = _dlg = CreateCommandsToolboxModal(ie); try { await d.ShowDialog(_win); } catch { return; } finally { _dlg = null; } if (!_closed()) ApplyToolboxSelection(d.SelectedResult, ie); }
  private bool RunEdit(Func<(bool Ok, string Code)> op) { HideDel(); var (ok, _) = op(); if (ok) OnMut(); else _st.Text = EditorEngine.LastStatusMessage; return ok; } private void HideDel() => _delB.IsVisible = false;
  private void HandleDel() { var e = EditorEngine; if (!e.IsMainProgramEditable || string.IsNullOrEmpty(e.SelectedNodeId)) return;
    if (e.NeedsDeleteConfirmation(e.SelectedNodeId)) { _delT.Text = $"Delete '{e.SelectedNodeId}'?"; _delB.IsVisible = true; return; } RunEdit(() => e.DeleteSelected(true)); }
  private void CloseModals() { InspectorView.CloseActiveKeypad(); BurstBar.CloseActiveDialogs(); try { _dlg?.Close(); } catch { } _dlg = null; }
  private void OnMut() { HideDel(); BurstBar.NotifyTreePossiblyChanged(); if (!EditorEngine.IsMainProgramEditable) CloseModals(); RefreshTreeDisplay(); StructureSidebarView.RefreshFromEngine(); _onMut?.Invoke(); }
  private void ApplyBurstSpanFromBar(SourceSpanDto sp) {
    if (_stale) return;
    TreeModel.ApplyActiveSpan(sp);
    if (!string.IsNullOrEmpty(sp.NodeId)) _vp?.SetHighlightSpan(sp);
    try { _noInsp = true; RefreshTreeDisplay(); } finally { _noInsp = false; }
  }
  private void SyncVp(Row r) => _vp?.SetHighlightSpan(new(0, (uint)r.LineNumber, 1, SourceDialectKind.SkillFlowJson, (byte)(r.IsInsideSeam ? SourceSpanDto.FlagInsideSeam : 0), r.Node.NodeId));
  private void UpdateInsp() { var r = SelRow; InspectorView.Refresh(r?.Node, r?.ErrorCode is { Length: > 0 } c ? (c, r.ErrorDetail ?? "") : null); }
  private void RefreshBtns() { var e = EditorEngine; bool ed = e.IsMainProgramEditable, s = SelRow is not null; AddCommandButton.IsEnabled = _palettePanel.IsEnabled = ed; _strip["Up"].IsEnabled = e.CanMoveSelected(-1);
    _strip["Down"].IsEnabled = e.CanMoveSelected(1); _strip["Undo"].IsEnabled = ed && e.CanUndo; _strip["Redo"].IsEnabled = ed && e.CanRedo; _strip["Paste"].IsEnabled = ed && e.HasClipboard;
    foreach (var k in "Suppress,Copy,Cut,Delete".Split(',')) _strip[k].IsEnabled = ed && s; foreach (var c in _palettePanel.Children) c.IsEnabled = ed; if (!ed) HideDel(); }

    private static Button MakeTouchBtn(string text, Action onClick)
    {
        var b = new Button { Content = text, MinWidth = CobotShellHost.MinTouchTargetPx, MinHeight = CobotShellHost.MinTouchTargetPx, Margin = new Thickness(3) };
        b.Click += (_, _) => onClick();
        return b;
    }
}
