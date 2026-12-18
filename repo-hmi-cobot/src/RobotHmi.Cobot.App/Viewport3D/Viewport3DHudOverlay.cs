using Avalonia; using Avalonia.Controls; using Avalonia.Media;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.Move; using RobotHmi.Cobot.Safety; using RobotHmi.Cobot.Shell; using RobotHmi.Protocol; using RobotHmi.Scene3D.Core;
using B = Avalonia.Controls.Button; using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient; using FW = Avalonia.Media.FontWeight;
using HA = Avalonia.Layout.HorizontalAlignment; using M = RobotHmi.Protocol.CellOperatingMode; using RVS = RobotHmi.Cobot.Viewport3D.CobotRobotVisualSyncService;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens; using TB = Avalonia.Controls.TextBlock; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;
using UR = RobotHmi.Abstractions.HmiUserRole; using VA = Avalonia.Layout.VerticalAlignment; using VP = RobotHmi.Cobot.Viewport3D.ViewportPreset;
namespace RobotHmi.Cobot.Viewport3D;
/// <summary>M4-01..03 3D HUD, FZ-G1 GPU saver &amp; CI-U7 mount.</summary>
public sealed class Viewport3DHudOverlay : UserControl {
  private const string StaleS = "TELEMETRY UNKNOWN / STALE", Tcp0 = "Active TCP: —", Frm0 = "Active Frame: —", Cog0 = "CoG: —", Cart0 = "X —  Y —  Z — mm | RX — RY — RZ —°";
  private const string REe = "cobot/end-effectors", RFr = "cobot/frames-zones", RMp = "cobot/motion-profiles", RCo = "cobot/communication";
  private static readonly IBrush HBg = Bg(208, 15, 23, 42), HBr = Bg(180, 71, 85, 105), SBg = Bg(195, 127, 29, 29);
  private static readonly IBrush Amb = T.Brush(217, 119, 6), AxX = T.Brush(248, 113, 113), AxY = T.Brush(74, 222, 128), AxZ = T.Brush(56, 189, 248);
  private readonly DC? _dc; private readonly Dictionary<string, B> _cam = new(M4Ui.Ord), _lay = new(M4Ui.Ord);
  private readonly List<B> _jb = []; private readonly WrapPanel _jw = new(); private readonly int[] _zp = [0];
  private readonly TB _st, _tcp, _pl, _cog, _frm, _cart, _vio; private readonly Border _vBox, _stale, _pBox;
  private readonly Scene3DFrameBuilder _zb = new(); private OmniCoreMainWindow? _win; private Action? _unsub;
  private Func<bool> _cl = () => false; private Func<string, bool>? _rt; private double[]? _cogMm; private string _lastTcp = "";
  private ulong _zRev; private int _zVio = -1, _actJ, _arm; private ushort _msk; private bool _fr; private long _zMs; private SafetyBannerEvaluation _ev;
  public AvaloniaOpenGlViewportAdapter Viewport { get; } public RVS? RobotVisualSync { get; private set; }
  public EndEffectorsTcpPayloadView EndEffectorsView { get; private set; } = null!;
  public FramesCalibrationView FramesView { get; private set; } = null!; public MotionProfilesView MotionProfilesView { get; private set; } = null!;
  public CommunicationIoView CommunicationView { get; private set; } = null!; public SafetyLogbookHubView SafetyHub { get; private set; } = null!;
  public RuntimeDiagAndSupportView DiagSupportView => SafetyHub.DiagView;
  public IReadOnlyDictionary<string, B> CameraButtons => _cam; public IReadOnlyDictionary<string, B> LayerChips => _lay;
  public B ActiveTcpCardButton { get; } public B ActiveFrameCardButton { get; } public B PayloadBadgeButton { get; }
  public B Render3dToggleButton { get; } public IReadOnlyList<B> JointHudButtons => _jb; public ulong LastSyncedZoneRevision => _zRev;
  public bool IsStaleOverlayVisible => _stale.IsVisible; public bool IsViolationBannerVisible => _vBox.IsVisible; public bool Is3dRenderingPaused => Viewport.RenderingSuspended;
  public string DisplayedViolationText => _vio.Text ?? ""; public string DisplayedHudStatus => _st.Text ?? ""; public string DisplayedTcpText => _tcp.Text ?? "";
  public string DisplayedPayloadText => _pl.Text ?? ""; public string DisplayedCogText => _cog.Text ?? ""; public string DisplayedFrameText => _frm.Text ?? ""; public string DisplayedCartText => _cart.Text ?? "";
  public Viewport3DHudOverlay(AvaloniaOpenGlViewportAdapter vp, DC? dc = null) {
    Viewport = vp ?? throw new ArgumentNullException(nameof(vp)); _dc = dc; _ev = dc?.LastSafetyBanner ?? M4Ui.OffEval; WrapPanel tl = new(), tr = new(); Action<VP> pv = vp.ApplyViewPreset;
    foreach (var k in "Zones,Seams,Envelope,Collision".Split(',')) { var b = U.Btn("Layer_" + k, k, 72, 44, () => ToggleLayer(k)); b.Margin = new(0, 0, 4, 4); _lay[k] = b; tl.Children.Add(b); }
    void Cm(string k, Action a, string? l = null) { var b = U.Btn("Cam_" + k, l ?? k, 52, 48, a, T.FooterSurface, Brushes.White); b.Margin = new(4, 0, 0, 4); b.Padding = new(6, 2); _cam[k] = b; tr.Children.Add(b); }
    Cm("Iso", () => pv(VP.Iso)); Cm("Top", () => pv(VP.Top)); Cm("Front", () => pv(VP.Front)); Cm("FitAll", () => pv(VP.FitAll), "Fit All");
    Cm("ZoomIn", () => vp.ZoomBy(.82f), "Zoom +"); Cm("ZoomOut", () => vp.ZoomBy(1.22f), "Zoom −"); Cm("Reset", () => pv(VP.Iso)); Cm("Preview", TogglePreview);
    Render3dToggleButton = RVS.CreateRender3dToggleButton(ToggleRender3d); tr.Children.Add(Render3dToggleButton);
    var top = Box(U.DockEnd(tr, tl, Dock.Right), new(0, 0, 0, 1), 0, VA.Top, HA.Stretch); _vio = T.MakeText("", 13, Brushes.White, FW.Bold, true);
    _vBox = Box(_vio, new(2), 8, VA.Top, HA.Center, new(0, 8, 0, 0)); _vBox.Name = "ViewportViolationBanner"; _vBox.Background = T.FaultRed; _vBox.BorderBrush = Brushes.White; _vBox.IsVisible = false;
    _st = T.MakeText(StaleS, 11, AxX, FW.Bold); _tcp = U.Mono(Tcp0, Brushes.White, 11); _pl = U.Mono("PAYLOAD: UNKNOWN", T.WarningAmber, 11); _cog = U.Mono(Cog0, Brushes.LightGray, 10);
    ActiveTcpCardButton = Card("HudTcpBtn", U.Col(2, _tcp, _cog), () => _rt?.Invoke(REe)); PayloadBadgeButton = Card("HudPlBtn", _pl, () => _rt?.Invoke(REe));
    var lh = Box(U.Col(4, _st, ActiveTcpCardButton, PayloadBadgeButton), new(1), 8, VA.Bottom, HA.Left, new(10, 0, 0, 10), 275);
    _frm = U.Mono(Frm0, Brushes.White, 11); _cart = U.Mono(Cart0, Brushes.Gainsboro, 11); ActiveFrameCardButton = Card("HudFrmBtn", _frm, () => _rt?.Invoke(RFr));
    TB Ax(string s, IBrush c) => T.MakeText(s, 10, c, FW.Bold);
    var rh = Box(U.Col(4, ActiveFrameCardButton, U.Row(8, Ax("X", AxX), Ax("Y", AxY), Ax("Z", AxZ), Ax("Tap->Joints", Brushes.Silver)), _cart, _jw), new(1), 8, VA.Bottom, HA.Right, new(0, 0, 10, 10), 540);
    _pBox = RVS.CreatePausedOverlay();
    var sc = U.Card(U.Col(4, T.MakeText("3D STALE / DISCONNECTED", 18, Brushes.White, FW.Bold), T.MakeText(StaleS + " (F058)", 12, Brushes.MistyRose, wrap: true)), T.DisconnectedCrimson, Brushes.White);
    sc.HorizontalAlignment = HA.Center; sc.VerticalAlignment = VA.Center; _stale = new() { Name = "ViewportStaleOverlay", Background = SBg, IsHitTestVisible = false, IsVisible = true, Child = sc };
    var stg = new Grid(); stg.Children.AddRange([vp, _vBox, _pBox, lh, rh, _stale]);
    var root = new Grid { RowDefinitions = new("Auto,*") }; Grid.SetRow(top, 0); Grid.SetRow(stg, 1); root.Children.AddRange([top, stg]); Content = root; SyncChrome();
  }
  public void Mount(OmniCoreMainWindow w, Dictionary<string, Control> rv, Func<bool> cl, Action back, Func<string, bool> rt, Action onMut) {
    OnClosed(); _win = w; _cl = cl; _rt = rt; Action om = () => { if (_win is not null && _win.ActiveSidebarTab != MultitaskSidebarTab.Move) _win.ToggleMultitaskTab(MultitaskSidebarTab.Move); };
    EndEffectorsView = new(_dc, () => _win, cl, om, c => { _cogMm = c?.ToArray(); SyncCog(); }); FramesView = new(_dc, () => _win, cl, om); MotionProfilesView = new(w.PolyScopePanel, () => _win, cl, onMut);
    CommunicationView = new(_dc, () => _win, cl); SafetyHub = SafetyLogbookHubView.MountAll(this, _dc, w, rv, cl, back, out var su);
    rv[REe] = U.WrapWithBackBar("End Effectors", EndEffectorsView, back); rv[RFr] = U.WrapWithBackBar("Frames & Calib", FramesView, back);
    rv[RMp] = U.WrapWithBackBar("Motion Profiles", MotionProfilesView, back); rv[RCo] = U.WrapWithBackBar("Communication I/O", CommunicationView, back);
    var jc = w.MoveSidebar.JointsControl; jc.BindViewport(null);
    RobotVisualSync = new(Viewport, w.ShellHost, () => _win?.OperatorView?.CompactViewport, jc.SetKinematicsModel);
    EventHandler<FkResult3D?> gh = (_, fk) => { Viewport.SetGhostFromFk(fk); if (fk is not null) Viewport.GhostPreviewVisible = true; SyncChrome(); };
    EventHandler<string> re = (_, r) => OnRoute(r), rm = (_, id) => RobotVisualSync?.TryActivateModelById(id);
    EventHandler<PolyScopeMainTab> te = (_, tb) => { if (tb == PolyScopeMainTab.Viewport3D) OnTabShown(); };
    jc.GhostPreviewChanged += gh; w.ShellHost.ActiveRouteChanged += re; w.NavRails.MainTabSelected += te; w.ModelBackupView.RobotModelActivated += rm;
    _unsub = () => { jc.GhostPreviewChanged -= gh; w.ShellHost.ActiveRouteChanged -= re; w.NavRails.MainTabSelected -= te; w.ModelBackupView.RobotModelActivated -= rm; su(); };
  }
  public void OnRoute(string r) {
    if (r == REe) EndEffectorsView?.RefreshFromDaemonBg(); else if (r == RFr) FramesView?.RefreshFromDaemonBg();
    else if (r == RMp) OnTreeMutated(); else if (r == RCo) CommunicationView?.RefreshFromDaemonBg(); else SafetyHub?.OnRoute(r);
  }
  public void OnTreeMutated() => MotionProfilesView?.RefreshAffectedPreview(); public void OnTabShown() => PollZonesBg(true);
  public void TogglePreview() { Viewport.GhostPreviewVisible = !Viewport.GhostPreviewVisible; SyncChrome(); }
  public void ToggleRender3d() => SetRender3dSuspended(!Viewport.RenderingSuspended);
  public void SetRender3dSuspended(bool s) { Viewport.RenderingSuspended = s; if (_win?.OperatorView is { } op) op.CompactViewport.RenderingSuspended = s; SyncChrome(); }
  public void ToggleLayer(string k) {
    var v = Viewport; if (k == "Zones") v.ShowZones = !v.ShowZones; else if (k == "Seams") v.ShowSeams = !v.ShowSeams;
    else if (k == "Envelope") v.ShowEnvelope = !v.ShowEnvelope; else if (k == "Collision") v.ShowCollision = !v.ShowCollision; SyncChrome();
  }
  public void ApplyTelemetry(in TelemetrySnapshotV11 s) { bool c = _dc?.IsConnected ?? false;
    ApplyLive(_dc?.LastSafetyBanner ?? _ev, c && s.Freshness == ConnectionFreshnessState.ConnectedFresh ? s.OperatingMode : (_win?.ShellHost.CurrentMode ?? M.ManualT1), _win?.ShellHost.CurrentRole ?? UR.Operator, c, in s); }
  public void ApplyLive(SafetyBannerEvaluation ev, M mode, UR role, bool conn, in TelemetrySnapshotV11 s) {
    _ev = ev; _fr = M4Ui.IsFresh(conn, ev, in s); bool run = _fr && RobotStatePopoverView.IsBurstOrJobActive(s.Status, s.BurstStatus);
    EndEffectorsView?.ApplyLiveState(ev, mode, role, conn, in s);
    FramesView?.ApplyLiveState(ev, mode, role, conn, in s);
    MotionProfilesView?.ApplyLiveState(mode, role, run);
    CommunicationView?.ApplyLiveState(ev, mode, role, conn, in s); SafetyHub?.ApplyLive(ev, mode, role, conn, in s);
    if (!_fr) { FailHud(true); Viewport.ClearGhostNodes(); Viewport.UpsertZoneOverlayNodes(null); _zRev = 0; _zVio = -1; _cogMm = null; _lastTcp = ""; return; }
    var jp = s.JointPositions; double[]? q = jp?.Q11 ?? jp?.QRad; if (jp is null || !CobotAxisProjection.TryProjectAxes(q, jp.ActiveJoints, jp.JointKindMask11, out var slots)) { FailHud(false); return; }
    int aj = jp.ActiveJoints; ushort mk = jp.JointKindMask11; _stale.IsVisible = false; _pBox.IsVisible = Viewport.RenderingSuspended; _st.Text = $"LIVE 3D HUD · {aj} DOF ({mode})"; _st.Foreground = AxY; var w7 = s.Wave7;
    string tn = !M4Ui.Emp(jp.TcpId) ? jp.TcpId! : (w7?.ActiveTcpId ?? "—"); if (!M4Ui.OrdI.Equals(tn, _lastTcp)) { _lastTcp = tn; _cogMm = null; }
    _tcp.Text = $"Active TCP: {tn}"; _frm.Text = $"Active Frame: {(M4Ui.Emp(jp.FrameId) ? "base" : jp.FrameId)}";
    bool der = w7 is { Configured: true, PayloadCorrupt: false, PayloadGateOk: true, PayloadVelocityScale: < .999 };
    _pl.Text = der ? M4Ui.F($"PAYLOAD: DERATED ({w7!.PayloadMassKg:F1}kg x{w7.PayloadVelocityScale:F2})") : Wave7CellSplineSupervisionFormatter.FormatPayloadBadge(true, w7);
    _pl.Foreground = w7 is not { Configured: true } ? T.WarningAmber : (w7.PayloadCorrupt || !w7.PayloadGateOk) ? AxX : der ? T.WarningAmber : AxY;
    SyncCog(); var x = jp.TcpXyzMm; var r = jp.TcpRpyRad; static double D(double v) => HmiUnits.RadToDeg(v);
    _cart.Text = x is { Length: 3 } && r is { Length: 3 } && x.All(double.IsFinite) && r.All(double.IsFinite)
      ? M4Ui.F($"X {x[0]:F1}  Y {x[1]:F1}  Z {x[2]:F1} mm | RX {D(r[0]):F2} RY {D(r[1]):F2} RZ {D(r[2]):F2}°") : Cart0;
    int arm = Math.Clamp(jp.ArmDof, 3, Math.Min(7, aj)); if (_actJ != aj || _arm != arm || _msk != mk || _jb.Count != aj) BuildJoints(aj, arm, mk);
    for (int i = 0; i < _actJ; i++) _jb[i].Content = $"{(i < _arm ? $"J{i + 1}" : $"E{i - _arm + 1}")} {slots[i].DisplayText}";
    if (_win?.ActiveMainTab == PolyScopeMainTab.Viewport3D) PollZonesBg(false);
  }
  public void ApplyZoneAndCollisionState(MultiSeamCadZoneStateDto? z, ScanStateSnapshotDto? sc = null, Workcell6dStateDto? w6 = null, ExternalAxesStateDto? ex = null) {
    if (!_fr) { _vBox.IsVisible = false; _vio.Text = ""; return; }
    List<string> ms = []; if (z is { Configured: true } && (z.ZoneCorrupt || z.LastZoneVerdict != "CLEAR")) ms.Add(z.ZoneCorrupt ? "ZONES: CORRUPT" : $"{z.LastZoneVerdict} #{z.LastViolatedZoneId}");
    void Add(string? v, string? id) { if (v is { Length: > 0 } && v != "CLEAR") ms.Add(id is { Length: > 0 } ? $"{v} [{id}]" : v); }
    Add(sc?.LastCollisionVerdict, sc?.LastCollidingId); Add(w6?.LastCollisionVerdict, w6?.LastCollidingId); Add(ex?.LastCollisionVerdict, ex?.LastCollidingId);
    _vio.Text = ms.Count > 0 ? "⚠ " + string.Join(" | ", ms.Distinct(M4Ui.Ord)) : ""; _vBox.IsVisible = ms.Count > 0;
  }
  public bool SyncWorkspaceZonesFromJson(string json, int violatedZoneId = 0) {
    if (M4Ui.Emp(json)) return false;
    try { _zb.ClearOverlays(); static double C(double v) => Math.Clamp(v, 1, 2e4);
      foreach (var o in SceneObbParser.ParseWorkspaceZoneObbsFromJson(json, violatedZoneId)) if (o.CenterBaseMm.IsFinite && o.HalfExtentsMm.IsFinite)
        _zb.AddObb(o with { HalfExtentsMm = new(C(o.HalfExtentsMm.X), C(o.HalfExtentsMm.Y), C(o.HalfExtentsMm.Z)) });
      Viewport.UpsertZoneOverlayNodes(_zb.BuildDiffSnapshot(_zRev, Environment.TickCount64).Nodes.Where(n => AvaloniaOpenGlViewportAdapter.IsZ(n.NodeId))); return true; } catch { return false; }
  }
  public void CloseModals() { EndEffectorsView?.CloseActiveKeypad(); FramesView?.CloseActiveKeypad(); MotionProfilesView?.CloseActiveKeypad(); CommunicationView?.CloseActiveKeypad(); SafetyHub?.CloseModals(); }
  internal void SetZoneRev(ulong r, int v, int hl = 0) { _zb.SetHighlightedTag(hl > 0 ? $"zone_{hl}" : null); bool c = _zRev != r; _zRev = r; _zVio = v; if (c && !_cl()) _win?.ApplySafetyBanner(_dc?.LastSafetyBanner ?? _ev); }
  public void OnClosed() { CloseModals(); _unsub?.Invoke(); _unsub = null; _win = null; }
  private void FailHud(bool ov) {
    _stale.IsVisible = ov; _pBox.IsVisible = !ov && Viewport.RenderingSuspended; _vBox.IsVisible = false; _vio.Text = "";
    _st.Text = StaleS; _st.Foreground = AxX; _tcp.Text = Tcp0; _pl.Text = Wave7CellSplineSupervisionFormatter.UnknownPayloadBadge;
    _pl.Foreground = T.WarningAmber; _cog.Text = Cog0; _frm.Text = Frm0; _cart.Text = Cart0; foreach (var b in _jb) b.Content = CobotAxisProjection.UnconfiguredSlotText;
  }
  private void SyncCog() => _cog.Text = !_fr || _cogMm is not { Length: 3 } || !_cogMm.All(double.IsFinite) ? Cog0 : M4Ui.F($"CoG: ({_cogMm[0]:F1},{_cogMm[1]:F1},{_cogMm[2]:F1}) mm");
  private void BuildJoints(int act, int arm, ushort msk) {
    _actJ = act; _arm = arm; _msk = msk; _jb.Clear(); _jw.Children.Clear();
    for (int i = 0; i < act; i++) { int ix = i; var b = U.Btn($"HudJoint_{i}", "—", 114, 44, () => OpenJoints(ix), ((msk >> i) & 1) != 0 ? T.Brush(59, 7, 100) : T.FooterSurface, Brushes.White);
      b.FontFamily = new("Consolas, Monospace"); b.FontSize = 11; b.Margin = new(0, 0, 4, 4); b.Padding = new(6, 2); _jb.Add(b); _jw.Children.Add(b); }
  }
  private void OpenJoints(int ix) {
    if (_win is null) return; if (_win.ActiveSidebarTab != MultitaskSidebarTab.Move) _win.ToggleMultitaskTab(MultitaskSidebarTab.Move); _win.MoveSidebar.SelectSubTab(MoveSubTab.Joints);
    var jc = _win.MoveSidebar.JointsControl; if ((ix < _arm && jc.ActiveFilter == MechanicalUnitFilter.External) || (ix >= _arm && jc.ActiveFilter == MechanicalUnitFilter.Arm)) jc.SetFilter(MechanicalUnitFilter.All); }
  private void PollZonesBg(bool force) {
    long now = Environment.TickCount64; if (!_fr || _dc is not { IsConnected: true } || (!force && now - _zMs < 1500)) return; _zMs = now; ulong rev = _zRev; int vio = _zVio;
    if (SafetyHub is { } h) h.ZonesView.PollZonesBg(force); else M4Ui.PollBg(_dc, _zp, _cl, () => SafetyWorkspaceZonesView.FetchZones(_dc, force, rev, vio), r => { if (_fr) SafetyWorkspaceZonesView.ApplyPoll(this, r); });
  }
  private void SyncChrome() {
    void St(B b, bool on, IBrush bg) { b.Background = on ? bg : T.FooterNavy; b.Foreground = on ? Brushes.White : Brushes.Silver; b.BorderBrush = on ? bg : HBr; }
    var v = Viewport; St(_lay["Zones"], v.ShowZones, T.AccentBlue); St(_lay["Seams"], v.ShowSeams, Amb);
    St(_lay["Envelope"], v.ShowEnvelope, T.SafeGreen); St(_lay["Collision"], v.ShowCollision, T.FaultRed); St(_cam["Preview"], v.GhostPreviewVisible, Amb);
    Render3dToggleButton.Content = v.RenderingSuspended ? "3D: OFF" : "3D: ON"; St(Render3dToggleButton, !v.RenderingSuspended, T.SafeGreen); _pBox.IsVisible = v.RenderingSuspended && !_stale.IsVisible;
  }
  private static IBrush Bg(byte a, byte r, byte g, byte b) => new SolidColorBrush(Color.FromArgb(a, r, g, b));
  private static Border Box(Control c, Thickness br, double r, VA va, HA ha, Thickness mg = default, double mw = double.PositiveInfinity) =>
    new() { Background = HBg, BorderBrush = HBr, BorderThickness = br, CornerRadius = new(r), Padding = new(8, 6), Margin = mg, VerticalAlignment = va, HorizontalAlignment = ha, MaxWidth = mw, Child = c };
  private static B Card(string n, Control c, Action a) {
    var b = T.CreateTouchButton(n, c, 120, 44, T.FooterSurface, Brushes.White); b.HorizontalAlignment = HA.Stretch; b.HorizontalContentAlignment = HA.Left; b.Padding = new(8, 4); b.Click += (_, _) => a(); return b;
  }
}
