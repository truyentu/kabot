using Avalonia;
using Avalonia.Controls;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.Move;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.Protocol;
using ST = RobotHmi.Cobot.Shell.MultitaskSidebarTab;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;

namespace RobotHmi.Cobot.Shell;

/// <summary>PolyScope X 4-zone Avalonia shell (F058 fail-closed).</summary>
public sealed class OmniCoreMainWindow : Window
{
    private readonly Dictionary<string, Control> _routeViews = new(StringComparer.Ordinal);
    private readonly ContentControl _workspaceHost, _mainStageHost, _multitaskHost;
    private readonly Border _multitaskBorder;
    private readonly CobotDaemonClient? _daemonClient;
    private readonly EventHandler<SafetyBannerEvaluation> _onSafetyBannerUpdated;
    private readonly EventHandler<string> _onActiveRouteChanged;
    private readonly EventHandler<TelemetrySnapshotV11>? _onDaemonTelemetry;
    private readonly EventHandler<SafetyBannerEvaluation>? _onDaemonBanner;
    private readonly EventHandler<ControllerCapabilitiesDto?>? _onDaemonCapabilities;
    private readonly EventHandler<CobotControlAuthoritySnapshot>? _onDaemonAuthority;
    private long _uiBannerSeq, _uiTelemetrySeq;
    private volatile bool _closed;
    private SystemManagerModal? _sysMgr;
    private (CellOperatingMode, HmiUserRole, string, SafetyBannerState) _lastLiveKey;
    private HmiUserRole? _lastWireRole;

    public CobotShellHost ShellHost { get; }
    public AvaloniaOpenGlViewportAdapter Viewport { get; }
    public Viewport3DHudOverlay ViewportStage { get; }
    public PolyScopeWorkspacePanel PolyScopePanel { get; }
    public DynamicCobotTechPackLoader TechPackLoader { get; } = new();
    public PolyScopeXHeaderBar HeaderBar { get; }
    public PolyScopeXNavRails NavRails { get; }
    public PolyScopeXFooterBar FooterBar { get; }
    public ModeRoleDrawerView ModeDrawer { get; }
    public MoveSidebarView MoveSidebar { get; }
    public ApplicationLauncherView ApplicationLauncher { get; }
    public RobotModelAndBackupView ModelBackupView { get; } public Autonomy.OperatorAutonomyScreenView OperatorView { get; }
    public StudioJobTransferView StudioJobView { get; } public CobotStudioJobBridge? StudioJobBridge => StudioJobView.Bridge;
    public IReadOnlyDictionary<string, Button> LauncherButtons => ApplicationLauncher.LegacyLauncherButtons;
    public object? ActiveWorkspaceContent => _workspaceHost.Content;
    public string DisplayedSafetyBanner => HeaderBar.DisplayedSafetyBanner;
    public string DisplayedBackendBadge => HeaderBar.DisplayedBackendBadge;
    public string DisplayedModeBadge => HeaderBar.DisplayedModeBadge;
    public PolyScopeMainTab ActiveMainTab => NavRails.ActiveMainTab;
    public MultitaskSidebarTab ActiveSidebarTab => NavRails.ActiveSidebarTab;
    public bool IsMultitaskOpen => _multitaskBorder.IsVisible;
    public string ActiveLanguage => HeaderBar.ActiveLanguage;

    public event EventHandler<bool>? FocusStateChanged;

    public OmniCoreMainWindow(CobotShellHost? host = null, AvaloniaOpenGlViewportAdapter? viewport = null, CobotDaemonClient? daemonClient = null, bool autoLoadStandardTechPacks = false)
    {
        Viewport = viewport ?? new(); ShellHost = host ?? new(Viewport); _daemonClient = daemonClient;
        PolyScopePanel = new(null, daemonClient); HeaderBar = new(); NavRails = new(); FooterBar = new(); ModeDrawer = new(); MoveSidebar = new(daemonClient);
        ApplicationLauncher = new(); ModelBackupView = new(daemonClient, ShellHost); ViewportStage = new(Viewport, daemonClient);
        Title = "Giao diện PolyScope X"; Width = T.TargetWidth; Height = T.TargetHeight; MinWidth = T.MinWindowWidth; MinHeight = T.MinWindowHeight; Background = T.CanvasBg;
        _workspaceHost = new() { Content = PolyScopePanel }; _mainStageHost = new() { Name = "MainWorkspaceStage", Content = ApplicationLauncher };
        _multitaskHost = new() { Name = "MultitaskDrawerContent" };
        Action back = () => _mainStageHost.Content = ApplicationLauncher; ApplicationLauncherView.PopulateAllRouteViews(_routeViews, PolyScopePanel, ModelBackupView, back);
        ApplicationLauncher.TileLaunchRequested += (_, r) => HandleLauncherTileClick(r); ApplicationLauncher.OpenModeRoleRequested += (_, _) => ToggleMultitaskTab(ST.Mode);
        Content = NavRails.BuildShellLayout(HeaderBar, _mainStageHost, _multitaskHost, FooterBar, out _multitaskBorder);
        FooterBar.BindDaemon(_daemonClient, TryAckSafetyFault, this, () => _closed);
        ModeDrawer.BindDaemon(_daemonClient, ShellHost, SyncNavAccessGates); PolyScopePanel.BindShell(this, () => _closed, OnTreeMutated);
        SizeChanged += (_, e) => _multitaskBorder.Width = Math.Clamp((e.NewSize.Width - T.LeftNavWidth - T.RightRailWidth) * 0.42, T.SplitMinWidth, T.SplitMaxWidth);
        NavRails.MainTabSelected += (_, tab) => ApplyMainTab(tab); NavRails.SidebarTabChanged += (_, tab) => ApplySidebarTab(tab);
        HeaderBar.SafeDisconnectRequested += (_, _) => RequestSafeDisconnect(); HeaderBar.ReconnectRequested += (_, ep) => TryReconnectDaemon(ep.Rep, ep.Pub);
        HeaderBar.ProgramManagerRequested += (_, _) => _ = OpenSystemManagerAsync(); HeaderBar.SafetyOverviewRequested += (_, _) => OpenSafetyOverview();
        HeaderBar.ModeDrawerRequested += (_, _) => ToggleMultitaskTab(ST.Mode);
        HeaderBar.LanguageChanged += (_, lang) => ApplyLanguage(lang); HeaderBar.AckFaultRequested += (_, _) => TryAckSafetyFault();
        ShellHost.SafetyBannerUpdated += _onSafetyBannerUpdated = (_, e) => { if (!_closed) PostSafetyBanner(e); };
        ShellHost.ActiveRouteChanged += _onActiveRouteChanged = (_, r) => ApplyActiveRoute(r);
        Activated += (_, _) => { _daemonClient?.SetWindowFocus(true); FocusStateChanged?.Invoke(this, true); };
        Deactivated += (_, _) => { _daemonClient?.SetWindowFocus(false); FocusStateChanged?.Invoke(this, false); };
        MoveSidebar.BindShell(this, () => _closed, OnTreeMutated, HandleLauncherTileClick);
        ViewportStage.Mount(this, _routeViews, () => _closed, back, HandleLauncherTileClick, OnTreeMutated);
        OperatorView = Autonomy.OperatorAutonomyScreenView.MountAll(this,_daemonClient,_routeViews,()=>_closed,back,OnTreeMutated);
        StudioJobView = StudioJobTransferView.Mount(this, _daemonClient, _routeViews, SetWorkspaceContent, () => ApplyMainTab(ActiveMainTab));
        if (_daemonClient is not null) {
            HeaderBar.BindMastership(_daemonClient, () => { if (!_closed) PostSafetyBanner(_daemonClient.LastSafetyBanner); });
            _daemonClient.TelemetryUpdated += _onDaemonTelemetry = (_, s) => OnDaemonTelemetryUpdated(s);
            _daemonClient.SafetyBannerChanged += _onDaemonBanner = (_, e) => OnDaemonBannerChanged(e);
            _daemonClient.CapabilitiesUpdated += _onDaemonCapabilities = (_, _) => PostSyncDynamicCapabilities();
            _daemonClient.AuthorityChanged += _onDaemonAuthority = (_, _) => { if (!_closed) PostSafetyBanner(_daemonClient.LastSafetyBanner); };
            if (_daemonClient.IsConnected) CobotBackendAndCapabilities.SyncWindowCapabilities(this, _daemonClient);
        }
        else if (autoLoadStandardTechPacks) LoadStandardTechPacks();
        ApplySafetyBanner(_daemonClient?.LastSafetyBanner ?? ShellHost.LastSafetyBanner); ApplyActiveRoute(ShellHost.ActiveRouteId);
    }

    public bool SelectMainTab(PolyScopeMainTab tab) { SyncNavAccessGates(); return NavRails.SelectMainTab(tab); }
    public bool ToggleMultitaskTab(ST t) { SyncNavAccessGates(); return NavRails.ToggleSidebarTab(t); }
    public TouchNumericKeypadDialog CreateNumericKeypad(string title, string unit, double init, double min, double max) => new(title, unit, init, min, max);
    public SystemManagerModal CreateSystemManagerModal() => PolyScopePanel.CreateFilteredSysMgr(this, _daemonClient, () => _closed, HandleLauncherTileClick);
    public void SyncNavAccessGates() { var (m, r) = (CurrentOperatingMode, ShellHost.CurrentRole); NavRails.UpdateAccessGates(m, r);
        ApplicationLauncher.UpdateAccessState(m, r); PolyScopePanel.SyncGates(m, r); MoveSidebar.SyncAccessGates(m, r); _sysMgr?.SyncLiveContext(); }
    public void OpenSafetyOverview() { if (ShellHost.NavigateTo("cobot/logbook-safety")) { _mainStageHost.Content = _workspaceHost; ViewportStage.SafetyHub.ShowOverview(); } else NavRails.ToggleSidebarTab(ST.Logbook); }
    public bool TryReconnectDaemon(string repEndpoint, string pubEndpoint) => HeaderBar.TryReconnectDaemon(_daemonClient, repEndpoint, pubEndpoint, ShellHost);
    public bool TryAckSafetyFault() => HeaderBar.TryAckSafetyFault(_daemonClient);
    public bool ApplySpeedOverridePercent(double percent) => FooterBar.ApplySpeedOverridePercent(_daemonClient, percent);
    public void RequestSafeDisconnect()
    {
        bool wasJog = _daemonClient?.IsJogOrBstepActive == true; MoveSidebar.OnSidebarDeactivating(); ViewportStage.CloseModals(); _daemonClient?.Disconnect();
        if (ShellHost.ConnectionFreshness != ConnectionFreshnessState.Disconnected) ShellHost.NotifyDisconnect(wasJog, waitForTechPacks: false);
        ShellHost.SetUserRole(HmiUserRole.Operator); PostSyncDynamicCapabilities();
        if (Dispatcher.UIThread.CheckAccess()) { ModeDrawer.ClearSensitiveInputs(); HeaderBar.ClearSensitiveInputs(); }
        else Dispatcher.UIThread.Post(() => { ModeDrawer.ClearSensitiveInputs(); HeaderBar.ClearSensitiveInputs(); });
        PostPolyScopeSnapshot(default, Interlocked.Increment(ref _uiTelemetrySeq));
        if (_daemonClient is null) PostSafetyBanner(ShellHost.LastSafetyBanner);
    }

    public IReadOnlyList<ICobotTechPack> LoadStandardTechPacks(IReadOnlyCollection<string>? negotiatedCapabilities = null)
    {
        var packs = TechPackLoader.SyncStandardCobotTechPacks(ShellHost, negotiatedCapabilities ?? CobotShellHost.DefaultIpcV11Capabilities);
        PolyScopePanel.SyncPaletteBlocks(TechPackLoader.AllPaletteBlocks); ApplicationLauncher.SyncLoadedTechPacks(ShellHost); return packs;
    }

    public void SetWorkspaceContent(Control content) { _workspaceHost.Content = content; _mainStageHost.Content = _workspaceHost; }

    public void ApplySafetyBanner(SafetyBannerEvaluation eval) => PostSafetyBanner(eval);

    private void OnDaemonTelemetryUpdated(TelemetrySnapshotV11 snap)
    {
        if (_closed || _daemonClient is null) return;
        long expectedGen = ShellHost.SessionGeneration;
        var daemonBanner = _daemonClient.LastSafetyBanner;
        if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh ||
            !_daemonClient.IsConnected ||
            daemonBanner.State < SafetyBannerState.FaultOrEstop)
            return;
        long teleSeq = Interlocked.Increment(ref _uiTelemetrySeq);
        PostPolyScopeSnapshot(snap, teleSeq, expectedGen);
        _ = TickAsync(snap, _daemonClient.IsJogOrBstepActive, _daemonClient.WindowHasFocus, _daemonClient.TouchDeadmanHeld, expectedGen);
    }

    private async Task TickAsync(TelemetrySnapshotV11 s, bool j, bool f, bool d, long g) { try { await ShellHost.ProcessTelemetryTickAsync(s, null, j, f, d, null, default, g).ConfigureAwait(false); } catch { } }

    private void OnDaemonBannerChanged(SafetyBannerEvaluation eval)
    {
        if (_closed) return;
        bool d = eval.State == SafetyBannerState.UnknownDisconnected, s = eval.State == SafetyBannerState.StaleTelemetry;
        if (d) { ShellHost.NotifyDisconnect(eval.MustSendJogStop, null, false); ShellHost.SetUserRole(HmiUserRole.Operator); PostSyncDynamicCapabilities(); }
        else if (s) ShellHost.NotifyStaleTelemetry(eval.MustSendJogStop, null, false);
        if (d || s) PostPolyScopeSnapshot(default, Interlocked.Increment(ref _uiTelemetrySeq));
        PostSafetyBanner(eval);
    }

    private void PostPolyScopeSnapshot(TelemetrySnapshotV11 snap, long teleSeq, long? expectedGen = null)
    {
        bool isFresh = snap.Freshness == ConnectionFreshnessState.ConnectedFresh;
        void Apply()
        {
            if (_closed || teleSeq < Interlocked.Read(ref _uiTelemetrySeq)) return;
            if (isFresh && _daemonClient is not null &&
                ((expectedGen is { } eg && ShellHost.SessionGeneration != eg) ||
                 !_daemonClient.IsConnected ||
                 _daemonClient.LastSafetyBanner.State < SafetyBannerState.FaultOrEstop))
                return;
            PolyScopePanel.ApplyTelemetrySnapshot(in snap); MoveSidebar.ApplyTelemetrySnapshot(in snap); ViewportStage.ApplyTelemetry(in snap); OperatorView.OnTele(in snap); StudioJobView.OnTele(in snap, _daemonClient);
            if (isFresh && _daemonClient is { IsConnected: true })
            {
                SyncWireRole(in snap, true);
                if ((snap.OperatingMode, ShellHost.CurrentRole, snap.Status?.RunnerState ?? "", _daemonClient.LastSafetyBanner.State) != _lastLiveKey)
                    ApplySafetyBannerCore(_daemonClient.LastSafetyBanner, Interlocked.Increment(ref _uiBannerSeq));
            }
        }
        if (!Dispatcher.UIThread.CheckAccess()) Dispatcher.UIThread.Post(Apply);
        else Apply();
    }

    private void PostSafetyBanner(SafetyBannerEvaluation eval)
    {
        long seq = Interlocked.Increment(ref _uiBannerSeq);
        if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(() => ApplySafetyBannerCore(eval, seq)); return; }
        ApplySafetyBannerCore(eval, seq);
    }

    private void ApplySafetyBannerCore(SafetyBannerEvaluation eval, long seq)
    {
        if (_closed || seq < Interlocked.Read(ref _uiBannerSeq)) return;
        if (_daemonClient is { } dc) { var de = dc.LastSafetyBanner;
            if (de.State < eval.State || (de.State == eval.State && de.MotionLocked && !eval.MotionLocked)) eval = de;
            else if (!dc.IsConnected && eval.State == SafetyBannerState.SafeReady)
                eval = de.State != SafetyBannerState.SafeReady ? de : new(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "CLIENT_DISCONNECTED"); }
        bool ok = _daemonClient is { IsConnected: true }; var s = ok ? _daemonClient!.LastSnapshot : default;
        var m = ok ? s.OperatingMode : ShellHost.CurrentMode; SyncWireRole(in s, ok);
        var r = ShellHost.CurrentRole; _lastLiveKey = (m, r, s.Status?.RunnerState ?? "", eval.State);
        bool off = eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry;
        string badge = _daemonClient?.BackendDisplayBadge ?? ShellHost.BackendDisplayBadge;
        bool authOk = _daemonClient is null || _daemonClient.ControlAuthority.CanDispatchMutators;
        HeaderBar.ApplyLiveState(eval, badge, m, r, ok, in s,
            PolyScopePanel.TreeModel.ProgramId, ok ? _daemonClient!.NegotiatedSchemaVersion : null, (int)ViewportStage.LastSyncedZoneRevision, _daemonClient?.ControlAuthority);
        FooterBar.ApplyLiveState(eval, m, ok, in s, authOk, badge); ModeDrawer.ApplyLiveState(eval, m, r, ok, in s, authOk); MoveSidebar.ApplyLiveState(eval, m, r, ok, in s);
        ViewportStage.ApplyLive(eval, m, r, ok, in s); OperatorView.OnLive(eval,m,r,ok,in s); ApplicationLauncher.UpdateAccessState(m, r);
        PolyScopePanel.SyncGates(m, r); ModelBackupView.ApplyLiveState(eval, m, r, ok, in s); StudioJobView.ApplyLiveState(eval, m, r, ok, in s); _sysMgr?.SyncLiveContext();
        NavRails.SetValidationErrorCount(PolyScopePanel.ValidationErrorCount);
        int al = s.Wave8?.LogbookProtectedCount ?? 0; NavRails.SetLogbookAlertCount(off ? 0 : eval.State == SafetyBannerState.FaultOrEstop ? Math.Max(1, al) : al);
        NavRails.UpdateAccessGates(m, r);
    }

    private void PostSyncDynamicCapabilities() { if (_closed || _daemonClient is null) return; void Run() { if (!_closed) { CobotBackendAndCapabilities.SyncWindowCapabilities(this, _daemonClient); _sysMgr?.RefreshTechPacks(); } } if (Dispatcher.UIThread.CheckAccess()) Run(); else Dispatcher.UIThread.Post(Run); }
    private void SyncWireRole(in TelemetrySnapshotV11 s, bool ok)
    { if (!ok) _lastWireRole = null; else if (s.BurstStatus is { } bs) { var w = HmiUserRoleMapper.FromWire(bs.UserRole); if (_lastWireRole != w) { _lastWireRole = w; ShellHost.SetUserRole(w); } } }
    private void OnTreeMutated() {
        NavRails.SetValidationErrorCount(PolyScopePanel.ValidationErrorCount); MoveSidebar.RefreshTeachState(); ViewportStage.OnTreeMutated();
        if (!_closed) PostSafetyBanner(_daemonClient?.LastSafetyBanner ?? ShellHost.LastSafetyBanner);
    }
    private CellOperatingMode CurrentOperatingMode => _daemonClient is { IsConnected: true } ? _daemonClient.LastSnapshot.OperatingMode : ShellHost.CurrentMode;
    private async Task OpenSystemManagerAsync() { if (_sysMgr is null && !_closed) { _sysMgr = CreateSystemManagerModal(); try { await _sysMgr.ShowDialog(this); } catch { } finally { _sysMgr = null; } } }
    private bool HandleLauncherTileClick(string r)
    {
        if (r == "cobot/operator") return SelectMainTab(PolyScopeMainTab.Operator);
        if ((r == "cobot/skill-program" && (ShellHost.CurrentRole < HmiUserRole.Expert || CurrentOperatingMode != CellOperatingMode.ManualT1)) || !ShellHost.NavigateTo(r)) return false;
        _mainStageHost.Content = _workspaceHost; if (r == "cobot/robot-model" && _daemonClient is { IsConnected: true }) ModelBackupView.RefreshRobotCatalog(); return true;
    }
    private void ApplyLanguage(string l) { ApplicationLauncher.SetLanguage(l); Title = l == "VI" ? "Giao diện PolyScope X" : "PolyScope X Shell"; }
    private void ApplyMainTab(PolyScopeMainTab tab)
    {
        if (tab == PolyScopeMainTab.Program) { _workspaceHost.Content = PolyScopePanel; ShellHost.NavigateTo("cobot/skill-program"); }
        _mainStageHost.Content = tab switch { PolyScopeMainTab.Application => ApplicationLauncher, PolyScopeMainTab.Program => _workspaceHost, PolyScopeMainTab.Viewport3D => ViewportStage, _ => OperatorView };
    }
    private void ApplySidebarTab(ST t)
    {
        _multitaskBorder.IsVisible = t != ST.None; if (t != ST.Mode) ModeDrawer.ClearSensitiveInputs();
        if (t == ST.Mode) _multitaskHost.Content = ModeDrawer; else if (t == ST.Move) MoveSidebar.ShowIn(_multitaskHost);
        else if (t == ST.Structure) { PolyScopePanel.RefreshStructureSidebar(); _multitaskHost.Content = PolyScopePanel.StructureSidebarView; }
        else if (t != ST.None) ViewportStage.SafetyHub.ShowSidebar(t, _multitaskHost);
    }
    private void ApplyActiveRoute(string r)
    {
        if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(() => ApplyActiveRoute(r)); return; }
        if (_closed) return; ApplicationLauncher.SetActiveRoute(r);
        if (!_routeViews.TryGetValue(r, out var v) && ShellHost.RouteRegistry.TryGetRoute(r, out var d) && d is not null)
            _routeViews[r] = v = ApplicationLauncherView.CreateDynamicRouteView(d, () => _mainStageHost.Content = ApplicationLauncher);
        if (v is not null) _workspaceHost.Content = v;
    }

    protected override void OnClosed(EventArgs e)
    {
        _closed = true; MoveSidebar.OnWindowClosed(); ViewportStage.OnClosed(); PolyScopePanel.UnbindShellContext(); try { _sysMgr?.Close(); } catch { } _sysMgr = null; ModeDrawer.ClearSensitiveInputs(); HeaderBar.ClearSensitiveInputs();
        ShellHost.SafetyBannerUpdated -= _onSafetyBannerUpdated; ShellHost.ActiveRouteChanged -= _onActiveRouteChanged;
        if (_daemonClient is { } dc) { if (_onDaemonTelemetry is not null) dc.TelemetryUpdated -= _onDaemonTelemetry; if (_onDaemonBanner is not null) dc.SafetyBannerChanged -= _onDaemonBanner; if (_onDaemonCapabilities is not null) dc.CapabilitiesUpdated -= _onDaemonCapabilities; if (_onDaemonAuthority is not null) dc.AuthorityChanged -= _onDaemonAuthority; }
        Viewport.Dispose(); base.OnClosed(e);
    }
}
