using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Styling;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Avalonia;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Autonomy;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Flywheel;
using RobotHmi.Studio.Olp;

namespace RobotHmi.Studio.Shell;

/// <summary>
/// Avalonia PC Studio workstation window: F058 safety banner, multi-view Digital Twin OpenGL viewport,
/// CAD-to-Seam OLP tab, AI Skill Composer & Design-Time Human Gate tab, and extensible Replay/Flywheel tabs.
/// </summary>
public sealed class StudioMainWindow : Window
{
    private readonly Border _bannerBar;
    private readonly TextBlock _bannerText, _badgeText, _gateStageText, _frozenShaText, _twinStatusText, _poseHudText;
    private readonly Dictionary<string, ToggleButton> _layerChips = new(StringComparer.Ordinal);
    private readonly Button _trailModeBtn;
    private readonly ComboBox _robotPackagePicker; private readonly ToggleButton _wpAttachToggle;
    private readonly TabControl _tabs;
    private readonly ContentControl _replayTabHost, _flywheelTabHost;
    private readonly Scene3DFrameBuilder _sceneBuilder = new();
    private readonly object _sceneSyncLock = new(), _sessionSync = new();
    private IReadOnlyList<DiscoveredRobotPackageInfo> _discoveredPackages = []; private string? _packagesDir;
    private StudioDaemonSession? _attachedSession;
    private EventHandler<TelemetrySnapshotV11>? _telHandler;
    private EventHandler<SafetyBannerEvaluation>? _banHandler;
    private long _attachEpoch, _twinStatusSeq, _poseHudSeq; private int _daemonSyncBusy;
    private bool _ownsSession, _closed, _suppressAttachToggle;

    public StudioShellHost ShellHost { get; }
    public AvaloniaScene3DViewportControl Viewport { get; }
    public Scene3DViewportOverlayControl ViewportOverlay { get; }
    public CadToSeamOlpWorkflow OlpWorkflow { get; }
    public DigitalTwinSilSyncService DigitalTwinSync { get; }
    public AiSkillComposerAndGateService ComposerGate { get; }
    public SessionReplayPanel ReplayPanel { get; }
    public FlywheelCanaryPanel FlywheelPanel { get; }
    public IReadOnlyDictionary<string, ToggleButton> LayerToggleChips => _layerChips;
    public ComboBox RobotPackagePicker => _robotPackagePicker;
    public IReadOnlyList<DiscoveredRobotPackageInfo> DiscoveredRobotPackages => _discoveredPackages;
    public string DisplayedBanner => _bannerText.Text ?? "";
    public string DisplayedGateStage => _gateStageText.Text ?? "";
    public string DisplayedFrozenSha => _frozenShaText.Text ?? "";
    public string DisplayedTwinStatus => _twinStatusText.Text ?? "";
    public string DisplayedPoseHud => _poseHudText.Text ?? "";
    public string DisplayedTrailModeLabel => _trailModeBtn.Content?.ToString() ?? "";

    public StudioMainWindow(StudioShellHost? host = null, AvaloniaScene3DViewportControl? viewport = null)
    {
        Viewport = viewport ?? new AvaloniaScene3DViewportControl();
        ViewportOverlay = new Scene3DViewportOverlayControl();
        ViewportOverlay.Attach(Viewport);
        ShellHost = host ?? new StudioShellHost();
        OlpWorkflow = new CadToSeamOlpWorkflow(_sceneBuilder, Viewport, _sceneSyncLock);
        DigitalTwinSync = new DigitalTwinSilSyncService(_sceneBuilder, _sceneSyncLock, Viewport);
        ComposerGate = new AiSkillComposerAndGateService();
        ReplayPanel = new SessionReplayPanel();
        FlywheelPanel = new FlywheelCanaryPanel();

        Title = "RobotHmi Studio — Digital Twin OLP, AI Composer & Flywheel (Avalonia .NET 8)";
        Width = 1360; Height = 860; MinWidth = 960; MinHeight = 640;
        RequestedThemeVariant = ThemeVariant.Dark;
        Background = new SolidColorBrush(Color.FromRgb(0x0F, 0x17, 0x2A));
        Foreground = new SolidColorBrush(Color.FromRgb(0xF1, 0xF5, 0xF9));

        _bannerText = new TextBlock { Text = SafetyBannerGuard.UnknownDisconnectedBanner, FontWeight = FontWeight.Bold, FontSize = 14, Foreground = Brushes.White, VerticalAlignment = VerticalAlignment.Center };
        _badgeText = new TextBlock { Text = StudioDaemonSession.BadgeDisconnected, FontWeight = FontWeight.Bold, FontSize = 13, Foreground = Brushes.LightYellow, VerticalAlignment = VerticalAlignment.Center };
        var bRow = new DockPanel(); DockPanel.SetDock(_badgeText, Dock.Right);
        bRow.Children.Add(_badgeText); bRow.Children.Add(_bannerText);
        _bannerBar = new Border { Padding = new Thickness(12, 8), MinHeight = 44, Background = new SolidColorBrush(Color.FromRgb(0x9E, 0x2A, 0x2B)), Child = bRow };

        _gateStageText = new TextBlock { Text = "Gate Stage: Empty (AUTO/EXT BLOCKED)", FontWeight = FontWeight.Bold, Foreground = Brushes.Orange };
        _frozenShaText = new TextBlock { Text = "Frozen SHA-256: NONE", Foreground = Brushes.LightSkyBlue, TextWrapping = TextWrapping.Wrap };
        _twinStatusText = new TextBlock { Text = "Digital Twin SIL: Disconnected | Robot: NONE | Workpiece: NONE", Foreground = Brushes.LightCyan, TextWrapping = TextWrapping.Wrap };

        var olpPanel = new StackPanel
        {
            Spacing = 8, Margin = new Thickness(8),
            Children =
            {
                new TextBlock { Text = "CAD .stl Digital Twin & Multi-Seam / RTCP OLP", FontWeight = FontWeight.Bold, Foreground = Brushes.White },
                _twinStatusText,
                new TextBlock { Text = "Pipeline: Load .stl / cad_display_mesh/1 -> Live FK Digital Twin -> EXTRACT_CAD_WELD_SEAMS -> REVIEW -> PLAN_MULTISEAM_WELD_JOB -> OPTIMIZE_RTCP_WELD_JOB", Foreground = Brushes.LightGray, TextWrapping = TextWrapping.Wrap }
            }
        };

        var composerPanel = new StackPanel
        {
            Spacing = 8, Margin = new Thickness(8),
            Children =
            {
                new TextBlock { Text = "AI/LLM Skill Composer & ADR-010 Design-Time Human Gate", FontWeight = FontWeight.Bold, Foreground = Brushes.White },
                _gateStageText,
                _frozenShaText,
                new TextBlock { Text = "Flow: DRAFT_PROPOSAL (Cấm AUTO/EXT) -> 3D Envelope Preview -> REGISTER -> VERIFY (64 corners) -> 2-Step T1 Expert Freeze SHA-256", Foreground = Brushes.LightGray, TextWrapping = TextWrapping.Wrap }
            }
        };

        _replayTabHost = new ContentControl { Content = ReplayPanel };
        _flywheelTabHost = new ContentControl { Content = FlywheelPanel };

        _tabs = new TabControl
        {
            ItemsSource = new[]
            {
                new TabItem { Header = "CAD OLP", Content = olpPanel },
                new TabItem { Header = "AI Composer Gate", Content = composerPanel },
                new TabItem { Header = "Replay D1..D10", Content = _replayTabHost },
                new TabItem { Header = "Flywheel Canary", Content = _flywheelTabHost }
            }
        };

        var camBar = new WrapPanel { Margin = new Thickness(6, 6, 6, 2) };
        foreach (var (label, preset) in new[] { ("ISO", Scene3DCameraPreset.Perspective), ("Top", Scene3DCameraPreset.TopXY), ("Front", Scene3DCameraPreset.FrontXZ), ("Side", Scene3DCameraPreset.SideYZ), ("TCP", Scene3DCameraPreset.Tcp), ("FIT", Scene3DCameraPreset.Fit) })
        {
            var p = preset;
            var btn = new Button { Content = label, Margin = new Thickness(0, 0, 4, 2), Padding = new Thickness(7, 3) };
            btn.Click += (_, _) => Viewport.SetCameraPreset(p);
            camBar.Children.Add(btn);
        }
        _trailModeBtn = new Button { Content = TrailModeLabel(Viewport.TrailColorMode), Margin = new Thickness(8, 0, 4, 2), Padding = new Thickness(7, 3) };
        _trailModeBtn.Click += (_, _) => CycleTrailColorMode();
        var clrBtn = new Button { Content = "CLR", Margin = new Thickness(0, 0, 4, 2), Padding = new Thickness(7, 3) };
        clrBtn.Click += (_, _) => ClearLiveTrailFromUi();
        camBar.Children.Add(_trailModeBtn); camBar.Children.Add(clrBtn);

        var layerBar = new WrapPanel { Margin = new Thickness(6, 0, 6, 4) };
        foreach (var (k, initOn, setter) in new (string, bool, Action<bool>)[]
        {
            ("Robot", Viewport.ShowRobot, v => Viewport.ShowRobot = v), ("CAD", Viewport.ShowCad, v => Viewport.ShowCad = v), ("Zones", Viewport.ShowZones, v => Viewport.ShowZones = v),
            ("Path", Viewport.ShowPath, v => Viewport.ShowPath = v), ("Env", Viewport.ShowEnvelope, v => Viewport.ShowEnvelope = v), ("Frames", Viewport.ShowFrames, v => Viewport.ShowFrames = v), ("Grid", Viewport.ShowFloorGrid, v => Viewport.ShowFloorGrid = v)
        })
        {
            var act = setter;
            var chip = new ToggleButton { Content = k, IsChecked = initOn, FontSize = 11, Margin = new Thickness(0, 0, 4, 2), Padding = new Thickness(6, 2) };
            chip.IsCheckedChanged += (_, _) => act(chip.IsChecked == true);
            _layerChips[k] = chip; layerBar.Children.Add(chip);
        }

        _robotPackagePicker = new ComboBox { MinWidth = 170, FontSize = 11, Margin = new Thickness(0, 0, 4, 2), PlaceholderText = "Robot package..." };
        var loadRobBtn = new Button { Content = "Load", FontSize = 11, Margin = new Thickness(0, 0, 4, 2), Padding = new Thickness(6, 2) }; loadRobBtn.Click += (_, _) => LoadSelectedRobotPackage(false, true);
        var syncRobBtn = new Button { Content = "Sync Daemon", FontSize = 11, Margin = new Thickness(0, 0, 6, 2), Padding = new Thickness(6, 2) }; syncRobBtn.Click += (_, _) => SyncSelectedRobotPackageAsync();
        _wpAttachToggle = new ToggleButton { Content = "Workpiece: E1", IsChecked = false, FontSize = 11, Margin = new Thickness(0, 0, 4, 2), Padding = new Thickness(6, 2) };
        _wpAttachToggle.IsCheckedChanged += (_, _) => { if (!_suppressAttachToggle) _ = SetWorkpieceAttachmentFromUi(_wpAttachToggle.IsChecked == true ? WorkpieceAttachmentFrame.PositionerFaceplate : WorkpieceAttachmentFrame.WorldBase); };
        var robotBar = new WrapPanel { Margin = new Thickness(6, 0, 6, 4), Children = { _robotPackagePicker, loadRobBtn, syncRobBtn, _wpAttachToggle } };

        _poseHudText = new TextBlock { Text = "TCP: --- | Mode: DISCONNECTED | Weld: DISCONNECTED", FontSize = 11.5, Foreground = Brushes.LightCyan, TextTrimming = TextTrimming.CharacterEllipsis };
        var poseHudBar = new Border { Background = new SolidColorBrush(Color.FromRgb(0x0B, 0x12, 0x20)), BorderBrush = new SolidColorBrush(Color.FromRgb(0x33, 0x41, 0x55)), BorderThickness = new Thickness(0, 1, 0, 0), Padding = new Thickness(8, 4), Child = _poseHudText };
        var topTools = new StackPanel { Children = { camBar, layerBar, robotBar } };
        var vpHost = new Grid { Children = { Viewport, ViewportOverlay } };

        var rightPane = new DockPanel();
        DockPanel.SetDock(topTools, Dock.Top);
        DockPanel.SetDock(poseHudBar, Dock.Bottom);
        rightPane.Children.Add(topTools);
        rightPane.Children.Add(poseHudBar);
        rightPane.Children.Add(vpHost);

        var grid = new Grid { RowDefinitions = new RowDefinitions("Auto,*"), ColumnDefinitions = new ColumnDefinitions("1.1*,1.3*") };
        Grid.SetRow(_bannerBar, 0); Grid.SetColumnSpan(_bannerBar, 2); grid.Children.Add(_bannerBar);
        Grid.SetRow(_tabs, 1); Grid.SetColumn(_tabs, 0); grid.Children.Add(_tabs);
        var vpBorder = new Border { Margin = new Thickness(6), BorderThickness = new Thickness(1), BorderBrush = new SolidColorBrush(Color.FromRgb(0x33, 0x41, 0x55)), Child = rightPane };
        Grid.SetRow(vpBorder, 1); Grid.SetColumn(vpBorder, 1); grid.Children.Add(vpBorder);
        Content = grid;
    }

    public void SetReplayContent(Control content) => _replayTabHost.Content = content;
    public void SetFlywheelContent(Control content) => _flywheelTabHost.Content = content;

    public void CycleTrailColorMode()
    {
        if (_closed) return;
        var next = Viewport.TrailColorMode switch { Scene3DTrailColorMode.ProcessState => Scene3DTrailColorMode.MutedPath, Scene3DTrailColorMode.MutedPath => Scene3DTrailColorMode.SpeedHeatmap, Scene3DTrailColorMode.SpeedHeatmap => Scene3DTrailColorMode.Off, _ => Scene3DTrailColorMode.ProcessState };
        Viewport.TrailColorMode = next;
        string lbl = TrailModeLabel(next);
        if (Dispatcher.UIThread.CheckAccess()) _trailModeBtn.Content = lbl; else Dispatcher.UIThread.Post(() => { if (!_closed) _trailModeBtn.Content = lbl; });
    }

    public void ClearLiveTrailFromUi() { if (!_closed) DigitalTwinSync.ClearLiveTrail(); }
    public void RefreshPoseHudForTelemetry(in TelemetrySnapshotV11 snap) => PostText(_poseHudText, ref _poseHudSeq, BuildPoseHudText(in snap));

    public IReadOnlyList<DiscoveredRobotPackageInfo> ConfigureRobotPackagesDirectory(string packagesDir, string? initialYamlPath = null)
    {
        Dispatcher.UIThread.VerifyAccess(); if (_closed) return [];
        var pkgs = DigitalTwinSilSyncService.DiscoverRobotPackages(packagesDir); string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesDir));
        var prep = !string.IsNullOrWhiteSpace(initialYamlPath) ? DigitalTwinSilSyncService.PrepareRobotPackage(fullRoot, initialYamlPath) : null;
        _packagesDir = fullRoot; _discoveredPackages = pkgs; _robotPackagePicker.ItemsSource = pkgs.Select(p => p.FileName).ToArray();
        if (prep is not null) { CommitRobotPackageForUi(prep, false); _robotPackagePicker.SelectedItem = string.IsNullOrEmpty(Path.GetDirectoryName(initialYamlPath!)) ? pkgs.FirstOrDefault(p => string.Equals(p.FileName, initialYamlPath, StringComparison.OrdinalIgnoreCase))?.FileName : null; }
        else if (pkgs.Count > 0) _robotPackagePicker.SelectedIndex = 0;
        return pkgs;
    }
    public bool SelectRobotPackageByFileName(string yamlFileName, bool syncDaemon = false, bool autoFitCamera = true)
    {
        Dispatcher.UIThread.VerifyAccess(); if (_closed || string.IsNullOrWhiteSpace(_packagesDir) || string.IsNullOrWhiteSpace(yamlFileName)) return false;
        var m = _discoveredPackages.FirstOrDefault(p => string.Equals(p.FileName, yamlFileName, StringComparison.OrdinalIgnoreCase) || string.Equals(p.ModelId, yamlFileName, StringComparison.OrdinalIgnoreCase));
        if (m is null) return false; _robotPackagePicker.SelectedItem = m.FileName; return LoadSelectedRobotPackage(syncDaemon, autoFitCamera);
    }
    public bool LoadSelectedRobotPackage(bool syncDaemon = false, bool autoFitCamera = true)
    {
        Dispatcher.UIThread.VerifyAccess(); if (!TryPrepareSelectedPackage(out var info, out var prep)) return false;
        if (syncDaemon && (!TryGetConnectedSession(out var sess, out long ep) || !FinishSelectModelRpc(sess, ep, sess.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = info.ModelId })))) return false;
        CommitRobotPackageForUi(prep, autoFitCamera); return true;
    }
    private void SyncSelectedRobotPackageAsync()
    {
        if (Interlocked.CompareExchange(ref _daemonSyncBusy, 1, 0) != 0) return;
        int released = 0;
        void ReleaseBusy() { if (Interlocked.Exchange(ref released, 1) == 0) Volatile.Write(ref _daemonSyncBusy, 0); }
        try
        {
            if (!TryPrepareSelectedPackage(out var info, out var prep) || !TryGetConnectedSession(out var sess, out long ep))
            { ReleaseBusy(); return; }
            _ = Task.Run(() =>
            {
                try
                {
                    var res = sess.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = info.ModelId });
                    Dispatcher.UIThread.Post(() => { try { if (FinishSelectModelRpc(sess, ep, res)) CommitRobotPackageForUi(prep, true); } finally { ReleaseBusy(); } });
                }
                catch { ReleaseBusy(); }
            });
        }
        catch { ReleaseBusy(); throw; }
    }
    private bool FinishSelectModelRpc(StudioDaemonSession sess, long ep, StudioCommandResult res)
    {
        if (_closed || Interlocked.Read(ref _attachEpoch) != ep) return false;
        if (sess.IsConnected && res.Ok) return true;
        string detail = res.Ok ? "DISCONNECTED (session lost before commit)" : $"{res.ErrorCode} ({res.Detail})";
        PostText(_twinStatusText, ref _twinStatusSeq, $"Digital Twin SIL ERROR (fail-closed): SELECT_ROBOT_MODEL {detail}", ep);
        return false;
    }
    private bool TryGetConnectedSession(out StudioDaemonSession sess, out long ep) { lock (_sessionSync) { sess = _attachedSession!; ep = Interlocked.Read(ref _attachEpoch); } if (sess is not null && sess.IsConnected) return true; PostText(_twinStatusText, ref _twinStatusSeq, "Digital Twin SIL ERROR (fail-closed): Daemon not connected for SELECT_ROBOT_MODEL."); return false; }
    private bool TryPrepareSelectedPackage(out DiscoveredRobotPackageInfo info, out DigitalTwinSilSyncService.PreparedRobotPackage prep)
    {
        info = null!; prep = null!; if (_closed || string.IsNullOrWhiteSpace(_packagesDir) || _robotPackagePicker.SelectedItem is not string fn || (info = _discoveredPackages.FirstOrDefault(p => string.Equals(p.FileName, fn, StringComparison.Ordinal))!) is null) return false;
        try { prep = DigitalTwinSilSyncService.PrepareRobotPackage(_packagesDir, info.FileName); return true; } catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException or ArgumentException) { PostText(_twinStatusText, ref _twinStatusSeq, $"Digital Twin SIL ERROR (fail-closed): {ex.Message}"); return false; }
    }
    private void CommitRobotPackageForUi(DigitalTwinSilSyncService.PreparedRobotPackage prep, bool autoFitCamera) { DigitalTwinSync.CommitPreparedRobotPackage(prep, (m, prevFk) => { if (!(m.Positioner?.Configured == true || m.ExtDof > m.ExtTrackCount) && OlpWorkflow.WorkpieceAttachmentMode == WorkpieceAttachmentFrame.PositionerFaceplate) _ = OlpWorkflow.SetWorkpieceAttachment(WorkpieceAttachmentFrame.WorldBase, prevFk, m, prevFk is null ? OlpWorkflow.WorkpiecePoseBase : null, syncViewport: false); }); if (autoFitCamera) Viewport.SetCameraPreset(Scene3DCameraPreset.Fit); RefreshLocalTwinUiState(); }
    public bool SetWorkpieceAttachmentFromUi(WorkpieceAttachmentFrame frame) { if (_closed) return false; bool ok; lock (_sceneSyncLock) ok = OlpWorkflow.SetWorkpieceAttachment(frame, DigitalTwinSync.LastFk, DigitalTwinSync.ActiveRobotModel); RefreshLocalTwinUiState(); return ok; }
    internal void RefreshLocalTwinUiState()
    {
        void SyncToggle() { if (_closed) return; _suppressAttachToggle = true; try { _wpAttachToggle.IsChecked = OlpWorkflow.WorkpieceAttachmentMode == WorkpieceAttachmentFrame.PositionerFaceplate; } finally { _suppressAttachToggle = false; } }
        if (Dispatcher.UIThread.CheckAccess()) SyncToggle(); else Dispatcher.UIThread.Post(SyncToggle);
        StudioDaemonSession? sess; long ep; lock (_sessionSync) { sess = _attachedSession; ep = Interlocked.Read(ref _attachEpoch); }
        bool live = sess is not null && sess.IsConnected; var disc = new TelemetrySnapshotV11(IpcCodec.SchemaV11, 0, 0, 0, ConnectionFreshnessState.Disconnected, ShellHost.CurrentMode, null, null, null, null, null, null, null, null, false);
        var snap = live ? sess!.LastSnapshot : disc; string txt = BuildTwinStatusText(in snap); if (live && !sess!.IsConnected) return;
        PostText(_twinStatusText, ref _twinStatusSeq, txt, sess is not null ? ep : null); if (live && !sess!.IsConnected) PostText(_twinStatusText, ref _twinStatusSeq, BuildTwinStatusText(in disc), ep);
    }

    private static string TrailModeLabel(Scene3DTrailColorMode m) => m switch
    { Scene3DTrailColorMode.MutedPath => "PATH", Scene3DTrailColorMode.SpeedHeatmap => "SPEED", Scene3DTrailColorMode.Off => "OFF", _ => "STATE" };

    public void RefreshGateBanner()
    {
        if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(RefreshGateBanner); return; }
        if (_closed) return;
        _gateStageText.Text = $"Gate Stage: {ComposerGate.Stage} ({(ComposerGate.CanExecuteInAutoOrExt ? "AUTO/EXT ELIGIBLE" : "AUTO/EXT BLOCKED")})";
        _frozenShaText.Text = string.IsNullOrEmpty(ComposerGate.FrozenTemplateSha256) ? "Frozen SHA-256: NONE" : $"Frozen SHA-256: {ComposerGate.FrozenTemplateSha256}";
    }

    public void ApplySafetyBanner(SafetyBannerEvaluation eval, string backendBadge)
    {
        if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(() => ApplySafetyBanner(eval, backendBadge)); return; }
        if (_closed) return;
        _bannerText.Text = eval.BannerText;
        _badgeText.Text = backendBadge;
        _bannerBar.Background = eval.State == SafetyBannerState.SafeReady
            ? new SolidColorBrush(Color.FromRgb(0x1B, 0x6B, 0x3A))
            : new SolidColorBrush(Color.FromRgb(0x9E, 0x2A, 0x2B));
    }

    public void AttachDaemonSession(StudioDaemonSession session, bool takeOwnership = false)
    {
        ArgumentNullException.ThrowIfNull(session);
        StudioDaemonSession? prev = null; bool prevOwned = false; long ep;
        lock (_sessionSync)
        {
            if (_closed) { prev = takeOwnership ? session : null; prevOwned = takeOwnership; ep = -1; }
            else
            {
                DetachLocked(out prev, out prevOwned); ep = Interlocked.Increment(ref _attachEpoch);
                _attachedSession = session; _ownsSession = takeOwnership;
                _telHandler = (s, snap) => OnSessionTelemetryUpdated(s, snap, ep); _banHandler = (s, eval) => OnSessionSafetyBannerChanged(s, eval, ep);
                session.TelemetryUpdated += _telHandler; session.SafetyBannerChanged += _banHandler;
            }
        }
        if (prevOwned) prev?.Dispose();
        if (ep < 0) return;
        ApplySafetyBanner(session.LastSafetyBanner, session.BackendDisplayBadge);
        var cur = session.LastSnapshot;
        if (session.IsConnected && cur.Freshness == ConnectionFreshnessState.ConnectedFresh) OnSessionTelemetryUpdated(session, cur, ep);
        else ApplyDisconnectedState(cur.Freshness == ConnectionFreshnessState.StaleTelemetry ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected, !session.IsConnected);
    }

    public void DetachDaemonSession()
    { StudioDaemonSession? prev; bool owned, closed; lock (_sessionSync) { closed = _closed; DetachLocked(out prev, out owned); } if (owned) prev?.Dispose(); if (!closed) ApplyDisconnectedState(ConnectionFreshnessState.Disconnected, true); }

    internal void ReportStartupError(string message) { ApplyDisconnectedState(ConnectionFreshnessState.Disconnected, true); PostText(_twinStatusText, ref _twinStatusSeq, $"Digital Twin SIL ERROR (fail-closed): {message}"); }

    private void DetachLocked(out StudioDaemonSession? prev, out bool owned)
    { prev = _attachedSession; owned = _ownsSession; var th = _telHandler; var bh = _banHandler; _attachedSession = null; _ownsSession = false; _telHandler = null; _banHandler = null; Interlocked.Increment(ref _attachEpoch); if (prev is not null) { if (th is not null) prev.TelemetryUpdated -= th; if (bh is not null) prev.SafetyBannerChanged -= bh; } }

    private void ApplyDisconnectedState(ConnectionFreshnessState fresh, bool updateBanner, long? expectedEpoch = null)
    {
        var disc = new TelemetrySnapshotV11(IpcCodec.SchemaV11, 0, 0, 0, fresh, ShellHost.CurrentMode, null, null, null, null, null, null, null, null, false);
        ShellHost.UpdateTelemetryState(in disc); DigitalTwinSync.NotifyConnectionLost(fresh);
        if (updateBanner) ApplySafetyBanner(new SafetyBannerEvaluation(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, true, "detached"), StudioDaemonSession.BadgeDisconnected);
        PostText(_twinStatusText, ref _twinStatusSeq, BuildTwinStatusText(in disc), expectedEpoch);
        PostText(_poseHudText, ref _poseHudSeq, BuildPoseHudText(in disc, false), expectedEpoch);
    }

    private void OnSessionSafetyBannerChanged(object? sender, SafetyBannerEvaluation eval, long ep)
    {
        if (_closed || Interlocked.Read(ref _attachEpoch) != ep) return;
        if (sender is StudioDaemonSession s) ApplySafetyBanner(eval, s.BackendDisplayBadge);
        if (eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry)
            ApplyDisconnectedState(eval.State == SafetyBannerState.StaleTelemetry ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected, false, ep);
    }

    private void OnSessionTelemetryUpdated(object? sender, TelemetrySnapshotV11 snap, long ep)
    {
        if (_closed || Interlocked.Read(ref _attachEpoch) != ep || (sender is StudioDaemonSession s && !s.IsConnected)) return;
        ShellHost.UpdateTelemetryState(in snap); bool fkOk = DigitalTwinSync.ApplyTelemetry(in snap);
        PostText(_twinStatusText, ref _twinStatusSeq, BuildTwinStatusText(in snap), ep);
        PostText(_poseHudText, ref _poseHudSeq, BuildPoseHudText(in snap, fkOk), ep);
    }

    private void PostText(TextBlock target, ref long seqField, string text, long? expectedEpoch = null)
    {
        if (_closed || (expectedEpoch is { } ee && Interlocked.Read(ref _attachEpoch) != ee)) return;
        long seq = Interlocked.Increment(ref seqField);
        if (Dispatcher.UIThread.CheckAccess()) { if (!_closed && Volatile.Read(ref seqField) == seq && (expectedEpoch is not { } e || Interlocked.Read(ref _attachEpoch) == e)) target.Text = text; }
        else { bool isPose = ReferenceEquals(target, _poseHudText); Dispatcher.UIThread.Post(() => { if (!_closed && (isPose ? Volatile.Read(ref _poseHudSeq) : Volatile.Read(ref _twinStatusSeq)) == seq && (expectedEpoch is not { } e || Interlocked.Read(ref _attachEpoch) == e)) target.Text = text; }); }
    }

    private static bool IsTwinFaultState(string s) => s is "DISCONNECTED" or "STALE" or "UNCONFIGURED" or "NO_JOINTS" or "DOF_MISMATCH" or "INVALID_JOINTS" or "FK_ERROR";

    private string BuildPoseHudText(in TelemetrySnapshotV11 snap, bool? fkApplied = null)
    {
        if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh) return $"TCP: --- | Mode: {snap.Freshness.ToString().ToUpperInvariant()} | Weld: {snap.Freshness.ToString().ToUpperInvariant()}";
        string ws = DigitalTwinSync.LiveWeldState, tcpTxt = "---";
        if ((fkApplied ?? true) && snap.JointPositions is not null && DigitalTwinSync.SyncCount > 0 && !IsTwinFaultState(ws) && DigitalTwinSync.LastFk is { } fk && fk.WorldTcp.P.IsFinite)
            tcpTxt = string.Create(CultureInfo.InvariantCulture, $"X {fk.WorldTcp.P.X:F1} Y {fk.WorldTcp.P.Y:F1} Z {fk.WorldTcp.P.Z:F1} mm");
        else if (DigitalTwinSync.ActiveRobotModel is null && snap.Status?.Configured != false && snap.JointPositions is { } jp && string.Equals(jp.FrameId, "base", StringComparison.Ordinal) && jp.TcpXyzMm is { Length: >= 3 } t && double.IsFinite(t[0] + t[1] + t[2]))
            tcpTxt = string.Create(CultureInfo.InvariantCulture, $"X {t[0]:F1} Y {t[1]:F1} Z {t[2]:F1} mm");
        string weld = DigitalTwinSync.LiveWeldArcOn ? "ARC ON" : (DigitalTwinSync.LiveDryRunActive ? "DRY-RUN" : ws);
        return $"TCP: {tcpTxt} | Mode: {snap.Status?.OperationMode ?? snap.OperatingMode.ToString()} | Weld: {weld}";
    }

    private string BuildTwinStatusText(in TelemetrySnapshotV11 snap)
    {
        string robot = DigitalTwinSync.ActiveRobotModel is { } rm ? (DigitalTwinSync.LoadedRobotLinkMeshCount > 0 ? $"{rm.Name} ({DigitalTwinSync.LoadedRobotLinkMeshCount} STL)" : rm.Name) : "NONE";
        string wpBase = OlpWorkflow.LoadedDisplayMesh?.WorkpieceFrameId ?? (OlpWorkflow.LoadedCadMesh is not null ? "stl" : "NONE");
        string wp = wpBase != "NONE" && OlpWorkflow.WorkpieceAttachmentMode == WorkpieceAttachmentFrame.PositionerFaceplate ? $"{wpBase}[E1]" : wpBase;
        if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh) return $"Digital Twin SIL: {snap.Freshness} | Robot: {robot} | Workpiece: {wp}";
        double err = DigitalTwinSync.LastFkParityErrorMm;
        string errTxt = double.IsFinite(err) ? string.Create(CultureInfo.InvariantCulture, $"{err:F4} mm") : "N/A";
        string weld = DigitalTwinSync.LiveWeldArcOn ? "ARC_ACTIVE" : (DigitalTwinSync.LiveDryRunActive ? "DRY_RUN_ACTIVE" : DigitalTwinSync.LiveWeldState);
        return $"Digital Twin SIL: {snap.Status?.OperationMode ?? snap.OperatingMode.ToString()} | Robot: {robot} | Workpiece: {wp} | Weld: {weld} | FK Parity: {errTxt}";
    }

    protected override void OnClosed(EventArgs e)
    { StudioDaemonSession? prev; bool owned; lock (_sessionSync) { _closed = true; DetachLocked(out prev, out owned); } if (owned) prev?.Dispose(); ViewportOverlay.Detach(); Viewport.Dispose(); base.OnClosed(e); }
}
