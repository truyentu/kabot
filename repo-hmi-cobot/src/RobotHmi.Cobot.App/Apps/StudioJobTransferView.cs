using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using M = RobotHmi.Protocol.CellOperatingMode;
using R = RobotHmi.Abstractions.HmiUserRole;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;

namespace RobotHmi.Cobot.Apps;

/// <summary>
/// PolyScope X Studio Weld Job workspace (weld-job/0.1 + optional weldstudio.cad_display_mesh/1, ADR-013 / SDK v0.1.4).
/// Accessible in both ManualT1 and AUTO via HeaderBar.StudioJobButton; enforces F058 clearing and 20 Hz UI dedup.
/// </summary>
public sealed class StudioJobTransferView : UserControl
{
    public const string RouteId = "cobot/studio-job";
    private readonly CobotStudioJobBridge? _bridge;
    private readonly CobotShellHost _shellHost;
    private readonly AvaloniaOpenGlViewportAdapter? _mainViewport;
    private readonly Func<AvaloniaOpenGlViewportAdapter?>? _getCompactViewport;
    private readonly Dictionary<string, TextBlock> _vals = new(StringComparer.Ordinal);
    private readonly TextBlock _noticeText;
    private readonly TextBox _manifestBox;
    private bool _busy, _connected, _autExtEnabled;
    private M _mode = M.ManualT1;
    private SafetyBannerEvaluation _banner;
    private Task? _inflightRefresh;
    private string _notice = "Connect to controller daemon and press Refresh to inspect staged Studio weld-job/0.1.", _lastUiSyncKey = "";

    public StudioJobTransferView(
        CobotStudioJobBridge? bridge, CobotShellHost shellHost,
        AvaloniaOpenGlViewportAdapter? mainViewport, Func<AvaloniaOpenGlViewportAdapter?>? getCompactViewport = null)
    {
        _bridge = bridge; _shellHost = shellHost ?? throw new ArgumentNullException(nameof(shellHost));
        _mainViewport = mainViewport; _getCompactViewport = getCompactViewport; _banner = shellHost.LastSafetyBanner;

        RefreshButton = U.Btn("StudioJobRefreshBtn", "Refresh Job", 136, 48, () => _ = RefreshAsync(), T.AccentBlue, Brushes.White);
        BrowseMeshButton = U.Btn("StudioJobBrowseMeshBtn", "Browse JSON...", 136, 48, () => _ = BrowseAndLoadMeshAsync());
        LoadMeshButton = U.Btn("StudioJobLoadMeshBtn", "Load CAD Mesh", 140, 48, () => _ = LoadDisplayMeshFromFileAsync((_manifestBox!.Text ?? "").Trim()));
        ClearMeshButton = U.Btn("StudioJobClearMeshBtn", "Clear Mesh", 118, 48, ClearDisplayMesh);
        StartT1DryRunButton = U.Btn("StudioJobDryRunBtn", "Dry-Run (T1)", 142, 48, () => _ = StartJobAsync(allowT1DryRun: true), T.WarningAmber, Brushes.White);
        StartAutButton = U.Btn("StudioJobStartAutBtn", "Start (AUT)", 136, 48, () => _ = StartJobAsync(allowT1DryRun: false), T.SafeGreen, Brushes.White);
        _manifestBox = U.Box("StudioJobManifestPathBox", "Optional weldstudio.cad_display_mesh/1 manifest .json path...", 460);
        _noticeText = T.MakeText(_notice, 12, T.TextPrimary, FontWeight.SemiBold, wrap: true);

        var grid = new Grid { ColumnDefinitions = new("180,*") };
        string[] labels = ["Source Kind", "Job ID", "Producer", "Workpiece Frame", "Robot / TCP", "Segments", "3D Seam Overlay", "Controller Preflight", "Weld Recipe", "Content Hash", "CAD Display Mesh"];
        for (int i = 0; i < labels.Length; i++)
        {
            grid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var lbl = T.MakeText(labels[i] + ":", 12, T.TextMuted, FontWeight.Bold); lbl.Margin = new(0, 3, 10, 3);
            var val = U.Mono("—", T.TextPrimary, 12); val.Margin = new(0, 3, 0, 3);
            Grid.SetRow(lbl, i); Grid.SetColumn(lbl, 0); Grid.SetRow(val, i); Grid.SetColumn(val, 1);
            grid.Children.Add(lbl); grid.Children.Add(val); _vals[labels[i]] = val;
        }
        var actions = new WrapPanel { Orientation = Orientation.Horizontal };
        foreach (var b in new[] { RefreshButton, LoadMeshButton, BrowseMeshButton, ClearMeshButton, StartT1DryRunButton, StartAutButton })
        { b.Margin = new(0, 0, 8, 6); actions.Children.Add(b); }

        var body = U.Col(10,
            U.Card(U.Col(6, U.H("Studio Job (weld-job/0.1) — Single-Controller Handoff", 15), grid)),
            U.Card(U.Col(6, U.H("Optional CAD Display Mesh (weldstudio.cad_display_mesh/1)", 13), _manifestBox, actions)),
            U.Card(_noticeText, T.AccentBlueTint, T.AccentBlue));
        body.Margin = new(14);
        Content = new ScrollViewer { Name = "StudioJobTransferScroll", Background = T.CanvasBg, Content = body };
        RefreshUiControls();
    }

    public static StudioJobTransferView Mount(OmniCoreMainWindow w, CobotDaemonClient? dc, Dictionary<string, Control> rv, Action<Control> showWs, Action backToHome)
    {
        var bridge = dc is not null ? new CobotStudioJobBridge(dc) : null;
        var view = new StudioJobTransferView(bridge, w.ShellHost, w.Viewport, () => w.OperatorView?.CompactViewport);
        var wrapped = U.WrapWithBackBar("Studio Weld Job (weld-job/0.1)", view, backToHome);
        rv[RouteId] = wrapped;
        w.ShellHost.SetStudioOverlayHooks(
            beforeFreshTick: () => bridge?.ApplyOverlayToScene(w.ShellHost, w.Viewport, w.OperatorView?.CompactViewport),
            onInvalidated: () => bridge?.ClearOnDisconnectOrStale(w.ShellHost));
        EventHandler onOpen = (_, _) => { if (w.ShellHost.NavigateTo(RouteId)) { showWs(wrapped); if (dc is { IsConnected: true }) _ = view.RefreshAsync(); } };
        EventHandler onDisc = (_, _) => bridge?.ClearOnDisconnectOrStale(w.ShellHost);
        EventHandler? onClosed = null;
        onClosed = (_, _) => { w.HeaderBar.StudioJobRequested -= onOpen; w.HeaderBar.SafeDisconnectRequested -= onDisc; w.Closed -= onClosed; w.ShellHost.SetStudioOverlayHooks(null, null); };
        w.HeaderBar.StudioJobRequested += onOpen; w.HeaderBar.SafeDisconnectRequested += onDisc; w.Closed += onClosed;
        return view;
    }

    public CobotStudioJobBridge? Bridge => _bridge;
    public StagedWeldJobDto? StagedJob => _bridge?.LastStagedJob;
    public WeldStudioDisplayMeshDto? LoadedDisplayMesh => _bridge?.LoadedDisplayMesh;
    public bool Busy => _busy;
    public string Notice => _notice;
    public bool IsConnectedFresh => _connected && _bridge is { IsLinkFresh: true };
    public TextBox ManifestPathBox => _manifestBox;
    public Button RefreshButton { get; } public Button BrowseMeshButton { get; } public Button LoadMeshButton { get; }
    public Button ClearMeshButton { get; } public Button StartT1DryRunButton { get; } public Button StartAutButton { get; }
    public string DisplayedJobId => _vals["Job ID"].Text ?? "";
    public string DisplayedPreflight => _vals["Controller Preflight"].Text ?? "";
    public string DisplayedRecipe => _vals["Weld Recipe"].Text ?? "";
    public string DisplayedSeamsSummary => _vals["3D Seam Overlay"].Text ?? "";
    public string DisplayedDisplayMesh => _vals["CAD Display Mesh"].Text ?? "";
    public event EventHandler? UiStateRefreshed;

    private bool HasStartPreconditions(bool allowT1DryRun) =>
        IsConnectedFresh && StagedJob is { HasStagedJob: true, ControllerPreflightVerified: true, RecipeConfigured: true } &&
        (allowT1DryRun ? _mode == M.ManualT1 : (_mode == M.Auto && !_autExtEnabled)) &&
        _banner.State == SafetyBannerState.SafeReady && !_banner.MotionLocked;

    public bool CanStartT1DryRun => !_busy && HasStartPreconditions(allowT1DryRun: true);
    public bool CanStartAut => !_busy && HasStartPreconditions(allowT1DryRun: false);

    public void OnTele(in TelemetrySnapshotV11 s, CobotDaemonClient? dc)
    {
        bool ok = dc is { IsConnected: true } && s.Freshness == ConnectionFreshnessState.ConnectedFresh;
        ApplyLiveState(dc?.LastSafetyBanner ?? _shellHost.LastSafetyBanner, ok ? s.OperatingMode : _shellHost.CurrentMode, _shellHost.CurrentRole, ok, in s);
    }

    public void ApplyLiveState(SafetyBannerEvaluation eval, M mode, R role, bool connected, in TelemetrySnapshotV11 snap)
    {
        _banner = eval; _mode = mode; _connected = connected && snap.Freshness == ConnectionFreshnessState.ConnectedFresh;
        _autExtEnabled = _connected && snap.Wave7 is { Configured: true, AutExtEnabled: true };
        if (!_connected || eval.State is SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry)
            _bridge?.ClearOnDisconnectOrStale(_shellHost);
        var j = StagedJob; var m = LoadedDisplayMesh;
        string key = $"{IsConnectedFresh}|{_busy}|{mode}|{_autExtEnabled}|{eval.State}|{eval.MotionLocked}|{j?.JobId}|{j?.JobState}|{j?.RunnerState}|{j?.ControllerPreflightVerified}|{j?.RecipeConfigured}|{j?.ActiveRecipeId}|{j?.Seams.Count}|{m?.StlSha256}|{_bridge?.LastError}";
        if (string.Equals(key, _lastUiSyncKey, StringComparison.Ordinal)) return;
        RefreshUiControls(key);
    }

    public Task RefreshAsync()
    {
        if (_inflightRefresh is { IsCompleted: false } active) return active;
        if (_busy) return Task.CompletedTask;
        return _inflightRefresh = RefreshCoreAsync();
    }

    private async Task RefreshCoreAsync()
    {
        if (_bridge is null) { _notice = "Daemon client unavailable (standalone controller daemon required)."; RefreshUiControls(); return; }
        _busy = true; RefreshUiControls();
        try
        {
            string modelName = _shellHost.ActiveRobotModel?.Name ?? "";
            var dto = await Task.Run(() => _bridge.RefreshStagedWeldJob(modelName));
            SyncOverlayToScene();
            _notice = dto is null ? $"Failed to read GET_STAGED_WELD_JOB ({_bridge.LastError})."
                : dto.HasStagedJob ? $"Staged job '{dto.JobId}' synced ({dto.Seams.Count} seams, preflight={(dto.ControllerPreflightVerified ? "VERIFIED" : "BLOCKED")})."
                : "Controller connected — no staged Studio weld job currently loaded.";
        }
        catch (Exception ex) { _notice = $"Studio Job refresh failed: {ex.Message}"; }
        finally { _inflightRefresh = null; _busy = false; RefreshUiControls(); }
    }

    public bool LoadDisplayMeshFromFile(string manifestFullPath)
    {
        if (_busy || _bridge is null || string.IsNullOrWhiteSpace(manifestFullPath)) return false;
        if (!_bridge.IsLinkFresh) { _notice = "OFFLINE_F058: Connect to controller daemon before loading CAD display mesh."; RefreshUiControls(); return false; }
        try
        {
            string full = Path.GetFullPath(manifestFullPath);
            var dto = _bridge.LoadWorkpieceDisplayMesh(Path.GetDirectoryName(full) ?? "", Path.GetFileName(full), activeModelName: _shellHost.ActiveRobotModel?.Name);
            SyncOverlayToScene();
            if (_bridge.LoadedDisplayMesh is null) { _notice = "OFFLINE_F058: Link lost while attaching CAD display mesh."; RefreshUiControls(); return false; }
            _notice = $"Loaded CAD display mesh '{dto.WorkpieceFrameId}' ({dto.TriangleCount} tris, SHA-256 verified).";
            RefreshUiControls(); return true;
        }
        catch (Exception ex) { _notice = $"CAD Display Mesh rejected (fail-closed): {ex.Message}"; RefreshUiControls(); return false; }
    }

    public async Task<bool> LoadDisplayMeshFromFileAsync(string manifestFullPath)
    {
        if (_busy || _bridge is null || string.IsNullOrWhiteSpace(manifestFullPath)) return false;
        if (!_bridge.IsLinkFresh) { _notice = "OFFLINE_F058: Connect to controller daemon before loading CAD display mesh."; RefreshUiControls(); return false; }
        _busy = true; RefreshUiControls();
        try
        {
            string full = Path.GetFullPath(manifestFullPath), dir = Path.GetDirectoryName(full) ?? "", file = Path.GetFileName(full);
            string modelName = _shellHost.ActiveRobotModel?.Name ?? "";
            var dto = await Task.Run(() => _bridge.LoadWorkpieceDisplayMesh(dir, file, activeModelName: modelName));
            SyncOverlayToScene();
            if (_bridge.LoadedDisplayMesh is null) { _notice = "OFFLINE_F058: Link lost while attaching CAD display mesh."; return false; }
            _notice = $"Loaded CAD display mesh '{dto.WorkpieceFrameId}' ({dto.TriangleCount} tris, SHA-256 verified).";
            return true;
        }
        catch (Exception ex) { _notice = $"CAD Display Mesh rejected (fail-closed): {ex.Message}"; return false; }
        finally { _busy = false; RefreshUiControls(); }
    }

    public void ClearDisplayMesh()
    {
        if (_busy) return;
        _bridge?.ClearWorkpieceDisplayMesh(); SyncOverlayToScene();
        _notice = "Cleared optional CAD workpiece display mesh from 3D Twin."; RefreshUiControls();
    }

    public async Task<bool> StartJobAsync(bool allowT1DryRun)
    {
        if (_busy || _bridge is null) return false;
        _busy = true; RefreshUiControls();
        try
        {
            if (!HasStartPreconditions(allowT1DryRun))
            { _notice = "Start blocked: safety, mode, or staged job preconditions not met."; return false; }
            string modelName = _shellHost.ActiveRobotModel?.Name ?? "";
            var (ok, detail) = await Task.Run(() => { bool s = _bridge.StartStagedWeldJob(allowT1DryRun, out string d, modelName); return (s, d); });
            _notice = ok ? $"{(allowT1DryRun ? "T1 Dry-Run" : "AUT")} started on controller ({detail})." : $"Start rejected by controller: {detail}";
            if (ok) _ = await Task.Run(() => _bridge.RefreshStagedWeldJob(modelName));
            SyncOverlayToScene();
            return ok;
        }
        catch (Exception ex) { _notice = $"Start failed (fail-closed): {ex.Message}"; return false; }
        finally { _busy = false; RefreshUiControls(); }
    }

    public void SyncOverlayToScene() =>
        _bridge?.ApplyOverlayToScene(_shellHost, _mainViewport, _getCompactViewport?.Invoke());

    private async Task BrowseAndLoadMeshAsync()
    {
        if (_busy || !IsConnectedFresh) return;
        _busy = true; RefreshUiControls();
        string? local = null;
        try
        {
            var sp = TopLevel.GetTopLevel(this)?.StorageProvider;
            if (sp is null) return;
            var files = await sp.OpenFilePickerAsync(new FilePickerOpenOptions
            {
                Title = "Select weldstudio.cad_display_mesh/1 JSON manifest",
                AllowMultiple = false,
                FileTypeFilter = [new FilePickerFileType("CAD Display Mesh Manifest") { Patterns = ["*.json"] }]
            });
            local = files.FirstOrDefault()?.TryGetLocalPath();
            if (!string.IsNullOrWhiteSpace(local)) _manifestBox.Text = local;
        }
        catch (Exception ex) { _notice = $"File picker error: {ex.Message}"; }
        finally { _busy = false; RefreshUiControls(); }
        if (!string.IsNullOrWhiteSpace(local)) _ = await LoadDisplayMeshFromFileAsync(local);
    }

    private void RefreshUiControls(string? uiSyncKey = null)
    {
        _lastUiSyncKey = uiSyncKey ?? "";
        void Apply()
        {
            var j = StagedJob; var m = LoadedDisplayMesh;
            _vals["Source Kind"].Text = j is { HasStagedJob: true } ? j.SourceKind : "NONE";
            _vals["Job ID"].Text = j is { HasStagedJob: true } ? j.JobId : "No staged Studio job";
            _vals["Producer"].Text = j is { HasStagedJob: true } ? $"{(string.IsNullOrWhiteSpace(j.Producer) ? "Unknown" : j.Producer)} {j.ProducerVersion}".Trim() : "—";
            _vals["Workpiece Frame"].Text = j is { HasStagedJob: true } && !string.IsNullOrWhiteSpace(j.WorkpieceFrameId) ? j.WorkpieceFrameId : "—";
            _vals["Robot / TCP"].Text = j is { HasStagedJob: true } ? $"{j.RobotPackageId} / {j.TcpId}" : "—";
            _vals["Segments"].Text = j is { HasStagedJob: true } ? $"{j.TotalSegments} total ({j.WeldSegments} weld, {j.TorchPathCount} pts)" : "0";
            _vals["3D Seam Overlay"].Text = j is { HasStagedJob: true } ? $"{j.Seams.Count} overlay seams ({j.AcceptedSeamCount} accepted){(j.GeometryTruncated ? " [TRUNC]" : "")}" : "0 seams";
            _vals["Controller Preflight"].Text = j is not { HasStagedJob: true } ? "NO STAGED JOB" : j.ControllerPreflightVerified ? $"VERIFIED ({j.JobState} · {j.RunnerState})" : $"BLOCKED ({j.JobState} · {j.RunnerState})";
            _vals["Weld Recipe"].Text = j is not null ? (j.RecipeConfigured ? $"READY ({j.ActiveRecipeId})" : "MISSING RECIPE (Configure before Start)") : "UNKNOWN";
            _vals["Content Hash"].Text = j is { HasStagedJob: true } && !string.IsNullOrWhiteSpace(j.ContentHash) ? j.ContentHash : "—";
            _vals["CAD Display Mesh"].Text = m is not null
                ? $"{m.WorkpieceFrameId} · {m.TriangleCount} tris · sha256:{(m.StlSha256 is { Length: >= 12 } s ? s[..12] : m.StlSha256 ?? "")}..."
                : "None (Optional weldstudio.cad_display_mesh/1)";
            _noticeText.Text = _notice;
            RefreshButton.IsEnabled = !_busy; BrowseMeshButton.IsEnabled = !_busy && IsConnectedFresh;
            LoadMeshButton.IsEnabled = !_busy && IsConnectedFresh; ClearMeshButton.IsEnabled = !_busy && m is not null;
            StartT1DryRunButton.IsEnabled = CanStartT1DryRun; StartAutButton.IsEnabled = CanStartAut;
            UiStateRefreshed?.Invoke(this, EventArgs.Empty);
        }
        if (Dispatcher.UIThread.CheckAccess()) Apply(); else Dispatcher.UIThread.Post(Apply);
    }
}
