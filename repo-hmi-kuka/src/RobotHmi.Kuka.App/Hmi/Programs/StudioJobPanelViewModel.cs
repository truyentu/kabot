using System.IO;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using Microsoft.Win32;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Programs;

/// <summary>
/// KUKA 16:10 Studio Job workspace ViewModel backed by GET_STAGED_WELD_JOB and WeldStudioDisplayMeshLoader (SDK v0.1.4).
/// </summary>
public sealed class StudioJobPanelViewModel : ObservableObject
{
    public const string RouteScreenId = "UI06-STUDIO-JOB-16X10";
    private readonly HmiShellViewModel _shell;
    private readonly KukaStudioJobBridge? _bridge;
    private bool _busy;
    private Task? _inflightRefresh;
    private string _notice = "Connect to controller daemon and press Refresh to inspect staged Studio weld-job/0.1.", _lastUiSyncKey = "";

    public StudioJobPanelViewModel(HmiShellViewModel shell)
    {
        _shell = shell ?? throw new ArgumentNullException(nameof(shell));
        if (shell.Session.Ipc is GenericDaemonIpcAdapter adapter) _bridge = new KukaStudioJobBridge(adapter);
        RefreshCommand = new AsyncRelayCommand(RefreshAsync, () => !_busy);
        LoadDisplayMeshCommand = new AsyncRelayCommand(PromptAndLoadDisplayMeshAsync, () => !_busy);
        ClearDisplayMeshCommand = new RelayCommand(ClearDisplayMesh, () => !_busy && LoadedDisplayMesh is not null);
        StartT1DryRunCommand = new AsyncRelayCommand(() => StartJobAsync(allowT1DryRun: true), () => CanStartT1DryRun);
        StartAutCommand = new AsyncRelayCommand(() => StartJobAsync(allowT1DryRun: false), () => CanStartAut);
    }

    public KukaStudioJobBridge? Bridge => _bridge;
    public StagedWeldJobDto? StagedJob => _bridge?.LastStagedJob;
    public WeldStudioDisplayMeshDto? LoadedDisplayMesh => _bridge?.LoadedDisplayMesh;
    public bool Busy { get => _busy; private set { if (SetProperty(ref _busy, value)) NotifySurface(); } }
    public string Notice { get => _notice; private set => SetProperty(ref _notice, value); }
    public bool IsConnectedFresh => _bridge is { IsLinkFresh: true };
    public string HeaderTitle => "Studio Job (weld-job/0.1) — Single-Controller Handoff";
    public string SourceKindText => StagedJob is { HasStagedJob: true } j ? j.SourceKind : "NONE";
    public string JobIdText => StagedJob is { HasStagedJob: true } j ? j.JobId : "No staged Studio job";
    public string ProducerText => StagedJob is { HasStagedJob: true } j ? $"{(string.IsNullOrWhiteSpace(j.Producer) ? "Unknown" : j.Producer)} {j.ProducerVersion}".Trim() : "—";
    public string WorkpieceFrameText => StagedJob is { HasStagedJob: true } j && !string.IsNullOrWhiteSpace(j.WorkpieceFrameId) ? j.WorkpieceFrameId : "—";
    public string RobotTcpText => StagedJob is { HasStagedJob: true } j ? $"{j.RobotPackageId} / {j.TcpId}" : "—";
    public string SegmentsText => StagedJob is { HasStagedJob: true } j ? $"{j.TotalSegments} total ({j.WeldSegments} weld, {j.TorchPathCount} pts)" : "0";
    public string SeamsSummaryText => StagedJob is { HasStagedJob: true } j ? $"{j.Seams.Count} overlay seams ({j.AcceptedSeamCount} accepted){(j.GeometryTruncated ? " [TRUNC]" : "")}" : "0 seams";
    public string PreflightText => StagedJob is not { HasStagedJob: true } j ? "NO STAGED JOB" : j.ControllerPreflightVerified ? $"VERIFIED ({j.JobState} · {j.RunnerState})" : $"BLOCKED ({j.JobState} · {j.RunnerState})";
    public string RecipeText => StagedJob is { } j ? (j.RecipeConfigured ? $"READY ({j.ActiveRecipeId})" : "MISSING RECIPE (Configure before Start)") : "UNKNOWN";
    public string ContentHashText => StagedJob is { HasStagedJob: true } j && !string.IsNullOrWhiteSpace(j.ContentHash) ? j.ContentHash : "—";
    public string DisplayMeshText => LoadedDisplayMesh is { } m
        ? $"{m.WorkpieceFrameId} · {m.TriangleCount} tris · sha256:{(m.StlSha256 is { Length: >= 12 } s ? s[..12] : m.StlSha256 ?? "")}..."
        : "None (Optional weldstudio.cad_display_mesh/1)";

    private bool HasStartPreconditions(bool allowT1DryRun) =>
        IsConnectedFresh && StagedJob is { HasStagedJob: true, ControllerPreflightVerified: true, RecipeConfigured: true } &&
        _shell.TechPackHost.CurrentMode == (allowT1DryRun ? CellOperatingMode.ManualT1 : CellOperatingMode.Auto) &&
        _shell.TechPackHost.LastSafetyBanner.State == SafetyBannerState.SafeReady && !_shell.TechPackHost.LastSafetyBanner.MotionLocked &&
        !_shell.Menu.IsOpen && _shell.Popup == null && !_shell.Jog.HasIntent && !_shell.IsCellSetupLocked;

    public bool CanStartT1DryRun => !_busy && HasStartPreconditions(allowT1DryRun: true);
    public bool IsTransactionalDryRunOnly => _bridge is { IsTransactionalDryRunOnly: true };
    public bool CanStartAut => !_busy && !IsTransactionalDryRunOnly && HasStartPreconditions(allowT1DryRun: false);
    public IAsyncRelayCommand RefreshCommand { get; }
    public IAsyncRelayCommand LoadDisplayMeshCommand { get; }
    public IRelayCommand ClearDisplayMeshCommand { get; }
    public IAsyncRelayCommand StartT1DryRunCommand { get; }
    public IAsyncRelayCommand StartAutCommand { get; }
    public IRelayCommand CloseWorkspaceCommand => _shell.CloseWorkspaceCommand;

    public void OpenPage() { if (!_busy) _ = RefreshAsync(); }

    public Task RefreshAsync()
    {
        if (_inflightRefresh is { IsCompleted: false } active) return active;
        if (_busy) return Task.CompletedTask;
        return _inflightRefresh = RefreshCoreAsync();
    }

    private async Task RefreshCoreAsync()
    {
        if (_bridge is null) { Notice = "IPC adapter unavailable (standalone CoreSim daemon required)."; NotifySurface(); return; }
        Busy = true;
        try
        {
            var dto = await Task.Run(() => _bridge.RefreshStagedWeldJob());
            SyncOverlayToSceneBeforeTick();
            Notice = dto is null ? $"Failed to read GET_STAGED_WELD_JOB ({_bridge.LastError})."
                : dto.HasStagedJob ? $"Staged job '{dto.JobId}' synced ({dto.Seams.Count} seams, preflight={(dto.ControllerPreflightVerified ? "VERIFIED" : "BLOCKED")})."
                : "Controller connected — no staged Studio weld job currently loaded.";
            NotifySurface();
        }
        catch (Exception ex) { Notice = $"Studio Job refresh failed: {ex.Message}"; NotifySurface(); }
        finally { _inflightRefresh = null; Busy = false; }
    }

    public bool LoadDisplayMeshFromFile(string manifestFullPath)
    {
        if (_busy || _bridge is null || string.IsNullOrWhiteSpace(manifestFullPath)) return false;
        try
        {
            string full = Path.GetFullPath(manifestFullPath);
            var dto = _bridge.LoadWorkpieceDisplayMesh(Path.GetDirectoryName(full) ?? "", Path.GetFileName(full));
            SyncOverlayToSceneBeforeTick();
            Notice = $"Loaded CAD display mesh '{dto.WorkpieceFrameId}' ({dto.TriangleCount} tris, SHA-256 verified).";
            NotifySurface(); return true;
        }
        catch (Exception ex) { Notice = $"CAD Display Mesh rejected (fail-closed): {ex.Message}"; NotifySurface(); return false; }
    }

    public async Task<bool> LoadDisplayMeshFromFileAsync(string manifestFullPath)
    {
        if (_busy || _bridge is null || string.IsNullOrWhiteSpace(manifestFullPath)) return false;
        Busy = true;
        try
        {
            string full = Path.GetFullPath(manifestFullPath), dir = Path.GetDirectoryName(full) ?? "", file = Path.GetFileName(full);
            var dto = await Task.Run(() => _bridge.LoadWorkpieceDisplayMesh(dir, file));
            SyncOverlayToSceneBeforeTick();
            Notice = $"Loaded CAD display mesh '{dto.WorkpieceFrameId}' ({dto.TriangleCount} tris, SHA-256 verified).";
            NotifySurface(); return true;
        }
        catch (Exception ex) { Notice = $"CAD Display Mesh rejected (fail-closed): {ex.Message}"; NotifySurface(); return false; }
        finally { Busy = false; }
    }

    public void ClearDisplayMesh()
    {
        if (_busy) return;
        _bridge?.ClearWorkpieceDisplayMesh(); SyncOverlayToSceneBeforeTick();
        Notice = "Cleared optional CAD workpiece display mesh from 3D Twin."; NotifySurface();
    }

    public void SyncOverlayToSceneBeforeTick()
    {
        _bridge?.ApplyOverlayToScene(_shell.TechPackHost, _shell.CadMultiSeamPack, _shell.TechPackHost.ViewportAdapter as HelixScene3DViewportAdapter);
    }

    public void SyncUiAfterTick()
    {
        var j = StagedJob; var m = LoadedDisplayMesh;
        string key = $"{IsConnectedFresh}|{_busy}|{j?.JobId}|{j?.JobState}|{j?.RunnerState}|{j?.ControllerPreflightVerified}|{j?.RecipeConfigured}|{j?.ActiveRecipeId}|{j?.Seams.Count}|{m?.StlSha256}|{CanStartT1DryRun}|{CanStartAut}|{IsTransactionalDryRunOnly}|{_bridge?.ActiveBindingKey8Summary}|{_bridge?.LastError}";
        if (string.Equals(key, _lastUiSyncKey, StringComparison.Ordinal)) return;
        NotifySurface(key);
    }

    public void SyncOverlayFromShell() { SyncOverlayToSceneBeforeTick(); SyncUiAfterTick(); }

    private async Task PromptAndLoadDisplayMeshAsync()
    {
        if (_busy) return;
        var dlg = new OpenFileDialog { Title = "Select weldstudio.cad_display_mesh/1 JSON manifest", Filter = "CAD Display Mesh Manifest (*.json)|*.json|All Files (*.*)|*.*", CheckFileExists = true };
        if (dlg.ShowDialog() == true) _ = await LoadDisplayMeshFromFileAsync(dlg.FileName);
    }

    private async Task StartJobAsync(bool allowT1DryRun)
    {
        if (_busy || _bridge is null) return;
        Busy = true;
        try
        {
            await _shell.Jog.StopAsync();
            if (!HasStartPreconditions(allowT1DryRun)) { Notice = "Start blocked: safety, mode, overlay, or staged job preconditions not met."; NotifySurface(); return; }
            var (ok, detail) = await Task.Run(() => { bool s = _bridge.StartStagedWeldJob(allowT1DryRun, out string d); return (s, d); });
            Notice = ok ? $"{(allowT1DryRun ? "T1 Dry-Run" : "AUT")} started on controller ({detail})." : $"Start rejected by controller: {detail}";
            _ = await Task.Run(() => _bridge.RefreshStagedWeldJob());
            SyncOverlayToSceneBeforeTick(); NotifySurface();
        }
        catch (Exception ex) { Notice = $"Start failed (fail-closed): {ex.Message}"; NotifySurface(); }
        finally { Busy = false; }
    }

    private void NotifySurface(string? uiSyncKey = null)
    {
        _lastUiSyncKey = uiSyncKey ?? ""; OnPropertyChanged(string.Empty);
        RefreshCommand.NotifyCanExecuteChanged(); LoadDisplayMeshCommand.NotifyCanExecuteChanged();
        ClearDisplayMeshCommand.NotifyCanExecuteChanged(); StartT1DryRunCommand.NotifyCanExecuteChanged(); StartAutCommand.NotifyCanExecuteChanged();
    }
}
