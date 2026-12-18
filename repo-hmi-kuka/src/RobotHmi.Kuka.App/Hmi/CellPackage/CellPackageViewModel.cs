using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Shell;
using RobotHmi.Abstractions;
using RobotHmi.Scene3D.Core;
namespace RobotController.UI.Hmi.CellPackage;
public sealed record RobotPackageCardItem(
    string ModelId, string RobotName, string Brand, string FileName, int ArmDof, int ExtDof,
    bool HasPositioner, int VisualMeshCount, bool IsApplied, bool IsDraft, string DetailLine);
public sealed record CellSoftkeyItem(string Label, string Action, bool Accent, bool Enabled);
public sealed class CellPackageViewModel : ObservableObject, IDisposable
{
    private readonly HmiShellViewModel _shell;
    private string _appliedModelId = "", _draftModelId = "", _notice = "", _lastSyncKey = "";
    private bool _busy, _hasUserDraft;
    public CellPackageViewModel(HmiShellViewModel shell)
    {
        _shell = shell;
        _shell.RobotVisualSync.RobotPackageLoaded += OnRobotPackageLoaded;
        _shell.Twin3dStateChanged += OnTwin3dChanged;
        SelectDraftRobotCommand = new RelayCommand<string>(SelectDraftRobot, id => !_busy && !string.IsNullOrWhiteSpace(id));
        RefreshCatalogCommand = new RelayCommand(RefreshCatalog, () => !_busy);
        ToggleStlCommand = new RelayCommand(ToggleStl, () => !_busy);
        ApplySimCommand = new AsyncRelayCommand(ApplySimAsync, () => CanApplySim);
        StopProgramCommand = new AsyncRelayCommand(() => _shell.Programs.StopCommand.ExecuteAsync(null));
        SoftkeyCommand = new AsyncRelayCommand<string>(ExecuteSoftkeyAsync);
        SyncFromCatalogAndRuntime();
    }
    public bool Busy { get => _busy; private set { if (SetProperty(ref _busy, value)) NotifySurface(); } }
    public string Notice { get => _notice; private set => SetProperty(ref _notice, value); }
    public string AppliedModelId => _appliedModelId;
    public string DraftModelId => _draftModelId;
    public bool IsCommissioned => !string.IsNullOrWhiteSpace(_appliedModelId);
    public int AppliedRevision => Math.Max(IsCommissioned ? 1 : 0, _shell.RobotVisualSync.AppliedRevision);
    public string AppliedRevisionBadge => IsCommissioned ? $"APPLIED r{AppliedRevision}" : "UNCOMMISSIONED";
    public string HeaderTitle => "Start-up — Cell & Robot Package";
    public string ActiveDisplayValue => IsCommissioned ? _appliedModelId : "UNCOMMISSIONED · NO ROBOT MODEL";
    public string DraftDisplayValue => string.IsNullOrWhiteSpace(_draftModelId) ? "—" : _draftModelId;
    public bool StlVisualsEnabled => _shell.RobotVisualSync.StlVisualsEnabled;
    public string StlSoftkeyLabel => StlVisualsEnabled ? "STL: ON" : "STL: OFF";
    public string TwinSoftkeyLabel => _shell.Twin3dOpen ? "3D: ON" : "3D: OFF";
    public bool IsConnectedFresh => _shell.Session.Runtime.Fresh && _shell.Session.Runtime.Facts is not null;
    public bool IsExecutionIdle => IsConnectedFresh && _shell.Session.Runtime.Facts is { } f &&
        f.GetProperty("execution_state").GetString() == "IDLE" && !f.GetProperty("worker_active").GetBoolean();
    public bool IsSafetyFaulted =>
        (_shell.Session.Ipc is GenericDaemonIpcAdapter ad && ad.LastSafetyBanner.State == SafetyBannerState.FaultOrEstop) ||
        _shell.TechPackHost.LastSafetyBanner.State == SafetyBannerState.FaultOrEstop;
    public bool CanWriteCell => !_busy && IsConnectedFresh && IsExecutionIdle && !IsSafetyFaulted;
    public bool IsWriteLocked => !CanWriteCell;
    public bool CanApplySim => CanWriteCell && !string.IsNullOrWhiteSpace(_draftModelId);
    public string WriteLockReason =>
        _busy ? "Applying robot model to daemon..." :
        !IsConnectedFresh ? "Write Locked while OFFLINE (F058)." :
        IsSafetyFaulted ? "Write Locked while E-STOP / Safety Fault is active." :
        !IsExecutionIdle ? "Write Locked while Program is RUNNING / Not IDLE." : "";
    public string InlineStripLeft => $"Visual Meshes: {(StlVisualsEnabled ? $"STL ON ({_shell.RobotVisualSync.LoadedRobotLinkMeshCount} meshes)" : "STL OFF (Primitive)")}";
    public string InlineStripRight => "Jog Rail: CELL LOCK in Setup";
    public IReadOnlyList<RobotPackageCardItem> RobotCards => _shell.RobotVisualSync.DiscoveredPackages.Select(p =>
    {
        bool applied = IsCommissioned && string.Equals(p.ModelId, _appliedModelId, StringComparison.OrdinalIgnoreCase);
        bool draft = !string.IsNullOrWhiteSpace(_draftModelId) && string.Equals(p.ModelId, _draftModelId, StringComparison.OrdinalIgnoreCase);
        string ext = p.ExtDof > 0 ? $" + {p.ExtDof} Ext{(p.HasPositioner ? " Pos" : "")}" : "";
        return new RobotPackageCardItem(p.ModelId, p.RobotName, p.Brand, p.FileName, p.ArmDof, p.ExtDof, p.HasPositioner, p.VisualMeshCount, applied, draft, $"{p.ArmDof}-DOF Arm{ext} · {p.VisualMeshCount} STL meshes · {p.FileName}");
    }).ToArray();
    public IReadOnlyList<CellSoftkeyItem> Softkeys =>
    [
        new("Station E1", "station", false, !_busy), new(StlSoftkeyLabel, "stl", StlVisualsEnabled, !_busy),
        new("Program KRL", "program", false, !_busy), new("Navigator", "navigator", false, !_busy),
        new(TwinSoftkeyLabel, "3d", _shell.Twin3dOpen, !_busy), new("Apply SIM", "apply", true, CanApplySim),
    ];
    public IRelayCommand<string> SelectDraftRobotCommand { get; }
    public IRelayCommand RefreshCatalogCommand { get; }
    public IRelayCommand ToggleStlCommand { get; }
    public IAsyncRelayCommand ApplySimCommand { get; }
    public IAsyncRelayCommand StopProgramCommand { get; }
    public IAsyncRelayCommand<string> SoftkeyCommand { get; }
    public void OpenPage() { if (_shell.RobotVisualSync.DiscoveredPackages.Count == 0) _shell.RobotVisualSync.RefreshCatalog(); SyncFromCatalogAndRuntime(); }
    public void SyncFromCatalogAndRuntime()
    {
        string rt = _shell.Session.Runtime.Fresh && _shell.Session.Runtime.Facts is { } f &&
            f.TryGetProperty("model_id", out var mEl) && mEl.ValueKind == System.Text.Json.JsonValueKind.String ? mEl.GetString() ?? "" : "";
        string sync = _shell.RobotVisualSync.ActiveModelId;
        if (!string.IsNullOrWhiteSpace(rt) && !string.Equals(rt, "default_6dof", StringComparison.OrdinalIgnoreCase)) _appliedModelId = rt;
        else if (!string.IsNullOrWhiteSpace(sync)) _appliedModelId = sync;
        if (!_hasUserDraft || string.IsNullOrWhiteSpace(_draftModelId))
            _draftModelId = !string.IsNullOrWhiteSpace(_appliedModelId) ? _appliedModelId : _shell.RobotVisualSync.DiscoveredPackages.FirstOrDefault()?.ModelId ?? "";
        string key = $"{_appliedModelId}|{_draftModelId}|{CanWriteCell}|{WriteLockReason}|{StlVisualsEnabled}|{_shell.Twin3dOpen}|{_shell.RobotVisualSync.DiscoveredPackages.Count}|{_shell.RobotVisualSync.AppliedRevision}";
        if (!string.Equals(key, _lastSyncKey, StringComparison.Ordinal)) { _lastSyncKey = key; NotifySurface(); }
    }
    public void SelectDraftRobot(string? modelId)
    {
        if (_busy || string.IsNullOrWhiteSpace(modelId)) return;
        _draftModelId = modelId.Trim();
        _hasUserDraft = !string.Equals(_draftModelId, _appliedModelId, StringComparison.OrdinalIgnoreCase);
        Notice = _hasUserDraft ? $"Draft selected: {_draftModelId}. Press Apply SIM to activate on daemon." : $"Selected active package: {_draftModelId}.";
        NotifySurface();
    }
    public void RefreshCatalog()
    {
        if (_busy) return;
        var list = _shell.RobotVisualSync.RefreshCatalog();
        SyncFromCatalogAndRuntime();
        Notice = $"Catalog refreshed ({list.Count} YAML package(s)).";
    }
    public void ToggleStl()
    {
        if (_busy) return;
        bool next = !StlVisualsEnabled;
        _shell.RobotVisualSync.SetStlVisualsEnabled(next);
        Notice = next ? "3D STL visual meshes enabled." : "3D STL visual meshes hidden (primitive links active).";
        NotifySurface();
    }
    public async Task<bool> ApplySimAsync()
    {
        if (!CanApplySim) { Notice = string.IsNullOrEmpty(WriteLockReason) ? "Select a robot package draft first." : WriteLockReason; NotifySurface(); return false; }
        string prevApplied = _appliedModelId, targetId = _draftModelId;
        Busy = true;
        try
        {
            await _shell.Jog.StopAsync();
            await _shell.Session.Runtime.SendAsync("MODEL", new() { ["model_id"] = targetId });
            if (!_shell.Session.Runtime.Fresh && _shell.Session.State.IsConnected) await _shell.Session.Runtime.SyncAsync();
            if (!_shell.Session.Runtime.Fresh || _shell.Session.Runtime.Facts is not { } f ||
                !string.Equals(f.GetProperty("model_id").GetString(), targetId, StringComparison.OrdinalIgnoreCase) ||
                !f.GetProperty("pose_valid").GetBoolean())
                throw new InvalidOperationException("SELECT_ROBOT_MODEL readback UNKNOWN or mismatched.");
            bool meshOk = _shell.RobotVisualSync.TryActivateModelById(targetId);
            _appliedModelId = targetId; _draftModelId = targetId; _hasUserDraft = false;
            await _shell.SyncTechPackHostTickAsync();
            Notice = meshOk ? $"Applied {targetId} confirmed by daemon (r{AppliedRevision})." : $"Applied {targetId} confirmed by daemon (r{AppliedRevision}; local visual fallback).";
            return true;
        }
        catch (Exception ex)
        {
            _appliedModelId = prevApplied;
            _hasUserDraft = !string.Equals(_draftModelId, _appliedModelId, StringComparison.OrdinalIgnoreCase);
            Notice = $"Apply SIM rejected: {ex.Message}";
            return false;
        }
        finally { Busy = false; }
    }

    private async Task ExecuteSoftkeyAsync(string? action)
    {
        if (_busy || string.IsNullOrWhiteSpace(action)) return;
        if (action == "station") _shell.NavigateCommand.Execute("UI06-STATION-R09");
        else if (action == "stl") ToggleStl();
        else if (action == "program") _shell.NavigateCommand.Execute(_shell.Programs.Document != null ? "UI03-EDITOR-OPEN-R06" : "UI03-NAVIGATOR-R05");
        else if (action == "navigator") _shell.NavigateCommand.Execute("UI03-NAVIGATOR-R05");
        else if (action == "3d") { _shell.Toggle3dCommand.Execute(null); NotifySurface(); }
        else if (action == "apply") await ApplySimAsync();
    }

    private void OnRobotPackageLoaded(object? s, RobotKinematicsModel3D m) { if (!_busy) SyncFromCatalogAndRuntime(); }
    private void OnTwin3dChanged(bool _) => NotifySurface();
    private void NotifySurface()
    {
        OnPropertyChanged(string.Empty);
        SelectDraftRobotCommand.NotifyCanExecuteChanged(); RefreshCatalogCommand.NotifyCanExecuteChanged();
        ToggleStlCommand.NotifyCanExecuteChanged(); ApplySimCommand.NotifyCanExecuteChanged(); SoftkeyCommand.NotifyCanExecuteChanged();
    }

    public void Dispose() { _shell.RobotVisualSync.RobotPackageLoaded -= OnRobotPackageLoaded; _shell.Twin3dStateChanged -= OnTwin3dChanged; }
}
