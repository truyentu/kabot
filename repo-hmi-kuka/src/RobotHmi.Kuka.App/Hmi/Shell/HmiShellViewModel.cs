using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Jog;
using RobotController.UI.Hmi.Programs;
using RobotController.UI.Hmi.Frames;
using RobotController.UI.Hmi.Station;
using RobotController.UI.Hmi.Diagnostics;
using RobotController.UI.Hmi.Service;
using RobotController.UI.Hmi.Workspace;
using RobotController.UI.Hmi.Monitoring;
using RobotController.UI.Hmi.Commissioning;
using RobotController.UI.Hmi.Calibration;
using RobotController.UI.Hmi.Load;
using RobotController.UI.Hmi.SystemConfig;
using RobotController.UI.Hmi.ExternalCalibration;
using RobotController.UI.Hmi.Backward;
using RobotController.UI.Hmi.Welding;
using RobotController.UI.Hmi.Viewport3D;
using RobotController.UI.Hmi.CellPackage;
using System.Collections.ObjectModel;
namespace RobotController.UI.Hmi.Shell;

public sealed partial class HmiShellViewModel : ObservableObject, IDisposable
{
    public HmiSessionContext Session { get; }
    public HmiRouter Router { get; }
    public MainMenuModel Menu { get; }
    public HmiLaunchOptions Options { get; }
    public KukaShellHost TechPackHost { get; }
    public KukaRobotVisualSyncService RobotVisualSync { get; }
    public CellPackageViewModel CellPackage { get; }
    public StudioJobPanelViewModel StudioJob { get; }
    public Vision6DTechPack Vision6DPack { get; }
    public CadMultiSeamTechPack CadMultiSeamPack { get; }
    public BeadQaTechPack BeadQaPack { get; }
    private readonly IReadOnlyList<RobotHmi.Abstractions.ITechPack> _commercialTechPacks;
    public ProgramWorkspaceViewModel Programs { get; }
    public FrameWorkspaceViewModel Frames { get; }
    public StationWorkspaceViewModel Station { get; }
    public MonitorWorkspaceViewModel Monitor { get; }
    public MessageLogWorkspaceViewModel Messages { get; }
    public ServiceWorkspaceViewModel Service { get; }
    public WorkspaceViewModel Workspace { get; }
    public MotionMonitoringViewModel Monitoring { get; }
    public CommissioningViewModel Commissioning { get; }
    public CalibrationExtensionsViewModel CalibrationExtensions { get; }
    public LoadLongTextViewModel LoadLongText { get; }
    public SystemConfigViewModel SystemConfig { get; }
    public ExternalCalibrationViewModel ExternalCalibration { get; }
    public BackwardMotionViewModel BackwardMotion { get; }
    public WeldingWorkspaceViewModel Welding { get; }
    private bool _checkingWorkspaceLeave, _checkingMonitoringLeave, _checkingCommissioningLeave;
    private bool _checkingCalibrationExtLeave, _checkingLoadLongTextLeave, _checkingSystemConfigLeave;
    private bool _checkingExternalCalibLeave, _checkingBackwardLeave, _checkingWeldingLeave;
    private Action? _workspaceContinuation, _monitoringContinuation, _commissioningContinuation;
    private Action? _calibrationExtContinuation, _loadLongTextContinuation, _systemConfigContinuation;
    private Action? _externalCalibContinuation, _backwardContinuation, _weldingContinuation;
    public JogHoldController Jog { get; }
    public StatusPopoverViewModel Popovers { get; }
    public IAsyncRelayCommand ExpertT1Command { get; }
    public IAsyncRelayCommand OperatorAutCommand { get; }
    public IAsyncRelayCommand UseFramesCommand { get; }
    public IAsyncRelayCommand CommissionModelCommand { get; }
    public IAsyncRelayCommand ToggleKeysCommand { get; }
    public IRelayCommand CloseWorkspaceCommand { get; }
    public IRelayCommand Toggle3dCommand { get; }
    public IRelayCommand OpenCellPackageCommand { get; }
    public IRelayCommand OpenStudioJobCommand { get; }
    public IRelayCommand CycleJogFrameCommand { get; }
    public IAsyncRelayCommand RunAutCommand { get; }
    private bool _simToolsOpen, _restoringOwner, _servicePresentationNavigation, _twin3dOpen = true;
    public event Action<bool>? Twin3dStateChanged;
    public event Action? TwinTelemetryUpdated;
    public bool Twin3dOpen => _twin3dOpen;
    public void SetTwin3dOpen(bool open)
    {
        if (!SetProperty(ref _twin3dOpen, open, nameof(Twin3dOpen))) return;
        OnPropertyChanged(nameof(Rail3dLabel));
        OnPropertyChanged(nameof(Rail3dTag));
        Twin3dStateChanged?.Invoke(open);
    }
    private HmiRouteContext? _lastRoute;
    private const int MaxOwnerReturns = 32;
    private readonly LinkedList<HmiRouteContext> _ownerReturns = new();
    public bool SimToolsOpen { get => _simToolsOpen; private set => SetProperty(ref _simToolsOpen, value); }
    private static bool IsOptions(string screen) =>
        screen is "UI02-JOG-GENERAL-R04" or "UI02-JOG-KEYS-R04"
            or "UI02-ACTIVE-FRAMES-R04" or "UI04-RUNMODE-R07";
    private static bool IsWeldingScreen(string screen) =>
        screen is "UI07-INLINE-R10" or "UI07-RECIPE-R10"
            or "UI07-CONTEXT-R10" or "UI07-PROCESS-R10";
    private static bool IsCalibrationExtScreen(string screen) =>
        screen is "E05D1-CALIBRATION-R01" or "UI05-ABC-WORLD-R08";
    public bool HasWorkspaceClose =>
        HasShellClose || Screen == "E05A-WORKSPACE-R01"
        || Screen == "E05B-MONITORING-R01" || Screen == "E05C-COMMISSIONING-R01"
        || IsCalibrationExtScreen(Screen) || Screen == "E05D2-LOAD-R01"
        || Screen == "E05E-SYSTEM-R01" || Screen == "E05D3-EXTCALIB-R01"
        || Screen == "E05F-BACKWARD-R01" || IsWeldingScreen(Screen)
        || Screen == "UI07-SUBMIT-CONFIG-R10"
        || Screen is "E06-AUTEXT-CONFIG-R01" or "E06-AUTEXT-MONITOR-R01"
        || Screen == "UI08-LOG-R11"
        || Screen == "UI08-CALLER-STACK-R11" || Screen == "UI08-INTERRUPTS-R11"
        || Screen == "UI09-HELP-INFO-R01" || Screen == "UI06-CELL-PACKAGE-16X10"
        || Screen == StudioJobPanelViewModel.RouteScreenId;
    public bool HasShellClose => IsOptions(Screen) || Screen == "UI02-POSITION-R04";
    public async Task ReleaseVirtualInputsAsync()
    {
        ++_railJogGen;
        if (Session.Ipc is GenericDaemonIpcAdapter adapter)
            adapter.SetDeadmanHeld(false);
        await Task.WhenAll(
            Programs.ReleaseStartAsync(),
            Programs.ReleaseBackwardHoldAsync(),
            Jog.StopAsync());
        Refresh();
    }
    public string SafetyBannerText => TechPackHost.LastSafetyBanner.BannerText;
    public RobotHmi.Scene3D.Core.RobotKinematicsModel3D? ActiveKinematicsModel { get; set; }
    public void SyncDynamicCapabilitiesFromAdapter()
    {
        lock (_refreshGate)
        {
            if (Session.Ipc is GenericDaemonIpcAdapter adapter)
            {
                var (connected, caps, schema) = adapter.GetCapabilitySnapshot();
                if (connected && !string.IsNullOrEmpty(schema))
                {
                    TechPackHost.SyncTechPacksFromCapabilities(caps, schema, _commercialTechPacks);
                    return;
                }
            }
            TechPackHost.SyncTechPacksFromCapabilities(null, null, _commercialTechPacks);
        }
    }

    public async Task SyncTechPackHostTickAsync(RobotHmi.Scene3D.Core.RobotKinematicsModel3D? model = null)
    {
        SyncDynamicCapabilitiesFromAdapter();
        if (Session.Ipc is GenericDaemonIpcAdapter adapter)
        {
            string mid = adapter.ActiveModelId;
            if (!string.IsNullOrWhiteSpace(mid) && !string.Equals(mid, "default_6dof", StringComparison.OrdinalIgnoreCase))
                RobotVisualSync.TryActivateModelById(mid);
            var activeModel = model ?? RobotVisualSync.ActiveRobotModel ?? ActiveKinematicsModel;
            if (TechPackHost.IsPackLoaded(CadMultiSeamPack.Descriptor.PackId))
                StudioJob.SyncOverlayToSceneBeforeTick();
            else
            {
                CadMultiSeamPack.SetExtractedSeams([]);
                TechPackHost.SceneBuilder.ClearAttachedWorkpiece(RobotHmi.Scene3D.Core.WeldStudioDisplayMeshLoader.TargetNodeId);
            }
            await TechPackHost.ProcessTelemetryTickAsync(
                adapter.LastSnapshot, activeModel, null, adapter.IsJogOrBstepActive, adapter.WindowHasFocus, adapter.DeadmanHeld);
            StudioJob.SyncUiAfterTick();
            OnPropertyChanged(nameof(SafetyBannerText));
            OnPropertyChanged(nameof(IsLinkAlarm));
            OnPropertyChanged(nameof(LinkStatusText));
            OnPropertyChanged(nameof(PopupDetails));
            TwinTelemetryUpdated?.Invoke();
        }
    }
    public async Task SetSimToolsOpenAsync(bool open)
    {
        SimToolsOpen = open;
        KeysActive = false;
        await ReleaseVirtualInputsAsync();
    }
    private bool _keysActive;
    public bool KeysActive { get => _keysActive; private set => SetProperty(ref _keysActive, value); }
    public bool StartSurfaceClear =>
        !IsWeldingScreen(Screen)
        && !Welding.BlocksShellStart && !Workspace.BlocksStart
        && !Monitoring.BlocksStart && !Commissioning.BlocksStart
        && !IsCalibrationExtScreen(Screen) && !CalibrationExtensions.BlocksStart
        && Screen != "E05D2-LOAD-R01" && !LoadLongText.BlocksStart
        && Screen != "E05E-SYSTEM-R01" && !SystemConfig.BlocksStart
        && Screen != "E05D3-EXTCALIB-R01" && !ExternalCalibration.BlocksStart
        && Screen != "E05F-BACKWARD-R01" && !BackwardMotion.BlocksStart
        && !Service.DialogOpen && !Service.Busy && !IsServiceScreen(Screen)
        && !Messages.Busy && !Messages.WaitingReadback && !Messages.DialogOpen
        && !Logbook.Busy && !Logbook.DialogOpen && !SubmitConfig.Busy
        && Screen != "E06-AUTEXT-CONFIG-R01" && !AutExtConfig.BlocksStart && !AutExtMonitor.Busy
        && !CallerStack.Busy && !Interrupts.Busy && !HelpInfo.Busy
        && !Monitor.DialogOpen && !Monitor.Busy && !Monitor.WaitingReadback
        && !Screen.StartsWith("UI06-", StringComparison.Ordinal)
        && !Station.Editing && !Station.Busy && !CellPackage.Busy && !StudioJob.Busy
        && !Screen.StartsWith("UI05-", StringComparison.Ordinal)
        && !Frames.Editing && !Frames.Busy && Screen != "UI04-RUNMODE-R07"
        && !Menu.IsOpen && Popup == null && !Programs.CommandsOpen
        && !Programs.NavigatorPopupOpen && !Programs.FormOpen
        && !Programs.ResetPending && !Programs.PointFramesOpen && !Programs.TouchUpPending;
    private static bool IsServiceScreen(string id) =>
        id is "UI08-USERS-R12" or "UI08-MAINTENANCE-R12"
            or "UI08-BACKUP-R12" or "UI08-RESTORE-R12";
    public bool CanStartT1 => SimToolsOpen && StartSurfaceClear && Session.CanDispatchMutators && Programs.CanStartT1;
    public bool CanHoldStartT1 => SimToolsOpen && StartSurfaceClear && Session.CanDispatchMutators && Programs.CanHoldStartT1;
    public async Task StartT1Async()
    {
        if (!CanStartT1) { Programs.Notice = "Close overlays before T1 Start"; return; }
        await Programs.StartT1Async();
    }
    private void StartSurfaceChanged()
    {
        OnPropertyChanged(nameof(StartSurfaceClear));
        OnPropertyChanged(nameof(CanStartT1));
        OnPropertyChanged(nameof(CanHoldStartT1));
        RunAutCommand?.NotifyCanExecuteChanged();
        if (!StartSurfaceClear && Programs.StartHold.HasIntent) _ = Programs.ReleaseStartAsync();
    }
    private void OnStudioJobPropertyChanged(object? sender, System.ComponentModel.PropertyChangedEventArgs e)
    {
        if (e.PropertyName == nameof(StudioJobPanelViewModel.Busy))
        { StartSurfaceChanged(); OnPropertyChanged(nameof(MessageCommandsAvailable)); OnPropertyChanged(nameof(CanEngageDeadman)); }
    }
    private void ProgramSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs e)
    {
        if (e.PropertyName == nameof(ProgramWorkspaceViewModel.Notice))
            OnPropertyChanged(nameof(ShellMessage));
        if (e.PropertyName is nameof(ProgramWorkspaceViewModel.CommandsOpen)
            or nameof(ProgramWorkspaceViewModel.NavigatorPopupOpen)
            or nameof(ProgramWorkspaceViewModel.FormOpen)
            or nameof(ProgramWorkspaceViewModel.ResetPending)
            or nameof(ProgramWorkspaceViewModel.PointFramesOpen)
            or nameof(ProgramWorkspaceViewModel.TouchUpPending)
            or nameof(ProgramWorkspaceViewModel.CanStartT1)
            or nameof(ProgramWorkspaceViewModel.CanHoldStartT1)
            or nameof(ProgramWorkspaceViewModel.CanRun))
            StartSurfaceChanged();
    }
    private void MenuSurfaceChanged(object? sender, System.ComponentModel.PropertyChangedEventArgs e)
    {
        if (e.PropertyName != nameof(MainMenuModel.IsOpen)) return;
        if (Menu.IsOpen) { KeysActive = false; Popovers.Close(); _ = ReleaseVirtualInputsAsync(); }
        StartSurfaceChanged();
    }
    public bool CanJog =>
        Station.RobotGroup && !Station.Editing && !Station.Busy && SimToolsOpen && KeysActive
        && Session.CanDispatchMutators
        && Screen == "UI02-JOG-KEYS-R04" && Session.Runtime.Fresh && Session.Runtime.Facts is { } f
        && f.GetProperty("role").GetString() == "Expert"
        && f.GetProperty("sim_mode").GetString() == "T1"
        && f.TryGetProperty("virtual_enable", out var enable)
        && enable.ValueKind == System.Text.Json.JsonValueKind.True
        && f.GetProperty("pose_valid").GetBoolean()
        && f.GetProperty("execution_state").GetString() == "IDLE"
        && !f.GetProperty("worker_active").GetBoolean() && !Menu.IsOpen && Popup == null;
    public bool KeysAvailable => Station.RobotGroup && SimToolsOpen;
    public ObservableCollection<FrameChoice> Tools { get; } = [];
    public ObservableCollection<FrameChoice> Bases { get; } = [];
    public FrameChoice? SelectedTool { get; set; }
    public FrameChoice? SelectedBase { get; set; }
    public sealed record FrameChoice(string Id, string Name);
    public IAsyncRelayCommand ConnectCommand { get; }
    public IAsyncRelayCommand DisconnectCommand { get; }
    public IRelayCommand<string> NavigateCommand { get; }
    public IRelayCommand<string> TopbarCommand { get; }
    public IRelayCommand ClosePopupCommand { get; }
    private string? _popup;
    public string? Popup { get => _popup; private set => SetProperty(ref _popup, value); }
    public bool MessageCommandsAvailable =>
        !Welding.Busy && !Welding.HasBlockingOverlay
        && !Monitoring.IsPending && !Monitoring.LeavePrompt
        && !Commissioning.IsPending && !Commissioning.LeavePrompt
        && !CalibrationExtensions.IsPending && !CalibrationExtensions.LeavePrompt
        && !CalibrationExtensions.CaptureConfirmOpen
        && !LoadLongText.IsPending && !LoadLongText.LeavePrompt
        && !LoadLongText.DeleteConfirmOpen
        && !SystemConfig.IsPending && !SystemConfig.LeavePrompt
        && !ExternalCalibration.IsPending && !ExternalCalibration.LeavePrompt
        && !BackwardMotion.IsPending && !BackwardMotion.LeavePrompt
        && !AutExtConfig.Busy && !AutExtConfig.LeavePrompt && !AutExtMonitor.Busy
        && !Service.Busy && !Service.DialogOpen
        && !Messages.DialogOpen && !Logbook.DialogOpen
        && !Monitor.Busy && !Monitor.DialogOpen
        && !Frames.Busy && !Frames.Editing && !Station.Busy && !Station.Editing && !CellPackage.Busy && !StudioJob.Busy;

    public HmiShellViewModel(HmiSessionContext session, HmiLaunchOptions options)
    {
        Session = session; Options = options;
        TechPackHost = new KukaShellHost();
        RobotVisualSync = new KukaRobotVisualSyncService(m => ActiveKinematicsModel = m);
        CellPackage = new CellPackageViewModel(this);
        StudioJob = new StudioJobPanelViewModel(this);
        StudioJob.PropertyChanged += OnStudioJobPropertyChanged;
        Vision6DPack = new Vision6DTechPack();
        CadMultiSeamPack = new CadMultiSeamTechPack();
        BeadQaPack = new BeadQaTechPack();
        _commercialTechPacks = [Vision6DPack, CadMultiSeamPack, BeadQaPack];
        // B24-DEBT-03 #3 closed: fail-closed offline (0 TechPacks until HELLO negotiates capabilities).
        SyncDynamicCapabilitiesFromAdapter();
        InitStageBWorkspaces();
        Frames = new(session.Runtime);
        Programs = new(options.Workspace, session.Runtime, SubmitService, session.Ipc);
        Station = new(session.Runtime, () => Programs.Document != null);
        Monitor = new(session); Messages = new(session);
        Service = new(session, programOpen: () => Programs.Document != null);
        Workspace = new(session); Workspace.LeaveRequested += WorkspaceLeaveRequested; Workspace.PropertyChanged += WorkspaceSurfaceChanged;
        Monitoring = new(session); Monitoring.LeaveRequested += MonitoringLeaveRequested; Monitoring.PropertyChanged += MonitoringSurfaceChanged;
        Commissioning = new(session); Commissioning.LeaveRequested += CommissioningLeaveRequested; Commissioning.PropertyChanged += CommissioningSurfaceChanged;
        CalibrationExtensions = new(session); CalibrationExtensions.LeaveRequested += CalibrationExtLeaveRequested; CalibrationExtensions.PropertyChanged += CalibrationExtSurfaceChanged;
        LoadLongText = new(session); LoadLongText.LeaveRequested += LoadLongTextLeaveRequested; LoadLongText.PropertyChanged += LoadLongTextSurfaceChanged;
        SystemConfig = new(session); SystemConfig.LeaveRequested += SystemConfigLeaveRequested; SystemConfig.NavigationRequested += MonitorNavigate; SystemConfig.PropertyChanged += SystemConfigSurfaceChanged;
        ExternalCalibration = new(session); ExternalCalibration.LeaveRequested += ExternalCalibrationLeaveRequested; ExternalCalibration.NavigationRequested += MonitorNavigate; ExternalCalibration.PropertyChanged += ExternalCalibrationSurfaceChanged;
        BackwardMotion = new(session); BackwardMotion.AttachPrograms(Programs); BackwardMotion.LeaveRequested += BackwardMotionLeaveRequested; BackwardMotion.NavigationRequested += MonitorNavigate; BackwardMotion.PropertyChanged += BackwardMotionSurfaceChanged;
        Welding = new(session, options); Welding.AttachPrograms(Programs); Welding.LeaveRequested += WeldingLeaveRequested; Welding.PropertyChanged += WeldingSurfaceChanged;
        Messages.NavigationRequested += MonitorNavigate; Messages.PropertyChanged += FrameSurfaceChanged;
        Service.NavigationRequested += ServiceNavigate; Service.PropertyChanged += FrameSurfaceChanged;
        Monitor.NavigationRequested += MonitorNavigate; Monitor.PropertyChanged += FrameSurfaceChanged;
        Router = new(new(), ImplementedScreens, () =>
        {
            if (Frames.Editing) { Frames.CancelCommand.Execute(null); return false; }
            if (Station.Editing) { Station.CancelCommand.Execute(null); return false; }
            return !Frames.Busy && !Station.Busy && !CellPackage.Busy && !StudioJob.Busy && !Monitor.Busy && !SubmitConfig.Busy
                && !AutExtConfig.Busy && !AutExtMonitor.Busy
                && !Messages.Busy && !Messages.DialogOpen
                && !Logbook.Busy && !Logbook.DialogOpen
                && (!Service.Busy || _servicePresentationNavigation) && !Service.DialogOpen;
        });
        Router.NavigationPolicy = CombinedNavigationPolicy; Menu = new(Router);
        Frames.OpenMenu += Menu.Open; Frames.PropertyChanged += FrameSurfaceChanged;
        Jog = new(session.Runtime, () => IsCellSetupLocked); Station.NavigationRequested += StationNavigate; Station.PropertyChanged += FrameSurfaceChanged; Station.GroupChanged += StationGroupChanged;
        Popovers = new(session, () => Jog.HasIntent || Programs.StartHold.HasIntent, id => id == "UI01-MENU-R04" || Router.IsAvailable(id), submitService: SubmitService);
        Popovers.Closed += PopupClosed; Popovers.Navigate += PopupNavigate; Popovers.PropertyChanged += PopupChanged;
        Programs.EditorEntryRequested += EditorEntry; Programs.NavigatorEntryRequested += EditorClosed; Programs.NavigationRequested += NavigateTo; Programs.PropertyChanged += ProgramSurfaceChanged; Menu.PropertyChanged += MenuSurfaceChanged;
        ConnectCommand = new AsyncRelayCommand(Session.ConnectAsync, () => !Session.IsBusy && !Session.State.IsConnected);
        DisconnectCommand = new AsyncRelayCommand(async () => { KeysActive = false; await Programs.ReleaseStartAsync(); await Jog.StopAsync(); Session.Disconnect(); }, () => Session.State.IsConnected);
        NavigateCommand = new RelayCommand<string>(NavigateTo, id => id != null && Router.IsAvailable(id));
        TopbarCommand = new RelayCommand<string>(slot =>
        {
            KeysActive = false; _ = ReleaseVirtualInputsAsync();
            if (slot == "menu") { Popovers.Close(); if (Menu.IsOpen) Menu.Close(); else Menu.Open(); }
            else { Menu.Close(); Popovers.Open(slot); }
            Refresh();
        });
        ClosePopupCommand = new RelayCommand(Popovers.Close);
        Toggle3dCommand = new RelayCommand(() => SetTwin3dOpen(!Twin3dOpen));
        OpenCellPackageCommand = new RelayCommand(() => NavigateTo("UI06-CELL-PACKAGE-16X10"));
        OpenStudioJobCommand = new RelayCommand(() => NavigateTo(StudioJobPanelViewModel.RouteScreenId));
        CycleJogFrameCommand = new RelayCommand(CycleJogFrame);
        CloseWorkspaceCommand = new RelayCommand(() =>
        {
            if (!HasWorkspaceClose) return;
            var origin = _ownerReturns.Last is { Value: var previous } ? previous : new HmiRouteContext("UI03-NAVIGATOR-R05");
            if (Screen == "E05A-WORKSPACE-R01" && !WorkspaceNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (Screen == "E05B-MONITORING-R01" && !MonitoringNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (Screen == "E05C-COMMISSIONING-R01" && !CommissioningNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (IsCalibrationExtScreen(Screen) && !CalibrationExtNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (Screen == "E05D2-LOAD-R01" && !LoadLongTextNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (Screen == "E05E-SYSTEM-R01" && !SystemConfigNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (Screen == "E05D3-EXTCALIB-R01" && !ExternalCalibrationNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (Screen == "E05F-BACKWARD-R01" && !BackwardMotionNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (Screen == "E06-AUTEXT-CONFIG-R01" && !AutExtConfigNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            if (IsWeldingScreen(Screen) && !WeldingNavigationPolicy(origin, () => CloseWorkspaceCommand!.Execute(null))) return;
            _restoringOwner = true;
            try { Menu.Close(); Popovers.Close(); if (Router.Navigate(origin) && _ownerReturns.Count > 0) _ownerReturns.RemoveLast(); }
            finally { _restoringOwner = false; }
        });
        RunAutCommand = new AsyncRelayCommand(() => Programs.RunCommand.ExecuteAsync(null), () => SimToolsOpen && StartSurfaceClear && Session.CanDispatchMutators && Programs.CanRun);
        Session.Changed += OnSessionChanged; Router.Changed += RouteChanged;
        Session.Runtime.Changed += RuntimeChanged;
        ToggleKeysCommand = new AsyncRelayCommand(async () => { KeysActive = SimToolsOpen && !KeysActive; if (!KeysActive) await Jog.StopAsync(); Refresh(); });
        CommissionModelCommand = new AsyncRelayCommand(async () =>
        {
            try
            {
                KeysActive = false; await Jog.StopAsync();
                await Session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "ma2010" });
                if (!Session.Runtime.Fresh || Session.Runtime.Facts is not { } f
                    || f.GetProperty("model_id").GetString() != "ma2010"
                    || !f.GetProperty("pose_valid").GetBoolean())
                    throw new InvalidOperationException("Model accepted; readback UNKNOWN/mismatched");
                Programs.Notice = "MA2010 SIM model loaded explicitly; no motion issued";
            }
            catch (Exception ex) { Programs.Notice = ex.Message; }
        });
        ExpertT1Command = new AsyncRelayCommand(() => ContextAsync("Expert", "T1"));
        OperatorAutCommand = new AsyncRelayCommand(() => ContextAsync("Operator", "AUT"));
        UseFramesCommand = new AsyncRelayCommand(async () =>
        {
            try
            {
                var tool = SelectedTool?.Id; var baseId = SelectedBase?.Id;
                KeysActive = false; await Jog.StopAsync();
                await Session.Runtime.SendAsync("FRAMES", new() { ["tool_id"] = tool, ["base_id"] = baseId });
                if (!Session.Runtime.Fresh || Session.Runtime.Facts is not { } f
                    || f.GetProperty("active_tool_id").GetString() != tool
                    || f.GetProperty("active_base_id").GetString() != baseId)
                    throw new InvalidOperationException("Use accepted; active frame readback UNKNOWN/mismatched");
                Programs.Notice = "Use accepted; active IDs read back from core";
            }
            catch (Exception ex) { Programs.Notice = ex.Message; }
        });
        Router.Navigate(new("UI03-NAVIGATOR-R05"));
    }
}
