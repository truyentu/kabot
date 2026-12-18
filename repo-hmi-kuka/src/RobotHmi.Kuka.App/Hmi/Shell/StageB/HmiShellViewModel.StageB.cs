using RobotController.UI.Hmi.AutExt;
using RobotController.UI.Hmi.Logbook;
using RobotController.UI.Hmi.RuntimeDiag;
using RobotController.UI.Hmi.Submit;
using RobotController.UI.Hmi.Support;

namespace RobotController.UI.Hmi.Shell;

public sealed partial class HmiShellViewModel
{
    public LogbookV2ViewModel Logbook { get; private set; } = null!;
    public CallerStackViewModel CallerStack { get; private set; } = null!;
    public InterruptMonitorViewModel Interrupts { get; private set; } = null!;
    public HelpInfoViewModel HelpInfo { get; private set; } = null!;
    public SubmitRuntimeService SubmitService { get; private set; } = null!;
    public SubmitConfigViewModel SubmitConfig { get; private set; } = null!;
    public AutExtRuntimeService AutExtService { get; private set; } = null!;
    public AutExtConfigViewModel AutExtConfig { get; private set; } = null!;
    public AutExtMonitorViewModel AutExtMonitor { get; private set; } = null!;

    private bool _checkingAutExtLeave;
    private Action? _autExtContinuation;

    private void InitStageBWorkspaces()
    {
        SubmitService = new(Session);
        SubmitService.PropertyChanged += SubmitServiceChanged;
        SubmitConfig = new(Session, SubmitService);
        SubmitConfig.NavigationRequested += SubmitNavigate;
        SubmitConfig.PropertyChanged += FrameSurfaceChanged;

        AutExtService = new(Session);
        AutExtConfig = new(Session, AutExtService);
        AutExtConfig.LeaveRequested += AutExtConfigLeaveRequested;
        AutExtConfig.NavigationRequested += MonitorNavigate;
        AutExtConfig.PropertyChanged += AutExtSurfaceChanged;

        AutExtMonitor = new(Session, AutExtService);
        AutExtMonitor.NavigationRequested += MonitorNavigate;
        AutExtMonitor.PropertyChanged += FrameSurfaceChanged;

        Logbook = new(Session);
        Logbook.NavigationRequested += MonitorNavigate;
        Logbook.PropertyChanged += FrameSurfaceChanged;

        CallerStack = new(Session);
        CallerStack.NavigationRequested += MonitorNavigate;
        CallerStack.ShowInEditorRequested += CallerStackShowInEditor;
        CallerStack.PropertyChanged += FrameSurfaceChanged;

        Interrupts = new(Session);
        Interrupts.NavigationRequested += MonitorNavigate;
        Interrupts.PropertyChanged += FrameSurfaceChanged;

        HelpInfo = new(Session);
        HelpInfo.NavigationRequested += MonitorNavigate;
        HelpInfo.PropertyChanged += FrameSurfaceChanged;
    }

    private void DisposeStageBWorkspaces()
    {
        AutExtMonitor.NavigationRequested -= MonitorNavigate;
        AutExtMonitor.PropertyChanged -= FrameSurfaceChanged;
        AutExtMonitor.Dispose();

        AutExtConfig.LeaveRequested -= AutExtConfigLeaveRequested;
        AutExtConfig.NavigationRequested -= MonitorNavigate;
        AutExtConfig.PropertyChanged -= AutExtSurfaceChanged;
        AutExtConfig.Dispose();
        AutExtService.Dispose();

        SubmitConfig.NavigationRequested -= SubmitNavigate;
        SubmitConfig.PropertyChanged -= FrameSurfaceChanged;
        SubmitConfig.Dispose();
        SubmitService.PropertyChanged -= SubmitServiceChanged;
        SubmitService.Detach();

        Logbook.NavigationRequested -= MonitorNavigate;
        Logbook.PropertyChanged -= FrameSurfaceChanged;
        Logbook.Dispose();

        CallerStack.NavigationRequested -= MonitorNavigate;
        CallerStack.ShowInEditorRequested -= CallerStackShowInEditor;
        CallerStack.PropertyChanged -= FrameSurfaceChanged;
        CallerStack.Dispose();

        Interrupts.NavigationRequested -= MonitorNavigate;
        Interrupts.PropertyChanged -= FrameSurfaceChanged;
        Interrupts.Dispose();

        HelpInfo.NavigationRequested -= MonitorNavigate;
        HelpInfo.PropertyChanged -= FrameSurfaceChanged;
        HelpInfo.Dispose();
    }

    private bool AutExtConfigNavigationPolicy(HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E06-AUTEXT-CONFIG-R01"
            || target.ScreenId.Split('/')[0] == Screen)
            return true;
        _autExtContinuation = continuation;
        _checkingAutExtLeave = true;
        try
        {
            if (!AutExtConfig.RequestLeave()) return false;
            _autExtContinuation = null;
            return true;
        }
        finally { _checkingAutExtLeave = false; }
    }

    private void AutExtConfigLeaveRequested()
    {
        if (_checkingAutExtLeave) return;
        var c = _autExtContinuation;
        _autExtContinuation = null;
        if (c != null) c();
        else CloseWorkspaceCommand.Execute(null);
    }

    private void AutExtSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (AutExtConfig.LeavePrompt)
        {
            Menu.Close();
            Popovers.Close();
        }
        if (!AutExtConfig.LeavePrompt && AutExtConfig.IsDirty)
            _autExtContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }
}
