namespace RobotController.UI.Hmi.Shell;

public sealed partial class HmiShellViewModel
{
    private bool CombinedNavigationPolicy(HmiRouteContext target, Action continuation) =>
        WorkspaceNavigationPolicy(target, continuation)
        && MonitoringNavigationPolicy(target, continuation)
        && CommissioningNavigationPolicy(target, continuation)
        && CalibrationExtNavigationPolicy(target, continuation)
        && LoadLongTextNavigationPolicy(target, continuation)
        && SystemConfigNavigationPolicy(target, continuation)
        && ExternalCalibrationNavigationPolicy(target, continuation)
        && BackwardMotionNavigationPolicy(target, continuation)
        && AutExtConfigNavigationPolicy(target, continuation)
        && WeldingNavigationPolicy(target, continuation);

    private bool BackwardMotionNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E05F-BACKWARD-R01"
            || target.ScreenId.Split('/')[0] == Screen) return true;
        _backwardContinuation = continuation;
        _checkingBackwardLeave = true;
        try
        {
            if (!BackwardMotion.RequestLeave()) return false;
            _backwardContinuation = null; return true;
        }
        finally { _checkingBackwardLeave = false; }
    }

    private void BackwardMotionLeaveRequested()
    {
        if (_checkingBackwardLeave) return;
        var c = _backwardContinuation; _backwardContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void BackwardMotionSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (BackwardMotion.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!BackwardMotion.LeavePrompt && BackwardMotion.IsEditing
            && !BackwardMotion.PresentationHidden)
            _backwardContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }

    private bool ExternalCalibrationNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E05D3-EXTCALIB-R01"
            || target.ScreenId.Split('/')[0] == Screen) return true;
        _externalCalibContinuation = continuation;
        _checkingExternalCalibLeave = true;
        try
        {
            if (!ExternalCalibration.RequestLeave()) return false;
            _externalCalibContinuation = null; return true;
        }
        finally { _checkingExternalCalibLeave = false; }
    }

    private void ExternalCalibrationLeaveRequested()
    {
        if (_checkingExternalCalibLeave) return;
        var c = _externalCalibContinuation;
        _externalCalibContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void ExternalCalibrationSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (ExternalCalibration.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!ExternalCalibration.LeavePrompt
            && ExternalCalibration.IsEditing
            && !ExternalCalibration.PresentationHidden)
            _externalCalibContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }

    private bool SystemConfigNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E05E-SYSTEM-R01"
            || target.ScreenId.Split('/')[0] == Screen) return true;
        _systemConfigContinuation = continuation;
        _checkingSystemConfigLeave = true;
        try
        {
            if (!SystemConfig.RequestLeave()) return false;
            _systemConfigContinuation = null; return true;
        }
        finally { _checkingSystemConfigLeave = false; }
    }

    private void SystemConfigLeaveRequested()
    {
        if (_checkingSystemConfigLeave) return;
        var c = _systemConfigContinuation;
        _systemConfigContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void SystemConfigSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (SystemConfig.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!SystemConfig.LeavePrompt && SystemConfig.IsEditing
            && !SystemConfig.PresentationHidden)
            _systemConfigContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }

    private bool LoadLongTextNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E05D2-LOAD-R01"
            || target.ScreenId.Split('/')[0] == Screen) return true;
        _loadLongTextContinuation = continuation;
        _checkingLoadLongTextLeave = true;
        try
        {
            if (!LoadLongText.RequestLeave()) return false;
            _loadLongTextContinuation = null; return true;
        }
        finally { _checkingLoadLongTextLeave = false; }
    }

    private void LoadLongTextLeaveRequested()
    {
        if (_checkingLoadLongTextLeave) return;
        var c = _loadLongTextContinuation;
        _loadLongTextContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void LoadLongTextSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (LoadLongText.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!LoadLongText.LeavePrompt && LoadLongText.IsEditing
            && !LoadLongText.PresentationHidden)
            _loadLongTextContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }

    private bool CalibrationExtNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || !IsCalibrationExtScreen(Screen)
            || IsCalibrationExtScreen(target.ScreenId.Split('/')[0]))
            return true;
        _calibrationExtContinuation = continuation;
        _checkingCalibrationExtLeave = true;
        try
        {
            if (!CalibrationExtensions.RequestLeave()) return false;
            _calibrationExtContinuation = null; return true;
        }
        finally { _checkingCalibrationExtLeave = false; }
    }

    private void CalibrationExtLeaveRequested()
    {
        if (_checkingCalibrationExtLeave) return;
        var c = _calibrationExtContinuation;
        _calibrationExtContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void CalibrationExtSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (CalibrationExtensions.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!CalibrationExtensions.LeavePrompt
            && CalibrationExtensions.IsEditing
            && !CalibrationExtensions.PresentationHidden)
            _calibrationExtContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }

    private bool CommissioningNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E05C-COMMISSIONING-R01"
            || target.ScreenId.Split('/')[0] == Screen) return true;
        _commissioningContinuation = continuation;
        _checkingCommissioningLeave = true;
        try
        {
            if (!Commissioning.RequestLeave()) return false;
            _commissioningContinuation = null; return true;
        }
        finally { _checkingCommissioningLeave = false; }
    }

    private void CommissioningLeaveRequested()
    {
        if (_checkingCommissioningLeave) return;
        var c = _commissioningContinuation;
        _commissioningContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void CommissioningSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (Commissioning.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!Commissioning.LeavePrompt && Commissioning.IsEditing
            && !Commissioning.PresentationHidden)
            _commissioningContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }

    private bool MonitoringNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E05B-MONITORING-R01"
            || target.ScreenId.Split('/')[0] == Screen) return true;
        _monitoringContinuation = continuation;
        _checkingMonitoringLeave = true;
        try
        {
            if (!Monitoring.RequestLeave()) return false;
            _monitoringContinuation = null; return true;
        }
        finally { _checkingMonitoringLeave = false; }
    }

    private void MonitoringLeaveRequested()
    {
        if (_checkingMonitoringLeave) return;
        var c = _monitoringContinuation;
        _monitoringContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void MonitoringSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (Monitoring.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!Monitoring.LeavePrompt && Monitoring.IsEditing
            && !Monitoring.PresentationHidden)
            _monitoringContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }

    private bool WorkspaceNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || Screen != "E05A-WORKSPACE-R01"
            || target.ScreenId == Screen) return true;
        _workspaceContinuation = continuation;
        _checkingWorkspaceLeave = true;
        try
        {
            if (!Workspace.RequestLeave()) return false;
            _workspaceContinuation = null; return true;
        }
        finally { _checkingWorkspaceLeave = false; }
    }

    private bool WeldingNavigationPolicy(
        HmiRouteContext target, Action continuation)
    {
        if (_restoringOwner || !IsWeldingScreen(Screen)
            || target.ScreenId == Screen) return true;
        if (IsWeldingScreen(target.ScreenId))
            return !Welding.BlocksIntraWeldingNavigation;
        _weldingContinuation = continuation;
        _checkingWeldingLeave = true;
        try
        {
            if (!Welding.RequestLeave()) return false;
            _weldingContinuation = null; return true;
        }
        finally { _checkingWeldingLeave = false; }
    }

    private void WorkspaceLeaveRequested()
    {
        if (_checkingWorkspaceLeave) return;
        var c = _workspaceContinuation; _workspaceContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void WeldingLeaveRequested()
    {
        if (_checkingWeldingLeave) return;
        var c = _weldingContinuation; _weldingContinuation = null;
        if (c != null) c(); else CloseWorkspaceCommand.Execute(null);
    }

    private void WorkspaceSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (Workspace.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!Workspace.LeavePrompt && Workspace.IsEditing
            && !Workspace.PresentationHidden)
            _workspaceContinuation = null;
        StartSurfaceChanged();
    }

    private void WeldingSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (Welding.LeavePrompt)
        { Menu.Close(); Popovers.Close(); }
        if (!Welding.LeavePrompt && Welding.HasUnsentEdits
            && !Welding.PresentationHidden)
            _weldingContinuation = null;
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
    }
}
