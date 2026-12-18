using System.Globalization;
using System.Text.Json;
namespace RobotController.UI.Hmi.Shell;

public sealed partial class HmiShellViewModel
{
    private async Task ContextAsync(string role, string mode)
    {
        try
        {
            KeysActive = false;
            await Jog.StopAsync();
            await Session.Runtime.SendAsync("CONTEXT",
                new() { ["role"] = role, ["mode"] = mode });
            if (!Session.Runtime.Fresh
                || Session.Runtime.Facts is not { } f
                || f.GetProperty("role").GetString() != role
                || f.GetProperty("sim_mode").GetString() != mode)
                throw new InvalidOperationException(
                    "Context accepted; readback UNKNOWN/mismatched");
            Programs.Notice =
                $"SIM {role}/{mode} confirmed by core. " +
                "Explicit Select required before Start.";
        }
        catch (Exception ex) { Programs.Notice = ex.Message; }
    }

    private void EditorEntry(bool selected) =>
        Router.Navigate(new(selected
            ? "UI03-EDITOR-SELECTED-R06"
            : "UI03-EDITOR-OPEN-R06"));

    private void EditorClosed() =>
        Router.Navigate(new("UI03-NAVIGATOR-R05"));

    private void PopupClosed()
    {
        Popup = null;
        OnPropertyChanged(string.Empty);
    }

    private void PopupChanged(
        object? sender,
        System.ComponentModel.PropertyChangedEventArgs args)
    {
        var next = Popovers.IsOpen ? Popovers.Slot : null;
        if (next != null && next != Popup)
        {
            KeysActive = false;
            Menu.Close();
            _ = ReleaseVirtualInputsAsync();
        }
        Popup = next;
        StartSurfaceChanged();
        OnPropertyChanged(string.Empty);
    }

    private void PopupNavigate(string id)
    {
        if (id == "UI01-MENU-R04") { Menu.Open(); return; }
        if (Router.IsAvailable(id)) Router.Navigate(new(id));
        else Programs.Notice = "Destination not yet integrated: " + id;
    }

    private void MonitorNavigate(string id)
    {
        if (id == "menu") { Menu.Open(); return; }
        if (id == "close")
        {
            if (!Router.Back()) Router.Navigate(new("UI03-NAVIGATOR-R05"));
            return;
        }
        if (Router.IsAvailable(id)) Router.Navigate(new(id));
    }

    private void SubmitNavigate(string id)
    {
        if (id == "menu") { Menu.Open(); return; }
        if (id is "s-popover" or "popover:submit")
        {
            Menu.Close(); Popovers.Open("submit"); Refresh();
            return;
        }
        if (id == "close") { MonitorNavigate("close"); return; }
        if (id == "UI08-INTERRUPTS-R11")
        {
            if (Router.Navigate(new("UI08-INTERRUPTS-R11"))
                && Interrupts.InterpreterTarget != "Submit")
                Interrupts.ToggleInterpreterCommand.Execute(null);
            return;
        }
        NavigateTo(id);
    }

    private void CallerStackShowInEditor(string module, int line)
    {
        var safeLine = Math.Max(1, line);
        Programs.InspectCallerFrameReadOnly(module, safeLine);
        Router.Navigate(new("UI03-EDITOR-SELECTED-R06", module, Caret: safeLine));
    }

    private bool HiddenServiceTransaction =>
        Service.Busy && Service.Hidden && !Service.DialogOpen
        && Service.TransactionKind is "Maintenance" or "Backup" or "Restore";

    private void NavigateTo(string? id)
    {
        if (id == null) return;
        Menu.Close(); Popovers.Close();
        var recent = HiddenServiceTransaction
            && id == Service.TransactionPage && Router.Recent.Contains(id);
        _servicePresentationNavigation = recent;
        try
        {
            if (Router.Navigate(new(id)) && recent)
                Service.RecentCommand.Execute(null);
        }
        finally { _servicePresentationNavigation = false; }
    }

    private void ServiceNavigate(string id)
    {
        if (id != "close") { MonitorNavigate(id); return; }
        if (!IsServiceScreen(Screen)) return;
        _servicePresentationNavigation = HiddenServiceTransaction;
        try
        {
            if (!Router.Back()) Router.Navigate(new("UI03-NAVIGATOR-R05"));
        }
        finally { _servicePresentationNavigation = false; }
    }

    private void StationNavigate(string id)
    {
        if (id == "menu") { Menu.Open(); return; }
        if (Router.IsAvailable(id)) Router.Navigate(new(id));
    }

    private void StationGroupChanged()
    {
        KeysActive = false;
        _ = ReleaseVirtualInputsAsync();
        Refresh();
    }

    private void RouteChanged()
    {
        var sel = Router.Current?.SelectionId;
        if (Screen == "E05A-WORKSPACE-R01") Workspace.OpenPage();
        if (Screen == "E05B-MONITORING-R01") Monitoring.OpenPage(sel);
        if (Screen == "E05C-COMMISSIONING-R01") Commissioning.OpenPage(sel);
        if (Screen == "E05D1-CALIBRATION-R01") CalibrationExtensions.OpenPage(sel);
        if (Screen == "UI05-ABC-WORLD-R08") CalibrationExtensions.OpenPage("abc-world");
        if (Screen == "E05D2-LOAD-R01") LoadLongText.OpenPage(sel);
        if (Screen == "E05E-SYSTEM-R01") SystemConfig.OpenPage(sel);
        if (Screen == "E05D3-EXTCALIB-R01") ExternalCalibration.OpenPage(sel);
        if (Screen == "E05F-BACKWARD-R01") BackwardMotion.OpenPage(sel);
        if (IsWeldingScreen(Screen)) Welding.OpenPage(Screen);
        if (Screen == "UI07-SUBMIT-CONFIG-R10") SubmitConfig.OpenPage(sel);
        if (Screen == "E06-AUTEXT-CONFIG-R01") AutExtConfig.OpenPage(sel);
        if (Screen == "E06-AUTEXT-MONITOR-R01") AutExtMonitor.OpenPage(sel);
        if (Screen == "UI03-NAVIGATOR-R05" && sel == "system") Programs.OpenSystemFolder();
        if (Screen is "UI08-MESSAGES-R11") Messages.OpenPage(false);
        if (Screen == "UI08-LOG-R11") Logbook.OpenPage(sel);
        if (Screen == "UI08-CALLER-STACK-R11") CallerStack.OpenPage();
        if (Screen == "UI08-INTERRUPTS-R11") Interrupts.OpenPage();
        if (Screen == "UI09-HELP-INFO-R01") HelpInfo.OpenPage(sel);
        if (IsServiceScreen(Screen)) Service.OpenPage(Screen);
        else Service.LeavePage();
        if (Screen is "UI08-IO-R11" or "UI08-DIAGNOSTICS-R11")
            Monitor.OpenPage(Screen == "UI08-DIAGNOSTICS-R11");
        else Monitor.LeavePage();
        if (Screen == "UI06-CELL-PACKAGE-16X10")
            CellPackage.OpenPage();
        else if (Screen == "UI06-STUDIO-JOB-16X10")
            StudioJob.OpenPage();
        else if (Screen.StartsWith("UI06-", StringComparison.Ordinal))
            Station.OpenPage(sel == "rail" ? "RailProcedure"
                : sel == "measured"
                    ? (Screen == "UI06-ROOT-R09" ? "RootProcedure" : "OffsetProcedure")
                    : Screen switch
                    {
                        "UI06-COUPLING-R09" => "Coupling",
                        "UI06-ROOT-R09" => "Root",
                        "UI06-OFFSET-R09" => "Offset",
                        "UI06-EXT-JOG-R09" => "Jog",
                        _ => "Station"
                    });
        if (Screen.StartsWith("UI05-", StringComparison.Ordinal)
            && Screen != "UI05-ABC-WORLD-R08")
        {
            if (sel is "tool" or "base") Frames.SwitchKindCommand.Execute(sel);
            if (Screen is "UI05-TCP-XYZ4-R08" or "UI05-BASE3-R08")
                Frames.BeginMeasuredCommand.Execute(null);
            if (Screen == "UI05-FRAME-NUMERIC-R08") Frames.NumericCommand.Execute(null);
        }
        if (!_restoringOwner)
        {
            if (!HasWorkspaceClose) _ownerReturns.Clear();
            else if (_lastRoute is { } previous && Screen != previous.ScreenId
                && !(IsOptions(Screen) && IsOptions(previous.ScreenId))
                && !(IsCalibrationExtScreen(Screen) && IsCalibrationExtScreen(previous.ScreenId))
                && !(IsWeldingScreen(Screen) && IsWeldingScreen(previous.ScreenId))
                && _ownerReturns.Last?.Value != previous)
            {
                if (_ownerReturns.Count >= MaxOwnerReturns) _ownerReturns.RemoveFirst();
                _ownerReturns.AddLast(previous);
            }
        }
        _lastRoute = Router.Current;
        KeysActive = false;
        Menu.Close(); Popovers.Close();
        Programs.CommandsOpen = false;
        _ = ReleaseVirtualInputsAsync();
        Refresh();
    }

    private readonly object _refreshGate = new();
    private long _lastRefreshMs;
    private (bool IsConnected, RobotController.UI.Hmi.Foundation.HmiSourceQuality Quality, string Badge, string Proto, string? State, string? Mode, bool AuthCanMutate, bool AuthLocal, bool AuthOther, ulong AuthEpoch) _lastSessionSig;
    private (bool, RobotController.UI.Hmi.Foundation.HmiSourceQuality, string, string, string?, string?, bool, bool, bool, ulong) BuildSessionSig()
    {
        var a = Session.ControlAuthority;
        return (Session.State.IsConnected, Session.Quality, Session.BackendDisplayBadge, NegotiatedProtocolLabel, Session.Status?.State, Session.Status?.Mode,
            Session.CanDispatchMutators, a?.IsLocalHolder ?? false, a?.HeldByOther ?? false, a?.LeaseEpoch ?? 0UL);
    }
    private void OnSessionChanged()
    {
        lock (_refreshGate)
        {
            SyncDynamicCapabilitiesFromAdapter();
            var sig = BuildSessionSig();
            bool steadyConn = sig.Item1 == _lastSessionSig.IsConnected && sig.Item2 == _lastSessionSig.Quality &&
                sig.Item7 == _lastSessionSig.AuthCanMutate && sig.Item8 == _lastSessionSig.AuthLocal &&
                sig.Item9 == _lastSessionSig.AuthOther && sig.Item10 == _lastSessionSig.AuthEpoch;
            if (sig.Item1 && sig.Item2 == RobotController.UI.Hmi.Foundation.HmiSourceQuality.Valid && sig == _lastSessionSig && Environment.TickCount64 - _lastRefreshMs < 80) return;
            RefreshCore(full: !steadyConn);
        }
    }

    private void RuntimeChanged()
    {
        lock (_refreshGate)
        {
            if (Session.Runtime.Facts is { } f)
            {
                foreach (var (key, list) in new[] { ("tools", Tools), ("bases", Bases) })
                {
                    var incoming = f.GetProperty(key).EnumerateArray()
                        .Select(t => new FrameChoice(
                            t.GetProperty("id").GetString()!,
                            t.GetProperty("name").GetString()!)).ToArray();
                    if (!incoming.SequenceEqual(list))
                    {
                        list.Clear();
                        foreach (var item in incoming) list.Add(item);
                    }
                }
                SelectedTool ??= Tools.FirstOrDefault(
                    t => t.Id == f.GetProperty("active_tool_id").GetString());
                SelectedBase ??= Bases.FirstOrDefault(
                    t => t.Id == f.GetProperty("active_base_id").GetString());
            }
            bool steady = _lastSessionSig.IsConnected == Session.State.IsConnected && _lastSessionSig.Quality == Session.Quality;
            RefreshCore(full: !steady);
        }
    }

    private void Refresh()
    {
        lock (_refreshGate) RefreshCore(full: true);
    }

    private static readonly string[] LiveTickProps =
    [
        nameof(QualityText), nameof(ShellMessage), nameof(MessageCount), nameof(HasLiveData), nameof(IsLinkAlarm), nameof(LinkStatusText),
        nameof(MastershipStatusText), nameof(MastershipBadgeHex), nameof(MastershipToolTip),
        nameof(Identity), nameof(SelectedProgram), nameof(Interpreter), nameof(Mode), nameof(ProgramOverride), nameof(JogOverride), nameof(ProgramThumbLeft), nameof(JogThumbLeft), nameof(RunMode),
        nameof(ActiveFrames), nameof(Tool), nameof(Base), nameof(ActiveFrameDetails), nameof(JogError), nameof(Notice), nameof(PopupDetails),
        nameof(CanJog), nameof(KeysAvailable), nameof(CanStartT1), nameof(CanHoldStartT1), nameof(StartSurfaceClear), nameof(MessageCommandsAvailable),
        nameof(IsDeadmanHeld), nameof(CanEngageDeadman), nameof(IsRightRailLocked), nameof(RightRailSubHeader), nameof(ActiveJointCount)
    ];

    private void RefreshCore(bool full = true)
    {
        SyncDynamicCapabilitiesFromAdapter();
        _lastSessionSig = BuildSessionSig();
        _lastRefreshMs = Environment.TickCount64;
        CellPackage.SyncFromCatalogAndRuntime(); Messages.Refresh();
        if (full)
        {
            Frames.Refresh(); Station.Refresh(); Monitor.Refresh();
            Logbook.Refresh(); CallerStack.Refresh();
            Interrupts.Refresh(); HelpInfo.Refresh();
            SubmitConfig.Refresh(); Service.Refresh();
        }
        if ((!Session.Runtime.Fresh && !Session.Runtime.IsSyncInFlight) || !Session.CanDispatchMutators)
        {
            KeysActive = false;
            if (Jog.HasIntent) _ = Jog.StopAsync();
            if (Programs.StartHold.HasIntent) _ = Programs.ReleaseStartAsync();
        }
        if (full) OnPropertyChanged(string.Empty);
        else
        {
            foreach (var p in LiveTickProps) OnPropertyChanged(p);
            if (Screen == "UI02-POSITION-R04") { OnPropertyChanged(nameof(PositionQuality)); OnPropertyChanged(nameof(AxisRows)); }
        }
        RunAutCommand?.NotifyCanExecuteChanged();
        ConnectCommand.NotifyCanExecuteChanged();
        DisconnectCommand.NotifyCanExecuteChanged();
        Programs.Refresh();
    }

    private void FrameSurfaceChanged(
        object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        StartSurfaceChanged();
        OnPropertyChanged(nameof(MessageCommandsAvailable));
        OnPropertyChanged(nameof(ShellMessage));
        OnPropertyChanged(nameof(MessageCount));
    }

    public void Dispose()
    {
        Router.NavigationPolicy = null;
        DisposeStageBWorkspaces();
        Welding.LeaveRequested -= WeldingLeaveRequested;
        Welding.PropertyChanged -= WeldingSurfaceChanged; Welding.Dispose();
        BackwardMotion.LeaveRequested -= BackwardMotionLeaveRequested;
        BackwardMotion.NavigationRequested -= MonitorNavigate;
        BackwardMotion.PropertyChanged -= BackwardMotionSurfaceChanged; BackwardMotion.Dispose();
        ExternalCalibration.LeaveRequested -= ExternalCalibrationLeaveRequested;
        ExternalCalibration.NavigationRequested -= MonitorNavigate;
        ExternalCalibration.PropertyChanged -= ExternalCalibrationSurfaceChanged; ExternalCalibration.Dispose();
        SystemConfig.LeaveRequested -= SystemConfigLeaveRequested;
        SystemConfig.NavigationRequested -= MonitorNavigate;
        SystemConfig.PropertyChanged -= SystemConfigSurfaceChanged; SystemConfig.Dispose();
        LoadLongText.LeaveRequested -= LoadLongTextLeaveRequested;
        LoadLongText.PropertyChanged -= LoadLongTextSurfaceChanged; LoadLongText.Dispose();
        CalibrationExtensions.LeaveRequested -= CalibrationExtLeaveRequested;
        CalibrationExtensions.PropertyChanged -= CalibrationExtSurfaceChanged; CalibrationExtensions.Dispose();
        Commissioning.LeaveRequested -= CommissioningLeaveRequested;
        Commissioning.PropertyChanged -= CommissioningSurfaceChanged; Commissioning.Dispose();
        Monitoring.LeaveRequested -= MonitoringLeaveRequested;
        Monitoring.PropertyChanged -= MonitoringSurfaceChanged; Monitoring.Dispose();
        Workspace.LeaveRequested -= WorkspaceLeaveRequested;
        Workspace.PropertyChanged -= WorkspaceSurfaceChanged; Workspace.Dispose();
        Messages.NavigationRequested -= MonitorNavigate;
        Messages.PropertyChanged -= FrameSurfaceChanged; Messages.Dispose();
        Service.NavigationRequested -= ServiceNavigate;
        Service.PropertyChanged -= FrameSurfaceChanged; Service.Dispose();
        Monitor.NavigationRequested -= MonitorNavigate;
        Monitor.PropertyChanged -= FrameSurfaceChanged; Monitor.Dispose();
        Station.NavigationRequested -= StationNavigate;
        Station.PropertyChanged -= FrameSurfaceChanged;
        Station.GroupChanged -= StationGroupChanged; Station.Dispose();
        CellPackage.Dispose();
        StudioJob.PropertyChanged -= OnStudioJobPropertyChanged;
        Frames.OpenMenu -= Menu.Open;
        Frames.PropertyChanged -= FrameSurfaceChanged; Frames.Dispose();
        Session.Changed -= OnSessionChanged; Router.Changed -= RouteChanged;
        Session.Runtime.Changed -= RuntimeChanged;
        Programs.EditorEntryRequested -= EditorEntry;
        Programs.NavigatorEntryRequested -= EditorClosed;
        Programs.NavigationRequested -= NavigateTo;
        Programs.PropertyChanged -= ProgramSurfaceChanged; Programs.Dispose();
        Menu.PropertyChanged -= MenuSurfaceChanged;
        Popovers.Closed -= PopupClosed; Popovers.Navigate -= PopupNavigate;
        Popovers.PropertyChanged -= PopupChanged; Popovers.Dispose();
        Session.Dispose();
    }
}
