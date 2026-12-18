using System.Globalization;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Shell;

public sealed partial class HmiShellViewModel
{
    // Each implemented route has exactly one retained shell owner.
    public static readonly string[] ImplementedScreens=[
        "E05A-WORKSPACE-R01","E05B-MONITORING-R01","E05C-COMMISSIONING-R01",
        "E05D1-CALIBRATION-R01","E05D2-LOAD-R01","E05E-SYSTEM-R01",
        "E05D3-EXTCALIB-R01","E05F-BACKWARD-R01","UI05-ABC-WORLD-R08",
        "UI02-JOG-GENERAL-R04","UI02-JOG-KEYS-R04","UI02-ACTIVE-FRAMES-R04",
        "UI02-POSITION-R04","UI03-NAVIGATOR-R05","UI03-EDITOR-SELECTED-R06",
        "UI03-EDITOR-OPEN-R06","UI04-INTERPRETER-R07","UI04-RUNMODE-R07",
        "UI04-EXECUTION-FLOW-R07","UI04-BLOCK-MONITOR-R07",
        "UI05-FRAME-CATALOG-R08","UI05-FRAME-NUMERIC-R08",
        "UI05-FRAME-FLOW-R08","UI05-TCP-XYZ4-R08","UI05-BASE3-R08",
        "UI06-STATION-R09","UI06-COUPLING-R09","UI06-ROOT-R09",
        "UI06-OFFSET-R09","UI06-EXT-JOG-R09","UI06-CONTEXT-R09",
        "UI07-INLINE-R10","UI07-RECIPE-R10","UI07-CONTEXT-R10",
        "UI07-PROCESS-R10","UI08-IO-R11","UI08-DIAGNOSTICS-R11",
        "UI08-MESSAGES-R11","UI08-LOG-R11",
        "UI08-CALLER-STACK-R11","UI08-INTERRUPTS-R11",
        "UI09-HELP-INFO-R01",
        "UI08-USERS-R12","UI08-MAINTENANCE-R12",
        "UI08-BACKUP-R12","UI08-RESTORE-R12",
        "UI07-SUBMIT-CONFIG-R10",
        "E06-AUTEXT-CONFIG-R01","E06-AUTEXT-MONITOR-R01",
        "UI06-CELL-PACKAGE-16X10","UI06-STUDIO-JOB-16X10"];
    public bool ShowSubmitConfig => Screen == "UI07-SUBMIT-CONFIG-R10";
    public bool ShowAutExtConfig => Screen == "E06-AUTEXT-CONFIG-R01";
    public bool ShowAutExtMonitor => Screen == "E06-AUTEXT-MONITOR-R01";
    public bool ShowLogbook => Screen == "UI08-LOG-R11";
    public bool ShowCallerStack => Screen == "UI08-CALLER-STACK-R11";
    public bool ShowInterrupts => Screen == "UI08-INTERRUPTS-R11";
    public bool ShowHelpInfo => Screen == "UI09-HELP-INFO-R01";
    public string Screen => Router.Current?.ScreenId ?? "";
    private void SubmitServiceChanged(
        object? sender,
        System.ComponentModel.PropertyChangedEventArgs e)
    {
        OnPropertyChanged(nameof(SubmitService));
        OnPropertyChanged(nameof(PopupDetails));
    }
    public string QualityText =>
        $"{(Live ? Session.BackendDisplayBadge : (Options.Backend == HmiBackendKind.CoreSim ? "CORE_SIM" : "FEATURE_SIM"))} · " +
        Session.Quality.ToString().ToUpperInvariant();
    public string ShellMessage =>
        Messages.Fresh
            ? Messages.ActiveRows.LastOrDefault()?.Text ?? "No active SIM messages"
            : Session.Runtime.Fresh ? Programs.Notice : Notice;
    public string MessageCount => Messages.CountText;
    public string UiLocale =>
        string.IsNullOrEmpty(CultureInfo.CurrentUICulture.Name) ? "—"
        : CultureInfo.CurrentUICulture.Name;
    private bool Live => Session.Quality == HmiSourceQuality.Valid;
    public bool HasLiveData => Live;
    public string Rail3dLabel => Twin3dOpen ? "ON" : "OFF";
    public string Rail3dTag => Twin3dOpen ? "active-3d" : "";
    public string RailStudioTag => Screen == RobotController.UI.Hmi.Programs.StudioJobPanelViewModel.RouteScreenId ? "active-sub" : "";
    public string RailCellTag => Screen.StartsWith("UI06-", StringComparison.Ordinal) && Screen != RobotController.UI.Hmi.Programs.StudioJobPanelViewModel.RouteScreenId ? "active-sub" : "";
    public string RailNavTag => Screen == "UI03-NAVIGATOR-R05" ? "active-sub" : "";
    public string NegotiatedProtocolLabel =>
        Session.Ipc is RobotController.UI.Hmi.Bridge.GenericDaemonIpcAdapter ad
            ? (ad.IsConnected && !string.IsNullOrEmpty(ad.NegotiatedSchemaVersion) ? ad.NegotiatedSchemaVersion : "")
            : Session.Status?.ProtocolVersion is { Length: > 0 } pv ? $"ipc/{pv}" : "ipc/1.1";
    public bool IsLinkAlarm => !Live || TechPackHost.LastSafetyBanner.State != RobotHmi.Abstractions.SafetyBannerState.SafeReady;
    public string LinkStatusText => Live && !string.IsNullOrEmpty(NegotiatedProtocolLabel)
        ? $"{Session.BackendDisplayBadge} · {NegotiatedProtocolLabel}"
        : "OFFLINE · F058";
    public string MastershipStatusText => !Live ? "AUTH: OFFLINE" : Session.ControlAuthority switch {
        null or { Supported: false } => "AUTH: LEGACY", { IsLocalHolder: true } => "MASTER",
        { HeldByOther: true } a => $"HELD: {(a.HolderClientKind.StartsWith("HMI_", StringComparison.Ordinal) ? a.HolderClientKind[4..] : a.HolderClientKind)}",
        { StrictMode: true } => "REQ MASTER", _ => "COMPAT" };
    public string MastershipBadgeHex => !Live ? "#3D4E54" : Session.ControlAuthority switch {
        null or { Supported: false } => "#3B5560", { IsLocalHolder: true } => "#1E7E34",
        { HeldByOther: true } => "#B45309", { StrictMode: true } => "#8B231E", _ => "#224652" };
    public string MastershipToolTip => Session.ControlAuthority is { Connected: true, Supported: true } a
        ? $"Control Authority ({RobotHmi.Protocol.ControlAuthorityCodec.ToWireString(a.PolicyMode)}): " +
          (a.IsLocalHolder ? $"MASTER ({a.LocalClientId}, epoch #{a.LeaseEpoch}, {a.RemainingTtlMs}/{a.LeaseTtlMs} ms)"
           : a.HeldByOther ? $"HELD BY {a.HolderClientId} ({a.HolderClientKind}, epoch #{a.LeaseEpoch})"
           : a.StrictMode ? "Acquire mastership required before mutating/motion" : "Compat mode (no active lease)")
        : "Click to inspect Controller Information & Control Mastership (ICD-07)";
    private static readonly string[] JogFrames = ["JOINT", "WORLD", "BASE", "TOOL"];
    private int _jogFrameIndex;
    private long _railJogGen;
    private bool _deadmanToggleBusy;
    public string JogFrameLabel => JogFrames[_jogFrameIndex];
    public bool IsCartesianJogMode => !string.Equals(JogFrameLabel, "JOINT", StringComparison.Ordinal);
    private void CycleJogFrame()
    {
        ++_railJogGen; _jogFrameIndex = (_jogFrameIndex + 1) % JogFrames.Length;
        _ = Jog.StopAsync();
        OnPropertyChanged(nameof(JogFrameLabel));
        OnPropertyChanged(nameof(IsCartesianJogMode));
        OnPropertyChanged(nameof(RightRailSubHeader));
    }
    public bool TryGetRightRailTcpPose(out double[] pose)
    {
        pose = [];
        if (!Session.Runtime.Fresh || Session.Runtime.Facts is not { } f ||
            !f.TryGetProperty("pose_valid", out var pv) || pv.ValueKind != System.Text.Json.JsonValueKind.True)
            return false;
        if (JogFrameLabel == "BASE" && f.TryGetProperty("active_base_transform_valid", out var bv) &&
            bv.ValueKind != System.Text.Json.JsonValueKind.True)
            return false;
        string primary = JogFrameLabel == "WORLD" ? "tcp_in_world" : "tcp_in_base";
        System.Text.Json.JsonElement arr = default;
        bool has = f.TryGetProperty(primary, out arr) && arr.ValueKind == System.Text.Json.JsonValueKind.Array;
        if (!has && primary == "tcp_in_world")
        {
            string? bid = f.TryGetProperty("active_base_id", out var bEl) && bEl.ValueKind == System.Text.Json.JsonValueKind.String ? bEl.GetString() : null;
            if (RobotController.UI.Hmi.Bridge.HmiSimOpTranslator.IsIdentityBaseId(bid))
                has = f.TryGetProperty("tcp_in_base", out arr) && arr.ValueKind == System.Text.Json.JsonValueKind.Array;
        }
        if (!has || arr.GetArrayLength() != 6) return false;
        var res = new double[6]; int i = 0;
        foreach (var item in arr.EnumerateArray())
        {
            if (item.ValueKind != System.Text.Json.JsonValueKind.Number || !item.TryGetDouble(out double d) || !double.IsFinite(d)) return false;
            res[i++] = d;
        }
        pose = res;
        return true;
    }
    public bool CanJogRightRailSlot(int slotIndex)
    {
        if (IsRightRailLocked || slotIndex is < 0 or > 6) return false;
        if (slotIndex == 6) return ActiveJointCount > 6;
        if (!IsCartesianJogMode) return slotIndex < ActiveJointCount;
        return slotIndex <= 2 && TryGetRightRailTcpPose(out _);
    }
    public bool IsCellSetupLocked => Screen == "UI06-CELL-PACKAGE-16X10";
    public int ActiveJointCount =>
        Session.Runtime.Fresh && Session.Runtime.Facts is { } f
            ? (f.TryGetProperty("active_joints", out var aj) && aj.TryGetInt32(out var n) ? Math.Clamp(n, 0, 11)
                : f.TryGetProperty("joints", out var jArr) && jArr.ValueKind == System.Text.Json.JsonValueKind.Array ? Math.Min(jArr.GetArrayLength(), 6) : 0)
            : 0;
    public bool IsDeadmanHeld =>
        Session.Runtime.Fresh && (Session.Ipc is not RobotController.UI.Hmi.Bridge.GenericDaemonIpcAdapter ad || ad.DeadmanHeld) &&
        Session.Runtime.Facts is { } f && f.TryGetProperty("virtual_enable", out var en) && en.ValueKind == System.Text.Json.JsonValueKind.True;
    public bool CanEngageDeadman =>
        !IsCellSetupLocked && !CellPackage.Busy && !StudioJob.Busy && !Menu.IsOpen && Popup == null &&
        Session.CanDispatchMutators &&
        Session.Runtime.Fresh && Session.Runtime.Facts is { } f &&
        f.GetProperty("sim_mode").GetString() == "T1" && f.GetProperty("pose_valid").GetBoolean() &&
        f.GetProperty("execution_state").GetString() == "IDLE" && !f.GetProperty("worker_active").GetBoolean() &&
        !CellPackage.IsSafetyFaulted;
    public bool IsRightRailLocked => !CanEngageDeadman || !IsDeadmanHeld;
    public string RightRailSubHeader =>
        IsCellSetupLocked ? "CELL LOCK" :
        !Session.Runtime.Fresh || CellPackage.IsSafetyFaulted ? "F058 LOCK" :
        !Session.CanDispatchMutators ? "MASTERSHIP LOCK" :
        !CanEngageDeadman ? "LOCKED · T1" :
        !IsDeadmanHeld ? "HOLD EN (T1)" :
        IsCartesianJogMode ? $"{JogFrameLabel} · XYZ" : "1:1 JOG OK";
    public async Task ToggleDeadmanEnableAsync()
    {
        if (_deadmanToggleBusy) return;
        _deadmanToggleBusy = true;
        try
        {
            if (IsDeadmanHeld || (Session.Ipc is RobotController.UI.Hmi.Bridge.GenericDaemonIpcAdapter a0 && a0.DeadmanHeld))
            {
                ++_railJogGen; await Jog.StopAsync();
                if (Session.Ipc is RobotController.UI.Hmi.Bridge.GenericDaemonIpcAdapter a1) a1.SetDeadmanHeld(false);
                try { if (Session.State.IsConnected) await Session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = false }); } catch { }
                Refresh(); return;
            }
            if (Session.State.IsConnected) await Session.Runtime.SyncAsync();
            if (!CanEngageDeadman) return;
            try { await Session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = true }); }
            catch { if (Session.Ipc is RobotController.UI.Hmi.Bridge.GenericDaemonIpcAdapter ad) ad.SetDeadmanHeld(false); Refresh(); }
        }
        finally { _deadmanToggleBusy = false; }
    }
    public async Task BeginRightRailJogAsync(int axis, int direction)
    {
        long gen = ++_railJogGen;
        string frame = JogFrameLabel;
        if (axis is < 0 or > 6) return;
        if (axis < 6 && frame != "JOINT" && axis is 3 or 4 or 5)
        {
            await Jog.BeginCartesianAsync(frame, axis, direction);
            OnPropertyChanged(nameof(JogError)); OnPropertyChanged(nameof(RightRailSubHeader));
            return;
        }
        if (Session.State.IsConnected) await Session.Runtime.SyncAsync();
        if (gen != _railJogGen || IsRightRailLocked || !string.Equals(frame, JogFrameLabel, StringComparison.Ordinal)) return;
        if (axis == 6 || frame == "JOINT")
        {
            if (axis >= ActiveJointCount) return;
            await Jog.BeginAsync(axis, direction);
        }
        else
        {
            if (!TryGetRightRailTcpPose(out _)) return;
            await Jog.BeginCartesianAsync(frame, axis, direction);
        }
        OnPropertyChanged(nameof(JogError)); OnPropertyChanged(nameof(RightRailSubHeader));
    }
    public async Task StopRightRailJogAsync()
    {
        ++_railJogGen; await Jog.StopAsync();
        OnPropertyChanged(nameof(JogError)); OnPropertyChanged(nameof(RightRailSubHeader));
    }
    public double ProgramThumbLeft =>
        328 + Math.Clamp((Popovers.Confirmed("program") ?? 1) - 1, 0, 99) * 228.0 / 99;
    public double JogThumbLeft =>
        328 + Math.Clamp((Popovers.Confirmed("jog") ?? 1) - 1, 0, 99) * 228.0 / 99;
    public string Identity => Live ? Session.BackendDisplayBadge : "—";
    public string SelectedProgram => HmiProgramPresentation.Loaded(Session.Runtime);
    public string Interpreter =>
        Session.Runtime.Fresh && Session.Runtime.Facts is {} f
            ? "R\n" + (f.GetProperty("execution_state").GetString() switch
                { "COMPLETED"=>"END", "RUNNING"=>"RUN", "STOPPED"=>"STOP",
                  "STOPPING"=>"STOP…", "ERROR"=>"ERR", "PAUSED"=>"PAUSE",
                  "STEPPING"=>"STEP", "IDLE"=>"IDLE", _=>"?" })
            : "R\n?";
    public string Mode =>
        Session.Runtime.Fresh && Session.Runtime.Facts is {} f
            ? f.GetProperty("sim_mode").GetString()! : "—";
    public string ProgramOverride =>
        Session.Runtime.Fresh
            ? Popovers.Confirmed("program")?.ToString(CultureInfo.InvariantCulture) ?? "—"
            : "—";
    public string JogOverride =>
        Session.Runtime.Fresh
            ? Popovers.Confirmed("jog")?.ToString(CultureInfo.InvariantCulture) ?? "—"
            : "—";
    public string RunMode => Programs.RunModeText;
    public HmiActiveFrames? ActiveFrames => HmiActiveFrames.Read(Session.Runtime);
    public string Tool => ActiveFrames?.Tool.Name ?? "—";
    public string Base => ActiveFrames?.Base.Name ?? "—";
    public string ActiveFrameDetails =>
        ActiveFrames?.Details
        ?? "Active Tool/Base UNKNOWN · fresh IDs and revisions required";
    public string JogError => Jog.Error ?? "";
    public string Notice =>
        Session.Runtime.LastError is {} error
            ? Session.Message + " · HMI UNKNOWN: " + error
            : Session.Message;
    public string PopupTitle => Popup switch
    {
        "identity"=>"Robot / controller information",
        "program"=>"Selected program",
        "submit"=>"Submit interpreter",
        "drive"=>"Motion conditions",
        "interpreter"=>"Robot interpreter",
        "mode"=>"Operating mode",
        "override"=>"Overrides",
        "runmode"=>"Program run mode",
        "frames"=>"Act. Tool/Base",
        "increment"=>"Incremental jogging", _=>""
    };
    private string FormatIdentityPopupDetails()
    {
        var lines = new List<string>(6)
        {
            $"Source: {Session.Status?.DriverName ?? "—"}",
            $"Session: {Session.State.SourceSession ?? "—"}",
            QualityText
        };
        if (Live)
        {
            if (!string.IsNullOrEmpty(NegotiatedProtocolLabel))
                lines.Add($"Protocol: {NegotiatedProtocolLabel}");
            if (Session.DriverFamily is not null || Session.ExecutionModel is not null)
                lines.Add($"Backend: {Session.Status?.BackendKind ?? Session.BackendKind ?? "—"} / {Session.DriverFamily ?? "—"} / {Session.ExecutionModel ?? "—"} (hardware_validated={Session.HardwareValidated.ToString().ToLowerInvariant()})");
            if (TechPackHost.ActiveControllerCapabilities is { } caps)
            {
                bool enforced = Session.ControlAuthority is { Connected: true, Supported: true } ca ? (ca.StrictMode || ca.MastershipActive) : caps.ControlAuthority.ExclusiveMastershipEnforced;
                string roleModel = enforced ? RobotHmi.Protocol.ControlAuthorityConstants.RoleModelLeaseScoped : caps.ControlAuthority.RoleModel;
                lines.Add($"Morphology: {(caps.Morphology.Configured ? caps.Morphology.ActiveModelId : "UNCONFIGURED")} ({caps.Morphology.KinematicsFamily}, arm={caps.Morphology.ArmDof}, ext={caps.Morphology.NumExternalAxes})");
                lines.Add($"Authority: {roleModel} (mastership={enforced.ToString().ToLowerInvariant()}, live_arc={caps.Process.LiveArcExecutionAuthorized.ToString().ToLowerInvariant()})");
            }
            if (Session.ControlAuthority is { Connected: true, Supported: true } auth)
            {
                string state = auth.IsLocalHolder ? $"MASTER ({auth.LocalClientId}, epoch={auth.LeaseEpoch})"
                    : auth.HeldByOther ? $"HELD_BY_OTHER ({auth.HolderClientId}/{auth.HolderClientKind}, epoch={auth.LeaseEpoch})"
                    : auth.StrictMode ? "STRICT_REQUIRED (none)" : "COMPAT_NONE";
                lines.Add($"Mastership: {state} · policy={RobotHmi.Protocol.ControlAuthorityCodec.ToWireString(auth.PolicyMode)}");
            }
        }
        return string.Join("\n", lines);
    }

    public string PopupDetails => Popup switch
    {
        "identity" => FormatIdentityPopupDetails(),
        "program" =>
            $"{SelectedProgram}\n{Programs.RevisionText}\n{Programs.ExecutionText}",
        "submit" => SubmitService.StatusDetail,
        "drive" =>
            "Physical safety / drive permission: UNKNOWN\n" +
            "Display only. No Enable, Reset or Start command.",
        "interpreter" =>
            $"{Programs.ExecutionText}\nMotion phase: UNKNOWN",
        "mode" =>
            $"Confirmed SIM context: {Mode}\nPhysical selector: UNSUPPORTED",
        "override" =>
            $"Program override: {ProgramOverride} %\n" +
            $"Jog override: {JogOverride} %\n" +
            "Apply unavailable until correlated readback contract is integrated.",
        "runmode" =>
            $"Reported $PRO_MODE: {RunMode}\n" +
            "Open General for the shared view. Changing a view never starts execution.",
        "frames" => ActiveFrameDetails,
        "increment" =>
            "Robot joint & Cartesian XYZ continuous Jog · 250 ms core lease\n" +
            "Activate T1 Deadman on the right rail. Cartesian A/B/C orientation Jog locked (ORI LOCK).",
        _ => ""
    };
    private bool IsGenericNdofFacts(System.Text.Json.JsonElement f) =>
        f.TryGetProperty("active_joints", out _) || f.TryGetProperty("joint_kind_mask11", out _) || f.TryGetProperty("backend_kind", out _);

    private double[]? PositionSample
    {
        get
        {
            if (!Session.Runtime.Fresh
                || Session.Runtime.Facts is not { } f
                || !f.TryGetProperty("pose_valid", out var valid)
                || valid.ValueKind != System.Text.Json.JsonValueKind.True
                || !f.TryGetProperty("joints", out var joints)
                || joints.ValueKind != System.Text.Json.JsonValueKind.Array)
                return null;
            if (IsGenericNdofFacts(f))
                return KukaBackendAndAxisProjection.TryValidateJoints3To11(joints, out var ndof) ? ndof : null;
            if (joints.GetArrayLength() != 8) return null;
            var values = new List<double>(8);
            foreach (var value in joints.EnumerateArray())
            {
                if (value.ValueKind != System.Text.Json.JsonValueKind.Number
                    || !value.TryGetDouble(out var d) || !double.IsFinite(d))
                    return null;
                values.Add(d);
            }
            return values.ToArray();
        }
    }
    public string PositionQuality => PositionSample != null
        ? $"{Session.BackendDisplayBadge} · fresh joint sample · motor feedback unavailable"
        : "Actual position UNKNOWN · fresh valid SIM sample required";
    public IReadOnlyList<string[]> AxisRows
    {
        get
        {
            var sample = PositionSample;
            if (Session.Runtime.Fresh && Session.Runtime.Facts is { } f && IsGenericNdofFacts(f))
            {
                var proj = sample is not null ? Session.Runtime.ProjectKuka8DisplayView() : KukaBackendAndAxisProjection.ProjectKuka8DisplayView(null, 0);
                ushort mask = f.TryGetProperty("joint_kind_mask11", out var mEl) && mEl.TryGetUInt16(out var mv) ? mv : (ushort)0;
                return Enumerable.Range(0, 16).Select(i =>
                {
                    if (i < 8)
                    {
                        var c = proj[i];
                        string unitLabel = c.Configured ? $"[{c.Unit}]" : "[—]";
                        string valText = c.Configured && c.Value is { } v ? v.ToString("F2", CultureInfo.InvariantCulture) : "—";
                        return new[] { $"{c.SlotName} {unitLabel}", valText, "—" };
                    }
                    if (sample is not null && i < sample.Length && i < 11)
                    {
                        string u = ((mask >> i) & 1) != 0 ? "mm" : "deg";
                        return new[] { $"E{i - 5} [{u}]", sample[i].ToString("F2", CultureInfo.InvariantCulture), "—" };
                    }
                    return new[] { "", "", "" };
                }).ToArray();
            }
            return Enumerable.Range(0, 16).Select(i => new[]
            {
                i < 6 ? $"J{i + 1} [deg]"
                    : i < 8 ? $"E{i - 5} [—]" : "",
                i < 6 && sample != null
                    ? sample[i].ToString("F2", CultureInfo.InvariantCulture)
                    : i < 8 ? "—" : "",
                i < 8 ? "—" : ""
            }).ToArray();
        }
    }
}
