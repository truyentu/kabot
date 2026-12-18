using System.Diagnostics;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.Move;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U6 R3 4-group safety &amp; Golden verification suite:
/// M5-01..M5-06, CI-U2-DEBT-01 (#1/#2), G-POS-05/06, G-NEG-01/02/05/06/11,
/// Unit, Property, >=10,500 Fuzz, and Real-TCP ZmtpMockServer Timing (&lt;50 ms &amp; &lt;=250 ms).
/// </summary>
public sealed class CobotMoveJogDeadmanAndNdofR3Tests
{
    private sealed class WireSpyTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload, int TimeoutMs)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto?>? BeforeSend { get; set; }
        public Func<string, JsonObject?, IpcEnvelopeDto, IpcEnvelopeDto>? RewriteReply { get; set; }
        public IReadOnlyList<(string Type, JsonObject? Payload, int TimeoutMs)> SnapshotRequests() { lock (_gate) return [.. _sent]; }
        public void ClearRequests() { lock (_gate) _sent.Clear(); }
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var copy = payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject;
            lock (_gate) _sent.Add((type, copy, timeoutMs));
            if (BeforeSend is not null && BeforeSend(type, payload) is { } synthetic) return synthetic;
            var reply = inner.SendRequest(type, correlationId, payload, timeoutMs);
            return RewriteReply is not null ? RewriteReply(type, payload, reply) : reply;
        }
        public void Dispose() => inner.Dispose();
    }

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));

    private static void PressButton(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, true);
        var props = new PointerPointProperties(RawInputModifiers.LeftMouseButton, PointerUpdateKind.LeftButtonPressed);
        b.RaiseEvent(new PointerPressedEventArgs(b, ptr, b, new Point(10, 10), 1, props, KeyModifiers.None));
    }

    private static void ReleaseButton(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, false);
        var props = new PointerPointProperties(RawInputModifiers.None, PointerUpdateKind.LeftButtonReleased);
        b.RaiseEvent(new PointerReleasedEventArgs(b, ptr, b, new Point(10, 10), 2, props, KeyModifiers.None, MouseButton.Left));
    }

    private static void LoseCapture(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, false);
        b.RaiseEvent(new PointerCaptureLostEventArgs(b, ptr));
    }

    private static void ExitButton(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, false);
        var props = new PointerPointProperties(RawInputModifiers.LeftMouseButton, PointerUpdateKind.Other);
        b.RaiseEvent(new PointerEventArgs(InputElement.PointerExitedEvent, b, ptr, b, new Point(-5, -5), 3, props, KeyModifiers.None));
    }

    private static void FlushUi() => Dispatcher.UIThread.RunJobs();

    private static SafetyBannerEvaluation SafeEval() =>
        new(SafetyBannerState.SafeReady, "SAFE READY", false, false, "SAFE_READY");

    private static SafetyBannerEvaluation StaleEval() =>
        new(SafetyBannerState.StaleTelemetry, SafetyBannerGuard.StaleTelemetryBanner, true, true, "STALE");

    private static TelemetrySnapshotV11 MakeSnap(
        int activeJoints = 6,
        int armDof = 6,
        ushort mask = 0,
        double[]? q11 = null,
        double[]? qMin11 = null,
        double[]? qMax11 = null,
        double[]? tcpXyzMm = null,
        double[]? tcpRpyRad = null,
        string tcpId = "weld_torch_01",
        CellOperatingMode mode = CellOperatingMode.ManualT1,
        string runnerState = "IDLE",
        int violationCode = 0,
        int recordedWaypoints = 0,
        string orchState = "IDLE",
        ConnectionFreshnessState freshness = ConnectionFreshnessState.ConnectedFresh)
    {
        double[] q = q11 ?? new double[11];
        double[] q6 = new double[6];
        Array.Copy(q, q6, Math.Min(6, q.Length));
        var jp = new JointPositionsDto(
            QRad: q6, QdRadS: new double[6], TcpId: tcpId, FrameId: "base",
            TcpXyzMm: tcpXyzMm ?? [450.0, -120.5, 310.25],
            TcpRpyRad: tcpRpyRad ?? [HmiUnits.DegToRad(10.0), HmiUnits.DegToRad(90.0), HmiUnits.DegToRad(-45.0)],
            ActiveJoints: activeJoints, ArmDof: armDof, JointKindMask11: mask,
            Q11: q, QMin11: qMin11, QMax11: qMax11);
        var st = new StatusSnapshotDto(
            Configured: true, IsHomed: true, SpeedOverride: 0.25, RunnerState: runnerState,
            OperationMode: IpcCodec.ToWireString(mode), JobState: "IDLE", JobId: "",
            CurrentSegment: 0, TotalSegments: 0, RecordedWaypoints: recordedWaypoints, LastViolationCode: violationCode);
        var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ACCEPT", violationCode, false, false);
        var bs = new BurstStatusExtensionDto(
            SourceSpanDto.Empty, "READY_AT_LINE", orchState, "GO", true, false, false, true, false, false, false, false, "", HmiUserRoleWire.Expert);
        var ws = new WeldStateSnapshotDto(
            true, true, "mig_1", "IDLE", "", "NONE", 0, 10,
            false, false, false, true, false, false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0);
        return new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 10, 1000, freshness, mode, st, bs, io, jp, ws, null, null, null, false);
    }

    private static void ElevateToExpert(OmniCoreMainWindow win, CobotDaemonClient dc)
    {
        Assert.True(dc.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
        win.ShellHost.SetUserRole(HmiUserRole.Expert);
        win.SyncNavAccessGates();
        _ = dc.PollNow();
        FlushUi();
    }

    private static JsonObject BuildJointPositionsPayload(
        int activeJoints, int armDof, ushort mask, double[] q11, double[] tcpXyzMm, double[] tcpRpyRad, string tcpId = "weld_torch_01")
    {
        var q6 = new JsonArray(); for (int i = 0; i < 6; i++) q6.Add(i < q11.Length ? q11[i] : 0.0);
        var qd6 = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        var qArr = new JsonArray(); for (int i = 0; i < 11; i++) qArr.Add(i < q11.Length ? q11[i] : 0.0);
        var qdArr = new JsonArray(); for (int i = 0; i < 11; i++) qdArr.Add(0.0);
        return new JsonObject
        {
            ["ok"] = true, ["q_rad"] = q6, ["qd_rad_s"] = qd6, ["tcp_id"] = tcpId, ["frame_id"] = "base",
            ["tcp_xyz_mm"] = new JsonArray(tcpXyzMm[0], tcpXyzMm[1], tcpXyzMm[2]),
            ["tcp_rpy_rad"] = new JsonArray(tcpRpyRad[0], tcpRpyRad[1], tcpRpyRad[2]),
            ["active_joints"] = activeJoints, ["arm_dof"] = armDof, ["joint_kind_mask11"] = mask,
            ["q11"] = qArr, ["qd11"] = qdArr
        };
    }

    private static JsonObject BuildExtAxesPayload(
        bool calibCorrupt = false,
        bool verified = true,
        bool includeTrack = false,
        double e1Deg = 10.0,
        double e2Deg = -15.0)
    {
        var axes = new JsonArray();
        if (includeTrack)
        {
            axes.Add(new JsonObject
            {
                ["index"] = 6, ["name"] = "E1", ["type"] = "prismatic",
                ["q_rad"] = 0.25, ["qd_rad_s"] = 0.0, ["q_mm"] = 250.0,
                ["q_min_rad"] = 0.0, ["q_max_rad"] = 2.0
            });
            axes.Add(new JsonObject
            {
                ["index"] = 7, ["name"] = "E2", ["type"] = "rotary",
                ["q_rad"] = HmiUnits.DegToRad(e1Deg), ["qd_rad_s"] = 0.0, ["q_deg"] = e1Deg,
                ["q_min_rad"] = HmiUnits.DegToRad(-90.0), ["q_max_rad"] = HmiUnits.DegToRad(90.0)
            });
            axes.Add(new JsonObject
            {
                ["index"] = 8, ["name"] = "E3", ["type"] = "rotary",
                ["q_rad"] = HmiUnits.DegToRad(e2Deg), ["qd_rad_s"] = 0.0, ["q_deg"] = e2Deg,
                ["q_min_rad"] = HmiUnits.DegToRad(-180.0), ["q_max_rad"] = HmiUnits.DegToRad(180.0)
            });
        }
        else
        {
            axes.Add(new JsonObject
            {
                ["index"] = 6, ["name"] = "E1", ["type"] = "rotary",
                ["q_rad"] = HmiUnits.DegToRad(e1Deg), ["qd_rad_s"] = 0.0, ["q_deg"] = e1Deg,
                ["q_min_rad"] = HmiUnits.DegToRad(-90.0), ["q_max_rad"] = HmiUnits.DegToRad(90.0)
            });
            axes.Add(new JsonObject
            {
                ["index"] = 7, ["name"] = "E2", ["type"] = "rotary",
                ["q_rad"] = HmiUnits.DegToRad(e2Deg), ["qd_rad_s"] = 0.0, ["q_deg"] = e2Deg,
                ["q_min_rad"] = HmiUnits.DegToRad(-180.0), ["q_max_rad"] = HmiUnits.DegToRad(180.0)
            });
        }
        return new JsonObject
        {
            ["ok"] = true, ["configured"] = true, ["ext_axis_count"] = axes.Count,
            ["base_calibrated"] = true, ["workpiece_calibrated"] = verified, ["verified"] = verified,
            ["calib_corrupt"] = calibCorrupt,
            ["calib_state"] = calibCorrupt ? "CALIB_ERROR" : verified ? "COMPLETED" : "IDLE",
            ["calib_phase"] = "IDLE", ["points_recorded"] = 0, ["points_required"] = 3,
            ["max_verify_deviation_mm"] = verified ? 0.145 : 0.0, ["calib_revision"] = 1,
            ["rtcp_job_state"] = "EMPTY", ["rtcp_job_id"] = "", ["max_gravity_residual_deg"] = 0.0,
            ["last_collision_verdict"] = "CLEAR", ["last_colliding_id"] = "",
            ["axes"] = axes
        };
    }

    private static JsonObject BuildZoneStatePayload(bool zoneCorrupt = false, double errMm = 0.082, double maxTcpMmS = 42.5) => new()
    {
        ["ok"] = true, ["configured"] = true, ["perception_configured"] = false, ["perception_online"] = false,
        ["zone_revision"] = 1, ["zone_corrupt"] = zoneCorrupt,
        ["cartesian_zone_count"] = zoneCorrupt ? 0 : 1, ["axis_zone_count"] = 0,
        ["last_zone_verdict"] = "CLEAR", ["last_violated_zone_id"] = 0,
        ["ext_root_4pin_calibrated"] = false, ["ext_root_rms_mm"] = 0.0, ["ext_root_max_err_mm"] = 0.0,
        ["ext_root_pin_faceplate_mm"] = new JsonArray(0.0, 0.0, 0.0),
        ["T_base_posroot"] = new JsonArray(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0),
        ["has_cad_proposal"] = false, ["cad_review_status"] = "none",
        ["cad_proposal_id"] = "", ["cad_assembly_id"] = "", ["cad_workpiece_frame_id"] = "",
        ["cad_total_candidates"] = 0, ["cad_accessible_count"] = 0, ["cad_occluded_count"] = 0,
        ["accepted_seam_count"] = 0, ["multiseam_armed"] = false, ["multiseam_job_id"] = "",
        ["multiseam_window_count"] = 0, ["multiseam_air_travel_mm"] = 0.0, ["multiseam_max_gravity_deg"] = 0.0,
        ["last_jog_locked_err_mm"] = errMm, ["last_jog_max_tcp_mm_s"] = maxTcpMmS
    };

    // ==================== GROUP 1: UNIT & HEADLESS AVALONIA UI TESTS ====================

    [AvaloniaFact]
    public void M5_01_MoveSidebar_DeadmanBar_Layout_ThreeStates_AllStopPaths_AndBstepSync()
    {
        long nowMs = 2000;
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 250, requestTimeoutMs: 1000, nowMs: () => Interlocked.Read(ref nowMs));
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            // CI-U1-DEBT-01 closure: Move sidebar opens real MoveSidebarView (not route placeholder)
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            FlushUi();
            var ms = win.MoveSidebar;
            Assert.Equal(4, ms.SubTabButtons.Count);
            Assert.Equal(MoveSubTab.Move, ms.ActiveSubTab);
            Assert.False(ms.SubTabButtons[MoveSubTab.Positioner].IsEnabled); // ExtAxisCount == 0
            Assert.False(ms.SelectSubTab(MoveSubTab.Positioner));

            // Touch ergonomic geometry: >= 68 px height and >= 12 px gap above jog controls
            Assert.True(ms.DeadmanHoldButton.MinHeight >= 68.0);
            Assert.True(ms.DeadmanHoldButton.Height >= 68.0);
            Assert.True(ms.DeadmanBarContainer.Margin.Top >= 12.0);
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);

            // Press Deadman -> CenterEnabled (NO toggle/latch)
            PressButton(ms.DeadmanHoldButton);
            Assert.Equal(DeadmanSwitchPosition.CenterEnabled, ms.DisplayedDeadmanPosition);
            Assert.True(client.TouchDeadmanHeld);

            // Begin Cartesian jog, advance clock for heartbeat, verify keepalive diag
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
            Assert.True(client.IsJogOrBstepActive);
            Interlocked.Add(ref nowMs, 120);
            var sw = Stopwatch.StartNew();
            while (sw.ElapsedMilliseconds < 400 && client.KeepaliveSentCount == 0) Thread.Sleep(15);
            Assert.True(client.KeepaliveSentCount >= 1);

            // 1) PointerReleased -> stops jog immediately & updates diag
            long stopsBefore = client.JogStopDispatchedCount;
            ReleaseButton(ms.DeadmanHoldButton);
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);
            Assert.Contains($"HB: {client.KeepaliveSentCount}", ms.DisplayedDeadmanDiag);
            Assert.Contains($"STOP: {client.JogStopDispatchedCount}", ms.DisplayedDeadmanDiag);

            // 2) PointerCaptureLost -> stops jog immediately
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("Y+"));
            stopsBefore = client.JogStopDispatchedCount;
            LoseCapture(ms.DeadmanHoldButton);
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            // 3) PointerExited -> stops jog immediately
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("Z+"));
            stopsBefore = client.JogStopDispatchedCount;
            ExitButton(ms.DeadmanHoldButton);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            // 4) PanicPressed -> 3rd position cuts jog immediately AND stays PanicPressed
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X-"));
            stopsBefore = client.JogStopDispatchedCount;
            Click(ms.DeadmanPanicButton);
            Assert.Equal(DeadmanSwitchPosition.PanicPressed, ms.DisplayedDeadmanPosition);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            // 5) Window.Deactivated -> stops jog immediately
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("Y-"));
            stopsBefore = client.JogStopDispatchedCount;
            ms.OnWindowDeactivated();
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            // 6) Sub-tab switch stops active jog hold, resets Deadman to Released, cuts #BSTEP, and dispatches JOG_STOP (Spec MAJOR-2)
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("Z-"));
            stopsBefore = client.JogStopDispatchedCount;
            Assert.True(ms.SelectSubTab(MoveSubTab.Joints));
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(client.TouchDeadmanHeld);
            Assert.False(ms.CartesianControl.IsHoldingJog);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            // 7) NavRails.MoveSidebarDeactivating (switching away from Move sidebar) stops deadman & jog
            Assert.True(ms.SelectSubTab(MoveSubTab.Move));
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
            stopsBefore = client.JogStopDispatchedCount;
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Mode));
            FlushUi();
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            // 8) Sync stop with #BSTEP when Deadman released (real compiled program -> start -> pause -> T1 -> active retracing)
            ElevateToExpert(win, client);
            var prog = new SkillFlowTreeModel { ProgramId = "m501_bstep", ModuleName = "M501" };
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveJ, "n1"));
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveL, "n2"));
            win.PolyScopePanel.ReplaceTreeContents(prog);
            Assert.True(win.PolyScopePanel.BurstBar.CompileAndSelectBco(true), "step8_compile");
            Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok, "step8_auto");
            Assert.True(client.SendCommand("START_JOB", new JsonObject { ["job_id"] = "m501_bstep" }).Ok, "step8_start");
            Assert.True(client.SendCommand("PAUSE_JOB").Ok, "step8_pause");
            Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok, "step8_t1");
            _ = client.PollNow(); FlushUi();
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move), "step8_openMove");
            FlushUi();
            Assert.True(win.PolyScopePanel.BurstBar.AcknowledgeBackwardWarning(),
                $"Ack failed: {win.PolyScopePanel.BurstBar.LastErrorCode} / {win.PolyScopePanel.BurstBar.LastStatusMessage}");
            PressButton(ms.DeadmanHoldButton);
            Assert.True(win.PolyScopePanel.BurstBar.BeginBstepHold(200),
                $"BSTEP failed: {win.PolyScopePanel.BurstBar.LastErrorCode} / {win.PolyScopePanel.BurstBar.LastStatusMessage}");
            Assert.True(win.PolyScopePanel.BurstBar.IsBstepHolding,
                $"step8_notHolding: {win.PolyScopePanel.BurstBar.LastErrorCode} / {win.PolyScopePanel.BurstBar.LastStatusMessage}");
            ReleaseButton(ms.DeadmanHoldButton);
            Assert.False(win.PolyScopePanel.BurstBar.IsBstepHolding);
            Assert.False(client.IsJogOrBstepActive);
            // Sub-tab switch also cuts active #BSTEP & resets Deadman to Released
            PressButton(ms.DeadmanHoldButton);
            Assert.True(win.PolyScopePanel.BurstBar.BeginBstepHold(200));
            Assert.True(win.PolyScopePanel.BurstBar.IsBstepHolding);
            Assert.True(ms.SelectSubTab(MoveSubTab.Joints));
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(client.TouchDeadmanHeld);
            Assert.False(win.PolyScopePanel.BurstBar.IsBstepHolding);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(ms.SelectSubTab(MoveSubTab.Move));
            Assert.True(client.SendCommand("STOP_JOB").Ok, "step8_stop");
            _ = client.PollNow(); FlushUi();

            // 9) Off-UI-thread OnSidebarDeactivating does not throw & stops jog immediately
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"), $"step9_jog: {ms.CartesianControl.DisplayedShieldError}");
            Task.Run(() => ms.OnSidebarDeactivating()).Wait(2000);
            FlushUi();
            Assert.False(client.IsJogOrBstepActive);
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);

            // 10) RequestSafeDisconnect resets deadman and locks Move sidebar
            PressButton(ms.DeadmanHoldButton);
            win.RequestSafeDisconnect();
            FlushUi();
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(ms.DeadmanHoldButton.IsEnabled);
        }
        finally
        {
            win.Close();
        }
    }

    [AvaloniaFact]
    public void M5_02_CartesianMove_StepperArrows_Increment_T1Scale_Gap16Lock_OneDirection_AndShieldError()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        var ms = new MoveSidebarView(client);
        var snap = MakeSnap(tcpId: "mig_torch_45");
        ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
        var cart = ms.CartesianControl;

        // Context & GAP-16 explicit lock (G-NEG-11: zero fake buttons)
        Assert.Contains("Active Frame: Base (JOG_CARTESIAN)", cart.DisplayedActiveTcp);
        Assert.Contains("mig_torch_45", cart.DisplayedActiveTcp);
        Assert.Contains("CONTRACT_GAP — GAP-16", cart.LockedFrameGapLabel.Text ?? "");
        Assert.Equal(6, cart.LockedRotateButtons.Count);
        Assert.All(cart.LockedRotateButtons.Values, rb => Assert.False(rb.IsEnabled));

        // Ergonomic dimensions: Stepper >= 52x52, Arrows >= 56x56
        Assert.Equal(CartesianControlLayout.Stepper, cart.ActiveLayout);
        Assert.All(cart.StepperButtons.Values, b => { Assert.True(b.MinWidth >= 52); Assert.True(b.MinHeight >= 52); });
        Assert.All(cart.ArrowButtons.Values, b => { Assert.True(b.MinWidth >= 56); Assert.True(b.MinHeight >= 56); });
        Click(cart.LayoutToggleButton);
        Assert.Equal(CartesianControlLayout.Arrows, cart.ActiveLayout);

        // T1 Scale guard: (0.01..0.10] valid, outside rejected
        Assert.True(ms.SetJogT1Scale(0.01));
        Assert.True(ms.SetJogT1Scale(0.10));
        Assert.False(ms.SetJogT1Scale(0.0));
        Assert.False(ms.SetJogT1Scale(0.009));
        Assert.False(ms.SetJogT1Scale(0.101));
        Assert.False(ms.SetJogT1Scale(double.NaN));
        Assert.Equal("INVALID_T1_SCALE", ms.LastErrorCode);

        // Increment modes: default Continuous, select Fine/Med/Coarse & verify wire payload
        Assert.Equal(CartesianIncrementMode.Continuous, cart.SelectedIncrement);
        ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        ms.SetJogT1Scale(0.08);
        cart.SetIncrement(CartesianIncrementMode.Fine1Mm);
        spy.ClearRequests();
        Assert.True(cart.BeginDirectionHold("X+"));
        // 1 direction at a time: opposing X- ignored while X+ held
        Assert.False(cart.BeginDirectionHold("X-"));
        var req = Assert.Single(spy.SnapshotRequests(), r => r.Type == "JOG_CARTESIAN");
        Assert.Equal(1.0, req.Payload!["dx_mm"]!.GetValue<double>(), 6);
        Assert.Equal(0.08, req.Payload!["speed_scale"]!.GetValue<double>(), 6);
        cart.EndHold();

        cart.SetIncrement(CartesianIncrementMode.Coarse25Mm);
        spy.ClearRequests();
        Assert.True(cart.BeginDirectionHold("Z-"));
        req = Assert.Single(spy.SnapshotRequests(), r => r.Type == "JOG_CARTESIAN");
        Assert.Equal(-25.0, req.Payload!["dz_mm"]!.GetValue<double>(), 6);
        cart.EndHold();

        // Model morphology change auto-resets Increment to safe Fine1Mm
        var snap7 = MakeSnap(activeJoints: 7, armDof: 7);
        ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap7);
        Assert.Equal(CartesianIncrementMode.Fine1Mm, cart.SelectedIncrement);

        // Shield rejection displays RT_V_SINGULARITY / RT_V_COLLISION clearly
        spy.RewriteReply = (type, _, reply) => type == "JOG_CARTESIAN"
            ? new IpcEnvelopeDto("ipc/1.1", "ERROR", reply.CorrelationId, reply.TsMs,
                new JsonObject { ["ok"] = false, ["error_code"] = "RT_V_SINGULARITY", ["detail"] = "wrist_singularity" })
            : reply;
        Assert.False(cart.BeginDirectionHold("Y+"));
        Assert.Contains("RT_V_SINGULARITY", cart.DisplayedShieldError);
        spy.RewriteReply = null;
        Assert.True(cart.BeginDirectionHold("Y+"));
        cart.EndHold();

        // Real abi_rt_v1.h violation code mapping (Spec BLOCKER-1): 1=POSITION, 5=SINGULARITY, 8=ESTOP, 10=COLLISION
        foreach (var (code, expected) in new (int, string)[] { (1, "RT_V_POSITION"), (5, "RT_V_SINGULARITY"), (8, "RT_V_ESTOP"), (10, "RT_V_COLLISION"), (99, "RT_VIOLATION_99") })
        {
            var violSnap = MakeSnap(activeJoints: 7, armDof: 7, violationCode: code);
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in violSnap);
            Assert.Equal(expected, cart.DisplayedShieldError);
            Assert.Equal(expected, ms.JointsControl.DisplayedError);
        }
        // Recovery (viol == 0) clears both Cartesian and Joints error displays
        var clearSnap = MakeSnap(activeJoints: 7, armDof: 7, violationCode: 0);
        ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in clearSnap);
        Assert.Equal("", cart.DisplayedShieldError);
        Assert.Equal("", ms.JointsControl.DisplayedError);
    }

    [AvaloniaFact]
    public void M5_03_MixedNdofJoints_FiveMorphologies_LimitBars_Filter_ZeroTailFailClosed_AndFkGhostPreview()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 9, ArmDof: 6, JointKindMask11: 0b0_0100_0000, StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        var ms = new MoveSidebarView(client);
        var jCtrl = ms.JointsControl;
        var vp = new AvaloniaOpenGlViewportAdapter();
        jCtrl.BindViewport(vp);

        // G-POS-05: verify all 5 morphologies (4-SCARA, 5-PPPRR, 6R, 7R, 9-DOF 6R+Track+Pos)
        var morphologies = new (int Dof, int Arm, ushort Mask, int ExpectedPrismatic)[]
        {
            (4, 4, 0b1000, 1),          // SCARA R-R-R-P
            (5, 5, 0b00111, 3),         // Gantry P-P-P-R-R
            (6, 6, 0b000000, 0),        // 6R
            (7, 7, 0b0000000, 0),       // 7R Cobot
            (9, 6, 0b0_0100_0000, 1),   // 6R + Linear Track (E1) + 2-Axis Positioner (E2,E3)
        };
        foreach (var m in morphologies)
        {
            var q = new double[11];
            var qMin = Enumerable.Repeat(-3.0, 11).ToArray();
            var qMax = Enumerable.Repeat(3.0, 11).ToArray();
            for (int i = 0; i < m.Dof; i++) q[i] = ((m.Mask >> i) & 1) != 0 ? 0.25 : HmiUnits.DegToRad(15.0);
            var snap = MakeSnap(m.Dof, m.Arm, m.Mask, q, qMin, qMax);
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);

            Assert.True(jCtrl.IsTelemetryValid);
            Assert.Equal(m.Dof, jCtrl.AxisRows.Count);
            Assert.Equal(m.ExpectedPrismatic, jCtrl.AxisRows.Count(r => r.IsPrismatic));
            foreach (var r in jCtrl.AxisRows)
            {
                Assert.Equal(r.IsPrismatic ? "LIN [mm]" : "REV [°]", r.BadgeText);
                Assert.Equal(r.IsPrismatic ? "mm" : "deg", r.Unit);
                Assert.True(r.MinusButton.MinWidth >= 50 && r.MinusButton.MinHeight >= 50);
                Assert.True(r.PlusButton.MinWidth >= 50 && r.PlusButton.MinHeight >= 50);
            }
        }

        // On 9-DOF (last morphology): verify labels J1..J6, E1..E3 & Mechanical Unit filter
        Assert.Equal(["J1", "J2", "J3", "J4", "J5", "J6", "E1", "E2", "E3"], jCtrl.AxisRows.Select(r => r.Label).ToArray());
        jCtrl.SetFilter(MechanicalUnitFilter.Arm);
        Assert.Equal(6, jCtrl.AxisRows.Count(r => r.RowCard.IsVisible));
        jCtrl.SetFilter(MechanicalUnitFilter.External);
        Assert.Equal(3, jCtrl.AxisRows.Count(r => r.RowCard.IsVisible));
        jCtrl.SetFilter(MechanicalUnitFilter.All);
        Assert.Equal(9, jCtrl.AxisRows.Count(r => r.RowCard.IsVisible));

        // Limit bar: near limit (<5% amber) and at limit (red + outward disabled + RT_V_POSITION)
        var qLim = new double[11];
        var qMinLim = Enumerable.Repeat(-2.0, 11).ToArray();
        var qMaxLim = Enumerable.Repeat(2.0, 11).ToArray();
        qLim[0] = 1.90;  // 97.5% -> near limit (<5%)
        qLim[1] = 2.00;  // 100% -> at upper limit
        qLim[6] = 0.50;  // E1 prismatic (0.50 m = 500 mm)
        var snapLim = MakeSnap(9, 6, 0b0_0100_0000, qLim, qMinLim, qMaxLim);
        ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapLim);

        Assert.True(jCtrl.AxisRows[0].IsNearLimit);
        Assert.False(jCtrl.AxisRows[0].IsAtLimit);
        Assert.Contains("NEAR LIMIT", jCtrl.AxisRows[0].LimitStatusText.Text ?? "");
        Assert.True(jCtrl.AxisRows[1].IsAtLimit);
        Assert.True(jCtrl.AxisRows[1].IsPlusBlocked);
        Assert.False(jCtrl.AxisRows[1].PlusButton.IsEnabled);
        Assert.True(jCtrl.AxisRows[1].MinusButton.IsEnabled);
        Assert.Contains("RT_V_POSITION", jCtrl.AxisRows[1].LimitStatusText.Text ?? "");

        ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.False(jCtrl.BeginJointHold(1, +1));
        Assert.Contains("RT_V_POSITION", jCtrl.DisplayedError);

        // Mixed joint SI jog: revolute J1 (-5 deg -> -0.0872665 rad) and prismatic E1 (+20 mm -> +0.020 m)
        spy.ClearRequests();
        Assert.True(jCtrl.BeginJointHold(0, -1));
        var jReq = Assert.Single(spy.SnapshotRequests(), r => r.Type == "JOG_JOINT");
        Assert.Equal(0, jReq.Payload!["joint_idx"]!.GetValue<int>());
        Assert.Equal(HmiUnits.DegToRad(-5.0), jReq.Payload!["delta_rad"]!.GetValue<double>(), 6);
        jCtrl.EndHold();

        spy.ClearRequests();
        Assert.True(jCtrl.BeginJointHold(6, +1));
        var pReq = Assert.Single(spy.SnapshotRequests(), r => r.Type == "JOG_JOINT");
        Assert.Equal(6, pReq.Payload!["joint_idx"]!.GetValue<int>());
        Assert.Equal(0.020, pReq.Payload!["delta_rad"]!.GetValue<double>(), 6);
        jCtrl.EndHold();

        // FK Ghost Preview via NdofKinematics3D.ComputeFk sends 0 real motion commands
        spy.ClearRequests();
        FkResult3D? ghostEvt = null;
        jCtrl.GhostPreviewChanged += (_, fk) => ghostEvt = fk;
        Assert.True(jCtrl.PreviewJointTargetDisplayValue(6, 750.0)); // 750 mm = 0.75 m
        Assert.True(jCtrl.HasGhostPreview);
        Assert.NotNull(ghostEvt);
        Assert.Equal(0.75, jCtrl.GhostTargetQSi![6], 6);
        Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type is "JOG_JOINT" or "JOG_CARTESIAN");
        Assert.False(jCtrl.PreviewJointTargetDisplayValue(6, 5000.0)); // > 2000 mm limit rejected
        Click(jCtrl.ClearGhostButton);
        Assert.False(jCtrl.HasGhostPreview);

        // G-NEG-05 / M2-DEBT-02: non-zero tail slot fails closed to UNKNOWN / STALE & "—"
        var badTail = (double[])qLim.Clone();
        badTail[9] = 0.002; // slot 9 >= ActiveJoints(9) MUST be 0.0
        var badSnap = MakeSnap(9, 6, 0b0_0100_0000, badTail, qMinLim, qMaxLim);
        ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in badSnap);
        Assert.False(jCtrl.IsTelemetryValid);
        Assert.Equal("UNKNOWN / STALE", jCtrl.DisplayedStatusBanner);
        Assert.All(jCtrl.AxisRows, r =>
        {
            Assert.Equal(CobotAxisProjection.UnconfiguredSlotText, r.ValueButton.Content?.ToString());
            Assert.False(r.MinusButton.IsEnabled);
            Assert.False(r.PlusButton.IsEnabled);
        });
        vp.Dispose();
    }

    [AvaloniaFact]
    public void M5_04_TcpPoseReadout_AndRelativeTranslationStep_EuclideanGuard_AndAutoReset()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        var ms = new MoveSidebarView(client);
        var snap = MakeSnap(tcpXyzMm: [412.5, -88.25, 290.0], tcpRpyRad: [0.0, HmiUnits.DegToRad(90.0), HmiUnits.DegToRad(-30.0)]);
        ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
        Assert.True(ms.SelectSubTab(MoveSubTab.Tcp));
        var cart = ms.CartesianControl;

        // Live TCP readout & honest GAP-16 note
        Assert.Contains("412.50", cart.DisplayedTcpXyz);
        Assert.Contains("-88.25", cart.DisplayedTcpXyz);
        Assert.Contains("290.00", cart.DisplayedTcpXyz);
        Assert.Contains("90.00", cart.DisplayedTcpRpy);
        Assert.Contains("-30.00", cart.DisplayedTcpRpy);
        Assert.Contains("CONTRACT_GAP — GAP-16", cart.DisplayedGap16TcpNote);
        Assert.True(cart.HoldStepMoveButton.MinWidth >= 160);
        Assert.True(cart.HoldStepMoveButton.MinHeight >= 52);

        // G-NEG-06: Euclidean norm 0 < ||d|| <= 100.0 mm
        Assert.False(cart.HoldStepMoveButton.IsEnabled); // (0,0,0)
        Assert.Equal("Step vector must be in (0 .. 100] mm", cart.DisplayedDeltaValidation);
        Assert.False(cart.SetRelativeAxisDelta(0, 100.1));
        Assert.False(cart.SetRelativeAxisDelta(1, double.NaN));

        // (60, 60, 60) -> ||d|| = 103.92 mm > 100 -> rejected
        Assert.True(cart.SetRelativeDelta(60.0, 60.0, 60.0));
        Assert.False(cart.HoldStepMoveButton.IsEnabled);
        ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.False(cart.BeginRelativeStepHold());

        // (60, 80, 0) -> ||d|| = 100.00 mm -> accepted, hold sends JOG_CARTESIAN, release stops & auto-resets (0,0,0)
        Assert.True(cart.SetRelativeDelta(60.0, 80.0, 0.0));
        Assert.True(cart.HoldStepMoveButton.IsEnabled);
        spy.ClearRequests();
        PressButton(cart.HoldStepMoveButton);
        Assert.True(cart.IsHoldingJog);
        var req = Assert.Single(spy.SnapshotRequests(), r => r.Type == "JOG_CARTESIAN");
        Assert.Equal(60.0, req.Payload!["dx_mm"]!.GetValue<double>(), 6);
        Assert.Equal(80.0, req.Payload!["dy_mm"]!.GetValue<double>(), 6);
        Assert.Equal(0.0, req.Payload!["dz_mm"]!.GetValue<double>(), 6);
        ReleaseButton(cart.HoldStepMoveButton);
        Assert.False(cart.IsHoldingJog);
        Assert.Equal(0.0, cart.DeltaXMm);
        Assert.Equal(0.0, cart.DeltaYMm);
        Assert.Equal(0.0, cart.DeltaZMm);
        Assert.Contains(spy.SnapshotRequests(), r => r.Type == "JOG_STOP");

        // Auto-reset on sub-tab switch and ResetDeltaButton
        Assert.True(cart.SetRelativeDelta(15.0, -10.0, 5.0));
        Click(cart.ResetDeltaButton);
        Assert.Equal(0.0, cart.DeltaXMm);
        Assert.True(cart.SetRelativeDelta(10.0, 20.0, 0.0));
        Assert.True(ms.SelectSubTab(MoveSubTab.Move));
        Assert.Equal(0.0, cart.DeltaXMm);

        // Offline/stale -> all 6 readouts become "—" and delta inputs disabled
        var staleSnap = MakeSnap(freshness: ConnectionFreshnessState.StaleTelemetry);
        ms.ApplyLiveState(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in staleSnap);
        Assert.Equal("X: — | Y: — | Z: — mm", cart.DisplayedTcpXyz);
        Assert.Equal("RX: — | RY: — | RZ: — deg", cart.DisplayedTcpRpy);
        Assert.False(cart.DeltaXButton.IsEnabled);
        Assert.False(cart.HoldStepMoveButton.IsEnabled);
    }

    [AvaloniaFact]
    public void M5_05_PositionerAndCoordinatedRtcpJog_CalibGates_ZoneCorrupt_9DofMapping_AndSessionEpoch()
    {
        bool calibCorrupt = false, verified = false, zoneCorrupt = false, includeTrack = false;
        int wireDof = 8; ushort wireMask = 0;
        double[] wireQ = [0, 0, 0, 0, 0, 0, HmiUnits.DegToRad(10.0), HmiUnits.DegToRad(-15.0), 0, 0, 0];
        using var inner = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 9, ArmDof: 6, JointKindMask11: 0b0_0100_0000, StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        spy.RewriteReply = (type, payload, reply) => type switch
        {
            "GET_JOINT_POSITIONS" when reply.IsOk => reply with { Payload = BuildJointPositionsPayload(wireDof, 6, wireMask, wireQ, [450, 0, 300], [0, 1.57, 0]) },
            "GET_EXTERNAL_AXES" => new("ipc/1.1", "EXTERNAL_AXES_STATE", reply.CorrelationId, reply.TsMs, BuildExtAxesPayload(calibCorrupt, verified, includeTrack)),
            "GET_MULTISEAM_CAD_ZONE_STATE" => new("ipc/1.1", "MULTISEAM_CAD_ZONE_STATE", reply.CorrelationId, reply.TsMs, BuildZoneStatePayload(zoneCorrupt)),
            "SET_POSITIONER_ANGLE" => new("ipc/1.1", "POSITIONER_ANGLE_SET", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true, ["moving"] = true }),
            "JOG_RTCP_COORDINATED" => new("ipc/1.1", "RTCP_COORDINATED_JOG_STARTED", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true }),
            _ => reply
        };
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            ElevateToExpert(win, client);
            var ms = win.MoveSidebar;
            var pos = ms.PositionerControl;

            // 1) Unverified positioner: tab enabled, RTCP locked, JumpToFrames visible & navigates to cobot/frames-zones
            Assert.NotNull(pos.RefreshExternalAxesState());
            Assert.True(ms.SubTabButtons[MoveSubTab.Positioner].IsEnabled);
            Assert.True(ms.SelectSubTab(MoveSubTab.Positioner));
            Assert.Equal(2, pos.ExtAxisCount);
            Assert.False(pos.RtcpModeButton.IsEnabled);
            Assert.False(pos.SetMode(PositionerJogMode.LockedTcpRtcp));
            Assert.Equal("positioner_not_verified", pos.LastErrorCode);
            Assert.True(pos.JumpToFramesButton.IsVisible);
            Click(pos.JumpToFramesButton);
            Assert.Equal("cobot/frames-zones", win.ShellHost.ActiveRouteId);

            // Independent Axis move works even when unverified (with deadman held)
            ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            spy.ClearRequests();
            Assert.True(pos.BeginAxisHold(0, +1));
            var setReq = Assert.Single(spy.SnapshotRequests(), r => r.Type == "SET_POSITIONER_ANGLE");
            Assert.Equal(HmiUnits.DegToRad(15.0), setReq.Payload!["e1_rad"]!.GetValue<double>(), 5);
            Assert.Equal(HmiUnits.DegToRad(-15.0), setReq.Payload!["e2_rad"]!.GetValue<double>(), 5);
            // Releasing dispatches JOG_STOP immediately
            pos.EndHold();
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "JOG_STOP");
            Assert.False(client.IsJogOrBstepActive);

            // Out-of-limits pre-RPC rejection (E1 at 88 deg + 5 deg = 93 deg > 90 deg)
            wireQ[6] = HmiUnits.DegToRad(88.0); wireQ[7] = 0.0;
            _ = client.PollNow(); FlushUi();
            spy.ClearRequests();
            Assert.False(pos.BeginAxisHold(0, +1));
            Assert.Equal("positioner_angle_out_of_limits", pos.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type == "SET_POSITIONER_ANGLE");

            // 2) CalibCorrupt -> hard lock corrupt_positioner_calib_registry
            calibCorrupt = true;
            pos.RefreshExternalAxesState();
            Assert.Contains("corrupt_positioner_calib_registry", pos.DisplayedLockReason);
            Assert.False(pos.IndependentModeButton.IsEnabled);
            Assert.False(pos.RtcpModeButton.IsEnabled);
            Assert.False(pos.BeginAxisHold(0, -1));
            Assert.Equal("corrupt_positioner_calib_registry", pos.LastErrorCode);

            // 3) Verified + ZoneCorrupt -> RTCP locked with corrupt_workspace_zone_registry
            calibCorrupt = false; verified = true; zoneCorrupt = true;
            pos.RefreshExternalAxesState();
            Assert.Contains("corrupt_workspace_zone_registry", pos.DisplayedLockReason);
            Assert.False(pos.RtcpModeButton.IsEnabled);
            Assert.False(pos.SetMode(PositionerJogMode.LockedTcpRtcp));

            // 4) Verified + Zone CLEAR + 9-DOF (E1 Track prismatic, E2 Tilt rot, E3 Turn rot)
            zoneCorrupt = false; includeTrack = true; wireDof = 9; wireMask = 0b0_0100_0000;
            wireQ = [0, 0, 0, 0, 0, 0, 0.25, HmiUnits.DegToRad(10.0), HmiUnits.DegToRad(-15.0), 0, 0];
            _ = client.PollNow(); FlushUi();
            pos.RefreshExternalAxesState();
            Assert.Equal(3, pos.ExtAxisCount);
            Assert.Contains("0.082 mm", pos.DisplayedRtcpMetrics);
            Assert.Contains("42.5 mm/s", pos.DisplayedRtcpMetrics);
            Assert.True(pos.RtcpModeButton.IsEnabled);

            // Independent Track E1 uses JOG_JOINT; Independent E3 (2nd rotary!) maps to e2_rad in SET_POSITIONER_ANGLE
            spy.ClearRequests();
            Assert.True(pos.BeginAxisHold(0, +1)); // Track E1
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "JOG_JOINT" && r.Payload!["joint_idx"]!.GetValue<int>() == 6);
            pos.EndHold();

            spy.ClearRequests();
            Assert.True(pos.BeginAxisHold(2, +1)); // Turn E3 (rotary ordinal 1 -> e2_rad)
            var e3Req = Assert.Single(spy.SnapshotRequests(), r => r.Type == "SET_POSITIONER_ANGLE");
            Assert.Equal(HmiUnits.DegToRad(10.0), e3Req.Payload!["e1_rad"]!.GetValue<double>(), 5);
            Assert.Equal(HmiUnits.DegToRad(-10.0), e3Req.Payload!["e2_rad"]!.GetValue<double>(), 5);
            pos.EndHold();

            // Locked-TCP RTCP Jog: prismatic track disabled/rejected, rotary E3 maps to delta_e2_rad
            Assert.True(pos.SetMode(PositionerJogMode.LockedTcpRtcp));
            Assert.False(pos.AxisRows[0].PlusButton.IsEnabled); // prismatic disabled in RTCP
            Assert.False(pos.BeginAxisHold(0, +1));
            Assert.Equal("RTCP_ROTARY_ONLY", pos.LastErrorCode);

            spy.ClearRequests();
            Assert.True(pos.BeginAxisHold(2, +1));
            var rtcpReq = Assert.Single(spy.SnapshotRequests(), r => r.Type == "JOG_RTCP_COORDINATED");
            Assert.Equal("LOCKED_TCP_POSITIONER", rtcpReq.Payload!["mode"]!.GetValue<string>());
            Assert.Equal(0.0, rtcpReq.Payload!["delta_e1_rad"]!.GetValue<double>(), 6);
            Assert.Equal(HmiUnits.DegToRad(5.0), rtcpReq.Payload!["delta_e2_rad"]!.GetValue<double>(), 6);
            // Focus loss during RTCP hold cuts motion immediately via JOG_STOP
            long stopsBefore = client.JogStopDispatchedCount;
            ms.OnWindowDeactivated();
            Assert.False(pos.IsHoldingJog);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore);

            // 5) SessionEpoch pinning: disconnect clears external axes state & disables Positioner sub-tab
            win.RequestSafeDisconnect();
            FlushUi();
            Assert.Null(pos.ExternalAxesState);
            Assert.Equal(0, pos.ExtAxisCount);
            Assert.False(ms.SubTabButtons[MoveSubTab.Positioner].IsEnabled);
            Assert.Equal(MoveSubTab.Move, ms.ActiveSubTab);
        }
        finally
        {
            win.Close();
        }
    }

    [AvaloniaFact]
    public void M5_06_WaypointRecording_SaveTeachPath_AndTeachToTreeQuickCapture_Undo_AndGuards()
    {
        double[] wireQ = [0.2, -0.4, 0.6, -0.8, 0.5, 0.1, 0, 0, 0, 0, 0];
        double[] wireXyz = [500.0, 100.0, 300.0];
        double[] wireRpy = [0.0, 1.57, 0.0];
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        spy.RewriteReply = (type, _, reply) => type == "GET_JOINT_POSITIONS" && reply.IsOk
            ? reply with { Payload = BuildJointPositionsPayload(6, 6, 0, wireQ, wireXyz, wireRpy) }
            : reply;
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            ElevateToExpert(win, client);
            var ms = win.MoveSidebar;
            var eng = win.PolyScopePanel.EditorEngine;

            double[] qCur = [.. wireQ];
            var snap = MakeSnap(activeJoints: 6, armDof: 6, mask: 0, q11: qCur, tcpXyzMm: wireXyz, tcpRpyRad: wireRpy);
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);

            // Touch button sizing >= 160x52
            Assert.True(ms.CapturePoseToNodeButton.MinWidth >= 160);
            Assert.True(ms.CapturePoseToNodeButton.MinHeight >= 52);

            // RECORD_WAYPOINT & SAVE_TEACH_PATH (with IsSafeId check)
            Assert.True(ms.RecordWaypoint());
            Assert.True(ms.DisplayedRecordedWaypoints >= 1);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "RECORD_WAYPOINT");

            spy.ClearRequests();
            Assert.False(ms.SaveTeachPath("../escape"));
            Assert.Equal("INVALID_JOB_ID", ms.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type == "SAVE_TEACH_PATH");
            Assert.True(ms.SaveTeachPath("teach_path_01"));
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "SAVE_TEACH_PATH");

            // No Move node selected -> label switches to "+ Insert New Move Node at Current Pose" & inserts MoveJ with SI Q11
            eng.SelectedNodeId = null;
            ms.RefreshTeachState();
            Assert.Equal("+ Insert New Move Node at Current Pose", ms.CapturePoseToNodeButton.Content?.ToString());
            int countBefore = eng.TreeModel.RootNodes.Count;
            Assert.True(ms.CapturePoseToTree());
            Assert.Equal(countBefore + 1, eng.TreeModel.RootNodes.Count);
            var inserted = eng.GetSelectedNode()!;
            Assert.Equal(SkillFlowNodeKind.MoveJ, inserted.Kind);
            Assert.NotNull(inserted.TargetQRad);
            Assert.Equal(11, inserted.TargetQRad!.Length);
            Assert.Equal(0.2, inserted.TargetQRad[0], 6);
            Assert.Equal(0.0, inserted.TargetQRad[10], 6); // M2-DEBT-02 zero tail

            // 1-tap Undo removes inserted node cleanly
            Assert.True(eng.Undo());
            Assert.Equal(countBefore, eng.TreeModel.RootNodes.Count);
            Assert.True(eng.Redo());

            // Move node selected -> label switches to "Capture Pose -> Node"
            ms.RefreshTeachState();
            Assert.Equal("Capture Pose -> Node", ms.CapturePoseToNodeButton.Content?.ToString());

            // Small delta (<= 2 deg) overwrites WITHOUT confirmation
            wireQ[0] += HmiUnits.DegToRad(1.0);
            wireXyz = [501.0, 100.0, 300.0];
            double[] qSmall = [.. wireQ];
            _ = client.PollNow(); FlushUi();
            Assert.True(ms.CapturePoseToTree());
            Assert.False(ms.IsOverwriteConfirmVisible);
            Assert.Equal(qSmall[0], eng.GetSelectedNode()!.TargetQRad![0], 6);

            // Large delta (> 2 deg) triggers inline overwrite confirmation & protects prior pose until confirmed
            wireQ[0] += HmiUnits.DegToRad(12.0);
            wireXyz = [550.0, 120.0, 300.0];
            double[] qLarge = [.. wireQ];
            _ = client.PollNow(); FlushUi();
            Assert.False(ms.CapturePoseToTree(confirmedOverwrite: false));
            Assert.Equal("CONFIRM_OVERWRITE_REQUIRED", ms.LastErrorCode);
            Assert.True(ms.IsOverwriteConfirmVisible);
            Assert.Equal(qSmall[0], eng.GetSelectedNode()!.TargetQRad![0], 6); // unchanged

            // Confirm overwrite applies new pose & supports 1-tap Undo back to prior pose
            Click(ms.ConfirmOverwriteButton);
            Assert.False(ms.IsOverwriteConfirmVisible);
            Assert.Equal(qLarge[0], eng.GetSelectedNode()!.TargetQRad![0], 6);
            Assert.True(eng.Undo());
            Assert.Equal(qSmall[0], eng.GetSelectedNode()!.TargetQRad![0], 6);

            // CartesianBase capture format updates TargetXyzRpyMmRad
            ms.SetCaptureFormat(TeachCaptureFormat.CartesianBase);
            Assert.True(ms.CapturePoseToTree(confirmedOverwrite: true));
            Assert.NotNull(eng.GetSelectedNode()!.TargetXyzRpyMmRad);
            Assert.Equal(550.0, eng.GetSelectedNode()!.TargetXyzRpyMmRad![0], 6);

            // NaN telemetry rejected fail-closed with TELEMETRY_INVALID
            var qNan = (double[])qLarge.Clone(); qNan[2] = double.NaN;
            var snapNan = MakeSnap(q11: qNan, tcpXyzMm: [double.NaN, 0, 0]);
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapNan);
            Assert.False(ms.CapturePoseToTree(confirmedOverwrite: true));
            Assert.Equal("TELEMETRY_INVALID", ms.LastErrorCode);
            Assert.False(ms.RecordWaypoint());
            Assert.Equal("TELEMETRY_INVALID", ms.LastErrorCode);

            // Locked in AUTO, Operator role, BurstActive, and StaleTelemetry
            var snapLarge = MakeSnap(q11: qLarge, tcpXyzMm: wireXyz, tcpRpyRad: wireRpy);
            var snapAuto = MakeSnap(q11: qLarge, mode: CellOperatingMode.Auto);
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in snapAuto);
            Assert.False(ms.CapturePoseToNodeButton.IsEnabled);
            Assert.False(ms.CapturePoseToTree());
            Assert.Equal("MODE_FORBIDDEN", ms.LastErrorCode);

            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snapLarge);
            Assert.False(ms.CapturePoseToNodeButton.IsEnabled);
            Assert.False(ms.CapturePoseToTree());
            Assert.Equal("INSUFFICIENT_ROLE", ms.LastErrorCode);

            var snapBurst = MakeSnap(q11: qLarge, orchState: "RUNNING_BURST");
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapBurst);
            Assert.False(ms.CapturePoseToNodeButton.IsEnabled);
            Assert.False(ms.CapturePoseToTree());
            Assert.Equal("BUSY", ms.LastErrorCode);

            var snapStale = MakeSnap(q11: qLarge, freshness: ConnectionFreshnessState.StaleTelemetry);
            ms.ApplyLiveState(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapStale);
            Assert.False(ms.CapturePoseToNodeButton.IsEnabled);
            Assert.False(ms.RecordWaypointButton.IsEnabled);
        }
        finally
        {
            win.Close();
        }
    }

    [Fact]
    public void CI_U2_DEBT_01_DisposeSendsStopHoming_AndStaleAckClearsHomingActive()
    {
        // Debt item (1): Dispose() while homing active sends best-effort STOP_HOMING without prior Disconnect()
        using (var inner1 = new InMemoryMockTransport(new MockServerOptions(StartHomed: false)))
        using (var spy1 = new WireSpyTransport(inner1))
        {
            spy1.RewriteReply = (type, _, reply) =>
            {
                if (type == "GET_STATUS" && reply.IsOk)
                {
                    var pl = (JsonObject)reply.Payload.DeepClone();
                    pl["runner_state"] = "HOMING";
                    return reply with { Payload = pl };
                }
                if (type == "STOP_HOMING")
                    return new("ipc/1.1", "HOMING_STOPPED", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true });
                return reply;
            };
            var c1 = new CobotDaemonClient(spy1, staleTimeoutMs: 500, requestTimeoutMs: 1000);
            Assert.True(c1.Connect("inmem://rep", "inmem://pub"));
            spy1.ClearRequests();
            c1.Dispose(); // NO Disconnect() beforehand
            Assert.Contains(spy1.SnapshotRequests(), r => r.Type == "STOP_HOMING");
        }

        // Debt item (2): SendStopHomingBestEffortIoLocked clears _homingActive when STOP_HOMING acks OK (no repeat spam)
        // and keeps _homingActive true to retry if STOP_HOMING returns error
        bool makeStale = false, stopHomingOk = false;
        long fakeMs = 5000;
        using var inner2 = new InMemoryMockTransport(new MockServerOptions(StartHomed: false));
        using var spy2 = new WireSpyTransport(inner2);
        spy2.RewriteReply = (type, _, reply) =>
        {
            if (type == "GET_STATUS")
            {
                if (makeStale)
                    return new("ipc/1.1", "ERROR", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = false, ["error_code"] = "TIMEOUT" });
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["runner_state"] = "HOMING";
                return reply with { Payload = pl };
            }
            if (type == "STOP_HOMING")
                return stopHomingOk
                    ? new("ipc/1.1", "HOMING_STOPPED", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true })
                    : new("ipc/1.1", "ERROR", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = false, ["error_code"] = "BUSY" });
            return reply;
        };
        using var c2 = new CobotDaemonClient(spy2, staleTimeoutMs: 500, requestTimeoutMs: 1000, nowMs: () => Interlocked.Read(ref fakeMs));
        Assert.True(c2.Connect("inmem://rep", "inmem://pub"));
        makeStale = true;
        spy2.ClearRequests();

        // First stale poll: STOP_HOMING fails -> _homingActive stays true so next poll retries
        _ = c2.PollNow();
        int afterFirst = spy2.SnapshotRequests().Count(r => r.Type == "STOP_HOMING");
        Assert.True(afterFirst >= 1);

        // Second stale poll: STOP_HOMING succeeds -> clears _homingActive
        stopHomingOk = true;
        _ = c2.PollNow();
        int afterAck = spy2.SnapshotRequests().Count(r => r.Type == "STOP_HOMING");
        Assert.True(afterAck > afterFirst);

        // Third stale poll (plus pump wait): _homingActive is already false -> NO duplicate STOP_HOMING spam!
        _ = c2.PollNow();
        Thread.Sleep(60);
        Assert.Equal(afterAck, spy2.SnapshotRequests().Count(r => r.Type == "STOP_HOMING"));
    }

    // ==================== GROUP 2: PROPERTY TESTS ====================

    [AvaloniaFact]
    public void Property_NdofMixedUnits_EuclideanStep_T1Scale_AndOverwriteThresholds()
    {
        // 1) All DOF 3..11 mixed bitmasks preserve exact SI<->Display units (F059 = 0) & "—" tail
        for (int dof = 3; dof <= 11; dof++)
        {
            ushort[] masks = [0, (ushort)((1 << dof) - 1), (ushort)(0x555 & ((1 << dof) - 1)), (ushort)(0x2AA & ((1 << dof) - 1))];
            foreach (ushort mask in masks)
            {
                var q = new double[11];
                for (int i = 0; i < dof; i++) q[i] = ((mask >> i) & 1) != 0 ? 0.1 * (i + 1) : 0.05 * (i + 1);
                Assert.True(CobotAxisProjection.TryProjectAxes(q, dof, mask, out var slots));
                for (int i = 0; i < 11; i++)
                {
                    if (i < dof)
                    {
                        bool pr = ((mask >> i) & 1) != 0;
                        Assert.Equal(pr, slots[i].IsPrismatic);
                        Assert.Equal(pr ? "mm" : "deg", slots[i].Unit);
                        double expected = pr ? HmiUnits.MetersToMm(q[i]) : HmiUnits.RadToDeg(q[i]);
                        Assert.Equal(expected, slots[i].DisplayValue, 9);
                    }
                    else
                    {
                        Assert.False(slots[i].Configured);
                        Assert.Equal(CobotAxisProjection.UnconfiguredSlotText, slots[i].DisplayText);
                    }
                }
            }
        }

        // 2) Cartesian Euclidean step bounds matrix
        var cart = new CartesianJogControl(null, () => 0.10, () => null, () => false);
        var snap = MakeSnap();
        cart.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, true, in snap);
        var vecCases = new (double X, double Y, double Z, bool ExpectReady)[]
        {
            (0, 0, 0, false), (100, 0, 0, true), (-100, 0, 0, true), (60, 80, 0, true),
            (57.73, 57.73, 57.73, true), (57.74, 57.74, 57.74, false), (70.72, 70.72, 0, false), (0.01, 0, 0, true)
        };
        foreach (var (x, y, z, expect) in vecCases)
        {
            Assert.True(cart.SetRelativeDelta(x, y, z));
            Assert.Equal(expect, cart.HoldStepMoveButton.IsEnabled);
        }

        // 3) T1 scale boundary property
        var ms = new MoveSidebarView();
        foreach (double s in new[] { 0.01, 0.025, 0.05, 0.099, 0.10 }) Assert.True(ms.SetJogT1Scale(s));
        foreach (double s in new[] { -1.0, 0.0, 0.0099, 0.1001, 0.25, 1.0, double.NaN, double.PositiveInfinity }) Assert.False(ms.SetJogT1Scale(s));

        // 4) Overwrite threshold boundary (5 mm / 2 deg) via real wire telemetry + CapturePoseToTree for Cartesian & 4-DOF SCARA R-R-R-P mixed joints
        using var innerOv = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 4, ArmDof: 4, JointKindMask11: 0b1000, StartHomed: true));
        using var spyOv = new WireSpyTransport(innerOv);
        double[] scaraQ = [0, 0, 0, 0.200, 0, 0, 0, 0, 0, 0, 0];
        double[] scaraXyz = [100, 200, 300];
        double[] scaraRpy = [0, 0, 0];
        spyOv.RewriteReply = (type, _, reply) => type == "GET_JOINT_POSITIONS" && reply.IsOk
            ? reply with { Payload = BuildJointPositionsPayload(4, 4, 0b1000, scaraQ, scaraXyz, scaraRpy) }
            : reply;
        using var clientOv = new CobotDaemonClient(spyOv, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(clientOv.Connect("inmem://rep", "inmem://pub"));
        var winOv = new OmniCoreMainWindow(daemonClient: clientOv);
        try
        {
            ElevateToExpert(winOv, clientOv);
            var msOv = winOv.MoveSidebar;
            var eng = winOv.PolyScopePanel.EditorEngine;

            // Cartesian node within 5.00 mm & 1.99 deg -> overwrites directly; > 5.01 mm -> confirms
            var nCartOk = new SkillFlowTreeNode { NodeId = "ov_c_ok", Kind = SkillFlowNodeKind.MoveL, SpeedMmS = 100, VelScale = 0.25, TargetXyzRpyMmRad = [103.0, 204.0, 300.0, 0, 0, HmiUnits.DegToRad(1.99)] };
            Assert.True(eng.InsertAfterSelected(nCartOk).Ok);
            msOv.SetCaptureFormat(TeachCaptureFormat.CartesianBase);
            Assert.True(msOv.CapturePoseToTree(confirmedOverwrite: false));
            Assert.False(msOv.IsOverwriteConfirmVisible);

            var nCartBig = new SkillFlowTreeNode { NodeId = "ov_c_big", Kind = SkillFlowNodeKind.MoveL, SpeedMmS = 100, VelScale = 0.25, TargetXyzRpyMmRad = [105.01, 200.0, 300.0, 0, 0, 0] };
            Assert.True(eng.InsertAfterSelected(nCartBig).Ok);
            Assert.False(msOv.CapturePoseToTree(confirmedOverwrite: false));
            Assert.True(msOv.IsOverwriteConfirmVisible);

            // 4-DOF SCARA R-R-R-P mixed joint node (prismatic idx 3): diff 4.9 mm <= 5 mm -> no confirm; 5.1 mm > 5 mm -> confirms
            var nScaraOk = new SkillFlowTreeNode { NodeId = "ov_s_ok", Kind = SkillFlowNodeKind.MoveJ, SpeedMmS = 100, VelScale = 0.25, TargetQRad = [HmiUnits.DegToRad(1.9), 0, 0, 0.2049, 0, 0, 0, 0, 0, 0, 0] };
            Assert.True(eng.InsertAfterSelected(nScaraOk).Ok);
            msOv.SetCaptureFormat(TeachCaptureFormat.JointSi);
            Assert.True(msOv.CapturePoseToTree(confirmedOverwrite: false));
            Assert.False(msOv.IsOverwriteConfirmVisible);

            var nScaraBig = new SkillFlowTreeNode { NodeId = "ov_s_big", Kind = SkillFlowNodeKind.MoveJ, SpeedMmS = 100, VelScale = 0.25, TargetQRad = [0, 0, 0, 0.2051, 0, 0, 0, 0, 0, 0, 0] };
            Assert.True(eng.InsertAfterSelected(nScaraBig).Ok);
            Assert.False(msOv.CapturePoseToTree(confirmedOverwrite: false));
            Assert.True(msOv.IsOverwriteConfirmVisible);
        }
        finally
        {
            winOv.Close();
        }
    }

    // ==================== GROUP 3: FUZZ TESTS (>= 10,500 ITERATIONS) ====================

    [AvaloniaFact]
    public void Fuzz_MoveJogDeadmanAndTeach_10500Iterations_ZeroCrashes_100PctFailClosed()
    {
        var rng = new Random(20261205);
        var ms = new MoveSidebarView();
        var cart = ms.CartesianControl;
        var joints = ms.JointsControl;
        var pos = ms.PositionerControl;
        var kp = new TouchNumericKeypadDialog("Fuzz", "mm", 0.0, -100.0, 100.0);
        int executed = 0;

        for (int i = 0; i < 10_500; i++)
        {
            switch (i % 6)
            {
                case 0:
                {
                    int dof = rng.Next(-2, 16);
                    ushort mask = (ushort)rng.Next(0, 8192);
                    var q = new double[11];
                    for (int k = 0; k < 11; k++)
                        q[k] = rng.Next(5) == 0 ? double.NaN : (rng.Next(5) == 1 ? double.PositiveInfinity : (rng.NextDouble() - 0.5) * 20.0);
                    var badSnap = MakeSnap(activeJoints: dof, armDof: rng.Next(0, 10), mask: mask, q11: q);
                    joints.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, true, in badSnap);
                    if (dof is < 3 or > 11 || mask >= (1 << Math.Clamp(dof, 0, 15)))
                        Assert.False(joints.IsTelemetryValid);
                    Assert.False(joints.PreviewJointTargetDisplayValue(rng.Next(-3, 14), rng.Next(2) == 0 ? double.NaN : 1e12));
                    break;
                }
                case 1:
                {
                    double x = (i % 3 == 0) ? double.NaN : (rng.NextDouble() - 0.5) * 400.0;
                    double y = (i % 5 == 0) ? double.NegativeInfinity : (rng.NextDouble() - 0.5) * 400.0;
                    double z = (rng.NextDouble() - 0.5) * 400.0;
                    bool accepted = cart.SetRelativeDelta(x, y, z);
                    if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z) || Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z))) > 100.0)
                        Assert.False(accepted);
                    Assert.False(cart.BeginDirectionHold("INVALID_" + rng.Next(100)));
                    break;
                }
                case 2:
                {
                    double sc = (i % 4) switch { 0 => double.NaN, 1 => -rng.NextDouble(), 2 => 0.1001 + rng.NextDouble(), _ => 0.0099 * rng.NextDouble() };
                    Assert.False(ms.SetJogT1Scale(sc));
                    Assert.False(ms.SelectSubTab((MoveSubTab)rng.Next(10, 99)));
                    ms.SetDeadmanPosition((DeadmanSwitchPosition)rng.Next(10, 99));
                    Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
                    break;
                }
                case 3:
                {
                    string badId = (i % 4) switch { 0 => "../bad", 1 => "bad id", 2 => new string('x', 65 + rng.Next(20)), _ => "bad\t\0id" };
                    Assert.False(ms.SaveTeachPath(badId));
                    Assert.False(ms.RecordWaypoint());
                    Assert.False(ms.CapturePoseToTree());
                    break;
                }
                case 4:
                {
                    double st = (i % 3) switch { 0 => double.NaN, 1 => -rng.NextDouble() * 10, _ => 45.01 + rng.NextDouble() * 100 };
                    Assert.False(pos.SetJogStepDeg(st));
                    Assert.False(pos.BeginAxisHold(rng.Next(-3, 8), rng.Next(2) == 0 ? 0 : 2));
                    break;
                }
                default:
                {
                    string[] evil = ["1,5", "1e999", "NaN", "Infinity", "中文", "--5..2", "99999999999999999", ""];
                    kp.ApplyKey("CLEAR");
                    foreach (char c in evil[rng.Next(evil.Length)]) kp.ApplyKey(c.ToString());
                    Assert.False(kp.TryConfirmAndClose());
                    break;
                }
            }
            executed++;
        }
        Assert.Equal(10_500, executed);
        kp.Close();
    }

    // ==================== GROUP 4: REAL-TCP ZMTP TIMING TESTS (G-POS-06, G-NEG-01/02) ====================

    [AvaloniaFact]
    public void Timing_RealTcpZmtp_GPos06_Heartbeat100ms_AndAllReleasePathsUnder50Ms_AndGNeg0102_Under250Ms()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(
            ActiveJoints: 7, ArmDof: 6, JointKindMask11: 0b0100_0000, StartHomed: true,
            EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));

        var win = new OmniCoreMainWindow(daemonClient: client);
        int lockOrderViolations = 0, disconnectBannerSeen = 0;
        try
        {
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            FlushUi();
            var ms = win.MoveSidebar;
            var holdSync = typeof(CartesianJogControl).GetField("_holdSync", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(ms.CartesianControl)!;
            client.SafetyBannerChanged += (_, ev) =>
            {
                if (Monitor.IsEntered(holdSync)) Interlocked.Increment(ref lockOrderViolations);
                if (ev.State == SafetyBannerState.UnknownDisconnected) Interlocked.Increment(ref disconnectBannerSeen);
            };
            Assert.True(ms.SetJogT1Scale(0.10));

            // Warmup TCP path before timed measurements
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
            ReleaseButton(ms.DeadmanHoldButton);
            client.PollNow();
            FlushUi();

            // G-POS-06: Hold Deadman + Cartesian (+10 mm) for ~350 ms -> >= 3 JOG_KEEPALIVE heartbeats & < 50 ms release JOG_STOP
            long hbBefore = client.KeepaliveSentCount;
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
            var holdSw = Stopwatch.StartNew();
            while (holdSw.ElapsedMilliseconds < 520 && client.KeepaliveSentCount - hbBefore < 3) Thread.Sleep(20);
            Assert.True(client.KeepaliveSentCount - hbBefore >= 3,
                $"Expected >= 3 JOG_KEEPALIVE heartbeats during hold, observed {client.KeepaliveSentCount - hbBefore}");

            var relSw = Stopwatch.StartNew();
            ReleaseButton(ms.DeadmanHoldButton);
            relSw.Stop();
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(relSw.Elapsed.TotalMilliseconds < 50.0, $"PointerReleased JOG_STOP took {relSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // Joint Revolute (+5 deg) + PointerCaptureLost < 50 ms
            client.PollNow(); FlushUi();
            Assert.True(ms.SelectSubTab(MoveSubTab.Joints));
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.JointsControl.BeginJointHold(0, +1));
            var capSw = Stopwatch.StartNew();
            LoseCapture(ms.DeadmanHoldButton);
            capSw.Stop();
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(capSw.Elapsed.TotalMilliseconds < 50.0, $"PointerCaptureLost JOG_STOP took {capSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // Joint Prismatic (+20 mm on slot 6) + PanicPressed < 50 ms
            client.PollNow(); FlushUi();
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.JointsControl.BeginJointHold(6, +1));
            var panicSw = Stopwatch.StartNew();
            Click(ms.DeadmanPanicButton);
            panicSw.Stop();
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(panicSw.Elapsed.TotalMilliseconds < 50.0, $"PanicPressed JOG_STOP took {panicSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // Window.Deactivated < 50 ms
            client.PollNow(); FlushUi();
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.JointsControl.BeginJointHold(0, -1));
            var deactSw = Stopwatch.StartNew();
            ms.OnWindowDeactivated();
            deactSw.Stop();
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(deactSw.Elapsed.TotalMilliseconds < 50.0, $"Window.Deactivated JOG_STOP took {deactSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // G-NEG-01 / G-NEG-02: SuddenDisconnect during active Deadman + Jog -> F058 locks motion & resets MoveSidebar <= 250 ms
            client.PollNow(); FlushUi();
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.JointsControl.BeginJointHold(0, +1));
            var killSw = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            _ = client.PollNow();
            while (killSw.ElapsedMilliseconds < 250 && (ms.DisplayedDeadmanPosition != DeadmanSwitchPosition.Released || ms.DeadmanHoldButton.IsEnabled))
            {
                FlushUi();
                if (ms.DisplayedDeadmanPosition == DeadmanSwitchPosition.Released && !ms.DeadmanHoldButton.IsEnabled) break;
                Thread.Sleep(5);
            }
            FlushUi();
            killSw.Stop();

            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.Equal(DeadmanSwitchPosition.Released, ms.DisplayedDeadmanPosition);
            Assert.False(ms.DeadmanHoldButton.IsEnabled);
            Assert.False(ms.JointsControl.IsTelemetryValid);
            Assert.True(killSw.Elapsed.TotalMilliseconds <= 250.0,
                $"F058 SuddenDisconnect reaction took {killSw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
        }
        finally
        {
            win.Close();
        }
    }

    // ==================== GROUP 5: ADVERSARIAL REGRESSION TESTS (CI-U6 REVIEW FIXES) ====================

    [AvaloniaFact]
    public void Regression_ContinuousRepeat_DisposeJogStop_T1Cap_PanicPress_AndHoldIsolation()
    {
        // 1) Continuous Cartesian repeat loop dispatches >= 2 steps when daemon completes step -> IDLE, and 0 rogue jogs after EndHold
        int jogCartCount = 0;
        using (var innerC = new InMemoryMockTransport(new MockServerOptions(StartHomed: true)))
        using (var spyC = new WireSpyTransport(innerC))
        {
            spyC.RewriteReply = (type, _, reply) =>
            {
                if (type == "JOG_CARTESIAN" && reply.IsOk) Interlocked.Increment(ref jogCartCount);
                if (type == "GET_STATUS" && reply.IsOk && Volatile.Read(ref jogCartCount) > 0)
                {
                    var pl = (JsonObject)reply.Payload.DeepClone();
                    pl["runner_state"] = "IDLE"; // simulate step finished on daemon
                    return reply with { Payload = pl };
                }
                return reply;
            };
            using var clientC = new CobotDaemonClient(spyC, staleTimeoutMs: 500, requestTimeoutMs: 1000);
            Assert.True(clientC.Connect("inmem://rep", "inmem://pub"));
            var msC = new MoveSidebarView(clientC);
            var sn = clientC.LastSnapshot;
            msC.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn);
            msC.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.Equal(CartesianIncrementMode.Continuous, msC.CartesianControl.SelectedIncrement);
            Assert.True(msC.CartesianControl.BeginDirectionHold("X+"));

            var sw = Stopwatch.StartNew();
            while (sw.ElapsedMilliseconds < 800 && Volatile.Read(ref jogCartCount) < 2)
            {
                _ = clientC.PollNow();
                Thread.Sleep(35);
            }
            Assert.True(Volatile.Read(ref jogCartCount) >= 2, $"Expected Continuous mode to repeat >= 2 steps, got {Volatile.Read(ref jogCartCount)}");

            msC.CartesianControl.EndHold("released");
            int afterEnd = Volatile.Read(ref jogCartCount);
            Thread.Sleep(180);
            Assert.Equal(afterEnd, Volatile.Read(ref jogCartCount));
            Assert.False(clientC.IsJogOrBstepActive);

            // 2) Direct Dispose() while Cartesian jogging dispatches JOG_STOP on the wire
            msC.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(msC.CartesianControl.BeginDirectionHold("Y+"), $"step2_beginY: err={msC.CartesianControl.DisplayedShieldError}, dm={clientC.TouchDeadmanHeld}, focus={clientC.WindowHasFocus}, active={clientC.IsJogOrBstepActive}, jog={msC.CartesianControl.IsHoldingJog}");
            Assert.True(clientC.IsJogOrBstepActive, "step2_active");
            spyC.ClearRequests();
            clientC.Dispose();
            Assert.Contains(spyC.SnapshotRequests(), r => r.Type == "JOG_STOP");
        }

        // 3) T1 0.10 speed_scale cap on Positioner/RTCP + SaveTeachPath AUTO rejection + PANIC PointerPressed + hover isolation
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));

        spy.ClearRequests();
        Assert.False(client.BeginPositionerAngleMove(10.0, 0.0, 0.20).Ok);
        Assert.False(client.BeginRtcpCoordinatedJog(5.0, 0.0, 0.45, 0.20).Ok);
        Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type is "SET_POSITIONER_ANGLE" or "JOG_RTCP_COORDINATED");

        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move), "step3_openMove");
            FlushUi();
            var ms = win.MoveSidebar;

            // PANIC triggers immediately on PointerPressed (before release/Click!)
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"), $"step3_beginX: err={ms.CartesianControl.DisplayedShieldError}, dm={client.TouchDeadmanHeld}, active={client.IsJogOrBstepActive}, banner={client.LastSafetyBanner.State}, runner={client.LastSnapshot.Status?.RunnerState}");
            // Hover-exiting a DIFFERENT direction button (X-) must NOT cancel active X+ hold
            ExitButton(ms.CartesianControl.StepperButtons["X-"]);
            Assert.True(ms.CartesianControl.IsHoldingJog, "step3_stillHold");

            long stopsBefore = client.JogStopDispatchedCount;
            PressButton(ms.DeadmanPanicButton); // Press only — NO Click/Release!
            Assert.Equal(DeadmanSwitchPosition.PanicPressed, ms.DisplayedDeadmanPosition);
            Assert.False(client.IsJogOrBstepActive);
            Assert.True(client.JogStopDispatchedCount > stopsBefore, "step3_panicStop");

            // Idle hover-exit over DeadmanHoldButton must NOT wipe PanicPressed back to Released
            ExitButton(ms.DeadmanHoldButton);
            Assert.Equal(DeadmanSwitchPosition.PanicPressed, ms.DisplayedDeadmanPosition);

            // PANIC stays enabled even on StaleTelemetry
            var stale = MakeSnap(freshness: ConnectionFreshnessState.StaleTelemetry);
            ms.ApplyLiveState(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in stale);
            Assert.True(ms.DeadmanPanicButton.IsEnabled, "step3_panicEnabled");

            // External deadman cut clears stuck IsHoldingJog across Cartesian/Joints controls
            _ = client.PollNow();
            var live = client.LastSnapshot;
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in live);
            PressButton(ms.DeadmanHoldButton);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"), $"step3_extBeginX: err={ms.CartesianControl.DisplayedShieldError}, dm={client.TouchDeadmanHeld}, active={client.IsJogOrBstepActive}, runner={live.Status?.RunnerState}");
            client.OnTouchPointerCanceledOrLost(); // external cut bypassing MoveSidebarView
            _ = client.PollNow();
            live = client.LastSnapshot;
            ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in live);
            Assert.False(ms.CartesianControl.IsHoldingJog);

            // SyncNavAccessGates propagates role to MoveSidebar immediately
            win.ShellHost.SetUserRole(HmiUserRole.Expert);
            win.SyncNavAccessGates();
            Assert.True(ms.CapturePoseToNodeButton.IsEnabled, $"step3_capEnabled: runner={live.Status?.RunnerState}");

            // SaveTeachPath rejected in AUTO
            Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            _ = client.PollNow();
            spy.ClearRequests();
            var saveAuto = client.SaveTeachPath("auto_teach_01");
            Assert.False(saveAuto.Ok);
            Assert.Equal("MODE_FORBIDDEN", saveAuto.ErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type == "SAVE_TEACH_PATH");
        }
        finally
        {
            win.Close();
        }
    }

    [AvaloniaFact]
    public void Regression_OverwriteEdgeCases_TcpErrDisplay_PositionerNaNInPlaceNoSpam_AndGhostOverlaySafety()
    {
        // 1) Overwrite edge cases: short TargetQDeg (no IndexOutOfRangeException), prismatic TargetQDeg mismatch on SCARA R-R-R-P (0b1000), uncomparable null TCP, stale banner hides on selection change, TcpTabView shows errors
        using (var inner = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 4, ArmDof: 4, JointKindMask11: 0b1000, StartHomed: true)))
        using (var spy = new WireSpyTransport(inner))
        {
            double[] q4 = [0.0, 0.0, 0.0, 0.25, 0, 0, 0, 0, 0, 0, 0];
            spy.RewriteReply = (type, _, reply) => type == "GET_JOINT_POSITIONS" && reply.IsOk
                ? reply with { Payload = BuildJointPositionsPayload(4, 4, 0b1000, q4, [100, 200, 300], [0, 0, 0]) }
                : reply;
            using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            var win = new OmniCoreMainWindow(daemonClient: client);
            try
            {
                ElevateToExpert(win, client);
                var ms = win.MoveSidebar;
                var eng = win.PolyScopePanel.EditorEngine;

                // Short TargetQDeg (len 3) on 4-DOF SCARA R-R-R-P -> NO crash & requires confirm (dof-mismatch)
                var nShortDeg = new SkillFlowTreeNode { NodeId = "short_deg", Kind = SkillFlowNodeKind.MoveJ, SpeedMmS = 100, VelScale = 0.25, TargetQDeg = [0.0, 0.0, 0.0] };
                eng.TreeModel.RootNodes.Add(nShortDeg);
                eng.SelectedNodeId = "short_deg";
                Assert.False(ms.CapturePoseToTree(confirmedOverwrite: false));
                Assert.Equal("CONFIRM_OVERWRITE_REQUIRED", ms.LastErrorCode);
                Assert.True(ms.IsOverwriteConfirmVisible);

                // Selection change hides stale overwrite confirm banner on RefreshTeachState
                var nOther = CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveL, "other_mv");
                eng.TreeModel.RootNodes.Add(nOther);
                eng.SelectedNodeId = "other_mv";
                ms.RefreshTeachState();
                Assert.False(ms.IsOverwriteConfirmVisible);

                // Uncomparable target (TargetXyzRpyMmRad on node, but telemetry has missing TcpXyzMm) fails closed -> requires confirm
                var noTcpJp = new JointPositionsDto(new double[6], new double[6], "flange", "base", [], [], 4, 4, 0b1000, q4);
                var badTcpSnap = MakeSnap(4, 4, 0b1000, q4) with { JointPositions = noTcpJp };
                ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in badTcpSnap);
                Assert.False(ms.CapturePoseToTree(confirmedOverwrite: false));
                Assert.Equal("CONFIRM_OVERWRITE_REQUIRED", ms.LastErrorCode);

                // TcpTabView displays errors visibly (not only on Cartesian Move tab)
                var okSnap = MakeSnap(4, 4, 0b1000, q4);
                ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in okSnap);
                Assert.True(ms.CartesianControl.SetRelativeDelta(10.0, 0.0, 0.0));
                Assert.False(ms.CartesianControl.BeginRelativeStepHold()); // deadman not held
                var tcpPanel = Assert.IsType<StackPanel>(Assert.IsType<ScrollViewer>(ms.CartesianControl.TcpTabView).Content);
                Assert.Contains(tcpPanel.Children.OfType<TextBlock>(), tb => (tb.Text ?? "").Contains("Hold Deadman"));

                // Window.Close() while holding jog dispatches JOG_STOP before closing
                ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
                Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
                spy.ClearRequests();
            }
            finally
            {
                win.Close();
            }
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "JOG_STOP");
        }

        // 2) Positioner: NaN limits fail closed, in-place refresh preserves Button instances, no 25 Hz RPC spam when unsupported
        using (var innerP = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 7, ArmDof: 6, JointKindMask11: 0, StartHomed: true)))
        using (var spyP = new WireSpyTransport(innerP))
        {
            int extCalls = 0;
            bool unsupported = true;
            spyP.RewriteReply = (type, _, reply) =>
            {
                if (type == "GET_EXTERNAL_AXES")
                {
                    Interlocked.Increment(ref extCalls);
                    if (unsupported) return new("ipc/1.1", "ERROR", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" });
                    return new("ipc/1.1", "EXTERNAL_AXES_STATE", reply.CorrelationId, reply.TsMs, BuildExtAxesPayload(false, true, false));
                }
                if (type == "GET_MULTISEAM_CAD_ZONE_STATE")
                    return new("ipc/1.1", "MULTISEAM_CAD_ZONE_STATE", reply.CorrelationId, reply.TsMs, BuildZoneStatePayload());
                return reply;
            };
            using var clientP = new CobotDaemonClient(spyP, staleTimeoutMs: 500, requestTimeoutMs: 1000);
            Assert.True(clientP.Connect("inmem://rep", "inmem://pub"));
            var msP = new MoveSidebarView(clientP);
            var sn7 = MakeSnap(activeJoints: 7, armDof: 6, mask: 0);
            for (int i = 0; i < 10; i++) msP.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn7);
            Thread.Sleep(80); FlushUi();
            Assert.Equal(1, Volatile.Read(ref extCalls)); // Probed ONCE, NOT 10x / 25Hz spam!

            // In-place refresh preserves held Button instances when topology matches
            unsupported = false;
            var pos = msP.PositionerControl;
            Assert.NotNull(pos.RefreshExternalAxesState());
            var btnBefore = pos.AxisRows[0].PlusButton;
            Assert.NotNull(pos.RefreshExternalAxesState());
            Assert.Same(btnBefore, pos.AxisRows[0].PlusButton);

            // NaN limit fails closed -> positioner_angle_out_of_limits
            var nanAx = new ExternalAxisItemDto(6, "E1", "rotary", 0.0, 0.0, 0.0, double.NaN, 1.5);
            var nanExt = new ExternalAxesStateDto(true, 1, [nanAx], "IDLE", "COMPLETED", false, 0, 3, true, true, true, 0.1, 1, "EMPTY", "", 0, "CLEAR", "");
            pos.ApplyExternalAxesState(nanExt, pos.ZoneState);
            msP.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.False(pos.BeginAxisHold(0, +1));
            Assert.Equal("positioner_angle_out_of_limits", pos.LastErrorCode);

            // 3) MixedNdofJointsControl ghost preview cleans up viewport and NEVER wipes active OBB overlays
            var vp = new AvaloniaOpenGlViewportAdapter();
            var jc = msP.JointsControl;
            jc.BindViewport(vp);
            jc.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, true, in sn7);
            Assert.True(jc.PreviewJointTargetDisplayValue(0, 15.0));
            Assert.True(vp.RenderedNodeCount > 0);
            jc.ClearGhostPreview();
            Assert.Equal(0, vp.RenderedNodeCount); // cleaned up!

            var obbSb = new Scene3DFrameBuilder();
            obbSb.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new(-100, -100, 0), new(100, 100, 200)));
            var obbGraph = obbSb.BuildDiffSnapshot(1, 100);
            vp.SyncSceneGraph(in obbGraph);
            Assert.Equal(1, vp.SyncedObbCount);
            Assert.True(jc.PreviewJointTargetDisplayValue(0, 20.0));
            Assert.Equal(1, vp.SyncedObbCount); // OBB overlay NOT wiped!
            jc.ClearGhostPreview();
            Assert.Equal(1, vp.SyncedObbCount);
            vp.Dispose();
        }
    }

    [AvaloniaFact]
    public void Regression_Round2_ContConcurrency_ShieldRejectStop_ModelSwitchClear_PositionerHardening_AndCompactUi()
    {
        // 1) Continuous loop Shield-reject stop (no 100 ms spam), SetLayout/SetIncrement EndHold, & concurrency stress (0 post-release rogue jogs / cross-gen clobber)
        int cartAttempts = 0, failAfter = 1;
        using (var innerC = new InMemoryMockTransport(new MockServerOptions(StartHomed: true)))
        using (var spyC = new WireSpyTransport(innerC))
        {
            spyC.RewriteReply = (type, _, reply) =>
            {
                if (type == "JOG_CARTESIAN")
                {
                    int n = Interlocked.Increment(ref cartAttempts);
                    if (n > failAfter)
                        return new("ipc/1.1", "ERROR", reply.CorrelationId, reply.TsMs,
                            new JsonObject { ["ok"] = false, ["error_code"] = "RT_V_COLLISION", ["detail"] = "shield_reject_2nd_step" });
                }
                if (type == "GET_STATUS" && reply.IsOk && Volatile.Read(ref cartAttempts) > 0)
                {
                    var pl = (JsonObject)reply.Payload.DeepClone();
                    pl["runner_state"] = "IDLE";
                    return reply with { Payload = pl };
                }
                return reply;
            };
            using var clientC = new CobotDaemonClient(spyC, staleTimeoutMs: 500, requestTimeoutMs: 1000);
            Assert.True(clientC.Connect("inmem://rep", "inmem://pub"));
            var msC = new MoveSidebarView(clientC);
            var sn = clientC.LastSnapshot;
            msC.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn);
            msC.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

            // Shield reject on 2nd continuous step stops hold immediately (0 retry spam) & updates _err/_tcpErr
            Assert.True(msC.CartesianControl.BeginDirectionHold("X+"));
            var sw = Stopwatch.StartNew();
            while (sw.ElapsedMilliseconds < 600 && msC.CartesianControl.IsHoldingJog)
            {
                _ = clientC.PollNow();
                Thread.Sleep(25);
                FlushUi();
            }
            FlushUi();
            Assert.False(msC.CartesianControl.IsHoldingJog);
            Assert.False(clientC.IsJogOrBstepActive);
            int afterRej = Volatile.Read(ref cartAttempts);
            Assert.Equal(2, afterRej);
            Assert.Contains("RT_V_COLLISION", msC.CartesianControl.DisplayedShieldError);
            Thread.Sleep(260);
            _ = clientC.PollNow();
            Assert.Equal(afterRej, Volatile.Read(ref cartAttempts)); // ZERO retry spam!

            // SetLayout & SetIncrement both cut active hold & dispatch JOG_STOP
            failAfter = 1000;
            Assert.True(msC.CartesianControl.BeginDirectionHold("X+"));
            long stopsBefore = clientC.JogStopDispatchedCount;
            msC.CartesianControl.SetLayout(CartesianControlLayout.Arrows);
            Assert.False(msC.CartesianControl.IsHoldingJog);
            Assert.True(clientC.JogStopDispatchedCount > stopsBefore);

            Assert.True(msC.CartesianControl.BeginDirectionHold("Y+"));
            stopsBefore = clientC.JogStopDispatchedCount;
            msC.CartesianControl.SetIncrement(CartesianIncrementMode.Fine1Mm);
            Assert.False(msC.CartesianControl.IsHoldingJog);
            Assert.True(clientC.JogStopDispatchedCount > stopsBefore);

            // Concurrency stress: rapid continuous BeginDirectionHold / EndHold / opposite re-hold -> 0 post-release rogue JOG_CARTESIAN & 0 cross-gen clobber
            msC.CartesianControl.SetIncrement(CartesianIncrementMode.Continuous);
            for (int iter = 0; iter < 12; iter++)
            {
                Assert.True(msC.CartesianControl.BeginDirectionHold(iter % 2 == 0 ? "X+" : "Y-"));
                _ = clientC.PollNow();
                Thread.Sleep(15 + (iter % 5) * 18);
                msC.CartesianControl.EndHold("stress_release");
                int snapCount = Volatile.Read(ref cartAttempts);
                Assert.False(msC.CartesianControl.IsHoldingJog);
                Thread.Sleep(30);
                Assert.Equal(snapCount, Volatile.Read(ref cartAttempts)); // 0 rogue jogs after EndHold!
            }
            // Quick release + immediate opposite re-hold must NOT be clobbered by prior gen
            Assert.True(msC.CartesianControl.BeginDirectionHold("X+"));
            Thread.Sleep(95);
            msC.CartesianControl.EndHold("swap");
            Assert.True(msC.CartesianControl.BeginDirectionHold("Y+"));
            Thread.Sleep(60);
            Assert.True(msC.CartesianControl.IsHoldingJog);
            msC.CartesianControl.EndHold("done");
        }

        // 2) Same-session 9-DOF -> 6-DOF switch clears Positioner, direct Epoch reconnect stays fresh, ApplyExternalAxesState cuts hold, ZoneCorrupt locks Independent, 3rd rotary disabled in RTCP, EndHold RPC scope
        bool calibCorrupt = false, verified = true, zoneCorrupt = false;
        int extRpcCalls = 0, wireDof = 9;
        ushort wireMask = 0b0_0100_0000;
        double[] wireQ = [0, 0, 0, 0, 0, 0, 0.25, HmiUnits.DegToRad(10.0), HmiUnits.DegToRad(-15.0), 0, 0];
        using (var innerP = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 9, ArmDof: 6, JointKindMask11: 0b0_0100_0000, StartHomed: true)))
        using (var spyP = new WireSpyTransport(innerP))
        {
            spyP.RewriteReply = (type, _, reply) => type switch
            {
                "GET_JOINT_POSITIONS" when reply.IsOk => reply with { Payload = BuildJointPositionsPayload(wireDof, 6, wireMask, wireQ, [450, 0, 300], [0, 1.57, 0]) },
                "GET_EXTERNAL_AXES" => BuildExtAndCount(),
                "GET_MULTISEAM_CAD_ZONE_STATE" => new("ipc/1.1", "MULTISEAM_CAD_ZONE_STATE", reply.CorrelationId, reply.TsMs, BuildZoneStatePayload(zoneCorrupt)),
                "SET_POSITIONER_ANGLE" => new("ipc/1.1", "POSITIONER_ANGLE_SET", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true, ["moving"] = true }),
                "JOG_RTCP_COORDINATED" => new("ipc/1.1", "RTCP_COORDINATED_JOG_STARTED", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true }),
                _ => reply
            };
            IpcEnvelopeDto BuildExtAndCount()
            {
                Interlocked.Increment(ref extRpcCalls);
                return new("ipc/1.1", "EXTERNAL_AXES_STATE", "c", 1, BuildExtAxesPayload(calibCorrupt, verified, includeTrack: true));
            }
            using var clientP = new CobotDaemonClient(spyP, staleTimeoutMs: 500, requestTimeoutMs: 1000);
            Assert.True(clientP.Connect("inmem://rep", "inmem://pub"));
            var win = new OmniCoreMainWindow(daemonClient: clientP);
            try
            {
                ElevateToExpert(win, clientP);
                var ms = win.MoveSidebar;
                var pos = ms.PositionerControl;

                // Compact 2-row Teach UI & Deadman geometry (Visual QA 1280x800) + Move -> None -> Move re-activation
                Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move)); FlushUi();
                Assert.Equal("T1: 0.10", ms.T1ScaleButton.Content?.ToString());
                Assert.Equal("Joint SI", ms.CaptureFormatToggleButton.Content?.ToString());
                Assert.Equal("Rec WP", ms.RecordWaypointButton.Content?.ToString());
                Assert.Equal("Save", ms.SaveTeachPathButton.Content?.ToString());
                Assert.True(ms.CapturePoseToNodeButton.MinWidth >= 160 && ms.CapturePoseToNodeButton.MinHeight >= 52);
                Assert.Equal(68.0, ms.DeadmanHoldButton.Height);
                Assert.Equal(12.0, ms.DeadmanBarContainer.Margin.Top);
                int extBeforeReopen = Volatile.Read(ref extRpcCalls);
                Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move)); FlushUi(); // Move -> None
                Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move)); FlushUi(); // None -> Move
                Thread.Sleep(60); FlushUi();
                Assert.True(Volatile.Read(ref extRpcCalls) > extBeforeReopen); // OnSidebarActivated ran on reopen!

                // Overwrite confirm visible hides duplicate _teachSt beneath _ovCard
                var eng = win.PolyScopePanel.EditorEngine;
                var nBig = new SkillFlowTreeNode { NodeId = "ov_vis", Kind = SkillFlowNodeKind.MoveL, SpeedMmS = 100, VelScale = 0.25, TargetXyzRpyMmRad = [900, 0, 300, 0, 0, 0] };
                eng.TreeModel.RootNodes.Add(nBig); eng.SelectedNodeId = "ov_vis";
                ms.SetCaptureFormat(TeachCaptureFormat.CartesianBase);
                Assert.False(ms.CapturePoseToTree(false));
                Assert.True(ms.IsOverwriteConfirmVisible);
                var tcCol = Assert.IsType<StackPanel>(Assert.IsType<Border>(Assert.IsType<StackPanel>(Assert.IsType<DockPanel>(ms.Content!).Children[0]).Children[1]).Child!);
                var teachStTb = Assert.IsType<TextBlock>(tcCol.Children[^1]);
                Assert.False(teachStTb.IsVisible); // hidden while _ovCard visible!
                Click(ms.CancelOverwriteButton);
                Assert.False(ms.IsOverwriteConfirmVisible);
                Assert.False(teachStTb.IsVisible); // stays hidden after cancel!

                // Positioner populated on 9-DOF
                Assert.NotNull(pos.RefreshExternalAxesState());
                Assert.True(ms.SelectSubTab(MoveSubTab.Positioner));
                Thread.Sleep(60); FlushUi(); // drain SelectSubTab's RefreshExternalAxesBg()
                Assert.Equal(3, pos.ExtAxisCount);

                // EndHold("window_deactivated") does NOT spawn background GET_EXTERNAL_AXES; EndHold("pos_rel") DOES
                ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
                Assert.True(pos.BeginAxisHold(1, +1));
                int callsBeforeDeact = Volatile.Read(ref extRpcCalls);
                ms.OnWindowDeactivated();
                Thread.Sleep(60); FlushUi();
                Assert.Equal(callsBeforeDeact, Volatile.Read(ref extRpcCalls));
                ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
                Assert.True(pos.BeginAxisHold(1, +1));
                pos.EndHold("pos_rel");
                var relSw = Stopwatch.StartNew();
                while (relSw.ElapsedMilliseconds < 400 && Volatile.Read(ref extRpcCalls) == callsBeforeDeact) Thread.Sleep(15);
                FlushUi();
                Assert.True(Volatile.Read(ref extRpcCalls) > callsBeforeDeact);

                // ApplyExternalAxesState cuts active hold on CalibCorrupt / topology change BEFORE rebuilding buttons
                ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
                Assert.True(pos.BeginAxisHold(1, +1));
                long stopsBefore = clientP.JogStopDispatchedCount;
                var corruptExt = pos.ExternalAxesState! with { CalibCorrupt = true };
                pos.ApplyExternalAxesState(corruptExt, pos.ZoneState);
                Assert.False(pos.IsHoldingJog);
                Assert.True(clientP.JogStopDispatchedCount > stopsBefore);

                // ZoneCorrupt locks IndependentModeButton AND rejects BeginAxisHold
                var okExt = pos.ExternalAxesState! with { CalibCorrupt = false, Verified = true };
                var badZone = pos.ZoneState! with { ZoneCorrupt = true };
                pos.ApplyExternalAxesState(okExt, badZone);
                Assert.False(pos.IndependentModeButton.IsEnabled);
                Assert.False(pos.RtcpModeButton.IsEnabled);
                Assert.False(pos.BeginAxisHold(1, +1));
                Assert.Equal("corrupt_workspace_zone_registry", pos.LastErrorCode);

                // 3 rotary external axes in LockedTcpRtcp mode: rotary index >= 2 disabled
                var rot3 = new ExternalAxesStateDto(true, 3, [
                    new(6, "E1", "rotary", 0, 0, 0, -1.5, 1.5),
                    new(7, "E2", "rotary", 0, 0, 0, -1.5, 1.5),
                    new(8, "E3", "rotary", 0, 0, 0, -1.5, 1.5)
                ], "IDLE", "COMPLETED", false, 0, 3, true, true, true, 0.1, 1, "EMPTY", "", 0, "CLEAR", "");
                pos.ApplyExternalAxesState(rot3, pos.ZoneState! with { ZoneCorrupt = false });
                Assert.True(pos.SetMode(PositionerJogMode.LockedTcpRtcp));
                Assert.True(pos.AxisRows[0].PlusButton.IsEnabled);
                Assert.True(pos.AxisRows[1].PlusButton.IsEnabled);
                Assert.False(pos.AxisRows[2].PlusButton.IsEnabled);
                Assert.False(pos.AxisRows[2].MinusButton.IsEnabled);

                // Same-session model switch (9-DOF -> 6-DOF) clears Positioner, disables Pos/RTCP tab, switches back to Move, cuts hold
                Assert.True(pos.SetMode(PositionerJogMode.IndependentAxis));
                Assert.True(pos.BeginAxisHold(0, +1));
                stopsBefore = clientP.JogStopDispatchedCount;
                wireDof = 6; wireMask = 0; wireQ = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
                var snap6 = MakeSnap(activeJoints: 6, armDof: 6, mask: 0);
                ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap6);
                Assert.False(pos.IsHoldingJog);
                Assert.True(clientP.JogStopDispatchedCount > stopsBefore);
                Assert.Null(pos.ExternalAxesState);
                Assert.Null(pos.ZoneState);
                Assert.Equal(0, pos.ExtAxisCount);
                Assert.False(ms.SubTabButtons[MoveSubTab.Positioner].IsEnabled);
                Assert.Equal(MoveSubTab.Move, ms.ActiveSubTab);

                // Direct SessionEpoch reconnect onto a fresh tick clears old state AND remains fresh (RefreshButton enabled!)
                wireDof = 9; wireMask = 0b0_0100_0000; wireQ = [0, 0, 0, 0, 0, 0, 0.25, 0.1, -0.1, 0, 0];
                var snap9 = MakeSnap(activeJoints: 9, armDof: 6, mask: 0b0_0100_0000, q11: wireQ);
                ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);
                Assert.NotNull(pos.RefreshExternalAxesState());
                Assert.Equal(3, pos.ExtAxisCount);
                clientP.Disconnect();
                Assert.True(clientP.Connect("inmem://rep", "inmem://pub")); // bumps SessionEpoch!
                var freshAfterReconn = clientP.LastSnapshot;
                pos.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, true, in freshAfterReconn);
                Assert.Null(pos.ExternalAxesState); // old epoch cleared
                Assert.True(pos.RefreshButton.IsEnabled); // STILL fresh (not stuck _fresh = false)!

                // MixedNdofJointsControl: [SCHEMATIC] ghost fallback prefix, extreme bounds overflow guard, huge preview rejected without mutating _ghostQ, SetFilter EndHold
                var jc = ms.JointsControl;
                var qMinBad = Enumerable.Repeat(-1e308, 11).ToArray();
                var qMaxBad = Enumerable.Repeat(1e308, 11).ToArray();
                var snapBadLim = MakeSnap(6, 6, 0, new double[11], qMinBad, qMaxBad);
                jc.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, true, in snapBadLim);
                Assert.Equal("Limits: UNKNOWN", jc.AxisRows[0].LimitStatusText.Text);
                Assert.True(jc.PreviewJointTargetDisplayValue(0, 15.0));
                Assert.StartsWith("[SCHEMATIC]", jc.DisplayedGhostSummary);
                double prevGhost0 = jc.GhostTargetQSi![0];
                Assert.False(jc.PreviewJointTargetDisplayValue(0, 1e12));
                Assert.Equal(prevGhost0, jc.GhostTargetQSi![0], 9); // not mutated on failed FK!
                jc.SetFilter((MechanicalUnitFilter)99);
                Assert.Equal(MechanicalUnitFilter.All, jc.ActiveFilter);

                // Spec MAJOR-1: OnWindowDeactivated cuts Deadman/Jog WITHOUT closing an open modal UP-11 keypad
                var kp = win.CreateNumericKeypad("Test", "mm", 10, -100, 100);
                var kpField = typeof(MoveSidebarView).GetField("_kp", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
                kpField.SetValue(ms, kp);
                kp.Show();
                Assert.True(kp.IsVisible);
                ms.OnWindowDeactivated();
                Assert.True(kp.IsVisible); // NOT closed by Window.Deactivated!
                ms.OnSidebarDeactivating();
                Assert.False(kp.IsVisible); // Closed on sidebar deactivation!
            }
            finally
            {
                win.Close();
            }
        }
    }

    [AvaloniaFact]
    public void Regression_Round3_InFlight9DofProbeCancelledOnSwitchTo6Dof_NullJpClear_AndT1ScaleFormat()
    {
        // Bug 3: In-flight 9-DOF RefreshExternalAxesBg() started while _ext == null MUST be discarded after 9-DOF -> 6-DOF switch
        using var extEntered = new ManualResetEventSlim(false);
        using var extRelease = new ManualResetEventSlim(false);
        using var innerE = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 9, ArmDof: 6, JointKindMask11: 0b0_0100_0000, StartHomed: true));
        using var spyE = new WireSpyTransport(innerE);
        spyE.RewriteReply = (type, _, reply) =>
        {
            if (type == "GET_EXTERNAL_AXES")
            {
                extEntered.Set();
                extRelease.Wait(2000);
                return new("ipc/1.1", "EXTERNAL_AXES_STATE", reply.CorrelationId, reply.TsMs, BuildExtAxesPayload(false, true, includeTrack: true));
            }
            if (type == "GET_MULTISEAM_CAD_ZONE_STATE")
                return new("ipc/1.1", "MULTISEAM_CAD_ZONE_STATE", reply.CorrelationId, reply.TsMs, BuildZoneStatePayload(false));
            return reply;
        };
        using var clientE = new CobotDaemonClient(spyE, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(clientE.Connect("inmem://rep", "inmem://pub"));
        var msE = new MoveSidebarView(clientE);
        double[] q9 = [0, 0, 0, 0, 0, 0, 0.25, 0.1, -0.1, 0, 0];
        var snap9 = MakeSnap(activeJoints: 9, armDof: 6, mask: 0b0_0100_0000, q11: q9);
        msE.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);
        Assert.True(extEntered.Wait(1500), "Expected 9-DOF probe to enter GET_EXTERNAL_AXES");
        Assert.Null(msE.PositionerControl.ExternalAxesState); // still in flight!

        // Switch to 6-DOF BEFORE the in-flight 9-DOF probe finishes
        var snap6 = MakeSnap(activeJoints: 6, armDof: 6, mask: 0);
        msE.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap6);
        extRelease.Set();
        Thread.Sleep(80);
        FlushUi();
        Assert.Null(msE.PositionerControl.ExternalAxesState);
        Assert.Equal(0, msE.PositionerControl.ExtAxisCount);
        Assert.False(msE.SubTabButtons[MoveSubTab.Positioner].IsEnabled);

        // Fresh snapshot with null JointPositions also clears PositionerControl
        msE.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);
        Assert.NotNull(msE.PositionerControl.RefreshExternalAxesState());
        Assert.Equal(3, msE.PositionerControl.ExtAxisCount);
        var snapNullJp = snap9 with { JointPositions = null };
        msE.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapNullJp);
        Assert.Null(msE.PositionerControl.ExternalAxesState);
        Assert.Equal(0, msE.PositionerControl.ExtAxisCount);

        // SetJogT1Scale(0.10) preserves "T1: 0.10" label formatting
        Assert.True(msE.SetJogT1Scale(0.10));
        Assert.Equal("T1: 0.10", msE.T1ScaleButton.Content?.ToString());
    }

    [AvaloniaFact]
    public void Regression_Round3_InFlightContLoopStepTransition_DeadmanReleaseBlocksStep2RogueJog()
    {
        // Bug 1B: In-flight StartContLoop step transition (JOG_STOP active inside _holdSync) + UI Deadman release MUST NOT fire step-2 JOG_CARTESIAN
        using var stopEntered = new ManualResetEventSlim(false);
        using var stopRelease = new ManualResetEventSlim(false);
        int cartCount = 0, jogStopHits = 0;
        using var innerD = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spyD = new WireSpyTransport(innerD);
        spyD.RewriteReply = (type, _, reply) =>
        {
            if (type == "JOG_CARTESIAN" && reply.IsOk) Interlocked.Increment(ref cartCount);
            if (type == "JOG_STOP" && Interlocked.Increment(ref jogStopHits) == 1)
            {
                stopEntered.Set();
                stopRelease.Wait(400);
            }
            if (type == "GET_STATUS" && reply.IsOk && Volatile.Read(ref cartCount) > 0)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["runner_state"] = "IDLE";
                return reply with { Payload = pl };
            }
            return reply;
        };
        using var clientD = new CobotDaemonClient(spyD, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(clientD.Connect("inmem://rep", "inmem://pub"));
        var msD = new MoveSidebarView(clientD);
        var sn = clientD.LastSnapshot;
        msD.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn);
        msD.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(msD.CartesianControl.BeginDirectionHold("X+"));
        // Advance snapshot to RunnerState="IDLE" & MonotonicSeq > seq BEFORE 100 ms repeat fires so UI thread won't block on _ioLock in PollNow()
        _ = clientD.PollNow();
        Assert.True(stopEntered.Wait(600), "Expected StartContLoop to enter step-2 JOG_STOP");

        // Release JOG_STOP 30 ms after UI thread invokes ReleaseDeadman while StartContLoop is inside _holdSync
        _ = Task.Run(() => { Thread.Sleep(30); stopRelease.Set(); });
        var cutSw = Stopwatch.StartNew();
        msD.ReleaseDeadman("in_flight_cut");
        cutSw.Stop();
        FlushUi();
        Assert.Equal(1, Volatile.Read(ref cartCount)); // ZERO step-2 JOG_CARTESIAN after Deadman release!
        Assert.True(cutSw.ElapsedMilliseconds < 250, $"ReleaseDeadman stalled for {cutSw.ElapsedMilliseconds} ms");
        Assert.False(msD.CartesianControl.IsHoldingJog);
        Assert.False(clientD.IsJogOrBstepActive);
    }

    [AvaloniaFact]
    public void Regression_Round3_CrossGenErrorAndStopClobber_AndStaleLastJogErrorClear()
    {
        // Bug 1A + 4c: Stale Gen-1 Shield reject UI post must NOT clobber newer Gen-2 hold's clean error banner; local reject must NOT resurface stale wire error
        int attempts = 0;
        using var innerG = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spyG = new WireSpyTransport(innerG);
        spyG.RewriteReply = (type, _, reply) =>
        {
            if (type == "JOG_CARTESIAN")
            {
                int n = Interlocked.Increment(ref attempts);
                if (n == 2)
                    return new("ipc/1.1", "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = false, ["error_code"] = "RT_V_COLLISION", ["detail"] = "gen1_step2_reject" });
            }
            if (type == "GET_STATUS" && reply.IsOk && Volatile.Read(ref attempts) > 0)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["runner_state"] = "IDLE";
                return reply with { Payload = pl };
            }
            return reply;
        };
        using var clientG = new CobotDaemonClient(spyG, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(clientG.Connect("inmem://rep", "inmem://pub"));
        var msG = new MoveSidebarView(clientG);
        var sn = clientG.LastSnapshot;
        msG.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn);
        msG.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

        Assert.True(msG.CartesianControl.BeginDirectionHold("X+"));
        // Wait for Gen 1 step-2 reject (WITHOUT flushing UI yet so Gen 1's posted SetErr is queued!)
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 600 && msG.CartesianControl.IsHoldingJog)
        {
            _ = clientG.PollNow();
            Thread.Sleep(20);
        }
        Assert.False(msG.CartesianControl.IsHoldingJog);
        // Immediately start Gen 2 ("Y+") BEFORE Gen 1's queued UI post runs
        Assert.True(msG.CartesianControl.BeginDirectionHold("Y+"));
        FlushUi();
        Assert.True(msG.CartesianControl.IsHoldingJog);
        Assert.True(clientG.IsJogOrBstepActive);
        Assert.Equal("", msG.CartesianControl.DisplayedShieldError); // Gen-1 stale error did NOT clobber Gen-2!
        msG.CartesianControl.EndHold("done");

        // Bug 4c: After a wire reject sets LastJogError, a subsequent local reject (without wire call) must NOT resurface the stale wire error
        spyG.RewriteReply = (type, _, reply) => type == "JOG_CARTESIAN"
            ? new("ipc/1.1", "ERROR", reply.CorrelationId, reply.TsMs,
                new JsonObject { ["ok"] = false, ["error_code"] = "RT_V_SINGULARITY", ["detail"] = "old_wire_err" })
            : reply;
        Assert.False(clientG.TryBeginCartesianJog(10.0, 0.0, 0.0, 0.10));
        Assert.Contains("RT_V_SINGULARITY", clientG.LastJogError);
        // Release deadman so next TryBeginCartesianJog fails locally BEFORE wire
        clientG.OnTouchPointerCanceledOrLost();
        Assert.False(clientG.TryBeginCartesianJog(10.0, 0.0, 0.0, 0.10));
        Assert.Equal("", clientG.LastJogError);
    }

    [AvaloniaTheory]
    [InlineData("ReleaseDeadman", "JOG_STOP")]
    [InlineData("PanicPressed", "JOG_STOP")]
    [InlineData("WindowDeactivated", "JOG_STOP")]
    [InlineData("RequestSafeDisconnect", "JOG_STOP")]
    [InlineData("WindowDeactivated", "JOG_CARTESIAN")]
    [InlineData("ReleaseDeadman", "JOG_CARTESIAN")]
    public void Regression_Blocker1_SuddenDisconnectDuringContLoop_AndConcurrentUiSafetyCut_ZeroDeadlock_ZeroRogueJog(
        string uiTrigger, string disconnectWireCommand)
    {
        // R3 AB-BA Deadlock Regression (_eventLock -> _holdSync -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock):
        // Real OmniCoreMainWindow wired to CobotDaemonClient (synchronous UI-thread SafetyBannerChanged -> ApplySafetyBannerCore -> EndHold).
        // Inject transport IOException mid step-2 JOG_STOP or JOG_CARTESIAN while StartContLoop holds _holdSync,
        // concurrently trigger UI-thread ReleaseDeadman / PANIC / SetWindowFocus(false) / RequestSafeDisconnect,
        // and verify < 500 ms completion, 0 deadlock, 0 rogue step-2/step-3 JOG_CARTESIAN, and fail-closed UnknownDisconnected banner.
        Assert.True(Dispatcher.UIThread.CheckAccess());
        using var wireEntered = new ManualResetEventSlim(false);
        using var wireRelease = new ManualResetEventSlim(false);
        int cartAttempts = 0, cartOkCount = 0, jogStopHits = 0;

        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        spy.BeforeSend = (type, _) =>
        {
            if (type == "JOG_CARTESIAN")
            {
                int n = Interlocked.Increment(ref cartAttempts);
                if (disconnectWireCommand == "JOG_CARTESIAN" && n == 2)
                {
                    wireEntered.Set();
                    wireRelease.Wait(400);
                    throw new IOException("injected_sudden_disconnect_step2_jog_cartesian");
                }
            }
            if (type == "JOG_STOP" && disconnectWireCommand == "JOG_STOP" && Interlocked.Increment(ref jogStopHits) == 1)
            {
                wireEntered.Set();
                wireRelease.Wait(400);
                throw new IOException("injected_sudden_disconnect_step2_jog_stop");
            }
            return null;
        };
        spy.RewriteReply = (type, _, reply) =>
        {
            if (type == "JOG_CARTESIAN" && reply.IsOk) Interlocked.Increment(ref cartOkCount);
            if (type == "GET_STATUS" && reply.IsOk && Volatile.Read(ref cartOkCount) > 0)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["runner_state"] = "IDLE";
                return reply with { Payload = pl };
            }
            return reply;
        };

        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        var win = new OmniCoreMainWindow(daemonClient: client);
        int lockOrderViolations = 0, disconnectBannerSeen = 0;
        try
        {
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            FlushUi();
            var ms = win.MoveSidebar;
            var holdSync = typeof(CartesianJogControl).GetField("_holdSync", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(ms.CartesianControl)!;
            client.SafetyBannerChanged += (_, ev) =>
            {
                if (Monitor.IsEntered(holdSync)) Interlocked.Increment(ref lockOrderViolations);
                if (ev.State == SafetyBannerState.UnknownDisconnected) Interlocked.Increment(ref disconnectBannerSeen);
            };

            // Spec MINOR-1 check: Row 1 of Teach bar uses WrapPanel so narrow 1024 px wraps cleanly instead of clipping
            var tcCol = Assert.IsType<StackPanel>(Assert.IsType<Border>(Assert.IsType<StackPanel>(Assert.IsType<DockPanel>(ms.Content!).Children[0]).Children[1]).Child!);
            Assert.IsType<WrapPanel>(tcCol.Children[0]);

            ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
            Assert.Equal(1, Volatile.Read(ref cartOkCount));
            // Advance snapshot to RunnerState="IDLE" & MonotonicSeq > seq so StartContLoop enters step-2 transition at 100 ms
            _ = client.PollNow();
            FlushUi();
            Assert.True(wireEntered.Wait(600), $"Expected StartContLoop to enter step-2 {disconnectWireCommand}");

            // Release injected disconnect 15 ms after UI thread starts its concurrent safety transition
            _ = Task.Run(() => { Thread.Sleep(15); wireRelease.Set(); });
            var sw = Stopwatch.StartNew();
            switch (uiTrigger)
            {
                case "ReleaseDeadman":
                    ms.ReleaseDeadman("blocker1_deadman_release");
                    break;
                case "PanicPressed":
                    ms.SetDeadmanPosition(DeadmanSwitchPosition.PanicPressed);
                    break;
                case "WindowDeactivated":
                    client.SetWindowFocus(false);
                    ms.OnWindowDeactivated();
                    break;
                case "RequestSafeDisconnect":
                    win.RequestSafeDisconnect();
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(uiTrigger), uiTrigger, null);
            }
            sw.Stop();
            FlushUi();

            // Wait boundedly for background StartContLoop post-lock FlushPendingWireDisconnectBanner() to settle on UI thread
            var settleSw = Stopwatch.StartNew();
            while (settleSw.ElapsedMilliseconds < 250 &&
                   (client.IsConnected || win.DisplayedSafetyBanner != SafetyBannerGuard.UnknownDisconnectedBanner || ms.CartesianControl.IsHoldingJog))
            {
                FlushUi();
                Thread.Sleep(5);
            }
            FlushUi();

            Assert.True(sw.ElapsedMilliseconds < 500, $"[{uiTrigger}/{disconnectWireCommand}] UI safety cut stalled {sw.ElapsedMilliseconds} ms (>= 500 ms)!");
            Assert.Equal(1, Volatile.Read(ref cartOkCount)); // ZERO rogue step-2/step-3 JOG_CARTESIAN succeeded!
            if (disconnectWireCommand == "JOG_STOP")
                Assert.Equal(1, Volatile.Read(ref cartAttempts)); // ZERO rogue step-2 JOG_CARTESIAN even attempted!
            else
                Assert.Equal(2, Volatile.Read(ref cartAttempts)); // Attempt 1 succeeded, attempt 2 threw IOException; 0 step-3!

            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, win.DisplayedSafetyBanner);
            Assert.False(ms.CartesianControl.IsHoldingJog);
            Assert.False(client.IsJogOrBstepActive);
            Assert.False(client.TouchDeadmanHeld);
            Assert.False(ms.DeadmanHoldButton.IsEnabled);
            Assert.Equal("", ms.CartesianControl.DisplayedShieldError); // Offline/disconnected UI must NOT resurrect stale "JOG_CARTESIAN rejected." error
            Assert.Equal(0, Volatile.Read(ref lockOrderViolations)); // STRICT DAG: _eventLock NEVER acquired while holding _holdSync!
            Assert.True(Volatile.Read(ref disconnectBannerSeen) >= 1);
        }
        finally
        {
            wireRelease.Set();
            win.Close();
        }
    }

    [AvaloniaFact]
    public void Regression_Blocker1_BeginDirectionAndRelativeStep_WireDisconnectFlushesOutsideHoldSync()
    {
        // Verify BeginDirectionHold and BeginRelativeStepHold flush _pendingWireDisconnectBanner OUTSIDE _holdSync
        // when JOG_CARTESIAN hits a sudden transport IOException on a live OmniCoreMainWindow.
        foreach (bool relativeStep in new[] { false, true })
        {
            using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            using var spy = new WireSpyTransport(inner);
            spy.BeforeSend = (type, _) => type == "JOG_CARTESIAN" ? throw new IOException("sudden_disconnect_begin_jog") : null;
            using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            var win = new OmniCoreMainWindow(daemonClient: client);
            int lockOrderViolations = 0, disconnectBannerSeen = 0;
            try
            {
                Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move));
                FlushUi();
                var ms = win.MoveSidebar;
                var holdSync = typeof(CartesianJogControl).GetField("_holdSync", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(ms.CartesianControl)!;
                client.SafetyBannerChanged += (_, ev) =>
                {
                    if (Monitor.IsEntered(holdSync)) Interlocked.Increment(ref lockOrderViolations);
                    if (ev.State == SafetyBannerState.UnknownDisconnected) Interlocked.Increment(ref disconnectBannerSeen);
                };
                ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
                if (relativeStep) Assert.True(ms.CartesianControl.SetRelativeDelta(10.0, 0.0, 0.0));

                var sw = Stopwatch.StartNew();
                bool started = relativeStep ? ms.CartesianControl.BeginRelativeStepHold() : ms.CartesianControl.BeginDirectionHold("X+");
                sw.Stop();
                FlushUi();

                Assert.False(started);
                Assert.True(sw.ElapsedMilliseconds < 500, $"Begin jog wire disconnect stalled {sw.ElapsedMilliseconds} ms");
                Assert.False(client.IsConnected);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
                Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, win.DisplayedSafetyBanner);
                Assert.False(ms.CartesianControl.IsHoldingJog);
                Assert.False(client.IsJogOrBstepActive);
                Assert.Equal("", ms.CartesianControl.DisplayedShieldError); // Offline UI must NOT clobber cleared error with "JOG_CARTESIAN rejected." / "Relative TCP step rejected."
                Assert.Equal(0, Volatile.Read(ref lockOrderViolations)); // STRICT DAG: _holdSync released BEFORE FlushPendingWireDisconnectBanner()!
                Assert.True(Volatile.Read(ref disconnectBannerSeen) >= 1);
            }
            finally
            {
                win.Close();
            }
        }
    }

    [AvaloniaTheory]
    [InlineData("JOG_STOP")]
    [InlineData("JOG_CARTESIAN")]
    public void Regression_Blocker1_DeterministicEventLockHeldOnUiThread_WhileStartContLoopDisconnects_ZeroDeadlock(string disconnectWireCommand)
    {
        // Deterministic AB-BA proof: UI thread acquires _eventLock FIRST (via PollNow -> RaiseEventsForEpoch) and holds it
        // while StartContLoop enters _holdSync, injects IOException populating a guaranteed non-stolen _pendingWireDisconnectBanner,
        // and exits _holdSync before calling FlushPendingWireDisconnectBanner(); UI thread then enters OmniCoreMainWindow's
        // synchronous SafetyBannerChanged -> ApplySafetyBannerCore -> EndHold -> lock(_holdSync).
        Assert.True(Dispatcher.UIThread.CheckAccess());
        using var wireEntered = new ManualResetEventSlim(false);
        using var wireRelease = new ManualResetEventSlim(false);
        int cartAttempts = 0, cartOkCount = 0, jogStopHits = 0, armBarrier = 0, barrierTriggered = 0, lockOrderViolations = 0, disconnectBannerSeen = 0;

        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        spy.BeforeSend = (type, _) =>
        {
            if (type == "JOG_CARTESIAN")
            {
                int n = Interlocked.Increment(ref cartAttempts);
                if (disconnectWireCommand == "JOG_CARTESIAN" && n == 2)
                {
                    wireEntered.Set();
                    wireRelease.Wait(400);
                    throw new IOException("det_barrier_disconnect_jog_cartesian");
                }
            }
            if (type == "JOG_STOP" && disconnectWireCommand == "JOG_STOP" && Interlocked.Increment(ref jogStopHits) == 1)
            {
                wireEntered.Set();
                wireRelease.Wait(400);
                throw new IOException("det_barrier_disconnect_jog_stop");
            }
            return null;
        };
        spy.RewriteReply = (type, _, reply) =>
        {
            if (type == "JOG_CARTESIAN" && reply.IsOk) Interlocked.Increment(ref cartOkCount);
            if (type == "GET_STATUS" && reply.IsOk && Volatile.Read(ref cartOkCount) > 0)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["runner_state"] = "IDLE";
                return reply with { Payload = pl };
            }
            return reply;
        };

        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        object? holdSync = null;
        // Subscribe BEFORE OmniCoreMainWindow so this probe runs FIRST while UI thread holds _eventLock!
        client.SafetyBannerChanged += (_, ev) =>
        {
            if (holdSync is not null && Monitor.IsEntered(holdSync)) Interlocked.Increment(ref lockOrderViolations);
            if (ev.State == SafetyBannerState.UnknownDisconnected) Interlocked.Increment(ref disconnectBannerSeen);
            if (Dispatcher.UIThread.CheckAccess() && Interlocked.CompareExchange(ref armBarrier, 0, 1) == 1)
            {
                Interlocked.Increment(ref barrierTriggered);
                // UI thread now holds _eventLock; wait until StartContLoop is inside _holdSync + BeforeSend,
                // release IOException so _pendingWireDisconnectBanner is populated without being stolen, then let
                // StartContLoop finish EndJogHoldCore/TryBeginCartesianJogCore before OmniCoreMainWindow calls EndHold!
                Assert.True(wireEntered.Wait(600), $"Expected StartContLoop to hit step-2 {disconnectWireCommand} while UI holds _eventLock");
                wireRelease.Set();
                Thread.Sleep(25);
            }
        };

        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            FlushUi();
            var ms = win.MoveSidebar;
            holdSync = typeof(CartesianJogControl).GetField("_holdSync", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(ms.CartesianControl)!;
            ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
            Assert.Equal(1, Volatile.Read(ref cartOkCount));

            // Arm barrier right before PollNow() on UI thread: PollNow releases _ioLock, advances MonotonicSeq & RunnerState=IDLE,
            // then acquires _eventLock and invokes our probe BEFORE OmniCoreMainWindow._onDaemonBanner -> EndHold!
            Interlocked.Exchange(ref armBarrier, 1);
            var sw = Stopwatch.StartNew();
            _ = client.PollNow();
            sw.Stop();
            FlushUi();

            var settleSw = Stopwatch.StartNew();
            while (settleSw.ElapsedMilliseconds < 300 &&
                   (client.IsConnected || win.DisplayedSafetyBanner != SafetyBannerGuard.UnknownDisconnectedBanner || ms.CartesianControl.IsHoldingJog))
            {
                FlushUi();
                Thread.Sleep(5);
            }
            FlushUi();

            Assert.Equal(1, Volatile.Read(ref barrierTriggered));
            Assert.True(sw.ElapsedMilliseconds < 500, $"Deterministic AB-BA barrier stalled {sw.ElapsedMilliseconds} ms");
            Assert.Equal(1, Volatile.Read(ref cartOkCount));
            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, win.DisplayedSafetyBanner);
            Assert.False(ms.CartesianControl.IsHoldingJog);
            Assert.False(client.IsJogOrBstepActive);
            Assert.Equal("", ms.CartesianControl.DisplayedShieldError);
            Assert.Equal(0, Volatile.Read(ref lockOrderViolations));
            Assert.True(Volatile.Read(ref disconnectBannerSeen) >= 1);
        }
        finally
        {
            wireRelease.Set();
            win.Close();
        }
    }

    [AvaloniaFact]
    public void Regression_Review_StartContLoopSoloWireDisconnect_MustNotResurfaceRejectedErrorOnOfflineUi()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        int cartAttempts = 0, cartOkCount = 0;
        spy.BeforeSend = (type, _) => type == "JOG_CARTESIAN" && Interlocked.Increment(ref cartAttempts) == 2
            ? throw new IOException("solo_step2_jog_cartesian_disconnect") : null;
        spy.RewriteReply = (type, _, reply) =>
        {
            if (type == "JOG_CARTESIAN" && reply.IsOk) Interlocked.Increment(ref cartOkCount);
            if (type == "GET_STATUS" && reply.IsOk && Volatile.Read(ref cartOkCount) > 0)
            {
                var pl = (JsonObject)reply.Payload.DeepClone();
                pl["runner_state"] = "IDLE";
                return reply with { Payload = pl };
            }
            return reply;
        };
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            FlushUi();
            var ms = win.MoveSidebar;
            ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(ms.CartesianControl.BeginDirectionHold("X+"));
            _ = client.PollNow();
            FlushUi();
            var sw = Stopwatch.StartNew();
            while (sw.ElapsedMilliseconds < 500 && (client.IsConnected || ms.CartesianControl.IsHoldingJog))
            {
                FlushUi();
                Thread.Sleep(10);
            }
            FlushUi();
            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, win.DisplayedSafetyBanner);
            Assert.False(ms.CartesianControl.IsHoldingJog);
            Assert.Equal("", ms.CartesianControl.DisplayedShieldError);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void Regression_Review_StaleTelemetryAndJointDisconnect_MustNotResurfaceStaleJogError()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var spy = new WireSpyTransport(inner);
        spy.BeforeSend = (type, _) => type == "JOG_CARTESIAN"
            ? new("ipc/1.1", "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                new JsonObject { ["ok"] = false, ["error_code"] = "RT_V_SINGULARITY", ["detail"] = "stale_err_probe" })
            : null;
        using var client = new CobotDaemonClient(spy, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        var ms = new MoveSidebarView(client);
        var sn = client.LastSnapshot;
        ms.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn);
        ms.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.False(ms.CartesianControl.BeginDirectionHold("X+"));
        Assert.Contains("RT_V_SINGULARITY", ms.CartesianControl.DisplayedShieldError);
        // Transition to StaleTelemetry (!fr while client.LastJogError is still populated)
        var staleEval = new SafetyBannerEvaluation(SafetyBannerState.StaleTelemetry, SafetyBannerGuard.StaleTelemetryBanner, true, true, "STALE_TEST");
        ms.ApplyLiveState(staleEval, CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn);
        Assert.Equal("", ms.CartesianControl.DisplayedShieldError);

        // Wire disconnect during MixedNdofJointsControl.BeginJointHold must NOT leave "JOG_JOINT rejected." on offline UI
        var winJ = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            Assert.True(winJ.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            FlushUi();
            winJ.MoveSidebar.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            spy.BeforeSend = (type, _) => type == "JOG_JOINT" ? throw new IOException("joint_disconnect") : null;
            Assert.False(winJ.MoveSidebar.JointsControl.BeginJointHold(0, 1));
            FlushUi();
            Assert.False(client.IsConnected);
            Assert.Equal("", winJ.MoveSidebar.JointsControl.DisplayedError);
        }
        finally { winJ.Close(); }
    }

    [AvaloniaFact]
    public void Regression_Review_StaleEpochFlushPendingWireDisconnect_MustNotResetNewSessionDeadman()
    {
        using var inner2 = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client2 = new CobotDaemonClient(inner2, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client2.Connect("inmem://rep", "inmem://pub"));
        client2.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client2.TouchDeadmanHeld);
        var pendingField = typeof(CobotDaemonClient).GetField("_pendingWireDisconnectBanner", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
        var pendingType = typeof(CobotDaemonClient).GetNestedType("PendingBanner", System.Reflection.BindingFlags.NonPublic)!;
        var staleBanner = Activator.CreateInstance(pendingType,
            new SafetyBannerEvaluation(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, true, "OLD_EPOCH"),
            client2.SessionEpoch - 1, 999999L)!;
        pendingField.SetValue(client2, staleBanner);
        typeof(CobotDaemonClient).GetMethod("FlushPendingWireDisconnectBanner", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.Invoke(client2, [false]);
        Assert.True(client2.TouchDeadmanHeld); // Stale-epoch flush must NOT reset new session's Deadman!
        Assert.True(client2.IsConnected);
    }

    [AvaloniaFact]
    public void Regression_Review_StandaloneMoveSidebar_StartContLoopClearsHoldOnDisconnect()
    {
        using var inner3 = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client3 = new CobotDaemonClient(inner3, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client3.Connect("inmem://rep", "inmem://pub"));
        var ms3 = new MoveSidebarView(client3);
        var sn3 = client3.LastSnapshot;
        ms3.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sn3);
        ms3.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(ms3.CartesianControl.BeginDirectionHold("X+"));
        Assert.True(ms3.CartesianControl.IsHoldingJog);
        client3.Disconnect();
        var sw3 = Stopwatch.StartNew();
        while (sw3.ElapsedMilliseconds < 350 && ms3.CartesianControl.IsHoldingJog) Thread.Sleep(10);
        Assert.False(ms3.CartesianControl.IsHoldingJog);
    }

    [AvaloniaFact]
    public void Regression_Review_MoveSidebarTeachRow1WrapPanel_SingleRowAt1280_WrapsCleanlyAt1024()
    {
        using var inner4 = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client4 = new CobotDaemonClient(inner4, staleTimeoutMs: 500, requestTimeoutMs: 1000);
        Assert.True(client4.Connect("inmem://rep", "inmem://pub"));
        var win4 = new OmniCoreMainWindow(daemonClient: client4);
        try
        {
            win4.Width = 1280; win4.Height = 800;
            win4.Show();
            Assert.True(win4.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            win4.UpdateLayout();
            FlushUi();
            var tcCol = Assert.IsType<StackPanel>(Assert.IsType<Border>(Assert.IsType<StackPanel>(Assert.IsType<DockPanel>(win4.MoveSidebar.Content!).Children[0]).Children[1]).Child!);
            var wp = Assert.IsType<WrapPanel>(tcCol.Children[0]);
            Assert.Equal(6, wp.Children.Count);
            Assert.True(wp.Bounds.Width > 380, $"Expected 1280px WrapPanel width > 380, got {wp.Bounds.Width}");
            double firstY = wp.Children[0].Bounds.Y;
            string dump1280 = string.Join(", ", wp.Children.Select(c => $"{c.Name ?? c.GetType().Name}=({c.Bounds.X:F1},{c.Bounds.Y:F1},{c.Bounds.Width:F1}x{c.Bounds.Height:F1})"));
            foreach (var ch in wp.Children)
            {
                Assert.True(ch.Bounds.Right <= wp.Bounds.Width + 0.5, $"1280px child {ch.Name} clipped right: {ch.Bounds.Right} > {wp.Bounds.Width} [{dump1280}]");
                Assert.True(Math.Abs(ch.Bounds.Y - firstY) <= 18.0, $"1280px child {ch.Name} wrapped onto row 2: Y={ch.Bounds.Y} vs {firstY} (wpW={wp.Bounds.Width:F1}) [{dump1280}]");
            }
            // Also verify 1-row fit at 1280x800 when toggled to longer "Cart Base" format label
            win4.MoveSidebar.SetCaptureFormat(TeachCaptureFormat.CartesianBase);
            win4.UpdateLayout();
            FlushUi();
            foreach (var ch in wp.Children)
            {
                Assert.True(ch.Bounds.Right <= wp.Bounds.Width + 0.5, $"1280px CartBase child {ch.Name} clipped right: {ch.Bounds.Right} > {wp.Bounds.Width}");
                Assert.True(Math.Abs(ch.Bounds.Y - firstY) <= 18.0, $"1280px CartBase child {ch.Name} wrapped onto row 2: Y={ch.Bounds.Y} vs {firstY}");
            }

            // Narrow 1024x680 (MinWindowWidth): must wrap cleanly with zero right-edge clipping
            win4.Width = 1024; win4.Height = 680;
            win4.UpdateLayout();
            FlushUi();
            Assert.True(wp.Bounds.Width > 300, $"Expected 1024px WrapPanel width > 300, got {wp.Bounds.Width}");
            bool wrapped = false;
            double narrowFirstY = wp.Children[0].Bounds.Y;
            foreach (var ch in wp.Children)
            {
                Assert.True(ch.Bounds.Right <= wp.Bounds.Width + 0.5, $"1024px child {ch.Name} clipped right: {ch.Bounds.Right} > {wp.Bounds.Width}");
                if (ch.Bounds.Y > narrowFirstY + 25.0) wrapped = true;
            }
            Assert.True(wrapped, $"Expected 1024px narrow drawer ({wp.Bounds.Width:F1}px) to wrap Row 1 onto 2 rows instead of clipping");
        }
        finally { win4.Close(); }
    }
}
