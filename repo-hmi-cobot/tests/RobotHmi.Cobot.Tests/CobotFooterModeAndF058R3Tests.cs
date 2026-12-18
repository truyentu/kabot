using System.Diagnostics;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// R3 4-group Golden verification suite for CI-U2 (M1-05..M1-09):
/// Unit (Footer Execution/Power/CiA-402 rising edge/Override/Mode-Role Auth/AUT_EXT integrity/Reconnect/OnClosed),
/// Property (256-state Play permission &amp; F059 override &amp; CiA-402), Fuzz (>= 10,500 degenerate inputs),
/// and Timing (G-NEG-01 &lt;= 250 ms SuddenDisconnect + SafeDisconnect, G-NEG-02 &lt; 50 ms Deadman/Focus,
/// G-NEG-03 &lt;= 50 ms stale STOP_JOB/STOP_HOMING, G-NEG-11 T2/EXT lock).
/// </summary>
public sealed class CobotFooterModeAndF058R3Tests
{
    private sealed class WireSpyTransport(InMemoryMockTransport inner) : IHmiIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload, int TimeoutMs)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto, IpcEnvelopeDto>? RewriteReply { get; set; }
        public IReadOnlyList<(string Type, JsonObject? Payload, int TimeoutMs)> SnapshotRequests() { lock (_gate) return [.. _sent]; }
        public int SentCount { get { lock (_gate) return _sent.Count; } }
        public bool IsConnected => inner.IsConnected;
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var copy = payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject;
            lock (_gate) _sent.Add((type, copy, timeoutMs));
            var reply = inner.SendRequest(type, correlationId, payload, timeoutMs);
            return RewriteReply is not null ? RewriteReply(type, payload, reply) : reply;
        }
        public void Dispose() => inner.Dispose();
    }

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));

    [AvaloniaFact]
    public void M1_05_RobotStatePopover_Homing_Cia402RisingEdgeRecovery_AndFailClosedAck()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool ciaArmed = false, ciaOpEnabled = false, ciaFaultLatched = false;
        string ciaState = "SWITCH_ON_DISABLED";
        ushort ciaCw = 0x0000;
        bool injEstop = false, injHwPin = false, injSoftLatch = false;
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, payload, reply) =>
            {
                if (type == "STOP_HOMING")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "HOMING_STATE", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = true, ["is_homed"] = true, ["homing_active"] = false, ["runner_state"] = "IDLE" });
                if (type == "STEP_CIA402_DRIVE_STATE")
                {
                    ushort cw = (ushort)(payload?["controlword_0x6040"]?.GetValue<ulong>() ?? 0UL);
                    bool prevBit7 = (ciaCw & 0x0080) != 0;
                    bool nextBit7 = (cw & 0x0080) != 0;
                    ciaCw = cw;
                    if (ciaState == "FAULT_REACTION_ACTIVE") ciaState = "FAULT";
                    else if (ciaState == "FAULT" && nextBit7 && !prevBit7) { ciaState = "SWITCH_ON_DISABLED"; ciaFaultLatched = false; }
                    else if (!ciaFaultLatched)
                        ciaState = cw switch { 0x0006 => "READY_TO_SWITCH_ON", 0x0007 => "SWITCHED_ON", 0x000F => "OPERATION_ENABLED", _ => "SWITCH_ON_DISABLED" };
                    ciaOpEnabled = ciaState == "OPERATION_ENABLED";
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "CIA402_DRIVE_STEPPED", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = true, ["cia402_state"] = ciaState, ["cia402_controlword"] = ciaCw });
                }
                if (type == "ACKNOWLEDGE_SAFETY_FAULT")
                {
                    if (!injEstop && !injHwPin) injSoftLatch = false;
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "SAFETY_FAULT_ACKED", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = !injEstop && !injHwPin });
                }
                if (type == "GET_IO_STATE" && reply.Payload is JsonObject io)
                {
                    var clone = (JsonObject)JsonNode.Parse(io.ToJsonString())!;
                    clone["estop_active"] = injEstop;
                    clone["drive_fault_pin_active"] = injHwPin;
                    clone["drive_fault_latched"] = injSoftLatch || injHwPin;
                    clone["drive_fault_active"] = injSoftLatch || injHwPin;
                    return reply with { Payload = clone };
                }
                if (type == "GET_WAVE8_CELL_OPS_STATE" && reply.Payload is JsonObject w8)
                {
                    var clone = (JsonObject)JsonNode.Parse(w8.ToJsonString())!;
                    clone["cia402_armed"] = ciaArmed; clone["cia402_state"] = ciaState;
                    clone["cia402_operation_enabled"] = ciaOpEnabled; clone["cia402_fault_latched"] = ciaFaultLatched;
                    clone["cia402_controlword"] = ciaCw; clone["cia402_statusword"] = ciaOpEnabled ? 0x0037 : 0x0050;
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            window.Show();
            var pop = window.FooterBar.Popover;

            Assert.Contains("DISCONNECTED", pop.DisplayedRunnerSummary);
            Assert.Equal("CiA-402: UNKNOWN", pop.DisplayedCia402Summary);
            Assert.False(pop.StartHomingButton.IsEnabled);
            Assert.False(pop.Cia402StepButton.IsVisible);
            Assert.False(pop.AckFaultButton.IsEnabled);

            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(pop.StartHomingButton.IsEnabled);
            Assert.True(pop.StopHomingButton.IsEnabled);
            Assert.False(pop.Cia402StepButton.IsVisible);
            Assert.Contains("UNARMED", pop.DisplayedCia402Summary);

            Click(pop.StartHomingButton);
            Assert.Contains(transport.SnapshotRequests(), r => r.Type == "START_HOMING");
            Click(pop.StopHomingButton);
            Assert.Contains(transport.SnapshotRequests(), r => r.Type == "STOP_HOMING" && r.TimeoutMs <= 50);

            // Fail-closed ACK Fault tests: E-Stop -> disabled, HW Fault Pin -> disabled, Soft-Latched -> enabled & clickable
            injEstop = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(pop.AckFaultButton.IsVisible); Assert.False(pop.AckFaultButton.IsEnabled);
            injEstop = false; injHwPin = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(pop.AckFaultButton.IsVisible); Assert.False(pop.AckFaultButton.IsEnabled);
            injHwPin = false; injSoftLatch = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(pop.AckFaultButton.IsVisible); Assert.True(pop.AckFaultButton.IsEnabled);
            Click(pop.AckFaultButton); Dispatcher.UIThread.RunJobs();
            Assert.Contains(transport.SnapshotRequests(), r => r.Type == "ACKNOWLEDGE_SAFETY_FAULT" && r.Payload?["operator_confirmed"]?.GetValue<bool>() == true);
            Assert.False(pop.AckFaultButton.IsVisible);

            // CiA-402 fault reaction + bit-7 rising edge recovery (0x0000 -> 0x0080) -> 0x0006 -> 0x0007 -> 0x000F
            ciaArmed = true; ciaOpEnabled = false; ciaFaultLatched = true; ciaState = "FAULT_REACTION_ACTIVE"; ciaCw = 0x0080;
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(pop.Cia402StepButton.IsVisible); Assert.False(window.FooterBar.PlayButton.IsEnabled);
            Assert.Equal("CIA402_NOT_OP_ENABLED", window.FooterBar.DisplayedNotice);
            Assert.Equal((ushort)0x0000, pop.NextCia402Controlword);

            Click(pop.Cia402StepButton); Dispatcher.UIThread.RunJobs(); // FAULT_REACTION_ACTIVE -> FAULT (cw=0x0000)
            Assert.Equal((ushort)0x0080, pop.NextCia402Controlword);
            Click(pop.Cia402StepButton); Dispatcher.UIThread.RunJobs(); // Rising edge 0 -> 1 clears FAULT -> SWITCH_ON_DISABLED
            Assert.Equal((ushort)0x0006, pop.NextCia402Controlword);
            Click(pop.Cia402StepButton); Dispatcher.UIThread.RunJobs(); // 0x0006 -> READY_TO_SWITCH_ON
            Assert.Equal((ushort)0x0007, pop.NextCia402Controlword);
            Click(pop.Cia402StepButton); Dispatcher.UIThread.RunJobs(); // 0x0007 -> SWITCHED_ON
            Assert.Equal((ushort)0x000F, pop.NextCia402Controlword);
            Click(pop.Cia402StepButton); Dispatcher.UIThread.RunJobs(); // 0x000F -> OPERATION_ENABLED
            Assert.False(pop.Cia402StepButton.IsEnabled);
            Assert.True(window.FooterBar.PlayButton.IsEnabled);
        }
        finally { window.Close(); }
    }

    [AvaloniaTheory]
    [InlineData(1280, 800)]
    [InlineData(1920, 1080)]
    public void M1_06_07_FooterLayoutTouchTargets_ExecutionControls_BcoSeamNotice_AndOverrideNoF059(double width, double height)
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool forceBcoOffPath = false, forcePausedInSeam = false, forceWeldAck = false, forceSeamReady = false;
        bool forceArcZero = false, forceIoUnconfigured = false, rejectNextOverride = false;
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (rejectNextOverride && type == "SET_SPEED_OVERRIDE")
                {
                    rejectNextOverride = false;
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = false, ["error_code"] = "NOT_READY", ["detail"] = "zero_speed_override_on_resume" });
                }
                if (forceIoUnconfigured && type == "GET_IO_STATE" && reply.Payload is JsonObject io)
                {
                    var c = (JsonObject)JsonNode.Parse(io.ToJsonString())!; c["configured"] = false;
                    return reply with { Payload = c };
                }
                if (type == "GET_STATUS" && reply.Payload is JsonObject st)
                {
                    var clone = (JsonObject)JsonNode.Parse(st.ToJsonString())!;
                    if (forceBcoOffPath) { clone["bco_complete"] = false; clone["orchestrator_state"] = "PAUSED"; }
                    if (forcePausedInSeam)
                    {
                        clone["bco_complete"] = true;
                        clone["orchestrator_state"] = "PAUSED"; clone["job_state"] = "PAUSED";
                        clone["paused_in_seam"] = true; clone["weld_interrupt_acked"] = forceWeldAck;
                        clone["seam_overlap_restart_ready"] = forceSeamReady;
                    }
                    if (forceArcZero) { clone["speed_override"] = 0.0; clone["arc_enable_cmd"] = true; }
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon) { Width = width, Height = height };
        try
        {
            window.Show(); window.UpdateLayout();
            var fb = window.FooterBar;

            Assert.Equal("— %", fb.DisplayedSpeedText);
            Assert.Equal("Disconnected", fb.DisplayedRobotState);
            Assert.False(fb.PlayButton.IsEnabled);
            Assert.True(fb.StopButton.IsEnabled);
            Assert.True(window.HeaderBar.ModePillButton.Bounds.Height >= 44);
            Assert.True(fb.RobotStateButton.Bounds.Width >= 150 && fb.RobotStateButton.Bounds.Height >= 48);
            Assert.True(fb.PlayButton.Bounds.Width >= 48 && fb.PlayButton.Bounds.Height >= 48);
            Assert.True(fb.PauseButton.Bounds.Width >= 48 && fb.PauseButton.Bounds.Height >= 48);
            Assert.True(fb.StopButton.Bounds.Height >= 48);
            Assert.True(fb.SpeedMinusButton.Bounds.Width >= 44 && fb.SpeedMinusButton.Bounds.Height >= 44);
            Assert.True(fb.SpeedPlusButton.Bounds.Width >= 44 && fb.SpeedPlusButton.Bounds.Height >= 44);
            var stepPos = fb.StepButton.TranslatePoint(new Point(0, 0), fb)!.Value;
            var stopPos = fb.StopButton.TranslatePoint(new Point(0, 0), fb)!.Value;
            Assert.True(stopPos.X - (stepPos.X + fb.StepButton.Bounds.Width) >= 16.0 - 0.5);

            // BindDaemon idempotency check
            fb.BindDaemon(daemon, window.TryAckSafetyFault, window, () => false);
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            int stopBefore = transport.SnapshotRequests().Count(r => r.Type == "STOP_JOB");
            Click(fb.StopButton);
            Assert.Equal(stopBefore + 1, transport.SnapshotRequests().Count(r => r.Type == "STOP_JOB"));

            Assert.Equal("100%", fb.DisplayedSpeedText);
            Assert.Contains("T1 <= 250 mm/s", fb.DisplayedCapText);
            Assert.True(fb.PlayButton.IsEnabled);

            // Speed Override F059 check (1% -> 0.01, 0% -> +0.0) & persistent RPC error notice across 25 Hz polls
            Assert.True(window.ApplySpeedOverridePercent(1.0));
            Dispatcher.UIThread.RunJobs();
            Assert.Equal(0.01, transport.SnapshotRequests().Last(r => r.Type == "SET_SPEED_OVERRIDE").Payload!["override_pct"]!.GetValue<double>(), 6);
            Assert.True(window.ApplySpeedOverridePercent(0.0));
            Assert.Equal(0L, BitConverter.DoubleToInt64Bits(transport.SnapshotRequests().Last(r => r.Type == "SET_SPEED_OVERRIDE").Payload!["override_pct"]!.GetValue<double>()));
            Assert.False(window.ApplySpeedOverridePercent(-1.0));
            Assert.False(window.ApplySpeedOverridePercent(101.0));
            Assert.False(window.ApplySpeedOverridePercent(double.NaN));

            rejectNextOverride = true;
            Assert.False(window.ApplySpeedOverridePercent(50.0));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.Contains("zero_speed_override_on_resume", fb.DisplayedNotice); // Persists across telemetry tick
            Assert.True(window.ApplySpeedOverridePercent(50.0));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.Equal("", fb.DisplayedNotice); // Cleared after succeeding RPC

            // IoState unconfigured -> fail-closed Play disabled
            forceIoUnconfigured = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(fb.PlayButton.IsEnabled);
            forceIoUnconfigured = false; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(fb.PlayButton.IsEnabled);

            // Off-path BCO in PAUSED state -> BCO: REQ & Play blocked
            forceBcoOffPath = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.Equal("BCO: REQ", fb.DisplayedBcoText);
            Assert.False(fb.PlayButton.IsEnabled);
            forceBcoOffPath = false;

            // PausedInSeam requires BOTH WeldInterruptAcked AND SeamOverlapRestartReady (when live weld / !DryRun)
            forcePausedInSeam = true; forceWeldAck = true; forceSeamReady = false;
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(fb.PlayButton.IsEnabled);
            Assert.Contains("Seam Overlap", fb.DisplayedNotice);
            forceSeamReady = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(fb.PlayButton.IsEnabled);
            forcePausedInSeam = false;

            // 0% speed while ArcEnableCmd -> Pause Triggered warning
            forceArcZero = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(fb.PlayButton.IsEnabled);
            Assert.Contains("0% Speed", fb.DisplayedNotice);
            forceArcZero = false;

            // Step modes in T1 vs locked in AUTO (UI & client API)
            Assert.True(daemon.SetWeldDryRun(true).Ok);
            Assert.True(daemon.SetStepMode("MSTEP").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.Equal("▶ DRY", fb.PlayButton.Content);
            Assert.Equal("▶| #MSTEP", fb.StepButton.Content);
            Assert.True(fb.StepMstepMenuButton.IsEnabled);
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(fb.StepMstepMenuButton.IsEnabled);
            Assert.False(fb.StepIstepMenuButton.IsEnabled);
            var stepAutoRes = daemon.SetStepMode("MSTEP");
            Assert.False(stepAutoRes.Ok); Assert.Equal("MODE_FORBIDDEN", stepAutoRes.ErrorCode);
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void M1_08_G_NEG_11_ModeRoleDrawer_AutExtIntegrity_Disarm_ReconnectRoleReset_AndOnClosedWipe()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool autExtEnabled = false, failAutExtConfig = false, failSetModeAuto = false;
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, payload, reply) =>
            {
                if (type == "CONFIGURE_AUT_EXT_CELL")
                {
                    if (failAutExtConfig && payload?["aut_ext_enabled"]?.GetValue<bool>() == true)
                        return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                            new JsonObject { ["ok"] = false, ["error_code"] = "NOT_READY", ["detail"] = "homing_required" });
                    autExtEnabled = payload?["aut_ext_enabled"]?.GetValue<bool>() ?? false;
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "AUT_EXT_CELL_CONFIGURED", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = true, ["aut_ext_enabled"] = autExtEnabled, ["aut_ext_configured"] = true, ["aut_ext_fault_code"] = "NONE" });
                }
                if (failSetModeAuto && type == "SET_OPERATION_MODE" && payload?["mode"]?.GetValue<string>() == "AUTO")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = false, ["error_code"] = "BUSY", ["detail"] = "mode_switch_rejected" });
                if (type == "GET_WAVE7_CELL_SPLINE_STATE" && reply.Payload is JsonObject w7)
                {
                    var clone = (JsonObject)JsonNode.Parse(w7.ToJsonString())!;
                    clone["aut_ext_enabled"] = autExtEnabled; clone["aut_ext_configured"] = autExtEnabled;
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            window.Show();
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();

            // Open Mode drawer via Header Mode pill button click
            Click(window.HeaderBar.ModePillButton);
            Assert.Equal(MultitaskSidebarTab.Mode, window.ActiveSidebarTab);
            var md = window.ModeDrawer;

            // G-NEG-11: Manual T2 permanently locked; direct EXT blocked
            Assert.False(md.ManualT2Button.IsEnabled);
            int beforeReqCount = transport.SentCount;
            Assert.Equal("UNSUPPORTED_MODE", daemon.SwitchOperationMode(CellOperatingMode.ManualT2).ErrorCode);
            Assert.Equal("UNSUPPORTED_MODE", daemon.SwitchOperationMode(CellOperatingMode.AutExt).ErrorCode);
            Assert.Equal(beforeReqCount, transport.SentCount);

            // BLOCKER-1 regression: AUT_EXT config failure leaves robot in ManualT1 (0 SET_OPERATION_MODE("AUTO") sent!)
            failAutExtConfig = true;
            Click(md.AutExtButton); Assert.True(md.IsModeConfirmVisible);
            Click(md.ConfirmModeButton); Dispatcher.UIThread.RunJobs();
            Assert.DoesNotContain(transport.SnapshotRequests(), r => r.Type == "SET_OPERATION_MODE" && r.Payload?["mode"]?.GetValue<string>() == "AUTO");
            Assert.Equal(CellOperatingMode.ManualT1, daemon.LastSnapshot.OperatingMode);
            failAutExtConfig = false;

            // BLOCKER-1 regression: SET_OPERATION_MODE("AUTO") failure rolls back CONFIGURE_AUT_EXT_CELL(false)
            failSetModeAuto = true;
            var rbRes = daemon.ConfigureAutExtMode(true);
            Assert.False(rbRes.Ok); Assert.False(autExtEnabled);
            Assert.Equal(CellOperatingMode.ManualT1, daemon.LastSnapshot.OperatingMode);
            failSetModeAuto = false;

            // Enable AUT_EXT cleanly -> Header & Footer show AUT_EXT
            Click(md.AutExtButton); Click(md.ConfirmModeButton); Dispatcher.UIThread.RunJobs();
            Assert.True(autExtEnabled);
            Assert.Contains("AUT_EXT", window.HeaderBar.DisplayedModeBadge);
            Assert.Contains("AUT_EXT", window.FooterBar.DisplayedCapText);
            Assert.Equal(PolyScopeXTokens.AccentBlueTint, md.AutExtButton.Background);
            Assert.NotEqual(PolyScopeXTokens.AccentBlueTint, md.ManualT1Button.Background);

            // Switch AUT_EXT -> AUTO cleanly disarms aut_ext_enabled = false
            Click(md.AutoButton); Assert.True(md.IsModeConfirmVisible);
            Click(md.ConfirmModeButton); Dispatcher.UIThread.RunJobs();
            Assert.False(autExtEnabled);
            Assert.DoesNotContain("AUT_EXT", window.HeaderBar.DisplayedModeBadge);
            Assert.Contains("Auto", window.HeaderBar.DisplayedModeBadge);

            // Re-enable AUT_EXT -> switch to Manual T1 -> disarms AUT_EXT & Header shows ManualT1 (no mode confusion / dual-highlight)
            Click(md.AutExtButton); Click(md.ConfirmModeButton); Dispatcher.UIThread.RunJobs();
            Assert.True(autExtEnabled);
            Click(md.ManualT1Button); Dispatcher.UIThread.RunJobs();
            Assert.Equal(CellOperatingMode.ManualT1, daemon.LastSnapshot.OperatingMode);
            Assert.False(autExtEnabled);
            Assert.Contains("ManualT1", window.HeaderBar.DisplayedModeBadge);
            Assert.DoesNotContain("AUT_EXT", window.HeaderBar.DisplayedModeBadge);
            Assert.Equal(PolyScopeXTokens.AccentBlueTint, md.ManualT1Button.Background);
            Assert.NotEqual(PolyScopeXTokens.AccentBlueTint, md.AutExtButton.Background);

            // Role auth: wrong passcode rejected & wiped + mask reset; valid passcode elevates; Reconnect resets role to Operator
            Click(md.ExpertRoleButton);
            Assert.True(md.IsPasscodePanelVisible);
            md.PasscodeInputBox.Text = "wrong_pass";
            Click(md.ConfirmRoleButton); Dispatcher.UIThread.RunJobs();
            Assert.Equal("", md.PasscodeInputBox.Text ?? "");
            Assert.Equal('•', md.PasscodeInputBox.PasswordChar);
            Assert.Equal(HmiUserRole.Operator, window.ShellHost.CurrentRole);

            md.PasscodeInputBox.Text = "kuka_expert";
            Click(md.ConfirmRoleButton); Dispatcher.UIThread.RunJobs();
            Assert.Equal("", md.PasscodeInputBox.Text ?? "");
            Assert.Equal(HmiUserRole.Expert, window.ShellHost.CurrentRole);

            // Disconnect + Reconnect must NOT inherit stale Expert role from daemon
            window.RequestSafeDisconnect(); Dispatcher.UIThread.RunJobs();
            Assert.Equal(HmiUserRole.Operator, window.ShellHost.CurrentRole);
            Assert.True(window.TryReconnectDaemon("inmem://rep", "inmem://pub"));
            Dispatcher.UIThread.RunJobs();
            Assert.Equal(HmiUserRole.Operator, window.ShellHost.CurrentRole);

            // Unsubmitted passcode wiped on OnClosed
            Click(md.ExpertRoleButton);
            md.PasscodeInputBox.Text = "unsubmitted_secret";
            window.Close();
            Assert.Equal("", md.PasscodeInputBox.Text ?? "");
        }
        finally { window.Close(); }
    }

    [Fact]
    public void R3_Property_PlayPermission256TruthTable_OverrideFraction_AndCia402Transitions()
    {
        int combinations = 0;
        foreach (SafetyBannerState st in Enum.GetValues<SafetyBannerState>())
        foreach (bool servo in new[] { false, true })
        foreach (bool bco in new[] { false, true })
        foreach (double ov in new[] { 0.0, 0.25 })
        foreach (bool bead in new[] { false, true })
        foreach (bool pis in new[] { false, true })
        foreach (bool run in new[] { false, true })
        {
            combinations++;
            bool expected = st == SafetyBannerState.SafeReady && servo && bco && ov > 0.0 && !bead && !pis && !run;
            Assert.Equal(expected, PolyScopeXFooterBar.IsPlayOrResumePermitted(st, servo, bco, ov, bead, pis, run));
        }
        Assert.Equal(256, combinations);

        for (int i = 0; i <= 200; i++)
        {
            double pct = i * 0.5;
            Assert.True(PolyScopeXFooterBar.TryComputeOverrideFraction(pct, out double frac));
            Assert.InRange(frac, 0.0, 1.0);
            if (frac == 0.0) Assert.Equal(0L, BitConverter.DoubleToInt64Bits(frac));
            Assert.Equal(pct / 100.0, frac, 10);
        }
        Assert.True(PolyScopeXFooterBar.TryComputeOverrideFraction(-0.0, out double nz));
        Assert.Equal(0L, BitConverter.DoubleToInt64Bits(nz));

        Assert.Equal((ushort)0x0006, RobotStatePopoverView.ComputeNextCia402Controlword(null));
        Assert.Equal((ushort)0x0000, RobotStatePopoverView.ComputeNextCia402Controlword(MakeWave8("FAULT_REACTION_ACTIVE", true, 0x0000)));
        Assert.Equal((ushort)0x0000, RobotStatePopoverView.ComputeNextCia402Controlword(MakeWave8("FAULT", true, 0x0080)));
        Assert.Equal((ushort)0x0080, RobotStatePopoverView.ComputeNextCia402Controlword(MakeWave8("FAULT", true, 0x0000)));
        Assert.Equal((ushort)0x0006, RobotStatePopoverView.ComputeNextCia402Controlword(MakeWave8("SWITCH_ON_DISABLED", false, 0x0000)));
        Assert.Equal((ushort)0x0007, RobotStatePopoverView.ComputeNextCia402Controlword(MakeWave8("READY_TO_SWITCH_ON", false, 0x0006)));
        Assert.Equal((ushort)0x000F, RobotStatePopoverView.ComputeNextCia402Controlword(MakeWave8("SWITCHED_ON", false, 0x0007)));
    }

    [Fact]
    public void R3_Fuzz_10500Inputs_DaemonWrappersAndFooterParsers_NeverCrashOrBypassFailClosed()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var rng = new Random(202612042);
        string[] modeStrs = ["", " ", "GO", "#GO", "##GO", "MSTEP", "#MSTEP", "##MSTEP", "ISTEP", "BSTEP", "AUTO", "NaN", "\0\r\n", new string('X', 80)];
        double[] edgeDoubles = [double.NaN, double.PositiveInfinity, double.NegativeInfinity, -0.0, -1e-9, -100.0, 0.0, 0.5, 1.0, 1.0001, 100.0, 100.01, 1e300];

        for (int i = 0; i < 10_500; i++)
        {
            double d = (i % 4 == 0) ? edgeDoubles[rng.Next(edgeDoubles.Length)] : (rng.NextDouble() * 300.0 - 100.0);
            bool ovOk = PolyScopeXFooterBar.TryComputeOverrideFraction(d, out double frac);
            if (ovOk) { Assert.True(double.IsFinite(frac) && frac is >= 0.0 and <= 1.0); if (frac == 0.0) Assert.Equal(0L, BitConverter.DoubleToInt64Bits(frac)); }
            else Assert.True(double.IsNaN(frac));

            var sr = daemon.SetSpeedOverride(d);
            if (!double.IsFinite(d) || d is < 0.0 or > 1.0) { Assert.False(sr.Ok); Assert.Equal("INVALID_PAYLOAD", sr.ErrorCode); }

            var hr = daemon.StartHoming(d);
            if (!double.IsFinite(d) || d is <= 0.0 or > 1.0) { Assert.False(hr.Ok); Assert.Equal("INVALID_PAYLOAD", hr.ErrorCode); }

            string sm = modeStrs[rng.Next(modeStrs.Length)];
            var smr = daemon.SetStepMode(sm);
            string trimmed = sm.Trim();
            string norm = (trimmed.StartsWith('#') ? trimmed[1..] : trimmed).ToUpperInvariant();
            if (norm is not ("GO" or "MSTEP" or "ISTEP")) { Assert.False(smr.Ok); Assert.Equal("INVALID_PAYLOAD", smr.ErrorCode); }

            var badMode = (CellOperatingMode)rng.Next(-5, 15);
            var mr = daemon.SwitchOperationMode(badMode);
            if (!Enum.IsDefined(badMode)) Assert.Equal("INVALID_PAYLOAD", mr.ErrorCode);
            else if (badMode is CellOperatingMode.ManualT2 or CellOperatingMode.AutExt) Assert.Equal("UNSUPPORTED_MODE", mr.ErrorCode);

            var badRole = (HmiUserRole)rng.Next(-3, 8);
            var rr = daemon.SwitchUserRole(badRole, i % 3 == 0 ? null : "");
            if (!Enum.IsDefined(badRole) || badRole != HmiUserRole.Operator) { Assert.False(rr.Ok); Assert.Equal("INVALID_PAYLOAD", rr.ErrorCode); }

            ushort cw = RobotStatePopoverView.ComputeNextCia402Controlword(MakeWave8(sm, (i & 1) == 1, (i & 2) != 0 ? (ushort)0x0080 : (ushort)0x0000));
            Assert.Contains(cw, new ushort[] { 0x0000, 0x0006, 0x0007, 0x000F, 0x0080 });
        }
    }

    [AvaloniaFact]
    public void R3_Timing_G_NEG_01_02_03_SuddenDisconnect_StaleHomingStop50ms_AndFocusLossJogStop()
    {
        long virtualNowMs = 1_000;
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool simulateHoming = false, simulateSlowPoll = false;
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (simulateSlowPoll && type == "GET_STATUS") Interlocked.Add(ref virtualNowMs, 200);
                if (type == "STOP_HOMING")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "HOMING_STATE", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = true, ["is_homed"] = false, ["homing_active"] = false, ["runner_state"] = "IDLE" });
                if (simulateHoming && type == "GET_STATUS" && reply.Payload is JsonObject st)
                {
                    var clone = (JsonObject)JsonNode.Parse(st.ToJsonString())!;
                    clone["runner_state"] = "HOMING";
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 120, nowMs: () => Interlocked.Read(ref virtualNowMs));
        var window = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            window.Show();
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Click(window.HeaderBar.ModePillButton);
            Click(window.ModeDrawer.ExpertRoleButton);
            window.ModeDrawer.PasscodeInputBox.Text = "kuka_expert";
            Click(window.ModeDrawer.ConfirmRoleButton);
            Dispatcher.UIThread.RunJobs();
            Assert.Equal(HmiUserRole.Expert, window.ShellHost.CurrentRole);

            // G-NEG-02 (< 50 ms): Active jog + focus loss cuts deadman & dispatches JOG_STOP
            daemon.SetWindowFocus(true);
            daemon.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(daemon.TryBeginCartesianJog(1.0, 0.0, 0.0, 0.10));
            long stopsBefore = daemon.JogStopDispatchedCount;
            var swFocus = Stopwatch.StartNew();
            daemon.SetWindowFocus(false);
            swFocus.Stop();
            Assert.False(daemon.TouchDeadmanHeld);
            Assert.True(daemon.JogStopDispatchedCount > stopsBefore);
            Assert.True(swFocus.Elapsed.TotalMilliseconds < 50.0, $"G-NEG-02 focus-loss JOG_STOP took {swFocus.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // G-NEG-03 (<= 50 ms) + M1-05 stale homing auto-stop: enter HOMING, then go stale -> auto STOP_HOMING <= 50 ms + manual STOP_JOB/STOP_HOMING <= 50 ms
            simulateHoming = true;
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            int reqIdxBeforeStale = transport.SentCount;
            simulateSlowPoll = true;
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.Equal("Stale (>250 ms)", window.FooterBar.DisplayedRobotState);
            Assert.False(window.FooterBar.PlayButton.IsEnabled);
            Assert.True(window.FooterBar.StopButton.IsEnabled);
            Assert.True(window.FooterBar.Popover.StopHomingButton.IsEnabled);
            Assert.Contains(transport.SnapshotRequests().Skip(reqIdxBeforeStale), r => r.Type == "STOP_HOMING" && r.TimeoutMs <= 50);

            int beforeStaleStops = transport.SentCount;
            var swStaleStop = Stopwatch.StartNew();
            Assert.True(daemon.SendCommand("STOP_JOB").Ok);
            Assert.True(daemon.StopHoming().Ok);
            swStaleStop.Stop();
            Assert.True(transport.SentCount >= beforeStaleStops + 2);
            Assert.True(swStaleStop.Elapsed.TotalMilliseconds <= 50.0);

            // G-NEG-01a (<= 250 ms): SafeDisconnect while HOMING sends STOP_HOMING (timeout <= 50 ms), clears 3D & downgrades role -> Operator
            simulateSlowPoll = false;
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            Assert.True(daemon.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            window.ShellHost.SetUserRole(HmiUserRole.Expert);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            int reqIdxBeforeDisc = transport.SentCount;
            var swDisc = Stopwatch.StartNew();
            window.RequestSafeDisconnect();
            Dispatcher.UIThread.RunJobs();
            swDisc.Stop();
            Assert.True(swDisc.Elapsed.TotalMilliseconds <= 250.0);
            Assert.Contains(transport.SnapshotRequests().Skip(reqIdxBeforeDisc), r => r.Type == "STOP_HOMING" && r.TimeoutMs <= 50);
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, window.DisplayedSafetyBanner);
            Assert.Equal("— %", window.FooterBar.DisplayedSpeedText);
            Assert.Equal(0, window.Viewport.RenderedNodeCount);
            Assert.Equal(HmiUserRole.Operator, window.ShellHost.CurrentRole);

            // G-NEG-01b (<= 250 ms): SuddenDisconnect fault while Expert with active passcode input -> auto lockout, role downgrade, passcode wipe
            simulateHoming = false;
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Click(window.ModeDrawer.ExpertRoleButton);
            window.ModeDrawer.PasscodeInputBox.Text = "kuka_expert";
            Click(window.ModeDrawer.ConfirmRoleButton);
            Dispatcher.UIThread.RunJobs();
            Assert.Equal(HmiUserRole.Expert, window.ShellHost.CurrentRole);
            Click(window.ModeDrawer.SafetyAdminRoleButton);
            window.ModeDrawer.PasscodeInputBox.Text = "partial_pin";

            var swSudden = Stopwatch.StartNew();
            inner.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            _ = daemon.PollNow();
            Dispatcher.UIThread.RunJobs();
            swSudden.Stop();
            Assert.True(swSudden.Elapsed.TotalMilliseconds <= 250.0, $"G-NEG-01 SuddenDisconnect took {swSudden.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, window.DisplayedSafetyBanner);
            Assert.Equal(HmiUserRole.Operator, window.ShellHost.CurrentRole);
            Assert.Equal("", window.ModeDrawer.PasscodeInputBox.Text ?? "");
            Assert.Equal(0, window.Viewport.RenderedNodeCount);
        }
        finally { window.Close(); }
    }

    private static Wave8CellOpsStateDto MakeWave8(string ciaState, bool faultLatched, ushort cw = 0x0000) => new(
        true, false, false, false, 0, 0, 0, 0, 0, 1, "", "", "IDLE", 0, false, "NONE", false, 0, 0, 1,
        true, ciaState, 0x0050, cw, ciaState == "OPERATION_ENABLED", faultLatched,
        "windows", false, false, true, 0, 1, 0, 0, false, "none", false, "", "", "", "NONE", false, "NONE", 0, 0, 0,
        "", "", "IDLE", false, false, 0, 0);
}
