using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Input.TextInput;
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
/// Golden benchmark + Round-1 review regression suite for CI-U1 (M1-01..M1-04, M2-06, UP-11):
/// G-POS-01 (4-zone responsive layout &amp; non-overlap at 1280x800 &amp; 1920x1080 + live daemon->Dispatcher->UI F058/RT/checksum/sticky HW badge),
/// BLOCKER-1 re-entrancy safety, MAJOR-1 fault ACK &amp; fail-closed E-stop/HW-pin, MAJOR-2 safe disconnect/reconnect/overview,
/// MAJOR-4 ADR-010 RBAC/Auto locks + lock icons + tooltips + Program restore + badges, and G-NEG-06 keypad guard + 10,500 fuzz inputs.
/// </summary>
public sealed class CobotPolyScopeShellAndKeypadTests
{
    private sealed class InterceptingMockTransport(InMemoryMockTransport inner) : IHmiIpcTransport
    {
        public Func<string, JsonObject?, IpcEnvelopeDto, IpcEnvelopeDto>? RewriteReply { get; set; }
        public List<(string Type, JsonObject? Payload)> SentRequests { get; } = [];
        public bool IsConnected => inner.IsConnected;
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            SentRequests.Add((type, payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject));
            var reply = inner.SendRequest(type, correlationId, payload, timeoutMs);
            return RewriteReply is not null ? RewriteReply(type, payload, reply) : reply;
        }
        public void Dispose() => inner.Dispose();
    }

    [AvaloniaTheory]
    [InlineData(1280, 800)]
    [InlineData(1920, 1080)]
    public void G_POS_01_FourZoneShell_RendersNonOverlappingAtTargetResolutions_AndUpdatesLiveViaDaemonEvents(double width, double height)
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon) { Width = width, Height = height };
        try
        {
            window.Show();
            window.UpdateLayout();

            // Offline fail-closed defaults
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, window.DisplayedSafetyBanner);
            Assert.Equal(CobotShellHost.BadgeDisconnected, window.DisplayedBackendBadge);
            Assert.Equal("UNKNOWN · — DOF", window.HeaderBar.DisplayedDofBadge);
            Assert.Equal("RT: UNKNOWN", window.HeaderBar.DisplayedRtBadge);
            Assert.Equal("Program: — (Offline)", window.HeaderBar.DisplayedProgramName);
            Assert.Equal("---- / ----", window.HeaderBar.DisplayedChecksum);
            Assert.Equal("VI", window.ActiveLanguage);
            Assert.False(window.HeaderBar.AckFaultButton.IsEnabled);

            // Hit-target & 4-zone non-overlap geometry checks
            Assert.True(window.HeaderBar.Bounds.Height >= PolyScopeXTokens.F058StripHeight + PolyScopeXTokens.HeaderHeight - 1);
            Assert.True(window.HeaderBar.HamburgerButton.Bounds.Width >= PolyScopeXTokens.StandardHitTargetPx);
            Assert.True(window.HeaderBar.HamburgerButton.Bounds.Height >= PolyScopeXTokens.StandardHitTargetPx);
            Assert.True(window.HeaderBar.ProgramNameButton.Bounds.Height >= PolyScopeXTokens.StandardHitTargetPx);
            Assert.True(window.HeaderBar.ChecksumButton.Bounds.Height >= PolyScopeXTokens.StandardHitTargetPx);

            var headerPos = window.HeaderBar.TranslatePoint(new Point(0, 0), window)!.Value;
            var leftPos = window.NavRails.LeftRail.TranslatePoint(new Point(0, 0), window)!.Value;
            var rightPos = window.NavRails.RightRail.TranslatePoint(new Point(0, 0), window)!.Value;
            Assert.True(headerPos.Y + window.HeaderBar.Bounds.Height <= leftPos.Y + 1, "Header must not overlap LeftRail");
            Assert.True(leftPos.X + window.NavRails.LeftRail.Bounds.Width < rightPos.X, "LeftRail must not overlap RightRail");
            Assert.True(rightPos.X + window.NavRails.RightRail.Bounds.Width <= width + 1, "RightRail must fit inside viewport");

            foreach (var (_, btn) in window.NavRails.MainTabButtons)
                Assert.True(btn.Bounds.Width >= CobotShellHost.MinTouchTargetPx && btn.Bounds.Height >= CobotShellHost.MinTouchTargetPx);
            foreach (var (_, btn) in window.NavRails.SidebarRailButtons)
                Assert.True(btn.Bounds.Width >= CobotShellHost.MinTouchTargetPx && btn.Bounds.Height >= CobotShellHost.MinTouchTargetPx);

            // Connect & poll live snapshot -> verify automatic daemon -> Dispatcher -> window event propagation
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            var snap = daemon.PollNow();
            Dispatcher.UIThread.RunJobs();
            window.UpdateLayout();

            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, snap.Freshness);
            Assert.Contains("SAFE READY", window.DisplayedSafetyBanner);
            Assert.Equal(CobotShellHost.BadgeSim, window.DisplayedBackendBadge);
            Assert.Equal("6 DOF · ADR-009", window.HeaderBar.DisplayedDofBadge);
            Assert.Equal(Wave8SupervisionFormatter.FormatRtBadge(true, snap.Wave8), window.HeaderBar.DisplayedRtBadge);
            Assert.StartsWith("Program (skill-flow/1.0):", window.HeaderBar.DisplayedProgramName);
            Assert.DoesNotContain("bracket_weld_01", window.HeaderBar.DisplayedProgramName);
            Assert.Equal(PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in snap), window.HeaderBar.DisplayedChecksum);

            // Safe disconnect drains state and restores fail-closed UNKNOWN / ----
            window.RequestSafeDisconnect();
            Dispatcher.UIThread.RunJobs();
            window.UpdateLayout();
            Assert.False(daemon.IsConnected);
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, window.DisplayedSafetyBanner);
            Assert.Equal(CobotShellHost.BadgeDisconnected, window.DisplayedBackendBadge);
            Assert.Equal("RT: UNKNOWN", window.HeaderBar.DisplayedRtBadge);
            Assert.Equal("Program: — (Offline)", window.HeaderBar.DisplayedProgramName);
            Assert.Equal("---- / ----", window.HeaderBar.DisplayedChecksum);
            Assert.Equal("UNKNOWN · — DOF", window.HeaderBar.DisplayedDofBadge);
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void Blocker1_AutoTransitionWhileMoveSidebarJogging_CutsDeadmanWithoutStackOverflow()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
        _ = daemon.PollNow();

        var window = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            window.Show();
            Dispatcher.UIThread.RunJobs();

            // Open Move sidebar, hold touch deadman, and start active Cartesian jog
            Assert.True(window.ToggleMultitaskTab(MultitaskSidebarTab.Move));
            Assert.True(window.IsMultitaskOpen);
            daemon.SetWindowFocus(true);
            daemon.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(daemon.TouchDeadmanHeld);
            Assert.True(daemon.TryBeginCartesianJog(1.0, 0.0, 0.0, 0.10));

            long stopsBefore = daemon.JogStopDispatchedCount;
            // Transition controller to AUTO while Move sidebar + Jog are active -> triggers UpdateAccessGates -> MoveSidebarDeactivating -> Banner -> ApplySafetyBannerCore
            var modeRes = daemon.SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" });
            Assert.True(modeRes.Ok);
            _ = daemon.PollNow();
            Dispatcher.UIThread.RunJobs();

            Assert.Equal(MultitaskSidebarTab.None, window.ActiveSidebarTab);
            Assert.False(window.IsMultitaskOpen);
            Assert.False(daemon.TouchDeadmanHeld);
            Assert.True(daemon.JogStopDispatchedCount > stopsBefore);
            Assert.Equal(PolyScopeMainTab.Operator, window.ActiveMainTab);
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void Major1_SafetyFaultAck_SendsOperatorConfirmed_AndEnforcesFailClosedDuringEstopOrHardwarePinOrNullIo()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool simulateSoftwareLatchedOnly = false;
        bool simulateNullIoError = false;
        using var transport = new InterceptingMockTransport(inner)
        {
            RewriteReply = (type, payload, reply) =>
            {
                if (simulateNullIoError && type == "GET_IO_STATE")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = false, ["error_code"] = "IO_UNAVAILABLE" });
                if (simulateSoftwareLatchedOnly && type == "GET_IO_STATE" && reply.Payload is JsonObject io)
                {
                    var clone = (JsonObject)JsonNode.Parse(io.ToJsonString())!;
                    clone["estop_active"] = false; clone["drive_fault_pin_active"] = false;
                    clone["drive_fault_active"] = true; clone["drive_fault_latched"] = true; clone["safety_verdict"] = 2;
                    return reply with { Payload = clone };
                }
                if (simulateSoftwareLatchedOnly && type == "GET_STATUS" && reply.Payload is JsonObject st)
                {
                    var clone = (JsonObject)JsonNode.Parse(st.ToJsonString())!;
                    clone["runner_state"] = "FAULT_LATCHED"; clone["last_violation_code"] = 2;
                    return reply with { Payload = clone };
                }
                if (simulateSoftwareLatchedOnly && type == "ACKNOWLEDGE_SAFETY_FAULT" && payload?["operator_confirmed"]?.GetValue<bool>() == true)
                {
                    simulateSoftwareLatchedOnly = false;
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "FAULT_ACKNOWLEDGED", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = true, ["runner_state"] = "IDLE", ["job_state"] = "EMPTY", ["is_homed"] = true });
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

            // 1. E-STOP active -> ACK visible but DISABLED
            inner.State.Faults.Inject(MockFaultScenario.EstopActive);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(window.HeaderBar.AckFaultButton.IsVisible);
            Assert.False(window.HeaderBar.AckFaultButton.IsEnabled);

            // 2. DriveFault with hardware pin active -> ACK disabled, and manual TryAckSafetyFault passes operator_confirmed=true (rejected as FAULT_LATCHED, not INVALID_PAYLOAD)
            inner.State.Faults.Inject(MockFaultScenario.DriveFault);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(window.HeaderBar.AckFaultButton.IsVisible);
            Assert.False(window.HeaderBar.AckFaultButton.IsEnabled);
            Assert.False(window.TryAckSafetyFault());
            Assert.Contains("FAULT_LATCHED", window.HeaderBar.MenuStatusMessage);
            var ackReq = transport.SentRequests.Last(r => r.Type == "ACKNOWLEDGE_SAFETY_FAULT");
            Assert.True(ackReq.Payload?["operator_confirmed"]?.GetValue<bool>());

            // 3. Hardware pin cleared, software latch active -> ACK ENABLED -> succeeds & recovers SAFE READY
            inner.State.Faults.Clear();
            simulateSoftwareLatchedOnly = true;
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(window.HeaderBar.AckFaultButton.IsVisible);
            Assert.True(window.HeaderBar.AckFaultButton.IsEnabled);
            Assert.True(window.TryAckSafetyFault());
            Dispatcher.UIThread.RunJobs();
            Assert.Contains("SAFE READY", window.DisplayedSafetyBanner);
            Assert.Equal("Safety fault acknowledged.", window.HeaderBar.MenuStatusMessage);

            // 4. Null/failed IoState -> fail-closed ACK disabled
            simulateNullIoError = true;
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(window.HeaderBar.AckFaultButton.IsEnabled);
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void Major2_SafeDisconnect_Reconnect_SafetyOverview_AndStickyHwBadgeAndChecksumInputs()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool cia402Armed = false;
        ulong payloadRev = 0;
        using var transport = new InterceptingMockTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type == "GET_WAVE8_CELL_OPS_STATE" && reply.Payload is JsonObject w8)
                {
                    var clone = (JsonObject)JsonNode.Parse(w8.ToJsonString())!;
                    clone["cia402_armed"] = cia402Armed;
                    return reply with { Payload = clone };
                }
                if (type == "GET_WAVE7_CELL_SPLINE_STATE" && reply.Payload is JsonObject w7)
                {
                    var clone = (JsonObject)JsonNode.Parse(w7.ToJsonString())!;
                    clone["payload_revision"] = payloadRev;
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
            // Reconnect through M2-06 path
            Assert.True(window.TryReconnectDaemon("inmem://rep", "inmem://pub"));
            Dispatcher.UIThread.RunJobs();
            Assert.Contains("Connected (ipc/1.1)", window.HeaderBar.MenuStatusMessage);
            Assert.Equal(CobotShellHost.BadgeSim, window.DisplayedBackendBadge);
            string checksumSim = window.HeaderBar.DisplayedChecksum;

            // CiA-402 sim supervision armed keeps [SIM] badge (decoupled U4B D1-A) while checksum still reflects cia402_armed & payload_revision
            cia402Armed = true; payloadRev = 3;
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.Equal(CobotShellHost.BadgeSim, window.DisplayedBackendBadge);
            Assert.NotEqual(checksumSim, window.HeaderBar.DisplayedChecksum);

            // Safety overview button route
            window.OpenSafetyOverview();
            Dispatcher.UIThread.RunJobs();
            Assert.Equal("cobot/logbook-safety", window.ShellHost.ActiveRouteId);

            // Safe disconnect during active jog -> cuts deadman, drains JOG_STOP, clears PolyScope axes
            daemon.SetWindowFocus(true);
            daemon.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(daemon.TryBeginCartesianJog(1.0, 0.0, 0.0, 0.1));
            long stopsBefore = daemon.JogStopDispatchedCount;
            window.RequestSafeDisconnect();
            Dispatcher.UIThread.RunJobs();
            Assert.False(daemon.TouchDeadmanHeld);
            Assert.True(daemon.JogStopDispatchedCount > stopsBefore);
            Assert.Contains("Axes: UNKNOWN / STALE", window.PolyScopePanel.DisplayedAxesText);
        }
        finally { window.Close(); }

        // Offline window without daemon client: TryReconnectDaemon honest failure, RequestSafeDisconnect clears PolyScope safely
        var offlineWindow = new OmniCoreMainWindow();
        try
        {
            offlineWindow.Show();
            Assert.False(offlineWindow.TryReconnectDaemon("tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556"));
            Assert.Contains("unavailable", offlineWindow.HeaderBar.MenuStatusMessage);
            offlineWindow.RequestSafeDisconnect();
            Dispatcher.UIThread.RunJobs();
            Assert.Contains("Axes: UNKNOWN / STALE", offlineWindow.PolyScopePanel.DisplayedAxesText);
        }
        finally { offlineWindow.Close(); }
    }

    [AvaloniaFact]
    public void Major4_NavRails_EnforceAdr010LockIconsTooltips_RestoreProgramPanel_AndRejectInvalidEnums()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
        _ = daemon.PollNow();

        var window = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            window.Show();
            Dispatcher.UIThread.RunJobs();

            // Operator in T1: Program locked with lock icon + tooltip, invalid enum rejected
            Assert.Equal(HmiUserRole.Operator, window.ShellHost.CurrentRole);
            Assert.True(window.NavRails.IsMainTabLocked(PolyScopeMainTab.Program));
            Assert.Equal("Requires T1 + Expert", ToolTip.GetTip(window.NavRails.MainTabButtons[PolyScopeMainTab.Program]));
            Assert.False(window.SelectMainTab(PolyScopeMainTab.Program));
            Assert.False(window.SelectMainTab((PolyScopeMainTab)999));
            Assert.False(window.ToggleMultitaskTab((MultitaskSidebarTab)999));

            // Elevate to Expert -> Program unlocks, lock icon hidden
            window.ShellHost.SetUserRole(HmiUserRole.Expert);
            window.SyncNavAccessGates();
            Assert.False(window.NavRails.IsMainTabLocked(PolyScopeMainTab.Program));
            Assert.Null(ToolTip.GetTip(window.NavRails.MainTabButtons[PolyScopeMainTab.Program]));

            // Launch Weld Assistant route card, then switch back to Program tab -> restores PolyScopePanel
            Assert.True(window.ShellHost.NavigateTo("cobot/weld-assistant"));
            Dispatcher.UIThread.RunJobs();
            Assert.NotSame(window.PolyScopePanel, window.ActiveWorkspaceContent);
            Assert.True(window.SelectMainTab(PolyScopeMainTab.Program));
            Assert.Same(window.PolyScopePanel, window.ActiveWorkspaceContent);

            // Language switch VI <-> EN & badge exact counts
            window.HeaderBar.SetLanguage("EN");
            Assert.Equal("EN", window.ActiveLanguage);
            Assert.Contains("PolyScope X Shell", window.Title);
            window.HeaderBar.SetLanguage("VI");
            Assert.Equal("VI", window.ActiveLanguage);
            Assert.Contains("Giao diện PolyScope X", window.Title);

            window.NavRails.SetValidationErrorCount(120);
            Assert.Equal(120, window.NavRails.ValidationErrorCount);
            window.NavRails.SetValidationErrorCount(-5);
            Assert.Equal(0, window.NavRails.ValidationErrorCount);
            window.NavRails.SetLogbookAlertCount(5);
            Assert.Equal(5, window.NavRails.LogbookAlertCount);
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void G_NEG_06_TouchNumericKeypad_BlocksCommaImeUnicodeControlCharsNaN_NormalizesNegZero_AndMeets52PxTargets()
    {
        // Invalid constructor bounds must throw
        Assert.Throws<ArgumentOutOfRangeException>(() => new TouchNumericKeypadDialog("Bad", "mm", 0, 10, 5));
        Assert.Throws<ArgumentOutOfRangeException>(() => new TouchNumericKeypadDialog("Bad", "mm", 0, double.NaN, 5));
        Assert.Throws<ArgumentOutOfRangeException>(() => new TouchNumericKeypadDialog("Bad", "mm", 0, 0, double.PositiveInfinity));

        // Invalid parser bounds
        Assert.False(TouchNumericKeypadDialog.TryParseIndustrialDouble("5", 10, 5, out _, out string bCode, out _));
        Assert.Equal(TouchNumericKeypadDialog.ErrOutOfRange, bCode);

        // Small decimal precision preserved (0.00005 must NOT round to 0.0001)
        var smallDlg = new TouchNumericKeypadDialog("Offset", "mm", 0.00005, -1.0, 1.0);
        try { Assert.Equal("0.00005", smallDlg.RawInput); Assert.True(smallDlg.IsCurrentInputValid); }
        finally { smallDlg.Close(); }

        // Negative zero normalization -> positive IEEE-754 +0.0
        foreach (string negZero in new[] { "-0", "-0.0", "-0.000" })
        {
            Assert.True(TouchNumericKeypadDialog.TryParseIndustrialDouble(negZero, -10, 10, out double nz, out _, out _));
            Assert.Equal(0L, BitConverter.DoubleToInt64Bits(nz));
        }

        var dlg = new TouchNumericKeypadDialog("Weld Speed", "mm/s", 12.5, 1.0, 250.0);
        try
        {
            dlg.Show();
            dlg.UpdateLayout();

            Assert.True(dlg.IsCurrentInputValid);
            Assert.True(dlg.ConfirmButton.IsEnabled);
            Assert.False(InputMethod.GetIsInputMethodEnabled(dlg.RawInputBox));
            Assert.True(dlg.KeypadButtons.Count >= 16);
            foreach (var btn in dlg.KeypadButtons)
            {
                Assert.True(btn.MinWidth >= 52 && btn.MinHeight >= 52, $"{btn.Name} MinSize < 52");
                Assert.True(btn.Bounds.Width >= 52 && btn.Bounds.Height >= 52, $"{btn.Name} Bounds < 52");
            }

            (string? Input, string ExpectedCode)[] badCases =
            [
                (null, TouchNumericKeypadDialog.ErrEmpty),
                ("", TouchNumericKeypadDialog.ErrEmpty),
                ("12,5", TouchNumericKeypadDialog.ErrComma),
                ("12as", TouchNumericKeypadDialog.ErrInvalidChar),
                ("12ắ", TouchNumericKeypadDialog.ErrInvalidChar),
                ("ư5.0", TouchNumericKeypadDialog.ErrInvalidChar),
                ("١٢.٥", TouchNumericKeypadDialog.ErrInvalidChar),
                ("１２.５", TouchNumericKeypadDialog.ErrInvalidChar),
                ("−5", TouchNumericKeypadDialog.ErrInvalidChar),
                (" 12.5", TouchNumericKeypadDialog.ErrInvalidChar),
                ("12.5 ", TouchNumericKeypadDialog.ErrInvalidChar),
                ("+12.5", TouchNumericKeypadDialog.ErrInvalidChar),
                ("12-5", TouchNumericKeypadDialog.ErrInvalidChar),
                ("NaN", TouchNumericKeypadDialog.ErrInvalidChar),
                ("Infinity", TouchNumericKeypadDialog.ErrInvalidChar),
                ("-Infinity", TouchNumericKeypadDialog.ErrInvalidChar),
                ("1e309", TouchNumericKeypadDialog.ErrInvalidChar),
                ("-", TouchNumericKeypadDialog.ErrMalformed),
                (".", TouchNumericKeypadDialog.ErrMalformed),
                ("12.3.4", TouchNumericKeypadDialog.ErrMalformed),
                ("0.5", TouchNumericKeypadDialog.ErrOutOfRange),
                ("250.01", TouchNumericKeypadDialog.ErrOutOfRange),
                (new string('9', 400), TouchNumericKeypadDialog.ErrNonFinite)
            ];
            foreach (var (raw, expectedCode) in badCases)
            {
                Assert.False(TouchNumericKeypadDialog.TryParseIndustrialDouble(raw, 1.0, 250.0, out _, out string code, out _), $"Expected reject for '{raw}'");
                Assert.Equal(expectedCode, code);
                if (raw is not null)
                {
                    dlg.SetRawInput(raw);
                    Assert.False(dlg.IsCurrentInputValid);
                    Assert.False(dlg.ConfirmButton.IsEnabled);
                    Assert.False(dlg.TryConfirmAndClose());
                }
            }

            // Control-character sanitization in error message
            dlg.SetRawInput("12\u00075");
            Assert.Equal(TouchNumericKeypadDialog.ErrInvalidChar, dlg.CurrentErrorCode);
            Assert.Contains("U+0007", dlg.CurrentErrorMessage);
            Assert.DoesNotContain('\u0007', dlg.CurrentErrorMessage);

            // Valid touch entry sequence -> confirms 45.5
            dlg.ApplyKey("CLEAR"); dlg.ApplyKey("4"); dlg.ApplyKey("5"); dlg.ApplyKey("."); dlg.ApplyKey("5");
            dlg.ApplyKey("+/-"); Assert.False(dlg.IsCurrentInputValid);
            dlg.ApplyKey("+/-"); Assert.True(dlg.IsCurrentInputValid);
            Assert.True(dlg.TryConfirmAndClose());
            Assert.Equal(45.5, dlg.ConfirmedValue);
        }
        finally { dlg.Close(); }

        // CancelAndClose leaves ConfirmedValue == null
        var cancelDlg = new TouchNumericKeypadDialog("Joint 1", "deg", 10.0, -180.0, 180.0);
        try
        {
            cancelDlg.Show();
            cancelDlg.CancelAndClose();
            Assert.Null(cancelDlg.ConfirmedValue);
        }
        finally { cancelDlg.Close(); }
    }

    [Fact]
    public void G_NEG_06_IndustrialNumericParser_10500FuzzInputs_NeverCrashesOrAcceptsDegenerateStrings()
    {
        var rng = new Random(20261204);
        const string alphabet = "0123456789.,-eE+ NaNInfắưđơêô١٢１２−\u0007\0\t\r\n/\\;\"'";
        int accepted = 0;

        for (int i = 0; i < 10_500; i++)
        {
            int len = rng.Next(0, 18);
            char[] buf = new char[len];
            for (int j = 0; j < len; j++) buf[j] = alphabet[rng.Next(alphabet.Length)];
            string sample = new(buf);

            bool ok = TouchNumericKeypadDialog.TryParseIndustrialDouble(
                sample, -360.0, 360.0, out double parsed, out string code, out string msg);

            if (ok)
            {
                accepted++;
                Assert.True(double.IsFinite(parsed));
                Assert.InRange(parsed, -360.0, 360.0);
                if (parsed == 0.0) Assert.Equal(0L, BitConverter.DoubleToInt64Bits(parsed));
                Assert.DoesNotContain(',', sample);
                Assert.All(sample, c => Assert.True((c is >= '0' and <= '9') || c is '.' or '-'));
                Assert.Equal("", code);
                Assert.Equal("", msg);
            }
            else
            {
                Assert.True(double.IsNaN(parsed));
                Assert.False(string.IsNullOrEmpty(code));
                Assert.False(string.IsNullOrEmpty(msg));
                Assert.DoesNotContain(msg, char.IsControl);
            }
        }
        Assert.True(accepted < 10_500);
    }
}
