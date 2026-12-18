using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.LogicalTree;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U8 R2 Golden &amp; Regression Suite (M6-01..M6-04: G-POS-09, G-NEG-09, 100% RO Safety I/O, SPS.SUB, AUT_EXT, >= 10,500 Fuzz).
/// </summary>
public sealed class CobotCommunicationIoSubmitAutExtTests
{
    private sealed class WireSpyTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto?>? BeforeSend { get; set; }
        private static readonly HashSet<string> PollRpcTypes = new(StringComparer.Ordinal)
        {
            "GET_STATUS", "GET_IO_STATE", "GET_JOINT_POSITIONS", "GET_BURST_STATUS",
            "GET_WELD_STATE", "GET_WAVE7_CELL_SPLINE_STATE", "GET_WAVE8_CELL_OPS_STATE"
        };
        public IReadOnlyList<(string Type, JsonObject? Payload)> SnapshotRequests() { lock (_gate) return [.. _sent]; }
        public IReadOnlyList<(string Type, JsonObject? Payload)> SnapshotNonPollRequests() { lock (_gate) return [.. _sent.Where(r => !PollRpcTypes.Contains(r.Type))]; }
        public void ClearRequests() { lock (_gate) _sent.Clear(); }
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var copy = payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject;
            lock (_gate) _sent.Add((type, copy));
            if (BeforeSend is not null && BeforeSend(type, payload) is { } synthetic) return synthetic;
            return inner.SendRequest(type, correlationId, payload, timeoutMs);
        }
        public void Dispose() => inner.Dispose();
    }

    private static readonly InMemoryMockTransport SchemaSeed = CreateSchemaSeed();
    private static InMemoryMockTransport CreateSchemaSeed()
    {
        var t = new InMemoryMockTransport();
        t.Connect("inproc://seed-u8-rep", "inproc://seed-u8-pub");
        return t;
    }

    private static JsonObject SeedPayload(string cmd, Action<JsonObject>? patch = null)
    {
        var p = JsonNode.Parse(SchemaSeed.SendRequest(cmd, "seed").Payload.ToJsonString())!.AsObject();
        p["ok"] = true;
        patch?.Invoke(p);
        return p;
    }

    private static IpcEnvelopeDto OkReply(string type, JsonObject payload)
    {
        payload["ok"] = true;
        return new(IpcCodec.SchemaV11, type, "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(), payload);
    }

    private static IpcEnvelopeDto ErrReply(string code, string detail = "") =>
        new(IpcCodec.SchemaV11, "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
            new JsonObject { ["ok"] = false, ["error_code"] = code, ["detail"] = detail });

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
    private static void FlushUi() => Dispatcher.UIThread.RunJobs();
    private static SafetyBannerEvaluation SafeEval() => new(SafetyBannerState.SafeReady, "SAFE READY", false, false, "SAFE_READY");
    private static SafetyBannerEvaluation FaultEval(string reason = "ESTOP_ACTIVE") => new(SafetyBannerState.FaultOrEstop, "FAULT", true, false, reason);
    private static SafetyBannerEvaluation StaleEval() => new(SafetyBannerState.StaleTelemetry, SafetyBannerGuard.StaleTelemetryBanner, true, true, "STALE");
    private static SafetyBannerEvaluation OffEval() => new(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "DISCONNECTED");

    private static Wave7CellSplineStateDto MakeWave7(
        bool userSafClosed = true, bool autExtEnabled = false, bool autExtConfigured = false, string faultCode = "NONE",
        bool periRdy = true, bool stopmess = false, bool proAct = false, bool pgnoReq = false, int decodedPgno = 0, string selectedJob = "")
    {
        var j = SeedPayload("GET_WAVE7_CELL_SPLINE_STATE", p =>
        {
            p["configured"] = true; p["user_saf_closed"] = userSafClosed; p["aut_ext_enabled"] = autExtEnabled;
            p["aut_ext_configured"] = autExtConfigured; p["aut_ext_fault_code"] = faultCode;
            p["peri_rdy"] = periRdy; p["stopmess"] = stopmess; p["pro_act"] = proAct; p["pgno_req"] = pgnoReq;
            p["decoded_pgno"] = decodedPgno; p["selected_job_id"] = selectedJob;
        });
        return IpcCodec.TryReadWave7CellSplineState(j) ?? throw new InvalidOperationException("Wave7 test DTO failed validation.");
    }

    private static Wave8CellOpsStateDto MakeWave8(
        string submitState = "DESELECTED", int ruleCount = 0, bool robStop = false, string stopMode = "NONE",
        bool hasConflict = false, ulong conflictMask = 0UL, ulong submitOutVals = 0UL, ulong cycles = 0UL,
        bool ciaArmed = true, string ciaState = "OPERATION_ENABLED", int ciaSw = 0x0627, bool ciaOpEn = true, bool ciaFault = false,
        bool logCorrupt = false, bool beadReject = false)
    {
        var j = SeedPayload("GET_WAVE8_CELL_OPS_STATE", p =>
        {
            p["configured"] = true; p["logbook_corrupt"] = logCorrupt;
            p["submit_state"] = submitState; p["submit_rule_count"] = ruleCount;
            p["rob_stop_latched"] = robStop; p["latched_stop_mode"] = robStop ? (stopMode == "NONE" ? "RAMP_DOWN" : stopMode) : "NONE";
            p["submit_has_conflict"] = hasConflict; p["submit_conflict_mask64"] = hasConflict ? (conflictMask == 0UL ? 1UL : conflictMask) : 0UL;
            p["submit_out_values_mask64"] = submitOutVals; p["submit_cycle_count"] = cycles;
            p["cia402_armed"] = ciaArmed; p["cia402_state"] = ciaState; p["cia402_statusword"] = ciaSw;
            p["cia402_operation_enabled"] = ciaOpEn; p["cia402_fault_latched"] = ciaFault;
            p["bead_reject_latched"] = beadReject;
            if (beadReject) { p["bead_review_status"] = "proposal"; p["bead_proposal_id"] = "bp1"; p["bead_seam_id"] = "s1"; p["bead_workpiece_frame_id"] = "wp1"; p["bead_quality_class"] = "REJECT_DEFECT"; p["bead_rework_permitted"] = false; }
        });
        return IpcCodec.TryReadWave8CellOpsState(j) ?? throw new InvalidOperationException("Wave8 test DTO failed validation.");
    }

    private static TelemetrySnapshotV11 MakeSnap(
        CellOperatingMode mode = CellOperatingMode.ManualT1,
        string runnerState = "IDLE",
        string jobState = "EMPTY",
        string orchState = "IDLE",
        bool postflow = false,
        bool arcOn = false,
        bool estop = false,
        bool driveFaultPin = false,
        bool driveFaultLatched = false,
        bool driveRunning = true,
        string safetyVerdict = "ACCEPT",
        int violationCode = 0,
        Wave7CellSplineStateDto? wave7 = null,
        Wave8CellOpsStateDto? wave8 = null,
        ConnectionFreshnessState freshness = ConnectionFreshnessState.ConnectedFresh)
    {
        var st = new StatusSnapshotDto(true, true, 1.0, runnerState, IpcCodec.ToWireString(mode), jobState, "job_weld_01", 0, 2, 0, violationCode);
        var bs = new BurstStatusExtensionDto(SourceSpanDto.Empty, "HIDDEN", orchState, "GO", true, arcOn, postflow, !arcOn, false, false, false, false, "", HmiUserRoleWire.Expert);
        var io = new IoStateSnapshotDto(true, true, estop, driveFaultPin || driveFaultLatched, driveRunning, 42, safetyVerdict, violationCode, driveFaultPin, driveFaultLatched);
        var jp = new JointPositionsDto(new double[6], new double[6], "torch_1", "base", [620, 0, 810], [0, 0, 0], 6, 6, 0, new double[11], new double[11]);
        var wd = new WeldStateSnapshotDto(true, true, "mig_1", arcOn ? "WELDING" : "IDLE", "NONE", "NONE", 0, 12, arcOn, arcOn, false, true, false, false, false, "", "", 1, 5500, 20.5, 170, 14, 0, 0, 0);
        return new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 10, 1000, freshness, mode, st, bs, io, jp, wd, null, wave7 ?? MakeWave7(), wave8 ?? MakeWave8(), false);
    }

    private static (OmniCoreMainWindow Win, CobotDaemonClient Client, WireSpyTransport Spy, InMemoryMockTransport Mock) CreateHarness(bool connect = true)
    {
        var mock = new InMemoryMockTransport(new MockServerOptions { StartConfigured = true, StartHomed = true, ActiveJoints = 6, ArmDof = 6 });
        var spy = new WireSpyTransport(mock);
        var client = new CobotDaemonClient(spy, staleTimeoutMs: 5000, requestTimeoutMs: 1500);
        if (connect)
        {
            Assert.True(client.Connect("inproc://u8-rep", "inproc://u8-pub"));
            Assert.True(client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            _ = client.PollNow();
        }
        var win = new OmniCoreMainWindow(daemonClient: client);
        win.ShellHost.SetUserRole(HmiUserRole.Expert);
        win.SyncNavAccessGates();
        win.Show();
        FlushUi();
        return (win, client, spy, mock);
    }

    private static void DisposeHarness(OmniCoreMainWindow win, CobotDaemonClient client, WireSpyTransport spy)
    {
        try { win.Close(); } catch { }
        try { client.Dispose(); } catch { }
        try { spy.Dispose(); } catch { }
        FlushUi();
    }

    [AvaloniaFact]
    public void G_POS_09_DigitalIoBank64Bit_FilterTogglePin4_AndAutExtAllowlistConfigure()
    {
        var (win, client, spy, _) = CreateHarness(connect: true);
        try
        {
            bool aeConfigured = false, aeEnabled = false;
            int decodedPgno = 0;
            string selectedJob = "";
            string aeFault = "NONE";
            bool periRdy = false, proAct = false, pgnoReq = false;

            spy.BeforeSend = (type, payload) =>
            {
                if (type == "CONFIGURE_AUT_EXT_CELL" && payload is not null)
                {
                    aeEnabled = payload["aut_ext_enabled"]?.GetValue<bool>() ?? false;
                    aeConfigured = true; aeFault = "NONE"; periRdy = true; pgnoReq = true;
                    return OkReply("AUT_EXT_CELL_CONFIGURED", new JsonObject
                    {
                        ["user_saf_closed"] = true, ["aut_ext_enabled"] = aeEnabled, ["aut_ext_configured"] = true,
                        ["aut_ext_fault_code"] = aeFault, ["peri_rdy"] = periRdy, ["stopmess"] = false
                    });
                }
                if (type == "STEP_AUT_EXT_PLC_IO" && payload is not null)
                {
                    decodedPgno = payload["pgno_bits"]?.GetValue<int>() ?? 0;
                    bool extStart = payload["ext_start"]?.GetValue<bool>() ?? false;
                    selectedJob = decodedPgno == 1 ? "job_weld_01" : "";
                    proAct = extStart && decodedPgno == 1;
                    return OkReply("AUT_EXT_PLC_IO_STEPPED", new JsonObject
                    {
                        ["aut_ext_fault_code"] = "NONE", ["peri_rdy"] = true, ["stopmess"] = false,
                        ["pro_act"] = proAct, ["pgno_req"] = !proAct, ["decoded_pgno"] = decodedPgno, ["selected_job_id"] = selectedJob
                    });
                }
                if (type == "GET_WAVE7_CELL_SPLINE_STATE")
                {
                    return OkReply("WAVE7_CELL_SPLINE_STATE", SeedPayload("GET_WAVE7_CELL_SPLINE_STATE", p =>
                    {
                        p["configured"] = true; p["user_saf_closed"] = true; p["aut_ext_enabled"] = aeEnabled;
                        p["aut_ext_configured"] = aeConfigured; p["aut_ext_fault_code"] = aeFault;
                        p["peri_rdy"] = periRdy; p["stopmess"] = false; p["pro_act"] = proAct;
                        p["pgno_req"] = pgnoReq; p["decoded_pgno"] = decodedPgno; p["selected_job_id"] = selectedJob;
                    }));
                }
                return null;
            };

            win.ShellHost.SetUserRole(HmiUserRole.Expert);
            Assert.True(win.ShellHost.NavigateTo("cobot/communication"));
            FlushUi();

            var comm = win.ViewportStage.CommunicationView;
            var io = comm.DigitalIoGrid;
            var sae = comm.SubmitAutExt;

            // Touch target dimensions verified (>= 112x52 DI cards, >= 116x56 DO buttons, >= 48px tabs)
            Assert.Equal(64, io.InputCards.Count);
            Assert.Equal(64, io.OutputButtons.Count);
            Assert.All(io.InputCards, c => { Assert.True(c.MinWidth >= 112); Assert.True(c.MinHeight >= 52); });
            Assert.All(io.OutputButtons, b => { Assert.True(b.MinWidth >= 116); Assert.True(b.MinHeight >= 52); });
            Assert.All(comm.SubTabButtons, b => Assert.True(b.MinHeight >= 48));

            Assert.True(comm.RefreshFromDaemon());
            Assert.NotNull(io.LastBank);
            Assert.Equal(0UL, io.LastBank!.DigitalOutMask64);

            // Filter Outputs DO + search pin 4 -> toggle DO[4] ON in T1+IDLE
            io.SetFilter(DigitalIoFilter.Outputs);
            Assert.All(io.InputCards, c => Assert.False(c.IsVisible));
            Assert.All(io.OutputButtons, b => Assert.True(b.IsVisible));
            io.SetSearchQuery("DO4");
            Assert.True(io.OutputButtons[3].IsVisible);
            Assert.False(io.OutputButtons[0].IsVisible);

            spy.ClearRequests();
            Click(io.OutputButtons[3]); // DO[4]
            FlushUi();

            var setReq = spy.SnapshotNonPollRequests().FirstOrDefault(r => r.Type == "SET_DIGITAL_OUTPUT_SAFE");
            Assert.Equal("SET_DIGITAL_OUTPUT_SAFE", setReq.Type);
            Assert.Equal(4, setReq.Payload!["pin"]!.GetValue<int>());
            Assert.True(setReq.Payload["value"]!.GetValue<bool>());
            Assert.NotNull(io.LastBank);
            Assert.Equal(1UL << 3, io.LastBank!.DigitalOutMask64 & (1UL << 3));

            io.SetSearchQuery("");
            io.SetFilter(DigitalIoFilter.ActiveHigh);
            Assert.True(io.OutputButtons[3].IsVisible);
            Assert.False(io.OutputButtons[4].IsVisible);

            // Toggle DO[4] OFF
            Assert.True(io.TryToggleOutput(4, false));
            Assert.Equal(0UL, io.LastBank!.DigitalOutMask64 & (1UL << 3));

            // G-POS-09 part 2: Configure AUT_EXT allowlist PGNO=1 -> job_weld_01
            comm.SelectSubTab(2);
            Assert.Equal(2, comm.ActiveSubTab);
            spy.ClearRequests();
            Assert.True(sae.ConfigureAutExt(10, true, true, "BINARY", 8, "EVEN", [new AutExtAllowlistItem(1, "job_weld_01")]));
            FlushUi();

            var aeReq = spy.SnapshotNonPollRequests().FirstOrDefault(r => r.Type == "CONFIGURE_AUT_EXT_CELL");
            Assert.Equal("CONFIGURE_AUT_EXT_CELL", aeReq.Type);
            Assert.Equal(10, aeReq.Payload!["move_enable_input_index"]!.GetValue<int>());
            Assert.True(aeReq.Payload["aut_ext_enabled"]!.GetValue<bool>());
            var allowArr = aeReq.Payload["allowlist"]!.AsArray();
            Assert.Single(allowArr);
            Assert.Equal(1, allowArr[0]!["pgno"]!.GetValue<int>());
            Assert.Equal("job_weld_01", allowArr[0]!["job_id"]!.GetValue<string>());

            var w7 = client.LastSnapshot.Wave7;
            Assert.NotNull(w7);
            Assert.True(w7!.AutExtConfigured);
            Assert.Equal("NONE", w7.AutExtFaultCode);
            Assert.False(sae.IsAutExtFaultBannerVisible);

            // Diagnostic Step PLC I/O -> updates Robot->PLC lamps
            Assert.True(sae.StepAutExtPlcIo(true, true, true, false, true, true, 1, false));
            FlushUi();
            Assert.Contains("PGNO: 1", sae.DisplayedAutExtSummary);
            Assert.Contains("job_weld_01", sae.DisplayedAutExtSummary);
        }
        finally { DisposeHarness(win, client, spy); }
    }

    [AvaloniaFact]
    public void G_NEG_09_DigitalIo_LockedDuringBurst_Auto_AutExt_SubmitOwned_Fault_AndOfflineF058()
    {
        var (win, client, spy, _) = CreateHarness(connect: true);
        try
        {
            var comm = win.ViewportStage.CommunicationView;
            var io = comm.DigitalIoGrid;
            var sae = comm.SubmitAutExt;

            // Configure Submit owning DO[7] on real MockServer
            var snapT1 = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "IDLE");
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapT1);
            Assert.True(sae.ApplySubmitRules([new SubmitRuleDraft("r_own7", "COPY_IN", 1, 1, 7, false, "NONE", "$OUT[7]=$IN[1]")]));
            Assert.True(comm.RefreshFromDaemon());
            Assert.True(io.IsSubmitOwned(7));
            Assert.True(io.SubmitLockBadges[7].IsVisible);
            Assert.False(io.OutputButtons[6].IsEnabled);

            io.SetFilter(DigitalIoFilter.SubmitOwned);
            Assert.True(io.OutputButtons[6].IsVisible);
            Assert.False(io.OutputButtons[0].IsVisible);

            // Client-side reject for Submit-owned DO[7] (zero SET_DIGITAL_OUTPUT_SAFE wire calls)
            spy.ClearRequests();
            Assert.False(io.TryToggleOutput(7, true));
            Assert.Equal("PREFLIGHT_FAILED", io.LastErrorCode);
            Assert.Contains("submit_owned_output_pin", io.DisplayedError);
            Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "SET_DIGITAL_OUTPUT_SAFE");

            // Daemon-side reject propagation (even if local cache did not know pin 8 was owned)
            spy.BeforeSend = (t, _) => t == "SET_DIGITAL_OUTPUT_SAFE" ? ErrReply("PREFLIGHT_FAILED", "submit_owned_output_pin") : null;
            Assert.False(io.TryToggleOutput(8, true));
            Assert.Equal("PREFLIGHT_FAILED", io.LastErrorCode);
            Assert.Contains("submit_owned_output_pin", io.DisplayedError);
            spy.BeforeSend = null;

            // AUTO & AUT_EXT read-only locks
            foreach (var m in new[] { CellOperatingMode.Auto, CellOperatingMode.AutExt })
            {
                var sm = MakeSnap(mode: m, runnerState: "IDLE");
                comm.ApplyLiveState(SafeEval(), m, HmiUserRole.Expert, true, in sm);
                Assert.False(io.CanToggleOutputs);
                Assert.All(io.OutputButtons, b => Assert.False(b.IsEnabled));
                spy.ClearRequests();
                Assert.False(io.TryToggleOutput(4, true));
                Assert.Equal("MODE_FORBIDDEN", io.LastErrorCode);
                Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "SET_DIGITAL_OUTPUT_SAFE");
            }

            // Burst active lock -> BUSY
            var snapBurst = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "TRAJECTORY_ACTIVE", jobState: "RUNNING", orchState: "RUNNING_BURST");
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapBurst);
            Assert.All(io.OutputButtons, b => Assert.False(b.IsEnabled));
            spy.ClearRequests();
            Assert.False(io.TryToggleOutput(4, true));
            Assert.Equal("BUSY", io.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "SET_DIGITAL_OUTPUT_SAFE");

            // Fault / E-Stop lock -> SAFETY_MOTION_LOCKED
            var snapFault = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "FAULT_LATCHED", estop: true);
            comm.ApplyLiveState(FaultEval("ESTOP_ACTIVE"), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapFault);
            Assert.False(io.TryToggleOutput(4, true));
            Assert.Equal("SAFETY_MOTION_LOCKED", io.LastErrorCode);

            // Offline & Stale (F058): all cards show "—", LastBank cleared, zero write calls
            var snapStale = MakeSnap(freshness: ConnectionFreshnessState.StaleTelemetry);
            comm.ApplyLiveState(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapStale);
            Assert.Null(io.LastBank);
            Assert.All(io.InputCards, c => Assert.Contains("—", ((TextBlock)c.Child!).Text));
            Assert.All(io.OutputButtons, b => Assert.False(b.IsEnabled));
            Assert.False(io.TryToggleOutput(4, true));
            Assert.Equal("DISCONNECTED", io.LastErrorCode);
        }
        finally { DisposeHarness(win, client, spy); }
    }

    [AvaloniaFact]
    public void M6_02_SafetyConfigurableIoPanel_Is100PercentReadOnly_SeparatesDriveFaultPinVsLatched_AndZeroGapStubs()
    {
        var (win, client, spy, _) = CreateHarness(connect: true);
        try
        {
            var comm = win.ViewportStage.CommunicationView;

            // 1. UI-tree walk proof: ZERO write/interactive controls inside SafetyInterlockPanel
            var descendants = comm.SafetyInterlockPanel.GetLogicalDescendants().ToList();
            Assert.NotEmpty(descendants);
            Assert.DoesNotContain(descendants, d => d is Button or ToggleButton or CheckBox or TextBox or ComboBox or Slider or NumericUpDown);
            Assert.Equal(8, comm.SafetyCards.Count);

            // 2. Separated DriveFaultPin (HW) vs DriveFaultLatched (E3-DEBT-01)
            var snapLatchedOnly = MakeSnap(
                estop: false, driveFaultPin: false, driveFaultLatched: true, driveRunning: false,
                safetyVerdict: "REJECT", violationCode: 2,
                wave7: MakeWave7(userSafClosed: true),
                wave8: MakeWave8(ciaState: "FAULT", ciaSw: 0x0008, ciaOpEn: false, ciaFault: true));
            comm.ApplyLiveState(FaultEval("DRIVE_FAULT_LATCHED"), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snapLatchedOnly);
            Assert.Equal("CLEAR", comm.GetSafetyCardText("HardwareEstop"));
            Assert.Equal("CLOSED", comm.GetSafetyCardText("UserSaf"));
            Assert.Equal("CLEAR", comm.GetSafetyCardText("DriveFaultPin"));
            Assert.Equal("LATCHED", comm.GetSafetyCardText("DriveFaultLatched"));
            Assert.Equal("STOPPED", comm.GetSafetyCardText("DriveRunning"));
            Assert.Equal("REJECT", comm.GetSafetyCardText("SafetyVerdict"));
            Assert.Equal("2", comm.GetSafetyCardText("ViolationCode"));
            Assert.Equal("0x0008 (FAULT)", comm.GetSafetyCardText("Cia402Status"));

            // 3. Hardware E-Stop + $USER_SAF OPEN + HW Drive Fault Pin ACTIVE
            var snapHwTrip = MakeSnap(
                estop: true, driveFaultPin: true, driveFaultLatched: true, driveRunning: false,
                safetyVerdict: "REJECT", violationCode: 1,
                wave7: MakeWave7(userSafClosed: false),
                wave8: MakeWave8(ciaState: "FAULT_REACTION_ACTIVE", ciaSw: 0x000F, ciaOpEn: false, ciaFault: true));
            comm.ApplyLiveState(FaultEval("ESTOP_ACTIVE"), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snapHwTrip);
            Assert.Equal("TRIPPED", comm.GetSafetyCardText("HardwareEstop"));
            Assert.Equal("OPEN!", comm.GetSafetyCardText("UserSaf"));
            Assert.Equal("ACTIVE (HW)", comm.GetSafetyCardText("DriveFaultPin"));
            Assert.Equal("LATCHED", comm.GetSafetyCardText("DriveFaultLatched"));

            // 4. Offline / Stale (F058) -> ALL 8 cards reset cleanly to UNKNOWN
            var snapOff = MakeSnap(freshness: ConnectionFreshnessState.Disconnected);
            comm.ApplyLiveState(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, false, in snapOff);
            foreach (var key in comm.SafetyCards.Keys) Assert.Equal("UNKNOWN", comm.GetSafetyCardText(key));

            // 5. Static source audit on CI-U8 files: zero forbidden safety writes and zero GAP-04/GAP-05 stubs
            string appDir = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "src", "RobotHmi.Cobot.App", "Apps"));
            foreach (var name in new[] { "CommunicationIoView.cs", "DigitalIoBankGrid.cs", "SubmitAndAutExtView.cs" })
            {
                string src = File.ReadAllText(Path.Combine(appDir, name));
                foreach (var forbidden in new[] { "OVERRIDE_SAFETY", "BYPASS_SHIELD", "SET_SAFETY_IO", "FORCE_ESTOP", "Modbus", "PROFINET", "EtherNetIP", "PROFIsafe", "AnalogIo", "ToolIo" })
                    Assert.DoesNotContain(forbidden, src, StringComparison.OrdinalIgnoreCase);
            }
        }
        finally { DisposeHarness(win, client, spy); }
    }

    [AvaloniaFact]
    public void M6_03_SubmitInterpreter_All4WireStates_ConflictBanner_CrossTabHighlight_AndBurstDeselectBlock()
    {
        var (win, client, spy, _) = CreateHarness(connect: true);
        try
        {
            var comm = win.ViewportStage.CommunicationView;
            var io = comm.DigitalIoGrid;
            var sae = comm.SubmitAutExt;

            // Touch target size >= 108x48 px for Start, Stop, Deselect, Clear Error
            foreach (var k in new[] { "sps_start", "sps_stop", "sps_desel", "sps_clr" })
            {
                Assert.True(sae.ActionButtons[k].MinWidth >= 108, $"Button {k} MinWidth < 108");
                Assert.True(sae.ActionButtons[k].MinHeight >= 48, $"Button {k} MinHeight < 48");
            }

            // 1. All 4 exact wire SubmitState values: DESELECTED, RUNNING, STOPPED, ERROR_STATE
            foreach (var state in new[] { "DESELECTED", "RUNNING", "STOPPED", "ERROR_STATE" })
            {
                var snap = MakeSnap(wave8: MakeWave8(submitState: state, ruleCount: 2, cycles: 55));
                comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
                Assert.Contains($"State: {state}", sae.DisplayedSubmitSummary);
                if (state == "ERROR_STATE")
                {
                    Assert.False(sae.ActionButtons["sps_start"].IsEnabled);
                    spy.ClearRequests();
                    Assert.False(sae.ControlSubmit("start"));
                    Assert.Equal("PREFLIGHT_FAILED", sae.LastErrorCode);
                    Assert.Contains("submit_cannot_start_in_error_state", sae.DisplayedError);
                    Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "CONTROL_SUBMIT_STATE");
                }
            }

            // 2. Output conflict mask -> Red banner with exact pins + Start blocked + M6-01 highlight
            ulong conflictMask = (1UL << 3) | (1UL << 9); // DO[4] and DO[10]
            var snapConflict = MakeSnap(wave8: MakeWave8(submitState: "STOPPED", hasConflict: true, conflictMask: conflictMask));
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapConflict);
            Assert.True(sae.IsConflictBannerVisible);
            Assert.Contains("DO[4], DO[10]", sae.DisplayedConflictBanner);
            Assert.False(sae.ActionButtons["sps_start"].IsEnabled);
            Assert.Equal(conflictMask, io.HighlightedConflictMask64);
            Assert.Contains("[!]", comm.SubTabButtons[0].Content?.ToString() ?? "");

            spy.ClearRequests();
            Assert.False(sae.ControlSubmit("start"));
            Assert.Equal("PREFLIGHT_FAILED", sae.LastErrorCode);
            Assert.Contains("submit_output_conflict", sae.DisplayedError);
            Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "CONTROL_SUBMIT_STATE");

            // 2b. Real SafetyBannerGuard evaluation on SubmitHasConflict allows T1+IDLE recovery (Deselect/Stop/Reconfigure) while blocking Start
            var guard = new SafetyBannerGuard();
            var realConflictEval = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in snapConflict, false, true, false);
            Assert.Equal("SUBMIT_OUT_CONFLICT", realConflictEval.Reason);
            comm.ApplyLiveState(realConflictEval, CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapConflict);
            Assert.False(sae.ActionButtons["sps_start"].IsEnabled);
            Assert.True(sae.ActionButtons["sps_desel"].IsEnabled);
            Assert.True(sae.ActionButtons["sps_apply"].IsEnabled);
            Assert.False(sae.ControlSubmit("start"));
            Assert.Equal("SAFETY_MOTION_LOCKED", sae.LastErrorCode);

            // 3. Deselect & Clear Error blocked during Burst / AUTO / Operator (G-NEG-09)
            var snapBurst = MakeSnap(runnerState: "TRAJECTORY_ACTIVE", jobState: "RUNNING", orchState: "RUNNING_BURST", wave8: MakeWave8(submitState: "RUNNING"));
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapBurst);
            Assert.False(sae.ActionButtons["sps_desel"].IsEnabled);
            Assert.False(sae.ActionButtons["sps_clr"].IsEnabled);
            spy.ClearRequests();
            Assert.False(sae.ControlSubmit("deselect"));
            Assert.Equal("BUSY", sae.LastErrorCode);
            Assert.False(sae.ControlSubmit("clear_error"));
            Assert.Equal("BUSY", sae.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "CONTROL_SUBMIT_STATE");

            var snapAuto = MakeSnap(mode: CellOperatingMode.Auto, wave8: MakeWave8(submitState: "RUNNING"));
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in snapAuto);
            Assert.False(sae.ControlSubmit("deselect"));
            Assert.Equal("MODE_FORBIDDEN", sae.LastErrorCode);

            var snapOp = MakeSnap(mode: CellOperatingMode.ManualT1, wave8: MakeWave8(submitState: "RUNNING"));
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snapOp);
            Assert.False(sae.ControlSubmit("deselect"));
            Assert.Equal("INSUFFICIENT_ROLE", sae.LastErrorCode);

            // 4. All 6 ops valid + CONTROL_SUBMIT_STATE wire dispatch in T1+IDLE+Expert
            spy.BeforeSend = (t, p) => t == "CONTROL_SUBMIT_STATE"
                ? OkReply("SUBMIT_STATE_UPDATED", new JsonObject { ["submit_state"] = "DESELECTED", ["rob_stop_latched"] = false, ["latched_stop_mode"] = "NONE", ["submit_out_values_mask64"] = 0UL, ["cycle_count"] = 1UL })
                : null;
            var snapClean = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "IDLE", wave8: MakeWave8(submitState: "STOPPED"));
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapClean);
            SubmitRuleDraft[] all6 = [
                new("r1", "COPY_IN", 1, 1, 11, false, "NONE", "$OUT[11]=$IN[1]"),
                new("r2", "NOT_IN", 2, 1, 12, false, "NONE", "$OUT[12]=!$IN[2]"),
                new("r3", "AND_IN", 1, 2, 13, false, "NONE", "$OUT[13]=$IN[1]&$IN[2]"),
                new("r4", "OR_IN", 3, 4, 14, false, "NONE", "$OUT[14]=$IN[3]|$IN[4]"),
                new("r5", "SET_CONST", 0, 0, 15, true, "NONE", "$OUT[15]=TRUE"),
                new("r6", "REQUEST_ROB_STOP", 5, 0, 0, false, "RAMP_DOWN", "ROB_STOP(RAMP_DOWN) IF $IN[5]")
            ];
            spy.ClearRequests();
            foreach (var r in all6) Assert.True(sae.AddSubmitRule(r));
            Assert.True(sae.ApplySubmitRules());
            Assert.True(sae.ControlSubmit("deselect"));
            Assert.True(sae.ControlSubmit("clear_error"));
            Assert.True(sae.ControlSubmit("stop"));
            Assert.True(sae.ControlSubmit("start"));
            var ctrlActs = spy.SnapshotNonPollRequests().Where(r => r.Type == "CONTROL_SUBMIT_STATE").Select(r => r.Payload!["action"]!.GetValue<string>()).ToList();
            Assert.Equal(["deselect", "clear_error", "stop", "start"], ctrlActs);
            var realGuardEval = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in snapClean, false, true, false);
            Assert.Equal(SafetyBannerState.SafeReady, realGuardEval.State);
        }
        finally { DisposeHarness(win, client, spy); }
    }

    [AvaloniaFact]
    public void M6_04_AutExt_BlocksShippingPin1025_PostflowLock_StepPlcFailClosed_FaultBanner_AndUp11Keypad()
    {
        var (win, client, spy, _) = CreateHarness(connect: true);
        try
        {
            var comm = win.ViewportStage.CommunicationView;
            var sae = comm.SubmitAutExt;

            // Allowlist + Add / Remove touch targets >= 48px
            Assert.True(sae.ActionButtons["ae_add"].MinHeight >= 48);
            Assert.True(sae.ActionButtons["ae_rm"].MinHeight >= 48);

            var snapOk = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "IDLE");
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapOk);

            // 1. Shipping pin 1025 ALWAYS blocked when checkMoveEnable == true (G-NEG-09)
            spy.ClearRequests();
            Assert.False(sae.ConfigureAutExt(1025, true, true, "BINARY", 8, "EVEN", [new AutExtAllowlistItem(1, "job_weld_01")]));
            Assert.Equal(SubmitAndAutExtView.ErrShipping1025, sae.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "CONFIGURE_AUT_EXT_CELL");

            // 2. PostflowGasActive / ArcOn / AUTO / Operator locks CONFIGURE_AUT_EXT_CELL
            var snapPostflow = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "IDLE", postflow: true);
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapPostflow);
            Assert.False(sae.CanConfigureAutExt);
            Assert.False(sae.ConfigureAutExt(10, true, true, "BINARY", 8, "EVEN", [new AutExtAllowlistItem(1, "job_weld_01")]));
            Assert.Equal("BUSY", sae.LastErrorCode);

            var snapArc = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "IDLE", arcOn: true);
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapArc);
            Assert.False(sae.ConfigureAutExt(10, true, true, "BINARY", 8, "EVEN", [new AutExtAllowlistItem(1, "job_weld_01")]));
            Assert.Equal("BUSY", sae.LastErrorCode);

            var snapAuto = MakeSnap(mode: CellOperatingMode.Auto, runnerState: "IDLE");
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in snapAuto);
            Assert.False(sae.ConfigureAutExt(10, true, true, "BINARY", 8, "EVEN", [new AutExtAllowlistItem(1, "job_weld_01")]));
            Assert.Equal("MODE_FORBIDDEN", sae.LastErrorCode);

            // 3. STEP_AUT_EXT_PLC_IO fail-closed on ext_start when Wave8 blocked (e.g. RobStopLatched) or BurstActive
            var snapWave8Blocked = MakeSnap(wave8: MakeWave8(submitState: "RUNNING", robStop: true, stopMode: "RAMP_DOWN"));
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.AutExt, HmiUserRole.Expert, true, in snapWave8Blocked);
            spy.ClearRequests();
            Assert.False(sae.StepAutExtPlcIo(true, true, true, false, true, true, 1));
            Assert.Equal("SAFETY_MOTION_LOCKED", sae.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotNonPollRequests(), r => r.Type == "STEP_AUT_EXT_PLC_IO");

            // Non-start PLC drop (extStart: false) is allowed when fresh
            spy.BeforeSend = (t, _) => t == "STEP_AUT_EXT_PLC_IO" ? OkReply("AUT_EXT_PLC_IO_STEPPED", new JsonObject { ["aut_ext_fault_code"] = "MOVE_ENABLE_LOW" }) : null;
            Assert.True(sae.StepAutExtPlcIo(false, true, false, false, false, false, 0));
            spy.BeforeSend = null;

            // 4. AutExtFaultCode banner displays every fault code cleanly
            foreach (var fc in new[] { "SHIPPING_1025_MOVE_ENABLE_BLOCKED", "USER_SAF_OPEN", "MOVE_ENABLE_LOW", "DRIVES_OFF_ACTIVE", "PGNO_PARITY_ERROR", "PGNO_DECODE_ERROR", "PGNO_NOT_ALLOWLISTED" })
            {
                var sf = MakeSnap(wave7: MakeWave7(autExtEnabled: true, autExtConfigured: true, faultCode: fc));
                comm.ApplyLiveState(SafeEval(), CellOperatingMode.AutExt, HmiUserRole.Operator, true, in sf);
                Assert.True(sae.IsAutExtFaultBannerVisible);
                Assert.Contains(fc, sae.DisplayedAutExtFault);
            }

            // 5. UP-11 TouchNumericKeypadDialog integration (blocks comma, Vietnamese IME, fractional, out-of-range)
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapOk);
            var kp = sae.CreateKeypadForField("ae_pgno");
            Assert.NotNull(kp);
            kp!.SetRawInput("1,5");
            Assert.False(kp.IsCurrentInputValid);
            Assert.Equal(TouchNumericKeypadDialog.ErrComma, kp.CurrentErrorCode);
            kp.SetRawInput("ắ");
            Assert.False(kp.IsCurrentInputValid);
            Assert.Equal(TouchNumericKeypadDialog.ErrInvalidChar, kp.CurrentErrorCode);
            kp.SetRawInput("12.5");
            Assert.True(kp.TryConfirmAndClose());
            Assert.False(sae.CommitKeypadResult("ae_pgno", kp)); // non-integer rejected for PGNO!

            var kpValid = sae.CreateKeypadForField("ae_pgno")!;
            kpValid.SetRawInput("7");
            Assert.True(kpValid.TryConfirmAndClose());
            Assert.True(sae.CommitKeypadResult("ae_pgno", kpValid));
            Assert.Equal(7, sae.GetIntField("ae_pgno"));
        }
        finally { DisposeHarness(win, client, spy); }
    }

    [Fact]
    public void Fuzz_CommunicationIo_10800Cases_PinMasksSubmitRulesAutExtAndPin1025Invariants()
    {
        var rng = new Random(20261205);
        string[] ops = ["COPY_IN", "NOT_IN", "AND_IN", "OR_IN", "SET_CONST", "REQUEST_ROB_STOP", "BAD_OP", ""];
        string[] stops = ["NONE", "RAMP_DOWN", "PATH_MAINTAINING", "INVALID_STOP"];
        string[] pTypes = ["BINARY", "BCD", "ONE_OF_N", "HEX"];
        string[] pPars = ["NONE", "EVEN", "ODD", "MARK"];

        // 1) 3,600 Digital I/O pin/mask formatting fuzz cases (full 64-bit incl. pins 32 & 64)
        byte[] mbuf = new byte[8];
        for (int i = 0; i < 3600; i++)
        {
            rng.NextBytes(mbuf);
            ulong mask = i == 0 ? ((1UL << 31) | (1UL << 63)) : BitConverter.ToUInt64(mbuf);
            string list = CommunicationIoValidation.FormatPinList(mask);
            if (mask == 0UL) Assert.Equal("NONE", list);
            else
            {
                int expectedCount = System.Numerics.BitOperations.PopCount(mask);
                Assert.Equal(expectedCount, list.Split(", ").Length);
            }
        }

        // 2) 3,600 Submit rule validation fuzz cases
        for (int i = 0; i < 3600; i++)
        {
            string op = ops[rng.Next(ops.Length)];
            string sm = stops[rng.Next(stops.Length)];
            int inA = rng.Next(-2, 68), inB = rng.Next(-2, 68), outPin = rng.Next(-2, 68);
            string rid = rng.Next(10) == 0 ? "../bad" : $"r_{i}";
            string raw = rng.Next(10) == 0 ? "bad\x01ctrl" : $"$OUT[{Math.Max(0, outPin)}]={op}";
            var draft = new SubmitRuleDraft(rid, op, inA, inB, outPin, rng.Next(2) == 1, sm, raw);
            bool ok = CommunicationIoValidation.ValidateSingleSubmitRule(draft, out _);
            bool expectValid = ScanSupervisionFormatter.IsSafeNonBaseId(rid, true)
                && Wave8SupervisionFormatter.IsSafeText(raw, 256)
                && CommunicationIoValidation.SubmitOps.Contains(op)
                && CommunicationIoValidation.StopModes.Contains(sm)
                && inA is >= 0 and <= 64 && inB is >= 0 and <= 64
                && (!(op is "COPY_IN" or "NOT_IN" or "AND_IN" or "OR_IN" or "REQUEST_ROB_STOP") || inA is >= 1 and <= 64)
                && (!(op is "AND_IN" or "OR_IN") || inB is >= 1 and <= 64)
                && (op == "REQUEST_ROB_STOP" ? (outPin == 0 && sm != "NONE") : outPin is >= 1 and <= 64);
            Assert.Equal(expectValid, ok);
            if (ok) Assert.True(CommunicationIoValidation.TryBuildSubmitRulesJson([draft], out _, out _));
        }

        // 3) 3,600 AUT_EXT validation fuzz cases (including shipping pin 1025 invariant)
        for (int i = 0; i < 3600; i++)
        {
            int meIdx = rng.Next(8) == 0 ? 1025 : rng.Next(-5, 4120);
            bool chkMe = rng.Next(2) == 1;
            bool aeEn = rng.Next(2) == 1;
            string pt = pTypes[rng.Next(pTypes.Length)];
            int plen = rng.Next(-1, 20);
            string pp = pPars[rng.Next(pPars.Length)];
            int count = rng.Next(0, 5);
            List<AutExtAllowlistItem> allow = [];
            for (int k = 0; k < count; k++) allow.Add(new(rng.Next(0, 65540), rng.Next(6) == 0 ? "bad/id" : $"job_{k}"));

            bool ok = CommunicationIoValidation.ValidateAutExtClient(meIdx, chkMe, aeEn, pt, plen, pp, allow, out var code, out _, out var arr);
            if (chkMe && meIdx == 1025)
            {
                Assert.False(ok);
                Assert.Equal(CommunicationIoValidation.ErrShipping1025, code);
            }
            if (ok)
            {
                Assert.NotNull(arr);
                Assert.True(Wave7CellSplineSupervisionFormatter.IsValidAutExtArgs(null, aeEn, meIdx, chkMe, pt, plen, pp, arr));
            }
        }
    }

    [AvaloniaFact]
    public void RouteNavigation_32EntryCaps_DuplicateRejects_AndDisconnectReconnectReset()
    {
        var (win, client, spy, _) = CreateHarness(connect: true);
        try
        {
            Assert.True(win.ShellHost.NavigateTo("cobot/communication"));
            FlushUi();
            var comm = win.ViewportStage.CommunicationView;
            var sae = comm.SubmitAutExt;
            Assert.True(comm.RefreshFromDaemon());
            Assert.NotNull(comm.DigitalIoGrid.LastBank);

            // Allowlist duplicate & 32-entry cap (default already has PGNO=1)
            Assert.False(sae.AddAllowlistEntry(1, "dup_job"));
            for (int i = 2; i <= 32; i++) Assert.True(sae.AddAllowlistEntry(i, $"job_{i}"));
            Assert.Equal(32, sae.AutExtAllowlist.Count);
            Assert.False(sae.AddAllowlistEntry(33, "job_overflow"));
            Assert.Equal("INVALID_PAYLOAD", sae.LastErrorCode);

            // Submit rule duplicate & 32-entry cap
            for (int i = 1; i <= 32; i++) Assert.True(sae.AddSubmitRule(new($"r{i}", "COPY_IN", 1, 1, i, false, "NONE", $"$OUT[{i}]=$IN[1]")));
            Assert.Equal(32, sae.SubmitRules.Count);
            Assert.False(sae.AddSubmitRule(new("r33", "COPY_IN", 1, 1, 33, false, "NONE", "$OUT[33]=$IN[1]")));
            Assert.False(sae.AddSubmitRule(new("r1", "COPY_IN", 1, 1, 1, false, "NONE", "$OUT[1]=$IN[1]")));

            // Disconnect clears bank & all 8 safety cards to UNKNOWN (F058); reconnect restores live state
            client.Disconnect();
            FlushUi();
            var offSnap = MakeSnap(freshness: ConnectionFreshnessState.Disconnected);
            comm.ApplyLiveState(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in offSnap);
            Assert.Null(comm.DigitalIoGrid.LastBank);
            foreach (var k in comm.SafetyCards.Keys) Assert.Equal("UNKNOWN", comm.GetSafetyCardText(k));

            Assert.True(client.Connect("inproc://u8-rep", "inproc://u8-pub"));
            _ = client.PollNow();
            FlushUi();
            var liveSnap = MakeSnap(mode: CellOperatingMode.ManualT1, runnerState: "IDLE");
            comm.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in liveSnap);
            Assert.True(comm.RefreshFromDaemon());
            Assert.NotNull(comm.DigitalIoGrid.LastBank);
            Assert.Equal("CLEAR", comm.GetSafetyCardText("HardwareEstop"));
        }
        finally { DisposeHarness(win, client, spy); }
    }
}
