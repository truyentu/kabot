using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.LogicalTree;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.Safety;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U9 R3 Safety Zones, Dynamic 3..11 DOF Joint Limits, Structured 6x3 Logbook,
/// Runtime Diagnostics &amp; Support Bundle / DataPlane D1..D10 Suite (M7-01..M7-06,
/// G-POS-10, G-NEG-03, G-NEG-04, G-NEG-10, Unit + Property + >= 10,500 Fuzz + Real-TCP Timing).
/// </summary>
public sealed class CobotSafetyZonesLogbookDiagR3Tests
{
    [ModuleInitializer]
    internal static void EnsureParallelRealTcpThreadPoolHeadroom()
    {
        ThreadPool.GetMinThreads(out int w, out int io);
        if (w < 64 || io < 64) ThreadPool.SetMinThreads(Math.Max(w, 64), Math.Max(io, 64));
    }

    private const string ValidSha256 = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    private sealed class WireSpyTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto?>? BeforeSend { get; set; }
        public IReadOnlyList<(string Type, JsonObject? Payload)> SnapshotRequests() { lock (_gate) return [.. _sent]; }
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

    private sealed class StatefulSafetyBackend
    {
        public ulong ZoneRevision { get; set; } = 1;
        public bool ZoneCorrupt { get; set; }
        public string ZoneVerdict { get; set; } = "CLEAR";
        public int ViolatedZoneId { get; set; }
        public JsonArray CartZones { get; set; } = new();
        public JsonArray AxisZones { get; set; } = new();
        public uint LogbookMask { get; set; } = StructuredLogbookView.FullFilterMask;
        public ulong LogbookRevision { get; set; } = 1;
        public bool LogbookCorrupt { get; set; }
        public ulong LogbookOverrunRejected { get; set; }
        public JsonArray LogbookEntries { get; set; } = new();
        public JsonObject? CustomRtPayload { get; set; }
        public JsonObject? CustomDataPlanePayload { get; set; }
        public JsonArray CallerFrames { get; set; } = new();
        public JsonArray InterruptEntries { get; set; } = new();
        public bool FailExportIo { get; set; }
        public bool FailGetZones { get; set; }
        public bool FailLogbookFilter { get; set; }
        public bool ReturnInvalidZoneAck { get; set; }
        public bool ReturnZeroZoneRev { get; set; }
        public bool ReturnWrongExportType { get; set; }
        public string? OverrideExportBundleId { get; set; }
        public int ExportCount { get; private set; }
        public int ConfigureZonesCount { get; private set; }
        public int ConfigureLogbookCount { get; private set; }

        public IpcEnvelopeDto? Handle(string type, JsonObject? payload)
        {
            if (type == "GET_WORKSPACE_ZONES")
            {
                if (FailGetZones) return Err("IO_ERROR", "zones_read_failed");
                return Ok("WORKSPACE_ZONES_STATE", new JsonObject
                {
                    ["configured"] = true, ["revision"] = ZoneRevision, ["corrupt"] = ZoneCorrupt,
                    ["cartesian_zones"] = JsonNode.Parse(CartZones.ToJsonString()),
                    ["axis_zones"] = JsonNode.Parse(AxisZones.ToJsonString())
                });
            }
            if (type == "GET_MULTISEAM_CAD_ZONE_STATE")
                return Ok("MULTISEAM_CAD_ZONE_STATE", SeedPayload("GET_MULTISEAM_CAD_ZONE_STATE", p =>
                {
                    p["configured"] = true; p["zone_revision"] = ZoneRevision; p["zone_corrupt"] = ZoneCorrupt;
                    p["last_zone_verdict"] = ZoneVerdict; p["last_violated_zone_id"] = ViolatedZoneId;
                    p["cartesian_zone_count"] = ZoneCorrupt ? 0 : CartZones.Count;
                    p["axis_zone_count"] = ZoneCorrupt ? 0 : AxisZones.Count;
                }));
            if (type == "CONFIGURE_WORKSPACE_ZONES")
            {
                ConfigureZonesCount++;
                if (ZoneCorrupt) return Err("IO_ERROR", "corrupt_workspace_zone_registry");
                if (ReturnInvalidZoneAck) return Ok("WRONG_ACK_TYPE", new JsonObject { ["bogus"] = true });
                if (ReturnZeroZoneRev) return Ok("WORKSPACE_ZONES_CONFIGURED", new JsonObject { ["revision"] = 0UL, ["cartesian_count"] = 0, ["axis_count"] = 0 });
                CartZones = JsonNode.Parse((payload?["cartesian_zones"] ?? new JsonArray()).ToJsonString())!.AsArray();
                AxisZones = JsonNode.Parse((payload?["axis_zones"] ?? new JsonArray()).ToJsonString())!.AsArray();
                ZoneRevision++;
                return Ok("WORKSPACE_ZONES_CONFIGURED", new JsonObject
                {
                    ["revision"] = ZoneRevision, ["cartesian_count"] = CartZones.Count, ["axis_count"] = AxisZones.Count
                });
            }
            if (type == "CONFIGURE_LOGBOOK_FILTER")
            {
                ConfigureLogbookCount++;
                if (LogbookCorrupt) return Err("IO_ERROR", "corrupt_structured_logbook");
                if (FailLogbookFilter) return Err("IO_ERROR", "logbook_save_failed");
                ulong m = payload?["enabled_mask"]?.GetValue<ulong>() ?? 0UL;
                if (m > StructuredLogbookView.FullFilterMask) return Err("INVALID_PAYLOAD", "invalid_enabled_mask");
                LogbookMask = (uint)m; LogbookRevision++;
                int pCnt = LogbookEntries.OfType<JsonObject>().Count(o => o["safety_protected"]?.GetValue<bool>() == true);
                return Ok("LOGBOOK_FILTER_CONFIGURED", new JsonObject { ["filter_mask"] = (ulong)LogbookMask, ["total_size"] = LogbookEntries.Count, ["protected_count"] = pCnt, ["revision"] = LogbookRevision });
            }
            if (type == "QUERY_LOGBOOK")
            {
                if (LogbookCorrupt) return Err("PREFLIGHT_FAILED", "LOGBOOK_CORRUPT");
                ulong fm = payload?["filter_mask"]?.GetValue<ulong>() ?? (ulong)LogbookMask;
                var filtered = new JsonArray();
                int protCnt = 0;
                foreach (var n in LogbookEntries)
                {
                    if (n is not JsonObject o) continue;
                    if (o["safety_protected"]?.GetValue<bool>() == true) protCnt++;
                    int ti = Array.IndexOf(StructuredLogbookView.MessageTypes, o["type"]?.GetValue<string>() ?? "STATUS");
                    int ci = Array.IndexOf(StructuredLogbookView.UserClasses, o["user_class"]?.GetValue<string>() ?? "USER");
                    if (ti >= 0 && ci >= 0 && (fm & StructuredLogbookView.BitFor(ti, ci)) != 0UL)
                        filtered.Add(JsonNode.Parse(o.ToJsonString()));
                }
                return Ok("LOGBOOK_ENTRIES", new JsonObject
                {
                    ["total_size"] = LogbookEntries.Count, ["protected_count"] = protCnt,
                    ["filter_mask"] = fm, ["entries"] = filtered
                });
            }
            if (type == "GET_CALLER_STACK" && CallerFrames.Count > 0)
                return Ok("CALLER_STACK", new JsonObject
                {
                    ["program_id"] = "job_weld_01", ["orchestrator_state"] = "IDLE", ["pc"] = 2,
                    ["frames"] = JsonNode.Parse(CallerFrames.ToJsonString())
                });
            if (type == "GET_INTERRUPT_TABLE" && InterruptEntries.Count > 0)
                return Ok("INTERRUPT_TABLE", new JsonObject { ["entries"] = JsonNode.Parse(InterruptEntries.ToJsonString()) });
            if (type == "GET_RT_QUALIFICATION_SNAPSHOT" && CustomRtPayload is not null)
                return Ok("RT_QUALIFICATION_SNAPSHOT", JsonNode.Parse(CustomRtPayload.ToJsonString())!.AsObject());
            if (type == "GET_DATAPLANE_STATE" && CustomDataPlanePayload is not null)
                return Ok("DATAPLANE_STATE", JsonNode.Parse(CustomDataPlanePayload.ToJsonString())!.AsObject());
            if (type == "EXPORT_SUPPORT_BUNDLE")
            {
                ExportCount++;
                if (FailExportIo) return Err("IO_ERROR", "support_bundle_disk_write_failed");
                string bid = payload?["bundle_id"]?.GetValue<string>() ?? "";
                if (!CobotAxisProjection.IsSafeId(bid)) return Err("INVALID_PAYLOAD", "invalid_bundle_id");
                return Ok(ReturnWrongExportType ? "WRONG_EXPORT_ACK" : "SUPPORT_BUNDLE_EXPORTED", new JsonObject
                {
                    ["bundle_id"] = OverrideExportBundleId ?? bid, ["bundle_dir"] = $"/tmp/bundles/{bid}",
                    ["manifest_sha256"] = ValidSha256, ["manifest_verified"] = true, ["file_count"] = 9
                });
            }
            return null;
        }
    }

    private static readonly InMemoryMockTransport SchemaSeed = CreateSchemaSeed();
    private static InMemoryMockTransport CreateSchemaSeed()
    {
        var t = new InMemoryMockTransport();
        t.Connect("inproc://seed-u9-rep", "inproc://seed-u9-pub");
        return t;
    }

    private static JsonObject SeedPayload(string cmd, Action<JsonObject>? patch = null)
    {
        var p = JsonNode.Parse(SchemaSeed.SendRequest(cmd, "seed").Payload.ToJsonString())!.AsObject();
        p["ok"] = true;
        patch?.Invoke(p);
        return p;
    }

    private static IpcEnvelopeDto Ok(string type, JsonObject payload)
    {
        payload["ok"] = true;
        return new(IpcCodec.SchemaV11, type, "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(), payload);
    }

    private static IpcEnvelopeDto Err(string code, string detail = "") =>
        new(IpcCodec.SchemaV11, "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
            new JsonObject { ["ok"] = false, ["error_code"] = code, ["detail"] = detail });

    private static JsonObject MakeLogEntry(ulong seq, string type, string uclass, string code, string mod, string msg, bool prot) => new()
    {
        ["seq"] = seq, ["epoch_ms"] = 1730000000000L + (long)seq, ["kss_timestamp"] = "2026-12-06 10:00:01.000",
        ["type"] = type, ["user_class"] = uclass, ["code"] = code, ["module_name"] = mod,
        ["message"] = msg, ["safety_protected"] = prot
    };

    private static JsonObject MakeLogPayload(params JsonObject[] entries)
    {
        var arr = new JsonArray(); int prot = 0;
        foreach (var e in entries) { if (e["safety_protected"]?.GetValue<bool>() == true) prot++; arr.Add(e); }
        return new JsonObject { ["ok"] = true, ["total_size"] = entries.Length, ["protected_count"] = prot, ["filter_mask"] = (ulong)StructuredLogbookView.FullFilterMask, ["entries"] = arr };
    }

    private static JsonObject MakeSpan(string nodeId = "", uint line = 12) => new()
    {
        ["module_id"] = 1UL, ["line_no"] = (ulong)line, ["col_no"] = 1UL,
        ["dialect"] = "KRL_SRC", ["flags"] = 0UL, ["node_id"] = nodeId
    };

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
    private static void FlushUi() => Dispatcher.UIThread.RunJobs();
    private static SafetyBannerEvaluation SafeEval() => new(SafetyBannerState.SafeReady, "SAFE READY", false, false, "SAFE_READY");
    private static SafetyBannerEvaluation FaultEval(string reason = "ESTOP_ACTIVE") => new(SafetyBannerState.FaultOrEstop, "FAULT", true, false, reason);
    private static SafetyBannerEvaluation OffEval() => new(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "DISCONNECTED");

    private static Wave7CellSplineStateDto MakeWave7(bool userSafClosed = true, string bundleId = "", string sha = "")
    {
        var j = SeedPayload("GET_WAVE7_CELL_SPLINE_STATE", p =>
        {
            p["configured"] = true; p["user_saf_closed"] = userSafClosed;
            p["last_bundle_id"] = bundleId; p["last_bundle_manifest_sha256"] = sha;
        });
        return IpcCodec.TryReadWave7CellSplineState(j)!;
    }

    private static Wave8CellOpsStateDto MakeWave8(bool logCorrupt = false, ulong overrun = 0, uint mask = 0x3FFFF, ulong rev = 1, bool hardRt = false, bool preemptRt = false, string hostOs = "windows-mock")
    {
        var j = SeedPayload("GET_WAVE8_CELL_OPS_STATE", p =>
        {
            p["configured"] = true; p["logbook_corrupt"] = logCorrupt; p["logbook_size"] = 5;
            p["logbook_protected_count"] = 2; p["logbook_evicted_count"] = 1UL;
            p["logbook_overrun_rejected_count"] = overrun; p["logbook_filter_mask"] = (ulong)mask;
            p["logbook_revision"] = rev; p["host_os"] = hostOs;
            p["preempt_rt_detected"] = preemptRt; p["hard_rt_qualified"] = hardRt;
        });
        return IpcCodec.TryReadWave8CellOpsState(j)!;
    }

    private static TelemetrySnapshotV11 MakeSnap(
        int activeJoints = 6, int armDof = 6, ushort kindMask = 0,
        double[]? q11 = null, double[]? qMin11 = null, double[]? qMax11 = null,
        CellOperatingMode mode = CellOperatingMode.ManualT1, string runnerState = "IDLE",
        HmiUserRoleWire role = HmiUserRoleWire.SafetyAdmin, bool arcOn = false,
        Wave7CellSplineStateDto? w7 = null, Wave8CellOpsStateDto? w8 = null,
        ConnectionFreshnessState fresh = ConnectionFreshnessState.ConnectedFresh)
    {
        double[] q = q11 ?? new double[11];
        double[] mn = qMin11 ?? Enumerable.Repeat(-3.0, 11).ToArray();
        double[] mx = qMax11 ?? Enumerable.Repeat(3.0, 11).ToArray();
        var st = new StatusSnapshotDto(true, true, 1.0, runnerState, IpcCodec.ToWireString(mode), "EMPTY", "job_weld_01", 0, 2, 0, 0);
        var bs = new BurstStatusExtensionDto(SourceSpanDto.Empty, "HIDDEN", "IDLE", "GO", true, arcOn, false, !arcOn, false, false, false, false, "", role);
        var io = new IoStateSnapshotDto(true, true, false, false, true, 42, "ACCEPT", 0, false, false);
        var jp = new JointPositionsDto(q.Take(6).ToArray(), new double[6], "torch_1", "base", [620, 0, 810], [0, 0, 0], activeJoints, armDof, kindMask, q, new double[11], mn, mx);
        var wd = new WeldStateSnapshotDto(true, true, "mig_1", arcOn ? "WELDING" : "IDLE", "NONE", "NONE", 0, 12, arcOn, arcOn, false, true, false, false, false, "", "", 1, 5500, 20.5, 170, 14, 0, 0, 0);
        return new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 10, 1000, fresh, mode, st, bs, io, jp, wd, null, w7 ?? MakeWave7(), w8 ?? MakeWave8(), false);
    }

    private static (OmniCoreMainWindow Win, CobotDaemonClient Client, WireSpyTransport Spy, InMemoryMockTransport Mock, StatefulSafetyBackend Backend) CreateHarness(
        HmiUserRole role = HmiUserRole.SafetyAdmin, int activeJoints = 6, int armDof = 6, ushort kindMask = 0)
    {
        var mock = new InMemoryMockTransport(new MockServerOptions { StartConfigured = true, StartHomed = true, ActiveJoints = activeJoints, ArmDof = armDof, JointKindMask11 = kindMask });
        var spy = new WireSpyTransport(mock);
        var backend = new StatefulSafetyBackend();
        spy.BeforeSend = backend.Handle;
        var client = new CobotDaemonClient(spy, staleTimeoutMs: 5000, requestTimeoutMs: 1500);
        Assert.True(client.Connect("inproc://u9-rep", "inproc://u9-pub"));
        if (role == HmiUserRole.SafetyAdmin) Assert.True(client.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin").Ok);
        else if (role == HmiUserRole.Expert) Assert.True(client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
        else Assert.True(client.SwitchUserRole(HmiUserRole.Operator, "").Ok);
        _ = client.PollNow();
        var win = new OmniCoreMainWindow(daemonClient: client);
        win.ShellHost.SetUserRole(role);
        win.SyncNavAccessGates();
        win.Show();
        FlushUi();
        return (win, client, spy, mock, backend);
    }

    [AvaloniaFact]
    public async Task Golden_GPos10_SafetyAdminUnlock_ZonesApply_ChecksumSync_LogbookFilter_SupportBundle()
    {
        var (win, client, spy, _, backend) = CreateHarness(HmiUserRole.SafetyAdmin);
        try
        {
            backend.LogbookEntries = new JsonArray
            {
                MakeLogEntry(1, "ERROR_MSG", "USER", "KSS15001", "node_root", "Safety zone boundary reached", true),
                MakeLogEntry(2, "STATUS", "EXPERT", "KSS00102", "node_root", "Robot homed and ready", false)
            };
            var hub = win.ViewportStage.SafetyHub;
            var zones = hub.ZonesView;
            var logbook = hub.LogbookView;
            var diag = hub.DiagView;

            // M7-01: Default LOCKED read-only, Unlock button >= 120x48 px, Overview synced to HeaderBar checksum
            Assert.False(hub.IsUnlocked);
            Assert.True(hub.UnlockLockButton.MinWidth >= 120 && hub.UnlockLockButton.MinHeight >= 48);
            Assert.False(hub.ApplyButton.IsEnabled);

            win.OpenSafetyOverview();
            FlushUi();
            Assert.True(hub.IsSafetyOverviewVisible);
            string checksumBefore = win.HeaderBar.DisplayedChecksum;
            Assert.NotEqual("---- / ----", checksumBefore);
            Assert.Contains(checksumBefore, hub.DisplayedChecksum);
            Assert.Contains(checksumBefore, hub.DisplayedOverviewText);
            hub.CloseOverview();

            // Unlock via AUTH_SWITCH_USER_ROLE("ADMIN")
            spy.ClearRequests();
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Re-unlock failed: {hub.LastErrorCode} | banner={client.LastSafetyBanner.State} | role={win.ShellHost.CurrentRole}");
            Assert.True(hub.IsUnlocked);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "AUTH_SWITCH_USER_ROLE" && r.Payload?["role"]?.GetValue<string>() == "ADMIN");

            // M7-02: Add 1 Cartesian OBB (INSIDE_STOP) + 1 Axis Zone -> 3D synced -> 2-step Apply
            hub.SelectSection(3);
            Assert.True(zones.AddObbZone());
            Assert.True(zones.AddAxisZone(0));
            Assert.True(zones.HasUnsavedChanges);
            Assert.True(hub.ApplyButton.IsEnabled);
            Assert.True(win.Viewport.SyncedObbCount >= 1);

            hub.PromptApplyZones();
            Assert.True(hub.IsApplyPromptVisible);
            hub.ApplyConfirmCheckBox.IsChecked = true;
            Assert.True(await hub.ApplyZonesWithPromptAsync());
            FlushUi();

            Assert.Equal(1, backend.ConfigureZonesCount);
            Assert.Equal(2UL, zones.ZoneRevision);
            Assert.Equal(2UL, win.ViewportStage.LastSyncedZoneRevision);
            Assert.False(hub.IsUnlocked); // Auto-locked after apply
            Assert.False(zones.HasUnsavedChanges);
            string checksumAfter = win.HeaderBar.DisplayedChecksum;
            Assert.NotEqual(checksumBefore, checksumAfter);
            Assert.Contains(checksumAfter, hub.DisplayedChecksum);

            // Verify CONFIGURE_WORKSPACE_ZONES wire payload matches MultiSeamCadZoneCoordinator.cpp
            var cfgReq = spy.SnapshotRequests().Last(r => r.Type == "CONFIGURE_WORKSPACE_ZONES");
            var czArr = cfgReq.Payload!["cartesian_zones"]!.AsArray();
            var azArr = cfgReq.Payload!["axis_zones"]!.AsArray();
            Assert.Single(czArr);
            Assert.Single(azArr);
            Assert.Equal("INSIDE_STOP", czArr[0]!["mode"]!.GetValue<string>());
            Assert.Equal(3, czArr[0]!["origin_xyz_mm"]!.AsArray().Count);
            Assert.Equal(3, czArr[0]!["origin_rpy_rad"]!.AsArray().Count);
            Assert.Equal(11, azArr[0]!["min_rad"]!.AsArray().Count);
            Assert.Equal(11, azArr[0]!["max_rad"]!.AsArray().Count);

            // M7-04: Structured Logbook 6x3 18-bit filter
            hub.SelectSection(4);
            Assert.True(logbook.RefreshFromDaemon());
            Assert.Equal(2, logbook.Entries.Count);
            Assert.True(logbook.TryToggleFilterCell(5, 0)); // Disable ERROR_MSG / USER (bit 15)
            Assert.Equal(StructuredLogbookView.FullFilterMask ^ (1u << 15), logbook.FilterMask);
            Assert.Single(logbook.Entries);
            Assert.True(logbook.ResetFilter());
            Assert.Equal(StructuredLogbookView.FullFilterMask, logbook.FilterMask);
            Assert.Equal(2, logbook.Entries.Count);

            // M7-06: Support Bundle Export & DataPlane D10 Protected
            Assert.True(win.ShellHost.NavigateTo("cobot/system-info"));
            FlushUi();
            diag.SelectSubTab(2);
            Assert.True(diag.RefreshDataPlane());
            Assert.Equal("D10 SAFETY LOGGING PROTECTED", diag.DisplayedD10Badge);
            Assert.True(diag.ExportSupportBundleButton.MinWidth >= 200 && diag.ExportSupportBundleButton.MinHeight >= 52);
            Assert.True(diag.ExportSupportBundle("bundle_gpos10"));
            Assert.Equal(1, backend.ExportCount);
            Assert.Equal(ValidSha256, diag.LastBundleManifestSha256);
            diag.CopyManifestSha();
            Assert.Equal(ValidSha256, diag.LastCopiedManifestSha256);
        }
        finally { win.Close(); client.Dispose(); }
    }

    [AvaloniaFact]
    public async Task Golden_GNeg04_RoleModeLockout_StayDiscardGuard_ToctouAbort_AndAdr010Jump()
    {
        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.Operator);
        try
        {
            var hub = win.ViewportStage.SafetyHub;
            var zones = hub.ZonesView;
            var logbook = hub.LogbookView;
            var diag = hub.DiagView;

            // Operator blocked from Safety Unlock with 0 AUTH_SWITCH_USER_ROLE RPC
            spy.ClearRequests();
            Assert.False(hub.UnlockLockButton.IsEnabled);
            Assert.False(hub.TryUnlockWithPasscode("kuka_admin"));
            Assert.Equal("INSUFFICIENT_ROLE", hub.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type == "AUTH_SWITCH_USER_ROLE");

            // Upgrade to SafetyAdmin in T1 -> Unlock -> switch to AUTO -> immediate auto-lock
            Assert.True(client.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin").Ok);
            win.ShellHost.SetUserRole(HmiUserRole.SafetyAdmin);
            _ = client.PollNow();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Re-unlock failed: {hub.LastErrorCode} | banner={client.LastSafetyBanner.State} | role={win.ShellHost.CurrentRole}");
            Assert.True(hub.IsUnlocked);

            Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            _ = client.PollNow();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            Assert.False(hub.IsUnlocked);
            Assert.False(hub.UnlockLockButton.IsEnabled);

            // Back to T1, edit a draft zone -> Stay/Discard leave guard (no silent apply!)
            Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            _ = client.PollNow();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Re-unlock failed: {hub.LastErrorCode} | banner={client.LastSafetyBanner.State} | role={win.ShellHost.CurrentRole}");
            Assert.True(zones.AddObbZone());
            bool left = false;
            hub.TryLeaveSafety(() => left = true);
            Assert.True(hub.IsLeavePromptVisible);
            Assert.False(left);
            Click(hub.ActionButtons["st"]); // Stay
            Assert.False(hub.IsLeavePromptVisible);
            Assert.True(zones.HasUnsavedChanges);
            Assert.Equal(0, backend.ConfigureZonesCount);

            // TOCTOU abort: during 2-step confirmation prompt, mode switches to AUTO before approval
            var toctouPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                _ = client.SwitchOperationMode(CellOperatingMode.Auto);
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await hub.ApplyZonesWithPromptAsync(toctouPrompt));
            Assert.Equal("TOCTOU_ABORTED", hub.LastErrorCode);
            Assert.False(hub.IsUnlocked);
            Assert.Equal(0, backend.ConfigureZonesCount);

            // Return to T1 -> Discard & Leave reverts draft cleanly with 0 RPC
            Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            _ = client.PollNow();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            hub.TryLeaveSafety(() => left = true);
            Click(hub.ActionButtons["dl"]); // Discard & Leave
            Assert.True(left);
            Assert.False(zones.HasUnsavedChanges);
            Assert.Empty(zones.CartesianZones);
            Assert.Equal(0, backend.ConfigureZonesCount);

            // ADR-010 Jump to Node (Logbook + Caller Stack): blocked in AUTO/AUT_EXT/Operator, allowed in T1+Expert
            var moveNode = new RobotHmi.Cobot.PolyScope.SkillFlowTreeNode { NodeId = "move_01", Kind = RobotHmi.Cobot.PolyScope.SkillFlowNodeKind.MoveJ, Label = "MoveJ Home" };
            Assert.True(win.PolyScopePanel.TreeModel.InsertNode(moveNode));
            win.PolyScopePanel.RefreshTreeDisplay();
            backend.LogbookEntries = new JsonArray { MakeLogEntry(10, "STATUS", "EXPERT", "KSS010", moveNode.NodeId, $"Executing node_id={moveNode.NodeId}", false) };
            backend.CallerFrames = new JsonArray
            {
                new JsonObject
                {
                    ["routine_name"] = "main_weld", ["block_pc"] = 1UL, ["decl_depth"] = 0UL,
                    ["is_isr"] = false, ["interrupted_burst"] = false, ["span"] = MakeSpan(moveNode.NodeId, 12)
                }
            };
            Assert.True(logbook.RefreshFromDaemon());
            Assert.True(diag.RefreshDiagnostics());
            logbook.SelectIndex(0);

            // Blocked in Operator
            var snapOp = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Operator);
            logbook.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snapOp);
            diag.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snapOp);
            Assert.False(logbook.TryJumpToSelectedNode());
            Assert.Equal("MODE_OR_ROLE_FORBIDDEN_ADR010", logbook.LastErrorCode);
            Assert.False(diag.TryJumpStackFrame(0));
            Assert.Equal("MODE_OR_ROLE_FORBIDDEN_ADR010", diag.LastErrorCode);

            // Blocked in AUTO & AUT_EXT even as Expert
            foreach (var badMode in new[] { CellOperatingMode.Auto, CellOperatingMode.AutExt })
            {
                var sn = MakeSnap(mode: badMode, role: HmiUserRoleWire.Expert);
                logbook.ApplyLiveState(SafeEval(), badMode, HmiUserRole.Expert, true, in sn);
                diag.ApplyLiveState(SafeEval(), badMode, HmiUserRole.Expert, true, in sn);
                Assert.False(logbook.TryJumpToSelectedNode());
                Assert.False(diag.TryJumpStackFrame(0));
            }

            // Allowed in ManualT1 + Expert
            Assert.True(client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            win.ShellHost.SetUserRole(HmiUserRole.Expert);
            _ = client.PollNow();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            var snapOk = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert);
            logbook.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapOk);
            diag.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapOk);
            Assert.True(logbook.TryJumpToSelectedNode());
            Assert.Equal(moveNode.NodeId, win.PolyScopePanel.EditorEngine.SelectedNodeId);
            Assert.True(diag.TryJumpStackFrame(0));
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    [AvaloniaFact]
    public void Golden_GNeg10_LogbookImmutable_NoBypassNoStubs_CorruptOverrun_AndB25Debt01Details()
    {
        var (win, client, _, mock, backend) = CreateHarness(HmiUserRole.SafetyAdmin);
        try
        {
            var hub = win.ViewportStage.SafetyHub;
            var logbook = hub.LogbookView;
            var diag = hub.DiagView;

            // 1) UI Logical-tree audit: 0 Clear All / Delete in Logbook, 0 OVERRIDE_SAFETY / BYPASS_SHIELD / GAP-06 / GAP-09 write controls
            static IEnumerable<Button> AllButtons(ILogical root) => root.GetSelfAndLogicalDescendants().OfType<Button>();
            var forbiddenLogbookLabels = new[] { "Clear", "Delete", "Purge", "Wipe", "Truncate" };
            foreach (var b in AllButtons(logbook).Concat(AllButtons(logbook.SidebarControl)))
            {
                string txt = b.Content?.ToString() ?? "";
                Assert.All(forbiddenLogbookLabels, f => Assert.DoesNotContain(f, txt, StringComparison.OrdinalIgnoreCase));
            }
            var forbiddenSafetyLabels = new[] { "Override Safety", "Bypass Shield", "Create ISR", "Edit ISR", "Edit Kernel" };
            foreach (var b in AllButtons(hub).Concat(AllButtons(diag)).Concat(AllButtons(diag.DiagnosticsSidebarControl)))
            {
                string txt = b.Content?.ToString() ?? "";
                Assert.All(forbiddenSafetyLabels, f => Assert.DoesNotContain(f, txt, StringComparison.OrdinalIgnoreCase));
            }

            // 2) Static source audit across all 4 Safety/*.cs files (relative to AppContext.BaseDirectory, zero hardcoded host paths)
            var dir = new DirectoryInfo(AppContext.BaseDirectory);
            while (dir is not null && !Directory.Exists(Path.Combine(dir.FullName, "src", "RobotHmi.Cobot.App", "Safety"))) dir = dir.Parent;
            Assert.NotNull(dir);
            string safetyDir = Path.Combine(dir!.FullName, "src", "RobotHmi.Cobot.App", "Safety");
            var safetyFiles = Directory.GetFiles(safetyDir, "*.cs");
            Assert.Equal(4, safetyFiles.Length);
            foreach (var f in safetyFiles)
            {
                string src = File.ReadAllText(f);
                Assert.DoesNotContain("OVERRIDE_SAFETY", src, StringComparison.Ordinal);
                Assert.DoesNotContain("BYPASS_SHIELD", src, StringComparison.Ordinal);
                Assert.DoesNotContain("CLEAR_LOGBOOK", src, StringComparison.Ordinal);
                Assert.DoesNotContain("DELETE_LOGBOOK", src, StringComparison.Ordinal);
                Assert.DoesNotContain("SET_INTERRUPT", src, StringComparison.Ordinal);
            }

            // 3a) UserSafClosed == false (independent of LogbookCorrupt) -> USER_SAF_OPEN fail-closed lockout
            var safOpenSnap = MakeSnap(w7: MakeWave7(userSafClosed: false), w8: MakeWave8(logCorrupt: false, overrun: 0));
            var safOpenEval = new SafetyBannerGuard(250).Evaluate(ConnectionFreshnessState.ConnectedFresh, in safOpenSnap, false, true, false);
            Assert.Equal(SafetyBannerState.FaultOrEstop, safOpenEval.State);
            Assert.True(safOpenEval.MotionLocked);
            Assert.Equal("USER_SAF_OPEN", safOpenEval.Reason);
            hub.ApplyLive(safOpenEval, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in safOpenSnap);
            Assert.False(hub.UnlockLockButton.IsEnabled);
            Assert.False(logbook.IsCorruptBannerVisible);
            hub.SelectSection(2);
            Assert.Contains(hub.GetSelfAndLogicalDescendants().OfType<TextBlock>(), tb => (tb.Text ?? "").Contains("$USER_SAF:OPEN!", StringComparison.Ordinal));

            // 3b) LogbookCorrupt == true (independent of UserSafClosed) -> LOGBOOK_CORRUPT fail-closed lockout
            var corruptSnap = MakeSnap(w7: MakeWave7(userSafClosed: true), w8: MakeWave8(logCorrupt: true, overrun: 7));
            var guardEval = new SafetyBannerGuard(250).Evaluate(ConnectionFreshnessState.ConnectedFresh, in corruptSnap, false, true, false);
            Assert.Equal(SafetyBannerState.FaultOrEstop, guardEval.State);
            Assert.True(guardEval.MotionLocked);
            Assert.Equal("LOGBOOK_CORRUPT", guardEval.Reason);
            hub.ApplyLive(guardEval, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in corruptSnap);
            Assert.True(logbook.IsCorruptBannerVisible);
            Assert.True(logbook.IsOverrunBannerVisible);
            Assert.False(logbook.ApplyFilterMask(0x1FFFFu));
            Assert.Equal("LOGBOOK_CORRUPT", logbook.LastErrorCode);

            // 4) Overrun sticky amber warning + B25-DEBT-01 > 240-char More Details audit preservation
            string longAudit = "SAFETY_AUDIT_B25_DEBT_01: " + new string('A', 295) + "_END_MARKER";
            Assert.True(longAudit.Length > 300);
            backend.LogbookEntries = new JsonArray { MakeLogEntry(42, "ERROR_MSG", "EXPERT", "KSS15099", "safety_mod", longAudit, true) };
            var okOvrSnap = MakeSnap(w8: MakeWave8(logCorrupt: false, overrun: 3));
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in okOvrSnap);
            Assert.False(logbook.IsCorruptBannerVisible);
            Assert.True(logbook.IsOverrunBannerVisible);
            Assert.True(logbook.RefreshFromDaemon());
            Assert.Single(logbook.Entries);
            Assert.Equal(longAudit, logbook.Entries[0].Message);
            logbook.SelectIndex(0);
            Assert.True(logbook.ShowDetailsModal());
            Assert.True(logbook.IsDetailsModalVisible);
            Assert.Contains("_END_MARKER", logbook.DetailsMessageBox.Text ?? "");
            Assert.Contains(longAudit, logbook.DetailsMessageBox.Text ?? "");

            // Reject > 1024-char and control-char messages fail-closed
            var tooLong = MakeLogPayload(MakeLogEntry(43, "STATUS", "USER", "K1", "mod_1", new string('X', 1025), false));
            var ctrlChar = MakeLogPayload(MakeLogEntry(44, "STATUS", "USER", "K2", "mod_2", new string('A', 250) + "\x07", false));
            Assert.Null(StructuredLogbookView.TryReadLogbookEntriesCompat(tooLong));
            Assert.Null(StructuredLogbookView.TryReadLogbookEntriesCompat(ctrlChar));
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    [AvaloniaFact]
    public void Unit_M7_02_WorkspaceZones_8Cap_KeypadUnits_3dPickSync_Corrupt_AndAxisTighten()
    {
        var (win, client, _, mock, backend) = CreateHarness(HmiUserRole.SafetyAdmin);
        try
        {
            var hub = win.ViewportStage.SafetyHub;
            var zones = hub.ZonesView;
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Re-unlock failed: {hub.LastErrorCode} | banner={client.LastSafetyBanner.State} | role={win.ShellHost.CurrentRole}");

            // 8 OBB cap + 8 Axis cap
            for (int i = 0; i < 8; i++) Assert.True(zones.AddObbZone());
            Assert.False(zones.AddObbZone()); // 9th rejected
            for (int i = 0; i < 8; i++) Assert.True(zones.AddAxisZone(i % 6));
            Assert.False(zones.AddAxisZone(0)); // 9th rejected
            Assert.Equal(8, zones.CartesianZones.Count);
            Assert.Equal(8, zones.AxisZones.Count);

            // Bidirectional 3D viewport pick sync
            Assert.True(zones.SelectZoneByViewportNodeId("obb:WorkspaceZone:zone_2"));
            Assert.Equal(2, zones.SelectedObbId);
            Assert.False(zones.SelectZoneByViewportNodeId("obb:WorkspaceZone:zone_99"));

            // UP-11 Keypad commit + unit mismatch rejection
            var kpHx = zones.CreateFieldKeypad("hx")!;
            Assert.Equal("mm", kpHx.UnitLabel);
            kpHx.RawInputBox.Text = "240";
            Click(kpHx.ConfirmButton);
            Assert.Equal(240.0, kpHx.ConfirmedValue);
            Assert.True(zones.CommitFieldKeypad("hx", kpHx));
            Assert.Equal(240.0, zones.CartesianZones.First(z => z.Id == 2).V[3], 6);

            var badUnitKp = new TouchNumericKeypadDialog("Bad", "deg", 200, 1, 500);
            badUnitKp.RawInputBox.Text = "200";
            Click(badUnitKp.ConfirmButton);
            Assert.False(zones.CommitFieldKeypad("hx", badUnitKp));

            // Axis zone keypad deg <-> rad conversion via HmiUnits
            zones.SelectZone(true, 0);
            var kpMin = zones.CreateFieldKeypad("amin")!;
            Assert.Equal("deg", kpMin.UnitLabel);
            kpMin.RawInputBox.Text = "-45";
            Click(kpMin.ConfirmButton);
            Assert.True(zones.CommitFieldKeypad("amin", kpMin));
            Assert.Equal(HmiUnits.DegToRad(-45.0), zones.AxisZones[0].MinSi[0], 6);

            // Tighten-only enforcement against kernel [QMin11, QMax11]
            double[] qn = Enumerable.Repeat(-1.0, 11).ToArray(), qx = Enumerable.Repeat(1.0, 11).ToArray();
            double[] wideMin = new double[11], wideMax = new double[11];
            wideMin[0] = -1.5; wideMax[0] = 0.5;
            Assert.False(SafetyZoneValidation.ValidateAndBuildPayload([], [new AxisZoneDraft(1, "INSIDE_PERMITTED", 1, wideMin, wideMax)], 6, qn, qx, out _, out var ec));
            Assert.Equal("AXIS_ZONE_EXCEEDS_SAFETY_CONFIG", ec);

            // ZoneCorrupt lockout (using valid C++ ZoneVerdict "INVALID_CONFIG" so TryReadMultiSeamCadZoneState succeeds!)
            zones.DiscardDrafts();
            backend.ZoneCorrupt = true;
            backend.ZoneVerdict = "INVALID_CONFIG";
            Assert.True(zones.RefreshFromDaemon());
            Assert.True(zones.ZoneCorrupt);
            Assert.True(zones.IsCorruptBannerVisible);
            Assert.False(zones.AddObbZone());
            Assert.False(hub.IsUnlocked); // Auto-locked on ZoneCorrupt!
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    [AvaloniaFact]
    public void Unit_M7_03_JointLimits_Dynamic3To11Dof_MixedUnits_NanUnknown_AndTightenShortcut()
    {
        var (win, client, _, mock, _) = CreateHarness(HmiUserRole.SafetyAdmin);
        try
        {
            var hub = win.ViewportStage.SafetyHub;

            // Dynamic 4, 6, 7, and 9-DOF (6 arm REV + E1 LIN mm, E2 REV deg, E3 LIN mm -> mask 0b0_0101_000000 = 0x140)
            foreach (var (dof, arm, mask) in new (int, int, ushort)[] { (4, 4, 0), (6, 6, 0), (7, 7, 0), (9, 6, 0x140) })
            {
                double[] q = new double[11], mn = new double[11], mx = new double[11];
                for (int i = 0; i < dof; i++) { mn[i] = -2.0; mx[i] = 2.0; q[i] = 0.0; }
                q[0] = 1.95; // 98.75% -> NEAR_LIMIT (<5% margin)
                q[1] = 2.10; // > max -> VIOLATION
                mn[2] = double.NaN; // missing/NaN -> UNKNOWN (never 0.0!)
                var sn = MakeSnap(activeJoints: dof, armDof: arm, kindMask: mask, q11: q, qMin11: mn, qMax11: mx);
                hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in sn);

                Assert.Equal(dof, hub.JointLimitRows.Count);
                Assert.Equal("NEAR_LIMIT", hub.JointLimitRows[0].Status);
                Assert.Equal("VIOLATION", hub.JointLimitRows[1].Status);
                Assert.Equal("UNKNOWN", hub.JointLimitRows[2].BoundsText);
                Assert.Equal("UNKNOWN", hub.JointLimitRows[2].Status);
                Assert.DoesNotContain("0.0", hub.JointLimitRows[2].BoundsText);
                if (dof == 9)
                {
                    Assert.Equal("E1", hub.JointLimitRows[6].Axis);
                    Assert.Equal("LIN(mm)", hub.JointLimitRows[6].Kind);
                    Assert.Contains("mm", hub.JointLimitRows[6].BoundsText);
                    Assert.Equal("E2", hub.JointLimitRows[7].Axis);
                    Assert.Equal("REV(°)", hub.JointLimitRows[7].Kind);
                    Assert.Equal("E3", hub.JointLimitRows[8].Axis);
                    Assert.Equal("LIN(mm)", hub.JointLimitRows[8].Kind);
                }
            }

            // Quick Tighten shortcut jumps to Workspace Zones with pre-tightened Axis Zone
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Re-unlock failed: {hub.LastErrorCode} | banner={client.LastSafetyBanner.State} | role={win.ShellHost.CurrentRole}");
            hub.SelectSection(1);
            var tightenBtn = hub.GetSelfAndLogicalDescendants().OfType<Button>().First(b => b.Name == "TightenAx_0");
            Assert.True(tightenBtn.IsEnabled);
            Click(tightenBtn);
            Assert.Equal(3, hub.ActiveSectionIndex);
            Assert.Single(hub.ZonesView.AxisZones);
            Assert.Equal((ushort)1, hub.ZonesView.AxisZones[0].AxisMask);
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    [AvaloniaFact]
    public void Unit_M7_05_M7_06_DiagRtQualification_DataPlaneDiskFailClosed_AndSidebarDualMount()
    {
        var (win, client, _, mock, backend) = CreateHarness(HmiUserRole.SafetyAdmin);
        try
        {
            var diag = win.ViewportStage.DiagSupportView;

            // M7-05: Windows sim preserves PENDING_LINUX_HW (never falsely says QUALIFIED)
            Assert.True(diag.RefreshDiagnostics());
            Assert.Contains("PENDING_LINUX_HW", diag.DisplayedRtBadge);
            Assert.DoesNotContain("QUALIFIED", diag.DisplayedRtBadge);

            // Linux PREEMPT_RT + HardRtQualified == true -> QUALIFIED [PREEMPT_RT]
            backend.CustomRtPayload = new JsonObject
            {
                ["host_os"] = "linux", ["kernel_release"] = "6.8.0-rt11", ["preempt_rt_detected"] = true,
                ["mlockall_active"] = true, ["rt_priority_active"] = true, ["hard_rt_qualified"] = true,
                ["timing_tier_passed"] = true, ["failure_mask"] = 0UL, ["failure_count"] = 0UL,
                ["total_cycles"] = 60000UL, ["sample_count"] = 60000UL, ["overrun_cycles"] = 0UL,
                ["p50_period_ns"] = 1000000UL, ["p99_period_ns"] = 1004000UL,
                ["p99_jitter_ns"] = 4000UL, ["max_jitter_ns"] = 12000UL, ["p99_work_ns"] = 15000UL, ["max_work_ns"] = 30000UL
            };
            backend.InterruptEntries = new JsonArray
            {
                new JsonObject
                {
                    ["priority"] = 5UL, ["in_pin"] = 12UL, ["edge_val"] = true, ["armed"] = true,
                    ["last_pin_level"] = false, ["decl_depth"] = 0UL, ["isr_subroutine"] = "isr_touch_sense",
                    ["decl_span"] = MakeSpan("", 4)
                }
            };
            Assert.True(diag.RefreshDiagnostics());
            Assert.Equal("RT: QUALIFIED [PREEMPT_RT]", diag.DisplayedRtBadge);
            Assert.Single(diag.LastInterruptTable!);

            // M7-06: DiskProbeValid == false -> DISK: UNKNOWN (never OK!)
            backend.CustomDataPlanePayload = SeedPayload("GET_DATAPLANE_STATE", p =>
            {
                p["configured"] = true; p["session_open"] = false; p["safety_logging_protected"] = true;
                p["disk_probe_valid"] = false; p["disk_usage_pct"] = 0.0;
                p["disk_warning_active"] = false; p["d1_shedding_active"] = false; p["disk_alert"] = "UNKNOWN";
            });
            Assert.True(diag.RefreshDataPlane());
            Assert.Contains("DISK: UNKNOWN", diag.DisplayedDiskStatus);
            Assert.DoesNotContain("(OK)", diag.DisplayedDiskStatus);

            // >= 80% warning + D1 shedding
            backend.CustomDataPlanePayload = SeedPayload("GET_DATAPLANE_STATE", p =>
            {
                p["configured"] = true; p["safety_logging_protected"] = true;
                p["disk_probe_valid"] = true; p["disk_usage_pct"] = 86.5;
                p["disk_warning_active"] = true; p["d1_shedding_active"] = true; p["disk_alert"] = "DISK_WARNING";
            });
            Assert.True(diag.RefreshDataPlane());
            Assert.Contains("DISK_WARNING", diag.DisplayedDiskStatus);
            Assert.True(diag.IsSheddingWarningVisible);

            // EXPORT_SUPPORT_BUNDLE allowed in FAULT_LATCHED, blocked in EXECUTING, invalid ID & IO_ERROR fail-closed
            var faultSnap = MakeSnap(runnerState: "FAULT_LATCHED");
            diag.ApplyLiveState(FaultEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in faultSnap);
            Assert.True(diag.ExportSupportBundleButton.IsEnabled);
            Assert.True(diag.ExportSupportBundle("bundle_fault_01"));
            Assert.False(diag.ExportSupportBundle("../bad_path"));
            Assert.Equal("INVALID_BUNDLE_ID", diag.LastErrorCode);

            backend.FailExportIo = true;
            Assert.False(diag.ExportSupportBundle("bundle_io_err"));
            Assert.Equal("IO_ERROR", diag.LastErrorCode);
            backend.FailExportIo = false;

            var runSnap = MakeSnap(runnerState: "EXECUTING");
            diag.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in runSnap);
            Assert.False(diag.ExportSupportBundleButton.IsEnabled);
            Assert.False(diag.ExportSupportBundle("bundle_while_run"));
            Assert.Equal("BUSY", diag.LastErrorCode);

            // Offline -> RT: UNKNOWN & DISK: UNKNOWN
            var offSnap = MakeSnap(fresh: ConnectionFreshnessState.Disconnected);
            diag.ApplyLiveState(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, false, in offSnap);
            Assert.Equal("RT: UNKNOWN", diag.DisplayedRtBadge);
            Assert.Equal("DISK: UNKNOWN", diag.DisplayedDiskStatus);

            // CI-U1-DEBT-01: Simultaneous main route + right sidebar ST.Logbook & ST.Diagnostics across telemetry ticks (0 parent crash)
            Assert.True(win.ShellHost.NavigateTo("cobot/logbook-safety"));
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Logbook));
            FlushUi();
            Assert.Equal(MultitaskSidebarTab.Logbook, win.ActiveSidebarTab);
            for (int t = 0; t < 3; t++) { win.ApplySafetyBanner(client.LastSafetyBanner); FlushUi(); }
            Assert.Equal(MultitaskSidebarTab.Logbook, win.ActiveSidebarTab);

            Assert.True(win.ShellHost.NavigateTo("cobot/system-info"));
            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Diagnostics));
            FlushUi();
            Assert.Equal(MultitaskSidebarTab.Diagnostics, win.ActiveSidebarTab);
            for (int t = 0; t < 3; t++) { win.ApplySafetyBanner(client.LastSafetyBanner); FlushUi(); }
            Assert.Equal(MultitaskSidebarTab.Diagnostics, win.ActiveSidebarTab);
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    [Fact]
    public void Property_SafetyLockMatrix_Logbook18BitBijection_AndNdofAxisMasks()
    {
        // 1) Exhaustive 6x3 bijection: bits 0..17 unique, union == 0x3FFFF, out-of-range == 0
        uint union = 0u;
        var seen = new HashSet<uint>();
        for (int ti = 0; ti < 6; ti++)
            for (int ci = 0; ci < 3; ci++)
            {
                uint bit = StructuredLogbookView.BitFor(ti, ci);
                Assert.NotEqual(0u, bit);
                Assert.True(seen.Add(bit));
                union |= bit;
            }
        Assert.Equal(18, seen.Count);
        Assert.Equal(StructuredLogbookView.FullFilterMask, union);
        Assert.Equal(0u, StructuredLogbookView.BitFor(-1, 0));
        Assert.Equal(0u, StructuredLogbookView.BitFor(6, 0));
        Assert.Equal(0u, StructuredLogbookView.BitFor(0, 3));
        Assert.True(StructuredLogbookView.IsValidFilterMask(0u));
        Assert.True(StructuredLogbookView.IsValidFilterMask(0x3FFFFu));
        Assert.False(StructuredLogbookView.IsValidFilterMask(0x40000u));

        // 2) N-DOF 3..11 axis mask bounds property
        for (int dof = 3; dof <= 11; dof++)
        {
            double[] mn = Enumerable.Repeat(-1.0, 11).ToArray(), mx = Enumerable.Repeat(1.0, 11).ToArray();
            ushort validMax = (ushort)((1u << dof) - 1u);
            Assert.True(SafetyZoneValidation.ValidateAndBuildPayload([], [new AxisZoneDraft(1, "INSIDE_PERMITTED", validMax, mn, mx)], dof, null, null, out _, out _));
            if (dof < 11)
            {
                ushort badBit = (ushort)(1u << dof);
                Assert.False(SafetyZoneValidation.ValidateAndBuildPayload([], [new AxisZoneDraft(1, "INSIDE_PERMITTED", badBit, mn, mx)], dof, null, null, out _, out var ec));
                Assert.Equal("INVALID_AXIS_MASK", ec);
            }
        }

        // 3) Safety checksum determinism & offline fail-closed
        var sFresh = MakeSnap();
        string c0 = PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in sFresh, 0);
        string c1 = PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in sFresh, 1);
        string c2 = PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in sFresh, 2);
        Assert.NotEqual("---- / ----", c0);
        Assert.Equal(c1, PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in sFresh, 1));
        Assert.NotEqual(c0, c1);
        Assert.NotEqual(c1, c2);
        var sOff = MakeSnap(fresh: ConnectionFreshnessState.Disconnected);
        Assert.Equal("---- / ----", PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in sOff, 5));

        // 4) SafetyZoneValidation.ReadyAdm exhaustive 11-predicate boolean matrix (true ONLY when all 11 invariants hold)
        var baseSnap = MakeSnap();
        Assert.True(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in baseSnap, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        Assert.False(SafetyZoneValidation.ReadyAdm(false, SafeEval(), in baseSnap, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        Assert.False(SafetyZoneValidation.ReadyAdm(true, FaultEval(), in baseSnap, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        var lockedSafe = new SafetyBannerEvaluation(SafetyBannerState.SafeReady, "LOCKED", true, false, "LOCKED");
        Assert.False(SafetyZoneValidation.ReadyAdm(true, lockedSafe, in baseSnap, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        var arcSnap = MakeSnap(arcOn: true);
        Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in arcSnap, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in sOff, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        var unconfStatus = baseSnap with { Status = baseSnap.Status! with { Configured = false } };
        Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in unconfStatus, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        foreach (var badRunner in new[] { "EXECUTING", "FAULT_LATCHED", "PAUSED" })
        {
            var runSnap = MakeSnap(runnerState: badRunner);
            Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in runSnap, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        }
        foreach (var badMode in new[] { CellOperatingMode.Auto, CellOperatingMode.AutExt })
            Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in baseSnap, badMode, HmiUserRole.SafetyAdmin));
        foreach (var badRole in new[] { HmiUserRole.Operator, HmiUserRole.Expert })
            Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in baseSnap, CellOperatingMode.ManualT1, badRole));
        var burstActive = baseSnap with { BurstStatus = baseSnap.BurstStatus! with { OrchestratorState = "RUNNING_BURST" } };
        Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in burstActive, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        var jobActive = baseSnap with { Status = baseSnap.Status! with { JobState = "RUNNING" } };
        Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in jobActive, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
        var postflow = baseSnap with { BurstStatus = baseSnap.BurstStatus! with { PostflowGasActive = true } };
        Assert.False(SafetyZoneValidation.ReadyAdm(true, SafeEval(), in postflow, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin));
    }

    [Fact]
    public void Fuzz_10500_AdversarialZones_LogbookPayloads_Masks_BundleIds_AndUnits()
    {
        var rng = new Random(20261206);
        var sStale = MakeSnap(fresh: ConnectionFreshnessState.StaleTelemetry);
        var sDisc = MakeSnap(fresh: ConnectionFreshnessState.Disconnected);
        double[] mn = new double[11], mx = new double[11], z11 = new double[11], badV = new double[9], badTcp = new double[3], badQ6 = new double[6], badQ2 = new double[2];
        double[] validObb = [0, 0, 0, 50, 50, 50, 0, 0, 0];
        var activeCart = new CartesianZoneDraft[] { new(12, "INSIDE_STOP", true, validObb) };
        int executed = 0;
        for (int i = 0; i < 10_500; i++)
        {
            int lane = i % 5;
            if (lane == 0)
            {
                // Adversarial Cartesian OBB payloads
                int id = (i % 7 == 0) ? 0 : (i % 7 == 1) ? 256 : rng.Next(1, 256);
                string mode = (i % 4 == 0) ? "BYPASS_MODE" : SafetyZoneValidation.AllowedModes[rng.Next(4)];
                double[] v = (i % 5 == 0) ? [double.NaN, 0, 0, 10, 10, 10, 0, 0, 0]
                    : (i % 5 == 1) ? [0, 0, 0, -5, 10, 10, 0, 0, 0]
                    : (i % 5 == 2) ? [2e5, 0, 0, 10, 10, 10, 0, 0, 0]
                    : (i % 5 == 3) ? [0, 0, 0, 10, 10, 10, 181, 0, 0]
                    : [rng.Next(-5000, 5000), rng.Next(-5000, 5000), rng.Next(-5000, 5000), rng.Next(1, 500), rng.Next(1, 500), rng.Next(1, 500), rng.Next(-180, 180), rng.Next(-180, 180), rng.Next(-180, 180)];
                bool ok = SafetyZoneValidation.ValidateAndBuildPayload([new CartesianZoneDraft(id, mode, true, v)], [], 6, null, null, out var pl, out var ec);
                if (ok) { Assert.NotNull(pl); Assert.Empty(ec); } else Assert.NotEmpty(ec);
            }
            else if (lane == 1)
            {
                // Adversarial Axis zones & TryParseZonesResponse
                int dof = rng.Next(1, 14);
                ushort mk = (ushort)rng.Next(0, 4096);
                for (int u = 0; u < 11; u++) { mn[u] = (i % 3 == 0) ? double.PositiveInfinity : rng.NextDouble() * 4 - 2; mx[u] = rng.NextDouble() * 4 - 2; }
                bool ok = SafetyZoneValidation.ValidateAndBuildPayload([], [new AxisZoneDraft(1, "INSIDE_PERMITTED", mk, mn, mx)], dof, null, null, out _, out var ec);
                if (dof is < 3 or > 11 || i % 3 == 0) Assert.False(ok);
                else if (!ok) Assert.NotEmpty(ec);
                _ = SafetyZoneValidation.TryParseZonesResponse(new JsonObject { ["revision"] = (ulong)rng.Next(0, 100), ["corrupt"] = i % 2 == 0, ["cartesian_zones"] = new JsonArray() }, out _, out _, out _, out _);
            }
            else if (lane == 2)
            {
                // Adversarial Logbook filter masks & B25-DEBT-01 compat parser
                uint m = (i % 2 == 0) ? (uint)rng.Next(0, 0x40000) : (uint)(0x40000 + rng.Next(1, 0x100000));
                Assert.Equal(m <= 0x3FFFFu, StructuredLogbookView.IsValidFilterMask(m));
                if (i < 500)
                {
                    string msg = (i % 4) switch { 0 => new string('B', 245 + rng.Next(200)), 1 => new string('C', 1025 + rng.Next(50)), 2 => new string('D', 250) + "\0", _ => "short ok" };
                    var parsed = StructuredLogbookView.TryReadLogbookEntriesCompat(MakeLogPayload(MakeLogEntry((ulong)(i + 1), "STATUS", "USER", "K1", "mod_1", msg, false)));
                    if (i % 4 is 1 or 2) Assert.Null(parsed);
                    else { Assert.NotNull(parsed); Assert.Equal(msg, parsed![0].Message); }
                }
                else
                {
                    int ti = rng.Next(-2, 8), ci = rng.Next(-1, 5);
                    uint bit = StructuredLogbookView.BitFor(ti, ci);
                    Assert.Equal(ti is >= 0 and < 6 && ci is >= 0 and < 3, bit != 0u);
                }
            }
            else if (lane == 3)
            {
                // Adversarial bundle_id & manifest_sha256
                string bid = (i % 4) switch { 0 => "../etc/passwd", 1 => "bad id", 2 => new string('z', 65 + rng.Next(20)), _ => $"bundle_{i}" };
                Assert.Equal(i % 4 == 3, CobotAxisProjection.IsSafeId(bid));
                string sha = (i % 3) switch { 0 => ValidSha256, 1 => ValidSha256[..63], _ => new string('g', 64) };
                Assert.Equal(i % 3 == 0, DataFlywheelFormatter.IsValidSha256(sha));
            }
            else
            {
                // Adversarial HmiUnits roundtrip, Safety Checksum fail-closed, AND EvaluateLivePreview NaN/Infinity fail-closed parity
                double deg = (rng.NextDouble() - 0.5) * 720.0;
                Assert.Equal(deg, HmiUnits.RadToDeg(HmiUnits.DegToRad(deg)), 9);
                double mm = (rng.NextDouble() - 0.5) * 10000.0;
                Assert.Equal(mm, HmiUnits.MetersToMm(HmiUnits.MmToMeters(mm)), 6);
                Assert.Equal("---- / ----", i % 2 == 0 ? PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in sStale, i) : PolyScopeXHeaderBar.ComputeSafetyChecksumHex(in sDisc, i));

                double badVal = (i % 3 == 0) ? double.NaN : (i % 3 == 1 ? double.PositiveInfinity : double.NegativeInfinity);
                int sub = (i / 5) % 4;
                if (sub == 0)
                {
                    badV[0] = 0; badV[1] = 0; badV[2] = 0; badV[3] = 100; badV[4] = 100; badV[5] = 100; badV[6] = 0; badV[7] = 0; badV[8] = 0;
                    int idx = rng.Next(9);
                    badV[idx] = (i % 2 == 0) ? badVal : 0.0;
                    if (!double.IsFinite(badV[idx]) || (idx is >= 3 and <= 5 && badV[idx] <= 0))
                        Assert.Equal(("INVALID_CONFIG", 11), SafetyZoneValidation.EvaluateLivePreview([new(11, "INSIDE_STOP", true, badV)], [], badTcp, null, 6));
                }
                else if (sub == 1)
                {
                    badTcp[0] = badVal; badTcp[1] = 0; badTcp[2] = 0;
                    Assert.Equal(("INVALID_INPUT", 12), SafetyZoneValidation.EvaluateLivePreview(activeCart, [], i % 2 == 0 ? badTcp : null, null, 6));
                }
                else if (sub == 2)
                {
                    mn[0] = (i % 2 == 0) ? badVal : 1.0; mx[0] = 1.0;
                    Assert.Equal(("INVALID_CONFIG", 13), SafetyZoneValidation.EvaluateLivePreview([], [new(13, "INSIDE_PERMITTED", 1, mn, mx)], null, z11, 6));
                }
                else
                {
                    mn[0] = -1.0; mx[0] = 1.0; badQ6[0] = badVal;
                    Assert.Equal(("INVALID_INPUT", 14), SafetyZoneValidation.EvaluateLivePreview([], [new(14, "INSIDE_PERMITTED", 1, mn, mx)], null, i % 2 == 0 ? badQ6 : badQ2, 6));
                }
            }
            executed++;
        }
        Assert.Equal(10_500, executed);
    }

    [AvaloniaFact]
    public async Task Timing_GNeg03_RealTcpZmtp_EstopWhileStale_AutoLockUnder50Ms_AndF058Under250Ms()
    {
        // Real TCP ZmtpMockServer: StaleTelemetry <= 250 ms -> auto-lock < 50 ms -> SendEmergencyStopWhileStale < 50 ms -> SuddenDisconnect F058 <= 250 ms
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 20));
        mock.Start();
        using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
        Assert.True(client.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin").Ok);
        _ = client.PollNow();

        var win = new OmniCoreMainWindow(daemonClient: client);
        try
        {
            win.ShellHost.SetUserRole(HmiUserRole.SafetyAdmin);
            win.Show();
            FlushUi();
            if (!client.IsConnected || client.LastSafetyBanner.State != SafetyBannerState.SafeReady)
                _ = client.PollNow();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            var hub = win.ViewportStage.SafetyHub;
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Unlock failed: {hub.LastErrorCode} | banner={client.LastSafetyBanner.State} | role={win.ShellHost.CurrentRole}");
            Assert.True(hub.IsUnlocked);

            // Warmup all 3 emergency-stop TCP paths before timing; capture StaleTelemetry reaction directly in SafetyBannerChanged (no UI-dispatcher Task.Delay skew)
            _ = client.SendCommand("WELD_ARC_STOP");
            _ = client.SendCommand("STOP_JOB");
            _ = client.SendCommand("JOG_STOP");
            using var staleEvt = new ManualResetEventSlim(false);
            var staleSw = new Stopwatch();
            double staleMs = -1;
            EventHandler<SafetyBannerEvaluation> onBan = (_, e) =>
            {
                if (e.State == SafetyBannerState.StaleTelemetry && !staleEvt.IsSet)
                {
                    staleMs = staleSw.Elapsed.TotalMilliseconds;
                    staleEvt.Set();
                }
            };
            client.SafetyBannerChanged += onBan;
            Task blockedTask;
            try
            {
                mock.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 600);
                staleSw.Start();
                blockedTask = Task.Run(() => { _ = client.SendCommand("GET_DATAPLANE_STATE"); });
                Assert.True(staleEvt.Wait(450), "Watchdog did not transition to StaleTelemetry within 450 ms");
            }
            finally { client.SafetyBannerChanged -= onBan; }
            Assert.Equal(SafetyBannerState.StaleTelemetry, client.LastSafetyBanner.State);
            Assert.True(staleMs <= 250.0, $"StaleTelemetry lockout took {staleMs:F2} ms > 250 ms");

            FlushUi();
            var staleLockSw = Stopwatch.StartNew();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            staleLockSw.Stop();
            Assert.False(hub.IsUnlocked);
            Assert.True(staleLockSw.Elapsed.TotalMilliseconds < 50.0, $"Stale auto-lock took {staleLockSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // Non-emergency command blocked while stale; clear mock freeze while client is STILL in StaleTelemetry banner -> SendEmergencyStopWhileStale < 50 ms!
            mock.Faults.Clear();
            await blockedTask;
            Assert.Equal(SafetyBannerState.StaleTelemetry, client.LastSafetyBanner.State);
            Assert.False(client.SendCommand("CONFIGURE_WORKSPACE_ZONES", new JsonObject()).Ok);
            var estopSw = Stopwatch.StartNew();
            var arcStop = client.SendCommand("WELD_ARC_STOP");
            var stopJob = client.SendCommand("STOP_JOB");
            var jogStop = client.SendCommand("JOG_STOP");
            estopSw.Stop();
            Assert.True(stopJob.Ok && arcStop.Ok && jogStop.Ok, $"stopJob={stopJob.Ok}:{stopJob.ErrorCode} arc={arcStop.Ok}:{arcStop.ErrorCode} jog={jogStop.Ok}:{jogStop.ErrorCode}");
            Assert.True(estopSw.Elapsed.TotalMilliseconds < 50.0, $"SendEmergencyStopWhileStale took {estopSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");

            // Reconnect fresh -> unlock -> SuddenDisconnect -> F058 <= 250 ms AND SafetyHub auto-lock < 50 ms
            Assert.True(client.Connect(mock.RepEndpoint, mock.PubEndpoint));
            Assert.True(client.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin").Ok);
            _ = client.PollNow();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Re-unlock failed: {hub.LastErrorCode} | banner={client.LastSafetyBanner.State} | role={win.ShellHost.CurrentRole}");
            Assert.True(hub.IsUnlocked);

            var f058Sw = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            _ = client.PollNow();
            f058Sw.Stop();
            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(f058Sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 disconnect took {f058Sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");

            FlushUi();
            var lockSw = Stopwatch.StartNew();
            win.ApplySafetyBanner(client.LastSafetyBanner);
            FlushUi();
            lockSw.Stop();
            Assert.False(hub.IsUnlocked);
            Assert.True(lockSw.Elapsed.TotalMilliseconds < 50.0, $"SafetyHub auto-lock took {lockSw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");
            Assert.Equal("---- / ----", win.HeaderBar.DisplayedChecksum);
            Assert.Equal("RT: UNKNOWN", win.ViewportStage.DiagSupportView.DisplayedRtBadge);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public async Task Regression_AuditFixes_InMemoryRoundtrip_FailClosedParse_LivePrecheck_Toctou_Rollback_AndStableJointUi()
    {
        // 1) In-memory ValidateAndBuildPayload -> TryParseZonesResponse roundtrip (CLR int id/axis_mask + CheckFlangeAndWrist=false + sub-mm half-extents)
        double[] axMn = new double[11], axMx = new double[11];
        axMn[0] = -1.2; axMx[0] = 1.2; axMn[2] = -0.5; axMx[2] = 0.5;
        var inCart = new List<CartesianZoneDraft> { new(3, "OUTSIDE_STOP", false, [100, -50, 200, 0.5, 120, 80, 0, 0, 90]) };
        var inAxis = new List<AxisZoneDraft> { new(4, "INSIDE_PERMITTED", 0x05, axMn, axMx) };
        Assert.True(SafetyZoneValidation.ValidateAndBuildPayload(inCart, inAxis, 6, null, null, out var builtPl, out var ec));
        Assert.Empty(ec);
        builtPl!["revision"] = 7; // CLR int!
        builtPl["corrupt"] = false;
        Assert.True(SafetyZoneValidation.TryParseZonesResponse(builtPl, out var rtCart, out var rtAxis, out ulong rtRev, out bool rtCor));
        Assert.Equal(7UL, rtRev);
        Assert.False(rtCor);
        Assert.Single(rtCart);
        Assert.Equal(3, rtCart[0].Id);
        Assert.False(rtCart[0].CheckFlangeAndWrist);
        Assert.Equal(0.5, rtCart[0].V[3], 6); // Preserved sub-mm half-extent, not distorted to 1.0!
        Assert.Single(rtAxis);
        Assert.Equal(4, rtAxis[0].Id);
        Assert.Equal((ushort)0x05, rtAxis[0].AxisMask);

        // 2) Fail-closed TryParseZonesResponse rejects malformed cartesian_zones / axis_zones (never swallows exception & returns true!)
        Assert.False(SafetyZoneValidation.TryParseZonesResponse(new JsonObject { ["ok"] = false, ["cartesian_zones"] = new JsonArray() }, out _, out _, out _, out _));
        Assert.False(SafetyZoneValidation.TryParseZonesResponse(new JsonObject { ["cartesian_zones"] = new JsonArray { new JsonObject { ["id"] = 1, ["mode"] = "BAD_MODE" } } }, out _, out _, out _, out _));
        Assert.False(SafetyZoneValidation.TryParseZonesResponse(new JsonObject { ["axis_zones"] = new JsonArray { new JsonObject { ["id"] = 1, ["mode"] = "INSIDE_STOP", ["axis_mask"] = 1, ["min_rad"] = new JsonArray(1), ["max_rad"] = new JsonArray(2) } } }, out _, out _, out _, out _));
        static JsonArray J11(double v) => new(Enumerable.Range(0, 11).Select(_ => (JsonNode?)JsonValue.Create(v)).ToArray());
        Assert.False(SafetyZoneValidation.TryParseZonesResponse(new JsonObject { ["axis_zones"] = new JsonArray {
            new JsonObject { ["id"] = 1, ["mode"] = "INSIDE_STOP", ["axis_mask"] = 1, ["min_rad"] = J11(-1.0), ["max_rad"] = J11(1.0) },
            new JsonObject { ["id"] = 1, ["mode"] = "OUTSIDE_STOP", ["axis_mask"] = 1, ["min_rad"] = J11(-1.0), ["max_rad"] = J11(1.0) }
        } }, out _, out _, out _, out _)); // duplicate axis zone ID

        // 3) Exact C++ rotated-OBB & Axis live pre-check math
        var rotObb = new List<CartesianZoneDraft> { new(2, "INSIDE_STOP", true, [500, 0, 500, 50, 200, 100, 0, 0, 90]) }; // 90 deg yaw: local X=world Y, local Y=-world X -> world extent X=+-200, Y=+-50
        Assert.Equal(("CARTESIAN_ZONE_VIOLATION", 2), SafetyZoneValidation.EvaluateLivePreview(rotObb, [], [650, 0, 500], null, 6)); // inside rotated (dx=150 <= 200)
        Assert.Equal(("CLEAR", 0), SafetyZoneValidation.EvaluateLivePreview(rotObb, [], [500, 120, 500], null, 6)); // outside rotated (dy=120 > 50)
        var permObb = new List<CartesianZoneDraft> { new(5, "INSIDE_PERMITTED", true, [0, 0, 0, 100, 100, 100, 0, 0, 0]) };
        Assert.Equal(("CARTESIAN_ZONE_VIOLATION", 5), SafetyZoneValidation.EvaluateLivePreview(permObb, [], [620, 0, 810], null, 6));
        double[] qLive = [0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        var axStop = new List<AxisZoneDraft> { new(7, "INSIDE_STOP", 1, [-1.0,0,0,0,0,0,0,0,0,0,0], [1.0,0,0,0,0,0,0,0,0,0,0]) };
        Assert.Equal(("AXIS_ZONE_VIOLATION", 7), SafetyZoneValidation.EvaluateLivePreview([], axStop, null, qLive, 6));

        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.SafetyAdmin);
        try
        {
            var hub = win.ViewportStage.SafetyHub;
            var zones = hub.ZonesView;
            var logbook = hub.LogbookView;
            var diag = hub.DiagView;

            // 4) Live TCP violation pre-check on draft OBB BEFORE clicking Apply
            var snapLive = MakeSnap(); // TCP=[620, 0, 810]
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in snapLive);
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"));
            Assert.True(zones.AddObbZone(new(1, "INSIDE_STOP", true, [620, 0, 810, 100, 100, 100, 0, 0, 0])));
            Assert.Equal("CARTESIAN_ZONE_VIOLATION", zones.LivePreviewVerdict);
            Assert.Equal(1, zones.LivePreviewViolatedZoneId);
            Assert.True(zones.IsViolationBannerVisible);
            Assert.Contains("CARTESIAN_ZONE_VIOLATION", zones.DisplayedViolationText);

            // 5) SetAxisIndex(1) initializes valid tightened bounds on J2 (not [0,0]) so ValidateAndBuildPayload passes!
            Assert.True(zones.AddAxisZone(0));
            Assert.True(zones.SetAxisIndex(1));
            Assert.True(zones.AxisZones[0].MinSi[1] < zones.AxisZones[0].MaxSi[1]);
            Assert.True(zones.TryBuildApplyPayload(out _, out var axEc), $"Expected valid payload after SetAxisIndex(1), got {axEc}");

            // 6) ZoneCorrupt blocks TryUnlockWithPasscode (0 AUTH RPC) and recovers cleanly when cleared!
            zones.DiscardDrafts();
            backend.ZoneCorrupt = true;
            backend.ZoneVerdict = "INVALID_CONFIG";
            Assert.True(zones.RefreshFromDaemon());
            Assert.False(hub.IsUnlocked);
            spy.ClearRequests();
            Assert.False(hub.TryUnlockWithPasscode("kuka_admin"));
            Assert.Equal("CORRUPT_WORKSPACE_ZONE_REGISTRY", hub.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type == "AUTH_SWITCH_USER_ROLE");
            backend.ZoneCorrupt = false;
            backend.ZoneVerdict = "CLEAR";
            Assert.True(zones.RefreshFromDaemon());
            Assert.False(zones.ZoneCorrupt);
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"));

            // 7) ArcOn == true blocks Unlock & auto-locks
            var snapArc = MakeSnap(arcOn: true);
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in snapArc);
            Assert.False(hub.IsUnlocked);
            Assert.False(hub.TryUnlockWithPasscode("kuka_admin"));
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in snapLive);
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"));

            // 8) Malformed CONFIGURE_WORKSPACE_ZONES ack fails closed (INVALID_ZONE_ACK)
            Assert.True(zones.AddObbZone(new(2, "INSIDE_STOP", true, [0, 0, 0, 50, 50, 50, 0, 0, 0])));
            hub.PromptApplyZones();
            hub.ApplyConfirmCheckBox.IsChecked = true;
            backend.ReturnInvalidZoneAck = true;
            Assert.False(await hub.ApplyZonesWithPromptAsync());
            Assert.Equal("INVALID_ZONE_ACK", hub.LastErrorCode);
            backend.ReturnInvalidZoneAck = false;

            // 9) M7-03 RebuildJ keeps TightenAx_0 button instance stable across telemetry ticks (zero 25Hz click-swallowing)
            hub.SelectSection(1);
            var btnBefore = hub.GetSelfAndLogicalDescendants().OfType<Button>().First(b => b.Name == "TightenAx_0");
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in snapLive);
            var btnAfter = hub.GetSelfAndLogicalDescendants().OfType<Button>().First(b => b.Name == "TightenAx_0");
            Assert.Same(btnBefore, btnAfter);

            // 10) StructuredLogbookView.ApplyFilterMask rolls back FilterMask on RPC failure & rejects offline
            uint beforeMask = logbook.FilterMask;
            backend.FailLogbookFilter = true;
            Assert.False(logbook.ApplyFilterMask(beforeMask ^ 1u));
            Assert.Equal(beforeMask, logbook.FilterMask);
            Assert.Equal("IO_ERROR", logbook.LastErrorCode);
            backend.FailLogbookFilter = false;

            // 11) RuntimeDiagAndSupportView: TryJumpStackFrame for non-existent node does NOT switch main tab; disconnect clears bundle SHA!
            win.SelectMainTab(PolyScopeMainTab.Application);
            backend.CallerFrames = new JsonArray
            {
                new JsonObject
                {
                    ["routine_name"] = "sub_missing", ["block_pc"] = 3UL, ["decl_depth"] = 1UL,
                    ["is_isr"] = false, ["interrupted_burst"] = false, ["span"] = MakeSpan("nonexistent_node_id", 99)
                }
            };
            Assert.True(diag.RefreshDiagnostics());
            Assert.False(diag.TryJumpStackFrame(0));
            Assert.Equal("NO_MATCHING_NODE", diag.LastErrorCode);
            Assert.Equal(PolyScopeMainTab.Application, win.ActiveMainTab);

            Assert.True(diag.ExportSupportBundle("bundle_disc_chk"));
            Assert.Equal(ValidSha256, diag.LastBundleManifestSha256);
            // 12) DiskAlert == "UNKNOWN" with DiskProbeValid == true stays fail-closed "DISK: UNKNOWN"
            backend.CustomDataPlanePayload = SeedPayload("GET_DATAPLANE_STATE", p => { p["disk_probe_valid"] = true; p["disk_alert"] = "UNKNOWN"; p["disk_usage_pct"] = 12.0; p["d1_shedding_active"] = false; });
            Assert.True(diag.RefreshDataPlane());
            Assert.Contains("DISK: UNKNOWN", diag.DisplayedDiskStatus);
            backend.CustomDataPlanePayload = null;
            // 13) Disconnect clears zones, revision, bundle SHA, and rejects offline logbook filter mutation
            var offSnap = MakeSnap(fresh: ConnectionFreshnessState.Disconnected);
            hub.ApplyLive(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, false, in offSnap);
            Assert.Equal(0UL, zones.ZoneRevision);
            Assert.Empty(zones.CartesianZones);
            Assert.Equal("", diag.LastBundleId);
            Assert.Equal("", diag.LastBundleManifestSha256);
            Assert.False(diag.CopyManifestShaButton.IsEnabled);
            Assert.False(logbook.ApplyFilterMask(0x1u));
            Assert.Equal("DISCONNECTED", logbook.LastErrorCode);
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    [AvaloniaFact]
    public async Task Regression_Round2ReviewFixes_AllMajorsAndMinors()
    {
        // A) MAJOR-4: EvaluateLivePreview fail-closed NaN/Infinity/bounds/input parity with WorkspaceZoneMonitor.cpp
        Assert.Equal(("INVALID_CONFIG", 1), SafetyZoneValidation.EvaluateLivePreview([new(1, "INSIDE_STOP", true, [double.NaN, 0, 0, 50, 50, 50, 0, 0, 0])], [], [0, 0, 0], null, 6));
        Assert.Equal(("INVALID_CONFIG", 2), SafetyZoneValidation.EvaluateLivePreview([new(2, "INSIDE_STOP", true, [0, 0, 0, 0, 50, 50, 0, 0, 0])], [], [0, 0, 0], null, 6));
        Assert.Equal(("INVALID_INPUT", 3), SafetyZoneValidation.EvaluateLivePreview([new(3, "INSIDE_STOP", true, [0, 0, 0, 50, 50, 50, 0, 0, 0])], [], null, null, 6));
        Assert.Equal(("INVALID_INPUT", 4), SafetyZoneValidation.EvaluateLivePreview([new(4, "INSIDE_STOP", true, [0, 0, 0, 50, 50, 50, 0, 0, 0])], [], [double.PositiveInfinity, 0, 0], null, 6));
        Assert.Equal(("CLEAR", 0), SafetyZoneValidation.EvaluateLivePreview([new(5, "DISABLED", true, [double.NaN, 0, 0, 0, 0, 0, 0, 0, 0])], [], null, null, 6));
        double[] badMn = new double[11], badMx = new double[11]; badMn[0] = 0.5; badMx[0] = 0.5;
        Assert.Equal(("INVALID_CONFIG", 6), SafetyZoneValidation.EvaluateLivePreview([], [new(6, "INSIDE_STOP", 0, badMn, badMx)], null, new double[11], 6));
        Assert.Equal(("INVALID_CONFIG", 7), SafetyZoneValidation.EvaluateLivePreview([], [new(7, "INSIDE_STOP", 1, badMn, badMx)], null, new double[11], 6));
        Assert.Equal(("INVALID_CONFIG", 8), SafetyZoneValidation.EvaluateLivePreview([], [new(8, "INSIDE_STOP", 1 << 6, Enumerable.Repeat(-1.0, 11).ToArray(), Enumerable.Repeat(1.0, 11).ToArray())], null, new double[11], 6));
        double[] okMn = Enumerable.Repeat(-1.0, 11).ToArray(), okMx = Enumerable.Repeat(1.0, 11).ToArray();
        Assert.Equal(("INVALID_INPUT", 9), SafetyZoneValidation.EvaluateLivePreview([], [new(9, "INSIDE_PERMITTED", 1, okMn, okMx)], null, null, 6));
        Assert.Equal(("INVALID_INPUT", 10), SafetyZoneValidation.EvaluateLivePreview([], [new(10, "INSIDE_PERMITTED", 1, okMn, okMx)], null, [double.NaN, 0, 0, 0, 0, 0], 6));
        Assert.Equal(("INVALID_INPUT", 11), SafetyZoneValidation.EvaluateLivePreview([], [new(11, "INSIDE_PERMITTED", 1, okMn, okMx)], null, [0, 0], 6));
        // MINOR: ValidateAndBuildPayload allows half-extent >= 0 when DISABLED, rejects <= 0 when active
        Assert.True(SafetyZoneValidation.ValidateAndBuildPayload([new(1, "DISABLED", true, [0, 0, 0, 0, 0, 0, 0, 0, 0])], [], 6, null, null, out _, out _));
        Assert.False(SafetyZoneValidation.ValidateAndBuildPayload([new(1, "INSIDE_STOP", true, [0, 0, 0, 0, 10, 10, 0, 0, 0])], [], 6, null, null, out _, out var obbEc));
        Assert.Equal("INVALID_OBB_BOUNDS", obbEc);

        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.SafetyAdmin);
        try
        {
            var hub = win.ViewportStage.SafetyHub;
            var zones = hub.ZonesView;
            var logbook = hub.LogbookView;
            var diag = hub.DiagView;

            // B) MAJOR-1a: r.Json == null preserves pre-loaded 3D OBBs & does NOT advance _rv / _zRev / Checksum; next poll retries!
            string preloadedObb = SafetyZoneValidation.BuildViewportJson([new(9, "INSIDE_STOP", true, [300, 0, 400, 80, 80, 80, 0, 0, 0])]);
            Assert.True(win.ViewportStage.SyncWorkspaceZonesFromJson(preloadedObb));
            Assert.Equal(1, win.Viewport.SyncedObbCount);
            string ckBeforeFail = win.HeaderBar.DisplayedChecksum;
            backend.ZoneRevision = 5;
            backend.FailGetZones = true;
            Assert.True(zones.RefreshFromDaemon());
            Assert.Equal(1, win.Viewport.SyncedObbCount); // Never wiped with "[]"!
            Assert.Equal(0UL, zones.ZoneRevision);
            Assert.Equal(0UL, win.ViewportStage.LastSyncedZoneRevision);
            Assert.Equal(ckBeforeFail, win.HeaderBar.DisplayedChecksum);
            // Retry succeeds once GET_WORKSPACE_ZONES recovers
            backend.FailGetZones = false;
            backend.CartZones = new JsonArray { JsonNode.Parse(preloadedObb)!.AsArray()[0]!.DeepClone() };
            Assert.True(zones.RefreshFromDaemon());
            FlushUi();
            Assert.Equal(5UL, zones.ZoneRevision);
            Assert.Equal(5UL, win.ViewportStage.LastSyncedZoneRevision);
            Assert.NotEqual(ckBeforeFail, win.HeaderBar.DisplayedChecksum);

            // C) MAJOR-1b: _zGen discards stale background poll (rev 5) started via Viewport3DHudOverlay.OnTabShown after rev 6 applied!
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Unlock before C failed: {hub.LastErrorCode}");
            using var enteredBg = new ManualResetEventSlim(false);
            using var releaseBg = new ManualResetEventSlim(false);
            bool interceptOnce = true;
            var origBefore = spy.BeforeSend;
            spy.BeforeSend = (type, payload) =>
            {
                if (type == "GET_WORKSPACE_ZONES" && interceptOnce)
                {
                    interceptOnce = false;
                    var staleResp = backend.Handle(type, payload); // captures rev 5 snapshot
                    enteredBg.Set();
                    releaseBg.Wait(3000);
                    return staleResp;
                }
                return origBefore?.Invoke(type, payload);
            };
            win.ViewportStage.OnTabShown(); // triggers unified PollZonesBg(true) under _zGen
            Assert.True(enteredBg.Wait(2000), "Background zone poll did not start");
            Assert.True(zones.AddObbZone(new(2, "OUTSIDE_STOP", true, [0, 0, 500, 300, 300, 300, 0, 0, 0])), "AddObbZone in C failed");
            zones.MarkApplied(6UL); // increments _zGen -> invalidates in-flight rev 5 BG poll!
            releaseBg.Set();
            await Task.Delay(80);
            FlushUi();
            spy.BeforeSend = origBefore;
            Assert.Equal(6UL, zones.ZoneRevision);
            Assert.Equal(6UL, win.ViewportStage.LastSyncedZoneRevision);
            Assert.Equal(2, zones.CartesianZones.Count);

            // D) MAJOR-2a: Bait-and-switch 2-step Apply cancel + revision==0 rejection + failed Apply cleanup (never stuck!)
            Assert.True(zones.AddObbZone(new(3, "INSIDE_STOP", true, [100, 100, 100, 50, 50, 50, 0, 0, 0])), "AddObbZone in D failed");
            hub.PromptApplyZones();
            Assert.True(hub.IsApplyPromptVisible, "PromptApplyZones did not show prompt");
            hub.ApplyConfirmCheckBox.IsChecked = true;
            Assert.True(hub.ActionButtons["ca"].IsEnabled, "Execute Apply should be enabled when checked");
            // Mutate draft after confirming checkbox -> MUST cancel Apply prompt immediately!
            Assert.True(zones.SetField("hx", 180.0), "SetField hx failed");
            Assert.False(hub.IsApplyPromptVisible);
            Assert.False(hub.ApplyConfirmCheckBox.IsChecked == true);
            Assert.False(hub.ActionButtons["ca"].IsEnabled);
            int cfgBefore = backend.ConfigureZonesCount;
            Assert.False(await hub.ApplyZonesWithPromptAsync());
            Assert.Equal("APPLY_BLOCKED", hub.LastErrorCode);
            Assert.Equal(cfgBefore, backend.ConfigureZonesCount);

            // Reject revision == 0 ack AND clean up prompt so Execute Apply never gets stuck!
            hub.PromptApplyZones();
            hub.ApplyConfirmCheckBox.IsChecked = true;
            backend.ReturnZeroZoneRev = true;
            Assert.False(await hub.ApplyZonesWithPromptAsync());
            Assert.Equal("INVALID_ZONE_ACK", hub.LastErrorCode);
            Assert.False(hub.IsApplyPromptVisible);
            Assert.False(hub.ApplyConfirmCheckBox.IsChecked == true);
            Assert.True(hub.ApplyButton.IsEnabled, "Apply button stuck disabled after failed Apply");
            backend.ReturnZeroZoneRev = false;

            // E) MAJOR-2b: Same-rev ZoneCorrupt auto-lock + defense-in-depth SetField / OkSel / SyncEd lockout
            zones.DiscardDrafts();
            backend.ZoneRevision = 6; // UNCHANGED rev!
            backend.ZoneCorrupt = true;
            Assert.True(zones.RefreshFromDaemon(), "RefreshFromDaemon in E failed");
            Assert.False(hub.IsUnlocked);
            Assert.True(zones.ZoneCorrupt);
            Assert.False(zones.SetField("hx", 140.0));
            Assert.False(zones.RemoveZone(false));
            Assert.False(zones.FieldButtons["hx"].IsEnabled);
            backend.ZoneCorrupt = false;
            Assert.True(zones.RefreshFromDaemon(), "RefreshFromDaemon recovery in E failed");

            // F) MAJOR-2c: Open passcode prompt wiped on AUTO / Operator / Disconnect / ZoneCorrupt
            foreach (var scenario in new[] { "AUTO", "OPERATOR", "CORRUPT", "DISCONNECT" })
            {
                var freshSnap = MakeSnap();
                hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in freshSnap);
                Click(hub.UnlockLockButton);
                Assert.True(hub.IsPasscodePromptVisible, $"Passcode prompt did not open for {scenario}");
                hub.UnlockPasscodeBox.Text = "secret_pin";
                if (scenario == "AUTO")
                {
                    var sn = MakeSnap(mode: CellOperatingMode.Auto);
                    hub.ApplyLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.SafetyAdmin, true, in sn);
                }
                else if (scenario == "OPERATOR")
                {
                    var sn = MakeSnap(role: HmiUserRoleWire.Operator);
                    hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in sn);
                }
                else if (scenario == "CORRUPT")
                {
                    backend.ZoneCorrupt = true;
                    Assert.True(zones.RefreshFromDaemon(), "Corrupt refresh in F failed");
                    backend.ZoneCorrupt = false;
                    Assert.True(zones.RefreshFromDaemon(), "Clear corrupt refresh in F failed");
                }
                else
                {
                    var sn = MakeSnap(fresh: ConnectionFreshnessState.Disconnected);
                    hub.ApplyLive(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, false, in sn);
                }
                Assert.False(hub.IsPasscodePromptVisible, $"Passcode prompt leaked open on {scenario}");
                Assert.Equal("", hub.UnlockPasscodeBox.Text ?? "");
            }

            // Restore fresh live state for remaining checks
            var liveSnap = MakeSnap();
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in liveSnap);

            // G) MAJOR-3: FetchRobBg populates real robot, resets to Offline on disconnect + off-UI-thread CloseModals & CloseActiveKeypad marshaling
            hub.SelectSection(0);
            hub.OnRoute("cobot/logbook-safety");
            var robSw = Stopwatch.StartNew();
            while (robSw.ElapsedMilliseconds < 1500 && hub.GetSelfAndLogicalDescendants().OfType<TextBlock>().Any(tb => (tb.Text ?? "").Contains("Robot:Offline", StringComparison.Ordinal)))
            {
                await Task.Delay(15);
                FlushUi();
            }
            Assert.DoesNotContain(hub.GetSelfAndLogicalDescendants().OfType<TextBlock>(), tb => (tb.Text ?? "").Contains("Robot:Offline", StringComparison.Ordinal));
            var offSn = MakeSnap(fresh: ConnectionFreshnessState.Disconnected);
            hub.ApplyLive(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, false, in offSn);
            Assert.Contains(hub.GetSelfAndLogicalDescendants().OfType<TextBlock>(), tb => (tb.Text ?? "").Contains("Robot:Offline", StringComparison.Ordinal));
            Assert.False(zones.RefreshFromDaemon()); // Offline RefreshFromDaemon fails closed
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in liveSnap);
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Unlock in G failed: {hub.LastErrorCode}");
            await Task.Run(() => { hub.CloseModals(); zones.CloseActiveKeypad(); });
            FlushUi();
            Assert.False(hub.IsUnlocked);

            // H) MINOR fixes: DefAx clamp fallback (ql >= 20), JmpN clears ActiveIsrName, ExportSupportBundle ack checks, Disk NaN/clamp, Logbook peer ListBox sync & idempotent Mount()
            double[] hiMin = Enumerable.Repeat(25.0, 11).ToArray(), hiMax = Enumerable.Repeat(30.0, 11).ToArray();
            var hiSnap = MakeSnap(qMin11: hiMin, qMax11: hiMax);
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in hiSnap);
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Unlock in H failed: {hub.LastErrorCode}");
            zones.DiscardDrafts();
            Assert.True(zones.AddAxisZone(0), "AddAxisZone with clamped DefAx failed");
            Assert.True(zones.AxisZones[^1].MinSi[0] < zones.AxisZones[^1].MaxSi[0]);
            Assert.True(zones.AxisZones[^1].MinSi[0] >= -20 && zones.AxisZones[^1].MaxSi[0] <= 20);
            zones.DiscardDrafts();
            hub.Lock("Reset");

            // JmpN clears ActiveIsrName before SelectNodeById + Logbook SelectIndex syncs peer ListBox
            var targetNode = new RobotHmi.Cobot.PolyScope.SkillFlowTreeNode { NodeId = "move_isr_ret", Kind = RobotHmi.Cobot.PolyScope.SkillFlowNodeKind.MoveL, Label = "MoveL Main" };
            Assert.True(win.PolyScopePanel.TreeModel.InsertNode(targetNode), "InsertNode failed");
            win.PolyScopePanel.RefreshTreeDisplay();
            win.PolyScopePanel.EditorEngine.ActiveIsrName = "isr_dummy";
            win.PolyScopePanel.RefreshTreeDisplay();
            backend.LogbookEntries = new JsonArray
            {
                MakeLogEntry(1, "STATUS", "EXPERT", "K1", "other_mod", "Entry 0", false),
                MakeLogEntry(2, "STATUS", "EXPERT", "K2", targetNode.NodeId, $"Jump to node_id={targetNode.NodeId}", false)
            };
            var expSnap = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert);
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in expSnap);
            Assert.True(logbook.RefreshFromDaemon(), "Logbook refresh in H failed");
            logbook.SelectIndex(1);
            var mainLb = logbook.GetSelfAndLogicalDescendants().OfType<ListBox>().First(l => l.Name == "StructuredLogbookList");
            var sideLb = logbook.SidebarControl.GetSelfAndLogicalDescendants().OfType<ListBox>().First(l => l.Name == "SidebarLogbookList");
            Assert.Equal(1, mainLb.SelectedIndex);
            Assert.Equal(1, sideLb.SelectedIndex);
            Assert.True(logbook.TryJumpToSelectedNode(), $"TryJumpToSelectedNode failed: {logbook.LastErrorCode}");
            Assert.Null(win.PolyScopePanel.EditorEngine.ActiveIsrName);
            Assert.Equal(targetNode.NodeId, win.PolyScopePanel.EditorEngine.SelectedNodeId);

            // ExportSupportBundle rejects wrong envelope type & mismatched bundle_id
            backend.ReturnWrongExportType = true;
            Assert.False(diag.ExportSupportBundle("bundle_bad_type"));
            Assert.Equal("INVALID_SUPPORT_BUNDLE_ACK", diag.LastErrorCode);
            backend.ReturnWrongExportType = false;
            backend.OverrideExportBundleId = "different_bundle";
            Assert.False(diag.ExportSupportBundle("bundle_expected"));
            Assert.Equal("INVALID_SUPPORT_BUNDLE_ACK", diag.LastErrorCode);
            backend.OverrideExportBundleId = null;

            // DataPlane DiskUsagePct > 100 rejected fail-closed on wire + UI defense-in-depth NaN fail-closed & >100 clamp
            diag.SelectSubTab(2);
            Assert.True(diag.RefreshDataPlane(), "Baseline RefreshDataPlane failed");
            var validDp = diag.LastDataPlaneState!;
            backend.CustomDataPlanePayload = SeedPayload("GET_DATAPLANE_STATE", p =>
            {
                p["configured"] = true; p["disk_probe_valid"] = true; p["disk_usage_pct"] = 135.0;
                p["disk_warning_active"] = true; p["d1_shedding_active"] = true; p["disk_alert"] = "DISK_WARNING";
            });
            Assert.False(diag.RefreshDataPlane());
            Assert.Equal("INVALID_DATAPLANE_PAYLOAD", diag.LastErrorCode);
            backend.CustomDataPlanePayload = null;
            var dpField = typeof(RuntimeDiagAndSupportView).GetField("_dp", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
            var rpMethod = typeof(RuntimeDiagAndSupportView).GetMethod("RP", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
            var diskBar = diag.GetSelfAndLogicalDescendants().OfType<ProgressBar>().First(b => b.Name == "DataPlaneDiskBar");
            dpField.SetValue(diag, validDp with { DiskProbeValid = true, DiskAlert = "OK", DiskUsagePct = double.NaN });
            rpMethod.Invoke(diag, null);
            Assert.Contains("DISK: UNKNOWN", diag.DisplayedDiskStatus);
            Assert.Equal(0.0, diskBar.Value);
            dpField.SetValue(diag, validDp with { DiskProbeValid = true, DiskAlert = "DISK_WARNING", DiskUsagePct = 135.0 });
            rpMethod.Invoke(diag, null);
            Assert.Equal(100.0, diskBar.Value);

            // StructuredLogbookView: w8.LogbookRevision update increments _qGen and drops stale in-flight BG query!
            using var enteredLbBg = new ManualResetEventSlim(false);
            using var releaseLbBg = new ManualResetEventSlim(false);
            bool interceptLb = true;
            spy.BeforeSend = (type, payload) =>
            {
                if (type == "QUERY_LOGBOOK" && interceptLb)
                {
                    interceptLb = false;
                    var staleLb = Ok("LOGBOOK_ENTRIES", MakeLogPayload(MakeLogEntry(99, "STATUS", "USER", "STALE", "other", "Stale BG entry", false)));
                    enteredLbBg.Set();
                    releaseLbBg.Wait(3000);
                    return staleLb;
                }
                return origBefore?.Invoke(type, payload);
            };
            logbook.RefreshFromDaemonBg();
            Assert.True(enteredLbBg.Wait(2000), "Background logbook query did not start");
            var revBumpSnap = MakeSnap(w8: MakeWave8(mask: 0x1FFFFu, rev: 99UL));
            logbook.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in revBumpSnap);
            Assert.Equal(0x1FFFFu, logbook.FilterMask);
            releaseLbBg.Set();
            await Task.Delay(80);
            FlushUi();
            spy.BeforeSend = origBefore;
            Assert.DoesNotContain(logbook.Entries, e => e.Code == "STALE");

            // Idempotent Mount() re-detaches SystemInfoSection from previous ContentControl cleanly
            var routes = new Dictionary<string, Control>(StringComparer.Ordinal);
            var hub2 = SafetyLogbookHubView.MountAll(win.ViewportStage, client, win, routes, () => false, () => { }, out var unsub2);
            unsub2();
            Assert.NotNull(hub2.DiagView);

            // I3) Early precondition failure (before try) cancels dangling inline prompt deterministically (before UI ApplyLive catches up)
            hub2.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in liveSnap);
            Assert.True(hub2.TryUnlockWithPasscode("kuka_admin"), $"Unlock in I3 failed: {hub2.LastErrorCode}");
            Assert.True(hub2.ZonesView.AddObbZone(new(8, "INSIDE_STOP", true, [200, 0, 200, 60, 60, 60, 0, 0, 0])), "AddObbZone in I3 failed");
            hub2.PromptApplyZones();
            Assert.True(hub2.IsApplyPromptVisible, "I3 prompt not visible");
            hub2.ApplyConfirmCheckBox.IsChecked = true;
            Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok, "I3 SwitchOperationMode(Auto) failed");
            _ = client.PollNow(); // daemon LastSnapshot is Auto while hub2 awaits next ApplyLive frame -> !La(null) fails before try!
            Assert.True(hub2.IsUnlocked, "I3 hub2 should remain unlocked until ApplyLive");
            Assert.True(hub2.IsApplyPromptVisible, "I3 prompt should still be visible before Apply");
            Assert.False(await hub2.ApplyZonesWithPromptAsync());
            Assert.Equal("PRECONDITION_FAILED", hub2.LastErrorCode);
            Assert.False(hub2.IsApplyPromptVisible);
            Assert.False(hub2.ApplyConfirmCheckBox.IsChecked == true);
            Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok, "I3 restore ManualT1 failed");
            _ = client.PollNow();
            FlushUi();

            // I) Round-2 Adversarial Verification Fixes:
            // I1) Duplicate Cartesian zone ID rejected fail-closed by TryParseZonesResponse
            string dupCart = SafetyZoneValidation.BuildViewportJson([new(1, "INSIDE_STOP", true, [0, 0, 0, 50, 50, 50, 0, 0, 0]), new(1, "OUTSIDE_STOP", true, [100, 0, 0, 50, 50, 50, 0, 0, 0])]);
            Assert.False(SafetyZoneValidation.TryParseZonesResponse(new JsonObject { ["revision"] = 2UL, ["corrupt"] = false, ["cartesian_zones"] = JsonNode.Parse(dupCart) }, out _, out _, out _, out _));

            // I2) Mutation-and-revert during await RequestConfirmationAsync caught by MutSeq TOCTOU
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in liveSnap);
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Unlock in I2 failed: {hub.LastErrorCode}");
            Assert.True(zones.AddObbZone(new(4, "INSIDE_STOP", true, [200, 0, 200, 60, 60, 60, 0, 0, 0])), "AddObbZone in I2 failed");
            var mutRevertPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                Assert.True(zones.SetField("hx", 90.0), "SetField 90 in I2 failed");
                Assert.True(zones.SetField("hx", 60.0), "SetField 60 in I2 failed"); // reverted to identical JSON, but MutSeq advanced!
                return ValueTask.FromResult((true, true));
            });
            int cfgBeforeI2 = backend.ConfigureZonesCount;
            Assert.False(await hub.ApplyZonesWithPromptAsync(mutRevertPrompt));
            Assert.Equal("TOCTOU_ABORTED", hub.LastErrorCode);
            Assert.False(hub.IsUnlocked);
            Assert.Equal(cfgBeforeI2, backend.ConfigureZonesCount);

            // I4) Post-apply RefreshFromDaemon discovering ZoneCorrupt preserves "Corrupt" lock status
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in liveSnap);
            Assert.True(hub.TryUnlockWithPasscode("kuka_admin"), $"Unlock in I4 failed: {hub.LastErrorCode}");
            hub.PromptApplyZones();
            hub.ApplyConfirmCheckBox.IsChecked = true;
            var savedBefore = spy.BeforeSend;
            spy.BeforeSend = (type, payload) =>
            {
                var r = savedBefore?.Invoke(type, payload);
                if (type == "CONFIGURE_WORKSPACE_ZONES") backend.ZoneCorrupt = true;
                return r;
            };
            Assert.True(await hub.ApplyZonesWithPromptAsync(), $"I4 Apply failed: {hub.LastErrorCode}");
            spy.BeforeSend = savedBefore;
            Assert.False(hub.IsUnlocked);
            Assert.Contains("Corrupt", hub.DisplayedStatus);
            backend.ZoneCorrupt = false;
            Assert.True(zones.RefreshFromDaemon(), "I4 RefreshFromDaemon recovery failed");

            // I5) RefreshFromDaemon returns false when r.Z is null AND r.Json is malformed (while marking ZoneCorrupt=true)
            spy.BeforeSend = (type, payload) =>
            {
                if (type == "GET_MULTISEAM_CAD_ZONE_STATE") return Err("IO_ERROR", "state_fail");
                if (type == "GET_WORKSPACE_ZONES") return Ok("WORKSPACE_ZONES_STATE", new JsonObject { ["cartesian_zones"] = "not_an_array" });
                return savedBefore?.Invoke(type, payload);
            };
            Assert.False(zones.RefreshFromDaemon());
            Assert.True(zones.ZoneCorrupt, "I5 ZoneCorrupt not set");
            spy.BeforeSend = savedBefore;
            Assert.True(zones.RefreshFromDaemon(), "I5 RefreshFromDaemon recovery failed");
            Assert.False(zones.ZoneCorrupt);

            // I6) Reconnect while staying on cobot/logbook-safety refreshes _rob from "Offline" back to active robot
            Assert.True(win.ShellHost.NavigateTo("cobot/logbook-safety"), "I6 NavigateTo failed");
            FlushUi();
            hub.ApplyLive(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, false, in offSn);
            hub.SelectSection(0);
            Assert.Contains(hub.GetSelfAndLogicalDescendants().OfType<TextBlock>(), tb => (tb.Text ?? "").Contains("Robot:Offline", StringComparison.Ordinal));
            hub.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, true, in liveSnap);
            robSw.Restart();
            while (robSw.ElapsedMilliseconds < 1500 && hub.GetSelfAndLogicalDescendants().OfType<TextBlock>().Any(tb => (tb.Text ?? "").Contains("Robot:Offline", StringComparison.Ordinal)))
            {
                await Task.Delay(15);
                FlushUi();
            }
            Assert.DoesNotContain(hub.GetSelfAndLogicalDescendants().OfType<TextBlock>(), tb => (tb.Text ?? "").Contains("Robot:Offline", StringComparison.Ordinal));
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }
}
