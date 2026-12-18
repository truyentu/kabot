using System.Diagnostics;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using Avalonia.Headless.XUnit;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// KABOT-IPC-CAPS-U4B-COBOT-CAPABILITIES (R2) verification suite:
/// - D1-A: Decoupled STATUS backend identity honesty ([SIM]/[UNVALIDATED]/[HW]/[UNKNOWN]), zero CiA-402 false HW inference,
///   fail-closed wire fault disconnect + JOG_STOP, Vision6dAndBeadQaView SMC606/unvalidated SIM preset lock.
/// - D2-A: Dynamic ipc/1.2 ControllerCapabilities negotiation, GET_CONTROLLER_CAPABILITIES refresh after SELECT_ROBOT_MODEL,
///   dynamic TechPack load/revoke + route revocation + atomic rollback + CommandsToolboxModal ipc/1.2 + PolyScope palette sync.
/// - Live 3-Process E2E against root robotcontroller_daemon.exe (ipc/1.2) + robotperception_daemon.exe (F058 <= 250 ms, LEAKED_PROCESSES=0).
/// </summary>
public sealed class CobotCapabilitiesU4bTests
{
    private sealed class MutatingNegotiableTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        private readonly object _logSync = new();
        private readonly List<(string Type, JsonObject? Payload)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto, IpcEnvelopeDto>? RewriteReply { get; set; }
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public void Dispose() => inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);

        public void ClearSentTypes() { lock (_logSync) _sent.Clear(); }
        public string[] SnapshotSentTypes() { lock (_logSync) return [.. _sent.Select(x => x.Type)]; }
        public (string Type, JsonObject? Payload)[] SnapshotSentRequests() { lock (_logSync) return [.. _sent]; }

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload, int timeoutMs = 2000)
        {
            var copy = payload is not null ? (JsonObject)JsonNode.Parse(payload.ToJsonString())! : null;
            lock (_logSync) _sent.Add((type, copy));
            var reply = inner.SendRequest(type, correlationId, payload, timeoutMs);
            return RewriteReply is not null ? RewriteReply(type, payload, reply) : reply;
        }
    }

    private sealed class ThrowingTwoRoutePack(string? secondRouteIdToCollide = null) : ITechPack
    {
        public TechPackDescriptor Descriptor { get; } = new("pack.test.throw2", "Throw2", "0.1.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes)
        {
            routes.RegisterRoute(new ShellRouteDescriptor("techpack/temp-rollback-1", "Temp1", "TechPack", HmiUserRole.Operator));
            if (secondRouteIdToCollide is not null)
                routes.RegisterRoute(new ShellRouteDescriptor(secondRouteIdToCollide, "Collide", "TechPack", HmiUserRole.Operator));
            else
                throw new InvalidOperationException("simulated_second_route_failure");
        }
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct) => ValueTask.CompletedTask;
    }

    private sealed class SlowEmergencyOverlayPack(ManualResetEventSlim enteredEmergency, TaskCompletionSource releaseEmergency) : ITechPack
    {
        private int _tickCount;
        public int TickCount => Volatile.Read(ref _tickCount);
        public TechPackDescriptor Descriptor { get; } = new("pack.test.slow_emerg", "SlowEmerg", "0.1.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) =>
            routes.RegisterRoute(new ShellRouteDescriptor("techpack/slow-emerg", "SlowEmerg", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
        {
            Interlocked.Increment(ref _tickCount);
            sceneOverlay.AddWeldSeamTrail(new WeldSeamTrail3D("seam_slow", "seam_slow", [new Vec3d(0, 0, 0), new Vec3d(100, 0, 0)], false));
        }
        public async ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
        {
            enteredEmergency.Set();
            await releaseEmergency.Task.WaitAsync(TimeSpan.FromSeconds(2), ct).ConfigureAwait(false);
        }
    }

    private sealed class CustomKeepPack : ITechPack
    {
        public TechPackDescriptor Descriptor { get; } = new("pack.test.custom_keep", "Custom Keep", "1.0.0", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) =>
            routes.RegisterRoute(new ShellRouteDescriptor("techpack/custom-keep", "Custom Keep", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct) => ValueTask.CompletedTask;
    }

    [Fact]
    public void FormatBackendBadge_And_IsSimBackendAllowed_EnforceAllHonestyAndFailClosedMatrix()
    {
        // Disconnected always reports [DISCONNECTED]
        Assert.Equal(CobotShellHost.BadgeDisconnected, CobotBackendAndCapabilities.FormatBackendBadge(null, IpcCodec.SchemaV12, false));

        var sim = new StatusBackendIdentityDto(ControllerCapabilityConstants.BackendSimulated, ControllerCapabilityConstants.DriverSimulatedDrive, ControllerCapabilityConstants.ExecutionCyclicSetpoint, false);
        var badSimHw = new StatusBackendIdentityDto(ControllerCapabilityConstants.BackendSimulated, ControllerCapabilityConstants.DriverSimulatedDrive, ControllerCapabilityConstants.ExecutionCyclicSetpoint, true);
        var ciaUnval = new StatusBackendIdentityDto(ControllerCapabilityConstants.BackendEtherCatCia402, ControllerCapabilityConstants.DriverEtherCatCia402, ControllerCapabilityConstants.ExecutionCyclicSetpoint, false);
        var ciaVal = new StatusBackendIdentityDto(ControllerCapabilityConstants.BackendEtherCatCia402, ControllerCapabilityConstants.DriverEtherCatCia402, ControllerCapabilityConstants.ExecutionCyclicSetpoint, true);
        var smcUnval = new StatusBackendIdentityDto(ControllerCapabilityConstants.BackendSmc606Stream, ControllerCapabilityConstants.DriverSmc606Iec, ControllerCapabilityConstants.ExecutionSegmentStream, false);
        var smcVal = new StatusBackendIdentityDto(ControllerCapabilityConstants.BackendSmc606Stream, ControllerCapabilityConstants.DriverSmc606Iec, ControllerCapabilityConstants.ExecutionSegmentStream, true);
        var badPair = new StatusBackendIdentityDto(ControllerCapabilityConstants.BackendSmc606Stream, ControllerCapabilityConstants.DriverSmc606Iec, ControllerCapabilityConstants.ExecutionCyclicSetpoint, false);

        Assert.Equal(CobotShellHost.BadgeSim, CobotBackendAndCapabilities.FormatBackendBadge(sim, IpcCodec.SchemaV12, true));
        Assert.Equal(CobotShellHost.BadgeUnknown, CobotBackendAndCapabilities.FormatBackendBadge(badSimHw, IpcCodec.SchemaV12, true));
        Assert.Equal(CobotShellHost.BadgeUnvalidatedCia402, CobotBackendAndCapabilities.FormatBackendBadge(ciaUnval, IpcCodec.SchemaV12, true));
        Assert.Equal(CobotShellHost.BadgeHwCia402, CobotBackendAndCapabilities.FormatBackendBadge(ciaVal, IpcCodec.SchemaV12, true));
        Assert.Equal(CobotShellHost.BadgeUnvalidatedSmc606, CobotBackendAndCapabilities.FormatBackendBadge(smcUnval, IpcCodec.SchemaV12, true));
        Assert.Equal(CobotShellHost.BadgeHwSmc606, CobotBackendAndCapabilities.FormatBackendBadge(smcVal, IpcCodec.SchemaV12, true));
        Assert.Equal(CobotShellHost.BadgeUnknown, CobotBackendAndCapabilities.FormatBackendBadge(badPair, IpcCodec.SchemaV12, true));

        // ipc/1.2+ missing identity MUST fail-closed [UNKNOWN]; legacy ipc/1.1 & ipc/1.0 fall back cleanly to [SIM]
        Assert.Equal(CobotShellHost.BadgeUnknown, CobotBackendAndCapabilities.FormatBackendBadge(null, IpcCodec.SchemaV12, true));
        Assert.Equal(CobotShellHost.BadgeSim, CobotBackendAndCapabilities.FormatBackendBadge(null, IpcCodec.SchemaV11, true));
        Assert.Equal(CobotShellHost.BadgeSim, CobotBackendAndCapabilities.FormatBackendBadge(null, IpcCodec.SchemaV10, true));

        // IsSimBackendAllowed matrix
        var baseSt = new StatusSnapshotDto(true, true, 1.0, "IDLE", "MANUAL_T1", "IDLE", "", 0, 0, 0, 0,
            ControllerCapabilityConstants.BackendSimulated, ControllerCapabilityConstants.DriverSimulatedDrive, ControllerCapabilityConstants.ExecutionCyclicSetpoint, false);
        var snapSim = new TelemetrySnapshotV11(IpcCodec.SchemaV12, 1, 1, 1000, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.ManualT1, baseSt, null, null, null, null, null, null, null, false);
        Assert.True(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeDisconnected, in snapSim));
        Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(false, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapSim));
        Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeUnvalidatedSmc606, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapSim));
        Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeUnvalidatedCia402, CobotShellHost.BadgeSim, in snapSim));

        var snapSmc = snapSim with
        {
            Status = baseSt with
            {
                BackendKind = ControllerCapabilityConstants.BackendSmc606Stream,
                DriverFamily = ControllerCapabilityConstants.DriverSmc606Iec,
                ExecutionModel = ControllerCapabilityConstants.ExecutionSegmentStream,
                HardwareValidated = false
            }
        };
        Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapSmc));

        var snapMissingV12 = snapSim with { Status = baseSt with { BackendKind = "", DriverFamily = "", ExecutionModel = "", HardwareValidated = false } };
        Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapMissingV12));

        // Fail-closed on empty/null/malformed/future schema when status identity is missing (regression for Code/Spec MAJOR-2)
        foreach (string? badSchema in new string?[] { "", null, "ipc/2.0", "malformed" })
        {
            var snapBadSchema = snapMissingV12 with { SchemaVersion = badSchema! };
            Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapBadSchema));
        }
        // Fail-closed on non-fresh snapshot or CiA-402 fault latch
        var snapStale = snapSim with { Freshness = ConnectionFreshnessState.StaleTelemetry };
        Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapStale));
        using var mockW8 = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        mockW8.Connect("inmem://rep", "inmem://pub");
        var w8Fault = IpcCodec.TryReadWave8CellOpsState(mockW8.SendRequest("GET_WAVE8_CELL_OPS_STATE", "w8", null).Payload)! with { Cia402FaultLatched = true };
        var snapFault = snapSim with { Wave8 = w8Fault };
        Assert.False(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapFault));
        // Allowlist fail-closed IsNonSimHardwareBadge
        Assert.False(CobotBackendAndCapabilities.IsNonSimHardwareBadge(null));
        Assert.False(CobotBackendAndCapabilities.IsNonSimHardwareBadge(CobotShellHost.BadgeSim));
        Assert.False(CobotBackendAndCapabilities.IsNonSimHardwareBadge(CobotShellHost.BadgeDisconnected));
        Assert.True(CobotBackendAndCapabilities.IsNonSimHardwareBadge(""));
        Assert.True(CobotBackendAndCapabilities.IsNonSimHardwareBadge("[FUTURE_HW]"));
        Assert.True(CobotBackendAndCapabilities.IsNonSimHardwareBadge(CobotShellHost.BadgeUnvalidatedSmc606));
        // Legacy v1.1/v1.0 without status backend identity remains allowed when fresh + [SIM]
        var snapLegacyV11 = snapMissingV12 with { SchemaVersion = IpcCodec.SchemaV11 };
        Assert.True(CobotBackendAndCapabilities.IsSimBackendAllowed(true, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, CobotShellHost.BadgeSim, in snapLegacyV11));
    }

    [Fact]
    public void CobotDaemonClient_NegotiatesIpc12_RefreshesOnModelChange_AndPreservesLegacyV11V10Compat()
    {
        // 1) ipc/1.2 full negotiation, CiA-402 sim honesty, SELECT_ROBOT_MODEL auto-refresh, and Disconnect clearing
        using var inner = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        bool cia402SimArmed = false;
        using var tr = new MutatingNegotiableTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type == "STEP_CIA402_DRIVE_STATE")
                {
                    cia402SimArmed = true;
                    return new IpcEnvelopeDto(IpcCodec.SchemaV12, "CIA402_DRIVE_STEPPED", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = true, ["cia402_state"] = "READY_TO_SWITCH_ON", ["cia402_controlword"] = 0x0006 });
                }
                if (type == "GET_WAVE8_CELL_OPS_STATE" && cia402SimArmed && reply.Payload is JsonObject w8)
                {
                    var clone = (JsonObject)JsonNode.Parse(w8.ToJsonString())!;
                    clone["cia402_armed"] = true;
                    clone["cia402_state"] = "READY_TO_SWITCH_ON";
                    clone["cia402_operation_enabled"] = false;
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var client = new CobotDaemonClient(tr, staleTimeoutMs: 500);
        int capEvents = 0;
        ControllerCapabilitiesDto? lastEvtCap = null;
        client.CapabilitiesUpdated += (_, c) => { Interlocked.Increment(ref capEvents); Volatile.Write(ref lastEvtCap, c); };

        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        Assert.Equal(IpcCodec.SchemaV12, client.NegotiatedSchemaVersion);
        Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
        Assert.False(client.HardwareValidated);
        Assert.NotNull(client.LastCapabilities);
        Assert.NotNull(client.LastBackendIdentity);
        Assert.Equal(ControllerCapabilityConstants.BackendSimulated, client.LastBackendIdentity!.BackendKind);
        Assert.True(Volatile.Read(ref capEvents) >= 1);
        Assert.NotNull(Volatile.Read(ref lastEvtCap));

        // STEP_CIA402_DRIVE_STATE on simulated backend keeps [SIM] & HardwareValidated=false even with cia402_armed=true
        Assert.True(client.StepCia402DriveState(0x0006, dcBusReady: true, armSupervision: true).Ok);
        var postCiaSnap = client.PollNow();
        Assert.True(postCiaSnap.Wave8?.Cia402Armed == true);
        Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
        Assert.False(client.HardwareValidated);

        // SELECT_ROBOT_MODEL automatically invokes GET_CONTROLLER_CAPABILITIES and updates LastCapabilities
        tr.ClearSentTypes();
        int capBeforeSelect = Volatile.Read(ref capEvents);
        Assert.True(client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "default_6dof" }).Ok);
        Assert.Contains("GET_CONTROLLER_CAPABILITIES", tr.SnapshotSentTypes());
        Assert.True(Volatile.Read(ref capEvents) > capBeforeSelect);
        Assert.NotNull(client.LastCapabilities);

        client.Disconnect();
        Assert.False(client.IsConnected);
        Assert.Null(client.LastCapabilities);
        Assert.Null(client.LastBackendIdentity);
        Assert.False(client.HardwareValidated);
        Assert.Equal(CobotShellHost.BadgeDisconnected, client.BackendDisplayBadge);
        Assert.Null(Volatile.Read(ref lastEvtCap));

        // 2) Legacy ipc/1.1 daemon (HELLO caps omitted, STATUS backend fields omitted) connects cleanly
        using var innerV11 = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var trV11 = new MutatingNegotiableTransport(innerV11)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type == "HELLO" && reply.Payload is JsonObject hp)
                {
                    var clone = (JsonObject)JsonNode.Parse(hp.ToJsonString())!;
                    clone["negotiated_version"] = IpcCodec.SchemaV11;
                    clone["server_max_version"] = IpcCodec.SchemaV11;
                    clone["supported_schemas"] = new JsonArray(IpcCodec.SchemaV10, IpcCodec.SchemaV11);
                    clone.Remove("capabilities");
                    return reply with { SchemaVersion = IpcCodec.SchemaV11, Payload = clone };
                }
                if (type == "GET_STATUS" && reply.Payload is JsonObject sp)
                {
                    var clone = (JsonObject)JsonNode.Parse(sp.ToJsonString())!;
                    clone.Remove("backend_kind"); clone.Remove("driver_family");
                    clone.Remove("execution_model"); clone.Remove("hardware_validated");
                    return reply with { SchemaVersion = IpcCodec.SchemaV11, Payload = clone };
                }
                return reply with { SchemaVersion = IpcCodec.SchemaV11 };
            }
        };
        using var clientV11 = new CobotDaemonClient(trV11, staleTimeoutMs: 500);
        Assert.True(clientV11.Connect("inmem://rep", "inmem://pub"));
        Assert.Equal(IpcCodec.SchemaV11, clientV11.NegotiatedSchemaVersion);
        Assert.Null(clientV11.LastCapabilities);
        Assert.Equal(CobotShellHost.BadgeSim, clientV11.BackendDisplayBadge);
        Assert.Null(clientV11.RefreshControllerCapabilities()); // no-op on v1.1, stays connected
        Assert.True(clientV11.IsConnected);
        Assert.Equal(CobotShellHost.DefaultIpcV11Capabilities.Count,
            CobotBackendAndCapabilities.DeriveCobotCapabilities(clientV11.LastCapabilities, clientV11.NegotiatedSchemaVersion, true).Count);

        // 3) Legacy ipc/1.0 daemon -> 0 capability-gated TechPacks
        Assert.Empty(CobotBackendAndCapabilities.DeriveCobotCapabilities(null, IpcCodec.SchemaV10, true));
    }

    [Theory]
    [InlineData("partial_2_of_4")]
    [InlineData("sim_with_hw_validated_true")]
    [InlineData("v12_missing_all_4_keys")]
    [InlineData("status_contradicts_hello_backend")]
    public void CobotDaemonClient_WireStatusBackendFaults_FailClosedDisconnectAndDispatchJogStop(string faultMode)
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        bool injectFault = false;
        using var tr = new MutatingNegotiableTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (!Volatile.Read(ref injectFault) || type != "GET_STATUS" || reply.Payload is not JsonObject sp) return reply;
                var clone = (JsonObject)JsonNode.Parse(sp.ToJsonString())!;
                switch (faultMode)
                {
                    case "partial_2_of_4":
                        clone.Remove("execution_model");
                        clone.Remove("hardware_validated");
                        break;
                    case "sim_with_hw_validated_true":
                        clone["backend_kind"] = ControllerCapabilityConstants.BackendSimulated;
                        clone["driver_family"] = ControllerCapabilityConstants.DriverSimulatedDrive;
                        clone["execution_model"] = ControllerCapabilityConstants.ExecutionCyclicSetpoint;
                        clone["hardware_validated"] = true;
                        break;
                    case "v12_missing_all_4_keys":
                        clone.Remove("backend_kind");
                        clone.Remove("driver_family");
                        clone.Remove("execution_model");
                        clone.Remove("hardware_validated");
                        break;
                    case "status_contradicts_hello_backend":
                        clone["backend_kind"] = ControllerCapabilityConstants.BackendSmc606Stream;
                        clone["driver_family"] = ControllerCapabilityConstants.DriverSmc606Iec;
                        clone["execution_model"] = ControllerCapabilityConstants.ExecutionSegmentStream;
                        clone["hardware_validated"] = false;
                        break;
                }
                return reply with { Payload = clone };
            }
        };

        using var client = new CobotDaemonClient(tr, staleTimeoutMs: 500);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        client.SetWindowFocus(true);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 5.0, 0.05));
        long stopsBefore = client.JogStopDispatchedCount;

        Volatile.Write(ref injectFault, true);
        var badSnap = client.PollNow();
        Assert.Equal(ConnectionFreshnessState.Disconnected, badSnap.Freshness);
        Assert.False(client.IsConnected);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
        Assert.True(client.LastSafetyBanner.MotionLocked);
        Assert.Null(client.LastCapabilities);
        Assert.Equal(CobotShellHost.BadgeDisconnected, client.BackendDisplayBadge);
        Assert.True(client.JogStopDispatchedCount > stopsBefore, $"Expected JOG_STOP on wire backend fault '{faultMode}'.");
    }

    [Theory]
    [InlineData("missing_capabilities")]
    [InlineData("mid_session_backend_flip")]
    public void CobotDaemonClient_MalformedOrMutatedCapabilities_FailsClosedWithJogStop(string mode)
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var tr = new MutatingNegotiableTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type == "GET_CONTROLLER_CAPABILITIES" && reply.Payload is JsonObject cp)
                {
                    var clone = (JsonObject)JsonNode.Parse(cp.ToJsonString())!;
                    if (mode == "missing_capabilities")
                        clone.Remove("capabilities");
                    else if (clone["capabilities"]?["backend"] is JsonObject b)
                    {
                        b["backend_kind"] = ControllerCapabilityConstants.BackendSmc606Stream;
                        b["driver_family"] = ControllerCapabilityConstants.DriverSmc606Iec;
                        b["execution_model"] = ControllerCapabilityConstants.ExecutionSegmentStream;
                        b["hardware_validated"] = false;
                    }
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var client = new CobotDaemonClient(tr, staleTimeoutMs: 500);
        Assert.True(client.Connect("inmem://rep", "inmem://pub"));
        client.SetWindowFocus(true);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TryBeginMixedJointJog(0, 5.0, 0.05));
        long stopsBefore = client.JogStopDispatchedCount;

        if (mode == "missing_capabilities")
        {
            var selRes = client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "default_6dof" });
            Assert.False(selRes.Ok);
            Assert.Equal("DISCONNECTED", selRes.ErrorCode);
        }
        else
        {
            Assert.Null(client.RefreshControllerCapabilities());
        }
        Assert.False(client.IsConnected);
        Assert.Null(client.LastCapabilities);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
        Assert.Equal(CobotShellHost.BadgeDisconnected, client.BackendDisplayBadge);
        Assert.True(client.JogStopDispatchedCount > stopsBefore, $"Expected JOG_STOP on capability violation '{mode}'.");
    }

    [AvaloniaFact]
    public async Task CobotShellHost_UnregisterClearsOverlayAndPreventsStaleTickAndConcurrentLoaderSync()
    {
        using var entered = new ManualResetEventSlim(false);
        var release = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        using var vp = new AvaloniaOpenGlViewportAdapter();
        var host = new CobotShellHost(vp);
        var pack = new SlowEmergencyOverlayPack(entered, release);
        host.RegisterTechPack(pack, ["ipc/1.1"]);

        using var mockIo = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        mockIo.Connect("inmem://rep", "inmem://pub");
        var ioOk = IpcCodec.TryReadIoState(mockIo.SendRequest("GET_IO_STATE", "io1", null).Payload)!;
        var st = new StatusSnapshotDto(true, true, 1.0, "IDLE", "MANUAL_T1", "IDLE", "", 0, 0, 0, 0,
            ControllerCapabilityConstants.BackendSimulated, ControllerCapabilityConstants.DriverSimulatedDrive, ControllerCapabilityConstants.ExecutionCyclicSetpoint, false);
        var t1Snap = new TelemetrySnapshotV11(IpcCodec.SchemaV12, 1, 1, 1000, ConnectionFreshnessState.ConnectedFresh,
            CellOperatingMode.ManualT1, st, null, ioOk, null, null, null, null, null, false);
        var g1 = await host.ProcessTelemetryTickAsync(t1Snap);
        Assert.NotEmpty(g1.WeldSeamTrails);
        Assert.Equal(1, vp.SyncedSeamCount);
        Assert.Equal(1, pack.TickCount);

        // Mode-change tick pauses in OnEmergencyOrModeChangeAsync; unregister mid-tick must skip OnTelemetryTick (Code MAJOR-4)
        // and immediately clear the revoked pack's overlay on viewport (Spec MINOR-1)
        var autoSnap = t1Snap with { MonotonicSeq = 2, TimestampMs = 1040, OperatingMode = CellOperatingMode.Auto };
        var tickTask = host.ProcessTelemetryTickAsync(autoSnap).AsTask();
        Assert.True(entered.Wait(2000));
        Assert.True(host.UnregisterTechPack(pack.Descriptor.PackId));
        Assert.Equal(0, vp.SyncedSeamCount);
        release.TrySetResult();
        await tickTask;
        Assert.Equal(1, pack.TickCount);
        Assert.Equal(0, vp.SyncedSeamCount);

        // Concurrent SyncStandardCobotTechPacks must serialize cleanly with 0 duplicates/divergence (Code MAJOR-5)
        var loader = new DynamicCobotTechPackLoader();
        string[][] capSets = [["ipc/1.1", "welding"], ["ipc/1.1", "welding", "machine_tending", "vision_6d"], []];
        await Task.WhenAll(Enumerable.Range(0, 12).Select(i => Task.Run(() =>
        {
            for (int k = 0; k < 10; k++) loader.SyncStandardCobotTechPacks(host, capSets[(i + k) % capSets.Length]);
        })));
        loader.SyncStandardCobotTechPacks(host, ["ipc/1.1", "welding", "machine_tending", "vision_6d"]);
        Assert.Equal(3, host.LoadedTechPacks.Count);
        Assert.Equal(3, loader.LoadedPacks.Count);
    }

    [AvaloniaFact]
    public void DynamicTechPackSync_RouteRevocation_AtomicRollback_ToolboxV12_SystemInfo_AndVision6dSmc606Lock()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        bool arcWelding = true, boundedAutonomy = false, laserSeam = false;
        using var tr = new MutatingNegotiableTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type is "LOCATE_WORKPIECE_6D" or "INSPECT_POSTWELD_BEAD")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV12, type + "_ACK", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true });
                if ((type is "HELLO" or "GET_CONTROLLER_CAPABILITIES") &&
                    reply.Payload is JsonObject root && root["capabilities"] is JsonObject caps &&
                    caps["process"] is JsonObject)
                {
                    var clone = (JsonObject)JsonNode.Parse(root.ToJsonString())!;
                    var p = clone["capabilities"]!["process"]!.AsObject();
                    p["arc_welding"] = arcWelding;
                    p["bounded_autonomy"] = boundedAutonomy;
                    p["laser_seam_tracking"] = laserSeam;
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };

        using var client = new CobotDaemonClient(tr, staleTimeoutMs: 500);
        var window = new OmniCoreMainWindow(daemonClient: client, autoLoadStandardTechPacks: false);
        try
        {
            window.Show();
            Dispatcher.UIThread.RunJobs();

            // 1) Offline D2-A fail-closed: 0 standard TechPacks and 0 palette blocks
            Assert.Empty(window.ShellHost.LoadedTechPacks);
            Assert.Equal(0, window.PolyScopePanel.PaletteButtonCount);

            // 2) Atomic rollback on exception AND on collision with built-in / foreign routes (base/foreign routes preserved!)
            Assert.Throws<InvalidOperationException>(() => window.ShellHost.RegisterTechPack(new ThrowingTwoRoutePack(), ["ipc/1.1"]));
            Assert.False(window.ShellHost.RouteRegistry.TryGetRoute("techpack/temp-rollback-1", out _));
            Assert.Throws<InvalidOperationException>(() => window.ShellHost.RegisterTechPack(new ThrowingTwoRoutePack("cobot/weld-assistant"), ["ipc/1.1"]));
            Assert.False(window.ShellHost.RouteRegistry.TryGetRoute("techpack/temp-rollback-1", out _));
            Assert.True(window.ShellHost.RouteRegistry.TryGetRoute("cobot/weld-assistant", out _));

            // Register a custom dynamic pack -> must survive rollback collision & standard capability sync revocations
            window.ShellHost.RegisterTechPack(new CustomKeepPack(), ["ipc/1.1"]);
            Assert.Throws<InvalidOperationException>(() => window.ShellHost.RegisterTechPack(new ThrowingTwoRoutePack("techpack/custom-keep"), ["ipc/1.1"]));
            Assert.False(window.ShellHost.RouteRegistry.TryGetRoute("techpack/temp-rollback-1", out _));
            Assert.True(window.ShellHost.RouteRegistry.TryGetRoute("techpack/custom-keep", out _));

            // 3) Connect ipc/1.2 with arc_welding=true, vision=false -> loads Welding + MachineTending, omits Vision6D
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            Dispatcher.UIThread.RunJobs();
            Assert.Equal(IpcCodec.SchemaV12, client.NegotiatedSchemaVersion);
            Assert.Contains(window.ShellHost.LoadedTechPacks, p => p.PackId == "pack.cobot.welding");
            Assert.Contains(window.ShellHost.LoadedTechPacks, p => p.PackId == "pack.cobot.machine_tending");
            Assert.DoesNotContain(window.ShellHost.LoadedTechPacks, p => p.PackId == "pack.cobot.vision6d");
            Assert.Contains(window.ShellHost.LoadedTechPacks, p => p.PackId == "pack.test.custom_keep");
            Assert.Equal(5, window.PolyScopePanel.PaletteButtonCount); // 3 welding + 2 tending

            // CommandsToolboxModal under ipc/1.2 MUST expose loaded TechPacks (regression for == SchemaV11 bug)
            var tb = window.PolyScopePanel.CreateCommandsToolboxModal();
            Assert.Contains(tb.AvailableEntries, x => x.RequiredPackId == "pack.cobot.welding");
            Assert.Contains(tb.AvailableEntries, x => x.RequiredPackId == "pack.cobot.machine_tending");
            Assert.DoesNotContain(tb.AvailableEntries, x => x.RequiredPackId == "pack.cobot.vision6d");

            // Navigate to welding TechPack route, then revoke arc_welding via capabilities refresh
            Assert.True(window.ShellHost.NavigateTo("techpack/cobot-welding"));
            Assert.Equal("techpack/cobot-welding", window.ShellHost.ActiveRouteId);

            arcWelding = false;
            Assert.NotNull(client.RefreshControllerCapabilities());
            Dispatcher.UIThread.RunJobs();

            Assert.DoesNotContain(window.ShellHost.LoadedTechPacks, p => p.PackId == "pack.cobot.welding");
            Assert.False(window.ShellHost.RouteRegistry.TryGetRoute("techpack/cobot-welding", out _));
            Assert.Equal("cobot/skill-program", window.ShellHost.ActiveRouteId);
            Assert.True(window.ShellHost.RouteRegistry.TryGetRoute("techpack/custom-keep", out _)); // custom pack intact
            Assert.True(window.ShellHost.RouteRegistry.TryGetRoute("cobot/weld-assistant", out _)); // built-in route intact
            Assert.Equal(2, window.PolyScopePanel.PaletteButtonCount); // only 2 tending blocks remain

            // 4) System Info displays SDK v0.1.6, ipc/1.2, decoupled backend identity & morphology
            var snap = client.PollNow();
            window.ApplySafetyBanner(client.LastSafetyBanner);
            Dispatcher.UIThread.RunJobs();
            Assert.Contains("v0.1.6", window.ModelBackupView.SystemInfoSummary);
            Assert.Contains("ipc/1.2", window.ModelBackupView.SystemInfoSummary);
            Assert.Contains("SIMULATED_DRIVE", window.ModelBackupView.SystemInfoSummary);
            Assert.Contains("hw_val=false", window.ModelBackupView.SystemInfoSummary);

            // 5) Vision6dAndBeadQaView locks SIM presets on [UNVALIDATED — SMC606] / [HW — SMC606] / SMC606 STATUS
            var vv = window.OperatorView.VisionView;
            vv.ApplyLiveState(client.LastSafetyBanner, CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap, CobotShellHost.BadgeUnvalidatedSmc606);
            Assert.False(vv.IsSimModeActive);
            Assert.False(vv.SimParamsPanel.IsVisible);
            Assert.False(vv.SetSimulationBeadQaPreset("underfill_rework"));
            Assert.Equal("SIM_PRESET_FORBIDDEN_ON_HW", vv.LastErrorCode);

            var smcSnap = snap with
            {
                Status = snap.Status! with
                {
                    BackendKind = ControllerCapabilityConstants.BackendSmc606Stream,
                    DriverFamily = ControllerCapabilityConstants.DriverSmc606Iec,
                    ExecutionModel = ControllerCapabilityConstants.ExecutionSegmentStream,
                    HardwareValidated = false
                }
            };
            vv.ApplyLiveState(client.LastSafetyBanner, CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in smcSnap, CobotShellHost.BadgeSim);
            Assert.False(vv.IsSimModeActive);

            // Wire payload proof under SMC606: LocateWorkpiece6d & InspectPostWeldBead MUST send without synthetic SIM keys
            tr.ClearSentTypes();
            Assert.True(vv.LocateWorkpiece6d(), $"LocateWorkpiece6d failed: {vv.LastErrorCode}");
            Assert.True(vv.InspectPostWeldBead(), $"InspectPostWeldBead failed: {vv.LastErrorCode}");
            var sentAfterSmc = tr.SnapshotSentRequests();
            var locReq = Assert.Single(sentAfterSmc, r => r.Type == "LOCATE_WORKPIECE_6D");
            Assert.NotNull(locReq.Payload);
            Assert.False(locReq.Payload!.ContainsKey("specular_outlier_ratio"));
            var inspReq = Assert.Single(sentAfterSmc, r => r.Type == "INSPECT_POSTWELD_BEAD");
            Assert.NotNull(inspReq.Payload);
            Assert.False(inspReq.Payload!.ContainsKey("bead_preset"));
            Assert.False(inspReq.Payload.ContainsKey("spatter_outlier_ratio"));
            Assert.False(inspReq.Payload.ContainsKey("noise_sigma_mm"));

            // 6) Disconnect revokes all standard TechPacks back to 0 (preserving custom pack)
            window.RequestSafeDisconnect();
            Dispatcher.UIThread.RunJobs();
            Assert.DoesNotContain(window.ShellHost.LoadedTechPacks, p => p.PackId == "pack.cobot.machine_tending");
            Assert.Contains(window.ShellHost.LoadedTechPacks, p => p.PackId == "pack.test.custom_keep");
            Assert.Equal(0, window.PolyScopePanel.PaletteButtonCount);
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void OmniCoreMainWindow_PreConnectedIpc12_AndLegacyV11V10_SyncTechPacksCorrectly()
    {
        // 1) Pre-connected ipc/1.2 client attached to new OmniCoreMainWindow(autoLoadStandardTechPacks: false) syncs immediately (Spec MINOR-2)
        using (var inner12 = new InMemoryMockTransport(new MockServerOptions(StartHomed: true)))
        using (var client12 = new CobotDaemonClient(inner12, staleTimeoutMs: 500))
        {
            Assert.True(client12.Connect("inmem://rep", "inmem://pub"));
            var w12 = new OmniCoreMainWindow(daemonClient: client12, autoLoadStandardTechPacks: false);
            try
            {
                w12.Show();
                Dispatcher.UIThread.RunJobs();
                Assert.Equal(3, w12.ShellHost.LoadedTechPacks.Count);
            }
            finally { w12.Close(); }
        }

        // 2) Legacy ipc/1.1 -> 3 fallback TechPacks; Legacy ipc/1.0 -> 0 TechPacks (Spec MINOR-3)
        foreach (string schema in new[] { IpcCodec.SchemaV11, IpcCodec.SchemaV10 })
        {
            using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            using var tr = new MutatingNegotiableTransport(inner)
            {
                RewriteReply = (type, _, reply) =>
                {
                    if (type == "HELLO" && reply.Payload is JsonObject hp)
                    {
                        var clone = (JsonObject)JsonNode.Parse(hp.ToJsonString())!;
                        clone["negotiated_version"] = schema;
                        clone["server_max_version"] = schema;
                        clone["supported_schemas"] = schema == IpcCodec.SchemaV10 ? new JsonArray(IpcCodec.SchemaV10) : new JsonArray(IpcCodec.SchemaV10, IpcCodec.SchemaV11);
                        clone.Remove("capabilities");
                        return reply with { SchemaVersion = schema, Payload = clone };
                    }
                    if (type == "GET_STATUS" && reply.Payload is JsonObject sp)
                    {
                        var clone = (JsonObject)JsonNode.Parse(sp.ToJsonString())!;
                        clone.Remove("backend_kind"); clone.Remove("driver_family"); clone.Remove("execution_model"); clone.Remove("hardware_validated");
                        return reply with { SchemaVersion = schema, Payload = clone };
                    }
                    return reply with { SchemaVersion = schema };
                }
            };
            using var client = new CobotDaemonClient(tr, staleTimeoutMs: 500);
            var win = new OmniCoreMainWindow(daemonClient: client, autoLoadStandardTechPacks: false);
            try
            {
                win.Show();
                Assert.True(client.Connect("inmem://rep", "inmem://pub"));
                Dispatcher.UIThread.RunJobs();
                Assert.Equal(schema, client.NegotiatedSchemaVersion);
                Assert.Equal(schema == IpcCodec.SchemaV11 ? 3 : 0, win.ShellHost.LoadedTechPacks.Count);
            }
            finally { win.Close(); }
        }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_CobotU4b_Ipc12Capabilities_ModelSwitch_Cia402Honesty_AndF058()
    {
        if (!string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal))
            return;

        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(pkgDir), $"ROBOTHMI_PACKAGES_DIR not found: {pkgDir}");

        string cobotExe = FindBuiltCobotExe();
        string runRoot = Path.Combine(Path.GetTempPath(), $"cobot_u4b_live_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins");
        string percDir = Path.Combine(dataRoot, "sessions", "sess_u4b_cobot_perc");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, pinDir, percDir }) Directory.CreateDirectory(d);
        foreach (var yf in Directory.GetFiles(pkgDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));

        Process? percProc = null, daemonProc = null;
        try
        {
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" })
                percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to start perception daemon.");
            var percErr = percProc.StandardError.ReadToEndAsync();
            string percEp = WaitReadyJsonField(percReady, percProc, percErr, "rep_endpoint", 8000);

            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "robot_package_e2_valid", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", "sess_u4b_cobot", "--operator-id", "op_cobot_u4b", "--ready-file", readyFile,
                "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500",
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "pub_endpoint", 8000);

            // 1) Real RobotHmi.Cobot.exe --headless-smoke must report schema=ipc/1.2 backend=[SIM] hw_val=False
            var appPsi = new ProcessStartInfo(cobotExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (var a in new[] { "--headless-smoke", $"--rep={repEp}", $"--pub={pubEp}" }) appPsi.ArgumentList.Add(a);
            using (var appProc = Process.Start(appPsi) ?? throw new InvalidOperationException("Failed to start RobotHmi.Cobot.exe."))
            {
                var outTask = appProc.StandardOutput.ReadToEndAsync();
                var errTask = appProc.StandardError.ReadToEndAsync();
                Assert.True(appProc.WaitForExit(15000));
                string appOut = await outTask;
                string appErr = await errTask;
                Assert.True(appProc.ExitCode == 0, $"smoke exit={appProc.ExitCode} out={appOut} err={appErr}");
                Assert.Contains("[COBOT_HEADLESS_SMOKE_PASS] schema=ipc/1.2", appOut);
                Assert.Contains("backend=[SIM]", appOut);
                Assert.Contains("hw_val=False", appOut);
            }

            // 2) Live CobotDaemonClient verifies ipc/1.2 4-group capabilities, model refresh, and decoupled CiA-402 honesty
            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 3000);
            Assert.True(client.Connect(repEp, pubEp));
            Assert.Equal(IpcCodec.SchemaV12, client.NegotiatedSchemaVersion);
            Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
            Assert.False(client.HardwareValidated);
            var c0 = client.LastCapabilities;
            Assert.NotNull(c0);
            Assert.Equal(ControllerCapabilityConstants.BackendSimulated, c0!.Backend.BackendKind);
            Assert.Equal(ControllerCapabilityConstants.DriverSimulatedDrive, c0.Backend.DriverFamily);
            Assert.Equal(ControllerCapabilityConstants.ExecutionCyclicSetpoint, c0.Backend.ExecutionModel);
            Assert.False(c0.Backend.HardwareValidated);
            Assert.False(c0.Process.LiveArcExecutionAuthorized);

            // Switch to 9-DOF model -> auto-refreshes GET_CONTROLLER_CAPABILITIES
            Assert.True(client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "ndof_workcell_6r_track_pos_9dof" }).Ok);
            var c9 = client.LastCapabilities;
            Assert.NotNull(c9);
            Assert.Equal("ndof_workcell_6r_track_pos_9dof", c9!.Morphology.ActiveModelId);
            Assert.Equal(9, c9.Morphology.NumJoints);
            Assert.Equal(6, c9.Morphology.ArmDof);
            Assert.Equal(3, c9.Morphology.NumExternalAxes);

            // Switch back to 6-DOF robot, home, and step CiA-402 sim supervision -> MUST stay [SIM] & hw_val=false!
            Assert.True(client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" }).Ok);
            Assert.Equal("robot_package_e2_valid", client.LastCapabilities!.Morphology.ActiveModelId);
            Assert.True(client.SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 }).Ok);
            var homeSw = Stopwatch.StartNew();
            while (homeSw.ElapsedMilliseconds < 12000)
            {
                var hs = client.PollNow();
                if (hs.Status is { IsHomed: true, RunnerState: "IDLE" }) break;
                await Task.Delay(30);
            }
            Assert.True(client.LastSnapshot.Status?.IsHomed == true);

            Assert.True(client.SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x0006, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false }).Ok);
            Assert.True(client.SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x0007, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false }).Ok);
            Assert.True(client.SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x000F, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false }).Ok);
            var postCia = client.PollNow();
            Assert.True(postCia.Wave8?.Cia402OperationEnabled == true);
            Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
            Assert.False(client.HardwareValidated);

            // 3) Sudden daemon kill -> F058 <= 250 ms & capabilities cleared fail-closed
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(client.TryBeginMixedJointJog(0, 8.0, 0.05));
            var killSw = Stopwatch.StartNew();
            daemonProc.Kill(entireProcessTree: true);
            Assert.True(daemonProc.WaitForExit(2000));
            _ = client.PollNow();
            killSw.Stop();

            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.Null(client.LastCapabilities);
            Assert.Equal(CobotShellHost.BadgeDisconnected, client.BackendDisplayBadge);
            Assert.True(killSw.Elapsed.TotalMilliseconds <= 250.0, $"F058 took {killSw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            Console.WriteLine($"[COBOT_U4B_LIVE_PASS] schema=ipc/1.2 backend=[SIM] hw_val=false f058_kill_ms={killSw.Elapsed.TotalMilliseconds:F2}");
        }
        finally
        {
            StopProcessGracefully(daemonProc, stopFile);
            StopProcessGracefully(percProc, percStop);
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int leaked = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length +
                     Process.GetProcessesByName(Path.GetFileNameWithoutExtension(percExe)).Length;
        Console.WriteLine($"[COBOT_U4B_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
        Assert.Equal(0, leaked);
    }

    private static void StopProcessGracefully(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop", Encoding.ASCII); if (!proc.WaitForExit(3000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
        proc.Dispose();
    }

    private static string FindBuiltCobotExe()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "RobotHmi.Cobot.sln"))) dir = dir.Parent;
        Assert.NotNull(dir);
        string exe = Path.Combine(dir!.FullName, "src", "RobotHmi.Cobot.App", "bin", "Release", "net8.0", "win-x64", "RobotHmi.Cobot.exe");
        Assert.True(File.Exists(exe), $"Built RobotHmi.Cobot.exe not found at {exe}");
        return exe;
    }

    private static string WaitReadyJsonField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited {proc.ExitCode}: {(errTask.Wait(1000) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyFile, Encoding.UTF8));
                    if (doc.RootElement.TryGetProperty(field, out var p) && p.ValueKind == JsonValueKind.String && !string.IsNullOrWhiteSpace(p.GetString()))
                        return p.GetString()!;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for '{field}' in {readyFile}.");
    }
}
