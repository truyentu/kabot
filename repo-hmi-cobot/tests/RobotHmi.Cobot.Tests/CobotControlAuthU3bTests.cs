using System.Diagnostics;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// KABOT-CONTROL-AUTH-U3B (R2) verification suite for repo-hmi-cobot (HMI SDK v0.1.6 / ICD-07 Exclusive Control Mastership):
/// - D1-A: CobotMastershipCoordinator (HMI_COBOT identity, Connect never auto-acquires, background renewal, 6 E-Stop immunity,
///   legacy IHmiIpcTransport compatibility, 25 Hz PUB eviction, compat motion cut, silent steal fallback, transport fault injection,
///   cross-thread _ioLock probe, non-blocking Disconnect under stalled RPC, F058 <= 250 ms).
/// - D2-A: PolyScopeXHeaderBar mastership pill + ControlMastershipPopoverView (masked ADMIN takeover, passcode hygiene,
///   zero token exposure on CobotControlAuthoritySnapshot), fail-closed UI gating on Footer/Mode/Move, System Info v0.1.6 + LEASE_SCOPED_ROLE,
///   and 2/2 closure of KABOT-IPC-CAPS-U4B-DEBT-01.
/// - Live 3-Process E2E against root robotcontroller_daemon.exe (compat + --require-mastership strict) + KUKA peer + STUDIO_READ_ONLY + F058 kill.
/// </summary>
public sealed class CobotControlAuthU3bTests
{
    private const string DevAdminPass = "kuka_admin";
    private const string DevExpertPass = "kuka_expert";

    private sealed class LegacyOnlyTransport(InMemoryMockTransport inner) : IHmiIpcTransport
    {
        public bool IsConnected => inner.IsConnected;
        public void Connect(string rep, string pub, int timeoutMs = 2000) => inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public void Dispose() => inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload, int timeoutMs = 2000) =>
            inner.SendRequest(type, correlationId, payload, timeoutMs);
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
    }

    private sealed class FaultingIdentityTransport(InMemoryMockTransport inner) : IIdentityAwareIpcTransport, ISchemaNegotiableIpcTransport
    {
        private readonly Queue<IpcEnvelopeDto> _injectedPub = new();
        private readonly object _sync = new();
        private readonly ManualResetEventSlim _disconnectAbort = new(false);
        public bool SuppressInnerPub { get; set; }
        public string? ThrowOnRequestType { get; set; }
        public string? DropSilentlyOnRequestType { get; set; }
        public int DelayMsOnRequestType { get; set; }
        public string? DelayRequestType { get; set; }
        public ManualResetEventSlim? EnteredDelayedRequest { get; set; }

        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }

        public void InjectPubEvent(IpcEnvelopeDto env) { lock (_sync) _injectedPub.Enqueue(env); }
        public void Connect(string rep, string pub, int timeoutMs = 2000) { _disconnectAbort.Reset(); inner.Connect(rep, pub, timeoutMs); }
        public void Disconnect() { _disconnectAbort.Set(); inner.Disconnect(); }
        public void Dispose() { _disconnectAbort.Set(); _disconnectAbort.Dispose(); inner.Dispose(); }

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload, int timeoutMs = 2000) =>
            SendRequest(type, correlationId, payload, null, timeoutMs);

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload, IpcRequestIdentity? identity, int timeoutMs = 2000)
        {
            if (string.Equals(type, ThrowOnRequestType, StringComparison.Ordinal))
            {
                ThrowOnRequestType = null;
                inner.Disconnect();
                throw new IOException($"injected_transport_fault_on_{type}");
            }
            if (string.Equals(type, DropSilentlyOnRequestType, StringComparison.Ordinal))
            {
                DropSilentlyOnRequestType = null;
                inner.Disconnect();
                return new IpcEnvelopeDto(SchemaVersion, "ERROR", correlationId, 1, new JsonObject { ["ok"] = false, ["error_code"] = "DISCONNECTED", ["detail"] = "silent_drop" });
            }
            if (DelayMsOnRequestType > 0 && string.Equals(type, DelayRequestType, StringComparison.Ordinal))
            {
                EnteredDelayedRequest?.Set();
                if (_disconnectAbort.Wait(DelayMsOnRequestType))
                    throw new IOException("stalled_rpc_aborted_by_disconnect");
            }
            return inner.SendRequest(type, correlationId, payload, identity, timeoutMs);
        }

        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
        {
            lock (_sync)
            {
                if (_injectedPub.Count > 0) { envelope = _injectedPub.Dequeue(); return true; }
            }
            if (SuppressInnerPub) { envelope = null; return false; }
            return inner.TryPollEvent(out envelope, timeoutMs);
        }
    }

    private sealed class CountingViewportAdapter : IScene3DViewportAdapter
    {
        private int _syncCalls;
        public int SyncCalls => Volatile.Read(ref _syncCalls);
        public event EventHandler<ScenePickEventArgs>? EntityPicked;
        public void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph) => Interlocked.Increment(ref _syncCalls);
        public void SetHighlightSpan(in SourceSpanDto activeSpan) { }
        public void SuppressUnusedEventWarning() => _ = EntityPicked;
    }

    private sealed class DummyTechPack : ITechPack
    {
        public TechPackDescriptor Descriptor { get; } = new("pack.u3b.debt01", "Debt01 Pack", "0.1.6", ["ipc/1.1"], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) =>
            routes.RegisterRoute(new ShellRouteDescriptor("techpack/u3b-debt01", "Debt01", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct) => ValueTask.CompletedTask;
    }

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));

    private static bool WaitUntil(Func<bool> predicate, int timeoutMs = 2500, int stepMs = 15, bool pumpAvalonia = false)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (pumpAvalonia) Dispatcher.UIThread.RunJobs();
            if (predicate()) return true;
            Thread.Sleep(stepMs);
        }
        if (pumpAvalonia) Dispatcher.UIThread.RunJobs();
        return predicate();
    }

    [Fact]
    public void ConnectNeverAutoAcquires_CompatAndStrict_SixEmergencyStopsImmune_AndLegacyStubSupported()
    {
        // 1) Compat mode: Connect never auto-acquires, mutators allowed, identity = HMI_COBOT ("cobot-hmi-*")
        using (var trCompat = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var client = new CobotDaemonClient(trCompat, staleTimeoutMs: 500))
        {
            Assert.StartsWith("cobot-hmi-", client.LocalClientId, StringComparison.Ordinal);
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            var a = client.ControlAuthority;
            Assert.True(a.Connected);
            Assert.True(a.Supported);
            Assert.True(a.IdentityAwareTransport);
            Assert.Equal(ControlAuthorityClientKind.HmiCobot, a.LocalClientKind);
            Assert.False(a.StrictMode);
            Assert.False(a.MastershipActive);
            Assert.False(a.IsLocalHolder);
            Assert.True(a.CanDispatchMutators);
            Assert.True(client.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 1, ["value"] = true }).Ok);
        }

        // 2) Strict mode: Connect never auto-acquires; mutators fail-closed; read-only + ALL 6 E-Stop commands stay immune
        using (var trStrict = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: true)))
        using (var client = new CobotDaemonClient(trStrict, staleTimeoutMs: 500))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            var a = client.ControlAuthority;
            Assert.True(a.Connected);
            Assert.True(a.Supported);
            Assert.True(a.StrictMode);
            Assert.False(a.MastershipActive);
            Assert.False(a.IsLocalHolder);
            Assert.False(a.CanDispatchMutators);

            // Mutators MUST fail closed
            var mutDo = client.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 1, ["value"] = true });
            Assert.False(mutDo.Ok);
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, mutDo.ErrorCode);
            Assert.False(client.TryBeginMixedJointJog(0, 5.0, 0.05));
            var bstep = client.StepBackwardHoldLease();
            Assert.False(bstep.Ok);
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, bstep.ErrorCode);
            var role = client.SwitchUserRole(HmiUserRole.Expert, DevExpertPass);
            Assert.False(role.Ok);
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, role.ErrorCode);
            var keepAliveTrue = client.SendCommand("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = true });
            Assert.False(keepAliveTrue.Ok);
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, keepAliveTrue.ErrorCode);

            // Read-only commands MUST succeed without mastership
            Assert.True(client.SendCommand("GET_STATUS").Ok);
            Assert.True(client.SendCommand("GET_CONTROLLER_CAPABILITIES").Ok);
            Assert.True(client.SendCommand("GET_CONTROL_AUTHORITY_STATE").Ok);

            // All 6 EMERGENCY_STOP commands MUST NEVER be blocked by mastership; ESTOP also bypasses client mastership gate
            Assert.True(client.SendCommand("JOG_STOP").Ok);
            Assert.True(client.SendCommand("STOP_JOB").Ok);
            Assert.True(client.SendCommand("STOP_HOMING").Ok);
            Assert.True(client.SendCommand("WELD_ARC_STOP").Ok);
            Assert.True(client.SendCommand("DISARM_VLA_STREAM").Ok);
            Assert.True(client.SendCommand("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = false }).Ok);
            Assert.NotEqual(ControlAuthorityConstants.ErrorControlAuthorityDenied, client.SendCommand("ESTOP").ErrorCode);
        }

        // 3) Legacy IHmiIpcTransport stub (non-IIdentityAwareIpcTransport): Connect works, Acquire fails closed cleanly
        using (var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var legacy = new LegacyOnlyTransport(inner))
        using (var client = new CobotDaemonClient(legacy, staleTimeoutMs: 500))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            Assert.False(client.ControlAuthority.IdentityAwareTransport);
            Assert.False(client.AcquireMastership());
            Assert.Equal("IDENTITY_TRANSPORT_UNSUPPORTED", client.ControlAuthority.LastErrorCode);
        }
    }

    [Fact]
    public async Task RealTcpMockServer_StrictLifecycle_BackgroundRenewal_Mutate_Release_AndGracefulDisconnect()
    {
        using var server = new ZmtpMockServer(new MockServerOptions(StartHomed: true, RequireMastership: true, DefaultMastershipTtlMs: 450u));
        server.Start();
        using var client = new CobotDaemonClient(staleTimeoutMs: 500, requestTimeoutMs: 2000, clientId: "cobot-hmi-life01");
        using var observer = new ZmtpIpcV11Client(500);
        observer.ConfigureClientIdentity("kuka-obs-01", ControlAuthorityClientKind.HmiKuka);

        Assert.True(client.Connect(server.RepEndpoint, server.PubEndpoint));
        _ = observer.Connect(server.RepEndpoint, server.PubEndpoint, 2000, IpcCodec.SchemaV12);
        Assert.False(client.ControlAuthority.IsLocalHolder);
        Assert.False(client.ControlAuthority.CanDispatchMutators);

        // Explicit acquire with 450 ms TTL
        Assert.True(client.AcquireMastership(450u));
        Assert.True(client.ControlAuthority.IsLocalHolder);
        Assert.Equal(1UL, client.ControlAuthority.LeaseEpoch);
        Assert.Equal(450u, client.ControlAuthority.LeaseTtlMs);
        Assert.True(client.ControlAuthority.CanDispatchMutators);

        // Background renewal on 25 Hz pump keeps 450 ms lease alive > 900 ms (2x TTL)
        await Task.Delay(900);
        Assert.True(client.ControlAuthority.IsLocalHolder, $"Lease expired unexpectedly: {client.ControlAuthority.LastTransitionReason} / {client.ControlAuthority.LastErrorCode}");
        Assert.Equal(1UL, client.ControlAuthority.LeaseEpoch);

        // Elevate role, touch deadman, jog, and write DO
        Assert.True(client.SwitchUserRole(HmiUserRole.Expert, DevExpertPass).Ok);
        client.SetWindowFocus(true);
        client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(client.TouchDeadmanHeld);
        Assert.True(client.TryBeginMixedJointJog(0, 6.0, 0.05));
        Assert.True(client.IsJogOrBstepActive);
        Assert.True(client.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 2, ["value"] = true }).Ok);

        // Release mastership -> cuts local motion & resets daemon role to OPERATOR
        Assert.True(client.ReleaseMastership());
        Assert.False(client.ControlAuthority.IsLocalHolder);
        Assert.False(client.ControlAuthority.MastershipActive);
        Assert.False(client.ControlAuthority.CanDispatchMutators);
        Assert.False(client.TouchDeadmanHeld);
        Assert.False(client.IsJogOrBstepActive);
        var postRelSnap = client.PollNow();
        Assert.Equal(HmiUserRoleWire.Operator, postRelSnap.BurstStatus?.UserRole);

        // Re-acquire (monotonic epoch 3 after acquire=1 -> release=2 -> acquire=3), then graceful Disconnect() -> releases lease immediately
        Assert.True(client.AcquireMastership(1500u));
        Assert.Equal(3UL, client.ControlAuthority.LeaseEpoch);
        client.Disconnect();
        Assert.False(client.IsConnected);
        Assert.False(client.ControlAuthority.Connected);
        var obsState = observer.GetControlAuthorityState(2000);
        Assert.NotNull(obsState);
        Assert.False(obsState!.Authority.MastershipActive);
    }

    [Fact]
    public void RealTcpMockServer_TwoClientContention_25HzPubEviction_CompatMotionCut_AndAdminTakeover()
    {
        using var server = new ZmtpMockServer(new MockServerOptions(StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u));
        server.Start();
        using var cobot = new CobotDaemonClient(staleTimeoutMs: 500, requestTimeoutMs: 2000, clientId: "cobot-hmi-cnt01");
        using var kukaPeer = new ZmtpIpcV11Client(500);
        kukaPeer.ConfigureClientIdentity("kuka-hmi-peer01", ControlAuthorityClientKind.HmiKuka);

        Assert.True(cobot.Connect(server.RepEndpoint, server.PubEndpoint));
        _ = kukaPeer.Connect(server.RepEndpoint, server.PubEndpoint, 2000, IpcCodec.SchemaV12);

        // Compat active motion BEFORE peer acquires mastership
        cobot.SetWindowFocus(true);
        cobot.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(cobot.TryBeginMixedJointJog(0, 5.0, 0.05));
        Assert.True(cobot.IsJogOrBstepActive);

        // KUKA peer acquires -> 25 Hz pump receives evt-auth-* PUB -> Cobot cuts compat motion immediately!
        Assert.NotNull(kukaPeer.AcquireControlMastership("kuka-hmi-peer01", ControlAuthorityClientKind.HmiKuka, 3000u));
        Assert.True(WaitUntil(() => cobot.ControlAuthority.HeldByOther && !cobot.IsJogOrBstepActive && !cobot.TouchDeadmanHeld, 2000),
            $"Expected 25 Hz PUB eviction to cut compat motion: auth={cobot.ControlAuthority}, jog={cobot.IsJogOrBstepActive}, dm={cobot.TouchDeadmanHeld}");
        Assert.Equal("kuka-hmi-peer01", cobot.ControlAuthority.HolderClientId);
        Assert.Equal("HMI_KUKA", cobot.ControlAuthority.HolderClientKind);
        Assert.False(cobot.ControlAuthority.CanDispatchMutators);

        // Wrong ADMIN passcode rejected
        Assert.False(cobot.ForceTakeoverMastership("wrong_passcode"));
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, cobot.ControlAuthority.LastErrorCode);
        Assert.Contains("admin_passcode", cobot.ControlAuthority.LastErrorDetail, StringComparison.OrdinalIgnoreCase);
        Assert.True(cobot.ControlAuthority.HeldByOther);

        // Valid ADMIN takeover succeeds
        Assert.True(cobot.ForceTakeoverMastership(DevAdminPass, 3000u));
        Assert.True(cobot.ControlAuthority.IsLocalHolder);
        Assert.Equal("force_takeover", cobot.ControlAuthority.LastTransitionReason);
        Assert.Equal("", cobot.ControlAuthority.LastErrorCode);

        // Engage motion again, then KUKA force-takes over back -> Cobot cuts motion via evt-auth-* PUB
        cobot.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(cobot.TryBeginMixedJointJog(0, 5.0, 0.05));
        Assert.True(cobot.IsJogOrBstepActive);
        Assert.NotNull(kukaPeer.AcquireControlMastership("kuka-hmi-peer01", ControlAuthorityClientKind.HmiKuka, 3000u, force: true, adminPasscode: DevAdminPass));
        Assert.True(WaitUntil(() => cobot.ControlAuthority.HeldByOther && !cobot.IsJogOrBstepActive && !cobot.TouchDeadmanHeld, 2000),
            "Expected reverse takeover PUB to evict Cobot and cut active motion.");
    }

    [Fact]
    public void RealTcpMockServer_SilentPeerSteal_BstepAndSendCommandFallback_AndNoStaleAuthorityError()
    {
        using var innerCobot = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u));
        using var faultTr = new FaultingIdentityTransport(innerCobot) { SuppressInnerPub = true };
        using var cobot = new CobotDaemonClient(faultTr, staleTimeoutMs: 500, requestTimeoutMs: 2000, clientId: "cobot-hmi-sil01");
        var kukaId = new IpcRequestIdentity("kuka-hmi-steal01", ControlAuthorityConstants.ClientKindHmiKuka);

        Assert.True(cobot.Connect("inmem://rep", "inmem://pub"));

        // Case 0: Wrong passcode error on Acquire must NOT contaminate subsequent mutators after Cobot acquires cleanly
        Assert.True(innerCobot.SendRequest("ACQUIRE_CONTROL_MASTERSHIP", "k-acq-0", new JsonObject { ["lease_ttl_ms"] = 3000 }, kukaId).IsOk);
        _ = cobot.RefreshControlAuthority();
        Assert.False(cobot.ForceTakeoverMastership("bad_pass"));
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, cobot.ControlAuthority.LastErrorCode);
        Assert.True(cobot.ForceTakeoverMastership(DevAdminPass, 3000u));
        Assert.Equal("", cobot.ControlAuthority.LastErrorCode);
        Assert.True(cobot.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 1, ["value"] = true }).Ok);

        // Case A: Silent peer steal (PUB suppressed!) -> StepBackwardHoldLease hits server rejection -> refreshes -> CONTROL_AUTHORITY_DENIED & cuts motion
        cobot.SetWindowFocus(true);
        cobot.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(innerCobot.SendRequest("ACQUIRE_CONTROL_MASTERSHIP", "k-acq-1", new JsonObject { ["lease_ttl_ms"] = 3000, ["force"] = true, ["admin_passcode"] = DevAdminPass }, kukaId).IsOk);
        var bstepRes = cobot.StepBackwardHoldLease();
        Assert.False(bstepRes.Ok);
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, bstepRes.ErrorCode);
        Assert.True(cobot.ControlAuthority.HeldByOther);
        Assert.False(cobot.TouchDeadmanHeld);

        // Case B: Re-acquire, silent peer steal again -> SendCommand("SET_DIGITAL_OUTPUT_SAFE") hits server rejection -> refreshes -> CONTROL_AUTHORITY_DENIED
        Assert.True(cobot.ForceTakeoverMastership(DevAdminPass, 3000u));
        Assert.True(innerCobot.SendRequest("ACQUIRE_CONTROL_MASTERSHIP", "k-acq-2", new JsonObject { ["lease_ttl_ms"] = 3000, ["force"] = true, ["admin_passcode"] = DevAdminPass }, kukaId).IsOk);
        var doRes = cobot.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 3, ["value"] = true });
        Assert.False(doRes.Ok);
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, doRes.ErrorCode);
        Assert.True(cobot.ControlAuthority.HeldByOther);

        // Case C (MAJOR-1 regression): Re-acquire, start jog with deadman held, silent peer steal -> JOG_KEEPALIVE / next jog MUST cut jog AND release Touch Deadman!
        Assert.True(cobot.ForceTakeoverMastership(DevAdminPass, 3000u));
        cobot.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
        Assert.True(cobot.TryBeginMixedJointJog(0, 5.0, 0.05));
        Assert.True(cobot.TouchDeadmanHeld);
        Assert.True(innerCobot.SendRequest("ACQUIRE_CONTROL_MASTERSHIP", "k-acq-3", new JsonObject { ["lease_ttl_ms"] = 3000, ["force"] = true, ["admin_passcode"] = DevAdminPass }, kukaId).IsOk);
        Assert.True(WaitUntil(() => !cobot.IsJogOrBstepActive && !cobot.TouchDeadmanHeld && cobot.ControlAuthority.HeldByOther, 1500),
            $"Expected silent steal during jog keepalive to release deadman: jog={cobot.IsJogOrBstepActive}, dm={cobot.TouchDeadmanHeld}, auth={cobot.ControlAuthority}");
        Assert.Equal(DeadmanSwitchPosition.Released, cobot.TouchDeadmanPosition);
    }

    [Fact]
    public void FaultInjection_TransportDisconnectDuringAuthorityRefresh_FailClosedWithoutThrowing()
    {
        var kukaId = new IpcRequestIdentity("kuka-hmi-flt01", ControlAuthorityConstants.ClientKindHmiKuka);

        // Case 1: evt-auth-* PUB -> GET_CONTROL_AUTHORITY_STATE throws IOException inside PollNow()
        using (var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u)))
        using (var tr = new FaultingIdentityTransport(inner))
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, clientId: "cobot-hmi-flt1"))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            tr.InjectPubEvent(new IpcEnvelopeDto(IpcCodec.SchemaV12, "STATUS", "evt-auth-1", 1, new JsonObject { ["reason"] = "taken_over" }));
            tr.ThrowOnRequestType = "GET_CONTROL_AUTHORITY_STATE";
            var snap = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.Disconnected, snap.Freshness);
            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.False(client.ControlAuthority.Connected);
        }

        // Case 2: Rejected STEP_BACKWARD_HOLD_LEASE -> fallback GET_CONTROL_AUTHORITY_STATE throws IOException -> DISCONNECTED
        using (var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u)))
        using (var tr = new FaultingIdentityTransport(inner) { SuppressInnerPub = true })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, clientId: "cobot-hmi-flt2"))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            Assert.True(client.AcquireMastership(3000u));
            client.SetWindowFocus(true);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(inner.SendRequest("ACQUIRE_CONTROL_MASTERSHIP", "k-flt-2", new JsonObject { ["lease_ttl_ms"] = 3000, ["force"] = true, ["admin_passcode"] = DevAdminPass }, kukaId).IsOk);
            tr.ThrowOnRequestType = "GET_CONTROL_AUTHORITY_STATE";
            var res = client.StepBackwardHoldLease();
            Assert.False(res.Ok);
            Assert.Equal("DISCONNECTED", res.ErrorCode);
            Assert.False(client.IsConnected);
            Assert.False(client.ControlAuthority.Connected);
        }

        // Case 3: Rejected SET_DIGITAL_OUTPUT_SAFE -> fallback GET_CONTROL_AUTHORITY_STATE throws IOException -> DISCONNECTED
        using (var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u)))
        using (var tr = new FaultingIdentityTransport(inner) { SuppressInnerPub = true })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, clientId: "cobot-hmi-flt3"))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            Assert.True(client.AcquireMastership(3000u));
            Assert.True(inner.SendRequest("ACQUIRE_CONTROL_MASTERSHIP", "k-flt-3", new JsonObject { ["lease_ttl_ms"] = 3000, ["force"] = true, ["admin_passcode"] = DevAdminPass }, kukaId).IsOk);
            tr.ThrowOnRequestType = "GET_CONTROL_AUTHORITY_STATE";
            var res = client.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 1, ["value"] = true });
            Assert.False(res.Ok);
            Assert.Equal("DISCONNECTED", res.ErrorCode);
            Assert.False(client.IsConnected);
            Assert.False(client.ControlAuthority.Connected);
        }

        // Case 4 (MAJOR-3 + MAJOR-2 regression): Silent socket drop (no throw!) during GET_CONTROL_AUTHORITY_STATE in PollNow() MUST fail closed (NEVER ConnectedFresh) and fire AuthorityChanged(Connected=false)
        using (var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u)))
        using (var tr = new FaultingIdentityTransport(inner))
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, clientId: "cobot-hmi-flt4"))
        {
            bool sawDisconnectedAuthEvt = false;
            client.AuthorityChanged += (_, a) => { if (!a.Connected) sawDisconnectedAuthEvt = true; };
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            tr.InjectPubEvent(new IpcEnvelopeDto(IpcCodec.SchemaV12, "STATUS", "evt-auth-4", 1, new JsonObject { ["reason"] = "taken_over" }));
            tr.DropSilentlyOnRequestType = "GET_CONTROL_AUTHORITY_STATE";
            var snap = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.Disconnected, snap.Freshness);
            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.False(client.ControlAuthority.Connected);
            Assert.True(sawDisconnectedAuthEvt, "Expected AuthorityChanged(Connected=false) on silent drop during authority refresh.");
        }

        // Case 5 (MAJOR-4 regression): Stalled GET_STATUS + evt-auth-* under staleTimeoutMs=250 does NOT double _pollBudgetMs (> 250 ms)
        using (var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u)))
        using (var tr = new FaultingIdentityTransport(inner))
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 250, requestTimeoutMs: 1000, clientId: "cobot-hmi-flt5"))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            tr.InjectPubEvent(new IpcEnvelopeDto(IpcCodec.SchemaV12, "STATUS", "evt-auth-5", 1, new JsonObject { ["reason"] = "taken_over" }));
            tr.DelayRequestType = "GET_STATUS";
            tr.DelayMsOnRequestType = 165;
            var sw = Stopwatch.StartNew();
            var snap = client.PollNow();
            sw.Stop();
            Assert.NotEqual(ConnectionFreshnessState.ConnectedFresh, snap.Freshness);
            Assert.True(sw.ElapsedMilliseconds <= 250, $"Stalled poll + evt-auth-* took {sw.ElapsedMilliseconds} ms > 250 ms F058 budget!");
        }
    }

    [Fact]
    public async Task Concurrency_ConnectDisposeRace_NonBlockingDisconnectUnderStalledRpc_AndCrossThreadIoLockProbe()
    {
        // 1) Cross-thread _ioLock probe inside AuthorityChanged: calling SendCommand("GET_STATUS") from another thread MUST NOT deadlock
        using (var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, clientId: "cobot-hmi-probe"))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            using var probeDone = new ManualResetEventSlim(false);
            bool probed = false;
            client.AuthorityChanged += (_, snap) =>
            {
                if (!probed && snap.IsLocalHolder)
                {
                    probed = true;
                    var t = Task.Run(() => { Assert.True(client.SendCommand("GET_STATUS").Ok); probeDone.Set(); });
                    Assert.True(probeDone.Wait(1500), "Deadlock detected: AuthorityChanged fired while holding _ioLock!");
                    t.Wait(500);
                }
            };
            Assert.True(client.AcquireMastership(2000u));
            Assert.True(probeDone.IsSet);
        }

        // 2) Non-blocking Disconnect() under 3000 ms stalled RPC while holding lease (B25-DEBT-02 regression)
        using (var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var entered = new ManualResetEventSlim(false))
        using (var tr = new FaultingIdentityTransport(inner)
        {
            DelayRequestType = "SET_DIGITAL_OUTPUT_SAFE",
            DelayMsOnRequestType = 1500,
            EnteredDelayedRequest = entered
        })
        using (var client = new CobotDaemonClient(tr, staleTimeoutMs: 500, requestTimeoutMs: 3000, clientId: "cobot-hmi-stall"))
        {
            Assert.True(client.Connect("inmem://rep", "inmem://pub"));
            Assert.True(client.AcquireMastership(3000u));
            var slowRpc = Task.Run(() => client.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 1, ["value"] = true }));
            Assert.True(entered.Wait(1500));
            var sw = Stopwatch.StartNew();
            client.Disconnect();
            sw.Stop();
            Assert.True(sw.ElapsedMilliseconds < 400, $"Disconnect blocked {sw.ElapsedMilliseconds} ms >= 400 ms under stalled RPC!");
            Assert.False(client.IsConnected);
            Assert.False(client.ControlAuthority.Connected);
            await slowRpc;
        }

        // 3) Concurrent Connect / Dispose race settles cleanly to Connected = false
        for (int i = 0; i < 6; i++)
        {
            using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            var cli = new CobotDaemonClient(tr, staleTimeoutMs: 500, clientId: $"cobot-hmi-rc{i:00}");
            var t1 = Task.Run(() => { for (int k = 0; k < 3; k++) _ = cli.Connect("inmem://rep", "inmem://pub"); });
            var t2 = Task.Run(() => { Thread.Sleep(5); cli.Dispose(); });
            await Task.WhenAll(t1, t2);
            Assert.False(cli.IsConnected);
            Assert.False(cli.ControlAuthority.Connected);
        }
    }

    [Fact]
    public void Timing_F058SuddenDisconnectWhileHoldingMastership_Within250Ms_AndClearsLease()
    {
        double maxMs = 0.0;
        for (int i = 0; i < 15; i++)
        {
            using var server = new ZmtpMockServer(new MockServerOptions(StartHomed: true, RequireMastership: true, DefaultMastershipTtlMs: 3000u));
            server.Start();
            using var client = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: $"cobot-hmi-f58{i:00}");
            Assert.True(client.Connect(server.RepEndpoint, server.PubEndpoint), $"Iteration {i}: Connect failed");
            Assert.True(client.AcquireMastership(3000u), $"Iteration {i}: AcquireMastership failed: {client.ControlAuthority.LastErrorCode}");
            client.SetWindowFocus(true);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(WaitUntil(() => client.TryBeginMixedJointJog(0, 5.0, 0.05), 500, 10), $"Iteration {i}: TryBeginMixedJointJog failed: {client.LastJogError}");

            var sw = Stopwatch.StartNew();
            server.Stop();
            _ = client.PollNow();
            sw.Stop();

            Assert.False(client.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, client.LastSafetyBanner.State);
            Assert.True(client.LastSafetyBanner.MotionLocked);
            Assert.False(client.ControlAuthority.Connected);
            Assert.False(client.ControlAuthority.IsLocalHolder);
            if (sw.Elapsed.TotalMilliseconds > maxMs) maxMs = sw.Elapsed.TotalMilliseconds;
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Iteration {i}: F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
        }
        Console.WriteLine($"[COBOT_U3B_F058_TIMING] iterations=15 max_ms={maxMs:F2}");
    }

    [AvaloniaFact]
    public async Task HeadlessAvalonia_HeaderBarMastershipPill_PopoverAdminTakeover_PasscodeHygiene_U4bDebt01Closure_AndTokenReflection()
    {
        // 0) Reflection gate: ZERO Token / Passcode properties exposed on CobotControlAuthoritySnapshot
        var forbiddenProps = typeof(CobotControlAuthoritySnapshot).GetProperties()
            .Where(p => p.Name.Contains("Token", StringComparison.OrdinalIgnoreCase) ||
                        p.Name.Contains("Passcode", StringComparison.OrdinalIgnoreCase))
            .ToArray();
        Assert.Empty(forbiddenProps);

        using var server = new ZmtpMockServer(new MockServerOptions(StartHomed: true, RequireMastership: true, DefaultMastershipTtlMs: 3000u));
        server.Start();
        using var client = new CobotDaemonClient(staleTimeoutMs: 500, requestTimeoutMs: 2000, clientId: "cobot-hmi-ui01");
        using var kukaPeer = new ZmtpIpcV11Client(500);
        kukaPeer.ConfigureClientIdentity("kuka-hmi-ui01", ControlAuthorityClientKind.HmiKuka);
        _ = kukaPeer.Connect(server.RepEndpoint, server.PubEndpoint, 2000, IpcCodec.SchemaV12);

        var window = new OmniCoreMainWindow(daemonClient: client, autoLoadStandardTechPacks: false);
        try
        {
            window.Show();
            Dispatcher.UIThread.RunJobs();
            Assert.Equal("AUTH: OFFLINE", window.HeaderBar.DisplayedMastershipBadge);

            // 1) Strict connect without acquire -> REQ MASTER, mutators locked, STOP / Stop Homing / PANIC unconditional
            Assert.True(client.Connect(server.RepEndpoint, server.PubEndpoint));
            Assert.True(WaitUntil(() => window.HeaderBar.DisplayedMastershipBadge == "REQ MASTER", 2000, pumpAvalonia: true));
            Assert.False(window.FooterBar.PlayButton.IsEnabled);
            Assert.True(window.FooterBar.StopButton.IsEnabled);
            Assert.True(window.FooterBar.Popover.StopHomingButton.IsEnabled);
            Assert.False(window.MoveSidebar.DeadmanHoldButton.IsEnabled);
            Assert.True(window.MoveSidebar.DeadmanPanicButton.IsEnabled);
            window.MoveSidebar.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.False(client.TouchDeadmanHeld);
            Assert.Equal(DeadmanSwitchPosition.Released, window.MoveSidebar.DisplayedDeadmanPosition);
            Assert.False(window.ModeDrawer.ManualT1Button.IsEnabled);
            Assert.False(window.ModeDrawer.ExpertRoleButton.IsEnabled);

            // 2) KUKA peer acquires -> HELD: KUKA + masked AdminPasscodeBox enabled
            Assert.NotNull(kukaPeer.AcquireControlMastership("kuka-hmi-ui01", ControlAuthorityClientKind.HmiKuka, 3000u));
            Assert.True(WaitUntil(() => window.HeaderBar.DisplayedMastershipBadge == "HELD: KUKA", 2000, pumpAvalonia: true));
            var pop = window.HeaderBar.MastershipPopover;
            Assert.True(pop.CanForceTakeover);
            Assert.Equal('•', pop.AdminPasscodeBox.PasswordChar);
            Assert.True(pop.AdminPasscodeBox.IsEnabled);
            Assert.True(pop.AdminTakeoverButton.IsEnabled);

            // 3) Real button click with wrong passcode -> rejected & box cleared immediately (0 plaintext retention)
            pop.AdminPasscodeBox.Text = "wrong_secret_99";
            Click(pop.AdminTakeoverButton);
            Assert.True(WaitUntil(() => !string.IsNullOrEmpty(pop.DisplayedNotice) && pop.DisplayedNotice.Contains(ControlAuthorityConstants.ErrorControlAuthorityDenied, StringComparison.Ordinal), 2000, pumpAvalonia: true));
            Assert.Equal("", pop.AdminPasscodeBox.Text);
            Assert.DoesNotContain("wrong_secret_99", pop.DisplayedNotice, StringComparison.Ordinal);

            // 4) Real button click with valid ADMIN passcode -> MASTER, box cleared, "ADMIN takeover confirmed", zero passcode leak
            pop.AdminPasscodeBox.Text = DevAdminPass;
            Click(pop.AdminTakeoverButton);
            Assert.True(WaitUntil(() => window.HeaderBar.DisplayedMastershipBadge == "MASTER" && pop.DisplayedNotice.Contains("ADMIN takeover confirmed", StringComparison.Ordinal), 2500, pumpAvalonia: true));
            Assert.Equal("", pop.AdminPasscodeBox.Text);
            Assert.False(pop.AdminPasscodeBox.IsEnabled);
            Assert.DoesNotContain(DevAdminPass, pop.DisplayedHeadline, StringComparison.Ordinal);
            Assert.DoesNotContain(DevAdminPass, pop.DisplayedSummary, StringComparison.Ordinal);
            Assert.DoesNotContain(DevAdminPass, pop.DisplayedNotice, StringComparison.Ordinal);
            Assert.DoesNotContain(DevAdminPass, window.ModelBackupView.SystemInfoSummary, StringComparison.Ordinal);

            // Mutators unlock & System Info shows v0.1.6 + LEASE_SCOPED_ROLE (mastership=true) + Mastership: MASTER
            Assert.True(window.MoveSidebar.DeadmanHoldButton.IsEnabled);
            Assert.True(window.ModeDrawer.ExpertRoleButton.IsEnabled);
            Assert.Contains("v0.1.6", window.ModelBackupView.SystemInfoSummary, StringComparison.Ordinal);
            Assert.Contains("LEASE_SCOPED_ROLE (mastership=true)", window.ModelBackupView.SystemInfoSummary, StringComparison.Ordinal);
            Assert.Contains("Mastership: MASTER", window.ModelBackupView.SystemInfoSummary, StringComparison.Ordinal);

            // 5) Reverse KUKA takeover -> "ADMIN takeover confirmed" notice auto-clears via _authNoticeSig!
            Assert.NotNull(kukaPeer.AcquireControlMastership("kuka-hmi-ui01", ControlAuthorityClientKind.HmiKuka, 3000u, force: true, adminPasscode: DevAdminPass));
            Assert.True(WaitUntil(() => window.HeaderBar.DisplayedMastershipBadge == "HELD: KUKA", 2000, pumpAvalonia: true));
            Assert.DoesNotContain("ADMIN takeover confirmed", pop.DisplayedNotice, StringComparison.Ordinal);

            // Flyout.Closed clears AdminPasscodeBox (Spec MINOR-5)
            pop.AdminPasscodeBox.Text = "flyout_secret_tmp";
            window.HeaderBar.MastershipPillButton.Flyout!.ShowAt(window.HeaderBar.MastershipPillButton);
            Dispatcher.UIThread.RunJobs();
            window.HeaderBar.MastershipPillButton.Flyout.Hide();
            Dispatcher.UIThread.RunJobs();
            Assert.Equal("", pop.AdminPasscodeBox.Text);

            // DetachedFromVisualTree clears AdminPasscodeBox (Spec MINOR-5)
            var standalonePop = new ControlMastershipPopoverView();
            var hostWin = new Window { Content = standalonePop };
            hostWin.Show(); Dispatcher.UIThread.RunJobs();
            standalonePop.AdminPasscodeBox.Text = "detach_secret_tmp";
            hostWin.Content = null; Dispatcher.UIThread.RunJobs();
            Assert.Equal("", standalonePop.AdminPasscodeBox.Text);
            hostWin.Close();

            // Capture a real fresh telemetry snapshot before disconnect for U4B-DEBT-01 checks
            var liveFreshSnap = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, liveFreshSnap.Freshness);

            // Typing into AdminPasscodeBox then RequestSafeDisconnect clears sensitive inputs
            pop.AdminPasscodeBox.Text = "temp_typed_pass";
            window.RequestSafeDisconnect();
            Dispatcher.UIThread.RunJobs();
            Assert.Equal("", pop.AdminPasscodeBox.Text);
            Assert.Equal("AUTH: OFFLINE", window.HeaderBar.DisplayedMastershipBadge);

            // 6) KABOT-IPC-CAPS-U4B-DEBT-01 #1: RobotStatePopoverView displays live backendBadge (zero hardcoded [SIM])
            var evalSafe = new SafetyBannerEvaluation(SafetyBannerState.SafeReady, "SAFE", false, false, "SAFE");
            window.FooterBar.Popover.ApplyLiveState(evalSafe, CellOperatingMode.ManualT1, true, in liveFreshSnap, true, CobotShellHost.BadgeUnvalidatedSmc606);
            Assert.Contains(CobotShellHost.BadgeUnvalidatedSmc606, window.FooterBar.Popover.DisplayedCia402Summary, StringComparison.Ordinal);
            Assert.DoesNotContain("[SIM]", window.FooterBar.Popover.DisplayedCia402Summary, StringComparison.Ordinal);
            window.FooterBar.Popover.ApplyLiveState(evalSafe, CellOperatingMode.ManualT1, true, in liveFreshSnap, true, null);
            Assert.Equal("CiA-402: UNARMED", window.FooterBar.Popover.DisplayedCia402Summary);

            // 7) KABOT-IPC-CAPS-U4B-DEBT-01 #2: CobotShellHost.UnregisterTechPack pushes overlay ONLY when ConnectedFresh (NOT StaleTelemetry)
            var spyVp = new CountingViewportAdapter();
            var host = new CobotShellHost(spyVp);
            host.RegisterTechPack(new DummyTechPack(), ["ipc/1.1"]);
            _ = await host.ProcessTelemetryTickAsync(liveFreshSnap);
            int afterFreshTick = spyVp.SyncCalls;
            host.NotifyStaleTelemetry(wasJogging: false, waitForTechPacks: false);
            Assert.Equal(ConnectionFreshnessState.StaleTelemetry, host.ConnectionFreshness);
            int afterStaleNotify = spyVp.SyncCalls;
            Assert.True(host.UnregisterTechPack("pack.u3b.debt01"));
            Assert.Equal(afterStaleNotify, spyVp.SyncCalls); // Must NOT push stale overlay!

            // And when ConnectedFresh, UnregisterTechPack DOES push cleared overlay once
            host.RegisterTechPack(new DummyTechPack(), ["ipc/1.1"]);
            _ = await host.ProcessTelemetryTickAsync(liveFreshSnap);
            int beforeFreshUnreg = spyVp.SyncCalls;
            Assert.True(host.UnregisterTechPack("pack.u3b.debt01"));
            Assert.Equal(beforeFreshUnreg + 1, spyVp.SyncCalls);
            Assert.True(afterFreshTick >= 1);
        }
        finally { window.Close(); }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveCppDaemon_CompatAndStrictMastership_KukaVsCobotContention_AdminTakeover_EmergencyStop_AndF058Kill()
    {
        if (!string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal))
            return;

        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(Directory.Exists(pkgDir), $"ROBOTHMI_PACKAGES_DIR not found: {pkgDir}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"cobot_u3b_live_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages");
        Directory.CreateDirectory(localPkg);
        foreach (var yf in Directory.GetFiles(pkgDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));

        try
        {
            // Phase A: Compat default C++ daemon (no --require-mastership)
            await RunLivePhaseAsync(daemonExe, localPkg, Path.Combine(runRoot, "phase_compat"), strict: false);
            // Phase B: Strict C++ daemon (--require-mastership --mastership-ttl-ms 500) + KUKA vs Cobot + STUDIO_READ_ONLY + F058 kill
            await RunLivePhaseAsync(daemonExe, localPkg, Path.Combine(runRoot, "phase_strict"), strict: true);
        }
        finally
        {
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int leaked = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length;
        Console.WriteLine($"[COBOT_U3B_LIVE_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
        Assert.Equal(0, leaked);
    }

    private static async Task RunLivePhaseAsync(string daemonExe, string localPkg, string phaseDir, bool strict)
    {
        string jobsDir = Path.Combine(phaseDir, "jobs"), toolsDir = Path.Combine(phaseDir, "tools");
        string dataRoot = Path.Combine(phaseDir, "data"), pinDir = Path.Combine(phaseDir, "pins");
        string readyFile = Path.Combine(phaseDir, "daemon_ready.json"), stopFile = Path.Combine(phaseDir, "daemon.stop");
        foreach (var d in new[] { phaseDir, jobsDir, toolsDir, dataRoot, pinDir }) Directory.CreateDirectory(d);

        Process? proc = null;
        try
        {
            var psi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            var args = new List<string>
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "robot_package_e2_valid", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", strict ? "sess_u3b_strict" : "sess_u3b_compat", "--operator-id", "op_cobot_u3b",
                "--ready-file", readyFile, "--stop-file", stopFile, "--sim-pin-dir", pinDir,
                "--jog-watchdog-ms", "500", "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            };
            if (strict) { args.Add("--require-mastership"); args.Add("--mastership-ttl-ms"); args.Add("500"); }
            foreach (var a in args) psi.ArgumentList.Add(a);
            proc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start robotcontroller_daemon.");
            var errTask = proc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, proc, errTask, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, proc, errTask, "pub_endpoint", 8000);

            using var cobot = new CobotDaemonClient(staleTimeoutMs: 250, requestTimeoutMs: 3000, clientId: strict ? "cobot-live-str" : "cobot-live-cmp");
            using var kukaPeer = new ZmtpIpcV11Client(500);
            kukaPeer.ConfigureClientIdentity("kuka-live-peer", ControlAuthorityClientKind.HmiKuka);
            Assert.True(cobot.Connect(repEp, pubEp));
            _ = kukaPeer.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV12);

            Assert.Equal(IpcCodec.SchemaV12, cobot.NegotiatedSchemaVersion);
            Assert.True(cobot.ControlAuthority.Supported);
            Assert.Equal(strict, cobot.ControlAuthority.StrictMode);
            Assert.False(cobot.ControlAuthority.IsLocalHolder); // Connect NEVER auto-acquires

            if (!strict)
            {
                Assert.True(cobot.ControlAuthority.CanDispatchMutators);
                Assert.True(cobot.SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 }).Ok);
                Assert.True(cobot.SendCommand("STOP_HOMING").Ok);

                // KUKA peer acquires -> compat transitions to lease-enforced; Cobot mutator blocked while E-Stop stays OK
                Assert.NotNull(kukaPeer.AcquireControlMastership("kuka-live-peer", ControlAuthorityClientKind.HmiKuka, 2000u));
                Assert.True(WaitUntil(() => cobot.ControlAuthority.HeldByOther, 2000));
                var denied = cobot.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 1, ["value"] = true });
                Assert.False(denied.Ok);
                Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, denied.ErrorCode);
                Assert.True(cobot.SendCommand("JOG_STOP").Ok);
                Assert.True(cobot.SendCommand("STOP_HOMING").Ok);
                Console.WriteLine("[COBOT_U3B_LIVE_COMPAT_PASS] compat -> KUKA lease enforcement & E-Stop verified");
                return;
            }

            // Strict mode: mutators blocked before acquire, 6 E-Stop commands + GET_STATUS bypass mastership
            Assert.False(cobot.ControlAuthority.CanDispatchMutators);
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, cobot.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 1, ["value"] = true }).ErrorCode);
            void AssertNotAuthDenied(string cmd, JsonObject? payload = null, bool requireOk = true)
            {
                var r = cobot.SendCommand(cmd, payload);
                Assert.NotEqual(ControlAuthorityConstants.ErrorControlAuthorityDenied, r.ErrorCode);
                if (requireOk) Assert.True(r.Ok, $"{cmd} failed on live strict daemon: {r.ErrorCode} {r.Detail}");
            }
            AssertNotAuthDenied("GET_STATUS");
            AssertNotAuthDenied("JOG_STOP");
            var stopJobIdle = cobot.SendCommand("STOP_JOB");
            Assert.NotEqual(ControlAuthorityConstants.ErrorControlAuthorityDenied, stopJobIdle.ErrorCode);
            Assert.True(stopJobIdle.Ok || stopJobIdle.ErrorCode == "NOT_READY", $"STOP_JOB unexpected error: {stopJobIdle.ErrorCode} {stopJobIdle.Detail}");
            AssertNotAuthDenied("STOP_HOMING");
            AssertNotAuthDenied("WELD_ARC_STOP");
            AssertNotAuthDenied("DISARM_VLA_STREAM");
            AssertNotAuthDenied("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = false });

            // STUDIO_READ_ONLY cannot acquire mastership (both SDK client guard AND real C++ daemon server-side rejection)
            using (var studio = new ZmtpIpcV11Client(500))
            {
                studio.ConfigureClientIdentity("studio-ro-01", ControlAuthorityClientKind.StudioReadOnly);
                _ = studio.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV12);
                Assert.Null(studio.AcquireControlMastership("studio-ro-01", ControlAuthorityClientKind.StudioReadOnly, 500u));
                var rawStudioAcq = studio.SendRaw("ACQUIRE_CONTROL_MASTERSHIP", new JsonObject { ["lease_ttl_ms"] = 500 }, 2000);
                Assert.False(rawStudioAcq.IsOk);
                Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, rawStudioAcq.ErrorCode);
            }

            // Cobot acquires 500 ms TTL, survives > 950 ms via background renewal, switches EXPERT, homes, then releases -> role resets OPERATOR
            Assert.True(cobot.AcquireMastership(500u), $"AcquireMastership(500) failed: {cobot.ControlAuthority.LastErrorCode}");
            Assert.True(cobot.ControlAuthority.IsLocalHolder);
            await Task.Delay(950);
            Assert.True(cobot.ControlAuthority.IsLocalHolder, $"Strict background renewal failed: {cobot.ControlAuthority.LastTransitionReason} / {cobot.ControlAuthority.LastErrorCode}");
            var rRole = cobot.SwitchUserRole(HmiUserRole.Expert, DevExpertPass);
            Assert.True(rRole.Ok, $"SwitchUserRole(Expert) failed: {rRole.ErrorCode} {rRole.Detail} auth={cobot.ControlAuthority}");
            var rHome = cobot.SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 });
            Assert.True(rHome.Ok, $"START_HOMING failed: {rHome.ErrorCode} {rHome.Detail}");
            Assert.True(WaitUntil(() => cobot.LastSnapshot.Status is { IsHomed: true, RunnerState: "IDLE" } || cobot.PollNow().Status is { IsHomed: true, RunnerState: "IDLE" }, 12000, 60), "Homing timed out");
            Assert.True(cobot.ReleaseMastership(), $"ReleaseMastership failed: auth={cobot.ControlAuthority}");
            Assert.Equal(HmiUserRoleWire.Operator, cobot.PollNow().BurstStatus?.UserRole);

            // KUKA acquires -> Cobot observes HELD_BY_OTHER -> wrong pass rejected -> valid ADMIN takeover -> jog -> kill daemon -> F058 <= 250 ms
            Assert.NotNull(kukaPeer.AcquireControlMastership("kuka-live-peer", ControlAuthorityClientKind.HmiKuka, 2000u));
            Assert.True(WaitUntil(() => cobot.ControlAuthority.HeldByOther, 2000), $"Expected HELD_BY_OTHER: auth={cobot.ControlAuthority}");
            Assert.False(cobot.ForceTakeoverMastership("wrong_pass"));
            Assert.True(cobot.ForceTakeoverMastership(DevAdminPass, 2000u), $"ForceTakeover failed: auth={cobot.ControlAuthority}");
            Assert.True(cobot.ControlAuthority.IsLocalHolder);

            cobot.SetWindowFocus(true);
            cobot.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.True(WaitUntil(() => cobot.TryBeginMixedJointJog(0, 6.0, 0.05), 500, 10), $"Live TryBeginMixedJointJog failed: {cobot.LastJogError} auth={cobot.ControlAuthority}");

            var killSw = Stopwatch.StartNew();
            proc.Kill(entireProcessTree: true);
            Assert.True(proc.WaitForExit(2000));
            _ = cobot.PollNow();
            killSw.Stop();

            Assert.False(cobot.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, cobot.LastSafetyBanner.State);
            Assert.True(cobot.LastSafetyBanner.MotionLocked);
            Assert.False(cobot.ControlAuthority.Connected);
            Assert.True(killSw.Elapsed.TotalMilliseconds <= 250.0, $"Strict live F058 kill took {killSw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            Console.WriteLine($"[COBOT_U3B_LIVE_STRICT_PASS] renewal=ok role_reset=OPERATOR takeover=ok f058_kill_ms={killSw.Elapsed.TotalMilliseconds:F2}");
        }
        finally
        {
            if (proc is not null)
            {
                try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop", Encoding.ASCII); if (!proc.WaitForExit(3000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
                proc.Dispose();
            }
        }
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
