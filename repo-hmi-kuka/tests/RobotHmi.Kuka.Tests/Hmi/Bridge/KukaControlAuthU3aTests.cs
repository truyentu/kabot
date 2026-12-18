using System.Diagnostics;
using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Media;
using System.Windows.Threading;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;

namespace RobotController.Tests.Hmi.Bridge;

/// <summary>
/// KABOT-CONTROL-AUTH-U3A verification suite: HMI SDK v0.1.6 Exclusive Control Mastership Lease (ICD-07),
/// HMI_KUKA identity, non-auto-acquire Connect, non-blocking renewal, contention/eviction via evt-auth-*,
/// ADMIN takeover, 6 EMERGENCY_STOP immunity, F058 <= 250 ms, WPF STA Topbar/Popover UI, U4A-DEBT-01 #1/#3/#4,
/// and Live C++ daemon (compat + --require-mastership strict).
/// </summary>
[Collection("Live3ProcessE2E")]
public sealed class KukaControlAuthU3aTests
{
    private const string DevAdminPass = "kuka_admin";
    private const string DevExpertPass = "kuka_expert";

    private sealed class TempWorkspace : IDisposable
    {
        public string Dir { get; }
        public TempWorkspace() { Dir = Path.Combine(Path.GetTempPath(), $"kuka_u3a_{Guid.NewGuid():N}"); Directory.CreateDirectory(Dir); }
        public HmiLaunchOptions Opts(string rep, string sub) => new(HmiMode.Approved, HmiBackendKind.CoreSim, Dir, rep, sub);
        public void Dispose() { try { if (Directory.Exists(Dir)) Directory.Delete(Dir, true); } catch { } }
    }

    private static Task RunStaAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var thread = new Thread(() =>
        {
            Dispatcher? disp = null;
            Exception? captured = null;
            try
            {
                disp = Dispatcher.CurrentDispatcher;
                SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
                var frame = new DispatcherFrame();
                _ = RunBodyAsync();
                if (frame.Continue) Dispatcher.PushFrame(frame);

                async Task RunBodyAsync()
                {
                    try { await action(); }
                    catch (Exception ex) { captured = ex; }
                    finally { frame.Continue = false; }
                }
            }
            catch (Exception ex) { captured ??= ex; }
            finally
            {
                try { disp?.InvokeShutdown(); } catch { }
                if (captured is not null) tcs.TrySetException(captured);
                else tcs.TrySetResult();
            }
        })
        { IsBackground = true };
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        return tcs.Task;
    }

    private static async Task PollAliveForAsync(GenericDaemonIpcAdapter adapter, int durationMs, int stepMs = 80)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < durationMs)
        {
            await Task.Delay(stepMs);
            Assert.NotNull(await adapter.GetStatusAsync());
        }
    }

    private static async Task<bool> WaitUntilAsync(Func<bool> predicate, int timeoutMs = 2000, int pollMs = 20)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (predicate()) return true;
            await Task.Delay(pollMs);
        }
        return predicate();
    }

    [Fact]
    public async Task ConnectNeverAutoAcquires_CompatAndStrict_SixEmergencyStopsImmune_AndLegacyStubSupported()
    {
        // 1) Compat mode (default): HMI_KUKA identity configured, no auto-acquire, mutators allowed while no lease active
        using (var trCompat = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var adCompat = new GenericDaemonIpcAdapter(trCompat, staleTimeoutMs: 250, clientId: "kuka-compat-01"))
        {
            Assert.True(await adCompat.ConnectAsync("inmem://rep", "inmem://pub"));
            Assert.Equal("kuka-compat-01", adCompat.LocalClientId);
            Assert.Equal(ControlAuthorityClientKind.HmiKuka, adCompat.Client.ClientKind);
            Assert.Null(adCompat.Client.ActiveMastershipLease);
            Assert.True(adCompat.ControlAuthority.Supported);
            Assert.False(adCompat.ControlAuthority.StrictMode);
            Assert.False(adCompat.ControlAuthority.IsLocalHolder);
            Assert.True(adCompat.ControlAuthority.CanDispatchMutators);
            Assert.NotNull(await adCompat.GetStatusAsync());
            var io = await adCompat.GetIoStateAsync();
            Assert.NotNull(io);
            Assert.True(io!.WritePermitted);
        }

        // 2) Strict mode: Connect never auto-acquires -> mutators fail-closed CONTROL_AUTHORITY_DENIED;
        //    all 6 EMERGENCY_STOP commands stay 100% unconditional without mastership.
        using (var trStrict = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, RequireMastership: true)))
        using (var adStrict = new GenericDaemonIpcAdapter(trStrict, staleTimeoutMs: 250, clientId: "kuka-strict-01"))
        {
            Assert.True(await adStrict.ConnectAsync("inmem://rep", "inmem://pub"));
            Assert.Null(adStrict.Client.ActiveMastershipLease);
            Assert.True(adStrict.ControlAuthority.Supported);
            Assert.True(adStrict.ControlAuthority.StrictMode);
            Assert.False(adStrict.ControlAuthority.IsLocalHolder);
            Assert.False(adStrict.ControlAuthority.CanDispatchMutators);
            Assert.NotNull(await adStrict.GetStatusAsync());

            var io = await adStrict.GetIoStateAsync();
            Assert.NotNull(io);
            Assert.False(io!.WritePermitted);
            var wr = await adStrict.SetIoOutputAsync(new HmiIoWriteRequest("DO", 3, true, "u3a-strict", 1, "SIM-map-r1", 1));
            Assert.NotNull(wr);
            Assert.False(wr!.Success == true);
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, wr.Error);

            var en = await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true });
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, en!.Payload.GetProperty("error").GetString());
            var jog = await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 });
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, jog!.Payload.GetProperty("error").GetString());
            var run = await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "RUN" });
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, run!.Payload.GetProperty("error").GetString());
            var ioSim = await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "IO_WRITE", pin = 4, value = true });
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, ioSim!.Payload.GetProperty("error").GetString());
            var bstep = await adStrict.BackwardStepAsync();
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, bstep!.Error);

            // 6 EMERGENCY_STOP commands MUST succeed unconditionally without mastership!
            Assert.True(adStrict.Client.SendRaw("JOG_STOP").IsOk);
            Assert.True(adStrict.Client.SendRaw("STOP_JOB").IsOk);
            Assert.True(adStrict.Client.SendRaw("STOP_HOMING").IsOk);
            Assert.True(adStrict.Client.SendRaw("WELD_ARC_STOP").IsOk);
            Assert.True(adStrict.Client.SendRaw("DISARM_VLA_STREAM").IsOk);
            Assert.True(adStrict.Client.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = false }).IsOk);
            // HMI_SIM STOP, JOG_STOP, WELD_STOP, ENABLE(false) also unconditional
            Assert.True((await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_STOP" }))!.Payload.GetProperty("success").GetBoolean());
            Assert.True((await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "STOP" }))!.Payload.GetProperty("success").GetBoolean());
            Assert.True((await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_STOP" }))!.Payload.GetProperty("success").GetBoolean());
            Assert.True((await adStrict.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = false }))!.Payload.GetProperty("success").GetBoolean());
        }

        // 3) Legacy non-IIdentityAwareIpcTransport stub connects cleanly and fails closed on Acquire
        using (var plain = new PlainLegacyTransportStub())
        using (var adPlain = new GenericDaemonIpcAdapter(plain, staleTimeoutMs: 250))
        {
            Assert.True(await adPlain.ConnectAsync("plain://rep", "plain://pub"));
            Assert.False(adPlain.ControlAuthority.IdentityAwareTransport);
            Assert.False(await adPlain.AcquireMastershipAsync());
            Assert.Equal("IDENTITY_TRANSPORT_UNSUPPORTED", adPlain.ControlAuthority.LastErrorCode);
        }
    }

    [Fact]
    public async Task RealTcpMockServer_StrictLifecycle_BackgroundRenewal_Mutate_Release_AndGracefulDisconnect()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(
            StartHomed: true, RequireMastership: true, DefaultMastershipTtlMs: 450u,
            EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var ad = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-tcp-01");
        Assert.True(await ad.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
        Assert.NotNull(await ad.GetStatusAsync());
        Assert.True(ad.ControlAuthority.StrictMode);
        Assert.False(ad.ControlAuthority.CanDispatchMutators);

        // Acquire with 450 ms TTL -> background renewal in SubPumpLoopAsync (<= 150 ms) keeps lease alive > 850 ms
        Assert.True(await ad.AcquireMastershipAsync(leaseTtlMs: 450u));
        Assert.True(ad.ControlAuthority.IsLocalHolder);
        Assert.Equal(1UL, ad.ControlAuthority.LeaseEpoch);
        Assert.True(ad.ControlAuthority.CanDispatchMutators);

        await PollAliveForAsync(ad, 850);
        Assert.True(ad.IsConnected);
        Assert.True(ad.ControlAuthority.IsLocalHolder);
        Assert.Equal(1UL, ad.Client.ActiveMastershipLease?.LeaseEpoch);

        // Elevate role to EXPERT, arm enable + jog + DO write while holding mastership
        Assert.True((await ad.SendHmiRequestAsync("HMI_SIM", new { op = "USER_SWITCH", role = "EXPERT", passcode = DevExpertPass }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await ad.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await ad.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await ad.SendHmiRequestAsync("HMI_SIM", new { op = "IO_WRITE", pin = 3, value = true }))!.Payload.GetProperty("success").GetBoolean());

        // Release -> motion cut locally & server resets role back to Operator
        Assert.True(await ad.ReleaseMastershipAsync());
        Assert.False(ad.ControlAuthority.IsLocalHolder);
        Assert.False(ad.ControlAuthority.MastershipActive);
        Assert.False(ad.ControlAuthority.CanDispatchMutators);
        Assert.False(ad.DeadmanHeld);
        Assert.False(ad.IsJogOrBstepActive);
        var syncAfter = await ad.SendHmiRequestAsync("HMI_SIM", new { op = "SYNC" });
        Assert.Equal("Operator", syncAfter!.Payload.GetProperty("role").GetString());

        // Re-acquire then graceful Disconnect() -> best-effort release immediately frees lease for observer
        Assert.True(await ad.AcquireMastershipAsync(leaseTtlMs: 5000u));
        Assert.True(ad.ControlAuthority.IsLocalHolder);
        ad.Disconnect();
        Assert.False(ad.IsConnected);
        Assert.False(ad.ControlAuthority.IsLocalHolder);
        Assert.Null(ad.Client.ActiveMastershipLease);

        using var observer = new ZmtpIpcV11Client(staleTimeoutMs: 500);
        observer.ConfigureClientIdentity("cobot-obs-01", ControlAuthorityClientKind.HmiCobot);
        observer.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV12);
        var st = observer.GetControlAuthorityState(1500);
        Assert.NotNull(st);
        Assert.False(st!.Authority.MastershipActive);
    }

    [Fact]
    public async Task RealTcpMockServer_TwoClientContention_PubEviction_AdminTakeover_AndEmergencyStopImmunity()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(
            StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u,
            EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var kuka = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-main-01");
        Assert.True(await kuka.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
        Assert.NotNull(await kuka.GetStatusAsync());
        Assert.True(kuka.ControlAuthority.CanDispatchMutators);

        using var cobot = new ZmtpIpcV11Client(staleTimeoutMs: 500);
        cobot.ConfigureClientIdentity("cobot-peer-01", ControlAuthorityClientKind.HmiCobot);
        cobot.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV12);

        // Cobot acquires -> KUKA detects evt-auth-* PUB and locks mutators
        var acqCobot = cobot.AcquireControlMastership(leaseTtlMs: 3000u);
        Assert.NotNull(acqCobot);
        Assert.True(await WaitUntilAsync(() => kuka.ControlAuthority.HeldByOther, 1500),
            $"KUKA did not observe Cobot lease via PUB: {kuka.ControlAuthority}");
        Assert.Equal("cobot-peer-01", kuka.ControlAuthority.HolderClientId);
        Assert.Equal(ControlAuthorityConstants.ClientKindHmiCobot, kuka.ControlAuthority.HolderClientKind);
        Assert.False(kuka.ControlAuthority.CanDispatchMutators);

        // Non-force acquire & bad ADMIN passcode rejected fail-closed; 6 E-Stops still pass!
        Assert.False(await kuka.AcquireMastershipAsync());
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, kuka.ControlAuthority.LastErrorCode);
        Assert.False(await kuka.ForceTakeoverMastershipAsync("wrong_passcode"));
        Assert.Equal("invalid_admin_passcode", kuka.ControlAuthority.LastErrorDetail);
        Assert.True(kuka.ControlAuthority.HeldByOther);
        Assert.True((await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "STOP" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_STOP" }))!.Payload.GetProperty("success").GetBoolean());

        // Valid ADMIN takeover -> KUKA becomes MASTER, arms enable + jog
        Assert.True(await kuka.ForceTakeoverMastershipAsync(DevAdminPass, leaseTtlMs: 3000u));
        Assert.True(kuka.ControlAuthority.IsLocalHolder);
        Assert.Equal("force_takeover", kuka.ControlAuthority.LastTransitionReason);
        Assert.True((await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True(kuka.DeadmanHeld);
        Assert.True(kuka.IsJogOrBstepActive);

        // Cobot takes back via ADMIN -> KUKA loses lease via evt-auth-* PUB and cuts local deadman/jog immediately!
        int evictedNotified = 0;
        kuka.AuthorityChanged += s => { if (!s.IsLocalHolder && s.HeldByOther) Interlocked.Increment(ref evictedNotified); };
        var cobotTakeBack = cobot.AcquireControlMastership(leaseTtlMs: 3000u, force: true, adminPasscode: DevAdminPass);
        Assert.NotNull(cobotTakeBack);
        Assert.True(await WaitUntilAsync(() => Volatile.Read(ref evictedNotified) > 0, 1500),
            $"KUKA did not observe reverse takeover via PUB: {kuka.ControlAuthority}");
        Assert.False(kuka.ControlAuthority.IsLocalHolder);
        Assert.True(kuka.ControlAuthority.HeldByOther);
        Assert.False(kuka.DeadmanHeld);
        Assert.False(kuka.IsJogOrBstepActive);
        Assert.False(kuka.ControlAuthority.CanDispatchMutators);
    }

    [Fact]
    public Task WpfSta_TopbarMastershipPill_IdentityPopover_U4aDebt01Closure_AndRightRailLock()
    {
        return RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            using var mock = new ZmtpMockServer(new MockServerOptions(
                StartHomed: true, RequireMastership: true, DefaultMastershipTtlMs: 3000u,
                EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
            mock.Start();

            using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-sta-01");
            var opts = ws.Opts(mock.RepEndpoint, mock.PubEndpoint);
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);

            await session.ConnectAsync();
            await session.Runtime.SyncAsync();
            await vm.SyncTechPackHostTickAsync();

            // LinkStatusText preserved exactly; Mastership pill & RightRail reflect strict lock
            Assert.Equal("[SIM] · ipc/1.2", vm.LinkStatusText);
            Assert.Equal("REQ MASTER", vm.MastershipStatusText);
            Assert.Equal("MASTERSHIP LOCK", vm.RightRailSubHeader);
            Assert.False(vm.CanEngageDeadman);
            Assert.False(vm.CanJog);

            // Overrides popover locked while !CanDispatchMutators
            vm.Popovers.OpenDomain("program");
            Assert.False(vm.Popovers.CanEdit);

            // Open Identity popover -> verifies U4A-DEBT-01 #1 closure & Acquire/Release UX
            vm.TopbarCommand.Execute("identity");
            Assert.True(vm.Popovers.IsIdentity);
            Assert.Contains("Protocol: ipc/1.2", vm.Popovers.Details);
            Assert.Contains("SIMULATED / SIMULATED_DRIVE / CYCLIC_SETPOINT (hardware_validated=false)", vm.Popovers.Details);
            Assert.Contains("live_arc=false", vm.Popovers.Details);
            Assert.StartsWith("[SIM] ·", vm.Popovers.QualityText);
            Assert.True(vm.Popovers.CanAcquireMastership);
            Assert.False(vm.Popovers.CanReleaseMastership);
            Assert.False(vm.Popovers.CanForceTakeover);

            // Acquire from popover command -> UI unlocks cleanly
            await vm.Popovers.AcquireMastershipCommand.ExecuteAsync(null);
            vm.Popovers.Close();
            await session.Runtime.SyncAsync();
            Assert.Equal("MASTER", vm.MastershipStatusText);
            Assert.Contains("MASTER (THIS KUKA)", vm.Popovers.MastershipHeadline);
            Assert.True(vm.CanEngageDeadman);
            Assert.Equal("HOLD EN (T1)", vm.RightRailSubHeader);
            Assert.True(vm.Popovers.CanReleaseMastership);
            Assert.False(vm.Popovers.CanAcquireMastership);

            // Verify LeaseToken never leaks into any UI string
            vm.TopbarCommand.Execute("identity");
            foreach (var txt in new[] { vm.Popovers.Details, vm.Popovers.MastershipSummaryText, vm.Popovers.MastershipNoticeText, vm.MastershipToolTip, vm.PopupDetails })
                Assert.DoesNotContain("lease_token", txt, StringComparison.OrdinalIgnoreCase);

            // Release from popover command -> returns immediately to REQ MASTER & MASTERSHIP LOCK
            await vm.Popovers.ReleaseMastershipCommand.ExecuteAsync(null);
            Assert.Equal("REQ MASTER", vm.MastershipStatusText);
            Assert.Equal("MASTERSHIP LOCK", vm.RightRailSubHeader);
            Assert.False(vm.CanEngageDeadman);
        });
    }

    [Fact]
    public async Task Timing_F058SuddenDisconnectWhileHoldingMastership_Within250Ms_AndClearsLease()
    {
        var samplesMs = new List<double>(15);
        for (int i = 0; i < 15; i++)
        {
            using var mock = new ZmtpMockServer(new MockServerOptions(
                StartHomed: true, RequireMastership: true, DefaultMastershipTtlMs: 2000u,
                EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
            mock.Start();

            using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: $"kuka-f058-{i:D2}");
            Assert.True(await adapter.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
            Assert.NotNull(await adapter.GetStatusAsync());
            Assert.True(await adapter.AcquireMastershipAsync(2000u));
            Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
            Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 }))!.Payload.GetProperty("success").GetBoolean());

            var sw = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            var st = await adapter.GetStatusAsync();
            sw.Stop();

            Assert.Null(st);
            Assert.False(adapter.IsConnected);
            Assert.Null(adapter.Client.ActiveMastershipLease);
            Assert.False(adapter.ControlAuthority.IsLocalHolder);
            Assert.False(adapter.ControlAuthority.CanDispatchMutators);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
            Assert.True(adapter.LastSafetyBanner.MotionLocked);
            samplesMs.Add(sw.Elapsed.TotalMilliseconds);
        }

        double max = samplesMs.Max();
        Assert.True(max <= 250.0, $"F058 sudden disconnect with active mastership max={max:F2} ms > 250 ms");
    }

    [Fact]
    public Task WpfSta_StatusPopoversView_AdminTakeoverButton_DataContextResolution_PasscodeHygiene_AndTokenReflection()
    {
        return RunStaAsync(async () =>
        {
            // Reflection invariant: KukaControlAuthoritySnapshot must never carry Token or Passcode properties
            foreach (var prop in typeof(KukaControlAuthoritySnapshot).GetProperties())
            {
                Assert.DoesNotContain("token", prop.Name, StringComparison.OrdinalIgnoreCase);
                Assert.DoesNotContain("passcode", prop.Name, StringComparison.OrdinalIgnoreCase);
            }

            using var ws = new TempWorkspace();
            using var mock = new ZmtpMockServer(new MockServerOptions(
                StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u,
                EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
            mock.Start();

            var disp = Dispatcher.CurrentDispatcher;
            using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-view-01");
            var opts = ws.Opts(mock.RepEndpoint, mock.PubEndpoint);
            using var session = new HmiSessionContext(adapter, opts, a => { if (disp.CheckAccess()) a(); else disp.BeginInvoke(a); });
            using var vm = new HmiShellViewModel(session, opts);
            await session.ConnectAsync();
            await session.Runtime.SyncAsync();
            await vm.SyncTechPackHostTickAsync();

            // Peer acquires mastership so CanForceTakeover becomes true
            using var peer = new ZmtpIpcV11Client(staleTimeoutMs: 500);
            peer.ConfigureClientIdentity("cobot-view-peer", ControlAuthorityClientKind.HmiCobot);
            peer.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV12);
            Assert.NotNull(peer.AcquireControlMastership(leaseTtlMs: 3000u));
            Assert.True(await WaitUntilAsync(() => adapter.ControlAuthority.HeldByOther, 1500), $"Step0 peer HeldByOther failed: {adapter.ControlAuthority}");
            await session.Runtime.SyncAsync();

            // Mount real StatusPopoversView with DataContext = vm (exact HmiShellView.xaml:180 wiring!)
            var view = new StatusPopoversView { DataContext = vm };
            var win = new Window
            {
                Content = view, Width = 600, Height = 600, Left = -32000, Top = -32000,
                WindowStyle = WindowStyle.None, ShowInTaskbar = false, ShowActivated = false
            };
            try
            {
                win.Show();
                vm.TopbarCommand.Execute("identity");
                await PumpDispatcherAsync();

                var passBox = Assert.IsType<PasswordBox>(view.FindName("AdminPasscodeBox"));
                var takeoverBtn = FindVisualChild<Button>(view, b => Equals(b.Content, "Admin Takeover"));
                Assert.NotNull(takeoverBtn);
                Assert.True(passBox.IsEnabled, $"Step0b passBox.IsEnabled=false CanForceTakeover={vm.Popovers.CanForceTakeover} auth={adapter.ControlAuthority}");
                Assert.True(takeoverBtn!.IsEnabled, $"Step0c takeoverBtn.IsEnabled=false CanForceTakeover={vm.Popovers.CanForceTakeover}");

                // 1) Slot switch (identity -> override) must clear AdminPasscodeBox immediately (IsVisibleChanged)
                passBox.Password = "partial_secret_1";
                vm.TopbarCommand.Execute("override");
                await PumpDispatcherAsync();
                Assert.Equal(string.Empty, passBox.Password);

                // 2) Re-open identity, close popover -> must clear AdminPasscodeBox
                vm.TopbarCommand.Execute("identity");
                await PumpDispatcherAsync();
                passBox.Password = "partial_secret_2";
                vm.Popovers.Close();
                await PumpDispatcherAsync();
                Assert.Equal(string.Empty, passBox.Password);

                // 3) Wrong passcode click -> clears box, reports rejection, does not grant lease
                vm.TopbarCommand.Execute("identity");
                await PumpDispatcherAsync();
                passBox.Password = "bad_admin_pw";
                takeoverBtn.RaiseEvent(new RoutedEventArgs(ButtonBase.ClickEvent, takeoverBtn));
                Assert.True(await WaitUntilAsync(() =>
                {
                    PumpDispatcherSync();
                    return vm.Popovers.MastershipNoticeText.Contains("invalid_admin_passcode", StringComparison.OrdinalIgnoreCase);
                }, 1500), $"Step3 wrong passcode notice='{vm.Popovers.MastershipNoticeText}' auth={adapter.ControlAuthority}");
                Assert.Equal(string.Empty, passBox.Password);
                Assert.False(adapter.ControlAuthority.IsLocalHolder);

                // 4) Valid ADMIN passcode click on real StatusPopoversView -> succeeds (proves BLOCKER-1 fix!), clears box, never leaks passcode
                passBox.Password = DevAdminPass;
                takeoverBtn.RaiseEvent(new RoutedEventArgs(ButtonBase.ClickEvent, takeoverBtn));
                Assert.True(await WaitUntilAsync(() =>
                {
                    PumpDispatcherSync();
                    return adapter.ControlAuthority.IsLocalHolder;
                }, 2000), $"StatusPopoversView Admin Takeover button click failed: {vm.Popovers.MastershipNoticeText}");
                await session.Runtime.SyncAsync();
                await PumpDispatcherAsync();
                Assert.Equal(string.Empty, passBox.Password);
                Assert.False(passBox.IsEnabled);
                Assert.Contains("ADMIN takeover confirmed", vm.Popovers.MastershipNoticeText, StringComparison.Ordinal);

                // Verify live Authority line updated to LEASE_SCOPED_ROLE (mastership=true) in both Details and PopupDetails
                Assert.Contains($"Authority: {ControlAuthorityConstants.RoleModelLeaseScoped} (mastership=true", vm.Popovers.Details);
                Assert.Contains($"Authority: {ControlAuthorityConstants.RoleModelLeaseScoped} (mastership=true", vm.PopupDetails);
                // Verify DevAdminPass never leaked into any UI text or snapshot
                foreach (var txt in new[] { vm.Popovers.Details, vm.Popovers.MastershipHeadline, vm.Popovers.MastershipSummaryText, vm.Popovers.MastershipNoticeText, vm.MastershipToolTip, vm.PopupDetails, adapter.ControlAuthority.ToString() })
                    Assert.DoesNotContain(DevAdminPass, txt, StringComparison.Ordinal);

                // 5) Peer reverse takeover -> clears stale "ADMIN takeover confirmed" notice (MINOR-1 fix!)
                Assert.NotNull(peer.AcquireControlMastership(leaseTtlMs: 3000u, force: true, adminPasscode: DevAdminPass));
                Assert.True(await WaitUntilAsync(() =>
                {
                    PumpDispatcherSync();
                    return adapter.ControlAuthority.HeldByOther && !vm.Popovers.MastershipNoticeText.Contains("ADMIN takeover confirmed", StringComparison.Ordinal);
                }, 1500), $"Stale mastershipNotice persisted: {vm.Popovers.MastershipNoticeText}");

                // 6) Peer releases -> CanForceTakeover becomes false -> IsEnabledChanged clears AdminPasscodeBox
                await PumpDispatcherAsync();
                passBox.Password = "partial_before_release";
                Assert.NotNull(peer.ReleaseControlMastership());
                Assert.True(await WaitUntilAsync(() =>
                {
                    PumpDispatcherSync();
                    return !adapter.ControlAuthority.HeldByOther && !passBox.IsEnabled;
                }, 1500), $"Step6 post-release HeldByOther={adapter.ControlAuthority.HeldByOther} passBox.IsEnabled={passBox.IsEnabled} CanForce={vm.Popovers.CanForceTakeover}");
                Assert.Equal(string.Empty, passBox.Password);
            }
            finally { win.Close(); }
        });
    }

    [Fact]
    public async Task RealTcpMockServer_20HzPollingDoesNotSwallowAuthPub_AndCompatPeerAcquireCutsActiveMotion()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(
            StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u,
            EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var kuka = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-20hz-01");
        Assert.True(await kuka.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
        Assert.NotNull(await kuka.GetStatusAsync());
        Assert.True((await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True(kuka.DeadmanHeld);
        Assert.True(kuka.IsJogOrBstepActive);

        // Continuous 20 Hz polling loop concurrent with peer lease acquisition (MAJOR-1 regression!)
        using var pollCts = new CancellationTokenSource();
        var pollTask = Task.Run(async () =>
        {
            while (!pollCts.IsCancellationRequested)
            {
                try { await kuka.GetStatusAsync(pollCts.Token); await Task.Delay(50, pollCts.Token); }
                catch (OperationCanceledException) { break; }
            }
        });

        try
        {
            using var peer = new ZmtpIpcV11Client(staleTimeoutMs: 500);
            peer.ConfigureClientIdentity("cobot-20hz-peer", ControlAuthorityClientKind.HmiCobot);
            peer.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV12);
            Assert.NotNull(peer.AcquireControlMastership(leaseTtlMs: 3000u));

            Assert.True(await WaitUntilAsync(() => kuka.ControlAuthority.HeldByOther && !kuka.ControlAuthority.CanDispatchMutators, 1500),
                $"20 Hz polling swallowed evt-auth-* PUB: {kuka.ControlAuthority}");
            Assert.False(kuka.DeadmanHeld);
            Assert.False(kuka.IsJogOrBstepActive);
            var renew = await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RENEW" });
            Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, renew!.Payload.GetProperty("error").GetString());
        }
        finally
        {
            pollCts.Cancel();
            try { await pollTask; } catch { }
        }
    }

    [Fact]
    public async Task RealTcpMockServer_SilentPeerSteal_MutatorFallbackAndNoStaleAuthorityErrorLeakage()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(
            StartHomed: true, RequireMastership: false, DefaultMastershipTtlMs: 3000u,
            EnablePubHeartbeat: false));
        mock.Start();

        using var kuka = new GenericDaemonIpcAdapter(staleTimeoutMs: 500, requestTimeoutMs: 1500, clientId: "kuka-silent-01");
        Assert.True(await kuka.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
        Assert.NotNull(await kuka.GetStatusAsync());

        // 1) Cause a bad-passcode authority error first, then verify NO stale LastAuthorityErrorCode leaks into normal mutators!
        Assert.False(await kuka.ForceTakeoverMastershipAsync("wrong_pass_first"));
        Assert.Equal("invalid_admin_passcode", kuka.ControlAuthority.LastErrorDetail);
        Assert.True(kuka.ControlAuthority.CanDispatchMutators);
        var okWrite = await kuka.SetIoOutputAsync(new HmiIoWriteRequest("DO", 3, true, "u3a-no-stale", 1, "SIM-map-r1", 1));
        Assert.NotNull(okWrite);
        Assert.True(okWrite!.Success == true);

        // 2) Peer acquires mastership; even if KUKA invokes SetIoOutputAsync before SUB pump sees PUB, it returns CONTROL_AUTHORITY_DENIED & reconciles!
        using var peer = new ZmtpIpcV11Client(staleTimeoutMs: 500);
        peer.ConfigureClientIdentity("cobot-silent-peer", ControlAuthorityClientKind.HmiCobot);
        peer.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV12);
        Assert.NotNull(peer.AcquireControlMastership(leaseTtlMs: 3000u));

        var deniedWrite = await kuka.SetIoOutputAsync(new HmiIoWriteRequest("DO", 4, true, "u3a-stolen", 2, "SIM-map-r1", 2));
        Assert.NotNull(deniedWrite);
        Assert.False(deniedWrite!.Success == true);
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, deniedWrite.Error);
        Assert.True(kuka.ControlAuthority.HeldByOther);
        Assert.False(kuka.ControlAuthority.CanDispatchMutators);

        // Also test HMI_SIM IO_WRITE and BackwardStepAsync fail-closed with CONTROL_AUTHORITY_DENIED
        var simIo = await kuka.SendHmiRequestAsync("HMI_SIM", new { op = "IO_WRITE", pin = 4, value = true });
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, simIo!.Payload.GetProperty("error").GetString());
        var bstep = await kuka.BackwardStepAsync();
        Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, bstep!.Error);
    }

    [Fact]
    public async Task Concurrency_ConnectDisposeRace_AndAuthorityChangedCallbackOutsideIoLock_NoDeadlock()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(
            StartHomed: true, RequireMastership: true, DefaultMastershipTtlMs: 3000u,
            EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        // 1) Re-entrant AuthorityChanged listener invoking adapter reads & NotifyWindowFocusOrDeadman must never deadlock
        using (var ad = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-reent-01"))
        {
            int callbacks = 0;
            ad.AuthorityChanged += snap =>
            {
                Interlocked.Increment(ref callbacks);
                _ = ad.ControlAuthority;
                _ = ad.IsConnected;
                _ = ad.NotifyWindowFocusOrDeadman(true, false);
                // Cross-thread _ioLock probe proves AuthorityChanged NEVER fires while holding _ioLock!
                if (snap.Connected)
                {
                    using var probeDone = new ManualResetEventSlim(false);
                    _ = ad.GetStatusAsync().ContinueWith(_ => probeDone.Set(), TaskScheduler.Default);
                    Assert.True(probeDone.Wait(1000), "AuthorityChanged fired while holding _ioLock!");
                }
            };
            Assert.True(await ad.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
            Assert.True(await ad.AcquireMastershipAsync(3000u));
            Assert.True(await ad.ReleaseMastershipAsync());
            ad.Disconnect();
            Assert.True(Volatile.Read(ref callbacks) >= 3);
        }

        // 2) Concurrent ConnectAsync / Dispose race always settles to Connected=false, IsLocalHolder=false without throwing or deadlocking
        for (int i = 0; i < 6; i++)
        {
            var ad = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: $"kuka-race-{i:D2}");
            var connectTask = ad.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint);
            await Task.Delay(i % 3 * 5);
            var disposeTask = Task.Run(() => ad.Dispose());
            await Task.WhenAll(connectTask.ContinueWith(_ => { }), disposeTask).WaitAsync(TimeSpan.FromSeconds(5));
            Assert.False(ad.IsConnected);
            Assert.False(ad.ControlAuthority.Connected);
            Assert.False(ad.ControlAuthority.IsLocalHolder);
        }
    }

    [Fact]
    public async Task FaultInjection_TransportDisconnectDuringAuthorityRefresh_FailClosedWithoutThrowing()
    {
        // Case A: evt-auth-* PUB arrives, then GET_CONTROL_AUTHORITY_STATE throws IOException inside PollAndEvaluateIo (GetStatusAsync)
        using (var tr = new FaultingIdentityTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var ad = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-fault-a"))
        {
            int discCount = 0;
            ad.Disconnected += () => Interlocked.Increment(ref discCount);
            Assert.True(await ad.ConnectAsync("inmem://rep", "inmem://pub"));
            Assert.NotNull(await ad.GetStatusAsync());
            tr.InjectAuthPubEvent();
            tr.FailOnCommand = "GET_CONTROL_AUTHORITY_STATE";

            var statusAfterDrop = await ad.GetStatusAsync();
            Assert.Null(statusAfterDrop);
            Assert.False(ad.IsConnected);
            Assert.False(ad.ControlAuthority.Connected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, ad.LastSafetyBanner.State);
            Assert.True(Volatile.Read(ref discCount) >= 1);
        }

        // Case B: SetIoOutputAsync rejected by daemon, then RefreshRejectedMutatorErrorIo throws IOException -> fail-closed DISCONNECTED
        using (var tr = new FaultingIdentityTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var ad = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-fault-b"))
        {
            int discCount = 0;
            ad.Disconnected += () => Interlocked.Increment(ref discCount);
            Assert.True(await ad.ConnectAsync("inmem://rep", "inmem://pub"));
            Assert.NotNull(await ad.GetStatusAsync());
            tr.RejectCommand = "SET_DIGITAL_OUTPUT_SAFE";
            tr.FailOnCommand = "GET_CONTROL_AUTHORITY_STATE";

            var wr = await ad.SetIoOutputAsync(new HmiIoWriteRequest("DO", 3, true, "u3a-fault", 1, "SIM-map-r1", 1));
            Assert.NotNull(wr);
            Assert.False(wr!.Success == true);
            Assert.Equal("DISCONNECTED", wr.Error);
            Assert.False(ad.IsConnected);
            Assert.False(ad.ControlAuthority.Connected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, ad.LastSafetyBanner.State);
            Assert.True(Volatile.Read(ref discCount) >= 1);
        }

        // Case C: BackwardStepAsync rejected by daemon, then RefreshRejectedMutatorErrorIo throws IOException -> fail-closed DISCONNECTED / UNKNOWN
        using (var tr = new FaultingIdentityTransport(new MockServerOptions(StartHomed: true, RequireMastership: false)))
        using (var ad = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250, requestTimeoutMs: 1500, clientId: "kuka-fault-c"))
        {
            int discCount = 0;
            ad.Disconnected += () => Interlocked.Increment(ref discCount);
            Assert.True(await ad.ConnectAsync("inmem://rep", "inmem://pub"));
            Assert.NotNull(await ad.GetStatusAsync());
            ad.NotifyWindowFocusOrDeadman(true, true);
            tr.RejectCommand = "STEP_BACKWARD_HOLD_LEASE";
            tr.FailOnCommand = "GET_CONTROL_AUTHORITY_STATE";

            var bs = await ad.BackwardStepAsync();
            Assert.NotNull(bs);
            Assert.False(bs!.Success);
            Assert.Equal("DISCONNECTED", bs.Error);
            Assert.Equal("UNKNOWN", bs.State);
            Assert.False(ad.IsConnected);
            Assert.False(ad.ControlAuthority.Connected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, ad.LastSafetyBanner.State);
            Assert.True(Volatile.Read(ref discCount) >= 1);
        }
    }

    private static Task PumpDispatcherAsync()
    {
        PumpDispatcherSync();
        return Task.CompletedTask;
    }

    private static void PumpDispatcherSync()
    {
        var frame = new DispatcherFrame();
        Dispatcher.CurrentDispatcher.BeginInvoke(DispatcherPriority.Background, new Action(() => frame.Continue = false));
        Dispatcher.PushFrame(frame);
    }

    private static T? FindVisualChild<T>(DependencyObject parent, Func<T, bool> predicate) where T : DependencyObject
    {
        int count = VisualTreeHelper.GetChildrenCount(parent);
        for (int i = 0; i < count; i++)
        {
            var child = VisualTreeHelper.GetChild(parent, i);
            if (child is T typed && predicate(typed)) return typed;
            var found = FindVisualChild(child, predicate);
            if (found is not null) return found;
        }
        return null;
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveCppDaemon_CompatAndStrictMastership_Contention_AdminTakeover_EmergencyStop_AndF058Kill()
    {
        bool requireLive = string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal);
        string? envDaemon = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? envFixtures = Environment.GetEnvironmentVariable("ROBOTHMI_FIXTURES_DIR") ?? Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        string? daemonExe = (!string.IsNullOrWhiteSpace(envDaemon) && File.Exists(envDaemon))
            ? envDaemon : FindSiblingBinary("repo-controller-app", Path.Combine("build", "Release", "robotcontroller_daemon.exe"));
        string? fixturesDir = (!string.IsNullOrWhiteSpace(envFixtures) && Directory.Exists(envFixtures))
            ? envFixtures : FindSiblingDir("repo-controller-app", Path.Combine("tests", "fixtures"));
        if (daemonExe is null || fixturesDir is null)
        {
            if (requireLive) Assert.Fail($"ROBOTHMI_E2E_REQUIRE_LIVE=1 but daemon/fixtures missing: daemon={daemonExe}, fixtures={fixturesDir}");
            return;
        }

        // Phase A: Live C++ daemon in default COMPAT_LEASE_ACTIVATED mode
        await RunLiveDaemonScenarioAsync(daemonExe, fixturesDir, strictMode: false);
        // Phase B: Live C++ daemon in --require-mastership STRICT_MASTERSHIP_REQUIRED mode
        await RunLiveDaemonScenarioAsync(daemonExe, fixturesDir, strictMode: true);
    }

    private static Task RunLiveDaemonScenarioAsync(string daemonExe, string fixturesDir, bool strictMode) =>
        RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_u3a_live_{(strictMode ? "strict" : "compat")}_{Guid.NewGuid():N}");
            string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"),
                   dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins");
            foreach (var d in new[] { jobsDir, toolsDir, dataRoot, pinDir }) Directory.CreateDirectory(d);
            string readyFile = Path.Combine(runRoot, "ready.json"), stopFile = Path.Combine(runRoot, "stop.flag");

            Process? daemonProc = null;
            int daemonPid = -1;
            string expectedProcName = Path.GetFileNameWithoutExtension(daemonExe);
            try
            {
                var psi = new ProcessStartInfo(daemonExe)
                {
                    WorkingDirectory = Path.GetDirectoryName(daemonExe)!,
                    UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true
                };
                var args = new List<string>
                {
                    "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", fixturesDir,
                    "--initial-model", "robot_package_e2_valid", "--d1-decimation-stride", "1",
                    "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                    "--session-id", strictMode ? "sess_kuka_u3a_strict" : "sess_kuka_u3a_compat",
                    "--operator-id", "op_kuka_u3a", "--ready-file", readyFile, "--stop-file", stopFile,
                    "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500", "--cycle-sleep-us", "300",
                    "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "90000"
                };
                if (strictMode) { args.Add("--require-mastership"); args.Add("--mastership-ttl-ms"); args.Add("500"); }
                foreach (var a in args) psi.ArgumentList.Add(a);

                daemonProc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
                daemonPid = daemonProc.Id;
                var errTask = daemonProc.StandardError.ReadToEndAsync();
                string repEp = WaitReadyField(readyFile, daemonProc, errTask, "rep_endpoint", 8000);
                string pubEp = WaitReadyField(readyFile, daemonProc, errTask, "pub_endpoint", 8000);

                using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 2500, clientId: "kuka-live-01");
                var opts = ws.Opts(repEp, pubEp);
                using var session = new HmiSessionContext(adapter, opts, a => a());
                using var vm = new HmiShellViewModel(session, opts);

                await session.ConnectAsync();
                await session.Runtime.SyncAsync();
                await vm.SyncTechPackHostTickAsync();

                Assert.True(session.State.IsConnected);
                Assert.Equal(IpcCodec.SchemaV12, adapter.NegotiatedSchemaVersion);
                Assert.Equal("[SIM] · ipc/1.2", vm.LinkStatusText);
                Assert.False(session.HardwareValidated);
                Assert.True(adapter.ControlAuthority.Supported);
                Assert.Equal(strictMode, adapter.ControlAuthority.StrictMode);
                Assert.False(adapter.ControlAuthority.IsLocalHolder);
                Assert.Equal(!strictMode, adapter.ControlAuthority.CanDispatchMutators);

                if (strictMode)
                {
                    Assert.Equal("REQ MASTER", vm.MastershipStatusText);
                    Assert.Equal("MASTERSHIP LOCK", vm.RightRailSubHeader);
                    Assert.False(vm.CanEngageDeadman);
                    // Server enforces CONTROL_AUTHORITY_DENIED on direct mutator, yet all 6 E-Stops pass!
                    var denied = adapter.Client.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 });
                    Assert.False(denied.IsOk);
                    Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, denied.ErrorCode);
                    Assert.True(adapter.Client.SendRaw("JOG_STOP").IsOk, "Strict JOG_STOP failed");
                    var strictStopJob = adapter.Client.SendRaw("STOP_JOB");
                    Assert.NotEqual(ControlAuthorityConstants.ErrorControlAuthorityDenied, strictStopJob.ErrorCode);
                    Assert.True(adapter.Client.SendRaw("STOP_HOMING").IsOk, "Strict STOP_HOMING failed");
                    Assert.True(adapter.Client.SendRaw("WELD_ARC_STOP").IsOk, "Strict WELD_ARC_STOP failed");
                    Assert.True(adapter.Client.SendRaw("DISARM_VLA_STREAM").IsOk, "Strict DISARM_VLA_STREAM failed");
                    Assert.True(adapter.Client.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = false }).IsOk, "Strict JOG_KEEPALIVE(false) failed");
                }
                else
                {
                    Assert.Equal("COMPAT", vm.MastershipStatusText);
                    Assert.False(adapter.LastCapabilities!.ControlAuthority.ExclusiveMastershipEnforced);
                }

                // Second client (HMI_COBOT) acquires -> KUKA detects via evt-auth-* PUB
                using var cobot = new ZmtpIpcV11Client(staleTimeoutMs: 500);
                cobot.ConfigureClientIdentity("cobot-live-02", ControlAuthorityClientKind.HmiCobot);
                cobot.Connect(repEp, pubEp, 2000, IpcCodec.SchemaV12);
                Assert.NotNull(cobot.AcquireControlMastership(leaseTtlMs: 2500u));

                Assert.True(await WaitUntilAsync(() => adapter.ControlAuthority.HeldByOther, 2000),
                    $"Live KUKA did not observe Cobot lease via PUB ({strictMode}): {adapter.ControlAuthority}");
                await session.Runtime.SyncAsync();
                Assert.Equal("HELD: COBOT", vm.MastershipStatusText);
                Assert.Equal("MASTERSHIP LOCK", vm.RightRailSubHeader);
                Assert.False(adapter.ControlAuthority.CanDispatchMutators);

                // Studio read-only client allowed GET_STATUS, denied mutator
                using var studio = new ZmtpIpcV11Client(staleTimeoutMs: 500);
                studio.ConfigureClientIdentity("studio-ro-01", ControlAuthorityClientKind.StudioReadOnly);
                studio.Connect(repEp, pubEp, 2000, IpcCodec.SchemaV12);
                Assert.True(studio.SendRaw("GET_STATUS").IsOk);
                var studioMut = studio.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.4 });
                Assert.False(studioMut.IsOk);
                Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, studioMut.ErrorCode);

                // KUKA ADMIN Force Takeover succeeds -> background renewal survives > 850 ms on 500 ms TTL!
                Assert.True(await adapter.ForceTakeoverMastershipAsync(DevAdminPass, leaseTtlMs: 500u),
                    $"ForceTakeover failed ({strictMode}): {adapter.ControlAuthority}");
                await session.Runtime.SyncAsync();
                Assert.True(adapter.ControlAuthority.IsLocalHolder, $"Not local holder after takeover: {adapter.ControlAuthority}");
                Assert.Equal("MASTER", vm.MastershipStatusText);
                ulong acquiredEpoch = adapter.ControlAuthority.LeaseEpoch;
                await PollAliveForAsync(adapter, 850);
                Assert.True(adapter.ControlAuthority.IsLocalHolder, $"Lost lease during 850ms poll: {adapter.ControlAuthority}");
                Assert.Equal(acquiredEpoch, adapter.Client.ActiveMastershipLease?.LeaseEpoch);

                // Cobot is now blocked on mutator, yet JOG_STOP & STOP_JOB bypass ControlAuthorityManager unconditionally!
                var cobotMut = cobot.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.6 });
                Assert.False(cobotMut.IsOk);
                Assert.Equal(ControlAuthorityConstants.ErrorControlAuthorityDenied, cobotMut.ErrorCode);
                Assert.True(cobot.SendJogStop(), "Cobot JOG_STOP failed");
                var cobotStopJob = cobot.SendRaw("STOP_JOB");
                Assert.NotEqual(ControlAuthorityConstants.ErrorControlAuthorityDenied, cobotStopJob.ErrorCode);

                // KUKA switches role to EXPERT then releases -> daemon resets role back to Operator
                var swExp = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "USER_SWITCH", role = "EXPERT", passcode = DevExpertPass });
                Assert.True(swExp!.Payload.GetProperty("success").GetBoolean(), $"USER_SWITCH EXPERT failed: {swExp.Payload}");
                Assert.True(await adapter.ReleaseMastershipAsync(), $"ReleaseMastershipAsync failed: {adapter.ControlAuthority}");
                Assert.False(adapter.ControlAuthority.IsLocalHolder);
                var syncRel = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SYNC" });
                Assert.Equal("Operator", syncRel!.Payload.GetProperty("role").GetString());

                // Re-acquire, start homing -> arm ENABLE + JOG -> sudden daemon kill -> F058 <= 250 ms & lease cleared!
                Assert.True(await adapter.AcquireMastershipAsync(leaseTtlMs: 2000u), $"Re-acquire failed: {adapter.ControlAuthority}");
                var homeStart = adapter.Client.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 });
                Assert.True(homeStart.IsOk, $"START_HOMING failed: {homeStart.ErrorCode} {homeStart.ErrorDetail}");
                Assert.True(await WaitUntilAsync(() =>
                {
                    adapter.GetStatusAsync().GetAwaiter().GetResult();
                    return adapter.LastSnapshot.Status is { IsHomed: true, RunnerState: "IDLE" };
                }, 12000, 40), "Daemon homing timed out.");
                await session.Runtime.SyncAsync();
                var enLive = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true });
                Assert.True(enLive!.Payload.GetProperty("success").GetBoolean(), $"ENABLE failed: {enLive.Payload}");
                var jogLive = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 });
                Assert.True(jogLive!.Payload.GetProperty("success").GetBoolean(), $"JOG_BEGIN failed: {jogLive.Payload}");

                var sw = Stopwatch.StartNew();
                daemonProc.Kill(entireProcessTree: true);
                Assert.True(daemonProc.WaitForExit(2000));
                var postKill = await adapter.GetStatusAsync();
                sw.Stop();

                Assert.Null(postKill);
                Assert.False(adapter.IsConnected);
                Assert.Null(adapter.Client.ActiveMastershipLease);
                Assert.False(adapter.ControlAuthority.IsLocalHolder);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
                Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Live F058 kill took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
                Console.WriteLine($"[KUKA_U3A_LIVE_PASS] mode={(strictMode ? "STRICT" : "COMPAT")} f058_kill_ms={sw.Elapsed.TotalMilliseconds:F2}");
            }
            finally
            {
                if (daemonProc is not null)
                {
                    try
                    {
                        if (!daemonProc.HasExited)
                        {
                            File.WriteAllText(stopFile, "stop");
                            if (!daemonProc.WaitForExit(2000)) { daemonProc.Kill(true); daemonProc.WaitForExit(2000); }
                        }
                    }
                    catch { }
                    daemonProc.Dispose();
                }
                try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
            }

            bool alive = false;
            try { using var p = Process.GetProcessById(daemonPid); alive = !p.HasExited && string.Equals(p.ProcessName, expectedProcName, StringComparison.OrdinalIgnoreCase); }
            catch { }
            Assert.False(alive, $"Leaked controller daemon PID={daemonPid}");
        });

    private static string? FindSiblingBinary(string siblingRepo, string relPath)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        for (int i = 0; i < 10 && dir is not null; i++, dir = dir.Parent)
        {
            string candidate = Path.Combine(dir.FullName, siblingRepo, relPath);
            if (File.Exists(candidate)) return candidate;
        }
        return null;
    }

    private static string? FindSiblingDir(string siblingRepo, string relPath)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        for (int i = 0; i < 10 && dir is not null; i++, dir = dir.Parent)
        {
            string candidate = Path.Combine(dir.FullName, siblingRepo, relPath);
            if (Directory.Exists(candidate)) return candidate;
        }
        return null;
    }

    private static string WaitReadyField(string readyPath, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited)
                throw new InvalidOperationException($"Daemon exited early ({proc.ExitCode}): {errTask.GetAwaiter().GetResult()}");
            if (File.Exists(readyPath))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyPath));
                    if (doc.RootElement.TryGetProperty(field, out var v) && v.ValueKind == JsonValueKind.String && !string.IsNullOrEmpty(v.GetString()))
                        return v.GetString()!;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for {field} in {readyPath}");
    }

    private sealed class FaultingIdentityTransport : ISchemaNegotiableIpcTransport, IIdentityAwareIpcTransport
    {
        private readonly InMemoryMockTransport _inner;
        private readonly Queue<IpcEnvelopeDto> _injectedEvents = new();
        public string? RejectCommand { get; set; }
        public string? FailOnCommand { get; set; }
        public FaultingIdentityTransport(MockServerOptions opts) => _inner = new InMemoryMockTransport(opts);
        public void InjectAuthPubEvent() =>
            _injectedEvents.Enqueue(new IpcEnvelopeDto(IpcCodec.SchemaV12, "STATUS", "evt-auth-fault", 1L, new JsonObject()));
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public bool IsConnected => _inner.IsConnected;
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => _inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
        {
            if (_injectedEvents.Count > 0) { envelope = _injectedEvents.Dequeue(); return true; }
            return _inner.TryPollEvent(out envelope, timeoutMs);
        }
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500) =>
            SendRequest(type, correlationId, payload, identity: null, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload, IpcRequestIdentity? identity, int timeoutMs = 1500)
        {
            if (string.Equals(type, FailOnCommand, StringComparison.Ordinal))
            {
                _inner.Disconnect();
                throw new IOException($"Injected transport disconnect on {type}");
            }
            if (string.Equals(type, RejectCommand, StringComparison.Ordinal))
                return new IpcEnvelopeDto(_inner.SchemaVersion, "ERROR", correlationId, 1L, new JsonObject { ["status"] = "ERROR", ["error_code"] = "INJECTED_REJECT", ["error_detail"] = "simulated" });
            return _inner.SendRequest(type, correlationId, payload, identity, timeoutMs);
        }
    }

    private sealed class PlainLegacyTransportStub : IHmiIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => _inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500) =>
            _inner.SendRequest(type, correlationId, payload, timeoutMs);
    }
}
