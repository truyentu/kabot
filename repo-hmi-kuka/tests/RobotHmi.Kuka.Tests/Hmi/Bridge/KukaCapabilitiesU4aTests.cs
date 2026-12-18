using System.Diagnostics;
using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows.Threading;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.TechPacks;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

/// <summary>
/// KABOT-IPC-CAPS-U4A verification suite (HMI SDK v0.1.5, ipc/1.2, B24-DEBT-03 #3, decoupled backend identity honesty).
/// </summary>
[Collection("Live3ProcessE2E")]
public sealed class KukaCapabilitiesU4aTests
{
    private sealed class TempWorkspace : IDisposable
    {
        public string Dir { get; }
        public TempWorkspace() { Dir = Path.Combine(Path.GetTempPath(), $"kuka_u4a_{Guid.NewGuid():N}"); Directory.CreateDirectory(Dir); }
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

    [Fact]
    public void BackendIdentityHonestyMatrix_RejectsPartialContradictions_AndGatesHardwareValidated()
    {
        static StatusPayload BaseStatus(string driver, string capKey, string? bk, string? df, string? em, bool? hv, string ver = "1.2", int minor = 2) => new()
        {
            ProtocolVersion = ver,
            ProtocolMajor = 1,
            ProtocolMinor = minor,
            HmiMeta = new HmiMetadata { Schema = 1, SourceSession = "S1", SourceSequence = 1, ContextRevision = 1, CapabilityRevision = 1, Quality = "VALID", ProtocolMajor = 1, ProtocolMinor = minor },
            DriverName = driver,
            BackendKind = bk,
            DriverFamily = df,
            ExecutionModel = em,
            HardwareValidated = hv,
            HmiCapabilities = new() { [capKey] = true }
        };

        Assert.True(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("SimulatedDrive", "sim", "SIMULATED", "SIMULATED_DRIVE", "CYCLIC_SETPOINT", false),
            out var kSim, out var hvSim));
        Assert.Equal("sim", kSim);
        Assert.False(hvSim);
        Assert.Equal("[SIM]", KukaBackendAndAxisProjection.FormatBackendBadge(kSim, hvSim));

        Assert.False(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("SimulatedDrive", "sim", "SIMULATED", "SIMULATED_DRIVE", "CYCLIC_SETPOINT", true),
            out _, out var hvFail1));
        Assert.False(hvFail1);
        Assert.Equal("[UNKNOWN]", KukaBackendAndAxisProjection.FormatBackendBadge("SIMULATED", hardwareValidated: true));

        // ipc/1.2 status omitting all 4 backend fields MUST be rejected fail-closed
        Assert.False(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("SimulatedDrive", "sim", null, null, null, null, ver: "1.2", minor: 2), out _, out _));

        // Valid ETHERCAT_CIA402 unvalidated vs validated
        Assert.True(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("CiA402Drive", "cia402_hw", "ETHERCAT_CIA402", "ETHERCAT_CIA402", "CYCLIC_SETPOINT", false),
            out var kCia0, out var hvCia0));
        Assert.Equal("cia402_hw", kCia0);
        Assert.False(hvCia0);
        Assert.Equal("[UNVALIDATED — CiA-402]", KukaBackendAndAxisProjection.FormatBackendBadge(kCia0, hvCia0));

        Assert.True(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("CiA402Drive", "cia402_hw", "ETHERCAT_CIA402", "ETHERCAT_CIA402", "CYCLIC_SETPOINT", true),
            out var kCia1, out var hvCia1));
        Assert.Equal("[HW — CiA-402]", KukaBackendAndAxisProjection.FormatBackendBadge(kCia1, hvCia1));

        // Valid SMC606_STREAM unvalidated vs validated
        Assert.True(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("Smc606IecDrive", "smc606_stream", "SMC606_STREAM", "SMC606_IEC", "SEGMENT_STREAM", false),
            out var kSmc0, out var hvSmc0));
        Assert.Equal("[UNVALIDATED — SMC606]", KukaBackendAndAxisProjection.FormatBackendBadge(kSmc0, hvSmc0));

        Assert.True(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("Smc606IecDrive", "smc606_stream", "SMC606_STREAM", "SMC606_IEC", "SEGMENT_STREAM", true),
            out var kSmc1, out var hvSmc1));
        Assert.Equal("[HW — SMC606]", KukaBackendAndAxisProjection.FormatBackendBadge(kSmc1, hvSmc1));

        // Driver mismatch resets out hardwareValidated=false
        Assert.False(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("SimulatedDrive", "cia402_hw", "ETHERCAT_CIA402", "ETHERCAT_CIA402", "CYCLIC_SETPOINT", true),
            out var bkBad, out var hvBad));
        Assert.Null(bkBad);
        Assert.False(hvBad);

        // Cross-field contradictions & partial subset
        Assert.False(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("Smc606IecDrive", "smc606_stream", "SMC606_STREAM", "SMC606_IEC", "CYCLIC_SETPOINT", false), out _, out _));
        Assert.False(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("SimulatedDrive", "sim", "SIMULATED", "SIMULATED_DRIVE", "SEGMENT_STREAM", false), out _, out _));
        Assert.False(KukaBackendAndAxisProjection.IsAllowedStatusBackend(
            BaseStatus("SimulatedDrive", "sim", "SIMULATED", null, "CYCLIC_SETPOINT", false), out _, out _));
    }

    [Fact]
    public async Task SimulatedBackend_StepCia402Supervision_NeverFalselyShowsHwCia402Badge()
    {
        using var ws = new TempWorkspace();
        using var tr = new Cia402Wave8SimTransport();
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, ws.Opts("inmem://rep", "inmem://pub"), a => a());

        await session.ConnectAsync();
        Assert.True(session.State.IsConnected);
        Assert.Equal(IpcCodec.SchemaV12, adapter.NegotiatedSchemaVersion);
        Assert.NotNull(adapter.LastCapabilities);
        Assert.Equal("[SIM]", session.BackendDisplayBadge);
        Assert.False(session.HardwareValidated);
        Assert.Equal(ControllerCapabilityConstants.DriverSimulatedDrive, session.DriverFamily);
        Assert.Equal(ControllerCapabilityConstants.ExecutionCyclicSetpoint, session.ExecutionModel);

        tr.Cia402Armed = true;
        tr.Cia402OperationEnabled = true;
        await session.Runtime.SyncAsync();
        Assert.True(adapter.LastSnapshot.Wave8?.Cia402Armed == true);
        Assert.Equal(ControllerCapabilityConstants.BackendSimulated, adapter.ActiveBackendIdentity?.BackendKind);
        Assert.Equal("SimulatedDrive", session.Status?.DriverName);
        Assert.Equal("[SIM]", session.BackendDisplayBadge);
        Assert.False(session.HardwareValidated);

        tr.Cia402FaultLatched = true;
        var postFault = await adapter.GetStatusAsync();
        Assert.NotNull(postFault);
        Assert.True(adapter.LastSnapshot.Wave8?.Cia402FaultLatched == true);
        Assert.Equal("[SIM]", session.BackendDisplayBadge);
        Assert.False(session.HardwareValidated);
    }

    [Theory]
    [InlineData("ETHERCAT_CIA402", "ETHERCAT_CIA402", "CYCLIC_SETPOINT", "CiA402Drive", "cia402_hw", "[UNVALIDATED — CiA-402]")]
    [InlineData("SMC606_STREAM", "SMC606_IEC", "SEGMENT_STREAM", "Smc606IecDrive", "smc606_stream", "[UNVALIDATED — SMC606]")]
    public async Task MockServer_NonSimBackends_ShowUnvalidatedBadges_AndIoSimulationOnlyTrueUnderPendingLinuxHw(
        string wireBackend, string expectedDriverFamily, string expectedExecModel,
        string expectedDriverName, string expectedKukaKind, string expectedBadge)
    {
        using var ws = new TempWorkspace();
        using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, BackendKind: wireBackend));
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, ws.Opts("inmem://rep", "inmem://pub"), a => a());

        await session.ConnectAsync();
        Assert.True(session.State.IsConnected);
        Assert.Equal(IpcCodec.SchemaV12, adapter.NegotiatedSchemaVersion);
        Assert.Equal(expectedKukaKind, session.BackendKind);
        Assert.Equal(expectedDriverFamily, session.DriverFamily);
        Assert.Equal(expectedExecModel, session.ExecutionModel);
        Assert.False(session.HardwareValidated);
        Assert.Equal(expectedDriverName, session.Status?.DriverName);
        Assert.Equal(expectedBadge, session.BackendDisplayBadge);

        // MAJOR-4 regression: GetIoStateAsync MUST keep SimulationOnly=true while hardware_validated=false
        var io = await adapter.GetIoStateAsync();
        Assert.NotNull(io);
        Assert.True(io!.SimulationOnly);
        Assert.Equal(expectedDriverName, io.Driver);

        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh);
        var f = session.Runtime.Facts!.Value;
        Assert.Equal(expectedKukaKind, f.GetProperty("backend_kind").GetString());
        Assert.Equal(expectedDriverFamily, f.GetProperty("driver_family").GetString());
        Assert.Equal(expectedExecModel, f.GetProperty("execution_model").GetString());
        Assert.False(f.GetProperty("hardware_validated").GetBoolean());
    }

    [Theory]
    [InlineData(StatusMutationMode.OmitAll4)]
    [InlineData(StatusMutationMode.ContradictHelloSmc606)]
    [InlineData(StatusMutationMode.WireTupleSimHwValidatedTrue)]
    [InlineData(StatusMutationMode.WireTuplePartial2Of4)]
    public Task Ipc12StatusBackendFaults_FailClosedImmediately_SendJogStop_AndDisconnectSession(StatusMutationMode mode)
    {
        return RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            using var faulted = new StatusMutatingIpc12Transport(inner, StatusMutationMode.None);
            using var adapter = new GenericDaemonIpcAdapter(faulted, staleTimeoutMs: 250);
            var opts = ws.Opts("stub://rep", "stub://pub");
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);

            await session.ConnectAsync();
            await session.Runtime.SyncAsync();
            Assert.True(session.State.IsConnected);
            Assert.Equal(3, vm.TechPackHost.LoadedTechPacks.Count);

            // Engage ENABLE + JOG_BEGIN so we verify JOG_STOP fires on mid-session backend fault
            Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
            Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 }))!.Payload.GetProperty("success").GetBoolean());
            Assert.True(adapter.IsJogOrBstepActive);

            // Inject mid-session wire STATUS fault (MAJOR-1, MAJOR-2, MAJOR-3 regression)
            faulted.Mode = mode;
            var status = await adapter.GetStatusAsync();
            await vm.SyncTechPackHostTickAsync();

            Assert.Null(status);
            Assert.False(adapter.IsConnected);
            Assert.False(adapter.IsJogOrBstepActive);
            Assert.Contains("JOG_STOP", inner.SentCommands);
            Assert.Null(adapter.LastCapabilities);
            Assert.Null(adapter.ActiveBackendIdentity);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
            Assert.True(adapter.LastSafetyBanner.MotionLocked);

            // HmiSessionContext & HmiShellViewModel MUST transition to disconnected/fail-closed immediately
            Assert.False(session.State.IsConnected);
            Assert.Null(session.Status);
            Assert.Equal(HmiSourceQuality.Unknown, session.Quality);
            Assert.Equal("[UNKNOWN]", session.BackendDisplayBadge);
            Assert.Equal("OFFLINE · F058", vm.LinkStatusText);
            Assert.Empty(vm.TechPackHost.LoadedTechPacks);
        });
    }

    [Fact]
    public Task SuddenDisconnectMidSession_ResetsSessionContextAndAllowsCleanReconnect()
    {
        return RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
            var opts = ws.Opts("inmem://rep", "inmem://pub");
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);

            await session.ConnectAsync();
            Assert.True(session.State.IsConnected);
            Assert.Equal(3, vm.TechPackHost.LoadedTechPacks.Count);
            Assert.Equal("[SIM] · ipc/1.2", vm.LinkStatusText);

            tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            var dead = await adapter.GetStatusAsync();
            Assert.Null(dead);
            Assert.False(adapter.IsConnected);
            Assert.Null(adapter.ActiveBackendIdentity);
            Assert.Null(adapter.LastCapabilities);
            Assert.False(session.State.IsConnected);
            Assert.Equal("[UNKNOWN]", session.BackendDisplayBadge);
            Assert.Equal("OFFLINE · F058", vm.LinkStatusText);
            Assert.Empty(vm.TechPackHost.LoadedTechPacks);

            // Clean reconnect must succeed (session wasn't stuck in IsConnected=true!)
            tr.Faults.Clear();
            await session.ConnectAsync();
            Assert.True(session.State.IsConnected);
            Assert.Equal(3, vm.TechPackHost.LoadedTechPacks.Count);
            Assert.Equal("[SIM] · ipc/1.2", vm.LinkStatusText);
        });
    }

    [Theory]
    [InlineData(IpcCodec.SchemaV11, 3)]
    [InlineData(IpcCodec.SchemaV10, 0)]
    public Task LegacyIpc11AndIpc10Fallback_NeverInfersCia402Hw_AndAppliesControlledTechPackGating(
        string legacySchema, int expectedLoadedPacks)
    {
        return RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            using var stub = new LegacySchemaStubTransport(legacySchema, cia402ArmedInWave8: true);
            using var adapter = new GenericDaemonIpcAdapter(stub, staleTimeoutMs: 250);
            var opts = ws.Opts("stub://rep", "stub://pub");
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);

            Assert.Empty(vm.TechPackHost.LoadedTechPacks);
            await session.ConnectAsync();
            Assert.True(session.State.IsConnected);
            Assert.Equal(legacySchema, adapter.NegotiatedSchemaVersion);
            Assert.Null(adapter.LastCapabilities);
            Assert.False(session.HardwareValidated);
            Assert.Equal("[SIM]", session.BackendDisplayBadge);
            Assert.Equal($"[SIM] · {legacySchema}", vm.LinkStatusText);
            Assert.Equal(expectedLoadedPacks, vm.TechPackHost.LoadedTechPacks.Count);

            session.Disconnect();
            Assert.Empty(vm.TechPackHost.LoadedTechPacks);
            Assert.Equal("OFFLINE · F058", vm.LinkStatusText);
        });
    }

    [Fact]
    public async Task PlainNonNegotiableTransport_ConnectsOnIpc11Fallback_WithoutFalseCia402()
    {
        using var ws = new TempWorkspace();
        using var plain = new PlainNonNegotiableTransport();
        using var adapter = new GenericDaemonIpcAdapter(plain, staleTimeoutMs: 250);
        using var session = new HmiSessionContext(adapter, ws.Opts("plain://rep", "plain://pub"), a => a());

        await session.ConnectAsync();
        Assert.True(session.State.IsConnected);
        Assert.Equal(IpcCodec.SchemaV11, adapter.NegotiatedSchemaVersion);
        Assert.Equal("[SIM]", session.BackendDisplayBadge);
        Assert.False(session.HardwareValidated);
    }

    [Fact]
    public Task DynamicTechPacks_CloseB24Debt03_RevokeRoutesOnShrinkAndDisconnect_AndProtectExternalRegistryAndTickGen()
    {
        return RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            using var partial = new CustomCapabilitiesIpc12Transport(arcWelding: true, stagedWeldJob: true, boundedAutonomy: false);
            using var adapter = new GenericDaemonIpcAdapter(partial, staleTimeoutMs: 250);
            var opts = ws.Opts("stub://rep", "stub://pub");
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);

            Assert.Empty(vm.TechPackHost.LoadedTechPacks);
            await session.ConnectAsync();
            Assert.Single(vm.TechPackHost.LoadedTechPacks);
            Assert.Equal("kuka.techpack.cad-multiseam", vm.TechPackHost.LoadedTechPacks[0].PackId);
            Assert.True(vm.TechPackHost.NavigateTo(CadMultiSeamTechPack.RouteSeams));
            Assert.False(vm.TechPackHost.NavigateTo(Vision6DTechPack.RouteLocate));
            Assert.False(vm.TechPackHost.NavigateTo(BeadQaTechPack.RouteInspect));

            // Push seam into CadMultiSeamPack then shrink to 0 capabilities -> ResetForUnload clears seams & revokes route!
            vm.CadMultiSeamPack.SetExtractedSeams([new WeldSeamTrail3D("s1", "base", [new Vec3d(0, 0, 0), new Vec3d(50, 0, 0)], false)]);
            Assert.Single(vm.CadMultiSeamPack.ExtractedSeams);
            var zeroCaps = partial.BuildCapabilities(arcWelding: false, stagedWeldJob: false, boundedAutonomy: false);
            vm.TechPackHost.SyncTechPacksFromCapabilities(zeroCaps, IpcCodec.SchemaV12, [vm.Vision6DPack, vm.CadMultiSeamPack, vm.BeadQaPack]);
            Assert.Empty(vm.TechPackHost.LoadedTechPacks);
            Assert.Empty(vm.CadMultiSeamPack.ExtractedSeams);
            Assert.Null(vm.TechPackHost.ActiveRouteId);
            Assert.False(vm.TechPackHost.NavigateTo(CadMultiSeamTechPack.RouteSeams));
            Assert.DoesNotContain(vm.TechPackHost.RouteRegistry.Routes, r => r.RouteId == CadMultiSeamTechPack.RouteSeams);

            // External InMemoryShellRouteRegistry: foreign pre-existing route is NOT hijacked/stolen; revoked host route IS reusable
            var extReg = new InMemoryShellRouteRegistry();
            extReg.RegisterRoute(new ShellRouteDescriptor("SHELL-FOREIGN", "Foreign Shell Route", "Shell", HmiUserRole.Operator));
            var extHost = new KukaShellHost(routeRegistry: extReg);
            var v6d = new Vision6DTechPack();
            var cad = new CadMultiSeamTechPack();
            var bqa = new BeadQaTechPack();
            var fullCaps = partial.BuildCapabilities(arcWelding: true, stagedWeldJob: true, boundedAutonomy: true);
            extHost.SyncTechPacksFromCapabilities(fullCaps, IpcCodec.SchemaV12, [v6d, cad, bqa]);
            Assert.Equal(3, extHost.LoadedTechPacks.Count);
            Assert.True(extHost.NavigateTo(Vision6DTechPack.RouteLocate));
            Assert.True(extHost.NavigateTo("SHELL-FOREIGN"));
            extHost.SyncTechPacksFromCapabilities(null, null, [v6d, cad, bqa]);
            Assert.Empty(extHost.LoadedTechPacks);
            Assert.False(extHost.NavigateTo(Vision6DTechPack.RouteLocate));
            Assert.True(extHost.NavigateTo("SHELL-FOREIGN"));
            extHost.SyncTechPacksFromCapabilities(fullCaps, IpcCodec.SchemaV12, [v6d, cad, bqa]);
            Assert.Equal(3, extHost.LoadedTechPacks.Count);
            Assert.True(extHost.NavigateTo(Vision6DTechPack.RouteLocate));

            // Foreign route collision throws instead of silently hijacking
            var collidingPack = new CollidingRoutePack("SHELL-FOREIGN");
            Assert.Throws<InvalidOperationException>(() => extHost.RegisterTechPack(collidingPack, []));
            Assert.True(extHost.NavigateTo("SHELL-FOREIGN"));

            // Re-entrant tick guard (_tickGen): newer disconnect tick supersedes an older yielded tick
            var reHost = new KukaShellHost();
            var gateTcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
            var enteredTcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
            reHost.RegisterTechPack(new YieldingModeChangePack(enteredTcs, gateTcs), []);
            var freshStatus = new StatusSnapshotDto(true, true, 1.0, "IDLE", "AUTO", "IDLE", "", 0, 0, 0, 0, "SIMULATED", "SIMULATED_DRIVE", "CYCLIC_SETPOINT", false);
            var freshIo = new IoStateSnapshotDto(true, true, false, false, true, 1UL, "ACCEPT", 0, false, false);
            var modeChangeSnap = new TelemetrySnapshotV11(IpcCodec.SchemaV12, 1UL, 1UL, 100L, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.Auto, freshStatus, null, freshIo, null, null, null, null, null, false);
            var disconnectSnap = new TelemetrySnapshotV11(IpcCodec.SchemaV12, 2UL, 2UL, 110L, ConnectionFreshnessState.Disconnected, CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);
            var olderTick = reHost.ProcessTelemetryTickAsync(modeChangeSnap).AsTask();
            await enteredTcs.Task;
            var newerDisconnect = await reHost.ProcessTelemetryTickAsync(disconnectSnap);
            gateTcs.TrySetResult();
            var olderResult = await olderTick;
            Assert.Equal(newerDisconnect.SceneRevision, olderResult.SceneRevision);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, reHost.LastSafetyBanner.State);
        });
    }

    [Fact]
    public Task SelectRobotModel_RefreshesControllerCapabilities_5DofPlusE1_AndUpdatesIdentityPopup()
    {
        return RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
            var opts = ws.Opts("inmem://rep", "inmem://pub");
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);

            await session.ConnectAsync();
            await session.Runtime.SyncAsync();
            await vm.SyncTechPackHostTickAsync();

            Assert.Equal("[SIM] · ipc/1.2", vm.LinkStatusText);
            Assert.Equal(3, vm.TechPackHost.LoadedTechPacks.Count);
            Assert.NotNull(adapter.LastCapabilities);
            Assert.False(adapter.LastCapabilities!.Morphology.Supports5DofPlusE1);
            Assert.Equal(6, adapter.LastCapabilities.Morphology.ArmDof);

            var mRes = await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "5dof_e1" });
            Assert.True(mRes.GetProperty("success").GetBoolean());
            await vm.SyncTechPackHostTickAsync();

            var caps5e1 = adapter.LastCapabilities;
            Assert.NotNull(caps5e1);
            Assert.True(caps5e1!.Morphology.Supports5DofPlusE1);
            Assert.Equal(5, caps5e1.Morphology.ArmDof);
            Assert.Equal(1, caps5e1.Morphology.NumExternalAxes);
            Assert.Equal(6, caps5e1.Morphology.NumJoints);

            vm.TopbarCommand.Execute("identity");
            Assert.Contains("Protocol: ipc/1.2", vm.PopupDetails);
            Assert.Contains("SIMULATED / SIMULATED_DRIVE / CYCLIC_SETPOINT (hardware_validated=false)", vm.PopupDetails);
            Assert.Contains("5dof_e1", vm.PopupDetails);
            Assert.Contains("arm=5, ext=1", vm.PopupDetails);
            Assert.Contains("live_arc=false", vm.PopupDetails);
        });
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public Task LiveCppDaemon_Ipc12Capabilities_Cia402SimStaysSim_AndSuddenKillClearsTechPacksWithinF058()
    {
        bool requireLive = string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal);
        string? envDaemon = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? envFixtures = Environment.GetEnvironmentVariable("ROBOTHMI_FIXTURES_DIR") ?? Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        string? daemonExe = (!string.IsNullOrWhiteSpace(envDaemon) && File.Exists(envDaemon))
            ? envDaemon
            : FindSiblingBinary("repo-controller-app", Path.Combine("build", "Release", "robotcontroller_daemon.exe"));
        string? fixturesDir = (!string.IsNullOrWhiteSpace(envFixtures) && Directory.Exists(envFixtures))
            ? envFixtures
            : FindSiblingDir("repo-controller-app", Path.Combine("tests", "fixtures"));
        if (daemonExe is null || fixturesDir is null)
        {
            if (requireLive)
                Assert.Fail($"ROBOTHMI_E2E_REQUIRE_LIVE=1 but controller daemon or fixtures missing: daemon={daemonExe}, fixtures={fixturesDir}");
            return Task.CompletedTask;
        }

        return RunStaAsync(async () =>
        {
            using var ws = new TempWorkspace();
            string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_u4a_live_{Guid.NewGuid():N}");
            string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"),
                   dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins");
            Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir);
            Directory.CreateDirectory(dataRoot); Directory.CreateDirectory(pinDir);
            string readyFile = Path.Combine(runRoot, "ready.json"), stopFile = Path.Combine(runRoot, "stop.flag");

            Process? daemonProc = null;
            int daemonPid = -1;
            string expectedProcName = Path.GetFileNameWithoutExtension(daemonExe);
            try
            {
                var psi = new ProcessStartInfo(daemonExe)
                {
                    WorkingDirectory = Path.GetDirectoryName(daemonExe)!,
                    UseShellExecute = false,
                    CreateNoWindow = true,
                    RedirectStandardError = true
                };
                foreach (var a in new[]
                {
                    "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", fixturesDir,
                    "--initial-model", "robot_package_e2_valid", "--d1-decimation-stride", "1",
                    "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                    "--session-id", "sess_kuka_u4a_live", "--operator-id", "op_kuka_u4a", "--ready-file", readyFile,
                    "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500",
                    "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "90000"
                })
                    psi.ArgumentList.Add(a);

                daemonProc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
                daemonPid = daemonProc.Id;
                var errTask = daemonProc.StandardError.ReadToEndAsync();
                string repEp = WaitReadyField(readyFile, daemonProc, errTask, "rep_endpoint", 8000);
                string pubEp = WaitReadyField(readyFile, daemonProc, errTask, "pub_endpoint", 8000);

                using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 2500);
                var opts = ws.Opts(repEp, pubEp);
                using var session = new HmiSessionContext(adapter, opts, a => a());
                using var vm = new HmiShellViewModel(session, opts);

                Assert.Empty(vm.TechPackHost.LoadedTechPacks);
                Assert.Equal("OFFLINE · F058", vm.LinkStatusText);

                await session.ConnectAsync();
                await session.Runtime.SyncAsync();
                await vm.SyncTechPackHostTickAsync();

                Assert.True(session.State.IsConnected);
                Assert.Equal(IpcCodec.SchemaV12, adapter.NegotiatedSchemaVersion);
                Assert.Equal("[SIM]", session.BackendDisplayBadge);
                Assert.False(session.HardwareValidated);
                Assert.Equal("[SIM] · ipc/1.2", vm.LinkStatusText);
                Assert.Equal(3, vm.TechPackHost.LoadedTechPacks.Count);
                Assert.NotNull(adapter.LastCapabilities);
                Assert.Equal(ControllerCapabilityConstants.BackendSimulated, adapter.LastCapabilities!.Backend.BackendKind);
                Assert.False(adapter.LastCapabilities.Backend.HardwareValidated);
                Assert.False(adapter.LastCapabilities.Process.LiveArcExecutionAuthorized);
                Assert.False(adapter.LastCapabilities.ControlAuthority.ExclusiveMastershipEnforced);

                var arm = adapter.Client.SendRaw("STEP_CIA402_DRIVE_STATE", new JsonObject
                {
                    ["controlword_0x6040"] = 0x0006, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false
                });
                Assert.True(arm.IsOk, $"STEP_CIA402_DRIVE_STATE failed: {arm.ErrorCode} {arm.ErrorDetail}");
                await session.Runtime.SyncAsync();
                await vm.SyncTechPackHostTickAsync();
                Assert.True(adapter.LastSnapshot.Wave8?.Cia402Armed == true);
                Assert.Equal("[SIM]", session.BackendDisplayBadge);
                Assert.False(session.HardwareValidated);
                Assert.Equal("[SIM] · ipc/1.2", vm.LinkStatusText);

                var sw = Stopwatch.StartNew();
                daemonProc.Kill(entireProcessTree: true);
                Assert.True(daemonProc.WaitForExit(2000));
                var postKill = await adapter.GetStatusAsync();
                sw.Stop();
                await vm.SyncTechPackHostTickAsync();

                Assert.Null(postKill);
                Assert.False(adapter.IsConnected);
                Assert.Null(adapter.LastCapabilities);
                Assert.Null(adapter.ActiveBackendIdentity);
                Assert.False(session.State.IsConnected);
                Assert.Equal("[UNKNOWN]", session.BackendDisplayBadge);
                Assert.Equal("OFFLINE · F058", vm.LinkStatusText);
                Assert.Empty(vm.TechPackHost.LoadedTechPacks);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
                Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 kill exceeded 250ms: {sw.Elapsed.TotalMilliseconds:F2}ms");
                Console.WriteLine($"[KUKA_U4A_LIVE_PASS] schema={IpcCodec.SchemaV12} f058_kill_ms={sw.Elapsed.TotalMilliseconds:F2}");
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
            try
            {
                using var p = Process.GetProcessById(daemonPid);
                alive = !p.HasExited && string.Equals(p.ProcessName, expectedProcName, StringComparison.OrdinalIgnoreCase);
            }
            catch { }
            Assert.False(alive, $"Leaked controller daemon PID={daemonPid}");
        });
    }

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

    public enum StatusMutationMode { None, OmitAll4, ContradictHelloSmc606, WireTupleSimHwValidatedTrue, WireTuplePartial2Of4 }

    private sealed class StatusMutatingIpc12Transport(InMemoryMockTransport inner, StatusMutationMode mode) : ISchemaNegotiableIpcTransport
    {
        public StatusMutationMode Mode { get; set; } = mode;
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public void Dispose() => inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var resp = inner.SendRequest(type, correlationId, payload, timeoutMs);
            if (Mode != StatusMutationMode.None && type == "GET_STATUS" && resp.Type == "STATUS")
            {
                var p = (JsonObject)resp.Payload.DeepClone();
                switch (Mode)
                {
                    case StatusMutationMode.OmitAll4:
                        p.Remove("backend_kind"); p.Remove("driver_family"); p.Remove("execution_model"); p.Remove("hardware_validated");
                        break;
                    case StatusMutationMode.ContradictHelloSmc606:
                        p["backend_kind"] = "SMC606_STREAM"; p["driver_family"] = "SMC606_IEC"; p["execution_model"] = "SEGMENT_STREAM"; p["hardware_validated"] = false;
                        break;
                    case StatusMutationMode.WireTupleSimHwValidatedTrue:
                        p["backend_kind"] = "SIMULATED"; p["driver_family"] = "SIMULATED_DRIVE"; p["execution_model"] = "CYCLIC_SETPOINT"; p["hardware_validated"] = true;
                        break;
                    case StatusMutationMode.WireTuplePartial2Of4:
                        p.Remove("execution_model"); p.Remove("hardware_validated");
                        break;
                }
                return new IpcEnvelopeDto(resp.SchemaVersion, resp.Type, resp.CorrelationId, resp.TsMs, p);
            }
            return resp;
        }
    }

    private sealed class Cia402Wave8SimTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool Cia402Armed { get; set; }
        public bool Cia402OperationEnabled { get; set; } = true;
        public bool Cia402FaultLatched { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => _inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var resp = _inner.SendRequest(type, correlationId, payload, timeoutMs);
            if (type == "GET_WAVE8_CELL_OPS_STATE" && resp.Type == "WAVE8_CELL_OPS_STATE")
            {
                var p = (JsonObject)resp.Payload.DeepClone();
                p["cia402_armed"] = Cia402Armed;
                p["cia402_operation_enabled"] = Cia402OperationEnabled;
                p["cia402_state"] = Cia402OperationEnabled ? "OPERATION_ENABLED" : (Cia402FaultLatched ? "FAULT" : "READY_TO_SWITCH_ON");
                p["cia402_fault_latched"] = Cia402FaultLatched;
                return new IpcEnvelopeDto(resp.SchemaVersion, resp.Type, resp.CorrelationId, resp.TsMs, p);
            }
            return resp;
        }
    }

    private sealed class PlainNonNegotiableTransport : IHmiIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => _inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var resp = _inner.SendRequest(type, correlationId, payload, timeoutMs);
            if (type == "GET_WAVE8_CELL_OPS_STATE" && resp.Type == "WAVE8_CELL_OPS_STATE")
            {
                var p = (JsonObject)resp.Payload.DeepClone();
                p["cia402_armed"] = true;
                return new IpcEnvelopeDto(resp.SchemaVersion, resp.Type, resp.CorrelationId, resp.TsMs, p);
            }
            return resp;
        }
    }

    private sealed class LegacySchemaStubTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private readonly string _schemaVersion;
        private readonly bool _cia402ArmedInWave8;
        public LegacySchemaStubTransport(string schemaVersion, bool cia402ArmedInWave8)
        {
            _schemaVersion = schemaVersion;
            _cia402ArmedInWave8 = cia402ArmedInWave8;
            SchemaVersion = schemaVersion;
        }

        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get; set; }
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => _inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "HELLO")
                return new IpcEnvelopeDto(_schemaVersion, "HELLO_ACK", correlationId, Environment.TickCount64, new JsonObject
                {
                    ["ok"] = true,
                    ["negotiated_version"] = _schemaVersion,
                    ["server_max_version"] = _schemaVersion,
                    ["client_version"] = SchemaVersion,
                    ["supported_schemas"] = _schemaVersion == IpcCodec.SchemaV11
                        ? new JsonArray(IpcCodec.SchemaV10, IpcCodec.SchemaV11)
                        : new JsonArray(IpcCodec.SchemaV10)
                });
            var resp = _inner.SendRequest(type, correlationId, payload, timeoutMs);
            var p = (JsonObject)resp.Payload.DeepClone();
            if (type == "GET_STATUS" && resp.Type == "STATUS")
            {
                p.Remove("backend_kind"); p.Remove("driver_family"); p.Remove("execution_model"); p.Remove("hardware_validated");
            }
            else if (type == "GET_WAVE8_CELL_OPS_STATE" && resp.Type == "WAVE8_CELL_OPS_STATE")
            {
                p["cia402_armed"] = _cia402ArmedInWave8;
                p["cia402_operation_enabled"] = _cia402ArmedInWave8;
            }
            return new IpcEnvelopeDto(_schemaVersion, resp.Type, resp.CorrelationId, resp.TsMs, p);
        }
    }

    private sealed class CustomCapabilitiesIpc12Transport(bool arcWelding, bool stagedWeldJob, bool boundedAutonomy) : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => _inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);

        public ControllerCapabilitiesDto BuildCapabilities(bool arcWelding, bool stagedWeldJob, bool boundedAutonomy) => new(
            new ControllerMorphologyCapabilitiesDto(true, "default_6dof", "Mock 6R", "LEGACY_6R_DH", 6, 6, 0, 0u, false, false),
            new ControllerProcessCapabilitiesDto(arcWelding, false, false, false, stagedWeldJob, true, boundedAutonomy),
            new ControllerBackendCapabilitiesDto("SIMULATED", "SIMULATED_DRIVE", "CYCLIC_SETPOINT", true, false, true),
            new ControllerAuthorityCapabilitiesDto("DAEMON_GLOBAL_ROLE", HmiUserRoleWire.Operator, false, false, true, CellOperatingMode.ManualT1));

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var resp = _inner.SendRequest(type, correlationId, payload, timeoutMs);
            if ((type == "HELLO" && resp.Type == "HELLO_ACK") ||
                (type == "GET_CONTROLLER_CAPABILITIES" && resp.Type == "CONTROLLER_CAPABILITIES"))
            {
                var p = (JsonObject)resp.Payload.DeepClone();
                if (p["capabilities"] is JsonObject caps && caps["process"] is JsonObject proc)
                {
                    proc["arc_welding"] = arcWelding;
                    proc["staged_weld_job"] = stagedWeldJob;
                    proc["bounded_autonomy"] = boundedAutonomy;
                }
                return new IpcEnvelopeDto(resp.SchemaVersion, resp.Type, resp.CorrelationId, resp.TsMs, p);
            }
            return resp;
        }
    }

    private sealed class CollidingRoutePack(string routeId) : ITechPack
    {
        public TechPackDescriptor Descriptor { get; } = new("test.colliding", "Colliding", "0.1.0", [], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor(routeId, "Dup", "Test", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct) => ValueTask.CompletedTask;
    }

    private sealed class YieldingModeChangePack(TaskCompletionSource entered, TaskCompletionSource gate) : ITechPack
    {
        public TechPackDescriptor Descriptor { get; } = new("test.yielding", "Yielding", "0.1.0", [], HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) { }
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public async ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct)
        {
            if (newMode == CellOperatingMode.Auto) { entered.TrySetResult(); await gate.Task; }
        }
    }
}
