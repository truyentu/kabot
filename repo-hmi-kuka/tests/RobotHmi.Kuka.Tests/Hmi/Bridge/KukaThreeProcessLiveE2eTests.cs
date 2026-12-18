using System.Diagnostics;
using System.IO;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows.Threading;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

/// <summary>
/// Full end-to-end integration tests for repo-hmi-kuka:
/// 1) Real TCP ZMTP 3.0 loopback E2E against RobotHmi.MockServer (runs everywhere including Gate 1 isolated %TEMP%).
/// 2) Real 3-process E2E against robotperception_daemon.exe + robotcontroller_daemon.exe + RobotHmi.Kuka.exe --sta-smoke
///    when ROBOTHMI_E2E_REQUIRE_LIVE=1 is set (otherwise runs deterministic TCP multi-DOF + F058 sudden-disconnect E2E).
/// </summary>
[Collection("Live3ProcessE2E")]
public sealed class KukaThreeProcessLiveE2eTests
{
    private static Task RunStaAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var thread = new Thread(() =>
        {
            var disp = Dispatcher.CurrentDispatcher;
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
            var frame = new DispatcherFrame();
            _ = RunBodyAsync();
            if (frame.Continue) Dispatcher.PushFrame(frame);
            disp.InvokeShutdown();
            async Task RunBodyAsync()
            {
                try { await action(); tcs.SetResult(); }
                catch (Exception ex) { tcs.SetException(ex); }
                finally { frame.Continue = false; }
            }
        });
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        return tcs.Task;
    }

    [Fact]
    public async Task MockServer_RealTcpZmtpV11_EndToEnd_SmartHmiAnd3DAndTechPacks()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        string ws = Path.Combine(Path.GetTempPath(), $"kuka_mock_e2e_{Guid.NewGuid():N}");
        Directory.CreateDirectory(ws);
        var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, mock.RepEndpoint, mock.PubEndpoint);
        using var session = new HmiSessionContext(adapter, opts, a => a());

        await session.ConnectAsync();
        Assert.True(session.State.IsConnected);
        Assert.Equal("[SIM]", session.BackendDisplayBadge);
        Assert.Equal(IpcCodec.SchemaV12, adapter.Client.NegotiatedSchemaVersion);
        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh, $"Runtime sync not fresh: {session.Runtime.LastError}");

        // Mode transitions T1 -> T2 -> AUT -> AUT_EXT -> T1 through HmiSimRuntimeClient
        foreach (var mode in new[] { "T2", "AUT", "AUT_EXT", "T1" })
        {
            var r = await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = mode });
            Assert.True(r.GetProperty("success").GetBoolean());
            Assert.True(session.Runtime.Fresh);
            Assert.Equal(mode, session.Runtime.Facts!.Value.GetProperty("sim_mode").GetString());
        }

        // KRL program create -> compile -> BCO -> run -> pause -> #BSTEP
        Assert.True((await session.Runtime.SendAsync("PROG_CREATE", new() { ["program_id"] = "kuka_e2e_1", ["name"] = "KukaE2e" })).GetProperty("success").GetBoolean());
        Assert.True((await session.Runtime.SendAsync("SELECT_BCO", new() { ["program_id"] = "kuka_e2e_1", ["bco_confirmed"] = true })).GetProperty("bco_complete").GetBoolean());
        Assert.True((await session.Runtime.SendAsync("WELD_SET_DRY_RUN", new() { ["dry_run"] = true })).GetProperty("dry_run").GetBoolean());
        Assert.True((await session.Runtime.SendAsync("RUN", new())).GetProperty("success").GetBoolean());
        Assert.True((await session.Runtime.SendAsync("PAUSE", new())).GetProperty("success").GetBoolean());
        Assert.True((await session.Runtime.SendAsync("BACKWARD_WARNING_ACK", new() { ["operator_confirmed"] = true })).GetProperty("success").GetBoolean());
        Assert.True((await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = true })).GetProperty("success").GetBoolean());
        var bstep = await session.Runtime.SendAsync("BWD_STEP", new() { ["lease_ms"] = 200UL, ["speed_mm_s"] = 50.0 });
        Assert.Equal("ACTIVE_RETRACING", bstep.GetProperty("bstep_arrow_state").GetString());
        Assert.True((await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = false })).GetProperty("success").GetBoolean());
        Assert.True((await session.Runtime.SendAsync("JOG_STOP", new())).GetProperty("success").GetBoolean());

        // Sync snapshot into KukaShellHost + HelixScene3DViewportAdapter on STA
        var snap = adapter.LastSnapshot;
        await RunStaAsync(async () =>
        {
            var vp = new HelixScene3DViewportAdapter();
            var host = new KukaShellHost(viewportAdapter: vp);
            var v6d = new Vision6DTechPack();
            var cad = new CadMultiSeamTechPack();
            var bqa = new BeadQaTechPack();
            host.RegisterTechPack(v6d, KukaShellHost.DefaultIpcV11Capabilities);
            host.RegisterTechPack(cad, KukaShellHost.DefaultIpcV11Capabilities);
            host.RegisterTechPack(bqa, KukaShellHost.DefaultIpcV11Capabilities);
            cad.SetExtractedSeams([new WeldSeamTrail3D("seam_e2e", "base", [new Vec3d(300, 0, 200), new Vec3d(420, 0, 200)], false, snap.BurstStatus?.ActiveSpan.NodeId)]);
            var graph = await host.ProcessTelemetryTickAsync(snap);
            Assert.Single(graph.WeldSeamTrails);
            Assert.Equal(1, vp.SyncedSeamCount);
        });

        // F058 sudden TCP disconnect <= 250 ms (refresh live snapshot after STA cold-JIT before arming jog)
        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh, $"Post-STA sync not fresh: {session.Runtime.LastError}");
        var enMock = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true });
        Assert.True(enMock!.Payload.GetProperty("success").GetBoolean(), $"Mock ENABLE failed: {enMock.Payload}");
        var jogMock = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 });
        Assert.True(jogMock!.Payload.GetProperty("success").GetBoolean(), $"Mock JOG_BEGIN failed: {jogMock.Payload}");
        var sw = Stopwatch.StartNew();
        mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        var afterKill = await adapter.GetStatusAsync();
        sw.Stop();
        Assert.Null(afterKill);
        Assert.False(adapter.IsConnected);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
        Assert.True(adapter.LastSafetyBanner.MotionLocked);
        Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"TCP F058 disconnect took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_ControllerAndPerceptionDaemons_AndKukaWpfStaSmoke()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(pkgDir), $"ROBOTHMI_PACKAGES_DIR not found: {pkgDir}");

        string kukaAppExe = FindBuiltKukaAppExe();
        string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_b24_3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins"), hmiWs = Path.Combine(runRoot, "hmi_ws");
        string percDir = Path.Combine(dataRoot, "sessions", "sess_b24_perc");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, pinDir, hmiWs, percDir }) Directory.CreateDirectory(d);
        foreach (var yf in Directory.GetFiles(pkgDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));

        Process? percProc = null, daemonProc = null;
        int percPid = -1, daemonPid = -1;
        try
        {
            // 1) Launch real robotperception_daemon.exe
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" })
                percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to launch perception daemon.");
            percPid = percProc.Id;
            var percErrTask = percProc.StandardError.ReadToEndAsync();
            string percEp = WaitReadyJsonField(percReady, percProc, percErrTask, "rep_endpoint", 8000);

            // 2) Launch real robotcontroller_daemon.exe
            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "robot_package_e2_valid", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", "sess_b24_kuka", "--operator-id", "op_kuka", "--ready-file", readyFile,
                "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500",
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to launch controller daemon.");
            daemonPid = daemonProc.Id;
            var daemonErrTask = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, daemonErrTask, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, daemonErrTask, "pub_endpoint", 8000);

            // 3) Launch real RobotHmi.Kuka.exe --sta-smoke
            var appPsi = new ProcessStartInfo(kukaAppExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (var a in new[] { "--sta-smoke", "--hmi=approved", "--hmi-backend=core-sim", $"--hmi-request={repEp}", $"--hmi-subscribe={pubEp}", $"--hmi-workspace={hmiWs}" })
                appPsi.ArgumentList.Add(a);
            using (var appProc = Process.Start(appPsi) ?? throw new InvalidOperationException("Failed to launch RobotHmi.Kuka.exe."))
            {
                Assert.True(appProc.WaitForExit(15000), "RobotHmi.Kuka.exe --sta-smoke timed out.");
                string appOut = await appProc.StandardOutput.ReadToEndAsync();
                string appErr = await appProc.StandardError.ReadToEndAsync();
                Assert.True(appProc.ExitCode == 0, $"RobotHmi.Kuka.exe exit={appProc.ExitCode} out={appOut} err={appErr}");
            }

            // 4) Full live SmartHMI + 3D + N-DOF + KRL #BSTEP + TechPacks session over real ipc/1.1 TCP sockets
            using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 2500);
            var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, hmiWs, repEp, pubEp);
            using var session = new HmiSessionContext(adapter, opts, a => a());

            await session.ConnectAsync();
            Assert.True(session.State.IsConnected);
            Assert.Equal(IpcCodec.SchemaV12, adapter.Client.NegotiatedSchemaVersion);
            Assert.Equal("[SIM]", session.BackendDisplayBadge);
            await session.Runtime.SyncAsync();
            Assert.True(session.Runtime.Fresh, $"Live runtime sync not fresh: {session.Runtime.LastError}");

            // Mode transitions on real robotcontroller_daemon.exe (B24-DEBT-01 closed): T1 -> T2 -> AUT -> AUT_EXT -> T1
            // with 1A (T2 forbids jog & DO writes) and 2A (AUT_EXT fail-closed before PLC handshake)
            var rT2 = await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = "T2" });
            Assert.True(rT2.GetProperty("success").GetBoolean(), $"SET_MODE T2 failed: {rT2}");
            Assert.Equal("T2", session.Runtime.Facts!.Value.GetProperty("sim_mode").GetString());

            var ioT2 = await adapter.GetIoStateAsync();
            Assert.NotNull(ioT2);
            Assert.False(ioT2!.WritePermitted);
            var wrT2 = await adapter.SetIoOutputAsync(new RobotController.Common.Messages.HmiIoWriteRequest("DO", 3, true, "u2b-live", 1, "SIM-map-r1", 1));
            Assert.NotNull(wrT2);
            Assert.False(wrT2!.Success == true);
            Assert.Equal("MODE_FORBIDDEN_REQUIRES_T1", wrT2.Error);
            var simIoT2 = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "IO_WRITE", pin = 4, value = true });
            Assert.NotNull(simIoT2);
            Assert.False(simIoT2!.Payload.GetProperty("success").GetBoolean());
            Assert.Equal("MODE_FORBIDDEN_REQUIRES_T1", simIoT2.Payload.GetProperty("error").GetString());
            var rawDoT2 = adapter.Client.SendRaw("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = 4, ["value"] = true });
            Assert.False(rawDoT2.IsOk);
            Assert.Equal("MODE_FORBIDDEN", rawDoT2.ErrorCode);
            var rawJogT2 = adapter.Client.SendRaw("JOG_JOINT", new JsonObject { ["joint_idx"] = 0, ["delta_rad"] = 0.05, ["speed_scale"] = 0.2 });
            Assert.False(rawJogT2.IsOk);
            Assert.Equal("MODE_FORBIDDEN", rawJogT2.ErrorCode);

            foreach (var mode in new[] { "AUT", "AUT_EXT" })
            {
                var r = await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = mode });
                Assert.True(r.GetProperty("success").GetBoolean(), $"SET_MODE {mode} failed: {r}");
                Assert.Equal(mode, session.Runtime.Facts!.Value.GetProperty("sim_mode").GetString());
                var ioMode = await adapter.GetIoStateAsync();
                Assert.NotNull(ioMode);
                Assert.False(ioMode!.WritePermitted);
                var wrMode = await adapter.SetIoOutputAsync(new RobotController.Common.Messages.HmiIoWriteRequest("DO", 3, true, $"u2b-{mode}", 2, "SIM-map-r1", 2));
                Assert.NotNull(wrMode);
                Assert.False(wrMode!.Success == true);
                Assert.Equal("MODE_FORBIDDEN_REQUIRES_T1", wrMode.Error);
            }
            var extPreStart = adapter.Client.SendRaw("START_JOB", new JsonObject { ["allow_t1_dry_run"] = false });
            Assert.False(extPreStart.IsOk);
            Assert.Equal("PREFLIGHT_FAILED", extPreStart.ErrorCode);
            Assert.StartsWith("aut_ext_gate:", extPreStart.ErrorDetail ?? string.Empty, StringComparison.Ordinal);

            var rBackT1 = await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = "T1" });
            Assert.True(rBackT1.GetProperty("success").GetBoolean(), $"SET_MODE T1 failed: {rBackT1}");
            await session.Runtime.SyncAsync();
            Assert.True(session.Runtime.Fresh);
            Assert.Equal("T1", session.Runtime.Facts!.Value.GetProperty("sim_mode").GetString());

            // Multi-DOF real YAML switch: 4-DOF SCARA, 5-DOF Gantry (mm), 7R Cobot, 9-DOF Workcell (6R + Track + 2R Pos)
            var ndofFixtures = new (string ModelId, int ExpectedDof, int ExpectedPrismaticCount)[]
            {
                ("ndof_scara_4dof", 4, 1),
                ("ndof_gantry_ppprr_5dof", 5, 3),
                ("ndof_cobot_7r", 7, 0),
                ("ndof_workcell_6r_track_pos_9dof", 9, 1)
            };
            foreach (var (mid, expDof, expPrism) in ndofFixtures)
            {
                var mRes = await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = mid });
                Assert.True(mRes.GetProperty("success").GetBoolean(), $"MODEL {mid} failed: {mRes}");
                var facts = session.Runtime.Facts!.Value;
                var jointsEl = facts.GetProperty("joints");
                Assert.Equal(expDof, jointsEl.GetArrayLength());
                ushort mask11 = (ushort)facts.GetProperty("joint_kind_mask11").GetInt32();
                int prismBits = Enumerable.Range(0, expDof).Count(i => ((mask11 >> i) & 1) != 0);
                Assert.Equal(expPrism, prismBits);
                double[] disp = [.. jointsEl.EnumerateArray().Select(x => x.GetDouble())];
                var view8 = KukaBackendAndAxisProjection.ProjectKuka8DisplayView(disp, mask11);
                for (int s = expDof; s < 8; s++) Assert.Equal("—", view8[s].DisplayText);

                // Render live FK in HelixScene3DViewportAdapter from RobotPackageAndMeshLoader
                var kinModel = RobotPackageAndMeshLoader.LoadRobotYaml(localPkg, mid + ".yaml");
                var liveSnap = adapter.LastSnapshot;
                await RunStaAsync(async () =>
                {
                    var vp = new HelixScene3DViewportAdapter();
                    var host = new KukaShellHost(viewportAdapter: vp);
                    var g = await host.ProcessTelemetryTickAsync(liveSnap, kinModel);
                    Assert.True(vp.RenderedNodeCount >= expDof + 2, $"Expected >= {expDof + 2} 3D nodes for {mid}, got {vp.RenderedNodeCount}");
                    Assert.Equal(g.Nodes.Count, vp.RenderedNodeCount);
                });
                await session.Runtime.SyncAsync();
            }

            // Switch back to 6-DOF robot, home it, compile + run KRL program, and test #BSTEP + TechPacks
            var mBack = await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "robot_package_e2_valid" });
            Assert.True(mBack.GetProperty("success").GetBoolean(), $"MODEL robot_package_e2_valid failed: {mBack}");
            var startHome = adapter.Client.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.2 });
            Assert.True(startHome.IsOk, $"START_HOMING failed: {startHome.ErrorCode} {startHome.ErrorDetail}");
            var homeSw = Stopwatch.StartNew();
            while (homeSw.ElapsedMilliseconds < 12000)
            {
                await session.Runtime.SyncAsync();
                if (adapter.LastSnapshot.Status is { IsHomed: true, RunnerState: "IDLE" }) break;
                await Task.Delay(30);
            }
            Assert.True(adapter.LastSnapshot.Status?.IsHomed == true, "Daemon homing did not finish in 12s.");

            // AUT_EXT real cell configuration (post-homing) + AUT_EXT_SYNC + UI-only CONFIG_SIM handshake (motion_dispatched=false)
            var autExtCfg = adapter.Client.SendRaw("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["user_saf_closed"] = true, ["aut_ext_enabled"] = true });
            Assert.True(autExtCfg.IsOk, $"CONFIGURE_AUT_EXT_CELL failed: {autExtCfg.ErrorCode} {autExtCfg.ErrorDetail}");
            var autExtSync = await session.Runtime.SendAsync("AUT_EXT_SYNC", new(), syncAfter: false);
            Assert.True(autExtSync.GetProperty("success").GetBoolean(), $"AUT_EXT_SYNC failed: {autExtSync}");
            var autExtSim = await session.Runtime.SendAsync("AUT_EXT_HANDSHAKE_SIM", new() { ["pgno"] = 3 }, syncAfter: false);
            Assert.True(autExtSim.GetProperty("success").GetBoolean(), $"AUT_EXT_HANDSHAKE_SIM failed: {autExtSim}");
            Assert.False(autExtSim.GetProperty("motion_dispatched").GetBoolean());
            // Post-homing + post-CONFIGURE_AUT_EXT_CELL: switching to AUT_EXT without PLC handshake MUST still fail-closed with aut_ext_gate
            var rExtPost = await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = "AUT_EXT" });
            Assert.True(rExtPost.GetProperty("success").GetBoolean(), $"SET_MODE AUT_EXT post-home failed: {rExtPost}");
            var extPostStart = adapter.Client.SendRaw("START_JOB", new JsonObject { ["allow_t1_dry_run"] = false });
            Assert.False(extPostStart.IsOk);
            Assert.Equal("PREFLIGHT_FAILED", extPostStart.ErrorCode);
            Assert.StartsWith("aut_ext_gate:", extPostStart.ErrorDetail ?? string.Empty, StringComparison.Ordinal);
            var rExtBackT1 = await session.Runtime.SendAsync("SET_MODE", new() { ["sim_mode"] = "T1" });
            Assert.True(rExtBackT1.GetProperty("success").GetBoolean(), $"SET_MODE T1 post-AUT_EXT failed: {rExtBackT1}");

            // KRL Burst compile + BCO + live RUN -> PAUSE -> BACKWARD_WARNING_ACK -> BWD_STEP red-arrow check
            // Use 5-segment path at 25% speed override so program is deterministically RUNNING_BURST when PAUSE is issued.
            var ovSlow = await session.Runtime.SendAsync("OVERRIDE", new() { ["override_pct"] = 25.0 });
            Assert.True(ovSlow.GetProperty("success").GetBoolean(), $"OVERRIDE 25% failed: {ovSlow}");
            const string krl = "DEF B24_E2E()\n  PTP {A1 0, A2 23, A3 6, A4 0, A5 29, A6 0}\n  PTP {A1 12, A2 23, A3 6, A4 0, A5 29, A6 0}\n  PTP {A1 24, A2 23, A3 6, A4 0, A5 29, A6 0}\n  PTP {A1 36, A2 23, A3 6, A4 0, A5 29, A6 0}\n  PTP {A1 48, A2 23, A3 6, A4 0, A5 29, A6 0}\nEND\n";
            var progCreate = await session.Runtime.SendAsync("PROG_CREATE", new() { ["program_id"] = "b24_krl", ["name"] = "B24Krl", ["src_source"] = krl });
            Assert.True(progCreate.GetProperty("success").GetBoolean(), $"PROG_CREATE failed: {progCreate}");
            var progCompile = await session.Runtime.SendAsync("PROG_COMPILE", new() { ["program_id"] = "b24_krl", ["src_source"] = krl });
            Assert.True(progCompile.GetProperty("success").GetBoolean(), $"PROG_COMPILE failed: {progCompile}");
            var selBco = await session.Runtime.SendAsync("SELECT_BCO", new() { ["program_id"] = "b24_krl", ["bco_confirmed"] = true });
            Assert.True(selBco.GetProperty("bco_complete").GetBoolean(), $"SELECT_BCO failed: {selBco}");
            var stepMode = await session.Runtime.SendAsync("STEP_MODE_SET", new() { ["step_mode"] = "GO" });
            Assert.True(stepMode.GetProperty("success").GetBoolean(), $"STEP_MODE_SET failed: {stepMode}");
            var runLive = await session.Runtime.SendAsync("RUN", new());
            Assert.True(runLive.GetProperty("success").GetBoolean(), $"RUN failed: {runLive}");
            Assert.False(string.IsNullOrEmpty(runLive.GetProperty("start_hold_token").GetString()));
            await Task.Delay(80);
            await session.Runtime.SyncAsync();
            var pauseRes = await session.Runtime.SendAsync("PAUSE", new());
            Assert.True(pauseRes.GetProperty("success").GetBoolean(), $"PAUSE failed: {pauseRes}");
            var ovRest = await session.Runtime.SendAsync("OVERRIDE", new() { ["override_pct"] = 100.0 });
            Assert.True(ovRest.GetProperty("success").GetBoolean(), $"OVERRIDE 100% failed: {ovRest}");
            var traceState = await session.Runtime.SendAsync("BWD_STATE", new());
            Assert.True(traceState.GetProperty("success").GetBoolean(), $"BWD_STATE failed: {traceState}");
            Assert.True(traceState.GetProperty("milestone_count").GetUInt64() > 0, "Expected live KRL execution to record #BSTEP milestones");
            var bwdAck = await session.Runtime.SendAsync("BACKWARD_WARNING_ACK", new() { ["operator_confirmed"] = true });
            Assert.True(bwdAck.GetProperty("success").GetBoolean(), $"BACKWARD_WARNING_ACK failed: {bwdAck}");
            var enTrue1 = await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = true });
            Assert.True(enTrue1.GetProperty("success").GetBoolean(), $"ENABLE true (pre-BWD) failed: {enTrue1}");
            var bwdStep = await session.Runtime.SendAsync("BWD_STEP", new() { ["lease_ms"] = 200UL, ["speed_mm_s"] = 50.0 });
            Assert.True(bwdStep.GetProperty("success").GetBoolean(), $"BWD_STEP failed: {bwdStep}");
            Assert.Contains(bwdStep.GetProperty("bstep_arrow_state").GetString(), new[] { "ACTIVE_RETRACING", "READY_AT_LINE", "AUX_APPROACHING", "AUX_REACHED" });
            var enFalse1 = await session.Runtime.SendAsync("ENABLE", new() { ["enabled"] = false });
            Assert.True(enFalse1.GetProperty("success").GetBoolean(), $"ENABLE false failed: {enFalse1}");
            var stopRes = await session.Runtime.SendAsync("STOP", new());
            Assert.True(stopRes.GetProperty("success").GetBoolean(), $"STOP failed: {stopRes}");
            var settleSw = Stopwatch.StartNew();
            while (settleSw.ElapsedMilliseconds < 3000)
            {
                await session.Runtime.SyncAsync();
                if (adapter.LastSnapshot.Status?.RunnerState == "IDLE") break;
                await Task.Delay(30);
            }
            if (adapter.LastSnapshot.Status?.RunnerState == "FAULT_LATCHED")
            {
                var ackFault = adapter.Client.SendRaw("ACKNOWLEDGE_SAFETY_FAULT", new JsonObject { ["operator_confirmed"] = true });
                Assert.True(ackFault.IsOk, $"ACKNOWLEDGE_SAFETY_FAULT failed: {ackFault.ErrorCode} {ackFault.ErrorDetail}");
                await session.Runtime.SyncAsync();
            }
            if (adapter.LastSnapshot.Status?.IsHomed != true)
            {
                var reHome = adapter.Client.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.2 });
                Assert.True(reHome.IsOk, $"Post-fault re-homing START_HOMING failed: {reHome.ErrorCode} {reHome.ErrorDetail}");
                var rhSw = Stopwatch.StartNew();
                while (rhSw.ElapsedMilliseconds < 12000)
                {
                    await session.Runtime.SyncAsync();
                    if (adapter.LastSnapshot.Status is { IsHomed: true, RunnerState: "IDLE" }) break;
                    await Task.Delay(30);
                }
                Assert.True(adapter.LastSnapshot.Status?.IsHomed == true, "Post-fault re-homing did not finish in 12s.");
            }

            // Real live Perception Daemon RPCs via robotcontroller_daemon.exe -> robotperception_daemon.exe (Vision 6D, CAD Multi-Seam, Bead QA)
            var hp = adapter.LastSnapshot.JointPositions!.TcpXyzMm;
            var cad4 = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(60.0, 0.0, 0.0), new JsonArray(0.0, 60.0, 0.0), new JsonArray(20.0, 20.0, 25.0));
            var tcp4 = new JsonArray(new JsonArray(hp[0] - 20.0, hp[1], hp[2] - 35.0), new JsonArray(hp[0] + 40.0, hp[1], hp[2] - 35.0), new JsonArray(hp[0] - 20.0, hp[1] + 60.0, hp[2] - 35.0), new JsonArray(hp[0], hp[1] + 20.0, hp[2] - 10.0));
            var baseCal = adapter.Client.SendRaw("CALIBRATE_BASE_INDIRECT_4PT", new JsonObject { ["frame_id"] = "wp_b24_live", ["cad_points_wp_mm"] = cad4, ["tcp_points_base_mm"] = tcp4, ["max_error_mm"] = 1.5 });
            Assert.True(baseCal.IsOk, $"CALIBRATE_BASE_INDIRECT_4PT failed: {baseCal.ErrorCode} {baseCal.ErrorDetail}");

            var loc6d = adapter.Client.SendRaw("LOCATE_WORKPIECE_6D", new JsonObject { ["workpiece_frame_id"] = "wp_b24_live", ["cad_length_mm"] = 120.0, ["cad_width_mm"] = 80.0, ["cad_height_mm"] = 60.0, ["specular_outlier_ratio"] = 0.12 });
            Assert.True(loc6d.IsOk, $"Live LOCATE_WORKPIECE_6D -> robotperception_daemon failed: {loc6d.ErrorCode} {loc6d.ErrorDetail}");
            var cadSeams = adapter.Client.SendRaw("EXTRACT_CAD_WELD_SEAMS", new JsonObject { ["workpiece_frame_id"] = "wp_b24_live", ["cad_preset"] = "gusset_box", ["cad_scale"] = 0.30, ["min_seam_length_mm"] = 8.0, ["min_openness_deg"] = 35.0, ["only_accessible"] = false });
            Assert.True(cadSeams.IsOk, $"Live EXTRACT_CAD_WELD_SEAMS -> robotperception_daemon failed: {cadSeams.ErrorCode} {cadSeams.ErrorDetail}");
            var beadInsp = adapter.Client.SendRaw("INSPECT_POSTWELD_BEAD", new JsonObject { ["workpiece_frame_id"] = "wp_b24_live", ["seam_id"] = "seam_b24", ["bead_preset"] = "undercut_reject", ["station_count"] = 5, ["seam_length_mm"] = 32.0, ["spatter_outlier_ratio"] = 0.20, ["noise_sigma_mm"] = 0.03, ["use_canary"] = false });
            Assert.True(beadInsp.IsOk, $"Live INSPECT_POSTWELD_BEAD -> robotperception_daemon failed: {beadInsp.ErrorCode} {beadInsp.ErrorDetail}");
            await session.Runtime.SyncAsync();
            Assert.True(adapter.LastSnapshot.Wave8?.BeadRejectLatched == true, "Live undercut_reject must latch BeadRejectLatched");
            // Clear real bead reject latch in T1 via daemon
            var ackBead = adapter.Client.SendRaw("REVIEW_BEAD_INSPECTION", new JsonObject { ["proposal_id"] = adapter.LastSnapshot.Wave8!.BeadProposalId, ["decision"] = "ack_defect", ["operator_confirmed"] = true });
            Assert.True(ackBead.IsOk, $"REVIEW_BEAD_INSPECTION ack_defect failed: {ackBead.ErrorCode}");
            await session.Runtime.SyncAsync();

            // Verify 3 TechPacks live on host with T1 2-step prompt & single-shot rework <= 1
            var prompt = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
            var tpHost = new KukaShellHost(safetyPrompt: prompt);
            var v6d = new Vision6DTechPack();
            var cad = new CadMultiSeamTechPack();
            var bqa = new BeadQaTechPack();
            tpHost.RegisterTechPack(v6d, KukaShellHost.DefaultIpcV11Capabilities);
            tpHost.RegisterTechPack(cad, KukaShellHost.DefaultIpcV11Capabilities);
            tpHost.RegisterTechPack(bqa, KukaShellHost.DefaultIpcV11Capabilities);
            v6d.UpdateLocatedPose(new AllowedPoseEnvelopeDto("live_env", "wp_b24_live", new Vec3d(400, 0, 300), new Vec3d(20, 20, 10), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));
            cad.SetExtractedSeams([new WeldSeamTrail3D("live_seam", "wp_b24_live", [new Vec3d(300, 0, 200), new Vec3d(400, 0, 200)], false, "live_node")]);
            var liveGraph = await tpHost.ProcessTelemetryTickAsync(adapter.LastSnapshot);
            Assert.Equal(SafetyBannerState.SafeReady, tpHost.LastSafetyBanner.State);
            Assert.Single(liveGraph.PoseEnvelopes);
            Assert.Single(liveGraph.WeldSeamTrails);
            Assert.True(bqa.TryConsumeSingleShotRework(), $"bqa.TryConsumeSingleShotRework failed: fresh={adapter.LastSnapshot.Freshness}, mode={adapter.LastSnapshot.OperatingMode}, ioCfg={adapter.LastSnapshot.IoState?.Configured}, verdict={adapter.LastSnapshot.IoState?.SafetyVerdict}, runner={adapter.LastSnapshot.Status?.RunnerState}, beadLatched={bqa.BeadRejectLatched}");
            Assert.False(bqa.TryConsumeSingleShotRework());

            // Live ipc/1.2 decoupled backend identity (KABOT-IPC-CAPS-U4A):
            // STEP_CIA402_DRIVE_STATE on SimulatedFeedbackPort arms Wave8 supervision,
            // yet STATUS backend_kind="SIMULATED" & hardware_validated=false MUST keep honest [SIM] badge (NEVER fake [HW — CiA-402]!).
            Assert.Equal(IpcCodec.SchemaV12, adapter.NegotiatedSchemaVersion);
            Assert.NotNull(adapter.LastCapabilities);
            var ciaArm = adapter.Client.SendRaw("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x0006, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false });
            Assert.True(ciaArm.IsOk, $"STEP_CIA402_DRIVE_STATE 0x0006 failed: {ciaArm.ErrorCode} {ciaArm.ErrorDetail}");
            await session.Runtime.SyncAsync();
            Assert.True(adapter.LastSnapshot.Wave8?.Cia402Armed == true);
            Assert.Equal(ControllerCapabilityConstants.BackendSimulated, adapter.ActiveBackendIdentity?.BackendKind);
            Assert.False(session.HardwareValidated);
            Assert.Equal("[SIM]", session.BackendDisplayBadge);
            // Complete CiA-402 transition to OPERATION_ENABLED so jog can arm before sudden kill
            var ciaSwOn = adapter.Client.SendRaw("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x0007, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false });
            Assert.True(ciaSwOn.IsOk, $"STEP_CIA402_DRIVE_STATE 0x0007 failed: {ciaSwOn.ErrorCode} {ciaSwOn.ErrorDetail}");
            var ciaOpEn = adapter.Client.SendRaw("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x000F, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false });
            Assert.True(ciaOpEn.IsOk, $"STEP_CIA402_DRIVE_STATE 0x000F failed: {ciaOpEn.ErrorCode} {ciaOpEn.ErrorDetail}");
            await session.Runtime.SyncAsync();

            // 5) Real sudden kill of robotcontroller_daemon.exe -> F058 reaction <= 250 ms
            var enPreKill = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true });
            Assert.True(enPreKill!.Payload.GetProperty("success").GetBoolean(), $"Pre-kill ENABLE failed: {enPreKill.Payload} banner={adapter.LastSafetyBanner.State} locked={adapter.LastSafetyBanner.MotionLocked} reason={adapter.LastSafetyBanner.Reason}");
            var jogPreKill = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 1.0 });
            Assert.True(jogPreKill!.Payload.GetProperty("success").GetBoolean(), $"Pre-kill JOG_BEGIN failed: {jogPreKill.Payload}");
            var killSw = Stopwatch.StartNew();
            daemonProc.Kill(entireProcessTree: true);
            Assert.True(daemonProc.WaitForExit(2000));
            var postKill = await adapter.GetStatusAsync();
            killSw.Stop();

            Assert.Null(postKill);
            Assert.False(adapter.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
            Assert.True(adapter.LastSafetyBanner.MotionLocked);
            Assert.True(killSw.Elapsed.TotalMilliseconds <= 250.0, $"Live daemon kill F058 took {killSw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            Console.WriteLine($"[B24_3PROC_E2E_PASS] f058_kill_ms={killSw.Elapsed.TotalMilliseconds:F2}");
        }
        finally
        {
            StopProcessGracefully(daemonProc, stopFile);
            StopProcessGracefully(percProc, percStop);
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int leaked = IsPidAlive(daemonPid, Path.GetFileNameWithoutExtension(daemonExe)) +
                     IsPidAlive(percPid, Path.GetFileNameWithoutExtension(percExe));
        Console.WriteLine($"[B24_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
        Assert.Equal(0, leaked);
    }

    private static void StopProcessGracefully(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try
        {
            if (!proc.HasExited)
            {
                try { File.WriteAllText(stopFile, "stop", Encoding.ASCII); } catch { }
                if (!proc.WaitForExit(3000)) { try { proc.Kill(true); } catch { } proc.WaitForExit(3000); }
            }
        }
        catch { try { if (!proc.HasExited) { proc.Kill(true); proc.WaitForExit(2000); } } catch { } }
        finally { proc.Dispose(); }
    }

    private static int IsPidAlive(int pid, string expectedName)
    {
        if (pid <= 0) return 0;
        try { using var p = Process.GetProcessById(pid); return !p.HasExited && string.Equals(p.ProcessName, expectedName, StringComparison.OrdinalIgnoreCase) ? 1 : 0; }
        catch { return 0; }
    }

    private static string FindBuiltKukaAppExe()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "RobotHmi.Kuka.sln"))) dir = dir.Parent;
        Assert.NotNull(dir);
        string exe = Path.Combine(dir!.FullName, "src", "RobotHmi.Kuka.App", "bin", "Release", "net8.0-windows", "RobotHmi.Kuka.exe");
        Assert.True(File.Exists(exe), $"Built RobotHmi.Kuka.exe not found at {exe}");
        return exe;
    }

    private static string WaitReadyJsonField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited)
                throw new InvalidOperationException($"Daemon exited prematurely with code {proc.ExitCode}: {(errTask.Wait(1000) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyFile, Encoding.UTF8));
                    if (doc.RootElement.TryGetProperty(field, out var prop) && prop.ValueKind == JsonValueKind.String && !string.IsNullOrWhiteSpace(prop.GetString()))
                        return prop.GetString()!;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for '{field}' in {readyFile}.");
    }
}
