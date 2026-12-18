using System.Buffers.Binary;
using System.Diagnostics;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows.Threading;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Bridge;

public sealed class KukaStudioJobUnifyTests
{
    private const string SampleStudioWeldJobJson = """
        {
          "schema_version": "weld-job/0.1",
          "job_id": "studio_kuka_job_01",
          "source_provenance": {
            "project_id": "proj_kuka_u3b", "scan_asset_id": "scan_kuka_u3b", "scan_revision": 3,
            "producer": "StudioOffline", "producer_version": "1.0.0",
            "content_hash": "sha256:bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"
          },
          "units": { "length": "mm", "angle": "rad", "feed": "mm_s" },
          "workpiece_frame": {
            "frame_id": "wp_kuka_01", "parent": "base",
            "transform_parent_to_frame": [0, -1, 0, 500, 1, 0, 0, 100, 0, 0, 1, 50, 0, 0, 0, 1]
          },
          "seams": [
            {
              "seam_id": "seam_fillet_kuka", "review_status": "accepted",
              "geometry": { "type": "polyline3d", "frame_id": "wp_kuka_01", "points": [[0, 0, 0], [30, -10, 5]] }
            }
          ],
          "torch_path": {
            "status": "validated", "frame_id": "wp_kuka_01",
            "samples": [
              { "position_mm": [0, 0, 10], "approach": true, "retract": false },
              { "position_mm": [0, 0, 0], "approach": false, "retract": false },
              { "position_mm": [30, -10, 5], "approach": false, "retract": false },
              { "position_mm": [30, -10, 15], "approach": false, "retract": true }
            ]
          },
          "robot_requirements": { "tcp_id": "welding_torch", "robot_package_id": "kuka_kr10r1420", "external_axes": [] },
          "validation": { "geometry_checked": true, "ik_checked": true, "collision_checked": true },
          "weave_ownership": "none",
          "trajectory_contains_weave": false
        }
        """;

    private static Task RunStaAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var thread = new Thread(() =>
        {
            var disp = Dispatcher.CurrentDispatcher;
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
            var frame = new DispatcherFrame();
            Exception? captured = null;
            _ = RunBodyAsync();
            if (frame.Continue) Dispatcher.PushFrame(frame);
            disp.InvokeShutdown();
            if (captured is not null) tcs.TrySetException(captured);
            else tcs.TrySetResult();

            async Task RunBodyAsync()
            {
                try { await action(); }
                catch (Exception ex) { captured = ex; }
                finally { frame.Continue = false; }
            }
        }) { IsBackground = true };
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        return tcs.Task;
    }

    private static byte[] BuildSingleTriangleBinaryStl(float v2x = 80f, float v3y = 60f, float v3z = 0f)
    {
        byte[] buf = new byte[84 + 50];
        Encoding.ASCII.GetBytes("KUKA_U3B_WP").CopyTo(buf, 0);
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), 1u);
        int o = 84;
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 8, 4), 1f);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 24, 4), v2x);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 40, 4), v3y);
        BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 44, 4), v3z);
        return buf;
    }

    private static string WriteDisplayMeshBundle(
        string dir, out string manifestName, string stlFileName = "workpiece.stl",
        string? stlRelativeUriOverride = null, string? shaOverride = null, bool hardwareValidated = false,
        byte[]? stlBytes = null)
    {
        manifestName = "display_mesh.json";
        byte[] stl = stlBytes ?? BuildSingleTriangleBinaryStl();
        File.WriteAllBytes(Path.Combine(dir, stlFileName), stl);
        string sha = shaOverride ?? Convert.ToHexString(SHA256.HashData(stl)).ToLowerInvariant();
        string rel = stlRelativeUriOverride ?? stlFileName;
        string json = $$"""
            {
              "schema_id": "weldstudio.cad_display_mesh/1", "units": "mm", "coordinate_handedness": "right_handed",
              "stl_format": "binary_little_endian", "cypweld_quaternion_convention": "xyzw", "controller_scene3d_quaternion_convention": "wxyz",
              "hmi_sil_compatible": true, "hardware_validated": {{(hardwareValidated ? "true" : "false")}}, "live_acquisition": false, "nominal_cad_not_as_built": true,
              "hmi_target_limits": { "max_triangles": 50000, "max_bytes": 5000000 },
              "workpiece_frame_id": "wp_kuka_01", "stl_relative_uri": "{{rel}}", "stl_sha256": "{{sha}}",
              "triangle_count": 1, "byte_length": {{stl.Length}},
              "hmi_target_scene_node_id": "cad:workpiece", "hmi_target_mesh_key": "cad_workpiece",
              "t_world_from_workpiece": {
                "translation_mm": [500.0, 100.0, 50.0],
                "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
                "rotation_wxyz_mirror": [1.0, 0.0, 0.0, 0.0],
                "matrix_4x4_row_major": [1,0,0,500, 0,1,0,100, 0,0,1,50, 0,0,0,1]
              }
            }
            """;
        string full = Path.Combine(dir, manifestName);
        File.WriteAllText(full, json, new UTF8Encoding(false));
        return full;
    }

    [Fact]
    public void BuildSeamTrails_TransformsWpToBaseOrFailsClosed_AndUsesStudioColonPrefix()
    {
        double[] rotZ90PlusOffset = [0, -1, 0, 500, 1, 0, 0, 100, 0, 0, 1, 50, 0, 0, 0, 1];
        var wpOnlySeam = new StagedWeldSeamDto("s1", "accepted", "wp_kuka_01", [[0, 0, 0], [30, -10, 5]], []);
        var dtoWithFrame = new StagedWeldJobDto(
            true, "WELD_JOB_V01", "job_wp", "sha256:aa", "p", "s", 1, "Studio", "1.0", "wp_kuka_01",
            "kuka_kr10", "torch", 2, 1, 1, 2, "none", false, new(true, true, true), true,
            "PREFLIGHT_OK", "IDLE", "IDLE", true, "r1",
            new StagedWeldFrameDto("wp_kuka_01", "base", rotZ90PlusOffset), [wpOnlySeam], false);

        var transformed = KukaStudioJobBridge.BuildSeamTrails(dtoWithFrame);
        Assert.Single(transformed);
        Assert.Equal("studio:s1", transformed[0].SeamId);
        Assert.Equal("base", transformed[0].FrameId);
        Assert.Equal(500.0, transformed[0].PointsBaseMm[0].X, 6);
        Assert.Equal(100.0, transformed[0].PointsBaseMm[0].Y, 6);
        Assert.Equal(50.0, transformed[0].PointsBaseMm[0].Z, 6);
        Assert.Equal(510.0, transformed[0].PointsBaseMm[1].X, 6);
        Assert.Equal(130.0, transformed[0].PointsBaseMm[1].Y, 6);
        Assert.Equal(55.0, transformed[0].PointsBaseMm[1].Z, 6);

        // Missing WorkpieceFrame or mismatched seam frame must fail-closed (never emit raw WP coords as base!)
        var dtoNoFrame = dtoWithFrame with { WorkpieceFrame = null };
        Assert.Empty(KukaStudioJobBridge.BuildSeamTrails(dtoNoFrame));

        var dtoMismatchedFrame = dtoWithFrame with { Seams = [wpOnlySeam with { FrameId = "other_wp" }] };
        Assert.Empty(KukaStudioJobBridge.BuildSeamTrails(dtoMismatchedFrame));
    }

    [Fact]
    public async Task StudioJobBridge_RefreshStartDisplayMeshIdempotencyReconnectAndSafetyGates_WorkEndToEnd()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using (var studioClient = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            studioClient.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
            var ack = studioClient.ImportStagedWeldJobJson(SampleStudioWeldJobJson);
            Assert.NotNull(ack);
            Assert.Equal("studio_kuka_job_01", ack!.JobId);
        }

        string tmpDir = Path.Combine(Path.GetTempPath(), $"kuka_u3b_mesh_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpDir);
        try
        {
            WriteDisplayMeshBundle(tmpDir, out string manifestName);

            using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            Assert.True(await adapter.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
            Assert.NotNull(await adapter.GetStatusAsync());

            var bridge = new KukaStudioJobBridge(adapter);
            var staged = bridge.RefreshStagedWeldJob();
            Assert.NotNull(staged);
            Assert.True(staged!.HasStagedJob);
            Assert.Equal("studio_kuka_job_01", staged.JobId);
            Assert.Single(staged.Seams);
            Assert.Single(bridge.ActiveSeamTrails);
            Assert.Equal("studio:seam_fillet_kuka", bridge.ActiveSeamTrails[0].SeamId);
            Assert.Equal(500.0, bridge.ActiveSeamTrails[0].PointsBaseMm[0].X, 6);
            Assert.Equal(510.0, bridge.ActiveSeamTrails[0].PointsBaseMm[1].X, 6);
            Assert.Equal(130.0, bridge.ActiveSeamTrails[0].PointsBaseMm[1].Y, 6);
            Assert.Equal(55.0, bridge.ActiveSeamTrails[0].PointsBaseMm[1].Z, 6);

            // E-stop active MUST block StartStagedWeldJob (SAFETY_LOCKED)
            mock.Faults.Inject(MockFaultScenario.EstopActive);
            Assert.NotNull(await adapter.GetStatusAsync());
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string estopErr));
            Assert.Contains("SAFETY_LOCKED", estopErr, StringComparison.Ordinal);
            mock.Faults.Clear();
            Assert.NotNull(await adapter.GetStatusAsync());

            // Live weld in T1 MUST fail closed (MODE_FORBIDDEN); Dry-run in T1 succeeds
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: false, out string t1Err));
            Assert.Contains("MODE_FORBIDDEN", t1Err, StringComparison.Ordinal);
            Assert.True(bridge.StartStagedWeldJob(allowT1DryRun: true, out string dryOk), dryOk);

            // Re-stage fresh PREFLIGHT_OK job and switch to AUTO -> T1 Dry-Run blocked, AUT live start permitted
            using (var ctrl = new ZmtpIpcV11Client(staleTimeoutMs: 500))
            {
                ctrl.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                Assert.True(ctrl.SendRaw("STOP_JOB").IsOk);
                Assert.NotNull(ctrl.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
                Assert.True(ctrl.SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" }).IsOk);
            }
            Assert.NotNull(await adapter.GetStatusAsync());
            Assert.NotNull(bridge.RefreshStagedWeldJob());
            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string autoDryErr));
            Assert.Contains("MODE_FORBIDDEN", autoDryErr, StringComparison.Ordinal);
            Assert.True(bridge.StartStagedWeldJob(allowT1DryRun: false, out string autoOk), autoOk);
            using (var ctrl = new ZmtpIpcV11Client(staleTimeoutMs: 500))
            {
                ctrl.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                Assert.True(ctrl.SendRaw("STOP_JOB").IsOk);
                Assert.NotNull(ctrl.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
                Assert.True(ctrl.SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = "MANUAL_T1" }).IsOk);
            }
            Assert.NotNull(await adapter.GetStatusAsync());
            Assert.NotNull(bridge.RefreshStagedWeldJob());

            // Load weldstudio.cad_display_mesh/1 & verify STA 3D workpiece + seam:studio:* + 20 Hz idempotency
            var meshDto = bridge.LoadWorkpieceDisplayMesh(tmpDir, manifestName);
            Assert.Equal("wp_kuka_01", meshDto.WorkpieceFrameId);
            Assert.Equal(WeldStudioDisplayMeshLoader.TargetNodeId, meshDto.NodeId);

            await RunStaAsync(async () =>
            {
                using var vp = new HelixScene3DViewportAdapter();
                var host = new KukaShellHost(viewportAdapter: vp);
                var cadPack = new CadMultiSeamTechPack();
                host.RegisterTechPack(cadPack, KukaShellHost.DefaultIpcV11Capabilities);

                Assert.NotNull(await adapter.GetStatusAsync());
                bridge.ApplyOverlayToScene(host, cadPack, vp);
                var freshSnap = adapter.LastSnapshot;
                var graph = await host.ProcessTelemetryTickAsync(freshSnap);
                Assert.Contains(graph.Nodes, n => n.NodeId == WeldStudioDisplayMeshLoader.TargetNodeId);
                Assert.Contains(graph.Nodes, n => n.NodeId == "seam:studio:seam_fillet_kuka");
                Assert.True(vp.SyncedSeamCount >= 1);
                Assert.Equal(1, bridge.MeshRegisterCount);

                // Calling ApplyOverlayToScene repeatedly at 20 Hz MUST NOT re-register mesh
                for (int tick = 0; tick < 4; tick++) bridge.ApplyOverlayToScene(host, cadPack, vp);
                Assert.Equal(1, bridge.MeshRegisterCount);

                // Replacing mesh with identical bounding box triggers exactly 1 new RegisterMesh
                WriteDisplayMeshBundle(tmpDir, out string m2, stlBytes: BuildSingleTriangleBinaryStl(v2x: 80f, v3y: 60f, v3z: 1e-4f));
                bridge.LoadWorkpieceDisplayMesh(tmpDir, m2);
                Assert.NotNull(await adapter.GetStatusAsync());
                bridge.ApplyOverlayToScene(host, cadPack, vp);
                Assert.Equal(2, bridge.MeshRegisterCount);

                // Controller clears staged job (SELECT_ROBOT_MODEL) -> invalidates cached job & removes Studio seams
                using (var ctrl2 = new ZmtpIpcV11Client(staleTimeoutMs: 500))
                {
                    ctrl2.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                    Assert.True(ctrl2.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "default_6dof" }).IsOk);
                }
                Assert.NotNull(await adapter.GetStatusAsync());
                bridge.ApplyOverlayToScene(host, cadPack, vp);
                Assert.Null(bridge.LastStagedJob);
                Assert.Empty(cadPack.ExtractedSeams);
                Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out _));

                // Non-Studio CadMultiSeamTechPack seams MUST NOT be wiped when Studio bridge owns no seams
                cadPack.SetExtractedSeams([new WeldSeamTrail3D("cad_local_1", "base", [new Vec3d(0, 0, 0), new Vec3d(10, 0, 0)], ArcActive: false)]);
                bridge.ApplyOverlayToScene(host, cadPack, vp);
                Assert.Single(cadPack.ExtractedSeams);
                Assert.Equal("cad_local_1", cadPack.ExtractedSeams[0].SeamId);

                // Re-import job, then sudden disconnect -> F058 <= 250 ms clears cached job/seams/mesh AND reconnect NEVER revives stale state
                using (var studio2 = new ZmtpIpcV11Client(staleTimeoutMs: 500))
                {
                    studio2.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
                    Assert.NotNull(studio2.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
                }
                Assert.NotNull(await adapter.GetStatusAsync());
                Assert.NotNull(bridge.RefreshStagedWeldJob());
                bridge.LoadWorkpieceDisplayMesh(tmpDir, manifestName);
                bridge.ApplyOverlayToScene(host, cadPack, vp);

                var sw = Stopwatch.StartNew();
                mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
                var afterStatus = await adapter.GetStatusAsync();
                sw.Stop();
                Assert.Null(afterStatus);
                Assert.True(sw.ElapsedMilliseconds <= 250, $"F058 took {sw.ElapsedMilliseconds} ms");
                Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out _));

                bridge.ApplyOverlayToScene(host, cadPack, vp);
                Assert.Null(bridge.LastStagedJob);
                Assert.Empty(bridge.ActiveSeamTrails);
                Assert.Null(bridge.LoadedDisplayMesh);
                var discGraph = await host.ProcessTelemetryTickAsync(freshSnap with { Freshness = ConnectionFreshnessState.Disconnected });
                Assert.DoesNotContain(discGraph.Nodes, n => n.NodeId == WeldStudioDisplayMeshLoader.TargetNodeId);
                Assert.Empty(cadPack.ExtractedSeams);

                // Reconnect to fresh empty server -> stale job/mesh MUST NOT revive
                mock.Faults.Clear();
                Assert.True(await adapter.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
                Assert.NotNull(await adapter.GetStatusAsync());
                bridge.ApplyOverlayToScene(host, cadPack, vp);
                Assert.Null(bridge.LastStagedJob);
                Assert.Null(bridge.LoadedDisplayMesh);
                Assert.Empty(cadPack.ExtractedSeams);
            });
        }
        finally { try { Directory.Delete(tmpDir, true); } catch { } }
    }

    [Fact]
    public async Task StudioJobBridge_DisconnectMidStartJob_ForcesDisconnectAndClearsCachedJob()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();
        using (var studio = new ZmtpIpcV11Client(staleTimeoutMs: 500))
        {
            studio.Connect(mock.RepEndpoint, mock.PubEndpoint, 1500, IpcCodec.SchemaV11);
            Assert.NotNull(studio.ImportStagedWeldJobJson(SampleStudioWeldJobJson));
        }
        using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1000);
        Assert.True(await adapter.ConnectAsync(mock.RepEndpoint, mock.PubEndpoint));
        Assert.NotNull(await adapter.GetStatusAsync());

        var bridge = new KukaStudioJobBridge(adapter);
        Assert.NotNull(bridge.RefreshStagedWeldJob());

        // Inject sudden disconnect right before START_JOB (ZmtpIpcV11Client.StartStagedWeldJob catches internally!)
        mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: true, out string err));
        Assert.Contains("OFFLINE_F058", err, StringComparison.Ordinal);
        Assert.False(adapter.IsConnected);
        Assert.Null(bridge.LastStagedJob);
        Assert.Empty(bridge.ActiveSeamTrails);
    }

    [Fact]
    public async Task StudioJobPanel_ShellRouteMainMenuRailTagsCloseAndNegativeMeshLoad_WorkCleanly()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        string ws = Path.Combine(Path.GetTempPath(), $"kuka_u3b_shell_{Guid.NewGuid():N}");
        string meshDir = Path.Combine(ws, "mesh");
        Directory.CreateDirectory(meshDir);
        try
        {
            string badShaManifest = WriteDisplayMeshBundle(meshDir, out _, shaOverride: new string('0', 64));
            await RunStaAsync(async () =>
            {
                using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 1500);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, mock.RepEndpoint, mock.PubEndpoint);
                using var session = new HmiSessionContext(adapter, opts, a => a());
                await session.ConnectAsync();
                using var vm = new HmiShellViewModel(session, opts);

                // Navigate via OpenStudioJobCommand & await refresh cleanly before teardown (no dispose race)
                vm.OpenStudioJobCommand.Execute(null);
                Assert.Equal(StudioJobPanelViewModel.RouteScreenId, vm.Screen);
                Assert.Equal("active-sub", vm.RailStudioTag);
                Assert.Equal("", vm.RailCellTag);
                await vm.StudioJob.RefreshAsync();

                // Verify SyncUiAfterTick deduplicates PropertyChanged on unchanged 20 Hz ticks
                vm.StudioJob.SyncUiAfterTick();
                int propEvents = 0;
                vm.StudioJob.PropertyChanged += (_, _) => propEvents++;
                for (int i = 0; i < 5; i++) vm.StudioJob.SyncUiAfterTick();
                Assert.Equal(0, propEvents);

                var view = new StudioJobPanelView { DataContext = vm.StudioJob };
                Assert.NotNull(view.Content);

                // Negative CAD Display Mesh tests: bad SHA-256, ../ traversal, hardware_validated=true
                Assert.False(await vm.StudioJob.LoadDisplayMeshFromFileAsync(badShaManifest));
                Assert.Null(vm.StudioJob.LoadedDisplayMesh);

                string travManifest = WriteDisplayMeshBundle(meshDir, out _, stlRelativeUriOverride: "../workpiece.stl");
                Assert.False(vm.StudioJob.LoadDisplayMeshFromFile(travManifest));
                Assert.Null(vm.StudioJob.LoadedDisplayMesh);

                string hwManifest = WriteDisplayMeshBundle(meshDir, out _, hardwareValidated: true);
                Assert.False(vm.StudioJob.LoadDisplayMeshFromFile(hwManifest));
                Assert.Null(vm.StudioJob.LoadedDisplayMesh);

                // CloseWorkspaceCommand returns to previous route (Navigator)
                vm.StudioJob.CloseWorkspaceCommand.Execute(null);
                Assert.Equal("UI03-NAVIGATOR-R05", vm.Screen);
                Assert.Equal("", vm.RailStudioTag);

                // Navigate via MainMenuModel (File > Studio Job (OLP)) and await refresh cleanly before teardown
                vm.Menu.Open();
                vm.Menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Label == "File"));
                vm.Menu.Choose("file", MainMenuModel.Tree["file"].Items.Single(i => i.Route == StudioJobPanelViewModel.RouteScreenId));
                Assert.Equal(StudioJobPanelViewModel.RouteScreenId, vm.Screen);
                Assert.Equal("active-sub", vm.RailStudioTag);
                Assert.Equal("", vm.RailCellTag);
                await vm.StudioJob.RefreshAsync();
            });
        }
        finally { try { Directory.Delete(ws, true); } catch { } }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveDaemon_StudioImport_KukaGetStagedWeldJob_DryRun_AndF058()
    {
        if (!string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal))
            return;

        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string fixturesDir = Environment.GetEnvironmentVariable("ROBOTHMI_FIXTURES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(Directory.Exists(fixturesDir), $"ROBOTHMI_FIXTURES_DIR not found: {fixturesDir}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_u3b_live_{Guid.NewGuid():N}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"), dataDir = Path.Combine(runRoot, "data");
        Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir); Directory.CreateDirectory(dataDir);
        string readyFile = Path.Combine(runRoot, "ready.json"), stopFile = Path.Combine(runRoot, "stop.flag");

        Process? proc = null;
        int pid = 0;
        try
        {
            var psi = new ProcessStartInfo(daemonExe)
            {
                UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true,
                Arguments = $"--rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"{fixturesDir}\" --jobs-dir \"{jobsDir}\" --tools-dir \"{toolsDir}\" --data-root \"{dataDir}\" --initial-model robot_package_e2_valid --ready-file \"{readyFile}\" --stop-file \"{stopFile}\" --cycle-sleep-us 100 --max-runtime-ms 180000"
            };
            proc = Process.Start(psi)!;
            pid = proc.Id;
            var errTask = proc.StandardError.ReadToEndAsync();

            string repEp = WaitReadyField(readyFile, proc, errTask, "rep_endpoint", 10000);
            string pubEp = WaitReadyField(readyFile, proc, errTask, "pub_endpoint", 10000);

            using (var studio = new ZmtpIpcV11Client(staleTimeoutMs: 1000))
            {
                studio.Connect(repEp, pubEp, 2000, IpcCodec.SchemaV11);
                Assert.True(studio.SendRaw("START_HOMING").IsOk);
                bool homed = false;
                for (int i = 0; i < 200 && !homed; i++)
                {
                    var st = studio.SendRaw("GET_STATUS");
                    if (st.IsOk && st.Payload["is_homed"]?.GetValue<bool>() == true) homed = true;
                    else Thread.Sleep(15);
                }
                Assert.True(homed);
                Assert.True(studio.SendRaw("RECORD_WAYPOINT", new JsonObject { ["kind"] = "CARTESIAN", ["speed_scale"] = 0.25 }).IsOk);
                Assert.True(studio.SendRaw("SAVE_TEACH_PATH", new JsonObject { ["job_id"] = "seed_kuka", ["clear_after_save"] = true }).IsOk);

                using var seedDoc = JsonDocument.Parse(File.ReadAllText(Path.Combine(jobsDir, "seed_kuka.json")));
                var wp0 = seedDoc.RootElement.GetProperty("waypoints")[0];
                var p = wp0.GetProperty("pos_mm"); var q = wp0.GetProperty("quat_wxyz");
                double[] hm = [p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()];
                double[] hq = [q[0].GetDouble(), q[1].GetDouble(), q[2].GetDouble(), q[3].GetDouble()];
                string rname = seedDoc.RootElement.GetProperty("robot_name").GetString()!;
                string liveJobJson = BuildReachableLiveWeldJob("studio_live_kuka_01", hm, hq, rname);

                var impAck = studio.ImportStagedWeldJobJson(liveJobJson);
                Assert.NotNull(impAck);
                Assert.Equal("studio_live_kuka_01", impAck!.JobId);
                Assert.True(studio.SendRaw("SET_WELD_RECIPE", new JsonObject
                {
                    ["recipe_id"] = "mig_kuka_live", ["wire_feed_mm_min"] = 6000.0,
                    ["voltage_v"] = 22.0, ["current_a"] = 180.0, ["travel_speed_mm_s"] = 12.0
                }).IsOk);
            }

            using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 2000);
            Assert.True(await adapter.ConnectAsync(repEp, pubEp));
            Assert.NotNull(await adapter.GetStatusAsync());

            var bridge = new KukaStudioJobBridge(adapter);
            var staged = bridge.RefreshStagedWeldJob();
            Assert.NotNull(staged);
            Assert.True(staged!.HasStagedJob);
            Assert.Equal("WELD_JOB_V01", staged.SourceKind);
            Assert.Equal("studio_live_kuka_01", staged.JobId);
            Assert.True(staged.ControllerPreflightVerified);
            Assert.True(staged.RecipeConfigured);
            Assert.Single(staged.Seams);
            Assert.Single(bridge.ActiveSeamTrails);
            Assert.Equal("studio:seam_live_01", bridge.ActiveSeamTrails[0].SeamId);

            Assert.False(bridge.StartStagedWeldJob(allowT1DryRun: false, out string t1Err));
            Assert.Contains("MODE_FORBIDDEN", t1Err, StringComparison.Ordinal);
            Assert.True(bridge.StartStagedWeldJob(allowT1DryRun: true, out string startOk), startOk);

            var sw = Stopwatch.StartNew();
            proc.Kill(entireProcessTree: true);
            Assert.True(proc.WaitForExit(2000));
            var postKill = await adapter.GetStatusAsync();
            sw.Stop();
            Assert.Null(postKill);
            Assert.False(adapter.IsConnected);
            Assert.True(sw.ElapsedMilliseconds <= 250, $"Live F058 took {sw.ElapsedMilliseconds} ms");
        }
        finally
        {
            if (proc is not null)
            {
                try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop"); if (!proc.WaitForExit(2000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
                proc.Dispose();
            }
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int alive = 0;
        try { using var check = Process.GetProcessById(pid); if (!check.HasExited && check.ProcessName.Contains("robotcontroller_daemon", StringComparison.OrdinalIgnoreCase)) alive = 1; } catch { }
        Assert.Equal(0, alive);
    }

    private static string BuildReachableLiveWeldJob(string jobId, double[] hm, double[] hq, string rname)
    {
        var doc = new JsonObject
        {
            ["schema_version"] = "weld-job/0.1", ["job_id"] = jobId,
            ["source_provenance"] = new JsonObject
            {
                ["project_id"] = "proj_live_kuka", ["scan_asset_id"] = "scan_live", ["scan_revision"] = 1,
                ["producer"] = "StudioLive", ["producer_version"] = "1.0.0",
                ["content_hash"] = "sha256:cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc"
            },
            ["units"] = new JsonObject { ["length"] = "mm", ["angle"] = "rad", ["feed"] = "mm_s" },
            ["workpiece_frame"] = new JsonObject
            {
                ["frame_id"] = "wp_live", ["parent"] = "base",
                ["transform_parent_to_frame"] = new JsonArray(1.0, 0.0, 0.0, hm[0], 0.0, 1.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0)
            },
            ["seams"] = new JsonArray(new JsonObject
            {
                ["seam_id"] = "seam_live_01", ["review_status"] = "accepted",
                ["geometry"] = new JsonObject { ["type"] = "polyline3d", ["frame_id"] = "wp_live", ["points"] = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(0.0, 20.0, 0.0)) }
            }),
            ["torch_path"] = new JsonObject
            {
                ["status"] = "validated", ["frame_id"] = "wp_live",
                ["samples"] = new JsonArray(
                    MakeSample(0.0, 0.0, 10.0, hq, true, false),
                    MakeSample(0.0, 0.0, 0.0, hq, false, false),
                    MakeSample(0.0, 20.0, 0.0, hq, false, false),
                    MakeSample(0.0, 20.0, 10.0, hq, false, true))
            },
            ["robot_requirements"] = new JsonObject { ["tcp_id"] = "welding_torch", ["robot_package_id"] = rname, ["external_axes"] = new JsonArray() },
            ["validation"] = new JsonObject { ["geometry_checked"] = true, ["ik_checked"] = true, ["collision_checked"] = true },
            ["weave_ownership"] = "none", ["trajectory_contains_weave"] = false
        };
        return doc.ToJsonString();
    }

    private static JsonObject MakeSample(double x, double y, double z, double[] hq, bool approach, bool retract) => new()
    {
        ["position_mm"] = new JsonArray(x, y, z),
        ["orientation"] = new JsonObject { ["format"] = "xyzw", ["value"] = new JsonArray(hq[1], hq[2], hq[3], hq[0]) },
        ["approach"] = approach, ["retract"] = retract,
        ["process"] = new JsonObject { ["travel_speed_mm_s"] = 160.0 }
    };

    private static string WaitReadyField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited {proc.ExitCode}: {(errTask.Wait(500) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyFile));
                    if (doc.RootElement.TryGetProperty(field, out var prop) && prop.GetString() is { Length: > 0 } val) return val;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for {field}");
    }
}
