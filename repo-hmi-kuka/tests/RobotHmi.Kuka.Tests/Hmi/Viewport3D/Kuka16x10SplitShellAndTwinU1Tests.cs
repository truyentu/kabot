using System.Diagnostics;
using System.IO;
using System.Text;
using System.Text.Json;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using System.Windows.Threading;
using Moq;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Viewport3D;

[CollectionDefinition("Live3ProcessE2E", DisableParallelization = true)]
public sealed class Live3ProcessE2eCollectionDefinition { }

[Collection("Live3ProcessE2E")]
public sealed class Kuka16x10SplitShellAndTwinU1Tests
{
    private static byte[] CreateMinimalBinaryStl(float sizeMm = 45f)
    {
        var buf = new byte[84 + 50];
        BitConverter.GetBytes(1u).CopyTo(buf, 80);
        int o = 84;
        void F(float v) { BitConverter.GetBytes(v).CopyTo(buf, o); o += 4; }
        F(0f); F(0f); F(1f);
        F(0f); F(0f); F(0f);
        F(sizeMm); F(0f); F(0f);
        F(0f); F(sizeMm); F(0f);
        return buf;
    }

    private static string Build7Stl6RYaml(string robotName, string folder, string j6Name) => $$"""
        name: {{robotName}}
        base_mesh: meshes/{{folder}}/base_link.stl
        kinematics:
          convention: urdf_ndof
          family: serial_6r
          tcp_xyz_mm: [0, 0, 150]
          tcp_rpy_deg: [0, 0, 0]
          urdf:
            flange_xyz_mm: [80, 0, 0]
            flange_rpy_deg: [0, 90, 0]
          joints:
            - name: j1
              type: revolute
              visual_mesh: meshes/{{folder}}/link_1.stl
              urdf: {origin_xyz_mm: [0, 0, 450], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j2
              type: revolute
              visual_mesh: meshes/{{folder}}/link_2.stl
              urdf: {origin_xyz_mm: [150, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -150, q_max_deg: 150}
            - name: j3
              type: revolute
              visual_mesh: meshes/{{folder}}/link_3.stl
              urdf: {origin_xyz_mm: [0, 0, 610], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -150, q_max_deg: 150}
            - name: j4
              type: revolute
              visual_mesh: meshes/{{folder}}/link_4.stl
              urdf: {origin_xyz_mm: [0, 0, 120], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j5
              type: revolute
              visual_mesh: meshes/{{folder}}/link_5.stl
              urdf: {origin_xyz_mm: [620, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}
              limits: {q_min_deg: -130, q_max_deg: 130}
            - name: {{j6Name}}
              type: revolute
              visual_mesh: meshes/{{folder}}/link_6.stl
              urdf: {origin_xyz_mm: [80, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}
              limits: {q_min_deg: -350, q_max_deg: 350}
        """;

    private static void WritePackageFixture(string pkgDir, string modelId, string robotName, string j6Name)
    {
        string meshSub = Path.Combine(pkgDir, "meshes", modelId);
        Directory.CreateDirectory(meshSub);
        File.WriteAllText(Path.Combine(pkgDir, $"{modelId}.yaml"), Build7Stl6RYaml(robotName, modelId, j6Name), Encoding.UTF8);
        byte[] stl = CreateMinimalBinaryStl();
        File.WriteAllBytes(Path.Combine(meshSub, "base_link.stl"), stl);
        for (int i = 1; i <= 6; i++) File.WriteAllBytes(Path.Combine(meshSub, $"link_{i}.stl"), stl);
    }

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
        })
        { IsBackground = true };
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        return tcs.Task;
    }

    [Fact]
    public void SplitShell16x10_Layout_SplitterReset_LeftRailButtons_AndShopfloor3dOffZeroGpuMode() => ShellLayoutTests.OnSta(() =>
    {
        string ws = Path.Combine(Path.GetTempPath(), $"kuka_u1_layout_{Guid.NewGuid():N}");
        var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556");
        using var session = new HmiSessionContext(new Mock<IIpcClientService>().Object, opts, a => a());
        using var vm = new HmiShellViewModel(session, opts);
        var view = new HmiShellView(vm);
        try
        {
            var host = (Grid)view.Content;
            host.Measure(new Size(1312, 904));
            host.Arrange(new Rect(0, 0, 1312, 904));
            host.UpdateLayout();

            // 1) Detached popup 3D button is completely removed
            var allButtons = ShellLayoutTests.Descendants(view).OfType<Button>().ToArray();
            Assert.DoesNotContain(allButtons, b => (b.Content as string)?.Contains("3D & TechPacks", StringComparison.Ordinal) == true);

            // 2) Default 16:10 split: 41 Left Rail + 632 3D Twin + 515 CentralWorkspace + 92 Right slot = 1280x800
            var native = (Grid)view.FindName("NativeViewport");
            var twin = (KukaTwinObserverView)view.FindName("TwinObserver");
            var center = (Grid)view.FindName("CentralWorkspace");
            var splitter = (GridSplitter)view.FindName("TwinSplitHandle");
            Assert.Equal(1280, native.ActualWidth, 3);
            Assert.Equal(800, native.ActualHeight, 3);
            Assert.True(vm.Twin3dOpen);
            Assert.Equal("ON", vm.Rail3dLabel);
            Assert.Equal("active-3d", vm.Rail3dTag);
            Assert.Equal(new Rect(41, 104, 632, 696), twin.TransformToAncestor(native).TransformBounds(new Rect(twin.RenderSize)));
            Assert.Equal(new Rect(673, 104, 515, 696), center.TransformToAncestor(native).TransformBounds(new Rect(center.RenderSize)));

            // 3) Resize split pane -> double-click reset restores exact 632 / 515
            view.SetTwinSplitWidth(460);
            host.UpdateLayout();
            Assert.Equal(new Rect(41, 104, 460, 696), twin.TransformToAncestor(native).TransformBounds(new Rect(twin.RenderSize)));
            Assert.Equal(new Rect(501, 104, 687, 696), center.TransformToAncestor(native).TransformBounds(new Rect(center.RenderSize)));
            Assert.Equal(Visibility.Visible, splitter.Visibility);
            view.ResetTwinSplit();
            host.UpdateLayout();
            Assert.Equal(new Rect(41, 104, 632, 696), twin.TransformToAncestor(native).TransformBounds(new Rect(twin.RenderSize)));
            Assert.Equal(new Rect(673, 104, 515, 696), center.TransformToAncestor(native).TransformBounds(new Rect(center.RenderSize)));

            // 4) Left Rail Cell & Nav navigation + active tags
            Assert.Equal("active-sub", vm.RailNavTag);
            Assert.Equal("", vm.RailCellTag);
            vm.OpenCellPackageCommand.Execute(null);
            Assert.StartsWith("UI06-", vm.Screen, StringComparison.Ordinal);
            Assert.Equal("active-sub", vm.RailCellTag);
            Assert.Equal("", vm.RailNavTag);
            vm.NavigateCommand.Execute("UI03-NAVIGATOR-R05");
            Assert.Equal("UI03-NAVIGATOR-R05", vm.Screen);
            Assert.Equal("active-sub", vm.RailNavTag);

            // 5) 3D OFF Shopfloor 0% GPU Mode -> CentralWorkspace expands to 1147x696, RenderingSuspended=true
            vm.Toggle3dCommand.Execute(null);
            host.UpdateLayout();
            Assert.False(vm.Twin3dOpen);
            Assert.Equal("OFF", vm.Rail3dLabel);
            Assert.Equal("", vm.Rail3dTag);
            Assert.True(twin.Adapter.RenderingSuspended);
            Assert.Equal(Visibility.Collapsed, twin.Visibility);
            Assert.Equal(Visibility.Collapsed, splitter.Visibility);
            Assert.Equal(new Rect(41, 104, 1147, 696), center.TransformToAncestor(native).TransformBounds(new Rect(center.RenderSize)));

            // Toggle back ON restores 632 / 515
            vm.Toggle3dCommand.Execute(null);
            host.UpdateLayout();
            Assert.True(vm.Twin3dOpen);
            Assert.False(twin.Adapter.RenderingSuspended);
            Assert.Equal(new Rect(673, 104, 515, 696), center.TransformToAncestor(native).TransformBounds(new Rect(center.RenderSize)));
        }
        finally
        {
            view.Close();
            try { if (Directory.Exists(ws)) Directory.Delete(ws, true); } catch { }
        }
    });

    [Fact]
    public void CliOptions_PackagesDir_RobotYaml_AndAllowLan_EnforceFailClosedSecurity()
    {
        string pkgRoot = Path.Combine(Path.GetTempPath(), $"kuka_u1_cli_{Guid.NewGuid():N}");
        string ws = Path.Combine(Path.GetTempPath(), $"kuka_u1_ws_{Guid.NewGuid():N}");
        var parsedEq = HmiLaunchOptions.Parse([
            "--hmi=approved",
            $"--hmi-workspace={ws}",
            $"--packages-dir={pkgRoot}",
            "--robot-yaml=kuka_kr10r1420.yaml",
            "--allow-lan",
            "--hmi-request=tcp://192.168.10.25:5555",
            "--hmi-subscribe=tcp://192.168.10.25:5556"
        ]);
        Assert.Equal(Path.TrimEndingDirectorySeparator(Path.GetFullPath(pkgRoot)), parsedEq.PackagesDir);
        Assert.Equal("kuka_kr10r1420.yaml", parsedEq.RobotYaml);
        Assert.True(parsedEq.AllowLan);
        Assert.Equal("tcp://192.168.10.25:5555", parsedEq.RequestAddress);

        // Two-token CLI form + rooted --robot-yaml inferring PackagesDir
        string rootedYaml = Path.Combine(pkgRoot, "yaskawa_ma2010.yaml");
        var parsedSpace = HmiLaunchOptions.Parse(["--robot-yaml", rootedYaml, "--allow-lan=false"]);
        Assert.Equal(Path.TrimEndingDirectorySeparator(Path.GetFullPath(pkgRoot)), parsedSpace.PackagesDir);
        Assert.Equal("yaskawa_ma2010.yaml", parsedSpace.RobotYaml);
        Assert.False(parsedSpace.AllowLan);

        // Fail-closed rejections: LAN without --allow-lan, 0.0.0.0/:: even WITH --allow-lan, traversal, UNC, legacy mix
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi-request=tcp://192.168.10.25:5555"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--allow-lan", "--hmi-request=tcp://0.0.0.0:5555"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--allow-lan", "--hmi-request=tcp://[::]:5555"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--allow-lan", "--hmi-request=tcp://255.255.255.255:5555"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse([$"--packages-dir={pkgRoot}", "--robot-yaml=../escape.yaml"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--packages-dir=relative/dir"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--packages-dir=\\\\server\\share\\pkgs"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi=legacy", "--allow-lan"]));
    }

    [Fact]
    public async Task VisualSync_7StlIndustrialPalette_CameraPresets_Trail_WorldBaseToolLabels_AndF058Lockout()
    {
        string tmpRoot = Path.Combine(Path.GetTempPath(), $"kuka_u1_twin_{Guid.NewGuid():N}");
        string pkgDir = Path.Combine(tmpRoot, "packages");
        string ws = Path.Combine(tmpRoot, "ws");
        Directory.CreateDirectory(pkgDir);
        Directory.CreateDirectory(ws);
        try
        {
            WritePackageFixture(pkgDir, "kuka_kr10r1420", "KUKA_KR10_R1420", "joint_a6");
            WritePackageFixture(pkgDir, "yaskawa_ma2010", "Yaskawa_MA2010", "joint_6_t");
            WritePackageFixture(pkgDir, "yaskawa_gp110", "Yaskawa_GP110", "joint_6_t");

            // Sandboxed discovery rejects UNC & missing paths
            Assert.Throws<UnauthorizedAccessException>(() => KukaRobotVisualSyncService.DiscoverRobotPackages(@"\\evil\share"));
            var discovered = KukaRobotVisualSyncService.DiscoverRobotPackages(pkgDir);
            Assert.Equal(3, discovered.Count);
            Assert.All(discovered, d => { Assert.True(d.HasBaseMesh); Assert.Equal(7, d.VisualMeshCount); });

            // Industrial brand palette assertions (KUKA orange vs Yaskawa Motoman blue vs wrist J6 vs base)
            var baseNode = new SceneNodeSnapshot("robot:base", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new Vec3d(100, 100, 100), "base.stl", "base_link");
            var linkNode = new SceneNodeSnapshot("robot:joint:j2", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new Vec3d(40, 40, 40), "l2.stl", "joint_a2");
            var wristKuka = new SceneNodeSnapshot("robot:joint:j6", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new Vec3d(30, 30, 30), "l6.stl", "joint_a6");
            var wristYsk = new SceneNodeSnapshot("robot:joint:j6", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new Vec3d(30, 30, 30), "l6.stl", "joint_6_t");
            Assert.Equal(Color.FromRgb(0xF2, 0x66, 0x19), HelixScene3DViewportAdapter.ResolveIndustrialRobotLinkColor(linkNode, "KUKA_KR10_R1420"));
            Assert.Equal(Color.FromRgb(0x1F, 0x5C, 0xAD), HelixScene3DViewportAdapter.ResolveIndustrialRobotLinkColor(linkNode, "Yaskawa_MA2010"));
            Assert.Equal(Color.FromRgb(0x29, 0x30, 0x3B), HelixScene3DViewportAdapter.ResolveIndustrialRobotLinkColor(baseNode, "KUKA_KR10_R1420"));
            Assert.Equal(Color.FromRgb(0x3B, 0x45, 0x52), HelixScene3DViewportAdapter.ResolveIndustrialRobotLinkColor(wristKuka, "KUKA_KR10_R1420"));
            Assert.Equal(Color.FromRgb(0x3D, 0x47, 0x57), HelixScene3DViewportAdapter.ResolveIndustrialRobotLinkColor(wristYsk, "Yaskawa_GP110"));

            await RunStaAsync(async () =>
            {
                using var tr = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
                using var ipc = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "inmem://rep", "inmem://pub", pkgDir, "kuka_kr10r1420.yaml");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, ipc);
                try
                {
                    var host = (Grid)shell.Content;
                    host.Measure(new Size(1312, 904));
                    host.Arrange(new Rect(0, 0, 1312, 904));
                    host.UpdateLayout();
                    var twin = (KukaTwinObserverView)shell.FindName("TwinObserver");

                    Assert.Equal(7, vm.RobotVisualSync.LoadedRobotLinkMeshCount);
                    Assert.Equal("KUKA_KR10_R1420", twin.HudModelLabel);
                    Assert.Equal("APPLIED r1", twin.HudBadgeLabel);
                    Assert.True(twin.IsOfflineBadgeVisible); // Before Connect: F058 offline lockout active

                    await session.ConnectAsync();
                    await session.Runtime.SyncAsync();
                    await vm.SyncTechPackHostTickAsync();
                    host.UpdateLayout();

                    Assert.False(twin.IsOfflineBadgeVisible);
                    Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);
                    Assert.True(twin.Adapter.HasBaseMeshRendered);
                    Assert.False(twin.Adapter.UsingProceduralRobotGeometry);
                    Assert.Contains("TCP: X ", twin.TcpFooterLabel, StringComparison.Ordinal);
                    Assert.Equal(new[] { "WORLD", "BASE", "TOOL" }, twin.VisibleCalloutLabels);

                    // Camera presets ISO / SIDE / TOP / TCP + Zoom - / +
                    foreach (var preset in new[] { "Side", "Top", "Tcp", "Iso" })
                    {
                        twin.Adapter.ApplyCameraPreset(preset);
                        Assert.Equal(preset, twin.Adapter.ActiveCameraPreset);
                        var cam = (PerspectiveCamera)twin.Adapter.Viewport.Camera;
                        Assert.True(double.IsFinite(cam.Position.X) && double.IsFinite(cam.LookDirection.Length));
                    }
                    double dBefore = ((PerspectiveCamera)twin.Adapter.Viewport.Camera).LookDirection.Length;
                    twin.BtnZoomIn.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    double dZoomIn = ((PerspectiveCamera)twin.Adapter.Viewport.Camera).LookDirection.Length;
                    Assert.True(dZoomIn < dBefore, $"dZoomIn={dZoomIn} >= dBefore={dBefore}");
                    twin.BtnZoomOut.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Assert.True(((PerspectiveCamera)twin.Adapter.Viewport.Camera).LookDirection.Length > dZoomIn, "dZoomOut <= dZoomIn");

                    // Jog to create TCP trail, test PATH toggle & CLR, and switch models to MA2010 & GP110
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Normal);
                    ipc.SetWindowFocus(true);
                    var enRes = await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true });
                    Assert.True(enRes!.Payload.GetProperty("success").GetBoolean(), $"ENABLE failed: {enRes.Payload}");
                    var jogRes = await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_BEGIN", axis = 0, direction = 1, speed = 5.0 });
                    Assert.True(jogRes!.Payload.GetProperty("success").GetBoolean(), $"JOG_BEGIN failed: {jogRes.Payload}");
                    await session.Runtime.SyncAsync();
                    await vm.SyncTechPackHostTickAsync();
                    Assert.True(twin.Adapter.TrailPointCount >= 2, $"Expected >=2 trail points, got {twin.Adapter.TrailPointCount} (tcp={twin.Adapter.LastWorldTcpMm})");
                    twin.BtnTrailToggle.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Assert.False(twin.Adapter.TrailEnabled);
                    twin.BtnTrailToggle.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Assert.True(twin.Adapter.TrailEnabled);
                    twin.BtnTrailClear.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Assert.Equal(0, twin.Adapter.TrailPointCount);

                    // Model switch via HMI_SIM MODEL -> auto-loads yaskawa_ma2010 7 STLs & bumps revision
                    await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = "yaskawa_ma2010" });
                    await vm.SyncTechPackHostTickAsync();
                    Assert.Equal("Yaskawa_MA2010", twin.HudModelLabel);
                    Assert.Equal("APPLIED r2", twin.HudBadgeLabel);
                    Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);

                    // Shopfloor 3D OFF -> 0% GPU suspend -> 3D ON stationary resume restores all 7 STLs immediately
                    twin.BtnOff.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Assert.False(vm.Twin3dOpen);
                    Assert.Equal(0, twin.Adapter.RenderedNodeCount);
                    Assert.Equal(0, twin.Adapter.RenderedRobotStlLinkCount);
                    vm.SetTwin3dOpen(true);
                    Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);

                    // Focus loss while jogging dispatches immediate JOG_STOP; sudden disconnect <= 250 ms locks & clears 3D
                    var focusDrop = ipc.NotifyWindowFocusOrDeadman(windowHasFocus: false, deadmanHeld: true);
                    Assert.True(focusDrop.MotionLocked && focusDrop.MustSendJogStop);
                    Assert.Contains("JOG_STOP", tr.SentCommands);
                    ipc.SetWindowFocus(true);

                    var sw = Stopwatch.StartNew();
                    tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
                    _ = await ipc.GetStatusAsync();
                    await vm.SyncTechPackHostTickAsync();
                    sw.Stop();
                    Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
                    Assert.True(ipc.LastSafetyBanner.MotionLocked);
                    Assert.True(twin.IsOfflineBadgeVisible);
                    Assert.Contains("F058", twin.OfflineBadgeLabel, StringComparison.Ordinal);
                    Assert.Equal(0, twin.Adapter.RenderedNodeCount);
                    Assert.DoesNotContain("TOOL", twin.VisibleCalloutLabels);
                }
                finally
                {
                    shell.Close();
                    vm.Dispose();
                }
            });
        }
        finally
        {
            try { if (Directory.Exists(tmpRoot)) Directory.Delete(tmpRoot, true); } catch { }
        }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_ThreeRealRobots_21Stls_ZeroMmFkParity_AndF058SuddenKill()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string realPkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR")
            ?? Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(realPkgDir), $"Real robots package dir not found: {realPkgDir}");

        string[] realRobots = ["kuka_kr10r1420", "yaskawa_ma2010", "yaskawa_gp110"];
        foreach (var rid in realRobots)
            Assert.True(File.Exists(Path.Combine(realPkgDir, $"{rid}.yaml")), $"Missing real robot YAML: {rid}.yaml in {realPkgDir}");

        string kukaExe = FindBuiltKukaAppExe();
        string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_u1_3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"), dataDir = Path.Combine(runRoot, "data");
        string pinDir = Path.Combine(runRoot, "pins"), hmiWs = Path.Combine(runRoot, "hmi_ws"), percDir = Path.Combine(dataDir, "perc");
        string ctlReady = Path.Combine(runRoot, "ctl_ready.json"), ctlStop = Path.Combine(runRoot, "ctl.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { jobsDir, toolsDir, dataDir, pinDir, hmiWs, percDir }) Directory.CreateDirectory(d);

        string dName = Path.GetFileNameWithoutExtension(daemonExe), pName = Path.GetFileNameWithoutExtension(percExe);
        Process? percProc = null, daemonProc = null;
        int percPid = -1, daemonPid = -1;
        try
        {
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" })
                percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to start perception daemon.");
            percPid = percProc.Id;
            var percErr = percProc.StandardError.ReadToEndAsync();
            string percEp = WaitReadyJsonField(percReady, percProc, percErr, "rep_endpoint", 8000);

            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", realPkgDir,
                "--initial-model", "kuka_kr10r1420", "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataDir,
                "--session-id", "sess_kuka_u1", "--operator-id", "op_kuka_u1", "--ready-file", ctlReady, "--stop-file", ctlStop,
                "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500", "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            daemonPid = daemonProc.Id;
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "pub_endpoint", 8000);

            // 1) Real RobotHmi.Kuka.exe --sta-smoke with --packages-dir and --robot-yaml
            var appPsi = new ProcessStartInfo(kukaExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (var a in new[] { "--sta-smoke", "--hmi=approved", "--hmi-backend=core-sim", $"--hmi-request={repEp}", $"--hmi-subscribe={pubEp}", $"--hmi-workspace={hmiWs}", $"--packages-dir={realPkgDir}", "--robot-yaml=kuka_kr10r1420.yaml" })
                appPsi.ArgumentList.Add(a);
            using (var appProc = Process.Start(appPsi) ?? throw new InvalidOperationException("Failed to start RobotHmi.Kuka.exe."))
            {
                var outTask = appProc.StandardOutput.ReadToEndAsync();
                var errTask = appProc.StandardError.ReadToEndAsync();
                Assert.True(appProc.WaitForExit(15000));
                await Task.WhenAll(outTask, errTask);
                Assert.Equal(0, appProc.ExitCode);
                Assert.Contains("[KUKA_STA_WPF_SMOKE_PASS]", outTask.Result, StringComparison.Ordinal);
            }

            // 2) Live 16:10 Split-Shell WPF window across all 3 real robots (21 STLs, 0.000 mm FK parity, F058 <= 250 ms)
            await RunStaAsync(async () =>
            {
                using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 2500);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, hmiWs, repEp, pubEp, realPkgDir, "kuka_kr10r1420.yaml");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, adapter);
                try
                {
                    var host = (Grid)shell.Content;
                    host.Measure(new Size(1312, 904));
                    host.Arrange(new Rect(0, 0, 1312, 904));
                    host.UpdateLayout();
                    await Dispatcher.Yield(DispatcherPriority.ApplicationIdle);
                    var twin = (KukaTwinObserverView)shell.FindName("TwinObserver");

                    await session.ConnectAsync();
                    Assert.True(session.State.IsConnected);
                    await EnsureFreshSyncAsync(adapter, session);

                    int totalStls = 0;
                    double maxFkErrMm = 0.0;
                    foreach (var rid in realRobots)
                    {
                        await EnsureFreshSyncAsync(adapter, session);
                        var sel = await session.Runtime.SendAsync("MODEL", new() { ["model_id"] = rid });
                        await Dispatcher.Yield(DispatcherPriority.Send);
                        Assert.True(sel.GetProperty("success").GetBoolean(), $"MODEL {rid} failed: {sel}");
                        await vm.SyncTechPackHostTickAsync();
                        Assert.Equal(7, vm.RobotVisualSync.LoadedRobotLinkMeshCount);
                        Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);
                        Assert.True(twin.Adapter.HasBaseMeshRendered);
                        Assert.False(twin.Adapter.UsingProceduralRobotGeometry);
                        totalStls += twin.Adapter.RenderedRobotStlLinkCount;

                        var jp = adapter.LastSnapshot.JointPositions;
                        Assert.NotNull(jp);
                        Assert.NotNull(vm.TechPackHost.LastFk);
                        var wireTcp = jp!.TcpXyzMm!;
                        var fkTcp = vm.TechPackHost.LastFk!.WorldTcp.P;
                        double fkErr = (fkTcp - new Vec3d(wireTcp[0], wireTcp[1], wireTcp[2])).Length;
                        maxFkErrMm = Math.Max(maxFkErrMm, fkErr);
                        Assert.True(fkErr <= 1e-4, $"FK parity error on {rid}: {fkErr:E3} mm");
                    }
                    Assert.Equal(21, totalStls);

                    // Sudden kill controller daemon -> F058 reaction <= 250 ms
                    var killSw = Stopwatch.StartNew();
                    daemonProc.Kill(entireProcessTree: true);
                    Assert.True(daemonProc.WaitForExit(3000));
                    _ = await adapter.GetStatusAsync();
                    await vm.SyncTechPackHostTickAsync();
                    killSw.Stop();
                    double f058Ms = killSw.Elapsed.TotalMilliseconds;
                    Assert.Equal(SafetyBannerState.UnknownDisconnected, adapter.LastSafetyBanner.State);
                    Assert.True(adapter.LastSafetyBanner.MotionLocked);
                    Assert.Equal(0, twin.Adapter.RenderedNodeCount);
                    Assert.True(twin.IsOfflineBadgeVisible);
                    Assert.True(f058Ms <= 250.0, $"F058 sudden-kill reaction exceeded 250 ms: {f058Ms:F2} ms");
                    Console.WriteLine($"[KUKA_16X10_U1_3PROC_E2E_PASS] robots=3 stls={totalStls} max_fk_err_mm={maxFkErrMm:E3} f058_ms={f058Ms:F2}");
                }
                finally
                {
                    shell.Close();
                    vm.Dispose();
                }
            });
        }
        finally
        {
            StopProcessGracefully(daemonProc, ctlStop);
            StopProcessGracefully(percProc, percStop);
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int leaked = IsPidAlive(daemonPid, dName) + IsPidAlive(percPid, pName);
        Console.WriteLine($"[KUKA_16X10_U1_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
        Assert.Equal(0, leaked);
    }

    private static int IsPidAlive(int pid, string expectedName)
    {
        if (pid <= 0) return 0;
        try { using var p = Process.GetProcessById(pid); return !p.HasExited && string.Equals(p.ProcessName, expectedName, StringComparison.OrdinalIgnoreCase) ? 1 : 0; }
        catch { return 0; }
    }

    private static async Task EnsureFreshSyncAsync(GenericDaemonIpcAdapter adapter, HmiSessionContext session)
    {
        for (int attempt = 0; attempt < 5 && (attempt == 0 || !session.Runtime.Fresh); attempt++)
        {
            if (!session.State.IsConnected)
                await session.ConnectAsync();
            else
                _ = await adapter.GetStatusAsync();
            await Dispatcher.Yield(DispatcherPriority.ApplicationIdle);
            await session.Runtime.SyncAsync();
            await Dispatcher.Yield(DispatcherPriority.ApplicationIdle);
        }
        Assert.True(session.State.IsConnected, $"Live session not connected: {session.Message}");
        Assert.True(session.Runtime.Fresh, $"Live sync not fresh (status={session.Quality}, msg={session.Message}, err={session.Runtime.LastError})");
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
