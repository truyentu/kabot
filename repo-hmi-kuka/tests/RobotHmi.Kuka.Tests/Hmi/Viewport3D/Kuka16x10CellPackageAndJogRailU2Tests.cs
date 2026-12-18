using System.Diagnostics;
using System.IO;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Threading;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.CellPackage;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Jog;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Viewport3D;

[Collection("Live3ProcessE2E")]
public sealed class Kuka16x10CellPackageAndJogRailU2Tests
{
    private static byte[] CreateMinimalBinaryStl(float sizeMm = 45f)
    {
        var buf = new byte[84 + 50];
        BitConverter.GetBytes(1u).CopyTo(buf, 80);
        int o = 84;
        void F(float v) { BitConverter.GetBytes(v).CopyTo(buf, o); o += 4; }
        F(0f); F(0f); F(1f); F(0f); F(0f); F(0f); F(sizeMm); F(0f); F(0f); F(0f); F(sizeMm); F(0f);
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
        var th = new Thread(() =>
        {
            var disp = Dispatcher.CurrentDispatcher;
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
            var frame = new DispatcherFrame();
            _ = RunAsync();
            try { if (frame.Continue) Dispatcher.PushFrame(frame); } catch { }
            try { disp.InvokeShutdown(); } catch { }
            async Task RunAsync()
            {
                try { await action(); tcs.TrySetResult(); }
                catch (Exception ex) { tcs.TrySetException(ex); }
                finally { frame.Continue = false; }
            }
        });
        th.SetApartmentState(ApartmentState.STA);
        th.Start();
        return tcs.Task;
    }

    private static T? FindDescendant<T>(DependencyObject root) where T : DependencyObject
    {
        int n = VisualTreeHelper.GetChildrenCount(root);
        for (int i = 0; i < n; i++)
        {
            var c = VisualTreeHelper.GetChild(root, i);
            if (c is T hit) return hit;
            if (FindDescendant<T>(c) is { } sub) return sub;
        }
        return null;
    }

    [Fact]
    public async Task CellPackageScreen_Routing_DraftVsApplied_WriteLock_AndAllSixSoftkeys()
    {
        var catalog = new HmiRouteCatalog();
        Assert.Equal(66, catalog.Routes.Count);
        var cellRoute = catalog.Resolve("UI06-CELL-PACKAGE-16X10");
        Assert.NotNull(cellRoute);
        Assert.Equal("B01", cellRoute!.BaselineId);
        Assert.Equal(64, cellRoute.ManifestSha256.Length);
        Assert.Contains("UI06-CELL-PACKAGE-16X10", HmiShellViewModel.ImplementedScreens);
        Assert.Contains(MainMenuModel.Tree["startup"].Items, i => i.Route == "UI06-CELL-PACKAGE-16X10");

        string tmpRoot = Path.Combine(Path.GetTempPath(), $"kuka_u2_cell_{Guid.NewGuid():N}");
        string pkgDir = Path.Combine(tmpRoot, "robots"), wsDir = Path.Combine(tmpRoot, "ws");
        Directory.CreateDirectory(pkgDir); Directory.CreateDirectory(wsDir);
        try
        {
            WritePackageFixture(pkgDir, "kuka_kr10r1420", "KUKA_KR10_R1420", "joint_a6");
            WritePackageFixture(pkgDir, "yaskawa_ma2010", "Yaskawa_MA2010", "joint_6_t");
            WritePackageFixture(pkgDir, "yaskawa_gp110", "Yaskawa_GP110", "joint_6_t");

            await RunStaAsync(async () =>
            {
                using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 6, ArmDof: 6));
                using var ipc = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, wsDir, "inmem://rep", "inmem://pub", pkgDir, "kuka_kr10r1420.yaml");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, ipc);
                try
                {
                    var host = (Grid)shell.Content;
                    host.Measure(new Size(1312, 904));
                    host.Arrange(new Rect(0, 0, 1312, 904));
                    host.UpdateLayout();

                    var twin = (KukaTwinObserverView)shell.FindName("TwinObserver");
                    var cellView = (CellPackageView)shell.FindName("CellPackageView");

                    // Open Cell Package via Left Rail button
                    vm.OpenCellPackageCommand.Execute(null);
                    host.UpdateLayout();
                    Assert.Equal("UI06-CELL-PACKAGE-16X10", vm.Screen);
                    Assert.False(vm.StartSurfaceClear);
                    Assert.Equal(3, vm.CellPackage.RobotCards.Count);
                    Assert.Equal("kuka_kr10r1420", vm.CellPackage.AppliedModelId);
                    Assert.Equal("APPLIED r1", vm.CellPackage.AppliedRevisionBadge);

                    // Offline F058 write-lock blocks Apply SIM
                    Assert.True(vm.CellPackage.IsWriteLocked);
                    Assert.Equal(Visibility.Visible, cellView.WriteLockStrip.Visibility);
                    Assert.Contains("OFFLINE", vm.CellPackage.WriteLockReason, StringComparison.OrdinalIgnoreCase);
                    Assert.False(await vm.CellPackage.ApplySimAsync());

                    // Connect live session -> WriteLock clears
                    await session.ConnectAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Normal);
                    await vm.SyncTechPackHostTickAsync();
                    cellView.Render();
                    Assert.False(vm.CellPackage.IsWriteLocked);
                    Assert.Equal(Visibility.Collapsed, cellView.WriteLockStrip.Visibility);

                    // Selecting DRAFT does not mutate APPLIED or dispatch SELECT_ROBOT_MODEL
                    vm.CellPackage.SelectDraftRobot("yaskawa_ma2010");
                    Assert.Equal("kuka_kr10r1420", vm.CellPackage.AppliedModelId);
                    Assert.Equal("yaskawa_ma2010", vm.CellPackage.DraftModelId);
                    Assert.True(vm.CellPackage.RobotCards.Single(c => c.ModelId == "kuka_kr10r1420").IsApplied);
                    Assert.True(vm.CellPackage.RobotCards.Single(c => c.ModelId == "yaskawa_ma2010").IsDraft);
                    Assert.DoesNotContain("SELECT_ROBOT_MODEL", tr.SentCommands);

                    // Softkey 2: STL: ON <-> STL: OFF toggles 7 STL meshes vs primitive cylinder links
                    Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("stl");
                    await vm.SyncTechPackHostTickAsync();
                    Assert.False(vm.CellPackage.StlVisualsEnabled);
                    Assert.Equal("STL: OFF", vm.CellPackage.StlSoftkeyLabel);
                    Assert.Equal(0, twin.Adapter.RenderedRobotStlLinkCount);
                    Assert.True(twin.Adapter.UsingProceduralRobotGeometry);
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("stl");
                    await vm.SyncTechPackHostTickAsync();
                    Assert.True(vm.CellPackage.StlVisualsEnabled);
                    Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);
                    Assert.False(twin.Adapter.UsingProceduralRobotGeometry);

                    // Softkey 5: 3D: ON <-> 3D: OFF toggles 0% GPU Mode
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("3d");
                    host.UpdateLayout();
                    Assert.False(vm.Twin3dOpen);
                    Assert.Equal("3D: OFF", vm.CellPackage.TwinSoftkeyLabel);
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("3d");
                    host.UpdateLayout();
                    Assert.True(vm.Twin3dOpen);

                    // Softkey 6: Apply SIM dispatches SELECT_ROBOT_MODEL and switches 3D robot to Yaskawa_MA2010
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Normal);
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("apply");
                    Assert.Contains("SELECT_ROBOT_MODEL", tr.SentCommands);
                    Assert.Equal("yaskawa_ma2010", vm.CellPackage.AppliedModelId);
                    Assert.Equal("APPLIED r2", vm.CellPackage.AppliedRevisionBadge);
                    Assert.Equal("Yaskawa_MA2010", twin.HudModelLabel);
                    Assert.Equal("APPLIED r2", twin.HudBadgeLabel);
                    Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);

                    // Softkeys 1, 3, 4 navigation + MainMenu Start-up entry
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("station");
                    Assert.Equal("UI06-STATION-R09", vm.Screen);
                    vm.OpenCellPackageCommand.Execute(null);
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("program");
                    Assert.Equal("UI03-NAVIGATOR-R05", vm.Screen);
                    vm.Menu.Open();
                    Assert.True(vm.Menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == "startup")));
                    Assert.True(vm.Menu.Choose("startup", MainMenuModel.Tree["startup"].Items.Single(i => i.Route == "UI06-CELL-PACKAGE-16X10")));
                    Assert.Equal("UI06-CELL-PACKAGE-16X10", vm.Screen);
                    await vm.CellPackage.SoftkeyCommand.ExecuteAsync("navigator");
                    Assert.Equal("UI03-NAVIGATOR-R05", vm.Screen);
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
    public async Task CellPackage_ApplySim_FailClosedRollback_WhenDaemonRejectsOrProgramRunning()
    {
        string tmpWs = Path.Combine(Path.GetTempPath(), $"kuka_u2_rej_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpWs);
        try
        {
            var mockIpc = new Mock<IIpcClientService>();
            mockIpc.SetupGet(x => x.IsConnected).Returns(true);
            mockIpc.Setup(x => x.SendHmiRequestAsync("HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
                .ReturnsAsync(IpcMessage.Create("HMI_SIM", JsonSerializer.SerializeToElement(new { success = false, error = "BUSY" })));

            var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, tmpWs, "a", "b");
            using var session = new HmiSessionContext(mockIpc.Object, opts, a => a());
            RobotController.Tests.Hmi.Shell.ActiveFramePresentationTests.Seed(session, role: "Expert", mode: "T1", execution: "IDLE");
            using var vm = new HmiShellViewModel(session, opts);
            Assert.Equal("ma2010", vm.CellPackage.AppliedModelId);

            // Daemon rejects SELECT_ROBOT_MODEL with BUSY -> fail-closed keeps ma2010 as APPLIED
            vm.CellPackage.SelectDraftRobot("yaskawa_gp110");
            bool ok = await vm.CellPackage.ApplySimAsync();
            Assert.False(ok);
            Assert.Equal("ma2010", vm.CellPackage.AppliedModelId);
            Assert.Equal("yaskawa_gp110", vm.CellPackage.DraftModelId);
            Assert.Contains("BUSY", vm.CellPackage.Notice, StringComparison.Ordinal);

            // Running program locks Cell Setup write gate
            var runNode = JsonNode.Parse(session.Runtime.Facts!.Value.GetRawText())!;
            runNode["execution_state"] = "RUNNING";
            runNode["worker_active"] = true;
            session.State.Accept("hmi", new HmiMetadata { Schema = 1, SourceSession = "SIM", SourceSequence = 2, ContextRevision = 1, CapabilityRevision = 1, Quality = "VALID" }, JsonSerializer.SerializeToElement(runNode));
            vm.CellPackage.SyncFromCatalogAndRuntime();
            Assert.True(vm.CellPackage.IsWriteLocked);
            Assert.Contains("RUNNING", vm.CellPackage.WriteLockReason, StringComparison.OrdinalIgnoreCase);
            Assert.False(vm.CellPackage.CanApplySim);
        }
        finally
        {
            try { if (Directory.Exists(tmpWs)) Directory.Delete(tmpWs, true); } catch { }
        }
    }

    [Fact]
    public async Task RightJogRail_Coord1To1_RedCellLock_J1ToJ6AndE1JogHold_AndDeadmanF058()
    {
        string tmpWs = Path.Combine(Path.GetTempPath(), $"kuka_u2_rail_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpWs);
        try
        {
            await RunStaAsync(async () =>
            {
                using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 7, ArmDof: 6, JointKindMask11: 1 << 6));
                using var ipc = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, tmpWs, "inmem://rep", "inmem://pub");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, ipc);
                try
                {
                    var host = (Grid)shell.Content;
                    host.Measure(new Size(1312, 904));
                    host.Arrange(new Rect(0, 0, 1312, 904));
                    host.UpdateLayout();

                    var native = (Grid)shell.FindName("NativeViewport");
                    var rail = FindDescendant<RightJogRailView>(native);
                    Assert.NotNull(rail);
                    var railBounds = rail!.TransformToAncestor(native).TransformBounds(new Rect(rail.RenderSize));
                    Assert.Equal(new Rect(1188, 50, 92, 750), railBounds);

                    // COORD 1:1 cycles JOINT -> WORLD -> BASE -> TOOL -> JOINT
                    Assert.Equal("JOINT", vm.JogFrameLabel);
                    vm.CycleJogFrameCommand.Execute(null); Assert.Equal("WORLD", vm.JogFrameLabel);
                    vm.CycleJogFrameCommand.Execute(null); Assert.Equal("BASE", vm.JogFrameLabel);
                    vm.CycleJogFrameCommand.Execute(null); Assert.Equal("TOOL", vm.JogFrameLabel);
                    vm.CycleJogFrameCommand.Execute(null); Assert.Equal("JOINT", vm.JogFrameLabel);

                    // Offline starts in F058 LOCK
                    Assert.Equal("F058 LOCK", rail.StatusHeaderText.Text);
                    Assert.False(rail.DeadmanButton.IsEnabled);

                    await session.ConnectAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Normal);
                    await vm.SyncTechPackHostTickAsync();
                    rail.Render();

                    // Connected in T1 without Deadman -> HOLD EN (T1)
                    Assert.Equal("HOLD EN (T1)", rail.StatusHeaderText.Text);
                    Assert.True(rail.DeadmanButton.IsEnabled);
                    Assert.Contains("mm", rail.GetAxisValueText(7), StringComparison.Ordinal);

                    // Engage T1 Deadman -> 1:1 JOG OK, jog J1 (slot 1) and E1 (slot 7, axis 6)
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Send);
                    ipc.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Send);
                    rail.Render();
                    Assert.True(vm.IsDeadmanHeld, $"Expected IsDeadmanHeld=true, header={rail.StatusHeaderText.Text}, fresh={session.Runtime.Fresh}");
                    Assert.Equal("1:1 JOG OK", rail.StatusHeaderText.Text);

                    await rail.PressHoldSlotAsync(1, +1);
                    Assert.True(vm.Jog.HasIntent);
                    Assert.Equal(0, vm.Jog.HeldAxis);
                    await vm.Jog.TickAsync();
                    Assert.Contains("JOG_JOINT", tr.SentCommands);
                    Assert.Contains("JOG_KEEPALIVE", tr.SentCommands);
                    await rail.ReleaseSlotAsync();
                    Assert.False(vm.Jog.HasIntent);
                    Assert.Contains("JOG_STOP", tr.SentCommands);

                    // Jog external axis E1 (slot 7 -> axis index 6)
                    int beforeJogCount = tr.SentCommands.Count(c => c == "JOG_JOINT");
                    await rail.PressHoldSlotAsync(7, -1);
                    Assert.True(vm.Jog.HasIntent);
                    Assert.Equal(6, vm.Jog.HeldAxis);
                    Assert.Equal(beforeJogCount + 1, tr.SentCommands.Count(c => c == "JOG_JOINT"));

                    // Opening Cell Setup screen while jogging -> immediate JOG_STOP, Deadman released, RED CELL LOCK (#A22C23)
                    vm.OpenCellPackageCommand.Execute(null);
                    await Task.Delay(30);
                    rail.Render();
                    Assert.Equal("UI06-CELL-PACKAGE-16X10", vm.Screen);
                    Assert.False(vm.Jog.HasIntent);
                    Assert.False(vm.IsDeadmanHeld);
                    Assert.Equal("CELL LOCK", rail.StatusHeaderText.Text);
                    Assert.Equal(Color.FromRgb(0xA2, 0x2C, 0x23), ((SolidColorBrush)rail.StatusHeader.Background).Color);
                    Assert.False(rail.DeadmanButton.IsEnabled);

                    int lockedJogCount = tr.SentCommands.Count(c => c == "JOG_JOINT");
                    await rail.PressHoldSlotAsync(1, +1);
                    Assert.False(vm.Jog.HasIntent);
                    Assert.Equal(lockedJogCount, tr.SentCommands.Count(c => c == "JOG_JOINT"));

                    // Return to Navigator, re-engage Deadman + Jog, then sudden F058 disconnect <= 250 ms
                    vm.NavigateCommand.Execute("UI03-NAVIGATOR-R05");
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Send);
                    ipc.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Send);
                    await rail.PressHoldSlotAsync(2, +1);
                    Assert.True(vm.Jog.HasIntent, $"Expected Jog.HasIntent=true, err={vm.Jog.Error}, locked={vm.IsRightRailLocked}");

                    var sw = Stopwatch.StartNew();
                    tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await vm.SyncTechPackHostTickAsync();
                    rail.Render();
                    sw.Stop();
                    Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 rail lockout exceeded 250 ms: {sw.Elapsed.TotalMilliseconds:F2} ms");
                    Assert.Equal("F058 LOCK", rail.StatusHeaderText.Text);
                    Assert.False(rail.DeadmanButton.IsEnabled);
                    Assert.False(vm.Jog.HasIntent);
                    Assert.Equal(-1, vm.Jog.HeldAxis);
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
            try { if (Directory.Exists(tmpWs)) Directory.Delete(tmpWs, true); } catch { }
        }
    }

    [Fact]
    public async Task RightJogRail_FastTapReleaseDuringPreSync_AndDeadmanTurnOffOnStaleSync_FailClosed()
    {
        string tmpWs = Path.Combine(Path.GetTempPath(), $"kuka_u2_taprace_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpWs);
        try
        {
            await RunStaAsync(async () =>
            {
                using var tr = new InMemoryMockTransport(new MockServerOptions(StaleDelayMs: 300));
                using var ipc = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250, requestTimeoutMs: 1500);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, tmpWs, "tcp://127.0.0.1:17555", "tcp://127.0.0.1:17556");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, ipc);
                try
                {
                    await session.ConnectAsync();
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Send);
                    ipc.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Send);
                    Assert.True(vm.IsDeadmanHeld);

                    // 1) Fast tap-and-release: start press (awaits async pre-SyncAsync) and release immediately on STA before continuation runs
                    Task pressTask = vm.BeginRightRailJogAsync(0, +1);
                    await vm.StopRightRailJogAsync();
                    await pressTask;
                    Assert.False(vm.Jog.HasIntent, "Fast tap-release before pre-SyncAsync finishes must NOT start uncommanded Jog");
                    Assert.Equal(-1, vm.Jog.HeldAxis);

                    // 2) Turn Deadman OFF while link stalls (>250ms StaleTelemetry): must immediately clear local DeadmanHeld & Jog intent fail-closed
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await Dispatcher.Yield(DispatcherPriority.Send);
                    await vm.BeginRightRailJogAsync(0, +1);
                    Assert.True(vm.Jog.HasIntent);

                    tr.Faults.Inject(MockFaultScenario.StaleTelemetry);
                    await vm.ToggleDeadmanEnableAsync();
                    Assert.False(ipc.DeadmanHeld);
                    Assert.False(vm.Jog.HasIntent);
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
            try { if (Directory.Exists(tmpWs)) Directory.Delete(tmpWs, true); } catch { }
        }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_CellPackageApplySim_RightJogRail_CellLock_AndF058Kill()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string realPkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR")
            ?? Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(realPkgDir), $"Real robots package dir not found: {realPkgDir}");

        string[] realRobots = ["kuka_kr10r1420", "yaskawa_ma2010", "yaskawa_gp110"];
        string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_u2_3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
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
                "--session-id", "sess_kuka_u2", "--operator-id", "op_kuka_u2", "--ready-file", ctlReady, "--stop-file", ctlStop,
                "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500", "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            daemonPid = daemonProc.Id;
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "pub_endpoint", 8000);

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
                    var native = (Grid)shell.FindName("NativeViewport");
                    var rail = FindDescendant<RightJogRailView>(native)!;

                    await session.ConnectAsync();
                    await EnsureFreshSyncAsync(adapter, session);

                    // 1) Open Cell Package -> verify CELL LOCK + Apply SIM across all 3 real robots (21 STLs, 0.000 mm FK parity)
                    vm.OpenCellPackageCommand.Execute(null);
                    rail.Render();
                    Assert.Equal("CELL LOCK", rail.StatusHeaderText.Text);
                    Assert.True(vm.IsRightRailLocked);

                    int totalStls = 0;
                    double maxFkErrMm = 0.0;
                    foreach (var rid in realRobots)
                    {
                        await EnsureFreshSyncAsync(adapter, session);
                        vm.CellPackage.SelectDraftRobot(rid);
                        bool applied = await vm.CellPackage.ApplySimAsync();
                        Assert.True(applied, $"CellPackage ApplySim failed for {rid}: {vm.CellPackage.Notice}");
                        Assert.Equal(rid, vm.CellPackage.AppliedModelId);
                        Assert.Equal(7, twin.Adapter.RenderedRobotStlLinkCount);
                        totalStls += twin.Adapter.RenderedRobotStlLinkCount;

                        var wireTcp = adapter.LastSnapshot.JointPositions!.TcpXyzMm!;
                        var fkTcp = vm.TechPackHost.LastFk!.WorldTcp.P;
                        double fkErr = (fkTcp - new Vec3d(wireTcp[0], wireTcp[1], wireTcp[2])).Length;
                        maxFkErrMm = Math.Max(maxFkErrMm, fkErr);
                        Assert.True(fkErr <= 1e-4, $"FK parity error after Apply SIM {rid}: {fkErr:E3} mm");
                    }
                    Assert.Equal(21, totalStls);

                    // 2) Return to Navigator -> engage RightJogRail Deadman -> live Jog J1 on real C++ daemon
                    vm.NavigateCommand.Execute("UI03-NAVIGATOR-R05");
                    await EnsureFreshSyncAsync(adapter, session);
                    adapter.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    await EnsureFreshSyncAsync(adapter, session);
                    rail.Render();
                    Assert.Equal("1:1 JOG OK", rail.StatusHeaderText.Text);

                    double j1Before = adapter.LastSnapshot.JointPositions!.QRad![0];
                    await rail.PressHoldSlotAsync(1, +1);
                    Assert.True(vm.Jog.HasIntent, $"Live Jog J1 did not start: {vm.Jog.Error}");
                    for (int k = 0; k < 5; k++)
                    {
                        await Task.Delay(35);
                        await session.Runtime.SyncAsync();
                        await vm.Jog.TickAsync();
                    }
                    await rail.ReleaseSlotAsync();
                    await session.Runtime.SyncAsync();
                    await vm.SyncTechPackHostTickAsync();
                    double j1After = adapter.LastSnapshot.JointPositions!.QRad![0];
                    double movedDeg = Math.Abs((j1After - j1Before) * 180.0 / Math.PI);
                    Assert.True(movedDeg > 0.02, $"Expected live J1 jog movement on C++ daemon, got {movedDeg:F4} deg");

                    // 3) Sudden daemon kill -> F058 <= 250 ms lockout on both 3D Twin & RightJogRail
                    var killSw = Stopwatch.StartNew();
                    daemonProc.Kill(entireProcessTree: true);
                    Assert.True(daemonProc.WaitForExit(3000));
                    _ = await adapter.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await vm.SyncTechPackHostTickAsync();
                    rail.Render();
                    killSw.Stop();
                    double f058Ms = killSw.Elapsed.TotalMilliseconds;
                    Assert.Equal("F058 LOCK", rail.StatusHeaderText.Text);
                    Assert.Equal(0, twin.Adapter.RenderedNodeCount);
                    Assert.True(twin.IsOfflineBadgeVisible);
                    Assert.True(f058Ms <= 250.0, $"F058 sudden-kill reaction exceeded 250 ms: {f058Ms:F2} ms");
                    Console.WriteLine($"[KUKA_16X10_U2_3PROC_E2E_PASS] robots=3 stls={totalStls} max_fk_err_mm={maxFkErrMm:E3} j1_jog_deg={movedDeg:F3} f058_ms={f058Ms:F2}");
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
        Console.WriteLine($"[KUKA_16X10_U2_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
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
