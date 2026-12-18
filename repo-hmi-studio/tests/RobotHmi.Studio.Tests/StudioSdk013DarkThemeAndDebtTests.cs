using System.Numerics;
using System.Text;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.LogicalTree;
using Avalonia.Media;
using Avalonia.Styling;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Avalonia;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Olp;
using RobotHmi.Studio.Shell;
using Xunit;

namespace RobotHmi.Studio.Tests;

[Collection("Test collection for RobotHmi.Studio.Tests.StudioOlpShellTests")]
public sealed class StudioSdk013DarkThemeAndDebtTests
{
    private const string Valid6AxisYaml =
        "name: KUKA_KR10_R1420\n" +
        "kinematics:\n" +
        "  convention: standard_dh\n" +
        "  tcp_xyz_mm: [0.0, 0.0, 120.0]\n" +
        "  tcp_rpy_deg: [0.0, 0.0, 0.0]\n" +
        "  home_position_deg: [0.0, 10.0, 15.0, 0.0, 20.0, 0.0]\n" +
        "  joints:\n" +
        "    - name: j1\n      revolute: true\n      dh: {a_mm: 150.0, alpha_deg: -90.0, d_mm: 350.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j2\n      revolute: true\n      dh: {a_mm: 420.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: -90.0, sign: 1}\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j3\n      revolute: true\n      dh: {a_mm: 380.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -130.0, q_max_deg: 130.0}\n" +
        "    - name: j4\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: -90.0, d_mm: 140.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j5\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 110.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j6\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 85.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -360.0, q_max_deg: 360.0}\n";

    private const string ValidE1CellYaml =
        "name: yaskawa_ma2010_e1_cell\n" +
        "kinematics:\n" +
        "  convention: urdf_ndof\n" +
        "  tcp_xyz_mm: [0, 0, 150]\n" +
        "  tcp_rpy_deg: [0, 0, 0]\n" +
        "  urdf:\n" +
        "    flange_xyz_mm: [100, 0, 0]\n" +
        "    flange_rpy_deg: [0, 90, 0]\n" +
        "  joints:\n" +
        "    - name: j1\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 505], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n      limits: {q_min_deg: -180, q_max_deg: 180}\n" +
        "    - name: j2\n      type: revolute\n      urdf: {origin_xyz_mm: [150, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}\n      limits: {q_min_deg: -105, q_max_deg: 155}\n" +
        "    - name: j3\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 760], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}\n      limits: {q_min_deg: -86, q_max_deg: 160}\n" +
        "    - name: j4\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 200], origin_rpy_deg: [0, 0, 0], axis: [-1, 0, 0], sign: 1}\n      limits: {q_min_deg: -150, q_max_deg: 150}\n" +
        "    - name: j5\n      type: revolute\n      home_deg: -45.0\n      urdf: {origin_xyz_mm: [1082, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}\n      limits: {q_min_deg: -135, q_max_deg: 90}\n" +
        "    - name: j6\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [-1, 0, 0], sign: 1}\n      limits: {q_min_deg: -210, q_max_deg: 210}\n" +
        "external_axes:\n" +
        "  base_xyz_mm: [1100, 0, 0]\n" +
        "  base_rpy_deg: [0, 0, 0]\n" +
        "  faceplate_xyz_mm: [0, 0, 120]\n" +
        "  faceplate_rpy_deg: [0, 0, 0]\n" +
        "  joints:\n" +
        "    - name: E1\n      type: rotary\n      role: positioner\n      urdf: {origin_xyz_mm: [0, 0, 450], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n      limits: {q_min_deg: -360, q_max_deg: 360}\n";

    private const string AnomalousGiantReachYaml =
        "name: GiantReachOverflowBot\n" +
        "kinematics:\n" +
        "  convention: standard_dh\n" +
        "  tcp_xyz_mm: [0.0, 0.0, 100.0]\n" +
        "  tcp_rpy_deg: [0.0, 0.0, 0.0]\n" +
        "  joints:\n" +
        "    - name: j1\n      revolute: true\n      dh: {a_mm: 600000.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j2\n      revolute: true\n      dh: {a_mm: 600000.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j3\n      revolute: true\n      dh: {a_mm: 100.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j4\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 100.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j5\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 100.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j6\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 100.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n";

    private sealed class SelectModelSpyTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private int _selectModelCalls;
        private volatile bool _dropPollsNow;
        public int SelectModelCalls => Volatile.Read(ref _selectModelCalls);
        public int DelaySelectMs { get; set; }
        public bool FailPollsAfterSelect { get; set; }
        public ManualResetEventSlim? EnteredSelectGate { get; set; }
        public ManualResetEventSlim? ReleaseSelectGate { get; set; }
        public ManualResetEventSlim? SelectReturningGate { get; set; }

        public bool IsConnected => !_dropPollsNow && _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (string.Equals(type, "SELECT_ROBOT_MODEL", StringComparison.Ordinal))
            {
                Interlocked.Increment(ref _selectModelCalls);
                EnteredSelectGate?.Set();
                ReleaseSelectGate?.Wait(TimeSpan.FromSeconds(5));
                if (DelaySelectMs > 0) Thread.Sleep(DelaySelectMs);
                if (FailPollsAfterSelect) _dropPollsNow = true;
                var reply = new IpcEnvelopeDto("ipc/1.1", "ROBOT_MODEL_SELECTED", correlationId, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                    new JsonObject { ["ok"] = true, ["model_id"] = payload?["model_id"]?.GetValue<string>() ?? "kuka" });
                SelectReturningGate?.Set();
                return reply;
            }
            if (_dropPollsNow) throw new IOException("Simulated deterministic session drop after SELECT_ROBOT_MODEL");
            return _inner.SendRequest(type, correlationId, payload, timeoutMs);
        }
    }

    private static string MakeTempDir(string tag)
    {
        string dir = Path.Combine(Path.GetTempPath(), $"studio_u2_av3d_{tag}_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static byte[] BuildTwoTriBinaryStl()
    {
        byte[] buf = new byte[84 + 50 * 2];
        Encoding.ASCII.GetBytes("u2_workpiece_stl").CopyTo(buf, 0);
        BitConverter.TryWriteBytes(buf.AsSpan(80, 4), 2u);
        void Tri(int i, Vector3 a, Vector3 b, Vector3 c)
        {
            int o = 84 + i * 50;
            BitConverter.TryWriteBytes(buf.AsSpan(o + 8, 4), 1f);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 12, 4), a.X); BitConverter.TryWriteBytes(buf.AsSpan(o + 16, 4), a.Y); BitConverter.TryWriteBytes(buf.AsSpan(o + 20, 4), a.Z);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 24, 4), b.X); BitConverter.TryWriteBytes(buf.AsSpan(o + 28, 4), b.Y); BitConverter.TryWriteBytes(buf.AsSpan(o + 32, 4), b.Z);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 36, 4), c.X); BitConverter.TryWriteBytes(buf.AsSpan(o + 40, 4), c.Y); BitConverter.TryWriteBytes(buf.AsSpan(o + 44, 4), c.Z);
        }
        Tri(0, new(0, 0, 0), new(80, 0, 0), new(0, 60, 0));
        Tri(1, new(80, 0, 0), new(80, 60, 0), new(0, 60, 0));
        return buf;
    }

    [AvaloniaFact]
    public void StudioApp_EnforcesDarkThemeVariant_AndUsesSharedScene3DAvaloniaSdk013()
    {
        Assert.NotNull(Application.Current);
        Assert.Equal(ThemeVariant.Dark, Application.Current!.RequestedThemeVariant);
        Assert.Equal(ThemeVariant.Dark, Application.Current.ActualThemeVariant);

        var win = new StudioMainWindow();
        try
        {
            win.Show();
            win.UpdateLayout();
            Assert.Equal(ThemeVariant.Dark, win.RequestedThemeVariant);
            Assert.Equal(ThemeVariant.Dark, win.ActualThemeVariant);
            var fg = Assert.IsAssignableFrom<ISolidColorBrush>(win.Foreground);
            Assert.True(fg.Color.R >= 0xD0 && fg.Color.G >= 0xD0 && fg.Color.B >= 0xD0,
                $"Expected bright light foreground on dark Studio background, got {fg.Color}");

            // Child controls inherit Dark theme (no black-on-dark-blue Light Theme fallback)
            Assert.All(win.GetLogicalDescendants().OfType<TabItem>(), t => Assert.Equal(ThemeVariant.Dark, t.ActualThemeVariant));
            Assert.Equal(ThemeVariant.Dark, win.RobotPackagePicker.ActualThemeVariant);
            Assert.All(win.GetLogicalDescendants().OfType<Button>(), b => Assert.Equal(ThemeVariant.Dark, b.ActualThemeVariant));
            Assert.All(win.GetLogicalDescendants().OfType<ToggleButton>(), tb => Assert.Equal(ThemeVariant.Dark, tb.ActualThemeVariant));

            // Shared 5th SDK package v0.1.3 controls wired directly (no local Viewport3D wrapper)
            Assert.IsType<AvaloniaScene3DViewportControl>(win.Viewport);
            Assert.IsType<Scene3DViewportOverlayControl>(win.ViewportOverlay);
            Assert.Equal("RobotHmi.Scene3D.Avalonia", typeof(AvaloniaScene3DViewportControl).Assembly.GetName().Name);
            Assert.Equal(new Version(0, 1, 3, 0), typeof(AvaloniaScene3DViewportControl).Assembly.GetName().Version);

            // Shared RenderingSuspended (OFF GPU suspend) + D2=A label auto-hide works seamlessly in Studio
            var bld = new Scene3DFrameBuilder();
            bld.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new(-80, -80, 0), new(80, 80, 160), isViolation: true));
            var snap = bld.BuildDiffSnapshot(1, 100);
            win.Viewport.SyncSceneGraph(in snap);
            win.ViewportOverlay.RebuildLayoutForTest(1280, 800);
            Assert.NotEmpty(win.ViewportOverlay.LastPlacedLabels);

            win.Viewport.RenderingSuspended = true;
            win.ViewportOverlay.RebuildLayoutForTest(1280, 800);
            var (st, sl) = win.Viewport.RebuildSceneBuffersForTest(1280, 800);
            Assert.Empty(st);
            Assert.Empty(sl);
            Assert.Empty(win.ViewportOverlay.LastPlacedLabels);

            win.Viewport.RenderingSuspended = false;
            win.ViewportOverlay.RebuildLayoutForTest(1280, 800);
            Assert.NotEmpty(win.ViewportOverlay.LastPlacedLabels);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void Debt01_Item1And2_SyncDaemonBlocksDoubleClickUntilCommit_AndReportsDisconnectedClearly()
    {
        string dir = MakeTempDir("debt12");
        try
        {
            string kukaPath = Path.Combine(dir, "kuka_kr10.yaml");
            string altPath = Path.Combine(dir, "kuka_kr10_alt.yaml");
            File.WriteAllText(kukaPath, Valid6AxisYaml);
            File.WriteAllText(altPath, Valid6AxisYaml.Replace("KUKA_KR10_R1420", "KUKA_KR10_ALT"));

            // Item #2: res.Ok == true but session freshness expires & polls drop deterministically before FinishSelectModelRpc -> explicit DISCONNECTED error, fail-closed
            using (var trDrop = new SelectModelSpyTransport { DelaySelectMs = 200, FailPollsAfterSelect = true })
            using (var sessDrop = new StudioDaemonSession(trDrop, staleTimeoutMs: 120))
            {
                Assert.True(sessDrop.Connect("inmem://rep", "inmem://pub"));
                var win = new StudioMainWindow();
                try
                {
                    win.AttachDaemonSession(sessDrop, takeOwnership: false);
                    win.ConfigureRobotPackagesDirectory(dir, "kuka_kr10.yaml");
                    Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel!.Name);

                    Assert.False(win.SelectRobotPackageByFileName("kuka_kr10_alt.yaml", syncDaemon: true));
                    Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel!.Name);
                    Assert.Contains("DISCONNECTED", win.DisplayedTwinStatus, StringComparison.Ordinal);
                    Assert.DoesNotContain("SELECT_ROBOT_MODEL  ()", win.DisplayedTwinStatus, StringComparison.Ordinal);
                }
                finally { win.Close(); }
            }

            // Item #1:
            // (a) CAS precedes TryPrepareSelectedPackage -> corrupting selected file during busy RPC does NOT parse or overwrite status with ERROR
            // (b) _daemonSyncBusy remains held AFTER SendCommand returns until Dispatcher.UIThread.Post completes UI commit
            using var entered = new ManualResetEventSlim(false);
            using var release = new ManualResetEventSlim(false);
            using var returning = new ManualResetEventSlim(false);
            try
            {
                using var trBusy = new SelectModelSpyTransport { EnteredSelectGate = entered, ReleaseSelectGate = release, SelectReturningGate = returning };
                using var sessBusy = new StudioDaemonSession(trBusy, staleTimeoutMs: 2000);
                Assert.True(sessBusy.Connect("inmem://rep", "inmem://pub"));

                var win2 = new StudioMainWindow();
                try
                {
                    win2.AttachDaemonSession(sessBusy, takeOwnership: false);
                    win2.ConfigureRobotPackagesDirectory(dir, "kuka_kr10.yaml");
                    win2.RobotPackagePicker.SelectedItem = "kuka_kr10_alt.yaml";

                    var syncBtn = Assert.Single(win2.GetLogicalDescendants().OfType<Button>(), b => string.Equals(b.Content?.ToString(), "Sync Daemon", StringComparison.Ordinal));
                    syncBtn.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Assert.True(entered.Wait(TimeSpan.FromSeconds(3)), "First Sync Daemon click did not enter RPC");

                    // (a) Corrupt altPath on disk while busy & fire rapid click #2 -> CAS blocks BEFORE TryPrepareSelectedPackage, so NO parse error appears
                    File.WriteAllText(altPath, ":::INVALID_YAML_WHILE_BUSY:::");
                    syncBtn.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Assert.Equal(1, trBusy.SelectModelCalls);
                    Assert.DoesNotContain("ERROR", win2.DisplayedTwinStatus, StringComparison.Ordinal);

                    // Restore valid file, release RPC #1, wait until Task.Run SendCommand has returned & posted, WITHOUT running UIThread jobs yet
                    File.WriteAllText(altPath, Valid6AxisYaml.Replace("KUKA_KR10_R1420", "KUKA_KR10_ALT"));
                    win2.RobotPackagePicker.SelectedItem = "kuka_kr10.yaml";
                    release.Set();
                    Assert.True(returning.Wait(TimeSpan.FromSeconds(3)), "RPC #1 did not return");
                    Thread.Sleep(50); // On old code, Task.Run finally already reset _daemonSyncBusy=0 here!

                    // (b) Click #3 BEFORE Dispatcher.UIThread.RunJobs() must STILL be blocked until UI commit runs ReleaseBusy()
                    syncBtn.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    Thread.Sleep(50);
                    Assert.Equal(1, trBusy.SelectModelCalls);

                    // Now pump UIThread so commit #1 finishes and releases _daemonSyncBusy
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    while (sw.ElapsedMilliseconds < 3000 && win2.DigitalTwinSync.ActiveRobotModel?.Name != "KUKA_KR10_ALT")
                    {
                        Dispatcher.UIThread.RunJobs();
                        Thread.Sleep(15);
                    }
                    Assert.Equal("KUKA_KR10_ALT", win2.DigitalTwinSync.ActiveRobotModel?.Name);

                    // Subsequent click #4 now succeeds cleanly because ReleaseBusy() ran after UI commit
                    win2.RobotPackagePicker.SelectedItem = "kuka_kr10.yaml";
                    syncBtn.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    sw.Restart();
                    while (sw.ElapsedMilliseconds < 3000 && win2.DigitalTwinSync.ActiveRobotModel?.Name != "KUKA_KR10_R1420")
                    {
                        Dispatcher.UIThread.RunJobs();
                        Thread.Sleep(15);
                    }
                    Assert.Equal("KUKA_KR10_R1420", win2.DigitalTwinSync.ActiveRobotModel?.Name);
                    Assert.Equal(2, trBusy.SelectModelCalls);
                }
                finally { release.Set(); win2.Close(); }
            }
            finally { release.Set(); }
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void Debt01_Item3_CommitPreparedRobotPackage_PreservesPriorViewportProfileMeshesTrailAndE1AttachmentOnSetRobotStateFailure()
    {
        string dir = MakeTempDir("debt3");
        try
        {
            File.WriteAllText(Path.Combine(dir, "valid.yaml"), Valid6AxisYaml);
            File.WriteAllText(Path.Combine(dir, "e1_cell.yaml"), ValidE1CellYaml);
            File.WriteAllText(Path.Combine(dir, "giant.yaml"), AnomalousGiantReachYaml);
            File.WriteAllBytes(Path.Combine(dir, "part.stl"), BuildTwoTriBinaryStl());

            // Part A: Direct DigitalTwinSilSyncService atomicity (profile, link meshes, live trail preserved)
            var sb = new Scene3DFrameBuilder();
            var syncLock = new object();
            using var vp = new AvaloniaScene3DViewportControl();
            var sync = new DigitalTwinSilSyncService(sb, syncLock, vp);

            sync.LoadRobotPackage(dir, "valid.yaml");
            var tri = new TriangleMesh3D("l1", [new(0, 0, 0), new(50, 0, 0), new(0, 50, 0)], [Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitZ], [0, 1, 2], 1, Vec3d.Zero, new(50, 50, 0));
            vp.SetRobotLinkMeshes(new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal) { ["mesh:l1"] = tri });

            var ws = new WeldStateSnapshotDto(
                Configured: true, RecipeConfigured: true, RecipeId: "wps_u2", WeldState: "ARC_ACTIVE", FaultCode: "NONE",
                WeavePattern: "NONE", WeaveAmplitudeMm: 0, WeaveWavelengthMm: 0,
                ArcCmd: true, ArcOn: true, GasValveCmd: true, GasPressureOk: true, PowerSourceFault: false, DryRun: false,
                HasWeldJob: true, JobId: "job_u2", ProvenanceHash: "hash_u2", LastFeedbackTsNs: 1,
                RequestedWireFeedMmMin: 6000, RequestedVoltageV: 21.0, RequestedCurrentA: 185.0, RequestedTravelSpeedMmS: 50.0,
                MeasuredWireFeedMmMin: 0, MeasuredVoltageV: 0, MeasuredCurrentA: 0);
            var st = new StatusSnapshotDto(true, true, 1.0, "TRAJECTORY_ACTIVE", "AUTO", "RUNNING", "job_u2", 1, 10, 10, 0);
            var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ALLOW", 0);
            double[] q1 = [0, 0.1, 0.1, 0, 0.2, 0], q2 = [0.1, 0.1, 0.1, 0, 0.2, 0];
            var jp1 = new JointPositionsDto(q1, new double[6], "torch_1", "base", [0, 0, 0], [0, 0, 0], 6, 6, 0, [.. q1, 0, 0, 0, 0, 0], new double[11]);
            var jp2 = new JointPositionsDto(q2, new double[6], "torch_1", "base", [0, 0, 0], [0, 0, 0], 6, 6, 0, [.. q2, 0, 0, 0, 0, 0], new double[11]);
            var t1 = new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 100, 100, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.Auto, st, null, io, jp1, ws, null, null, null, false);
            var t2 = new TelemetrySnapshotV11(IpcCodec.SchemaV11, 2, 200, 200, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.Auto, st, null, io, jp2, ws, null, null, null, false);
            Assert.True(sync.ApplyTelemetry(in t1));
            Assert.True(sync.ApplyTelemetry(in t2));
            Assert.Equal(2, sync.LiveTrailPointCount);

            var exA = Assert.Throws<InvalidDataException>(() => sync.LoadRobotPackage(dir, "giant.yaml"));
            Assert.Contains("Invalid FK rigid transform", exA.Message, StringComparison.Ordinal);
            Assert.Equal("KUKA_KR10_R1420", sync.ActiveRobotModel!.Name);
            Assert.Equal("KUKA_KR10_R1420", vp.ActiveRobotModelName);
            Assert.Equal(1, vp.RegisteredMeshCount);
            Assert.Equal(2, sync.LiveTrailPointCount);

            // Part B (MAJOR-1): StudioMainWindow with E1 cell + workpiece attached to PositionerFaceplate ->
            // failed load of anomalous 6R package inside SetRobotState must NOT silently detach workpiece from E1!
            var win = new StudioMainWindow();
            try
            {
                win.ConfigureRobotPackagesDirectory(dir, "e1_cell.yaml");
                Assert.Contains(win.DiscoveredRobotPackages, p => p.FileName == "giant.yaml");
                win.OlpWorkflow.LoadWorkpieceStl(dir, "part.stl", new RigidTransform3d(Mat3d.Identity, new Vec3d(1200, 0, 620)));
                Assert.True(win.SetWorkpieceAttachmentFromUi(WorkpieceAttachmentFrame.PositionerFaceplate));
                Assert.Equal(WorkpieceAttachmentFrame.PositionerFaceplate, win.OlpWorkflow.WorkpieceAttachmentMode);
                var wpPoseBefore = win.OlpWorkflow.WorkpiecePoseBase;

                var exB = Assert.Throws<InvalidDataException>(() => win.SelectRobotPackageByFileName("giant.yaml", syncDaemon: false));
                Assert.Contains("Invalid FK rigid transform", exB.Message, StringComparison.Ordinal);
                Assert.Equal("yaskawa_ma2010_e1_cell", win.DigitalTwinSync.ActiveRobotModel!.Name);
                Assert.Equal(WorkpieceAttachmentFrame.PositionerFaceplate, win.OlpWorkflow.WorkpieceAttachmentMode);
                Assert.True((win.OlpWorkflow.WorkpiecePoseBase.P - wpPoseBefore.P).Length < 1e-9);

                // Verify subsequent E1 telemetry tick still rotates the attached workpiece off-axis (> 100 mm displacement)
                double[] qRot = [0, 0, 0, 0, 0, 0, Math.PI / 2.0];
                var jpRot = new JointPositionsDto(qRot[..6], new double[6], "torch_1", "base", [0, 0, 0], [0, 0, 0], 7, 6, 0, [.. qRot, 0, 0, 0, 0], new double[11]);
                var tRot = new TelemetrySnapshotV11(IpcCodec.SchemaV11, 3, 300, 300, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.Auto, st, null, io, jpRot, ws, null, null, null, false);
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(in tRot));
                Assert.True(win.Viewport.TryGetNodeTransform("cad:workpiece", out var wpRotTf));
                Assert.True((wpRotTf.P - wpPoseBefore.P).Length > 100.0, "Workpiece must actually rotate with E1 faceplate after failed 6R load");
                Assert.True((wpRotTf.P - win.OlpWorkflow.WorkpiecePoseBase.P).Length < 1e-6);
            }
            finally { win.Close(); }
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }
}
