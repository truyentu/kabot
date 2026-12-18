using System.Numerics;
using System.Text;
using Avalonia;
using Avalonia.Headless.XUnit;
using Avalonia.Media;
using Avalonia.Rendering;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Olp;
using RobotHmi.Studio.Shell;
using RobotHmi.Scene3D.Avalonia;
using Xunit;

namespace RobotHmi.Studio.Tests;

// Share StudioOlpShellTests implicit collection to avoid spawning an extra parallel Avalonia ThreadPool worker at t=0s.
[Collection("Test collection for RobotHmi.Studio.Tests.StudioOlpShellTests")]
public sealed class StudioViewportOverlayAndHudTests
{
    private const string Generic6AxisYaml =
        "name: generic_6axis_u2\n" +
        "kinematics:\n" +
        "  convention: standard_dh\n" +
        "  tcp_xyz_mm: [0.0, 0.0, 120.0]\n" +
        "  tcp_rpy_deg: [0.0, 0.0, 0.0]\n" +
        "  home_position_deg: [0.0, 20.0, 10.0, 0.0, 30.0, 0.0]\n" +
        "  joints:\n" +
        "    - name: j1\n      revolute: true\n      dh: {a_mm: 150.0, alpha_deg: -90.0, d_mm: 350.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j2\n      revolute: true\n      dh: {a_mm: 420.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: -90.0, sign: 1}\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j3\n      revolute: true\n      dh: {a_mm: 380.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -130.0, q_max_deg: 130.0}\n" +
        "    - name: j4\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: -90.0, d_mm: 140.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j5\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 110.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j6\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 85.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -360.0, q_max_deg: 360.0}\n";

    private static string MakeTempDir(string tag)
    {
        string dir = Path.Combine(Path.GetTempPath(), $"studio_u2_{tag}_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static byte[] BuildMiniBinaryStl()
    {
        byte[] buf = new byte[84 + 50];
        BitConverter.TryWriteBytes(buf.AsSpan(80, 4), 1u);
        BitConverter.TryWriteBytes(buf.AsSpan(84 + 8, 4), 1f);
        BitConverter.TryWriteBytes(buf.AsSpan(84 + 24, 4), 100f);
        BitConverter.TryWriteBytes(buf.AsSpan(84 + 40, 4), 80f);
        return buf;
    }

    private static TelemetrySnapshotV11 MakeTel(double[] q, FkResult3D fk, string weldState, bool dryRun, bool arcOn, long tsMs)
    {
        double[] q11 = new double[11]; Array.Copy(q, q11, 6);
        var st = new StatusSnapshotDto(true, true, 1.0, "TRAJECTORY_ACTIVE", "AUTO", "RUNNING", "job_u2", 1, 10, 10, 0);
        var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ALLOW", 0);
        var jp = new JointPositionsDto(
            q11[..6], new double[6], "torch_1", "base",
            [fk.WorldTcp.P.X, fk.WorldTcp.P.Y, fk.WorldTcp.P.Z],
            [fk.WorldTcpRpyRad.X, fk.WorldTcpRpyRad.Y, fk.WorldTcpRpyRad.Z],
            6, 6, (ushort)0, q11, new double[11]);
        var ws = new WeldStateSnapshotDto(
            true, true, "wps_u2", weldState, "NONE", "NONE", 0, 0,
            arcOn || dryRun, arcOn, arcOn, true, false, dryRun,
            true, "job_u2", "hash_u2", 1, 6000, 21.0, arcOn ? 185.0 : 0.0, 50.0, 0, 0, 0);
        return new TelemetrySnapshotV11(
            IpcCodec.SchemaV11, 1, (ulong)tsMs, tsMs,
            ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.Auto,
            st, null, io, jp, ws, null, null, null, false);
    }

    [AvaloniaFact]
    public void ViewCube_NormalCulling_CameraPresetAlignment_AndCustomHitTestPassThrough()
    {
        using var vp = new AvaloniaScene3DViewportControl();
        var overlay = new Scene3DViewportOverlayControl();
        overlay.Attach(vp);

        // 1) Perspective (ISO): TOP, FRT, RGT visible with NDotV > 0.28
        vp.SetCameraPreset(Scene3DCameraPreset.Perspective);
        var (rIso, uIso, fIso, _) = vp.GetOverlayCameraState(800, 600);
        var facesIso = Scene3DViewportOverlayControl.BuildViewCubeFaces(rIso, uIso, fIso, 752, 44, 23);
        Assert.Equal(3, facesIso.Count);
        Assert.Contains(facesIso, f => f.Label == "TOP" && f.Preset == Scene3DCameraPreset.TopXY && f.ShowLabel);
        Assert.Contains(facesIso, f => f.Label == "FRT" && f.Preset == Scene3DCameraPreset.FrontXZ && f.ShowLabel);
        Assert.Contains(facesIso, f => f.Label == "RGT" && f.Preset == Scene3DCameraPreset.SideYZ && f.ShowLabel);

        // 2) TopXY: TOP face dead-center (> 0.99); explicit grazing vector (nDotV=0.10 <= 0.28) MUST omit text (ShowLabel == false)
        vp.SetCameraPreset(Scene3DCameraPreset.TopXY);
        var (rTop, uTop, fTop, _) = vp.GetOverlayCameraState(800, 600);
        var facesTop = Scene3DViewportOverlayControl.BuildViewCubeFaces(rTop, uTop, fTop, 752, 44, 23);
        var topFace = Assert.Single(facesTop, f => f.Label == "TOP");
        Assert.True(topFace.NDotV > 0.99 && topFace.ShowLabel);
        var fGrazing = Vector3.Normalize(new Vector3(0.10f, 0f, -0.995f));
        var rGrazing = Vector3.Normalize(Vector3.Cross(fGrazing, Vector3.UnitY));
        var uGrazing = Vector3.Normalize(Vector3.Cross(rGrazing, fGrazing));
        var facesGrazing = Scene3DViewportOverlayControl.BuildViewCubeFaces(rGrazing, uGrazing, fGrazing, 752, 44, 23);
        Assert.Contains(facesGrazing, f => f.NDotV <= 0.28 && !f.ShowLabel);
        Assert.All(facesGrazing.Where(f => f.NDotV <= 0.28), g => Assert.False(g.ShowLabel));

        // 2b) IEEE-754 NaN / Infinity basis vectors fail closed to empty list
        Assert.Empty(Scene3DViewportOverlayControl.BuildViewCubeFaces(new Vector3(float.NaN, 0, 0), Vector3.UnitY, Vector3.UnitZ, 752, 44));
        Assert.Empty(Scene3DViewportOverlayControl.BuildViewCubeFaces(Vector3.UnitX, Vector3.UnitY, new Vector3(0, 0, float.PositiveInfinity), 752, 44));

        // 3) FrontXZ aligns FRT (> 0.99), SideYZ aligns RGT (> 0.99)
        vp.SetCameraPreset(Scene3DCameraPreset.FrontXZ);
        var (rFrt, uFrt, fFrt, _) = vp.GetOverlayCameraState(800, 600);
        Assert.Contains(Scene3DViewportOverlayControl.BuildViewCubeFaces(rFrt, uFrt, fFrt, 752, 44, 23),
            f => f.Label == "FRT" && f.NDotV > 0.99 && f.ShowLabel);

        vp.SetCameraPreset(Scene3DCameraPreset.SideYZ);
        var (rSide, uSide, fSide, _) = vp.GetOverlayCameraState(800, 600);
        Assert.Contains(Scene3DViewportOverlayControl.BuildViewCubeFaces(rSide, uSide, fSide, 752, 44, 23),
            f => f.Label == "RGT" && f.NDotV > 0.99 && f.ShowLabel);

        // 4) Interactive hit-test returns true on ViewCube face & false outside (pass-through to 3D Orbit/Pan/Zoom)
        vp.SetCameraPreset(Scene3DCameraPreset.Perspective);
        overlay.RebuildLayoutForTest(800, 600);
        var topIso = Assert.Single(overlay.LastViewCubeFaces, f => f.Label == "TOP");
        var topCenter = new Point(topIso.Polygon.Average(p => p.X), topIso.Polygon.Average(p => p.Y));

        Assert.True(((ICustomHitTest)overlay).HitTest(topCenter));
        Assert.True(overlay.TryHitViewCube(topCenter, out var hitPreset));
        Assert.Equal(Scene3DCameraPreset.TopXY, hitPreset);

        // Far outside ViewCube -> MUST return false so pointer events pass through to OpenGL control
        Assert.False(((ICustomHitTest)overlay).HitTest(new Point(200, 300)));
        Assert.False(overlay.TryHitViewCube(new Point(200, 300), out _));

        // Clicking ViewCube face updates camera preset & fires ViewCubePresetClicked
        Scene3DCameraPreset? clicked = null;
        overlay.ViewCubePresetClicked += p => clicked = p;
        Assert.True(overlay.InvokeViewCubeClickForTest(topCenter));
        Assert.Equal(Scene3DCameraPreset.TopXY, clicked);
        Assert.Equal(Scene3DCameraPreset.TopXY, vp.CameraPreset);

        // ShowViewCube = false clears hit faces and disables hit-testing
        overlay.ShowViewCube = false;
        Assert.Empty(overlay.LastViewCubeFaces);
        Assert.False(((ICustomHitTest)overlay).HitTest(topCenter));
        Assert.False(overlay.TryHitViewCube(topCenter, out _));
        overlay.ShowViewCube = true;

        // Non-finite / tiny bounds fail closed without throwing
        overlay.RebuildLayoutForTest(double.NaN, 0);
        Assert.Empty(overlay.LastViewCubeFaces);
        overlay.Detach();
    }

    [Fact]
    public void PlaceLabelsWithoutOverlap_GuaranteesZeroAabbCollision_AndAvoidsViewCubeCorner()
    {
        var candidates = new List<(Point Anchor, string Text, Color Color, string NodeId)>();
        for (int i = 0; i < 8; i++)
            candidates.Add((new Point(320, 240), $"SEAM_{i:D2}", Colors.Orange, $"seam:{i}"));
        // Add candidate directly inside top-right ViewCube zone + one non-finite candidate
        candidates.Add((new Point(760, 40), "TOP_CORNER", Colors.Cyan, "corner"));
        candidates.Add((new Point(double.NaN, 100), "BAD_NAN", Colors.Red, "nan"));

        var placed = Scene3DViewportOverlayControl.PlaceLabelsWithoutOverlap(candidates, 800, 600, reserveViewCube: true);
        Assert.Equal(9, placed.Count); // 8 + corner; NaN skipped fail-closed

        var viewCubeZone = new Rect(800 - 96, 0, 96, 92);
        for (int i = 0; i < placed.Count; i++)
        {
            var b = placed[i].Bounds;
            Assert.True(b.Left >= 0 && b.Top >= 0 && b.Right <= 800 && b.Bottom <= 600, $"Label out of bounds: {b}");
            Assert.False(b.Intersects(viewCubeZone), $"Label '{placed[i].Text}' overlapped ViewCube zone {viewCubeZone}: {b}");
            for (int j = i + 1; j < placed.Count; j++)
                Assert.False(b.Intersects(placed[j].Bounds), $"Labels '{placed[i].Text}' and '{placed[j].Text}' overlapped!");
        }

        // Null candidates guard + narrow/crowded viewport still guarantees 0-px overlap & ViewCube exclusion
        Assert.Throws<ArgumentNullException>(() => Scene3DViewportOverlayControl.PlaceLabelsWithoutOverlap(null!, 800, 600));
        var crowded = Enumerable.Range(0, 8).Select(i => (new Point(110, 30), $"CROWD_{i}", Colors.Yellow, $"c:{i}")).ToList();
        var narrowPlaced = Scene3DViewportOverlayControl.PlaceLabelsWithoutOverlap(crowded, 140, 120, reserveViewCube: true);
        var narrowVc = new Rect(140 - 96, 0, 96, 92);
        for (int i = 0; i < narrowPlaced.Count; i++)
        {
            Assert.False(narrowPlaced[i].Bounds.Intersects(narrowVc));
            for (int j = i + 1; j < narrowPlaced.Count; j++)
                Assert.False(narrowPlaced[i].Bounds.Intersects(narrowPlaced[j].Bounds));
        }
    }

    [AvaloniaFact]
    public void ViewportAdapter_LabelAnchorsAndViewChanged_RespectLayerVisibility()
    {
        string dir = MakeTempDir("anchors");
        try
        {
            File.WriteAllText(Path.Combine(dir, "e2.yaml"), Generic6AxisYaml, Encoding.UTF8);
            File.WriteAllBytes(Path.Combine(dir, "part.stl"), BuildMiniBinaryStl());

            var sb = new Scene3DFrameBuilder();
            var lk = new object();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sb, lk, vp);
            var olp = new CadToSeamOlpWorkflow(sb, vp, lk);

            int viewChangedCount = 0;
            vp.ViewChanged += (_, _) => viewChangedCount++;

            _ = twin.LoadRobotPackage(dir, "e2.yaml");
            _ = olp.LoadWorkpieceStl(dir, "part.stl", RigidTransform3d.FromXyzRpy(new Vec3d(600, 0, 100), Vec3d.Zero), "cad_workpiece");
            lock (lk)
            {
                sb.AddObb(new SceneObb3D("z_vio_b", "WorkspaceZone", "VIOLATION", new Vec3d(420, 0, 200), new Vec3d(50, 50, 50), Mat3d.Identity, true));
                sb.AddObb(new SceneObb3D("z_vio_a", "WorkspaceZone", "VIOLATION", new Vec3d(400, 0, 200), new Vec3d(50, 50, 50), Mat3d.Identity, true));
                sb.AddWeldSeamTrail(new WeldSeamTrail3D("cad_s1", "base", [new Vec3d(500, 0, 120), new Vec3d(620, 0, 120)], false, null));
                sb.AddWeldSeamTrail(new WeldSeamTrail3D(DigitalTwinSilSyncService.LiveTcpTrailSeamId, "base", [new Vec3d(100, 0, 300), new Vec3d(150, 0, 300)], true, "arc_on"));
                var snap = sb.BuildDiffSnapshot(99, 1000);
                vp.SyncSceneGraph(in snap);
            }
            Assert.True(viewChangedCount >= 2);

            var anchors = vp.GetLabelAnchorsSnapshot();
            Assert.Contains(anchors, a => a.Text == "TCP");
            Assert.Contains(anchors, a => a.Text == "Workpiece");
            var vioLabels = anchors.Where(a => a.Text.StartsWith("VIOLATION:", StringComparison.Ordinal)).Select(a => a.NodeId).ToList();
            Assert.Equal(["obb:WorkspaceZone:z_vio_a", "obb:WorkspaceZone:z_vio_b"], vioLabels);
            Assert.Contains(anchors, a => a.Text == "cad_s1");
            Assert.DoesNotContain(anchors, a => a.Text == DigitalTwinSilSyncService.LiveTcpTrailSeamId);

            int beforeCam = viewChangedCount;
            vp.SetCameraPreset(Scene3DCameraPreset.TopXY);
            vp.OrbitByPixels(15, 5);
            vp.ZoomByWheel(1.0);
            Assert.True(viewChangedCount >= beforeCam + 3);

            vp.ShowZones = false;
            Assert.DoesNotContain(vp.GetLabelAnchorsSnapshot(), a => a.Text.Contains("VIOLATION", StringComparison.Ordinal));
            vp.ShowCad = false;
            Assert.DoesNotContain(vp.GetLabelAnchorsSnapshot(), a => a.Text == "Workpiece");
            vp.ShowFrames = false;
            Assert.DoesNotContain(vp.GetLabelAnchorsSnapshot(), a => a.Text == "TCP");
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void StudioMainWindow_LayerChips_TrailCycleClear_AndPoseHudFailClosed()
    {
        string dir = MakeTempDir("win_hud");
        try
        {
            File.WriteAllText(Path.Combine(dir, "e2.yaml"), Generic6AxisYaml, Encoding.UTF8);
            var win = new StudioMainWindow();
            try
            {
                var model = win.DigitalTwinSync.LoadRobotPackage(dir, "e2.yaml");
                Assert.NotNull(win.ViewportOverlay);
                Assert.Contains("DISCONNECTED", win.DisplayedPoseHud);

                // 1) All 7/7 layer toggle chips wire 1:1 to Viewport.Show*
                var checks = new (string Key, Func<bool> Getter)[]
                {
                    ("Robot", () => win.Viewport.ShowRobot), ("CAD", () => win.Viewport.ShowCad), ("Zones", () => win.Viewport.ShowZones),
                    ("Path", () => win.Viewport.ShowPath), ("Env", () => win.Viewport.ShowEnvelope), ("Frames", () => win.Viewport.ShowFrames), ("Grid", () => win.Viewport.ShowFloorGrid)
                };
                foreach (var (key, getter) in checks)
                {
                    Assert.True(win.LayerToggleChips.ContainsKey(key), $"Missing layer chip '{key}'");
                    win.LayerToggleChips[key].IsChecked = false; Assert.False(getter(), $"Chip '{key}' failed to disable layer.");
                    win.LayerToggleChips[key].IsChecked = true; Assert.True(getter(), $"Chip '{key}' failed to re-enable layer.");
                }

                // 1b) Pre-configured viewport state initializes chips & trail button label accurately + no-robot base-frame fallback
                using var preVp = new AvaloniaScene3DViewportControl { ShowCad = false, TrailColorMode = Scene3DTrailColorMode.SpeedHeatmap };
                var preWin = new StudioMainWindow(viewport: preVp);
                try
                {
                    Assert.False(preWin.LayerToggleChips["CAD"].IsChecked);
                    Assert.Equal("SPEED", preWin.DisplayedTrailModeLabel);
                    var noRobotBase = MakeTel([0, 0, 0, 0, 0, 0], NdofKinematics3D.ComputeFk(model, [0, 0, 0, 0, 0, 0]), "IDLE", false, false, 10);
                    preWin.RefreshPoseHudForTelemetry(in noRobotBase);
                    Dispatcher.UIThread.RunJobs();
                    Assert.Contains("mm", preWin.DisplayedPoseHud);
                    var noRobotWorld = noRobotBase with { JointPositions = noRobotBase.JointPositions! with { FrameId = "world" } };
                    preWin.RefreshPoseHudForTelemetry(in noRobotWorld);
                    Dispatcher.UIThread.RunJobs();
                    Assert.Contains("TCP: ---", preWin.DisplayedPoseHud);
                }
                finally { preWin.Close(); }

                // 2) Trail mode cycle button STATE -> PATH -> SPEED -> OFF -> STATE
                Assert.Equal(Scene3DTrailColorMode.ProcessState, win.Viewport.TrailColorMode);
                Assert.Equal("STATE", win.DisplayedTrailModeLabel);
                win.CycleTrailColorMode(); Assert.Equal(Scene3DTrailColorMode.MutedPath, win.Viewport.TrailColorMode); Assert.Equal("PATH", win.DisplayedTrailModeLabel);
                win.CycleTrailColorMode(); Assert.Equal(Scene3DTrailColorMode.SpeedHeatmap, win.Viewport.TrailColorMode); Assert.Equal("SPEED", win.DisplayedTrailModeLabel);
                win.CycleTrailColorMode(); Assert.Equal(Scene3DTrailColorMode.Off, win.Viewport.TrailColorMode); Assert.Equal("OFF", win.DisplayedTrailModeLabel);
                win.CycleTrailColorMode(); Assert.Equal(Scene3DTrailColorMode.ProcessState, win.Viewport.TrailColorMode);

                // 3) Fail-closed before first live FK: UNCONFIGURED must show TCP: --- (never homeFk!)
                var unconf = new TelemetrySnapshotV11(
                    IpcCodec.SchemaV11, 1, 50, 50, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.ManualT1,
                    new StatusSnapshotDto(false, false, 1.0, "IDLE", "MANUAL_T1", "IDLE", "", 0, 0, 0, 0),
                    null, null, null, null, null, null, null, false);
                Assert.False(win.DigitalTwinSync.ApplyTelemetry(unconf));
                win.RefreshPoseHudForTelemetry(in unconf);
                Dispatcher.UIThread.RunJobs();
                Assert.Contains("TCP: ---", win.DisplayedPoseHud);
                Assert.Contains("UNCONFIGURED", win.DisplayedPoseHud);

                // 4) Live telemetry updates Pose HUD + Clear button clears live trail
                double[] q0 = [0.0, 0.25, 0.10, 0.0, 0.30, 0.0], q1 = [0.15, 0.30, 0.15, 0.0, 0.35, 0.0];
                var fk0 = NdofKinematics3D.ComputeFk(model, q0);
                var fk1 = NdofKinematics3D.ComputeFk(model, q1);
                var s0 = MakeTel(q0, fk0, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 100);
                var s1 = MakeTel(q1, fk1, "ARC_ACTIVE", dryRun: false, arcOn: true, tsMs: 160);
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(s0));
                win.RefreshPoseHudForTelemetry(in s0);
                Dispatcher.UIThread.RunJobs();
                Assert.Contains("DRY-RUN", win.DisplayedPoseHud);
                Assert.Contains("AUTO", win.DisplayedPoseHud);
                Assert.Contains("mm", win.DisplayedPoseHud);

                Assert.True(win.DigitalTwinSync.ApplyTelemetry(s1));
                win.RefreshPoseHudForTelemetry(in s1);
                Dispatcher.UIThread.RunJobs();
                Assert.Contains("ARC ON", win.DisplayedPoseHud);

                // 4b) DOF_MISMATCH and INVALID_JOINTS must fail closed to TCP: --- (never stale LastFk!)
                var dofBad = s1 with { JointPositions = s1.JointPositions! with { ActiveJoints = 4, ArmDof = 4 } };
                Assert.False(win.DigitalTwinSync.ApplyTelemetry(dofBad));
                win.RefreshPoseHudForTelemetry(in dofBad);
                Dispatcher.UIThread.RunJobs();
                Assert.Contains("TCP: ---", win.DisplayedPoseHud);
                Assert.Contains("DOF_MISMATCH", win.DisplayedPoseHud);

                double[] nanQ = [double.NaN, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
                var nanBad = s1 with { JointPositions = s1.JointPositions! with { Q11 = nanQ, QRad = nanQ[..6] } };
                Assert.False(win.DigitalTwinSync.ApplyTelemetry(nanBad));
                win.RefreshPoseHudForTelemetry(in nanBad);
                Dispatcher.UIThread.RunJobs();
                Assert.Contains("TCP: ---", win.DisplayedPoseHud);
                Assert.Contains("INVALID_JOINTS", win.DisplayedPoseHud);

                // 4c) StaleTelemetry fails closed to TCP: ---
                var stale = s1 with { Freshness = ConnectionFreshnessState.StaleTelemetry };
                win.RefreshPoseHudForTelemetry(in stale);
                Dispatcher.UIThread.RunJobs();
                Assert.Contains("TCP: ---", win.DisplayedPoseHud);
                Assert.Contains("STALE", win.DisplayedPoseHud);

                // Restore valid live state, clear trail, then verify F058 cross-thread race:
                // queued background live HUD post MUST NOT overwrite synchronous UI DetachDaemonSession()!
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(s1));
                win.ClearLiveTrailFromUi();
                Assert.Equal(0, win.DigitalTwinSync.LiveTrailPointCount);

                var bg = new Thread(() => win.RefreshPoseHudForTelemetry(in s1)) { IsBackground = true };
                bg.Start();
                Assert.True(bg.Join(2000));
                win.DetachDaemonSession();
                Dispatcher.UIThread.RunJobs();
                Assert.Contains("DISCONNECTED", win.DisplayedPoseHud);
                Assert.Contains("TCP: ---", win.DisplayedPoseHud);
                Assert.DoesNotContain("ARC ON", win.DisplayedPoseHud);
            }
            finally { win.Close(); }
            // Post-close UI helper calls are safe no-ops
            win.CycleTrailColorMode();
            win.ClearLiveTrailFromUi();
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [Fact]
    public void Program_HeadlessSmoke_MalformedArgs_ReturnsExitCode2_ClosesC02SilU1Debt01No1()
    {
        Assert.Equal(0, Program.Main(["--headless-smoke"]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep="]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--pub"]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep=tcp://127.0.0.1:5555"]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep=tcp://127.0.0.1:5555", "--pub=tcp://127.0.0.1:5556", "--rep="]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep=tcp://127.0.0.1:1", "--rep=tcp://127.0.0.1:2", "--pub=tcp://127.0.0.1:3"]));
    }
}
