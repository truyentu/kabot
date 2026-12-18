using System.Numerics;
using System.Text;
using Avalonia;
using Avalonia.Headless.XUnit;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Olp;
using RobotHmi.Studio.Shell;
using RobotHmi.Scene3D.Avalonia;
using Xunit;

namespace RobotHmi.Studio.Tests;

// Share the implicit xUnit collection of StudioOlpShellTests so adding this AvaloniaHeadless class does not spawn
// an extra blocking ThreadPool worker at t=0s against concurrent ZmtpMockServer loopback tests (HMI-SDK-011-DEBT-01 #7).
[Collection("Test collection for RobotHmi.Studio.Tests.StudioOlpShellTests")]
public sealed class StudioViewport3DUpgradeTests
{
    private const string Generic6AxisYaml =
        "name: generic_6axis_v3d\n" +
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

    private const string Generic9DofPositionerYaml =
        "name: generic_9dof_cell\n" +
        "kinematics:\n" +
        "  convention: urdf_ndof\n" +
        "  tcp_xyz_mm: [0.0, 0.0, 120.0]\n" +
        "  tcp_rpy_deg: [0.0, 0.0, 0.0]\n" +
        "  urdf:\n" +
        "    flange_xyz_mm: [40.0, 0.0, 0.0]\n" +
        "    flange_rpy_deg: [0.0, 0.0, 0.0]\n" +
        "  joints:\n" +
        "    - name: j1\n      type: revolute\n      origin_xyz_mm: [0, 0, 260]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [0, 0, 1]\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j2\n      type: revolute\n      origin_xyz_mm: [80, 0, 160]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [0, 1, 0]\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j3\n      type: revolute\n      origin_xyz_mm: [0, 0, 400]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [0, 1, 0]\n      limits: {q_min_deg: -130.0, q_max_deg: 130.0}\n" +
        "    - name: j4\n      type: revolute\n      origin_xyz_mm: [320, 0, 0]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [1, 0, 0]\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j5\n      type: revolute\n      origin_xyz_mm: [120, 0, 0]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [0, 1, 0]\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j6\n      type: revolute\n      origin_xyz_mm: [80, 0, 0]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [1, 0, 0]\n      limits: {q_min_deg: -360.0, q_max_deg: 360.0}\n" +
        "external_axes:\n" +
        "  base_xyz_mm: [900, 0, 0]\n" +
        "  base_rpy_deg: [0, 0, 0]\n" +
        "  faceplate_xyz_mm: [0, 0, 40]\n" +
        "  faceplate_rpy_deg: [0, 0, 0]\n" +
        "  joints:\n" +
        "    - name: e1_track\n      type: prismatic\n      role: track\n      origin_xyz_mm: [0, 200, 0]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [1, 0, 0]\n      limits: {q_min_mm: -1000.0, q_max_mm: 1000.0}\n" +
        "    - name: p1_tilt\n      type: revolute\n      role: positioner\n      origin_xyz_mm: [0, 0, 450]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [0, 1, 0]\n      limits: {q_min_deg: -90.0, q_max_deg: 90.0}\n" +
        "    - name: p2_rot\n      type: revolute\n      role: positioner\n      origin_xyz_mm: [0, 0, 120]\n      origin_rpy_deg: [0, 0, 0]\n      axis: [0, 0, 1]\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n";

    private static string MakeTempDir(string tag)
    {
        string dir = Path.Combine(Path.GetTempPath(), $"studio_v3d_{tag}_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static byte[] BuildUnitQuadBinaryStl()
    {
        // Two coplanar +Z triangles covering [0..120] x [0..80] at z = 0
        byte[] buf = new byte[84 + 50 * 2];
        Encoding.ASCII.GetBytes("cleanroom_v3d_stl").CopyTo(buf, 0);
        BitConverter.TryWriteBytes(buf.AsSpan(80, 4), 2u);
        void WriteTri(int idx, Vector3 a, Vector3 b, Vector3 c)
        {
            int o = 84 + idx * 50;
            BitConverter.TryWriteBytes(buf.AsSpan(o + 0, 4), 0f);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 4, 4), 0f);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 8, 4), 1f);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 12, 4), a.X);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 16, 4), a.Y);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 20, 4), a.Z);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 24, 4), b.X);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 28, 4), b.Y);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 32, 4), b.Z);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 36, 4), c.X);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 40, 4), c.Y);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 44, 4), c.Z);
        }
        WriteTri(0, new(0, 0, 0), new(120, 0, 0), new(0, 80, 0));
        WriteTri(1, new(120, 0, 0), new(120, 80, 0), new(0, 80, 0));
        return buf;
    }

    private static TelemetrySnapshotV11 MakeTel(double[] q, FkResult3D fk, string weldState, bool dryRun, bool arcOn, long tsMs)
    {
        double[] q11 = new double[11];
        Array.Copy(q, q11, Math.Min(q.Length, 11));
        var st = new StatusSnapshotDto(true, true, 1.0, "TRAJECTORY_ACTIVE", "AUTO", "RUNNING", "job_v3d", 1, 10, 10, 0);
        var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ALLOW", 0);
        var jp = new JointPositionsDto(
            q11[..6], new double[6], "torch_1", "base",
            [fk.WorldTcp.P.X, fk.WorldTcp.P.Y, fk.WorldTcp.P.Z],
            [fk.WorldTcpRpyRad.X, fk.WorldTcpRpyRad.Y, fk.WorldTcpRpyRad.Z],
            q.Length, Math.Min(6, q.Length), (ushort)0, q11, new double[11]);
        var ws = new WeldStateSnapshotDto(
            Configured: true, RecipeConfigured: true, RecipeId: "wps_v3d", WeldState: weldState, FaultCode: "NONE",
            WeavePattern: "NONE", WeaveAmplitudeMm: 0, WeaveWavelengthMm: 0,
            ArcCmd: arcOn || dryRun, ArcOn: arcOn, GasValveCmd: arcOn, GasPressureOk: true, PowerSourceFault: false, DryRun: dryRun,
            HasWeldJob: true, JobId: "job_v3d", ProvenanceHash: "hash_v3d", LastFeedbackTsNs: 1,
            RequestedWireFeedMmMin: 6000, RequestedVoltageV: 21.0, RequestedCurrentA: arcOn ? 185.0 : 0.0, RequestedTravelSpeedMmS: 50.0,
            MeasuredWireFeedMmMin: 0, MeasuredVoltageV: 0, MeasuredCurrentA: 0);
        return new TelemetrySnapshotV11(
            IpcCodec.SchemaV11, 1, (ulong)tsMs, tsMs,
            ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.Auto,
            st, null, io, jp, ws, null, null, null, false);
    }

    [Fact]
    public void CameraRig_OrbitPanZoom_SixPresets_AndFailClosedNonFiniteInputs()
    {
        var rig = new Scene3DCameraRig();
        float yaw0 = rig.YawRad, pitch0 = rig.PitchRad, dist0 = rig.DistanceMm;
        Vector3 tgt0 = rig.TargetMm;

        // Orbit changes yaw & pitch and clamps pitch inside [-1.52, 1.52]
        rig.OrbitByPixels(100, 50);
        Assert.NotEqual(yaw0, rig.YawRad);
        Assert.True(rig.PitchRad > pitch0);
        rig.OrbitByPixels(0, 10_000);
        Assert.InRange(rig.PitchRad, -1.52f, 1.52f);
        rig.OrbitByPixels(0, -10_000);
        Assert.InRange(rig.PitchRad, -1.52f, 1.52f);

        // Pan shifts target perpendicular to view ray
        rig.ApplyPreset(Scene3DCameraPreset.Perspective);
        rig.PanByPixels(80, -40, 600);
        Assert.NotEqual(tgt0, rig.TargetMm);

        // Wheel zoom clamps inside [MinDistanceMm, MaxDistanceMm]
        rig.ZoomByWheel(2.0);
        Assert.True(rig.DistanceMm < dist0);
        rig.ZoomByWheel(500.0);
        Assert.True(rig.DistanceMm >= Scene3DCameraRig.MinDistanceMm);
        rig.ZoomByWheel(-500.0);
        Assert.True(rig.DistanceMm <= Scene3DCameraRig.MaxDistanceMm);

        // Non-finite inputs must be ignored fail-closed
        float safeYaw = rig.YawRad, safePitch = rig.PitchRad, safeDist = rig.DistanceMm;
        Vector3 safeTgt = rig.TargetMm;
        rig.OrbitByPixels(double.NaN, double.PositiveInfinity);
        rig.PanByPixels(double.NegativeInfinity, double.NaN, 0);
        rig.ZoomByWheel(double.NaN);
        Assert.Equal(safeYaw, rig.YawRad);
        Assert.Equal(safePitch, rig.PitchRad);
        Assert.Equal(safeDist, rig.DistanceMm);
        Assert.Equal(safeTgt, rig.TargetMm);

        // TCP & Fit presets target exact coordinates and project target to screen center
        var tcpPos = new Vec3d(620.0, -140.0, 410.0);
        rig.ApplyPreset(Scene3DCameraPreset.Tcp, tcpPosMm: tcpPos);
        Assert.Equal(Scene3DCameraPreset.Tcp, rig.Preset);
        Assert.True(Vector3.Distance(rig.TargetMm, tcpPos.ToVector3()) < 1e-3f);
        var vp = rig.ComputeViewProj(800, 600);
        Assert.True(rig.ProjectToScreen(tcpPos, vp, 800, 600, out var screenPt));
        Assert.InRange(screenPt.X, 398.0, 402.0);
        Assert.InRange(screenPt.Y, 298.0, 302.0);

        rig.FitBounds(new Vec3d(-200, -300, 0), new Vec3d(1200, 300, 900));
        Assert.Equal(Scene3DCameraPreset.Fit, rig.Preset);
        Assert.True(Vector3.Distance(rig.TargetMm, new Vector3(500f, 0f, 450f)) < 1e-3f);
        Assert.InRange(rig.DistanceMm, 1200f, 5000f);

        // Direct NaN / out-of-bounds property injection must self-heal across Orbit/Pan/Zoom/BuildWorldPickRay
        rig.YawRad = float.NaN;
        rig.PitchRad = float.PositiveInfinity;
        rig.DistanceMm = float.NaN;
        rig.TargetMm = new Vector3(102_600f, float.NaN, 0f);
        rig.OrbitByPixels(10, 5);
        rig.PanByPixels(10, 5, 600);
        rig.ZoomByWheel(1.0);
        Assert.True(float.IsFinite(rig.YawRad) && float.IsFinite(rig.PitchRad) && float.IsFinite(rig.DistanceMm));
        Assert.True(float.IsFinite(rig.TargetMm.X) && float.IsFinite(rig.TargetMm.Y) && float.IsFinite(rig.TargetMm.Z));
        var (roBad, rdBad) = rig.BuildWorldPickRay(double.NaN, 100, 800, 600);
        Assert.True(roBad.IsFinite && rdBad.IsFinite);
    }

    [AvaloniaFact]
    public void BlinnPhongNormals_RotatedStlWorkpiece_AndUnlitLinesContract()
    {
        string dir = MakeTempDir("stl_normals");
        try
        {
            File.WriteAllBytes(Path.Combine(dir, "plate.stl"), BuildUnitQuadBinaryStl());
            using var vp = new AvaloniaScene3DViewportControl();
            var olp = new CadToSeamOlpWorkflow(viewport: vp);

            // Rotate +90 deg about Y so local +Z normal becomes world +X normal
            var rotY90 = RigidTransform3d.FromXyzRpy(new Vec3d(500, 0, 200), new Vec3d(0, Math.PI / 2.0, 0));
            _ = olp.LoadWorkpieceStl(dir, "plate.stl", rotY90, "plate_mesh");

            var (triBuf, lineBuf) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.Equal(10, AvaloniaScene3DViewportControl.VertexFloatStride);
            Assert.Equal(6 * 10, triBuf.Length); // 2 triangles = 6 vertices
            Assert.True(lineBuf.Length > 0);     // Floor grid + world triad + workpiece frame triad

            for (int v = 0; v < triBuf.Length; v += 10)
            {
                var n = new Vector3(triBuf[v + 4], triBuf[v + 5], triBuf[v + 6]);
                Assert.True(float.IsFinite(n.X) && float.IsFinite(n.Y) && float.IsFinite(n.Z));
                Assert.InRange(n.Length(), 0.999f, 1.001f);
                Assert.True(Vector3.Distance(n, Vector3.UnitX) < 1e-4f, $"Expected rotated world +X normal, got {n}");
            }

            // All line vertices must carry (0,0,0) unlit normal sentinel
            for (int v = 0; v < lineBuf.Length; v += 10)
            {
                Assert.Equal(0f, lineBuf[v + 4]);
                Assert.Equal(0f, lineBuf[v + 5]);
                Assert.Equal(0f, lineBuf[v + 6]);
            }

            // Blinn-Phong CPU evaluator must distinguish top-lit vs downward-facing normals without dead-black faces
            var baseCol = new Vector3(0.72f, 0.78f, 0.84f);
            var litTop = Scene3DProceduralMeshBuilder.EvaluateBlinnPhongShade(Vector3.UnitZ, baseCol);
            var litBottom = Scene3DProceduralMeshBuilder.EvaluateBlinnPhongShade(-Vector3.UnitZ, baseCol);
            Assert.True(litTop.X > litBottom.X && litBottom.X > 0.10f);
            Assert.InRange(litTop.X, 0f, 1f);
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void ProceduralIndustrialRobot_6RAnd9DofPositioner_EmitsLitGeometry_AndPreservesArmChain()
    {
        string dir = MakeTempDir("proc_robot");
        try
        {
            File.WriteAllText(Path.Combine(dir, "e2.yaml"), Generic6AxisYaml, Encoding.UTF8);
            File.WriteAllText(Path.Combine(dir, "cell9.yaml"), Generic9DofPositionerYaml, Encoding.UTF8);

            var sb = new Scene3DFrameBuilder();
            var lk = new object();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sb, lk, vp);

            _ = twin.LoadRobotPackage(dir, "e2.yaml");
            var chain6 = vp.GetRenderedRobotArmChain();
            Assert.Equal(9, chain6.Count); // base + 6 joints + flange + tcp

            var (tri6, _) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.True(vp.UsingProceduralRobotGeometry);
            Assert.True(vp.LastTriangleVertexCount >= 300, $"Expected procedural pedestal+cylinders+joints+torch mesh, got {vp.LastTriangleVertexCount} verts");
            for (int v = 0; v < tri6.Length; v += 10)
            {
                var n = new Vector3(tri6[v + 4], tri6[v + 5], tri6[v + 6]);
                Assert.InRange(n.Length(), 0.99f, 1.01f);
            }

            // Switch to 9-DOF (track + 6R + 2-axis positioner): adds procedural positioner platter/pedestal
            int tris6Count = vp.LastTriangleVertexCount;
            _ = twin.LoadRobotPackage(dir, "cell9.yaml");
            var (tri9, _) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.True(vp.LastTriangleVertexCount > tris6Count, "Expected extra procedural vertices for 9-DOF track + positioner.");
            Assert.True(tri9.Length == vp.LastTriangleVertexCount * 10);
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void AutoLoadCleanRoomLinkStl_RegistersValidStl_AndRejectsPathTraversalFailClosed()
    {
        string dir = MakeTempDir("link_stl");
        try
        {
            Directory.CreateDirectory(Path.Combine(dir, "links"));
            File.WriteAllBytes(Path.Combine(dir, "links", "j1_shell.stl"), BuildUnitQuadBinaryStl());
            File.WriteAllBytes(Path.Combine(dir, "outside.stl"), BuildUnitQuadBinaryStl());

            string goodYaml = Generic6AxisYaml.Replace(
                "    - name: j1\n",
                "    - name: j1\n      visual_mesh: links/j1_shell.stl\n");
            File.WriteAllText(Path.Combine(dir, "robot_good.yaml"), goodYaml, Encoding.UTF8);

            string badYaml = Generic6AxisYaml.Replace(
                "    - name: j1\n",
                "    - name: j1\n      visual_mesh: ../outside.stl\n");
            Directory.CreateDirectory(Path.Combine(dir, "pkg"));
            File.WriteAllText(Path.Combine(dir, "pkg", "robot_bad.yaml"), badYaml, Encoding.UTF8);

            using var vpGood = new AvaloniaScene3DViewportControl();
            var twinGood = new DigitalTwinSilSyncService(new Scene3DFrameBuilder(), new object(), vpGood);
            _ = twinGood.LoadRobotPackage(dir, "robot_good.yaml");
            Assert.Equal(1, twinGood.LoadedRobotLinkMeshCount);
            Assert.Equal("", twinGood.LastLinkMeshWarning);
            Assert.Equal(1, vpGood.RegisteredMeshCount);

            // Path traversal in visual_mesh must fail-closed (0 meshes registered, warning set, procedural fallback still renders)
            using var vpBad = new AvaloniaScene3DViewportControl();
            var twinBad = new DigitalTwinSilSyncService(new Scene3DFrameBuilder(), new object(), vpBad);
            _ = twinBad.LoadRobotPackage(Path.Combine(dir, "pkg"), "robot_bad.yaml");
            Assert.Equal(0, twinBad.LoadedRobotLinkMeshCount);
            Assert.Equal(0, vpBad.RegisteredMeshCount);
            Assert.False(string.IsNullOrEmpty(twinBad.LastLinkMeshWarning));
            _ = vpBad.RebuildSceneBuffersForTest(800, 600);
            Assert.True(vpBad.UsingProceduralRobotGeometry);
            Assert.True(vpBad.LastTriangleVertexCount >= 300);

            // Reloading a package with all 6 link STLs turns off procedural fallback, then switching back unregisters stale link meshes
            string fullStlYaml = Generic6AxisYaml;
            for (int j = 1; j <= 6; j++)
                fullStlYaml = fullStlYaml.Replace($"    - name: j{j}\n", $"    - name: j{j}\n      visual_mesh: links/j1_shell.stl\n");
            File.WriteAllText(Path.Combine(dir, "robot_full_stl.yaml"), fullStlYaml, Encoding.UTF8);
            File.WriteAllText(Path.Combine(dir, "robot_no_stl.yaml"), Generic6AxisYaml, Encoding.UTF8);

            _ = twinGood.LoadRobotPackage(dir, "robot_full_stl.yaml");
            _ = vpGood.RebuildSceneBuffersForTest(800, 600);
            Assert.False(vpGood.UsingProceduralRobotGeometry);
            Assert.Equal(6 * 6, vpGood.LastTriangleVertexCount); // 6 joints x 2 triangles x 3 verts

            _ = twinGood.LoadRobotPackage(dir, "robot_no_stl.yaml");
            Assert.Equal(0, twinGood.LoadedRobotLinkMeshCount);
            Assert.Equal(0, vpGood.RegisteredMeshCount); // Stale link meshes unregistered cleanly!
            _ = vpGood.RebuildSceneBuffersForTest(800, 600);
            Assert.True(vpGood.UsingProceduralRobotGeometry);
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void LiveTrailThreeState_ClosesDebt01No2_NoChainingCompletedToDryRun_AndSupportsSpeedHeatmap()
    {
        string dir = MakeTempDir("trail_3state");
        try
        {
            File.WriteAllText(Path.Combine(dir, "e2.yaml"), Generic6AxisYaml, Encoding.UTF8);
            var sb = new Scene3DFrameBuilder();
            var lk = new object();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sb, lk, vp);
            var model = twin.LoadRobotPackage(dir, "e2.yaml");

            double[] q0 = [0.00, 0.20, 0.10, 0.0, 0.30, 0.0];
            double[] q1 = [0.05, 0.22, 0.12, 0.0, 0.30, 0.0];
            double[] q2 = [0.25, 0.25, 0.15, 0.0, 0.30, 0.0];
            double[] q3 = [0.40, 0.30, 0.18, 0.0, 0.30, 0.0];
            var fk0 = NdofKinematics3D.ComputeFk(model, q0);
            var fk1 = NdofKinematics3D.ComputeFk(model, q1);
            var fk2 = NdofKinematics3D.ComputeFk(model, q2);
            var fk3 = NdofKinematics3D.ComputeFk(model, q3);

            // 1) ArcOn segment (2 points -> slow then fast)
            Assert.True(twin.ApplyTelemetry(MakeTel(q0, fk0, "ARC_ACTIVE", dryRun: false, arcOn: true, tsMs: 100)));
            Assert.True(twin.ApplyTelemetry(MakeTel(q1, fk1, "ARC_ACTIVE", dryRun: false, arcOn: true, tsMs: 600))); // slow (~500 ms)
            Assert.True(twin.ApplyTelemetry(MakeTel(q2, fk2, "ARC_ACTIVE", dryRun: false, arcOn: true, tsMs: 650))); // fast (50 ms)
            Assert.Equal(LiveTrailSegmentMode.ArcOn, twin.LiveTrailMode);
            Assert.Equal(3, twin.LiveTrailPointCount);

            // Verify SpeedHeatmap renders distinct colors vs Off suppresses trail lines
            vp.ShowFloorGrid = false;
            vp.ShowFrames = false;
            vp.ShowRobot = false;
            vp.TrailColorMode = Scene3DTrailColorMode.SpeedHeatmap;
            var (_, heatLines) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.Equal(4 * 10, heatLines.Length); // 2 segments = 4 line verts
            var colSlow = new Vector3(heatLines[7], heatLines[8], heatLines[9]);
            var colFast = new Vector3(heatLines[27], heatLines[28], heatLines[29]);
            Assert.True(Vector3.Distance(colSlow, colFast) > 0.10f, $"Expected SpeedHeatmap color shift, slow={colSlow}, fast={colFast}");

            vp.TrailColorMode = Scene3DTrailColorMode.MutedPath;
            var (_, mutedLines) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.Equal(4 * 10, mutedLines.Length);
            Assert.InRange(mutedLines[7], 0.35f, 0.37f);
            Assert.InRange(mutedLines[8], 0.63f, 0.65f);
            Assert.InRange(mutedLines[9], 0.76f, 0.78f);

            vp.TrailColorMode = Scene3DTrailColorMode.Off;
            var (_, offLines) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.Empty(offLines);

            // 2) Turn arc off -> Completed (preserves completed trail)
            Assert.True(twin.ApplyTelemetry(MakeTel(q2, fk2, "IDLE", dryRun: false, arcOn: false, tsMs: 700)));
            Assert.Equal(LiveTrailSegmentMode.Completed, twin.LiveTrailMode);
            Assert.Equal(3, twin.LiveTrailPointCount);
            Assert.Equal(1, vp.SyncedSeamCount);

            // 3) Start DryRun WITHOUT calling ClearLiveTrail -> MUST NOT chain onto old completed bead AND must clear old trail immediately at point 1!
            Assert.True(twin.ApplyTelemetry(MakeTel(q3, fk3, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 800)));
            Assert.Equal(LiveTrailSegmentMode.DryRun, twin.LiveTrailMode);
            Assert.Equal(1, twin.LiveTrailPointCount);
            Assert.Equal(0, vp.SyncedSeamCount); // MAJOR-3: zero stale ghost trail at point 1!

            // 4) Single-point aborted DryRun -> Idle cleans up to None (no stale 1-point chain on next DryRun)
            Assert.True(twin.ApplyTelemetry(MakeTel(q3, fk3, "IDLE", dryRun: false, arcOn: false, tsMs: 850)));
            Assert.Equal(LiveTrailSegmentMode.None, twin.LiveTrailMode);
            Assert.Equal(0, twin.LiveTrailPointCount);

            // 5) Direct ArcOn -> DryRun also drops stale red arc trail immediately at point 1 + ring buffer saturation with backward ts stays synced
            var smallTwin = new DigitalTwinSilSyncService(new Scene3DFrameBuilder(), new object(), vp, maxLiveTrailPoints: 16);
            var smModel = smallTwin.LoadRobotPackage(dir, "e2.yaml");
            for (int k = 0; k < 24; k++)
            {
                double[] qk = [k * 0.03, 0.20, 0.10, 0.0, 0.30, 0.0];
                var fkk = NdofKinematics3D.ComputeFk(smModel, qk);
                long ts = k == 10 ? 50 : 100 + k * 25; // inject backward timestamp at k=10
                Assert.True(smallTwin.ApplyTelemetry(MakeTel(qk, fkk, "ARC_ACTIVE", dryRun: false, arcOn: true, tsMs: ts)));
            }
            Assert.Equal(16, smallTwin.LiveTrailPointCount);
            Assert.Equal(1, vp.SyncedSeamCount);
            vp.TrailColorMode = Scene3DTrailColorMode.SpeedHeatmap;
            var (_, ringLines) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.Equal(15 * 2 * 10, ringLines.Length);
            for (int v = 0; v < ringLines.Length; v += 10)
                Assert.True(float.IsFinite(ringLines[v + 7]) && float.IsFinite(ringLines[v + 8]) && float.IsFinite(ringLines[v + 9]));
            Assert.True(smallTwin.ApplyTelemetry(MakeTel(q3, fk3, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 9000)));
            Assert.Equal(1, smallTwin.LiveTrailPointCount);
            Assert.Equal(0, vp.SyncedSeamCount);

            twin.ClearLiveTrail();
            Assert.Equal(LiveTrailSegmentMode.None, twin.LiveTrailMode);
            Assert.Equal(0, twin.LiveTrailPointCount);
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void LayerVisibilityToggles_FilterRenderingAndPicking_AndMainWindowExposesSixPresets()
    {
        string dir = MakeTempDir("layers_win");
        try
        {
            File.WriteAllText(Path.Combine(dir, "e2.yaml"), Generic6AxisYaml, Encoding.UTF8);
            File.WriteAllBytes(Path.Combine(dir, "plate.stl"), BuildUnitQuadBinaryStl());

            var win = new StudioMainWindow();
            try
            {
                _ = win.DigitalTwinSync.LoadRobotPackage(dir, "e2.yaml");
                _ = win.OlpWorkflow.LoadWorkpieceStl(dir, "plate.stl", RigidTransform3d.FromXyzRpy(new Vec3d(600, 0, 100), Vec3d.Zero), "plate_mesh");

                // All 6 camera presets work cleanly from StudioMainWindow.Viewport
                foreach (var p in new[] { Scene3DCameraPreset.Perspective, Scene3DCameraPreset.TopXY, Scene3DCameraPreset.FrontXZ, Scene3DCameraPreset.SideYZ, Scene3DCameraPreset.Tcp, Scene3DCameraPreset.Fit })
                {
                    win.Viewport.SetCameraPreset(p);
                    Assert.Equal(p, win.Viewport.CameraPreset);
                }

                var (allTris, allLines) = win.Viewport.RebuildSceneBuffersForTest(800, 600);
                Assert.True(allTris.Length > 60);
                Assert.True(allLines.Length > 0);

                // Pick hits workpiece before hiding CAD/Robot, then returns null at exact same pixel after hiding all layers
                win.Viewport.CameraTargetMm = new Vector3(600f, 0f, 100f);
                var hitBefore = win.Viewport.PickAtScreenPoint(400, 300, 800, 600);
                Assert.NotNull(hitBefore);

                // Hide robot + CAD -> 0 triangle vertices
                win.Viewport.ShowRobot = false;
                win.Viewport.ShowCad = false;
                var (noMeshTris, _) = win.Viewport.RebuildSceneBuffersForTest(800, 600);
                Assert.Empty(noMeshTris);

                // Hide grid + frames + zones + path + envelope -> 0 line vertices and 0 pick hits
                win.Viewport.ShowFloorGrid = false;
                win.Viewport.ShowFrames = false;
                win.Viewport.ShowZones = false;
                win.Viewport.ShowPath = false;
                win.Viewport.ShowEnvelope = false;
                var (_, noLines) = win.Viewport.RebuildSceneBuffersForTest(800, 600);
                Assert.Empty(noLines);
                Assert.Null(win.Viewport.PickAtScreenPoint(400, 300, 800, 600));
            }
            finally { win.Close(); }
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void LinkMeshNamespaceIsolation_CadWorkpieceKeyCollision_NeverOverwritesDeletesOrHijacksWorkpiece()
    {
        string dir = MakeTempDir("ns_iso");
        try
        {
            byte[] wpStl = BuildUnitQuadBinaryStl();
            File.WriteAllBytes(Path.Combine(dir, "workpiece.stl"), wpStl);
            string collideMissingYaml = Generic6AxisYaml.Replace("    - name: j1\n", "    - name: j1\n      visual_mesh: cad_workpiece\n");
            File.WriteAllText(Path.Combine(dir, "collide_missing.yaml"), collideMissingYaml, Encoding.UTF8);
            File.WriteAllText(Path.Combine(dir, "plain.yaml"), Generic6AxisYaml, Encoding.UTF8);

            var sb = new Scene3DFrameBuilder();
            var lk = new object();
            using var vp = new AvaloniaScene3DViewportControl();
            var olp = new CadToSeamOlpWorkflow(sb, vp, lk);
            var twin = new DigitalTwinSilSyncService(sb, lk, vp);

            // 1) Load workpiece under default meshKey "cad_workpiece"
            _ = olp.LoadWorkpieceStl(dir, "workpiece.stl", RigidTransform3d.Identity, "cad_workpiece");
            Assert.Equal(1, vp.RegisteredMeshCount);

            // 2) Robot declares visual_mesh: cad_workpiece (file missing -> LoadStl fails closed) -> MUST NOT hijack workpiece mesh!
            _ = twin.LoadRobotPackage(dir, "collide_missing.yaml");
            Assert.Equal(0, twin.LoadedRobotLinkMeshCount);
            Assert.False(string.IsNullOrEmpty(twin.LastLinkMeshWarning));
            vp.ShowRobot = true; vp.ShowCad = false;
            _ = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.True(vp.UsingProceduralRobotGeometry);

            // 3) Even if a real STL file named "cad_workpiece" exists in packagesRootDir, switching robots MUST preserve CadToSeamOlpWorkflow's workpiece mesh!
            File.WriteAllBytes(Path.Combine(dir, "cad_workpiece"), wpStl);
            _ = twin.LoadRobotPackage(dir, "collide_missing.yaml");
            Assert.Equal(1, twin.LoadedRobotLinkMeshCount);
            Assert.Equal(2, vp.RegisteredMeshCount); // 1 CAD mesh + 1 isolated robot link mesh

            _ = twin.LoadRobotPackage(dir, "plain.yaml");
            Assert.Equal(0, twin.LoadedRobotLinkMeshCount);
            Assert.Equal(1, vp.RegisteredMeshCount); // Workpiece CAD mesh STILL intact!
            vp.ShowRobot = false; vp.ShowCad = true;
            var (wpOnlyTris, _) = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.Equal(6 * 10, wpOnlyTris.Length); // Workpiece STL still renders cleanly!
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }
}
