using System.Numerics;
using System.Text;
using System.Text.Json.Nodes;
using Avalonia.Headless.XUnit;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Olp;
using RobotHmi.Studio.Shell;
using RobotHmi.Scene3D.Avalonia;
using Xunit;

namespace RobotHmi.Studio.Tests;

[Collection("Test collection for RobotHmi.Studio.Tests.StudioOlpShellTests")]
public sealed class StudioRealRobot3dAndE1WorkpieceTests
{
    private const string CellWithE1Yaml =
        "name: yaskawa_ma2010_e1_cell\n" +
        "kinematics:\n" +
        "  convention: urdf_ndof\n" +
        "  tcp_xyz_mm: [0, 0, 150]\n" +
        "  tcp_rpy_deg: [0, 0, 0]\n" +
        "  urdf:\n" +
        "    flange_xyz_mm: [100, 0, 0]\n" +
        "    flange_rpy_deg: [0, 90, 0]\n" +
        "  joints:\n" +
        "    - name: joint_1_s\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 505], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n      limits: {q_min_deg: -180, q_max_deg: 180}\n" +
        "    - name: joint_2_l\n      type: revolute\n      urdf: {origin_xyz_mm: [150, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}\n      limits: {q_min_deg: -105, q_max_deg: 155}\n" +
        "    - name: joint_3_u\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 760], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}\n      limits: {q_min_deg: -86, q_max_deg: 160}\n" +
        "    - name: joint_4_r\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 200], origin_rpy_deg: [0, 0, 0], axis: [-1, 0, 0], sign: 1}\n      limits: {q_min_deg: -150, q_max_deg: 150}\n" +
        "    - name: joint_5_b\n      type: revolute\n      home_deg: -45.0\n      urdf: {origin_xyz_mm: [1082, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}\n      limits: {q_min_deg: -135, q_max_deg: 90}\n" +
        "    - name: joint_6_t\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [-1, 0, 0], sign: 1}\n      limits: {q_min_deg: -210, q_max_deg: 210}\n" +
        "external_axes:\n" +
        "  base_xyz_mm: [1100, 0, 0]\n" +
        "  base_rpy_deg: [0, 0, 0]\n" +
        "  faceplate_xyz_mm: [0, 0, 120]\n" +
        "  faceplate_rpy_deg: [0, 0, 0]\n" +
        "  joints:\n" +
        "    - name: E1\n      type: rotary\n      role: positioner\n      urdf: {origin_xyz_mm: [0, 0, 450], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n      limits: {q_min_deg: -360, q_max_deg: 360}\n";

    private static string MakeTempDir(string tag)
    {
        string dir = Path.Combine(Path.GetTempPath(), $"studio_u3_{tag}_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static byte[] BuildTwoTriBinaryStl(float w = 80f, float h = 60f)
    {
        byte[] buf = new byte[84 + 50 * 2];
        Encoding.ASCII.GetBytes("u3_real_robot_stl").CopyTo(buf, 0);
        BitConverter.TryWriteBytes(buf.AsSpan(80, 4), 2u);
        void Tri(int i, Vector3 a, Vector3 b, Vector3 c)
        {
            int o = 84 + i * 50;
            BitConverter.TryWriteBytes(buf.AsSpan(o + 8, 4), 1f);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 12, 4), a.X); BitConverter.TryWriteBytes(buf.AsSpan(o + 16, 4), a.Y); BitConverter.TryWriteBytes(buf.AsSpan(o + 20, 4), a.Z);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 24, 4), b.X); BitConverter.TryWriteBytes(buf.AsSpan(o + 28, 4), b.Y); BitConverter.TryWriteBytes(buf.AsSpan(o + 32, 4), b.Z);
            BitConverter.TryWriteBytes(buf.AsSpan(o + 36, 4), c.X); BitConverter.TryWriteBytes(buf.AsSpan(o + 40, 4), c.Y); BitConverter.TryWriteBytes(buf.AsSpan(o + 44, 4), c.Z);
        }
        Tri(0, new(0, 0, 0), new(w, 0, 0), new(0, h, 0));
        Tri(1, new(w, 0, 0), new(w, h, 0), new(0, h, 0));
        return buf;
    }

    private static string BuildRealRobot6RYaml(string name, string folder, string[] linkNames, string[] jointNames, string j1Axis = "[0, 0, 1]", string? baseMeshOverride = null) =>
        $"name: {name}\nbase_mesh: {baseMeshOverride ?? $"meshes/{folder}/base_link.stl"}\nkinematics:\n  convention: urdf_ndof\n  family: serial_6r\n  tcp_xyz_mm: [0, 0, 150]\n  tcp_rpy_deg: [0, 0, 0]\n  urdf:\n    flange_xyz_mm: [100, 0, 0]\n    flange_rpy_deg: [0, 90, 0]\n  joints:\n" +
        $"    - name: {jointNames[0]}\n      type: revolute\n      home_deg: 0.0\n      visual_mesh: meshes/{folder}/{linkNames[0]}\n      urdf: {{origin_xyz_mm: [0, 0, 505], origin_rpy_deg: [0, 0, 0], axis: {j1Axis}, sign: 1}}\n      limits: {{q_min_deg: -180, q_max_deg: 180}}\n" +
        $"    - name: {jointNames[1]}\n      type: revolute\n      home_deg: 0.0\n      visual_mesh: meshes/{folder}/{linkNames[1]}\n      urdf: {{origin_xyz_mm: [150, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}}\n      limits: {{q_min_deg: -120, q_max_deg: 155}}\n" +
        $"    - name: {jointNames[2]}\n      type: revolute\n      home_deg: 0.0\n      visual_mesh: meshes/{folder}/{linkNames[2]}\n      urdf: {{origin_xyz_mm: [0, 0, 760], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}}\n      limits: {{q_min_deg: -86, q_max_deg: 160}}\n" +
        $"    - name: {jointNames[3]}\n      type: revolute\n      home_deg: 0.0\n      visual_mesh: meshes/{folder}/{linkNames[3]}\n      urdf: {{origin_xyz_mm: [0, 0, 200], origin_rpy_deg: [0, 0, 0], axis: [-1, 0, 0], sign: 1}}\n      limits: {{q_min_deg: -180, q_max_deg: 180}}\n" +
        $"    - name: {jointNames[4]}\n      type: revolute\n      home_deg: -45.0\n      visual_mesh: meshes/{folder}/{linkNames[4]}\n      urdf: {{origin_xyz_mm: [1000, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}}\n      limits: {{q_min_deg: -135, q_max_deg: 120}}\n" +
        $"    - name: {jointNames[5]}\n      type: revolute\n      home_deg: 0.0\n      visual_mesh: meshes/{folder}/{linkNames[5]}\n      urdf: {{origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [-1, 0, 0], sign: 1}}\n      limits: {{q_min_deg: -360, q_max_deg: 360}}\n";

    private static void WriteThreeRealRobotPackages(string dir)
    {
        var specs = new (string File, string Name, string Folder, string[] Links, string[] Joints, string J1Axis)[]
        {
            ("yaskawa_ma2010.yaml", "Yaskawa_MA2010", "yaskawa_ma2010",
                ["link_1_s.stl", "link_2_l.stl", "link_3_u.stl", "link_4_r.stl", "link_5_b.stl", "link_6_t.stl"],
                ["joint_1_s", "joint_2_l", "joint_3_u", "joint_4_r", "joint_5_b", "joint_6_t"], "[0, 0, 1]"),
            ("kuka_kr10r1420.yaml", "KUKA_KR10_R1420", "kuka_kr10r1420",
                ["link_1.stl", "link_2.stl", "link_3.stl", "link_4.stl", "link_5.stl", "link_6.stl"],
                ["joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"], "[0, 0, -1]"),
            ("yaskawa_gp110.yaml", "Yaskawa_GP110", "yaskawa_gp110",
                ["link_1_s.stl", "link_2_l.stl", "link_3_u.stl", "link_4_r.stl", "link_5_b.stl", "link_6_t.stl"],
                ["joint_1_s", "joint_2_l", "joint_3_u", "joint_4_r", "joint_5_b", "joint_6_t"], "[0, 0, 1]"),
        };
        byte[] stl = BuildTwoTriBinaryStl();
        foreach (var s in specs)
        {
            string mdir = Path.Combine(dir, "meshes", s.Folder);
            Directory.CreateDirectory(mdir);
            File.WriteAllBytes(Path.Combine(mdir, "base_link.stl"), stl);
            foreach (var l in s.Links) File.WriteAllBytes(Path.Combine(mdir, l), stl);
            File.WriteAllText(Path.Combine(dir, s.File), BuildRealRobot6RYaml(s.Name, s.Folder, s.Links, s.Joints, s.J1Axis), Encoding.UTF8);
        }
    }

    private static TelemetrySnapshotV11 MakeTel(double[] q, FkResult3D fk, long tsMs, int armDof = 6)
    {
        double[] q11 = new double[11];
        Array.Copy(q, q11, Math.Min(q.Length, 11));
        var st = new StatusSnapshotDto(true, true, 1.0, "IDLE", "MANUAL_T1", "EMPTY", "", 0, 0, 0, 0);
        var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ALLOW", 0);
        var jp = new JointPositionsDto(q11[..6], new double[6], "torch_1", "base",
            [fk.WorldTcp.P.X, fk.WorldTcp.P.Y, fk.WorldTcp.P.Z],
            [fk.WorldTcpRpyRad.X, fk.WorldTcpRpyRad.Y, fk.WorldTcpRpyRad.Z],
            q.Length, armDof, (ushort)0, q11, new double[11]);
        return new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, (ulong)tsMs, tsMs, ConnectionFreshnessState.ConnectedFresh,
            CellOperatingMode.ManualT1, st, null, io, jp, null, null, null, null, false);
    }

    [AvaloniaFact]
    public void RealRobot7Stl_LoadsBaseAndSixLinks_DisablesProceduralFallback_AndFailsClosedOnTraversalBaseMesh()
    {
        string dir = MakeTempDir("7stl_all3");
        try
        {
            WriteThreeRealRobotPackages(dir);
            var sb = new Scene3DFrameBuilder();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sb, new object(), vp);

            foreach (var (yaml, expName, expectBlue) in new[] { ("yaskawa_ma2010.yaml", "Yaskawa_MA2010", true), ("kuka_kr10r1420.yaml", "KUKA_KR10_R1420", false), ("yaskawa_gp110.yaml", "Yaskawa_GP110", true) })
            {
                var model = twin.LoadRobotPackage(dir, yaml);
                Assert.Equal(expName, model.Name);
                Assert.Equal(7, twin.LoadedRobotLinkMeshCount);
                Assert.Equal("", twin.LastLinkMeshWarning);
                Assert.Equal(7, vp.RegisteredMeshCount);
                Assert.Equal(expName, vp.ActiveRobotModelName);

                var (triBuf, _) = vp.RebuildSceneBuffersForTest(800, 600);
                Assert.False(vp.UsingProceduralRobotGeometry);
                Assert.Equal(7, vp.RenderedRobotStlLinkCount);
                Assert.True(vp.HasBaseMeshRendered);
                Assert.Equal(7 * 6, vp.LastTriangleVertexCount);

                bool sawBlue = false, sawOrange = false, sawDarkBase = false;
                for (int v = 0; v < triBuf.Length; v += 10)
                {
                    float r = triBuf[v + 7], g = triBuf[v + 8], b = triBuf[v + 9];
                    if (b > r + 0.25f) sawBlue = true;
                    if (r > 0.85f && g > 0.30f && b < 0.25f) sawOrange = true;
                    if (r < 0.25f && g < 0.28f && b < 0.33f) sawDarkBase = true;
                }
                Assert.Equal(expectBlue, sawBlue);
                Assert.Equal(!expectBlue, sawOrange);
                Assert.True(sawDarkBase, $"Expected dark cast-iron base/wrist material for {expName}");

                // Fallback chain order (when _robotChainOrder is cleared) must NOT include robot:base
                vp.SetRobotChainOrder(null);
                Assert.Equal(9, vp.GetRenderedRobotArmChain().Count); // origin + 6 joints + flange + tcp
            }

            // Fail-closed traversal base_mesh -> 0 meshes loaded, warning populated, clean procedural fallback
            File.WriteAllBytes(Path.Combine(dir, "outside.stl"), BuildTwoTriBinaryStl());
            string sub = Path.Combine(dir, "badpkg"); Directory.CreateDirectory(sub);
            File.WriteAllText(Path.Combine(sub, "bad_base.yaml"),
                BuildRealRobot6RYaml("Yaskawa_MA2010", "yaskawa_ma2010",
                    ["link_1_s.stl", "link_2_l.stl", "link_3_u.stl", "link_4_r.stl", "link_5_b.stl", "link_6_t.stl"],
                    ["joint_1_s", "joint_2_l", "joint_3_u", "joint_4_r", "joint_5_b", "joint_6_t"], "[0, 0, 1]", "../outside.stl"), Encoding.UTF8);
            _ = twin.LoadRobotPackage(sub, "bad_base.yaml");
            Assert.Equal(0, twin.LoadedRobotLinkMeshCount);
            Assert.False(string.IsNullOrEmpty(twin.LastLinkMeshWarning));
            _ = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.True(vp.UsingProceduralRobotGeometry);
            Assert.Equal(0, vp.RenderedRobotStlLinkCount);
            Assert.False(vp.HasBaseMeshRendered);
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [Fact]
    public void MaterialPalette_BrandResolution_WristAndBaseDistinction_AndSafetyPriority()
    {
        Assert.Equal(RobotVisualBrand.YaskawaMotoman, RobotMaterialPalette.ResolveBrand("Yaskawa_MA2010"));
        Assert.Equal(RobotVisualBrand.YaskawaMotoman, RobotMaterialPalette.ResolveBrand("motoman_gp110"));
        Assert.Equal(RobotVisualBrand.Kuka, RobotMaterialPalette.ResolveBrand("KUKA_KR10_R1420"));
        Assert.Equal(RobotVisualBrand.Kuka, RobotMaterialPalette.ResolveBrand("KR10_R1420"));
        Assert.Equal(RobotVisualBrand.Kuka, RobotMaterialPalette.ResolveBrand("  KR10_R1420  "));
        Assert.Equal(RobotVisualBrand.Generic, RobotMaterialPalette.ResolveBrand("generic_6axis_e2"));
        Assert.Equal(RobotVisualBrand.Generic, RobotMaterialPalette.ResolveBrand(null));
        Assert.Throws<ArgumentNullException>(() => RobotMaterialPalette.ResolveNodeColor(null!, "Yaskawa_MA2010", false, false));

        var baseNode = new SceneNodeSnapshot("robot:base", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(120, 120, 120), "base.stl", "base_link");
        var armNode = new SceneNodeSnapshot("robot:joint:joint_2_l", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(40, 40, 40), "l2.stl", "joint_2_l");
        var wristY = new SceneNodeSnapshot("robot:joint:joint_6_t", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(40, 40, 40), "l6.stl", "joint_6_t");
        var wristK = new SceneNodeSnapshot("robot:joint:joint_a6", SceneNodeKind.RobotLink, RigidTransform3d.Identity, new(40, 40, 40), "l6.stl", "joint_a6");

        var yArm = RobotMaterialPalette.ResolveNodeColor(armNode, "Yaskawa_MA2010", false, false);
        var yBase = RobotMaterialPalette.ResolveNodeColor(baseNode, "Yaskawa_MA2010", false, false);
        var yWrist = RobotMaterialPalette.ResolveNodeColor(wristY, "Yaskawa_MA2010", false, false);
        Assert.True(yArm.Z > yArm.X + 0.4f);
        Assert.True(yBase.Z < 0.35f && yWrist.Z < 0.40f);

        var kArm = RobotMaterialPalette.ResolveNodeColor(armNode, "KUKA_KR10_R1420", false, false);
        var kBase = RobotMaterialPalette.ResolveNodeColor(baseNode, "KUKA_KR10_R1420", false, false);
        var kWrist = RobotMaterialPalette.ResolveNodeColor(wristK, "KUKA_KR10_R1420", false, false);
        Assert.True(kArm.X > 0.90f && kArm.Z < 0.15f);
        Assert.True(kBase.X < 0.25f && kWrist.X < 0.30f);

        // Generic keeps legacy orange for arm links
        Assert.Equal(new Vector3(0.92f, 0.42f, 0.05f), RobotMaterialPalette.ResolveNodeColor(armNode, "generic_6axis_e2", false, false));

        // Safety VIOLATION & Highlight ALWAYS override robot brand palette
        Assert.Equal(new Vector3(1f, 0.15f, 0.15f), RobotMaterialPalette.ResolveNodeColor(armNode, "Yaskawa_MA2010", true, true));
        Assert.Equal(new Vector3(1f, 0.85f, 0.10f), RobotMaterialPalette.ResolveNodeColor(armNode, "Yaskawa_MA2010", true, false));
    }

    [AvaloniaFact]
    public void E1WorkpieceAttachment_RotatesWithPositioner360Deg_SurvivesClearOverlays_AndEnforcesD2A()
    {
        string dir = MakeTempDir("e1_workpiece");
        try
        {
            File.WriteAllText(Path.Combine(dir, "e1_cell.yaml"), CellWithE1Yaml, Encoding.UTF8);
            File.WriteAllBytes(Path.Combine(dir, "part.stl"), BuildTwoTriBinaryStl(120f, 80f));
            WriteThreeRealRobotPackages(dir);

            var sb = new Scene3DFrameBuilder();
            var lk = new object();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sb, lk, vp);
            var olp = new CadToSeamOlpWorkflow(sb, vp, lk);

            var modelE1 = twin.LoadRobotPackage(dir, "e1_cell.yaml");
            var localFpPose = RigidTransform3d.FromXyzRpy(new Vec3d(85.0, -35.0, 20.0), new Vec3d(0.0, 0.0, 0.25));
            _ = olp.LoadWorkpieceStl(dir, "part.stl", localFpPose, "cad_workpiece", "cad:workpiece", WorkpieceAttachmentFrame.PositionerFaceplate);
            Assert.Equal(WorkpieceAttachmentFrame.PositionerFaceplate, olp.WorkpieceAttachmentMode);

            // Sweep E1 across 0..360 deg and verify cad:workpiece matches fk.WorldWorkpiece * localFpPose < 1e-6 mm
            long ts = 100;
            foreach (double deg in new[] { 0.0, 45.0, 135.0, 270.0, 360.0 })
            {
                double[] q = [0, 0, 0, 0, -Math.PI / 4, 0, deg * Math.PI / 180.0];
                var fk = NdofKinematics3D.ComputeFk(modelE1, q);
                Assert.True(twin.ApplyTelemetry(MakeTel(q, fk, ts += 40)));
                Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var actual));
                var expected = fk.WorldWorkpiece.Multiply(localFpPose);
                Assert.True(actual.ApproxEquals(expected, 1e-6, 1e-6), $"E1={deg} deg mismatch: got {actual.P} vs {expected.P}");
            }

            // ClearOverlays must preserve attached workpiece
            lock (lk) { sb.ClearOverlays(); var snap = sb.BuildDiffSnapshot(999UL, ts += 20); vp.SyncSceneGraph(in snap); }
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out _));

            // D2 = A: load in WorldBase at E1=+35 deg -> switch to PositionerFaceplate preserves exact world pose, then follows E1 to +125 deg
            double[] q35 = [0, 0, 0, 0, -Math.PI / 4, 0, 35.0 * Math.PI / 180.0];
            var fk35 = NdofKinematics3D.ComputeFk(modelE1, q35);
            Assert.True(twin.ApplyTelemetry(MakeTel(q35, fk35, ts += 40)));
            var worldPose0 = RigidTransform3d.FromXyzRpy(new Vec3d(1160.0, 40.0, 595.0), new Vec3d(0.0, 0.0, 0.4));
            _ = olp.LoadWorkpieceStl(dir, "part.stl", worldPose0, "cad_workpiece");
            Assert.Equal(WorkpieceAttachmentFrame.WorldBase, olp.WorkpieceAttachmentMode);

            Assert.True(olp.SetWorkpieceAttachment(WorkpieceAttachmentFrame.PositionerFaceplate, twin.LastFk, twin.ActiveRobotModel));
            Assert.Equal(WorkpieceAttachmentFrame.PositionerFaceplate, olp.WorkpieceAttachmentMode);
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var afterAttach));
            Assert.True(afterAttach.ApproxEquals(worldPose0, 1e-6, 1e-6), "D2=A switch to E1 must not jump workpiece world pose.");

            var savedLocal = olp.WorkpieceLocalPose;
            double[] q125 = [0, 0, 0, 0, -Math.PI / 4, 0, 125.0 * Math.PI / 180.0];
            var fk125 = NdofKinematics3D.ComputeFk(modelE1, q125);
            Assert.True(twin.ApplyTelemetry(MakeTel(q125, fk125, ts += 40)));
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var rotatedTf));
            Assert.True(rotatedTf.ApproxEquals(fk125.WorldWorkpiece.Multiply(savedLocal), 1e-6, 1e-6));

            // Switch back to WorldBase preserves world pose at +125 deg and stops rotating when E1 moves to +180 deg
            Assert.True(olp.SetWorkpieceAttachment(WorkpieceAttachmentFrame.WorldBase, twin.LastFk, twin.ActiveRobotModel));
            double[] q180 = [0, 0, 0, 0, -Math.PI / 4, 0, Math.PI];
            var fk180 = NdofKinematics3D.ComputeFk(modelE1, q180);
            Assert.True(twin.ApplyTelemetry(MakeTel(q180, fk180, ts += 40)));
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var detachedTf));
            Assert.True(detachedTf.ApproxEquals(rotatedTf, 1e-6, 1e-6));

            // Fail-closed: 6R robot with NO positioner MUST reject PositionerFaceplate attachment
            _ = twin.LoadRobotPackage(dir, "yaskawa_ma2010.yaml");
            Assert.False(olp.SetWorkpieceAttachment(WorkpieceAttachmentFrame.PositionerFaceplate, twin.LastFk, twin.ActiveRobotModel));
            Assert.Equal(WorkpieceAttachmentFrame.WorldBase, olp.WorkpieceAttachmentMode);

            olp.ClearWorkpiece();
            Assert.Null(olp.LoadedCadMesh);
            Assert.False(vp.TryGetNodeTransform("cad:workpiece", out _));
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    private sealed class SelectModelSpyTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public List<string> SelectedModelIds { get; } = [];
        public bool RejectSelectBusy { get; set; }
        public string? RejectErrorCode { get; set; }
        public bool ThrowIoOnSelect { get; set; }
        public Action? OnSelectRequest { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "EXTRACT_CAD_WELD_SEAMS")
            {
                return new(SchemaVersion, "CAD_WELD_SEAMS_EXTRACTED", correlationId, 5000, new JsonObject
                {
                    ["ok"] = true, ["proposal_id"] = "prop_e1", ["assembly_id"] = "asm_e1", ["total_candidates"] = 1, ["accessible_count"] = 1, ["occluded_count"] = 0,
                    ["seams"] = new JsonArray(new JsonObject
                    {
                        ["seam_id"] = "e1_s1", ["joint_kind"] = "FILLET", ["length_mm"] = 100.0, ["spatial_openness_deg"] = 90.0,
                        ["is_accessible"] = true, ["confidence"] = 0.99,
                        ["points_wp_mm"] = new JsonArray(new JsonArray(0.0, 0.0, 10.0), new JsonArray(100.0, 0.0, 10.0)),
                        ["surface_normal_wp"] = new JsonArray(0.0, 0.0, 1.0)
                    })
                });
            }
            if (type == "SELECT_ROBOT_MODEL")
            {
                string mid = payload?["model_id"]?.GetValue<string>() ?? "";
                SelectedModelIds.Add(mid);
                OnSelectRequest?.Invoke();
                if (ThrowIoOnSelect) throw new IOException("simulated_socket_drop");
                string? rej = RejectErrorCode ?? (RejectSelectBusy ? "BUSY" : null);
                if (rej is not null) return new(SchemaVersion, "ERROR", correlationId, 1, new JsonObject { ["ok"] = false, ["error_code"] = rej, ["detail"] = "rejected_by_daemon" });
                return new(SchemaVersion, "SELECT_ROBOT_MODEL_ACK", correlationId, 1, new JsonObject { ["ok"] = true, ["model_id"] = mid });
            }
            return _inner.SendRequest(type, correlationId, payload, timeoutMs);
        }
    }

    [AvaloniaFact]
    public void StudioMainWindow_RobotPackageSelector_DiscoverLoadSyncDaemon_AndCliOptions()
    {
        string dir = MakeTempDir("selector_ui");
        try
        {
            WriteThreeRealRobotPackages(dir);
            File.WriteAllText(Path.Combine(dir, "e1_cell.yaml"), CellWithE1Yaml, Encoding.UTF8);
            File.WriteAllText(Path.Combine(dir, "corrupt_skip.yaml"), "not: [valid: yaml\n", Encoding.UTF8);
            File.WriteAllBytes(Path.Combine(dir, "part.stl"), BuildTwoTriBinaryStl());

            // 1) Sandboxed discovery skips malformed YAML fail-closed and sorts Ordinal
            var discovered = DigitalTwinSilSyncService.DiscoverRobotPackages(dir);
            Assert.Equal(["e1_cell.yaml", "kuka_kr10r1420.yaml", "yaskawa_gp110.yaml", "yaskawa_ma2010.yaml"], discovered.Select(d => d.FileName).ToArray());
            var ma = discovered.Single(d => d.ModelId == "yaskawa_ma2010");
            Assert.True(ma.HasBaseMesh);
            Assert.Equal(7, ma.VisualMeshCount);
            Assert.Throws<UnauthorizedAccessException>(() => DigitalTwinSilSyncService.DiscoverRobotPackages(@"\\server\share"));
            Assert.Throws<DirectoryNotFoundException>(() => DigitalTwinSilSyncService.DiscoverRobotPackages(Path.Combine(dir, "no_such_dir")));

            // 2) StudioMainWindow selector loads all 3 real robots and updates status & STL rendering
            var win = new StudioMainWindow();
            try
            {
                var uiPkgs = win.ConfigureRobotPackagesDirectory(dir);
                Assert.Equal(4, uiPkgs.Count);
                Assert.True(win.SelectRobotPackageByFileName("yaskawa_ma2010.yaml", syncDaemon: false));
                Assert.Equal(7, win.DigitalTwinSync.LoadedRobotLinkMeshCount);
                Assert.Contains("Yaskawa_MA2010 (7 STL)", win.DisplayedTwinStatus);
                Assert.False(win.SelectRobotPackageByFileName("kuka_kr10r1420.yaml", syncDaemon: true)); // fail-closed offline!
                Assert.Contains("ERROR", win.DisplayedTwinStatus);

                // Sync Daemon when connected sends SELECT_ROBOT_MODEL and fails closed on BUSY
                using var spy = new SelectModelSpyTransport();
                using var sess = new StudioDaemonSession(spy, staleTimeoutMs: 250);
                Assert.True(sess.Connect("mock://rep", "mock://pub"));
                win.AttachDaemonSession(sess);

                Assert.True(win.SelectRobotPackageByFileName("kuka_kr10r1420.yaml", syncDaemon: true));
                Assert.Contains("kuka_kr10r1420", spy.SelectedModelIds);
                Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel?.Name);

                spy.RejectSelectBusy = true;
                Assert.False(win.SelectRobotPackageByFileName("yaskawa_gp110.yaml", syncDaemon: true));
                Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel?.Name); // unchanged on daemon reject!
                Assert.Contains("BUSY", win.DisplayedTwinStatus);

                // E1 workpiece attachment via UI toggle & auto-detach when switching to 6R arm
                Assert.True(win.SelectRobotPackageByFileName("e1_cell.yaml", syncDaemon: false));
                _ = win.OlpWorkflow.LoadWorkpieceStl(dir, "part.stl", RigidTransform3d.FromXyzRpy(new Vec3d(1150, 0, 580), Vec3d.Zero));
                Assert.True(win.SetWorkpieceAttachmentFromUi(WorkpieceAttachmentFrame.PositionerFaceplate));
                Assert.Contains("[E1]", win.DisplayedTwinStatus);

                Assert.True(win.SelectRobotPackageByFileName("yaskawa_ma2010.yaml", syncDaemon: false));
                Assert.Equal(WorkpieceAttachmentFrame.WorldBase, win.OlpWorkflow.WorkpieceAttachmentMode);
                Assert.False(win.SetWorkpieceAttachmentFromUi(WorkpieceAttachmentFrame.PositionerFaceplate));
            }
            finally { win.Close(); }

            // 3) CLI options: standalone --packages-dir allowed, --robot-yaml alone rejected, --workpiece-attach parsed fail-closed
            var soloPkg = StudioLaunchOptions.Parse(["--packages-dir", dir, "--workpiece-attach=positioner"]);
            Assert.Equal(dir, soloPkg.PackagesDir);
            Assert.Null(soloPkg.RobotYamlPath);
            Assert.Equal(WorkpieceAttachmentFrame.PositionerFaceplate, soloPkg.WorkpieceAttachment);
            Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--robot-yaml=yaskawa_ma2010.yaml"]));
            Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--workpiece-attach=bogus"]));

            var winCli = new StudioMainWindow();
            try
            {
                Assert.True(App.ApplyLaunchOptionsSafe(winCli, new StudioLaunchOptions(null, null, dir, null, null, null, null), out var err));
                Assert.Equal("", err);
                Assert.Equal(4, winCli.DiscoveredRobotPackages.Count);

                // Fail-closed CLI --workpiece-attach=positioner when active robot is 6R with no positioner
                byte[] stl = BuildTwoTriBinaryStl();
                string mf = Path.Combine(dir, "display_mesh.json");
                File.WriteAllText(mf, StudioWeldStudioSilBridgeTests.BuildDisplayMeshManifestJson(stl, "part.stl", RigidTransform3d.Identity), Encoding.UTF8);
                var badAttachOpt = new StudioLaunchOptions(null, null, dir, "yaskawa_ma2010.yaml", dir, "display_mesh.json", null)
                { WorkpieceAttachment = WorkpieceAttachmentFrame.PositionerFaceplate };
                Assert.False(App.ApplyLaunchOptionsSafe(winCli, badAttachOpt, out var attachErr));
                Assert.Contains("positioner", attachErr, StringComparison.OrdinalIgnoreCase);
                Assert.Null(winCli.OlpWorkflow.LoadedCadMesh);
                Assert.False(winCli.Viewport.TryGetNodeTransform("cad:workpiece", out _));
            }
            finally { winCli.Close(); }
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void RealRobot7Stl_PartialLinkTraversal_FailsClosedAtomically()
    {
        string dir = MakeTempDir("partial_trav");
        try
        {
            File.WriteAllBytes(Path.Combine(dir, "outside.stl"), BuildTwoTriBinaryStl());
            string sub = Path.Combine(dir, "pkg"); Directory.CreateDirectory(sub);
            WriteThreeRealRobotPackages(sub);
            // 6 valid meshes (base + links 1..5) + 1 traversal link 6 -> MUST fail atomically (0 meshes)
            File.WriteAllText(Path.Combine(sub, "partial_bad.yaml"),
                BuildRealRobot6RYaml("Yaskawa_MA2010", "yaskawa_ma2010",
                    ["link_1_s.stl", "link_2_l.stl", "link_3_u.stl", "link_4_r.stl", "link_5_b.stl", "../../outside.stl"],
                    ["joint_1_s", "joint_2_l", "joint_3_u", "joint_4_r", "joint_5_b", "joint_6_t"]), Encoding.UTF8);

            var sb = new Scene3DFrameBuilder();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sb, new object(), vp);
            _ = twin.LoadRobotPackage(sub, "partial_bad.yaml");

            Assert.Equal(0, twin.LoadedRobotLinkMeshCount);
            Assert.False(string.IsNullOrEmpty(twin.LastLinkMeshWarning));
            _ = vp.RebuildSceneBuffersForTest(800, 600);
            Assert.True(vp.UsingProceduralRobotGeometry);
            Assert.Equal(0, vp.RenderedRobotStlLinkCount);
            Assert.False(vp.HasBaseMeshRendered);
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [Fact]
    public void E1Workpiece_HeadlessWorkpiecePoseBase_AndExtractSeams_TrackRotatedE1_AndRejectInvalidInputs()
    {
        string dir = MakeTempDir("e1_headless_seams");
        try
        {
            File.WriteAllText(Path.Combine(dir, "e1_cell.yaml"), CellWithE1Yaml, Encoding.UTF8);
            File.WriteAllBytes(Path.Combine(dir, "part.stl"), BuildTwoTriBinaryStl(120f, 80f));

            var sb = new Scene3DFrameBuilder();
            var lk = new object();
            // Headless: viewport == null!
            var twin = new DigitalTwinSilSyncService(sb, lk, viewport: null);
            var olp = new CadToSeamOlpWorkflow(sb, viewport: null, lk);

            var modelE1 = twin.LoadRobotPackage(dir, "e1_cell.yaml");
            var localFpPose = RigidTransform3d.FromXyzRpy(new Vec3d(90.0, -25.0, 30.0), new Vec3d(0.0, 0.0, 0.2));
            _ = olp.LoadWorkpieceStl(dir, "part.stl", localFpPose, "cad_workpiece", "cad:workpiece", WorkpieceAttachmentFrame.PositionerFaceplate);

            // Rotate E1 to +90 deg and verify WorkpiecePoseBase updates live even headless
            double[] q90 = [0, 0, 0, 0, -Math.PI / 4, 0, Math.PI / 2.0];
            var fk90 = NdofKinematics3D.ComputeFk(modelE1, q90);
            Assert.True(twin.ApplyTelemetry(MakeTel(q90, fk90, 200)));

            var expectedPose90 = fk90.WorldWorkpiece.Multiply(localFpPose);
            var homePose0 = NdofKinematics3D.ComputeFk(modelE1, NdofKinematics3D.GetHomeJointsSi(modelE1)).WorldWorkpiece.Multiply(localFpPose);
            Assert.False(expectedPose90.ApproxEquals(homePose0, 1e-3, 1e-3));
            Assert.True(olp.WorkpiecePoseBase.ApproxEquals(expectedPose90, 1e-6, 1e-6));

            // ExtractAndDisplaySeams MUST transform seam points using live rotated E1 pose, NOT home pose!
            using var mock = new SelectModelSpyTransport();
            using var sess = new StudioDaemonSession(mock, staleTimeoutMs: 500);
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            var ext = olp.ExtractAndDisplaySeams(sess, "wp_e1");
            Assert.True(ext.Ok, $"Expected ExtractAndDisplaySeams OK, got {ext.ErrorDetail}");
            Assert.NotEmpty(ext.Seams);

            var fullSnap = sb.BuildDiffSnapshot(9999UL, 9999L);
            foreach (var s in ext.Seams)
            {
                var trail = Assert.Single(fullSnap.WeldSeamTrails, t => t.SeamId == s.SeamId);
                Assert.Equal("base", trail.FrameId);
                Assert.Equal(s.PointsWpMm.Count, trail.PointsBaseMm.Count);
                for (int i = 0; i < s.PointsWpMm.Count; i++)
                {
                    var expPt = expectedPose90.TransformPoint(s.PointsWpMm[i]);
                    Assert.True((trail.PointsBaseMm[i] - expPt).Length < 1e-6, $"Seam {s.SeamId}[{i}] did not track live rotated E1 pose.");
                }
            }

            // Fail-closed guards: invalid enum, NaN pose, non-orthonormal SE(3)
            Assert.Throws<InvalidDataException>(() => olp.LoadWorkpieceStl(dir, "part.stl", RigidTransform3d.Identity, "cad_workpiece", "cad:workpiece", (WorkpieceAttachmentFrame)99));
            Assert.False(olp.SetWorkpieceAttachment((WorkpieceAttachmentFrame)99, twin.LastFk, twin.ActiveRobotModel));
            var nanPose = new RigidTransform3d(Mat3d.Identity, new Vec3d(double.NaN, 0, 0));
            Assert.False(olp.SetWorkpieceAttachment(WorkpieceAttachmentFrame.WorldBase, twin.LastFk, twin.ActiveRobotModel, explicitLocalPose: nanPose));
            var badRotPose = new RigidTransform3d(new Mat3d(2, 0, 0, 0, 2, 0, 0, 0, 2), Vec3d.Zero);
            Assert.False(olp.SetWorkpieceAttachment(WorkpieceAttachmentFrame.WorldBase, twin.LastFk, twin.ActiveRobotModel, explicitLocalPose: badRotPose));
            Assert.Equal(WorkpieceAttachmentFrame.PositionerFaceplate, olp.WorkpieceAttachmentMode);
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    [AvaloniaFact]
    public void StudioMainWindow_Round1Regressions_InvalidDataAtomicity_PrevFkNullDetach_AutoFit_AndOfflineRefresh()
    {
        string dir = MakeTempDir("r1_regressions");
        try
        {
            WriteThreeRealRobotPackages(dir);
            File.WriteAllText(Path.Combine(dir, "e1_cell.yaml"), CellWithE1Yaml, Encoding.UTF8);
            byte[] stl = BuildTwoTriBinaryStl();
            File.WriteAllBytes(Path.Combine(dir, "part.stl"), stl);
            File.WriteAllText(Path.Combine(dir, "display_mesh.json"),
                StudioWeldStudioSilBridgeTests.BuildDisplayMeshManifestJson(stl, "part.stl", RigidTransform3d.Identity), Encoding.UTF8);

            // Trimmed UNC path rejected
            Assert.Throws<UnauthorizedAccessException>(() => DigitalTwinSilSyncService.DiscoverRobotPackages(@"  \\server\share"));

            var win = new StudioMainWindow();
            try
            {
                // 1) prevFk == null auto-detach via ConfigureRobotPackagesDirectory(dir, "yaskawa_ma2010.yaml")
                var pose0 = RigidTransform3d.FromXyzRpy(new Vec3d(420, -110, 260), new Vec3d(0, 0, 0.35));
                _ = win.OlpWorkflow.LoadWorkpieceStl(dir, "part.stl", pose0, "cad_workpiece", "cad:workpiece", WorkpieceAttachmentFrame.PositionerFaceplate);
                Assert.Equal(WorkpieceAttachmentFrame.PositionerFaceplate, win.OlpWorkflow.WorkpieceAttachmentMode);

                var pkgs = win.ConfigureRobotPackagesDirectory(dir, "yaskawa_ma2010.yaml");
                Assert.Equal(4, pkgs.Count);
                Assert.Equal(WorkpieceAttachmentFrame.WorldBase, win.OlpWorkflow.WorkpieceAttachmentMode);
                Assert.True(win.OlpWorkflow.WorkpiecePoseBase.ApproxEquals(pose0, 1e-6, 1e-6));
                Assert.DoesNotContain("[E1]", win.DisplayedTwinStatus);

                // 2) Atomic rollback on ConfigureRobotPackagesDirectory with missing initialYamlPath -> old packages preserved
                string subEmpty = MakeTempDir("r1_empty_sub");
                try
                {
                    Assert.Throws<FileNotFoundException>(() => win.ConfigureRobotPackagesDirectory(subEmpty, "does_not_exist.yaml"));
                    Assert.Equal(4, win.DiscoveredRobotPackages.Count);
                }
                finally { try { Directory.Delete(subEmpty, true); } catch { } }

                // 3) Auto-fit camera preset applied when autoFitCamera: true
                win.Viewport.SetCameraPreset(Scene3DCameraPreset.TopXY);
                Assert.True(win.SelectRobotPackageByFileName("kuka_kr10r1420.yaml", syncDaemon: false, autoFitCamera: true));
                Assert.Equal(Scene3DCameraPreset.Fit, win.Viewport.CameraPreset);

                // 4) Corrupt YAML on disk after discovery -> fail-closed InvalidDataException (no throw), AND syncDaemon NEVER sends RPC!
                using var spy = new SelectModelSpyTransport();
                using var sess = new StudioDaemonSession(spy, staleTimeoutMs: 500);
                Assert.True(sess.Connect("mock://rep", "mock://pub"));
                win.AttachDaemonSession(sess);

                File.WriteAllText(Path.Combine(dir, "yaskawa_gp110.yaml"), "name: broken\nkinematics:\n  convention: invalid_conv\n", Encoding.UTF8);
                Assert.False(win.SelectRobotPackageByFileName("yaskawa_gp110.yaml", syncDaemon: false));
                Assert.Contains("ERROR", win.DisplayedTwinStatus);
                Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel?.Name);

                Assert.False(win.SelectRobotPackageByFileName("yaskawa_gp110.yaml", syncDaemon: true));
                Assert.DoesNotContain("yaskawa_gp110", spy.SelectedModelIds);
                Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel?.Name);

                // 5) FAULT_LATCHED, mid-RPC detach (epoch mismatch), & mid-RPC IO drop fail-closed without mutating local robot model
                spy.RejectErrorCode = "FAULT_LATCHED";
                Assert.False(win.SelectRobotPackageByFileName("yaskawa_ma2010.yaml", syncDaemon: true));
                Assert.Contains("FAULT_LATCHED", win.DisplayedTwinStatus);
                Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel?.Name);

                spy.RejectErrorCode = null;
                spy.OnSelectRequest = () => win.DetachDaemonSession();
                Assert.False(win.SelectRobotPackageByFileName("yaskawa_ma2010.yaml", syncDaemon: true));
                Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel?.Name);

                spy.OnSelectRequest = null;
                win.AttachDaemonSession(sess);
                spy.ThrowIoOnSelect = true;
                Assert.False(win.SelectRobotPackageByFileName("yaskawa_ma2010.yaml", syncDaemon: true));
                Assert.Equal("KUKA_KR10_R1420", win.DigitalTwinSync.ActiveRobotModel?.Name);
            }
            finally { win.Close(); }

            // 6) App.ApplyLaunchOptionsSafe fail-closed on InvalidDataException (corrupt YAML, tampered DisplayMesh), invalid enum, & refreshes offline valid DisplayMesh
            var winApp = new StudioMainWindow();
            try
            {
                // Corrupt YAML -> returns false (InvalidDataException caught, no throw)
                Assert.False(App.ApplyLaunchOptionsSafe(winApp, new StudioLaunchOptions(null, null, dir, "yaskawa_gp110.yaml", null, null, null), out var errYaml));
                Assert.False(string.IsNullOrEmpty(errYaml));
                Assert.Contains("ERROR", winApp.DisplayedTwinStatus);

                // Tampered display_mesh.json (bad SHA -> InvalidDataException caught, no throw)
                File.WriteAllText(Path.Combine(dir, "bad_mesh.json"),
                    StudioWeldStudioSilBridgeTests.BuildDisplayMeshManifestJson(BuildTwoTriBinaryStl(10f, 10f), "part.stl", RigidTransform3d.Identity), Encoding.UTF8);
                Assert.False(App.ApplyLaunchOptionsSafe(winApp, new StudioLaunchOptions(null, null, dir, "yaskawa_ma2010.yaml", dir, "bad_mesh.json", null), out var errMesh));
                Assert.False(string.IsNullOrEmpty(errMesh));
                Assert.Contains("ERROR", winApp.DisplayedTwinStatus);

                // Invalid WorkpieceAttachment enum -> fail-closed
                var badEnumOpt = new StudioLaunchOptions(null, null, dir, "yaskawa_ma2010.yaml", null, null, null) { WorkpieceAttachment = (WorkpieceAttachmentFrame)99 };
                Assert.False(App.ApplyLaunchOptionsSafe(winApp, badEnumOpt, out var errEnum));
                Assert.False(string.IsNullOrEmpty(errEnum));

                // Offline valid DisplayMesh refreshes DisplayedTwinStatus to show workpiece frame id
                Assert.True(App.ApplyLaunchOptionsSafe(winApp, new StudioLaunchOptions(null, null, dir, "yaskawa_ma2010.yaml", dir, "display_mesh.json", null), out var errOk));
                Assert.Equal("", errOk);
                Assert.Contains("workpiece", winApp.DisplayedTwinStatus);
            }
            finally { winApp.Close(); }
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }
}
