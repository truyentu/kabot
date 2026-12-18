using System.Buffers.Binary;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.SdkTests;

internal static class Scene3DHeadlessTests
{
    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    { if (!cond) throw new InvalidOperationException("SCENE3D TEST FAILED: " + msg); }

    private static void CheckThrows<TEx>(Action action, string label) where TEx : Exception
    {
        try { action(); } catch (TEx) { return; }
        throw new InvalidOperationException($"Expected {typeof(TEx).Name} for: {label}");
    }

    public static void RunAll()
    {
        TestTransformAndMatrix4x4Parity();
        TestRosUrdfMetersToMmAndXxeSecurity();
        TestStlAsciiBinaryAndSecurityCaps();
        TestBothObbSchemasAndNegativeCases();
        TestPositionerBranchAnd60HzDiffSnapshot();
        TestReviewFindingsRegressionsU3();
        TestLiveCppDaemonFkParityAll6Fixtures();
        Console.WriteLine("[B23-U3] Scene3D.Core headless tests PASSED");
    }

    private static void TestTransformAndMatrix4x4Parity()
    {
        var tf = RigidTransform3d.FromXyzRpy(new Vec3d(123.45, -67.89, 456.78), new Vec3d(0.3, -0.5, 1.1));
        var pt = new Vec3d(10.0, -20.0, 30.0);
        var pDouble = tf.TransformPoint(pt);
        var pFloat = Vector3.Transform(pt.ToVector3(), tf.ToNumericsMatrix4x4());
        double err = (pDouble - new Vec3d(pFloat.X, pFloat.Y, pFloat.Z)).Length;
        Check(err < 1e-3, $"Matrix4x4 parity err={err}");
        var roundTrip = tf.Inverse().TransformPoint(pDouble);
        Check((roundTrip - pt).Length < 1e-11);
        var rpyBack = tf.R.ToRpy();
        Check(Mat3d.FromRpy(rpyBack).ApproxEquals(tf.R, 1e-12));
    }

    private static void TestRosUrdfMetersToMmAndXxeSecurity()
    {
        const string urdf = """
            <robot name="test_ros_3dof">
              <link name="base_link"/>
              <link name="link1"><visual><geometry><mesh filename="meshes/l1.stl"/></geometry></visual></link>
              <link name="link2"/>
              <link name="link3"/>
              <link name="tool0"/>
              <joint name="j1" type="revolute">
                <parent link="base_link"/><child link="link1"/>
                <origin xyz="0.0 0.0 0.5" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/>
              </joint>
              <joint name="j2" type="prismatic">
                <parent link="link1"/><child link="link2"/>
                <origin xyz="0.4 0.0 0.0" rpy="0 0 0"/><axis xyz="1 0 0"/><limit lower="0.0" upper="1.0"/>
              </joint>
              <joint name="j3" type="revolute">
                <parent link="link2"/><child link="link3"/>
                <origin xyz="0.0 0.25 0.0" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/>
              </joint>
              <joint name="flange_fixed" type="fixed">
                <parent link="link3"/><child link="tool0"/>
                <origin xyz="0.0 0.0 0.1" rpy="0 0 0"/>
              </joint>
            </robot>
            """;
        var model = RobotPackageAndMeshLoader.ParseRosUrdf(urdf);
        Check(model.ArmDof == 3 && model.Joints[0].VisualMeshPath == "meshes/l1.stl");
        Check(Math.Abs(model.Joints[0].Urdf!.OriginXyzMm.Z - 500.0) < 1e-9);
        Check(Math.Abs(model.FlangeXyzMm.Z - 100.0) < 1e-9);
        // Move j1=0, j2=0.25m (+250mm along X), j3=0 -> TCP should be at (400+250, 250, 500+100) = (650, 250, 600) mm
        var fk = NdofKinematics3D.ComputeFk(model, [0.0, 0.25, 0.0]);
        Check((fk.WorldTcp.P - new Vec3d(650.0, 250.0, 600.0)).Length < 1e-9);

        // XXE / DTD must be rejected fail-closed!
        const string xxeUrdf = """<?xml version="1.0"?><!DOCTYPE foo [<!ENTITY xxe SYSTEM "file:///C:/Windows/win.ini">]><robot name="&xxe;"/>""";
        CheckThrows<Exception>(() => RobotPackageAndMeshLoader.ParseRosUrdf(xxeUrdf), "URDF XXE DTD");
    }

    private static void TestStlAsciiBinaryAndSecurityCaps()
    {
        // 1. Valid ASCII STL
        const string asciiStl = """
            solid tri
              facet normal 0 0 1
                outer loop
                  vertex 0 0 0
                  vertex 10 0 0
                  vertex 0 20 0
                endloop
              endfacet
            endsolid tri
            """;
        var mAscii = RobotPackageAndMeshLoader.ParseStl(Encoding.ASCII.GetBytes(asciiStl), "a");
        Check(mAscii.TriangleCount == 1 && Math.Abs(mAscii.BoundsMaxMm.X - 10.0) < 1e-5 && Math.Abs(mAscii.BoundsMaxMm.Y - 20.0) < 1e-5);

        // 2. Binary STL whose 80-byte header starts with "solid " (must still parse as Binary!)
        byte[] binStl = BuildBinaryStl(2, headerPrefix: "solid tricky_binary_stl");
        var mBin = RobotPackageAndMeshLoader.ParseStl(binStl, "b");
        Check(mBin.TriangleCount == 2 && mBin.Vertices.Length == 6);

        // 3. Reject > 65,536 triangles (Binary)
        byte[] overBin = BuildBinaryStl(RobotPackageAndMeshLoader.MaxStlTriangles + 1);
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseStl(overBin), "Binary STL > 65536 tris");

        // 4. Reject NaN vertex in Binary STL
        byte[] nanBin = BuildBinaryStl(1);
        BinaryPrimitives.WriteSingleLittleEndian(nanBin.AsSpan(84 + 12, 4), float.NaN);
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseStl(nanBin), "Binary STL NaN vertex");

        // 5. Sandboxed path security tests (path traversal, out-of-root, oversize, NTFS junction)
        string tmpBase = Path.Combine(Path.GetTempPath(), "robothmi_scene3d_sec_" + Guid.NewGuid().ToString("N"));
        string pkgRoot = Path.Combine(tmpBase, "pkg");
        string outsideDir = Path.Combine(tmpBase, "outside");
        Directory.CreateDirectory(pkgRoot);
        Directory.CreateDirectory(outsideDir);
        try
        {
            string goodStl = Path.Combine(pkgRoot, "good.stl");
            File.WriteAllBytes(goodStl, binStl);
            string outStl = Path.Combine(outsideDir, "secret.stl");
            File.WriteAllBytes(outStl, binStl);

            Check(RobotPackageAndMeshLoader.LoadStl(pkgRoot, "good.stl").TriangleCount == 2);
            CheckThrows<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.LoadStl(pkgRoot, @"..\outside\secret.stl"), "path traversal");
            CheckThrows<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.LoadStl(pkgRoot, outStl), "out-of-root path");

            // Oversize file rejection (> MaxConfigBytes)
            string bigYaml = Path.Combine(pkgRoot, "big.yaml");
            File.WriteAllBytes(bigYaml, new byte[RobotPackageAndMeshLoader.MaxConfigBytes + 16]);
            CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.LoadRobotYaml(pkgRoot, "big.yaml"), "oversize config");

            // NTFS directory junction inside pkgRoot pointing to outsideDir
            if (OperatingSystem.IsWindows())
            {
                string juncPath = Path.Combine(pkgRoot, "evil_link");
                using var p = Process.Start(new ProcessStartInfo("cmd.exe", $"/c mklink /J \"{juncPath}\" \"{outsideDir}\"")
                { UseShellExecute = false, RedirectStandardOutput = true, RedirectStandardError = true });
                p?.WaitForExit(3000);
                if (Directory.Exists(juncPath))
                    CheckThrows<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.LoadStl(pkgRoot, @"evil_link\secret.stl"), "NTFS junction escape");
            }
        }
        finally
        {
            try { Directory.Delete(tmpBase, recursive: true); } catch { }
        }
    }

    private static void TestBothObbSchemasAndNegativeCases()
    {
        // Schema 1: WorkspaceZone min/max + origin + RPY (90 deg yaw)
        const string zoneJson = """
            {"zones":[{"id":1,"mode":"INSIDE_STOP","origin_xyz_mm":[1000,0,0],"origin_rpy_rad":[0,0,1.5707963267948966],"min_xyz_mm":[0,-50,0],"max_xyz_mm":[200,50,100]}]}
            """;
        var zones = SceneObbParser.ParseWorkspaceZoneObbsFromJson(zoneJson, violatedZoneId: 1);
        Check(zones.Count == 1 && zones[0].IsViolation && zones[0].ModeOrKind == "INSIDE_STOP");
        // local center = (100,0,50); rotated +90 deg around Z => (0,100,50); + origin (1000,0,0) => (1000,100,50)
        Check((zones[0].CenterBaseMm - new Vec3d(1000.0, 100.0, 50.0)).Length < 1e-6);
        Check((zones[0].HalfExtentsMm - new Vec3d(100.0, 50.0, 50.0)).Length < 1e-6);

        // Schema 2: world-snapshot/0.1 with chained frames + obstacle quat_wxyz
        const string snapJson = """
            {
              "schema_version": "world-snapshot/0.1",
              "ts_ns": 123456789,
              "scene_revision": 7,
              "units": {"length": "mm", "angle": "rad"},
              "frames": [
                {"frame_id": "table_f", "parent_frame_id": "base", "T_parent_frame": [1,0,0,500, 0,1,0,100, 0,0,1,0, 0,0,0,1]},
                {"frame_id": "jig_f", "parent_frame_id": "table_f", "T_parent_frame": [0,-1,0,200, 1,0,0,0, 0,0,1,50, 0,0,0,1]}
              ],
              "obstacles": [
                {"obstacle_id": "clamp1", "frame_id": "jig_f", "kind": "fixture", "center_mm": [100, 0, 25], "half_extents_mm": [40, 20, 15], "quat_wxyz": [1, 0, 0, 0]}
              ]
            }
            """;
        var obs = SceneObbParser.ParseWorldSnapshotObbsFromJson(snapJson, out ulong rev);
        Check(rev == 7 && obs.Count == 1 && obs[0].Id == "clamp1");
        // jig_f in base: P=(700,100,50), R=+90deg Z => center (100,0,25) in jig_f -> (700, 200, 75) in base!
        Check((obs[0].CenterBaseMm - new Vec3d(700.0, 200.0, 75.0)).Length < 1e-6);

        // Negative cases: cycle in frames, non-unit quaternion, invalid zone min >= max
        const string cycleJson = """{"schema_version":"world-snapshot/0.1","ts_ns":1,"scene_revision":1,"units":{"length":"mm","angle":"rad"},"frames":[{"frame_id":"a","parent_frame_id":"b","T_parent_frame":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]},{"frame_id":"b","parent_frame_id":"a","T_parent_frame":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}],"obstacles":[]}""";
        CheckThrows<InvalidDataException>(() => SceneObbParser.ParseWorldSnapshotObbsFromJson(cycleJson, out _), "frame cycle");
        const string badQuat = """{"schema_version":"world-snapshot/0.1","ts_ns":1,"scene_revision":1,"units":{"length":"mm","angle":"rad"},"frames":[],"obstacles":[{"obstacle_id":"o1","frame_id":"base","kind":"keepout","center_mm":[0,0,0],"half_extents_mm":[10,10,10],"quat_wxyz":[2,0,0,0]}]}""";
        CheckThrows<InvalidDataException>(() => SceneObbParser.ParseWorldSnapshotObbsFromJson(badQuat, out _), "non-unit quat");
        CheckThrows<InvalidDataException>(() => SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new Vec3d(10, 0, 0), new Vec3d(10, 10, 10)), "zone min>=max");
    }

    private static void TestPositionerBranchAnd60HzDiffSnapshot()
    {
        // Build 11-DOF max model (6R arm + 2P track + 3R positioner) to verify 11-DOF boundary + Inv(w_wp)*w_tcp identity
        var joints = new List<JointSpec3D>();
        for (int i = 0; i < 6; i++)
            joints.Add(new JointSpec3D($"j{i + 1}", JointMotionKind.Revolute, ExternalAxisRole.Arm, 0.1 * i, -3.14, 3.14, null,
                new UrdfJointParams(new Vec3d(i == 0 ? 0 : 150, 0, i == 0 ? 400 : 100), Vec3d.Zero, i % 2 == 0 ? new Vec3d(0, 0, 1) : new Vec3d(0, 1, 0), 1.0)));
        joints.Add(new JointSpec3D("trk_x", JointMotionKind.Prismatic, ExternalAxisRole.Track, 0.2, -1, 3, null, new UrdfJointParams(Vec3d.Zero, Vec3d.Zero, new Vec3d(1, 0, 0), 1.0)));
        joints.Add(new JointSpec3D("trk_y", JointMotionKind.Prismatic, ExternalAxisRole.Track, -0.1, -1, 1, null, new UrdfJointParams(Vec3d.Zero, Vec3d.Zero, new Vec3d(0, 1, 0), 1.0)));
        for (int p = 0; p < 3; p++)
            joints.Add(new JointSpec3D($"pos_{p + 1}", JointMotionKind.Revolute, ExternalAxisRole.Positioner, 0.25, -3.14, 3.14, null,
                new UrdfJointParams(new Vec3d(0, 0, 100), Vec3d.Zero, p == 0 ? new Vec3d(0, 1, 0) : new Vec3d(0, 0, 1), 1.0)));
        var model11 = new RobotKinematicsModel3D("max_11dof", KinematicsConventionKind.UrdfNdof, 6, 5, 2,
            new Vec3d(0, 0, 50), Vec3d.Zero, new Vec3d(0, 0, 100), Vec3d.Zero,
            new PositionerConfig3D(true, new Vec3d(1500, 0, 200), Vec3d.Zero, new Vec3d(0, 0, 80), Vec3d.Zero, RigidTransform3d.Identity), joints);

        var q = NdofKinematics3D.GetHomeJointsSi(model11);
        var fk = NdofKinematics3D.ComputeFk(model11, q);
        Check(fk.JointFrames.Count == 11);
        // Verify rigid algebra: WorldWorkpiece * WorkpieceRelativeTcp == WorldTcp to < 1e-11 mm!
        var reconstructed = fk.WorldWorkpiece.Multiply(fk.WorkpieceRelativeTcp);
        Check((reconstructed.P - fk.WorldTcp.P).Length < 1e-11 && reconstructed.R.ApproxEquals(fk.WorldTcp.R, 1e-12));

        // 60 Hz diff-only snapshot verification
        var builder = new Scene3DFrameBuilder();
        builder.SetRobotState(model11, fk);
        builder.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new Vec3d(-100, -100, 0), new Vec3d(100, 100, 200)));
        builder.AddWeldSeamTrail(new WeldSeamTrail3D("s1", "base", [new Vec3d(100, 0, 0), new Vec3d(200, 0, 0)], true, "node_weld_1"));
        builder.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("env1", "base", new Vec3d(150, 0, 0), new Vec3d(60, 20, 20), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.1)));

        var f1 = builder.BuildDiffSnapshot(sceneRevision: 1, timestampMs: 1000);
        Check(f1.FrameSequence == 1 && f1.ChangedNodeIds.Count == f1.Nodes.Count && f1.RemovedNodeIds.Count == 0);

        // Steady pose for 59 frames at 60 Hz -> 0 changed nodes!
        for (int k = 0; k < 59; k++)
        {
            builder.SetRobotState(model11, fk);
            var fkSteady = builder.BuildDiffSnapshot(sceneRevision: 1, timestampMs: 1016 + k * 16);
            Check(fkSteady.ChangedNodeIds.Count == 0 && fkSteady.RemovedNodeIds.Count == 0);
        }

        // Highlight tag change updates ONLY seam:s1
        builder.SetHighlightedTag("node_weld_1");
        var fHl = builder.BuildDiffSnapshot(sceneRevision: 1, timestampMs: 2000);
        Check(fHl.ChangedNodeIds.Count == 1 && fHl.ChangedNodeIds[0] == "seam:s1" && fHl.Nodes.Single(n => n.NodeId == "seam:s1").Highlighted);
    }

    private static void TestReviewFindingsRegressionsU3()
    {
        // U3-1: Real C++ workspace-zones/0.1 ("cartesian_zones") & world-snapshot/0.1 ("parent_id", "transform_parent_to_frame")
        const string cppZonesJson = """
            {"schema_version":"workspace-zones/0.1","revision":2,"units":{"length":"mm","angle":"rad"},
             "cartesian_zones":[{"id":3,"mode":"OUTSIDE_STOP","check_flange_and_wrist":true,"origin_xyz_mm":[500,0,0],"origin_rpy_rad":[0,0,0],"min_xyz_mm":[-100,-100,0],"max_xyz_mm":[100,100,200]}],
             "axis_zones":[]}
            """;
        var cz = SceneObbParser.ParseWorkspaceZoneObbsFromJson(cppZonesJson, violatedZoneId: 3);
        Check(cz.Count == 1 && cz[0].Id == "zone_3" && cz[0].IsViolation && (cz[0].CenterBaseMm - new Vec3d(500, 0, 100)).Length < 1e-6);

        const string cppSnapJson = """
            {"schema_version":"world-snapshot/0.1","ts_ns":999,"scene_revision":4,"producer":"perception_v1","units":{"length":"mm","angle":"rad"},
             "frames":[{"frame_id":"wp1","parent_id":"base","transform_parent_to_frame":[0,-1,0,300, 1,0,0,50, 0,0,1,20, 0,0,0,1]}],
             "obstacles":[{"obstacle_id":"part_a","frame_id":"wp1","kind":"workpiece","center_mm":[100,0,10],"half_extents_mm":[30,20,10],"quat_wxyz":[1,0,0,0]}]}
            """;
        var cppObs = SceneObbParser.ParseWorldSnapshotObbsFromJson(cppSnapJson, out ulong cppRev);
        Check(cppRev == 4 && cppObs.Count == 1 && (cppObs[0].CenterBaseMm - new Vec3d(300, 150, 30)).Length < 1e-6);
        // Non-array obstacles & duplicate obstacle_id must fail-closed
        const string badObsType = """{"schema_version":"world-snapshot/0.1","ts_ns":1,"scene_revision":1,"units":{"length":"mm","angle":"rad"},"frames":[],"obstacles":"bad"}""";
        CheckThrows<InvalidDataException>(() => SceneObbParser.ParseWorldSnapshotObbsFromJson(badObsType, out _), "non-array obstacles");
        const string dupObs = """{"schema_version":"world-snapshot/0.1","ts_ns":1,"scene_revision":1,"units":{"length":"mm","angle":"rad"},"frames":[],"obstacles":[{"obstacle_id":"d1","frame_id":"base","kind":"table","center_mm":[0,0,0],"half_extents_mm":[10,10,10],"quat_wxyz":[1,0,0,0]},{"obstacle_id":"d1","frame_id":"base","kind":"table","center_mm":[50,0,0],"half_extents_mm":[10,10,10],"quat_wxyz":[1,0,0,0]}]}""";
        CheckThrows<InvalidDataException>(() => SceneObbParser.ParseWorldSnapshotObbsFromJson(dupObs, out _), "duplicate obstacle_id");

        // U3-2: urdf_ndof home_position, non-zero-range default midpoint, prismatic ext axis without role defaults to Track, block-style YAML, BOM
        const string yamlExtNoRole = "\uFEFF" + """
            name: track_default_test
            kinematics:
              convention: urdf_ndof
              tcp_xyz_mm: [0, 0, 50]
              tcp_rpy_deg: [0, 0, 0]
              home_position: [0, 0, 150]
              joints:
                - name: j1
                  type: revolute
                  urdf:
                    origin_xyz_mm: [0, 0, 100]
                    origin_rpy_deg: [0, 0, 0]
                    axis: [0, 0, 1]
                  limits:
                    q_min_deg: -90
                    q_max_deg: 90
                - name: j2
                  type: revolute
                  urdf: {origin_xyz_mm: [200, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1]}
                  limits: {q_min_deg: -90, q_max_deg: 90}
                - name: j3
                  type: prismatic
                  urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1]}
                  limits: {q_min_mm: 100, q_max_mm: 300}
            external_axes:
              joints:
                - name: rail_x
                  type: prismatic
                  urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0]}
                  limits: {q_min_mm: 100, q_max_mm: 300}
            """;
        var mTrk = RobotPackageAndMeshLoader.ParseRobotYaml(yamlExtNoRole);
        Check(mTrk.ExtTrackCount == 1 && mTrk.Joints[3].Role == ExternalAxisRole.Track, "Prismatic ext axis without role must default to Track");
        Check(Math.Abs(mTrk.Joints[2].HomeSi - 0.15) < 1e-9, "home_position must set prismatic j3 home to 0.15 m");
        Check(Math.Abs(mTrk.Joints[3].HomeSi - 0.20) < 1e-9, "Ext axis [100,300] mm without explicit home must default to midpoint 0.20 m");
        var fkTrk = NdofKinematics3D.ComputeFk(mTrk, NdofKinematics3D.GetHomeJointsSi(mTrk));
        // rail_x=+200mm along X, j2=+200mm along X -> X=400mm; j1=+100, j3=+150, tcp=+50 -> Z=300mm
        Check((fkTrk.WorldTcp.P - new Vec3d(400.0, 0.0, 300.0)).Length < 1e-9, $"Track FK mismatch: {fkTrk.WorldTcp.P}");
        // Negative YAML checks: duplicate joint name, mismatched unit
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(yamlExtNoRole.Replace("name: j2", "name: j1")), "duplicate joint name");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(yamlExtNoRole.Replace("q_min_mm: 100, q_max_mm: 300", "q_min_deg: -10, q_max_deg: 10")), "prismatic with deg limits");

        // Positioner non-zero base_rpy_deg + faceplate_rpy_deg + non-identity WorkpieceMount exact formula check
        var posModel = new RobotKinematicsModel3D("pos_rpy_test", KinematicsConventionKind.UrdfNdof, 3, 2, 0,
            Vec3d.Zero, Vec3d.Zero, new Vec3d(0, 0, 50), Vec3d.Zero,
            new PositionerConfig3D(true, new Vec3d(1000, 0, 200), new Vec3d(0, 0, Math.PI * 0.5),
                new Vec3d(0, 0, 100), new Vec3d(0, Math.PI * 0.25, 0),
                RigidTransform3d.FromXyzRpy(new Vec3d(20, -10, 30), new Vec3d(0.1, -0.2, 0.3))),
            [
                new JointSpec3D("j1", JointMotionKind.Revolute, ExternalAxisRole.Arm, 0, -3, 3, null, new UrdfJointParams(new Vec3d(0, 0, 300), Vec3d.Zero, new Vec3d(0, 0, 1), 1)),
                new JointSpec3D("j2", JointMotionKind.Revolute, ExternalAxisRole.Arm, 0, -3, 3, null, new UrdfJointParams(new Vec3d(400, 0, 0), Vec3d.Zero, new Vec3d(0, 1, 0), 1)),
                new JointSpec3D("j3", JointMotionKind.Revolute, ExternalAxisRole.Arm, 0, -3, 3, null, new UrdfJointParams(new Vec3d(300, 0, 0), Vec3d.Zero, new Vec3d(0, 1, 0), 1)),
                new JointSpec3D("e1", JointMotionKind.Revolute, ExternalAxisRole.Positioner, 0.4, -2, 2, null, new UrdfJointParams(new Vec3d(0, 0, 150), new Vec3d(0.1, 0, 0), new Vec3d(0, -1, 0), 1)),
                new JointSpec3D("e2", JointMotionKind.Revolute, ExternalAxisRole.Positioner, -0.6, -3, 3, null, new UrdfJointParams(new Vec3d(0, 0, 50), Vec3d.Zero, new Vec3d(0, 0, -1), 1))
            ]);
        var fkPos = NdofKinematics3D.ComputeFk(posModel, [0.2, -0.3, 0.5, 0.4, -0.6]);
        var expectedWp = RigidTransform3d.FromXyzRpy(new Vec3d(1000, 0, 200), new Vec3d(0, 0, Math.PI * 0.5))
            .Multiply(RigidTransform3d.FromXyzRpy(new Vec3d(0, 0, 150), new Vec3d(0.1, 0, 0)))
            .Multiply(new RigidTransform3d(Mat3d.FromAxisAngle(new Vec3d(0, -1, 0), 0.4), Vec3d.Zero))
            .Multiply(RigidTransform3d.FromXyzRpy(new Vec3d(0, 0, 50), Vec3d.Zero))
            .Multiply(new RigidTransform3d(Mat3d.FromAxisAngle(new Vec3d(0, 0, -1), -0.6), Vec3d.Zero))
            .Multiply(RigidTransform3d.FromXyzRpy(new Vec3d(0, 0, 100), new Vec3d(0, Math.PI * 0.25, 0)))
            .Multiply(posModel.Positioner.WorkpieceMount);
        Check(fkPos.WorldWorkpiece.ApproxEquals(expectedWp, 1e-9, 1e-12), "Positioner non-zero RPY/mount FK mismatch");
        Check(fkPos.WorldWorkpiece.Multiply(fkPos.WorkpieceRelativeTcp).ApproxEquals(fkPos.WorldTcp, 1e-9, 1e-12));

        // U3-3: ClearOverlays removes ghost nodes + OBB violation & seam endpoint changes emit ChangedNodeIds
        var b = new Scene3DFrameBuilder();
        var zOk = SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new(-10, -10, 0), new(10, 10, 20), isViolation: false);
        b.AddObb(zOk);
        b.AddWeldSeamTrail(new WeldSeamTrail3D("s1", "base", [new Vec3d(0, 0, 0), new Vec3d(100, 0, 0)], true, "n1"));
        b.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("e1", "base", Vec3d.Zero, new Vec3d(50, 50, 50), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.09)));
        var snap1 = b.BuildDiffSnapshot(1, 100);
        Check(snap1.Nodes.Count == 3);
        // SPEC MAJOR-2: Changing ONLY yaw bound in MaxRpyDeviationRad must trigger ChangedNodeIds AND replace-by-ID avoids duplicates!
        b.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("e1", "base", Vec3d.Zero, new Vec3d(50, 50, 50), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.12)));
        b.AddObb(zOk);
        b.AddWeldSeamTrail(new WeldSeamTrail3D("s1", "base", [new Vec3d(0, 0, 0), new Vec3d(100, 0, 0)], true, "n1"));
        var snapRpy = b.BuildDiffSnapshot(2, 108);
        Check(snapRpy.ChangedNodeIds.Count == 1 && snapRpy.ChangedNodeIds[0] == "env:e1", "RPY deviation bound update must trigger ChangedNodeIds");
        Check(snapRpy.Obbs.Count == 1 && snapRpy.WeldSeamTrails.Count == 1 && snapRpy.PoseEnvelopes.Count == 1, "Overlay replace-by-ID must not accumulate duplicates");
        // Negative AllowedPoseEnvelope validations
        CheckThrows<InvalidDataException>(() => b.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("bad1", "base", Vec3d.Zero, new Vec3d(0, 10, 10), Mat3d.Identity, new Vec3d(0.1, 0.1, 0.1))), "zero half-extents");
        CheckThrows<InvalidDataException>(() => b.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("bad2", "base", Vec3d.Zero, new Vec3d(10, 10, 10), new Mat3d(2, 0, 0, 0, 1, 0, 0, 0, 1), new Vec3d(0.1, 0.1, 0.1))), "non-orthonormal rotation");
        CheckThrows<InvalidDataException>(() => b.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("bad3", "base", Vec3d.Zero, new Vec3d(10, 10, 10), Mat3d.Identity, new Vec3d(0.1, -0.01, 0.1))), "negative pitch deviation");
        CheckThrows<InvalidDataException>(() => b.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("bad4", "base", Vec3d.Zero, new Vec3d(10, 10, 10), Mat3d.Identity, new Vec3d(double.NaN, 0.1, 0.1))), "NaN roll deviation");

        // Flip IsViolation false -> true -> must appear in ChangedNodeIds
        b.ClearOverlays();
        b.AddObb(zOk with { IsViolation = true });
        b.AddWeldSeamTrail(new WeldSeamTrail3D("s1", "base", [new Vec3d(0, 0, 0), new Vec3d(150, 10, 0)], true, "n1"));
        var snap2 = b.BuildDiffSnapshot(3, 116);
        Check(snap2.ChangedNodeIds.Contains("obb:WorkspaceZone:zone_1"), "OBB IsViolation flip must trigger ChangedNodeIds");
        Check(snap2.ChangedNodeIds.Contains("seam:s1"), "Seam trail endpoint edit must trigger ChangedNodeIds");
        Check(snap2.RemovedNodeIds.Contains("env:e1"), "ClearOverlays must remove dropped env:e1 node");
        b.ClearOverlays();
        var snap3 = b.BuildDiffSnapshot(4, 132);
        Check(snap3.Nodes.Count == 0 && snap3.RemovedNodeIds.Count == 2, "ClearOverlays must leave 0 ghost nodes");

        // U3 MINORs: DISABLED zone with id==0 & min==max, URDF midpoint/duplicate/overflow, YAML Dh.Sign/family/standard_dh-track/home_position len
        const string disZonesJson = """{"schema_version":"workspace-zones/0.1","units":{"length":"mm","angle":"rad"},"cartesian_zones":[{"id":0,"mode":"DISABLED","origin_xyz_mm":[0,0,0],"origin_rpy_rad":[0,0,0],"min_xyz_mm":[0,0,0],"max_xyz_mm":[0,0,0]},{"id":0,"mode":"DISABLED","origin_xyz_mm":[0,0,0],"origin_rpy_rad":[0,0,0],"min_xyz_mm":[0,0,0],"max_xyz_mm":[0,0,0]}]}""";
        var disZones = SceneObbParser.ParseWorkspaceZoneObbsFromJson(disZonesJson, violatedZoneId: 0);
        Check(disZones.Count == 2 && disZones.All(z => z.ModeOrKind == "DISABLED" && !z.IsViolation));
        CheckThrows<InvalidDataException>(() => SceneObbParser.BuildWorkspaceZoneObb(0, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, Vec3d.Zero, new Vec3d(10, 10, 10)), "active zone id=0");

        const string urdfMid = "<robot name=\"m\"><link name=\"b\"/><link name=\"l1\"/><link name=\"l2\"/><link name=\"l3\"/><joint name=\"j1\" type=\"prismatic\"><parent link=\"b\"/><child link=\"l1\"/><origin xyz=\"0 0 0\" rpy=\"0 0 0\"/><axis xyz=\"1 0 0\"/><limit lower=\"0.2\" upper=\"0.8\"/></joint><joint name=\"j2\" type=\"revolute\"><parent link=\"l1\"/><child link=\"l2\"/><origin xyz=\"0 0 0\" rpy=\"0 0 0\"/><axis xyz=\"0 0 1\"/><limit lower=\"-1\" upper=\"1\"/></joint><joint name=\"j3\" type=\"revolute\"><parent link=\"l2\"/><child link=\"l3\"/><origin xyz=\"0 0 0\" rpy=\"0 0 0\"/><axis xyz=\"0 0 1\"/><limit lower=\"-1\" upper=\"1\"/></joint></robot>";
        Check(Math.Abs(RobotPackageAndMeshLoader.ParseRosUrdf(urdfMid).Joints[0].HomeSi - 0.5) < 1e-9, "URDF non-zero-range must default HomeSi to midpoint");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRosUrdf(urdfMid.Replace("name=\"j2\"", "name=\"j1\"")), "duplicate URDF joint name");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRosUrdf(urdfMid.Replace("name=\"j2\"", "name=\"\"")), "empty URDF joint name");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRosUrdf(urdfMid.Replace("xyz=\"0 0 0\"", "xyz=\"1e307 0 0\"")), "URDF m->mm overflow");

        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(yamlExtNoRole.Replace("convention: urdf_ndof", "convention: urdf_ndof\n  family: delta")), "family: delta rejected");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(yamlExtNoRole.Replace("convention: urdf_ndof", "convention: urdf_ndof\n  family: dual_arm")), "family: dual_arm rejected");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(yamlExtNoRole.Replace("home_position: [0, 0, 150]", "home_position: [0, 0]")), "home_position length mismatch");
        const string badDhYaml = """
            name: bad_dh
            kinematics:
              convention: standard_dh
              tcp_xyz_mm: [0, 0, 0]
              tcp_rpy_deg: [0, 0, 0]
              joints:
                - name: j1
                  revolute: true
                  dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: 2}
                  limits: {q_min_deg: -90, q_max_deg: 90}
                - name: j2
                  revolute: true
                  dh: {a_mm: 100, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}
                  limits: {q_min_deg: -90, q_max_deg: 90}
                - name: j3
                  revolute: true
                  dh: {a_mm: 100, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}
                  limits: {q_min_deg: -90, q_max_deg: 90}
                - name: j4
                  revolute: true
                  dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: 1}
                  limits: {q_min_deg: -90, q_max_deg: 90}
                - name: j5
                  revolute: true
                  dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: 1}
                  limits: {q_min_deg: -90, q_max_deg: 90}
                - name: j6
                  revolute: true
                  dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: 1}
                  limits: {q_min_deg: -90, q_max_deg: 90}
            """;
        Check(RobotPackageAndMeshLoader.ParseRobotYaml(badDhYaml.Replace("sign: 2", "sign: 1")).ArmDof == 6);
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(badDhYaml), "DH sign != +-1 rejected");
        string dhWithTrack = badDhYaml.Replace("sign: 2", "sign: 1") + "\nexternal_axes:\n  joints:\n    - name: trk1\n      type: prismatic\n      urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0]}\n      limits: {q_min_mm: 0, q_max_mm: 1000}\n";
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(dhWithTrack), "standard_dh with prismatic track rejected");

        // Round-2 MAJOR-2: missing DH keys -> InvalidDataException (not KeyNotFoundException) & dynamic nestedIndent (2-space + deep block YAML)
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(badDhYaml.Replace("a_mm: 0, ", "").Replace("sign: 2", "sign: 1")), "inline DH missing a_mm -> InvalidDataException");
        string blockMissingDh = badDhYaml.Replace("sign: 2", "sign: 1").Replace("dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: 1}", "dh:\n        alpha_deg: 0\n        d_mm: 100");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(blockMissingDh), "block DH missing a_mm -> InvalidDataException");

        const string yaml2Space = """
            name: indent_2space_test
            kinematics:
              convention: urdf_ndof
              tcp_xyz_mm: [0, 0, 0]
              tcp_rpy_deg: [0, 0, 0]
              joints:
              - name: j1
                type: revolute
                urdf:
                  origin_xyz_mm: [0, 0, 100]
                  origin_rpy_deg: [0, 0, 0]
                  axis: [0, 0, 1]
                limits:
                  q_min_deg: -45
                  q_max_deg: 45
              - name: j2
                type: revolute
                urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1]}
                limits: {q_min_deg: -60, q_max_deg: 60}
              - name: j3
                type: revolute
                urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1]}
                limits: {q_min_deg: -75, q_max_deg: 75}
            """;
        var m2sp = RobotPackageAndMeshLoader.ParseRobotYaml(yaml2Space);
        Check(Math.Abs(m2sp.Joints[0].MinSi - (-45.0 * Math.PI / 180.0)) < 1e-9 && Math.Abs(m2sp.Joints[0].MaxSi - (45.0 * Math.PI / 180.0)) < 1e-9,
            "2-space YAML block limits must not be dropped");

        const string yamlDeep = """
            name: indent_deep_test
            kinematics:
              convention: urdf_ndof
              tcp_xyz_mm: [0, 0, 0]
              tcp_rpy_deg: [0, 0, 0]
              joints:
                  - name: j1
                    type: revolute
                    urdf:
                      origin_xyz_mm: [0, 0, 100]
                      origin_rpy_deg: [0, 0, 0]
                      axis: [0, 0, 1]
                    limits:
                      q_min_deg: -30
                      q_max_deg: 30
                  - name: j2
                    type: revolute
                    urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1]}
                    limits: {q_min_deg: -60, q_max_deg: 60}
                  - name: j3
                    type: revolute
                    urdf: {origin_xyz_mm: [100, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1]}
                    limits: {q_min_deg: -75, q_max_deg: 75}
            """;
        var mDeep = RobotPackageAndMeshLoader.ParseRobotYaml(yamlDeep);
        Check(Math.Abs(mDeep.Joints[0].MinSi - (-30.0 * Math.PI / 180.0)) < 1e-9 && Math.Abs(mDeep.Joints[0].MaxSi - (30.0 * Math.PI / 180.0)) < 1e-9,
            "Deep-indented YAML block limits must not be swallowed into urdf");

        // Round-2 MINOR-3 & SPEC-R2-MINOR-01: non-object units, OBB out-of-bounds world center, NaN seam point
        const string badUnitsWz = """{"schema_version":"workspace-zones/0.1","units":"inches","cartesian_zones":[]}""";
        CheckThrows<InvalidDataException>(() => SceneObbParser.ParseWorkspaceZoneObbsFromJson(badUnitsWz), "non-object units in workspace-zones");
        CheckThrows<InvalidDataException>(() => SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", new Vec3d(2e6, 0, 0), Vec3d.Zero, new(-10, -10, -10), new(10, 10, 10)), "OBB world center > 1e6 mm");
        CheckThrows<InvalidDataException>(() => new Scene3DFrameBuilder().AddWeldSeamTrail(new WeldSeamTrail3D("s_nan", "base", [new Vec3d(double.NaN, 0, 0)], true)), "NaN seam point");

        // U3-4: Windows ADS path rejection & orphan ASCII STL vertex rejection
        string adsDir = Path.Combine(Path.GetTempPath(), "robothmi_ads_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(adsDir);
        try
        {
            File.WriteAllBytes(Path.Combine(adsDir, "good.stl"), BuildBinaryStl(1));
            CheckThrows<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.ResolveSafePath(adsDir, "good.stl::$DATA"), "NTFS ADS path");
        }
        finally { try { Directory.Delete(adsDir, recursive: true); } catch { } }
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseStl(Encoding.ASCII.GetBytes("solid bad\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendfacet\nendsolid bad\n")), "orphan ASCII STL vertices without facet normal");
    }

    private static void TestLiveCppDaemonFkParityAll6Fixtures()
    {
        string? daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? repoRoot = Environment.GetEnvironmentVariable("ROBOTHMI_REPO_ROOT");
        if (string.IsNullOrWhiteSpace(daemonExe) || string.IsNullOrWhiteSpace(repoRoot) || !File.Exists(daemonExe))
        {
            Console.WriteLine("[B23-U3] Live C# vs C++ FK parity skipped (set ROBOTHMI_DAEMON_EXE & ROBOTHMI_REPO_ROOT to execute)");
            return;
        }

        var fixtures = new (string RelDir, string FileName, bool TestJog, int JogAxis, double JogStep)[]
        {
            (@"repo-core-kernel\tests\fixtures", "robot_package_valid.yaml", false, 0, 0),
            (@"repo-core-kernel\tests\fixtures", "robot_package_8axis_valid.yaml", false, 0, 0),
            (@"repo-controller-app\tests\fixtures", "ndof_scara_4dof.yaml", true, 3, 20.0),
            (@"repo-controller-app\tests\fixtures", "ndof_gantry_ppprr_5dof.yaml", true, 0, 50.0),
            (@"repo-controller-app\tests\fixtures", "ndof_cobot_7r.yaml", true, 0, 5.0),
            (@"repo-controller-app\tests\fixtures", "ndof_workcell_6r_track_pos_9dof.yaml", true, 6, 40.0),
            (@"repo-controller-app\tests\fixtures", "robot_package_e2_valid.yaml", true, 0, 5.0)
        };

        foreach (var fx in fixtures)
        {
            string dir = Path.Combine(repoRoot, fx.RelDir);
            string stem = Path.GetFileNameWithoutExtension(fx.FileName);
            var model = RobotPackageAndMeshLoader.LoadRobotYaml(dir, fx.FileName);
            string tmpData = Path.Combine(Path.GetTempPath(), $"b23_u3_fk_{stem}_{Guid.NewGuid():N}");
            string jobsDir = Path.Combine(tmpData, "jobs"), toolsDir = Path.Combine(tmpData, "tools"), dataDir = Path.Combine(tmpData, "data");
            string readyFile = Path.Combine(tmpData, "ready.json"), stopFile = Path.Combine(tmpData, "stop.flag");
            Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir); Directory.CreateDirectory(dataDir);
            var psi = new ProcessStartInfo(daemonExe)
            {
                WorkingDirectory = Path.GetDirectoryName(daemonExe)!,
                UseShellExecute = false, RedirectStandardOutput = true, RedirectStandardError = true, CreateNoWindow = true
            };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", dir,
                "--initial-model", stem, "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataDir,
                "--ready-file", readyFile, "--stop-file", stopFile, "--cycle-sleep-us", "300", "--max-runtime-ms", "60000" })
                psi.ArgumentList.Add(a);
            using var proc = Process.Start(psi) ?? throw new InvalidOperationException($"Failed to start daemon for {stem}");
            var errTask = proc.StandardError.ReadToEndAsync();
            try
            {
                string repEp = "", pubEp = "";
                var deadline = Stopwatch.StartNew();
                while (deadline.ElapsedMilliseconds < 8000)
                {
                    if (proc.HasExited) throw new InvalidOperationException($"Daemon exited early for {stem}: {errTask.GetAwaiter().GetResult()}");
                    if (File.Exists(readyFile))
                    {
                        try
                        {
                            var o = JsonNode.Parse(File.ReadAllText(readyFile, Encoding.UTF8)) as JsonObject;
                            if (o?["rep_endpoint"]?.GetValue<string>() is { Length: > 0 } r && o?["pub_endpoint"]?.GetValue<string>() is { Length: > 0 } p)
                            { repEp = r; pubEp = p; break; }
                        }
                        catch { }
                    }
                    Thread.Sleep(50);
                }
                Check(repEp.Length > 0, $"Daemon did not write ready file for {stem}");

                using var cli = new ZmtpIpcV11Client(staleTimeoutMs: 1000);
                var hello = cli.Connect(repEp, pubEp, 2000, IpcCodec.SchemaV11);
                Check(hello.NegotiatedVersion is "ipc/1.1" or "ipc/1.0", $"Handshake failed for {stem}");

                var jpHome = IpcCodec.TryReadJointPositions(cli.SendRaw("GET_JOINT_POSITIONS").Payload);
                Check(jpHome is { Q11: not null }, $"GET_JOINT_POSITIONS failed for {stem}");
                var (posErrHome, rotErrHome) = AssertFkMatchesDaemon(model, jpHome!, stem, "HOME");

                double posErrMoved = -1, rotErrMoved = -1;
                if (fx.TestJog)
                {
                    var hRes = cli.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.10 });
                    Check(hRes.IsOk, $"START_HOMING failed for {stem}: {hRes.ErrorCode}");
                    WaitUntilHomed(cli);
                    double qBefore = jpHome!.Q11![fx.JogAxis];
                    double wireDelta = model.Joints[fx.JogAxis].Kind == JointMotionKind.Prismatic
                        ? HmiUnits.MmToMeters(fx.JogStep) : HmiUnits.DegToRad(fx.JogStep);
                    var jogPayload = new JsonObject { ["joint_idx"] = fx.JogAxis, ["delta_rad"] = wireDelta, ["speed_scale"] = 0.10 };
                    var jRes = cli.SendRaw("JOG_JOINT", jogPayload);
                    Check(jRes.IsOk, $"JOG_JOINT failed for {stem}: {jRes.ErrorCode}");
                    Thread.Sleep(250);
                    cli.SendJogStop();
                    Thread.Sleep(100);
                    var jpMoved = IpcCodec.TryReadJointPositions(cli.SendRaw("GET_JOINT_POSITIONS").Payload);
                    Check(jpMoved is { Q11: not null } && Math.Abs(jpMoved.Q11![fx.JogAxis] - qBefore) > 1e-4, $"Axis {fx.JogAxis} did not move on {stem}");
                    (posErrMoved, rotErrMoved) = AssertFkMatchesDaemon(model, jpMoved!, stem, "MOVED");
                }
                Console.WriteLine($"[B23-U3-LIVE-FK] {fx.FileName}: home_pos_err={posErrHome:E3}mm home_rot_err={rotErrHome:E3}rad" +
                    (fx.TestJog ? $" | moved_pos_err={posErrMoved:E3}mm moved_rot_err={rotErrMoved:E3}rad" : ""));
            }
            finally
            {
                try { File.WriteAllText(stopFile, "stop"); } catch { }
                try { if (!proc.WaitForExit(1500) && !proc.HasExited) { proc.Kill(entireProcessTree: true); proc.WaitForExit(3000); } } catch { }
                try { Directory.Delete(tmpData, recursive: true); } catch { }
            }
        }
        Console.WriteLine("[B23-U3] Live C# vs C++ FK parity (< 1e-3 mm) ALL 6+1 FIXTURES PASSED");
    }

    private static (double PosErrMm, double RotErrRad) AssertFkMatchesDaemon(RobotKinematicsModel3D model, JointPositionsDto jp, string stem, string label)
    {
        var fk = NdofKinematics3D.ComputeFk(model, jp.Q11);
        var daemonP = new Vec3d(jp.TcpXyzMm[0], jp.TcpXyzMm[1], jp.TcpXyzMm[2]);
        var daemonR = Mat3d.FromRpy(new Vec3d(jp.TcpRpyRad[0], jp.TcpRpyRad[1], jp.TcpRpyRad[2]));
        double posErrMm = (fk.WorldTcp.P - daemonP).Length;
        var rDiff = fk.WorldTcp.R.Transpose().Multiply(daemonR);
        double trace = Math.Clamp((rDiff.M00 + rDiff.M11 + rDiff.M22 - 1.0) * 0.5, -1.0, 1.0);
        double rotErrRad = Math.Acos(trace);
        Check(posErrMm < 1e-3, $"FK pos err on {stem} ({label}): {posErrMm:F6} mm >= 1e-3 mm (C#={fk.WorldTcp.P}, C++={daemonP})");
        Check(rotErrRad < 1e-5, $"FK rot err on {stem} ({label}): {rotErrRad:E3} rad >= 1e-5 rad");
        return (posErrMm, rotErrRad);
    }

    private static void WaitUntilHomed(ZmtpIpcV11Client cli)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 5000)
        {
            var io = IpcCodec.TryReadIoState(cli.SendRaw("GET_IO_STATE").Payload);
            if (io is { IsHomed: true }) return;
            Thread.Sleep(50);
        }
        throw new InvalidOperationException("Timed out waiting for daemon homing.");
    }

    private static byte[] BuildBinaryStl(int triCount, string headerPrefix = "binary_stl")
    {
        var buf = new byte[84 + triCount * 50];
        Encoding.ASCII.GetBytes(headerPrefix).CopyTo(buf, 0);
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), (uint)triCount);
        for (int t = 0; t < triCount; t++)
        {
            int o = 84 + t * 50;
            BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 8, 4), 1.0f); // normal Z
            BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 12, 4), t);
            BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 24, 4), t + 1.0f);
            BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(o + 40, 4), 1.0f);
        }
        return buf;
    }
}
