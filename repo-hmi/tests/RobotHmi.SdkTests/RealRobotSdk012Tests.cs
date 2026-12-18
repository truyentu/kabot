using System.Reflection;
using System.Runtime.CompilerServices;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.SdkTests;

internal static class RealRobotSdk012Tests
{
    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    { if (!cond) throw new InvalidOperationException("SDK-012 TEST FAILED: " + msg); }

    private static void CheckThrows<TEx>(Action action, string label) where TEx : Exception
    {
        try { action(); } catch (TEx) { return; }
        throw new InvalidOperationException($"SDK-012 TEST FAILED: Expected {typeof(TEx).Name} for {label}");
    }

    public static void RunAll()
    {
        var cases = new (string Name, Action Fn)[]
        {
            (nameof(TestAbi010And011BackwardCompatibility), TestAbi010And011BackwardCompatibility),
            (nameof(TestRealRobotPackagesBaseMeshAnd21StlsFromRoot), TestRealRobotPackagesBaseMeshAnd21StlsFromRoot),
            (nameof(TestRosUrdfBaseMeshAndFailClosedLoader), TestRosUrdfBaseMeshAndFailClosedLoader),
            (nameof(TestTrackMountedBaseNodeFollowsCarriage), TestTrackMountedBaseNodeFollowsCarriage),
            (nameof(TestWorkpieceAttachmentOnRotatingPositionerE1AndE2), TestWorkpieceAttachmentOnRotatingPositionerE1AndE2),
            (nameof(TestWorkpieceAttachmentFailClosedAndDetachSemantics), TestWorkpieceAttachmentFailClosedAndDetachSemantics),
            (nameof(TestLegacyGeneric6AxisE2NonRegression), TestLegacyGeneric6AxisE2NonRegression),
        };
        var failures = new List<string>();
        foreach (var (name, fn) in cases)
        {
            try { fn(); }
            catch (Exception ex) { failures.Add($"{name}: {ex.Message}"); }
        }
        if (failures.Count > 0)
            throw new InvalidOperationException($"SDK-012 FAILED ({failures.Count}/{cases.Length}):\n - " + string.Join("\n - ", failures));
        Console.WriteLine($"[HMI-SDK-012] Scene3D base_mesh & E1 workpiece tests PASSED ({cases.Length}/{cases.Length})");
    }

    private static string FindRepoControllerRobotsDir()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            string candidate = Path.Combine(dir.FullName, "repo-controller-app", "config", "robots");
            if (Directory.Exists(candidate)) return candidate;
            dir = dir.Parent;
        }
        throw new DirectoryNotFoundException("Could not locate repo-controller-app/config/robots from AppContext.BaseDirectory.");
    }

    private static string FindRepoControllerFixturesDir()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            string candidate = Path.Combine(dir.FullName, "repo-controller-app", "tests", "fixtures");
            if (Directory.Exists(candidate)) return candidate;
            dir = dir.Parent;
        }
        throw new DirectoryNotFoundException("Could not locate repo-controller-app/tests/fixtures from AppContext.BaseDirectory.");
    }

    private static void TestAbi010And011BackwardCompatibility()
    {
        // Exact 11-parameter RobotKinematicsModel3D .ctor & Deconstruct from 0.1.0/0.1.1 must remain untouched in IL
        var tModel = typeof(RobotKinematicsModel3D);
        var ctor11 = tModel.GetConstructor([
            typeof(string), typeof(KinematicsConventionKind), typeof(int), typeof(int), typeof(int),
            typeof(Vec3d), typeof(Vec3d), typeof(Vec3d), typeof(Vec3d),
            typeof(PositionerConfig3D), typeof(IReadOnlyList<JointSpec3D>)
        ]);
        Check(ctor11 is not null, "0.1.0/0.1.1 11-param RobotKinematicsModel3D .ctor must be preserved");
        var deconstruct11 = tModel.GetMethods(BindingFlags.Public | BindingFlags.Instance)
            .SingleOrDefault(m => m.Name == "Deconstruct" && m.GetParameters().Length == 11);
        Check(deconstruct11 is not null, "0.1.0/0.1.1 11-param RobotKinematicsModel3D.Deconstruct must be preserved");
        var baseProp = tModel.GetProperty(nameof(RobotKinematicsModel3D.BaseMeshPath));
        Check(baseProp is not null && baseProp.PropertyType == typeof(string), "BaseMeshPath property must exist");

        // Exact 0.1.0/0.1.1 Scene3DFrameBuilder public method signatures preserved
        var tBuilder = typeof(Scene3DFrameBuilder);
        Check(tBuilder.GetMethod(nameof(Scene3DFrameBuilder.SetRobotState), [typeof(RobotKinematicsModel3D), typeof(FkResult3D)]) is not null);
        Check(tBuilder.GetMethod(nameof(Scene3DFrameBuilder.ClearOverlays), Type.EmptyTypes) is not null);
        Check(tBuilder.GetMethod(nameof(Scene3DFrameBuilder.UpsertNode), [typeof(SceneNodeSnapshot)]) is not null);
        Check(tBuilder.GetMethod(nameof(Scene3DFrameBuilder.RemoveNode), [typeof(string)]) is not null);
        Check(tBuilder.GetMethod(nameof(Scene3DFrameBuilder.BuildDiffSnapshot), [typeof(ulong), typeof(long), typeof(double), typeof(double)]) is not null);

        // Verify record equality, GetHashCode, & `with` cloning include BaseMeshPath
        var m0 = new RobotKinematicsModel3D("r", KinematicsConventionKind.UrdfNdof, 3, 0, 0,
            Vec3d.Zero, Vec3d.Zero, Vec3d.Zero, Vec3d.Zero, PositionerConfig3D.Empty, Array.Empty<JointSpec3D>());
        Check(m0.BaseMeshPath is null);
        var m1 = m0 with { BaseMeshPath = "meshes/base.stl" };
        var m2 = m0 with { BaseMeshPath = "meshes/base.stl" };
        Check(m1.BaseMeshPath == "meshes/base.stl");
        Check(m0 != m1 && m1 == m2 && m1.GetHashCode() == m2.GetHashCode(), "Record equality & hashcode must honor BaseMeshPath");

        // Verify Assembly version reflects 0.1.6
        var ver = typeof(RobotKinematicsModel3D).Assembly.GetName().Version;
        Check(ver is not null && ver.Major == 0 && ver.Minor == 1 && ver.Build == 6 && ver.Revision == 0, $"Expected assembly version 0.1.6.0, got {ver}");
    }

    private static void TestRealRobotPackagesBaseMeshAnd21StlsFromRoot()
    {
        string robotsDir = FindRepoControllerRobotsDir();
        var specs = new (string Yaml, string ExpectedName, string ExpectedBaseMesh, Vec3d ExpectedZeroFlange)[]
        {
            ("yaskawa_ma2010.yaml", "Yaskawa_MA2010", "meshes/yaskawa_ma2010/base_link.stl", new Vec3d(1332.0, 0.0, 1465.0)),
            ("kuka_kr10r1420.yaml", "KUKA_KR10_R1420", "meshes/kuka_kr10r1420/base_link.stl", new Vec3d(1500.0, 0.0, 470.0)),
            ("yaskawa_gp110.yaml", "Yaskawa_GP110", "meshes/yaskawa_gp110/base_link.stl", new Vec3d(1540.0, 0.0, 1645.0)),
        };

        int totalStls = 0;
        foreach (var (yaml, expName, expBase, expFlange) in specs)
        {
            var model = RobotPackageAndMeshLoader.LoadRobotYaml(robotsDir, yaml);
            Check(model.Name == expName, $"Unexpected name {model.Name} != {expName}");
            Check(model.BaseMeshPath == expBase, $"Unexpected BaseMeshPath {model.BaseMeshPath} != {expBase}");
            Check(model.ArmDof == 6 && model.ExtDof == 0 && model.Joints.Count == 6);

            var meshes = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(robotsDir, model);
            Check(meshes.Count == 7, $"{expName}: expected 7/7 visual STLs, got {meshes.Count}");
            Check(meshes.ContainsKey(expBase), $"{expName}: missing base mesh key {expBase}");
            foreach (var j in model.Joints)
            {
                Check(!string.IsNullOrWhiteSpace(j.VisualMeshPath) && meshes.ContainsKey(j.VisualMeshPath!), $"{expName}: missing joint mesh {j.Name}");
                var m = meshes[j.VisualMeshPath!];
                Check(m.TriangleCount is >= 1 and <= RobotPackageAndMeshLoader.MaxStlTriangles);
            }
            if (expName == "KUKA_KR10_R1420")
                Check(meshes[expBase].TriangleCount <= 32_000, $"KR10 base_link.stl tris {meshes[expBase].TriangleCount} > 32000");
            totalStls += meshes.Count;

            // Verify q=0 flange FK parity & Scene3DFrameBuilder emits robot:base + 6 link nodes
            var fk0 = NdofKinematics3D.ComputeFk(model, new double[6]);
            Check(fk0.WorldFlange.P.ApproxEquals(expFlange, 1e-6), $"{expName} flange {fk0.WorldFlange.P} != {expFlange}");

            var builder = new Scene3DFrameBuilder();
            builder.SetRobotState(model, fk0);
            var snap = builder.BuildDiffSnapshot(1, 100);
            var baseNode = snap.Nodes.SingleOrDefault(n => n.NodeId == "robot:base");
            Check(baseNode is not null, $"{expName}: robot:base node must be emitted");
            Check(baseNode!.Kind == SceneNodeKind.RobotLink && baseNode.MeshKey == expBase && baseNode.Tag == "base_link");
            Check(baseNode.WorldTransform.ApproxEquals(RigidTransform3d.Identity, 1e-9, 1e-9));
            Check(snap.Nodes.Count(n => n.NodeId.StartsWith("robot:joint:", StringComparison.Ordinal)) == 6);
        }
        Check(totalStls == 21, $"Expected 21 STLs across 3 real robots, loaded {totalStls}");
    }

    private static void TestRosUrdfBaseMeshAndFailClosedLoader()
    {
        const string urdf =
            "<robot name=\"urdf_base_test\">" +
            "<link name=\"base_link\"><visual><geometry><mesh filename=\"meshes/base.stl\"/></geometry></visual></link>" +
            "<link name=\"l1\"><visual><geometry><mesh filename=\"meshes/l1.stl\"/></geometry></visual></link>" +
            "<link name=\"l2\"/><link name=\"l3\"/>" +
            "<joint name=\"j1\" type=\"revolute\"><parent link=\"base_link\"/><child link=\"l1\"/><origin xyz=\"0 0 0.5\" rpy=\"0 0 0\"/><axis xyz=\"0 0 1\"/></joint>" +
            "<joint name=\"j2\" type=\"revolute\"><parent link=\"l1\"/><child link=\"l2\"/><origin xyz=\"0.3 0 0\" rpy=\"0 0 0\"/><axis xyz=\"0 1 0\"/></joint>" +
            "<joint name=\"j3\" type=\"revolute\"><parent link=\"l2\"/><child link=\"l3\"/><origin xyz=\"0.2 0 0\" rpy=\"0 0 0\"/><axis xyz=\"0 1 0\"/></joint>" +
            "</robot>";
        var model = RobotPackageAndMeshLoader.ParseRosUrdf(urdf);
        Check(model.BaseMeshPath == "meshes/base.stl", $"URDF root link mesh expected meshes/base.stl, got {model.BaseMeshPath}");
        Check(model.Joints[0].VisualMeshPath == "meshes/l1.stl");

        // YAML base_visual_mesh alias, indent-2 kinematics.base_mesh, empty base_mesh -> null, stale topSec safety
        const string aliasYaml =
            "name: alias_test\nbase_visual_mesh: \"meshes/yaskawa_ma2010/base_link.stl\"\nkinematics:\n  convention: urdf_ndof\n  joints:\n" +
            "    - name: j1\n      type: revolute\n      urdf: {origin_xyz_mm: [0,0,100], origin_rpy_deg: [0,0,0], axis: [0,0,1], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "    - name: j2\n      type: revolute\n      urdf: {origin_xyz_mm: [0,0,100], origin_rpy_deg: [0,0,0], axis: [0,1,0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "    - name: j3\n      type: revolute\n      urdf: {origin_xyz_mm: [0,0,100], origin_rpy_deg: [0,0,0], axis: [0,1,0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n";
        Check(RobotPackageAndMeshLoader.ParseRobotYaml(aliasYaml).BaseMeshPath == "meshes/yaskawa_ma2010/base_link.stl");
        Check(RobotPackageAndMeshLoader.ParseRobotYaml(aliasYaml.Replace("base_visual_mesh: \"meshes/yaskawa_ma2010/base_link.stl\"", "base_mesh: \"\"")).BaseMeshPath is null);
        Check(RobotPackageAndMeshLoader.ParseRobotYaml(aliasYaml.Replace("base_visual_mesh: \"meshes/yaskawa_ma2010/base_link.stl\"\nkinematics:\n", "kinematics:\n  base_mesh: meshes/yaskawa_ma2010/base_link.stl\n")).BaseMeshPath == "meshes/yaskawa_ma2010/base_link.stl");

        // URDF with no root <visual> or whitespace-only filename -> null; control char (\t/\n) -> InvalidDataException
        Check(RobotPackageAndMeshLoader.ParseRosUrdf(urdf.Replace("<visual><geometry><mesh filename=\"meshes/base.stl\"/></geometry></visual>", "")).BaseMeshPath is null);
        Check(RobotPackageAndMeshLoader.ParseRosUrdf(urdf.Replace("meshes/base.stl", "   ")).BaseMeshPath is null);
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRosUrdf(urdf.Replace("meshes/base.stl", "&#x09;meshes/base.stl")), "URDF tab control char in root mesh");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRosUrdf(urdf.Replace("meshes/l1.stl", "meshes/l1&#x0A;.stl")), "URDF newline control char in joint mesh");

        // Fail-closed on control char in base_mesh YAML
        const string badYaml =
            "name: bad\nbase_mesh: \"meshes/base\x01.stl\"\nkinematics:\n  convention: urdf_ndof\n  joints:\n" +
            "    - name: j1\n      type: revolute\n      urdf: {origin_xyz_mm: [0,0,100], origin_rpy_deg: [0,0,0], axis: [0,0,1], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "    - name: j2\n      type: revolute\n      urdf: {origin_xyz_mm: [0,0,100], origin_rpy_deg: [0,0,0], axis: [0,1,0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "    - name: j3\n      type: revolute\n      urdf: {origin_xyz_mm: [0,0,100], origin_rpy_deg: [0,0,0], axis: [0,1,0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n";
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.ParseRobotYaml(badYaml), "control char in YAML base_mesh");

        // Fail-closed path traversal, UNC/device rootDir, null joints, missing secondary mesh, and deduplication + immutability
        string robotsDir = FindRepoControllerRobotsDir();
        var evilModel = model with { BaseMeshPath = "../evil.stl" };
        CheckThrows<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(robotsDir, evilModel), "path traversal in BaseMeshPath");
        var noMeshModel = model with { BaseMeshPath = null, Joints = model.Joints.Select(j => j with { VisualMeshPath = null }).ToList() };
        foreach (var unc in new[] { @"\\host\share", "//host/share", @"\/host\share", @"/\host\share", @"\\?\C:\Windows" })
            CheckThrows<UnauthorizedAccessException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(unc, noMeshModel), $"UNC/device rootDir {unc}");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(robotsDir, model with { Joints = null! }), "null model.Joints");
        CheckThrows<InvalidDataException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(robotsDir, model with { Joints = [null!] }), "null joint element");
        CheckThrows<DirectoryNotFoundException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(Path.Combine(robotsDir, "does_not_exist_u2"), noMeshModel), "missing rootDir");
        var emptyDict = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(robotsDir, noMeshModel);
        Check(emptyDict.Count == 0 && emptyDict is not Dictionary<string, TriangleMesh3D>, "valid rootDir with 0 meshes returns read-only empty dict");

        // Deduplication & missing secondary mesh fail-closed
        const string sharedMesh = "meshes/yaskawa_ma2010/base_link.stl";
        var dupModel = model with { BaseMeshPath = sharedMesh, Joints = model.Joints.Select(j => j with { VisualMeshPath = sharedMesh }).ToList() };
        var dedup = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(robotsDir, dupModel);
        Check(dedup.Count == 1 && dedup.ContainsKey(sharedMesh), "Shared mesh keys must deduplicate");
        var missingSecondary = dupModel with { Joints = [dupModel.Joints[0] with { VisualMeshPath = "meshes/yaskawa_ma2010/no_such_link.stl" }, dupModel.Joints[1], dupModel.Joints[2]] };
        CheckThrows<FileNotFoundException>(() => RobotPackageAndMeshLoader.LoadRobotVisualMeshes(robotsDir, missingSecondary), "missing secondary STL must fail closed");
    }

    private static void TestTrackMountedBaseNodeFollowsCarriage()
    {
        const string trackYaml =
            "name: track_arm_6r\n" +
            "base_mesh: meshes/yaskawa_ma2010/base_link.stl\n" +
            "kinematics:\n" +
            "  convention: urdf_ndof\n" +
            "  family: ext_track_and_positioner\n" +
            "  tcp_xyz_mm: [0, 0, 100]\n" +
            "  tcp_rpy_deg: [0, 0, 0]\n" +
            "  joints:\n" +
            "    - name: j1\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 500], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n      limits: {q_min_deg: -180, q_max_deg: 180}\n" +
            "    - name: j2\n      type: revolute\n      urdf: {origin_xyz_mm: [150, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "    - name: j3\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 700], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "external_axes:\n" +
            "  joints:\n" +
            "    - name: track_x\n      type: prismatic\n      role: track\n      urdf: {origin_xyz_mm: [100, 200, 50], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}\n      limits: {q_min_mm: -2000, q_max_mm: 2000}\n";
        var model = RobotPackageAndMeshLoader.ParseRobotYaml(trackYaml);
        Check(model.ExtTrackCount == 1 && model.BaseMeshPath == "meshes/yaskawa_ma2010/base_link.stl");

        var builder = new Scene3DFrameBuilder();
        // Track at +1.25 m (+1250 mm along X) -> carriage at (1350, 200, 50)
        var fk = NdofKinematics3D.ComputeFk(model, [0.0, 0.0, 0.0, 1.25]);
        builder.SetRobotState(model, fk);
        var snap = builder.BuildDiffSnapshot(1, 100);
        var baseNode = snap.Nodes.Single(n => n.NodeId == "robot:base");
        Check(baseNode.WorldTransform.P.ApproxEquals(new Vec3d(1350.0, 200.0, 50.0), 1e-9), $"Track base pose {baseNode.WorldTransform.P} != (1350,200,50)");

        // Multi-track (ExtTrackCount == 2): base must follow 2nd track carriage
        string track2Yaml = trackYaml + "    - name: track_y\n      type: prismatic\n      role: track\n      urdf: {origin_xyz_mm: [0, 50, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}\n      limits: {q_min_mm: -2000, q_max_mm: 2000}\n";
        var model2 = RobotPackageAndMeshLoader.ParseRobotYaml(track2Yaml);
        Check(model2.ExtTrackCount == 2);
        var fk2 = NdofKinematics3D.ComputeFk(model2, [0.0, 0.0, 0.0, 1.0, -0.4]); // x=1100, y=200+50-400=-150, z=50
        builder.SetRobotState(model2, fk2);
        var baseNode2 = builder.BuildDiffSnapshot(2, 200).Nodes.Single(n => n.NodeId == "robot:base");
        Check(baseNode2.WorldTransform.P.ApproxEquals(new Vec3d(1100.0, -150.0, 50.0), 1e-9), $"2-track base pose {baseNode2.WorldTransform.P} != (1100,-150,50)");
    }

    private static void TestWorkpieceAttachmentOnRotatingPositionerE1AndE2()
    {
        const string posYaml =
            "name: arm_with_e1_e2\n" +
            "base_mesh: meshes/yaskawa_ma2010/base_link.stl\n" +
            "kinematics:\n" +
            "  convention: urdf_ndof\n" +
            "  family: ext_track_and_positioner\n" +
            "  tcp_xyz_mm: [0, 0, 100]\n" +
            "  tcp_rpy_deg: [0, 0, 0]\n" +
            "  joints:\n" +
            "    - name: j1\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 500], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n      limits: {q_min_deg: -180, q_max_deg: 180}\n" +
            "    - name: j2\n      type: revolute\n      urdf: {origin_xyz_mm: [150, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "    - name: j3\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 700], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}\n      limits: {q_min_deg: -90, q_max_deg: 90}\n" +
            "external_axes:\n" +
            "  base_xyz_mm: [-980, 0, 840]\n" +
            "  base_rpy_deg: [0, 0, 0]\n" +
            "  faceplate_xyz_mm: [0, 0, 120]\n" +
            "  faceplate_rpy_deg: [0, 0, 0]\n" +
            "  joints:\n" +
            "    - name: E1\n      type: rotary\n      role: positioner\n      urdf: {origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], sign: 1}\n      limits: {q_min_deg: -180, q_max_deg: 180}\n" +
            "    - name: E2\n      type: rotary\n      role: positioner\n      urdf: {origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], sign: 1}\n      limits: {q_min_deg: -360, q_max_deg: 360}\n";

        var model = RobotPackageAndMeshLoader.ParseRobotYaml(posYaml);
        var builder = new Scene3DFrameBuilder();
        var localOnFaceplate = RigidTransform3d.FromXyzRpy(new Vec3d(45.0, -30.0, 80.0), new Vec3d(0.1, -0.2, 0.3));
        var staticWorldPose = RigidTransform3d.FromXyzRpy(new Vec3d(500.0, 200.0, 0.0), Vec3d.Zero);

        // Attach before first SetRobotState, then sweep E1/E2 across 360 deg
        builder.SetAttachedWorkpiece("cad:workpiece", "cad_workpiece", localOnFaceplate, new Vec3d(150, 80, 40), WorkpieceAttachmentFrame.PositionerFaceplate, "workpiece");
        builder.SetAttachedWorkpiece("cad:fixture_static", "cad_fixture", staticWorldPose, new Vec3d(50, 50, 50), WorkpieceAttachmentFrame.WorldBase);

        ulong rev = 0;
        for (int deg = -180; deg <= 180; deg += 30)
        {
            double e1 = deg * Math.PI / 180.0;
            double e2 = (deg * 1.5) * Math.PI / 180.0;
            var fk = NdofKinematics3D.ComputeFk(model, [0.0, 0.0, 0.0, e1, e2]);
            builder.SetRobotState(model, fk);
            var snap = builder.BuildDiffSnapshot(++rev, (long)(rev * 16));
            var wpNode = snap.Nodes.Single(n => n.NodeId == "cad:workpiece");
            var expectedWorld = fk.WorldWorkpiece.Multiply(localOnFaceplate);
            Check(wpNode.Kind == SceneNodeKind.CustomMesh && wpNode.MeshKey == "cad_workpiece" && wpNode.Tag == "workpiece");
            Check(wpNode.WorldTransform.ApproxEquals(expectedWorld, 1e-9, 1e-9), $"E1={deg}deg mismatch: {wpNode.WorldTransform.P} vs {expectedWorld.P}");
            if (rev > 1) Check(snap.ChangedNodeIds.Contains("cad:workpiece"), "Rotating E1/E2 must mark cad:workpiece changed in diff snapshot");

            var fxNode = snap.Nodes.Single(n => n.NodeId == "cad:fixture_static");
            Check(fxNode.WorldTransform.ApproxEquals(staticWorldPose, 1e-9, 1e-9), "WorldBase attachment must not move with E1/E2");
        }

        // ClearOverlays must NOT remove attached workpieces
        builder.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new(-10, -10, 0), new(10, 10, 20)));
        builder.ClearOverlays();
        var afterClear = builder.BuildDiffSnapshot(++rev, 9999);
        Check(afterClear.Nodes.Any(n => n.NodeId == "cad:workpiece"), "ClearOverlays must preserve attached cad:workpiece");
        Check(afterClear.Nodes.Any(n => n.NodeId == "cad:fixture_static"), "ClearOverlays must preserve attached cad:fixture_static");

        // Verify 1-axis E1-only positioner + switching back to non-positioner robot resets workpiece to Identity * localPose
        string e1OnlyYaml = posYaml[..posYaml.IndexOf("    - name: E2", StringComparison.Ordinal)];
        var e1Model = RobotPackageAndMeshLoader.ParseRobotYaml(e1OnlyYaml);
        Check(e1Model.ExtDof == 1 && e1Model.Positioner.Configured);
        var bE1 = new Scene3DFrameBuilder();
        bE1.SetAttachedWorkpiece("cad:workpiece", "cad_workpiece", localOnFaceplate, new Vec3d(100, 100, 20), WorkpieceAttachmentFrame.PositionerFaceplate, "wp_e1");
        var fkE1 = NdofKinematics3D.ComputeFk(e1Model, [0.0, 0.0, 0.0, Math.PI / 3.0]);
        bE1.SetRobotState(e1Model, fkE1);
        bE1.SetHighlightedTag("wp_e1");
        var snapE1 = bE1.BuildDiffSnapshot(1, 100);
        var wpE1 = snapE1.Nodes.Single(n => n.NodeId == "cad:workpiece");
        Check(wpE1.Highlighted && wpE1.WorldTransform.ApproxEquals(fkE1.WorldWorkpiece.Multiply(localOnFaceplate), 1e-9, 1e-9));
        var ma = RobotPackageAndMeshLoader.LoadRobotYaml(FindRepoControllerRobotsDir(), "yaskawa_ma2010.yaml");
        bE1.SetRobotState(ma, NdofKinematics3D.ComputeFk(ma, new double[6]));
        var snapReset = bE1.BuildDiffSnapshot(2, 200);
        Check(!snapReset.Nodes.Any(n => n.NodeId == "robot:workpiece"), "Switching to non-positioner robot must remove robot:workpiece");
        Check(snapReset.Nodes.Single(n => n.NodeId == "cad:workpiece").WorldTransform.ApproxEquals(localOnFaceplate, 1e-9, 1e-9), "Switching to non-positioner robot must reset PositionerFaceplate workpiece to Identity*localPose");

        // ClearAttachedWorkpiece removes node cleanly and does NOT resurrect on next SetRobotState
        builder.ClearAttachedWorkpiece("cad:workpiece");
        var fkFinal = NdofKinematics3D.ComputeFk(model, [0.0, 0.0, 0.0, 0.5, -0.5]);
        builder.SetRobotState(model, fkFinal);
        var snapCleared = builder.BuildDiffSnapshot(++rev, 10016);
        Check(!snapCleared.Nodes.Any(n => n.NodeId == "cad:workpiece"), "Cleared workpiece must not resurrect after SetRobotState");
        Check(snapCleared.RemovedNodeIds.Contains("cad:workpiece"));
    }

    private static void TestWorkpieceAttachmentFailClosedAndDetachSemantics()
    {
        var builder = new Scene3DFrameBuilder();
        var validPose = RigidTransform3d.Identity;
        var badRot = new RigidTransform3d(new Mat3d(2, 0, 0, 0, 1, 0, 0, 0, 1), Vec3d.Zero);
        var reflectRot = new RigidTransform3d(new Mat3d(-1, 0, 0, 0, 1, 0, 0, 0, 1), Vec3d.Zero);
        var nanPose = new RigidTransform3d(Mat3d.Identity, new Vec3d(double.NaN, 0, 0));
        var hugePose = new RigidTransform3d(Mat3d.Identity, new Vec3d(2e6, 0, 0));

        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("", "m", validPose, new(10, 10, 10)), "empty nodeId");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("robot:base", "m", validPose, new(10, 10, 10)), "reserved robot: prefix");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("obb:x", "m", validPose, new(10, 10, 10)), "reserved obb: prefix");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("seam:s1", "m", validPose, new(10, 10, 10)), "reserved seam: prefix");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("env:e1", "m", validPose, new(10, 10, 10)), "reserved env: prefix");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("cad:wp", "", validPose, new(10, 10, 10)), "empty meshKey");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("cad:wp", "m", badRot, new(10, 10, 10)), "non-orthonormal rotation");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("cad:wp", "m", reflectRot, new(10, 10, 10)), "reflection matrix det=-1");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("cad:wp", "m", nanPose, new(10, 10, 10)), "NaN pose");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("cad:wp", "m", hugePose, new(10, 10, 10)), "pose > 1e6 mm");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("cad:wp", "m", validPose, new(-1, 10, 10)), "negative half extent");
        CheckThrows<InvalidDataException>(() => builder.SetAttachedWorkpiece("cad:wp", "m", validPose, new(10, 10, 10), (WorkpieceAttachmentFrame)99), "invalid enum");

        // RemoveNode and manual UpsertNode must detach PositionerFaceplate tracking cleanly; ClearAttachedWorkpiece must NEVER delete overlays or detached nodes
        builder.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new(-10, -10, 0), new(10, 10, 20)));
        builder.SetAttachedWorkpiece("cad:wp1", "m1", validPose, new(10, 10, 10), WorkpieceAttachmentFrame.PositionerFaceplate);
        builder.RemoveNode("cad:wp1");
        builder.SetAttachedWorkpiece("cad:wp2", "m2", validPose, new(10, 10, 10), WorkpieceAttachmentFrame.PositionerFaceplate);
        var manualPose = RigidTransform3d.FromXyzRpy(new Vec3d(123, 456, 789), Vec3d.Zero);
        builder.UpsertNode(new SceneNodeSnapshot("cad:wp2", SceneNodeKind.CustomMesh, manualPose, new(10, 10, 10), "m2"));

        string robotsDir = FindRepoControllerRobotsDir();
        var ma = RobotPackageAndMeshLoader.LoadRobotYaml(robotsDir, "yaskawa_ma2010.yaml");
        var fk = NdofKinematics3D.ComputeFk(ma, new double[6]);
        var shiftedFk = fk with { WorldWorkpiece = RigidTransform3d.FromXyzRpy(new Vec3d(900, 0, 0), Vec3d.Zero) };
        builder.SetRobotState(ma, shiftedFk);

        // ClearAttachedWorkpiece must NOT delete reserved safety OBB, robot:base, or manually-detached cad:wp2
        builder.ClearAttachedWorkpiece("obb:WorkspaceZone:zone_1");
        builder.ClearAttachedWorkpiece("robot:base");
        builder.ClearAttachedWorkpiece("cad:wp2");

        // SetRobotState must be 100% atomic when FK or model is invalid (previous robot nodes & attached poses remain intact)
        builder.SetAttachedWorkpiece("cad:wp_atomic", "m3", validPose, new(10, 10, 10), WorkpieceAttachmentFrame.PositionerFaceplate);
        CheckThrows<InvalidDataException>(() => builder.SetRobotState(ma, fk with { WorldFlange = nanPose }), "NaN WorldFlange");
        CheckThrows<InvalidDataException>(() => builder.SetRobotState(ma, fk with { WorldTcp = hugePose }), "oversized WorldTcp");
        CheckThrows<InvalidDataException>(() => builder.SetRobotState(ma, fk with { WorldWorkpiece = badRot }), "non-orthonormal WorldWorkpiece");
        CheckThrows<InvalidDataException>(() => builder.SetRobotState(ma with { ExtTrackCount = 1 }, fk), "track frame count mismatch");
        CheckThrows<InvalidDataException>(() => builder.SetRobotState(ma with { Joints = [ma.Joints[0], ma.Joints[0]] }, fk), "duplicate joint names");

        var snap = builder.BuildDiffSnapshot(1, 100);
        Check(!snap.Nodes.Any(n => n.NodeId == "cad:wp1"), "RemoveNode must detach workpiece");
        Check(snap.Nodes.Any(n => n.NodeId == "obb:WorkspaceZone:zone_1"), "ClearAttachedWorkpiece must not delete safety OBB overlay");
        Check(snap.Nodes.Any(n => n.NodeId == "robot:base"), "ClearAttachedWorkpiece must not delete robot:base and failed SetRobotState must be atomic");
        Check(snap.Nodes.Single(n => n.NodeId == "cad:wp2").WorldTransform.ApproxEquals(manualPose, 1e-9, 1e-9), "Manual UpsertNode must detach & protect from ClearAttachedWorkpiece");
        Check(snap.Nodes.Single(n => n.NodeId == "cad:wp_atomic").WorldTransform.P.ApproxEquals(new Vec3d(900, 0, 0), 1e-9), "Failed SetRobotState must preserve prior _lastWorkpieceFramePose");
    }

    private static void TestLegacyGeneric6AxisE2NonRegression()
    {
        string fixturesDir = FindRepoControllerFixturesDir();
        var e2 = RobotPackageAndMeshLoader.LoadRobotYaml(fixturesDir, "robot_package_e2_valid.yaml");
        Check(e2.Name == "generic_6axis_e2" && e2.Convention == KinematicsConventionKind.StandardDh);
        Check(e2.BaseMeshPath is null, "Legacy generic_6axis_e2 has no base_mesh");
        Check(RobotPackageAndMeshLoader.LoadRobotVisualMeshes(fixturesDir, e2).Count == 0);

        var builder = new Scene3DFrameBuilder();
        builder.SetRobotState(e2, NdofKinematics3D.ComputeFk(e2, NdofKinematics3D.GetHomeJointsSi(e2)));
        var snap = builder.BuildDiffSnapshot(1, 100);
        Check(!snap.Nodes.Any(n => n.NodeId == "robot:base"), "Legacy robot without base_mesh must NOT emit robot:base node");
        Check(snap.Nodes.Count(n => n.NodeId.StartsWith("robot:joint:", StringComparison.Ordinal)) == 6);
    }
}
