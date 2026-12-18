using System.Buffers.Binary;
using System.Diagnostics;
using System.Globalization;
using System.Security.Cryptography;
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

public sealed class StudioWeldStudioSilBridgeTests
{
    private const string Generic6AxisE2Yaml =
        "name: generic_6axis_e2\n" +
        "kinematics:\n" +
        "  convention: standard_dh\n" +
        "  ik_solver: auto\n" +
        "  wrist_type: spherical\n" +
        "  tcp_xyz_mm: [0.0, 0.0, 100.0]\n" +
        "  tcp_rpy_deg: [0.0, 0.0, 0.0]\n" +
        "  home_position_deg: [0.0, 23.0, 6.0, 0.0, 29.0, 0.0]\n" +
        "  joints:\n" +
        "    - name: j1\n      revolute: true\n      dh: {a_mm: 150.0, alpha_deg: -90.0, d_mm: 505.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j2\n      revolute: true\n      dh: {a_mm: 760.0, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: -90.0, sign: 1}\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j3\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -150.0, q_max_deg: 150.0}\n" +
        "    - name: j4\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: -90.0, d_mm: 900.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -180.0, q_max_deg: 180.0}\n" +
        "    - name: j5\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}\n      limits: {q_min_deg: -120.0, q_max_deg: 120.0}\n" +
        "    - name: j6\n      revolute: true\n      dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 100.0, theta_offset_deg: 0.0, sign: -1}\n      limits: {q_min_deg: -360.0, q_max_deg: 360.0}\n";

    [AvaloniaFact]
    public void LoadWeldStudioDisplayMesh_ValidBinaryStl_AppliesExactTBaseWorkpiece()
    {
        string dir = MakeTempDir("sil_mesh_ok");
        try
        {
            byte[] stl = BuildDeterministicBinaryStl(4);
            string stlRel = "artifacts/cad/workpiece_01.stl";
            string stlFull = Path.Combine(dir, "artifacts", "cad", "workpiece_01.stl");
            Directory.CreateDirectory(Path.GetDirectoryName(stlFull)!);
            File.WriteAllBytes(stlFull, stl);

            var tWorldWp = RigidTransform3d.FromXyzRpy(new Vec3d(900.0, 120.0, 25.0), new Vec3d(0.0, 0.0, 35.0 * Math.PI / 180.0));
            var tWorldRobotBase = RigidTransform3d.FromXyzRpy(new Vec3d(100.0, -50.0, 10.0), new Vec3d(0.0, 0.0, -15.0 * Math.PI / 180.0));
            var expectedBaseWp = tWorldRobotBase.Inverse().Multiply(tWorldWp);

            string manifestJson = BuildDisplayMeshManifestJson(stl, stlRel, tWorldWp);
            File.WriteAllText(Path.Combine(dir, "display_mesh.json"), manifestJson, Encoding.UTF8);

            using var vp = new AvaloniaScene3DViewportControl();
            var olp = new CadToSeamOlpWorkflow(viewport: vp);
            var dto = olp.LoadWeldStudioDisplayMesh(dir, "display_mesh.json", tWorldRobotBase);

            Assert.Equal("workpiece", dto.WorkpieceFrameId);
            Assert.Equal(4, dto.TriangleCount);
            Assert.Equal("cad:workpiece", dto.NodeId);
            Assert.Equal("cad_workpiece", dto.MeshKey);
            Assert.True(dto.TBaseWorkpiece.ApproxEquals(expectedBaseWp, 1e-6, 1e-6));
            Assert.True(olp.WorkpiecePoseBase.ApproxEquals(expectedBaseWp, 1e-6, 1e-6));
            Assert.Equal(1, vp.RegisteredMeshCount);
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var renderedTf));
            Assert.True(renderedTf.ApproxEquals(expectedBaseWp, 1e-6, 1e-6));
        }
        finally { TryDeleteDir(dir); }
    }

    [Fact]
    public void LoadWeldStudioDisplayMesh_RejectsTamperedAndInvalidManifests_FailClosed()
    {
        string dir = MakeTempDir("sil_mesh_neg");
        string outsideDir = MakeTempDir("sil_mesh_outside");
        try
        {
            byte[] stl = BuildDeterministicBinaryStl(2);
            string stlRel = "artifacts/cad/part.stl";
            string stlFull = Path.Combine(dir, "artifacts", "cad", "part.stl");
            Directory.CreateDirectory(Path.GetDirectoryName(stlFull)!);
            File.WriteAllBytes(stlFull, stl);
            File.WriteAllBytes(Path.Combine(outsideDir, "secret.stl"), stl);

            var tWorldWp = RigidTransform3d.FromXyzRpy(new Vec3d(650.0, -40.0, 15.0), new Vec3d(0.1, -0.2, 0.4));
            string validJson = BuildDisplayMeshManifestJson(stl, stlRel, tWorldWp);

            void AssertInvalid(string name, Action<JsonObject> mutate)
            {
                var doc = (JsonObject)JsonNode.Parse(validJson)!;
                mutate(doc);
                string mf = $"bad_{name}.json";
                File.WriteAllText(Path.Combine(dir, mf), doc.ToJsonString(), Encoding.UTF8);
                Assert.Throws<InvalidDataException>(() => WeldStudioDisplayMeshLoader.Load(dir, mf));
            }

            AssertInvalid("schema", d => d["schema_id"] = "weldstudio.cad_display_mesh/2");
            AssertInvalid("hw_forged", d => d["hardware_validated"] = true);
            AssertInvalid("live_acq_forged", d => d["live_acquisition"] = true);
            AssertInvalid("sil_compat_false", d => d["hmi_sil_compatible"] = false);
            AssertInvalid("units", d => d["units"] = "m");
            AssertInvalid("format", d => d["stl_format"] = "ascii");
            AssertInvalid("sha_mismatch", d => d["stl_sha256"] = new string('0', 64));
            AssertInvalid("byte_len_mismatch", d => d["byte_length"] = stl.Length + 50);
            AssertInvalid("tri_mismatch", d => d["triangle_count"] = 3);
            AssertInvalid("tri_over_cap", d => { d["triangle_count"] = 65537; d["byte_length"] = 84L + 50L * 65537L; });
            AssertInvalid("nominal_cad_false", d => d["nominal_cad_not_as_built"] = false);
            AssertInvalid("node_hijack_robot", d => d["hmi_target_scene_node_id"] = "robot:tcp");
            AssertInvalid("mesh_key_violation", d => d["hmi_target_mesh_key"] = "VIOLATION");
            AssertInvalid("limits_zero", d => d["hmi_target_limits"] = new JsonObject { ["max_triangles"] = 0, ["max_bytes"] = 16777216 });
            AssertInvalid("limits_below_tri", d => d["hmi_target_limits"] = new JsonObject { ["max_triangles"] = 1, ["max_bytes"] = 16777216 });
            AssertInvalid("quat_neg_sign_mirror", d =>
            {
                var tf = (JsonObject)d["t_world_from_workpiece"]!;
                var m = (JsonArray)tf["rotation_wxyz_mirror"]!;
                tf["rotation_wxyz_mirror"] = new JsonArray(-m[0]!.GetValue<double>(), -m[1]!.GetValue<double>(), -m[2]!.GetValue<double>(), -m[3]!.GetValue<double>());
            });
            AssertInvalid("quat_mirror_mismatch", d =>
            {
                var tf = (JsonObject)d["t_world_from_workpiece"]!;
                tf["rotation_wxyz_mirror"] = new JsonArray(1.0, 0.0, 0.0, 0.0);
            });
            AssertInvalid("matrix_rot_mismatch", d =>
            {
                var tf = (JsonObject)d["t_world_from_workpiece"]!;
                tf["matrix_4x4_row_major"] = new JsonArray(1.0, 0.0, 0.0, 650.0, 0.0, 1.0, 0.0, -40.0, 0.0, 0.0, 1.0, 15.0, 0.0, 0.0, 0.0, 1.0);
            });
            AssertInvalid("non_rigid_det_neg1", d =>
            {
                var tf = (JsonObject)d["t_world_from_workpiece"]!;
                tf["rotation_xyzw"] = new JsonArray(0.0, 0.0, 0.0, 1.0);
                tf["rotation_wxyz_mirror"] = new JsonArray(1.0, 0.0, 0.0, 0.0);
                tf["matrix_4x4_row_major"] = new JsonArray(-1.0, 0.0, 0.0, 650.0, 0.0, 1.0, 0.0, -40.0, 0.0, 0.0, 1.0, 15.0, 0.0, 0.0, 0.0, 1.0);
            });

            // Header starting with "solid" must be rejected for binary_little_endian manifest
            byte[] solidHdrStl = BuildDeterministicBinaryStl(2, "solid fake_ascii_header");
            File.WriteAllBytes(Path.Combine(dir, "artifacts", "cad", "solid_hdr.stl"), solidHdrStl);
            File.WriteAllText(Path.Combine(dir, "bad_solid_hdr.json"),
                BuildDisplayMeshManifestJson(solidHdrStl, "artifacts/cad/solid_hdr.stl", RigidTransform3d.Identity), Encoding.UTF8);
            Assert.Throws<InvalidDataException>(() => WeldStudioDisplayMeshLoader.Load(dir, "bad_solid_hdr.json"));

            // Duplicate JSON key rejected
            string dupJson = validJson[..^1] + ", \"schema_id\": \"weldstudio.cad_display_mesh/1\"}";
            File.WriteAllText(Path.Combine(dir, "bad_dup.json"), dupJson, Encoding.UTF8);
            Assert.Throws<InvalidDataException>(() => WeldStudioDisplayMeshLoader.Load(dir, "bad_dup.json"));

            // Path traversal, UNC, rooted, and ADS ':' rejected
            foreach (var badUri in new[] { "../escape.stl", @"\\server\share\part.stl", "/abs/part.stl", "artifacts/cad/part.stl:ads" })
            {
                var badDoc = (JsonObject)JsonNode.Parse(validJson)!;
                badDoc["stl_relative_uri"] = badUri;
                string mf = $"bad_uri_{Guid.NewGuid():N}.json";
                File.WriteAllText(Path.Combine(dir, mf), badDoc.ToJsonString(), Encoding.UTF8);
                Assert.Throws<UnauthorizedAccessException>(() => WeldStudioDisplayMeshLoader.Load(dir, mf));
            }

            // Non-orthonormal and out-of-range robot base rejected
            File.WriteAllText(Path.Combine(dir, "valid.json"), validJson, Encoding.UTF8);
            var badBase = new RigidTransform3d(new Mat3d(2, 0, 0, 0, 1, 0, 0, 0, 1), Vec3d.Zero);
            Assert.Throws<InvalidDataException>(() => WeldStudioDisplayMeshLoader.Load(dir, "valid.json", badBase));
            var farBase = new RigidTransform3d(Mat3d.Identity, new Vec3d(2e6, 0, 0));
            Assert.Throws<InvalidDataException>(() => WeldStudioDisplayMeshLoader.Load(dir, "valid.json", farBase));

            // Windows NTFS junction escape rejected
            if (OperatingSystem.IsWindows())
            {
                string junc = Path.Combine(dir, "artifacts", "junc_escape");
                using var p = Process.Start(new ProcessStartInfo("cmd.exe", $"/c mklink /J \"{junc}\" \"{outsideDir}\"")
                {
                    UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true
                })!;
                _ = p.StandardOutput.ReadToEnd();
                _ = p.StandardError.ReadToEnd();
                Assert.True(p.WaitForExit(5000) && p.ExitCode == 0, "mklink /J failed in temp dir.");
                var jDoc = (JsonObject)JsonNode.Parse(validJson)!;
                jDoc["stl_relative_uri"] = "artifacts/junc_escape/secret.stl";
                File.WriteAllText(Path.Combine(dir, "bad_junc.json"), jDoc.ToJsonString(), Encoding.UTF8);
                Assert.Throws<UnauthorizedAccessException>(() => WeldStudioDisplayMeshLoader.Load(dir, "bad_junc.json"));
            }
        }
        finally { TryDeleteDir(dir); TryDeleteDir(outsideDir); }
    }

    [AvaloniaFact]
    public void LoadWorkpieceStl_PoseOverload_PreservesLegacyIdentity_AndAppliesNonIdentityPose()
    {
        string dir = MakeTempDir("sil_stl_pose");
        try
        {
            byte[] stl = BuildDeterministicBinaryStl(2);
            File.WriteAllBytes(Path.Combine(dir, "plate.stl"), stl);

            using var vp = new AvaloniaScene3DViewportControl();
            var olp = new CadToSeamOlpWorkflow(viewport: vp);
            _ = olp.LoadWorkpieceStl(dir, "plate.stl", "plate_mesh");
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var idTf));
            Assert.True(idTf.ApproxEquals(RigidTransform3d.Identity, 1e-9, 1e-9));

            var pose = RigidTransform3d.FromXyzRpy(new Vec3d(700.0, 80.0, 50.0), new Vec3d(0.0, 0.0, 0.5));
            _ = olp.LoadWorkpieceStl(dir, "plate.stl", pose, "plate_mesh");
            Assert.True(vp.TryGetNodeTransform("cad:workpiece", out var movedTf));
            Assert.True(movedTf.ApproxEquals(pose, 1e-6, 1e-6));

            var badPose = new RigidTransform3d(new Mat3d(1, 1, 0, 0, 1, 0, 0, 0, 1), Vec3d.Zero);
            Assert.Throws<InvalidDataException>(() => olp.LoadWorkpieceStl(dir, "plate.stl", badPose, "plate_mesh"));
        }
        finally { TryDeleteDir(dir); }
    }

    [AvaloniaFact]
    public void StudioMainWindow_DigitalTwinSync_CoexistsWithWorkpiece_TracksFkParity_AndFailsClosedOnDisconnect()
    {
        string dir = MakeTempDir("sil_twin_sync");
        try
        {
            File.WriteAllText(Path.Combine(dir, "robot_package_e2_valid.yaml"), Generic6AxisE2Yaml, Encoding.UTF8);
            byte[] stl = BuildDeterministicBinaryStl(2);
            string stlRel = "part.stl";
            File.WriteAllBytes(Path.Combine(dir, stlRel), stl);
            var wpPose = RigidTransform3d.FromXyzRpy(new Vec3d(850.0, 0.0, 30.0), new Vec3d(0.0, 0.0, 0.25));
            File.WriteAllText(Path.Combine(dir, "mesh.json"), BuildDisplayMeshManifestJson(stl, stlRel, wpPose), Encoding.UTF8);

            var win = new StudioMainWindow();
            try
            {
                var model = win.DigitalTwinSync.LoadRobotPackage(dir, "robot_package_e2_valid.yaml");
                _ = win.OlpWorkflow.LoadWeldStudioDisplayMesh(dir, "mesh.json");

                Assert.True(win.Viewport.HasRobotNodes);
                Assert.True(win.Viewport.TryGetNodeTransform("cad:workpiece", out var wpRendered));
                Assert.True(wpRendered.ApproxEquals(wpPose, 1e-6, 1e-6));

                // Feed two synthetic connected snapshots with exact FK TCP coordinates & dry-run active
                double[] q1 = [0.05, 0.35, 0.12, 0.0, 0.45, -0.10];
                double[] q2 = [0.15, 0.40, 0.10, 0.05, 0.42, -0.05];
                var fk1 = NdofKinematics3D.ComputeFk(model, q1);
                var fk2 = NdofKinematics3D.ComputeFk(model, q2);

                Assert.True(win.DigitalTwinSync.ApplyTelemetry(MakeSnap(q1, fk1, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 100)));
                Assert.True(win.DigitalTwinSync.LastFkParityErrorMm < 1e-9);
                Assert.True(win.DigitalTwinSync.LiveDryRunActive);
                Assert.False(win.DigitalTwinSync.LiveWeldArcOn);
                Assert.True(win.Viewport.TryGetNodeTransform("robot:tcp", out var tcp1));
                Assert.True(tcp1.ApproxEquals(fk1.WorldTcp, 1e-6, 1e-6));

                Assert.True(win.DigitalTwinSync.ApplyTelemetry(MakeSnap(q2, fk2, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 140)));
                Assert.True(win.DigitalTwinSync.LiveTrailPointCount >= 2);
                Assert.True(win.Viewport.SyncedSeamCount >= 1);
                // Workpiece node must still coexist at exact pose
                Assert.True(win.Viewport.TryGetNodeTransform("cad:workpiece", out var wpAfter));
                Assert.True(wpAfter.ApproxEquals(wpPose, 1e-6, 1e-6));

                // Disconnect must fail-closed without advancing SyncCount
                long prevSync = win.DigitalTwinSync.SyncCount;
                var discSnap = new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 3, 200, ConnectionFreshnessState.Disconnected,
                    CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);
                Assert.False(win.DigitalTwinSync.ApplyTelemetry(discSnap));
                Assert.Equal(prevSync, win.DigitalTwinSync.SyncCount);
                Assert.False(win.DigitalTwinSync.LiveDryRunActive);
                Assert.False(win.DigitalTwinSync.LiveWeldArcOn);
                Assert.Equal("DISCONNECTED", win.DigitalTwinSync.LiveWeldState);
            }
            finally { win.Close(); }
        }
        finally { TryDeleteDir(dir); }
    }

    [AvaloniaFact]
    public void StudioMainWindow_AttachDaemonSession_LiveZmtpMock_UpdatesTwinAndEnforcesF058()
    {
        string dir = MakeTempDir("sil_win_mock");
        try
        {
            File.WriteAllText(Path.Combine(dir, "robot_package_e2_valid.yaml"), Generic6AxisE2Yaml, Encoding.UTF8);
            using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
            mock.Start();

            using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            var win = new StudioMainWindow();
            try
            {
                win.DigitalTwinSync.LoadRobotPackage(dir, "robot_package_e2_valid.yaml");
                win.AttachDaemonSession(session);

                Assert.True(session.Connect(mock.RepEndpoint, mock.PubEndpoint));
                var snap = session.PollNow();
                Assert.Equal(ConnectionFreshnessState.ConnectedFresh, snap.Freshness);
                Assert.True(win.DigitalTwinSync.SyncCount >= 1);
                Assert.True(win.Viewport.HasRobotNodes);

                var sw = Stopwatch.StartNew();
                mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
                _ = session.PollNow();
                sw.Stop();

                Assert.False(session.IsConnected);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, session.LastSafetyBanner.State);
                Assert.Equal("DISCONNECTED", win.DigitalTwinSync.LiveWeldState);
                Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            }
            finally { win.Close(); }
        }
        finally { TryDeleteDir(dir); }
    }

    [Fact]
    public void StudioLaunchOptions_ParsesDigitalTwinCliArgs_AndRejectsInvalidBasePose()
    {
        var opt = StudioLaunchOptions.Parse([
            "--rep=tcp://127.0.0.1:5555",
            "--pub", "tcp://127.0.0.1:5556",
            "--packages-dir=C:/sim/packages",
            "--robot-yaml=robot_package_e2_valid.yaml",
            "--display-mesh-root=C:/sim/proj",
            "--display-mesh=artifacts/cad/display_mesh.json",
            "--robot-base-xyz-rpy-deg=100,200,30,0,0,45"
        ]);
        Assert.Equal("tcp://127.0.0.1:5555", opt.RepEndpoint);
        Assert.Equal("tcp://127.0.0.1:5556", opt.PubEndpoint);
        Assert.Equal("C:/sim/packages", opt.PackagesDir);
        Assert.Equal("robot_package_e2_valid.yaml", opt.RobotYamlPath);
        Assert.Equal("C:/sim/proj", opt.DisplayMeshRootDir);
        Assert.Equal("artifacts/cad/display_mesh.json", opt.DisplayMeshManifestPath);
        Assert.NotNull(opt.TWorldRobotBase);
        Assert.True(opt.TWorldRobotBase!.Value.P.ApproxEquals(new Vec3d(100, 200, 30), 1e-9));

        Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--robot-base-xyz-rpy-deg=1,2,NaN,0,0,0"]));
        Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--robot-base-xyz-rpy-deg=2000000,0,0,0,0,0"]));
        Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--rep", "--pub", "tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555"]));
        Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--display-mesh=display_mesh.json"]));
        Assert.Throws<ArgumentException>(() => StudioLaunchOptions.Parse(["--robot-yaml=robot_package_e2_valid.yaml"]));
    }

    [AvaloniaFact]
    public void ReviewHardening_ClearLiveTrail_DofMismatch_ArcPriority_DetachFailClosed_AndAppSafeLaunch()
    {
        string dir = MakeTempDir("sil_review_hardening");
        try
        {
            File.WriteAllText(Path.Combine(dir, "robot_package_e2_valid.yaml"), Generic6AxisE2Yaml, Encoding.UTF8);
            var win = new StudioMainWindow();
            try
            {
                var model = win.DigitalTwinSync.LoadRobotPackage(dir, "robot_package_e2_valid.yaml");
                double[] q1 = [0.05, 0.35, 0.12, 0.0, 0.45, -0.10];
                double[] q2 = [0.15, 0.40, 0.10, 0.05, 0.42, -0.05];
                var fk1 = NdofKinematics3D.ComputeFk(model, q1);
                var fk2 = NdofKinematics3D.ComputeFk(model, q2);

                // Build live trail, then ClearLiveTrail MUST remove it from Viewport (no ghost seam)
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(MakeSnap(q1, fk1, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 10)));
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(MakeSnap(q2, fk2, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 20)));
                Assert.Equal(1, win.Viewport.SyncedSeamCount);
                win.DigitalTwinSync.ClearLiveTrail();
                Assert.Equal(0, win.DigitalTwinSync.LiveTrailPointCount);
                Assert.Equal(0, win.Viewport.SyncedSeamCount);

                // Reloading robot package MUST also clear ghost trail
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(MakeSnap(q1, fk1, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 30)));
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(MakeSnap(q2, fk2, "ARC_ACTIVE", dryRun: true, arcOn: false, tsMs: 40)));
                Assert.Equal(1, win.Viewport.SyncedSeamCount);
                win.DigitalTwinSync.LoadRobotPackage(dir, "robot_package_e2_valid.yaml");
                Assert.Equal(0, win.Viewport.SyncedSeamCount);

                // Contradictory arcOn=true && dryRun=true MUST prioritize ARC_ACTIVE over dry-run
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(MakeSnap(q1, fk1, "ARC_ACTIVE", dryRun: true, arcOn: true, tsMs: 50)));
                Assert.True(win.DigitalTwinSync.LiveWeldArcOn);
                Assert.False(win.DigitalTwinSync.LiveDryRunActive);

                // BurstWeldState fallback (WeldState == null)
                var burstSnap = MakeSnap(q2, fk2, "IDLE", false, false, 60) with
                {
                    WeldState = null,
                    BurstWeldState = new BurstWeldStateDto(true, true, "mig", "PREFLOW", "NONE", false, false, true, true, true, false, "job", 6000, 21, 180, 50)
                };
                Assert.True(win.DigitalTwinSync.ApplyTelemetry(burstSnap));
                Assert.Equal("PREFLOW", win.DigitalTwinSync.LiveWeldState);

                // DOF mismatch (7-axis telemetry on 6-axis model) MUST fail-closed and clear stale weld/parity
                var dofBad = MakeSnap(q1, fk1, "ARC_ACTIVE", false, true, 70);
                dofBad = dofBad with { JointPositions = dofBad.JointPositions! with { ActiveJoints = 7, ArmDof = 7 } };
                Assert.False(win.DigitalTwinSync.ApplyTelemetry(dofBad));
                Assert.False(win.DigitalTwinSync.LiveWeldArcOn);
                Assert.Equal("DOF_MISMATCH", win.DigitalTwinSync.LiveWeldState);
                Assert.True(double.IsNaN(win.DigitalTwinSync.LastFkParityErrorMm));

                // Out-of-bounds joint coordinate must fail-closed without throwing out of ApplyTelemetry
                var hugeSnap = MakeSnap([1e306, 0, 0, 0, 0, 0], fk1, "ARC_ACTIVE", false, true, 80);
                Assert.False(win.DigitalTwinSync.ApplyTelemetry(hugeSnap));
                Assert.Equal("INVALID_JOINTS", win.DigitalTwinSync.LiveWeldState);

                // Chain preserves last valid pose (fk2) and was NOT corrupted by rejected DOF_MISMATCH / INVALID_JOINTS ticks
                var chain = win.Viewport.GetRenderedRobotArmChain();
                Assert.Equal(9, chain.Count); // base + 6 joints + flange + tcp
                Assert.True(chain[^1].ApproxEquals(fk2.WorldTcp.P, 1e-6));

                // DetachDaemonSession MUST fail-closed banner, ShellHost, and DigitalTwinSync
                using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
                mock.Start();
                using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
                win.AttachDaemonSession(session);
                Assert.True(session.Connect(mock.RepEndpoint, mock.PubEndpoint));
                _ = session.PollNow();
                Assert.Equal(ConnectionFreshnessState.ConnectedFresh, win.ShellHost.ConnectionFreshness);

                win.DetachDaemonSession();
                Assert.Equal(ConnectionFreshnessState.Disconnected, win.ShellHost.ConnectionFreshness);
                Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, win.DisplayedBanner);
                Assert.Equal("DISCONNECTED", win.DigitalTwinSync.LiveWeldState);

                // App.ApplyLaunchOptionsSafe MUST catch bad CLI manifest without crashing GUI
                var badOpt = new StudioLaunchOptions(null, null, dir, "missing_robot.yaml", null, null, null);
                Assert.False(App.ApplyLaunchOptionsSafe(win, badOpt, out string err));
                Assert.False(string.IsNullOrWhiteSpace(err));
                Assert.Contains("ERROR", win.DisplayedTwinStatus);
            }
            finally { win.Close(); }
        }
        finally { TryDeleteDir(dir); }
    }

    [AvaloniaFact]
    public void ReviewHardening_ExtractSeamsPreservesLiveTrail_AndTrackPlusArmChainDoesNotInterleave()
    {
        string dir = MakeTempDir("sil_chain_overlay");
        try
        {
            // 7-axis (1 linear track E1 + 6R arm j1..j6) URDF package to verify non-interleaving chain order (E1 before j1!)
            const string trackArmYaml =
                "name: track_plus_6r_urdf\n" +
                "kinematics:\n" +
                "  convention: urdf_ndof\n" +
                "  tcp_xyz_mm: [0, 0, 80]\n" +
                "  tcp_rpy_deg: [0, 0, 0]\n" +
                "  urdf: {flange_xyz_mm: [0, 0, 50], flange_rpy_deg: [0, 0, 0]}\n" +
                "  joints:\n" +
                "    - name: j1\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 200], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n      limits: {q_min_deg: -180, q_max_deg: 180}\n" +
                "    - name: j2\n      type: revolute\n      urdf: {origin_xyz_mm: [100, 0, 300], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}\n      limits: {q_min_deg: -120, q_max_deg: 120}\n" +
                "    - name: j3\n      type: revolute\n      urdf: {origin_xyz_mm: [0, 0, 400], origin_rpy_deg: [0, 0, 0], axis: [0, 1, 0], sign: 1}\n      limits: {q_min_deg: -120, q_max_deg: 120}\n" +
                "external_axes:\n" +
                "  joints:\n" +
                "    - name: E1\n      type: prismatic\n      role: track\n      urdf: {origin_xyz_mm: [0, 500, 0], origin_rpy_deg: [0, 0, 0], axis: [1, 0, 0], sign: 1}\n      limits: {q_min_mm: -1000, q_max_mm: 1000}\n";
            File.WriteAllText(Path.Combine(dir, "track_arm.yaml"), trackArmYaml, Encoding.UTF8);

            var sharedScene = new Scene3DFrameBuilder();
            var sceneLock = new object();
            using var vp = new AvaloniaScene3DViewportControl();
            var twin = new DigitalTwinSilSyncService(sharedScene, sceneLock, vp);
            var olp = new CadToSeamOlpWorkflow(sharedScene, vp, sceneLock);

            var model = twin.LoadRobotPackage(dir, "track_arm.yaml");
            var chain = vp.GetRenderedRobotArmChain();
            // base(0,0,0) -> E1(0,500,0) -> j1(0,500,200) -> j2(100,500,500) -> j3(100,500,900) -> flange -> tcp
            Assert.Equal(7, chain.Count);
            Assert.True(chain[1].ApproxEquals(new Vec3d(0, 500, 0), 1e-6), $"Expected E1 track first, got {chain[1]}");
            Assert.True(chain[2].ApproxEquals(new Vec3d(0, 500, 200), 1e-6), $"Expected j1 second, got {chain[2]}");

            // Add live trail + OBB, then run ExtractAndDisplaySeams via mock -> MUST preserve live trail & OBB!
            double[] qA = [0.0, 0.0, 0.0, 0.0], qB = [0.1, 0.1, 0.0, 0.05];
            var fkA = NdofKinematics3D.ComputeFk(model, qA);
            var fkB = NdofKinematics3D.ComputeFk(model, qB);
            var st = new StatusSnapshotDto(true, true, 1.0, "TRAJECTORY_ACTIVE", "AUTO", "RUNNING", "j", 1, 2, 2, 0);
            var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ALLOW", 0);
            var ws = new WeldStateSnapshotDto(true, true, "r", "ARC_ACTIVE", "NONE", "NONE", 0, 0, false, false, false, true, false, true, true, "j", "h", 1, 6000, 21, 180, 50, 0, 0, 0);
            TelemetrySnapshotV11 Mk4(double[] q4, FkResult3D fk, long ts)
            {
                double[] q11 = new double[11]; Array.Copy(q4, q11, 4);
                var jp = new JointPositionsDto([q4[0], q4[1], q4[2], q4[3], 0, 0], new double[6], "t", "base",
                    [fk.WorldTcp.P.X, fk.WorldTcp.P.Y, fk.WorldTcp.P.Z], [0, 0, 0], 4, 3, 0, q11, new double[11]);
                return new(IpcCodec.SchemaV11, 1, (ulong)ts, ts, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.Auto, st, null, io, jp, ws, null, null, null, false);
            }
            Assert.True(twin.ApplyTelemetry(Mk4(qA, fkA, 10)));
            Assert.True(twin.ApplyTelemetry(Mk4(qB, fkB, 20)));
            lock (sceneLock)
            {
                sharedScene.AddObb(new SceneObb3D("z1", "WorkspaceZone", "INSIDE_STOP", new Vec3d(0, 0, 0), new Vec3d(50, 50, 50), Mat3d.Identity, false));
                var s = sharedScene.BuildDiffSnapshot(vp.LastSceneRevision, 25);
                vp.SyncSceneGraph(in s);
            }
            Assert.Equal(1, vp.SyncedSeamCount);
            Assert.Equal(1, vp.SyncedObbCount);

            using var cadTransport = new CadSeamStubTransport();
            using var sess = new StudioDaemonSession(cadTransport, staleTimeoutMs: 250, requestTimeoutMs: 1500);
            Assert.True(sess.Connect("inproc://rep", "inproc://pub"));
            ulong revBefore = vp.LastSceneRevision;
            var ext = olp.ExtractAndDisplaySeams(sess, "wp_cad");
            Assert.True(ext.Ok, $"Expected ExtractAndDisplaySeams OK, got {ext.ErrorDetail}");
            Assert.Equal(2, vp.SyncedSeamCount); // 1 live_tcp_trail preserved + 1 CAD seam added
            Assert.Equal(1, vp.SyncedObbCount);  // WorkspaceZone OBB preserved
            Assert.True(vp.LastSceneRevision > revBefore, "Shared monotonic revision must strictly advance.");
        }
        finally { TryDeleteDir(dir); }
    }

    private sealed class CadSeamStubTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "EXTRACT_CAD_WELD_SEAMS")
            {
                return new(SchemaVersion, "CAD_WELD_SEAMS_EXTRACTED", cid, 5000, new JsonObject
                {
                    ["ok"] = true, ["proposal_id"] = "prop_1", ["assembly_id"] = "asm_1", ["total_candidates"] = 1, ["accessible_count"] = 1, ["occluded_count"] = 0,
                    ["seams"] = new JsonArray(new JsonObject
                    {
                        ["seam_id"] = "cad_s1", ["joint_kind"] = "FILLET", ["length_mm"] = 100.0, ["spatial_openness_deg"] = 90.0,
                        ["is_accessible"] = true, ["confidence"] = 0.99,
                        ["points_wp_mm"] = new JsonArray(new JsonArray(0.0, 0.0, 10.0), new JsonArray(100.0, 0.0, 10.0)),
                        ["surface_normal_wp"] = new JsonArray(0.0, 0.0, 1.0)
                    })
                });
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private static TelemetrySnapshotV11 MakeSnap(double[] q6, FkResult3D fk, string weldState, bool dryRun, bool arcOn, long tsMs)
    {
        double[] q11 = new double[11];
        Array.Copy(q6, q11, 6);
        var st = new StatusSnapshotDto(true, true, 1.0, "TRAJECTORY_ACTIVE", "AUTO", "RUNNING", "sw08_job", 1, 2, 2, 0);
        var io = new IoStateSnapshotDto(true, true, false, false, true, (ulong)tsMs, "ALLOW", 0);
        var jp = new JointPositionsDto(q6, new double[6], "welding_torch", "base",
            [fk.WorldTcp.P.X, fk.WorldTcp.P.Y, fk.WorldTcp.P.Z],
            [fk.WorldTcpRpyRad.X, fk.WorldTcpRpyRad.Y, fk.WorldTcpRpyRad.Z], 6, 6, 0, q11, new double[11]);
        var ws = new WeldStateSnapshotDto(true, true, "mig_sw08", weldState, "NONE", "NONE", 0, 0,
            arcOn, arcOn, arcOn, true, false, dryRun, true, "sw08_job", "hash", (ulong)tsMs * 1_000_000UL,
            6000, 21, 180, 50, 0, 0, 0);
        return new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, (ulong)tsMs, tsMs, ConnectionFreshnessState.ConnectedFresh,
            CellOperatingMode.Auto, st, null, io, jp, ws, null, null, null, false);
    }

    internal static byte[] BuildDeterministicBinaryStl(int triCount, string headerText = "WELDSTUDIO-CAD-V7 BINARY STL UNITS=MM FRAME=workpiece")
    {
        byte[] buf = new byte[84 + 50 * triCount];
        byte[] hdr = Encoding.ASCII.GetBytes(headerText);
        Array.Copy(hdr, buf, Math.Min(80, hdr.Length));
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), (uint)triCount);
        for (int t = 0; t < triCount; t++)
        {
            int off = 84 + t * 50;
            float z = t * 5.0f;
            WriteF3(buf, off, 0f, 0f, 1f);
            WriteF3(buf, off + 12, -40f, -30f, z);
            WriteF3(buf, off + 24, 40f, -30f, z);
            WriteF3(buf, off + 36, 40f, 30f, z);
        }
        return buf;
    }

    internal static string BuildDisplayMeshManifestJson(byte[] stlBytes, string stlRelUri, RigidTransform3d tWorldWp)
    {
        int triCount = (stlBytes.Length - 84) / 50;
        string sha = Convert.ToHexString(SHA256.HashData(stlBytes)).ToLowerInvariant();
        var (qw, qx, qy, qz) = MatToQuatWxyz(tWorldWp.R);
        double[] m16 = tWorldWp.ToRowMajor16();
        var mArr = new JsonArray();
        foreach (double v in m16) mArr.Add(v);
        var root = new JsonObject
        {
            ["schema_id"] = "weldstudio.cad_display_mesh/1",
            ["source_cad_sha256"] = new string('a', 64),
            ["revision_namespace"] = new string('b', 64),
            ["workpiece_frame_id"] = "workpiece",
            ["units"] = "mm",
            ["coordinate_handedness"] = "right_handed",
            ["stl_format"] = "binary_little_endian",
            ["stl_relative_uri"] = stlRelUri,
            ["stl_sha256"] = sha,
            ["byte_length"] = stlBytes.Length,
            ["triangle_count"] = triCount,
            ["hmi_sil_compatible"] = true,
            ["hmi_target_scene_node_id"] = "cad:workpiece",
            ["hmi_target_mesh_key"] = "cad_workpiece",
            ["hmi_target_limits"] = new JsonObject { ["max_triangles"] = 65536, ["max_bytes"] = 16777216 },
            ["cypweld_quaternion_convention"] = "xyzw",
            ["controller_scene3d_quaternion_convention"] = "wxyz",
            ["t_world_from_workpiece"] = new JsonObject
            {
                ["translation_mm"] = new JsonArray(tWorldWp.P.X, tWorldWp.P.Y, tWorldWp.P.Z),
                ["rotation_xyzw"] = new JsonArray(qx, qy, qz, qw),
                ["rotation_wxyz_mirror"] = new JsonArray(qw, qx, qy, qz),
                ["matrix_4x4_row_major"] = mArr
            },
            ["nominal_cad_not_as_built"] = true,
            ["hardware_validated"] = false,
            ["live_acquisition"] = false,
            ["content_hash"] = new string('c', 64)
        };
        return root.ToJsonString();
    }

    private static (double W, double X, double Y, double Z) MatToQuatWxyz(Mat3d r)
    {
        double tr = r.M00 + r.M11 + r.M22;
        double w, x, y, z;
        if (tr > 0) { double s = Math.Sqrt(tr + 1.0) * 2.0; w = 0.25 * s; x = (r.M21 - r.M12) / s; y = (r.M02 - r.M20) / s; z = (r.M10 - r.M01) / s; }
        else if (r.M00 > r.M11 && r.M00 > r.M22) { double s = Math.Sqrt(1.0 + r.M00 - r.M11 - r.M22) * 2.0; w = (r.M21 - r.M12) / s; x = 0.25 * s; y = (r.M01 + r.M10) / s; z = (r.M02 + r.M20) / s; }
        else if (r.M11 > r.M22) { double s = Math.Sqrt(1.0 + r.M11 - r.M00 - r.M22) * 2.0; w = (r.M02 - r.M20) / s; x = (r.M01 + r.M10) / s; y = 0.25 * s; z = (r.M12 + r.M21) / s; }
        else { double s = Math.Sqrt(1.0 + r.M22 - r.M00 - r.M11) * 2.0; w = (r.M10 - r.M01) / s; x = (r.M02 + r.M20) / s; y = (r.M12 + r.M21) / s; z = 0.25 * s; }
        double n = Math.Sqrt(w * w + x * x + y * y + z * z);
        return (w / n, x / n, y / n, z / n);
    }

    private static void WriteF3(byte[] dst, int off, float x, float y, float z)
    {
        BinaryPrimitives.WriteSingleLittleEndian(dst.AsSpan(off, 4), x);
        BinaryPrimitives.WriteSingleLittleEndian(dst.AsSpan(off + 4, 4), y);
        BinaryPrimitives.WriteSingleLittleEndian(dst.AsSpan(off + 8, 4), z);
    }

    private static string MakeTempDir(string tag)
    {
        string d = Path.Combine(Path.GetTempPath(), $"studio_{tag}_{Guid.NewGuid():N}");
        Directory.CreateDirectory(d);
        return d;
    }

    private static void TryDeleteDir(string d) { try { if (Directory.Exists(d)) Directory.Delete(d, true); } catch { } }
}
