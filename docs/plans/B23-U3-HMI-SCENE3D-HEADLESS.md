# Plan — B23-U3-HMI-SCENE3D-HEADLESS

- **Unit ID:** `B23-U3-HMI-SCENE3D-HEADLESS`
- **Risk Tier:** `R2`
- **Target Repo / Branch:** `repo-hmi` / `b23/hmi-scene3d-headless` (from `main @ f8a5b24f`)
- **Worktree:** `debug_output/B23-HMI-SDK-PRODUCER-V4/u3-scene3d-headless-wt`
- **Approved Caps:** `<= 6` product files, `PROD_DIFF <= 800`, `0` external NuGet packages, `0` UI framework dependencies (`net8.0`, pure `System.Numerics`).

## Files Allowed (Exact 6 Product Files + Offline/Live Tests)
1. `RobotHmi.sln` (register `RobotHmi.Scene3D.Core`)
2. `src/RobotHmi.Scene3D.Core/RobotHmi.Scene3D.Core.csproj` (`net8.0`, `0` ProjectReferences, `0` NuGet)
3. `src/RobotHmi.Scene3D.Core/Scene3DModels.cs` — `Vec3d`, `Mat3d`, `RigidTransform3d` (double-precision rigid SE(3) with row-major 16 & transposed `System.Numerics.Matrix4x4` adapter), `RobotKinematicsModel3D`, `TriangleMesh3D`, `SceneObb3D`, `AllowedPoseEnvelopeDto`, `WeldSeamTrail3D`, `SceneNodeSnapshot`, `ImmutableSceneGraphSnapshot`.
4. `src/RobotHmi.Scene3D.Core/NdofKinematics3D.cs` — double-precision 3..11-axis mixed Revolute/Prismatic FK matching `ForwardKinematics.cpp` (Standard DH) and `NdofKinematics.cpp` (URDF N-DOF: Track -> Arm -> Flange -> TCP + independent Positioner branch `w_wp` and relative `wp_tcp = Inv(w_wp) * w_tcp`, plus exact ZYX RPY extraction).
5. `src/RobotHmi.Scene3D.Core/RobotPackageAndMeshLoader.cs` — sandboxed path resolver (rejects `..`, symlink/reparse points on file or parent directories, out-of-root paths, oversize files), allowlisted `robot.yaml` loader (`standard_dh` + `urdf_ndof`), ROS `.urdf` XML parser (`DtdProcessing.Prohibit`, `XmlResolver = null`, `<origin xyz>` meters -> mm conversion), ASCII & Binary `.stl` loader (`<= 65,536` triangles, binary length check BEFORE `"solid "` prefix check, rejects NaN/Inf).
6. `src/RobotHmi.Scene3D.Core/SceneGraphAndOverlayBuilder.cs` — OBB converters for both schemas (`WorkspaceZone` min/max+RPY and `world-snapshot/0.1` frames DAG + obstacles `quat_wxyz`), weld seam trail, `AllowedPoseEnvelopeDto`, and 60 Hz diff-only `Scene3DFrameBuilder` -> `ImmutableSceneGraphSnapshot`.
- **Tests:** `tests/RobotHmi.SdkTests/{RobotHmi.SdkTests.csproj, Program.cs, Scene3DHeadlessTests.cs}` (offline unit/security/OBB/URDF/STL/60Hz-diff tests + mandatory live C# vs C++ FK `< 1e-3 mm` test against real `robotcontroller_daemon.exe` across all 6 tracked fixtures).

## Done Criteria
- `dotnet build RobotHmi.sln -c Release` succeeds with `0` warnings / `0` errors.
- All offline Scene3D tests + security negative tests PASS.
- Live C# vs C++ `robotcontroller_daemon.exe` FK parity achieves `< 1e-3 mm` (and `< 1e-5 rad` orientation) on ALL 6 tracked fixtures (`robot_package_valid.yaml`, `robot_package_8axis_valid.yaml`, `ndof_scara_4dof.yaml`, `ndof_gantry_ppprr_5dof.yaml`, `ndof_cobot_7r.yaml`, `ndof_workcell_6r_track_pos_9dof.yaml`) plus jogged poses where jog is permitted.
- `PROD_DIFF <= 800`, `<= 6` product files, `0` NuGet, `0` UI/WPF/WinForms refs, `0` forbidden edits.
