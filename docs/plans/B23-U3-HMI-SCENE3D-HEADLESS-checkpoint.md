# Checkpoint — B23-U3-HMI-SCENE3D-HEADLESS

- **Unit ID:** `B23-U3-HMI-SCENE3D-HEADLESS`
- **Risk Tier:** `R2`
- **Target Repo:** `repo-hmi`
- **Branch / Commit:** `b23/hmi-scene3d-headless` @ `b20eab12` -> Round-1 fix `ab5c61a3` -> Round-2 final **`f017d01e56efdbdbc71756ad860fd7618d068fd8`**
- **Local Merge into `repo-hmi main`:** consolidated @ **`c80c5f677da87c889f837e58e3478f5c31a604d9`** (`--no-ff`)
- **Worktree (preserved):** `debug_output/B23-HMI-SDK-PRODUCER-V4/u3-scene3d-headless-wt`

## Product Scope & Diff
- **Product Files (6 <= 6 cap):**
  1. `RobotHmi.sln` (`+6 / -0`)
  2. `src/RobotHmi.Scene3D.Core/RobotHmi.Scene3D.Core.csproj` (`+9`, `net8.0`, `0` NuGet, `0` ProjectReferences, `0` UI frameworks)
  3. `src/RobotHmi.Scene3D.Core/Scene3DModels.cs` (`+101`)
  4. `src/RobotHmi.Scene3D.Core/NdofKinematics3D.cs` (`+75`)
  5. `src/RobotHmi.Scene3D.Core/RobotPackageAndMeshLoader.cs` (`+366`, safe `ReqMap` DH lookup, dynamic `nestedIndent` for 2-space/deep YAML, strict units/sign/axis/normal/STL/sandbox guards)
  6. `src/RobotHmi.Scene3D.Core/SceneGraphAndOverlayBuilder.cs` (`+234`, strict `units`/OBB/NaN seam guards + 60 Hz diff-only snapshot builder)
- **Total `PROD_DIFF`:** `791` lines (`<= 800` cap).
- **Test Files Added/Updated:** `tests/RobotHmi.SdkTests/{RobotHmi.SdkTests.csproj, Program.cs, Scene3DHeadlessTests.cs}`.
- **Forbidden Areas Touched:** `0`.

## Verification Evidence (Final Consolidated `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9`)
- `dotnet build repo-hmi/RobotHmi.sln -c Release --nologo -nr:false`: `0 Warning(s)`, `0 Error(s)`.
- Offline `RobotHmi.SdkTests.exe`: `[B23-U3] Scene3D.Core headless tests PASSED` (safe DH `ReqMap`, 2-space & deep YAML `nestedIndent`, ROS `.urdf` `m -> mm` + XXE DTD reject, ASCII & Binary `.stl` including `"solid "`-prefixed binary + `65,537` triangle reject + NaN vertex/seam/normal guards + path traversal/out-of-root/oversize/NTFS junction/ADS `:` reject, both OBB schemas `workspace-zones/0.1` & `world-snapshot/0.1` + cycle/non-unit-quat/min>=max/center>1e6 negative cases, 11-DOF `Inv(w_wp)*w_tcp` rigid identity, weld seam trail, `AllowedPoseEnvelopeDto`, 60 Hz diff-only `ChangedNodeIds == 0` steady state).
- **Live C# vs C++ `robotcontroller_daemon.exe` FK Parity (`< 1e-3 mm`, `< 1e-5 rad`, `LEAKED_PROCESSES=0`):**
  - `robot_package_valid.yaml`: `home_pos_err=0.000E+000 mm`, `home_rot_err=0.000E+000 rad`
  - `robot_package_8axis_valid.yaml`: `home_pos_err=0.000E+000 mm`, `home_rot_err=0.000E+000 rad`
  - `ndof_scara_4dof.yaml`: `home_pos_err=0.000E+000 mm` | `moved_pos_err=0.000E+000 mm` (`home_rot_err=0`, `moved_rot_err=0`)
  - `ndof_gantry_ppprr_5dof.yaml`: `home_pos_err=0.000E+000 mm` | `moved_pos_err=0.000E+000 mm` (`home_rot_err=0`, `moved_rot_err=0`)
  - `ndof_cobot_7r.yaml`: `home_pos_err=0.000E+000 mm` | `moved_pos_err=0.000E+000 mm` (`home_rot_err=0`, `moved_rot_err=0`)
  - `ndof_workcell_6r_track_pos_9dof.yaml`: `home_pos_err=0.000E+000 mm` | `moved_pos_err=0.000E+000 mm` (`home_rot_err=0`, `moved_rot_err=0`)
  - `robot_package_e2_valid.yaml` (non-singular DH jog check): `home_pos_err=0.000E+000 mm` | `moved_pos_err=0.000E+000 mm`, `moved_rot_err=2.107E-008 rad`

## Independent Dual Read-Only Review (`AGENTS.md §12`, on `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9`)
- `brand-spec-reviewer` (`conversationId: c14499ff-6c4d-4c42-a536-07d2e90598bc`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`, explicitly confirmed Round-2 U3 MAJOR fixes for safe DH lookup, dynamic `nestedIndent`, and strict units/OBB/NaN/normal guards closed cleanly).
- `brand-code-reviewer` (`conversationId: 58ec7392-6d0c-4797-9e92-a769fc66e5d2`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`, explicitly confirmed Round-2 U3 MAJOR fixes closed cleanly with 0 regressions; 1 non-blocking extreme-float `MINOR` logged in `DEBT.md` `B23-DEBT-01`).
