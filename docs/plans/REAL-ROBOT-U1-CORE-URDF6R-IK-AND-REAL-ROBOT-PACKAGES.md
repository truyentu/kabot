# Plan: REAL-ROBOT-U1-CORE-URDF6R-IK-AND-REAL-ROBOT-PACKAGES (R3)

Trạng thái: R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN — merged --no-ff into repo-core-kernel @ 96dbb2af & repo-controller-app @ aa5d591d; root verified 100%; PENDING_LINUX_HW
Last updated: 2026-12-11

## Goal & Frozen Decisions
- **D1 = A:** Standardize all 3 real 6R industrial robots (`yaskawa_ma2010`, `kuka_kr10r1420`, `yaskawa_gp110`) on `convention: urdf_ndof` (`family: serial_6r`, `task_space_mask: se3_6dof`); keep `generic_6axis_e2` (`standard_dh`) untouched with zero regression.
- **D2 = A:** Keep HMI SDK `v0.1.1` frozen in U1; defer `base_mesh` and E1 workpiece attachment SDK changes to `REAL-ROBOT-U2` (SDK `v0.1.2`).

## Scope Fence & Worktrees

### 1. `debug_output/REAL-ROBOT/core-u1-wt` (`feat/real-robot-u1-urdf-ndof-ik` from `repo-core-kernel @ 23fb54ba`)
- **Product edit (`<= 40 L`, NO public header / ABI / `CMakeLists.txt` edits):**
  - `src/kinematics/NdofSolverInternal.cpp`: fix J1 azimuth seed calculation in `SolveArmIkInternal` to account for `joints[0]` world axis orientation (including negative `-Z` axis of KUKA KR10 R1420), `joints[0].sign`, and base `origin_xyz_mm` / `origin_rpy_rad`. Also support joint-2/3 seed diversity for arms whose forward reach uses positive J2 (e.g. Yaskawa MA2010/GP110) as well as negative J2 (KUKA KR10 R1420).
- **R3 4-Group Tests (auto-discovered via CMake GLOB):**
  - `tests/test_real_robot_urdf_ndof_ik.cpp`:
    1. **Unit:** J1 `-Z` axis, `sign = -1`, rotated `origin_rpy_rad`, fail-closed invalid inputs/unreachable/out-of-limits/inactive-slot non-zero, zero-heap (`#define EIGEN_NO_MALLOC` + counting allocation guard).
    2. **Property:** 50 diverse poses/robot across Yaskawa MA2010, KUKA KR10 R1420, Yaskawa GP110 — FK/IK roundtrip `< 1e-3 mm` & `< 1e-5 rad`, finite-difference Jacobian parity, `SafetyShield` + `BuildSafetyKinematicsModel` non-singular home and trajectory checks.
    3. **Fuzz:** 10,000 adversarial inputs across all 3 real URDF chains (NaN/Inf/extreme/invalid axis/corrupt transform) — 0 crash, 0 throw, fail-closed.
    4. **Timing:** p50/p99 latency for FK, Gramian `sigma_min`, `SafetyShield::Verify` (`< 50 us`), and local-seed IK across all 3 real robots.
- **Build & Relocated SDK Verification:**
  - Build MSVC Release `/W4 /WX` in `debug_output/REAL-ROBOT/build-core-u1` (KDL=ON) and verify KDL=OFF build.
  - Install relocated SDK to `debug_output/REAL-ROBOT/reloc_u1/{contracts,hardware,core_kdl_on,core_kdl_off}`.
  - Verify relocated consumer CTest (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only`, `sdk_consumer_rt_cycle_only`) PASS for both `KDL=ON` and `KDL=OFF`, with zero path leaks.

### 2. `debug_output/REAL-ROBOT/app-u1-wt` (`feat/real-robot-u1-6r-packages` from `repo-controller-app @ 098e22b8`, linked to `reloc_u1`)
- **Product C++ edits (`<= 220 L` total; `MotionSimRunner.cpp <= 500 L`, `JobManager.cpp <= 500 L`):**
  - `include/robotcontroller/planning/NdofCellSupport.hpp` & `src/planning/NdofCellSupport.cpp`: add 6R package-level helpers (`IsArm6Package`, `ToMotionCap6`, `ComputePackageFk6`, `SolvePackageIk6`, `SolvePackageNearestIk6`); include `flange_xyz_mm` in `DeriveNdofMotionCapN` reach.
  - `src/jobs/MotionSimRunner.cpp`: build `auto_limits_`/`t1_limits_` for 6R `urdf_ndof` via `ToMotionCap6(DeriveNdofMotionCapN)` (keeping `<= 500 L`).
  - `src/jobs/JobManager.cpp`: use `ComputePackageFk6`, `SolvePackageNearestIk6`, and `SafetyShield(pkg.safety, BuildPackageSafetyModel(pkg))` (keeping `<= 500 L`).
  - `src/jobs/ContinuousMotionExecutor.cpp`: use `ComputePackageFk6` in `ValidateDiscreteTrajectoryForMode`.
  - `src/planning/WeldPathConfigPlanner.cpp`: use `IsArm6Package`, `ComputePackageFk6`, `SolvePackageIk6`, `SolvePackageNearestIk6`, and `RtCycle(eff_safety, BuildPackageSafetyModel(pkg))`.
  - `src/ipc/WeldWorkflowCoordinator.cpp`: use `SafetyShield(pkg.safety, BuildPackageSafetyModel(pkg))` and `SolvePackageNearestIk6` in `BuildAndLoadContinuousJob`.
- **3 Real Robot Packages & 21 Normalized Binary STL Assets:**
  - `config/robots/{yaskawa_ma2010,kuka_kr10r1420,yaskawa_gp110}.yaml` (valid for both C++ `LoadRobotPackage` and C# SDK v0.1.1 `RobotPackageAndMeshLoader`; KR10 R1420 exact URDF reach 1420 mm, not KR6 R900; GP110 flange offset verified from `link_6_t.stl` = `200 mm`).
  - `config/robots/meshes/{yaskawa_ma2010,kuka_kr10r1420,yaskawa_gp110}/*.stl` (21 Binary STLs in mm, 80-byte header != `"solid"`, `<= 65,536` tris, `<= 16 MiB`; `kuka_kr10r1420/base_link.stl` QEM-decimated in pure `numpy`+`scipy` from 70,010 down to `<= 32,000` tris with 2-sided Hausdorff `< 0.25 mm`).
  - `config/robots/ROBOT_MESHES_SHA256.txt` (21 SHA-256 checksums) & `config/robots/THIRD_PARTY_NOTICES.md` (BSD-3-Clause, 0 path/token leaks).
- **R3 4-Group Tests (auto-discovered via CMake GLOB):**
  - `tests/test_real_robot_u1_urdf6r_packages_r3.cpp`: Unit/Property/Fuzz/Timing covering all 3 packages, catalog scan, STL binary/mm/header/cap/SHA256/zero-leak checks, `MotionSimRunner` + `JobManager` + `WeldPathConfigPlanner` + `WeldWorkflowCoordinator` + `IpcDispatcher` end-to-end flows on all 3 robots + `generic_6axis_e2` non-regression. Run `--gtest_repeat=3` + full app CTest regression.

## Gates & Invariants
- Keep 9 protected files sealed, `ADR-001..011` immutable, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, 0 file deletions, 0 remote push, 0 merge to `main`.
- `./scripts/gate_local.sh --strict` (Git Bash, High priority) PASS 9/9 checksums.
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`, 2/2 `VERDICT: READY`) required before local commit; stop at Human Safety Review R3 gate after local commit.
