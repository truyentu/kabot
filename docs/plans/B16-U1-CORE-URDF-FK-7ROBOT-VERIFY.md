# Plan: B16-U1-CORE-URDF-FK-7ROBOT-VERIFY

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (Core Kinematics, Multi-Vendor `URDF <-> DH` Verification & `ADR-005` 7-Robot Onboarding)
- **Target Repo / Branch:** `repo-core-kernel` / `b16/core-urdf-fk-7robot` (from `f1aa2e1db8b2c4d5fd950cf9417ba853b5eacc38`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Fulfills `ADR-005` M1 exit criterion (*"load 7 robot packages, FK khớp analytical vs URDF < 0.01 mm"*) and `F003`/`F004` without altering `sizeof(SafetyConfig) == 792`:
1. Clean-room POD `0`-heap `#define EIGEN_NO_MALLOC` `UrdfForwardKinematics` (`ComputeUrdfForwardKinematics6`, `ComputeUrdfGeometricJacobian6`, `VerifyDhAgainstUrdf6`):
   - Evaluates exact URDF joint chain $T_i = \operatorname{Trans}(\mathbf{p}_i)\operatorname{RPY}_{\text{ZYX}}(\mathbf{r}_i)\operatorname{Rot}(\hat{\mathbf{a}}_i, q_i)$ + optional flange transform + tool `(tcp_xyz_mm, tcp_rpy_rad)` with analytical geometric Jacobian (fixing central-difference truncation & heap `std::vector` + logger mutex defects in legacy `UrdfForwardKinematics.cpp`).
   - Deterministically cross-checks `ComputeForwardKinematics` (Standard-DH) against `ComputeUrdfForwardKinematics6` across zero, home, mid-range, and Halton postures in `[q_min, q_max]`, failing closed if position error exceeds `pos_tol_mm` (default `0.01 mm`) or $SO(3)$ geodesic angle error exceeds `ori_tol_rad` (default `1.0e-4 rad`).
2. Private config validator `UrdfPackageValidator` wired into `LoadRobotPackage`: when optional `kinematics.urdf` / per-joint `urdf` (`origin_xyz_mm`, `origin_rpy_deg`, `axis`) is present in YAML, populates `JointConfig` URDF fields and enforces `VerifyDhAgainstUrdf6` before atomic package publication (100% backward compatible when `urdf` is omitted).
3. Verifies 7 distinct industrial 6R robot geometries (`MA2010`, `GP12`, `KR10_R1420`, `KR6_R900`, `UR5e`, `UR10e`, `GENERIC_6R`) for `< 0.01 mm` `DH <-> URDF` parity and `SolveRobotIk6` (`ANALYTICAL` spherical + `NUMERICAL` offset-wrist) convergence.

## 2. Scope Fence
- **Files Allowed (7 files, `0` edits to `CMakeLists.txt` or `SafetyConfig.hpp`):**
  1. `include/robotcore/kinematics/UrdfForwardKinematics.hpp` (`< 95` lines)
  2. `src/kinematics/UrdfForwardKinematics.cpp` (`<= 300` lines, `#define EIGEN_NO_MALLOC`)
  3. `include/robotcore/config/RobotPackageLoader.hpp` (`<= 80 < 100` lines)
  4. `src/config/UrdfPackageValidator.hpp` (`< 45` lines, private)
  5. `src/config/UrdfPackageValidator.cpp` (`<= 140` lines, private)
  6. `src/config/RobotPackageLoader.cpp` (`<= 495 <= 500` lines)
  7. `tests/test_urdf_fk_7robot_verify.cpp` (`<= 300` lines, 4 `R3` suites)
- **Scope OUT:** No changes to `SafetyShield`, `RtCycle`, `abi_rt_v1.h`, or sealed governance files; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u1_tdd_red.log`) -> TDD Green (`u1_test_urdf_fk.log`: Unit, Property 7-robot `< 0.01 mm` + axis-sign mismatch rejection, Fuzz `10,000`, Timing `p99 < 15 µs`).
2. Full worktree CTest `30/30` PASS (`u1_ctest.log`), `0` prohibited RT/safety tokens, root `./scripts/gate_local.sh --strict` PASS (`u1_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
