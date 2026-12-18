# Checkpoint: B15-U1-CORE-NUMERICAL-IK-DISPATCH

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Risk Tier:** `R3` (Core Kinematics & `ADR-005` Solver Dispatch — closes `SURVEY-DEBT-02`)
- **Repo / Branch:** `repo-core-kernel` / `b15/core-numerical-ik-dispatch`
- **Base Commit:** `6eadcf32cf0e99f73fc7a65907d7524fee88dc79`
- **Unit Commit:** `93eb3a4da8dce7e7fed8908b63562d5c247e05af`
- **Status:** `COMMITTED_ON_UNIT_BRANCH` (`dirty=0`, `0` deletions, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget
- `include/robotcore/kinematics/NumericalIk6.hpp` (new, `77 < 100` lines)
- `src/kinematics/NumericalIk6.cpp` (new, `370 <= 500` lines, `#define EIGEN_NO_MALLOC`)
- `src/kinematics/KinematicsTypes.cpp` (`83 <= 500` lines, `+10/-6`)
- `src/config/RobotPackageLoader.cpp` (`499 <= 500` lines, `+5/-0`)
- `tests/test_numerical_ik_dispatch.cpp` (new, `319 <= 500` lines)
- **Diff Summary:** `5` files (`0` edits to `CMakeLists.txt`), `PROD_DIFF = 468 <= 800`, `ALL_DIFF = 787 <= 800`.

## 2. Technical Summary & Safety Invariants
- Implemented clean-room POD `0`-heap Sugihara (2011) Levenberg–Marquardt 6-DoF numerical IK (`SolveNumericalIk6`, `SolveNumericalIk6MultiBranch`, `SolveWeldingNumericalIk6`) on exact base-frame $SE(3)$ twist error + `ComputeGeometricJacobian`, including near-$0$ Taylor and near-$\pi$ axis extraction, post-projection FK/SE(3) residual verification (`ProjectAndVerifyInLimits`), and caller `max_iterations` cap preservation.
- Implemented unified `ADR-005` solver dispatch (`SelectEffectiveIkSolver`, `SolveRobotIk6`, `SolveWeldingRobotIk6`), wired `RobotKinConfig::AnalyticalCompatible()` to `IsPieperSphericalWristCompatible` (`STANDARD_DH` gated), upgraded `NormalizeAngle()` to `O(1)` `std::remainder` with `!std::isfinite` guard, and added fail-closed loader rejection when `ik_solver: analytical` is paired with non-Pieper DH.
- **Closes `SURVEY-DEBT-02`** on branch (working identically under both `KDL=ON` and `KDL=OFF`); `SafetyShield` retains 100% motion authority.

## 3. Verification & Independent Dual Subagent Review
- **TDD Red -> Green:** [u1_tdd_red.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4/u1_tdd_red.log) -> [u1_test_num_ik.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4/u1_test_num_ik.log) (`4/4` `R3` suites PASS: Unit, Property multi-robot + exact $\pi$ + unseeded multi-branch, Fuzz `10,000` with `valid=true` sentinels, Timing single-seed `p50 = 15.4 µs`, `p99 = 23.8 µs < 250 µs`).
- **Worktree CTest & Characterization:** `28/28` CTest PASS (`8.96 s`, [u1_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4/u1_ctest.log)); `char_kinematics` `1/1` PASS (`fail = 0`, [u1_char_kinematics.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4/u1_char_kinematics.log)); root `./scripts/gate_local.sh --strict` PASS (`9/9`, [u1_gate_local.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4/u1_gate_local.log)).
- **Dual Read-Only Review (Round 2):**
  - `brand-spec-reviewer` ([42c33932](conversation://42c33932-ee21-4c85-ab53-4f3731ab6d60)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([47267476](conversation://47267476-4131-4bd7-ab8c-352f57036b24)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
