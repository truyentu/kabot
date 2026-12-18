# Plan: B15-U1-CORE-NUMERICAL-IK-DISPATCH

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Last updated:** `2026-11-25`
- **Risk Tier:** `R3` (Core Kinematics, Multi-Robot Config Validation & `ADR-005` Solver Dispatch)
- **Target Repo / Branch:** `repo-core-kernel` / `b15/core-numerical-ik-dispatch` (from `6eadcf32cf0e99f73fc7a65907d7524fee88dc79`)
- **Status:** `DONE`

## 1. Goal & First-Principles Fixes over Legacy `Robot_controller`
Closes the last deferred item of **`SURVEY-DEBT-02`** and fulfills **`ADR-005`** (`F003`, `F008`–`F012`) via clean-room POD 0-heap `NumericalIk6` (Sugihara 2011 Levenberg–Marquardt $6 \times 6$ solver on $SE(3)$ logarithmic twist error + `ComputeGeometricJacobian`) and unified `SolveRobotIk6` / `SolveWeldingRobotIk6` solver dispatch.

Fixes 4 concrete defects verified in read-only legacy `KDLKinematics.cpp` (`ASSET-D03`) & `KinematicsTypes.cpp`:
1. **Unconditional file I/O in IK hot path (`KDLKinematics.cpp:173-178`):** Legacy opened/truncated `ik_debug.txt` inside `computeIK`. Fixed via pure stateless `noexcept` POD functions with zero I/O.
2. **Heap allocations & hard `orocos_kdl` dependency (`KDLKinematics.cpp:149,186`):** Replaced heap `KDL::JntArray` / `std::unique_ptr` solvers with fixed-size $6 \times 6$ Eigen `LDLT` (`#define EIGEN_NO_MALLOC`, `0` heap) working identically under both `KDL=ON` and `KDL=OFF`.
3. **Unbounded `while (diff > M_PI)` loops (`KDLKinematics.cpp:222-241`, `KinematicsTypes.cpp:71-73`):** Replaced with `O(1)` `std::remainder` angle normalization with `!std::isfinite` guards.
4. **Incomplete `AnalyticalCompatible()` & unvalidated `ik_solver: analytical` on offset/non-spherical wrists:** Wired `RobotKinConfig::AnalyticalCompatible()` to `IsPieperSphericalWristCompatible(*this)` and enforced fail-closed rejection in `RobotPackageLoader` when `ik_solver: analytical` is paired with non-Pieper geometry.

## 2. Scope Fence
- **Files Allowed (5 files, `0` edits to root `CMakeLists.txt`):**
  1. `include/robotcore/kinematics/NumericalIk6.hpp` (`< 100` lines, POD, `noexcept`)
  2. `src/kinematics/NumericalIk6.cpp` (`<= 450` lines, `#define EIGEN_NO_MALLOC`, `0` heap)
  3. `src/kinematics/KinematicsTypes.cpp` (`<= 95` lines)
  4. `src/config/RobotPackageLoader.cpp` (`<= 500` lines)
  5. `tests/test_numerical_ik_dispatch.cpp` (`<= 380` lines, 4 `R3` groups: Unit, Property, Fuzz, Timing)
- **Scope OUT:** No changes to `SafetyConfig.hpp`, `SafetyShield`, `RtCycle`, `AnalyticalPieperIK.cpp`, or sealed governance files; `0` file deletions.

## 3. Verification Criteria
1. TDD Red (`test_numerical_ik_dispatch` fails before implementation, logged to `u1_tdd_red.log`) -> TDD Green (`u1_test_num_ik.log`).
2. Full worktree CTest `28/28` PASS (`u1_ctest.log`), single-seed timing `p99 < 250 µs`, `0` prohibited RT/safety tokens, root `./scripts/gate_local.sh --strict` PASS (`u1_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
