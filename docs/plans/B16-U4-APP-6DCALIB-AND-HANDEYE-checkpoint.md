# Checkpoint: B16-U4-APP-6DCALIB-AND-HANDEYE

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Risk Tier:** `R3` (Industrial 6D TCP `ABC`, 4-Point Indirect Base & Hand-Eye `AX=XB` Calibration `F027`–`F029`)
- **Repo / Branch:** `repo-controller-app` / `b16/app-6dcalib-handeye`
- **Base Commit:** `d89b53c27350919aeb01ff6c124fbe04b9f4ee73`
- **Unit Commit:** `6e57be2a5b42ae6938a22f60642b62bd8c13ecea`
- **Status:** `COMMITTED_ON_UNIT_BRANCH` (`dirty=0`, `0` deletions, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget
- `CMakeLists.txt` (`66` lines, `+1/-1` — `find_package(robotcore_kernel 0.7 CONFIG REQUIRED)`)
- `include/robotcontroller/planning/AdvancedCalibrationSolvers.hpp` (`76 < 95` lines, new)
- `src/planning/AdvancedCalibrationSolvers.cpp` (`383 <= 400` lines, new)
- `tests/test_advanced_calibration_solvers.cpp` (`267 <= 270` lines, new)
- **Diff Summary:** `4` files, `PROD_DIFF = 461 <= 800`, `ALL_DIFF = 728 <= 800`.

## 2. Technical Summary & Safety Invariants
- Upgraded `repo-controller-app` to relocated `robotcore_kernel 0.7.0` and implemented clean-room `AdvancedCalibrationSolvers` (`F027`–`F029`):
  1. `SolveTcpOrientationAbc2Point` (KSS §5.10.2.4): solves orthonormal tool rotation `tcp_rpy_rad` (`ZYX`) from reference pin contact `q_ref`, `-X_tool` offset `q_negx`, and `-Y_tool` XY-plane offset `q_negy` while preserving `preserved_tcp_xyz_mm` and never mutating `SafetyConfig::tcp_xyz_mm` behind `SafetyShield`; uses uniform $O(\eta)$ Paul (1981) row-1 $R_z(-\text{yaw})R$ extraction (`frob <= 1.0e-12` across exact and near-gimbal-lock `pitch = ±90 deg`).
  2. `SolveBaseIndirectKabsch` (KSS §5.10.3.2): two-sided $3\times 3$ Givens/Jacobi SVD + Umeyama proper rotation ($\det(R)=+1$) supporting both coplanar and 3D 4-point+ CAD datum sets while rejecting mirror reflections (`HIGH_RESIDUAL`) and collinear/short-baseline geometry (`DEGENERATE_POSES`).
  3. `SolveHandEyeAxXb` & `SolveHandEyeAxXbFromJoints` + `SensorCalibRegistry`: replaces legacy identity placeholder with Park–Martin $\mathfrak{so}(3)$ initialization + 2-step chordal $SO(3)$ MLE + centered stationary-target translation LSQ (eliminating $R_{\text{st}}$ rotational lever-arm noise), closed-loop position/rotation residual checks, and append-only staged `sensor_calib_rev_NNNNNN.json` (`*.tmp -> rename`, `0` deletions).

## 3. Verification & Independent Dual Subagent Review (`R3`)
- **TDD Red -> Green:** [u4_tdd_red.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u4_tdd_red.log) (`3/4` failed) -> [u4_test_calib6d.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u4_test_calib6d.log) (`4/4` `R3` suites PASS: Unit + legacy parity + gimbal-lock + registry negative, Property noisy $SE(3)$ + mirror reflection + 1-axis degeneracy, Fuzz `5,000`, Timing `p99 < 150 µs`).
- **Worktree CTest & Strict Gate:** `25/25` CTest PASS ([u4_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u4_ctest.log)); root `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `2/2` + `30/30` + `4/4` PASS, [u4_gate_local.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u4_gate_local.log)).
- **Dual Read-Only Review (Round 2 Re-Verified after resolving `[MAJOR-1]`):**
  - `brand-spec-reviewer` ([636e94a2](conversation://636e94a2-02ee-464f-9b2c-9e51122f33e8)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([f234490c](conversation://f234490c-abf0-43f5-bad9-da6ffcd75a95)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
- **Remaining Gates:** `PENDING_LINUX_HW`; `R3` Human Safety Review required before remote merge or real hardware execution.
