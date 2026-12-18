# Plan: B16-U4-APP-6DCALIB-AND-HANDEYE

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (Industrial 6D TCP `ABC`, 4-Point Indirect Base & Hand-Eye `AX=XB` Calibration `F027`–`F029`)
- **Target Repo / Branch:** `repo-controller-app` / `b16/app-6dcalib-handeye` (from `d89b53c27350919aeb01ff6c124fbe04b9f4ee73`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Upgrades `repo-controller-app` to relocated `robotcore_kernel 0.7` and implements clean-room `AdvancedCalibrationSolvers`:
1. **TCP 6D Orientation `ABC` 2-Point (`SolveTcpOrientationAbc2Point`, KSS §5.10.2.4):** Preserves calibrated `tcp_xyz_mm` and solves orthonormal tool rotation `tcp_rpy_rad` (ZYX) from reference pin contact `q_ref`, `-X_tool` offset `q_negx`, and `-Y_tool` XY-plane offset `q_negy` with minimum baseline distance, non-collinearity angle, $\det(R)=+1$, and Frobenius round-trip `< 1e-12` guards (never mutating `SafetyConfig::tcp_xyz_mm` behind `SafetyShield`).
2. **Indirect 4-Point+ CAD Base Calibration (`SolveBaseIndirectKabsch`, KSS §5.10.3.2):** Umeyama/SVD rigid registration mapping $\ge 4$ CAD datum points to measured TCP base coordinates with strict $\det(R)=+1$ reflection correction, triangle internal-angle/rank condition checks, and per-point/RMS residual bounds.
3. **True Hand-Eye Sensor Calibration `AX = XB` (`SolveHandEyeAxXb` + `SensorCalibRegistry`):** Replaces legacy placeholder `SensorManager::performHandEyeCalibration` with exact Park–Martin Lie-algebra $\mathfrak{so}(3)$ rotation + linear translation LSQ over $\ge 4$ non-coplanar flange motions, closed-loop residual check, and staged append-only `sensor_calib_rev_NNNNNN.json` (`*.tmp -> rename`, `0` deletions).

## 2. Scope Fence
- **Files Allowed (4 files, 1-line `CMakeLists.txt` `robotcore_kernel 0.7` exception):**
  1. `CMakeLists.txt`
  2. `include/robotcontroller/planning/AdvancedCalibrationSolvers.hpp` (`< 95` lines)
  3. `src/planning/AdvancedCalibrationSolvers.cpp` (`<= 400` lines)
  4. `tests/test_advanced_calibration_solvers.cpp` (`<= 270` lines, 4 `R3` suites + read-only legacy parity)
- **Scope OUT:** No edits to `MotionSimRunner`, `JobManager`, or `IpcDispatcher`; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u4_tdd_red.log`) -> TDD Green (`u4_test_calib6d.log`: Unit + legacy parity, Property noisy $SE(3)$ & mirror-reflection rejection, Fuzz `5,000`, Timing `p99 < 150 µs`).
2. Full worktree CTest `25/25` PASS (`u4_ctest.log`), root `./scripts/gate_local.sh --strict` PASS, dual review PASS.
