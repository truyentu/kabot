# Plan: B17-U4-APP-EXTROOT-CALIB-AND-ZONES

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (External Positioner 4-Pin Root Calibration, External Offset 3-Pt, Fixed Stationary TCP & Staged Workspace Zone Registry)
- **Target Repo / Branch:** `repo-controller-app` / `b17/app-extroot-calib-zones` (from `223589718e8a58f73a8efb33b005627ea09c0bd0`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Upgrade `repo-controller-app` to relocated `robotcore_kernel 0.8.0` and implement clean-room `ExternalCalibAndZoneRegistry`:
1. `SolveExternalRoot4Pin` (KSS §5.10.6.2): solves proper $SE(3)$ ($\det(R)=+1$, Umeyama two-sided Jacobi SVD) `T_base_posroot` from `4+` reference pin contacts across arbitrary `(E1, E2)` postures without requiring single-axis decoupled sweeps.
2. `SolveExternalOffset3Pt`: solves 3-point workpiece mount `T_faceplate_wp` at arbitrary `(E1, E2) != 0`.
3. `SolveFixedStationaryTcp`: solves stationary reference pin/tool pose in `base` from calibrated moving flange samples.
4. `WorkspaceZoneRegistry` (`workspace_zones_rev_NNNNNN.json` append-only staged `*.tmp -> rename`, `0` deletions) + `CheckTrajectoryWorkspaceZones` preflight evaluator across 6/8-axis discrete trajectories.

## 2. Scope Fence
- **Files Allowed (`4` files, 1-line `find_package(robotcore_kernel 0.8 CONFIG REQUIRED)` exception in `CMakeLists.txt`):**
  1. `CMakeLists.txt` (`+1/-1`)
  2. `include/robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp` (`< 95` lines)
  3. `src/planning/ExternalCalibAndZoneRegistry.cpp` (`<= 395` lines)
  4. `tests/test_external_calib_and_zones.cpp` (`<= 270` lines)
- **Budget:** `PROD_DIFF <= 490 <= 800`, `ALL_DIFF <= 760 <= 800`, `0` file deletions.

## 3. Verification Criteria
1. TDD Red -> Green (`u4_test_extcalib_zones.log`: 4 `R3` suites — Unit `< 0.05 mm` 4-pin root + 3-pt offset + stationary TCP + staged registry, Property mirror-reflection rejection / degenerate poses / zone trajectory blocking, Fuzz `5,000`, Timing `p99 < 150 µs`).
2. Full worktree `28/28` CTest PASS against relocated SDK `0.8.0`, strict gate PASS, dual review `0 BLOCKER / 0 MAJOR`.
