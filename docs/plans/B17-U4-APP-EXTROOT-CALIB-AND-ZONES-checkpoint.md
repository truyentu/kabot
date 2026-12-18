# Checkpoint: B17-U4-APP-EXTROOT-CALIB-AND-ZONES

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Risk Tier:** `R3` (External Positioner 4-Pin Root Calibration, External Offset 3-Pt, Fixed Stationary TCP & Staged Workspace Zone Registry)
- **Repo / Branch:** `repo-controller-app` / `b17/app-extroot-calib-zones`
- **Commit:** `ec16683dfe5b4b044ce24ccdd2ec7e36b2f15966` (parent `223589718e8a58f73a8efb33b005627ea09c0bd0`, `dirty=[]`)
- **Status:** `DONE` (`PENDING_LINUX_HW`, `R3` Human Safety Review required before real hardware)

## 1. Files & Diff Metrics (`4` files, `0` deletions)
- `CMakeLists.txt` (`+1 / -1` -> `find_package(robotcore_kernel 0.8 CONFIG REQUIRED)`)
- `include/robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp` (`86` lines `< 95`)
- `src/planning/ExternalCalibAndZoneRegistry.cpp` (`386` lines `<= 395`)
- `tests/test_external_calib_and_zones.cpp` (`269` lines `<= 270`)
- **Totals:** `PROD_DIFF = 474 <= 490 <= 800`, `ALL_DIFF = 743 <= 760 <= 800`, `0` file deletions.

## 2. Verification Evidence
- **TDD Red:** `debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u4_tdd_red.log` (`1` passed, `3` failed).
- **TDD Green (`4/4` `R3` suites):** `debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u4_test_extcalib_zones.log` (Unit `< 0.02 mm` 4-pin root from `180 deg` opposite yaw seed + 8-axis joint-space 4-pin + 3-pt external offset + simultaneous/known stationary TCP + staged `workspace_zones_rev_NNNNNN.json` + corrupt fail-closed; Property mirror-reflection `HIGH_RESIDUAL` + single-axis & rotated-root coupled 9-DOF rank-8 `DEGENERATE_POSES` + 8-axis/6-axis/dual-TCP trajectory zone blocking; Fuzz `5,000`; Timing `p99 < 150 us`).
- **Full Worktree CTest (relocated SDK `0.8.0`):** `debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u4_ctest.log` (`28/28` PASS).
- **Strict Local Gate:** `debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u4_gate_local.log` (`9/9` protected checksums PASS, `2/2 + 31/31 + 4/4` CTest PASS).
- **Independent Dual Subagent Review (`R3`):**
  - `brand-spec-reviewer` (`8341d8a3-f6f0-4a74-8411-4126d8cf964b`): Round 4 **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NIT`).
  - `brand-code-reviewer` (`ce0284ab-3621-4569-bd18-369e29a8b7a9`): Round 4 **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).
