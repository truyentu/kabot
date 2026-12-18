# Checkpoint: B18-U5-APP-SPLINE-MULTIPASS-BWD-PLANNER

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Risk Tier:** `R3` (Curved 3D $C^2$ Spline `CONST_VEL` Planner, Multi-Pass Groove Layer Sequencer & KSS §6.16 Mid-Seam Backward Retrace / Overlap Restart Planner `F017`, `F041`, `F042`, `F044`, `F067`)
- **Repo / Branch:** `repo-controller-app` / `b18/app-spline-multipass-bwd`
- **Base Commit:** `57f65abac327931e3e7fb0f6c49613d6278dfe9d` (`B18-U4`)
- **Unit Commit:** `eeca9c3abb8e789cae4f69c0c73a883c63fcc2da`
- **Status:** `COMMITTED_ON_UNIT_BRANCH` (`dirty=0`, `0` file deletions, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Metrics (`3` new files, `0` edits to `CMakeLists.txt`)
- `include/robotcontroller/planning/SplineMultiPassAndRestartPlanner.hpp` (new, `94 < 95 < 100` lines)
- `src/planning/SplineMultiPassAndRestartPlanner.cpp` (new, `420 <= 425 <= 500` lines)
- `tests/test_spline_multipass_restart.cpp` (new, `218 <= 260` lines)
- **Totals:** `PROD_DIFF = 514 <= 520 <= 800`, `ALL_DIFF = 732 <= 755 <= 800`, `0` file deletions.

## 2. Technical Summary & Safety Invariants
- `PlanCurvedSplineWeldJob` (`F017`, `F041`): plans 6-axis (spherical Pieper analytical + `ADR-005` offset-wrist numerical IK dispatch) and 8-DOF PA/1G RTCP curved 3D seam trajectories over `CartesianSplineInterpolator` (`CONST_VEL` torch speed, payload derating `payload_velocity_scale` & `payload_accel_jerk_scale` in `[0.25, 1.0]` across approach PTP, linear plunge/retract, spline cruise, and `SafetyShield` verification, adaptive Darboux-frame weave superposition, dynamic OBB collision & `WorkspaceZoneMonitor` preflight, and `SafeCeilSteps` `[conv.fpint]` UB protection).
- `PlanMultiPassGrooveWeldJob` (`F042`): sequences `1..8` `ROOT -> FILL -> CAP` passes with bounded lateral/normal torch offsets `(\Delta y_k, \Delta z_k)`, `ADR-004` `<= +-20%` travel-speed and wire-feed trims, elevated `ARC_OFF` interpass return bridges (`min(150, max(standoff, bridge_clearance))`), and cumulative `min_clearance_mm` / `WorkspaceZoneMonitor` preflight.
- `PlanBackwardOnSeamPath` & `BuildSeamOverlapRestartPlan` (`F044`, KSS §6.16): enforces `MANUAL_T1` (`<= 250 mm/s`), `warning_acknowledged == true`, and `arc_is_off == true`, blends sub-mrad halt pose error smoothly back along `source_traj` (`5..80 mm`), and builds a smooth overlap-restart trajectory from `overlap_step` to completion with exact monotone `tau_hist` window remapping across both `rem > 44` and short-tail `rem <= 44` branches.

## 3. Verification & Independent Dual Subagent Review
- **TDD Red -> Green:** [u5_tdd_red.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u5_tdd_red.log) -> [u5_test_spline_multipass.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u5_test_spline_multipass.log) (`4/4` `R3` suites PASS in `2782 ms`: Unit, Property, `2,000` randomized Fuzz mutations across all 4 APIs, and 5-sample median Timing `< 120 ms` / `< 80 ms`).
- **Worktree CTest (`32/32` suites against relocated SDK `0.9.0`):** [u5_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u5_ctest.log) (`100%` `32/32` PASS).
- **Strict Local Gate:** [u5_gate_local.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u5_gate_local.log) (`9/9` protected checksums PASS, `2/2 + 32/32 + 4/4` CTest PASS, `LOCAL_GATE: PASS`).
- **Dual Read-Only Review (`R3`, Round 2):**
  - `brand-spec-reviewer` ([0763842c](conversation://0763842c-5dca-4915-9323-4eb6b686f84a)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([e9c9e5aa](conversation://e9c9e5aa-edfe-4069-aab0-5edc46b31a2e)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
- **R3 Gate:** Requires Human Safety Review before real hardware execution (`PENDING_LINUX_HW`).
