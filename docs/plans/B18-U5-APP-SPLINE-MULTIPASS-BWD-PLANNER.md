# Plan: B18-U5-APP-SPLINE-MULTIPASS-BWD-PLANNER

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Curved 3D $C^2$ Spline `CONST_VEL` Planner, Multi-Pass Groove Layer Sequencer & KSS §6.16 Mid-Seam Backward Retrace / Overlap Restart Planner `F017`, `F041`, `F042`, `F044`, `F067`)
- **Target Repo / Branch:** `repo-controller-app` / `b18/app-spline-multipass-bwd` (from `B18-U4`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Implement `SplineMultiPassAndRestartPlanner`:
1. `PlanCurvedSplineWeldJob`: plans 6-axis or 8-DOF PA/1G RTCP curved 3D seam trajectories over `CartesianSplineInterpolator` (`CONST_VEL` torch speed, payload derating factor $\alpha \in [0.25, 1.0]$, Darboux-frame weave superposition, dynamic OBB collision & `WorkspaceZoneMonitor` preflight, and `1 kHz` `RtCycle`/`SafetyShield` `HARD_REJECT`).
2. `PlanMultiPassGrooveWeldJob`: sequences `ROOT -> FILL -> CAP` passes with per-pass $(\Delta y_k, \Delta z_k)$ lateral/normal torch offsets and `ADR-004 <= 20%` speed/wire trim into disjoint `SeamStepWindow`s separated by elevated `ARC_OFF` return bridges (`>= postflow + interpass_dwell_steps`).
3. `PlanBackwardOnSeamPath` & `BuildSeamOverlapRestartPlan`: given an interrupted/paused trajectory at step $k_{\text{halt}}$, generates a `MANUAL_T1 <= 250 mm/s` (`ARC_OFF`, two-step warning-acknowledged) smooth reverse retrace along `q_steps[k_halt .. k_overlap]` (`5..80 mm`) and an `AUTO` overlap-restart plan from $k_{\text{overlap}}$ to completion, verified through `WorkspaceZoneMonitor` and `SafetyShield`.

## 2. Scope Fence
- **Files Allowed (`3` new files, `0` edits to `CMakeLists.txt`):**
  1. `include/robotcontroller/planning/SplineMultiPassAndRestartPlanner.hpp` (`< 95` lines)
  2. `src/planning/SplineMultiPassAndRestartPlanner.cpp` (`<= 425` lines)
  3. `tests/test_spline_multipass_restart.cpp` (`<= 260` lines)
- **Budget:** `PROD_DIFF <= 520 <= 800`, `ALL_DIFF <= 755 <= 800`, `0` deletions.

## 3. Verification Criteria
1. TDD Red -> Green (`u5_test_spline_multipass.log`): 4 `R3` suites (Unit, Property, Fuzz `2,000`, Timing), worktree `32/32` CTest PASS against relocated SDK `0.9.0`, strict gate PASS, dual review `0 BLOCKER / 0 MAJOR`.
