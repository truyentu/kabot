# Plan: B17-U5-APP-MULTISEAM-SEQUENCER-QP-PLANNER

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Held–Karp Exact Multi-Seam Sequencer, Elevated Air-Bridge Trajectory Stitcher & 8-Axis QP Coordinated / Locked-TCP RTCP Jog Planner)
- **Target Repo / Branch:** `repo-controller-app` / `b17/app-multiseam-qp-planner` (from `b17/app-extroot-calib-zones`)
- **Status:** `DONE` (`8741aa856a42ee90d6fa03d63c8895cbcaffb396`)

## 1. Goal & First-Principles Design
Implement clean-room non-RT `MultiSeamWeldPlanner`:
1. `SequenceMultiSeams`:
   - `OPTIMAL_TSP`: Held–Karp exact subset DP $O(2^M M^2 \cdot 4)$ ($M \le 12$) jointly optimizing seam visit order and reversible seam direction (`reversible == true/false`) over workpiece air-travel distance + surface-normal tilt transition penalty.
   - `SYMMETRIC_ALTERNATING`: alternates seams across opposite sides of the global workpiece centroid for thermal distortion balancing while optimizing seam direction and tie-breaking by transition cost.
2. `PlanMultiSeamWeldJob`:
   - Plans elevated `ARC_OFF` inter-seam air-bridges (`bridge_clearance_mm` along averaged surface normal, `min_bridge_steps >= 220` so `CRATER_FILL -> POSTFLOW -> IDLE` completes cleanly before re-ignition) stitched with per-seam PA/1G `PlanRtcpContinuousWeld` / `OptimizeRtcpWeldPathDp` windows (`SeamStepWindow` disjoint `[start_step, end_step]`).
   - Enforces `CheckTrajectoryWorkspaceZones` across full stitched trajectory (`start_q` + all steps including bridges), slice-by-slice `CheckRtcpTrajectoryCollisionFree` with `allow_workpiece_proximity == false` strictly on all `ARC_OFF` far-approach/air-bridge/post-retract intervals outside each seam's `standoff_mm` normal plunge/retract window (matching `OptimizeRtcpWeldPathDp`), full 1 kHz `RtCycle` (`HARD_REJECT`) + `SafetyShield` + ISO `T1 <= 250 mm/s` + `MultiAxisStepExecutor::Init` verification.
3. `PlanQpCoordinatedRtcpJogStep`:
   - `LOCKED_TCP_POSITIONER` (`SolvePositionerLockedTcpStep8` `< 0.05 mm` locked workpiece TCP drift while jogging `(E1, E2)`) and `WORKPIECE_TWIST` (`SolveRedundantWorkcellQp8` 8-DOF velocity QP with PA/1G nullspace gravity projection), enforcing `MANUAL_T1 <= 250 mm/s`, workspace zones, and 1 kHz `SafetyShield`.

## 2. Scope Fence
- **Files Allowed (`3` new files, `0` edits to `CMakeLists.txt` thanks to `CONFIGURE_DEPENDS`):**
  1. `include/robotcontroller/planning/MultiSeamWeldPlanner.hpp` (`< 90` lines)
  2. `src/planning/MultiSeamWeldPlanner.cpp` (`<= 395` lines)
  3. `tests/test_multiseam_weld_planner.cpp` (`<= 270` lines)
- **Budget:** `PROD_DIFF <= 485 <= 800`, `ALL_DIFF <= 755 <= 800`, `0` file deletions.

## 3. Verification Criteria
1. TDD Red (`u5_tdd_red.log`) -> Green (`u5_test_multiseam_planner.log`: 4 `R3` suites — Unit Held–Karp optimal tour/direction & symmetric alternating, Property disjoint `seam_windows` + `INSIDE_STOP` bridge zone rejection + OBB clamp bridge collision rejection + QP Locked-TCP `< 0.05 mm` & `T1 <= 250 mm/s` + Twist jog, Fuzz `2,000`, Timing `< 60 ms`).
2. Full worktree `29/29` CTest PASS against relocated SDK `0.8.0`, `./scripts/gate_local.sh --strict` PASS, dual subagent review `0 BLOCKER / 0 MAJOR`.
