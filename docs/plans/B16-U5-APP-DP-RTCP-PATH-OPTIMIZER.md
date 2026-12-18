# Plan: B16-U5-APP-DP-RTCP-PATH-OPTIMIZER

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (Globally Optimal 8-Axis Dynamic Programming RTCP Weld Path Optimizer `F061`)
- **Target Repo / Branch:** `repo-controller-app` / `b16/app-dp-rtcp-optimizer` (from `B16-U4`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Inspires `Gao (2018)` `OfflinePathOptimizer` (`F061`) into clean-room config-driven `OfflineRtcpDpOptimizer` (`OptimizeRtcpWeldPathDp`), fixing legacy hardcoded degree limits and callback heap overhead:
1. Constructs per-waypoint `(E1, E2)` candidate grids centered around analytical PA/1G downhand solutions (`SolvePositionerDownhandIk` + bounded tilt/yaw offsets within `RobotPackage` external-axis limits), evaluates unified `SolveWeldingRobotIk6` (`ANALYTICAL` spherical or `NUMERICAL` offset-wrist) and `ComputeGeometricJacobian` manipulability $\sigma_{\min}$.
2. Runs forward-backward Bellman Dynamic Programming minimizing weighted 8-axis joint displacement + gravity deviation + $1/\sigma_{\min}$ singularity + quadratic joint-limit margin, eliminating mid-seam wrist flips and local greedy dead-ends on 3D curved seams.
3. Synthesizes full `RtcpWeldPlanOutput` (`APPROACH -> PLUNGE -> SEAM -> CRATER/POSTFLOW -> RETRACT` with 6-pattern weave) verified through `CheckRtcpTrajectoryCollisionFree`, `RtCycle`, and `SafetyShield` `HARD_REJECT` (`MANUAL_T1 <= 250 mm/s` FK TCP cap).

## 2. Scope Fence
- **Files Allowed (3 files, `0` edits to `CMakeLists.txt`):**
  1. `include/robotcontroller/planning/OfflineRtcpDpOptimizer.hpp` (`< 95` lines)
  2. `src/planning/OfflineRtcpDpOptimizer.cpp` (`<= 390` lines)
  3. `tests/test_offline_rtcp_dp_optimizer.cpp` (`<= 270` lines, 4 `R3` suites)
- **Scope OUT:** No edits to `RtcpWeldPlanner.cpp`, `MotionSimRunner`, or `JobManager`; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u5_tdd_red.log`) -> TDD Green (`u5_test_dp_opt.log`: Unit + legacy DP cost parity, Property 3D saddle seam branch-continuity + full `RtCycle`/`SafetyShield` & rotating OBB verification, Fuzz `2,000`, Timing `dp_plan < 50 ms`).
2. Full worktree CTest `26/26` PASS (`u5_ctest.log`), root `./scripts/gate_local.sh --strict` PASS, dual review PASS.
