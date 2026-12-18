# Plan: B15-U4-APP-MULTI-ROBOT-IK-SEAM-ENGINE

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (Multi-Robot 6R Kinematics Dispatch, Non-RT Live Seam Tracker Supervisor & Closed-Loop 1 kHz Superposition Engine)
- **Target Repo / Branch:** `repo-controller-app` / `b15/app-multirobot-seam-engine`
- **Status:** `DONE`

## 1. Goal & Safety / Control Contract
Upgrades `repo-controller-app` to consume `robotcore_kernel` **SDK `0.6.0`** and closes the core planning/motion half of **`SURVEY-DEBT-02`** + **Wave 4 (`F033`, `F034`, `F051`)**:
1. **SDK `0.6.0` & Generic 6R Multi-Robot Dispatch:**
   - Bumps `find_package(robotcore_kernel 0.6 CONFIG REQUIRED)` in `CMakeLists.txt`.
   - Switches `JobManager::LoadAndPreflightJob` (`CARTESIAN` waypoint IK) and `WeldPathConfigPlanner` (`ValidPackage6`, `AnalyzeWeldPathConfig`, `PlanContinuousWeldPath`) from spherical-wrist-only `SolvePieperIk6` / `IsPieperSphericalWristCompatible` to unified `SelectEffectiveIkSolver` + `SolveRobotIk6` (`ANALYTICAL` for `MA2010`, `NUMERICAL` DLS for offset-wrist cobots like `UR10e`), while gating spherical coaxial `J4`/`J6` `WristSingularityAdaptive` strictly behind `pkg.kinematics.AnalyticalCompatible()`.
2. **`LiveSeamTrackerSupervisor` (`F033`, `F034`, `F051`):**
   - Deterministic non-RT supervisor transforming bounded sensor seam proposals `(lateral_offset_mm, height_offset_mm, valid, tracking_lost, ts_ns)` along the active seam Darboux frame `(tangent_base, normal_base)` (`cross_base = normal_base x tangent_base` for lateral, `normal_base` for height) into a base-frame `std::array<float, 6> base_offset_mm_rad`.
   - Enforces fail-closed envelope clamps (`max_lateral_mm <= 5.0`, `max_height_mm <= 5.0`), monotonic freshness timeout (`max_stale_ns`, default `150 ms`), bounded slew rate (`max_step_rate_mm_s`), optional `require_arc_on` gating, and immediate smooth decay-to-zero (`enabled = false`, `offset = {0..0}`) on `tracking_lost`, stale sample, invalid/NaN input, or perception offline (`F068`).
3. **Closed-Loop 1 kHz Seam Superposition in `MotionSimRunner`:**
   - Exposes `SetActiveSeamOffset`, `ClearActiveSeamOffset`, and `ActiveSeamState` (`noexcept`), rejecting `enabled = true` with `INVALID_CONFIG` if `!pkg_.safety.allow_seam_offset`.
   - Subtracts `rt_cycle_->GetSeamState().active_dq_rad` and `active_dqd_rad_s` from nominal 6-axis feedback before stepping `ContinuousMotionExecutor` / `RtTrajectoryTracker` so nominal tracking tolerances (`1e-4 rad`) remain exact without false faults while total `q_nom + dq_seam` is verified every 1 kHz cycle by `SafetyShield`.
   - Automatically clears `seam_offset_enabled` when the nominal trajectory reaches its end and holds `TRAJECTORY_ACTIVE -> IDLE` until `!rt_cycle_->GetSeamState().active` and velocity settles, ensuring any active seam offset smoothly decays back to exact `0.0` at weld segment completion and automatically resets on stop/pause/mode-change/fault.

## 2. Scope Fence
- **Files Allowed (8 files, approved narrow exception):**
  1. `CMakeLists.txt` (1-line bump `0.5` -> `0.6`)
  2. `include/robotcontroller/welding/LiveSeamTrackerSupervisor.hpp` (new, `< 100` lines)
  3. `src/welding/LiveSeamTrackerSupervisor.cpp` (new, `<= 320` lines)
  4. `include/robotcontroller/jobs/MotionSimRunner.hpp` (`< 100` lines)
  5. `src/jobs/MotionSimRunner.cpp` (`<= 500` lines)
  6. `src/jobs/JobManager.cpp` (`<= 500` lines)
  7. `src/planning/WeldPathConfigPlanner.cpp` (`<= 500` lines)
  8. `tests/test_multirobot_ik_and_seam_engine.cpp` (new, `<= 320` lines)
- **Scope OUT:** No IPC/ZMQ changes yet (`B15-U5`), no changes to `repo-core-kernel` or `repo-contracts`, `0` file deletions.

## 3. Verification & Done Criteria (`R3`)
1. TDD Red -> Green (`u4_tdd_red.log`, `u4_test_seam_engine.log`, `u4_ctest.log` `23/23` PASS) against relocated split-prefix SDK `0.6.0` (`0` `repo-core-kernel/src` leaks).
2. Four `R3` test groups in `test_multirobot_ik_and_seam_engine.cpp`:
   - **Unit:** `ur10e_cobot_weld` YAML load (`wrist_type: offset`, `ik_solver: numerical`, `allow_seam_offset: true`), Darboux transform, `> 5 mm` clamp, stale `150 ms` decay, `!allow_seam_offset` reject.
   - **Property:** Cobot end-to-end Homing + Joint/Cartesian Jog + Cartesian Waypoint Job + `AnalyzeWeldPathConfig` + `PlanContinuousWeldPath` (`MoveL` + `CornerBlend` + `MoveC`) + 6 Weave patterns + closed-loop thermal drift tracking (`+2.5 mm` lateral, `-1.5 mm` height) + `tracking_lost` smooth decay to `0.0` + `PauseJob -> ResumeJob` preservation, all `100%` `SafetyShield` `ACCEPT` under `<= 20%` `ADR-004` authority cap.
   - **Fuzz:** `5,000` randomized sensor proposals (`NaN`/`Inf`/out-of-range/stale/dropouts) -> `0` crashes, `0` unbounded outputs.
   - **Timing:** `LiveSeamTrackerSupervisor::Evaluate` `p99 < 20 µs`; cobot `AnalyzeWeldPathConfig` `< 25 ms`.
3. Root `./scripts/gate_local.sh --strict` PASS + dual review (`brand-spec-reviewer` + `brand-code-reviewer`, `0 BLOCKER / 0 MAJOR`) -> local commit on `b15/app-multirobot-seam-engine`.
