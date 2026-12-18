# Plan: B15-U5-APP-LIVE-SEAM-TRACK-DAEMON-IPC

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (Live Laser Seam-Tracking Daemon IPC, Perception Crash Isolation `F068`, Multi-Robot IPC Dispatch & Consolidated `main` Merge)
- **Target Repo / Branch:** `repo-controller-app` / `b15/app-seam-track-daemon-ipc` -> merge `--no-ff` into consolidated `main`
- **Status:** `DONE`

## 1. Goal & Safety / IPC Contract
Completes `repo-controller-app` Wave 4 live seam-tracking orchestration and closes the remaining controller-side `Pieper` call sites of **`SURVEY-DEBT-02`**:
1. **Multi-Robot IK Closure Across Coordinators:**
   - Switches `WeldWorkflowCoordinator::BuildAndLoadContinuousJob` (approach pose IK) and `ScanToWeldCoordinator::VerifyWeldDocPlansAndCollision` (imported weld job preflight IK) from `SolvePieperIk6` to unified `SolveRobotIk6` so `PLAN_CONTINUOUS_WELD_JOB` and `SCAN_START -> REVIEW_SEAM_PROPOSAL` work seamlessly on both spherical-wrist (`ma2010`) and offset-wrist cobots (`ur10e_cobot_weld`).
2. **`SeamTrackingIpcCoordinator` (`ipc/1.0` + `perception-ipc/0.1`, `F033`, `F034`, `F051`, `F068`):**
   - Handles `CONFIGURE_SEAM_TRACKING` -> `SEAM_TRACKING_CONFIG_ACK` (`enabled`, `joint_preset`: `"v_groove"`/`"lap"`/`"fillet"`/`"auto"`, `max_lateral_mm <= 5.0`, `max_height_mm <= 5.0`, `max_step_rate_mm_s <= 50.0`, `require_arc_on`; rejects `enabled = true` with `PREFLIGHT_FAILED` when `!runner.Package().safety.allow_seam_offset` or `num_joints != 6`, logs `D7` `operator_intervention`).
   - Handles `GET_SEAM_TRACKING_STATE` -> `SEAM_TRACKING_STATE` (`configured`, `allow_seam_offset`, `enabled`, `require_arc_on`, `tracking_state`: `"OFF"`/`"ARMED"`/`"TRACKING"`/`"LOST_DECAY"`/`"PERCEPTION_OFFLINE"`/`"FAULT_ABORTED"`, `active_ik_solver`: `"ANALYTICAL"`/`"NUMERICAL"`/`"UNCONFIGURED"`, `active_wrist_type`, `joint_preset`, `perception_online`, `lateral_offset_mm`, `height_offset_mm`, `applied_offset_base_mm`, `clamped_envelope`, `clamped_20pct`, `confidence`, `lost_frames`).
   - Handles `RESET_SEAM_TRACKING` -> `SEAM_TRACKING_RESET_ACK` (clears active RT seam offset, resets supervisor, logs `D7` `operator_intervention` `"reset_seam_tracking"`).
   - `StepTrackingCycle`: polls `robotperception_daemon` (`LASER_PROFILE_TRACK`, bounded `<= 35 ms` timeout, decimated at `10` cycles = `100 Hz`) during active 6-axis weld motion, supports deterministic `sim_pin_dir/seam_drift.txt` (`<root_x_mm> <root_z_mm>` or `LOST`) for simulation/E2E thermal drift injection, computes instantaneous base-frame seam tangent & work-normal Darboux frame, updates `LiveSeamTrackerSupervisor` -> `MotionSimRunner::SetActiveSeamOffset`, and isolates perception crash/timeout (`F068` -> `PERCEPTION_OFFLINE` + smooth decay to `0.0`, `0` Shield faults!).
3. **`ControllerDaemonHost` Integration:**
   - Wires `SeamTrackingIpcCoordinator` into `ScanToWeldCoordinator` (`0` edits to `IpcDispatcher.cpp`, `JobManager.cpp`, or `CMakeLists.txt`), steps `StepTrackingCycle` inside `RunCoordinatorLoop` with `< 1 ms` `SyncD1WithRecentEvents`, and calls `SafeStopOnShutdown` on daemon teardown.

## 2. Scope Fence
- **Files Allowed (8 files, approved narrow exception):**
  1. `include/robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp` (new, `< 100` lines)
  2. `src/ipc/SeamTrackingIpcCoordinator.cpp` (new, `<= 400` lines)
  3. `include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` (`< 100` lines)
  4. `src/ipc/ScanToWeldCoordinator.cpp` (`<= 500` lines)
  5. `src/ipc/WeldWorkflowCoordinator.cpp` (`<= 500` lines)
  6. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`< 100` lines)
  7. `src/ipc/ControllerDaemonHost.cpp` (`<= 500` lines)
  8. `tests/test_live_seam_track_daemon_ipc.cpp` (new, `<= 320` lines)
- **Scope OUT:** `0` edits to `CMakeLists.txt`, `IpcDispatcher.cpp`, `JobManager.cpp`; `0` file deletions.

## 3. Verification & Done Criteria (`R3`)
1. TDD Red -> Green (`u5_tdd_red.log`, `u5_test_seam_ipc.log`, `u5_ctest.log` `24/24` PASS).
2. Four `R3` test groups in `test_live_seam_track_daemon_ipc.cpp` against live `ControllerDaemonHost` + `robotperception_daemon.exe` on `ur10e_cobot_weld`:
   - **Unit:** `CONFIGURE_SEAM_TRACKING` / `GET_SEAM_TRACKING_STATE` / `RESET_SEAM_TRACKING` contracts, reject on `ma2010` (`allow_seam_offset == false`), solver reporting (`ANALYTICAL` vs `NUMERICAL`).
   - **Property:** End-to-end `PLAN_CONTINUOUS_WELD_JOB` + `CONFIGURE_SEAM_TRACKING` + `START_JOB` on `ur10e_cobot_weld` with live `LASER_PROFILE_TRACK` thermal drift (`+2.2 mm`, `-1.3 mm`) + mid-weld `robotperception_daemon` hot-kill (`F068` -> `PERCEPTION_OFFLINE`, smooth decay to `0.0`, job finishes with `0` Shield faults) + `D1/D3/D7/D8/D9/D10` `< 1 ms` sync.
   - **Fuzz & Timing:** Malformed JSON payloads (`0` crashes, `100%` structured `ERROR`) and IPC/cycle latency guard.
3. Dual review (`0 BLOCKER / 0 MAJOR`) -> commit on `b15/app-seam-track-daemon-ipc` -> merge `--no-ff` into root `repo-controller-app` (`main`) -> root build + `24/24` CTest + `./scripts/gate_local.sh --strict` PASS.
