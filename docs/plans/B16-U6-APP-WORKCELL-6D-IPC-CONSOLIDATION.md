# Plan: B16-U6-APP-WORKCELL-6D-IPC-CONSOLIDATION

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (Workcell 6D Calibration, Hand-Eye, 6-DoF Pose Review & DP RTCP Daemon IPC + Consolidated Merge)
- **Target Repo / Branch:** `repo-controller-app` / `b16/app-workcell-6d-ipc` -> merge `--no-ff` into `main`
- **Status:** `DONE`

## 1. Goal & Safety Invariants
Exposes Wave 5 orchestration over `ipc/1.0` via `WorkcellPoseCalibCoordinator` (`CALIBRATE_TCP_ORIENTATION_ABC`, `CALIBRATE_BASE_INDIRECT_4PT`, `CALIBRATE_HAND_EYE`, `GET_HAND_EYE_STATE`, `LOCATE_WORKPIECE_6D`, `REVIEW_WORKPIECE_POSE`, `OPTIMIZE_RTCP_WELD_JOB`):
1. Enforces `MANUAL_T1 + IDLE + HOMED` for calibration commands, blocks overwriting certified active safety TCP if mismatched, reloads `IpcDispatcher` tool catalog on `CALIBRATE_TCP_ORIENTATION_ABC`, and syncs `SET_SENSOR_CALIBRATION` to `robotperception_daemon` under `<= 450 ms` deadline.
2. Enforces mandatory Operator `accept`/`reject` on `LOCATE_WORKPIECE_6D` proposals (`D7` `operator_intervention` fail-closed), blocks `START_JOB`/`RESUME_JOB` while a 6D pose proposal is unreviewed, and runs full `SolveRobotIk6` + `CollisionPreflightChecker` + 16-substep `SafetyShield` preflight upon `accept`.
3. Arms `PositionerRtcpCoordinator` via `ArmExternalRtcpPlan` for `OPTIMIZE_RTCP_WELD_JOB`, preserves `F068` perception crash isolation, and brackets `PollOnce` with `500 µs` `D1` samples in `ControllerDaemonHost` so `D1/D3/D7/D8/D9/D10` skew stays `< 1 ms`.

## 2. Scope Fence
- **Files Allowed (9 files, `0` edits to `CMakeLists.txt` / `JobManager.cpp` / `MotionSimRunner.cpp` / `WeldWorkflowCoordinator.cpp`):**
  1. `include/robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp` (`< 95` lines)
  2. `src/ipc/WorkcellPoseCalibCoordinator.cpp` (`<= 380` lines)
  3. `include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` (`<= 85 < 100` lines)
  4. `src/ipc/ScanToWeldCoordinator.cpp` (`<= 430 <= 500` lines)
  5. `include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` (`<= 60 < 100` lines)
  6. `src/ipc/PositionerRtcpCoordinator.cpp` (`<= 445 <= 500` lines)
  7. `src/ipc/IpcDispatcher.cpp` (`<= 500` lines)
  8. `src/ipc/ControllerDaemonHost.cpp` (`<= 499 <= 500` lines)
  9. `tests/test_workcell_6d_daemon_ipc.cpp` (`<= 280` lines, 4 `R3` suites incl. live 2-daemon test)
- **Scope OUT:** No changes to `SafetyShield` or `RtCycle`; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u6_tdd_red.log`) -> TDD Green (`u6_test_workcell_ipc.log` & live 2-daemon `u6_test_workcell_ipc_real_perc.log`: `< 1 ms` D1/D3/D7/D8/D9/D10 sync, `F068` `TerminateProcess` crash isolation, 300-case fuzz `100% ERROR`).
2. Worktree & post-merge root `27/27` CTest PASS, strict gate PASS, dual review PASS.
