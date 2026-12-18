# Plan: B14-U6-APP-EXTAXIS-RTCP-IPC

- **Batch:** `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
- **Risk Tier:** `R3` (Daemon IPC supervision for external axes, positioner calibration, PA/1G RTCP weld execution + CypWeld `external_axes` unlock + merge `--no-ff` into root `repo-controller-app` `main`)
- **Target Repo / Branch:** `repo-controller-app` / `b14/app-extaxis-rtcp-ipc` (stacked on `b14/app-positioner-rtcp-planner`)
- **Status:** `DONE`

## 1. Goal & Safety Architecture
1. **`PositionerRtcpCoordinator` (`include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` + `src/ipc/PositionerRtcpCoordinator.cpp`):**
   - Intercepts `ipc/1.0` commands (chained cleanly from `ScanToWeldCoordinator` without touching `IpcDispatcher.cpp` or `CMakeLists.txt`):
     - `GET_EXTERNAL_AXES`: returns configured external axis count, names, `q_rad`/`q_deg`, `qd_rad_s`, limits, active calibration phase/state/verification residual, and active RTCP weld plan status.
     - `SET_POSITIONER_ANGLE`: plans & starts synchronized 8-axis `JointPtpN` move for `E1/E2` in `MANUAL_T1` (requires `HOMED`, `IDLE`, no fault; keeps robot joints stationary).
     - `START_POSITIONER_CALIB`, `RECORD_POSITIONER_POINT`, `FINISH_POSITIONER_CALIB`: orchestrates 3-phase calibration (`POSITIONER_BASE`, `WORKPIECE_FRAME`, `VERIFICATION`) in `MANUAL_T1` and persists atomic `PositionerCalibRegistry` revisions.
     - `PLAN_RTCP_WELD_JOB`: validates scene freshness (`SCENE_STALE` fail-closed), runs `PlanRtcpContinuousWeld` + dynamic rotating-OBB collision preflight, and arms synchronized 8-axis RTCP continuous weld execution with `WeldWorkflowCoordinator` arc lifecycle (`MANUAL_T1` dry-run vs `AUTO` live arc + `0%` feed-hold/resume + `STOP_JOB`).
2. **CypWeld `external_axes` Unlock (`src/adapters/WeldJobAdapter.cpp`):**
   - Accepts `robot_requirements.external_axes` when `safety_cfg.num_joints > 6` and array length matches `safety_cfg.num_external_axes` (`1..5` safe axis names/entries); keeps rejecting `UNSUPPORTED_EXTERNAL_AXES` on 6-axis packages or mismatched counts.
3. **8-Axis D1 Joint State Logging (`ControllerDaemonHost`):**
   - Ensures D1 telemetry & `< 1 ms` event sync remain valid across `SELECT_ROBOT_MODEL` (`ma2010_d500_8axis`), positioner calibration, and RTCP weld execution.

## 2. Scope Fence (Approved 8-file Exception, `0` `CMakeLists.txt` / `0` `IpcDispatcher.cpp` edits)
- **Files Allowed (8 files, diff `<= 800` lines):**
  1. `include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` (`< 95` lines)
  2. `src/ipc/PositionerRtcpCoordinator.cpp` (`<= 440` lines)
  3. `include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` (`< 85` lines)
  4. `src/ipc/ScanToWeldCoordinator.cpp` (`<= 440` lines)
  5. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`< 98` lines)
  6. `src/ipc/ControllerDaemonHost.cpp` (`<= 475` lines)
  7. `src/adapters/WeldJobAdapter.cpp` (`<= 380` lines)
  8. `tests/test_extaxis_rtcp_daemon_ipc.cpp` (`<= 300` lines, 4 `R3` groups over real `robotcontroller_daemon.exe` subprocess)
- **Scope OUT:** `0` edits to `CMakeLists.txt`, `IpcDispatcher.cpp`, `JobManager.cpp`, or sealed governance files; `0` file deletions.

## 3. Verification & Merge Criteria
1. TDD Red (`u6_tdd_red.log`) -> TDD Green (`u6_test_ipc.log`).
2. Worktree CTest `22/22` PASS (`u6_ctest.log`) + root `./scripts/gate_local.sh --strict` PASS (`u6_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
4. Local commit on `b14/app-extaxis-rtcp-ipc`, merge `--no-ff` into root `repo-controller-app` `main`, rebuild root against relocated SDK `0.5.0`, and verify root `22/22` CTest PASS.
