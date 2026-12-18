# Plan: E6-U4-APP-DAEMON-FLYWHEEL-IPC

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md`)
- **Risk:** `R3` (`repo-controller-app`, Non-RT Daemon D1 Capture & Safety-Gated Model Rollout IPC — requires 4-group safety tests & Human Safety Review R3 before merge/hardware)
- **Base -> Branch:** `e6/app-d1-disk-guard` -> `e6/app-daemon-flywheel-ipc`
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4-app-ipc-wt/repo-controller-app`

## Goal
1. Wire `JointStateLogger` (D1 capture + `DiskHealthMonitor` + staged `dataplane_health.json`) into `ControllerDaemonHost` so every configured daemon cycle records time-synced D1 joint states alongside D3/D7/D8/D10 (without touching RT core or dropping D10 safety logs).
2. Implement **`FlywheelIpcCoordinator`** exposing 4 `ipc/1.0` commands (`GET_DATAPLANE_STATE`, `GET_MODEL_REGISTRY`, `PROMOTE_CANARY_MODEL`, `ROLLBACK_MODEL`) with `R3` safety gates:
   - `PROMOTE_CANARY_MODEL` and `ROLLBACK_MODEL` require `configured`, `IDLE`, no active job/weld, no `FAULT_LATCHED`/E-stop/drive fault, explicit `"operator_confirmed": true`, fail-closed `D7` `OperatorEvent` audit log, bounded perception timeout `<= 450 ms < 500 ms` (`F068`), and immediately invalidate any pending/accepted scan proposal (`ScanToWeldCoordinator::OnPostCommandAccepted`) on model change.
   - Keep `IpcDispatcher.cpp <= 500` lines by cleanly delegating to `FlywheelIpcCoordinator`.

## Files Allowed (7 files — narrow approved exception, `<= 800` diff lines, `0` CMakeLists edits)
1. `include/robotcontroller/ipc/FlywheelIpcCoordinator.hpp` (new, `< 100` lines)
2. `src/ipc/FlywheelIpcCoordinator.cpp` (new)
3. `include/robotcontroller/ipc/IpcEnvelope.hpp` (`< 100` lines)
4. `src/ipc/IpcDispatcher.cpp` (`<= 500` lines)
5. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`< 100` lines)
6. `src/ipc/ControllerDaemonHost.cpp`
7. `tests/test_flywheel_daemon_ipc.cpp` (new, auto-discovered — 4-group R3 tests: Unit/Property/Fuzz/Timing)

## Verification & Done Criteria
- TDD RED logged (`u4_tdd_red.log`).
- Clean MSVC Release build `/W4 /WX`, `16/16` CTest PASS (4-group R3 safety tests: D1+D3+D7+D8+D10 `< 1 ms` sync, reject promote/rollback when busy/unconfirmed/faulted/offline `< 500 ms`, invalidate scan proposal on model switch, D10 preserved on disk full, Property/Fuzz/Timing).
- `0` core/perception src leaks, `./scripts/gate_local.sh --strict` PASS, dual read-only review `0 BLOCKER / 0 MAJOR`, re-verify before local commit.
