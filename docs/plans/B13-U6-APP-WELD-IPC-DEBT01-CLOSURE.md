# Plan: `B13-U6-APP-WELD-IPC-DEBT01-CLOSURE` (`R3` + Root Consolidation)
Trạng thái: DONE
Last updated: 2026-11-25

- **Repo / Branch:** `repo-controller-app` / `b13/app-weld-ipc-debt01` (parent: `B13-U5`) → `merge --no-ff` into `main`
- **Files Allowed (`7` files per approved narrow exception, `0` `CMakeLists.txt`/`IpcDispatcher.cpp` edits, all headers `< 100`, all `.cpp <= 500`, diff `<= 800`):**
  1. `include/robotcontroller/planning/CollisionPreflightChecker.hpp` (`< 60` lines)
  2. `src/planning/CollisionPreflightChecker.cpp` (`<= 340` lines: `CheckStepTrajectoryCollisionFree`)
  3. `include/robotcontroller/ipc/WeldWorkflowCoordinator.hpp` (`< 80` lines)
  4. `src/ipc/WeldWorkflowCoordinator.cpp` (`<= 485` lines: all 6 active `WeavePattern`s + `figure8_ratio` on `WEAVE_CONFIG` & `WELD_STATE`; `PLAN_CONTINUOUS_WELD_JOB` wiring `AnalyzeWeldPathConfig` + `PlanContinuousWeldPath` + 1 kHz `APPROACH -> SEAM -> CRATER_FILL/POSTFLOW -> RETRACT`)
  5. `include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` (`< 85` lines)
  6. `src/ipc/ScanToWeldCoordinator.cpp` (`<= 485` lines: 6-weave post-accept collision recheck, `WeldTorchOrientation` torch poses, continuous-job scan state invalidation + validated laser profile scan preset/joint_type mapping)
  7. `tests/test_continuous_weld_daemon_ipc.cpp` (4-group `R3`: 6 weaves + `figure8_ratio`, `PLAN_CONTINUOUS_WELD_JOB` live daemon execution, OBB collision rejection, `< 1 ms` D1/D3/D7/D8/D10 sync, fuzz & timing)
