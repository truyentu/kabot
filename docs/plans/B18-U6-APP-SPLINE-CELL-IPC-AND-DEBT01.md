# Plan: B18-U6-APP-SPLINE-CELL-IPC-AND-DEBT01

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Wave 7 Spline Multi-Pass, Cell `AUT EXT`, Payload, Backward/Overlap Restart & Support Bundle IPC + Closure of `B17-DEBT-01` + `repo-controller-app` Consolidation)
- **Target Repo / Branch:** `repo-controller-app` / `b18/app-spline-cell-ipc` (from `B18-U5`) -> `--no-ff` merge to `main`
- **Status:** `DONE`

## 1. Goal & First-Principles Design
1. **Close `B17-DEBT-01` 100%:** Align `MultiSeamCadZoneCoordinator::PreflightNonRtcpZones` for `IMPORT_WELD_JOB` 1-to-1 with `WeldWorkflowCoordinator` across all 3 payload forms (`"job_id"` from `workspace_.jobs_dir`, `"weld_job"` object, and `"weld_job_json"` string) so static workspace zone violations reject before load on every form.
2. **Wire Wave 7 IPC (`SplineMultipassCellCoordinator`):** Chain cleanly from `MultiSeamCadZoneCoordinator` (`0` edits to `IpcDispatcher.cpp`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, `ControllerDaemonHost.cpp`, `MotionSimRunner.cpp`) exposing 11 Wave 7 `ipc/1.0` commands (`GET_WAVE7_CELL_SPLINE_STATE`, `CONFIGURE_TOOL_PAYLOAD`, `CONFIGURE_AUT_EXT_CELL`, `STEP_AUT_EXT_PLC_IO`, `ANALYZE_CURVED_WELD_GROOVE`, `REVIEW_CURVED_GROOVE_PROPOSAL`, `PLAN_SPLINE_MULTIPASS_WELD_JOB`, `ACK_BACKWARD_WARNING`, `STEP_BACKWARD_ON_PATH`, `PREPARE_SEAM_OVERLAP_RESTART`, `EXPORT_SUPPORT_BUNDLE` — with `ACK_BACKWARD_WARNING` & `STEP_BACKWARD_ON_PATH` enforcing KSS §6.16 two-step confirmation), enforcing `$USER_SAF` fence & unreviewed groove proposal interlocks, `< 500 ms` `F068` perception isolation, and `< 1 ms` `D1..D10` clock sync.

## 2. Scope Fence
- **Files Allowed (`<= 7` coordinator files exception, `0` edits to `CMakeLists.txt`):**
  1. `include/robotcontroller/ipc/SplineMultipassCellCoordinator.hpp` (`< 90` lines)
  2. `src/ipc/SplineMultipassCellCoordinator.cpp` (`<= 395 <= 500` lines)
  3. `include/robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp` (`< 65` lines)
  4. `src/ipc/MultiSeamCadZoneCoordinator.cpp` (`<= 390 <= 500` lines)
  5. `include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` (`< 80` lines)
  6. `src/ipc/PositionerRtcpCoordinator.cpp` (`<= 498 <= 500` lines)
  7. `tests/test_spline_cell_ipc_and_debt01.cpp` (`<= 275` lines)
- **Budget:** `PROD_DIFF <= 540 <= 800`, `ALL_DIFF <= 800`, `0` file deletions.

## 3. Verification Criteria
1. TDD Red -> Green (`u6_test_spline_cell_ipc.log`): 4 `R3` suites including 3-form `B17-DEBT-01` zone preflight + live 2-daemon `robotperception_daemon` Wave 7 E2E (`< 500 ms` crash isolation, `< 1 ms` `D1..D10` sync).
2. Worktree & consolidated root `33/33` CTest PASS against relocated SDK `0.9.0`, strict gate PASS, dual review `0 BLOCKER / 0 MAJOR`, `--no-ff` merge to `repo-controller-app` `main`.
