# Plan: B21-U1-APP-IPC-ROUTER-REFACTOR

- **Trạng thái:** `DONE`
- **Last updated:** `2026-12-02`
- **Batch:** `B21-HYBRID-BURST-IR-IPC-V11-V4`
- **Risk Tier:** `R2` (Pure IPC Coordinator Flattening Refactor — `0` Behavior Change)
- **Target Repo / Branch:** `repo-controller-app` / `b21/app-ipc-router-refactor` (from `main` @ `0bcf05fec4fec93fe93ef38f6cd67828091a4dd5`)
- **Worktree:** `debug_output/B21-HYBRID-BURST-IR-IPC-V11-V4/u1-app-ipc-router-refactor-wt`

## 1. Design & Behavioral Preservation Invariants
1. **Eliminate `6/6` `friend class` & 5-Level Nested `unique_ptr` Chain:**
   - Remove all `friend class` declarations from `ScanToWeldCoordinator.hpp`, `WorkcellPoseCalibCoordinator.hpp`, `MultiSeamCadZoneCoordinator.hpp`, `SplineMultipassCellCoordinator.hpp`, and `PositionerRtcpCoordinator.hpp` (`6/6 -> 0`).
   - Remove nested `std::unique_ptr` ownership (`workcell6d_`, `multiseam_`, `wave7_`, `wave8_`) from coordinator headers; register all Wave 3–8 coordinators flatly via `CellSharedContext` and `IIpcCommandModule`.
2. **100% Preservation of 2-Phase Interception Order & `94` `ipc/1.0` Commands:**
   - Phase 1: `Flywheel` -> `Scan::TryInterceptPre` (`GET_CALIBRATION_STATE`, `GET_SCAN_STATE`, global pending-proposal gate on `START_JOB`/`RESUME_JOB`) -> `Positioner` (including `PreflightNonRtcpZones` -> Wave 7/8 gates + Zone preflight) -> `Seam` -> `Workcell6D` -> `MultiSeamCadZone` -> `SplineMultipass` -> `Wave8CellOps`.
   - Phase 2: `Scan::TryInterceptCommand` (`accepted_scan_job_active_` re-verification on `START_JOB`/`WEAVE_CONFIG`, plus 8 TCP/Base/Scan commands) -> `WeldWorkflowCoordinator` -> `IpcDispatcher` core commands.
   - Preserve standalone `ScanToWeldCoordinator` construction compatibility so all `37` existing tests pass with `0` edits.

## 2. Scope Fence
- **Files Allowed (`<= 19` files, `PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`):**
  `include/robotcontroller/ipc/{CellSharedContext,IpcEnvelope,ControllerDaemonHost,PositionerRtcpCoordinator,ScanToWeldCoordinator,WorkcellPoseCalibCoordinator,MultiSeamCadZoneCoordinator,SplineMultipassCellCoordinator,Wave8CellOpsCoordinator}.hpp`, `src/ipc/{CellSharedContext,IpcDispatcher,ControllerDaemonHost,PositionerRtcpCoordinator,ScanToWeldCoordinator,WorkcellPoseCalibCoordinator,MultiSeamCadZoneCoordinator,SplineMultipassCellCoordinator,Wave8CellOpsCoordinator}.cpp`, `tests/test_ipc_router_refactor.cpp`.
- **Forbidden (`0` edits):** `CMakeLists.txt`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, `37` existing test files, all sibling repos.
