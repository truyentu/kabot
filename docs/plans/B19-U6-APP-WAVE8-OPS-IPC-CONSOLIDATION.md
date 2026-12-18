# Plan: B19-U6-APP-WAVE8-OPS-IPC-CONSOLIDATION

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Last updated:** `2026-11-29`
- **Risk Tier:** `R3` (Wave 8 Cell Ops Coordinator, Live RT Qualification Gate, Post-Weld Bead QA IPC & Consolidated Root Merge)
- **Target Repo / Branch:** `repo-controller-app` / `b19/app-wave8-ops-ipc` (from `B19-U5` commit) -> `--no-ff` merge into `main`
- **Status:** `DONE`

## 1. Goal & Scope Fence
Wire `StructuredLogbookEngine`, `BackgroundSubmitSupervisor`, `Cia402DriveStateMachine`, `ProbeRtPlatform` + `EvaluateRtQualificationGate`, post-weld bead inspection review (`ADR-004`), and `TypedSkillLifecycleRunner` into `Wave8CellOpsCoordinator` chained from `SplineMultipassCellCoordinator` (`0` edits to `CMakeLists.txt`, `ControllerDaemonHost.{hpp,cpp}`, or `MotionSimRunner.cpp`).
- **10 `ipc/1.0` Commands:** `GET_WAVE8_CELL_OPS_STATE`, `QUERY_LOGBOOK`, `CONFIGURE_LOGBOOK_FILTER`, `CONFIGURE_SUBMIT_TASK`, `CONTROL_SUBMIT_STATE`, `STEP_CIA402_DRIVE_STATE`, `GET_RT_QUALIFICATION_SNAPSHOT`, `INSPECT_POSTWELD_BEAD`, `REVIEW_BEAD_INSPECTION`, `EXECUTE_TYPED_SKILL`.
- **Fail-Closed Gates:** Motion/skills blocked when `RobStopLatch` active, Submit `$OUT` conflict active, CiA-402 drive not `OPERATION_ENABLED` (when CiA-402 supervision armed), or unreviewed `REWORK_CAP_PROPOSAL` / `REJECT_DEFECT` latch active; perception timeout/crash isolated `< 500 ms` (`F068`); `D1..D10` synchronized `< 1 ms`; `hard_rt_qualified == false` (`PENDING_LINUX_HW`) preserved on Windows.
- **Files Allowed (`<= 7` files per narrow exception):**
  1. `include/robotcontroller/ipc/Wave8CellOpsCoordinator.hpp` (`< 95` lines)
  2. `src/ipc/Wave8CellOpsCoordinator.cpp` (`<= 500` lines)
  3. `include/robotcontroller/ipc/SplineMultipassCellCoordinator.hpp` (`< 95` lines)
  4. `src/ipc/SplineMultipassCellCoordinator.cpp` (`<= 500` lines)
  5. `tests/test_wave8_ops_ipc.cpp` (4 `R3` groups + `F068` crash isolation)
- **Budget:** `PROD_DIFF <= 800`, `ALL_DIFF <= 800`; `0` deletions.
