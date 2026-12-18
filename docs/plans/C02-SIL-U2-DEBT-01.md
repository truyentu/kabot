# Plan: `C02-SIL-U2-DEBT-01` (`R2`)
Trạng thái: CONSOLIDATED_MAIN (`fix/c02-sil-u2-debt01-pub-and-weave-activate @ f48ed924` merged `--no-ff` -> root `repo-controller-app main @ 38683786`; Round-2 Dual Review `2/2 VERDICT: READY (0/0/0)`; post-merge root `15/15` Release `0W/0E`, `21/21` repeat-3, `14/14` CTest, `3/3` Live Studio E2E, `gate_local.sh --strict` PASS `9/9`; `PENDING_LINUX_HW`)
Last updated: 2026-12-12

## 1. Scope Fence & Approved Decisions (`D1..D5 = A`)
- **Task ID / Risk Tier:** `C02-SIL-U2-DEBT-01` (`R2` — Non-RT IPC / Coordinator / Catalog Hardening).
- **Target Repo / Base:** `repo-controller-app` (`main @ b9d0849d`).
- **Isolated Worktree / Branch:** `debug_output/C02-SIL-DEBT01/app-wt` — `fix/c02-sil-u2-debt01-pub-and-weave-activate`.
- **Build Directory (Worktree):** `debug_output/C02-SIL-DEBT01/build` (MSVC 2022 x64 Release `/W4 /WX`, linked against `debug_output/REAL-ROBOT/reloc_u1_consolidated`).
- **Approved Decisions:**
  - `D1 = A`: Clear `active_model_id_` on post-dispatch `LOG_ERROR` branches (`IpcDispatcher.cpp:203,209`, keeping exact `500 L`) so `IpcDispatcher::HasActiveModel()` preserves 100% fail-closed parity with legacy `SyncActiveModelOnSelectReply` (and aligns `GET_JOINT_POSITIONS`/`GET_ACTIVE_ROBOT`).
  - `D2 = A`: Extract private helper `WeldWorkflowCoordinator::RevalidateImportedJob(..., bool clear_on_load_fail, ...)` shared by public `ApplyWeaveConfig(...)` (`clear_on_load_fail = true`) and `START_JOB` (`clear_on_load_fail = false`), keeping `WeldWorkflowCoordinator.cpp <= 538 L` (target `~534 L`, net line reduction) while preserving 100% independent defense-in-depth at `START_JOB`.
  - `D3 = A`: Pre-check fail-closed preconditions before disk write on `WELD_WEAVE_CATALOG_UPSERT(activate=true)` (`!IsConfigured || active_model_id.empty()`, `weld == nullptr`, `IsD3LogFaulted()`, `IDLE -> StepCycle()`, `FAULT_LATCHED`, `!IsRecipeConfigured()`, `cell_busy || Burst PAUSED/paused_in_seam/arc_enable_cmd`), then `PersistWeaves()` -> `ctx_.weld->ApplyWeaveConfig(...)`; on activation failure, atomically roll back `cur` and `weave_cat_rev_` via `PersistWeaves(false)` (`NabotWeldAndDiagIpcModule.hpp:43`, setting `catalog_corrupt_ = true` if rollback I/O fails) and return exact `IpcErrorCode` + diagnostic detail.
  - `D4 = A`: Keep changes bounded strictly to `WeldWorkflowCoordinator` and `NabotWeldAndDiagIpcModule` (do not touch `ScanToWeldCoordinator.*` or `PositionerRtcpCoordinator.*`; their `START_JOB` fail-closed guards remain intact).
  - `D5 = A`: Local commit on `fix/c02-sil-u2-debt01-pub-and-weave-activate` after Dual Independent Read-Only Review (`2/2 VERDICT: READY`), then `--no-ff` merge into root `repo-controller-app main` + direct root re-verification (`0` push remote, `0` file deletion).

## 2. Files Allowed (9 files in `repo-controller-app`, Product Diff ceiling `<= 160 L`)
1. `include/robotcontroller/ipc/IpcEnvelope.hpp` (`77 L -> 78 L < 100 L`): add `bool HasActiveModel() const noexcept`.
2. `src/ipc/IpcDispatcher.cpp` (`500 L -> 500 L`): clear `active_model_id_` on `SELECT_ROBOT_MODEL` post-dispatch `LOG_ERROR` (`:203, :209`).
3. `include/robotcontroller/ipc/ZmqIpcServer.hpp` (`36 L -> 36 L < 100 L`): remove `active_model_ready_`.
4. `src/ipc/ZmqIpcServer.cpp` (`153 L -> ~137 L`): remove `SyncActiveModelOnSelectReply` & `active_model_ready_`, use `dispatcher_.HasActiveModel()` and `const auto& act_tool = dispatcher_.Jobs().ActiveToolSnapshot()`.
5. `include/robotcontroller/ipc/WeldWorkflowCoordinator.hpp` (`70 L -> ~73 L < 100 L`): declare public `ApplyWeaveConfig(...)` and private `RevalidateImportedJob(...)`.
6. `src/ipc/WeldWorkflowCoordinator.cpp` (`538 L -> <= 538 L`): implement `RevalidateImportedJob` + `ApplyWeaveConfig`, wire `WEAVE_CONFIG` and `START_JOB`.
7. `include/robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp` (`56 L -> 56 L < 100 L`): `PersistWeaves(bool bump_rev = true) noexcept`.
8. `src/ipc/NabotWeldAndDiagIpcModule.cpp` (`388 L -> ~405 L`): wire `WELD_WEAVE_CATALOG_UPSERT(activate=true)` through pre-checks + `ApplyWeaveConfig(...)` + atomic rollback without revision drift.
9. `tests/test_c02_sil_u2_pub_joint_and_weave_guard.cpp`: purposefully update `:494-502` to verify immediate `PREFLIGHT_FAILED` rejection & atomic catalog/weave rollback on `WELD_WEAVE_CATALOG_UPSERT(activate=true)`, add separate in-memory defense-in-depth `START_JOB` test, and add regressions for all `#1/#2/#3` edge cases.

## 3. Verification Plan
- **TDD Red -> Green:** Verify new tests fail before production edits, then pass after implementation.
- **Worktree Build & Tests:** MSVC 2022 x64 Release `/W4 /WX` (`0W/0E`), `test_c02_sil_u2_pub_joint_and_weave_guard --gtest_repeat=3`, full IPC/weld/v1.1/continuous/scan/rtcp regression CTest suite (`>= 10` suites), `./scripts/gate_local.sh --strict` (`9/9`).
- **Dual Independent Read-Only Review (`R2`):** `brand-spec-reviewer` & `brand-code-reviewer` (`2/2 VERDICT: READY`, `0 BLOCKER / 0 MAJOR`); re-verify after any fix.
- **Post-Merge Direct Root Verification (`D5 = A`):** Rebuild root `repo-controller-app/build`, run `--gtest_repeat=3`, regression CTest, `StudioThreeProcessLiveE2eTests` (`ROBOTHMI_E2E_REQUIRE_LIVE=1`), and `./scripts/gate_local.sh --strict`; confirm `9/9` repos `dirty = 0` and `WORKSPACE_LEAKED_PROCS = 0`.
- **Invariants Preserved:** 9 sealed files untouched, `ADR-001..012` immutable, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` file deletion, `0` push remote.
