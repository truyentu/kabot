# Checkpoint — `B21-U5R-APP-IPC-V11-MODULES-R3-FIX`

- **Task ID / Scope:** `B21-U5R-APP-IPC-V11-MODULES-R3-FIX` (User-approved `AGENTS.md §5` split `PROD_DIFF <= 550`, `R3`)
- **Repo / Branch:** `repo-controller-app` / `b21/app-ipc-v11-modules-r3-fix`
- **Commit -> Consolidated `main`:** `f197c08017f13ecb23c60c89c74cd07c1de60bd9` (atop merge `c4e8c96`) -> merged `--no-ff` into `repo-controller-app` `main` @ **`3918a27cd35cc6d8fe7a75d2b6262c3a655c2c62`**
- **Files Changed (9, 0 new files, 0 edits to `HybridBurstOrchestrator.{hpp,cpp}`):**
  - `include/robotcontroller/ipc/BurstProgramAndIoIpcModule.hpp` (`50 < 100` lines, `+3/-1`)
  - `include/robotcontroller/ipc/CellSharedContext.hpp` (`58 < 100` lines, `+1/-1`)
  - `include/robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp` (`52 < 100` lines, `+2/-0`)
  - `src/ipc/BurstProgramAndIoIpcModule.cpp` (`412 <= 500` lines, `+129/-35`)
  - `src/ipc/CellSharedContext.cpp` (`134 <= 500` lines, `+25/-7`)
  - `src/ipc/ControllerDaemonHost.cpp` (`497 <= 500` lines, `+5/-0`)
  - `src/ipc/IpcDispatcher.cpp` (`498 <= 500` lines, `+1/-1`)
  - `src/ipc/NabotWeldAndDiagIpcModule.cpp` (`376 <= 500` lines, `+151/-18`)
  - `tests/test_ipc_v11_modules_and_compat.cpp` (`+179/-5`)
- **Product Diff Budget:** `PROD_DIFF = 4 + 2 + 2 + 164 + 32 + 5 + 2 + 169 = 380 <= 550` (`0` `std::filesystem::remove`, `0` `friend class`)

## Summary of Round-1..3 Review Findings Closed
1. **Round-1 `[B-01]` / `[B-2]` / `[M-02]` / `[M-03]` / `[M-1]` / `[M-2]` / `[M-4]` / `[M-8]`:** `NabotWeldAndDiagIpcModule::TryInterceptPre` routing for `WELD_ARC_STOP`, live `GET_WELD_STATE`, `BUSY` contention guard; `try/catch` boundary hardening; `default_weave_id` attached to seam `SLIN` segments; P4 `scan_->LastScene()` OBB wiring; off-path jog BCO lock; `WELD_SET_DRY_RUN` `PAUSED` block; atomic revision/tombstone rollback + `EXPERT`/`ADMIN` gate on `RESTORE_CONTROLLER_BACKUP`; `HELLO.supported_schemas`, `wire_speed_m_min`, PUB `evt-burst-`.
2. **Round-2 `[R2-M2]` / `[R2-M3]` / `[R2-M4]` / `[R2-m1..m3]`:** `CellSharedContext::SyncOrchestratorContext` passes live monotonic clock (`logger ? logger->NowNs() : DefaultMonotonicNowNs()`) fixing P4 `SCENE_STALE`; `OnPostCommandAccepted("STEP_AUT_EXT_PLC_IO")` cuts Burst in both `AUTO` & `EXT` (including `WAITING_IO`) on `$USER_SAF` / `AUT_EXT` gate drop; off-path jog blocks `START_JOB`/`RESUME_JOB`/`STEP_BACKWARD_HOLD_LEASE` with `BCO_REQUIRED` & truthful `bco_complete`/`bco_required_for_forward`; `WELD_RECIPE_CATALOG_DELETE` locks active configured & `PAUSED`-seam recipes; `ImportNabotSnapshot` & `WELD_WEAVE_CATALOG_UPSERT` validate ranges + preserve `lateral_dir_base` + run `ValidateWeldRecipe`; `RESTORE_CONTROLLER_BACKUP` calls `NotifyContextSilentClear(PROGRAM_EDIT)`.
3. **Round-3 `[R3-M1]` / `[R3-m1]`:** `STEP_BACKWARD_HOLD_LEASE` blocked in `RUNNING_BURST | WAITING_IO | ISR_BRAKING | ISR_ACTIVE | FAULTED`; `STEP_AUT_EXT_PLC_IO(ext_start=true)` and `CONFIGURE_AUT_EXT_CELL` blocked with `BUSY` during `PAUSED || paused_in_seam || postflow_gas_active` while safety-drop signals pass through cleanly.

## Verification & Dual Independent Read-Only Review
- **`test_ipc_v11_modules_and_compat.exe`:** **`5/5` PASS** (`10146 ms`, `ipc_p50=43.3 us`, `ipc_p99=118.6 us`, `tick_p50=7.5 us`, `tick_p99=27.7 us`).
- **Consolidated Root `repo-controller-app` `main @ 3918a27`:**
  - MSVC Release build: **`43/43` targets** clean (`0` errors).
  - CTest: **`42/42` PASS** (`root_main_final_ctest.log` + `root_main_final_ctest_rerun.log` + `root_main_3918a27_ctest.log` + `root_main_3918a27_ctest_rerun.log` confirming `#25`, `#33` `2.17 s`, `#36` `31.34 s` PASS cleanly).
  - Read-only 3-process HMI E2E + Flywheel CLI (`b21_readonly_hmi_3proc_e2e_final.log`): **100% PASS** (`F059_VIOLATIONS=0`, `[STA_WPF_SMOKE_PASS]`, `[B20_NDOF_E2E_PASS]`, `p50_ms=15.02`, `p99_ms=57.26 < 100 ms`, `joints=485773`, `weld=24711`, `max_skew_ns=249600 < 1 ms`, `disk_pct=95.00 dropped_d1=449 d10_protected=true`, `LEAKED_PROCESSES=0`).
  - Final `./scripts/gate_local.sh --strict` (`b21_gate_local_final_3918a27.log`): **`LOCAL_GATE: PASS`** (`9/9` protected checksums, `0` RT tokens, `2/2 + 35/35 + 4/4` CTest PASS).
- **Round-4 Independent Read-Only Dual Review:**
  - `brand-code-reviewer` (`e85e69fa`): **`READY`** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
  - `brand-spec-reviewer` (`c972deb6`): **`READY`** (`0 BLOCKER`, `0 MAJOR`, `3` non-blocking architectural minors tracked in `DEBT.md` `B21-DEBT-01`).
- **Remaining Gates:** `PENDING_LINUX_HW` and **Human Safety Review (`R3`)** required for Batch B21 `R3` commits (`a1a14393`, `0de9158c`, `09d93cda`, `ee873142`, `f197c080` -> `main @ 3918a27c`) before production merge or real hardware execution.
