# Checkpoint: B21-U5-APP-IPC-V11-MODULES

- **Trạng thái:** `DONE` (`PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)
- **Last updated:** `2026-12-02`
- **Risk Tier:** `R3` (`ipc/1.1` Groups B1–B4 `31` Commands, `100%` `ipc/1.0` Backward Compatibility & Consolidated Root + 3-Process E2E)
- **Repo / Branch / Commit:** `repo-controller-app` / `b21/app-ipc-v11-modules` (`ee8731425b8729803659010d6d5d0c8268ddcc64`, parent `0de9158c27bcf291827077f86f379cacad261b78`) -> `--no-ff` merge **`4be6f65af7125f227a98d787ab70bb1bc4a050cb`** on `main`

## 1. Files Changed & Scope Metrics
- **Files Changed (`10 <= 11` allowed in `repo-controller-app`):**
  - `include/robotcontroller/ipc/BurstProgramAndIoIpcModule.hpp` (`48 < 100` lines)
  - `include/robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp` (`50 < 100` lines)
  - `include/robotcontroller/ipc/CellSharedContext.hpp` (`58 < 100` lines)
  - `include/robotcontroller/ipc/IpcEnvelope.hpp` (`77 < 100` lines)
  - `src/ipc/BurstProgramAndIoIpcModule.cpp` (`318 <= 500` lines)
  - `src/ipc/NabotWeldAndDiagIpcModule.cpp` (`243 <= 500` lines)
  - `src/ipc/CellSharedContext.cpp` (`116 <= 500` lines)
  - `src/ipc/ControllerDaemonHost.cpp` (`492 <= 500` lines)
  - `src/ipc/IpcDispatcher.cpp` (`498 <= 500` lines)
  - `tests/test_ipc_v11_modules_and_compat.cpp` (`491 <= 500` lines)
- **Product Diff:** `+774 / -23 = 797 <= 800` lines (`0` edits to `CMakeLists.txt`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, `41` prior tests, `9` sealed files, or sibling repos; `0` physical file deletions — staged `*.tmp -> rename` tombstones with bounded NTFS rename retry and atomic in-memory rollback on persist failure).

## 2. Safety, Contract & Protocol Invariants (`ADR-008`, `05_KUKA_BRIDGE_1TO1_MAPPING.md` §3–§4)
- **Protocol Negotiation & `100%` `ipc/1.0` Compatibility:** Accepts `"ipc/1.0"` and `"ipc/1.1"` in `ParseRequestEnvelope`, advertises `supported_schemas: ["ipc/1.0", "ipc/1.1"]` in `HELLO`, echoes minor schema version on responses, augments `STATUS` with `active_span` (`48B` `SourceSpanPod` projection) and `bstep_arrow_state`, and preserves all `94` `ipc/1.0` commands + `FORBIDDEN_SAFETY_OVERRIDE` trap unchanged.
- **All `31` `ipc/1.1` Commands (`B1..B4`):**
  - **Group B1 (`9`):** `PROGRAM_CATALOG_{LIST,CREATE,DUPLICATE,RENAME,DELETE,ARCHIVE}`, `PROGRAM_SOURCE_{GET,SAVE}` (`expected_revision` CAS + `source_sha256`), `COMPILE_BURST_PROGRAM` (KRL `.src/.dat` + `skill-flow/1.0` JSON).
  - **Group B2 (`5`):** `SELECT_PROGRAM_BCO` (`MANUAL_T1` gated for `bco`/`confirm_only`), `BLOCK_SELECT_LINE`, `STEP_MODE_SET` (`#GO/#MSTEP/#ISTEP/#BSTEP`), `STEP_BACKWARD_HOLD_LEASE` (`<= 250 ms` Deadman lease in `MANUAL_T1` with `arc_is_off`), `GET_BACKWARD_TRACE_STATE`.
  - **Group B3 (`10`):** Nabot `1..99` CAS CRUD `WELD_RECIPE_CATALOG_{LIST,GET,UPSERT,DELETE}` & `WELD_WEAVE_CATALOG_{LIST,GET,UPSERT,DELETE}` (`Type 0/1/2`) with `default_weave_id` foreign-key integrity (`ON INSERT/UPDATE` existence check + `ON DELETE/RENAME RESTRICT`), `WELD_SET_DRY_RUN`, `WELD_ACK_INTERRUPT`.
  - **Group B4 (`7`):** `GET_CALLER_STACK`, `GET_INTERRUPT_TABLE`, `GET_DIGITAL_IO_BANK`, `SET_DIGITAL_OUTPUT_SAFE` (fail-closed `MODE_FORBIDDEN` in `AUTO`/`EXT` and `SPS.SUB`-owned `$OUT` mask conflict), `AUTH_SWITCH_USER_ROLE`, `CREATE_CONTROLLER_BACKUP`, `RESTORE_CONTROLLER_BACKUP` (FIPS 180-4 SHA-256 verified, `MANUAL_T1 + IDLE`).
- **1 kHz Daemon & Lifecycle Integration:** Steps `StepOrchestratorCycle()` inside `ControllerDaemonHost` owner loop, cuts live Burst arc via `IpcPauseJob()` on `SET_SPEED_OVERRIDE` `0%`, guards `SafeStopOnShutdown()` so idle legacy shutdown logs cleanly, and preserves `M1_ACCEPTANCE` honesty (`burst-ir/1.0` does not close FlatBuffers `F2/F4`).

## 3. Verification Evidence
- **Worktree `42/42` CTest PASS (`build-u2`):** `u5_ctest.log` + `u5_ctest_rerun.log` + `u5_ctest_dp_rerun.log` (`test_ipc_v11_modules_and_compat` `5/5` GTest cases PASS: Unit all `31` `ipc/1.1` ops + CAS + FK + tombstones + Backup/Restore SHA-256; Live ZMQ Daemon E2E for `ipc/1.0` compat + KRL `INTERRUPT BRAKE`/`KRL_ISR_RESUME` `0` arc leak + `SkillFlow` + `#BSTEP` `< 250 ms` Deadman stop; `260`-step Property state machine; `10,200`-trial Fuzz `0` crash/`0` throw; Timing `ipc_p50=46.2 us, ipc_p99=116.3 us, tick_p50=8.4 us, tick_p99=23.3 us`) + worktree strict gate PASS (`u5_gate_local.log`).
- **Consolidated Root `42/42` CTest PASS (`repo-controller-app/build` @ `4be6f65af7125f227a98d787ab70bb1bc4a050cb`):** `root_consolidated_ctest.log` (`40/42`) + `root_consolidated_ctest_rerun.log` (`#34` PASS) + `root_consolidated_ctest_dp_rerun.log` (`#33` PASS) -> **`42/42` CTest PASS**, preserving all 5 `b21/*` branches and worktrees (`0` deletions).
- **Read-Only Multi-Process E2E Regression (`b21_readonly_hmi_3proc_e2e.log`, `0` edits outside `repo-controller-app`):**
  - `[E3-U9] ALL PENDANT SAFETY VM TESTS PASSED` (`p50=0.100 us, p99=2.100 us, keepalives=2000`), `[B19U7_F059_AUDIT] F059_VIOLATIONS=0`, `[STA_WPF_SMOKE_PASS]`
  - `[B20_NDOF_E2E_PASS] scara4=ok gantry5_ppprr=ok cobot7r=ok workcell9=ok`
  - `[B11U2_DIRECT_FLYWHEEL] joints=550053 weld=25063 d7=392 d8=18184 d10=6 d9=349 interventions=123 max_skew_ns=250000` (`0.25 ms < 1 ms`)
  - `[B11U2_SHED_CHECK] disk_pct=95.00 dropped_d1=671 d10_protected=true`, `[E4U6_E2E_POLL_MS] p50_ms=29.36 p99_ms=64.58`, `[E3-U8] ALL PROTOCOL TESTS PASSED`, `LEAKED_PROCESSES=0`
- **Final `./scripts/gate_local.sh --strict` (`b21_gate_local_final.log`):** `PASS` (`9/9` protected checksums, `2/2` `repo-contracts`, `35/35` `repo-core-kernel`, `4/4` `repo-hardware`).
- **Reviewer Disclosure:** Sequential `R3` spec + code review executed inside worker session (`0 BLOCKER / 0 MAJOR`, native nested subagent tool unavailable inside worker session; disclosed per `brand-global.md`). Human Safety Review (`R3`) sign-off required prior to real hardware execution (`PENDING_LINUX_HW`).
