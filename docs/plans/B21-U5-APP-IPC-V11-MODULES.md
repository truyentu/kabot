# Plan: B21-U5-APP-IPC-V11-MODULES

- **Trạng thái:** `DONE` (Committed on `b21/app-ipc-v11-modules` @ `ee8731425b8729803659010d6d5d0c8268ddcc64` -> `--no-ff` merged to `main` @ `4be6f65af7125f227a98d787ab70bb1bc4a050cb`)
- **Last updated:** `2026-12-02`
- **Batch:** `B21-HYBRID-BURST-IR-IPC-V11-V4`
- **Risk Tier:** `R3` (`ipc/1.1` Groups B1–B4 `31` Commands, `100%` `ipc/1.0` Backward Compatibility & Consolidated E2E)
- **Target Repo / Branch:** `repo-controller-app` / `b21/app-ipc-v11-modules` -> `--no-ff` merge to `main`

## 1. Design & Contract Invariants (`05_KUKA_BRIDGE_1TO1_MAPPING.md` §3–§4)
1. **Protocol Negotiation & `100%` `ipc/1.0` Compatibility:** Preserves all `94` `ipc/1.0` commands + `FORBIDDEN_SAFETY_OVERRIDE` trap unchanged while negotiating `"ipc/1.1"` in `HELLO` and echoing client minor schema (`"ipc/1.0"` or `"ipc/1.1"`). Exposes `active_span` and `bstep_arrow_state` in `STATUS` for multi-UI synchronization.
2. **All `31` `ipc/1.1` Commands via Flat `IIpcCommandModule`s (`0` File Deletions — Staged `*.tmp -> rename` Tombstones):**
   - **Group B1 (`9`):** `PROGRAM_CATALOG_{LIST,CREATE,DUPLICATE,RENAME,DELETE,ARCHIVE}`, `PROGRAM_SOURCE_{GET,SAVE}` (CAS `saved_revision` + `source_sha256`), `COMPILE_BURST_PROGRAM`.
   - **Group B2 (`5`):** `SELECT_PROGRAM_BCO`, `BLOCK_SELECT_LINE`, `STEP_MODE_SET` (`#GO/#MSTEP/#ISTEP/#BSTEP`), `STEP_BACKWARD_HOLD_LEASE` (`<= 250 ms`, `MANUAL_T1`, `arc_is_off`), `GET_BACKWARD_TRACE_STATE`.
   - **Group B3 (`10`):** Nabot `1..99` CAS CRUD `WELD_RECIPE_CATALOG_{LIST,GET,UPSERT,DELETE}`, `WELD_WEAVE_CATALOG_{LIST,GET,UPSERT,DELETE}` (`Type 0/1/2`), `WELD_SET_DRY_RUN`, `WELD_ACK_INTERRUPT`.
   - **Group B4 (`7`):** `GET_CALLER_STACK`, `GET_INTERRUPT_TABLE`, `GET_DIGITAL_IO_BANK`, `SET_DIGITAL_OUTPUT_SAFE` (fail-closed reject in `AUTO`/`EXT` or `SPS.SUB`-owned `$OUT`), `AUTH_SWITCH_USER_ROLE`, `CREATE_CONTROLLER_BACKUP`, `RESTORE_CONTROLLER_BACKUP` (SHA-256 verified, `T1 + IDLE`).
3. **1 kHz Daemon & Lifecycle Routing:** Wires `StepOrchestratorCycle()` in `ControllerDaemonHost` and routes `START_JOB`, `PAUSE_JOB`, `RESUME_JOB`, `STOP_JOB`, `JOG_STOP`, and `ACK_BACKWARD_WARNING` when a Burst program is active without altering legacy `JobManager`/Wave 4–8 behavior.

## 2. Scope Fence (`<= 11` files in `repo-controller-app`, `PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`)
- **Allowed (`repo-controller-app`):**
  - `include/robotcontroller/ipc/{BurstProgramAndIoIpcModule,NabotWeldAndDiagIpcModule,CellSharedContext,IpcEnvelope}.hpp`
  - `src/ipc/{BurstProgramAndIoIpcModule,NabotWeldAndDiagIpcModule,CellSharedContext,IpcDispatcher,ControllerDaemonHost}.cpp`
  - `tests/test_ipc_v11_modules_and_compat.cpp`
- **Verification:** `42/42` CTest PASS (4 `R3` groups: Unit, Property, `10k` Fuzz, Timing), `--no-ff` merge to `main`, root `42/42` CTest PASS, read-only E2E (`repo-hmi` + `robotperception_daemon` + `flywheel.cli`), `./scripts/gate_local.sh --strict` PASS.
