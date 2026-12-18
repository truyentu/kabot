# R3B-CROSS-REPO-OLP-SYNC — Multi-Domain OLP (`ADR-015`), `cell_package/1` Contract Sync, `G-06` 4-CAS Stage-and-Swap & `06-E` Dual-CAS Calibration

- **Date:** `2026-12-18`
- **Status:** `APPROVED & IN_PROGRESS` (Owner sign-off on `plan_r3b_cross_repo.md`, `R3B-G1..R3B-G6` Option A)
- **Risk Tier:** `R3` (Cross-repo governance, IPC authority, transactional job staging & Dual-CAS calibration SSoT; `SIMULATED_DRIVE` `DRY_RUN` only; `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`)
- **Target Branch (`repo-contracts`, `repo-controller-app`, `repo-hmi-kuka`):** `r3b/cross-repo-olp-sync`
- **Scope OUT (`0` edits):** `9/9` sealed governance files (`CLAUDE.md`, `AGENTS.md`, `.claude/rules/*`, `scripts/gate_local.sh`, `scripts/lock_rules.sh`, `M1_ACCEPTANCE.md`), `abi_rt_v1.h`, `abi_vla_v1.h`, `repo-core-kernel/**`, `repo-hardware/**`, `repo-perception-ai/**`, `repo-hmi/**` (SDK `0.1.6` pinned), `repo-hmi-studio/**`, `ADR-001..014`.

## Units (`<= 5` product files, `<= 800L` product diff, public headers `< 100L`)

1. **`R3B-W1-DOCS` (`repo-docs`, `R1`):** Add `decisions/ADR-015-multi-domain-olp-and-shared-cell-contract.md` + update `decisions/README.md` (`ADR-001..014` untouched).
2. **`R3B-W1-CS01` (`repo-contracts`, `R2`):** Add `schemas/cell_package/v1/{cell.schema.json,semantic_rules.json}` + `CP01..06` conformance corpus + C++/Python validators (`CMakeLists.txt`).
3. **`R3B-W1-CS02` (`repo-contracts`, `R2`):** Add 5 `schemas/ipc/{active-cell-snapshot-1.0,stage-prepare-1.0,stage-commit-1.0,stage-receipt-1.0,calibration-publish-1.0}.schema.json` + Python Draft 2020-12 tests.
4. **`R3B-W1-2UI` (`repo-hmi-cobot` ↔ `repo-hmi-kuka`, `R2`):** Two-way `CROSS_REPO_2UI` verification on SDK `0.1.6`.
5. **`R3B-W2-G07` (`repo-controller-app`, `R3`):** Producer `G-07` (`controller_boot_id`, `telemetry_epoch`, `topic_sequence`, `sample_timestamp_ns`, `>50 ms` drop, `WELD_STATE` `10/1 Hz`) + strict `LOCAL_SIL_HARNESS` & `DA-08-04..05` authority policy.
6. **`R3B-W2-G06` (`repo-controller-app`, `R3`):** `StageTransactionStore` + `JobManager::PrepareJob` + 2-phase `STAGE_PREPARE` / `IMPORT_WELD_JOB` 4-CAS + durable receipts (`FI-01..10`).
7. **`R3B-W3-D1` (`repo-controller-app`, `R3`):** Instance-keyed `CalibrationSetRegistry` (`binding_key_sha256`), `mount_frame` (`flange|world_fixed|cell_frame`), Dual CAS `UPSERT_TOOL` & `PUBLISH_CALIBRATION_SET`, pure `SOLVE_*_PROPOSAL` (`0` persist at Solve).
8. **`R3B-W3-D2` (`repo-hmi-kuka`, `R2`):** `KukaFramesAndCalibBridge` switch to `SOLVE_*_PROPOSAL -> Review -> PUBLISH_CALIBRATION_SET` + `KukaStudioJobBridge` 8-key stage/mesh cache & `frame_binding.json` `TWorldFromRobotBase` + `DRY_RUN` lock.
9. **`R3B-W4-E2E` (`cypweld` ↔ `repo-controller-app` ↔ `repo-hmi-kuka`, `R3`):** Live 3-Process `DRY_RUN` `E2E08-01..16`, `gate_local.sh --strict`, isolation gates, and independent `brand-spec-reviewer` + `brand-code-reviewer` sign-off.
