# Checkpoint: B18-U6-APP-SPLINE-CELL-IPC-AND-DEBT01

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Risk Tier:** `R3` (Wave 7 Spline Multi-Pass, `$USER_SAF` & `AUT EXT` PLC Handshake, Staged Tool Payload, Two-Step Backward/Overlap Restart & Support Bundle IPC + 100% Closure of `B17-DEBT-01` + `repo-controller-app` Consolidation)
- **Repo / Branch:** `repo-controller-app` / `b18/app-spline-cell-ipc` -> `--no-ff` merged to `main`
- **Base Commit:** `eeca9c3abb8e789cae4f69c0c73a883c63fcc2da` (`B18-U5`)
- **Unit Commit:** `a5c6bd1fe9f54b5350c9faa077471bee3549e4b5`
- **Consolidated `repo-controller-app` (`main`) Merge Commit:** `9e3a0c50c4667cb11bfd21524a37419db89e017e` (`dirty=0`, `0` file deletions, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Metrics (`7 <= 7` coordinator exception, `0` `CMakeLists.txt` edits)
- `include/robotcontroller/ipc/SplineMultipassCellCoordinator.hpp` (new, `48 < 90 < 100` lines, `+48 / -0`)
- `src/ipc/SplineMultipassCellCoordinator.cpp` (new, `392 <= 425 <= 500` lines, `+392 / -0`)
- `include/robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp` (`53 < 90 < 100` lines, `+16 / -1`)
- `src/ipc/MultiSeamCadZoneCoordinator.cpp` (`369 <= 400 <= 500` lines, `+30 / -5`)
- `include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` (`64 < 90 < 100` lines, `+5 / -1`)
- `src/ipc/PositionerRtcpCoordinator.cpp` (`490 <= 495 <= 500` lines, `+18 / -12`)
- `tests/test_spline_cell_ipc_and_debt01.cpp` (new, `268 <= 280` lines, `+268 / -0`)
- **Totals:** `PROD_DIFF = 528 <= 540 <= 800`, `ALL_DIFF = 796 <= 800`, `0` file deletions.

## 2. Technical Summary & Safety Invariants
- **100% Closure of `B17-DEBT-01` (`MultiSeamCadZoneCoordinator.cpp`):** `ExtractJobWaypoints` now matches `WeldWorkflowCoordinator` 1-to-1 for `IMPORT_WELD_JOB` across inline `"weld_job_json"` strings, nested `"weld_job_json"` objects, top-level `weld-job/0.1` objects, and `"job_id"` lookups inside sandboxed `jobs_dir` via `ParseWeldJobJsonToWaypoints` (removing unsandboxed `"file_path"` access) before static `WorkspaceZoneMonitor` preflight, alongside `1 kHz` runtime `CheckZones11`.
- **Wave 7 `ipc/1.0` Coordinator (`SplineMultipassCellCoordinator`):** implements all 10 Wave 7 commands (`GET_WAVE7_CELL_SPLINE_STATE`, `CONFIGURE_TOOL_PAYLOAD`, `CONFIGURE_AUT_EXT_CELL`, `STEP_AUT_EXT_PLC_IO`, `ANALYZE_CURVED_WELD_GROOVE`, `REVIEW_CURVED_GROOVE_PROPOSAL`, `PLAN_SPLINE_MULTIPASS_WELD_JOB`, `ACK_BACKWARD_WARNING`, `STEP_BACKWARD_ON_PATH`, `PREPARE_SEAM_OVERLAP_RESTART`, `EXPORT_SUPPORT_BUNDLE`).
- **Fail-Closed Cell Interlocks:** enforces verified payload gate & derating across all motion/planning paths, `$USER_SAF` fence & `AUT EXT` shipping `1025` block in `AUTO`/`EXT`, automatic `AUTO` job stop on `$USER_SAF` open or `$MOVE_ENABLE` / `$DRIVES_OFF` drop, authoritative `FrameCatalogRegistry` $SE(3)$ cross-check on `CURVED_GROOVE_PROPOSAL`, per-pass weave amplitude & `ADR-004` `<= +-20%` travel-speed/wire-feed trims in `StepRtcpJobCycle()`, one-shot `ACK_BACKWARD_WARNING` before `MANUAL_T1` `STEP_BACKWARD_ON_PATH`, and SHA-256 verified `EXPORT_SUPPORT_BUNDLE`.

## 3. Verification & Independent Dual Subagent Review
- **TDD Red -> Green:** [u6_tdd_red.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u6_tdd_red.log) -> [u6_test_spline_cell_ipc.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u6_test_spline_cell_ipc.log) (`4/4` `R3` suites PASS, `[U6_LIVE_PERCEPTION] real_started=1`).
- **Worktree & Consolidated Root CTest (`33/33` PASS against relocated SDK `0.9.0`):** [u6_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u6_ctest.log) & [u6_root_post_merge.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u6_root_post_merge.log).
- **Strict Local Gate:** [u6_gate_local.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u6_gate_local.log) (`9/9` protected checksums PASS, `LOCAL_GATE: PASS`).
- **Independent Dual Subagent Review (Round 2 Final Verification):**
  - `brand-spec-reviewer` ([b322ec00](conversation://b322ec00-0ee5-4e14-9c41-68b08488c0c9)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([59f4ed04](conversation://59f4ed04-b8f4-434b-b821-fe5baeebe7da)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
- **R3 Gate:** Requires Human Safety Review before real hardware execution (`PENDING_LINUX_HW`).
