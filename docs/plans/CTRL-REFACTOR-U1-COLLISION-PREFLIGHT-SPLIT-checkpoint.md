# Checkpoint — `CTRL-REFACTOR-U1-COLLISION-PREFLIGHT-SPLIT` (`R2` Pure Refactor + `D3=A` Cleanup Consolidated on Root `main @ b9d0849d`)
- **Unit ID:** `CTRL-REFACTOR-U1-COLLISION-PREFLIGHT-SPLIT` (`R2` — Pure Refactor `0` Behavioral / Public API Change, Consolidated on Root `main`)
- **Date:** `2026-12-12`
- **Plan:** `docs/plans/CTRL-REFACTOR-U1-COLLISION-PREFLIGHT-SPLIT.md`
- **Decisions Approved (`D1..D5 = A`):**
  - `D1 = A`: Execute pure refactor closing `REAL-ROBOT-U1-DEBT-02 #5` (`CollisionPreflightChecker.cpp 570 L > 500 L`) per `AGENTS.md #4`.
  - `D2 = A`: Share 3 `inline` helpers (`BoundedPt`, `Mul4x4`, `ValidRot3x3`) + 2 constants (`kMaxCoordMm`, `kMaxHalfExtMm`) in private internal header `src/planning/CollisionInternal.hpp` (`41 L <= 45 L`, inside `src/planning/`, never exposed in `include/`).
  - `D3 = A`: Clean verified `100% merged=True`, `rp == 0` leaf `build*`/`bin`/`obj`/`v6-u4a-reloc*` dirs inside `debug_output/` (`Group A1 + A2 + B1`), strictly excluding `cobot-dual-review-fix-wt`, `B21-DEBT01-SALTED-AUTH/build`, `repo-controller-app/build/test_scratch/`, `repo-core-kernel/build-audit-baseline/`, `live_qa_ci_u1..u10`, `reloc_u1_consolidated`, `nupkg_*`, all audit `.json`, and all 40 parent NTFS junctions.
  - `D4 = A`: Post-unit Risk-Tier roadmap: `R2` `C02-SIL-U2-DEBT-01` -> `R3` (`REAL-ROBOT-U1-DEBT-02 #1..#4,#6` + `CTRL-BSTEP-DEBT-02`) -> `R3` `B21-DEBT-01 #2b` -> (`B21-DEBT-01 #1` or Pre-HW Gate `B22-DEBT-02 #1` + `repo-core-kernel`).
  - `D5 = A`: Local commit on `debug_output/CTRL-REFACTOR-U1/app-wt` (`refactor/ctrl-collision-preflight-split`) AND `--no-ff` merge into root `repo-controller-app main` + full direct root re-verification (`0` push remote).

---

## 1. `D3 = A` Disk Cleanup Verification (`E:` Exited `> 90%` Disk-Shedding)
- **Dry-run & Manifest (`debug_output/CTRL-REFACTOR-U1/d3a_cleanup_manifest.json`):** `BAD_TARGETS = 0`, auto-excluded unmerged `cobot-dual-review-fix-wt` (`98a4ceed`), verified `rp == 0` on `416/416` entries (`A1 = 25` dirs `4,562.43 MiB`, `A2 = 386` dirs `9,821.53 MiB`, `B1 = 5` dirs `430.78 MiB`).
- **Execution Result (`task-1124`):** **`DELETED_DIRS = 416, SKIPPED = 0, ERRORS = 0, FREED = 14,814.74 MiB (14.47 GiB)`**, **`PROTECTED_MISSING = 0`** (`reloc_u1_consolidated`, `nupkg_013_main`, `nupkg_012_main`, `nupkg_main`, `live_qa_ci_u10`, `timing_diag.json`, `verification.json`, `deployment.json`, `repo-core-kernel/build-audit-baseline/`, `B21-DEBT01-SALTED-AUTH/build`, `cobot-dual-review-fix-wt` all verified intact).
- **Disk Space:** `E:` increased from `2.77 GiB` (`97.7%` used) to `16.22 GiB` (`86.40%`), settling at **`15.59 GiB` free (`86.93% < 90%`)** after building worktree + root (`C: 9.26 GiB`).

---

## 2. Commit, Merge & Scope Fence Integrity
- **Isolated Worktree / Branch:** `debug_output/CTRL-REFACTOR-U1/app-wt` — `refactor/ctrl-collision-preflight-split`
- **Local Feature Commit:** **`653ff784eb6463cf18460c540c52525ecefd51ff`** (`653ff784`, `WT_DIRTY = 0`)
- **Root `--no-ff` Merge Commit:** **`repo-controller-app main @ b9d0849de7f541ed91856384961ffb6685d398f9`** (`b9d0849d`, parents `c9b39cc0` + `653ff784`, `0` conflict, **`TREE_EQUAL = True`**, **`DIFF_CHECK_RC = 0`**, **`ROOT_DIRTY = 0`**)
- **Exact Files Changed (`3` files, 100% CRLF, `0` trailing whitespace, `0` push remote):**
  - `src/planning/CollisionInternal.hpp`: **`41 L <= 45 L`** (`+41/-0`, `namespace robotcontroller::planning::detail`, `kMaxCoordMm`, `kMaxHalfExtMm`, `inline BoundedPt`, `inline Mul4x4`, `inline ValidRot3x3`)
  - `src/planning/CollisionSceneAndConfigParser.cpp`: **`222 L <= 250 L`** (`+222/-0`, auto-discovered via `CMakeLists.txt:18`, encapsulates YAML/JSON parsing, UTF-8/BOM validation, `ValidateCapsuleRadiiConfig`, `ParsePackageCapsuleRadiiYaml`, `LoadPackageCapsuleRadiiFromYaml`, `ToString`, `ParseWorldSnapshotForPlanning`)
  - `src/planning/CollisionPreflightChecker.cpp`: **`345 L <= 380 L`** (`+7/-232`, down from `570 L`, decoupled from direct `<nlohmann/json.hpp>`, `<fstream>`, `<cstdlib>`, `<limits>`, `<string_view>`, `WeldJobAdapter.hpp`, `ToolCatalogRegistry.hpp`)
- **Product Diff:** **`+270/-232 = 502 L <= 560 L << 800 L`**.
- **Untouched Invariants:** `0` edits to `include/robotcontroller/planning/CollisionPreflightChecker.hpp` (`60 L`), `CMakeLists.txt` (`66 L`), any test file (`57/57`), `SafetyShield.*`, `RtCycle.*`, 8 sibling code repos, 9 sealed files, `ADR-001..012`, `.audit/`.

---

## 3. Dual Independent Read-Only Review (`R2`, Antigravity V4 — Round 1)
- **`brand-spec-reviewer` (`4374eef3-c092-4c68-b5dd-73174802411b`):** **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`). Confirmed token-by-token 1:1 semantic equivalence vs `c9b39cc0`, exact line/diff bounds, `0` out-of-scope edits, and `416/416` `rp == 0` cleanup manifest integrity.
- **`brand-code-reviewer` (`6c6b6995-96f8-4e54-9e75-83c2eda5698c`):** **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` non-blocking: `MINOR-1` strict IWYU transitive STL headers; `MINOR-2` transitive `<nlohmann/json.hpp>` via out-of-scope `NdofCellSupport.hpp:5`).

---

## 4. Verification Evidence (Worktree + Post-Merge Root `b9d0849d`)
- **Worktree Pre-Review (`debug_output/CTRL-REFACTOR-U1/build`, MSVC 2022 x64 Release `/W4 /WX`, linked `reloc_u1_consolidated`):**
  - `19/19` targets **`0W/0E`** (`568.25 s`, `WT_BUILD_EXIT = 0`).
  - `test_real_robot_u1_debt01_r3 --gtest_repeat=3`: **`24/24 PASS`** (`CheckPoseCollisionFree p50 = 1.5..2.0 us, p99 = 1.6..2.1 us << 100 us`; jog `500 mm @ s=0.05`: `89.14..105.27 ms < 150 ms`).
  - `18/18` collision-caller CTest suites: **`100% PASS` (`193.71 s`)**.
  - `./scripts/gate_local.sh --strict` (`High`, `debug_output/CTRL-REFACTOR-U1/gate_local_pre_review.log`): **`LOCAL_GATE: PASS (9/9)`** (`107.85 s`).
- **Post-Merge Direct Root Verification (`repo-controller-app/build` @ `b9d0849d`):**
  - `19/19` root Release targets (`/W4 /WX`): **`0W/0E`** (`116.58 s`, `robotcontroller_daemon.exe = 3,803,136 B`).
  - Root `test_real_robot_u1_debt01_r3 --gtest_repeat=3`: **`24/24 PASS`** (`CheckPoseCollisionFree p50 = 1.5..1.6 us, p99 = 1.5..2.2 us << 100 us`; jog `500 mm @ s=0.05`: `87.62..98.16 ms < 150 ms`).
  - Root `18/18` collision-caller CTest suites: **`100% PASS` (`189.06 s`)** (`test_c02_sil_u2_pub_joint_and_weave_guard`, `test_calib_and_collision`, `test_continuous_weld_daemon_ipc`, `test_ctrl_bstep_debt01_r3`, `test_extaxis_rtcp_daemon_ipc`, `test_hybrid_burst_orchestrator_isr`, `test_multiseam_cad_zone_daemon_ipc`, `test_multiseam_weld_planner`, `test_ndof_plan_and_d1`, `test_real_robot_u1_debt01_r3`, `test_real_robot_u1_urdf6r_packages_r3`, `test_scan_to_weld_ipc`, `test_spline_cell_ipc_and_debt01`, `test_spline_multipass_restart`, `test_v6_u1_safety_and_dataplane`, `test_wave8_ops_ipc`, `test_weld_daemon_ipc`, `test_workcell_6d_daemon_ipc`).
  - Root `./scripts/gate_local.sh --strict` (inherited `High`, `debug_output/CTRL-REFACTOR-U1/gate_local_post_merge.log`): **`LOCAL_GATE: PASS (9/9)`** (`78.31 s`, `repo-contracts: 4/4 [0.15 s]`, `repo-core-kernel: 43/43 [24.11 s]`, `repo-hardware: 8/8 [2.89 s]`).
- **Final State:** **`9/9` root code repos `dirty = 0`** (`repo-controller-app main @ b9d0849d`, 8 sibling repos unchanged), **`WORKSPACE_LEAKED_PROCS = 0`**, `C: 9.26 GiB`, `E: 15.59 GiB` (`86.93% < 90%`); `REAL-ROBOT-U1-DEBT-02 #5` **`CLOSED_ON_CONSOLIDATED_MAIN`**. Preserves **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false`.
