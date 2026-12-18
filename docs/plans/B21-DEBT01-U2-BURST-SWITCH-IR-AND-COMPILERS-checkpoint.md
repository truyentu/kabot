# Checkpoint & Root Consolidation — `B21-DEBT01-U2-BURST-SWITCH-IR-AND-COMPILERS`

- **Unit ID:** `B21-DEBT01-U2-BURST-SWITCH-IR-AND-COMPILERS` (`R2` — Burst IR / Dual Frontend Compilers / Deterministic Control-Flow Dispatch; **Consolidated on Root `repo-controller-app main @ aa2aa0a5`**)
- **Date:** `2026-12-12`
- **Plan:** `docs/plans/B21-DEBT01-U2-BURST-SWITCH-IR-AND-COMPILERS.md`
- **Debt Closed:** **`B21-DEBT-01 #3a`** (`SWITCH` on `BurstProgramIr`, `KrlFrontendCompiler`, `SkillFlowFrontendCompiler`, `HybridBurstOrchestrator`; items `#1` and `#2b` remain OPEN for separate `R3` unit `B21-DEBT01-U3`).
- **Approved Decisions (`D1..D5 = A Recommended`):**
  - `D1 = A`: Split remaining `B21-DEBT-01` by risk tier (`R2` `#3a` now; `R3` `#1` + `#2b` in `B21-DEBT01-U3`).
  - `D2 = A`: Add `BranchOpKind::SWITCH_DISPATCH = 3`, `struct SwitchCaseIr { int64_t value; uint32_t target_block; }`, `switch_symbol`, and `switch_cases` to `FlowBranchIr` in `BurstProgramIr.hpp` (`67 L <= 80 < 100 L`, `SourceSpanPod == 48 B` and 6 `offsetof` untouched), reusing `false_block` as `default_block`.
  - `D3 = A`: Multi-value `int64_t` cases (`CASE 1, 2` in KRL; `"value"` XOR `"values"` in SkillFlow JSON), hard bounds (`<= 64` values/case, `<= 128` cases/`SWITCH`, nesting depth `<= 32`), zero C-style fall-through (including empty `CASE`), duplicate key rejection (`+0`/`-0` unified), strict symbol identifier validation (leading alpha/`_`/`$`), and uniform `inside_seam` + `weave` balance across all branches (with & without `DEFAULT`) — extended consistently to KRL `IF`/`ELSE`/`WHILE` + modal/trigger branch isolation per Round-1 review.
  - `D4 = A`: Keep `HybridBurstOrchestrator.cpp <= 500 L` (`499 L`, `+0` net lines) and `KrlFrontendCompiler.cpp <= 450 L` (`450 L`) via shared internal header `src/exec/BurstSwitchInternal.hpp` (`152 L`, `0` edits to `CMakeLists.txt`).
  - `D5 = A`: Full 1-pass `R2` workflow: local commit on worktree -> `--no-ff` merge into root `repo-controller-app main` -> root rebuild + repeat-3 + `15/15` CTest + 3-UI Live 3-Process E2E + root `gate_local.sh --strict`.

---

## 1. Commit, Merge & Scope Fence Integrity
- **Isolated Worktree & Branch:** `debug_output/B21-DEBT01-U2/app-wt` (`feat/b21-debt01-u2-burst-switch`, `WT_DIRTY_AFTER = 0`)
- **Feature Commit:** **`7cf147b213cf86179218a033d27f2f12b31d03c4`** (`7cf147b2`, parent `6dc49ff74f5948e55adb880a1284b8f5be0e9f72`)
- **Root `--no-ff` Merge Commit:** **`aa2aa0a52b8d338de4e879c65323fc0bdf234ec0`** (`aa2aa0a5`, `repo-controller-app main`, parents `6dc49ff74f5948e55adb880a1284b8f5be0e9f72` + `7cf147b213cf86179218a033d27f2f12b31d03c4`, `0` conflict, **`TREE_EQUAL = True`**, **`DIFF_CHECK_RC = 0`**, `ROOT_APP_DIRTY = 0`)
- **Exact Files Changed (`7` files, 100% within Scope Fence, 100% CRLF `lf_only = 0`, `0` deletions):**
  1. `include/robotcontroller/exec/BurstProgramIr.hpp`: `67 L` (`<= 80 < 100 L`, `+3/-2`)
  2. `src/exec/BurstSwitchInternal.hpp` *(new internal helper, `0` `CMakeLists.txt` edits)*: `152 L` (`+152/-0`, zero-alloc `std::from_chars` `ParseExactInt64 noexcept`, `IsValidSwitchSymbol`, `KrlModalState`, `RecordSwitchBranchExit`, `FinalizeSwitchBranches`, `BalanceErrorCode`, `EmitSwitchEndJump`, `ParseKrlSwitchCaseList`, `ApplyKrlSwitchClause`)
  3. `src/exec/KrlFrontendCompiler.cpp`: `450 L` (`<= 450 L`, `+69/-32`)
  4. `src/exec/SkillFlowFrontendCompiler.cpp`: `335 L` (`<= 340 L`, `+72/-10`)
  5. `src/exec/HybridBurstOrchestrator.cpp`: `499 L` (`<= 500 L`, `+9/-9`, `+0` net lines)
  6. `tests/test_burst_ir_compilers.cpp`: `608 L` (`+358/-0`, L1–248 baseline untouched)
  7. `tests/test_hybrid_burst_orchestrator_isr.cpp`: `1289 L` (`+261/-1`, L530–537 fuzz expanded `% 3u -> % 4u` to include `SWITCH_DISPATCH`, `0` weakened assertions)
- **Diff Stats (`6dc49ff7..aa2aa0a5`):** `7 files changed, 924 insertions(+), 54 deletions(-)`:
  - **Product Diff (`include + src`):** **`358 L << 800 L`** *(transparent note per Spec Review `MINOR-R2-1`: above initial pre-review estimate `<= 280 L` solely due to resolving Round-1 `MAJOR-1` KRL modal/trigger isolation & `MAJOR-2` KRL `IF`/`WHILE` seam/weave balance parity while respecting `KrlFrontendCompiler.cpp <= 450 L` and staying far under the `800 L` hard ceiling of `AGENTS.md #5`)*
  - **Test Diff (`tests/`):** `620 L`
- **Untouched Invariants:** `0` edits to `CMakeLists.txt`, `SafetyShield.*`, `RtCycle.*`, `BurstPreflightPipeline.*`, `WeldProcessController.*`, `WeldWorkflowCoordinator.*`, all `8` sibling code repos, `9` sealed governance files, `ADR-001..012`, `.audit/`.

---

## 2. Dual Independent Read-Only Review (`R2`, Antigravity V4)
- **Round-1:**
  - `brand-spec-reviewer` (`f93952b8-18e6-4613-8ca7-684aa2ad3ae1`): `VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 3 MINOR`).
  - `brand-code-reviewer` (`4fdfe8f8-07fa-47e9-b71d-8d2a80b9a164`): `VERDICT: NOT READY` (`0 BLOCKER / 2 MAJOR / 4 MINOR` — `MAJOR-1` KRL modal/trigger leak across mutually exclusive branches; `MAJOR-2` KRL `IF`/`ELSE`/`WHILE` missing seam/weave balance enabling bypass inside `SWITCH` & breaking KRL↔SkillFlow isomorphism).
- **Round-2 (post-final-edit re-verification):**
  - `brand-code-reviewer` (`4fdfe8f8-07fa-47e9-b71d-8d2a80b9a164`): **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
  - `brand-spec-reviewer` (`f93952b8-18e6-4613-8ca7-684aa2ad3ae1`): **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 1 MINOR`** — non-blocking doc note on `358 << 800 L` Product Diff vs initial `<= 280` estimate, recorded above).

---

## 3. Verification Evidence (Worktree Round-2 & Post-Merge Root `aa2aa0a5`)
- **TDD Red (`task-709`, pre-edit):** Both new compiler & runtime `SWITCH` tests failed deterministically (`UNKNOWN_KRL_STMT: Unsupported KRL statement: SWITCH PART_TYPE`, exit `1`).
- **Worktree Round-2 (`debug_output/B21-DEBT01-U2/build`, `task-836` & `task-841`):**
  - `wt_build_r2.log`: `16/16` targets Release `/W4 /WX`, **`0W/0E`**.
  - `wt_compilers_r2_repeat3.log`: **`12/12 PASS`** (`3 × 4`).
  - `wt_orch_r2_repeat3.log`: **`27/27 PASS`** (`3 × 9`, incl. 64-corner `ApprovedSkillTemplateRegistry::VerifyTemplateEnvelopeOffline` on SkillFlow `"type": "switch"`, ISR `SWITCH`, empty `CASE`, last-block `SWITCH`, and 10,200-iter runtime IR fuzz covering `SWITCH_DISPATCH`).
  - `wt_ctest15_r2.log`: **`15/15 (100%) PASS`** (`175.22 s`).
  - `gate_local_r2.log`: **`LOCAL_GATE: PASS (9/9 protected checksums)`**.
- **Post-Merge Root Verification on `repo-controller-app main @ aa2aa0a5` (`task-862`, `task-877`, `task-899`):**
  - **Root Release Build (`repo-controller-app/build`, linked to `reloc_u1_consolidated`, `root_build.log`):** **`16/16` targets `0W/0E`** (`/W4 /WX`).
  - **Root Repeat-3 (`High` priority):** `test_burst_ir_compilers` **`12/12 PASS`** (`root_compilers_repeat3.log`); `test_hybrid_burst_orchestrator_isr` **`27/27 PASS`** (`root_orch_repeat3.log`).
  - **Root CTest Regression (`High` priority, `root_ctest15.log`):** **`15/15 (100%) PASS`** (`208.17 s`).
  - **Root Live 3-Process E2E on all 3 Root UIs connected to newly rebuilt root `robotcontroller_daemon.exe` (`aa2aa0a5`) & root `robotperception_daemon.exe` (`ac0dc88b`):**
    - **Root Cobot (`60699728`):** `CI-U10` **`1/1 PASS`**, `B25` **`1/1 PASS`**, `CobotSdk013` **`6/6 PASS`**.
    - **Root KUKA (`d8db3bc7`):** `KUKA_3PROC` **`2/2 PASS`**.
    - **Root Studio (`5e4f98b3`):** **`3/3 PASS`** across **3 consecutive `High`-priority runs (`9/9 PASS`)** (`root_e2e_STUDIO_3PROC_high1..3.log`: `robots=3 stls=21 max_fk_err_mm=0.000E+000`, `f058_kill_ms=34.83..38.77 ms`, `shadow_d9_rows=2`, `replay_max_skew_ns=0`, `LEAKED_PROCESSES=0`).
    - *(Transparent disclosure & debt logging: an initial Normal-priority run hit a pre-existing ZMQ SUB slow-joiner / `staleTimeoutMs: 250` race in untouched `repo-hmi-studio/tests/RobotHmi.Studio.Tests/StudioThreeProcessLiveE2eTests.cs:507,660-661` [`Expected >=5 live Studio telemetry ticks, got 2`]; `0` IPC/Studio files were modified in this unit; logged as out-of-scope `STUDIO-E2E-DEBT-01` in `DEBT.md` while 3 consecutive `High`-priority runs passed `9/9` with `0` leak.)*
  - **Final Root `./scripts/gate_local.sh --strict` (`root_gate_local_final.log`):** **`LOCAL_GATE: PASS (9/9 protected checksums)`** (`4/4 + 43/43 + 8/8`).
- **Final Hygiene:** **`9/9` root code repos `dirty = 0`**, **`WORKSPACE_LEAKED_PROCS = 0`**, `C: 8.85 GiB free`, `E: 12.42 GiB free (89.58% < 90%)`, `0` file deletion, `0` push remote.

---

## 4. Mandatory Preserved Limits
- `PENDING_LINUX_HW` (no Linux `PREEMPT_RT` >=60 s idle/loaded benchmark & no GCC/`gcovr` Shield 100% / Core >=85% coverage yet).
- `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` real hardware execution, `0` push remote.
- Remaining `B21-DEBT-01` items `#1` (4-pass `OptimizeVelocityLookAhead`/spline + 6R+2 legacy DH RTCP in `BurstPreflightPipeline`) and `#2b` (Burst weld timers `PREFLOW`/`IGNITING`/`ARC_LOSS` in `WeldProcessController`/`HybridBurstOrchestrator`) stay OPEN for separate `R3` unit **`B21-DEBT01-U3`**.
