# Implementation Plan — `B21-DEBT01-U2-BURST-SWITCH-IR-AND-COMPILERS`

- **Unit ID:** `B21-DEBT01-U2-BURST-SWITCH-IR-AND-COMPILERS`
- **Risk Tier:** **`R2`** (IR / Frontend Compilers / Deterministic Control-Flow Dispatch)
- **Date:** `2026-12-12`
- **Baseline:** Root `repo-controller-app main @ 6dc49ff7` (`9/9` root code repos clean, `CTRL-R3-DEBT-02` consolidated)
- **Approved Decisions:** `D1=A`, `D2=A`, `D3=A`, `D4=A`, `D5=A` (all Recommended)
- **Worktree / Branch / Build:**
  - Worktree: `debug_output/B21-DEBT01-U2/app-wt`
  - Branch: `feat/b21-debt01-u2-burst-switch`
  - Build: `debug_output/B21-DEBT01-U2/build` (MSVC 2022 x64 Release `/W4 /WX`, linked against `debug_output/REAL-ROBOT/reloc_u1_consolidated`)

---

## 1. Objective & Scope Fence
Close **`B21-DEBT-01 #3a`** on `repo-controller-app`: add structured multi-way integer `SWITCH` control flow to `burst-ir/1.0`, compile isomorphically from both KRL (`SWITCH <sym> / CASE <int>[, <int>...] / DEFAULT / ENDSWITCH`) and SkillFlow JSON (`{"type":"switch", "symbol":"...", "cases":[...], "default_nodes":[...]}`), enforce compile-time fail-closed safety invariants (strict `int64_t` integer constants, no duplicate keys, bounded `<= 64` values/case, `<= 128` cases/`SWITCH`, nesting depth `<= 32`, no C-style fall-through, and uniform `inside_seam` + `weave` state across every `CASE` + `DEFAULT` merge point), and execute deterministically in `HybridBurstOrchestrator::AdvanceBlocks()` without increasing `HybridBurstOrchestrator.cpp` past `500 L`.

### Files Allowed (`repo-controller-app` only, 100% CRLF, Product Diff `<= 280 << 800 L`)
1. `include/robotcontroller/exec/BurstProgramIr.hpp` (`<= 80 < 100 L`, `SourceSpanPod == 48 B` unchanged):
   - Add `BranchOpKind::SWITCH_DISPATCH = 3`.
   - Add `struct SwitchCaseIr { int64_t value = 0; uint32_t target_block = 0; };`.
   - Add `std::string switch_symbol;` and `std::vector<SwitchCaseIr> switch_cases;` to `FlowBranchIr` (reusing `false_block` as `default_block` / post-`ENDSWITCH` target).
2. `src/exec/KrlFrontendCompiler.cpp` (`<= 450 L`):
   - Support `SWITCH <sym>`, `CASE <int>[, <int>...]`, `DEFAULT`, `ENDSWITCH` (also nesting inside `IF`/`WHILE`/`SWITCH` and inside ISR subroutines; case-insensitive symbol uppercase canonicalization matching `IF`/`WHILE` + `SetSymbolInt`).
   - Strict integer literal parsing (`std::strtoll`, rejecting NaN/Inf/floats like `1.5`/overflow/trailing garbage), `<= 64` values per `CASE`, `<= 128` `CASE` blocks per `SWITCH`, `<= 32` flow nesting depth, reject duplicate case constants (`DUPLICATE_SWITCH_CASE`), reject statements between `SWITCH` and first `CASE`/`DEFAULT`, reject `CASE` after `DEFAULT`, reject duplicate `DEFAULT`, reject empty `SWITCH` with neither `CASE` nor `DEFAULT`, reject `CASE`/`DEFAULT`/`ENDSWITCH` outside `SWITCH`, reject unclosed `SWITCH`.
   - Enforce `inside_seam` and `weave` (`weave_on` + `active_weave`) balance across all branches at `ENDSWITCH` (`SWITCH_SEAM_MISMATCH` / `SWITCH_WEAVE_MISMATCH`): every `CASE` starts from the pre-`SWITCH` seam/weave state; if `DEFAULT` is present all `CASE` + `DEFAULT` branches must end in the exact same seam/weave state; if `DEFAULT` is omitted every `CASE` must end in the pre-`SWITCH` seam/weave state (and `inside_seam`/`weave` remain unchanged after `ENDSWITCH`).
   - Note: extract small internal helper file in `src/exec/` (auto-discovered by CMake GLOB, `0` changes to `CMakeLists.txt`) ONLY if needed to keep `KrlFrontendCompiler.cpp <= 450 L`.
3. `src/exec/SkillFlowFrontendCompiler.cpp` (`<= 340 L`):
   - Support node `"type": "switch"` with required non-empty string `"symbol"`, optional `"cases"` array of objects (`{"value": <int>}` or `{"values": [<int>, ...]}`, plus required array `"nodes"`), and optional `"default_nodes"` array; require at least one case or non-empty `default_nodes` (or fail-closed on empty `cases` without `default_nodes` matching KRL).
   - Enforce identical strict integer check (`is_number_integer()` + non-bool + `int64_t`), `<= 64` values/case, `<= 128` cases/`SWITCH`, `kMaxNestingDepth = 32`, duplicate-key rejection, and exact `inside_seam`/`weave` parity with KRL `SWITCH` -> semantically isomorphic `BurstProgramIr` block graph!
4. `src/exec/HybridBurstOrchestrator.cpp` (`<= 500 L`):
   - Handle `BranchOpKind::SWITCH_DISPATCH` in `AdvanceBlocks()`: look up `UpperStr(blk.branch.switch_symbol)` in `sym_int_` (default `0` consistent with `IF`/`WHILE` `:251-252`), find first matching `SwitchCaseIr::value`, jump to `target_block` (else `false_block`), and fail-closed `INVALID_ARGUMENT` (`INVALID_SWITCH_TARGET`) if `target_block > blocks.size()`.
5. `tests/test_burst_ir_compilers.cpp` & `tests/test_hybrid_burst_orchestrator_isr.cpp`:
   - TDD Red → Green: KRL ↔ SkillFlow `SWITCH` isomorphism (multi-value `CASE 1, 2`, `DEFAULT`, no-`DEFAULT`, nested inside `IF`/`WHILE`/ISR, negative `int64_t` cases), all fail-closed compiler rejections (duplicates, float `1.5`, out-of-order `CASE` after `DEFAULT`, statements before first `CASE`, unclosed `SWITCH`, nesting > 32, seam/weave mismatch with & without `DEFAULT`, wrong JSON types), runtime execution on `HybridBurstOrchestrator` (each case + default + unset symbol defaulting to 0 + motion bursts + I/O + `#ISTEP` + `#BSTEP` trace preservation + `BoundedAutonomyGateEngine`/`ApprovedSkillTemplateRegistry` compatibility), and >= 2,000 adversarial `SWITCH` fuzz inputs.

### Scope OUT
- `BurstPreflightPipeline.*` (`#1`, next unit `R3` `B21-DEBT01-U3`), `WeldProcessController.*` & `WeldWorkflowCoordinator.*` (`#2b`, `B21-DEBT01-U3`), `BackwardTraceRingBuffer.*`, `BurstStepTrackerN.*`, `SafetyShield.*`, `RtCycle.*`, `CMakeLists.txt`, `BoundedAutonomyGateEngine.*`, `ApprovedSkillTemplateRegistry.*`.
- All 8 sibling repos, 9 sealed governance files, `ADR-001..012`, `.audit/`.
- Preserve `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` file deletion, `0` push remote.

---

## 2. Verification & Consolidation Plan (`R2`, `D5=A`)
1. **TDD Red:** Add `SWITCH` isomorphism + runtime + fail-closed tests before editing product code, build & confirm deterministic failure.
2. **Product Implementation & Worktree Verification:**
   - MSVC 2022 x64 Release `/W4 /WX` `0W/0E`.
   - Repeat-3: `test_burst_ir_compilers --gtest_repeat=3` & `test_hybrid_burst_orchestrator_isr --gtest_repeat=3` (`100% PASS`, `0` flake).
   - Regression CTest across all affected suites (`test_burst_ir_compilers`, `test_burst_tracker_and_bstep`, `test_hybrid_burst_orchestrator_isr`, `test_ctrl_bstep_debt01_r3`, `test_ipc_v11_modules_and_compat`, `test_b24_debt01_u2a_ipc_autext_r3`, `test_bounded_autonomy_gate_r3`, `test_autonomy_template_ipc`, `test_v6_u1_app_safety_dataplane` etc.) `100% PASS`.
   - Root `./scripts/gate_local.sh --strict` PASS `9/9`.
3. **Dual Independent Read-Only Review (`R2`):** `brand-spec-reviewer` + `brand-code-reviewer` `2/2 VERDICT: READY (0 BLOCKER / 0 MAJOR)` (re-verify after any fix).
4. **Local Commit & `--no-ff` Root Consolidation (`D5=A`):**
   - Local commit on `feat/b21-debt01-u2-burst-switch` (`WT_DIRTY = 0`, `git diff --cached --check = 0`, 100% CRLF).
   - `--no-ff` merge into root `repo-controller-app main` (`TREE_EQUAL = True`, `DIFF_CHECK_RC = 0`, `dirty = 0`).
   - Rebuild root `repo-controller-app/build` (`0W/0E`), run root repeat-3 + root CTest + Live 3-Process E2E across all 3 Root UIs (`Cobot`, `KUKA`, `Studio`) + root `./scripts/gate_local.sh --strict` PASS `9/9`.
   - Update `docs/plans/B21-DEBT01-U2-BURST-SWITCH-IR-AND-COMPILERS-checkpoint.md`, `CURRENT_STATE.md`, and `DEBT.md` (marking `B21-DEBT-01 #3a` closed on consolidated `main`, leaving `#1` & `#2b` cleanly open for `B21-DEBT01-U3`).
