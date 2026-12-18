# Plan — `AI-TEACH-01-CF04` (`SemanticSkillFlowResolver` & `WeldingSkillFlowLowering`)

- **Task ID:** `AI-TEACH-01-CF04`
- **Risk Tier:** `R2` (Core Feature — deterministic semantic-to-native SkillFlow resolver & lowering; Non-RT)
- **Base:** `repo-controller-app main @ e02a1c4` (`9/9` root code repos clean)
- **Feature Branch / Worktree / Build:**
  - Branch: `r2/ai-teach-01-cf04-semantic-resolver`
  - Worktree: `debug_output/AI-TEACH-01/cf04-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/cf04-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.a.4 `draft_sha256` & `recipe_content_hash`, §2.3 `semantic-skill-flow/1.0`, deterministic lowering, source map, 49 forbidden LLM fields §2.3.6)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.7.1 `CF04` lines 2426–2451)
  - `repo-contracts/schemas/skills/semantic-skill-flow-1.0.schema.json`
  - `repo-contracts/tests/fixtures/teaching/semantic-flow-b22.json` (`flow_b22` canonical SHA-256 `14c6aff4f9ab4e5938749b9bf12f2b323010c9526bcd22fcbc0b633802414c0b`)

## Scope Fence (Exact 5 New Files in `repo-controller-app`)
1. `[NEW] include/robotcontroller/exec/SemanticSkillFlowResolver.hpp` (`< 100 L`, `0 friend class`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`)
2. `[NEW] src/exec/SemanticSkillFlowResolver.cpp`
3. `[NEW] src/exec/WeldingSkillFlowLowering.cpp`
4. `[NEW] tests/test_teaching_semantic_resolver.cpp`
5. `[NEW] tests/fixtures/teaching/native-flow-b22.json`

Zero edits to `CMakeLists.txt`, `SkillFlowFrontendCompiler.cpp` (forbidden by `part2.md:2451`), `BurstProgramIr.hpp`, `BurstPreflightPipeline.*`, `TeachingWorldSnapshot.*`, `TeachingSkillCatalog.*`, `ApprovedSkillTemplateRegistry.*`, `SH01–SH04`, 8 sibling repos, or 9 sealed files. Total product lines across the 3 product files `<= 780 L` (`< 800 L`), 100% CRLF, `git diff --cached --check = 0`.

## Design Summary
1. **`SemanticSkillFlowResolver.cpp`:**
   - Strict RFC-3629 UTF-8 + SAX JSON parser (rejects empty, `> 65536 B`, BOM, raw/decoded `\u0000`, lone surrogate, invalid UTF-8, duplicate keys at any depth including `\uXXXX`, depth `> 64`, trailing bytes, comments, non-finite floats, float/bool for integer).
   - Closed-object schema validation (`additionalProperties: false` rejecting all 49 forbidden LLM fields §2.3.6 at root, node, and args), exact `schema_version = "semantic-skill-flow/1.0"`, strict `uint64` `[1..UINT64_MAX]` revisions, `node_id` `^[A-Za-z][A-Za-z0-9_]{0,23}$` + DOS device rejection + uniqueness, `4..32` nodes multiple of 4 (`<= 8` seam groups), strict order `SelectSeam -> MoveToApprovedPose(entry) -> FollowSeam -> MoveToApprovedPose(exit)`, single workpiece per operation, no repeated seam or implicit repair pass.
   - Verifies integrity of `TeachingWorldSnapshot` (Phase 1 SIM-only when `require_sim_phase1`), `TeachingSkillCatalog`, `TeachingApprovedAssets`, `VerifyWorldAssetBindings`, exact world/catalog ID+revision binding, and `ResolveSeamExactRecipe`.
   - Computes `canonical_semantic_json` & `semantic_sha256` matching golden `flow_b22` (`14c6aff4...02414c0b`).
2. **`WeldingSkillFlowLowering.cpp`:**
   - Composes rigid SE(3) frame chain `T_base_frame` from `world.frames` DAG and transforms approved pose/path targets from `seam.frame_id` into `base` frame `target_xyz_rpy_mm_rad` (ZYX convention matching `ApprovedSkillTemplateRegistry.cpp`, `-0.0 -> +0.0`, zero ad-hoc collision interpolation).
   - Deterministic lowering: `SelectSeam` (compile-time bind), `MoveToApprovedPose(entry)` -> `<n2>` (`lin`, `c_dis_mm = 0`), `FollowSeam` -> `<n3>_on` (`arc_start`, explicit `recipe_id`), `<n3>_001.._255` (`lin` at `recipe.travel_speed_mm_s`, `c_dis_mm = 0`), `<n3>_off` (`arc_end`, explicit `recipe_id`), `MoveToApprovedPose(exit)` -> `<n4>` (`lin`, `c_dis_mm = 0`). Rejects native `node_id` collision or `> 35 bytes`.
   - Canonicalizes native JSON via unmodified `CanonicalizeSkillFlowJson`, compiles via unmodified `CompileSkillFlowToBurstIr`, builds exact 1:1 `source_map` covering every `MotionSegmentIr::span` and `WELD_BARRIER` across `MOTION_BURST` coalescing, enforces post-lowering `VerifyLoweredNativeIrAllowlist` (§2.3.6 defense-in-depth), and computes `recipe_content_hash` (`ComputeResolvedRecipeSetHash`) + `draft_sha256`.

## Verification Plan
- Hygiene: header `< 100 L`, 3-file product total `<= 780 L`, 100% CRLF (`bare_lf = 0`, `bare_cr = 0`), `WHITESPACE_ISSUES = 0`, `0 friend class`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, `git diff --cached --check = 0`.
- Build: MSVC 2022 x64 Release `/W4 /WX` `0W/0E` (sequential `-- /nr:false /m:1`) + GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) + standalone public-header consumer compile check.
- Tests: `test_teaching_semantic_resolver --gtest_repeat=3`, CTest `A(test_teaching_semantic_resolver)` + `test_teaching_skill_catalog` + `test_teaching_world_snapshot` + `test_teaching_required_scene` + `AR (7/7)` (`--no-tests=error --timeout 60`), `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`).
- V4 Independent Review: read-only `brand-spec-reviewer` + `brand-code-reviewer` reaching `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Commit: local commit ONLY on `r2/ai-teach-01-cf04-semantic-resolver` (hold merge into root `main` pending separate approval).

## Completion Record (Consolidated on Root `main`)
- **Status:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`2026-12-16`)
- **Feature Commit:** `e7fc36061e3be66a114300218dde7f397cd4aa9c` (`e7fc360`, parent `e02a1c4aa9b71ddaf721f431b0b8800b184455bf`) on `r2/ai-teach-01-cf04-semantic-resolver` (`debug_output/AI-TEACH-01/cf04-controller-wt`, `WT_POST_DIRTY = 0`).
- **Root Merge Commit (`--no-ff`):** `c298da1c5b5bb0d5856867ef1f68049bddb90193` (`c298da1`, `parents: e02a1c4 + e7fc360`, `tree = 59a8472225e509a090ae3deef2c4812e9813e1b5`, `TREE_EQUAL = True`, `5/5` SHA-256 match, `ROOT_POST_DIRTY = 0`, `ROOT_DIFF_CHECK_EXIT = 0`, `9/9` root code repos `dirty = 0`).
- **Round-2 Worktree Verification & Review:** `763 L <= 780 L` (`82 L` header `< 100 L`), `5/5` 100% CRLF, `WHITESPACE_ISSUES = 0`, `git diff --cached --check = 0`, GCC 14.2 strict `4/4 PASS`, MSVC 2022 x64 Release `/W4 /WX` `13/13` `0W/0E`, `test_teaching_semantic_resolver --gtest_repeat=3` `18/18 PASS`, CTest `11/11 PASS` (`LEAKED_DAEMON_PROCS = 0`), `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)`, V4 Round-2 Read-Only Review **`2/2 VERDICT: READY`** (`brand-spec-reviewer` `93f3e4ae` `0/0/0`, `brand-code-reviewer` `f712ec07` `0/0/0 NEW MINOR`, non-blocking R1 `MINOR-3` logged in `AI-TEACH-01-CF04-DEBT-01`).
- **Post-Merge Root Verification (`c298da1`):** Root MSVC 2022 x64 Release `/W4 /WX` `13/13` `0W/0E` (`cf04_root_msvc.log`), Root `test_teaching_semantic_resolver --gtest_repeat=3` `18/18 PASS`, Root CTest `11/11 PASS` (`53.94 s`, `LEAKED_DAEMON_PROCS = 0`, `cf04_root_tests.log`), Root `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)` (`cf04_root_gate_strict.log`), `9/9` protected checksums OK.
- **Checkpoint:** `docs/plans/AI-TEACH-01-CF04-checkpoint.md`
