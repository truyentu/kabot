# Plan — `AI-TEACH-01-SH07` (Hardened 64-Corner Pose-Envelope Verification)

- **Task ID:** `AI-TEACH-01-SH07`
- **Risk Tier:** `R3` (Third unit of §4.8 Verification, Hash & Artifact; continuing closure of **Blocker B4 — Isolated Preview Context**)
- **Base:** `repo-controller-app main @ 8a02299` (`8a02299d4c7b3e9967857a8e4636be0f0d6707dd`, `9/9` root code repos clean; `CS01–CS03`, `SH01–SH06`, `SH06B`, `SH06C`, `CF01–CF06` consolidated; Blockers B2 & B3 closed on simulation)
- **Feature Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-sh07-envelope-verifier`
  - Worktree: `debug_output/AI-TEACH-01/sh07-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/sh07-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.c.4 mandatory world propagation, §1.d.1 T1 policy gap, §1.d.3 hardened 64-corner envelope verification)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.8 `SH07` line 2474, §4.8.1 Preview acceptance invariant)
- **Locked Design Decisions:**
  - **`D1-A`:** `EnvelopeVerificationContext::is_t1_mode = true` by default (closing legacy hardcoded `false`), with trailing `scene_requirement`, `verified_world`, `world_check` fields preserving C++17 aggregate initialization; `VerifyTeachingEnvelopeOffline` in `TeachingEnvelopeVerifier.cpp` hard-locks `is_t1_mode = true` and `SceneRequirement::REQUIRED_VERIFIED_WORLD` with no caller toggle.
  - **`D2-A`:** Rigid SE(3) shift of `workpiece_frame_id` in `canonical_world_json` producing an authentic immutable corner `TeachingWorldHandle` via `BuildVerifiedTeachingWorldSnapshot` (preserving `captured_ns`/`snapshot_ts_ns`/revisions with zero restamp), mathematically verifying `fixtures`/`clamps`/`tables` remain strictly fixed (`<= 1e-12`) and workpiece OBBs move rigidly by `T_shift`, with zero bypass of `VerifyTeachingWorldDigestIntegrity`.

## Scope Fence (Exact 4 Files in `repo-controller-app`)
1. `[MODIFY] include/robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, aggregate-preserving trailing fields on `EnvelopeVerificationContext`, `TeachingEnvelopeReport`, `BuildShiftedTeachingCornerWorld`, `VerifyTeachingEnvelopeOffline`)
2. `[MODIFY] src/planning/ApprovedSkillTemplateRegistry.cpp` (`<= 500 L`; gimbal-lock-safe `ExtractXyzRpy`, finite-checked `ApplyWorkpiecePoseShiftToIr`, shared internal `detail::ValidateSkillTemplateManifestFields`/`detail::AuditSkillTemplateIrAutonomyBudgets`, delegating `VerifyTemplateEnvelopeOffline` to `TeachingEnvelopeVerifier.cpp`)
3. `[NEW] src/planning/TeachingEnvelopeVerifier.cpp` (rigid SE(3) corner-world builder `BuildShiftedTeachingCornerWorld`, hardened `VerifyTemplateEnvelopeOffline` propagating `is_t1_mode` & `REQUIRED_VERIFIED_WORLD`, and hard-locked `VerifyTeachingEnvelopeOffline` enforcing T1, `REQUIRED_VERIFIED_WORLD`, restricted IR, seam-frame recipe binding, sequential multi-burst joint chaining, inter-burst boundary continuity, 5-checkpoint branch-flip detection, §4.8.1 mandatory pass evidence, post-sweep context integrity check, and zero-sample failure hygiene)
4. `[NEW] tests/test_teaching_envelope_r3.cpp` (4 groups `R3`: Unit [D1-A, D2-A single/multi-hop & topology rejections, workpiece OBB corner collision, fixed clamp corner collision, zone/IK/branch-flip/recipe/singularity/tamper negatives, 1-seam & 2-seam PASS + `preview-diagnostic/1.0` §4.8.1], Property [64/64 corner OBB rigid/fixed invariants + 64-case fast-reject oracle], Fuzz [`>= 10,000` deterministic mutations], Timing [full 65-pose sweep + corner world build + fast-reject latency])

- Product diff budget (3 product files): `PRODUCT_DIFF_LINES <= 780 < 800 L`, `ApprovedSkillTemplateRegistry.hpp < 100 L`, `ApprovedSkillTemplateRegistry.cpp <= 500 L`, 100% CRLF, `git diff --cached --check = 0`, `0` edits to `CMakeLists.txt` / other files / sibling repos / 9 sealed files, `0` deleted or weakened assertions.

## Verification Plan
- Hygiene check: line budgets, `PRODUCT_DIFF_LINES <= 780`, forbidden header tokens, 4/4 CRLF, `git diff --check = 0`.
- GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) on all 3 `.cpp` files (`ApprovedSkillTemplateRegistry.cpp`, `TeachingEnvelopeVerifier.cpp`, `test_teaching_envelope_r3.cpp`).
- MSVC 2022 x64 Release `/W4 /WX` `0W/0E` in `debug_output/AI-TEACH-01/sh07-build`.
- `test_teaching_envelope_r3 --gtest_repeat=3`, CTest `A(test_teaching_envelope_r3) + AR 7/7` + teaching suites (`test_teaching_preview_isolation`, `test_teaching_diagnostic_capture`, `test_teaching_semantic_resolver`, `test_teaching_skill_catalog`, `test_teaching_required_scene`, `test_teaching_scene_propagation`), `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`, `9/9` root code repos `dirty = 0`).
- Independent Dual Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) achieving `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`) after final edit.
- Local commit ONLY on `r3/ai-teach-01-sh07-envelope-verifier`; **HOLD merge into root `repo-controller-app main`** pending Human Safety Review (`R3 Simulation`).

## Completion Record (2026-12-16)
- **Local Feature Commit (HOLD merge into root `main`):** `a34cd452d3eaacba102cf04c0af16bc589c71a6c` (`a34cd45`) on branch `r3/ai-teach-01-sh07-envelope-verifier` (worktree `debug_output/AI-TEACH-01/sh07-controller-wt`, parent `8a02299d4c7b3e9967857a8e4636be0f0d6707dd`, tree `20ad919bb5df4f4fbd6fe1709b6378ab9d1932f2`, `WT_POST_DIRTY = 0`).
- **Scope & Hygiene (`sh07_hygiene.log`):** Exact 4 files (`ApprovedSkillTemplateRegistry.hpp` `96 L < 100 L`, `ApprovedSkillTemplateRegistry.cpp` `420 L <= 500 L`, `TeachingEnvelopeVerifier.cpp` `499 L <= 500 L`, `test_teaching_envelope_r3.cpp` `1162 L`), `PRODUCT_DIFF_LINES = 678 <= 780 < 800`, 4/4 CRLF (`bare_lf=0, bare_cr=0`), `HPP_FORBIDDEN = []`, `GIT_DIFF_CHECK_EXIT = 0`, `HYGIENE_PASS = True`.
- **Verification (post-final-edit):** GCC 14.2 strict `3/3 PASS` (`sh07_gcc14_strict.log`), MSVC 2022 x64 Release `/W4 /WX` `18/18` `0W/0E` (`sh07_msvc_build.log`), `test_teaching_envelope_r3 --gtest_repeat=3` `21/21 PASS` (`full_65pose ~2.20–2.24 s`, `corner_world_build p50 ~941–952 us / p99 ~1345–1741 us`, `fast_reject p50 = 0.3 us / p99 <= 1.1 us`), CTest `16/16 PASS` (`test_teaching_envelope_r3` + `AR 7/7` + 6 teaching suites + 2 regression suites, `LEAKED_DAEMON_PROCS = 0`, `sh07_tests.log`), `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)` (`5/5 + 43/43 + 8/8`, `sh07_gate_strict.log`), `9/9` root code repos `dirty = 0` (`sh07_post_commit.log`).
- **Dual Independent Read-Only Review (Round 2 — post-final-edit):** `brand-spec-reviewer` (`b2b2f657`) `VERDICT: READY` (`0/0/0`) + `brand-code-reviewer` (`1555a27c`) `VERDICT: READY` (`0/0/0`). Zero new entries required in `DEBT.md`.
- **Checkpoint:** `docs/plans/AI-TEACH-01-SH07-checkpoint.md`. **HOLD merge into `repo-controller-app main @ 8a02299`** pending Human Safety Review (`R3 Simulation`).
