# Plan — `AI-TEACH-01-CF07` (Canonical Content & Deterministic Artifact Hasher)

- **Trạng thái:** `LOCAL_COMMITTED_HOLD_FOR_HUMAN_SAFETY_REVIEW` (`R3` — Fourth unit of §4.8 Verification, Hash & Artifact; continuing closure of **Blocker B4 — Isolated Preview Context** and laying authoritative hashing foundation for `CF07B` & `SH08`; local commit `10aba78` on isolated branch `r3/ai-teach-01-cf07-artifact-hasher`, **HOLD merge** into root `repo-controller-app main @ 784dfd5` pending Human Safety Review `R3 Simulation`)
- **Last updated:** 2026-12-17
- **Base:** `repo-controller-app main @ 784dfd5` (`784dfd56569aa50f8c46dc7f2d63360fe3ebaa17`, `9/9` root code repos clean; `CS01–CS03`, `SH01–SH07`, `CF01–CF06` consolidated; Blockers B2 & B3 closed on simulation; B1 & B4 `OPEN`)
- **Feature Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-cf07-artifact-hasher`
  - Worktree: `debug_output/AI-TEACH-01/cf07-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/cf07-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.a.3 `TeachingExecutionPins` & `skill-template/1.1` pins, §1.a.4 authoritative hash rules, 13/13 `WeldRecipe` coverage & canonical serialization, §1.a.6 structural vs observed pose separation, §2.4.6 PASS invariant)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.8 `CF07` line 2475, §4.8.1 Preview acceptance invariant, `G5-04` calibration/recipe drift coverage)
- **Locked Design Decisions:**
  - **`D1`:** Keep `CF01` `TeachingWorldSnapshot.*` untouched. Structural `scene_geometry_hash` pins nominal transforms (`T_parent_wp_nominal` derived strictly from `nominal_T_base_workpiece` with topology validation keeping fixtures/clamps/tables fixed), obstacles, semantic bindings, seams, and approved poses/paths; `calibration_content_hash` pins nominal TCP, base, workpiece, and sensor transforms. Observed workpiece pose (`T_base_workpiece_observed` / `ObservedWorkpiecePoseOverlay`) is **strictly excluded** from structural pins and only bound inside exact world snapshot fields of `preview_hash`.
  - **`D2`:** Zero self-hash for `preview_hash` (`preview_hash` never appears in `TeachingPreviewHashInput` or the canonical preimage JSON), fail-closed enforcement of every §4.8.1 acceptance invariant (`PASS`, `NONE`, 8/8 checks `PASS`, `collision=CLEAR` + `FULL_TRAJECTORY` + non-sentinel `< 1e9`, `zones=CLEAR`, `shield=ACCEPT`, singularity verified against `RobotPackage`, `T1 <= 250 mm/s`, nominal + `64/64` corners `all_clear`, immutable context & child pins still match).
  - **`D3`:** 100% 13/13 `WeldRecipe` field parity with `TeachingApprovedAssets` (exact byte-for-byte SHA-256 match with `ComputeCanonicalWeldRecipeHash` / `ComputeResolvedRecipeSetHash`), hardware-isolated `TeachingArtifactHasher.hpp < 100 L` (pure C++17 stdlib includes + forward declarations; zero `friend`, `<windows.h>`, `<nlohmann/json.hpp>`, runner/hardware/weld/mutable-registry headers), and strict preservation of unmodified `CanonicalizeSkillFlowJson()` for native `skill-flow/1.0`.

## Scope Fence (Exact 4 New Files in `repo-controller-app`)
1. `[NEW] include/robotcontroller/planning/TeachingArtifactHasher.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, pure stdlib + forward declarations proving compile-time hardware isolation; defines `TeachingHashStatus`, `TeachingExecutionPins`, `TeachingSensorTransformPin`, `TeachingCalibrationHashInput`, `TeachingVerificationPolicyExtras`, `TeachingPreviewHashInput`, `TeachingPreviewHashResult`, and `noexcept` APIs).
2. `[NEW] src/planning/TeachingCanonicalContent.cpp` (`<= 500 L`; strict RFC-3629 UTF-8 / SAX JSON canonicalizer rejecting BOM, raw/decoded `\u0000`, lone surrogates, duplicate keys at any depth including `\uXXXX`, depth `> 64`, comments, trailing tokens, non-finite & out-of-64bit-range numbers while normalizing `-0.0 -> 0.0`, preserving array order, and sorting object keys; set canonicalization; unmodified `CanonicalizeSkillFlowJson()` wrapper; canonical builders & hashers for `robot_package_hash` [full `RobotPackage` + collision radii], `calibration_content_hash` [nominal TCP/base/workpiece/sensors only], and `verification_policy_hash` [T1, collision policy, zones, submit rules, payload, envelope, verifier version]).
3. `[NEW] src/planning/TeachingArtifactHasher.cpp` (`<= 500 L`; authoritative hashers for `recipe_content_hash` [13/13 `WeldRecipe` parity with `TeachingApprovedAssets`, set dedup + conflicting duplicate fail-closed], structural `scene_geometry_hash` [`D1`], `draft_sha256` [1:1 parity with `CF04`], bijective little-endian `trajectory_digest_sha256`, `BuildTeachingExecutionPins`, `VerifyTeachingExecutionPinsMatch`, and `ComputeTeachingPreviewHash` [`D2` zero self-hash + full §4.8.1 fail-closed]).
4. `[NEW] tests/test_teaching_content_hash.cpp` (4 groups `R3`: Unit [compile-time hardware isolation, 5/5 golden contract SHA-256 parity, strict JSON negatives, `CanonicalizeSkillFlowJson()` parity, 13/13 `WeldRecipe` mutation matrix `G5-04`, `D1` observed-pose invariance on single/multi-hop + nominal/OBB/pose/path/TCP/base/sensor/package/radii/policy drift, `CF04` `draft_sha256` parity, live end-to-end `CF01+CF03+CF04+CF05+CF06+SH07 -> CF07` `preview_hash` + zero self-hash proof + every §4.8.1 fail-closed reject], Property [order-independence, `-0.0/+0.0` invariance, single-field sensitivity, pin-match oracle], Fuzz [`>= 10,000` deterministic mutations across JSON/recipes/calib/preview inputs, 0 crash, 0 bypass], Timing [canonical JSON, recipe/calib/pins, trajectory digest, fast-reject]).

- Product diff budget (3 product files): `PRODUCT_DIFF_LINES <= 780 < 800 L`, 100% CRLF, `git diff --cached --check = 0`, `0` edits to `CMakeLists.txt` / existing files / sibling repos / 9 sealed files, `0` deleted or weakened assertions.

## Verification Plan
- Hygiene & compile-time header isolation check (`cf07_header_isolation_check.cpp` verifying `!is_complete_v` for all forbidden runner/hardware/weld/mutable-registry/JSON types).
- GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) on all 3 `.cpp` files + isolation check.
- MSVC 2022 x64 Release `/W4 /WX` `0W/0E` in `debug_output/AI-TEACH-01/cf07-build`.
- `test_teaching_content_hash --gtest_repeat=3`, CTest teaching suites + `AR 7/7` with `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`, `9/9` root code repos `dirty = 0`).
- Independent Dual Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) achieving `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`) after final edit.
- Local commit ONLY on `r3/ai-teach-01-cf07-artifact-hasher`; **HOLD merge into root `repo-controller-app main @ 784dfd5`** pending Human Safety Review (`R3 Simulation`).

## Completion Record (2026-12-17)
- **Commit:** `10aba782200469f0f0d1fff971b23af0897e548b` (`10aba78`) on branch `r3/ai-teach-01-cf07-artifact-hasher` (worktree `debug_output/AI-TEACH-01/cf07-controller-wt`, build `debug_output/AI-TEACH-01/cf07-build`).
- **Parent / Tree:** `PARENT_SHA = 784dfd56569aa50f8c46dc7f2d63360fe3ebaa17` (`784dfd5`), `TREE_SHA = 2625d1b5e0a0f0cd8f8143f717d81ede29688788`, `WT_POST_DIRTY = 0`, `ROOT_CONTROLLER_HEAD = 784dfd5` (**HOLD merge**), `9/9` root code repos `dirty = 0`, `sha256sum -c .audit/protected_checksums.sha256` = `9/9 OK`, `LEAKED_DAEMON_PROCS = 0`.
- **Frozen Files (`PRODUCT_DIFF_LINES = 764 <= 780 < 800`, 4/4 CRLF `bare_lf=0, bare_cr=0`, `DIFF_CACHED_CHECK_EXIT = 0`):**
  1. `include/robotcontroller/planning/TeachingArtifactHasher.hpp` (`90 L < 100 L`, SHA-256 `7a0f29243dbcc07f277bfb0ee68d0081273b615d34a2c0da3a841acf06c973a2`)
  2. `src/planning/TeachingCanonicalContent.cpp` (`335 L <= 500 L`, SHA-256 `137d46b00a2fa629155882aed8240a42047948870615bda6256ec2e13b005873`)
  3. `src/planning/TeachingArtifactHasher.cpp` (`339 L <= 500 L`, SHA-256 `62ccd39de8b596ff0cf6eeb4475e94be173498c600a5175db6080fa5bcc3b20e`)
  4. `tests/test_teaching_content_hash.cpp` (`1400 L`, SHA-256 `ea6dd8e7a927e5cab924a19157c29612edbbef21e5938e86993dca377911506d`)
- **Dual Read-Only Review (Round 2 — FINAL, `2/2 VERDICT: READY`, `0 BLOCKER / 0 MAJOR`):**
  - `brand-spec-reviewer` (`01eddb7c-8948-4dd6-a3ee-16182253286e`): `VERDICT: READY` (`0/0/0`).
  - `brand-code-reviewer` (`2edee6d1-40e0-4bcf-b929-909e18cd988d`): `VERDICT: READY` (`0/0/1` non-blocking `[MINOR-R2-1]` logged at `AI-TEACH-01-CF07-DEBT-01`).
- **Post-Final-Edit Verification:** Hygiene `PASS` (`cf07_hygiene.log`), GCC 14.2 strict `4/4 PASS` incl. `cf07_header_isolation_check.cpp` (`cf07_gcc14_strict.log`), MSVC 2022 x64 Release `/W4 /WX` `23/23 0W/0E` (`cf07_msvc_build.log`), `test_teaching_content_hash --gtest_repeat=3` `39/39 PASS` & CTest `20/20` relevant suites PASS (`cf07_tests.log`, disclosing pre-existing root `test_teaching_boot_policy:1176` `LogStatus::IO_ERROR=5` reproduced identically on untouched root `784dfd5`), `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)` (`cf07_gate_strict.log`), post-commit audit (`cf07_post_commit.log`).
- **Checkpoint:** `docs/plans/AI-TEACH-01-CF07-checkpoint.md`.
