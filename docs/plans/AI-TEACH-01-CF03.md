# Plan — `AI-TEACH-01-CF03` (`TeachingSkillCatalog` & `TeachingApprovedAssets`)

- **Task ID:** `AI-TEACH-01-CF03`
- **Status:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`417e36a` merged `--no-ff` into root `repo-controller-app main @ e02a1c4`, `TREE_EQUAL = True`, V4 Round-2 `2/2 VERDICT: READY` `0/0/0`, post-merge root verification 100% PASS; see `docs/plans/AI-TEACH-01-CF03-checkpoint.md`)
- **Risk Tier:** `R2` (Core Feature — controller-owned skill catalog & approved welding assets; Non-RT)
- **Base:** `repo-controller-app main @ 3bde6d2` (`9/9` root code repos clean)
- **Feature Branch / Worktree / Build:**
  - Branch: `r2/ai-teach-01-cf03-skill-catalog`
  - Worktree: `debug_output/AI-TEACH-01/cf03-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/cf03-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.a.4 recipe & canonical hashing, §2.2 `skill-catalog/1.0`, §2.3.3–§2.3.4 lowering inputs)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.7.1 `CF03`)
  - `repo-contracts/schemas/skills/skill-catalog-1.0.schema.json`
  - `repo-contracts/tests/fixtures/teaching/skill-catalog-welding.json` (`catalog_welding` canonical SHA-256 `656da7636ea07f4efcc9679fe429313615a340afb79b2638e0e4f78d58535aec`)

## Scope Fence (Exact 4 New Files in `repo-controller-app`)
1. `[NEW] include/robotcontroller/planning/TeachingSkillCatalog.hpp` (`< 100 L`, `0 friend class`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`)
2. `[NEW] src/planning/TeachingSkillCatalog.cpp`
3. `[NEW] src/planning/TeachingApprovedAssets.cpp`
4. `[NEW] tests/test_teaching_skill_catalog.cpp`

Zero edits to `CMakeLists.txt`, `TeachingWorldSnapshot.*`, `BurstPreflightPipeline.*`, `ScanToWeldCoordinator.*`, `SH01–SH04`, 8 sibling repos, or 9 sealed files. Total product lines across the 3 product files `<= 780 L` (`< 800 L`), 100% CRLF, `git diff --cached --check = 0`.

## Design Summary
1. **`TeachingSkillCatalog` (`skill-catalog/1.0`):**
   - Strict SAX UTF-8 JSON parser (rejects empty, `> 65536 B`, UTF-8 BOM, raw/decoded NUL, lone surrogates, invalid UTF-8, duplicate keys at any depth including `\uXXXX`, depth `> 64`, trailing data, non-finite numbers, float/bool for integer).
   - Fixed 3-skill MVP catalog (`SelectSeam`, `MoveToApprovedPose`, `FollowSeam`, version `"1.0"`, `preview_required: true`, `timeout_ms` `[1..60000]`, `recovery_policy: "STOP_AND_REPORT"`), enforcing exact fixed semantic mapping (`input_schema`, `output_schema`, `required_capabilities`, `resource_footprint`, `preconditions`, `expected_effects`) and rejecting duplicate `skill_id` or duplicate array items (`DUPLICATE_BINDING`).
   - Controller-owned immutable handle (`TeachingSkillCatalogHandle = std::shared_ptr<const TeachingSkillCatalog>`), canonical JSON + SHA-256 (`catalog_sha256`), golden default builder `BuildDefaultWeldingMvpCatalog` matching `skill-catalog-welding.json` (`656da7636ea07f4efcc9679fe429313615a340afb79b2638e0e4f78d58535aec`), and deep integrity check `VerifyTeachingSkillCatalogIntegrity`.
2. **`TeachingApprovedAssets` (Recipes, Poses, Paths & World Binding):**
   - Exact approved `welding::WeldRecipe` validation covering all 13 fields (matching `ValidateWeldRecipe` + optional `SafetyConfig` bounds check, `-0.0 -> +0.0` normalization), canonical per-recipe SHA-256 and sorted-by-ID aggregate `recipe_content_hash` + `ComputeResolvedRecipeSetHash`.
   - Approved poses (`pose_id`, `frame_id`, bounded `xyz_mm` & `rpy_rad` in `[-2π, 2π]` guarding against deg/rad mixup, positive bounded `approach_speed_mm_s`) and approved paths (`path_id`, `frame_id`, `2..256` finite non-degenerate waypoints).
   - Rejects duplicate `recipe_id`, `pose_id`, `path_id`, and seam recipe bindings (`DUPLICATE_BINDING`).
   - Exact ID resolution (`FindApprovedRecipe`, `FindApprovedPose`, `FindApprovedPath`, `ResolveSeamExactRecipe`) with **zero fallback** to active recipe, slot alias, or `"mig_steel_default"`.
   - `VerifyWorldAssetBindings` verifies world & asset integrity, every seam's `path_ref`/`entry_pose_ref`/`exit_pose_ref`/`approved_recipe_ids`, frame consistency, and `entry_pose == path.waypoints[0]` within `1e-6`.

## Verification Plan
- Hygiene: header `< 100 L`, 3-file product total `<= 780 L`, 100% CRLF (`bare_lf = 0`, `bare_cr = 0`), `0 friend class`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, `git diff --cached --check = 0`.
- Build: MSVC 2022 x64 Release `/W4 /WX` `0W/0E` (sequential `-- /nr:false /m:1`) + GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) + standalone public-header consumer compile check.
- Tests: `test_teaching_skill_catalog --gtest_repeat=3`, CTest `A(test_teaching_skill_catalog)` + `test_teaching_world_snapshot` + `test_teaching_world_capture` + `test_teaching_required_scene` (`--no-tests=error --timeout 60`), `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`).
- V4 Independent Review: read-only `brand-spec-reviewer` + `brand-code-reviewer` reaching `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Commit: local commit ONLY on `r2/ai-teach-01-cf03-skill-catalog` (hold merge into root `main` pending separate approval).
