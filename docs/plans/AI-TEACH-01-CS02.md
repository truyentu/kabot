# Plan — `AI-TEACH-01-CS02` (Contract & Schema: `skill-catalog/1.0`, `semantic-skill-flow/1.0`, Golden Fixtures & Conformance Tests)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Owner-approved `/dual-loop --auto --effort=xhigh --max-rounds=2`, `G2`, `D1-A`, `D2-A`, `2026-12-14`, Risk Tier `R2`)
- **Last updated:** 2026-12-14
- **Phase 1 Planner Tag:** `GPT-6.3-Astra | phase=plan | effort=xhigh | sandbox=read-only | thread=01a2751e`
- **Phase 3 Review Tags:** `GPT-6.3-Astra | phase=review-r1 | effort=xhigh | sandbox=read-only | thread=01a27525` (`0B/2M/2m`) → `GPT-6.3-Astra | phase=review-r2 | effort=xhigh | sandbox=read-only | thread=01a27530` (**`VERDICT: READY`**, `0B/0M/1m`)
- **Target Repo & Base:** `repo-contracts` (`main @ 943d00c`, after CS01)
- **Worktree / Branch:** `debug_output/AI-TEACH-01/cs02-contracts-wt` → `r2/ai-teach-01-cs02-contracts`
- **Governance Override (`G2`):** Ngoại lệ có phê duyệt cho Batch `CS01–CS03` (`R2`): Fresh `gpt-6.3-astra` (`read-only`, `xhigh`) làm independent adversarial reviewer ở Phase 3; không sửa `AGENTS.md`, giữ `9/9` protected checksums.

## 1. Scope IN & Files Allowed (5 file trong `repo-contracts/`, tổng diff `<= 800 L`)

1. `[NEW] schemas/skills/skill-catalog-1.0.schema.json` — Draft 2020-12 (`$id: urn:grc:skill-catalog:1.0`, 3 MVP skills `SelectSeam`/`MoveToApprovedPose`/`FollowSeam`, SHA-256 `6c1d2e05...782a72af`).
2. `[NEW] schemas/skills/semantic-skill-flow-1.0.schema.json` — Draft 2020-12 (`$id: urn:grc:semantic-skill-flow:1.0`, `nodes` 4..32, `node_id` 1..24 ASCII, `additionalProperties: false`, SHA-256 `9869878b...929f745`).
3. `[NEW] tests/fixtures/teaching/skill-catalog-welding.json` — golden catalog `welding_mvp` (SHA-256 `656da763...58535aec`).
4. `[NEW] tests/fixtures/teaching/semantic-flow-b22.json` — golden 4-node semantic flow `S1` (SHA-256 `14c6aff4...02414c0b`).
5. `[MODIFY] tests/test_teaching_schemas.py` — bảo toàn 100% 24 test CS01, bổ sung 16 test mới (tổng `40/40`):
   - `RegistryTests.test_all_four_local_refs`: xác minh 4 schema, `54` tổng `$ref`, `19` distinct raw `$ref`, `0` retrieve calls; 7/7 canonical SHA-256 digests.
   - `SkillCatalogTests` (6 methods): golden catalog, shape/version/policy, IDs & uint64/integral-float revision, timeout `[1..60000]` + integral-float guard, skill cardinality (3) & duplicate `skill_id` rejection, fixed semantic mapping per `skill_id`.
   - `SemanticFlowTests` (9 methods): golden B22 flow, versions/skills/args & `oneOf` branch context, full §2.3.6 forbidden-field matrix (25 named fields + category/native/unknown keys across root, all 4 nodes, all 4 args), `node_id` 1..24 ASCII / trailing `\n` / DOS / uniqueness, node counts `4..32` & 1/2/8-group positive + incomplete groups `5/6/7/31`, world/catalog ID & revision binding (incl. integral float & non-SIM world reject), seam-group order & completeness, seam/recipe/entry/exit pose bindings & pose swap, single-workpiece & no-repeat seam enforcement.

## 2. Scope OUT

- `0` sửa `repo-contracts/CMakeLists.txt` (`CS03`), `preview-diagnostic-1.0` (`CS03`), các file schema/fixture/requirements của `CS01`, RT/VLA ABI headers & tests, 8 sibling repos, 9 protected files, `ADR-001..013`, `Robot_controller`.
- `0` kết nối LLM thật, `0` xóa file, `0` push remote; giữ `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 3. Verification & Exit Gates

1. Worktree Command `C`: `cmake --build` Release (`0W/0E`), `ctest` (`4/4` ABI PASS), `python -B tests/test_teaching_schemas.py` (`40/40` PASS, `skipped=0`).
2. `./scripts/gate_local.sh --strict` qua Git Bash (`9/9` protected checksums, 100% CTest PASS).
3. Staged diff đúng 5 file (`4 A + 1 M`), tổng `<= 700 L` (hard cap `800 L`), `git diff --cached --check` sạch, `0` xóa assertion CS01.
4. Phase 3 Fresh `gpt-6.3-astra` (`read-only`, `xhigh`) Adversarial Review đạt **`VERDICT: READY`** (`0` confirmed `BLOCKER`/`MAJOR`) + re-verify sau bản vá cuối.
5. Local commit trên `r2/ai-teach-01-cs02-contracts`, hợp nhất `--no-ff` vào root `repo-contracts main`, `TREE_EQUAL = True`, hậu kiểm trực tiếp trên root (Command `C` + `gate_local.sh --strict`), cập nhật checkpoint & `CURRENT_STATE.md`.
