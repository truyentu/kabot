# Plan — `AI-TEACH-01-CS01` (Contract & Schema: `teaching-types-1.0`, `semantic-world/1.0`, B22 Fixture & Offline Conformance Suite)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Owner-approved `/dual-loop --auto --effort=xhigh --max-rounds=2`, `G2`, `D1-A`, `D2-A`, `2026-12-14`, Risk Tier `R2`)
- **Last updated:** 2026-12-14
- **Phase 1 Planner Tag:** `GPT-6.3-Astra | phase=plan | effort=xhigh | sandbox=read-only | thread=01a27502`
- **Phase 3 Review Tags:** `GPT-6.3-Astra | phase=review-r1 | effort=xhigh | sandbox=read-only | thread=01a2750e` (`0B/2M/3m`) → `GPT-6.3-Astra | phase=review-r2 | effort=xhigh | sandbox=read-only | thread=01a27518` (**`VERDICT: READY`**, `0B/0M/1m`)
- **Target Repo & Base:** `repo-contracts` (`main @ 6be4158`, `robotcontracts 0.1.1`)
- **Worktree / Branch:** `debug_output/AI-TEACH-01/cs01-contracts-wt` → `r2/ai-teach-01-cs01-contracts`
- **Governance Override (`G2`):** Ngoại lệ có phê duyệt của người dùng đối với `AGENTS.md` mục 9 & mục 12 cho Batch `CS01–CS03` (`R2`): dùng Fresh `gpt-6.3-astra` (`read-only`, `xhigh`) làm independent adversarial reviewer ở Phase 3; không sửa `AGENTS.md`, giữ `9/9` protected checksums.

## 1. Scope IN & Files Allowed (5 file mới trong `repo-contracts/`, tổng diff `<= 800 L`)

1. `[NEW] schemas/common/teaching-types-1.0.schema.json` — Draft 2020-12 (`$id: urn:grc:teaching-types:1.0`, `$defs`: `id`, `revision` `[1..2^64-1]`, `sha256`, `vec3`, `check`), khớp nguyên vẹn `03_tech_spec_AI_TEACH_01_part1.md:1257-1284`.
2. `[NEW] schemas/world/semantic-world-1.0.schema.json` — Draft 2020-12 (`$id: urn:grc:semantic-world:1.0`, bọc `world-snapshot/0.1`, `additionalProperties: false`), khớp nguyên vẹn `03_tech_spec_AI_TEACH_01_part1.md:1340-1522`.
3. `[NEW] tests/fixtures/teaching/semantic-world-b22.json` — golden welding MVP fixture (`cell_b22_sim`), khớp nguyên vẹn `03_tech_spec_AI_TEACH_01_part1.md:1530-1621`.
4. `[NEW] tests/teaching-schema-requirements.txt` — pin chính xác 5 gói trong closure Python 3.13.4 (`jsonschema==4.24.0`, `referencing==0.36.2`, `jsonschema-specifications==2025.4.1`, `attrs==25.3.0`, `rpds-py==0.26.0`).
5. `[NEW] tests/test_teaching_schemas.py` — module `unittest` tự chạy độc lập (mở rộng sạch cho `CS02`/`CS03`):
   - `RegistryTests`: reference SHA-256 parity (3/3), Draft 2020-12 metaschema check, giải quyết đủ 32 `$ref` cục bộ không chạm `retrieve`, fail-closed `NoSuchResource` cho mọi URI lạ + patch socket/DNS chặn mạng, kiểm `check` enum.
   - `StrictJsonTests`: malformed JSON, UTF-8 / BOM / raw & escaped NUL / lone surrogate, duplicate keys (`object_pairs_hook`), non-finite (`NaN`/`Infinity`/`-Infinity`/`1e999`).
   - `WorldSchemaTests`: golden B22, `uint64` biên & từ chối `bool`/float nguyên (`42.0` ở strict layer), `id`/`sha256` (gồm chặn trailing `\n` bằng `re.fullmatch`), versions/units/enums, numeric shapes, đủ 7 mảng biên min/max, `approved_recipe_ids` unique, closed objects (`additionalProperties: false` + required keys).
   - `WorldGeometryTests`: parity với `WorldSnapshot.cpp:150-289` dùng chuẩn số học IEEE-754 portable (`math.hypot`, thứ tự cộng nối tiếp tường minh cho SE(3) dot/multiply — lưu ý nested `std::hypot` trên Windows UCRT vs Linux glibc có thể tích lũy sai khác vài ULP tại đúng biên tolerance, trong đó `WorldSnapshot.cpp` giữ vai trò authoritative lúc runtime): frame DAG (`base`, self-parent, cycle, orphan, dup), SE(3) (`R^T R - I <= 1e-6`, `|det-1| <= 1e-6`, hàng đáy `<= 1e-9`, `|t| <= 1e6`, inverse residual `<= 1e-6` gồm ca `t[0]=1.00000001` & 2 vector C++ arithmetic), OBB (`|center| <= 1e6`, `0 < he <= 20000`, dup `obstacle_id`), quaternion WXYZ (`|norm-1| <= 1e-3`).
   - `WorldSemanticTests`: đủ 22 tên thiết bị DOS (không phân biệt hoa thường) + positive `COM0`/`COM10`/`LPT0`/`CON_A`, `revision == snapshot.scene_revision`, ánh xạ `workpiece->workpiece` / `fixture->fixture` / `clamp->keepout` & khớp `frame_id` & unique `object_id`, ràng buộc `seam` & Phase 1 SIM eligibility (`sim` + `SIMULATION` vs `static`/`belief` discovery).

## 2. Scope OUT

- `0` sửa `repo-contracts/CMakeLists.txt` (thuộc `CS03`), `include/robotcontracts/abi_rt_v1.h`, `abi_vla_v1.h`, 4 native ABI tests.
- `0` sửa 8 sibling repos, 9 file niêm phong, `ADR-001..013`, `Robot_controller`.
- `0` kết nối LLM thật, `0` xóa file, `0` push remote; giữ `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 3. Verification & Exit Gates

1. Worktree Command `C`: `cmake --build` Release (`0W/0E`), `ctest` (`4/4` ABI PASS), `python -B tests/test_teaching_schemas.py` (`tests_run > 0`, `0` skipped, `0` fail).
2. `./scripts/gate_local.sh --strict` qua Git Bash (`9/9` protected checksums, 100% CTest PASS).
3. Diff staged đúng 5 file `A`, `<= 800 L`, `git diff --cached --check` sạch.
4. Phase 3 Fresh `gpt-6.3-astra` (`read-only`, `xhigh`) Adversarial Review đạt `0` confirmed `BLOCKER`/`MAJOR` (re-verify sau mọi bản vá).
5. Local commit trên `r2/ai-teach-01-cs01-contracts`, hợp nhất `--no-ff` vào root `repo-contracts main`, xác minh `TREE_EQUAL`, chạy lại Command `C` + `gate_local.sh --strict` trực tiếp trên root, và ghi checkpoint/`CURRENT_STATE.md`.
