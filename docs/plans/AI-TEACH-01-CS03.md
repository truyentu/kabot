# Plan — `AI-TEACH-01-CS03` (Contract & Schema: `preview-diagnostic/1.0`, Golden PASS/Collision Fixtures, CMake Offline Packaging & CTest Registration)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`repo-contracts main @ bd52f58`, feature `3f28ff9`, `TREE_EQUAL = True`; Owner-approved `/dual-loop --auto --effort=xhigh --max-rounds=2`, `G2`, `D1-A`, `D2-A`, `2026-12-14`, Risk Tier `R2`)
- **Last updated:** 2026-12-14
- **Dual-Loop Codex Tags:**
  - `GPT-6.3-Astra | phase=plan | effort=xhigh | sandbox=read-only | thread=01a27537`
  - `GPT-6.3-Astra | phase=review-r1 | effort=xhigh | sandbox=read-only | thread=01a27543` (`0 BLOCKER / 3 MAJOR / 2 MINOR` → `CHANGES_REQUIRED`)
  - `GPT-6.3-Astra | phase=review-r2 | effort=xhigh | sandbox=read-only | thread=01a27559` (`0 BLOCKER / 3 MAJOR / 0 MINOR` → `CHANGES_REQUIRED`, `--max-rounds=2` reached; toàn bộ `3/3` confirmed Round-2 `MAJOR` đã được vá sạch & re-verify đầy đủ trên worktree lẫn root `bd52f58`, `0 BLOCKER` mở)
- **Target Repo & Base:** `repo-contracts` (`main @ 1e9375c`, after CS02)
- **Worktree / Branch:** `debug_output/AI-TEACH-01/cs03-contracts-wt` → `r2/ai-teach-01-cs03-contracts`
- **Governance Override (`G2`):** Ngoại lệ có phê duyệt cho Batch `CS01–CS03` (`R2`): Fresh `gpt-6.3-astra` (`read-only`, `xhigh`) làm independent adversarial reviewer ở Phase 3; không sửa `AGENTS.md`, giữ `9/9` protected checksums.

## 1. Scope IN & Files Allowed (5 file trong `repo-contracts/`, tổng diff `<= 800 L`)

1. `[NEW] schemas/verification/preview-diagnostic-1.0.schema.json` — Draft 2020-12 (`$id: urn:grc:preview-diagnostic:1.0`, SHA-256 `de93f8a5...ec4bf1f9`), khớp nguyên §2.4.3.
2. `[NEW] tests/fixtures/teaching/diagnostic-pass.json` — golden PASS fixture (`op_b22_0001`, `cell_b22_sim@42`, `PREVIEW_PASS`, 8/8 `PASS`, `CLEAR`/`FULL_TRAJECTORY`/`12.5` mm, `t1=200/250`, `ACCEPT`, `64/-1/true`, `trace_b22_0001`, SHA-256 `26f912b6...bbf85d910`).
3. `[NEW] tests/fixtures/teaching/diagnostic-collision.json` — golden collision fixture (`OBB_COLLISION` trên `obb_clamp_C`, `-3.2` mm, `CHECKED_PREFIX`, SHA-256 `41c9e2de...8eb97c77c`), khớp nguyên §2.4.4.
4. `[MODIFY] tests/test_teaching_schemas.py` — bảo toàn 100% 40 test CS01+CS02, đóng `CS02 MINOR-R2-01` (`cur[:-1] + [extra]`), và bổ sung 15 test mới (tổng `55/55`):
   - `RegistryTests.test_all_five_local_refs`: đủ 5 schema offline (`77` tổng `$ref`, `23` distinct raw `$ref`, `0` retrieve calls), bảo toàn CS01 (`32/11`) và CS02 (`54/19`).
   - `DiagnosticTests` (14 methods): golden PASS & collision, required/closed objects, version/enums/bounds, IDs/DOS/nullable IDs/uint64 precision, hashes & `diagnostic_code`, exact integers (bool + integral float), finite numbers (`NaN`/`Inf`/`10**309`), clearance consistency matrix (`CLEAR`/`NOT_RUN`/`NOT_COMPUTED`/`CHECKED_PREFIX`/sentinel `1e9`), all 8 mandatory checks, PASS stage/collision/shield/hash, envelope `0..64` / `-1..63` & T1 `250`, PASS iff & `require_pass`, và LLM projection (`for_llm_projection=True` bắt buộc `visual_trace_ref is None`).
5. `[MODIFY] CMakeLists.txt` — chỉ bổ sung:
   - `if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)` trong `if(BUILD_TESTING)`: `find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)` + `add_test(NAME test_teaching_schemas ...)` với `TIMEOUT 60` và `ENVIRONMENT "GRC_TEACHING_SCHEMAS_DIR=${CMAKE_CURRENT_SOURCE_DIR}/schemas"` (standalone = `5/5`, embedded `repo-core-kernel` giữ `43/43`, `repo-hardware` giữ `8/8`).
   - `install(DIRECTORY schemas/ DESTINATION share/robotcontracts/schemas FILES_MATCHING PATTERN "*.schema.json")` (relocatable, `0` path leak, giữ `0.1.1` & `SameMinorVersion`).

## 2. Scope OUT

- `0` sửa `include/robotcontracts/abi_rt_v1.h`, `abi_vla_v1.h`, 4 native ABI tests, `cmake/robotcontracts-config.cmake.in`, các JSON của CS01/CS02, `teaching-schema-requirements.txt`, 8 sibling repos, 9 protected files, `ADR-001..013`, `Robot_controller`.
- `0` kết nối LLM thật, `0` xóa file, `0` push remote; giữ `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 3. Verification & Exit Gates

1. Worktree Command `C`: MSVC Release `0W/0E`, **`5/5` CTest** (`4 ABI + 1 test_teaching_schemas`, `TIMEOUT 60`), **`55/55` Python PASS** (`skipped=0`).
2. **Relocated install check (`debug_output/AI-TEACH-01/cs03-install-check`):** `cmake --install`, xác minh đúng 5 file `.schema.json` + chạy `GRC_TEACHING_SCHEMAS_DIR=<prefix>/share/robotcontracts/schemas python -B tests/test_teaching_schemas.py` (`55/55 PASS`), consumer build `0.1`/`0.1.1` PASS (`2/2`), negative versions `0.0.9`/`0.1.2`/`0.2` REJECT, `0` path leaks.
3. **Isolation & fail-closed build checks:** standalone `BUILD_TESTING=ON` không có Python -> FAIL configure; `BUILD_TESTING=OFF` không có Python -> PASS configure/install.
4. Staged diff đúng 5 file (`3 A + 2 M`), `<= 700 L` (cap `800 L`), `git diff --cached --check` sạch, `0` xóa assertion CS01/CS02.
5. Phase 3 Fresh `gpt-6.3-astra` (`read-only`, `xhigh`) Adversarial Review đạt **`VERDICT: READY`** (`0` confirmed `BLOCKER`/`MAJOR`).
6. Local commit trên `r2/ai-teach-01-cs03-contracts`, hợp nhất `--no-ff` vào root `repo-contracts main`, `TREE_EQUAL = True`, hậu kiểm trực tiếp trên root (Command `C` `5/5` + `55/55`, relocated install check, và `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS (9/9)`** với `5/5 + 43/43 + 8/8`), cập nhật checkpoint & `CURRENT_STATE.md`.
