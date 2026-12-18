# Checkpoint — `AI-TEACH-01-CS03`

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`R2`, `G2`, `D1-A`, `D2-A`, `2026-12-14`)
- **Last updated:** 2026-12-14
- **Repo & Commits:** `repo-contracts` (`main @ 1e9375c` → feature `3f28ff9` trên `r2/ai-teach-01-cs03-contracts` → `--no-ff` merge **`bd52f58`**, `TREE = 744ccc8632b4d76586f8220641515a5ce2703c60`, `TREE_EQUAL = True`)
- **Dual-Loop Codex Tags:**
  - `GPT-6.3-Astra | phase=plan | effort=xhigh | sandbox=read-only | thread=01a27537`
  - `GPT-6.3-Astra | phase=review-r1 | effort=xhigh | sandbox=read-only | thread=01a27543` (`0 BLOCKER / 3 MAJOR / 2 MINOR` → `CHANGES_REQUIRED`)
  - `GPT-6.3-Astra | phase=review-r2 | effort=xhigh | sandbox=read-only | thread=01a27559` (`0 BLOCKER / 3 MAJOR / 0 MINOR` → `CHANGES_REQUIRED`, đạt giới hạn `--max-rounds=2` với `0 BLOCKER`; toàn bộ `3/3` confirmed Round-2 `MAJOR` đã được vá trực tiếp trên `test_teaching_schemas.py` và re-verify đầy đủ trên cả worktree lẫn root `bd52f58`, ghi nhận minh bạch tại `AI-TEACH-01-CS03-DEBT-01` trong `DEBT.md`)

## Files & Diff (`STAGED_TOTAL_DELTA = 552 <= 800`, `+551/-1`, 100% CRLF, `git diff --cached --check` = 0)
- `[NEW] schemas/verification/preview-diagnostic-1.0.schema.json` (`119 L`, SHA-256 `de93f8a5e1be0fc9f83bb3fe388828c9b98a5ee8b760fb7aeea6d0c8ec4bf1f9`)
- `[NEW] tests/fixtures/teaching/diagnostic-pass.json` (`26 L`, SHA-256 `26f912b6eca0242848459fb2ac86d3032c304689ee21c624aab3bd8bbf85d910`)
- `[NEW] tests/fixtures/teaching/diagnostic-collision.json` (`26 L`, SHA-256 `41c9e2de51a0ff2964d6c473e4b64979b789d3661380cf348420f828eb97c77c`)
- `[MODIFY] tests/test_teaching_schemas.py` (`+370/-1`, 40 prior CS01+CS02 preserved + 15 new = `55` test methods, `0` skipped, `77/23` `$ref` offline `0` network, đóng trọn `CS02 MINOR-R2-01`)
- `[MODIFY] CMakeLists.txt` (`+10/-0`: standalone-only `if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)` đăng ký `Python3 3.9 REQUIRED` + `test_teaching_schemas` `TIMEOUT 60` với `GRC_TEACHING_SCHEMAS_DIR`, và `install(DIRECTORY schemas/ DESTINATION share/robotcontracts/schemas FILES_MATCHING PATTERN "*.schema.json")`)

## Review Disposition Summary (Round 1 + Round 2)
| Round / Finding | Verified? | Action |
|---|---|---|
| `R1 MAJOR-01` (`CLEAR` chấp nhận `min_clearance_mm < 0.0`) | Confirmed | Siết `validate_diagnostic`: `CLEAR` bắt buộc `clearance_scope=="FULL_TRAJECTORY"` & `0.0 <= mc < 1.0e9`; bổ sung negative test |
| `R1 MAJOR-02` (`FLOOR/SELF/OBB_COLLISION` chấp nhận `FULL_TRAJECTORY`, `mc >= 0`, `checks.collision=="PASS"`) | Confirmed | Siết confirmed collisions bắt buộc `checks.collision=="FAIL"`, `CHECKED_PREFIX`, `-1.0e9 < mc < 0.0`; bổ sung negative tests |
| `R1 MAJOR-03` (`PASS` chấp nhận `violation_code` 5/8/10 & `diagnostic_code` lỗi) | Confirmed | Siết `ACCEPT` bắt buộc `violation_code in (None, 0)`, `reason is None`, cấm failure `diagnostic_code`, bắt buộc null `collision`/`zone` violation fields |
| `R1 MINOR-01` (3 mutation gaps: `bool` in `_require_exact_int`, `sample_index=UINT64_MAX+1`, `-1.0e9` sentinel) | Confirmed | Bổ sung trực tiếp trong `validate_diagnostic` tests |
| `R1 MINOR-02` (post-edit CTest timestamp & `BUILD_TESTING=OFF` install manifest) | Confirmed | Re-run Command `C` sau lần sửa cuối + chạy `cmake --install` cho `cs03-g23-nopy-off` → `cs03-nopy-install-check` (`5/5` schemas + `install_manifest.txt`) |
| `R2 MAJOR-01` (`PASS` vẫn lọt 11/16 mã rejection từ `BurstPreflightPipeline.cpp`) | Confirmed | Mở rộng `KNOWN_FAILURE_DIAGNOSTIC_CODES` (đủ 30 mã producer/spec) + `FAILURE_CODE_TOKENS` substring guard + regression loop 30 mã |
| `R2 MAJOR-02` (diagnostic reject chấp nhận mâu thuẫn §2.4.5 checks bắt buộc) | Confirmed | Siết `CLAMP`/`REJECT` → `shield=="FAIL"`, `violation_code==5` → `singularity=="FAIL"` & `shield=="FAIL"`, và bảng `code_fail_checks` + regression tests |
| `R2 MAJOR-03` (`SCENE_PARSE_ERROR`/`SCENE_STALE` chấp nhận `CHECKED_PREFIX` với `min_clearance_mm` bịa) | Confirmed | Nhóm vào `UNCOMPUTED_COLLISION_VERDICTS` bắt buộc `NOT_COMPUTED`, `mc is None`, `checks.collision != "PASS"` + regression tests |

## Verification Matrix (Worktree + Post-Merge Root `repo-contracts main @ bd52f58`)
- **Worktree final verification (`task-252`, sau vá R2 MAJORs):** MSVC Release `0W/0E`, **`5/5` CTest PASS** (`3.94 s`), **`55/55` Python PASS** (`3.558 s`, `skipped=0`), **`55/55` Relocated Prefix Python PASS** (`3.155 s`, `skipped=0`).
- **Consumer & Isolation Matrix (`task-221`, `task-236`):**
  - Relocated install (`debug_output/AI-TEACH-01/cs03-install-check`): đúng `5/5` `.schema.json`, `0` path leaks.
  - Consumer positive (`ROBOTCONTRACTS_FIND_VERSION=0.1` & `0.1.1`): **`2/2` PASS** mỗi phiên bản.
  - Consumer negative (`0.0.9`, `0.1.2`, `0.2`): **`3/3` REJECT** (`exit=1`, `SameMinorVersion` giữ nguyên).
  - Standalone `BUILD_TESTING=ON` không có Python: **FAIL configure** (`exit=1`, fail-closed).
  - Standalone `BUILD_TESTING=OFF` không có Python: **PASS configure/install** (`cs03-nopy-install-check` có đủ `5/5` schemas + `install_manifest.txt`).
  - Embedded `add_subdirectory` không có Python: **PASS configure** + đúng **`4/4` ABI CTest** (không kéo Python vào sibling repos).
- **Post-Merge Root Verification (`task-258`, `repo-contracts main @ bd52f58`):**
  - `cmake --build repo-contracts/build --config Release --parallel 4`: `0W/0E`
  - `ctest --test-dir repo-contracts/build -C Release --timeout 60`: **`5/5 PASS`** (`4.00 s`; `test_teaching_schemas` `3.89 s`)
  - `python -B repo-contracts/tests/test_teaching_schemas.py`: **`55/55 PASS`** (`3.323 s`, `skipped=0`)
  - Root relocated install (`debug_output/AI-TEACH-01/cs03-root-install-check`): **`5/5` schemas**, `55/55 PASS` (`3.091 s`, `skipped=0`)
  - `./scripts/gate_local.sh --strict`: **`LOCAL_GATE: PASS (9/9)`** (`repo-contracts 5/5 [3.78 s] + repo-core-kernel 43/43 [25.84 s] + repo-hardware 8/8 [2.94 s]`)
  - `9/9` root code repos `dirty = 0`; `0` sửa RT/VLA ABI, 4 native ABI tests, `cmake/robotcontracts-config.cmake.in`, 8 sibling repos, 9 protected files; `0` push remote.
  - Giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.
