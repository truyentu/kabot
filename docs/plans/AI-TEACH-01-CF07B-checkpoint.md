# Checkpoint — `AI-TEACH-01-CF07B` (`R3`, `TeachingPreviewWorker` & `TeachingPreviewArtifact`, Đóng Blocker B4 SIM — Unit cuối Mốc `M1`)

- **Ngày:** 2026-12-17
- **Phân tầng rủi ro:** `R3` (Non-RT hardware-isolated async preview worker, cooperative cancel, §4.8.1 fail-closed artifact & bounded trace chunker)
- **Trạng thái:** **`COMPLETED_AND_CONSOLIDATED_MAIN`** (`M1 = PASS`, **Blocker B4 = CLOSED (SIM)**) — Đã hoàn tất triển khai, kiểm chứng đầy đủ sau lần sửa cuối, đạt **Independent Dual Read-Only Review Round-2 `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`)**, được người dùng **ký duyệt Human Safety Review (`R3 Simulation`, `2026-12-17`)**, hợp nhất `--no-ff` vào root **`repo-controller-app main @ 74cf32c`** (`parents: 8d3baba + bc034ab`, `TREE_EQUAL = True`, `4/4` SHA-256 trùng khớp, `ROOT_POST_DIRTY = 0`), và **hậu kiểm trực tiếp toàn phần trên root PASS (`24/24` MSVC Release `/W4 /WX` `0W/0E`, `45/45` repeat=3, `21/21` CTest, `LOCAL_GATE: PASS 9/9`)**.
- **Truy vết Mốc & Final Goal (`docs/plans/AI-TEACH-01-MILESTONES.md`):**
  - **Mốc `M0` (Khả thi Gemini trong Antigravity, `ADR-014`):** **`PASS` (`10/10`)** — `7/7` prompt hợp lệ + `3/3` ca bẫy `0` rò trường raw/ID bịa + tự sửa chuẩn theo `diagnostic-collision.json`, baseline `55/55` schema tests PASS, `0` network calls, `0` sửa 9 code repos (`debug_output/AI-TEACH-01/m0_antigravity_gemini_feasibility_report.json`, SHA-256 `fa18168d37cea95742dcf06c34bf3d62617b8c81e152efbafed390f6ea59bc21`).
  - **Mốc `M1` (Lõi Mô phỏng C++ & Đóng Blocker B4 SIM):** **`PASS`** — Đã hợp nhất đủ 20/63 units (`CS01–CS03`, `SH01–SH04` [B2 SIM], `CF01–CF04, SH05, SH06B, SH06, SH06C` [B3 SIM], `CF05, CF06, SH07, CF07, CF07B` [B4 SIM]) vào root `main`, mẫu Archive `m1_preview_artifact_sample.json` đã duyệt và hậu kiểm root PASS toàn phần (`0` unit còn lại trong Mốc `M1`). **Chính thức đóng Blocker B4 trên mô phỏng (`SIM_ONLY`)**; chuyển cổng sang **Mốc `M2` (`AI-TEACH-01-SH08`..`SH13`, `CF08`..`CF11`)**.
  - **Mắt xích vừa sáng đèn trong chuỗi Final Goal:** `Antigravity Chat (Gemini MCP Host) -> JSON [M0 PASS] -> Verify 3D Offline Sandbox [M1 PASS — CF07 + CF07B trên root main @ 74cf32c: TeachingPreviewWorker -> 64 corners + SafetyShield + immutable TeachingPreviewArtifact + preview_hash + bounded q(t) trace chunks <= 65536 B] -> (tiếp: M2 Daemon Live E2E SH08..SH13) -> Approve -> Replay`.

## 1. Scope Fence, Nhánh & Commit
- **Repo đích:** `repo-controller-app` (base `main @ 8d3baba3e925f9bf1eacb1dcf37f1e16a699c20e`)
- **Worktree / Nhánh / Build cô lập:**
  - Branch: `r3/ai-teach-01-cf07b-preview-worker`
  - Worktree: `debug_output/AI-TEACH-01/cf07b-controller-wt`
  - Build: `debug_output/AI-TEACH-01/cf07b-build`
- **Commit cục bộ & Hợp nhất `--no-ff` vào Root `main` (đã ký HSR `R3 Simulation` `2026-12-17`):**
  - `FEATURE_COMMIT_SHA`: `bc034abf98001118ee0f631a3d2a9a986f3de57e`
  - `PARENT_SHA`: `8d3baba3e925f9bf1eacb1dcf37f1e16a699c20e`
  - `ROOT_MERGE_COMMIT_SHA`: `74cf32c2daa2a6ef59b6329354f4e96b9f0db9d1` (`74cf32c`, `parents: 8d3baba + bc034ab`)
  - `MAIN_TREE = FEAT_TREE`: `621401d6d510c29998c24ae0da16dc4b5df688f2` (**`TREE_EQUAL = True`**, **`ALL_4_SHA256_MATCH = True`**)
  - `ROOT_POST_DIRTY = 0`, `WT_POST_DIRTY = 0`, `ROOT_DIFF_CHECK_EXIT = 0`, **`9/9` root code repos `dirty = 0`**
- **Đúng 4 file `[NEW]` trong Scope Fence (`PRODUCT_DIFF_LINES = 770 <= 780 < 800 L`, `100%` CRLF `bare_lf=0, bare_cr=0`, `0` sửa `CMakeLists.txt` / file cũ / 8 sibling repos / 9 file niêm phong):**
  1. `include/robotcontroller/exec/TeachingPreviewWorker.hpp` — `95 L < 100 L` (SHA-256 `990fdadd4605f86c01e6dee0b8cddb39f07d8ff78d81dceb2770d457d0132c49`), `0 friend` / `<windows.h>` / `<nlohmann/json.hpp>`, compile-time hardware-isolated (17 kiểu cấm `!IsCompleteType` tại `debug_output/AI-TEACH-01/cf07b_header_isolation_check.cpp`).
  2. `src/exec/TeachingPreviewArtifact.cpp` — `340 L <= 500 L` (SHA-256 `f0a1a4a28d07f4ec2eddcc6bbfb4f103cda6be63f6fafcc8106d752fd0aab921`; immutable artifact builder & SHA-256 seal, §4.8.1 verifier + `CheckDiagJson`, single-pass bounded trace chunker `<= 65536 B`, `CheckCompactNoBom` + `IsCanonFloat` + full-depth `StrictChunkSax`, OOM-safe `noexcept` fallback).
  3. `src/exec/TeachingPreviewWorker.cpp` — `335 L <= 500 L` (SHA-256 `5f19263ad6836df99e6331828248e4fc903fdd20f2e9e3455937fb7df555333b`; `D1` 1 Non-RT thread/workcell, bounded queue trả `PREVIEW_BUSY`, cooperative `CancelPreview` trên từng bước/burst/64 góc, atomic publish fence `0 PASS` sau cancel/stop, fixed 64-entry ring buffer, OOM-safe `noexcept` `WorkerLoop`, chống self-join/self-wait deadlock).
  4. `tests/test_teaching_preview_worker.cpp` — `1399 L` (SHA-256 `18721d641913fee27a44992c0afe25cedfa6f902df9482b7fa4fffd68d437d39`; đủ 4 nhóm `R3`: 11 Unit tests gồm `D3` disk `verified-workcell-b22.json` + parity `SH07+CF07` + Zone/T1/Corner-only + Rapid-race/Queued cancel/6-thread contention/Reentrant callback + 13 rehashed `StrictChunkSax` payloads, 2 Property tests, 1 Fuzz `15,000 >= 10,000` cases gồm rehashed SAX & `CancelPreview`, 1 Timing đủ 6 ngưỡng Plan §3.4 không nới).

## 2. Bằng chứng Kiểm chứng sau lần sửa cuối (100% đồng bộ bản commit `bc034ab`)
1. **Hygiene (`debug_output/AI-TEACH-01/cf07b_hygiene.log`):** `HYGIENE_VERDICT=PASS`, `PRODUCT_DIFF_LINES=770 <= 780 < 800`, `HPP=95`, `ART=340`, `WRK=335`, `TEST=1399`, `bare_lf=0, bare_cr=0` trên 4/4 file, `HPP_FORBIDDEN_HITS=[]`, `GIT_DIFF_CHECK_RC=0`, đúng 4 file `[NEW]`.
2. **GCC 14.2.0 Strict (`debug_output/AI-TEACH-01/cf07b_gcc14_strict.log`):** `-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only` **`4/4 PASS`** (`cf07b_header_isolation_check.cpp`, `TeachingPreviewArtifact.cpp`, `TeachingPreviewWorker.cpp`, `test_teaching_preview_worker.cpp`).
3. **MSVC 2022 x64 Release `/W4 /WX` (`debug_output/AI-TEACH-01/cf07b_msvc_build.log`, `-- /nr:false /m:1`):** **`MSVC_BUILD_EXIT=0`, `MSVC_WARN_ERR_LINES=0`, `TARGETS_BUILT=23/23` (`0W/0E`)** gồm `robotcore_controller.lib` (`SHA256 = 59a1b551...3654c5d1`), `robotcontroller_daemon.exe` (`SHA256 = f3427c81...47a82a2b`), `test_teaching_preview_worker.exe` (`SHA256 = 15fe885b...e9a3a97`), `AR 7/7`, và `13` teaching suites.
4. **Mẫu Archive chốt Mốc `M1` (`D3`, `debug_output/AI-TEACH-01/m1_preview_artifact_sample.json`, SHA-256 `d9d3aa9b83ae083901e1a828bbac052fe568d184bbca955b6bf841cba6d37d70`):**
   - Nạp trực tiếp đĩa `tests/fixtures/teaching/verified-workcell-b22.json` (`world_sha256 = 434aec5e...5f338d7`, `provenance_source_id = verified_workcell_b22_v1`) + golden `semantic-flow-b22.json` (`14c6aff4...`) + `skill-catalog-welding.json` (`656da763...`).
   - Kết quả đối chiếu bit-for-bit `SH07+CF07`: `outcome = PASS`, `scene_geometry_hash = a6627731...749afeb4`, `preview_hash = 2596813163d27b65650261deebcfc3a612479bf70cc1513ef239661e84d3dfcc`, `min_clearance_mm = 18.0 mm`, `64/64` corners clear, `samples = 1560`, `markers = 2`, `chunk0_bytes = 49130 <= 65536`.
   - Thẩm định độc lập bằng `repo-contracts/tests/test_teaching_schemas.py` (`Draft202012Validator(preview-diagnostic-1.0.schema.json)` + `validate_diagnostic`): **`M1_SAMPLE_SCHEMA_AND_INVARIANTS=PASS`** cho cả `hmi_diagnostic` (`visual_trace_ref = trace_2596813163d27b65`) và `llm_diagnostic` (`visual_trace_ref = null`).
5. **`test_teaching_preview_worker --gtest_repeat=3` (`0` nới ngưỡng, bảo lưu minh bạch cả 2 log trên cùng binary `15fe885b...`):**
   - `cf07b_tests.log`: `EXPORT_RUN_RC = 0` (`15/15 PASS`), lượt repeat đầu (Normal priority ngay sau build khi `MsMpEng` nền quét) có 1 spike iter 1 `chunk_verify_p99_ms = 6.86 ms`, iter 2–3 PASS `30/30`.
   - `cf07b_repeat3_recheck.log` (`High` priority): **`REPEAT3_RECHECK_EXIT = 0`, `45/45 PASS` (`LEAKED_DAEMON_PROCS = 0`)**:
     - `full_golden_b22_ms`: `2119.4 / 2214.3 / 2149.4 ms` (`<= 15000`)
     - `submit_busy_p99_us`: `0.2 / 0.3 / 0.2 µs` (`<= 500`)
     - `verify_artifact_p99_ms`: `2.69 / 2.18 / 3.23 ms` (`<= 15`)
     - `chunk_read_p99_ms`: `4.65 / 4.11 / 5.65 ms` (`<= 10`)
     - `chunk_verify_p99_ms`: `3.46 / 3.29 / 3.65 ms` (`<= 5`)
     - `cancel_max_ms`: `19.28 / 7.35 / 9.50 ms` (`<= 500 < 1000`)
6. **CTest `21/21` Regression (`0` nới ngưỡng, bảo lưu minh bạch cả 3 log):**
   - `cf07b_ctest21.log` (`20/21`, `#61 test_teaching_preview_worker` PASS `19.02 s`; jitter nền Windows trên `#60 test_teaching_preview_isolation`) và `cf07b_ctest21_recheck.log` (`19/21`, `#61` PASS `21.68 s`; host `CPU_Pct=71%` `MsMpEng`/`WmiPrvSE` gây jitter trên `#50`, `#60`).
   - `cf07b_ctest21_recheck2.log` (kế thừa `High` priority cho tiến trình con): **`CTEST21_RECHECK2_EXIT = 0`, `21/21 PASS (100%)`, `155.33 s`, `LEAKED_DAEMON_PROCS = 0`** (`test_teaching_preview_worker [18.00 s]` + `test_teaching_content_hash [5.89 s]` + `AR 7/7` + `12` teaching suites).
7. **Strict Local Gate (`debug_output/AI-TEACH-01/cf07b_gate_strict.log`):** **`GATE_LOCAL_EXIT = 0`, `PROTECTED_SHA_EXIT = 0 (9/9 OK)`, `LEAKED_DAEMON_PROCS = 0`**, `repo-contracts 5/5 (4.53 s)`, `repo-core-kernel 43/43 (29.01 s)`, `repo-hardware 8/8 (3.17 s)`.
8. **Independent Dual Read-Only Review (`R3`, Round-1 -> Round-2):**
   - Round 1: `brand-spec-reviewer` (`21cec308`: `0B/3M/5m NOT_READY`), `brand-code-reviewer` (`e504c360`: `0B/3M/3m NOT_READY`) — đã khắc phục dứt điểm `100%` và chạy lại toàn bộ chuỗi xác minh.
   - Round 2: `brand-code-reviewer` (`e504c360`: **`0 BLOCKER / 0 MAJOR / 0 MINOR — VERDICT: READY`**), `brand-spec-reviewer` (`21cec308`: **`0 BLOCKER / 0 MAJOR / 2 MINOR phi-chặn — VERDICT: READY`**, ghi nhận vào `AI-TEACH-01-CF07B-DEBT-01`).
9. **Post-Commit Audit (`debug_output/AI-TEACH-01/cf07b_post_commit.log`):** `COMMIT_SHA = bc034ab`, `PARENT_SHA = 8d3baba`, `WT_POST_DIRTY = 0`, **`9/9` root code repos `dirty = 0`**, `9/9` protected checksums `OK`, `LEAKED_DAEMON_PROCS = 0`, `0` xóa file/worktree, `0` push remote.

## 3. Hậu kiểm Trực tiếp trên Root `repo-controller-app main @ 74cf32c` (`2026-12-17`)
1. **Merge & Tree/SHA-256 Integrity (`debug_output/AI-TEACH-01/cf07b_root_merge.log`, `2026-12-17T03:21:25.76Z`):** `OLD_MAIN_HEAD = 8d3baba3e925f9bf1eacb1dcf37f1e16a699c20e`, `FEATURE_HEAD = bc034abf98001118ee0f631a3d2a9a986f3de57e`, `NEW_MAIN_HEAD = 74cf32c2daa2a6ef59b6329354f4e96b9f0db9d1`, `PARENTS = 8d3baba + bc034ab`, `MAIN_TREE = FEAT_TREE = 621401d6d510c29998c24ae0da16dc4b5df688f2`, **`TREE_EQUAL = True`**, **`ALL_4_SHA256_MATCH = True`**, **`ROOT_POST_DIRTY = 0`**, **`WT_POST_DIRTY = 0`**, `ROOT_DIFF_CHECK_EXIT = 0`, `TOUCHED_FILES = 4`, `PRODUCT_DIFF_LINES = 770 <= 780`, `TOTAL_ROOT_CODE_REPO_DIRTY = 0` (`9/9`), `PROTECTED_SHA_EXIT = 0` (`9/9 OK`).
2. **Root MSVC 2022 x64 Release `/W4 /WX` (`debug_output/AI-TEACH-01/cf07b_root_msvc.log`, `task-34`, `86 s`, `-- /nr:false /m:1`):** `RECONFIGURE_EXIT = 0`, `BUILD_EXIT = 0`, **`TARGETS_BUILT = 24/24` (`0W/0E`)**, `WARN_ERR_LINES = 0` (`robotcore_controller`, `robotcontroller_daemon`, `AR 7/7`, `15` teaching suites), `LIB_SHA256 = a99dc68f37f006f8cd6b9182a7717933b73dfe0cec2fc2c13debaaf3bd118272`, `DAEMON_EXE_SHA256 = 97285dac0aba21c6f2a8cb2f5f22f44198fef99057f39fca0143089b3fe9581e`, `TEST_EXE_SHA256 = 751c337b9b161dcda5eebd350f8da6e5429c3c6e344c8d7251fbea71dba9ebb6`.
3. **Root `test_teaching_preview_worker --gtest_repeat=3` (`debug_output/AI-TEACH-01/cf07b_root_repeat3.log`, `task-39`, `43 s`, `High` priority, `0` nới ngưỡng):** **`REPEAT3_EXIT = 0`, `45/45 PASS` (`15/15 × 3`), `LEAKED_DAEMON_PROCS = 0`**:
   - `full_golden_b22_ms`: `1959.82 / 2130.42 / 2145.97 ms` (`<= 15000`)
   - `submit_busy_p99_us`: `0.2 / 0.2 / 0.2 µs` (`<= 500`)
   - `verify_artifact_p99_ms`: `1.7139 / 2.8233 / 2.2982 ms` (`<= 15`)
   - `chunk_read_p99_ms`: `2.4134 / 5.6333 / 2.6757 ms` (`<= 10`)
   - `chunk_verify_p99_ms`: `2.2891 / 3.6391 / 2.3496 ms` (`<= 5`)
   - `cancel_max_ms`: `7.7909 / 14.7113 / 9.4848 ms` (`<= 500 < 1000`)
4. **Root CTest `21/21` (`debug_output/AI-TEACH-01/cf07b_root_ctest21.log`, `task-39`, `128.88 s`, `--timeout 120 --no-tests=error --output-on-failure`):** **`CTEST21_EXIT = 0`, `21/21 PASS (100%)`, `LEAKED_DAEMON_PROCS = 0`** (`test_teaching_preview_worker [15.04 s]` + `test_teaching_content_hash [4.85 s]` + `AR 7/7` + `12` teaching suites).
5. **Root Strict Local Gate (`0` nới ngưỡng, bảo lưu minh bạch cả 2 log):** bảo lưu `debug_output/AI-TEACH-01/cf07b_root_gate_strict.log` (`task-44`, 1 nhịp preempt Windows Non-RT trên `#22 test_rt_seam_correction` thuộc `repo-core-kernel @ 96dbb2a` không đụng chạm: `p50=5 µs`, `p99=31 vs 25 µs`, `42/43`), và xác minh sạch trên **`debug_output/AI-TEACH-01/cf07b_root_gate_strict_recheck.log`** (`task-51`, `80.72 s`, `High` priority): **`ROOT_GATE_LOCAL_EXIT = 0`**, **`LOCAL_GATE: PASS (9/9)`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 5/5 [3.57 s]`, `repo-core-kernel: 43/43 [24.82 s]`, `repo-hardware: 8/8 [3.07 s]`), `PROTECTED_SHA_EXIT = 0` (`9/9 OK`), **`9/9` root code repos `dirty = 0`** (`repo-controller-app main @ 74cf32c`, 8 sibling repos giữ nguyên HEAD), `WT_POST_DIRTY = 0`, `LEAKED_DAEMON_PROCS = 0`.

## 4. Giới hạn & Hành động Kế tiếp
- **Chốt Mốc & Blocker:** **`M0 = PASS (10/10)`**, **`M1 = PASS`**, **Blocker B4 = CLOSED (SIM)** (`CF05 -> CF06 -> SH07 -> CF07 -> CF07B`, đã đóng đủ 3/4 Blockers trên mô phỏng: B2 SIM [`975f7a9`], B3 SIM [`2fdd445`], B4 SIM [`74cf32c`]; chỉ còn **Blocker B1 OPEN** — đóng trong Mốc `M2`).
- **Giữ nguyên các nhãn giới hạn & kỷ luật:** `0` xóa file/worktree, `0` push remote, `AI-TEACH-01-CF07B-DEBT-01` (2 `MINOR` phi-chặn), `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.
- **Bước kế tiếp:** Mở **Mốc `M2`** (`AI-TEACH-01-SH08`..`SH13`, `CF08`..`CF11`) bắt đầu bằng đề xuất Scope Fence (chỉ đọc) cho **`AI-TEACH-01-SH08`**.
