# E2-U1-CMAKE-DATA checkpoint — CMake SDK `0.2.0` Consumer Skeleton & Non-RT Data-Plane JSONL Foundation

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B5 (`E2-APP-B5-V4`: `E2-U1-CMAKE-DATA` → `E2-U2-MOTION-JOG` → `E2-U3-JOB-LIFECYCLE` → `E2-U4-ZMQ-IPC`), `local_commit: true`.
- **Risk:** `R2` (CMake SDK consumer boundary + `M-DATA` JSONL/audit event foundation).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E2-APP-B5-V4/u1-cmake-data-wt/repo-controller-app`, nhánh `e2/app-cmake-data`.
- **Parent commit:** `6729ff3b9af4fd23b50321357159ffbecd4cbb0a` (`main`).
- **Local commit:** `d2562045a1961cc6ac4fe9cf88db780e0fd80565` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `robotcore_kernel 0.2.0` @ `77a145a54b238fb17fd59f9ffd11dac9402d9b0c`.

## Files & Diff Summary (4 files, +800/-0 = 800 lines <= 800, 0 xóa file)
1. `CMakeLists.txt` *(56 dòng)*: `robotcore_controller` (`STATIC`, C++17, `/W4 /WX /utf-8`), `find_package` cho relocated `robotcontracts 0.1`, `robotcore_kernel 0.2`, `nlohmann_json`, `cppzmq`, auto-discover `src/*.cpp` và `tests/test_*.cpp`, `0` đường dẫn tương đối sang repo khác.
2. `include/robotcontroller/dataplane/SessionEventLogger.hpp` *(95 dòng < 100)*: khai báo `MonotonicClockFn`, `LogStatus`, `SessionConfig`, `OperatorEvent` (D7), `UiEvent` (D8), `SafetyEventRecord` (D10), `RetentionPolicy`, `SessionSummary`, `SessionEventLogger` (ẩn `nlohmann/json.hpp` vào `.cpp`).
3. `src/dataplane/SessionEventLogger.cpp` *(420 dòng < 500)*: ghi `meta.json` (`session/1.0` + `wall_clock_offset_ns`), `summary.json` (`summary/1.0`), `operator_events.jsonl`, `ui_events.jsonl`, `safety_events.jsonl` + `critical_safety.jsonl` bất biến; serialize với `error_handler_t::replace` trước khi mở stream; đọc kiểu JSON nghiêm ngặt không dùng `j.value()`; chặn trùng `session_id` và bảo toàn 100% safety logs trong `ApplyRetention` (`0` xóa/ghi đè file).
4. `tests/test_dataplane_jsonl.cpp` *(229 dòng < 500)*: kiểm chứng round-trip D7/D8/D10 + `meta.json`/`summary.json`/`retention_manifest.jsonl`, monotonic timestamp, `NaN`/`±Inf`, invalid UTF-8, 5 ca JSON sai kiểu/overflow `uint16_t`, IO failure fail-closed, idempotent retention, collision guard và path-traversal `meta.json`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u1_clean_build.log`, `u1_ctest.log`):** `--clean-first` 0 warning / 0 error; `test_dataplane_jsonl` **1/1 CTest (4/4 GTest) PASS**.
- **Strict Local Gate (`u1_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS).
- **Zero-Leak Audit (`u1_checks.json`):** **`0` path leaks** trên **57 files** (`CMakeCache.txt`, `*.vcxproj`, `*.tlog`, relocated `.cmake`).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/2`); `brand-code-reviewer` FAIL (`1 BLOCKER / 3 MAJOR / 1 MINOR`).
  - Sau khi khắc phục triệt để toàn bộ findings và re-verify:
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits
- Giữ nguyên `PENDING_LINUX_HW`, `0` chạy phần cứng thật.
