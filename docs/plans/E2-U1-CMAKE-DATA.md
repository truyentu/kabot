# Plan: E2-U1-CMAKE-DATA — CMake SDK `0.2.0` Consumer Skeleton & Non-RT Data-Plane JSONL Foundation

Trạng thái: APPROVED_IN_EXECUTION — Batch B5 (`E2-APP-B5-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E2-U1-CMAKE-DATA` (Unit 1/4 của Batch B5 `E2-APP-B5-V4`)
- **Risk:** `R2` (cấu hình CMake tiêu thụ SDK nhị phân đã di dời + nền tảng lưu trữ `M-DATA` JSONL/audit safety events; bắt buộc `./scripts/gate_local.sh --strict`, kiểm kê zero-leak không chạm source core, và soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` trước local commit).
- **Base & SDK Baseline:**
  - `repo-controller-app` base: `6729ff3b9af4fd23b50321357159ffbecd4cbb0a` (`main`)
  - Installed relocated SDKs (read-only producers): `robotcontracts 0.1.0` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `robotcore_kernel 0.2.0` @ `77a145a54b238fb17fd59f9ffd11dac9402d9b0c`
- **Isolated Worktree / Branch:** `debug_output/E2-APP-B5-V4/u1-cmake-data-wt/repo-controller-app`, nhánh `e2/app-cmake-data` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (4 files trên `repo-controller-app`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `CMakeLists.txt` *(mới: `robotcore_controller` C++17 `/W4 /WX /utf-8`, `find_package` cho relocated `robotcontracts 0.1`, `robotcore_kernel 0.2`, `nlohmann_json`, `cppzmq`, `GTest`, auto-discover `src/**/*.cpp` và `tests/test_*.cpp`, `0` đường dẫn tương đối sang repo khác)*
  2. `include/robotcontroller/dataplane/SessionEventLogger.hpp` *(mới, < 100 dòng)*
  3. `src/dataplane/SessionEventLogger.cpp` *(mới, < 500 dòng)*
  4. `tests/test_dataplane_jsonl.cpp` *(mới, < 500 dòng)*

## Design & Invariants (`DATA_MODEL.md`, `M1_ACCEPTANCE` E4/E6, `F055`/`F069`/`F071`–`F073`)
1. **No-Core Physical Isolation:** Worktree `u1-cmake-data-wt/repo-controller-app` đặt độc lập không có thư mục anh em `repo-core-kernel`/`repo-contracts`/`repo-hardware`; CMake chỉ nhận `sdk-core-relocated` và `sdk-contracts-relocated` qua `CMAKE_PREFIX_PATH` (sau khi đã `Move-Item` từ `*-orig` để xóa dấu vết prefix gốc mà không xóa file).
2. **Monotonic Time Base:** Mọi bản ghi D7 (`operator_events.jsonl`), D8 (`ui_events.jsonl`), D10 (`safety_events.jsonl` & `critical_safety.jsonl`) bắt buộc gắn `ts_ns` (`uint64_t` `CLOCK_MONOTONIC` / injectable clock); từ chối fail-closed `NON_MONOTONIC_TIMESTAMP` nếu timestamp lùi trong cùng phiên; lưu 1 lần `wall_clock_offset_ns` trong `meta.json` (`session/1.0`).
3. **Immutable Safety Audit & Zero-Delete Retention:**
   - Mọi `SafetyEventRecord` đều được ghi đồng thời vào `<data_root>/critical_safety.jsonl` (xuyên phiên) và `<session_dir>/safety_events.jsonl` (nếu phiên đang mở), flush ngay và trả `IO_ERROR` nếu stream lỗi (không nuốt lỗi âm thầm).
   - `ApplyRetention()` chỉ di chuyển (`std::filesystem::rename`, **0 xóa file**) các log không phải safety (`operator_events.jsonl`, `ui_events.jsonl`) của phiên cũ sang `cold_archive/<session_id>/` kèm `retention_manifest.jsonl`, bảo toàn nguyên vẹn 100% `safety_events.jsonl` và `critical_safety.jsonl` tại chỗ mãi mãi.
   - Chặn path traversal trong `session_id` (`..`, `/`, `\`, ký tự ngoài `[A-Za-z0-9_-]`).

## Verification Plan
1. TDD Red → Green trên `test_dataplane_jsonl` (round-trip JSONL D7/D8/D10, schema `meta.json`/`summary.json`, monotonic rejection, path-traversal rejection, IO failure fail-closed, negative retention test chứng minh safety events không bao giờ bị di dời/xóa).
2. Clean rebuild `--clean-first` trên VS 17 2022 `x64` `Release` (`/W4 /WX /utf-8`) + `ctest -C Release --output-on-failure --no-tests=error`.
3. Quét zero-leak trên `CMakeCache.txt`, `*.vcxproj`, `**/*.tlog` (`0` tham chiếu `repo-core-kernel`/`repo-contracts`/`repo-hardware`/`gate-workspace`/`-orig`).
4. Chạy `./scripts/gate_local.sh --strict` qua Git Bash (`9/9` checksums, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS) + soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` trước khi local commit trên `e2/app-cmake-data`.
