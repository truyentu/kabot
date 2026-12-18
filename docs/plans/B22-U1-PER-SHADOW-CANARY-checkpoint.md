# Checkpoint: B22-U1-PER-SHADOW-CANARY

- **Trạng thái:** `MERGED_LOCAL_CONSOLIDATED_MAIN_DUAL_REVIEW_PASS` (đã qua vòng vá Round-1 `fix2` + hậu kiểm độc lập `b22/per-shadow-canary-fix3`, hợp nhất `--no-ff` vào `repo-perception-ai main @ 18544f2d` và vượt Round-2 dual read-only review `5212e773` & `007db1e3` với `0 BLOCKER / 0 MAJOR`; giữ nguyên không chạm trong đợt `fix4`)
- **Last updated:** `2026-12-03`
- **Batch:** `B22-VISION-VLA-TWO-TIER-AUTONOMY-V4` | **Risk Tier:** `R2`
- **Repo / Branches / Commits:**
  - `b22/per-shadow-canary` @ `3f9337bf22b56c2ccb5c30dd5b63b63e5ddb3cc4` (parent `fbda89d610c77ef3a0d78088538301c7ea5f60fe`) → `--no-ff` `e498dc1a`
  - `b22/per-shadow-canary-fix1` @ `1fccbf1234d18121cab9df6a41a636d05a8ca0f1` (`PROD_DIFF = 45 <= 800`) → `--no-ff` `a11aa45c`
  - `b22/per-shadow-canary-fix2` @ `6aa76edcc910b8d5adc9ecda8464a5229e59913c` (`PROD_DIFF = 30 <= 800`) → `--no-ff` `31abf532`
  - `b22/per-shadow-canary-fix3` @ **`90b65aa615ee07a1c899644d8ca64a7246301cad`** (`PROD_DIFF = 91 <= 800`) → `--no-ff` `main` @ **`18544f2d6aaccfabb99199673446487743967723`** (`dirty=0`)
- **Worktrees preserved:** `u1-per-shadow-canary-wt`, `u1-per-shadow-canary-fix1-wt`, `u1-per-shadow-canary-fix2-wt`, `u1-per-shadow-canary-fix3-wt` under `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/`.

## 1. Diff & Line-Count Fence
- `U1 orig PROD_DIFF = 541 <= 800` (verified `git diff --numstat fbda89d6..3f9337bf -- include/ src/`), `FIX1 PROD_DIFF = 45 <= 800`, `FIX2 PROD_DIFF = 30 <= 800`, `FIX3 PROD_DIFF = 91 <= 800`, `0` sửa `CMakeLists.txt`, `0` sửa test cũ; exact line counts on `main @ 18544f2d`:
  - `include/robotperception/contracts/PerceptionContracts.hpp` (`86 < 100`)
  - `include/robotperception/policy/PerceptionDaemonHost.hpp` (`70 < 100`)
  - `include/robotperception/policy/ShadowCanaryRunner.hpp` (`94 < 100`)
  - `src/pose_est/PlanarFilletSeamExtractor.cpp` (`238 <= 500`)
  - `src/laser/LaserSeamTracker.cpp` (`386 <= 500`)
  - `src/policy/PerceptionDaemonHost.cpp` (`496 <= 500`)
  - `src/policy/ShadowCanaryRunner.cpp` (`372 <= 500`)
  - Tests mới: `tests/test_shadow_canary_runner.cpp`, `tests/test_shadow_canary_d9_flywheel.py`
- **Round-1 Dual-Review Fix2 (`6aa76edc`):** khởi chạy `shadow_runner_.Start(cfg_.data_dir)` trước `WriteReadyStaged`/`signal_init(OK)` kèm rollback `Stop(0u)` khi lỗi khởi tạo (`Code MAJOR-10`); trả `true` cho `AppendD9CadRecord` khi `cfg_.data_dir.empty()` (`Code MINOR-12`); lọc epoch/disabled dưới `d9_mtx_` trước khi tăng `timeouts_`/`failures_` (`Code MINOR-13`).
- **Skeptical Review Fix3 (`90b65aa6`):** bọc toàn bộ `BuildShadowD9Json`/`.dump(...)`/`lock_guard`/`WriteD9LineLocked` trong `ExecutePose6D` & `ExecuteSeam` bằng `try/catch (...)` để triệt tiêu nguy cơ `std::terminate()` do ngoại lệ thoát khỏi hàm `noexcept` trong worker Canary (ví dụ chuỗi `model_id`/đầu vào không hợp lệ UTF-8 làm `nlohmann::json::dump()` ném `type_error.316`), cộng rollback `running_.store(false)` nếu `std::thread` ném lỗi trong `Start()`; bổ sung regression non-UTF-8 + đường dẫn D9 không ghi được vào `tests/test_shadow_canary_runner.cpp`.

## 2. Verification Evidence (on consolidated `main @ 18544f2d`)
- Visual Studio 17 2022 / MSVC Release `/W4 /WX`: `0W/0E`.
- `ctest --test-dir build -C Release --output-on-failure`: **`9/9` PASS** (`5.07 s`), gồm `test_shadow_canary_runner` (timeout/crash/NaN/non-UTF-8/unwritable-D9 isolation & startup ordering).
- `python -m pytest tests -v`: **`19/19` PASS** (`14.69 s`, 18 test cũ + `test_shadow_canary_d9_flywheel.py`).
- Review status: Đã đóng trọn các phát hiện Round-1 (`6aa76edc`) và hậu kiểm độc lập `fix3` (`90b65aa6`); đã vượt Round-2 dual read-only review (`5212e773` & `007db1e3`) với **`0 BLOCKER / 0 MAJOR`** trên `18544f2d` (giữ nguyên nguyên vẹn trong đợt `fix4`).
