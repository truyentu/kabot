# Plan: E5-U3-APP-CALIB-COLLISION — TCP 4-Point / Base 3-Point Calibration (`F027`–`F029`) & Offline Collision Preflight (`M-PLAN`, `F054`/`F061`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B9 (`E5-PERCEPTION-WORLD-B9-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-24

## Scope & Governance
- **Task ID:** `E5-U3-APP-CALIB-COLLISION` (Unit 3/5 của Batch B9 `E5-PERCEPTION-WORLD-B9-V4`)
- **Risk:** `R3` (giải hiệu chuẩn hình học TCP/Workpiece và kiểm tra tiền khả thi va chạm hình nang `Capsule` vs mặt bàn / hộp bao OBB trước khi cấp quỹ đạo xuống `SafetyShield`; bắt buộc đủ 4 nhóm test safety R3, `./scripts/gate_local.sh --strict` PASS, zero-leak audit PASS, dual review PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent `33e9d86f94278ce4ea5412ccafc998aa580b256d` (`e4/app-weld-daemon-ipc`) → nhánh `e5/app-calib-collision` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u3-app-calib-wt/repo-controller-app` (`local_commit: true`, `0` sửa `CMakeLists.txt`, `0` xóa file).
- **Files Allowed (5 files mới, tổng diff <= 800 dòng, public header < 100 dòng):**
  1. `include/robotcontroller/planning/FrameCalibrationSolver.hpp` *(< 100 dòng)*
  2. `src/planning/FrameCalibrationSolver.cpp` *(< 340 dòng)*
  3. `include/robotcontroller/planning/CollisionPreflightChecker.hpp` *(< 100 dòng)*
  4. `src/planning/CollisionPreflightChecker.cpp` *(< 340 dòng)*
  5. `tests/test_calib_and_collision.cpp` *(< 300 dòng, auto-discovered)*
- **Scope OUT:** Không thay thế hay nới lỏng `SafetyShield` (`F054`); không tự động ghi đè `SafetyConfig::tcp_xyz_mm` đang chạy khi chưa có cấu hình chứng nhận; không sửa `CMakeLists.txt`, 9 file niêm phong hay 6 repo gốc.

## Verification Plan
1. TDD Red → Green trên `tests/test_calib_and_collision.cpp` phủ đủ 4 nhóm R3:
   - **Unit:** TCP 4-point+ SVD pivot solver khôi phục `tcp_xyz_mm` chính xác `< 0.05 mm` và từ chối tư thế song song/suy biến hoặc residual vượt ngưỡng; Base/Workpiece 3-point (`origin`, `+X`, `+XY`) sinh $SE(3)$ bàn tay phải $\det(R)=+1$, lưu staged append-only `frame_registry_rev_NNNNNN.json` (`0` xóa file); `CollisionPreflightChecker` chặn tư thế đâm mặt bàn / đâm OBB `fixture` / tự va chạm khâu không kề / `WorldSnapshot` hết hạn (`SCENE_STALE`).
   - **Property, Fuzz & Timing:** 1.000 cấu hình ngẫu nhiên + 1.000 mẫu nhiễu/NaN/Inf + đo latency kiểm tra quỹ đạo 16-substep (`p50`/`p99`).
2. Clean build `--clean-first` `/W4 /WX`, `13/13` CTest PASS, zero-leak audit PASS, `./scripts/gate_local.sh --strict` PASS, dual review PASS trước local commit.
