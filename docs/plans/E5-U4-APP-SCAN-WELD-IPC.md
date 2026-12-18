# Plan: E5-U4-APP-SCAN-WELD-IPC — `ScanToWeldCoordinator`, Calibration IPC & Crash-Isolated Perception Bridge (`F067`/`F068`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B9 (`E5-PERCEPTION-WORLD-B9-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-24

## Scope & Governance
- **Task ID:** `E5-U4-APP-SCAN-WELD-IPC` (Unit 4/5 của Batch B9 `E5-PERCEPTION-WORLD-B9-V4`)
- **Risk:** `R3` (điều phối Non-RT kết nối có timeout chặt tới `robotperception_daemon`, bắt buộc Operator Review `accept`/`reject` trước khi sinh `weld-job/0.1`, chạy `CollisionPreflightChecker` + `PieperIK` + 16-substep `SafetyShield`, và fallback thủ công an toàn khi perception treo/sập `F068`; bắt buộc đủ 4 nhóm test R3, `./scripts/gate_local.sh --strict` PASS, dual review PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent = HEAD của `E5-U3` → nhánh `e5/app-scan-weld-ipc` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u4-app-scan-ipc-wt/repo-controller-app` (`local_commit: true`, `0` sửa `CMakeLists.txt`, `0` xóa file).
- **Files Allowed (tối đa 7 files theo ngoại lệ hẹp đã duyệt, tổng diff <= 800 dòng, public header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` *(< 100 dòng)*
  2. `src/ipc/ScanToWeldCoordinator.cpp` *(< 380 dòng)*
  3. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(< 100 dòng)*
  4. `src/ipc/IpcDispatcher.cpp` *(< 500 dòng — ủy quyền gọn sang `ScanToWeldCoordinator`)*
  5. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(< 100 dòng)*
  6. `src/ipc/ControllerDaemonHost.cpp` *(< 360 dòng — cấu hình `--perception-rep` tùy chọn + khởi tạo `ScanToWeldCoordinator`)* + `apps/robotcontroller_daemon_main.cpp` nếu cần nhận cờ `--perception-rep` *(kiểm soát chặt trong phạm vi cho phép)*
  7. `tests/test_scan_to_weld_ipc.cpp` *(< 300 dòng, auto-discovered)*
- **Scope OUT:** Không cho phép AI/perception tự kích hoạt `START_JOB` hay bỏ qua bước duyệt của Operator; không sửa `MotionSimRunner`, `JobManager`, `CMakeLists.txt`, 9 file niêm phong hay 6 repo gốc.

## Verification Plan
1. TDD Red → Green trên `tests/test_scan_to_weld_ipc.cpp` phủ đủ 4 nhóm R3:
   - Luồng TCP 4-pt & Base 3-pt Calibration qua IPC (`START_*_CALIBRATION` -> `RECORD_*_POINT` -> `FINISH_*_CALIBRATION` + `GET_CALIBRATION_STATE`).
   - Luồng Scan-to-Weld: `SCAN_START` -> nhận `seam-proposal/0.1` (`proposal`) -> chặn `START_JOB` khi chưa duyệt -> `REVIEW_SEAM_PROPOSAL("accept")` sinh `weld-job/0.1` + kiểm `CollisionPreflightChecker` (chặn nếu đâm OBB đồ gá, cho qua nếu đường sạch) + nạp vào `WeldWorkflowCoordinator`/`JobManager` -> chạy hoàn tất.
   - Crash/Timeout Isolation (`F068`): tắt/treo endpoint perception -> `SCAN_START` trả lỗi có cấu trúc trong `<= 500 ms` không treo controller, giữ nguyên khả năng jog/chạy job thủ công, fuzz 400 gói IPC + đo RTT.
2. Clean build `--clean-first` `/W4 /WX`, `14/14` CTest PASS, zero-leak audit PASS, `./scripts/gate_local.sh --strict` PASS, dual review PASS trước local commit.
