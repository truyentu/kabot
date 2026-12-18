# Plan: E4-U2-APP-IO-RECOVERY-UNICODE — Hardware E-Stop/Fault Pin Recovery (`E3-DEBT-01`) & Unicode Catalog E2E

Trạng thái: APPROVED_IN_EXECUTION — Batch B8 (`E4-WELD-B8-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E4-U2-APP-IO-RECOVERY-UNICODE` (Unit 2/6 của Batch B8 `E4-WELD-B8-V4`, đóng **`E3-DEBT-01`** + kiểm chứng E2E **`E3-DEBT-02`**)
- **Risk:** `R3` (chuẩn hóa cờ phần cứng `IO_STATE` & chu trình khôi phục 2 bước sau E-stop/Servo-Fault vật lý theo `SAFETY_MODEL.md §5.1`; bắt buộc đủ 4 nhóm test R3, `./scripts/gate_local.sh --strict` PASS, zero-leak audit PASS, dual subagent review PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent `980963d7ecb3faffc733a9f81434468fc6531cf1` (`e3/app-daemon-host`) → nhánh `e4/app-io-recovery` tại `debug_output/E4-WELD-B8-V4/u2-app-io-recovery-wt/repo-controller-app`, link relocated `robotcore_kernel 0.2.2` (`local_commit: true`, `0` xóa file).
- **Files Allowed (7 files theo ngoại lệ hẹp đã duyệt, `0` sửa `CMakeLists.txt`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcontroller/jobs/MotionSimRunner.hpp` *(< 100 dòng — thêm `drive_fault_pin_active` & `drive_fault_latched` vào `IoStateSnapshot`, giữ nguyên `drive_fault_active` tương thích ngược)*
  2. `src/jobs/MotionSimRunner.cpp` *(< 500 dòng — cập nhật `SimulatedFeedbackPort::ReadIoSnapshot`)*
  3. `src/adapters/MailboxFeedbackPort.cpp` *(< 240 dòng — xóa `RT_STATUS_ESTOP` trong `NormalizeFeedback` khi `!estop`, xuất tường minh `drive_fault_pin_active = fault_pin_` và `drive_fault_latched = (status_flags & RT_STATUS_FAULT) != 0`)*
  4. `src/ipc/IpcDispatcher.cpp` *(< 500 dòng — xuất thêm `"drive_fault_pin_active"` & `"drive_fault_latched"` trong `IO_STATE` và dùng `yaml_path.u8string()` trong `SELECT_ROBOT_MODEL`)*
  5. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(< 100 dòng — thêm `pin_fault_latched_`)*
  6. `src/ipc/ControllerDaemonHost.cpp` *(< 300 dòng — thêm sim-pin `fault_assert` / `fault_release` vào `PollSimPins()`)*
  7. `tests/test_io_recovery_unicode.cpp` *(mới, < 320 dòng, auto-discovered)*
- **Scope OUT:** Không nới lỏng khóa `RunnerState::FAULT_LATCHED` (nhả E-stop tuyệt đối không tự chạy lại robot khi chưa có `ACKNOWLEDGE_SAFETY_FAULT(operator_confirmed:true)`), không sửa `CMakeLists.txt`, 9 file niêm phong hay 6 repo gốc.

## Verification Plan
1. TDD Red → Green trên `tests/test_io_recovery_unicode.cpp` phủ đủ 4 nhóm R3:
   - **Unit:** E-stop pin assert -> `estop_active=true`, Ack bị chặn -> E-stop pin release -> `estop_active=false`, `RunnerState == FAULT_LATCHED` giữ nguyên & chặn Jog/Homing/Job -> `ACKNOWLEDGE_SAFETY_FAULT` qua `SafetyShield` khôi phục `IDLE`; tương tự cho `SetHardwareServoFault(true -> false)` (`drive_fault_pin_active=false, drive_fault_latched=true` -> Ack xóa latch về `IDLE`).
   - **Property:** 1.000 chuỗi chuyển trạng thái ngẫu nhiên của `estop_pin`/`fault_pin`/commands chứng minh không bao giờ rời `FAULT_LATCHED` nếu thiếu `ACKNOWLEDGE_SAFETY_FAULT(operator_confirmed:true)` và không bao giờ Ack thành công khi `estop_active || drive_fault_pin_active`.
   - **Fuzz & Out-of-Process Subprocess:** chạy `robotcontroller_daemon.exe` với `--packages-dir` chứa tiếng Việt `xưởng_hàn_việt/gói_robot_việt` + sim-pins `estop_assert`/`estop_release` & `fault_assert`/`fault_release` + fuzz gói IPC.
   - **Timing:** đo độ trễ `ReadIoSnapshot` / `PollSimPins` + IPC round-trip.
2. Clean build `--clean-first` `/W4 /WX`, `9/9` CTest PASS, `0` leaks, strict gate PASS, dual review PASS trước local commit.
