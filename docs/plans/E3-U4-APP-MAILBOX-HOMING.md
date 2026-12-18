# Plan: E3-U4-APP-MAILBOX-HOMING — SPSC `MailboxFeedbackPort`, Commissioning Homing & Live Speed Override (`M-APP`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B6 (`E3-M2-B6-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U4-APP-MAILBOX-HOMING` (Unit 4/5 của Batch B6 `E3-M2-B6-V4`, đóng trọn vẹn phần **`M-APP` của `CHAR-DEBT-03`**)
- **Risk:** `R3` (cầu nối SPSC `Mailbox` <-> `SimulatedDrive` ở ranh giới phản hồi phần cứng giả lập, máy trạng thái `HOMING`, và live speed override `[0.0, 1.0]` điều phối `RtTrajectoryTracker`; bắt buộc `./scripts/gate_local.sh --strict` PASS, relocated split-prefix zero-leak audit PASS, đủ 4 nhóm kiểm chứng safety R3 ở biên điều phối, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent `22bc2c6c8bfde14a8df141695950cdfba3f0c893` (`e2/app-zmq-ipc`) → nhánh `e3/app-mailbox-homing` tại `debug_output/E3-M2-B6-V4/u4-app-mailbox-wt/repo-controller-app` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (ngoại lệ hẹp đã duyệt 6 files + `find_package` trong `CMakeLists.txt`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `CMakeLists.txt` *(nâng `find_package(robotcore_kernel 0.2.1 CONFIG REQUIRED)`, thêm `find_package(robot_hardware_sim 0.1 CONFIG REQUIRED)` và link `robot_hardware::robot_hardware_sim`)*
  2. `include/robotcontroller/adapters/MailboxFeedbackPort.hpp` *(mới, < 100 dòng)*
  3. `src/adapters/MailboxFeedbackPort.cpp` *(mới, < 500 dòng)*
  4. `include/robotcontroller/jobs/MotionSimRunner.hpp` *(cập nhật, < 100 dòng)*
  5. `src/jobs/MotionSimRunner.cpp` *(cập nhật, < 500 dòng)*
  6. `tests/test_mailbox_homing_override.cpp` *(mới, < 500 dòng)*
- **Scope OUT:** Không sửa `JobManager.{hpp,cpp}`, `IpcEnvelope.hpp`, `IpcDispatcher.cpp`, `ZmqIpcServer.{hpp,cpp}`, `SessionEventLogger.{hpp,cpp}`, các test E2 cũ, 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Design & Safety Invariants
1. **`MailboxFeedbackPort` (`src/adapters`):**
   - Triển khai `IMotionFeedbackPort` kết nối `simulator::Mailbox<RtCommandV1>` (controller single-producer → drive single-consumer) và `simulator::Mailbox<RtFeedbackV1>` (drive single-producer → controller single-consumer) với `simulator::SimulatedDrive` (`robot_hardware_sim 0.1.0`).
   - Hỗ trợ cả chế độ đồng bộ đơn luồng lẫn **chế độ worker thread 2 luồng SPSC thật** (`StartWorker()` / `StopWorker()`), bảo đảm không race trên `SimulatedDrive` và truyền 100% lệnh/phản hồi qua cặp `Mailbox` SPSC.
   - Cung cấp hook mô phỏng phần cứng tin cậy (`SetHardwareEstop`, `SetHardwareServoFault`, `SetDropCommands`, `SetStaleFeedbackLagNs`), `TryResetHardwareFaultWhenSafe()` ủy quyền `SimulatedDrive::ResetFaultWhenSafe()`, và `ReadIoSnapshot()` chỉ đọc.
2. **`MotionSimRunner` Homing, I/O Snapshot & Live Override (`CHAR-DEBT-03 M-APP`):**
   - Tích hợp `robotcore::rt::RtTrajectoryTracker` cho toàn bộ chuyển động `JOGGING`, `TRAJECTORY_ACTIVE`, và `HOMING`, luôn đi qua `RtCycle::Prepare` + `SafetyShield::Verify`.
   - `SetSpeedOverride(double pct)` kiểm tra `pct ∈ [0.0, 1.0]` hữu hạn, áp dụng trực tiếp vào `RtTrajectoryTracker` ở chu kỳ kế tiếp (kể cả `0.0` feed-hold dừng êm và khôi phục mượt mà không cần replan); ghi nhận `OperatorEvent`.
   - `StartHoming(double speed_scale = 0.25, corr_id = "")` chỉ cho phép khi `IDLE` trong chế độ `MANUAL_T1` (`speed_scale ∈ (0, 0.25]`), lập quỹ đạo `JointPtp6` về `pkg_.kinematics.home_position` dưới `t1_limits_`; chỉ bật `IsHomed() == true` khi hội tụ hoàn tất tại tư thế home (`<= 1e-6 rad`, `qd == 0`). Hủy bằng `RequestHoldStop`, nạp package mới, hoặc bất kỳ chốt lỗi safety/E-stop nào đều xóa `is_homed_ = false`.

## Verification Plan
1. TDD Red → Green với `tests/test_mailbox_homing_override.cpp` phủ đủ 4 khía cạnh R3:
   - **Unit / State Machine:** `StartHoming` trong `MANUAL_T1` -> `IsHomed() == true`, từ chối `StartHoming` trong `AUTO` (`MODE_FORBIDDEN`), hủy giữa chừng -> `STOPPING_HOLD -> IDLE` giữ `!IsHomed()`, E-stop xóa `IsHomed()`, `ReadIoState()` phản ánh đúng cờ phần cứng, `SetSpeedOverride` (`NaN`, `<0`, `>1` bị từ chối).
   - **2-Thread SPSC Mailbox & Watchdog:** chạy vòng kín qua worker thread thật của `MailboxFeedbackPort`, tiêm `SetDropCommands(true)` trong 3 chu kỳ liên tiếp -> `SimulatedDrive` chốt `RT_STATUS_FAULT` -> `MotionSimRunner` chốt `FAULT_LATCHED` (`RT_V_SERVO_FAULT`) -> khôi phục an toàn qua `ResetFaultWhenHardwareSafe()`.
   - **Property / Live Override Closed-Loop:** chạy chuỗi quỹ đạo `AUTO` + đổi động `SetSpeedOverride` (`1.0 -> 0.0` feed-hold -> `0.35 -> 1.0` + nhiễu ngẫu nhiên trên hàng nghìn chu kỳ) qua 2-thread SPSC `MailboxFeedbackPort` + `SafetyShield(HARD_REJECT)` đạt đích chính xác (`< 1e-9 rad`) và `0` safety violation.
   - **Fuzz & Timing:** fuzz đầu vào `SetSpeedOverride`/`StartHoming` + đo thời gian chu kỳ `StepCycle()` qua `MailboxFeedbackPort`.
2. Cấu hình `repo-controller-app` **chỉ với 3 relocated prefixes** (`sdk-core-021-r3-relocated;sdk-hw-relocated;sdk-contracts-relocated`), `--clean-first` MSVC Release `/W4 /WX`, `5/5` app CTest PASS (bảo toàn 100% 4 test suites E2 cũ), zero-leak audit PASS, `./scripts/gate_local.sh --strict` PASS, và dual read-only review PASS trước local commit.
