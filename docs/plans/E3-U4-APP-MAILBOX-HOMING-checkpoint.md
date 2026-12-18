# E3-U4-APP-MAILBOX-HOMING checkpoint — SPSC `MailboxFeedbackPort`, Commissioning Homing & Live Speed Override (`M-APP`)

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B6 (`E3-M2-B6-V4`), Unit 4/5, `local_commit: true`, ngoại lệ hẹp đã duyệt 6 files + `find_package` trong `CMakeLists.txt`, đóng phần **`M-APP` của `CHAR-DEBT-03`** (hoàn tất đóng trọn vẹn `CHAR-DEBT-03` trên nhánh tích hợp B6).
- **Risk:** `R3` (cầu nối SPSC `Mailbox` <-> `SimulatedDrive`, máy trạng thái `HOMING` và live speed override `[0.0, 1.0]` điều phối `RtTrajectoryTracker`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E3-M2-B6-V4/u4-app-mailbox-wt/repo-controller-app`, nhánh `e3/app-mailbox-homing`.
- **Parent commit:** `22bc2c6c8bfde14a8df141695950cdfba3f0c893` (`e2/app-zmq-ipc`).
- **Local commit:** `515b35b3641137486fce8f8634d01dd58cc87717` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.1` @ `f1fd53cf`, `robot_hardware_sim 0.1.0` @ `0c37156c`.

## Files & Diff Summary (6 files, +656/-78 = 734 lines <= 800, 0 xóa file)
1. `CMakeLists.txt` *(57 dòng, +3/-2)*: nâng `find_package(robotcore_kernel 0.2.1 CONFIG REQUIRED)`, thêm `find_package(robot_hardware_sim 0.1 CONFIG REQUIRED)` và link `robot_hardware::robot_hardware_sim`.
2. `include/robotcontroller/adapters/MailboxFeedbackPort.hpp` *(79 dòng < 100)*: khai báo `MailboxFeedbackPort` trên `simulator::Mailbox<RtCommandV1>`, `simulator::Mailbox<RtFeedbackV1>`, `simulator::SimulatedDrive` với khóa phân tầng một chiều `api_mtx_ -> work_mtx_` và con trỏ hàm `DriveFn` (`0` cấp phát heap).
3. `src/adapters/MailboxFeedbackPort.cpp` *(204 dòng < 500)*: thực thi cả chế độ đơn luồng đồng bộ lẫn worker thread 2 luồng SPSC thật (`0` data race trên `SimulatedDrive`, 100% truyền phản hồi qua `fb_mailbox_`, fail-closed nếu `!TryRead`), hỗ trợ `SimulateControllerHangCycles`, `SetDropCommands`, `SetHardwareEstop`, `SetHardwareServoFault`, `TryResetHardwareFaultWhenSafe` và `ReadIoSnapshot`.
4. `include/robotcontroller/jobs/MotionSimRunner.hpp` *(98 dòng < 100)*: bổ sung `RunnerState::HOMING`, `IoStateSnapshot`, `SetSpeedOverride`, `SpeedOverride`, `StartHoming`, `IsHomed`, `ReadIoState` và `RtTrajectoryTracker`.
5. `src/jobs/MotionSimRunner.cpp` *(495 dòng < 500)*: điều phối `JOGGING` / `TRAJECTORY_ACTIVE` / `HOMING` qua `RtTrajectoryTracker` + `RtCycle::Prepare` + `SafetyShield::Verify` (không bao giờ skip `RtCycle`/`SafetyShield`, kể cả khi tracker phát hiện `FEEDBACK_DIVERGED` -> phát `RT_OP_HOLD` an toàn), kiểm tra `TryResetHardwareFaultWhenSafe()`, chỉ bật `is_homed_ = true` khi hội tụ về `home_position` và xóa `is_homed_ = false` khi hủy, reload hoặc chốt lỗi safety/E-stop.
6. `tests/test_mailbox_homing_override.cpp` *(249 dòng < 500)*: kiểm chứng chế độ đơn luồng đồng bộ + reload xóa `IsHomed()`, 2-thread SPSC + concurrent `ReadIoState()` poller, rớt lệnh tốc độ cao (`|qd| > 0.01 rad/s` -> `SAFETY_REJECTED`, `qd == 0`), 5 chu kỳ controller hang -> 3-tick drive watchdog chốt `RT_STATUS_FAULT`, vòng đời `HOMING` (`MANUAL_T1`, hủy, E-stop), 2.500 vòng PRNG bit-cast fuzz, và property sweep override động `1.0 -> 0.0` feed-hold -> `0.35 -> [0.2, 1.0]` trên `18.613` chu kỳ (`p50 = 19.5 µs`, `p99 = 35.3 µs`).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u4_clean_build.log`, `u4_ctest.log`):** `--clean-first` 0 warning / 0 error; **5/5 CTest PASS** (bảo toàn 100% 4 test suites E2 cũ).
- **Strict Local Gate (`u4_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 18/18 + 4/4` PASS).
- **Zero-Leak Audit (`u4_checks.json`):** **`0` path leaks** trên **48 build files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/3/0`); `brand-code-reviewer` FAIL (`1/2/2`).
  - Vòng 2 (sau khi đóng toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits & Milestone Disposition
- Đóng hoàn chỉnh cả hai nửa `M-RT` + `M-APP` của `CHAR-DEBT-03` trên chuỗi nhánh isolated B6.
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
