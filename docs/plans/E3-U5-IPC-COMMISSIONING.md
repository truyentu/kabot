# Plan: E3-U5-IPC-COMMISSIONING — Commissioning `ipc/1.0` Commands & End-to-End ZeroMQ + SPSC Mailbox Slice

Trạng thái: APPROVED_IN_EXECUTION — Batch B6 (`E3-M2-B6-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U5-IPC-COMMISSIONING` (Unit 5/5 của Batch B6 `E3-M2-B6-V4`)
- **Risk:** `R3` (biên phân quyền lệnh `ipc/1.0` ZeroMQ `REP`/`PUB` cho I/O snapshot, homing, live speed override và xác nhận giải chốt lỗi an toàn khi phần cứng đã an toàn; bắt buộc `./scripts/gate_local.sh --strict` PASS, relocated split-prefix zero-leak audit PASS, đủ 4 khía cạnh kiểm chứng safety R3, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent `515b35b3641137486fce8f8634d01dd58cc87717` (`e3/app-mailbox-homing`) → nhánh `e3/app-ipc-commissioning` tại `debug_output/E3-M2-B6-V4/u5-ipc-comm-wt/repo-controller-app` (`local_commit: true`, `0` xóa file, `0` sửa `CMakeLists.txt`, không push/merge/hardware).
- **Files Allowed (5 files, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(< 100 dòng)*
  2. `src/ipc/IpcDispatcher.cpp` *(< 500 dòng)*
  3. `src/ipc/ZmqIpcServer.cpp` *(< 500 dòng)*
  4. `README.md`
  5. `tests/test_e3_commissioning_slice.cpp` *(mới, < 500 dòng)*
- **Scope OUT:** Không sửa `CMakeLists.txt`, `ZmqIpcServer.hpp`, `MotionSimRunner.{hpp,cpp}`, `JobManager.{hpp,cpp}`, `MailboxFeedbackPort.{hpp,cpp}`, 5 test suites cũ, 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Design & Safety Invariants (`IPC_CONTRACTS.md` §2.3)
1. **Bổ sung 5 message types `ipc/1.0` vào `IpcDispatcher` + `IpcEnvelope`:**
   - `GET_IO_STATE` → `IO_STATE` (chỉ đọc từ `MotionSimRunner::ReadIoState()`, hoạt động cả khi `FAULT_LATCHED` mà không tự ý bước chu kỳ hay thay đổi trạng thái; từ chối `NOT_READY` khi chưa cấu hình).
   - `START_HOMING` → `HOMING_STATE` (chỉ cho phép khi `IDLE` trong `MANUAL_T1`, `speed_scale ∈ (0, 0.25]`, từ chối `BUSY` nếu có job đang hoạt động).
   - `STOP_HOMING` → `HOMING_STATE` (dừng an toàn `RequestHoldStop("ipc_stop_homing")` khi `HOMING`, idempotent khi `IDLE`/`STOPPING_HOLD`, từ chối `BUSY` nếu đang chạy jog/job khác).
   - `SET_SPEED_OVERRIDE` → `SPEED_OVERRIDE_ACK` (kiểm tra chặt `override_pct ∈ [0.0, 1.0]` hữu hạn, áp dụng trực tiếp cho `MotionSimRunner::SetSpeedOverride`).
   - `ACKNOWLEDGE_SAFETY_FAULT` → `FAULT_ACKNOWLEDGED`:
     - Giữ nguyên chặn cứng `FORBIDDEN_SAFETY_OVERRIDE` đối với mọi lệnh mạo danh (`CLEAR_E_STOP`, `RESET_FAULT`, `DISABLE_SHIELD`, `OVERRIDE_SAFETY`, v.v.).
     - Chỉ nhận đúng chuỗi `"ACKNOWLEDGE_SAFETY_FAULT"` với trường boolean bắt buộc `"operator_confirmed": true` tường minh (từ chối `INVALID_PAYLOAD` nếu thiếu key, `false`, hoặc sai kiểu; từ chối `NOT_READY` nếu không ở `FAULT_LATCHED`).
     - **Tuyệt đối không xóa cờ phần cứng**: chỉ gọi `runner_.ResetFaultWhenHardwareSafe()` (từ chối `FAULT_LATCHED` nếu E-stop/servo fault vật lý còn active), ghi sự kiện D7 `OperatorEvent` (`"safety_fault_acknowledged"`) + D8 `UiEvent`, và **không xóa `JobState::FAULTED`** (buộc `LOAD_JOB` preflight lại, chặn `RESUME_JOB`).
2. **Quảng bá `HOMING_STATE` trên kênh `PUB` (`ZmqIpcServer`):**
   - Phát sự kiện `HOMING_STATE` mỗi khi bắt đầu/kết thúc/hủy `HOMING` hoặc khi `is_homed` bị xóa do E-stop/reload mà không spam ở tần số 1 kHz.

## Verification Plan
1. TDD Red → Green với `tests/test_e3_commissioning_slice.cpp` chạy qua **ZeroMQ TCP loopback (`tcp://127.0.0.1:0`) + 2-thread SPSC `MailboxFeedbackPort` + `SimulatedDrive` + `SessionEventLogger`**:
   - **Unit / Contract Guards:** `GET_IO_STATE` trước/sau cấu hình, `START_HOMING` / `STOP_HOMING` hủy giữa chừng + hoàn tất homing + nhận đủ `HOMING_STATE` trên `PUB`, từ chối `CLEAR_E_STOP` / `RESET_FAULT` / `BYPASS_ESTOP` (`FORBIDDEN_SAFETY_OVERRIDE`), từ chối `ACKNOWLEDGE_SAFETY_FAULT` khi `IDLE` (`NOT_READY`) hoặc `operator_confirmed: false` (`INVALID_PAYLOAD`).
   - **End-to-End Commissioning + Live Override Property Flow:** `SELECT_ROBOT_MODEL -> START_HOMING -> Teach (JOG + RECORD_WAYPOINT + SAVE_TEACH_PATH) -> AUTO -> LOAD_JOB -> START_JOB -> live SET_SPEED_OVERRIDE (1.0 -> 0.0 feed-hold dừng êm -> 0.45 -> 1.0) -> COMPLETED` với sai số FK `< 1e-4 mm`.
   - **Hardware E-stop & Safe Fault Acknowledgment:** kích hoạt E-stop vật lý giữa job -> chốt `JobState::FAULTED` + phát `SAFETY_EVENT` & `HOMING_STATE(is_homed=false)` -> `ACKNOWLEDGE_SAFETY_FAULT` bị từ chối `FAULT_LATCHED` khi E-stop còn giữ -> nhả E-stop vật lý -> `ACKNOWLEDGE_SAFETY_FAULT` thành công (`FAULT_ACKNOWLEDGED`) -> `RESUME_JOB` vẫn bị chặn `FAULT_LATCHED` -> kiểm chứng đầy đủ log D7/D8/D10.
   - **Fuzz & Timing:** 1.000-iteration fuzz payload cho 5 message types mới (`0` crash/throw) + đo độ trễ round-trip IPC `SET_SPEED_OVERRIDE` / `GET_IO_STATE`.
2. Clean build `--clean-first` MSVC Release `/W4 /WX` trên 3 relocated prefixes, **`6/6` CTest PASS**, zero-leak audit PASS, `./scripts/gate_local.sh --strict` PASS, và dual read-only review PASS trước local commit.
