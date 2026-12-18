# E3-U5-IPC-COMMISSIONING checkpoint — Commissioning `ipc/1.0` Commands & End-to-End ZeroMQ + SPSC Mailbox Slice

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B6 (`E3-M2-B6-V4`), Unit 5/5, `local_commit: true`, `0` sửa `CMakeLists.txt`, `0` xóa file.
- **Risk:** `R3` (biên phân quyền lệnh `ipc/1.0` ZeroMQ `REP`/`PUB` cho I/O snapshot, homing, live speed override và xác nhận giải chốt lỗi an toàn khi phần cứng đã an toàn; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E3-M2-B6-V4/u5-ipc-comm-wt/repo-controller-app`, nhánh `e3/app-ipc-commissioning`.
- **Parent commit:** `515b35b3641137486fce8f8634d01dd58cc87717` (`e3/app-mailbox-homing`).
- **Local commit:** `2085b5dc4ba77165743c7630549cf4af7b7553df` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.1` @ `f1fd53cf`, `robot_hardware_sim 0.1.0` @ `0c37156c`.

## Files & Diff Summary (5 files, +470/-9 = 479 lines <= 800, 0 sửa CMakeLists.txt, 0 xóa file)
1. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(58 dòng < 100)*: bổ sung `BuildIoStateEnvelope`, `BuildHomingStateEnvelope`, `ResetBroadcastTracking` và `ConsumeHomingStateChanged`.
2. `src/ipc/IpcDispatcher.cpp` *(404 dòng < 500)*: bổ sung `is_homed` + `speed_override` vào `STATUS`, thực thi 5 message types mới (`GET_IO_STATE` → `IO_STATE`, `START_HOMING` / `STOP_HOMING` → `HOMING_STATE`, `SET_SPEED_OVERRIDE` → `SPEED_OVERRIDE_ACK` kèm chuẩn hóa `-0.0 -> +0.0`, `ACKNOWLEDGE_SAFETY_FAULT` → `FAULT_ACKNOWLEDGED` bắt buộc tường minh `"operator_confirmed": true`, đồng bộ `SyncFaultLatchToJobs` trước khi gọi `ResetFaultWhenHardwareSafe()`, ghi D7 `OperatorEvent` + D8 `UiEvent`, giữ nguyên chặn `FORBIDDEN_SAFETY_OVERRIDE` cho mọi lệnh mạo danh `CLEAR_E_STOP`/`RESET_FAULT`/`BYPASS_ESTOP`/`DISABLE_SHIELD`/`OVERRIDE_SAFETY`, và không bao giờ xóa `JobState::FAULTED`).
3. `src/ipc/ZmqIpcServer.cpp` *(109 dòng < 500)*: phát sự kiện `HOMING_STATE` trên kênh `PUB` tại mọi biên chuyển tiếp vào/ra `RunnerState::HOMING` và khi `is_homed` bị xóa do E-stop hoặc reload package mà không spam 1 kHz.
4. `README.md` *(14 dòng)*: cập nhật trạng thái E3/M2 commissioning baseline trên SDK `0.2.1` + `robot_hardware_sim 0.1.0`, giữ `PENDING_HUMAN_SAFETY_REVIEW_R3` & `PENDING_LINUX_HW`.
5. `tests/test_e3_commissioning_slice.cpp` *(369 dòng < 500)*: kiểm chứng E2E qua ZeroMQ TCP loopback (`tcp://127.0.0.1:0`) + 2-thread SPSC `MailboxFeedbackPort` + `SimulatedDrive` + `SessionEventLogger` (homing cancel/complete + PUB `HOMING_STATE`, reload xóa `is_homed`, Teach -> `AUTO` Job + live `SET_SPEED_OVERRIDE` `-0.0 -> +0.0` feed-hold -> `0.45 -> 1.0` đạt FK `< 1e-4 mm`, E-stop vật lý -> chặn 5 lệnh mạo danh + chặn `{}` thiếu confirm + chặn ack sớm khi E-stop còn giữ -> nhả E-stop -> `ACKNOWLEDGE_SAFETY_FAULT` thành công -> `RESUME_JOB` vẫn bị chặn `FAULT_LATCHED` -> kiểm đủ log D7/D8/D10 + `CloseSession`, kèm 1.000-iteration fuzz & đo RTT IPC `p50 = 49.7–51.0 µs`).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u5_clean_build.log`, `u5_ctest.log`):** `--clean-first` 0 warning / 0 error; **6/6 CTest PASS** (`test_dataplane_jsonl`, `test_e3_commissioning_slice`, `test_ipc_e2e_slice`, `test_job_lifecycle`, `test_mailbox_homing_override`, `test_motion_jog_sim`).
- **Strict Local Gate (`u5_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 18/18 + 4/4` PASS).
- **Zero-Leak Audit (`u5_checks.json`):** **`0` path leaks** trên **51 build files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/1/2`); `brand-code-reviewer` FAIL (`0/2/2`).
  - Vòng 2 (sau khi đóng toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits & Milestone Disposition
- **Hoàn tất trọn vẹn 5/5 Units của Batch B6 (`E3-M2-B6-V4`)** trên chuỗi nhánh isolated (`repo-hardware` @ `0c37156c`, `repo-core-kernel` @ `f1fd53cf`, `repo-controller-app` @ `2085b5dc`), sẵn sàng cho E3 HMI (`repo-ui-winui` / WPF/WinUI) và Human Safety Review `R3` Batch B6.
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
