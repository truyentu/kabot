# Plan: E2-U4-ZMQ-IPC — Non-RT ZeroMQ `ipc/1.0` Adapter & End-to-End Milestone E2 Slice

Trạng thái: APPROVED_IN_EXECUTION — Batch B5 (`E2-APP-B5-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E2-U4-ZMQ-IPC` (Unit 4/4 của Batch B5 `E2-APP-B5-V4` / `RF-09`)
- **Risk:** `R3` (ranh giới giao tiếp điều khiển `C02` `ipc/1.0` giữa HMI/mock và `JobManager`/`MotionSimRunner`, kiểm soát quyền lệnh qua `SafetyShield`, xử lý mất kết nối/jog-watchdog và phát quảng bá `SAFETY_EVENT`; bắt buộc `./scripts/gate_local.sh --strict`, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3` trước merge/hardware).
- **Base & SDK Baseline:**
  - Parent branch: `e2/app-job-lifecycle` (`E2-U3-JOB-LIFECYCLE`)
  - Installed relocated SDKs: `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.0` @ `77a145a5`
- **Isolated Worktree / Branch:** `debug_output/E2-APP-B5-V4/u4-zmq-ipc-wt/repo-controller-app`, nhánh `e2/app-zmq-ipc` (`local_commit: true`, ngoại lệ hẹp 6 files đã duyệt, `0` xóa file, không push/merge/hardware).
- **Files Allowed (6 files theo ngoại lệ hẹp đã duyệt trên `repo-controller-app`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng, 0 sửa `CMakeLists.txt`):**
  1. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(mới, < 100 dòng)*
  2. `include/robotcontroller/ipc/ZmqIpcServer.hpp` *(mới, < 100 dòng)*
  3. `src/ipc/IpcDispatcher.cpp` *(mới, < 500 dòng)*
  4. `src/ipc/ZmqIpcServer.cpp` *(mới, < 500 dòng)*
  5. `README.md` *(cập nhật ngắn gọn trạng thái baseline E2 Non-RT IPC/Job/Jog/DataPlane)*
  6. `tests/test_ipc_e2e_slice.cpp` *(mới, < 500 dòng)*

## Design & Safety Invariants (`IPC_CONTRACTS.md` C1/C02, `PROCESS_MODEL.md` §4 & §8, `RF-09`)
1. **Envelope Versioning & Validation (`ipc/1.0`):**
   - Bắt buộc đủ 5 trường `schema_version` (`ipc/<major>.<minor>`), `type`, `correlation_id`, `ts_ms` (`int64 >= 0` monotonic ms), `payload` (`object`).
   - Hỗ trợ major `1` (`ipc/1.0`, forward-compat `ipc/1.x` bỏ qua field phụ chưa biết); từ chối có cấu trúc khi thiếu `schema_version` (kể cả legacy UTC envelope cũ), sai định dạng, hoặc `major != 1` (`ipc/2.0`, `ipc/0.9`), bảo toàn `correlation_id` khi đọc được.
2. **Command Authority & Disconnect Semantics:**
   - Hỗ trợ tập lệnh E2: `PING`/`HELLO`, `GET_STATUS`, `GET_JOINT_POSITIONS`, `SELECT_ROBOT_MODEL`/`GET_ACTIVE_ROBOT`, `SET_OPERATION_MODE`, `JOG_JOINT`/`JOG_CARTESIAN`/`JOG_STOP`, `RECORD_WAYPOINT`/`SAVE_TEACH_PATH`, `LOAD_JOB`/`START_JOB`/`PAUSE_JOB`/`RESUME_JOB`/`STOP_JOB`.
   - Tuyệt đối không có message IPC nào ghi đè/clear được cờ `RT_STATUS_ESTOP`/`RT_STATUS_FAULT` của phần cứng; mọi lệnh clear giả mạo hoặc không hỗ trợ bị từ chối fail-closed và ghi `UiEvent` (D8).
   - Khi HMI im lặng/disconnect: nếu đang `JOGGING` quá hạn watchdog thì tự động `JogStop` (`RT_OP_HOLD` fail-closed); nếu đang `IDLE`/`JOB_RUNNING` hợp lệ thì giữ nguyên trạng thái theo `PROCESS_MODEL.md` §8.
3. **ZeroMQ Transport (`REP` + `PUB`):** Hỗ trợ `inproc://` và `tcp://127.0.0.1:*` loopback với `PollOnce(timeout_ms)` không treo; phát quảng bá `SAFETY_EVENT`, `JOB_PROGRESS`, `STATUS` trên kênh `PUB`.

## Verification Plan
1. TDD Red → Green trên `test_ipc_e2e_slice` (ZeroMQ thật `inproc://` & `tcp://127.0.0.1:*` ephemeral port: handshake/version negatives, fuzz 1.000 invalid/malformed payloads `0` crash, full E2 workflow `SELECT_ROBOT_MODEL -> MANUAL_T1 -> JOG -> RECORD/SAVE -> AUTO -> LOAD_JOB -> START_JOB -> COMPLETED`, jog disconnect watchdog `HOLD`, E-stop broadcast `SAFETY_EVENT` + JSONL audit).
2. Clean rebuild `--clean-first`, `ctest -C Release` (`4/4` PASS), quét zero-leak toàn cây build, `./scripts/gate_local.sh --strict` PASS, và dual subagent review PASS trước khi local commit trên `e2/app-zmq-ipc`.
