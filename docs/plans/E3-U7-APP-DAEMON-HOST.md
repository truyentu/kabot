# Plan: E3-U7-APP-DAEMON-HOST — Standalone `ControllerDaemonHost` & `robotcontroller_daemon` Process (`M-APP` / `M-OPS`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B7 (`E3-HMI-B7-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U7-APP-DAEMON-HOST` (Unit 2/5 của Batch B7 `E3-HMI-B7-V4`)
- **Risk:** `R3` (vòng lặp điều phối Non-RT độc lập nối `ZmqIpcServer` + 1 kHz `StepControllerCycle` + 2-thread SPSC `MailboxFeedbackPort` + `SessionEventLogger`; bắt buộc `./scripts/gate_local.sh --strict` PASS, zero-leak audit PASS, đủ 4 khía cạnh kiểm chứng safety R3 qua tiến trình thật out-of-process, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent `634441e52c3e94e2adc39f177ce59b06e017993a` (`e3/app-catalog-tool`) → nhánh `e3/app-daemon-host` tại `debug_output/E3-HMI-B7-V4/u7-app-daemon-wt/repo-controller-app` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (5 files kèm ngoại lệ hẹp đăng ký target `robotcontroller_daemon` trong `CMakeLists.txt`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `CMakeLists.txt` *(ngoại lệ hẹp thêm executable `robotcontroller_daemon` + truyền `ROBOTCONTROLLER_DAEMON_EXE` cho tests)*
  2. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(mới, < 100 dòng)*
  3. `src/ipc/ControllerDaemonHost.cpp` *(mới, < 500 dòng)*
  4. `apps/robotcontroller_daemon_main.cpp` *(mới, < 200 dòng)*
  5. `tests/test_daemon_out_of_process.cpp` *(mới, < 500 dòng)*
- **Scope OUT:** Không sửa `MotionSimRunner`, `JobManager`, `IpcDispatcher`, `ZmqIpcServer`, `MailboxFeedbackPort`, `ToolCatalogRegistry`, 7 test suites trước đó, 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Design & Safety Invariants
1. **Single-Coordinator Non-RT Loop + 2-Thread SPSC `MailboxFeedbackPort`:**
   - Khởi chạy SPSC worker `MailboxFeedbackPort`, mở phiên `SessionEventLogger` (nếu `data_root` được cấp), bind `ZmqIpcServer` (`rep_endpoint`, `pub_endpoint`), và ghi staged `--ready-file` (`*.tmp -> rename`, `0` xóa/ghi đè) chứa `rep_endpoint`, `pub_endpoint`, `session_id`, `pid`.
   - Toàn bộ `PollOnce` (gói đầu `1 ms` kết hợp rút cạn tối đa 7 gói `0 ms`/chu kỳ để vừa chống busy-spin vừa giữ độ trễ thấp), `StepControllerCycle()`, `PublishStatusSnapshot()` định kỳ mỗi `pub_heartbeat_cycles` (mặc định 50 chu kỳ = 50 ms) và quá trình tắt máy đều chạy tuần tự trên **một luồng điều phối Non-RT duy nhất** (`0` data race trên `SessionEventLogger` / `MotionSimRunner` / `JobManager`).
   - Hỗ trợ tín hiệu dừng sạch qua `RequestStop()`, `SIGINT`/`SIGTERM`/Windows Console Ctrl handler, `--max-runtime-ms`, hoặc `--stop-file <path>` (chỉ bật khi truyền tường minh từ supervisor): gọi `StopJob` / `RequestHoldStop("daemon_shutdown")`, bước giảm tốc an toàn tối đa 2.000 chu kỳ qua `RtCycle::Prepare` + `SafetyShield::Verify` về `IDLE`, dừng `ZmqIpcServer` & `MailboxFeedbackPort`, và gọi `SessionEventLogger::CloseSession()`.
   - Tùy chọn chỉ dành cho kiểm thử tích hợp mô phỏng `--sim-pin-dir <dir>` (tắt mặc định khi rỗng, không bao giờ mở qua mạng IPC): phát hiện biên tệp `estop_assert` / `estop_release` để kiểm chứng E-stop phần cứng thật liên tiến trình mà không xóa/ghi đè file.
2. **Disconnect & Safety Invariants:**
   - Khi HMI đứt kết nối giữa `JOGGING`, deadman watchdog `250 ms` tự động chuyển sang `STOPPING_HOLD` về `qd == 0`; khi đang chạy `AUTO` job, tiến trình vẫn tiếp tục an toàn theo contract.

## Verification Plan
1. TDD Red → Green với `tests/test_daemon_out_of_process.cpp` phủ đủ 4 khía cạnh R3 trên subprocess `robotcontroller_daemon.exe` thật qua TCP loopback (`127.0.0.1:0`):
   - **Unit / Config & Staged Ready Guards:** từ chối cấu hình rỗng, từ chối ghi đè `ready_file` có sẵn, kiểm chứng chế độ `StartAsync`/`Stop` in-process.
   - **Out-of-Process Property & Safety Interlock Flow:** spawn `robotcontroller_daemon.exe`, đọc `ready.json`, nhận heartbeat `STATUS` trên `SUB`, `GET_ROBOT_CATALOG` -> `SELECT_ROBOT_MODEL` -> `START_HOMING` (`is_homed=true`) -> `JOG_JOINT` rồi đóng socket đột ngột kiểm chứng deadman watchdog tự dừng về `IDLE` -> kích hoạt `estop_assert` chốt `FAULT_LATCHED` & phát `SAFETY_EVENT` -> chặn `ACKNOWLEDGE_SAFETY_FAULT` sớm -> tạo `estop_release` -> `ACKNOWLEDGE_SAFETY_FAULT(operator_confirmed:true)` thành công.
   - **Fuzz (500 TCP Payloads to Live Subprocess):** bắn 500 gói tin dị dạng/vượt biên tới subprocess đang chạy -> `0` crash, daemon vẫn sống và phản hồi `PING`, tắt sạch qua `stop_file` (`exit 0`) và xác minh JSONL D7/D8/D10 đóng phiên hợp lệ.
   - **Timing:** đo độ trễ IPC round-trip liên tiến trình (`PING` / `GET_STATUS` TCP OS-process boundary).
2. Clean build `--clean-first` MSVC Release `/W4 /WX`, **`8/8` CTest PASS**, zero-leak audit PASS, `./scripts/gate_local.sh --strict` PASS và dual read-only review PASS trước local commit.
