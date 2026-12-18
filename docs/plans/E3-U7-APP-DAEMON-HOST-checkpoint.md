# E3-U7-APP-DAEMON-HOST checkpoint — Standalone `ControllerDaemonHost` & `robotcontroller_daemon` Process

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B7 (`E3-HMI-B7-V4`), Unit 2/5, `local_commit: true`, ngoại lệ hẹp `CMakeLists.txt` đã duyệt, `0` xóa file.
- **Risk:** `R3` (tiến trình điều phối Non-RT độc lập nối `ZmqIpcServer` + 1 kHz `StepControllerCycle` + 2-thread SPSC `MailboxFeedbackPort` + `SessionEventLogger`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E3-HMI-B7-V4/u7-app-daemon-wt/repo-controller-app`, nhánh `e3/app-daemon-host`.
- **Parent commit:** `634441e52c3e94e2adc39f177ce59b06e017993a` (`e3/app-catalog-tool`).
- **Local commit:** `980963d7ecb3faffc733a9f81434468fc6531cf1` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.1` @ `f1fd53cf`, `robot_hardware_sim 0.1.0` @ `0c37156c`.

## Files & Diff Summary (5 files, +759/-1 = 760 lines <= 800, 0 xóa file)
1. `CMakeLists.txt` *(66 dòng, +10/-1)*: thêm executable `robotcontroller_daemon` và truyền `ROBOTCONTROLLER_DAEMON_EXE` `PRIVATE` cho các target kiểm thử.
2. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(78 dòng < 100)*: khai báo `DaemonStatus`, `ControllerDaemonConfig` và `ControllerDaemonHost` (`RunBlocking`, `StartAsync`, `Stop`, `RequestStop`).
3. `src/ipc/ControllerDaemonHost.cpp` *(265 dòng < 500)*: thực thi vòng lặp đơn luồng sở hữu ZeroMQ socket (`InitializeOnOwnerThread` -> `RunCoordinatorLoop` -> `ShutdownOnOwnerThread` trên cùng thread), khóa đồng bộ `state_mtx_` / `init_cv_` không race trên `async_thread_`, bảo toàn `RequestStop()` sớm qua `finished_once_`, ghi staged `ready_file` (`*.tmp -> rename`, `0` xóa/ghi đè), phát heartbeat `STATUS` định kỳ trên `PUB`, và giảm tốc dừng an toàn `StopJob`/`RequestHoldStop("daemon_shutdown")` (bảo toàn cờ `LOG_ERROR`) trước `CloseSession()`.
4. `apps/robotcontroller_daemon_main.cpp` *(108 dòng < 200)*: điểm vào CLI hỗ trợ đối số UTF-16 lossless qua `CommandLineToArgvW` trên Windows, `ParseUint64Strict` chống tràn/underflow, bắt tín hiệu `SIGINT`/`SIGTERM`/`SetConsoleCtrlHandler` và biên `try/catch` sạch.
5. `tests/test_daemon_out_of_process.cpp` *(298 dòng < 500)*: kiểm chứng đủ 4 khía cạnh R3 (Unit config/collision/early `RequestStop`/`StartAsync`/CLI negative exit `2`, Out-of-Process subprocess trên đường dẫn Unicode tiếng Việt `xưởng_hàn_việt` kèm heartbeat `STATUS`, Homing, Disconnect Deadman Watchdog dừng sớm `q_rad[1] < q1_before + 0.15`, E-stop vật lý phát `SAFETY_EVENT` trên `SUB` + 2-step Ack, Fuzz 500 gói TCP + `PING -> PONG`, Timing RTT `p50 = 1.07 ms, p99 = 1.94 ms`, và tắt máy khi đang `JOGGING` xác minh `summary.json`/`meta.json` + JSONL D7/D8/D10).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u7_clean_build.log`, `u7_ctest.log`):** `--clean-first` 0 warning / 0 error; **8/8 CTest PASS**.
- **Strict Local Gate (`u7_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 18/18 + 4/4` PASS).
- **Zero-Leak Audit (`u7_checks.json`):** **`0` path leaks** trên **189 build files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/2/3`); `brand-code-reviewer` FAIL (`0/3/1`).
  - Vòng 2 (sau khi đóng triệt để toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
