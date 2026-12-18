# Plan: E4-U5-APP-WELD-DAEMON-IPC — End-to-End Weld Workflow Coordinator & Daemon IPC (`F044`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B8 (`E4-WELD-B8-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E4-U5-APP-WELD-DAEMON-IPC` (Unit 5/6 của Batch B8 `E4-WELD-B8-V4`, thực thi **`F044` Load/Import → Preflight → Run Weld Workflow & Session Evidence**)
- **Risk:** `R3` (phối hợp thời gian thực Non-RT 1 kHz giữa chuyển động `JobManager`/`MotionSimRunner` và hồ quang `WeldProcessController` trên tiến trình `robotcontroller_daemon`; bắt buộc đủ 4 nhóm test safety R3 cả in-process & subprocess, `./scripts/gate_local.sh --strict` PASS, zero-leak audit PASS, dual review PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent = HEAD của `E4-U4` (`e4/app-cypweld-adapter`) → nhánh `e4/app-weld-daemon-ipc` tại `debug_output/E4-WELD-B8-V4/u5-app-weld-daemon-wt/repo-controller-app` (`local_commit: true`, `0` xóa file, `0` sửa `CMakeLists.txt`).
- **Files Allowed (7 files theo ngoại lệ hẹp đã duyệt, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcontroller/ipc/WeldWorkflowCoordinator.hpp` *(< 100 dòng)*
  2. `src/ipc/WeldWorkflowCoordinator.cpp` *(< 380 dòng — xử lý `SET_WELD_RECIPE`, `WEAVE_CONFIG`, `WELD_ARC_START`, `WELD_ARC_STOP`, `GET_WELD_STATE`, `IMPORT_WELD_JOB`, đồng bộ chu kỳ 1 kHz approach không lửa -> seam bật lửa -> crater/postflow -> retract không lửa, ngắt lửa + `StopJob` tức thời khi `arc_loss`/`gas_loss`, ngắt lửa khi `0%` feed-hold hoặc `MANUAL_T1` dry-run, ghi `D3` `weld_process.jsonl` + `weld_session_report.json`)*
  3. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(< 100 dòng — gắn con trỏ tùy chọn `WeldWorkflowCoordinator*` vào `IpcDispatcher`)*
  4. `src/ipc/IpcDispatcher.cpp` *(< 500 dòng — ủy quyền gọn các lệnh hàn sang `WeldWorkflowCoordinator`)*
  5. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(< 100 dòng — sở hữu `WeldWorkflowCoordinator` & cờ sim-pin hàn)*
  6. `src/ipc/ControllerDaemonHost.cpp` *(< 340 dòng — bước `StepWeldCycle`, phát `WELD_STATE` trên `PUB` khi đổi trạng thái, sim-pin `weld_arc_loss` / `weld_gas_loss` / `weld_fault_clear`, đóng báo cáo `D3` khi tắt máy)*
  7. `tests/test_weld_daemon_ipc.cpp` *(< 300 dòng, auto-discovered)*
- **Scope OUT:** Không sửa `MotionSimRunner.{hpp,cpp}`, `JobManager.{hpp,cpp}`, `CMakeLists.txt`, 9 file niêm phong hay 6 repo gốc.

## Verification Plan
1. TDD Red → Green trên `tests/test_weld_daemon_ipc.cpp` phủ đủ 4 nhóm R3:
   - **Unit & Workflow:** `IMPORT_WELD_JOB` (`weld-job/0.1`) -> `SET_WELD_RECIPE` -> `WEAVE_CONFIG` -> chạy `MANUAL_T1` dry-run (`allow_t1_dry_run: true`, xác nhận `arc_on == false` suốt 100% chu kỳ) -> chuyển `AUTO` chạy thật (`APPROACH` không lửa -> `ARC_ACTIVE` có dòng/áp đo được -> `POSTFLOW` -> `RETRACT` -> `COMPLETED`).
   - **Property & Fault Interlocks (Subprocess `robotcontroller_daemon.exe`):** mid-flight `0%` feed-hold cắt lửa tức thời; tiêm sim-pin `weld_arc_loss` giữa đường hàn -> cắt lửa + dừng robot (`JobState == ABORTED`/`STOPPING`) + phát `WELD_STATE` lỗi trên `PUB`; khôi phục & hậu kiểm `weld_process.jsonl` (`D3`), `weld_session_report.json` cùng `D7/D8/D10`.
   - **Fuzz & Timing:** fuzz 500 gói IPC hàn dị dạng tới daemon sống (`0` crash) + đo RTT `GET_WELD_STATE` (`p50`/`p99`).
2. Clean build `--clean-first` `/W4 /WX`, `12/12` CTest PASS, `0` leaks, strict gate PASS, dual review PASS trước local commit.
