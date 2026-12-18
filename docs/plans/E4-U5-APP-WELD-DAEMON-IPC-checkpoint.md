# Checkpoint: E4-U5-APP-WELD-DAEMON-IPC

- **Trạng thái:** COMPLETED_ON_BRANCH (`R3` — `PENDING_HUMAN_SAFETY_REVIEW_R3`, giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `repo-controller-app` tại `debug_output/E4-WELD-B8-V4/u5-app-weld-daemon-wt/repo-controller-app`
- **Branch / Commit:** `e4/app-weld-daemon-ipc` @ `33e9d86f94278ce4ea5412ccafc998aa580b256d` (parent `4af8ef7a2a5c9eac009dc32e7319fb751dfce2f3`, `dirty = 0`)

## Phạm vi & Diff (`7` files trong ngoại lệ hẹp đã duyệt, `+756 / -20 = 776 <= 800`, `0` sửa `CMakeLists.txt`, `0` xóa file)
1. `include/robotcontroller/ipc/WeldWorkflowCoordinator.hpp` (`55 < 100` dòng): khai báo điều phối viên chu trình hàn Non-RT 1 kHz `WeldWorkflowCoordinator`.
2. `src/ipc/WeldWorkflowCoordinator.cpp` (`329 < 380` dòng): xử lý hợp đồng `ipc/1.0` (`SET_WELD_RECIPE`, `WEAVE_CONFIG`, `IMPORT_WELD_JOB`, `WELD_ARC_START`, `WELD_ARC_STOP`, `GET_WELD_STATE`, `ACKNOWLEDGE_SAFETY_FAULT`); đồng bộ chu kỳ 1 kHz `APPROACH` không lửa -> `SEAM` bật lửa -> giữ mỏ đứng yên hoàn tất `CRATER_FILL -> POSTFLOW -> IDLE` (`IsHoldingMotionForSeamEnd`) trước khi nhấc mỏ `RETRACT` không lửa; tắt hồ quang có kiểm soát (`ExtinguishArcControlled`) khi `PAUSE_JOB`/`STOP_JOB`/`WELD_ARC_STOP`/shutdown; cắt lửa + `StopJob` tức thời khi `0%` feed-hold hoặc lỗi hồ quang/khí/nguồn; ghi `D3` `weld_process.jsonl` (`100 Hz` + chuyển trạng thái) và `weld_session_report.json`.
3. `include/robotcontroller/ipc/IpcEnvelope.hpp` (`66 < 100` dòng) & `src/ipc/IpcDispatcher.cpp` (`496 < 500` dòng): gắn `WeldWorkflowCoordinator*`, chia sẻ `IsSafeIpcId`/`MapJobError`, lan truyền `LOG_ERROR` fail-closed từ `OnPostCommandAccepted`.
4. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`84 < 100` dòng) & `src/ipc/ControllerDaemonHost.cpp` (`314 < 340` dòng): tích hợp `StepWeldCycle`, phát `PUB` `WELD_STATE` khi đổi trạng thái/lỗi, sim-pins `weld_arc_loss`/`weld_arc_release`/`weld_gas_loss`/`weld_gas_release`/`weld_fault_clear`, thoát sạch `POSTFLOW` và chốt báo cáo `D3` khi tắt tiến trình.
5. `tests/test_weld_daemon_ipc.cpp` (`291 < 300` dòng): phủ đủ 4 nhóm test R3 (`UnitImportRecipeWeaveT1DryRunPauseResumeAndPhaseOrdering`, `PropertyRandomizedCoordinatorSafetyInvariants`, `SubprocessFaultInterlocksPubD3FuzzAndTiming` gồm fuzz 500 gói & đo RTT `p50 = 200.6 µs`, `p99 = 382.9 µs`).

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E4-WELD-B8-V4/u5_tdd_red.log`), clean rebuild `/W4 /WX` (`u5_clean_build.log`), `12/12` CTest PASS (`u5_ctest.log`), `0` path leaks / `58` build files (`u5_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u5_gate_strict.log`).
- Dual Read-Only Review Vòng 2: `brand-spec-reviewer` (`746ca610-3bf5-49f9-beeb-dd9c7370cedd`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 1 MINOR`) & `brand-code-reviewer` (`e9b93794-b05f-4d59-aaa8-f4ee16bf097e`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
