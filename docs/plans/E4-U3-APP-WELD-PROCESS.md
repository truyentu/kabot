# Plan: E4-U3-APP-WELD-PROCESS — Clean-Room `M-WELD` Process State Machine, Weave Generator & `D3` Logger

Trạng thái: APPROVED_IN_EXECUTION — Batch B8 (`E4-WELD-B8-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E4-U3-APP-WELD-PROCESS` (Unit 3/6 của Batch B8 `E4-WELD-B8-V4`, thực thi **`M-WELD` (`F040..F043`)** & **`M-DATA` `D3` (`F070`)**, đóng phần hành trình hàn của **`SURVEY-DEBT-03`**)
- **Risk:** `R3` (điều khiển hồ quang/khí bảo vệ/tốc độ dây hàn, khóa liên động an toàn ngắt hồ quang 1 chu kỳ khi lỗi/T1/feed-hold `0%`, và lưu vết `D3`; bắt buộc đủ 4 nhóm test safety R3, `./scripts/gate_local.sh --strict` PASS, zero-leak audit PASS, dual review PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent = HEAD của `E4-U2` (`e4/app-io-recovery`) → nhánh `e4/app-weld-process` tại `debug_output/E4-WELD-B8-V4/u3-app-weld-process-wt/repo-controller-app` (`local_commit: true`, `0` xóa file, `0` sửa `CMakeLists.txt`).
- **Files Allowed (6 files theo ngoại lệ hẹp đã duyệt, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcontroller/welding/WeldProcessTypes.hpp` *(< 100 dòng — `WeldRecipe`, `WeavePattern`, `WeaveConfig`, `WeldState`, `WeldFaultCode`, `WeldCommandOutput` requested, `WeldProcessFeedback` measured, `WeldMotionContext`, `IWeldProcessPort`)*
  2. `include/robotcontroller/welding/WeldProcessController.hpp` *(< 100 dòng — `SimulatedWeldProcessPort`, `WeldProcessController`, `ValidateWeldRecipe`, `DeriveWeldSpeedScale`, `GenerateWeaveWaypoints`)*
  3. `src/welding/WeldProcessController.cpp` *(< 450 dòng — máy trạng thái xác định `IDLE -> PREFLOW -> IGNITING -> ARC_ACTIVE -> CRATER_FILL -> POSTFLOW` + `ARC_FAULT_LATCHED`, ngắt lửa 1 chu kỳ khi `MANUAL_T1` non-dry / `FAULT_LATCHED` / `override == 0` / mất hồ quang / mất khí / stale feedback, tạo waypoint lắc mỏ `TRIANGULAR`/`SINUSOIDAL` biên pha `0`)*
  4. `include/robotcontroller/dataplane/WeldProcessLogger.hpp` *(< 100 dòng — `WeldProcessRecord`, `WeldSessionReport`, `WeldProcessLogger`)*
  5. `src/dataplane/WeldProcessLogger.cpp` *(< 250 dòng — append-only `weld_process.jsonl` `CLOCK_MONOTONIC` ns tách rõ `requested_*` vs `measured_*`, staged `weld_session_report.json` ghi rõ `missing_streams`, `0` xóa file)*
  6. `tests/test_weld_process_controller.cpp` *(< 350 dòng, auto-discovered)*
- **Scope OUT:** Không sửa `ABI 1` (`seam_offset_enabled == 0` giữ nguyên), không port freedrive (`F038`/`F039` giữ `DEFER`), không thêm thư viện Arrow/Parquet ngoài.

## Verification Plan
1. TDD Red → Green trên `tests/test_weld_process_controller.cpp` phủ đủ 4 nhóm R3:
   - **Unit:** validate `WeldRecipe` theo `SafetyConfig`, chu trình đầy đủ `PREFLOW -> IGNITING -> ARC_ACTIVE -> CRATER_FILL -> POSTFLOW -> IDLE`, dry-run trong `MANUAL_T1` (`arc_enable_cmd == false`), chặn bật lửa thật trong `MANUAL_T1`, ngắt 1 chu kỳ khi `0%` feed-hold / `arc_loss` / `gas_loss` / `power_fault` / stale feedback, `GenerateWeaveWaypoints` khớp đầu-cuối & giới hạn tốc độ, round-trip `weld_process.jsonl` + `weld_session_report.json`.
   - **Property:** 5.000 chu kỳ ngẫu nhiên xác minh bất biến: `arc_enable_cmd == true` chỉ khi `AUTO && motion_active && speed_override > 0 && !motion_fault && gas_pressure_ok && !power_source_fault`, và `requested_*` không bao giờ ghi đè `measured_*`.
   - **Fuzz:** 2.000 mẫu `NaN`/`±Inf`/negative/extreme recipes, weave configs và feedbacks -> `0` crash, fail-closed chuẩn xác.
   - **Timing:** 50.000 chu kỳ `Step` đo `p50`/`p99` (`< 20 µs`).
2. Clean build `--clean-first` `/W4 /WX`, `10/10` CTest PASS, `0` leaks, strict gate PASS, dual review PASS trước local commit.
