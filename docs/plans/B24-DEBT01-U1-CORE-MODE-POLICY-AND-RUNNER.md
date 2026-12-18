# Plan: `B24-DEBT01-U1-CORE-MODE-POLICY-AND-RUNNER` (`R3`)
Trạng thái: R3_SIM_SIGNED_OFF_CONSOLIDATED_ON_MAIN (debt/b24-u1-core-mode-policy @ 978dc1f4 -> repo-controller-app main @ 116ad0b9)
Last updated: 2026-12-10

## 1. Mục tiêu, Quyết định đã khóa & Scope Fence
- **Task ID / Risk Tier:** `B24-DEBT01-U1-CORE-MODE-POLICY-AND-RUNNER` (`R3` — chạm lớp kiểm soát chế độ vận hành `MANUAL_T1`/`MANUAL_T2`/`AUTO`/`EXT` & khóa liên động an toàn motion/weld; bắt buộc 4 nhóm test `R3`, Dual Read-Only Review `2/2 READY`, và **Human Safety Review `R3 Simulation`** trước khi merge `main`).
- **Worktree / Nhánh đích:** `debug_output/B24-DEBT01/app-u1-mode-policy-wt`, nhánh `debt/b24-u1-core-mode-policy` (từ `repo-controller-app main @ 8c20da03`).
- **3 Quyết định thiết kế đã khóa:**
  - **`1A` (`MANUAL_T2`):** Chỉ cho phép **chạy thử chương trình dry-run** ở tốc độ lập trình (`AutoLimits`) khi thỏa đồng thời `user_saf_closed && deadman_held` + watchdog keepalive còn hạn; **cấm tuyệt đối** hồ quang hàn thật (`MODE_FORBIDDEN`), cấm manual jog (`JOG_JOINT`/`JOG_CARTESIAN`), cấm `START_HOMING`, cấm `BSTEP`, cấm `RECORD_WAYPOINT`/teach và cấm manual DO (`SetDigitalOutputSafe`). Nhả deadman, quá hạn watchdog hoặc mở `user_saf` giữa chừng → `STOPPING_HOLD` (`STOP 2`) ngay trên chu kỳ 1 ms kế tiếp.
  - **`2A` (`EXT`):** Cho phép `SetOperationMode(OperationMode::EXT)` khi `IDLE` (không lỗi/không chuyển động), nhưng khóa **fail-closed** (`aut_ext_motion_permitted = false` mặc định) mọi lệnh motion/job/burst/weld (`MODE_FORBIDDEN`) cho tới khi thỏa đồng thời `user_saf_closed && aut_ext_motion_permitted`. Mất quyền `aut_ext_motion_permitted` hoặc mở `user_saf` giữa chừng → `STOPPING_HOLD` (`STOP 2`) ngay và cắt hồ quang tức thì.
  - **`3A` (`VLA_STREAM`):** Giữ `StartVlaStream` (`ACTIVE_LEAF_SKILL`) chỉ cho `OperationMode::AUTO` (kèm `user_saf_closed`), bác fail-closed `MANUAL_T1`/`MANUAL_T2`/`EXT`.
- **Files Allowed (chỉ trong `repo-controller-app`, `PROD_DIFF <= 250 L`, mọi `.hpp < 100 L`, mọi `.cpp <= 500 L`):**
  - `include/robotcontroller/jobs/OperationModePolicy.hpp` (mới, `< 70 L`, `noexcept`, `0`-heap)
  - `include/robotcontroller/jobs/MotionSimRunner.hpp` (`< 100 L`)
  - `src/jobs/MotionSimRunner.cpp` (`<= 500 L`)
  - `src/jobs/JobManager.cpp` (`<= 500 L`)
  - `src/welding/WeldProcessController.cpp`
  - `src/exec/HybridBurstOrchestrator.cpp` (`<= 500 L`)
  - `tests/test_b24_debt01_mode_policy_r3.cpp` (mới, 4 nhóm `R3`)
  - Phụ lục 2 tệp test được chủ dự án duyệt đích danh (`2026-12-10`): `tests/test_motion_jog_sim.cpp` (nâng cấp dòng 39–40 thành assertion 1A/2A + enum ngoài biên chặt hơn) & `tests/test_ipc_e2e_slice.cpp` (nâng cấp dòng 120 thành assertion 1A chặt hơn, không xóa/nới kiểm tra cũ).
  - *(Không cần sửa `CMakeLists.txt` vì `file(GLOB ... tests/test_*.cpp)` tự nhận target mới.)*
- **Scope OUT:** `0` sửa 8 sibling repos (3 repo lõi `SafetyShield`/`RtCycle`, `repo-perception-ai`, 4 repo HMI), `0` sửa IPC coordinators (Unit 2 `B24-DEBT01-U2`), `0` sửa 9 file niêm phong / `ADR-001..011`, `0` xóa file, `0` merge `main`, `0` push remote, giữ **`PENDING_LINUX_HW`**.

## 2. Thiết kế Kỹ thuật & Bất biến An toàn
1. **`include/robotcontroller/jobs/OperationModePolicy.hpp` (`< 70 L`, `noexcept`, `0`-heap):**
   - Định nghĩa `enum class OperationMode : uint8_t { MANUAL_T1 = 0, AUTO = 1, MANUAL_T2 = 2, EXT = 3 }` (di chuyển từ `MotionSimRunner.hpp` sang header độc lập và `#include` lại trong `MotionSimRunner.hpp` để không phá vỡ bất kỳ include cũ nào, giữ `MotionSimRunner.hpp < 100 L`!).
   - Định nghĩa POD `CellInterlockState { bool user_saf_closed = true; bool deadman_held = false; bool aut_ext_motion_permitted = false; }`.
   - Các predicate đơn nguồn chân lý (`constexpr noexcept`):
     - `IsKnownOperationMode(mode)` (`0..3`), `IsManualMode(mode)` (`T1 || T2`), `IsAutoOrExtMode(mode)` (`AUTO || EXT`)
     - `RequiresT1SpeedCap(mode)` (`T1`)
     - `AllowsManualTeachOrJog(mode)` (`T1`), `AllowsBstep(mode)` (`T1`), `AllowsManualDigitalOutput(mode)` (`T1`)
     - `AllowsProgramPreflight(mode)` (`IsKnownOperationMode(mode)`)
     - `AllowsLiveWeldArc(mode)` (`AUTO || EXT`), `AllowsDryRunWeld(mode)` (`IsKnownOperationMode(mode)`)
     - `AllowsVlaActiveStream(mode, il)` (`mode == AUTO && il.user_saf_closed`)
     - `RequiresUserSafClosed(mode)` (`T2 || AUTO || EXT`)
     - `RequiresDeadmanHold(mode)` (`T2`)
     - `RequiresAutExtPermission(mode)` (`EXT`)
     - `IsModeMotionPermitted(mode, il)`: `T1 -> true`; `T2 -> il.user_saf_closed && il.deadman_held`; `AUTO -> il.user_saf_closed`; `EXT -> il.user_saf_closed && il.aut_ext_motion_permitted`; khác → `false`.
     - `AllowsJobStart(mode, allow_manual_dry_run, il)`: `IsKnownOperationMode(mode) && IsModeMotionPermitted(mode, il) && (IsAutoOrExtMode(mode) || allow_manual_dry_run)`.
2. **`MotionSimRunner.{hpp,cpp}` (`<= 99 L` / `<= 500 L`):**
   - Thêm `SetUserSafClosed(bool)`, `SetDeadmanHeld(bool)` (khi `true` đồng thời làm mới `last_jog_keepalive_ns_ = sim_now_ns_`), `SetAutExtMotionPermitted(bool)`, `Interlocks()`, `IsModeMotionPermitted()`.
   - `LoadRobotPackageFromFile` & `ResetFaultWhenHardwareSafe`: đặt `interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false;` (fail-closed; bảo toàn `user_saf_closed` hiện có hoặc mặc định `true` khi khởi tạo).
   - `SetOperationMode(mode)`: dùng `IsKnownOperationMode(mode)` (enum ngoài biên → `UNSUPPORTED_MODE`); kiểm `configured_`/`FAULT_LATCHED`/`IDLE`+`zero velocity`; rời `EXT` tự xóa `aut_ext_motion_permitted = false`, rời `MANUAL_T2` tự xóa `deadman_held = false` (và vào `MANUAL_T2` luôn reset `deadman_held = false` buộc giữ lại tường minh).
   - `CheckJogReady` dùng `AllowsManualTeachOrJog(mode)` (giữ T1-only cho `StartHoming`, `StartJogJoint`, `StartJogCartesian`).
   - Mọi `StartPlannedTrajectory`, `StartPlannedMultiAxisTrajectory`, `StartDiscreteTrajectory`, `StartMultiAxisDiscreteTrajectory`, `StartBurstStepTracking`: chặn fail-closed `MODE_FORBIDDEN` qua `CheckModeMotionPermitted()` (tự chốt `deadman_held = false` nếu watchdog T2 đã quá hạn; **tuyệt đối không** tự reset `last_jog_keepalive_ns_` trong các hàm `Start*` để tránh giả mạo keepalive qua ranh giới segment/burst — chỉ `SetDeadmanHeld(true)` và `RefreshJogKeepalive()` được gia hạn).
   - Chống mất cạnh bounce (`interlock_trip_`): khi đang `TRAJECTORY_ACTIVE`, mọi lần hạ `SetUserSafClosed(false)` / `SetDeadmanHeld(false)` / `SetAutExtMotionPermitted(false)` đều chốt `interlock_trip_ = true` (chặn bounce `false -> true` `< 1 ms` trước `StepCycle()`) và chỉ xóa khi đã phanh dừng hẳn về `IDLE` / `LoadRobotPackageFromFile` / `ResetFaultWhenHardwareSafe`. Vào `FAULT_LATCHED` lập tức xóa sạch `deadman_held`/`aut_ext_motion_permitted`/`interlock_trip_`.
   - `StartVlaStream`: kiểm `AllowsVlaActiveStream(mode_, interlocks_) && !interlock_trip_` (**3A**).
   - `SetActiveSeamOffset` & `StepCycle` seam apply: `AllowsLiveWeldArc(mode_) && IsModeMotionPermitted()`.
   - `StepCycle`: luôn kiểm quá hạn watchdog `MANUAL_T2` ở **mọi trạng thái** (kể cả `IDLE` / `WAITING_IO`) để latch `interlocks_.deadman_held = false`; khi `state_ == TRAJECTORY_ACTIVE` mà `!IsModeMotionPermitted()` hoặc quá hạn watchdog T2 → chốt `interlock_trip_ = true`, xóa seam/tracker, chuyển `STOPPING_HOLD` (`STOP 2`) ngay lập tức (nhánh VLA gọi `vla_engine_->RequestStop2("interlock_lost")`) và ghi log sự kiện an toàn.
3. **`JobManager.cpp` (`<= 500 L`):**
   - `RecordCurrentWaypoint`: dùng `AllowsManualTeachOrJog(runner_.Mode())` (T1-only).
   - `LoadAndPreflightJob` & `LoadContinuousSegmentsJob`: dùng `AllowsProgramPreflight(pf_mode)` & `RequiresT1SpeedCap(pf_mode)` (T2/AUTO/EXT dùng `AutoLimits`).
   - `StartJob`: dùng `AllowsJobStart(runner_.Mode(), allow_t1_dry_run, runner_.Interlocks())` (T1/T2 bắt buộc dry-run + interlock, AUTO/EXT bắt buộc interlock).
   - `ResumeJob`: kiểm `!AllowsJobStart(runner_.Mode(), IsManualMode(runner_.Mode()), runner_.Interlocks())` → `MODE_FORBIDDEN`; dùng `RequiresT1SpeedCap(preflight_mode_)`.
4. **`WeldProcessController.cpp`:**
   - `RequestArcStart` & `StepCycle`: dùng `jobs::AllowsLiveWeldArc(ctx.mode)` (`AUTO || EXT`) và `jobs::AllowsDryRunWeld(ctx.mode)` (`T1 || T2 || AUTO || EXT`), bảo đảm `MANUAL_T2` cấm tuyệt đối live arc (`MODE_FORBIDDEN` / `MODE_VIOLATION`).
5. **`HybridBurstOrchestrator.cpp` (`<= 500 L`):**
   - `SetStepMode` & `StepBackwardHoldLease`: dùng `jobs::AllowsBstep(runner_.Mode())` (T1-only).
   - `SetDigitalOutputSafe`: dùng `!jobs::AllowsManualDigitalOutput(runner_.Mode())` → `MODE_FORBIDDEN` (T1-only, chặn T2/AUTO/EXT).
   - `PrepareReturnBridge` / `LaunchSamples` / `PreflightAndLaunchBurst`: dùng `jobs::RequiresT1SpeedCap(runner_.Mode())`.
   - `StartProgram` & `IpcResumeJob`: chặn `MODE_FORBIDDEN` nếu `(runner_.Mode() == MANUAL_T2 && !dry_run_)` hoặc `!runner_.IsModeMotionPermitted()`.
   - `WELD_BARRIER ARC_START` & `pending_seam_ignite_`: dùng `jobs::AllowsLiveWeldArc(runner_.Mode())`.
   - `StepTick1ms`: khi đang chạy/chờ/bật hồ quang mà `(runner_.Mode() == MANUAL_T2 && !dry_run_) || !runner_.IsModeMotionPermitted()` → `FaultClosed(OrchestratorStatus::MODE_FORBIDDEN, "CELL_MODE_INTERLOCK_LOST", ...)` cắt hồ quang tức thì và dừng `STOP 2`.

## 3. Kế hoạch TDD Red-Green & 4 Nhóm Kiểm chứng `R3`
1. **Red Phase:** Tạo `tests/test_b24_debt01_mode_policy_r3.cpp` (4 nhóm `R3`: Unit toàn ma trận 4 chế độ + chuyển chế độ + 1A/2A/3A + `JobManager`/`WeldProcessController`/`HybridBurstOrchestrator`, Property bất biến toàn bộ 256 giá trị `uint8_t` của `OperationMode` × 8 tổ hợp `CellInterlockState`, Fuzz 10,000 bước ngẫu nhiên chuyển chế độ/nhả deadman/mở `user_saf`/rớt `aut_ext` kiểm `0` live arc leak & `0` chuyển động trái phép, Timing `IsModeMotionPermitted`/`AllowsJobStart` `p50 < 1 µs`, `p99 < 10 µs`) + cập nhật 2 tệp test được duyệt; biên dịch trên code gốc (chỉ thêm stub compile hoặc đo fail hành vi trên runner/job/weld/burst chưa sửa) và xác nhận Red FAIL đúng triệu chứng.
2. **Green Phase:** Triển khai đầy đủ mã nguồn theo mục 2, giữ `PROD_DIFF <= 250 L`, mọi `.hpp < 100 L`, mọi `.cpp <= 500 L`.
3. **Verification:** Build MSVC Release `/W4 /WX` `0W/0E` liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`; chạy `test_b24_debt01_mode_policy_r3 --gtest_repeat=3` + `test_motion_jog_sim` + `test_ipc_e2e_slice` + `test_job_manager` + `test_weld_process_controller` + `test_hybrid_burst_orchestrator_isr` + `test_burst_tracker_and_bstep` + `test_spline_cell_ipc_and_debt01` + `test_v6_u6a_servo_stream_vla_r3` + `./scripts/gate_local.sh --strict` PASS `9/9`.
4. **Review & Handover:** Gọi song song Dual Independent Read-Only Review (`brand-spec-reviewer` & `brand-code-reviewer`, `2/2 VERDICT: READY`), re-verify sau lần sửa cuối, local commit trên `debt/b24-u1-core-mode-policy`, cập nhật checkpoint/`CURRENT_STATE.md`/`DEBT.md`, và **dừng chờ Human Safety Review (`R3 Simulation`)**.
