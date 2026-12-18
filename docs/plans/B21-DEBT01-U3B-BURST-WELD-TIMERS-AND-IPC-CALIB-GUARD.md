# Kế hoạch triển khai `B21-DEBT01-U3B-BURST-WELD-TIMERS-AND-IPC-CALIB-GUARD`

Trạng thái: FEATURE_COMMIT_READY_AWAITING_HUMAN_SAFETY_REVIEW_R3_SIM (`63bdc1cb` trên `feat/b21-debt01-u3b-burst-weld-timers-ipc`, Dual Review `2/2 READY` `0/0/0/0`)
Last updated: 2026-12-13

## 1. Mục tiêu & phân tầng rủi ro
- **Task ID:** `B21-DEBT01-U3B-BURST-WELD-TIMERS-AND-IPC-CALIB-GUARD`
- **Risk Tier:** `R3` (Welding process timers, arc/gas fail-closed interlocks, IPC calibration guards) — **bắt buộc Dual Independent Read-Only Review `2/2 READY` và cổng dừng Human Safety Review (`R3 Simulation`) trước khi merge vào `main`**.
- **Mục tiêu:**
  1. Đóng nốt phần cuối cùng `#2b` của `B21-DEBT-01` (`4/5` phần trước đã đóng trên `repo-controller-app main @ 24b79d23`): đưa đầy đủ máy trạng thái hàn thực (`PREFLOW`, `IGNITING`, `ARC_ACTIVE`, `CRATER_FILL`, `POSTFLOW`, `FAULT_LATCHED`) kèm timeout đánh lửa (`ignition_timeout_ns`), debounce/cắt mất hồ quang (`arc_loss_timeout_ns`), phát hiện phản hồi cũ (`stale_feedback_ns`), giữ mỏ đứng yên trong pha `PREFLOW`/`IGNITING`/`CRATER_FILL`, và cắt hồ quang 0 tick rò trên mọi ngắt khẩn cấp vào luồng `HybridBurstOrchestrator`.
  2. Bổ sung hỗ trợ `arc_loss_timeout_ns` (tương thích ngược 100%: `0 ns` cắt ngay tick đầu) cho `WeldProcessController`.
  3. Đồng bộ `OrchestratorSnapshot` (`weld_state`, `weld_fault_code`), log `D3` `WeldWorkflowCoordinator::RecordBurstWeldSample`, payload `STATUS` (`burst_weld_state`, `burst_weld_fault_code`), và `GET_WELD_STATE` trên `NabotWeldAndDiagIpcModule`.
  4. Đóng `B21-DEBT01-U3A-DEBT-01 #1` (`D4=A` + `A3`): chặn `CalibCorrupt()` cho tế bào có trục ngoài tại `SplineMultipassCellCoordinator::PreflightRtcpJobGate` (`IO_ERROR` / `"corrupt_positioner_calib_registry"`) và chặn `BUSY` 6 lệnh mutator thật (`START_POSITIONER_CALIB`, `RECORD_POSITIONER_POINT`, `FINISH_POSITIONER_CALIB`, `CALIBRATE_EXTERNAL_ROOT_4PIN`, `CONFIGURE_WORKSPACE_ZONES`, `CONFIGURE_TOOL_PAYLOAD`) trong `BurstProgramAndIoIpcModule::TryInterceptPre` khi burst đang chạy hoặc `PAUSED`/`paused_in_seam`/`postflow_gas_active`.

## 2. Nhánh / worktree & Scope Fence đã duyệt
- **Worktree:** `debug_output/B21-DEBT01-U3B/app-wt` (branch `feat/b21-debt01-u3b-burst-weld-timers-ipc`, parent `24b79d23`).
- **Build dir:** `debug_output/B21-DEBT01-U3B/build` (MSVC 2022 x64 Release `/W4 /WX`, liên kết `debug_output/REAL-ROBOT/reloc_u1_consolidated`).
- **Files Allowed (11 product files + 1 new R3 test + 3 existing test timing waits, trần product diff `< 800 L`, mục tiêu `~420–500 L`, 100% CRLF):**
  1. `include/robotcontroller/welding/WeldProcessController.hpp` (`< 100 L`)
  2. `src/welding/WeldProcessController.cpp` (`<= 450 L`)
  3. `src/exec/BurstWeldProcessInternal.hpp` *(mới, auto-glob, `<= 70 L`)*
  4. `src/exec/BurstWeldProcessInternal.cpp` *(mới, auto-glob, `<= 220 L`)*
  5. `include/robotcontroller/exec/HybridBurstOrchestrator.hpp` (`< 100 L`)
  6. `src/exec/HybridBurstOrchestrator.cpp` (`<= 500 L`)
  7. `src/ipc/WeldWorkflowCoordinator.cpp` (`<= 550 L`)
  8. `src/ipc/CellSharedContext.cpp` (`<= 165 L`)
  9. `src/ipc/NabotWeldAndDiagIpcModule.cpp` *(đã duyệt `A2`, `<= 420 L`)*
  10. `src/ipc/BurstProgramAndIoIpcModule.cpp` (`<= 440 L`)
  11. `src/ipc/SplineMultipassCellCoordinator.cpp` (`<= 425 L`)
  12. `tests/test_b21_debt01_u3b_weld_timers_r3.cpp` *(mới, 4 nhóm test `R3`: Unit / Property / Fuzz >= 10k / Timing)*
  13. Điều chỉnh đúng 4 dòng nhịp chờ `preflow` (`A1`, `0` xóa/nới assertion an toàn) + 1 dòng tỷ trọng bước thời gian fuzz (`A4`, `L769`: `rng() % 14u` -> `rng() % 18u`, `0` xóa/nới assertion): `tests/test_b24_debt01_mode_policy_r3.cpp` (`L410-420`, `L769`), `tests/test_b24_debt01_u2a_ipc_autext_r3.cpp` (`L576`, `L1175`), `tests/test_ipc_v11_modules_and_compat.cpp` (`L277`).
- **Scope OUT:** `0` sửa `SafetyShield.*`, `RtCycle.*`, `BurstPreflightPipeline.*`, `BurstTrajectoryBuildersInternal.*`, `BurstStepTrackerN.*`, `BackwardTraceRingBuffer.*`, `CMakeLists.txt`, 8 sibling repos, 9 file niêm phong, `ADR-001..012`; `0` xóa file trên `E:` (`D5=A`); `0` merge vào `main` trước Human Safety Review (`R3 Simulation`); `0` push remote; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 3. Bất biến an toàn & máy trạng thái hàn Burst (`D1=A`, `D2=A`, `D3=A`)
| Pha (`WeldState`) | `gas_valve_cmd` | `arc_enable_cmd` | Chuyển động robot | Điều kiện chuyển tiếp / Fail-closed |
|---|---|---|---|---|
| `IDLE` | `false` | `false` | Tự do (non-weld) | Vào `PREFLOW`/`IGNITING` khi launch seam `MOTION_BURST` (không `dry_run`, không bridge). |
| `PREFLOW` | `true` | `false` | **Đứng yên (`0 mm`)** | Kiểm tra `stale_feedback_ns`, `gas_pressure_ok`, `power_source_fault`, `E-STOP`, mode, override. Hết `preflow_ns` → `IGNITING`. |
| `IGNITING` | `true` | `true` | **Đứng yên (`0 mm`)** | Chờ `fb.arc_established == true` → `ARC_ACTIVE` (mới bắt đầu `StartBurstStepTracking`). Quá `ignition_timeout_ns` → `FAULT_LATCHED` (`ARC_IGNITION_TIMEOUT`, `0 mm` chạy). |
| `ARC_ACTIVE` | `true` | `true` | Streaming quỹ đạo | Mỗi tick 1 ms kiểm feedback freshness, gas, power fault, `arc_established` với `arc_loss_timeout_ns` (`0 ns` cắt ngay tick 1; `>0` debounce `< timeout` & cắt ngay `>= timeout`). `ArcSwitch` cập nhật setpoint nóng. |
| `CRATER_FILL` | `true` | `true` (setpoint crater) | **Đứng yên (`0 mm`)** | Chỉ vào trên `ARC_END` bình thường khi `crater_fill_ns > 0`. Vẫn giám sát `arc_loss_timeout_ns`, gas, power, stale, E-STOP, mode, override. Hết `crater_fill_ns` → `POSTFLOW`/`IDLE`. |
| `POSTFLOW` | `true` | `false` | Xả khí hậu hàn | Hết `postflow_ns` (hoặc đổi sang manual mode khi paused) → `IDLE` (`gas=false`). |
| `FAULT_LATCHED` | `false` | `false` | Dừng khẩn (`RequestHoldStop`) | Không auto-restart; cắt cả gas & hồ quang ngay tick 0. |

- **Ngắt khẩn cấp / tạm dừng (`ISR BRAKE`, `RequestArcStopSafe`, `IpcPauseJob`, `E-STOP`, `SpeedOverride <= 0`, `ResetProgram`, mất mode interlock):** cắt `arc_enable_cmd = false` ngay tick 0 (`0` tick rò hồ quang), **bỏ qua `CRATER_FILL`**, giữ nguyên `paused_in_seam` + dual-gate `AcknowledgeWeldInterrupt(true)` + cầu PTP về `$POS_RET` tách hẳn khỏi phần seam còn lại (`bridge_to_seam_active_`, `arc=false`, `gas=false` trên cầu, chạy đủ `PREFLOW -> IGNITING -> ARC_ACTIVE` tại `$POS_RET`).
- **`DRY_RUN`:** `gas=false`, `arc=false`, `power_source_locked_off=true`, `weld_state=IDLE`, không dwell đứng yên.

## 4. Kế hoạch TDD & Cổng nghiệm thu `R3`
1. **TDD Red:** Tạo `tests/test_b21_debt01_u3b_weld_timers_r3.cpp` (4 nhóm Unit / Property / Fuzz >= 10,000 / Timing), chạy trên nền `24b79d23` chứng minh fail xác định cho timer/IPC mới.
2. **Triển khai Green:** Sửa đúng 11 file sản phẩm + 4 dòng nhịp chờ ở 3 file test cũ; chuẩn hóa CRLF (`LF_ONLY_TOTAL = 0`) trên 100% file chạm tới; xác minh `TOTAL_PROD_DIFF < 800 L`, `HybridBurstOrchestrator.hpp < 100 L`, `HybridBurstOrchestrator.cpp <= 500 L`.
3. **Kiểm chứng (`PATH` tiền tố `reloc_u1_consolidated\core_kdl_on\bin;C:\vcpkg\installed\x64-windows\bin` để 0 hộp thoại DLL):**
   - Build MSVC Release `/W4 /WX` (`0W/0E`).
   - `--gtest_repeat=3` trên bộ R3 mới và các bộ hồi quy cốt lõi (`100% PASS`).
   - Full CTest tuần tự (`-j1`) trên `debug_output/B21-DEBT01-U3B/build`.
   - `./scripts/gate_local.sh --strict` tại root (`LOCAL_GATE: PASS 9/9`).
4. **Dual Independent Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` (`2/2 VERDICT: READY`, `0 BLOCKER / 0 MAJOR`); re-verify đầy đủ sau lần sửa cuối.
5. **Local Commit & Cổng dừng `R3`:** Local commit trên `feat/b21-debt01-u3b-burst-weld-timers-ipc`, cập nhật checkpoint/`CURRENT_STATE.md`/`DEBT.md`, rồi **DỪNG** trình gói bằng chứng Human Safety Review (`R3 Simulation`) trước khi merge vào `main`.
