# Plan: `B24-DEBT01-U2B-SECONDARY-IPC-AND-KUKA-E2E` (`R3`)
Trạng thái: R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN (merged --no-ff into repo-controller-app main @ c89a9256 & repo-hmi-kuka main @ 6ae88de2; B24-DEBT-01 CLOSED; PENDING_LINUX_HW)
Last updated: 2026-12-10

## 1. Mục tiêu & Scope Fence đã duyệt
- **Task ID / Risk Tier:** `B24-DEBT01-U2B-SECONDARY-IPC-AND-KUKA-E2E` (`R3` — hoàn tất đồng bộ 7 tệp IPC phụ trên `repo-controller-app` với `OperationModePolicy` + siết guard ghi `DO` chỉ `MANUAL_T1` và nâng cấp Live 3-Process E2E đủ 4 chế độ trên `repo-hmi-kuka` để đóng trọn `B24-DEBT-01`).
- **Worktrees / Nhánh đích:**
  - `debug_output/B24-DEBT01/app-u2b-secondary-ipc-wt`, nhánh `debt/b24-u2b-secondary-ipc` (từ `repo-controller-app main @ f3f5eeee`)
  - `debug_output/B24-DEBT01/kuka-u2b-mode-e2e-wt`, nhánh `debt/b24-u2b-kuka-e2e` (từ `repo-hmi-kuka main @ 597d1a56`)
- **Files Allowed (tổng `PROD_DIFF <= 90 L`, mọi `.cpp <= 500 L`):**
  - `repo-controller-app` (`PROD_DIFF <= 65 L`):
    - `src/ipc/NabotWeldAndDiagIpcModule.cpp` (`388 L`)
    - `src/ipc/PositionerRtcpCoordinator.cpp` (`491 L`)
    - `src/ipc/MultiSeamCadZoneCoordinator.cpp` (`375 L`)
    - `src/ipc/ScanToWeldCoordinator.cpp` (`436 L`)
    - `src/ipc/SeamTrackingIpcCoordinator.cpp` (`301 L`)
    - `src/ipc/Wave8CellOpsCoordinator.cpp` (`429 L`)
    - `src/ipc/WorkcellPoseCalibCoordinator.cpp` (`337 L`)
    - `tests/test_b24_debt01_u2b_secondary_ipc_r3.cpp` (mới, đủ 4 nhóm `R3`, `0` xóa/nới test cũ)
  - `repo-hmi-kuka` (`PROD_DIFF <= 25 L`):
    - `src/RobotHmi.Kuka.App/Hmi/Bridge/GenericDaemonIpcAdapter.cs`
    - `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.Extended.cs`
    - `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaThreeProcessLiveE2eTests.cs`
    - `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaBridgeR3SafetyTests.cs`
- **Scope OUT:** `0` sửa 7 sibling repos còn lại (`repo-contracts`, `repo-hardware`, `repo-core-kernel`, `repo-perception-ai`, `repo-hmi`, `repo-hmi-cobot`, `repo-hmi-studio`), `0` sửa `VlaStreamIpcModule.cpp` (`3A`), `0` sửa `.hpp` / `CMakeLists.txt` / 9 file niêm phong / `ADR-001..011`, `0` xóa file, `0` merge `main`, `0` push remote, giữ **`PENDING_LINUX_HW`**.

## 2. Thiết kế Kỹ thuật
1. **`repo-controller-app` (`<= 65 L` diff, bám sát đơn nguồn chân lý `OperationModePolicy.hpp`):**
   - `NabotWeldAndDiagIpcModule.cpp:332`: `SET_DIGITAL_OUTPUT_SAFE` đổi sang `!jobs::AllowsManualDigitalOutput(ctx_.runner.Mode())` (`MANUAL_T1`-only theo `1A`, chặn `MANUAL_T2`/`AUTO`/`EXT` ngay tại tầng IPC).
   - `PositionerRtcpCoordinator.cpp`: dùng `jobs::RequiresT1SpeedCap(runner_.Mode())` tại `L176/178/312`, `jobs::AllowsManualTeachOrJog` (`is_pos`, `L376`), `jobs::AllowsProgramPreflight` (`is_rtcp`, `L377`); tại `START_JOB` (`L301`) dùng `!jobs::AllowsJobStart(runner_.Mode(), dry_run, runner_.Interlocks()) || !runner_.IsModeMotionPermitted() || (!dry_run && !jobs::AllowsLiveWeldArc(runner_.Mode()))`; tại `RESUME_JOB` (`L333`) hậu kiểm `!runner_.IsModeMotionPermitted() || (!rtcp_dry_run_ && !jobs::AllowsLiveWeldArc(runner_.Mode()))`; tại `StepRtcpJobCycle` (`L451`) thu hồi `PAUSED` -> `STOPPED` và phục hồi `SpeedOverride` qua `StopActiveRtcpForGate` khi `runner` rời `TRAJECTORY_ACTIVE` do nhả deadman/mất interlock, và tại `L479-484` ngăn chuyển nhầm sang `COMPLETED` (hoặc ghi log `"rtcp_job_completed"`) khi `runner` tụt về `IDLE` do đứt interlock/chưa chạm đích `q_steps.back()`.
   - `MultiSeamCadZoneCoordinator.cpp`: dùng `RequiresT1SpeedCap` (`L58/341`) + `AllowsManualTeachOrJog` (`L80/85/92/177`) + `AllowsProgramPreflight` (`L178`).
   - `ScanToWeldCoordinator.cpp`: dùng `RequiresT1SpeedCap` (`L149`), `AllowsJobStart && (dry || AllowsLiveWeldArc)` (`L284`), `AllowsManualTeachOrJog` (`L301`), `AllowsProgramPreflight` (`L302`).
   - `SeamTrackingIpcCoordinator.cpp`: dùng `jobs::AllowsLiveWeldArc(runner_.Mode())` (`AUTO || EXT`) tại `L136`, `L159`, và `jobs::AllowsLiveWeldArc(runner_.Mode()) && runner_.IsModeMotionPermitted()` tại `L175` (khớp 1-1 `MotionSimRunner::SetActiveSeamOffset`).
   - `Wave8CellOpsCoordinator.cpp`: dùng `AllowsProgramPreflight` (`L265`), `RequiresT1SpeedCap` (`L363`), `IsManualMode` cho `PreflightRtcpJobGate` (`L364`) và `allow_t1_dry_run` của `APPROVED_CAP_REWORK_PASS` (`L413` — bảo đảm rework ở `MANUAL_T2` bắt buộc dry-run), khóa phản hồi telemetry `skill_arc_enabled` (`L168`) & `arc_enabled` (`L425`) theo `&& jobs::AllowsLiveWeldArc(wb.runner.Mode())`, đồng thời đẩy kiểm `!wb.runner.IsModeMotionPermitted()` lên `L402` trước cả nhánh `APPROVED_CAP_REWORK_PASS` lẫn nhánh `else if (auto_start)` (không làm bẩn `submit_` và không xóa đề xuất rework khi mất interlock) và giữ `SUBMIT_RESET`/`DISARM_CIA402`/`CONFIGURE_SUBMIT_TASK`/`ACK_BEAD_DEFECT` chỉ `MANUAL_T1`.
   - `WorkcellPoseCalibCoordinator.cpp`: dùng `AllowsManualTeachOrJog` (`L117`) và `AllowsProgramPreflight` (`L118`).
2. **`repo-hmi-kuka` (`<= 25 L` diff):**
   - `GenericDaemonIpcAdapter.cs:188,243-244` & `HmiSimOpTranslator.Extended.cs:446-447`: siết quyền ghi `DO` (`WritePermitted`, `SetIoOutputAsync`, `HMI_SIM IO_WRITE`) từ `ManualT1 or ManualT2` về chỉ **`CellOperatingMode.ManualT1`** (`MODE_FORBIDDEN_REQUIRES_T1`, khớp `1A` và `BackwardStepAsync:274`).
   - `KukaBridgeR3SafetyTests.cs`: bổ sung ca unit R3 xác nhận trong `ManualT2` thì `GetIoStateAsync().WritePermitted == false`, `SetIoOutputAsync` trả `MODE_FORBIDDEN_REQUIRES_T1`, và `HMI_SIM IO_WRITE` trả `MODE_FORBIDDEN_REQUIRES_T1` (đồng thời `ManualT1` vẫn ghi `DO` hợp lệ).
   - `KukaThreeProcessLiveE2eTests.cs:201-213`: nâng cấp kiểm thử sống trên `robotcontroller_daemon.exe` thật cho đủ **4 chế độ `T1 -> T2 -> AUT -> AUT_EXT -> T1`**, xác minh ở `T2` từ chối jog & ghi `DO` (`WritePermitted == false`, `IO_WRITE` fail, `SetIoOutputAsync` fail), và ở `AUT_EXT` giữ fail-closed trước handshake PLC (`START_JOB` fail).

## 3. Kế hoạch TDD Red-Green & Kiểm chứng Bắt buộc (`R3`)
1. **Red Phase:** Tạo `tests/test_b24_debt01_u2b_secondary_ipc_r3.cpp` (đủ 4 nhóm `R3`: Unit cho cả 7 coordinator trên `T1`/`T2`/`AUTO`/`EXT`, Property ma trận 4 chế độ × interlocks × dry_run trên `SET_DIGITAL_OUTPUT_SAFE` / RTCP / SeamTrack / TypedSkill, Fuzz 1,500 chuỗi lệnh hỗn hợp 7 coordinator kiểm `0` crash / `0` live arc ở `T1`/`T2` / `0` DO ở `T2`, Timing `< 500 µs` p50 / `< 5000 µs` p99) và thêm test `T2` DO + live 4-mode trên `repo-hmi-kuka`; chạy trước khi sửa code sản phẩm để xác nhận Red FAIL đúng triệu chứng.
2. **Green Phase:** Sửa 7 file `.cpp` (`<= 65 L`) & 2 file `.cs` (`<= 25 L`), đảm bảo mọi `.cpp <= 500 L`.
3. **Verification:**
   - C++ (`debug_output/B24-DEBT01/app-u2b-build`, liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`): MSVC Release `/W4 /WX` `0W/0E`; `test_b24_debt01_u2b_secondary_ipc_r3 --gtest_repeat=3`; `9/9` CTest hồi quy PASS.
   - KUKA (`debug_output/B24-DEBT01/kuka-u2b-mode-e2e-wt`): Release build `0W/0E`; full `dotnet test` + **Live 3-Process E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1` trỏ `ROBOTHMI_DAEMON_EXE` tới `app-u2b-build/Release/robotcontroller_daemon.exe`)** PASS; `verify_kuka_isolation_gate.ps1` PASS.
   - `./scripts/gate_local.sh --strict` PASS `9/9`.
4. **Dual Review & Local Commit:** Gọi song song `brand-spec-reviewer` & `brand-code-reviewer` (`2/2 VERDICT: READY`), re-verify sau sửa cuối, local commit trên `debt/b24-u2b-secondary-ipc` & `debt/b24-u2b-kuka-e2e`, cập nhật checkpoint/`CURRENT_STATE.md`/`DEBT.md`, và **dừng chờ Human Safety Review (`R3 Simulation`)**.
