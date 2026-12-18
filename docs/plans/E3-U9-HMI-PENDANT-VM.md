# Plan: E3-U9-HMI-PENDANT-VM — Teach Pendant Safety ViewModel, Deadman Coordinator & 2-Step Fault Recovery (`M-HMI`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B7 (`E3-HMI-B7-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U9-HMI-PENDANT-VM` (Unit 4/5 của Batch B7 `E3-HMI-B7-V4`)
- **Risk:** `R3` (logic an toàn phía Pendant cho công tắc Deadman 3 trạng thái/nhấn-giữ, bơm `JOG_KEEPALIVE`, ngắt khẩn khi mất focus/mất kết nối, khóa hiển thị an toàn giả và quy trình xác nhận 2 bước `ACKNOWLEDGE_SAFETY_FAULT`; bắt buộc `./scripts/gate_local.sh --strict` PASS, đủ 4 nhóm kiểm chứng Unit/Property/Fuzz/Timing trên `.NET 8`, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-hmi`, parent = HEAD của `E3-U8-HMI-IPC-CLIENT` → nhánh `e3/hmi-pendant-vm` tại `debug_output/E3-HMI-B7-V4/u9-hmi-vm-wt/repo-hmi` (`local_commit: true`, `0` xóa file, không chạm 6 repo gốc hay 9 file niêm phong).
- **Files Allowed (4 files trên `repo-hmi`, tổng diff <= 800 dòng):**
  1. `src/RobotHmi.Protocol/JogDeadmanCoordinator.cs` *(mới, < 220 dòng)*
  2. `src/RobotHmi.Protocol/PendantViewModel.cs` *(mới, < 380 dòng)*
  3. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs` *(mới, < 250 dòng)*
  4. `tests/RobotHmi.Tests/Program.cs` *(đăng ký suite mới)*
- **Scope OUT:** Không chạm 6 repo gốc hay 9 file niêm phong; không tự xóa cờ E-stop/fault cục bộ trên UI khi chưa có phản hồi từ controller.

## Safety & UX Invariants (`F020..F024`, `F057`, `F058`)
1. **Deadman + Press-and-Hold Jog Interlock (`JogDeadmanCoordinator`):**
   - Chỉ cho phép phát `JOG_JOINT` / `JOG_CARTESIAN` và nhịp `JOG_KEEPALIVE` (`100 ms < 250 ms` controller watchdog) khi đồng thời thỏa: `DeadmanEngaged && Mode == "MANUAL_T1" && Freshness == CONNECTED_FRESH && !FaultLatched && !EstopActive`.
   - Bất kỳ sự kiện nào trong: nhả Deadman, nhả nút Jog, mất tiêu điểm cửa sổ (`OnWindowDeactivated`), chuyển sang `AUTO`, nhận `SAFETY_EVENT`, hoặc telemetry chuyển sang `STALE_TELEMETRY` / `DISCONNECTED` đều lập tức hủy chu kỳ keepalive và phát `JOG_STOP` best-effort fail-closed.
2. **No False-Safe Display & 2-Step Fault Acknowledgment (`PendantViewModel`):**
   - Khi `DISCONNECTED` hoặc `STALE_TELEMETRY`, banner an toàn bắt buộc hiển thị `COMMUNICATION LOST / STALE — STATE UNKNOWN` (xóa chỉ báo `READY`/`SAFE`, khóa toàn bộ lệnh chuyển động).
   - Khôi phục lỗi yêu cầu quy trình 2 bước: (1) operator tích chọn xác nhận đã kiểm tra vật lý (`OperatorPhysicalCheckConfirmed = true`), chỉ bật nút `Acknowledge Fault` khi `RunnerState == "FAULT_LATCHED" && !EstopActive && !DriveFaultActive && Freshness == CONNECTED_FRESH`; (2) gửi `ACKNOWLEDGE_SAFETY_FAULT` với `{"operator_confirmed": true}` và tự động reset cờ checkbox sau mỗi lần gửi (kể cả khi thất bại).
