# Plan: E3-U10-HMI-WPF-E2E — Industrial WPF Teach Pendant (`net8.0-windows`) & Cross-Process E2E Commissioning Verification

Trạng thái: APPROVED_IN_EXECUTION — Batch B7 (`E3-HMI-B7-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U10-HMI-WPF-E2E` (Unit 5/5 của Batch B7 `E3-HMI-B7-V4`)
- **Risk:** `R3` (giao diện WPF vận hành chuyển động Jog/Deadman/Homing/Override/Fault-Ack và kiểm chứng E2E 2 tiến trình thật giữa `.NET 8` HMI và `robotcontroller_daemon.exe` C++ qua TCP ZeroMQ + SPSC `Mailbox` + `SimulatedDrive`; bắt buộc `./scripts/gate_local.sh --strict` PASS, zero-core-leak audit trên toàn cây `repo-hmi`, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-hmi`, parent = HEAD của `E3-U9-HMI-PENDANT-VM` → nhánh `e3/hmi-wpf-e2e` tại `debug_output/E3-HMI-B7-V4/u10-hmi-wpf-wt/repo-hmi` (`local_commit: true`, `0` xóa file, không chạm 6 repo gốc hay 9 file niêm phong).
- **Files Allowed (ngoại lệ hẹp đã duyệt 6 files cho cặp XAML WPF trên `repo-hmi`, tổng diff <= 800 dòng):**
  1. `RobotHmi.sln` *(thêm project `RobotHmi.App`)*
  2. `src/RobotHmi.App/RobotHmi.App.csproj` *(`net8.0-windows`, `UseWPF=true`, `TreatWarningsAsErrors=true`)*
  3. `src/RobotHmi.App/MainWindow.xaml` *(< 300 dòng)*
  4. `src/RobotHmi.App/MainWindow.xaml.cs` *(< 260 dòng — gồm `[STAThread]` entry point, bindings, press-and-hold Jog handlers và `Deactivated`/`Closing` safety hooks)*
  5. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs` *(mới, < 230 dòng)*
  6. `tests/RobotHmi.Tests/Program.cs` *(cập nhật gọi E2E + STA WPF smoke)*
- **Scope OUT:** Không tham chiếu `repo-core-kernel`/`repo-hardware` trong `repo-hmi`; không mở interpreter KRL/G-code (`F034` giữ `DEFER`); không sửa 6 repo gốc hay 9 file niêm phong; giữ nguyên `PENDING_LINUX_HW`.

## Industrial UI Layout & E2E Acceptance (`F056..F059`)
1. **KUKA SmartPAD-Inspired Industrial Pendant (`MainWindow`):**
   - **Top Status Strip:** Connection/Freshness badge, Operation Mode (`MANUAL_T1`/`AUTO`), Runner/Job State, `IS_HOMED` indicator, Live Speed Override (`0%` Feed-Hold / `25%` / `50%` / `100%` + slider).
   - **Left/Center Workspace:** Robot & Tool Catalog Commissioning, Homing Start/Stop, 3-state Deadman Toggle + Press-and-Hold Joint (`J1..J6` `±`) & Cartesian (`X/Y/Z` `±`) Jog Pad, Waypoint Teach (`JOINT`/`CARTESIAN`, Save) & Job Lifecycle (`Load`, `Start`, `Pause`, `Resume`, `Stop`).
   - **Right Telemetry Panel:** 6-Axis Joint Readout (`deg`, `deg/s`), Authoritative Base→TCP Readout (`X/Y/Z mm`, `R/P/Y deg`), Trusted Hardware I/O Flags (`ESTOP`, `DRIVE_FAULT`, `RUNNING`, `SEQ`).
   - **Bottom Safety & Recovery Strip:** Active Violation / Recovery Guidance + 2-Step `ACKNOWLEDGE_SAFETY_FAULT` (`Physical Check Confirmed` + `Acknowledge`).
   - Sự kiện `Window.Deactivated`, `LostKeyboardFocus` hoặc `Closing` lập tức gọi `ViewModel.OnWindowDeactivated()` ngắt Deadman & gửi `JOG_STOP`.
2. **Cross-Process E2E + STA WPF Smoke + Zero-Core-Leak Audit:**
   - Khởi tạo `MainWindow` thật trên luồng `[STAThread]`, kiểm chứng binding telemetry, nút khóa an toàn và sự kiện `OnWindowDeactivated` cắt Jog tức thời.
   - Chạy E2E liên tiến trình với `robotcontroller_daemon.exe` thật (Catalog -> Model/Tool -> Homing -> Deadman Jog -> Teach/Save -> `AUTO` Job + Live `0%` Feed-Hold/Resume -> Graceful Shutdown + kiểm tra JSONL D7/D8).
