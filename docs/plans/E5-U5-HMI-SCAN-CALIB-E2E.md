# Plan: E5-U5-HMI-SCAN-CALIB-E2E — SmartPAD Calibration & Scan-to-Weld Review UI + 3-Process Crash-Isolated E2E (`M-HMI`, `F058`/`F059`/`F068`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B9 (`E5-PERCEPTION-WORLD-B9-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-24

## Scope & Governance
- **Task ID:** `E5-U5-HMI-SCAN-CALIB-E2E` (Unit 5/5 của Batch B9 `E5-PERCEPTION-WORLD-B9-V4`)
- **Risk:** `R3` (giao diện vận hành Calibration & duyệt đề xuất đường hàn AI chống hiển thị an toàn giả `F058`, kiểm chứng E2E 3 tiến trình thật `RobotHmi` ↔ `robotcontroller_daemon.exe` ↔ `robotperception_daemon.exe` kèm giết nóng tiến trình perception giữa phiên `F068`; bắt buộc `./scripts/gate_local.sh --strict` PASS, `0` core/PInvoke/unsafe/NuGet leaks `F059`, dual review PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-hmi`, parent `1b6b27847752559367c0bd1cadebfb8bda69760f` (`e4/hmi-weld-e2e`) → nhánh `e5/hmi-scan-calib-e2e` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u5-hmi-scan-wt/repo-hmi` (`local_commit: true`, `0` xóa file).
- **Files Allowed (6 files theo ngoại lệ XAML WPF đã duyệt, tổng diff <= 800 dòng, `0` NuGet ngoài BCL):**
  1. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  2. `src/RobotHmi.Protocol/ScanCalibrationModel.cs` *(mới)*
  3. `src/RobotHmi.Protocol/PendantViewModel.cs`
  4. `src/RobotHmi.App/MainWindow.xaml`
  5. `src/RobotHmi.App/MainWindow.xaml.cs`
  6. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`
- **Scope OUT:** Không thêm bất kỳ dependency nào vào `repo-core-kernel`/`repo-perception-ai`; không sửa 9 file niêm phong hay 6 repo gốc.

## Verification Plan
1. TDD Red → Green trên `CrossProcessDaemonE2eTests.cs` + `--sta-smoke`:
   - Kiểm chứng `F058`: khi offline/stale hoặc perception chưa kết nối, hiển thị rõ `PERCEPTION: UNKNOWN` / `PERCEPTION: OFFLINE (MANUAL FALLBACK)` và khóa nút `Accept Proposal` khi chưa có đề xuất hợp lệ.
   - **3-Process Live E2E (`RobotHmi` + `robotcontroller_daemon.exe` + `robotperception_daemon.exe`):**
     - Hiệu chuẩn Base 3 điểm & TCP 4 điểm thành công (`residual_mm` nhỏ), lưu `frame_registry_rev_*.json`.
     - Chạy `TriggerScan` -> nhận đề xuất `seam-proposal/0.1` (`Confidence`, `PROPOSAL`) -> thử cảnh có chướng ngại vật OBB đồ gá cản đường bị `CollisionPreflightChecker` từ chối an toàn -> quét cảnh sạch -> `AcceptSeamProposal` -> chạy hàn `AUTO` hoàn tất (`COMPLETED`).
     - **Hot-Kill Crash Isolation (`F068`):** `perceptionProc.Kill(true)` ngay khi hệ thống đang hoạt động -> `TriggerScan` báo `PERCEPTION_UNAVAILABLE` không làm treo/rớt HMI hay `robotcontroller_daemon.exe`, vận hành viên vẫn jog/chạy job thủ công bình thường, hậu kiểm đầy đủ `D3/D7/D8/D9/D10`.
2. Clean rebuild `dotnet build -c Release -warnaserror`, toàn bộ test suite PASS, `0` leaks trên toàn cây `repo-hmi`, `./scripts/gate_local.sh --strict` PASS, dual review PASS trước local commit.
