# Plan: E4-U6-HMI-WELD-E2E — Teach Pendant Weld Supervision & Cross-Process E4/Debt E2E (`M-HMI`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B8 (`E4-WELD-B8-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E4-U6-HMI-WELD-E2E` (Unit 6/6 của Batch B8 `E4-WELD-B8-V4`)
- **Risk:** `R3` (giám sát hồ quang/thông số hàn trên WPF Teach Pendant chống hiển thị giả `F058`, cô lập mã nguồn `F059`, và kiểm chứng E2E 2 tiến trình thật giữa `.NET 8` HMI và `robotcontroller_daemon.exe` C++ cho cả `E3-DEBT-01`/`02` lẫn chu trình hàn `E4`; bắt buộc `./scripts/gate_local.sh --strict` PASS, zero-core-leak audit PASS, dual review PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-hmi`, parent `27269abbee3f9d796298bda7db49053a48cd45a4` (`e3/hmi-wpf-e2e`) → nhánh `e4/hmi-weld-e2e` tại `debug_output/E4-WELD-B8-V4/u6-hmi-weld-wt/repo-hmi` (`local_commit: true`, `0` xóa file).
- **Files Allowed (6 files theo ngoại lệ XAML WPF đã duyệt, tổng diff <= 800 dòng, `0` NuGet ngoài BCL):**
  1. `src/RobotHmi.Protocol/IpcContractsDto.cs` *(bổ sung `DriveFaultLatched` tương thích ngược trong `IoStateSnapshotDto` & `WeldStateSnapshotDto` / `IpcCodec.TryReadWeldState`)*
  2. `src/RobotHmi.Protocol/WeldSupervisionModel.cs` *(mới — DTO/helper định dạng hiển thị `Requested` vs `Measured`, khóa chống an toàn giả khi offline/stale `F058`)*
  3. `src/RobotHmi.Protocol/PendantViewModel.cs` *(bổ sung poll/PUB `WELD_STATE`, `SetWeldRecipe`, `ConfigureWeave`, `ImportWeldJob`, `ManualArcStop`)*
  4. `src/RobotHmi.App/MainWindow.xaml` *(bổ sung khu vực 4. Weld Recipe / CypWeld Import & ô hiển thị Weld Process Telemetry `ARC` / `Req` vs `Meas`)*
  5. `src/RobotHmi.App/MainWindow.xaml.cs` *(nối sự kiện UI hàn, cập nhật `RefreshUi` & `--sta-smoke` kiểm tra xóa hiển thị hàn khi offline)*
  6. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs` *(mở rộng E2E 2 tiến trình kiểm chứng: [a] nạp `packages_dir` tiếng Việt `gói_robot_việt` + khôi phục đầy đủ `estop_assert -> estop_release -> 2-step Ack -> IDLE`, [b] `ImportWeldJob` `weld-job/0.1` -> `SetWeldRecipe` -> `ConfigureWeave` -> `T1` dry-run `ArcOn==false` -> `AUTO` weld `ArcOn==true` -> `0%` feed-hold cắt lửa -> `weld_arc_loss` dừng khẩn & phục hồi -> `COMPLETED` + hậu kiểm `weld_process.jsonl`, `weld_session_report.json` và `D7/D8/D10`)*
- **Scope OUT:** Không tham chiếu `repo-core-kernel`/`repo-hardware`/PInvoke/`unsafe`; không sửa 6 repo gốc hay 9 file niêm phong.

## Verification Plan
1. TDD Red → Green trên `RobotHmi.sln` (`-warnaserror`), chạy `[STA_WPF_SMOKE_PASS]` + toàn bộ suite U8/U9/U10 + E4 2-process E2E đối đầu `robotcontroller_daemon.exe` mới nhất từ `E4-U5`.
2. Quét zero-core-leak trên toàn bộ files của `repo-hmi` (`0` leaks), chạy `./scripts/gate_local.sh --strict` PASS và dual subagent review PASS trước local commit.
