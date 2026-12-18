# Plan: `C02-SIL-U1-STUDIO-WELDSTUDIO-DIGITAL-TWIN` (`R2`)
Trạng thái: CONSOLIDATED_MAIN (`30f90181` merged `--no-ff` into `repo-hmi-studio main @ 2a13d966`, Round-2 Dual Review `2/2 VERDICT: READY`, root 6-stage verified PASS, 0 push remote, `PENDING_LINUX_HW`)
Last updated: 2026-12-10
Parent Baseline: `repo-hmi-studio main @ 54a61335` (HMI SDK `v0.1.1`), `repo-controller-app main @ c89a9256` (`B24-DEBT-01` closed)
Worktree / Branch: `debug_output/C02-SIL/studio-u1-wt` (`feat/c02-sil-u1-studio-twin`)

## 1. Mục tiêu
Chuẩn bị nửa `repo-hmi-studio` cho kịch bản **Dual-3D Digital Twin SIL 3 tiến trình** (`WeldStudio.exe` -> `robotcontroller_daemon.exe` -> `RobotHmi.Studio.exe`) mà không đổi ABI HMI SDK `0.1.1` và không sửa 8 sibling repos:
1. Nạp gói hiển thị **`weldstudio.cad_display_mesh/1`** (Binary STL chuẩn hóa `<= 65,536` tris / `<= 16 MiB` của `SW07-CAD`) với kiểm chứng fail-closed (`schema_id`, `stl_sha256`, `byte_length == 84 + 50*N`, `triangle_count`, path confinement không traversal/junction, `hardware_validated == false`, `live_acquisition == false`, đối chiếu nhất quán `rotation_xyzw` / `rotation_wxyz_mirror` / `matrix_4x4_row_major`) và đặt node `"cad:workpiece"` đúng pose `T_base_workpiece = inv(T_world_robot_base) * T_world_workpiece`.
2. Nối live telemetry `StudioDaemonSession.TelemetryUpdated` qua `NdofKinematics3D.ComputeFk` vào `Scene3DFrameBuilder.SetRobotState` dùng chung với `CadToSeamOlpWorkflow`, vẽ khung xương cánh tay robot + vệt TCP hàn (`arc_on` / `dry_run`) trên `StudioOpenGlViewportAdapter`, đo `LastFkParityErrorMm < 1e-3 mm` và fail-closed khi F058 mất kết nối.
3. Hỗ trợ tham số CLI khởi chạy live SIL (`--rep`, `--pub`, `--packages-dir`, `--robot-yaml`, `--display-mesh-root`, `--display-mesh`) giữ nguyên 100% `--headless-smoke`.
4. Kiểm chứng TDD Red-Green gồm Unit/Adversarial và **Live 3-Process Dual-Client E2E** nối thẳng root `robotcontroller_daemon.exe @ c89a9256` (`generic_6axis_e2`).

## 2. Files Allowed (chỉ `repo-hmi-studio`, trần `<= 550 L` product diff)
- New: `src/RobotHmi.Studio.App/Olp/WeldStudioDisplayMeshLoader.cs`
- New: `src/RobotHmi.Studio.App/Olp/DigitalTwinSilSyncService.cs`
- Edit: `src/RobotHmi.Studio.App/Olp/CadToSeamOlpWorkflow.cs`
- Edit: `src/RobotHmi.Studio.App/Viewport3D/StudioOpenGlViewportAdapter.cs`
- Edit: `src/RobotHmi.Studio.App/Shell/StudioMainWindow.cs`
- Edit: `src/RobotHmi.Studio.App/Program.cs`, `src/RobotHmi.Studio.App/App.cs`
- New test: `tests/RobotHmi.Studio.Tests/StudioWeldStudioSilBridgeTests.cs`
- Additive test: `tests/RobotHmi.Studio.Tests/StudioThreeProcessLiveE2eTests.cs` (chỉ thêm test mới, không sửa/xóa test cũ)

## 3. Kế hoạch kiểm chứng bắt buộc (`R2`)
1. TDD Red trước khi viết mã production.
2. `dotnet build -c Release -p:TreatWarningsAsErrors=true` `0W/0E` cho `net8.0`, `win-x64`, `linux-x64`.
3. `dotnet test` `Category!=Live3ProcessE2E` `100% PASS` + `Category=Live3ProcessE2E` (`ROBOTHMI_E2E_REQUIRE_LIVE=1` nối root daemons) `2/2 PASS` (`LEAKED_PROCESSES=0`).
4. `scripts/verify_studio_isolation_gate.ps1` (Gate 1–4) `PASS`.
5. `./scripts/gate_local.sh --strict` `PASS` (`9/9` checksums, `4/4 + 42/42 + 8/8`).
6. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 VERDICT: READY`, re-verify toàn bộ sau sửa cuối, local commit sạch trên `feat/c02-sil-u1-studio-twin`.
