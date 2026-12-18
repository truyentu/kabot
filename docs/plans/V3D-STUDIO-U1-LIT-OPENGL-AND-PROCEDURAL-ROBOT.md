# Plan: `V3D-STUDIO-U1-LIT-OPENGL-AND-PROCEDURAL-ROBOT` (`R2`)

- **Ngày tạo:** 2026-12-10
- **Phân tầng rủi ro:** `R2` (thuần dựng hình 3D, ánh sáng, camera & trail hiển thị trên `repo-hmi-studio`; `0` lệnh motion, `0` thay đổi safety/RT/IPC/SDK).
- **Baseline:** `repo-hmi-studio main @ 2a13d966` (`C02-SIL-U1` merged), `repo-controller-app main @ 098e22b8` (`C02-SIL-U2` merged), `repo-hmi main @ 0df849c1` (HMI SDK `v0.1.1`).
- **Worktree & Nhánh đích:** `debug_output/V3D-STUDIO/studio-u1-wt` — nhánh `feat/v3d-studio-u1-lit-opengl-robot`.
- **Trần product diff:** `<= 550` dòng (`added + deleted`) trên đúng **5 product files** dưới `repo-hmi-studio/src/RobotHmi.Studio.App/`.

## Mục tiêu kỹ thuật
1. **`StudioViewportCameraRig.cs` (mới):** Tách bộ điều khiển camera 3D thuần toán học (`System.Numerics` + `RobotHmi.Scene3D.Core`): hỗ trợ 6 preset (`Perspective` [ISO], `TopXY`, `FrontXZ`, `SideYZ`, `Tcp`, `Fit`), tương tác chuột Orbit/Pan/Zoom, `FitBounds`, `BuildWorldPickRay`, và `ProjectToScreen` (tái sử dụng cho `V3D-STUDIO-U2`).
2. **`StudioProceduralMeshBuilder.cs` (mới):** Sinh hình học 3D công nghiệp sạch bản quyền (`ADR-005`, `0` STL OEM, `0` P/Invoke, `0` `unsafe`) kèm pháp tuyến thế giới chuẩn hóa (`aPos(4) + aNrm(3) + aCol(3)` = 10 float/đỉnh):
   - Sàn lưới `Z=0` + trục tọa độ World RGB và trục khung `robot:tcp` / `WorkpieceFrame` / `cad:workpiece`.
   - Tay máy robot procedural (đế trụ, ống trụ khâu vuốt thon theo chuỗi topo `SetRobotChainOrder`, khớp cầu hợp kim, mặt bích, mỏ hàn côn tới `WorldTcp`) dùng làm fallback tự động khi không có link STL thật; bàn xoay/trục ngoài procedural cho `PositionerLink`.
   - Bộ nội suy màu tốc độ `EvaluateSpeedHeatmapColor` & toán tử chiếu sáng CPU `EvaluateBlinnPhongShade` khớp shader Blinn-Phong 3 nguồn sáng.
3. **`StudioOpenGlViewportAdapter.cs` (sửa):**
   - Nâng cấp shader OpenGL (tương thích cả `#version 300 es` và `#version 150`) lên **Blinn-Phong 3-point lighting** (`aPos`, `aNrm`, `aCol`) với nhánh unlit `length(vNrm) < 0.01` cho sàn lưới, trục tọa độ, khung OBB/Envelope và vệt hàn.
   - Đẩy pháp tuyến thế giới (`WorldTransform.R * mesh.Normals[idx]`) cho mọi `.stl` phôi (`weldstudio.cad_display_mesh/1`) và `.stl` link robot.
   - Gắn kéo chuột **Orbit (LMB/RMB) / Shift-Pan hoặc MMB / Wheel-Zoom**, giữ click ngắn LMB để ray-pick (`PickAtScreenPoint`).
   - Thêm cờ bật/tắt lớp (`ShowRobot`, `ShowCad`, `ShowZones`, `ShowPath`, `ShowEnvelope`, `ShowFrames`, `ShowFloorGrid`) và chế độ màu vệt (`StudioTrailColorMode`: `ProcessState`, `MutedPath`, `SpeedHeatmap`, `Off`), cùng snapshot kiểm thử headless (`RebuildSceneBuffersForTest`, `LastTriangleVertexCount`, `LastLineVertexCount`, `UsingProceduralRobotGeometry`).
4. **`DigitalTwinSilSyncService.cs` (sửa):**
   - Đóng dứt điểm **`C02-SIL-U1-DEBT-01 #2`**: thay `bool? _lastTrailArcMode` bằng enum **`LiveTrailSegmentMode`** (`None`, `DryRun`, `ArcOn`, `Completed`) để tránh nối nhầm điểm `DryRun` vào vệt `Completed` sau khi tắt hồ quang thật; tính tốc độ TCP tức thời (mm/s) đẩy sang `_viewport?.SetTrailSpeeds(...)` phục vụ `SpeedHeatmap`.
   - Tự nạp an toàn link `.stl` sạch của robot/trục ngoài qua `RobotPackageAndMeshLoader.LoadStl(packagesRootDir, j.VisualMeshPath)` khi `VisualMeshPath` được khai báo (fail-closed: ghi nhận `LastLinkMeshWarning` và giữ fallback procedural nếu đường dẫn không hợp lệ hoặc vượt sandbox, tuyệt đối không đăng ký mesh lỗi).
5. **`StudioMainWindow.cs` (sửa gọn):** Nối đủ 6 nút camera preset (`ISO`, `Top`, `Front`, `Side`, `TCP`, `FIT`) trên thanh công cụ viewport, giữ nguyên 100% `--headless-smoke`, CLI SW08 và vòng đời `Attach/DetachDaemonSession`.
6. **Tests (`StudioViewport3DUpgradeTests.cs`, mới):** TDD Red-Green kiểm định Blinn-Phong normals & STL world-normal transform, procedural arm + positioner geometry (6R..9-DOF), auto-load link STL & fail-closed traversal rejection, Orbit/Pan/Zoom + 6 camera presets (`TCP`/`FIT`), `LiveTrailSegmentMode` (`ArcOn -> Completed -> DryRun` không nối chập) + `SpeedHeatmap`, layer visibility toggles, và 0 xóa/nới test cũ.

## Files Allowed & Scope OUT
- **Files Allowed:** đúng 5 product files + `tests/RobotHmi.Studio.Tests/StudioViewport3DUpgradeTests.cs`.
- **Scope OUT:** `0` sửa `.csproj`, `local-sdk-feed`, `repo-hmi` (giữ nguyên SDK `0.1.1`), 7 sibling repos khác, `cypweld`, `Robot_controller`, 9 file niêm phong, `ADR-001..011`; `0` thêm `StepJog` (`R3`); `0` xóa file; `0` push remote.

## Cổng kiểm chứng bắt buộc
1. Release build 3 target (`net8.0`, `win-x64`, `linux-x64`, `TreatWarningsAsErrors=true`) `0W/0E`.
2. Headless xUnit PASS 100% (`0` skip) + Live Dual-Client & 3-Process SW08 SIL E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1`) `2/2 PASS` (`max_fk_err_mm = 0.000E+000`, `LEAKED_PROCESSES = 0`).
3. `verify_studio_isolation_gate.ps1` `ALL 4 GATES PASSED` (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`, `--headless-smoke` exit 0, `0` WPF/`NetMQ`/`P/Invoke`/`unsafe`/`Robot_controller`).
4. `./scripts/gate_local.sh --strict` PASS `9/9`.
5. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 VERDICT: READY`, re-verify hậu sửa cuối, local commit trên nhánh `feat/v3d-studio-u1-lit-opengl-robot` (chưa merge `main`).
