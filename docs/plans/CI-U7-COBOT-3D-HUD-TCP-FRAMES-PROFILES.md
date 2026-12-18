# Plan `CI-U7-COBOT-3D-HUD-TCP-FRAMES-PROFILES` — 3D Viewport Ghost Preview & Presets, 3D Live HUD & Overlays, End Effectors TCP/Payload/Wizards, Frames/Base/Positioner Calibration Wizards & Motion Profiles (`R2`)

- **Trạng thái:** `APPROVED_GOLDEN_SCREEN` *(local commit `3abc332be768192d0e24fd7678275d566e0fff2f` trên `inspire/ci-u7-3d-hud-tcp-frames-profiles`, parent `CI-U6 @ 44ad5cabd5d8cdbb5e16a0ae7d0765f5affbae28`; chủ dự án đã phê duyệt Golden Screen `live_ci_u7_01..05.png`)*
- **Last updated:** 2026-12-05
- **Task ID:** `CI-U7-COBOT-3D-HUD-TCP-FRAMES-PROFILES` (`INSPIRE-COBOT-HMI-V1`, Unit 7/10, Risk Tier: `R2`)
- **Base Commit:** `repo-hmi-cobot` `inspire/ci-u6-move-jog-deadman-ndof @ 44ad5cabd5d8cdbb5e16a0ae7d0765f5affbae28`
- **Target Worktree / Branch:** `debug_output/INSPIRE-COBOT-HMI-V1/ci-u7-3d-hud-tcp-frames-profiles-wt` (`inspire/ci-u7-3d-hud-tcp-frames-profiles`)
- **Target IDs & Debt Handling:** `M4-01` (`UP-12`), `M4-02` (`UP-02, UP-06`), `M4-03` (`UP-06`), `M4-04` (`UP-06`), `M4-05` (`ADAPT_INTENTIONAL`), `M4-06` (`UP-06`), `M4-07` (`ADOPT`); giữ `OmniCoreMainWindow.cs <= 18.00 KB` CRLF (`CI-U3-DEBT-01`); nối lớp Ghost 3D thật từ `MixedNdofJointsControl.GhostPreviewChanged` (`CI-U6-DEBT-01`).

## 1. Files Allowed (`6` product files + `1` new test file; `EXACT_PROD_DIFF_SRC <= 800`, `avg <= 120`, `gt240 == 0`)

1. `src/RobotHmi.Cobot.App/Viewport3D/AvaloniaOpenGlViewportAdapter.cs` *(modify, `"logic"` `<= 350 L`, `<= 22.00 KB` CRLF)*:
   - Lớp Ghost Preview độc lập (`SetGhostNodes` / `ClearGhostNodes`, `GhostPreviewVisible` mặc định `false`, màu nâu cam `(0.85f, 0.45f, 0.15f)` không ghi đè `_nodesById` hay OBB/Seam/Envelope).
   - Cờ lọc lớp hiển thị (`ShowZones`, `ShowSeams`, `ShowEnvelope`, `ShowCollision`, mặc định `true`) áp cho cả OpenGL và 2D fallback (`Render(DrawingContext)`).
   - Camera Presets (`ApplyViewPreset`: `Iso`/`Top`/`Front`/`FitAll`), `ZoomBy(float)` kẹp `[200..20000] mm`, 1-finger drag Orbit + pointer wheel Zoom với ngưỡng click-pick `<= 4 px` không vỡ `PickAtScreenPoint` / `EntityPicked`.
   - Guard kẹp hữu hạn `HalfExtentsMm <= 20000 mm` bảo vệ OpenGL khỏi biên cực đại (`B23-DEBT-01`).
2. `src/RobotHmi.Cobot.App/Viewport3D/Viewport3DHudOverlay.cs` *(new, `"view"` `<= 300 L`, `<= 18.00 KB` CRLF)*:
   - `M4-01`: Thanh camera/preset/preview `>= 48×48 px` (`Iso`, `Top`, `Front`, `Fit All`, `Zoom +`, `Zoom −`, `Reset View`, `Toggle Preview`) bọc `AvaloniaOpenGlViewportAdapter`, nghe `GhostPreviewChanged` từ `MoveSidebar.JointsControl`.
   - `M4-02`: 3D Live HUD bán trong suốt monospace: `Active TCP` click -> `cobot/end-effectors`, `Payload` badge (`OK`/`DERATED`/`BLOCKED`/`CORRUPT`/`UNKNOWN` + CoG), `Active Frame` click -> `cobot/frames-zones`, `Position X/Y/Z (0.1 mm)` & `Orientation RX/RY/RZ (0.01°)`, danh sách động `3..11` DOF qua `CobotAxisProjection.TryProjectAxes` click -> `Move -> Joints`; fail-closed `"—"` & `"TELEMETRY UNKNOWN / STALE"` khi offline/stale/zero-tail `M2-DEBT-02`.
   - `M4-03`: Chip lớp `>= 44 px` (`Zones`, `Seams`, `Envelope`, `Collision`), banner đỏ hiển thị `LastCollidingId`/`LastViolatedZoneId`, lớp phủ F058 `"3D STALE / DISCONNECTED"`.
   - `MountInShell(...)`: đăng ký 3 màn hình `M4-04..M4-07` qua `ApplicationLauncherView.WrapWithBackBar` và gom sync vòng đời để `OmniCoreMainWindow.cs` gọn dưới `17.95 KB`.
3. `src/RobotHmi.Cobot.App/Apps/EndEffectorsTcpPayloadView.cs` *(new, `"view"` `<= 300 L`, `<= 18.00 KB` CRLF)*:
   - `M4-04`: 3 cột (`Tools & TCPs` có `Active` tick & bảo vệ `flange`; Form `X,Y,Z [-2000..2000] mm` & `RX,RY,RZ [-180..180] deg` qua `UP-11` Keypad + Wizards `4-Pt Position` & `ABC Orientation` + `TcpPointsRecorded`/`LastTcpRmsMm`; Thẻ sơ đồ mặt bích X/Y/Z). Nút `>= 48 px`, mở Wizard tự mở Sidebar `Move`. RPC: `GET_TOOL_LIST`, `SELECT_ACTIVE_TOOL`, `UPSERT_TOOL`, `GET_CALIBRATION_STATE`, `START_TCP_CALIBRATION`, `RECORD_CALIBRATION_POINT`, `FINISH_CALIBRATION`, `CALIBRATE_TCP_ORIENTATION_ABC`.
   - `M4-05`: Tab `Payload` (`Mass [0..500] kg`, `CoG [-5000..5000] mm`, `Inertia [0..500] kg·m²`, optional `Rated`), kiểm client qua `Wave7CellSplineSupervisionFormatter.IsValidToolPayloadArgs` trước khi gửi `CONFIGURE_TOOL_PAYLOAD`; biểu ngữ `OK`/`DERATED`/`BLOCKED`; `0` stub cho `GAP-14`.
4. `src/RobotHmi.Cobot.App/Apps/FramesCalibrationView.cs` *(new, `"view"` `<= 300 L`, `<= 18.00 KB` CRLF)*:
   - `M4-06`: 3 cột (`Default Frames: world/base/flange/tcp` read-only, `Custom Workpiece Frames` `IsSafeNonBaseId`, `Positioner Root`; Form `Name`/`Parent`/`XYZ mm`/`RPY deg`/`FrameRevision`/RMS + 4 Wizards `3-Pt Base`, `4-Pt Indirect Base`, `4-Pin Ext Root`, `3-Phase Positioner` với `Retry Point`/`Cancel Wizard`; Thẻ hệ trục RGB frame). Tự mở Sidebar `Move` khi bắt đầu Wizard; kiểm `Workcell6dSupervisionFormatter.IsValidRigid16`; cảnh báo `ADR-010` drift khi revision thay đổi.
5. `src/RobotHmi.Cobot.App/Apps/MotionProfilesView.cs` *(new, `"view"` `<= 300 L`, `<= 18.00 KB` CRLF)*:
   - `M4-07`: 2 cột (`Joint Profiles`, `Linear Profiles`, `Process Profiles` + 3 mặc định `Joint_Safe`, `Linear_Approach`, `Process_Weld` + `+ Add`/`Duplicate`/`Delete >= 48 px`; Form tên chống rỗng/trùng, `UP-11` Keypad cho `speed_mm_s (0..1500]`, `vel_scale (0..1.0]`, `c_dis_mm [0..200]`, xem trước số lượng & danh sách node bị ảnh hưởng trên `PolyScopePanel.TreeModel`, `Apply` có Undo qua `EditorEngine`, xóa profile đang dùng tự hạ về `Local Override` giữ nguyên trị số).
6. `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` *(modify, `"view"` `<= 300 L`, bắt buộc `<= 18.00 KB` CRLF)*:
   - Gắn `ViewportStage` (`Viewport3DHudOverlay`), trả `ViewportStage` cho tab `Viewport3D`, chuyển tiếp `ApplyTelemetrySnapshot`/`ApplyLiveState`/`OnClosed` qua `ViewportStage`.
7. `tests/RobotHmi.Cobot.Tests/Cobot3dHudTcpFramesAndProfilesTests.cs` *(new; kèm ngoại lệ 1 chỗ chủ dự án duyệt tại `tests/RobotHmi.Cobot.Tests/CobotMoveJogDeadmanAndNdofR3Tests.cs:2338-2341` `RewriteReply -> BeforeSend`, giữ nguyên 100% assertion, đóng `CI-U6-DEBT-02`)*.

## 2. Scope OUT
- `0` sửa `ApplicationLauncherView.cs`, `Move/*`, `PolyScope/*`, `Bridge/*`, `DesignSystem/*`, `TechPacks/*`, các file `Shell/*` khác, 11 file test đóng băng, 9 file niêm phong governance, 7 `BASELINE.json`, `repo-hmi` SDK, `repo-controller-app`, 9 sibling repos.
- `0` stub cho `GAP-01..GAP-16` (`GAP-14`, `GAP-16`) / `EXC-01..EXC-14`; `0` xóa file; `0` push / `0` merge `main`; giữ `PENDING_LINUX_HW`.

## 3. Kế hoạch kiểm chứng bắt buộc
1. `audit_modularity.py --root <wt> --focus-paths "src/RobotHmi.Cobot.App/Viewport3D" "src/RobotHmi.Cobot.App/Apps/EndEffectorsTcpPayloadView.cs" "src/RobotHmi.Cobot.App/Apps/FramesCalibrationView.cs" "src/RobotHmi.Cobot.App/Apps/MotionProfilesView.cs" "src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs"` -> `PASS` (`fail=0, warn=0`, `gt240 == 0`).
2. `EXACT_PROD_DIFF_SRC <= 800` trên 6 product files.
3. 3-target Release build (`net8.0`, `win-x64`, `linux-x64`, `TreatWarningsAsErrors=true`): `0W/0E`.
4. `dotnet test RobotHmi.Cobot.sln -c Release --filter "Category!=Live3ProcessE2E"`: 100% PASS (`109` cũ + toàn bộ `CI-U7` Golden `G-POS-05/08`, `G-NEG-01/06` + `>= 10,500` Fuzz).
5. `pwsh -NoProfile -File scripts/verify_cobot_isolation_gate.ps1`: `ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`.
6. `./scripts/gate_local.sh --strict`: `LOCAL_GATE: PASS`.
7. Live Desktop Visual QA: `5/5` PNG sạch (`1280×800` & `1920×1080`, `REMAINING_PROCS=0`).
8. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): `2/2 VERDICT: READY`.
