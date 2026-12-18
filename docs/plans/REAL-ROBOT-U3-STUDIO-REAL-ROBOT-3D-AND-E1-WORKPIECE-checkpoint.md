# Checkpoint: REAL-ROBOT-U3-STUDIO-REAL-ROBOT-3D-AND-E1-WORKPIECE (R2)

Trạng thái: LOCAL_FEATURE_COMMITTED — đã hoàn tất local commit `b4b792e4` trên nhánh `feat/real-robot-u3-studio-real-robots` (worktree `debug_output/REAL-ROBOT/studio-u3-wt`), Round-2 Dual Independent Read-Only Review `2/2 VERDICT: READY`, toàn bộ cổng Release/Headless/Live E2E/Isolation Gate 1–4/`gate_local.sh --strict` PASS; CHƯA merge `main` (chờ `REAL-ROBOT-U4` KUKA/Cobot đồng bộ SDK `0.1.2` theo `D1=A`), `0` push remote, giữ `PENDING_LINUX_HW`
Last updated: 2026-12-11

## 1. Local Feature Commit (CHƯA merge `main`, CHƯA push)
- **Worktree & Branch:** `debug_output/REAL-ROBOT/studio-u3-wt`, nhánh `feat/real-robot-u3-studio-real-robots`
- **Commit:** `b4b792e444c3836be22985e49beee89b18c3c316` (`b4b792e4`)
- **Parent:** `90716f66f29ce34556d2c35333843e9241bd726f` (`90716f66`, `repo-hmi-studio main`)
- **Scope & Diff (`21` files `+926/-68`, **`STAGED_PROD_DIFF = 272 / 280 L`**, `StudioOpenGlViewportAdapter.cs = 498 / 500 L`, `git diff --cached --check = 0`, `WT_DIRTY = 0`):**
  1. `local-sdk-feed/`: thay thế đích danh 4 file `*.0.1.1.nupkg` cũ bằng 4 gói chính thức `*.0.1.2.nupkg` từ `debug_output/REAL-ROBOT/nupkg_012_main` (khớp `repo-hmi main @ 0bead5494c3c2572539db4e12d1bdaecf5946536`) và cập nhật `SDK_FEED_SHA256.txt` (`+4/-4 = 8 L`):
     - `RobotHmi.Abstractions.0.1.2.nupkg` (`BC7C15D3B04C958045A6549052852E13D0BDF439CAEE0A2BECB8F49E10A41ECA`)
     - `RobotHmi.MockServer.0.1.2.nupkg` (`1E86292CAC07848E9B1BAA909A34DF93504DD03264F04EABE049AEA5EE9EB5FC`)
     - `RobotHmi.Protocol.0.1.2.nupkg` (`CAE3F8984869E0C16C856513A0723B31C01E30F28DDBEC6723A419A38DD61D33`)
     - `RobotHmi.Scene3D.Core.0.1.2.nupkg` (`AD6E7473800B05635453C113E23086513CE0484B4765E7308C370B0F7D0A3FA6`)
  2. `src/RobotHmi.Studio.App/RobotHmi.Studio.App.csproj` (`+3/-3 = 6 L`), `tests/RobotHmi.Studio.Tests/RobotHmi.Studio.Tests.csproj` (`+1/-1 = 2 L`), `scripts/verify_studio_isolation_gate.ps1` (`+1/-1 = 2 L`, giữ nguyên UTF-8 BOM, chỉ cập nhật nhãn log `v0.1.1 -> v0.1.2`).
  3. `src/RobotHmi.Studio.App/Viewport3D/StudioRobotMaterialPalette.cs` (`+26/-0 = 26 L`, mới): bảng màu công nghiệp Blinn-Phong clean-room (Yaskawa/Motoman xanh dương + đế gang tối + cổ tay gunmetal; KUKA cam công nghiệp + đế graphite + cổ tay gunmetal; Generic giữ nguyên màu cũ; giữ tuyệt đối ưu tiên `VIOLATION` & `Highlighted`, `name?.Trim()`, `ArgumentNullException.ThrowIfNull(node)`).
  4. `src/RobotHmi.Studio.App/Viewport3D/StudioOpenGlViewportAdapter.cs` (`+16/-18 = 34 L`, tổng **`498 / 500 L`**): `SetRobotVisualProfile(string?)`, ủy quyền màu qua `StudioRobotMaterialPalette`, loại `"robot:base"` khỏi chuỗi fallback khi `_robotChainOrder == null`, dự ước sức chứa đệm tam giác an toàn (`Math.Max(0, em.TriangleCount)`, `Math.Clamp(..., 2048L, 8_000_000L)`), lộ `ActiveRobotModelName` / `RenderedRobotStlLinkCount` / `HasBaseMeshRendered`, bảo toàn exact `6 * 6` đỉnh tại `StudioViewport3DUpgradeTests.cs:320`.
  5. `src/RobotHmi.Studio.App/Olp/DigitalTwinSilSyncService.cs` (`+35/-16 = 51 L`): nạp đồng bộ `BaseMeshPath` + 6 khâu STL (7/7) qua `RobotPackageAndMeshLoader.LoadRobotVisualMeshes` fail-closed nguyên tử; tách `PrepareRobotPackage` + `CommitPreparedRobotPackage(..., beforeCommitLocked)`; lưu `SharedWpFrames` (`ConditionalWeakTable<Scene3DFrameBuilder, StrongBox<RigidTransform3d>>`) trong `_sceneSyncLock` trên cả `CommitPreparedRobotPackage` và `ApplyTelemetry`; thêm `DiscoverRobotPackages` sandboxed (chặn UNC sau `TrimStart()`, ký tự điều khiển, symlink/reparse, bỏ qua YAML lỗi fail-closed, sắp `Ordinal`).
  6. `src/RobotHmi.Studio.App/Olp/CadToSeamOlpWorkflow.cs` (`+38/-14 = 52 L`): chuyển `ApplyWorkpiece` sang SDK `0.1.2` `SetAttachedWorkpiece` / `ClearAttachedWorkpiece` (mặc định `WorldBase` tương thích ngược 100%); triển khai `SetWorkpieceAttachment` (`D2=A`: giữ nguyên pose thế giới tức thời khi chuyển `WorldBase <-> PositionerFaceplate`, fail-closed khi không có positioner hoặc FK/SE(3) lỗi/`P.Length > 1e6`/enum ngoài miền) + `ClearWorkpiece()`; `WorkpiecePoseBase` & `ExtractAndDisplaySeams` tính pose sống qua `CurrentWpPoseLocked()` bám động E1 ngay cả khi headless (`_viewport == null`).
  7. `src/RobotHmi.Studio.App/Shell/StudioMainWindow.cs` (`+64/-4 = 68 L`), `Program.cs` (`+7/-4 = 11 L`), `App.cs` (`+9/-3 = 12 L`): thanh chọn robot thật (`ComboBox`, `Load`, `Sync Daemon` bất đồng bộ chạy `Task.Run` chống khóa UI > F058 `250 ms` với `_daemonSyncBusy`, prepare YAML cục bộ trước RPC `SELECT_ROBOT_MODEL`, kiểm `_attachEpoch` & `sess.IsConnected`), nút `Workpiece: E1` khóa `_sceneSyncLock` đúng DAG `_sceneSyncLock -> _stateLock`, tự động gỡ `PositionerFaceplate -> WorldBase` nguyên tử qua `beforeCommitLocked` (kể cả `prevFk == null`) không nhảy khung hình, `RefreshLocalTwinUiState` an toàn trước race disconnect, `ConfigureRobotPackagesDirectory` nguyên tử, CLI `--workpiece-attach` & standalone `--packages-dir` (giữ `.ctor` 7 tham số của `StudioLaunchOptions` qua `init`-only `WorkpieceAttachment`), và `App.ApplyLaunchOptionsSafe` bắt tường minh `InvalidDataException`, rollback `ClearWorkpiece()`, kiểm `Enum.IsDefined` và refresh status offline.
  8. `tests/RobotHmi.Studio.Tests/StudioRealRobot3dAndE1WorkpieceTests.cs` (`+627/-0`, mới, 7 test methods phủ đủ TDD 7-STL, bảng màu, E1 360° & D2=A, selector/CLI, và toàn bộ hồi quy Round-1) + `StudioThreeProcessLiveE2eTests.cs` (`+95/-0`, additive Live 3-Process Real-Robot 3-package E2E).

## 2. Frozen Decisions
- **D1 = A:** Chỉ chạm `repo-hmi-studio` trong U3, commit cục bộ trên nhánh feature `feat/real-robot-u3-studio-real-robots`, giữ nguyên `repo-hmi-studio main @ 90716f66` ở root cho đến khi `REAL-ROBOT-U4` nâng đồng bộ KUKA & Cobot lên HMI SDK `0.1.2` để Gate 3 `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS` ở root không bao giờ gãy.
- **D2 = A:** Nạp trực tiếp với `WorkpieceAttachmentFrame.PositionerFaceplate` dùng pose cục bộ trên mặt bích (`T_faceplate_workpiece`); chuyển `WorldBase -> PositionerFaceplate` bảo toàn pose thế giới tức thời bằng `inv(fk.WorldWorkpiece) * T_base_wp` (fail-closed khi không có positioner/FK lỗi); chuyển ngược lại bảo toàn pose thế giới bằng `fk.WorldWorkpiece * T_faceplate_wp`.

## 3. Verification Evidence (hậu lần sửa cuối trước commit `b4b792e4`)
- **3/3 Release builds (`-p:TreatWarningsAsErrors=true`):**
  - `net8.0` (`--no-incremental`): **`0 Warning(s), 0 Error(s)`** (`9.77 s`)
  - `win-x64`: **`0 Warning(s), 0 Error(s)`** (`1.56 s`)
  - `linux-x64`: **`0 Warning(s), 0 Error(s)`** (`1.29 s`)
- **Full Headless xUnit (`Category!=Live3ProcessE2E`, `xUnit.MaxParallelThreads=4`):** **`53/53 PASSED, 0 Failed, 0 Skipped`** (`4 s`).
- **Repeat-3 `StudioRealRobot3dAndE1WorkpieceTests`:** **`7/7` × 3 = `21/21 PASSED, 0 Flake`** (`940 ms`, `943 ms`, `1 s`).
- **Live 3-Process + Dual-Client + Real-Robot 3-Package E2E (`Category=Live3ProcessE2E`, `ROBOTHMI_E2E_REQUIRE_LIVE=1` nối root `robotcontroller_daemon.exe @ aa5d591d`, `robotperception_daemon.exe @ ac0dc88b`, `repo-controller-app/config/robots`):** **`3/3 PASSED`** (`16.11 s`):
  - `[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000` (`803 ms`)
  - `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=170 stale_before_kill=0 fk_samples=170 max_fk_err_mm=0.000E+000 f058_kill_ms=55.62 LEAKED_PROCESSES=0` (`10 s`)
  - `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=34.08 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=8934 replay_max_skew_ns=0 LEAKED_PROCESSES=0` (`3 s`)
  - `LEAKED_PROCESSES=0`
- **Outsource Isolation Gate (`pwsh scripts/verify_studio_isolation_gate.ps1 -RepoRoot debug_output/REAL-ROBOT/studio-u3-wt`):** **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`**:
  - `[PRECHECK] 4/4 HMI SDK v0.1.2 .nupkg SHA-256 verified.`
  - `[GATE 1] PASS` (`win-x64` + `linux-x64` + `53/53` headless + `--headless-smoke` exit `0`)
  - `[GATE 2] PASS` (`0` PDB, `0` P/Invoke, `0` unsafe, `0` WPF, `0` NetMQ, `0` MockServer in App, `0` host/sibling path leak)
  - `[GATE 3] PASS` (`STUDIO_ISOLATED_PASS`; giữ root `CROSS_REPO_3UI` nguyên vẹn theo `D1=A`)
  - `[GATE 4] PASS` (`24/24` Anti-Fake Telemetry / F058 / ADR-010 / Replay / Canary)
- **Root `./scripts/gate_local.sh --strict` (Git Bash, `High` priority):** **`LOCAL_GATE: PASS`** (`1m41s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.12 s]`, `repo-core-kernel: 43/43 [30.01 s]`, `repo-hardware: 8/8 [3.22 s]`; lượt đầu chạy ngay sau build Temp gặp Windows Non-RT jitter trên 2 test timing nguyên trạng và đã PASS sạch 100% khi chạy riêng với ưu tiên `High`).
- **Round-2 Dual Independent Read-Only Review (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`57573068-5802-4253-9f26-b317795dd2bd`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 1 non-blocking MINOR`)
  - `brand-code-reviewer` (`04037635-ae8f-4e27-b5a1-fba73bb271ba`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 non-blocking MINOR`)
  - Toàn bộ 3 tiểu tiết `MINOR` phi-chặn Round-2 đã ghi nhận minh bạch tại `DEBT.md` (`REAL-ROBOT-U3-DEBT-01`).
- **Root Baseline & Cleanliness:** `9/9` root code repos `dirty = 0` với HEAD không đổi (`repo-hmi-studio` root vẫn `@ 90716f66`), `WORKSPACE_LEAKED_PROCS = 0`, `0` sửa 9 file niêm phong / `ADR-001..011`, `0` xóa file ngoài 4 `.0.1.1.nupkg` được cấp quyền trong worktree, `0` merge `main`, `0` push remote.

## 4. Giới hạn còn mở & Bước kế tiếp
- Giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.
- **Bước kế tiếp (`REAL-ROBOT-U4`):** Nâng đồng bộ `repo-hmi-kuka` và `repo-hmi-cobot` lên HMI SDK `v0.1.2` (`nupkg_012_main` khớp `repo-hmi main @ 0bead549`), sau đó hợp nhất `--no-ff` cả 3 UI (`feat/real-robot-u3-studio-real-robots @ b4b792e4` + KUKA + Cobot) vào `main` ở root và xác minh lại `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS` trên đủ `4/4` repo HMI.
