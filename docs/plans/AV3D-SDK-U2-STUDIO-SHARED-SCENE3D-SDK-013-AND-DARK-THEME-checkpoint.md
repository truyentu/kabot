# Checkpoint — AV3D-SDK-U2: `repo-hmi-studio` Shared `RobotHmi.Scene3D.Avalonia` (SDK `v0.1.3`), Dark Theme Fix & `REAL-ROBOT-U3-DEBT-01` Closure

- **Task ID:** `AV3D-SDK-U2-STUDIO-SHARED-SCENE3D-SDK-013-AND-DARK-THEME`
- **Risk Tier:** `R2`
- **Date:** `2026-12-11`
- **Approved Decisions:** `D1=A` (local commit trên feature branch `feat/av3d-sdk-u2-studio-shared-scene3d`; giữ root `repo-hmi-studio @ a3fee49c` đồng bộ `v0.1.2` chờ gộp `--no-ff` đồng bộ 3 UI ở `AV3D-SDK-U3`), `D2=A` (thay 4 `.0.1.2.nupkg` bằng 5 `.0.1.3.nupkg` chính thức từ `debug_output/AV3D-SDK/nupkg_013_main/` + xóa đích danh 5 file `Viewport3D/*.cs` `-974 L` theo ngoại lệ diff thuần xóa, `0` wrapper facade), `D3=A` (đóng trọn 3 mục `REAL-ROBOT-U3-DEBT-01`)
- **Status:** **LOCAL FEATURE COMMIT COMPLETED (`ba6a8bdf`), PENDING SYNCHRONIZED 3-UI MERGE IN `AV3D-SDK-U3`** (`PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`)

## 1. Git Commit & Scope Metrics
- **Feature branch / worktree:** `feat/av3d-sdk-u2-studio-shared-scene3d` @ `debug_output/AV3D-SDK/studio-u2-wt`
  - **Commit:** `ba6a8bdf3c44ab37d79bdafc10ecb8f4dd238af6` (`ba6a8bdf`, parent `a3fee49c`, `WT_DIRTY = 0`, `0` push remote)
  - **Root `repo-hmi-studio`:** giữ nguyên `main @ a3fee49c` (`dirty = 0`) theo `D1=A`.
- **Diff Summary (`32 files changed, +562/-1113`):**
  - `ACTIVE_PROD_DIFF = 144 L` (`+97/-47`), `DUPLICATED_VIEWPORT3D_DELETED = 974 L` (`5` files), **`NET_PROD_DIFF = -924 L`**.
  - Feed & Packaging: thay 4 `.0.1.2.nupkg` bằng 5 `.0.1.3.nupkg` chính thức (khớp `repo-hmi main @ 36bbf3a8`), cập nhật `SDK_FEED_SHA256.txt`, `RobotHmi.Studio.App.csproj`, `RobotHmi.Studio.Tests.csproj`, và `scripts/verify_studio_isolation_gate.ps1` (`ADR-012`: 5 gói Studio/Cobot + 4 gói lõi & 0 Avalonia cho KUKA + `RobotHmi.Scene3D.Avalonia.dll` check + duplicate manifest key & `ContainsKey` checks).
  - Product C#: xóa sạch 5 file `Viewport3D/*.cs` (`-974 L`); di trú trực tiếp `App.cs`, `Shell/StudioMainWindow.cs`, `Olp/DigitalTwinSilSyncService.cs`, `Olp/CadToSeamOlpWorkflow.cs`, `Autonomy/AiSkillComposerAndGateService.cs`, `Replay/SessionReplayEngine.cs` sang `RobotHmi.Scene3D.Avalonia`.
  - Dark Theme: đặt `RequestedThemeVariant = ThemeVariant.Dark;` tại `App.Initialize()` và `StudioMainWindow` cùng `Foreground = #F1F5F9` trên nền `#0F172A` → `TabItem`, `ComboBox`, `Button`, `ToggleButton` hiển thị chữ sáng rõ trên nền tối.
  - `REAL-ROBOT-U3-DEBT-01` (3/3 đóng): (1) `SyncSelectedRobotPackageAsync` khóa `_daemonSyncBusy` bằng `Interlocked.CompareExchange` trước `TryPrepareSelectedPackage`, bọc `try/catch { ReleaseBusy(); throw; }` và chỉ giải phóng qua `ReleaseBusy()` trong `finally` của delegate UI commit; (2) `FinishSelectModelRpc` đọc `sess.IsConnected` đúng 1 lần (0 TOCTOU) và báo rõ `"DISCONNECTED (session lost before commit)"` khi `res.Ok && !sess.IsConnected`; (3) `CommitPreparedRobotPackage` chạy `_sceneBuilder.SetRobotState` trước `beforeCommitLocked` (giữ nguyên phôi gắn E1 nếu `SetRobotState` lỗi), cập nhật `SharedWpFrames` sau callback và trước trail/visual/mesh mutations.
  - Tests: di trú 1:1 `7` file test hiện có (`+91/-91 L`, `0` suy yếu assertion) + thêm `StudioSdk013DarkThemeAndDebtTests.cs` (`372 L`, 3 `[AvaloniaFact]` phủ Dark Theme child controls, SDK `v0.1.3`, `RenderingSuspended` + `D2=A`, và 3/3 mục `REAL-ROBOT-U3-DEBT-01` gồm ca E1 off-axis rotation `> 100 mm`).

## 2. Verification Evidence (Post-Final-Edit)
1. **`3/3` Release Builds (`TreatWarningsAsErrors=true`, `-nr:false`):**
   - `net8.0 --no-incremental`: **`0W/0E`** (`10.40 s`)
   - `win-x64`: **`0W/0E`** (`1.75 s`)
   - `linux-x64`: **`0W/0E`** (`1.55 s`)
2. **Headless xUnit & Repeat-3:**
   - Full headless (`Category!=Live3ProcessE2E`, `xUnit.MaxParallelThreads=4`): **`56/56 PASS`** (`4 s`, `0` skip)
   - Repeat-3 (`StudioSdk013DarkThemeAndDebtTests` + `StudioRealRobot3dAndE1WorkpieceTests`): **`30/30 PASS`** (`1 s` × 3, `0` flake)
3. **Live 3-Process Real-Robot E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1` nối daemon root `aa5d591d` & `ac0dc88b` & `config/robots`):**
   - **`3/3 PASS`** (`16.16 s`): `[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000`, `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=168 f058_kill_ms=50.10 LEAKED_PROCESSES=0`, `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=45.45 replay_max_skew_ns=0 LEAKED_PROCESSES=0`.
4. **Outsource Isolation Gate 1–4 (`verify_studio_isolation_gate.ps1`):**
   - **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** (`5/5` SDK `v0.1.3` SHA-256, Gate 1 `56/56` + `--headless-smoke`, Gate 2 `0` leak + `RobotHmi.Scene3D.Avalonia.dll` verified, Gate 3 `STUDIO_ISOLATED_PASS`, Gate 4 `24/24`, `LEAKED_PROCS = 0`).
5. **Dual Independent Read-Only Review (`R2`):**
   - Round-1: Spec `READY` (`0/0/3`), Code `REVISE` (`0/2/4` — `MAJOR-1` E1 detach atomicity, `MAJOR-2` Item #1 test rigor + `4 MINOR`).
   - Round-2 (sau vá dứt điểm toàn bộ `2 MAJOR` + `4 MINOR` + Spec `MINOR-2/3` và tái kiểm chứng toàn phần):
     - `brand-spec-reviewer` (`bafcd57c`): **`0 BLOCKER / 0 MAJOR / 1 MINOR` — `VERDICT: READY`**
     - `brand-code-reviewer` (`a7f27f41`): **`0 BLOCKER / 0 MAJOR / 0 MINOR` — `VERDICT: READY`**
6. **Strict Local Gate & Workspace Hygiene:**
   - `./scripts/gate_local.sh --strict` (`High`): **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.20 s]`, `repo-core-kernel: 43/43 [34.16 s]`, `repo-hardware: 8/8 [3.37 s]`).
   - **`9/9` root code repos `dirty = 0`**, `WORKSPACE_LEAKED_PROCS = 0`, `C: 16.67 GiB`, `E: 4.36 GiB`.

## 3. Next Unit
- **`AV3D-SDK-U3`** (`repo-hmi-cobot` + `repo-hmi-kuka` + hợp nhất đồng bộ 3 UI vào root `main`, khuyến nghị `/boost`): nâng `repo-hmi-cobot` lên 5 gói SDK `v0.1.3` + gắn `RobotHmi.Scene3D.Avalonia` đạt 7-STL/E1/ViewCube/nhãn 3D/nút `3D ON/OFF` FZ-G1 (giữ `audit_modularity.py 8/8` + xử lý tương thích `Cobot3dHudTcpFramesAndProfilesTests.cs:335-338` theo `AV3D-SDK-U1B-DEBT-01 #5`), nâng `repo-hmi-kuka` lên 4 gói lõi `v0.1.3` (`0` Avalonia), rồi hợp nhất `--no-ff` đồng bộ cả 3 UI (`Studio ba6a8bdf` + `Cobot` + `KUKA`) vào root `main` và xác minh `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`.
