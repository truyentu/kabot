# Checkpoint — AV3D-SDK-U3A: `repo-hmi-cobot` Shared `RobotHmi.Scene3D.Avalonia` (SDK `v0.1.3`) & FZ-G1 GPU Saver

- **Task ID:** `AV3D-SDK-U3A-COBOT-SHARED-SCENE3D-SDK-013-FZG1`
- **Risk Tier:** `R2`
- **Date:** `2026-12-11`
- **Approved Decisions:** `D1=A` (tách `U3A` local feature commit trên worktree cô lập `debug_output/AV3D-SDK/cobot-u3a-wt`, nhánh `feat/av3d-sdk-u3a-cobot-scene3d`, giữ root `repo-hmi-cobot @ 6215c41a` chờ hợp nhất đồng bộ 3 UI trong `AV3D-SDK-U3B`), `D2=A` (Thin Facade `AvaloniaOpenGlViewportAdapter` bọc `AvaloniaScene3DViewportControl` + `Scene3DViewportOverlayControl` với `_zoneCache` nguyên tử + sửa `CobotShellHost` phát `BuildDiffSnapshot(0, 0)` khi F058 stale/disconnected -> đóng `AV3D-SDK-U1B-DEBT-01 #5` với `0` sửa `Cobot3dHudTcpFramesAndProfilesTests.cs` / `OmniCoreMainWindow.cs` / `OperatorAutonomyScreenView.cs` / `MixedNdofJointsControl.cs`), `D3=A` (thay thế đích danh 4 `.0.1.2.nupkg` bằng 5 `.0.1.3.nupkg` chính thức từ `debug_output/AV3D-SDK/nupkg_013_main/` khớp `repo-hmi main @ 36bbf3a8`), `D4=A` (thêm CLI tùy chọn `--packages-dir` / `--robot-yaml` trên `Program.cs` & `App.cs`, bảo toàn `--headless-smoke` và Light Theme)
- **Status:** **LOCAL FEATURE COMMIT COMPLETED (`6ef63d20`), PENDING `AV3D-SDK-U3B` (KUKA `v0.1.3` 0-Avalonia + SYNCHRONIZED 3-UI `--no-ff` MERGE)** (`PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`)

## 1. Git Commit & Scope Metrics
- **Feature branch / worktree:** `feat/av3d-sdk-u3a-cobot-scene3d` @ `debug_output/AV3D-SDK/cobot-u3a-wt`
  - **Commit:** `6ef63d2062d45cfd7a3e588228841e567f4089ee` (`6ef63d20`, parent `6215c41a`, `WT_DIRTY = 0`, `0` merge `main`, `0` push remote)
  - **Root `repo-hmi-cobot`:** giữ nguyên `main @ 6215c41a` (`dirty = 0`) theo `D1=A`.
- **Diff Summary (`21 files changed, +1160/-363`):**
  - `TOTAL_RAW_PROD_DIFF = 720 L` (`+369/-351`, `<= 785 L <= 800 L`), `ACTIVE_PROD_DIFF = 428 L <= 465 L`, `Program.cs + App.cs = 33 L <= 35 L` (`+21/-0` + `+11/-1`).
  - Feed & Packaging: thay 4 `.0.1.2.nupkg` bằng 5 `.0.1.3.nupkg` chính thức (4 lõi + `RobotHmi.Scene3D.Avalonia`), cập nhật `SDK_FEED_SHA256.txt` (5 SHA-256), `RobotHmi.Cobot.App.csproj`, `RobotHmi.Cobot.Tests.csproj`, và `scripts/verify_cobot_isolation_gate.ps1` (bảo toàn `UTF-8 BOM + CRLF`, khóa đủ 5 `.nupkg`, đúng 1 `RobotHmi.Scene3D.Avalonia.*.nupkg`, kiểm 2 cột manifest + cấm trùng khóa + cấm `\`/`/`, xác minh `RobotHmi.Scene3D.Avalonia.dll` ở đủ 3 output `net8.0`/`win-x64`/`linux-x64`, Gate 4 gồm `CobotSdk013Scene3dAndFzg1Tests`).
  - Product C#:
    1. `Viewport3D/AvaloniaOpenGlViewportAdapter.cs` (`170 L`, `10.65 KB`, `gt240=0`, `+131/-292`): Thin Facade over `AvaloniaScene3DViewportControl` + `Scene3DViewportOverlayControl`; `UpsertZoneOverlayNodes` duyệt 1 lượt & `_zoneCache` đồng bộ 1:1 với `Inner` (xóa khi `obbCount > 0 || !preserve` hoặc `rawNodes > 0 && validNodes == 0`, chống zombie zone resurrection); `ApplyViewPreset(Top/Front)` gán `TopXY`/`FrontXZ`; `FitAll` kiểm hữu hạn; guard `ReferenceEquals(e.Source, this)`; `Dispose()` gỡ `EntityPicked` + `Overlay.Detach()` + `Inner.Dispose()`.
    2. `Viewport3D/Viewport3DHudOverlay.cs` (`148 L`, `17.86 KB < 17.90 KB`, `gt240=0`, `+28/-38`): bố cục Grid 2 hàng (`Auto,*`) né ViewCube ở `1280x800`, thêm `Render3dToggleButton` (`3D: ON/OFF`, `76x48`, không phá đếm `CameraButtons=8`/`LayerChips=4`), badge `Viewport3dPausedBadge` nhường ưu tiên F058 `_stale`, gắn `RobotVisualSync` với `() => _win?.OperatorView?.CompactViewport` lazy & đồng bộ `ModelBackupView.RobotModelActivated`, dọn dead `BuildGhostNodes`/`TryFit`.
    3. `Viewport3D/CobotRobotVisualSyncService.cs` (mới, `119 L`, `9.05 KB`, `gt240=0`): `DiscoverRobotPackages` sandbox (chặn rỗng/control/UNC/reparse + kiểm `fullRoot.StartsWith(@"\\")`), `ConfigurePackagesDirectory` không ghi đè `_packagesDir` nếu YAML ban đầu lỗi, `_opSync` tuần tự hóa nạp gói 7-STL / gắn & gỡ phôi E1 (đăng ký mesh trước `TrySetAttachedWorkpiece`), truyền `chain: null` cho `CompactViewport` để giữ nguyên tay máy procedural `j1..j6` trên màn hình Operator khi nạp YAML tên khớp thật, và ủy quyền trực tiếp `HasAttachedE1Workpiece => _shellHost.HasAttachedPositionerWorkpiece`.
    4. `Shell/CobotShellHost.cs` (`332 L`, `19.72 KB`, `gt240=0`, `+55/-17`): bổ sung `ActiveRobotModel`, `LastFk`, `HasAttachedPositionerWorkpiece`, `SetActiveRobotModel(null)` gọi `ClearRobotNodesOnlyLocked()` (gỡ cả phôi E1), `TrySetAttachedWorkpiece`/`ClearAttachedWorkpiece`; `ProcessTelemetryTickAsync` kiểm chặt `ActiveJoints`, `ArmDof`, `|q[i]| <= 1e6`, đuôi bất hoạt bằng `0` theo M2-DEBT-02 (`AreJointsFiniteWithZeroTail`), và phát `BuildDiffSnapshot(0, 0)` khi `UnknownDisconnected`/`StaleTelemetry`.
    5. `Program.cs` (`80 L`, `gt240=0`, `+21/-0`) & `App.cs` (`31 L`, `gt240=0`, `+11/-1`): `CobotLaunchOptions.Parse` kiểm chặt thiếu giá trị / cờ làm giá trị / phần tử `null`; `App.ApplyLaunchOptionsSafe` fail-closed; giữ nguyên `--headless-smoke` và Light Theme.
  - Tests: `CobotSdk012UpgradeTests.cs` chỉ đổi đúng dòng 141 (`2 -> 3`); thêm `CobotSdk013Scene3dAndFzg1Tests.cs` (`770 L`) phủ 5 gói `0.1.3.0`, Light Theme, 7-STL Blinn-Phong + E1 vị trí & ma trận quay `R`, ViewCube + nhãn 3D không chồng ở `1136x584`, `CompactViewport` procedural arm regression, `3D: ON/OFF` & `_pBox` vs `_stale`, `AV3D-SDK-U1B-DEBT-01 #5` + đủ 4 đường F058 + partial E1 clear + M2-DEBT-02 corrupt tail + `ArmDof` mismatch + `|q|>1e6` + `SetActiveRobotModel(null)` + zombie zone, CLI validation, và Live 3-Process 3-Real-Robot 21-STL `0.000E+000 mm` FK parity + `f058Ms <= 250.0`.
  - Frozen files (`0` edits): `Cobot3dHudTcpFramesAndProfilesTests.cs`, `CobotAutonomyAndTechPacksR3Tests.cs`, `OmniCoreMainWindow.cs`, `OperatorAutonomyScreenView.cs`, `MixedNdofJointsControl.cs`, `docs/inspire/cobot-hmi/BASELINE.json` (SHA-256 `c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`), 9 file niêm phong, `ADR-001..012`.

## 2. Verification Evidence (Post-Final-Edit)
1. **Modularity & Hygiene:**
   - `audit_modularity.py` (`11` focus+touched/new files): **`PASS (fail=0, warn=0, legacy_debt=0, gt240=0)`**.
   - `BASELINE.json` SHA-256 unchanged (`match=True`); `verify_cobot_isolation_gate.ps1` `BOM=True, PURE_CRLF=True`.
2. **`3/3` Release Builds (`net8.0`, `win-x64`, `linux-x64`, `-p:TreatWarningsAsErrors=true`):** **`0W/0E`**.
3. **Headless xUnit & Repeat-3:**
   - Full Headless (`xUnit.MaxParallelThreads=4`): **`159/159 PASS`** (`0` failed, `0` skipped).
   - Repeat-3 `CobotSdk013Scene3dAndFzg1Tests`: **`15/15 PASS`** (`5/5 × 3`, `0` flake).
4. **Live 3-Process Real-Robot E2E (nối daemon root `aa5d591d` & `ac0dc88b` & `config/robots`):**
   - `CobotSdk013Scene3dAndFzg1Tests`: **PASS** (`[AV3D_COBOT_3PROC_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000 f058_ms=75.33 <= 250.0`).
   - `CobotThreeProcessLiveE2eTests` (`B25`): **PASS** (`[B25_COBOT_3PROC_E2E_PASS] deadman_ms=1.38 f058_kill_ms=35.58 span_node=sf_appr tend_arc_off=true`, `LEAKED_PROCESSES=0`).
   - `CI-U10` (`CobotAutonomyAndTechPacksR3Tests`): PASS trong `task-166` (`audit_us=51.8`) và `task-214` (`audit_us=559.6`, logic runtime y hệt trước thao tác tách 1 dòng dài tại `Program.cs`), và gặp lỗi sẵn có của `repo-controller-app` C++ daemon `#BSTEP` (`JOINT_ACC_LIMIT` tại `BackwardTraceRingBuffer.cpp:114-149` / `HybridBurstOrchestrator.cpp:409-439` mỗi khi `bstep -> jogstop >= 4.5 ms` trên Windows) — đã xác minh tái hiện **y hệt** trên baseline chưa sửa `repo-hmi-cobot @ 6215c41a` (`ROOT_CI_U10_EXIT=1`, `ROOT_COBOT_DIRTY=0`), ghi minh bạch tại `DEBT.md` (`CTRL-BSTEP-DEBT-01`).
5. **Outsource Isolation Gate 1–4 (`verify_cobot_isolation_gate.ps1`):**
   - **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`5/5` SDK `v0.1.3` SHA-256, `3/3` Release `0W/0E`, Gate 1 `159/159` + `--headless-smoke`, Gate 2 `0` leak + `RobotHmi.Scene3D.Avalonia.dll` verified, Gate 3 `COBOT_ISOLATED_PASS`, Gate 4 `45/45`).
6. **Strict Local Gate & Workspace Hygiene:**
   - `./scripts/gate_local.sh --strict` (`High`): **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4`, `repo-core-kernel: 43/43`, `repo-hardware: 8/8`).
   - **`9/9` root code repos `dirty = 0`**, `WORKSPACE_LEAKED_PROCS = 0`, `C: 14.22 GiB`, `E: 3.36 GiB`.
7. **Dual Independent Read-Only Review (`R2`):**
   - Round-1: Spec `66d3e10b` (`0/1/4 REVISE`), Code `78682a37` (`0/5/6 REVISE`).
   - Round-2 (sau khi đóng trọn `1+5 MAJOR` và `4+6 MINOR`, tái kiểm chứng hậu sửa cuối):
     - `brand-spec-reviewer` (`66d3e10b`): **`0 BLOCKER / 0 MAJOR / 0 MINOR` — `VERDICT: READY`**
     - `brand-code-reviewer` (`78682a37`): **`0 BLOCKER / 0 MAJOR / 1 MINOR` (`MINOR-R2-1`, phi-chặn -> `AV3D-SDK-U3A-DEBT-01`) — `VERDICT: READY`**

## 3. Next Unit
- **`AV3D-SDK-U3B-KUKA-SDK-013-AND-3UI-CONSOLIDATION`** (`R2`, khuyến nghị `/boost`): nâng `repo-hmi-kuka` lên 4 gói lõi HMI SDK `v0.1.3` (giữ tuyệt đối `0` gói Avalonia theo `ADR-012`) + cập nhật `scripts/verify_kuka_isolation_gate.ps1` (`UTF-8 no-BOM + LF`) & `KukaCleanCutContractTests.cs` + kiểm chứng `KUKA` 0-Avalonia, rồi hợp nhất `--no-ff` đồng bộ cả 3 repo UI (`repo-hmi-studio ba6a8bdf` + `repo-hmi-cobot 6ef63d20` + `repo-hmi-kuka U3B`) vào root `main` và xác minh `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS` (4 gói lõi 3/3 + `RobotHmi.Scene3D.Avalonia` 2/2 + KUKA 0-Avalonia) + Live 3-Process E2E + `./scripts/gate_local.sh --strict` PASS `9/9`.
