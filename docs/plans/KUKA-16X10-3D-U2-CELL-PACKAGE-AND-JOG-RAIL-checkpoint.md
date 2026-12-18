# Checkpoint: `KUKA-16X10-3D-U2-CELL-PACKAGE-AND-JOG-RAIL` (`R2`)
Trạng thái: COMPLETED_CONSOLIDATED_MAIN
Last updated: 2026-12-13

## 1. Commits & Scope Summary
- **Repo:** `repo-hmi-kuka`
- **Base `main` (post-U1):** `f47267dcdeeccbedb1b9f7fb5747e74fac532e5e` (`f47267d`)
- **Feature Commits (`feat/kuka-16x10-u2-cell-and-jog-rail`):** `2bd188d` + Round-3 hardening `fa0c9bcc41b9758c3000013c34c3332c72a0e7f1` (`fa0c9bc`)
- **Consolidated Root `main` Merge (`--no-ff`):** `79ae9ab24a1b3ab282a4a2456215df5604e18c9f` (`79ae9ab`, `TREE_EQUAL = True` [`0a78ea9cc47f18c9641aa45c046d53b7bd927b40`])
- **Diff Budget (`src/` vs `f47267d`):** `18` files, `+732 / -63` = **`795 < 800 L`** (`22` files total `+1512 / -85`, `0` Avalonia theo `ADR-012`, `0` NetMQ, `0` lặp lại toán FK/STL, `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..012`).

## 2. Key Deliverables
1. **Màn `Start-up — Cell & Robot Package` (`UI06-CELL-PACKAGE-16X10`):**
   - `CellPackageViewModel.cs` (`165 L`) + `CellPackageView.cs` (`165 L`): hiển thị danh sách gói YAML+STL từ `KukaRobotVisualSyncService` (`kuka_kr10r1420`, `yaskawa_ma2010`, `yaskawa_gp110`, & N-DOF), phân tách `APPLIED rN` (`#1E7E45`) vs `DRAFT` (`#FF7F2C`), dải `WriteLockStrip` khi `!IDLE`/rớt kết nối, và nút `Refresh`.
   - Đủ 6 softkeys đáy: `Station E1` (`UI06-STATION-R09`), `STL: ON`/`STL: OFF` (`StlMeshRenderingEnabled`), `Program KRL`, `Navigator` (`UI03-NAVIGATOR-R05`), `3D: ON`/`3D: OFF` (`Twin3dOpen`), và `Apply SIM` (gửi `MODEL` -> `SELECT_ROBOT_MODEL` xuống `robotcontroller_daemon`, tái đồng bộ readback & chỉ commit `APPLIED rN` + nạp YAML/7-STL khi daemon xác nhận `IsOk` & phiên `Fresh`, fail-closed giữ nguyên gói cũ nếu bị từ chối/`BUSY`).
   - Đăng ký route `UI06-CELL-PACKAGE-16X10` trong `HmiRouteCatalog` & `MainMenuModel.Tree["startup"]` (bảo toàn 66 baseline pins trong `ApprovedRoutes.json`).
2. **Cột `RightJogRailView` `92 px` & Hardening Đồng bộ / Fail-Closed Jog:**
   - `TopbarView` slot phải `92x50`: nút `COORD 1:1` xoay `JOINT -> WORLD -> BASE -> TOOL`.
   - `RightJogRailView.cs` (`173 L`, `92x750`): đèn trạng thái bật **đèn đỏ `CELL LOCK` (`#A22C23`)** khóa cứng Jog khi mở `UI06-CELL-PACKAGE-16X10`, `F058 LOCK` khi offline/stale, `HOLD EN (T1)` / `1:1 JOG OK`, 6 ô `J1..J6` + nút Deadman Enable T1 + ô `E1` nối `JogHoldController` (`JOG_BEGIN`/`JOG_RENEW`/`JOG_STOP`).
   - Hardening `HmiSimRuntimeClient` (`SemaphoreSlim _syncGate = new(1, 1)` tuần tự hóa `SourceSequence` + `_inFlightOps`/`IsSyncInFlight` nhả trước `Changed?.Invoke()`), hàng rào thế hệ `_railJogGen` chặn fast tap-release reordering & ngắt Deadman turn-OFF fail-closed trước `SyncAsync()`, và kiểm tra rò rỉ đúng PID sinh ra (`IsPidAlive`).

## 3. Verification, Dual Review & Live Computer Use Evidence
- **Root Release Build (`/WarnAsError`):** `0 Warning(s), 0 Error(s)`.
- **Live 3-Process E2E (`5x3 = 15/15` trên worktree + `3/3` hậu merge trực tiếp trên root `79ae9ab`):** `robots=3 stls=21 max_fk_err_mm=0.000E+000 j1_jog_deg=0.222 f058_ms=104.34` (`U1 f058_ms=104.24`, `B24 f058_kill_ms=47.58`), `ROOT_LIVE_E2E_OWN_LEAKED_PROCS = 0`.
- **Outsource Isolation Gates:**
  - `repo-hmi-kuka\scripts\verify_kuka_isolation_gate.ps1`: **`ALL 4 OUTSOURCE ISOLATION GATES PASSED`** (`1020/1020` isolated xUnit + `37/37` AntiFakeTelemetryGate, `0` Avalonia theo `ADR-012`).
  - `repo-hmi-studio\scripts\verify_studio_isolation_gate.ps1`: **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS; 4-core 3/3 + Scene3D.Avalonia 2/2 + KUKA 0-Avalonia`).
- **Round-3 Dual Independent Read-Only Review (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`5c7f91b0-952f-4aed-b199-ace7bdf6748e`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`26be4630-6220-46ca-ae66-adb12318d643`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 1 MINOR` — ghi nhận tại `DEBT.md` `KUKA-16X10-U2-DEBT-01`).
- **Strict Local Gate:** `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS (9/9)`** (`4/4 [0.12 s] + 43/43 [26.60 s] + 8/8 [3.59 s]`).
- **Live Computer Use 16:10 3D Verification (`RobotHmi.Kuka.exe` nối `robotcontroller_daemon.exe` & `robotperception_daemon.exe`, `OWN_LIVE_PROCS = 0` sau teardown):**
  - `debug_output/KUKA-16X10-3D/screenshots/00_kuka_16x10_initial_offline.png` (`F058 LOCK` offline fail-closed).
  - `debug_output/KUKA-16X10-3D/screenshots/01_kuka_16x10_live_3d_navigator.png` (live `[SIM] · ipc/1.1`, 7-STL KUKA KR 10 R1420 cam công nghiệp + `WORLD`/`BASE`/`TOOL` + `TCP: X 972.6 · Y 0.0 · Z 917.4 mm` + `Navigator` + `RightJogRailView`).
  - `debug_output/KUKA-16X10-3D/screenshots/02_kuka_16x10_live_3d_cell_package_lock.png` (`Start-up — Cell & Robot Package` 3 thẻ gói robot + 6 softkeys + đèn đỏ `CELL LOCK` trên `RightJogRailView`).
  - `debug_output/KUKA-16X10-3D/screenshots/03_kuka_16x10_live_3d_yaskawa_ma2010_applied.png` (live `Apply SIM` `SELECT_ROBOT_MODEL` sang 7-STL Motoman xanh `Yaskawa_MA2010`, `APPLIED r2`, `TCP: X 1408.8 · Y 0.0 · Z 1288.2 mm`, `J5 -45.0°`).
- **Safety Boundaries:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.
