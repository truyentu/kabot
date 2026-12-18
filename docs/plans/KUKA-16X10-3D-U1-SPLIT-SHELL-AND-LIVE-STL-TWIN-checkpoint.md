# Checkpoint: `KUKA-16X10-3D-U1-SPLIT-SHELL-AND-LIVE-STL-TWIN` (`R2`)
Trạng thái: COMPLETED_CONSOLIDATED_MAIN
Last updated: 2026-12-13

## 1. Commits & Scope Summary
- **Repo:** `repo-hmi-kuka`
- **Base `main`:** `d8db3bc7`
- **Feature Commit (`feat/kuka-16x10-u1-split-3d-twin`):** `ee34dcd` (`debug_output/KUKA-16X10-3D/kuka-u1-wt`)
- **Consolidated Root `main` Merge (`--no-ff`):** `f47267dcdeeccbedb1b9f7fb5747e74fac532e5e` (`f47267d`, `TREE_EQUAL = True`)
- **Diff Budget (`src/`):** `12` files, `+683 / -89` = **`772 < 800 L`** (`15` files total `+1254 / -93`, `0` Avalonia theo `ADR-012`, `0` NetMQ, `0` lặp lại toán FK/STL).
- **Disk Cleanup D1 (`E:`):** Gỡ `16` `test_scratch` junctions nội bộ không traverse và xóa đích danh 3 thư mục build nháp đã hợp nhất (`debug_output/B21-DEBT01-{U3B,U3A,SALTED-AUTH}/build`), giải phóng `+3.17 GiB` trên `E:`, `PROTECTED_MISSING = 0`.

## 2. Key Deliverables
1. **16:10 Split-Shell (`1280x800` `NativeViewport`, `1312x904` Window):**
   - `HmiShellView.xaml{.cs}`, `TopbarView.xaml`, `ShellChromeView.xaml`: `41 px` Left Rail (`3D ON/OFF`, `Cell`, `Nav`) + `632 px` 3D Twin + `515 px` `CentralWorkspace` + `92 px` Right slot.
   - `GridSplitter` (`TwinSplitHandle`) kẹp biên `[340, 820]` (`WorkspaceColumn MinWidth=327`) + double-click khôi phục `632 / 515`.
   - `3D OFF` Shopfloor `0% GPU Mode` (`RenderingSuspended = true`, `CentralWorkspace` mở rộng `1147x696`); bỏ hoàn toàn cửa sổ popup 3D rời.
2. **Live 7-STL Digital Twin trên `RobotHmi.Scene3D.Core v0.1.3`:**
   - `KukaRobotVisualSyncService.cs` (`126 L`): khám phá gói robot sandboxed, tự nạp YAML + 7 STL cho `kuka_kr10r1420`, `yaskawa_ma2010`, `yaskawa_gp110`, và 3..11-DOF.
   - `HelixScene3DViewportAdapter.cs`: bảng màu công nghiệp theo hãng (KUKA cam/graphite, Yaskawa Motoman xanh/charcoal, N-DOF hổ phách/steel), camera Z-up `ISO`/`SIDE`/`TOP`/`TCP`/`-`/`+`, vết `PATH`/`CLR`, nhãn chiếu 3D-sang-2D `WORLD`/`BASE`/`TOOL`, `RenderingSuspended`.
   - `KukaTwinObserverView.cs` (`196 L`): thanh 3D `28 + 632 + 36 = 696 px`, HUD `Model`/`APPLIED rN`/`Station`/`Mode`/`TCP XYZ`/`Feed`, và khóa `F058 <= 250 ms`.
3. **CLI & Tests:**
   - Mở tùy chọn CLI `--packages-dir`, `--robot-yaml`, `--allow-lan` (giữ mặc định loopback chặt và chặn fail-closed `0.0.0.0`/`::`/traversal).
   - Cập nhật có chủ đích `ShellLayoutTests.cs` sang khung 16:10 (`1280x800`) + thêm `Kuka16x10SplitShellAndTwinU1Tests.cs` (`564 L`).

## 3. Verification & Dual Review Evidence
- **Release Build (`/WarnAsError`):** `0 Warning(s), 0 Error(s)`.
- **Headless xUnit & Outsource Isolation Gate:** `verify_kuka_isolation_gate.ps1` **`4/4 PASS`** (`1017/1017` isolated xUnit + `35/35` AntiFakeTelemetryGate, `TEMP` trỏ sang `E:`).
- **Live 3-Process E2E:** `2/2 PASS` (`21 STLs`, `max_fk_err_mm = 0.000E+000`, `f058_ms <= 250`, `0` leaked procs).
- **Dual Independent Read-Only Review (`2/2 VERDICT: READY`):**
  - `brand-code-reviewer` (`1f39fc65-4a58-4363-bb59-1dc300328aaa`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 4 MINOR`).
  - `brand-spec-reviewer` (`4110507c-5edd-4841-8161-b8224f0bcb01`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR`).
- **Strict Local Gate:** `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS (9/9)`**.
- **Safety Boundaries:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.
