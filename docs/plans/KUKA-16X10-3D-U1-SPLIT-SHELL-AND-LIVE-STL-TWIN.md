# Plan: `KUKA-16X10-3D-U1-SPLIT-SHELL-AND-LIVE-STL-TWIN` (`R2`)
Trạng thái: COMPLETED_CONSOLIDATED_MAIN (`ee34dcd` -> merged `f47267d`)
Last updated: 2026-12-13

- **Task ID:** `KUKA-16X10-3D-U1-SPLIT-SHELL-AND-LIVE-STL-TWIN`
- **Risk Tier:** `R2`
- **Worktree / Branch:** `debug_output/KUKA-16X10-3D/kuka-u1-wt` (`feat/kuka-16x10-u1-split-3d-twin` from `repo-hmi-kuka main @ d8db3bc7`)
- **Product Diff Budget:** `< 800` lines added+deleted across `src/` (`0` Avalonia per `ADR-012`, `0` NetMQ, `0` duplicated FK/STL math).

## 1. Goal & Scope IN
1. **16:10 Split-Shell Layout (`1280x800` `NativeViewport`):**
   - Upgrade `HmiShellView` (`Width=1312, Height=904`), `TopbarView` (`597 + * + 92`), and `ShellChromeView` (`41 + * + 92`) to `1280x800` (`41` Left Rail + `632` 3D Twin + `515` `CentralWorkspace` + `92` Right slot).
   - Add `GridSplitter` (`TwinSplitHandle`) with drag clamp `[340, 820]` (`WorkspaceColumn MinWidth=327`) and double-click reset to `632 / 515`.
   - Implement `3D OFF` Shopfloor `0% GPU Mode` (`Twin3dOpen = false` -> `RenderingSuspended = true`, `TwinColumn = 0`, `CentralWorkspace` expands to `1147x696`); remove legacy detached popup 3D window (`ShowViewport3D`).
   - Add Left Rail bevel buttons: `3D` (`ON`/`OFF`), `Cell`, `Nav`.
2. **Live 7-STL Digital Twin on `RobotHmi.Scene3D.Core v0.1.3`:**
   - Build `KukaRobotVisualSyncService` (sandboxed `DiscoverRobotPackages` / `ConfigurePackagesDirectory` / `LoadRobotPackage` / `TryActivateModelById`, auto-loading YAML + 7 STLs for `kuka_kr10r1420`, `yaskawa_ma2010`, `yaskawa_gp110`, and 3..11-DOF fixtures using strictly `RobotHmi.Scene3D.Core`).
   - Extend `HelixScene3DViewportAdapter` with industrial brand palette (KUKA orange/graphite, Yaskawa Motoman blue/charcoal, N-DOF amber/steel), `RenderingSuspended` 0% GPU mode, Z-up camera presets (`ISO`, `SIDE`, `TOP`, `TCP`, `-`, `+`), TCP trail (`PATH`/`CLR`), and 3D-to-2D projected callouts (`WORLD`, `BASE`, `TOOL`).
   - Build `KukaTwinObserverView` (`696 px` height: `28` header + `632` stage + `36` footer) with HUD (`Model` + `APPLIED rN`, `Station`, `Mode`, `TCP XYZ`, `Feed`) and `F058 <= 250 ms` offline/stale lockout badge + motion lock.
3. **CLI & Tests:**
   - Extend `HmiLaunchOptions` & `App.xaml.cs` with optional `--packages-dir`, `--robot-yaml`, `--allow-lan` (preserving strict loopback default when `--allow-lan` is not set and rejecting `0.0.0.0`/`::`/traversal fail-closed).
   - Intentionally update frame dimensions in `ShellLayoutTests.cs` (`1280x800`, `632/515` split & `1147x696` `3D OFF`) and add comprehensive unit + Live 3-Process 21-STL `0.000 mm` FK parity E2E tests in `Kuka16x10SplitShellAndTwinU1Tests.cs`.

## 2. Scope OUT
- Full `CellPackageView` card catalog / `Apply SIM` workflow and interactive `RightJogRailView` `J1..J6 + E1` buttons (deferred to Unit 2 `KUKA-16X10-3D-U2-CELL-PACKAGE-AND-JOG-RAIL`).
- Any edits to C++ repos, `repo-hmi` SDK, 9 sealed governance files, or `ADR-001..012`.

## 3. Verification Gates (`R2`)
1. `dotnet build RobotHmi.Kuka.sln -c Release -p:TreatWarningsAsErrors=true` -> `0W/0E`; `src/` product diff `< 800 L`.
2. `100%` headless xUnit tests PASS + Live 3-Process E2E (`kuka_kr10r1420`, `yaskawa_ma2010`, `yaskawa_gp110` -> `21 STLs`, `max_fk_err_mm = 0.000E+000`, `f058_ms <= 250`, `LEAKED_PROCESSES = 0`).
3. `scripts/verify_kuka_isolation_gate.ps1` -> `4/4 PASS` (with `TEMP`/`TMP` redirected to `E:`).
4. Dual independent read-only review (`brand-spec-reviewer` & `brand-code-reviewer`) -> `2/2 VERDICT: READY`, re-verified after final edit.
5. `./scripts/gate_local.sh --strict` -> `LOCAL_GATE: PASS (9/9)` -> local commit & `--no-ff` merge into `repo-hmi-kuka main`.
