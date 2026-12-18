# Checkpoint — STUDIO-UNIFY-U3C-COBOT-STUDIO-JOB-AND-DISPLAY-MESH

- **Task ID:** `STUDIO-UNIFY-U3C-COBOT-STUDIO-JOB-AND-DISPLAY-MESH` (`R2`)
- **Date:** 2026-12-13
- **Target Repo / Branch:** `repo-hmi-cobot` (`feat/studio-unify-u3c-cobot-studio-job` -> merged `--no-ff` into `main`)
- **Feature Commit:** `2be3653616c7c404fe8821a4e0029022b381d165` (`2be3653`)
- **Merge Commit (`main`):** `c280878652d77108c7de40eb5731cde36017d67f` (`c280878`) — `TREE_EQUAL = True`, `ROOT_DIRTY = 0`
- **Plan:** `docs/plans/STUDIO-UNIFY-U3C-COBOT-STUDIO-JOB-AND-DISPLAY-MESH.md`
- **Architecture Decision:** `repo-docs/decisions/ADR-013-single-studio-two-hmi-product-line.md` (`D1-A` + `D2-A`)

## Summary of Changes

1. **HMI SDK `v0.1.4` Adoption (`local-sdk-feed/`, `.csproj`):**
   - Replaced 5 `.0.1.3.nupkg` packages with official root `repo-hmi main @ 52a2a91c` `.0.1.4.nupkg` packages (4 core + `RobotHmi.Scene3D.Avalonia`, matching KUKA on all 4 core SHA-256 hashes; `0` WPF, `0` NetMQ).
   - Updated `local-sdk-feed/SDK_FEED_SHA256.txt` and `scripts/verify_cobot_isolation_gate.ps1` (enforcing `v0.1.4` + `-KukaRepoRoot` `CROSS_REPO_2UI` + `/XF .git` + Gate 4 `CobotStudioJobUnifyTests`).
2. **Thread-Safe Studio Job Bridge (`src/RobotHmi.Cobot.App/Bridge/CobotStudioJobBridge.cs`, `299 L`, `17.12 KB`):**
   - Consumes `GET_STAGED_WELD_JOB`, `START_JOB` (with `allow_t1_dry_run` in `ManualT1` and local `Auto` excluding `AUT_EXT` / `Wave7.AutExtEnabled`), and optional `weldstudio.cad_display_mesh/1` via `WeldStudioDisplayMeshLoader`.
   - Applies fail-closed SE(3) workpiece->base seam transform (`Parent == "base"`, orthonormal rigid 4x4, finite bounded coords, zero silent fallback on corrupt `PointsBaseMm`).
   - Enforces strictly acyclic lock DAG `_eventLock -> _overlaySync -> { _sync, CobotShellHost._sync, viewport._sync, _client._stateLock }`, post-lock `IsLinkFresh && SessionEpoch` validation, `_ownsDisplayWorkpiece` ownership flag (preserving E1 positioner `"cad:workpiece"`), and morphology-signature `(ActiveJoints, ArmDof, JointKindMask11)` invalidation.
3. **PolyScope X Studio Job Workspace & Shell Integration:**
   - `src/RobotHmi.Cobot.App/Apps/StudioJobTransferView.cs` (`275 L`, `17.40 KB`): 20 Hz UI dedup, offline fail-closed CAD mesh loading, `_busy` lock around `OpenFilePickerAsync`, clean unmount on `Window.Closed`.
   - `src/RobotHmi.Cobot.App/Shell/PolyScopeXHeaderBar.cs` (`15.20 KB`): added `HeaderStudioJobBtn` (`StudioJobButton`, `104x48 px`) accessible in BOTH `ManualT1` AND `AUTO` without touching `ApplicationLauncherView.cs` (`0` diff, preserving `12` AppTiles, `6` LegacyLauncherButtons, and `3` standard TechPacks).
   - `src/RobotHmi.Cobot.App/Shell/CobotShellHost.cs` (`353 L`): added `"cobot/studio-job"` route, `SetStudioOverlayHooks(beforeFreshTick, onInvalidated)` invoked outside `_sync`, `_sceneBuilder.ClearOverlays()` on fresh ticks, and live `ArcActive` sync (fixing sticky `ArcActive`).
   - `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` (`245 L`, `+4/-2 L`): mounted `StudioJobTransferView` and routed telemetry/banner ticks.
4. **Tests (`tests/RobotHmi.Cobot.Tests/CobotStudioJobUnifyTests.cs`, `674 L`):**
   - Covers SE(3) positive + 7 fail-closed negative cases, E1 `"cad:workpiece"` preservation across 5 ticks, concurrent `ApplyOverlayToScene` vs `SuddenDisconnect` + `ClearOnDisconnectOrStale` + reconnect `0`-zombie stress test, `T1`/`EXT`/`AUTO`/`JOG_ACTIVE`/`SAFETY_LOCKED`/`NO_VERIFIED_STAGED_JOB` gates, sticky `ArcActive` clear, offline display mesh fail-closed, `AUTO` access via `HeaderBar.StudioJobButton`, `12` AppTiles / `6` LauncherButtons / `3` TechPacks preservation, and Live 3-Process daemon E2E (`F058 <= 250 ms`, `LEAKED_PROCS = 0`).

## Verification Evidence

- **Product Diff Budget:** `TOTAL_SRC_PRODUCT_DIFF = 621 L` (`< 800 L`), `git diff --cached --check = 0`.
- **3-Target Release Build (`/WarnAsError`):** `net8.0`, `win-x64`, `linux-x64` -> `0 Warning(s), 0 Error(s)` (both in worktree and consolidated root `repo-hmi-cobot`).
- **Live 3-Process E2E + `CobotStudioJobUnifyTests`:** **8/8 PASS** (`B25_COBOT_3PROC_E2E_PASS` `deadman_ms=1.94`, `f058_kill_ms=42.65`; `CI_U10_3PROC_E2E_PASS` `gates=8/8_PASS`; `AV3D_COBOT_3PROC_E2E_PASS` `max_fk_err_mm=0.000E+000`, `f058_ms=70.25`; `LiveDaemon_StudioImport_CobotGetStagedWeldJob_DryRun_AndF058` PASS; `LEAKED_PROCS = 0`).
- **Concurrency Repeat:** `5/5` consecutive repeats of `Regression_Blocker1_SuddenDisconnectDuringContLoop` -> **30/30 PASS**.
- **Outsource Isolation Gate (`verify_cobot_isolation_gate.ps1 -KukaRepoRoot repo-hmi-kuka`):** **ALL 4 GATES PASS** (`163/163` Gate 1 + `49/49` Gate 4 + `CROSS_REPO_2UI = PASS: 4-core v0.1.4 SHA-256 Cobot==KUKA, KUKA 0-Avalonia, Cobot 5-pkg`).
- **Dual Independent Read-Only Review (Round-2):**
  - `brand-code-reviewer`: **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-spec-reviewer`: **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` non-blocking -> logged as `STUDIO-UNIFY-U3C-DEBT-01` in `DEBT.md`).

## Constraints & Limits Preserved

- `0` edits to `E:\DEV_CONTEXT_PROJECTs\Robot_controller`, `repo-contracts`, `repo-core-kernel`, `repo-hardware`, `repo-perception-ai`, 9 sealed files, `ADR-001..012`, `SafetyShield.*`, `RtCycle.*`, `CMakeLists.txt`, `BASELINE.json`.
- `PENDING_LINUX_HW`, `hardware_validated = false`, `live_arc_execution_authorized = false`.
