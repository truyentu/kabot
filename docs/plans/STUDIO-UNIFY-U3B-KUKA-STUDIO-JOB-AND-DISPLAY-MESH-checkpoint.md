# Checkpoint — `STUDIO-UNIFY-U3B-KUKA-STUDIO-JOB-AND-DISPLAY-MESH` (`R2`)

- **Date:** 2026-12-13
- **Status:** **DONE & MERGED (`--no-ff`) into `repo-hmi-kuka main`**
- **Feature Branch / Commit:** `feat/studio-unify-u3b-kuka-studio-job` @ `cda56bf` (worktree `debug_output/STUDIO-UNIFY/kuka-u3b-wt`)
- **Consolidated Root Commit:** `repo-hmi-kuka main` @ `d0fac6d` (`TREE_EQUAL = True`, `ROOT_DIRTY = 0`, root Release `/WarnAsError` `0W/0E`)
- **Product `src/` Diff:** `597 L` (`tracked = 84 L`, `new = 513 L`, strictly `< 800 L`), `DIFF_CHECK = 0`, `0` Avalonia (ADR-012), `0` NetMQ, `0` edits to 8 sibling repos / 9 sealed files / `ADR-001..012` / `Robot_controller`.

## Summary of Changes
1. **HMI SDK `v0.1.4` Upgrade (4 core packages, 0 Avalonia per ADR-012):**
   - Replaced the 4 authorized `.0.1.3.nupkg` files with the official root `.0.1.4.nupkg` packages (`Abstractions`, `MockServer`, `Protocol`, `Scene3D.Core`) in `local-sdk-feed/`, updated `SDK_FEED_SHA256.txt`, `.csproj` pins, `KukaCleanCutContractTests`, `KukaSdk012UpgradeTests`, `KukaSdk013UpgradeTests`, and `scripts/verify_kuka_isolation_gate.ps1` (enforcing `.0.1.4.nupkg` Precheck + hardened `-CobotRepoRoot` `CROSS_REPO_2UI` parity verification).
2. **Thread-Safe `KukaStudioJobBridge` & `GenericDaemonIpcAdapter.TryExecuteLockedClientIo`:**
   - Serialized `GET_STAGED_WELD_JOB` and `START_JOB` (`allow_t1_dry_run`) over `_ioLock` with strict `_ioLock -> _stateLock` ordering, post-call `!_client.IsConnected` disconnect detection (`ForceDisconnectFast`), and transport-scoped exception handling.
   - Enforced coordinate frame safety in `BuildSeamTrails` (`seam:studio:*` NodeId, explicit `T_base_wp` SE(3) transform or fail-closed skip when `PointsBaseMm` is absent; never plots raw WP coordinates as `"base"`).
   - Implemented F058 / session / model / controller-clear invalidation (`Status.JobState == "EMPTY"`, `JobId` mismatch, `WeldState.HasWeldJob == false`), 20 Hz `RegisterMesh` idempotency (`MeshRegisterCount`), `HelixScene3DViewportAdapter.RegisterMesh` visual refresh for same-bounds STL replacement, bounds validation (`<= 1e6 mm`), and non-destructive `CadMultiSeamTechPack` seam ownership.
3. **KUKA 16:10 `StudioJobPanelView` / `StudioJobPanelViewModel` (`UI06-STUDIO-JOB-16X10`):**
   - Wired left rail `Job` button (`RailStudioTag` / exclusive `RailCellTag`), `File > Studio Job (OLP)` menu entry, Recent label, touch `Close` button, `_inflightRefresh` coalescing, async `Task.Run` CAD mesh loading, post-tick `SyncUiAfterTick()` 20 Hz dedup, and shell `!StudioJob.Busy` interlocks.

## Verification Evidence
- **Build:** Release `/WarnAsError` `0 Warning(s), 0 Error(s)` (both worktree and consolidated root `repo-hmi-kuka`).
- **Live 3-Process E2E + StudioJob Unify:** `11/11 PASSED` (`5/5 KukaStudioJobUnifyTests` + `7/7 Live3ProcessE2E` against merged root `robotcontroller_daemon.exe` & `robotperception_daemon.exe`, `0.000 mm` FK parity, `F058 = 28.70..74.11 ms <= 250 ms`, `LEAKED_PROCS = 0`).
- **Outsource Isolation Gate (`verify_kuka_isolation_gate.ps1`):** `4/4 PASS` (`1039/1039` Gate 1, `56/56` Gate 4, `--sta-smoke` PASS, `0` Avalonia, `0` path leak; `CROSS_REPO_2UI` to be run cross-repo once Unit 3C merges `repo-hmi-cobot` to `v0.1.4`).
- **Dual Independent Read-Only Review:** `brand-spec-reviewer` **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`) + `brand-code-reviewer` **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
- **Limits:** `PENDING_LINUX_HW`, `hardware_validated = false`, `live_arc_execution_authorized = false`.
