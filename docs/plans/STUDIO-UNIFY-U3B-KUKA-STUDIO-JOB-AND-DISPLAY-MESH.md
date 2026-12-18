# Plan — `STUDIO-UNIFY-U3B-KUKA-STUDIO-JOB-AND-DISPLAY-MESH` (`R2`)

- **Date:** 2026-12-13
- **Repo / Branch / Worktree:** `repo-hmi-kuka` (`feat/studio-unify-u3b-kuka-studio-job` at `debug_output/STUDIO-UNIFY/kuka-u3b-wt`, parent `9e42edcc`)
- **Risk Tier:** `R2` (HMI SDK `v0.1.4` upgrade + KUKA Studio Job bridge & 3D workpiece/seam overlay; 0 Avalonia per `ADR-012`, 0 NetMQ, 0 edits to 8 sibling repos / 9 sealed files / `ADR-001..012` / `Robot_controller`)
- **Goal:**
  1. Replace the 4 core `.0.1.3.nupkg` files in `local-sdk-feed/` with the official root `.0.1.4.nupkg` packages (explicitly authorized; 0 Avalonia), update `SDK_FEED_SHA256.txt`, `.csproj` files, `KukaCleanCutContractTests`, `KukaSdk013UpgradeTests`, and `verify_kuka_isolation_gate.ps1` (`v0.1.4`, `CROSS_REPO_2UI` per `ADR-013`).
  2. Add `Hmi/Bridge/KukaStudioJobBridge.cs` over `GenericDaemonIpcAdapter` (`_ioLock`-serialized `GetStagedWeldJob()`, `StartStagedWeldJob(allowT1DryRun)`, `WeldStudioDisplayMeshLoader.Load(...)` for optional `weldstudio.cad_display_mesh/1` workpiece STL, 3D scene overlay syncing `cad:workpiece` + `seam:studio:*` trails into `KukaShellHost` + `HelixScene3DViewportAdapter`, and F058 fail-closed clearing).
  3. Add compact KUKA 16:10 Studio Job panel (`Hmi/Programs/StudioJobPanelViewModel.cs` + `StudioJobPanelView.cs`) registered on route `UI06-STUDIO-JOB-16X10` (Refresh, Load/Clear CAD Display Mesh, Dry-Run T1, Start AUT under controller `SafetyShield` + F058 <= 250 ms).
  4. Add TDD Red -> Green unit + STA + Live 3-Process E2E tests in `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaStudioJobUnifyTests.cs`.
- **Verification:** Release `/WarnAsError 0W/0E`, 100% xUnit + Live 3-Process E2E against merged root `robotcontroller_daemon.exe` (`LEAKED_PROCS = 0`, F058 <= 250 ms), `verify_kuka_isolation_gate.ps1` `4/4 PASS`, Dual Independent Read-Only Review `2/2 READY`, `--no-ff` merge to root `repo-hmi-kuka main`.
