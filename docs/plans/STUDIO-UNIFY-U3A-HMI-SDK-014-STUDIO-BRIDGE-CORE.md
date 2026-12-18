# Plan — `STUDIO-UNIFY-U3A-HMI-SDK-014-STUDIO-BRIDGE-CORE` (`R2`)

- **Date:** 2026-12-13
- **Repo / Branch / Worktree:** `repo-hmi` (`feat/studio-unify-u3a-hmi-sdk-014` at `debug_output/STUDIO-UNIFY/hmi-u3a-wt`, parent `36bbf3a8`)
- **Risk Tier:** `R2` (HMI SDK `v0.1.4` contracts, pure `net8.0` display mesh loader, deterministic mock server, NuGet pack + Gate 1/2/4 verification; 0 edits to 8 sibling repos, 9 sealed files, `ADR-001..012`, `Robot_controller`)
- **Goal:**
  1. Bump HMI SDK version `0.1.3` -> `0.1.4` (`Directory.Build.props` + `scripts/pack_hmi_sdk.ps1` default + `CROSS_REPO_2UI` per `ADR-013`).
  2. Add `StagedWeldJobContracts.cs` (`StagedWeldJobDto`, `StagedWeldSeamDto`, `StagedWeldFrameDto`, `StagedWeldJobCodec`) and `IpcV11Client.StudioJob.cs` (`GetStagedWeldJob`, `ImportStagedWeldJobJson`, `StartStagedWeldJob`) in `RobotHmi.Protocol` (pure `net8.0`, 0 UI/Avalonia/NetMQ refs).
  3. Promote fail-closed `WeldStudioDisplayMeshLoader` (`weldstudio.cad_display_mesh/1` + SHA-256 Binary STL verifier, 0 UI dependencies) into `RobotHmi.Scene3D.Core` so both `repo-hmi-kuka` (WPF, 0-Avalonia per `ADR-012`) and `repo-hmi-cobot` (Avalonia) share one authoritative implementation.
  4. Wire deterministic `IMPORT_WELD_JOB`, `GET_STAGED_WELD_JOB`, and `joints_rad`/`external_axes_rad`/`runner_state` aliases into `RobotHmi.MockServer/DeterministicMockCellState.cs` for offline testing of both HMIs.
  5. Add comprehensive TDD Red -> Green tests in `tests/RobotHmi.SdkTests/StudioBridgeSdk014Tests.cs` and verify all 5 `.nupkg` packages via `pack_hmi_sdk.ps1 -Version 0.1.4 -RunIsolationGate`.
- **Verification:** `dotnet test` / SDK + Avalonia test suites 100% PASS, `0W/0E`, `pack_hmi_sdk.ps1 -Version 0.1.4 -RunIsolationGate` PASS (Gate 1/2/4 + 0 path/source leak + 4 core 0-Avalonia), Dual Independent Read-Only Review `2/2 READY`, `--no-ff` merge to root `repo-hmi main`, official root `v0.1.4` pack to `debug_output/STUDIO-UNIFY/nupkg_014_main/`.
