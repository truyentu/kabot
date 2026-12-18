# Plan — AV3D-SDK-U1B: Avalonia 3D Controls, HMI SDK v0.1.3 (5 Packages) & ADR-012

- **Task ID:** `AV3D-SDK-U1B-CONTROLS-SDK-013-AND-ADR012`
- **Risk Tier:** `R2` (Shared Avalonia OpenGL 3D Viewport & Overlay Controls + HMI SDK `v0.1.3` Packaging/Isolation Gate + Architectural ADR)
- **Approved Decisions:** `D1=A` (free 5 named superseded C++ scratch build dirs on `E:` `~4.21 GiB`), `D2=A` (hide floating 3D labels when `RenderingSuspended == true`), `D3=A` (local commit + `--no-ff` merge into `repo-hmi main` + export 5 official `.0.1.3.nupkg` to `debug_output/AV3D-SDK/nupkg_013_main/`; keep `repo-docs` uncommitted like `ADR-011`; `0` push remote)
- **Target Repo & Baseline:** `repo-hmi` `main @ 3a75eae6`
- **Branch / Worktree:** `feat/av3d-sdk-u1b-controls-sdk-013` @ `debug_output/AV3D-SDK/hmi-u1b-wt`

## 1. Objective
Complete the 5th shared SDK package `RobotHmi.Scene3D.Avalonia` (`v0.1.3`) with its two cross-platform Avalonia controls (`AvaloniaScene3DViewportControl` + `Scene3DViewportOverlayControl`), upgrade `pack_hmi_sdk.ps1` to pack & isolate all 5 packages (4 core packages strictly Avalonia-free; 5th package strictly pinning `Avalonia 11.2.5` with `0` WPF / `0` NetMQ / `0` MockServer / `0` Desktop / `0` P-Invoke / `0` unsafe / `0` host-path leak + Gate 1 Consumer #3), document the boundary via `ADR-012` (`Extends: ADR-007`) and `docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md`, and export the official 5 `v0.1.3` `.nupkg` artifacts from `repo-hmi main`.

## 2. Files Allowed (`repo-hmi STAGED_PROD_DIFF <= 800 L`)
### Product (`repo-hmi` worktree)
1. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/AvaloniaScene3DViewportControl.cs` — `OpenGlControlBase, IScene3DViewportAdapter, IDisposable`: OpenGL 150 + GLES 300 Blinn-Phong 10-float shader (`GCHandle` managed pinning, `0` unsafe / `0` P/Invoke), 2D `DrawingContext` fallback, `RenderingSuspended` (`OFF` GPU suspend for FZ-G1), Ghost FK (`SetGhostNodes`, `SetGhostFromFk`, `ClearGhostNodes`, `GhostPreviewVisible`), `UpsertZoneOverlayNodes` + `PreserveWorkspaceZonesOnRobotTick` (`obb:WorkspaceZone:` preserved on robot ticks, cleared fail-closed on F058 disconnect/empty snapshot), 7-STL real robot + E1 positioner + CAD/link isolation, 8 layer flags + `ShowSeams` alias + `RegisterMesh` alias, Cobot camera profile hooks (`MinDistanceMm`, `ResetCamera`, `OrbitByRadians`, `ZoomByFactor`), raycast picking + pointer interaction.
2. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DViewportOverlayControl.cs` — pure Avalonia 2D high-DPI overlay (`Control, ICustomHitTest`): normal-culled interactive ViewCube (`nDotV > 0.28`, click-through outside cube) + deterministic spiral AABB anti-overlap 3D pill labels (auto-hidden when attached viewport `RenderingSuspended == true` per `D2=A`).
3. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DCameraRig.cs` — additive `EffectiveMinDistanceMm` (default `150f`, overridable to `200f` for Cobot) and `ResetTo(yaw, pitch, dist, target)`.
4. `repo-hmi/Directory.Build.props` — bump `0.1.2 -> 0.1.3`.
5. `repo-hmi/scripts/pack_hmi_sdk.ps1` — default `$Version = "0.1.3"`, pack & Gate-2 verify 5 `.nupkg`s (4 core ban `Avalonia`, 5th bans WPF/NetMQ/MockServer/Desktop/P-Invoke/unsafe/path-leak & pins `Avalonia == 11.2.5`), Gate 1 Consumer #3 (`ConsumerUiAvaloniaSim` with `packageSourceMapping` in isolated `globalPackagesFolder`).

### Tests (`repo-hmi` worktree)
6. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/RobotHmi.Scene3D.Avalonia.Tests.csproj` — add `Avalonia.Headless.XUnit 11.2.5`.
7. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/TestAppBuilder.cs` — Avalonia Headless XUnit app bootstrap.
8. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/Scene3DAvaloniaCoreTests.cs` — close `AV3D-SDK-U1A-DEBT-01 #1` (assert `Compose` with valid `GhostNodes` & `IsNodeVisible` separating `ShowZones` vs `ShowCollision`).
9. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/Scene3DAvaloniaViewportAndOverlayTests.cs` — TDD Red->Green `[AvaloniaFact]` covering both controls, `RenderingSuspended`, Ghost FK, Zone preserve + F058 clear, ViewCube, spiral labels, Cobot hooks, `Dispose`.
10. `repo-hmi/tests/RobotHmi.SdkTests/RealRobotSdk012Tests.cs` (`+2/-2 L`) — sync exact assembly version assertion `0.1.2 -> 0.1.3` for the authorized SDK version bump.

### Architecture & Governance Docs (root / `repo-docs`, `repo-docs` uncommitted like `ADR-011`)
11. `repo-docs/decisions/ADR-012-avalonia-scene3d-sdk-package.md` (`Extends: ADR-007`)
12. `repo-docs/decisions/README.md` (index update only)
13. `docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md`
14. `docs/plans/AV3D-SDK-U1B-CONTROLS-SDK-013-AND-ADR012.md` & `-checkpoint.md`
15. `CURRENT_STATE.md`, `DEBT.md`

## 3. Scope OUT
- Zero edits to 9 sealed files, `ADR-001..011`, source code of the 4 core SDK packages (`Protocol`, `Scene3D.Core`, `MockServer`, `Abstractions`), or any of the 8 sibling code repos.
- Zero file deletions outside the 5 explicitly authorized C++ scratch build directories (`D1=A`).
- Zero push remote; keep `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 4. Verification Plan
1. TDD Red -> Green on `Avalonia.Headless.XUnit` tests (`Scene3DAvaloniaViewportAndOverlayTests`).
2. `RobotHmi.sln` Release build (`0W/0E`), `Scene3D.Avalonia.Tests` (all `[Fact]` + `[AvaloniaFact]` PASS), `RobotHmi.SdkTests` (Live C#/C++ FK parity PASS).
3. `pack_hmi_sdk.ps1 -Version 0.1.3 -RunIsolationGate`: all 5 `.nupkg`s PASS Gate 1 (Consumers #1/#2/#3), Gate 2 (zero leak + odd UTF-16LE probe + per-package refs/deps), Gate 4 (F058).
4. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) -> `2/2 VERDICT: READY`.
5. Commit + `--no-ff` merge into `repo-hmi main` -> root verification -> export 5 official `.0.1.3.nupkg`s to `debug_output/AV3D-SDK/nupkg_013_main/` matching `main` SHA -> `./scripts/gate_local.sh --strict` PASS `9/9`.
