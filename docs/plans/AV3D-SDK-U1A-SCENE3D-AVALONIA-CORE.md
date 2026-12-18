# Plan — AV3D-SDK-U1A: RobotHmi.Scene3D.Avalonia Core Engine & Math Package Scaffold

- **Task ID:** `AV3D-SDK-U1A-SCENE3D-AVALONIA-CORE`
- **Risk Tier:** `R2` (SDK 3D math, lighting, camera rig, procedural geometry, and scene buffer composer)
- **Approved Scope & Decisions:** `D1=A` (`ADR-012` + architecture boundary doc in `U1B`; `ADR-001..011` immutable), `D2=A` (`U1A` + `U1B` each `<= 800 L`), `D3=A` (local commit on feature branch + `--no-ff` merge into `repo-hmi` `main`, `0` push remote, `0` file deletions)
- **Target Repo & Baseline:** `repo-hmi` `main @ 0bead549`
- **Branch / Worktree:** `feat/av3d-sdk-u1a-scene3d-avalonia-core` @ `debug_output/AV3D-SDK/hmi-u1a-wt`

## 1. Objective
Scaffold the 5th shared SDK project `src/RobotHmi.Scene3D.Avalonia` (`net8.0`, `Avalonia 11.2.5`, `0` WPF / `0` NetMQ / `0` `Avalonia.Desktop` / `0` P/Invoke / `0` unsafe) and implement its pure, OS-agnostic 3D math/geometry/lighting/buffer composition core shared across `repo-hmi-studio`, `repo-hmi-cobot`, and future `KUKA-Linux`, while keeping the 4 existing core packages (`Protocol`, `Scene3D.Core`, `MockServer`, `Abstractions`, `v0.1.2`) 100% untouched in `U1A`.

## 2. Files Allowed (Target `STAGED_PROD_DIFF <= 800 L`)
### Product (`repo-hmi` worktree)
1. `repo-hmi/RobotHmi.sln` — register `RobotHmi.Scene3D.Avalonia` and `RobotHmi.Scene3D.Avalonia.Tests`.
2. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/RobotHmi.Scene3D.Avalonia.csproj` — `net8.0`, `IsPackable=true`, `TreatWarningsAsErrors=true`, `AllowUnsafeBlocks=false`, references `RobotHmi.Protocol`, `RobotHmi.Scene3D.Core`, `RobotHmi.Abstractions`, and `Avalonia 11.2.5`.
3. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/RobotMaterialPalette.cs` — industrial Blinn-Phong material palette (`KUKA`, `YaskawaMotoman`, `Generic`, `Ghost`, `Violation`, `Highlight`).
4. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DCameraRig.cs` — 6 camera presets (`Perspective`, `TopXY`, `FrontXZ`, `SideYZ`, `Tcp`, `Fit`), `OrbitByPixels`, `OrbitByRadians`, `PanByPixels`, `ZoomByWheel`, `ZoomByFactor`, `BuildWorldPickRay`, `ProjectToScreen`, `GetOverlayCameraState`, NaN/Inf fail-closed sanitization.
5. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DProceduralMeshBuilder.cs` — 10-float Blinn-Phong vertex layout (`clip4 + worldNormal3 + rgb3`), `EvaluateBlinnPhongShade`, `EvaluateSpeedHeatmapColor`, `AppendLitTriangleMesh`, `AppendFloorGridAndWorldTriad`, `AppendFrameTriad`, `AppendProceduralRobotArm` (normal & ghost mode), `AppendProceduralPositioner`, `AppendBoxWireframe`.
6. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DBufferComposer.cs` — unified pure scene-to-buffer composer (`Triangles`, `Lines`, `Scene3DBufferMetrics`), 8 layer flags (`ShowRobot`, `ShowCad`, `ShowZones`, `ShowPath`/`ShowSeams`, `ShowEnvelope`, `ShowCollision`, `ShowFrames`, `ShowFloorGrid`), `Scene3DTrailColorMode` (`ProcessState`, `MutedPath`, `SpeedHeatmap`, `Off`), Ghost FK preview nodes (`ghost:*`), zone overlay identification (`IsZoneOverlayNode`), scene bounds computation, and ray-OBB intersection (`TryIntersectNode`).

### Tests (`repo-hmi` worktree)
7. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/RobotHmi.Scene3D.Avalonia.Tests.csproj`
8. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/Scene3DAvaloniaCoreTests.cs`

### Governance / Checkpoints (root)
9. `docs/plans/AV3D-SDK-U1A-SCENE3D-AVALONIA-CORE.md`
10. `docs/plans/AV3D-SDK-U1A-SCENE3D-AVALONIA-CORE-checkpoint.md`
11. `CURRENT_STATE.md`, `DEBT.md`

## 3. Scope OUT
- Zero edits to 9 sealed files, `ADR-001..011`, the 4 existing core SDK packages, `Directory.Build.props`, `scripts/pack_hmi_sdk.ps1`, or any of the 8 sibling repos.
- `AvaloniaScene3DViewportControl`, `Scene3DViewportOverlayControl`, `RenderingSuspended`, version bump `0.1.2 -> 0.1.3`, 5-package `pack_hmi_sdk.ps1`, and `ADR-012` are deferred to `AV3D-SDK-U1B`.
- Zero file deletions, zero remote push.

## 4. Verification Plan
1. **TDD Red -> Green:** Compile & fail test suite against minimal API stubs first, then implement core logic until 100% green.
2. **Release Build (`0W/0E`):** `dotnet build RobotHmi.sln -c Release -nr:false` in worktree.
3. **Full Test Suites:** Run `RobotHmi.Scene3D.Avalonia.Tests`, `RobotHmi.SdkTests`, and `RobotHmi.Tests` in Release (`-nr:false`), including PE metadata inspection asserting `0` WPF / `0` NetMQ / `0` `Avalonia.Desktop` / `0` P/Invoke / `0` unsafe / `0` host path leaks in `RobotHmi.Scene3D.Avalonia.dll`.
4. **v0.1.2 Non-Regression Pack Gate:** Run existing `scripts/pack_hmi_sdk.ps1 -RunIsolationGate` to temp output dir confirming all 4 core v0.1.2 packages remain 100% Avalonia-free and isolated.
5. **Dual Independent Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` -> resolve any `MAJOR`/`BLOCKER`, re-verify post-final-edit -> `2/2 VERDICT: READY`.
6. **Commit, Merge `--no-ff`, & Strict Gate:** Local commit on `feat/av3d-sdk-u1a-scene3d-avalonia-core`, merge `--no-ff` into `repo-hmi` `main`, verify root `repo-hmi` build/tests + `./scripts/gate_local.sh --strict` PASS `9/9` + 8 sibling repos `dirty=0` unchanged HEAD.
