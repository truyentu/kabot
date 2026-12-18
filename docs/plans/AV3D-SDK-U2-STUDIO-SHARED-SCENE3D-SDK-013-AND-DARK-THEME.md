# Plan — AV3D-SDK-U2: Migrate `repo-hmi-studio` to `RobotHmi.Scene3D.Avalonia` (SDK `v0.1.3`), Fix Dark Theme & Close `REAL-ROBOT-U3-DEBT-01`

- **Task ID:** `AV3D-SDK-U2-STUDIO-SHARED-SCENE3D-SDK-013-AND-DARK-THEME`
- **Risk Tier:** `R2` (HMI Studio SDK `v0.1.3` 5-Package Migration, Shared 3D Engine Adoption, Dark Theme Contrast Fix, Non-Safety Debt Cleanup)
- **Approved Decisions:** `D1=A` (local commit on `feat/av3d-sdk-u2-studio-shared-scene3d` in isolated worktree; defer synchronized 3-UI `--no-ff` merge to `AV3D-SDK-U3` to keep root `CROSS_REPO_3UI` clean), `D2=A` (explicitly authorized replacement of 4 `.0.1.2.nupkg` with 5 official `.0.1.3.nupkg` + deletion of 5 duplicated `Viewport3D/*.cs` files `-974 L` with net-negative diff exception, `0` wrapper facades), `D3=A` (close all 3 items of `REAL-ROBOT-U3-DEBT-01`)
- **Target Repo & Baseline:** `repo-hmi-studio` `main @ a3fee49c`
- **Branch / Worktree:** `feat/av3d-sdk-u2-studio-shared-scene3d` @ `debug_output/AV3D-SDK/studio-u2-wt`

## 1. Objective
1. Upgrade `repo-hmi-studio` from 4 HMI SDK `v0.1.2` packages to the 5 official `v0.1.3` packages from `debug_output/AV3D-SDK/nupkg_013_main/` (matching `repo-hmi main @ 36bbf3a8`) and update `scripts/verify_studio_isolation_gate.ps1` to enforce `ADR-012` 5-package & `CROSS_REPO_3UI` rules (4 core SHA-256 identical across 3/3 UIs, 5th `RobotHmi.Scene3D.Avalonia` identical across Studio & Cobot, `0` Avalonia packages in KUKA).
2. Remove the 5 duplicated 3D files under `src/RobotHmi.Studio.App/Viewport3D/` (`-974 L`) and migrate all Studio app & test callers directly to `RobotHmi.Scene3D.Avalonia` (`AvaloniaScene3DViewportControl`, `Scene3DViewportOverlayControl`, `Scene3DCameraRig`, `Scene3DProceduralMeshBuilder`, `RobotMaterialPalette`, `Scene3DCameraPreset`, `Scene3DTrailColorMode`).
3. Fix the Dark Theme contrast bug in `App.cs` (`RequestedThemeVariant = ThemeVariant.Dark;`) and `StudioMainWindow.cs` so Tabs, ComboBoxes, Buttons, and ToggleButtons render bright legible text on dark surfaces.
4. Close all 3 non-blocking items of `REAL-ROBOT-U3-DEBT-01` (`SyncSelectedRobotPackageAsync` `_daemonSyncBusy` race, `FinishSelectModelRpc` disconnected message clarity, and `CommitPreparedRobotPackage` `SetRobotState`-first ordering).

## 2. Files Allowed (`repo-hmi-studio` worktree)
### Feed, Packaging & Gate
- Replace `local-sdk-feed/RobotHmi.{Abstractions,MockServer,Protocol,Scene3D.Core}.0.1.2.nupkg` with 5 `.0.1.3.nupkg` from `debug_output/AV3D-SDK/nupkg_013_main/`
- `local-sdk-feed/SDK_FEED_SHA256.txt`
- `src/RobotHmi.Studio.App/RobotHmi.Studio.App.csproj`
- `tests/RobotHmi.Studio.Tests/RobotHmi.Studio.Tests.csproj`
- `scripts/verify_studio_isolation_gate.ps1`

### Product C# (`src/RobotHmi.Studio.App/`)
- Delete (authorized `D2=A`, `-974 L`): `Viewport3D/{StudioOpenGlViewportAdapter,StudioViewportOverlayControl,StudioProceduralMeshBuilder,StudioViewportCameraRig,StudioRobotMaterialPalette}.cs`
- Modify (`~130–170 L` active edits): `App.cs`, `Shell/StudioMainWindow.cs`, `Olp/DigitalTwinSilSyncService.cs`, `Olp/CadToSeamOlpWorkflow.cs`, `Autonomy/AiSkillComposerAndGateService.cs`, `Replay/SessionReplayEngine.cs`

### Tests (`tests/RobotHmi.Studio.Tests/`)
- 1:1 type migration (`0` assertion weakening): `StudioAdversarialReviewRegressionTests.cs`, `StudioOlpShellTests.cs`, `StudioRealRobot3dAndE1WorkpieceTests.cs`, `StudioThreeProcessLiveE2eTests.cs`, `StudioViewport3DUpgradeTests.cs`, `StudioViewportOverlayAndHudTests.cs`, `StudioWeldStudioSilBridgeTests.cs`
- New regression tests: `StudioSdk013DarkThemeAndDebtTests.cs`

## 3. Scope OUT
- Zero edits to 9 sealed files, `ADR-001..012`, or any of the 8 sibling code repos; root `repo-hmi-studio @ a3fee49c` remains untouched until `AV3D-SDK-U3` synchronized merge (`D1=A`).
- Zero file deletions outside the 4 `.0.1.2.nupkg`s and 5 `Viewport3D/*.cs` files explicitly authorized above; `0` push remote; preserve `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 4. Verification Plan
1. `3/3` Release builds (`net8.0`, `win-x64`, `linux-x64`, `-p:TreatWarningsAsErrors=true`) -> `0W/0E`.
2. Full Headless xUnit PASS + repeat-3 `StudioSdk013DarkThemeAndDebtTests` & `StudioRealRobot3dAndE1WorkpieceTests` (`0` flake).
3. Live 3-Process Real-Robot E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1` against root daemons `aa5d591d` & `ac0dc88b` & `config/robots`) -> `3/3 PASS` (`21 STLs`, `0.000E+000 mm` FK parity, `LEAKED_PROCESSES=0`).
4. `verify_studio_isolation_gate.ps1` -> `4/4` Gates PASS (`5/5` SDK `v0.1.3`, `STUDIO_ISOLATED_PASS`).
5. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) -> `2/2 VERDICT: READY`.
6. Local commit on `feat/av3d-sdk-u2-studio-shared-scene3d` + `./scripts/gate_local.sh --strict` PASS `9/9` + `9/9` root code repos `dirty = 0` + `WORKSPACE_LEAKED_PROCS = 0`.
