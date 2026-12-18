# Plan: `AV3D-SDK-U3A-COBOT-SHARED-SCENE3D-SDK-013-FZG1` (`R2`)

- **Task ID:** `AV3D-SDK-U3A-COBOT-SHARED-SCENE3D-SDK-013-FZG1`
- **Risk Tier:** `R2`
- **Date:** `2026-12-11`
- **Approved Decisions:** `D1=A` (split `U3A` Cobot feature commit on worktree -> `U3B` KUKA + synchronized 3-UI `--no-ff` merge), `D2=A` (Thin Facade `AvaloniaOpenGlViewportAdapter` atomic `_zoneCache` + `CobotShellHost` F058 `(0,0)` fix -> `0` edits to `Cobot3dHudTcpFramesAndProfilesTests.cs`), `D3=A` (authorized targeted replacement of 4 `*.0.1.2.nupkg` with 5 official `.0.1.3.nupkg` from `debug_output/AV3D-SDK/nupkg_013_main/`), `D4=A` (optional `--packages-dir`/`--robot-yaml` CLI on `Program.cs`/`App.cs`, preserving `--headless-smoke`)
- **Worktree / Branch:** `debug_output/AV3D-SDK/cobot-u3a-wt` (`feat/av3d-sdk-u3a-cobot-scene3d`, parent `6215c41a`; root `repo-hmi-cobot` stays `main @ 6215c41a`)
- **Diff Budget:** `ACTIVE_PROD_DIFF <= 465 L`, `RAW_PROD_DIFF <= 785 L <= 800 L`; `audit_modularity.py` `fail=0, warn=0, gt240=0` on all 8 focus paths + all touched/new files; `BASELINE.json` unchanged.

## 1. Files Allowed
1. `local-sdk-feed/{5x .0.1.3.nupkg, SDK_FEED_SHA256.txt}` (remove 4 `*.0.1.2.nupkg` per `D3=A`)
2. `src/RobotHmi.Cobot.App/RobotHmi.Cobot.App.csproj`, `tests/RobotHmi.Cobot.Tests/RobotHmi.Cobot.Tests.csproj`
3. `scripts/verify_cobot_isolation_gate.ps1` (preserve `UTF-8 BOM + CRLF`)
4. `src/RobotHmi.Cobot.App/Viewport3D/AvaloniaOpenGlViewportAdapter.cs` (`<= 175 L / <= 12 KB` Thin Facade over `AvaloniaScene3DViewportControl` + `Scene3DViewportOverlayControl`)
5. `src/RobotHmi.Cobot.App/Viewport3D/Viewport3DHudOverlay.cs` (`<= 17.90 KB < 18.0 KB`, `avg <= 120`, `gt240 = 0`: 2-row Grid avoiding ViewCube overlap, `Render3dToggleButton` GPU ON/OFF, `_pauseBox`, `RobotVisualSync`, remove dead `BuildGhostNodes`/`TryFit`)
6. `src/RobotHmi.Cobot.App/Viewport3D/CobotRobotVisualSyncService.cs` (new, `logic`, `<= 150 L / <= 12 KB`: sandboxed package discovery, 7-STL `SetRobotLinkMeshes`, E1 workpiece attachment, `RobotModelActivated` sync)
7. `src/RobotHmi.Cobot.App/Shell/CobotShellHost.cs` (`<= 345 L / <= 21.0 KB`: `ActiveRobotModel`, DOF-change/fail-closed stale node cleanup, F058 `(0,0)` on stale/disconnected tick, E1 workpiece attachment)
8. `src/RobotHmi.Cobot.App/Program.cs`, `src/RobotHmi.Cobot.App/App.cs` (`<= 35 L` diff for optional `--packages-dir` / `--robot-yaml`, preserving `--headless-smoke`)
9. `tests/RobotHmi.Cobot.Tests/CobotSdk012UpgradeTests.cs` (line 141 version pin `2 -> 3` only) + `tests/RobotHmi.Cobot.Tests/CobotSdk013Scene3dAndFzg1Tests.cs` (new: 5-pkg `0.1.3.0`, 7-STL Blinn-Phong, E1 workpiece, ViewCube + 3D labels non-overlap at `1280x800`, GPU `RenderingSuspended` toggle & CompactViewport sync, `AV3D-SDK-U1B-DEBT-01 #5` + 3-path F058 clear, CLI options, Live 3-Process 3-Real-Robot 21-STL `0.000E+000 mm` FK parity E2E)

## 2. Verification & Review Gates (`R2`)
1. `audit_modularity.py` PASS (`fail=0, warn=0, gt240=0`) on 8 focus paths + all touched/new files; `BASELINE.json` SHA-256 unchanged.
2. `3/3` Release builds (`net8.0`, `win-x64`, `linux-x64`, `TreatWarningsAsErrors=true`) `0W/0E`.
3. Full Headless xUnit (`0` skip, `xUnit.MaxParallelThreads=4`) + Repeat-3 `CobotSdk013Scene3dAndFzg1Tests`.
4. Live 3-Process E2E (`CobotThreeProcessLiveE2eTests` + `CI_U10` + 3-Real-Robot 21-STL `0.000E+000 mm` FK parity, `LEAKED_PROCESSES=0`).
5. `scripts/verify_cobot_isolation_gate.ps1` `ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`.
6. `./scripts/gate_local.sh --strict` (Git Bash, MSVC Release) `LOCAL_GATE: PASS` (`9/9` protected checksums).
7. Independent Dual Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) `2/2 VERDICT: READY` (0 BLOCKER, 0 MAJOR), re-verified after final edit, before local feature commit on `feat/av3d-sdk-u3a-cobot-scene3d`.
