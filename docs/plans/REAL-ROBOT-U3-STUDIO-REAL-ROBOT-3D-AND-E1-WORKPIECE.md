# Plan: REAL-ROBOT-U3-STUDIO-REAL-ROBOT-3D-AND-E1-WORKPIECE (R2)

Trạng thái: LOCAL_FEATURE_COMMITTED — đã commit cục bộ `b4b792e4` trên `feat/real-robot-u3-studio-real-robots` (worktree `debug_output/REAL-ROBOT/studio-u3-wt`), Round-2 Dual Review `2/2 VERDICT: READY`, chưa merge `main` (chờ `REAL-ROBOT-U4` theo `D1=A`), giữ `PENDING_LINUX_HW`
Last updated: 2026-12-11

## Goal & Frozen Decisions
- **Risk Tier:** `R2` (`repo-hmi-studio` only; `0` changes to C++ core, Safety Shield, RT path, controller, perception, or sibling UI repos).
- **D1 = A:** Keep U3 strictly scoped to `repo-hmi-studio` (feature branch commit; root `--no-ff` consolidation happens together with `REAL-ROBOT-U4` KUKA/Cobot SDK `0.1.2` upgrade so root Gate 3 `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS` never breaks and never relaxes).
- **D2 = A:** When attaching `cad:workpiece` directly in `WorkpieceAttachmentFrame.PositionerFaceplate`, `localPose` is faceplate-local (`T_faceplate_workpiece`). When switching an already-loaded workpiece from `WorldBase -> PositionerFaceplate` in UI, preserve instantaneous world pose via `T_faceplate_wp = inv(fk.WorldWorkpiece) * T_base_wp` (fail-closed if active robot has no positioner or invalid FK); switching back preserves world pose via `fk.WorldWorkpiece * T_faceplate_wp`.

## Scope Fence
- **Worktree & Branch:** `debug_output/REAL-ROBOT/studio-u3-wt`, branch `feat/real-robot-u3-studio-real-robots` from `repo-hmi-studio main @ 90716f66`.
- **Authorized Feed Replacement:** Replace the exact 4 `*.0.1.1.nupkg` files in `studio-u3-wt/local-sdk-feed/` with the 4 official `*.0.1.2.nupkg` packages from `debug_output/REAL-ROBOT/nupkg_012_main` (matching `repo-hmi main @ 0bead5494c3c2572539db4e12d1bdaecf5946536`). Zero other file deletions.
- **Files Allowed (`PROD_DIFF <= 280 L`, `StudioOpenGlViewportAdapter.cs <= 500 L`):**
  1. `local-sdk-feed/SDK_FEED_SHA256.txt` + 4 `.0.1.2.nupkg` packages.
  2. `src/RobotHmi.Studio.App/RobotHmi.Studio.App.csproj` & `tests/RobotHmi.Studio.Tests/RobotHmi.Studio.Tests.csproj` (`0.1.1 -> 0.1.2`).
  3. `scripts/verify_studio_isolation_gate.ps1` (precheck log label `v0.1.1 -> v0.1.2` only; zero Gate 1-4 weakening).
  4. `src/RobotHmi.Studio.App/Viewport3D/StudioRobotMaterialPalette.cs` (new): clean-room industrial Blinn-Phong material colors (Yaskawa Motoman cobalt blue + dark cast-iron base + gunmetal wrist; KUKA industrial orange + dark graphite base + gunmetal wrist; Generic fallback preserving legacy colors; `VIOLATION` & `Highlighted` precedence preserved).
  5. `src/RobotHmi.Studio.App/Viewport3D/StudioOpenGlViewportAdapter.cs` (`<= 500 L`): `SetRobotVisualProfile(string?)`, delegate node color to `StudioRobotMaterialPalette`, exclude `"robot:base"` from fallback arm chain, pre-estimate triangle buffer capacity, expose `RenderedRobotStlLinkCount` / `HasBaseMeshRendered` / `ActiveRobotModelName` while preserving `StudioViewport3DUpgradeTests.cs:320` exact `6 * 6` vertex count.
  6. `src/RobotHmi.Studio.App/Olp/DigitalTwinSilSyncService.cs`: load `BaseMeshPath` + all joint `VisualMeshPath` via SDK `0.1.2` `RobotPackageAndMeshLoader.LoadRobotVisualMeshes` fail-closed (atomic fallback to procedural + `LastLinkMeshWarning`), set viewport visual profile, track `ActivePackagesDir`/`ActiveRobotYamlPath`, and add sandboxed `DiscoverRobotPackages(string packagesRootDir)` (rejects UNC/control/reparse/symlink, deterministic Ordinal order, skips malformed YAML fail-closed).
  7. `src/RobotHmi.Studio.App/Olp/CadToSeamOlpWorkflow.cs`: migrate `ApplyWorkpiece` to SDK `0.1.2` `SetAttachedWorkpiece` / `ClearAttachedWorkpiece` (default `WorldBase` 100% backward-compatible), add `WorkpieceAttachmentMode` / `WorkpieceLocalPose` / `SetWorkpieceAttachment(...)` (`D2=A`) / `ClearWorkpiece()` so `cad:workpiece` tracks `fk.WorldWorkpiece` dynamically on E1/E2 rotation and survives `ClearOverlays()`.
  8. `src/RobotHmi.Studio.App/Shell/StudioMainWindow.cs`, `Program.cs`, `App.cs`: real robot package selector (`ComboBox` + `Load` + fail-closed `Sync Daemon` via `SELECT_ROBOT_MODEL` + `FIT`), E1 workpiece attachment toggle (`D2=A`), `init`-only `WorkpieceAttachment` on `StudioLaunchOptions` (preserving 7-param `.ctor`), allow standalone `--packages-dir` (keeping `--robot-yaml` requiring `--packages-dir`), and `--workpiece-attach world|positioner`.
  9. `tests/RobotHmi.Studio.Tests/{StudioRealRobot3dAndE1WorkpieceTests.cs [new], StudioThreeProcessLiveE2eTests.cs [additive Live E2E]}`: TDD headless coverage (Gate 1 zero-core self-contained) + Live 3-Process Real-Robot E2E against root `robotcontroller_daemon.exe @ aa5d591d` and root `repo-controller-app/config/robots/` (3 real robots, 21 STLs, `7/7` STL rendering, `UsingProceduralRobotGeometry == false`, industrial colors, `0.000 mm` FK parity, `SELECT_ROBOT_MODEL`, `LEAKED_PROCESSES = 0`).

## Verification & Governance Gates (V4 R2)
- 3/3 Release builds (`net8.0`, `win-x64`, `linux-x64`, `TreatWarningsAsErrors=true`) `0W/0E`.
- Full headless xUnit + repeat-3 `StudioRealRobot3dAndE1WorkpieceTests` PASS (`0` skip, `0` flake).
- Live 3-Process + Dual-Client + Real-Robot 3-package E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1`) PASS.
- `scripts/verify_studio_isolation_gate.ps1` ALL 4 GATES PASSED (`0` leaks, `0` `repo-controller-app` tokens).
- Root `./scripts/gate_local.sh --strict` (Git Bash, `High` priority) PASS `9/9`.
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) `2/2 VERDICT: READY`, full re-verify after final edit, clean local commit on `feat/real-robot-u3-studio-real-robots` (`9/9` root code repos `dirty = 0`, no merge `main`, no push, `PENDING_LINUX_HW`).
