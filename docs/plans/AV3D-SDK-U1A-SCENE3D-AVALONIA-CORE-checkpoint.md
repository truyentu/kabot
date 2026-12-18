# Checkpoint — AV3D-SDK-U1A: RobotHmi.Scene3D.Avalonia Core Engine & Math Package Scaffold

- **Task ID:** `AV3D-SDK-U1A-SCENE3D-AVALONIA-CORE`
- **Risk Tier:** `R2`
- **Date:** `2026-12-11`
- **Approved Scope & Decisions:** `D1=A` (`ADR-012` + `01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md` in `AV3D-SDK-U1B`; `ADR-001..011` immutable), `D2=A` (2-unit split `AV3D-SDK-U1A` + `AV3D-SDK-U1B` each `<= 800 L`), `D3=A` (local commit + `--no-ff` merge into `repo-hmi` `main`, `0` push remote, `0` file deletions).
- **Status:** `COMPLETED_AND_MERGED_TO_ROOT_MAIN` (`PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`).

## 1. Commits & Repository Hygiene
- **Feature Branch (`debug_output/AV3D-SDK/hmi-u1a-wt`):** `feat/av3d-sdk-u1a-scene3d-avalonia-core @ c9b11b39` (parent `0bead549`).
- **Consolidated Root (`repo-hmi` `main`):** **`3a75eae6`** (`Merge branch 'feat/av3d-sdk-u1a-scene3d-avalonia-core' into main`, parents `0bead549` + `c9b11b39`, `0` conflicts, `dirty = 0`).
- **Exact Files Changed (`8` files, `+1155/-0`; `STAGED_PROD_DIFF = 668 L <= 800 L`, max product file `243 L <= 250 L`):**
  1. `repo-hmi/RobotHmi.sln` (`+12/-0 L`)
  2. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/RobotHmi.Scene3D.Avalonia.csproj` (`19 L`, `net8.0`, `IsPackable=true`, `TreatWarningsAsErrors=true`, `AllowUnsafeBlocks=false`, `Avalonia 11.2.5` + 3 core project refs, `0` WPF / `0` NetMQ / `0` `Avalonia.Desktop`)
  3. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/RobotMaterialPalette.cs` (`50 L`)
  4. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DCameraRig.cs` (`166 L`, 6 presets, `GetOverlayCameraState`, analytic double-precision `BuildWorldPickRay`, fail-closed finite/overflow guards)
  5. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DProceduralMeshBuilder.cs` (`178 L`, 10-float Blinn-Phong stride, speed heatmap, lit STL mesh normal transform, solid & ghost procedural robot arm, positioner, wireframe)
  6. `repo-hmi/src/RobotHmi.Scene3D.Avalonia/Scene3DBufferComposer.cs` (`243 L`, 8 layer flags + `ShowGhost`, 4 trail modes, `obb:WorkspaceZone:`, topological Ghost FK with `PositionerLink` split, two-way CAD/Link mesh isolation, rotated OBB bounds `|R|*h`, inside-OBB exit-normal & normalized-dir ray-OBB intersection)
  7. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/RobotHmi.Scene3D.Avalonia.Tests.csproj` (`16 L`)
  8. `repo-hmi/tests/RobotHmi.Scene3D.Avalonia.Tests/Scene3DAvaloniaCoreTests.cs` (`471 L`, `8` `[Fact]` regression + PE metadata zero-leak tests)
- **9/9 Root Code Repos (`dirty = 0`, 8 sibling repos unchanged HEAD):**
  - `repo-contracts (main) @ 6be4158c` | `repo-core-kernel (m2/m2-03-geometric-jacobian) @ 96dbb2af` | `repo-hardware (m1/simulator) @ fb76110e`
  - `repo-controller-app (main) @ aa5d591d` | `repo-perception-ai (main) @ ac0dc88b`
  - `repo-hmi (main) @ 3a75eae6` (updated)
  - `repo-hmi-studio (main) @ a3fee49c` | `repo-hmi-kuka (main) @ 8aa62a08` | `repo-hmi-cobot (main) @ 6215c41a`

## 2. Verification Evidence
- **TDD Red -> Green:** Initial stubs compiled `0W/0E` and failed `5/6` functional tests (`NotImplementedException`) while passing PE metadata zero-leak test (`1/6`); implementation resolved a real C# `readonly record struct` parameterless ctor footgun (`Scene3DLayerVisibility`) and turned `8/8` tests GREEN.
- **Dual Independent Read-Only Review:**
  - **Round 1:** `brand-spec-reviewer` (`79d1397e`, `0/2/4` `NOT_READY`) + `brand-code-reviewer` (`f941a3e4`, `0/4/5` `NOT_READY`) caught Ghost FK positioner/topological ordering, `GetOverlayCameraState` naming, inside-OBB exit normal & non-unit `rayDir` scaling in `TryIntersectNode`, `IsValidFiniteNode`/`hasFlange`/`hasTcp` consistency, null-order/NaN/orthonormal guards, and float32 pick-ray precision.
  - **Round 2 (after fixing all MAJOR & MINOR):** **`2/2 VERDICT: READY`** — `brand-spec-reviewer` (`79d1397e`: `0 BLOCKER / 0 MAJOR / 0 MINOR`), `brand-code-reviewer` (`f941a3e4`: `0 BLOCKER / 0 MAJOR / 1 MINOR` non-blocking logged in `DEBT.md` `AV3D-SDK-U1A-DEBT-01`).
- **Post-Merge Verification Directly on Root `repo-hmi @ 3a75eae6`:**
  - `dotnet build repo-hmi/RobotHmi.sln -c Release -nr:false`: **`0 Warning(s), 0 Error(s)`** (`9/9` projects, `18.72 s`).
  - `RobotHmi.Scene3D.Avalonia.Tests`: **`8/8 PASS`** (`1 s`), incl. PE metadata scan (`0` WPF / `0` NetMQ / `0` `Avalonia.{Desktop,Win32,X11,Native,FreeDesktop}` / `0` P/Invoke / `0` unsafe / `0` host path regex leak on ASCII + UTF-16LE even/odd).
  - `RobotHmi.SdkTests`: **`[B23-SDK-TESTS] ALL PASSED`** (Live daemon ipc/1.1 parity, Live C# vs C++ FK parity `6+1` fixtures `0.000E+000 mm`, `HMI-SDK-011 6/6`, `HMI-SDK-012 7/7`).
  - `RobotHmi.Tests --b22-only` (in `hmi-u1a-wt` pre-merge): **`[B22_AUTONOMY_E2E_PASS]`**.
  - `repo-hmi/scripts/pack_hmi_sdk.ps1 -Version 0.1.2 -RunIsolationGate`: **`PASS`** (`4/4` core `.0.1.2.nupkg` Avalonia-free, Gate 1/2/4 + odd UTF-16LE probe `1741`, `CONSUMER1 F058=2 ms`, `CONSUMER2 F058=1 ms`).
  - `./scripts/gate_local.sh --strict`: **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.13 s]`, `repo-core-kernel: 43/43 [33.19 s]`, `repo-hardware: 8/8 [3.86 s]`).
- **Environment:** `WORKSPACE_LEAKED_PROCS = 0`, `C: 17.33 GiB`, `E: 0.82 GiB` (note low `E:` headroom before `U1B` worktree creation).

## 3. Remaining Limits & Next Milestone
- **Limits:** `PENDING_LINUX_HW` (Linux `PREEMPT_RT` >=60s & GCC/`gcovr` coverage not yet run), `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` push remote.
- **Next Milestone:** **`AV3D-SDK-U1B`** (`repo-hmi`, `R2`): add `AvaloniaScene3DViewportControl` (`~310 L`, OpenGL 150 / GLES 300 Blinn-Phong shader, Ghost FK, Zone preserve, `RenderingSuspended` `OFF` GPU suspend for FZ-G1, Cobot `MinDistanceMm=200/Reset=2400/ShowSeams` compatibility hooks) + `Scene3DViewportOverlayControl` (`~230 L`, ViewCube + spiral labels) + `Avalonia.Headless.XUnit` tests + bump `0.1.2 -> 0.1.3` + upgrade `pack_hmi_sdk.ps1` (5 `.nupkg`s: 4 core ban Avalonia + 5th permits `Avalonia 11.2.5` + Gate 1 Consumer #3) + `ADR-012` (`Extends: ADR-007`) + `01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md` + export official 5 `v0.1.3` `.nupkg`s.
