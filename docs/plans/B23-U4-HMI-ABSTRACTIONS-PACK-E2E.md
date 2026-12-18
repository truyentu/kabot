# Plan — B23-U4-HMI-ABSTRACTIONS-PACK-E2E

- **Unit ID:** `B23-U4-HMI-ABSTRACTIONS-PACK-E2E`
- **Risk Tier:** `R2`
- **Target Repo / Branch:** `repo-hmi` / `b23/hmi-abstractions-pack-e2e` (from `main @ 6b6cfbb2`)
- **Worktree:** `debug_output/B23-HMI-SDK-PRODUCER-V4/u4-abstractions-pack-e2e-wt`
- **Approved Caps:** `<= 9` product files, `PROD_DIFF <= 800`, SemVer `0.1.0`, `0` external NuGet packages.

## Files Allowed (Exact 9 Product Files + SDK Tests)
1. `Directory.Build.props` — deterministic build (`Deterministic=true`, `ContinuousIntegrationBuild=true`, `PathMap`, `DebugType=none`, `DebugSymbols=false`, `IncludeSymbols=false`, `EmbedAllSources=false`, `EmbedUntrackedSources=false`, `IncludeSourceRevisionInInformationalVersion=false`, `AllowUnsafeBlocks=false`, `IsPackable=false`, `Version=0.1.0`; preserves default `OutputPath`/`BaseOutputPath` so `CrossProcessDaemonE2eTests` relative paths remain intact).
2. `RobotHmi.sln` (add `RobotHmi.Abstractions`).
3. `src/RobotHmi.Protocol/RobotHmi.Protocol.csproj` (`IsPackable=true`, package metadata).
4. `src/RobotHmi.MockServer/RobotHmi.MockServer.csproj` (`IsPackable=true`, package metadata).
5. `src/RobotHmi.Scene3D.Core/RobotHmi.Scene3D.Core.csproj` (`IsPackable=true`, package metadata).
6. `src/RobotHmi.Abstractions/RobotHmi.Abstractions.csproj` (`net8.0`, `IsPackable=true`, refs ONLY `RobotHmi.Protocol` + `RobotHmi.Scene3D.Core`, `0` NuGet).
7. `src/RobotHmi.Abstractions/TechPackAndShellContracts.cs` — `HmiUserRole` (`Operator`/`Expert`/`SafetyAdmin` <-> `"OPERATOR"`/`"EXPERT"`/`"ADMIN"`), `IShellHost`, `IShellRouteRegistry`, `InMemoryShellRouteRegistry`, `ITechPack`, `TechPackDescriptor`, `ITwoStepSafetyPrompt`, `FailClosedTwoStepSafetyPrompt`.
8. `src/RobotHmi.Abstractions/ViewportAndSafetyGuard.cs` — `IScene3DViewportAdapter`, `ScenePickEventArgs`, `SafetyBannerGuard` (F058 `<= 250 ms` disconnect -> `UNKNOWN/DISCONNECTED` + motion lock + `JOG_STOP`).
9. `scripts/pack_hmi_sdk.ps1` — packs 4 clean `0.1.0` `.nupkg`s to caller `-OutputDir` and executes Outsource Isolation Gate (Gates 1, 2, 3 prerequisite, 4).
- **Tests:** `tests/RobotHmi.SdkTests/{RobotHmi.SdkTests.csproj, Program.cs, AbstractionsAndGuardTests.cs}`.

## Done Criteria
- `PROD_DIFF <= 800`, `<= 9` product files, `0` external NuGet packages, `0` forbidden edits.
- 4 clean `0.1.0` `.nupkg`s produced to `debug_output/B23-HMI-SDK-PRODUCER-V4/nupkg`.
- Outsource Isolation Gate PASS (Gate 1: 2 isolated `%TEMP%` consumers with `<clear />` `nuget.config`; Gate 2: `0` `.pdb`/`.cs`/host path/PInvoke/`unsafe` + clean `.nuspec` DAG; Gate 3: SDK prerequisite PASS + cross-repo 3-UI `DEFER_TO_B24_B25`; Gate 4: F058 `<= 250 ms` + `JOG_STOP`).
- Merged `--no-ff` into `repo-hmi main`, followed by consolidated full regression (`RobotHmi.Tests` 3-process real E2E + WPF `--sta-smoke` + Flywheel CLI `LEAKED_PROCESSES=0` + `./scripts/gate_local.sh --strict` PASS).
