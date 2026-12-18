# Checkpoint — B23-U4-HMI-ABSTRACTIONS-PACK-E2E

- **Unit ID:** `B23-U4-HMI-ABSTRACTIONS-PACK-E2E`
- **Risk Tier:** `R2`
- **Target Repo:** `repo-hmi`
- **Branch / Commit:** `b23/hmi-abstractions-pack-e2e` @ `af9d66b8` -> Round-1 fix `aece8638` -> Round-2 fix `4b84ac52` -> Test fix **`d3e81c9adfade4959ab745899501af9e3ce36326`**
- **Local Merge into `repo-hmi main`:** **`c80c5f677da87c889f837e58e3478f5c31a604d9`** (`--no-ff`, `TREE_DIFF(d3e81c9..c80c5f6)=0`)
- **Worktree (preserved):** `debug_output/B23-HMI-SDK-PRODUCER-V4/u4-abstractions-pack-e2e-wt`

## Product Scope & Diff
- **Product Files (9 <= 9 approved cap):**
  1. `Directory.Build.props` (`+21`, `Deterministic=true`, `ContinuousIntegrationBuild=true`, `PathMap`, `DebugType=none`, `DebugSymbols=false`, `IncludeSymbols=false`, `EmbedAllSources=false`, `EmbedUntrackedSources=false`, `IncludeSourceRevisionInInformationalVersion=false`, `AllowUnsafeBlocks=false`, `IsPackable=false`, `Version=0.1.0`; preserves default `OutputPath`/`BaseOutputPath`)
  2. `RobotHmi.sln` (`+6 / -0`)
  3. `src/RobotHmi.Protocol/RobotHmi.Protocol.csproj` (`+3 / -0`, `IsPackable=true`)
  4. `src/RobotHmi.MockServer/RobotHmi.MockServer.csproj` (`+3 / -0`, `IsPackable=true`)
  5. `src/RobotHmi.Scene3D.Core/RobotHmi.Scene3D.Core.csproj` (`+3 / -0`, `IsPackable=true`)
  6. `src/RobotHmi.Abstractions/RobotHmi.Abstractions.csproj` (`+16`, `net8.0`, `IsPackable=true`, refs ONLY `RobotHmi.Protocol` + `RobotHmi.Scene3D.Core`)
  7. `src/RobotHmi.Abstractions/TechPackAndShellContracts.cs` (`+133`)
  8. `src/RobotHmi.Abstractions/ViewportAndSafetyGuard.cs` (`+139`, `volatile _lastEvaluation` updated before callback even when throwing, `TELEMETRY_STALE` reason priority, `ScenePickKind` enum guard)
  9. `scripts/pack_hmi_sdk.ps1` (`+331`, Gate 1–4 + odd-offset UTF-16LE negative probe + `PresentationCore`/`NativeLibrary` PE guards)
- **Total `PROD_DIFF`:** `655` lines (`<= 800` cap).
- **Test Files Added/Updated:** `tests/RobotHmi.SdkTests/{RobotHmi.SdkTests.csproj, Program.cs, AbstractionsAndGuardTests.cs}`.
- **Forbidden Areas Touched:** `0` (`FORBIDDEN_COUNT=0`, `EXTERNAL_PACKAGE_REFERENCES=0`, `INTERNALS_VISIBLE_TO=0`).

## Consolidated Verification on `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9` (5/5 Gates PASS)
1. **Gate 1 — Build:** `dotnet build repo-hmi/RobotHmi.sln -c Release --nologo -nr:false` — **PASS** (`0 Warning(s)`, `0 Error(s)`, `29.29s`).
2. **Gate 2 — SDK Tests (`RobotHmi.SdkTests.exe`):** `[B23-U1]` (offline + live `ipc/1.1` parity), `[B23-U2]`, `[B23-U3]` (including Live C# vs C++ FK `< 1e-3 mm` on all 6 tracked fixtures + `robot_package_e2_valid.yaml`: max position error `0.000E+000 mm`, max orientation error `2.107E-008 rad`), `[B23-U4]` — **`[B23-SDK-TESTS] ALL PASSED`**.
3. **Gate 3 — Pack & Outsource Isolation Gate (`scripts/pack_hmi_sdk.ps1 -Version 0.1.0 -RunIsolationGate`) + 4 Clean `.nupkg` v0.1.0 Artifacts (`debug_output/B23-HMI-SDK-PRODUCER-V4/nupkg/`):**
   - `RobotHmi.Protocol.0.1.0.nupkg` — SHA-256 `29423571a2681e9ce05f5f5223c5294dd0e9180eb7255ebc3687a9a2b448d9ae` (`158208` bytes)
   - `RobotHmi.Scene3D.Core.0.1.0.nupkg` — SHA-256 `9deb2fe9560671d7c2716ea607917ed9fd9a2ccfdb352a60084cf48178c1aa22` (`41926` bytes)
   - `RobotHmi.MockServer.0.1.0.nupkg` — SHA-256 `c9d86357185c84c050d814927f41f89c14843471200ac6803c64d6c1a0705c9e` (`36361` bytes)
   - `RobotHmi.Abstractions.0.1.0.nupkg` — SHA-256 `09d73417ca6edec4dc72cfb78ce6bb814fa3a153e511054cb34d9c00b763aeee` (`16726` bytes)
   - **Gate 1 (`ZeroCoreCheckoutGate`):** PASS — 2 isolated `%TEMP%` consumers (`ConsumerUiKukaSim`, `ConsumerUiCobotSim`) with `<clear />` `nuget.config` pointing only to local `.nupkg` feed built (`0W/0E`) & passed with 0 C++ repos.
   - **Gate 2 (`ZeroPathAndSourceLeakGate`):** PASS — 4 clean `0.1.0` `.nupkg`s, `RobotHmi.App` NOT packed, all zip entries scanned (ASCII + UTF-16LE offset 0 & odd offset 1), `0` `.pdb`/`.cs`/`.snupkg`, `0` host path leaks, `0` P/Invoke/`InternalCall`/`Unmanaged`/unsafe/`NativeLibrary`, `0` WPF/`PresentationCore`/WinForms/Avalonia/NetMQ refs, exact clean `.nuspec` DAG; `[GATE2_NEGATIVE_ODD_UTF16_PROBE] PASS` (caught `odd-offset=1741` forward-slash path `D:/secret_host/repo/file.cs`).
   - **Gate 3 (`CrossUiIsolationGate`):** `SDK_PREREQ_PASS` | `CROSS_REPO_3UI=DEFER_TO_B24_B25`.
   - **Gate 4 (`AntiFakeTelemetryGate` F058):** PASS — sudden disconnect during active jog -> `UNKNOWN / DISCONNECTED` + motion locked + `JOG_STOP` (`Consumer1 F058_reaction_ms=3`, `Consumer2 F058_reaction_ms=1`, both `<= 250 ms`).
4. **Gate 4 — Full 3-Process Real E2E + WPF `--sta-smoke` + Flywheel CLI (`RobotHmi.Tests.exe`, `TEMP` on `E:` + `AboveNormal` under 99% unrelated host background load):**
   - **PASS** (`E2E_EXIT=0`, `LEAKED_PROCESSES=0`, `F059_VIOLATIONS=0`, `[STA_WPF_SMOKE_PASS]`, `[B20_NDOF_E2E_PASS] scara4=ok gantry5_ppprr=ok cobot7r=ok workcell9=ok`, `[E4U6_E2E_POLL_MS] p50_ms=26.74 p99_ms=56.88 < 100 ms`, `[E6U5_D1_MODE] direct_raw_d1_written=555371 disk_pct=50.00`, `[B11U2_DIRECT_FLYWHEEL] joints=555371 weld=24736 d7=392 d8=21413 d10=6 d9=328 interventions=123 max_skew_ns=249900 < 1 ms`, `[B11U2_SHED_CHECK] disk_pct=95.00 dropped_d1=751 d10_protected=true`).
5. **Gate 5 — Strict Local Gate (`./scripts/gate_local.sh --strict` via Git Bash):**
   - **PASS** (`Protected checksums: 9/9 PASS`, `repo-contracts 2/2 PASS`, `repo-core-kernel 35/35 PASS`, `repo-hardware 4/4 PASS`, `LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`).

## Independent Dual Read-Only Review (`AGENTS.md §12`, on `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9`)
- `brand-spec-reviewer` (`conversationId: c14499ff-6c4d-4c42-a536-07d2e90598bc`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR`, MINOR-2 closed in this checkpoint/state sync).
- `brand-code-reviewer` (`conversationId: 58ec7392-6d0c-4797-9e92-a769fc66e5d2`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` non-blocking, logged in `DEBT.md` `B23-DEBT-01`).
- Preserved limits: `PENDING_LINUX_HW`, `STRUCT-DEBT-02 OPEN`, `B21-DEBT-01 OPEN`, `B21-DEBT-02 OPEN`, `F038`/`F039 DEFER`, `CROSS_REPO_3UI=DEFER_TO_B24_B25`, no remote push, no file/branch/worktree deletion, no real hardware execution.
