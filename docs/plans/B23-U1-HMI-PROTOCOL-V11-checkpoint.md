# Checkpoint — `B23-U1-HMI-PROTOCOL-V11`

- **Task ID / Scope:** `B23-U1-HMI-PROTOCOL-V11` (`R2`)
- **Repo / Branch:** `repo-hmi` / `b23/hmi-protocol-v11` (base `7d16ce5b`)
- **Commit -> Round-1 Fix -> Round-2 Final:** `067d7775f3ce93d52ccc9a6af4b12f162a5d8534` -> `b32ee6d47c47def32a4dc7cc63e31c5afbe54842` -> **`f782ebcf6bb2f27b518c632e515f892e20bd09cc`** (consolidated onto `repo-hmi main` @ **`c80c5f677da87c889f837e58e3478f5c31a604d9`**)
- **Product Files (`5` in `src/RobotHmi.Protocol/` + `RobotHmi.sln`, `0` NuGet):**
  - `RobotHmi.sln` (`+6/-0`)
  - `src/RobotHmi.Protocol/IpcContractsDto.cs` (`+25/-15`)
  - `src/RobotHmi.Protocol/ZmtpIpcClient.cs` (`+33/-1`)
  - `src/RobotHmi.Protocol/IpcV11ContractsDto.cs` (`+86/-0`)
  - `src/RobotHmi.Protocol/IpcV11Codec.cs` (`+315/-0`)
  - `src/RobotHmi.Protocol/IpcV11Client.cs` (`+311/-0`)
- **Product Diff Budget:** `PROD_DIFF = 792 <= 800` (`0` edits to `RobotHmi.App/**`, `PendantViewModel*.cs`, `JogDeadmanCoordinator.cs`, 9 Wave 1–8 supervision models, or sibling repos).
- **Test Files:** `tests/RobotHmi.SdkTests/{RobotHmi.SdkTests.csproj, Program.cs, ProtocolV11Tests.cs}` (`0` NuGet).

## Verification (Final Consolidated `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9`)
- `dotnet build repo-hmi/RobotHmi.sln -c Release --nologo -nr:false`: **PASS** (`0 Warning(s), 0 Error(s)`).
- `RobotHmi.SdkTests.exe` offline suite: **PASS** (enums `AutExt <-> "EXT"` & `SafetyAdmin <-> "ADMIN"`, `SourceSpanDto`, `HelloNegotiationDto` minor bounds + illegal upgrade reject + `ipc/1.0` fallback + `Disconnect()` on error, `volatile _schemaVersion`, `TryLong`/`TryUlong`/`TryNum` widening including `short`/`sbyte`/`decimal`, `TelemetryEpochSeqGuard` rollback/wire epoch-seq checks, extended `STATUS` partial burst-key fail-closed + `evt-burst-*` PUB + `TryReadBurstWeldState` `orchestrator_owned: true`, all 31 B1–B4 positive/negative codecs, stale/RTT/disconnect fail-closed).
- `RobotHmi.SdkTests.exe` live against `robotcontroller_daemon.exe`: **PASS** (`[B23-U1] Live daemon ipc/1.1 parity PASSED`, `[B23-U1] Protocol v1.1 tests PASSED`).
- **Independent Dual Read-Only Review (`AGENTS.md §12`, on `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9`):**
  - `brand-spec-reviewer` (`conversationId: c14499ff-6c4d-4c42-a536-07d2e90598bc`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR`, U1 `COMPLIANT`).
  - `brand-code-reviewer` (`conversationId: 58ec7392-6d0c-4797-9e92-a769fc66e5d2`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR`, U1 clean & zero regression on `ipc/1.0` / `PendantViewModel`).
