# Checkpoint — B23-U2-HMI-MOCKSERVER-V11

- **Unit ID:** `B23-U2-HMI-MOCKSERVER-V11`
- **Risk Tier:** `R2`
- **Target Repo:** `repo-hmi`
- **Branch / Commit:** `b23/hmi-mockserver-v11` @ `ed3878e3` -> Round-1 fix `5dac77a6` -> Round-2 final **`26a54a12422e3032e709b4a8ef02717fee94eb85`**
- **Local Merge into `repo-hmi main`:** consolidated @ **`c80c5f677da87c889f837e58e3478f5c31a604d9`** (`--no-ff`)
- **Worktree (preserved):** `debug_output/B23-HMI-SDK-PRODUCER-V4/u2-mockserver-v11-wt`

## Product Scope & Diff
- **Product Files (6 <= 6 cap):**
  1. `RobotHmi.sln` (`+6 / -0`)
  2. `src/RobotHmi.MockServer/RobotHmi.MockServer.csproj` (`+12`, refs ONLY `RobotHmi.Protocol`, 0 external NuGet, 0 `InternalsVisibleTo`)
  3. `src/RobotHmi.MockServer/MockServerScenarios.cs` (`+34`)
  4. `src/RobotHmi.MockServer/DeterministicMockCellState.cs` (`+459`, enforces `RESUME_JOB`/`START_JOB`/`START_HOMING` safety interlocks, T1 live-weld gate, `JOG` MANUAL_T1, `OVERRIDE_SAFETY` fail-closed trap)
  5. `src/RobotHmi.MockServer/ZmtpMockServer.cs` (`+216`, self-contained ZMTP 3.0 `REP`/`PUB` on `127.0.0.1:0`, race-free `_readyPubClients`, hardened shutdown & reserved-flag framing)
  6. `src/RobotHmi.MockServer/InMemoryMockTransport.cs` (`+69`, implements `ISchemaNegotiableIpcTransport`, UTF-8 `IpcCodec` round-trip parity)
- **Total `PROD_DIFF`:** `796` lines (`<= 800` cap).
- **Test Files Added/Updated:** `tests/RobotHmi.SdkTests/{RobotHmi.SdkTests.csproj, Program.cs, MockServerV11Tests.cs}`.
- **Forbidden Areas Touched:** `0` (`src/RobotHmi.App/**`, `src/RobotHmi.Protocol/**`, `tests/RobotHmi.Tests/**`, sibling repos, 9 sealed files all untouched).

## Verification Evidence (Final Consolidated `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9`)
- `dotnet build repo-hmi/RobotHmi.sln -c Release --nologo -nr:false`: `0 Warning(s)`, `0 Error(s)`.
- `RobotHmi.SdkTests.exe`: `[B23-U2] MockServer v1.1 offline tests PASSED` (covers `PendantViewModel` + `ZmtpHmiTransport` over loopback TCP ZMTP 3.0, `InMemoryMockTransport`, all 12 Wave 1–8 polls + catalog/jog/teach/job/weld, all 31 B1–B4 `ipc/1.1` commands + `HELLO` + `OVERRIDE_SAFETY` fail-closed trap + `RESUME_JOB`/`START_JOB`/`HOMING`/T1 live-weld safety interlocks + `evt-burst-*` PUB + `GET_WELD_STATE` `orchestrator_owned: true` + all 9 fault scenarios).
- Hygiene scan: `EXTERNAL_PACKAGE_REFERENCES=0`, `INTERNALS_VISIBLE_TO=0`, `0` `unsafe`, `0` `DllImport`.

## Independent Dual Read-Only Review (`AGENTS.md §12`, on `repo-hmi main @ c80c5f677da87c889f837e58e3478f5c31a604d9`)
- `brand-spec-reviewer` (`conversationId: c14499ff-6c4d-4c42-a536-07d2e90598bc`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`, explicitly confirmed prior Round-2 U2 MAJOR safety interlocks closed cleanly; 1 non-blocking mock-fidelity `MINOR` logged in `DEBT.md` `B23-DEBT-01`).
- `brand-code-reviewer` (`conversationId: 58ec7392-6d0c-4797-9e92-a769fc66e5d2`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`, explicitly confirmed Round-2 U2 safety interlocks and `ZmtpMockServer` shutdown/framing fixes closed cleanly with 0 regressions; 2 non-blocking `MINOR`s logged in `DEBT.md` `B23-DEBT-01`).
