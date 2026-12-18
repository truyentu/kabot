# Plan — `B23-U2-HMI-MOCKSERVER-V11`

- **Batch / Unit:** `B23-HMI-SDK-PRODUCER-V4` / `B23-U2-HMI-MOCKSERVER-V11` (`R2`)
- **Repo / Branch:** `repo-hmi` / `b23/hmi-mockserver-v11` (base `a28b8b83`)
- **Worktree:** `debug_output/B23-HMI-SDK-PRODUCER-V4/u2-mockserver-v11-wt`
- **Caps:** `PROD_DIFF <= 800`, `<= 6` product files (approved AGENTS.md §5 exception), `0` external NuGet packages, only references `RobotHmi.Protocol`, self-contained ZMTP 3.0 `REP`/`PUB` framing with `0` `InternalsVisibleTo`.

## Product Files (6)
1. `RobotHmi.sln` (add `RobotHmi.MockServer`)
2. `src/RobotHmi.MockServer/RobotHmi.MockServer.csproj` (`net8.0`, refs only `RobotHmi.Protocol`)
3. `src/RobotHmi.MockServer/MockServerScenarios.cs` (fault scenario enum, options, thread-safe `MockFaultInjector`)
4. `src/RobotHmi.MockServer/DeterministicMockCellState.cs` (deterministic `ipc/1.0` & `ipc/1.1` state machine: 12 Wave 1–8 polls + catalog/jog/job/weld + `HELLO` + all 31 B1–B4 commands + 9 fault scenarios)
5. `src/RobotHmi.MockServer/ZmtpMockServer.cs` (self-contained ZMTP 3.0 `REP`/`PUB` TCP server on `127.0.0.1:0` with `ForceDisconnectAllClients` and `PublishEvent`)
6. `src/RobotHmi.MockServer/InMemoryMockTransport.cs` (in-memory `IHmiIpcTransport` backed by `DeterministicMockCellState`)

## Verification Gates
- `dotnet build RobotHmi.sln -c Release` (`0` warnings/errors, `0` NuGet).
- Offline `PendantViewModel` + `ZmtpHmiTransport` against `ZmtpMockServer` (`127.0.0.1:0`) PASS across all 12 polls, catalog/homing/jog/job/weld, and fault scenarios.
- Offline `PendantViewModel` + `InMemoryMockTransport` PASS.
- Offline `ZmtpIpcV11Client` against both `ZmtpMockServer` and `InMemoryMockTransport` across all 31 `ipc/1.1` commands, `HELLO`, `evt-burst-*` PUB, `STOP 2`, `AUT EXT`, `stale`, `disconnect`, `zone_violation`, `bead_reject`, `F068`, `estop`, `drive_fault` PASS.
- `PROD_DIFF <= 800`, `0` edits to forbidden files, `0` `InternalsVisibleTo`.
