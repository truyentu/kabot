# Plan — `B23-U1-HMI-PROTOCOL-V11`

- **Batch / Unit:** `B23-HMI-SDK-PRODUCER-V4` / `B23-U1-HMI-PROTOCOL-V11` (`R2`)
- **Repo / Branch:** `repo-hmi` / `b23/hmi-protocol-v11` (base `7d16ce5b`)
- **Worktree:** `debug_output/B23-HMI-SDK-PRODUCER-V4/u1-protocol-v11-wt`
- **Caps:** `PROD_DIFF <= 800`, `<= 5` product files in `src/RobotHmi.Protocol/` (+ `RobotHmi.sln`), `0` external NuGet packages, `0` edits to `RobotHmi.App/**`, `PendantViewModel*.cs`, `JogDeadmanCoordinator.cs`, 9 Wave 1–8 supervision models, or sibling repos.

## Scope IN
1. `src/RobotHmi.Protocol/IpcContractsDto.cs` (minimal edit): mark `IpcCodec` `partial`, expose `SchemaV10`/`SchemaV11` constants and `schemaVersion` overload on `BuildRequestUtf8`/`BuildRequestJson` defaulting to `"ipc/1.0"`.
2. `src/RobotHmi.Protocol/ZmtpIpcClient.cs` (minimal edit): add `SchemaVersion` property and `NegotiateHello(...)` method on `ZmtpReqClient` (fail-closed on malformed `HELLO_ACK`, graceful fallback to `"ipc/1.0"` only on `UNSUPPORTED_COMMAND`).
3. `src/RobotHmi.Protocol/IpcV11ContractsDto.cs` (new): `CellOperatingMode` (`AutExt <-> "EXT"`), `HmiUserRoleWire` (`SafetyAdmin <-> "ADMIN"`), `SourceDialectKind`, `SourceSpanDto` (`readonly record struct`), `HelloNegotiationDto`, `BurstStatusExtensionDto`, `BurstWeldStateDto` (`orchestrator_owned: true`), `TelemetrySnapshotV11` (`readonly record struct`), and typed DTOs for all 31 B1–B4 `ipc/1.1` commands matching `repo-controller-app @ 3918a27c`.
4. `src/RobotHmi.Protocol/IpcV11Codec.cs` (new): `partial class IpcCodec` fail-closed parsers & payload builders for `HELLO_ACK`, extended `STATUS`, `evt-burst-*` PUB events, `TryReadBurstWeldState`, and all 31 B1–B4 `ipc/1.1` commands. No invented wire contracts for unimplemented Autonomy/Canary commands.
5. `src/RobotHmi.Protocol/IpcV11Client.cs` (new): `TelemetryEpochSeqGuard` (client session `Epoch` + monotonic `ts_ms` & `IO_STATE.last_feedback_seq` + optional wire `epoch`/`seq` fail-closed validation) and `ZmtpIpcV11Client` supporting direct ZMTP `REQ`/`SUB` and injected `IHmiIpcTransport`.
6. `RobotHmi.sln` + `tests/RobotHmi.SdkTests/` (`OutputType=Exe`, `net8.0`, `0` NuGet): unit, negative, boundary, fuzz, and optional live-daemon verification.

## Verification Gates
- `dotnet build RobotHmi.sln -c Release` (`0` warnings/errors, `0` NuGet `PackageReference`).
- `RobotHmi.SdkTests` offline PASS + live `robotcontroller_daemon.exe` `ipc/1.1` wire parity PASS.
- `PROD_DIFF <= 800`, `git diff --cached --check` clean, `0` forbidden edits.
