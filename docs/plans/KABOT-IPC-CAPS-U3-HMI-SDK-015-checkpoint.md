# Checkpoint — `KABOT-IPC-CAPS-U3-HMI-SDK-015` (`R2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Windows/MSVC & .NET 8 Release simulation; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`)
- **Date:** 2026-12-14
- **Risk Tier:** `R2` (HMI SDK `v0.1.5` Protocol `ipc/1.2`, MockServer parity, packaging, thuần `repo-hmi`)
- **Approved Decisions:** `D1-A` (giữ mặc định `preferredVersion = SchemaV11` tương thích ngược `v0.1.4`, mở rộng `IsClientSupportedSchema`/`ValidateHelloAck` tới `ipc/1.2`), `D2-A` (fail-closed nghiêm cho 4 trường backend identity trên `STATUS` & 4 nhóm `ControllerCapabilities`), `D3` (`commit + merge --no-ff` vào root `repo-hmi main` + cập nhật `ICD-05`, `0` push remote).
- **Target Repo / Commits:**
  - Base: `repo-hmi main @ 52a2a91c663ad96534a30f3bbe70dee625fb64d7` (`52a2a91c`)
  - Worktree / Branch: `debug_output/KABOT-IPC-CAPS-U3/hmi-wt` (`r2/kabot-ipc-caps-u3-hmi-sdk-015`)
  - Feature commit: `e093f423681a9aa10faa048c48799c62c7907ef9` (`e093f423`, parent `52a2a91c`, tree `e6ff8375b03985c24f3eb91d7e5d2a27e4423083`)
  - Root `--no-ff` merge commit: `6600d42008b68bd1e719ff9a57b998bbc407446d` (`6600d420`, parents `52a2a91c` + `e093f423`, tree `e6ff8375b03985c24f3eb91d7e5d2a27e4423083`, **`TREE_EQUAL = True`**, **`ROOT_POST_DIRTY = 0`**)

---

## 1. Phạm vi & Thay đổi (`15` file đúng Scope Fence, Product diff `567 L << 800 L`)

| File (`repo-hmi`) | Vai trò | Số dòng / Diff | Ghi chú |
|---|---|---|---|
| `src/RobotHmi.Protocol/ControllerCapabilitiesContracts.cs` | NEW | `226 L` | 4 nhóm DTO (`Morphology`, `Process`, `Backend`, `ControlAuthority`), `StatusBackendIdentityDto`, `ControllerCapabilitiesCodec` fail-closed (kiểm `LEGACY_6R_DH`, `SIMULATED && !hardware_validated`, `!(IsSimulation && live_arc)`, partial/contradictory backend keys) |
| `src/RobotHmi.Protocol/IpcV11Client.Capabilities.cs` | NEW | `54 L` | Partial `ZmtpIpcV11Client`: leaf lock `_capSync`, `LastCapabilities` (gate `IsConnected` trước & sau leaf read), `GetControllerCapabilities(...)`, `CommitConnectCapabilities`, `ReadSessionGen`, `ClearCapabilities` |
| `src/RobotHmi.Protocol/IpcContractsDto.cs` | Modified | `714 L` (`+11/-4`) | Thêm `SchemaV12 = "ipc/1.2"`, 4 tham số tùy chọn cuối trên `StatusSnapshotDto` + `HasBackendIdentity`, nối `TryReadOptionalStatusBackendIdentity` trong `TryReadStatus` |
| `src/RobotHmi.Protocol/IpcV11ContractsDto.cs` | Modified | `87 L` (`+2/-1`) | Thêm `ControllerCapabilitiesDto? Capabilities = null` trên `HelloNegotiationDto` |
| `src/RobotHmi.Protocol/IpcV11Codec.cs` | Modified | `325 L` (`+13/-3`) | Mở `IsClientSupportedSchema`/`ValidateHelloAck` tới `ipc/1.2`; `TryReadHelloAck` parse `capabilities` (bắt buộc khi `nm >= 2`, fail-closed nếu lỗi trên mọi version) |
| `src/RobotHmi.Protocol/IpcV11Client.cs` | Modified | `358 L` (`+30/-12`) | Khóa nguyên tử `_sessionGen`/`_lastCapabilities` qua `DisconnectAndAdvanceGen`/`DisconnectIfSession`/`CommitConnectCapabilities`, dọn sạch trên mọi nhánh `TryPollPubEvent`/`PollTelemetrySnapshot`/`MakeUnknown(Disconnected)` |
| `src/RobotHmi.MockServer/DeterministicMockCellState.Capabilities.cs` | NEW | `156 L` | Parity 1:1 C++ `9ce0b179`: `SanitizeInitialMorphology`, `IsValidModelSelectionIds`, `NormalizeMockBackend`, `NegotiateSchemaV1`, `BuildHelloAckPayload`, `BuildControllerCapabilitiesPayload`, `AugmentStatusBackendIdentity` |
| `src/RobotHmi.MockServer/DeterministicMockCellState.cs` | Modified | `500 L` (`<= 500 L`, `+13/-9`) | Nối `HELLO` `ipc/1.2`, `GET_CONTROLLER_CAPABILITIES`, `BuildStatusPayload` 4 trường backend, `5dof_e1`/`pos2` & validate `SELECT_ROBOT_MODEL`, đồng bộ `GET_SEAM_TRACKING_STATE.allow_seam_offset` |
| `src/RobotHmi.MockServer/MockServerScenarios.cs` | Modified | `35 L` (`+2/-1`) | Thêm tham số tùy chọn `BackendKind = "SIMULATED"`, `AllowSeamOffset = false` trên `MockServerOptions` |
| `src/RobotHmi.MockServer/InMemoryMockTransport.cs` | Modified | `69 L` (`+1/-1`) | Mở `SchemaVersion` chấp nhận `ipc/1.0 | ipc/1.1 | ipc/1.2` |
| `Directory.Build.props` | Modified | `21 L` (`+2/-2`) | Nâng `Version`/`PackageVersion` `0.1.4 -> 0.1.5` |
| `scripts/pack_hmi_sdk.ps1` | Modified | `404 L` (`+18/-6`) | Mặc định `0.1.5`, thêm `KABOT-IPC-CAPS-U3`/`hmi-wt` vào `$leakPatterns`, bổ sung kiểm `ipc/1.2` `HELLO`/`GetControllerCapabilities`/`Status.BackendKind` + `LastCapabilities is null` sau `SuddenDisconnect` trên Consumer 2 |
| `tests/RobotHmi.SdkTests/ControllerCapabilitiesSdk015Tests.cs` | NEW | `582 L` | Codec fail-closed + InMemory/TCP Mock parity + `SuddenDisconnect` + mid-flight reconnect race + live C++ daemon `9ce0b179` (`ipc/1.1` compat & `ipc/1.2` REP + PUB parity) |
| `tests/RobotHmi.SdkTests/Program.cs` | Modified | `11 L` (`+1/-0`) | Gọi `ControllerCapabilitiesSdk015Tests.RunAll()` |
| `tests/RobotHmi.SdkTests/RealRobotSdk012Tests.cs` | Modified | `404 L` (`+2/-2`) | Cập nhật có chủ đích kiểm phiên bản assembly `0.1.5.0` |

- **Hygiene & Scope OUT:** 100% CRLF (`lf_only = 0` trên `15/15` file), `git diff --cached --check` sạch, `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..013` / `Robot_controller` / `SafetyShield` / `RtCycle` / `PendantViewModel*.cs` / `RobotHmi.Scene3D.*`; `0` xóa file; `0` push remote.

---

## 2. Dual Independent Read-Only Review (`AGENTS.md §12`)

- **Round 1 (`brand-spec-reviewer` `0930aa6b`: `READY` `0/0/3`; `brand-code-reviewer` `a19de47f`: `NOT_READY` `0/2/4`):**
  - Bắt đúng **`MAJOR-1`** (`LastCapabilities` giữ dữ liệu cũ khi đứt kết nối thụ động qua `SuddenDisconnect`/`TryPollPubEvent`/`MakeUnknown(Disconnected)`) và **`MAJOR-2`** (TOCTOU race `_lastCapabilities`/`_sessionGen` giữa `Connect`/`GetControllerCapabilities` với `Disconnect`), cùng toàn bộ `MINOR` (`LEGACY_6R_DH` invariant, `!(IsSimulation && live_arc)`, clamp `MockServerOptions`, validate `SELECT_ROBOT_MODEL`, regression tests + bỏ `RedirectStandardError = true` thừa).
  - Đã đóng trọn vẹn 100% `MAJOR`, `MINOR`, `NOTE` và re-verify toàn bộ (`task-601` + `task-606`).
- **Round 2 (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`0930aa6b`): **`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NOTE` -> `VERDICT: READY`**
  - `brand-code-reviewer` (`a19de47f`): **`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NOTE` -> `VERDICT: READY`**

---

## 3. Bằng chứng Kiểm chứng & Feed Chính thức HMI SDK `v0.1.5`

| Hạng mục | Kết quả | Chi tiết |
|---|---|---|
| Worktree & Consolidated Root `dotnet build RobotHmi.sln` (`Release /WarnAsError`) | **PASS (`0W/0E`)** | Đủ 9/9 project trong `RobotHmi.sln` |
| Worktree & Root `RobotHmi.SdkTests` LIVE (nối root C++ daemon `9ce0b179`) | **9/9 PASS** | `[B23-U1] Live daemon ipc/1.1 parity PASSED`, `[SDK-015-IPC-CAPS] Live C++ daemon ipc/1.2 wire parity PASSED` (REP + PUB `STATUS`/`JOINT_TELEMETRY`), `[B23-SDK-TESTS] ALL PASSED` |
| Worktree & Root `RobotHmi.Scene3D.Avalonia.Tests` | **12/12 PASS** | `0` failed, `0` skipped |
| Worktree & Root `RobotHmi.Tests --b22-only` (LIVE 3-process E2E `9ce0b179` + `ac0dc88`) | **PASS** | `[B22_AUTONOMY_E2E_PASS]` (`f059=0`, `d10_protected=true`, `OWN_LIVE_PROCS=0`) |
| Root `pack_hmi_sdk.ps1 -Version 0.1.5 -RunIsolationGate` → `nupkg_015_main` | **PASS** | `[GATE1]` + `[GATE2]` (`5` clean `.nupkg`, `0` leak/PInvoke/unsafe) + `[GATE2_ODD_UTF16_PROBE]` + `[GATE3_SDK_PREREQ]` + `[GATE4_F058]` (`C1=2ms`, `C2=1ms` + `LastCapabilities==null`, `C3=PASS`) |
| Worktree (`task-606`) & Post-Merge Root (`task-638`) `./scripts/gate_local.sh --strict` (`High`) | **PASS (`9/9`)** | Protected checksums `9/9 PASS`; `4/4 [0.23 s] + 43/43 [28.16 s] + 8/8 [3.20 s]` *(2 lượt trung gian `task-623`/`task-628`/`task-632` gặp jitter OS Windows non-RT dưới tải 43% từ tiến trình ngoài dự án `dcam_v15a_tests`, `STRUCT-DEBT-02`; lượt sạch `task-638` PASS 100%)* |

**5 gói `.nupkg` chính thức tại `debug_output/KABOT-IPC-CAPS-U3/nupkg_015_main/`:**
- `RobotHmi.Protocol.0.1.5.nupkg` (`194,521 B`, SHA-256 `cfd3763c3b7d09f1b5adc8387cd058874f39023dc07e58debbf2b34474fd3e80`)
- `RobotHmi.Scene3D.Core.0.1.5.nupkg` (`50,462 B`, SHA-256 `1d9b10c0008a037735b91b9e736f890117275558660aaf863b292b3f95726add`)
- `RobotHmi.MockServer.0.1.5.nupkg` (`42,333 B`, SHA-256 `6cdffa70d25d7febc890f4f4d8f9d4d62c970846361634b29fae5811384e9145`)
- `RobotHmi.Abstractions.0.1.5.nupkg` (`16,734 B`, SHA-256 `16bd205207320ce6dc2c594dff71f1669fcb2212d0e9bf662f403260983c990a`)
- `RobotHmi.Scene3D.Avalonia.0.1.5.nupkg` (`45,772 B`, SHA-256 `665507e475c8601157960af0cacc02f3d5799e46aef95c7ea6359c30519aacac`)

---

## 4. Giới hạn Bảo lưu & Next Task

- **Bảo lưu:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`, tách 4 mốc thời gian (`60/100/250/250 ms`), `CROSS_REPO_2UI=DEFER_TO_KUKA_AND_COBOT` cho tới khi `U4A`/`U4B` tiêu thụ SDK `v0.1.5`.
- **Next Task:** `KABOT-IPC-CAPS-U4A-KUKA-CAPABILITIES` (`R2`, `repo-hmi-kuka`) & `KABOT-IPC-CAPS-U4B-COBOT-CAPABILITIES` (`R2`, `repo-hmi-cobot`) — nâng hai HMI lên SDK `v0.1.5`, dùng dynamic `capabilities` & `StatusSnapshotDto` backend identity thật, bỏ hẳn suy luận `[HW — CiA-402]` và đóng `B24-DEBT-03 #3`.
