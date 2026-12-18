# Plan — `KABOT-CONTROL-AUTH-U2` (HMI SDK `v0.1.6`: Mastership Lease DTO/Client/MockServer & `KABOT-CONTROL-AUTH-U1-DEBT-01`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Owner-approved Scope Fence `2026-12-14`, Risk Tier `R2`, `6be1d9a4 -> repo-hmi main @ b7d15275`)
- **Last updated:** 2026-12-14
- **Target Repo & Base:** `repo-hmi` (`main @ 6600d420`, SDK `v0.1.5`)
- **Worktree / Branch:** `debug_output/KABOT-CONTROL-AUTH-U2/hmi-wt` → `r2/kabot-control-auth-u2-hmi-sdk-016`
- **Owner-Approved Decisions:**
  - **`D1-A`:** Top-level envelope (`client_id`, `client_kind`, `mastership_token`) + `IIdentityAwareIpcTransport : IHmiIpcTransport`; giữ nguyên 100% `IHmiIpcTransport`; **KHÔNG gửi `mastership_token`** trên 6 lệnh `EMERGENCY_STOP` (`JOG_STOP`, `STOP_JOB`, `STOP_HOMING`, `WELD_ARC_STOP`, `DISARM_VLA_STREAM`, `JOG_KEEPALIVE{deadman_held:false}`), `HELLO`, `PING`, `ACQUIRE_CONTROL_MASTERSHIP`.
  - **`D2-A`:** 7 tham số default cuối trên `ControllerAuthorityCapabilitiesDto` (`MastershipLeaseSupported`, `MastershipStrictMode`, `MastershipActive`, `MastershipClientId`, `MastershipClientKind`, `MastershipLeaseTtlMs`, `MastershipEpoch`); fail-closed tuyệt đối trên bộ khóa partial (1..6/7) hoặc mâu thuẫn cross-field, nhưng tương thích ngược 100% với daemon `ipc/1.2` U2 cũ (0/7 khóa); `Connect()` **KHÔNG** tự động acquire lease.
  - **`D3-A`:** Local commit trên nhánh làm việc + `--no-ff` merge vào root `repo-hmi main` + xuất feed chính thức `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/` + cập nhật `CURRENT_STATE.md`/`DEBT.md`/`shared_status/` sau khi Dual Independent Read-Only Review đạt `2/2 VERDICT: READY` và hậu kiểm trực tiếp trên root PASS; `0` push remote.

## 1. Scope IN & Files Allowed (Thuần `repo-hmi`, True Product Diff `<= 800 L`)

1. **`RobotHmi.Protocol`:**
   - `src/RobotHmi.Protocol/ControlAuthorityContracts.cs` *(NEW)*: constants, `ControlAuthorityPolicyMode`, `ControlAuthorityClientKind`, `IpcRequestIdentity` (redacted `ToString()`), `IIdentityAwareIpcTransport : IHmiIpcTransport`, response DTOs (`ControlAuthorityStateDto`, `ControlMastershipAcquiredDto` [redacted `ToString()`], `ControlMastershipRenewedDto`, `ControlMastershipReleasedDto`, `ControlMastershipLeaseSnapshotDto`), và `ControlAuthorityCodec` (fail-closed validation 1:1 với C++ `ControlAuthorityManager`).
   - `src/RobotHmi.Protocol/ControllerCapabilitiesContracts.cs` *(MOD)*: thêm `RoleModelLeaseScoped`, 7 tham số default cuối `ControllerAuthorityCapabilitiesDto`, và parse fail-closed 0-of-7 vs 7-of-7 + cross-field invariants trong `TryReadAuthority` / `TryReadAuthorityPayload`.
   - `src/RobotHmi.Protocol/IpcContractsDto.cs` *(MOD)*: thêm `init` properties tùy chọn trên `IpcEnvelopeDto` (giữ nguyên IL 5-param `.ctor`/`Deconstruct`, redacted `ToString()`), overload `BuildRequestUtf8`/`BuildRequestJson` nhận `IpcRequestIdentity?` (tuân thủ `D1-A` omit token trên 9 lệnh), và parse top-level identity trong `TryParseEnvelopeUtf8` (miễn nhiễm 6 `EMERGENCY_STOP`).
   - `src/RobotHmi.Protocol/ZmtpIpcClient.cs` *(MOD)*: overload `Request`/`RequestWithSchema`/`NegotiateHello` nhận `IpcRequestIdentity?` + `Array.Clear(reqBytes)` trong `finally`.
   - `src/RobotHmi.Protocol/IpcV11Client.ControlAuthority.cs` *(NEW)*: `ConfigureClientIdentity`, `ClearClientIdentity`, `ClientId`, `ClientKind`, `HasActiveMastershipLease`, `ActiveMastershipLease` (token-free, fail-closed `null` khi disconnected), `LastControlAuthorityState`, `LastAuthorityErrorCode`/`Detail`, `GetControlAuthorityState`, `AcquireControlMastership`, `RenewControlMastership`, `ReleaseControlMastership`, race-free `_sessionGen`/`_leaseMutationSeq` reconciliation và tự thu hồi lease cục bộ khi server từ chối token.
   - `src/RobotHmi.Protocol/IpcV11Client.cs` & `IpcV11Client.Capabilities.cs` *(MOD)*: nối identity-aware dispatch (fail-closed trên plain `IHmiIpcTransport` nếu có identity/token trừ 6 `EMERGENCY_STOP`), dọn lease/state trên mọi nhánh disconnect (`DisconnectAndAdvanceGen`, `DisconnectIfSession`, `ClearCapabilities`), và reconcile lease sau `GetControllerCapabilities`.
2. **`RobotHmi.MockServer`:**
   - `src/RobotHmi.MockServer/DeterministicMockCellState.ControlAuthority.cs` *(NEW)*: parity 1:1 C++ `ControlAuthorityManager` (`COMPAT_LEASE_ACTIVATED` / `STRICT_MASTERSHIP_REQUIRED`, 128-bit CSPRNG token, constant-time compare, TTL `[250..10000]`, monotonic injectable clock expiry, `ADMIN` `force_takeover`, cut-motion + reset `OPERATOR` + PUB `evt-auth-*`, 10 `READ_ONLY_STUDIO_SAFE` + idle staging + `SELECT_ROBOT_MODEL` block + 28 `READ_ONLY_HMI_SAFE` + 6 `EMERGENCY_STOP` unconditional).
   - `src/RobotHmi.MockServer/DeterministicMockCellState.cs` *(MOD, giữ `<= 500 L`)*, `DeterministicMockCellState.Capabilities.cs` *(MOD)*, `MockServerScenarios.cs` *(MOD)*, `InMemoryMockTransport.cs` *(MOD, implements `IIdentityAwareIpcTransport`)*, `ZmtpMockServer.cs` *(MOD, proactive expiry check)*.
3. **Packaging & Tests:**
   - `Directory.Build.props` (`0.1.5 -> 0.1.6`), `scripts/pack_hmi_sdk.ps1` (`0.1.6`, leak patterns, Consumer 2 mastership + F058 check).
   - `tests/RobotHmi.SdkTests/ControlAuthoritySdk016Tests.cs` *(NEW)*, `ControllerCapabilitiesSdk015Tests.cs` *(MOD, đóng `KABOT-CONTROL-AUTH-U1-DEBT-01`)*, `RealRobotSdk012Tests.cs` *(MOD, `0.1.6.0`)*, `Program.cs` *(MOD)*.

## 2. Scope OUT & Bất biến Bảo toàn

- `0` sửa `repo-hmi-kuka`, `repo-hmi-cobot`, `repo-controller-app`, 6 sibling repos khác, `ADR-001..013`, 9 file niêm phong, `SafetyShield`, `RtCycle`, `abi_rt_v1.h`, `Robot_controller`.
- `0` lẫn WPF/Avalonia trong 4 gói core; `0` xóa file; `0` push remote / hardware.
- Giữ `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`.

## 3. Done Criteria & Verification Plan

1. True product diff `<= 800 L`, `DeterministicMockCellState.cs <= 500 L`, 100% CRLF, `git diff --cached --check` sạch.
2. `dotnet build RobotHmi.sln -c Release /WarnAsError` (`0W/0E`).
3. `RobotHmi.SdkTests` LIVE nối trực tiếp root `robotcontroller_daemon.exe @ 2da6f198` (compat + `--require-mastership` strict) PASS 100%, đóng `KABOT-CONTROL-AUTH-U1-DEBT-01`.
4. `RobotHmi.Scene3D.Avalonia.Tests` PASS & `RobotHmi.Tests --b22-only` LIVE 3-proc E2E PASS.
5. `scripts/pack_hmi_sdk.ps1 -Version 0.1.6 -RunIsolationGate` PASS (5 gói `.nupkg` sạch `0` leak/PInvoke/unsafe).
6. `./scripts/gate_local.sh --strict` PASS (`9/9`).
7. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`).
8. Commit cục bộ, hợp nhất `--no-ff` vào root `repo-hmi main`, xuất `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/`, chạy hậu kiểm trực tiếp trên root, và cập nhật `docs/plans/KABOT-CONTROL-AUTH-U2-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md`, `shared_status/`.
