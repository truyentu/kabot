# Checkpoint — `KABOT-CONTROL-AUTH-U2` (HMI SDK `v0.1.6`, Risk Tier `R2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Windows/MSVC & .NET 8 Release simulation; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`)
- **Date:** `2026-12-14`
- **Risk Tier:** `R2` (HMI SDK `v0.1.6` Exclusive Control Mastership Lease DTO/Client/MockServer & đóng `KABOT-CONTROL-AUTH-U1-DEBT-01`, thuần `repo-hmi`)
- **Owner-Approved Decisions:**
  - `D1-A`: Top-level envelope (`client_id`, `client_kind`, `mastership_token`) + `IIdentityAwareIpcTransport : IHmiIpcTransport`; giữ nguyên 100% `IHmiIpcTransport`; không gửi `mastership_token` trên 6 lệnh `EMERGENCY_STOP` (`JOG_STOP`, `STOP_JOB`, `STOP_HOMING`, `WELD_ARC_STOP`, `DISARM_VLA_STREAM`, `JOG_KEEPALIVE{deadman_held:false}`), `HELLO`, `PING`, `ACQUIRE_CONTROL_MASTERSHIP`.
  - `D2-A`: 7 tham số default cuối trên `ControllerAuthorityCapabilitiesDto` fail-closed trên partial (1..6/7) hoặc mâu thuẫn cross-field nhưng tương thích ngược daemon `ipc/1.2` U2 cũ (0/7 khóa); `Connect()` không tự động acquire lease.
  - `D3-A`: Local commit + `--no-ff` merge vào root `repo-hmi main` + xuất `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/` + cập nhật `CURRENT_STATE.md`/`DEBT.md`/`shared_status/` sau Dual Review `2/2 READY` & hậu kiểm trực tiếp trên root; `0` push remote.
- **Target Repo / Commits:**
  - Base: `repo-hmi main @ 6600d42008b68bd1e719ff9a57b998bbc407446d` (`6600d420`)
  - Worktree / Branch: `debug_output/KABOT-CONTROL-AUTH-U2/hmi-wt` (`r2/kabot-control-auth-u2-hmi-sdk-016`)
  - Feature commit: `6be1d9a4193374fc39e9b3e27d01f5ab3a2e4f3d` (`6be1d9a4`, parent `6600d420`, tree `cd0dfd303d5978e90cf11aee0abd5518f1b60e7f`)
  - Root `--no-ff` merge commit: `b7d152753d0ad89a047cccd2921c1c57e15ad52f` (`b7d15275`, parents `6600d420` + `6be1d9a4`, tree `cd0dfd303d5978e90cf11aee0abd5518f1b60e7f`, **`TREE_EQUAL = True`**, **`ROOT_POST_DIRTY = 0`**)

---

## 1. Phạm vi & Thay đổi (`19` file đúng Scope Fence, True Product Diff `784 L <= 800 L`)

| File (`repo-hmi`) | Vai trò | Số dòng / Diff | Ghi chú |
|---|---|---|---|
| `src/RobotHmi.Protocol/ControlAuthorityContracts.cs` | NEW | `153 L` | Constants, `ControlAuthorityPolicyMode`, `ControlAuthorityClientKind`, `IpcRequestIdentity` (redact `ToString()`), `IIdentityAwareIpcTransport : IHmiIpcTransport`, DTOs (`ControlMastershipLeaseSnapshotDto`, `ControlAuthorityStateDto`, `ControlMastershipAcquiredDto` [redact `ToString()`], `ControlMastershipRenewedDto`, `ControlMastershipReleasedDto`), `ControlAuthorityCodec` (fail-closed + `IsEmergencyStopCommand` + `ShouldOmitMastershipToken` + `IsControlAuthorityEventEnvelope`) |
| `src/RobotHmi.Protocol/IpcV11Client.ControlAuthority.cs` | NEW | `177 L` | `ConfigureClientIdentity`/`ClearClientIdentity`, `ActiveMastershipLease` (token-free, fail-closed `null` khi disconnected), `LastControlAuthorityState`, `GetControlAuthorityState`, `Acquire/Renew/ReleaseControlMastership`, `_identityGen` + `_sessionGen` + `_leaseMutationSeq` anti-TOCTOU, strict leaf-lock `_capSync`, tự thu hồi lease cục bộ khi server từ chối token hoặc đổi epoch/kind |
| `src/RobotHmi.Protocol/ControllerCapabilitiesContracts.cs` | Modified | `+25/-3` (`28 L`) | Thêm `RoleModelLeaseScoped`, 7 tham số default cuối `ControllerAuthorityCapabilitiesDto`, `TryReadAuthorityPayload` fail-closed 0/7 vs 7/7 + đủ cross-field invariants |
| `src/RobotHmi.Protocol/IpcContractsDto.cs` | Modified | `+44/-3` (`47 L`) | `init` properties trên `IpcEnvelopeDto` (giữ nguyên IL 5-param `.ctor`/`Deconstruct`, redact `ToString()`), overload `BuildRequestUtf8`/`BuildRequestJson` nhận `IpcRequestIdentity?` (tuân thủ `D1-A` omit token trên 9 lệnh), `TryParseEnvelopeUtf8` parse top-level identity (miễn nhiễm 6 `EMERGENCY_STOP`) |
| `src/RobotHmi.Protocol/ZmtpIpcClient.cs` | Modified | `+24/-6` (`30 L`) | Overload `Request`/`RequestWithSchema`/`NegotiateHello` nhận `IpcRequestIdentity?`, `Array.Clear(reqBytes)` & `Array.Clear(msg.Body)` trong `finally` |
| `src/RobotHmi.Protocol/IpcV11Client.cs` | Modified | `+10/-7` (`17 L`) | `Connect()` gửi `HELLO` kèm identity (0 auto-acquire), nối `SendRaw` qua `SendRawWithExplicitIdentity`, dọn lease/state trên mọi nhánh disconnect |
| `src/RobotHmi.Protocol/IpcV11Client.Capabilities.cs` | Modified | `+7/-3` (`10 L`) | Reconcile lease sau `GetControllerCapabilities` & dọn authority state trong `ClearCapabilities` |
| `src/RobotHmi.MockServer/DeterministicMockCellState.ControlAuthority.cs` | NEW | `237 L` | Parity 1:1 C++ `ControlAuthorityManager` (`2da6f198`): `COMPAT`/`STRICT`, 128-bit CSPRNG, `FixedTimeEquals` + `ZeroMemory`, TTL `[250..10000]`, injectable monotonic clock, `ADMIN` `force_takeover`, cut-motion + reset `OPERATOR` + PUB `evt-auth-*`, 10 `READ_ONLY_STUDIO_SAFE` + 28 `READ_ONLY_HMI_SAFE` + idle staging + `SELECT_ROBOT_MODEL` block + `HandleJogKeepaliveLocked` bảo toàn `FAULT_LATCHED` |
| `src/RobotHmi.MockServer/DeterministicMockCellState.cs` | Modified | `499 L <= 500 L` (`+6/-7`) | Nối `InitControlAuthority`, `CheckMastershipExpiryLocked`, precedence `FORBIDDEN_SAFETY_OVERRIDE` -> `EMERGENCY_STOP` -> `TryHandleControlAuthority`, `STOP_HOMING`, `DISARM_VLA_STREAM`, `HandleJogKeepaliveLocked` |
| `src/RobotHmi.MockServer/DeterministicMockCellState.Capabilities.cs` | Modified | `+1/-9` (`10 L`) | Phát đủ 13 trường `BuildControlAuthorityCapabilitiesJson` (6 base + 7 additive lease, `studio_allowlist_server_enforced=true`) |
| `src/RobotHmi.MockServer/MockServerScenarios.cs` | Modified | `+2/-1` (`3 L`) | Thêm `RequireMastership = false, DefaultMastershipTtlMs = 2000u` trên `MockServerOptions` |
| `src/RobotHmi.MockServer/InMemoryMockTransport.cs` | Modified | `+11/-3` (`14 L`) | Implements `IIdentityAwareIpcTransport`, `Array.Clear(reqBytes)`, tự kiểm `CheckMastershipExpiry` trong `TryPollEvent` |
| `src/RobotHmi.MockServer/ZmtpMockServer.cs` | Modified | `+10/-6` (`16 L`) | Proactive expiry & broadcast `hbEvts` trong `HandlePubClient`, `Array.Clear(msg.Body)` & `Array.Clear(repBytes)` trong `HandleRepClient` |
| `Directory.Build.props` | Modified | `+2/-2` (`4 L`) | Nâng `Version`/`PackageVersion` `0.1.5 -> 0.1.6` |
| `scripts/pack_hmi_sdk.ps1` | Modified | `+21/-4` (`25 L`) | Mặc định `0.1.6`, thêm `KABOT-CONTROL-AUTH-U2` vào `$leakPatterns`, mở rộng Consumer 2 kiểm mastership lifecycle & `ActiveMastershipLease is null` sau `SuddenDisconnect` |
| `tests/RobotHmi.SdkTests/ControlAuthoritySdk016Tests.cs` | NEW | `600 L` | Codec `D2-A` + response codecs + redaction + `D1-A` IL/wire/omit-token + MockServer InMemory/TCP + Round-1 regressions + Live C++ daemon `2da6f198` (compat + `--require-mastership` strict) |
| `tests/RobotHmi.SdkTests/ControllerCapabilitiesSdk015Tests.cs` | Modified | `+3/-3` | Đóng `KABOT-CONTROL-AUTH-U1-DEBT-01` (`StudioAllowlistServerEnforced: true` + 7 trường additive, giữ fixture 0/7 cho backward-compat) |
| `tests/RobotHmi.SdkTests/RealRobotSdk012Tests.cs` | Modified | `+2/-2` | Cập nhật kiểm assembly version `0.1.6.0` |
| `tests/RobotHmi.SdkTests/Program.cs` | Modified | `+1/-0` | Gọi `ControlAuthoritySdk016Tests.RunAll()` |

- **Hygiene & Scope OUT:** `TOTAL_TRUE_PRODUCT_DIFF = 784 L <= 800 L`, `DeterministicMockCellState.cs = 499 L <= 500 L`, 100% CRLF (`LF_ONLY = 0`), `git diff --cached --check = 0`, `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..013` / `SafetyShield` / `RtCycle` / `abi_rt_v1.h` / `Robot_controller` / `PendantViewModel*.cs` / `RobotHmi.Scene3D.*`, `0` WPF/Avalonia lẫn nhau trong 4 gói core, `0` xóa file, `0` push remote.

---

## 2. Dual Independent Read-Only Review (`AGENTS.md §12`)

- **Round 1 (`NOT_READY`):**
  - `brand-spec-reviewer` (`9b7c6e59`): `0 BLOCKER / 1 MAJOR / 3 MINOR / 1 NOTE`
  - `brand-code-reviewer` (`5d6764c7`): `0 BLOCKER / 3 MAJOR / 4 MINOR / 2 NOTE`
  - Bắt đúng: **`MAJOR-1`** (`JOG_KEEPALIVE` non-bool `deadman_held` & không được xóa `FAULT_LATCHED`), **`MAJOR-2`** (`_identityGen` + older-epoch guard + epoch rollback/kind mismatch reconciliation + `_sessionGen` error gate + strict leaf-lock `_capSync`), **`MAJOR-3`** (`ZmtpMockServer` `EnablePubHeartbeat` bỏ qua `out _` `hbEvts`), cùng toàn bộ `MINOR` (`ZeroMemory`/`Array.Clear`, `InMemoryMockTransport.TryPollEvent` auto expiry, mở rộng regression tests).
  - Đã xử lý triệt để 100% `3 MAJOR + 4 MINOR` và tái kiểm chứng toàn bộ (`task-188` + `task-193`).
- **Round 2 (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`9b7c6e59`): **`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NOTE` -> `VERDICT: READY`**
  - `brand-code-reviewer` (`5d6764c7`): **`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NOTE` -> `VERDICT: READY`**

---

## 3. Bằng chứng Kiểm chứng Hậu Hợp nhất Trực tiếp trên Root `repo-hmi main @ b7d15275`

| Hạng mục | Kết quả | Chi tiết |
|---|---|---|
| Worktree (`task-188`) & Root (`task-212`) `dotnet build RobotHmi.sln -c Release /WarnAsError` | **PASS (`0W/0E`)** | Đủ `9/9` project |
| Worktree & Root `RobotHmi.SdkTests` LIVE (nối root C++ daemon `2da6f198`) | **10/10 PASS** | `[B23-U1]` + `[B23-U3]` Live C# vs C++ FK parity 6+1 (`0.000E+000 mm`) + `[SDK-015-IPC-CAPS]` + `[SDK-016-CONTROL-AUTH] Live C++ daemon compat + --require-mastership strict parity PASSED` + `[B23-SDK-TESTS] ALL PASSED` |
| Worktree & Root `RobotHmi.Scene3D.Avalonia.Tests` | **12/12 PASS** | `0` failed, `0` skipped |
| Worktree & Root `RobotHmi.Tests --b22-only` (LIVE 3-proc E2E `2da6f198` + `ac0dc88b`) | **PASS** | `[B22_AUTONOMY_E2E_PASS]` (`f059=0`, `d10_protected=true`) |
| Root `pack_hmi_sdk.ps1 -Version 0.1.6 -RunIsolationGate` → `nupkg_016_main` | **PASS** | `5` clean v0.1.6 `.nupkg`, `0` pdb/cs/path-leak/PInvoke/unsafe, odd-offset UTF-16LE probe `1741` PASS, `C1=3ms`, `C2=1ms` (v0.1.6 mastership + `SuddenDisconnect` clear), `C3=PASS`, `ROOT_OWN_LIVE_PROCS=0` |
| Worktree (`task-193`) & Post-Merge Root (`task-217`) `./scripts/gate_local.sh --strict` (`High`) | **PASS (`9/9`)** | Protected checksums `9/9 PASS`; Root `4/4 [0.12 s] + 43/43 [27.47 s] + 8/8 [3.34 s]` |
| Hygiene `9/9` root code repos | **9/9 `dirty=0`** | `FINAL_OWN_LIVE_PROCS = 0`, chỉ `repo-hmi` đổi HEAD `6600d420 -> b7d15275` |

**5 gói `.nupkg` chính thức tại `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/`:**
- `RobotHmi.Protocol.0.1.6.nupkg` (`207,273 B`, SHA-256 `9f09381074af035ae1fbac13bc95dd66884227f2fd1593aca4d3d062a5ae725b`)
- `RobotHmi.Scene3D.Core.0.1.6.nupkg` (`50,460 B`, SHA-256 `5a5c52439c2c03fa31b258bfb730864782418f87c6699439e60e31ea11d93ea9`)
- `RobotHmi.MockServer.0.1.6.nupkg` (`47,630 B`, SHA-256 `7d4fe1c00aca1c6621295aa9f9b1504fdaac6901fb852eefdeb98081f9ba61b7`)
- `RobotHmi.Abstractions.0.1.6.nupkg` (`16,730 B`, SHA-256 `24a7f9a7f277835dd13ef24e3fc37f35fb32df7353dbb57ef045940a07267d8f`)
- `RobotHmi.Scene3D.Avalonia.0.1.6.nupkg` (`45,772 B`, SHA-256 `77073f73e2a397f483653cc864129dde6272b4c470cd62fd24fdf156aa1b3fb9`)

---

## 4. Đóng nợ, Giới hạn Bảo lưu & Next Task

- **Đã đóng hoàn chỉnh:** `KABOT-CONTROL-AUTH-U1-DEBT-01` trên root `repo-hmi main @ b7d15275`.
- **Bảo lưu:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`, `CROSS_REPO_2UI=DEFER_TO_KUKA_AND_COBOT` cho đến khi `KABOT-CONTROL-AUTH-U3A` (`repo-hmi-kuka`) & `KABOT-CONTROL-AUTH-U3B` (`repo-hmi-cobot`) nâng cấp lên SDK `v0.1.6`.
- **Next Task:** `KABOT-CONTROL-AUTH-U3A` (`R2`, `repo-hmi-kuka`) & `KABOT-CONTROL-AUTH-U3B` (`R2`, `repo-hmi-cobot`) — tiêu thụ HMI SDK `v0.1.6` mastership lease + cập nhật feed & khóa lại đối xứng `CROSS_REPO_2UI = PASS`.
