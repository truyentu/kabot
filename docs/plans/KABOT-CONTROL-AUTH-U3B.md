# Kế hoạch Triển khai — `KABOT-CONTROL-AUTH-U3B` (`R2`, thuần `repo-hmi-cobot`)

- **Trạng thái:** APPROVED_IN_PROGRESS (`D1-A`, `D2-A`, `D3-A` — Owner approved 2026-12-14)
- **Last updated:** 2026-12-14
- **Risk Tier:** `R2` (HMI client SDK consumer + ICD-07 Exclusive Control Mastership Lease integration; `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..013` / `SafetyShield` / `RtCycle` / `abi_rt_v1.h` / `Robot_controller`)
- **Worktree / Branch:** `debug_output/KABOT-CONTROL-AUTH-U3B/cobot-wt` → `r2/kabot-control-auth-u3b-cobot-mastership` (tách từ `repo-hmi-cobot main @ da4cc343`)
- **Product Diff Budget:** `<= 800 L` (`src/` + `scripts/` + `local-sdk-feed/SDK_FEED_SHA256.txt`); `CobotShellHost.cs <= 350 L`; `OmniCoreMainWindow.cs` diff tối thiểu (`<= 12 L`); `0` WPF / `0` NetMQ / `0` MockServer trong App / `0` P/Invoke / `0` unsafe / `0` source deletions.

## 1. Mục tiêu & Quyết định đã chốt (`D1-A`, `D2-A`, `D3-A`)
1. **Nâng feed lên 5 gói HMI SDK `v0.1.6` (`D3-A`):** thay đúng 5 `.0.1.5.nupkg` bằng 5 `.0.1.6.nupkg` từ `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/` (4 gói lõi khớp 100% SHA-256 với `repo-hmi-kuka main @ bba1ff70` + `RobotHmi.Scene3D.Avalonia.0.1.6.nupkg` theo `ADR-012`), cập nhật `SDK_FEED_SHA256.txt`, `.csproj`, và `scripts/verify_cobot_isolation_gate.ps1` (`v0.1.6`, thêm `CobotControlAuthU3bTests` vào Gate 4).
2. **`D1-A` — `Bridge/CobotMastershipCoordinator.cs` + `CobotDaemonClient.cs`:**
   - Snapshot bất biến không chứa token/passcode (`CobotControlAuthoritySnapshot`, reflection `0` property `Token`/`Passcode`).
   - Danh tính `HMI_COBOT` (`cobot-hmi-<8hex>`, tùy chỉnh qua ctor) chỉ bật khi transport là TCP thật hoặc `IIdentityAwareIpcTransport` (stub `IHmiIpcTransport` cũ kết nối bình thường và fail-closed `IDENTITY_TRANSPORT_UNSUPPORTED` khi acquire).
   - Tuân thủ nghiêm acyclic lock DAG: `_eventLock -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock -> _mastership._sync -> _client._capSync`; mọi `AuthorityChanged` & `CutAndSyncDeadmanLocked()` chạy ngoài `_ioLock`; `_epoch` đơn điệu triệt tiêu TOCTOU với `Disconnect`/`Dispose`.
   - `Connect()` không bao giờ auto-acquire; `SubPumpLoop` + `PollTelemetryWithWave78IoLocked` đều bắt `ControlAuthorityCodec.IsControlAuthorityEventEnvelope(ev)` (25 Hz polling không nuốt `evt-auth-*`); gia hạn nền `Math.Clamp(TTL / 3, 80, 3000) ms` timeout `<= _pollBudgetMs` không phá `F058 <= 250 ms`; mọi ngoại lệ transport trong refresh authority đều bắt sạch → `ForceDisconnectIoLocked` fail-closed.
   - Mất quyền (kể cả compat mode peer acquire) lập tức cắt `_bstepActive`/`_posHoldActive` + `SendJogStopDirectIoLocked`/`SendStopHomingBestEffortIoLocked` + `CutAndSyncDeadmanLocked()`.
   - Fail-closed mutators (`BuildGateState()`, `TryBeginMixedJointJog`, `TryBeginCartesianJogCore`, `StepBackwardHoldLease`, `BeginPositionerHoldIo`, `CompileAndSelectSkillFlow`, `SendCommand` trừ read-only allowlist và 6 `EMERGENCY_STOP`: `JOG_STOP`, `STOP_JOB`, `STOP_HOMING`, `WELD_ARC_STOP`, `DISARM_VLA_STREAM`, `JOG_KEEPALIVE(deadman_held=false)` + `ESTOP`).
   - Graceful `Disconnect()`: best-effort `ReleaseControlMastership(<= 120 ms)` chỉ khi `Monitor.TryEnter(_ioLock, 40)` thành công (giữ non-blocking `< 400 ms` cho `B25-DEBT-02`); `SuddenDisconnect`/`ForceDisconnectIoLocked` thực hiện `0` RPC chặn (`F058 <= 250 ms`).
3. **`D2-A` — PolyScope X UI & Đóng `2/2` `KABOT-IPC-CAPS-U4B-DEBT-01`:**
   - Thêm nút `MastershipPillButton` trên `PolyScopeXHeaderBar` mở `Flyout` chứa `Shell/ControlMastershipPopoverView.cs` (`Acquire`/`Release`/`Refresh`/masked `AdminPasscodeBox` + `Admin Takeover`, tự xóa trắng passcode ngay khi submit/lỗi/đóng Flyout/disconnect/disable/unload, `0` plaintext lưu trữ).
   - Giữ nguyên badge hiện hữu trên `PolyScopeXHeaderBar`; gating fail-closed UI trên `PolyScopeXFooterBar` (giữ `■ STOP` & `Stop Homing` luôn bật), `ModeRoleDrawerView`, `MoveSidebarView` (giữ `PANIC` luôn bật); đồng bộ `SdkVersionDisplay = "v0.1.6"` và live `Authority: LEASE_SCOPED_ROLE` trong `CobotBackendAndCapabilities.FormatSystemInfoSummary`.
   - Đóng `KABOT-IPC-CAPS-U4B-DEBT-01`: `#1` `RobotStatePopoverView.cs:99` hiển thị badge backend sống thay vì chuỗi cứng `[SIM]`; `#2` `CobotShellHost.cs:151` siết `_freshness == ConnectionFreshnessState.ConnectedFresh` (`0` tăng dòng).

## 2. Ma trận Kiểm chứng Bắt buộc
1. `TOTAL_PROD_DIFF <= 800 L`, `CobotShellHost.cs <= 350 L`, `git diff --cached --check` sạch, `0` WPF/NetMQ/MockServer/PInvoke/unsafe.
2. Build 3 target Release `/WarnAsError` (`0W/0E`): `default`, `win-x64`, `linux-x64`.
3. Non-live suite (`100% PASS`) gồm `CobotControlAuthU3bTests` (compat/strict non-auto-acquire, legacy stub, 6 `EMERGENCY_STOP`, background renew, 25 Hz PUB + compat motion cut, silent peer steal, fault-injection transport drop, cross-thread `_ioLock` probe, non-blocking `Disconnect` dưới RPC treo, headless Avalonia `HeaderBar` + `ControlMastershipPopoverView` passcode hygiene + reflection `0` token/passcode, `F058 <= 250 ms`).
4. Live 3-Process E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1`) nối root `robotcontroller_daemon.exe @ 2da6f198` + `robotperception_daemon.exe @ ac0dc88b` (`compat` + `--require-mastership` `strict` + toàn bộ Live E2E hiện hữu, `LEAKED_PROCESSES = 0`).
5. **Đối xứng hai chiều `CROSS_REPO_2UI = PASS` ở `v0.1.6`:**
   - `verify_cobot_isolation_gate.ps1 -KukaRepoRoot repo-hmi-kuka`: `4/4 PASS`
   - `verify_kuka_isolation_gate.ps1 -CobotRepoRoot <cobot-wt / repo-hmi-cobot>`: `4/4 PASS`
6. `./scripts/gate_local.sh --strict`: `9/9 PASS` (`4/4 + 43/43 + 8/8`).
7. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): `2/2 VERDICT: READY`, rồi local commit + `--no-ff` merge + hậu kiểm trực tiếp trên root `repo-hmi-cobot main` + cập nhật checkpoint/`CURRENT_STATE.md`/`DEBT.md`/`shared_status/`.
