# Kế hoạch Triển khai — `KABOT-CONTROL-AUTH-U3A` (KUKA HMI SDK `v0.1.6` & Exclusive Control Mastership Lease `ICD-07`)

- **Task ID:** `KABOT-CONTROL-AUTH-U3A`
- **Risk Tier:** `R2` (thuần `repo-hmi-kuka`; True Product Diff `<= 800 L`; bắt buộc Dual Independent Read-Only Review `2/2 VERDICT: READY`)
- **Date:** `2026-12-14`
- **Owner-Approved Decisions:**
  - `D1-A`: Định danh `HMI_KUKA` (`kuka-hmi-<8hex>`) chỉ khi transport là TCP thật hoặc `IIdentityAwareIpcTransport`; `ConnectAsync()` không auto-acquire; gia hạn nền không chặn trong `SubPumpLoopAsync` (`<= TTL / 3`, timeout `<= _pollTimeoutMs`, không cản `F058 <= 250 ms`); `evt-auth-*` PUB và lỗi `CONTROL_AUTHORITY_DENIED` lập tức cắt enable/deadman/jog cục bộ & đồng bộ UI; `Disconnect()` chủ động gửi best-effort `ReleaseControlMastership` (`<= 150 ms`); `SuddenDisconnect`/`ForceDisconnectFast` cắt tức thì `<= 250 ms` với `0` RPC chặn.
  - `D2-A`: Giữ nguyên `LinkStatusText` (`"[SIM] · ipc/1.2"`); thêm pill Mastership trên `TopbarView` (bấm mở popover `identity`); bổ sung panel `IsIdentity` trong `StatusPopoversView` + `StatusPopoverViewModel` (hiển thị trung thực Backend/Protocol/Morphology/Authority & đóng kèm `KABOT-IPC-CAPS-U4A-DEBT-01 #1`, kèm `Acquire` / `Release` / `Refresh` / `Admin Takeover` dùng `PasswordBox` xóa trắng tức thì trong `finally`, không giữ plaintext trong VM/log); đóng kèm `KABOT-IPC-CAPS-U4A-DEBT-01 #3/#4` (~4 L trong `GenericDaemonIpcAdapter.cs`); khóa fail-closed UI/mutator (`CanEngageDeadman`, `CanJog`, `CanStartT1`, `CanHoldStartT1`, `RunAutCommand`, `StatusPopoverViewModel.CanEdit`, `GetIoStateAsync().WritePermitted`, `RightRailSubHeader = "MASTERSHIP LOCK"`) trong khi giữ **6 lệnh `EMERGENCY_STOP` & `STOP`/`JOG_STOP` luôn mở 100%**.
  - `D3-A`: Phê duyệt đích danh thay 4 gói `local-sdk-feed/RobotHmi.{Abstractions,MockServer,Protocol,Scene3D.Core}.0.1.5.nupkg` bằng 4 bản `0.1.6.nupkg` từ `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/` (`0` Avalonia, `0` xóa file nguồn); sau khi đạt Dual Review `2/2 READY` & kiểm chứng PASS: local commit trên `r2/kabot-control-auth-u3a-kuka-mastership`, `--no-ff` merge vào root `repo-hmi-kuka main`, hậu kiểm trực tiếp trên root, cập nhật checkpoint/`CURRENT_STATE.md`/`DEBT.md`/`shared_status/` (`0` push remote).

---

## 1. Worktree & Baseline

- **Base:** `repo-hmi-kuka main @ a7fea4ac`
- **Worktree:** `debug_output/KABOT-CONTROL-AUTH-U3A/kuka-wt`
- **Branch:** `r2/kabot-control-auth-u3a-kuka-mastership`
- **Root C++ Daemon cho Live E2E:** `repo-controller-app/build/Release/robotcontroller_daemon.exe` (`main @ 2da6f198`, R3 Sim Signed-Off)
- **Root Perception Daemon cho Live 3-Process E2E:** `repo-perception-ai/build/Release/robotperception_daemon.exe` (`main @ ac0dc88b`)

---

## 2. Kiến trúc & Files Allowed

1. **SDK Feed & Isolation Gate (`v0.1.5 -> v0.1.6`, 4 core packages, `0` Avalonia):**
   - Replace 4 `.0.1.5.nupkg` -> 4 `.0.1.6.nupkg` trong `local-sdk-feed/` + cập nhật `local-sdk-feed/SDK_FEED_SHA256.txt`
   - `src/RobotHmi.Kuka.App/RobotHmi.Kuka.App.csproj` & `tests/RobotHmi.Kuka.Tests/RobotHmi.Kuka.Tests.csproj`
   - `scripts/verify_kuka_isolation_gate.ps1` (nâng `0.1.6` + thêm `KukaControlAuthU3aTests` vào Gate 4)
2. **Bridge & Session (`D1-A`, đóng `U4A-DEBT-01 #3/#4`):**
   - **NEW** `src/RobotHmi.Kuka.App/Hmi/Bridge/KukaMastershipCoordinator.cs`:
     - `KukaControlAuthoritySnapshot` (immutable, **không chứa `LeaseToken`**)
     - Sinh `ClientId` (`kuka-hmi-<8hex>`), kiểm bằng `ControlAuthorityCodec.IsSafeClientId`
     - `AcquireIo` / `ForceTakeoverIo` (không lưu passcode) / `ReleaseIo` / `RefreshAuthorityStateIo`
     - `TryBackgroundRenewIo` (ngưỡng `<= TTL/3`, timeout kẹp `<= _pollTimeoutMs`)
     - `ReconcileCapabilitiesOrStatus` & `OnAuthorityPubEventIo` & `OnWireAuthorityDenied` -> phát `AuthorityChanged` & trả cờ cắt local enable/deadman/jog ngay khi mất lease
   - `src/RobotHmi.Kuka.App/Hmi/Bridge/GenericDaemonIpcAdapter.cs`:
     - Theo dõi `_supportsClientIdentity` (`true` ở ctor TCP hoặc `transport is IIdentityAwareIpcTransport`)
     - Tích hợp `KukaMastershipCoordinator` vào `ConnectAsync` (0 auto-acquire), `SubPumpLoopAsync` (`evt-auth-*` + gia hạn nền không chặn + `U4A-DEBT-01 #4`), `PollAndEvaluateIo` (`U4A-DEBT-01 #3`), `Disconnect` (best-effort release `<= 150 ms`), `ForceDisconnectFast` (`0` RPC chặn, `F058 <= 250 ms`), `GetIoStateAsync().WritePermitted`, `SetIoOutputAsync`, `BackwardStepAsync`
   - `src/RobotHmi.Kuka.App/Hmi/Foundation/HmiSessionContext.cs`:
     - Nối `AuthorityChanged` & cung cấp `ControlAuthority` snapshot cho toàn Shell
3. **UI Topbar & Identity Popover (`D2-A`, đóng `U4A-DEBT-01 #1`):**
   - `src/RobotHmi.Kuka.App/Hmi/Shell/StatusPopoverViewModel.cs` + `StatusPopoversView.xaml` + `StatusPopoversView.xaml.cs`:
     - Panel `IsIdentity` hiển thị trung thực Backend/Protocol/Morphology/Authority & Mastership state + nút `Acquire` / `Release` / `Refresh` / `Admin Takeover` (`PasswordBox` xóa trắng trong `finally`)
     - Khóa `CanEdit` (Overrides) khi `!CanDispatchMutators`
   - `src/RobotHmi.Kuka.App/Hmi/Shell/{HmiShellViewModel.cs,HmiShellViewModel.Presentation.cs,HmiShellViewModel.Routing.cs,TopbarView.xaml}`:
     - Giữ nguyên `LinkStatusText` (`[SIM] · ipc/1.2`); thêm pill Mastership trên `TopbarView` (bấm mở `"identity"`)
     - Khóa fail-closed `CanEngageDeadman`, `CanJog`, `CanStartT1`, `CanHoldStartT1`, `RunAutCommand` (`RightRailSubHeader = "MASTERSHIP LOCK"`) khi `!CanDispatchMutators`, giữ `STOP` / `JOG_STOP` / 6 `EMERGENCY_STOP` luôn mở 100%
     - Đồng bộ `FormatIdentityPopupDetails()`
4. **Tests:**
   - Cập nhật `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaSdk013UpgradeTests.cs` (`0.1.5 -> 0.1.6`)
   - **NEW** `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaControlAuthU3aTests.cs` (Unit + InMemory/TCP MockServer + Contention + 6 `EMERGENCY_STOP` immunity + Admin Takeover + F058 `<= 250 ms` + WPF STA UI + Live C++ daemon `2da6f198` compat & `--require-mastership` strict)

---

## 3. Scope OUT & Bất biến

- `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..013` / `SafetyShield` / `RtCycle` / `abi_rt_v1.h` / `Robot_controller`.
- `0` Avalonia / `0` NetMQ / `0` PInvoke / `0` unsafe / `0` MockServer trong `RobotHmi.Kuka.App`.
- `0` xóa file nguồn (`EngineeringMeshResolver.cs` giữ nguyên); chỉ thay 4 gói `.0.1.5.nupkg -> .0.1.6.nupkg` theo duyệt `D3-A`.
- Giữ `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`, `CROSS_REPO_2UI=DEFER_SIBLING_NOT_SUPPLIED` cho tới `U3B`.

---

## 4. Ma trận Kiểm chứng

1. `dotnet build RobotHmi.Kuka.sln -c Release /WarnAsError` -> `0W/0E`.
2. `dotnet test RobotHmi.Kuka.sln -c Release --no-build --filter "Category!=Live3ProcessE2E"` -> 100% PASS.
3. Live E2E nối trực tiếp root `robotcontroller_daemon.exe @ 2da6f198` & `robotperception_daemon.exe @ ac0dc88b` (`ROBOTHMI_E2E_REQUIRE_LIVE=1`): `KukaThreeProcessLiveE2eTests`, `KukaCapabilitiesU4aTests`, `KukaControlAuthU3aTests` (cả compat lẫn `--require-mastership` strict) -> 100% PASS, `F058 <= 250 ms`, `LEAKED_PROCESSES = 0`.
4. `scripts/verify_kuka_isolation_gate.ps1` -> `4/4 PASS` (`0` Avalonia, `0` leak, isolated `%TEMP%` build+test PASS).
5. `./scripts/gate_local.sh --strict` (Git Bash, ưu tiên `High`) -> `PASS (9/9)`.
6. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) -> `2/2 VERDICT: READY`.
7. Sau `--no-ff` merge vào root `repo-hmi-kuka main`: tái kiểm chứng đầy đủ trực tiếp trên root & xác nhận `9/9 dirty = 0`, `0` tiến trình rò rỉ.
