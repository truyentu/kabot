# Checkpoint — `KABOT-CONTROL-AUTH-U3A` (`R2`, thuần `repo-hmi-kuka`)

- **Task ID:** `KABOT-CONTROL-AUTH-U3A`
- **Risk Tier:** `R2` (HMI client SDK consumer + ICD-07 Exclusive Control Mastership Lease integration; `0` sửa `SafetyShield`, `RtCycle`, `abi_rt_v1.h`, 9 file niêm phong, `ADR-001..013`, 8 sibling code repos)
- **Date:** 2026-12-14
- **Approved Design Decisions:** `D1-A`, `D2-A`, `D3-A`
- **Target Repo / Branch / Commits:**
  - Feature branch: `r2/kabot-control-auth-u3a-kuka-mastership` (worktree `debug_output/KABOT-CONTROL-AUTH-U3A/kuka-wt` từ `a7fea4ac`)
  - Feature commit: `4a7f97fedd38c074beffdf4c7f30b5250ab1a84e` (`4a7f97fe`, `FEATURE_DIRTY = 0`)
  - Root `--no-ff` merge commit: `bba1ff702f719bad6ce313a607ec8e1c935eec6a` (`bba1ff70` trên `repo-hmi-kuka main`)
  - Parents: `a7fea4aca6b59016dbdacd773b4481ac5483efdf` + `4a7f97fedd38c074beffdf4c7f30b5250ab1a84e`
  - Tree integrity: `TREE_EQUAL = True` (`tree = e320649c2ce8e579fcdfafa5779180ada260b97f`), `ROOT_POST_DIRTY = 0`, `0` push remote

## 1. Phạm vi & Ngân sách Diff
- **True Product Diff (`src/` + `scripts/` + `local-sdk-feed/SDK_FEED_SHA256.txt`):** **`789 L <= 800 L`** (`594` dòng tracked + `195` dòng `KukaMastershipCoordinator.cs`), `git diff --cached --check` sạch (`0` lỗi).
- **Local SDK Feed (`v0.1.5 -> v0.1.6`, 4 gói lõi, `0` Avalonia theo `ADR-012`):** thay thế đúng 4 `.0.1.5.nupkg` bằng 4 `.0.1.6.nupkg` từ `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/` và xác minh 4/4 SHA-256 trong `local-sdk-feed/SDK_FEED_SHA256.txt`:
  - `RobotHmi.Abstractions.0.1.6.nupkg` (`24A7F9A7F277835DD13EF24E3FC37F35FB32DF7353DBB57EF045940A07267D8F`)
  - `RobotHmi.MockServer.0.1.6.nupkg` (`7D4FE1C00ACA1C6621295AA9F9B1504FDAAC6901FB852EEFDEB98081F9BA61B7`)
  - `RobotHmi.Protocol.0.1.6.nupkg` (`9F09381074AF035AE1FBAC13BC95DD66884227F2FD1593ACA4D3D062A5AE725B`)
  - `RobotHmi.Scene3D.Core.0.1.6.nupkg` (`5A5C52439C2C03FA31B258BFB730864782418F87C6699439E60E31EA11D93EA9`)
- **Files thay đổi (28 files, `0` source deletions):**
  - Feed/Build/Gate: `local-sdk-feed/{*.0.1.5.nupkg -> *.0.1.6.nupkg, SDK_FEED_SHA256.txt}`, `scripts/verify_kuka_isolation_gate.ps1`, `src/RobotHmi.Kuka.App/RobotHmi.Kuka.App.csproj`, `tests/RobotHmi.Kuka.Tests/RobotHmi.Kuka.Tests.csproj`
  - Bridge & Coordinator (`D1-A`): `src/RobotHmi.Kuka.App/Hmi/Bridge/{KukaMastershipCoordinator.cs, GenericDaemonIpcAdapter.cs, HmiSimOpTranslator.cs, HmiSimOpTranslator.Extended.cs}`
  - Session & Shell UI (`D2-A` + đóng `KABOT-IPC-CAPS-U4A-DEBT-01 #1/#3/#4`): `src/RobotHmi.Kuka.App/Hmi/Foundation/HmiSessionContext.cs`, `src/RobotHmi.Kuka.App/Hmi/Shell/{HmiShellViewModel.cs, HmiShellViewModel.Presentation.cs, HmiShellViewModel.Routing.cs, StatusPopoverViewModel.cs, StatusPopoversView.xaml, StatusPopoversView.xaml.cs, TopbarView.xaml}`
  - Tests: `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/{KukaControlAuthU3aTests.cs, KukaCleanCutContractTests.cs, KukaSdk012UpgradeTests.cs, KukaSdk013UpgradeTests.cs}`

## 2. Những điểm kỹ thuật trọng yếu đã triển khai
1. **`KukaMastershipCoordinator.cs` (`195 L`, `D1-A`):**
   - Snapshot bất biến, không chứa token (`KukaControlAuthoritySnapshot` — đã kiểm reflection `0` property `Token`/`Passcode`).
   - Danh tính `HMI_KUKA` (`kuka-hmi-<8hex>`, cho phép truyền `clientId`) chỉ kích hoạt trên transport TCP thật hoặc `IIdentityAwareIpcTransport`; stub `IHmiIpcTransport` cũ tiếp tục kết nối và fail-closed `IDENTITY_TRANSPORT_UNSUPPORTED` khi acquire.
   - `ConnectAsync()` **không bao giờ tự động acquire**; gia hạn nền trong `SubPumpLoopAsync` chu kỳ `Math.Clamp(TTL / 3, 80, 3000) ms` không chặn `F058 <= 250 ms`.
   - Khóa lá `_sync` kèm `_epoch` đơn điệu (`OnConnectedLocked`, `OnDisconnectedLocked`, `CommitIfEpoch`) triệt tiêu TOCTOU với `Disconnect`/`Dispose`.
2. **`GenericDaemonIpcAdapter.cs` + `HmiSimOpTranslator*.cs`:**
   - `PollAndEvaluateIo()` xả `DrainAuthPubEventsIo(32)` trước `PollTelemetrySnapshot` nên poll 20 Hz không nuốt `evt-auth-*` PUB.
   - Hợp nhất `IsTransportEx(Exception)` bắt đủ 6 ngoại lệ transport quanh `_mastership.RefreshStateIo` trong `DrainAuthPubEventsIo` và `RefreshRejectedMutatorErrorIo(fallback, ref disc, ref wj)` để `GetStatusAsync`, `GetIoStateAsync`, `SetIoOutputAsync`, `BackwardStepAsync` luôn fail-closed qua `ForceDisconnectFast` **ngoài `_ioLock`** thay vì ném ngoại lệ.
   - `ApplyAuthorityLossIoIfNeeded` cắt tức thời `_virtualEnable`, `_deadmanHeld`, `_jogOrBstepActive`, tăng `_contextRevision`, đánh giá lại `_bannerGuard`, và xóa `HoldToken`/`RunToken`/`StartHoldToken` **trước khi** gửi TCP `SendJogStop`.
   - Bảo toàn 100% vô điều kiện cả 6 lệnh `EMERGENCY_STOP` (`JOG_STOP`, `STOP_JOB`, `STOP_HOMING`, `WELD_ARC_STOP`, `DISARM_VLA_STREAM`, `JOG_KEEPALIVE(deadman_held=false)`) và `STOP`/`JOG_STOP`/`WELD_STOP`/`ENABLE(false)`.
   - Graceful `Disconnect()` gọi best-effort `ReleaseControlMastership(<= 150 ms)`; `SuddenDisconnect`/`ForceDisconnectFast` thực hiện `0` RPC chặn (`F058 <= 250 ms`).
3. **Topbar & Identity Popover (`D2-A`) + Đóng `KABOT-IPC-CAPS-U4A-DEBT-01 #1/#3/#4`:**
   - Giữ nguyên `LinkStatusText` (`"[SIM] · ipc/1.2"`); thêm pill Mastership trên `TopbarView` mở popover `identity`.
   - Thêm panel `IsIdentity` (`Acquire`/`Release`/`Refresh`/`Admin Takeover`) trên `StatusPopoversView` + `StatusPopoverViewModel`; `StatusPopoversView.xaml.cs` resolve đúng `StatusPopoverViewModel` từ cả child `<Border DataContext="{Binding Popovers}">` lẫn root `HmiShellViewModel`, xóa trắng `AdminPasscodeBox` ngay khi click / `finally` / `IsVisibleChanged` / chuyển slot / `IsEnabledChanged` / `Unloaded` (`0` plaintext lưu trữ trong VM/log/UI).
   - Đồng bộ `_authNoticeSig` trong `RunMastershipActionAsync` `finally` và cập nhật động dòng `Authority: LEASE_SCOPED_ROLE (mastership=true)`.
   - Đóng `#1` (`StatusPopoverViewModel` hiển thị trung thực badge/protocol/backend/capabilities), `#3` (`PollAndEvaluateIo` trả `effSnap` với `Freshness = effFresh`), `#4` (`SubPumpLoopAsync` kiểm `ct.IsCancellationRequested` trước `ForceDisconnectFast`); giữ `#2` và `#5` ngoài scope.

## 3. Dual Independent Read-Only Review (3 vòng → `2/2 VERDICT: READY`)
- **Round 1:** `brand-spec-reviewer` (`5e862c70`) `1 BLOCKER / 2 MAJOR / 2 MINOR` + `brand-code-reviewer` (`57e1af8f`) `1 BLOCKER / 5 MAJOR / 4 MINOR` → vá toàn bộ (`StatusPopoversView` DataContext & passcode hooks, `DrainAuthPubEventsIo` trước `PollTelemetrySnapshot`, compat motion cut, anti-TOCTOU `_epoch`, notification ngoài `_ioLock`, bỏ stale `LastAuthorityErrorCode`).
- **Round 2:** `brand-spec-reviewer` (`5e862c70`) **`VERDICT: READY`** (`0/0/0/1 NOTE`); `brand-code-reviewer` (`57e1af8f`) bắt thêm `1 MAJOR` (transport exception từ `RefreshStateIo` trong `DrainAuthPubEventsIo` & `RefreshRejectedMutatorErrorIo`) + `1 MINOR` (`_authNoticeSig` sync) + `1 NOTE` (cross-thread `_ioLock` probe) → vá gọn + thêm `FaultInjection_TransportDisconnectDuringAuthorityRefresh_FailClosedWithoutThrowing`.
- **Round 3 (trên cây mã cuối `789 L`):**
  - `brand-spec-reviewer` (`5e862c70-8617-4477-9f61-d9f2aaaca5f9`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NOTE read-only`).
  - `brand-code-reviewer` (`57e1af8f-31fc-472d-a7a4-1b7559125795`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NOTE`).

## 4. Bằng chứng Kiểm chứng Hậu Hợp nhất Trực tiếp trên Root `repo-hmi-kuka main @ bba1ff70`
- **Root Restore + Build Release `/WarnAsError`:** `dotnet restore --configfile NuGet.Config` + `dotnet build RobotHmi.Kuka.sln -c Release --no-restore -p:TreatWarningsAsErrors=true` → **`0 Warning(s), 0 Error(s)`**.
- **Root Full Non-Live Test Suite:** **`1068/1068 PASS`** (`0 failed, 0 skipped`, `43 s`), gồm **`10/10`** test non-live trong `KukaControlAuthU3aTests` (WPF STA `StatusPopoversView` thật, 20 Hz polling + compat motion cut, silent peer steal, fault-injection 3 ca transport drop, cross-thread `_ioLock` probe, `F058 <= 250 ms`).
- **Root Live 3-Process E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1`) nối trực tiếp Root `robotcontroller_daemon.exe @ 2da6f198` + `robotperception_daemon.exe @ ac0dc88b`:** **`6/6 PASS`** (`12.88 s`):
  - `KukaControlAuthU3aTests`: **`[KUKA_U3A_LIVE_PASS] mode=COMPAT f058_kill_ms=39.97` & `mode=STRICT f058_kill_ms=33.78`**
  - `KukaCapabilitiesU4aTests`: **`[KUKA_U4A_LIVE_PASS] schema=ipc/1.2 f058_kill_ms=38.38`**
  - `KukaFramesAndCalibBridgeU1Tests`: `fk_err_mm=0.000E+000 f058_ms=33.55`
  - `KukaThreeProcessLiveE2eTests`: `f058_kill_ms=36.28`, `LEAKED_PROCESSES=0`
  - `KukaWorkspaceAndStationBridgeU2Tests`: `fk_err_mm=0.000E+000 root4_rms_mm=0.0000 e1_deg=12.00 e2_deg=-15.00 f058_ms=34.84`
  - `KukaStudioJobUnifyTests`: PASS (`333 ms`)
- **Root KUKA Outsource Isolation Gate (`scripts/verify_kuka_isolation_gate.ps1`):** **`4/4 PASS`**
  - `PRECHECK`: `4/4` HMI SDK `v0.1.6` `.nupkg` SHA-256 verified (`0` Avalonia per `ADR-012`)
  - `GATE 1` (`ZeroCoreCheckoutGate`): isolated restore/build `0W/0E`, **`1068/1068 PASS`** (`48 s`)
  - `GATE 2` (`ZeroPathAndSourceLeakGate`): ASCII + UTF-16LE even/odd + IL Metadata P/Invoke + `0` Avalonia + src scan clean
  - `GATE 3` (`CrossUiIsolationGate`): **`KUKA_ISOLATED_PASS; CROSS_REPO_2UI=DEFER_SIBLING_NOT_SUPPLIED`** *(chờ `KABOT-CONTROL-AUTH-U3B` nâng `repo-hmi-cobot` lên `v0.1.6` để khóa đối xứng `CROSS_REPO_2UI = PASS`)*
  - `GATE 4` (`AntiFakeTelemetryGate`): **`85/85 PASS`** (`22 s`, gồm `KukaControlAuthU3aTests`)
- **Post-Merge Root `./scripts/gate_local.sh --strict` (`High` priority):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts 4/4 [0.11 s]`, `repo-core-kernel 43/43 [30.92 s]`, `repo-hardware 8/8 [3.07 s]`).
- **Root Workspace Cleanliness:** `9/9` root code repos `dirty = 0` (`repo-controller-app @ 2da6f198`, `repo-hmi @ b7d15275`, `repo-hmi-kuka @ bba1ff70`, `repo-hmi-cobot @ da4cc343`, `repo-hmi-studio @ 5c1ad9cd`, `repo-core-kernel @ 96dbb2af`, `repo-contracts @ 6be4158c`, `repo-hardware @ fb76110e`, `repo-perception-ai @ ac0dc88b`), **`LEAKED_PROCESSES = 0`**.

## 5. Giới hạn Bảo lưu & Bước Kế tiếp
- Giữ nguyên **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`.
- Đóng `#1`, `#3`, `#4` của `KABOT-IPC-CAPS-U4A-DEBT-01` (`#2` & `#5` giữ OPEN phi-chặn).
- **Next task đề xuất:** `KABOT-CONTROL-AUTH-U3B` (`R2`, thuần `repo-hmi-cobot`) — nâng `repo-hmi-cobot` lên 5 gói HMI SDK `v0.1.6`, tích hợp Exclusive Control Mastership Lease `ICD-07`, và chạy kiểm chứng đối xứng hai chiều `CROSS_REPO_2UI = PASS` ở `v0.1.6` giữa `repo-hmi-kuka @ bba1ff70` và `repo-hmi-cobot`.
