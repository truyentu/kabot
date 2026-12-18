# Checkpoint — `KABOT-CONTROL-AUTH-U3B` (`R2`, `repo-hmi-cobot`)

**Trạng thái:** `CLOSED_ON_CONSOLIDATED_MAIN` (`2026-12-14`, Windows/MSVC + .NET 8 Release; giữ `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`)
**Plan gốc:** `docs/plans/KABOT-CONTROL-AUTH-U3B.md`
**Quyết định thiết kế đã duyệt:** `D1-A`, `D2-A`, `D3-A`

---

## 1. Git Lineage & Phạm vi Hợp nhất (0 Push Remote)

- **Worktree / Nhánh:** `debug_output/KABOT-CONTROL-AUTH-U3B/cobot-wt` → `r2/kabot-control-auth-u3b-cobot-mastership`
- **Parent baseline:** `da4cc34390d6c87248ee856a9a2b1bb1e3e52802` (`repo-hmi-cobot main`, SDK `v0.1.5`)
- **Branch commit:** `b07e1927b68c5c582459275ebc2e7f7d7d11f6c1`
- **Root merge commit (`--no-ff`):** `d17c41129e18321946286019980221738f24a02a` on `repo-hmi-cobot main`
- **Tree equality:** `MERGE_TREE == BRANCH_TREE == b0aeae9baf06731d1f07d9394aa76196344604af` (`TREE_EQUAL = True`)
- **True Product Diff (`src/` + `scripts/` + `local-sdk-feed/SDK_FEED_SHA256.txt`):** **`763 L <= 800 L`** (`+644 / -119`)
  - `local-sdk-feed/SDK_FEED_SHA256.txt` (`+5/-5`), `scripts/verify_cobot_isolation_gate.ps1` (`+12/-12`), `src/RobotHmi.Cobot.App/RobotHmi.Cobot.App.csproj` (`+4/-4`)
  - `src/RobotHmi.Cobot.App/Bridge/CobotMastershipCoordinator.cs` (`+184/-0`, NEW)
  - `src/RobotHmi.Cobot.App/Bridge/CobotDaemonClient.cs` (`+210/-57`)
  - `src/RobotHmi.Cobot.App/Bridge/CobotBackendAndCapabilities.cs` (`+13/-5`)
  - `src/RobotHmi.Cobot.App/Shell/ControlMastershipPopoverView.cs` (`+137/-0`, NEW)
  - `src/RobotHmi.Cobot.App/Shell/PolyScopeXHeaderBar.cs` (`+38/-6`)
  - `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` (`+12/-6`, `255 L`)
  - `src/RobotHmi.Cobot.App/Shell/PolyScopeXFooterBar.cs` (`+10/-9`)
  - `src/RobotHmi.Cobot.App/Shell/RobotStatePopoverView.cs` (`+5/-5`)
  - `src/RobotHmi.Cobot.App/Shell/ModeRoleDrawerView.cs` (`+5/-4`)
  - `src/RobotHmi.Cobot.App/Shell/CobotShellHost.cs` (`+1/-1`, **`347 L <= 350 L`**)
  - `src/RobotHmi.Cobot.App/Move/MoveSidebarView.cs` (`+8/-5`)
- **Test files:** `RobotHmi.Cobot.Tests.csproj` (`+1/-1`), `CobotControlAuthU3bTests.cs` (`+867/-0`, NEW), `CobotCapabilitiesU4bTests.cs` (`+2/-2`), `CobotSdk013Scene3dAndFzg1Tests.cs` (`+3/-2`), `CobotSdk012UpgradeTests.cs` (`+1/-1`).
- **SDK Feed `v0.1.6` (5 `.nupkg` từ `debug_output/KABOT-CONTROL-AUTH-U2/nupkg_016_main/`, 4 gói lõi khớp SHA-256 100% với `repo-hmi-kuka @ bba1ff70`, thay đúng 5 `.0.1.5.nupkg` đã duyệt, 0 xóa mã nguồn):**
  - `24A7F9A7F277835DD13EF24E3FC37F35FB32DF7353DBB57EF045940A07267D8F  RobotHmi.Abstractions.0.1.6.nupkg`
  - `7D4FE1C00ACA1C6621295AA9F9B1504FDAAC6901FB852EEFDEB98081F9BA61B7  RobotHmi.MockServer.0.1.6.nupkg`
  - `9F09381074AF035AE1FBAC13BC95DD66884227F2FD1593ACA4D3D062A5AE725B  RobotHmi.Protocol.0.1.6.nupkg`
  - `77073F73E2A397F483653CC864129DDE6272B4C470CD62FD24FDF156AA1B3FB9  RobotHmi.Scene3D.Avalonia.0.1.6.nupkg`
  - `5A5C52439C2C03FA31B258BFB730864782418F87C6699439E60E31EA11D93EA9  RobotHmi.Scene3D.Core.0.1.6.nupkg`
- **Biên an toàn & cô lập:** `0` WPF / `0` NetMQ / `0` MockServer / `0` P/Invoke / `0` unsafe / `0` `.pdb` leak trong App; `0` sửa 8 sibling code repos, 9 file niêm phong, `ADR-001..013`, `SafetyShield`, `RtCycle`, `abi_rt_v1.h`, `Robot_controller`.

---

## 2. Tóm tắt Triển khai & Đóng Nợ

1. **`D1-A` (`CobotMastershipCoordinator` + `CobotDaemonClient`):**
   - Danh tính `HMI_COBOT` (`cobot-hmi-<8hex>`, hỗ trợ tùy chỉnh qua ctor) chỉ kích hoạt trên TCP hoặc `IIdentityAwareIpcTransport`, tương thích ngược stub `IHmiIpcTransport` (`IDENTITY_TRANSPORT_UNSUPPORTED`).
   - `Connect()` **không bao giờ** tự động acquire; tương thích cả `COMPAT_LEASE_ACTIVATED` lẫn `STRICT_MASTERSHIP_REQUIRED`.
   - Bảo toàn DAG khóa phi-chu-trình `_eventLock -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock -> _mastership._sync -> _client._capSync` và `_epoch` đơn điệu chống TOCTOU.
   - 38/38 lệnh read-only khớp 1:1 `ControlAuthorityManager.cpp:62-82`; đủ 6 lệnh `EMERGENCY_STOP` (`JOG_STOP`, `STOP_JOB`, `STOP_HOMING`, `WELD_ARC_STOP`, `DISARM_VLA_STREAM`, `JOG_KEEPALIVE(deadman_held=false)`) + `ESTOP` luôn miễn nhiễm.
   - Một `Stopwatch` dùng chung xuyên suốt `SubPumpLoop -> PollAndEvaluateIoLocked -> PollTelemetryWithWave78IoLocked -> RefreshStateIo -> TryBackgroundRenewIo` giữ chặt tổng tick dưới `_pollBudgetMs <= 155 ms << 250 ms` F058; bắt `evt-auth-*` PUB ở cả `SubPumpLoop` lẫn `PollTelemetryWithWave78IoLocked`; mọi nhánh mất quyền (release, PUB eviction, silent peer steal kể cả trên `JOG_JOINT`/`JOG_KEEPALIVE`, capability reconcile) đều cắt motion + giải phóng hoàn toàn Touch Deadman (`_deadman.OnWindowDeactivated()`) và fail-closed tức thì khi `!_client.IsConnected`.
   - `Disconnect()` gửi best-effort `ReleaseControlMastership(<= 120 ms)` chỉ khi `Monitor.TryEnter(_ioLock, 40)` thành công (bảo toàn `B25-DEBT-02 < 400 ms`).
2. **`D2-A` (PolyScope X UI & Đóng trọn `2/2` `KABOT-IPC-CAPS-U4B-DEBT-01`):**
   - `PolyScopeXHeaderBar`: giữ nguyên badge cũ, thêm `MastershipPillButton` (`AUTH: OFFLINE` / `REQ MASTER` / `COMPAT` / `MASTER` / `HELD: <KIND>` / `AUTH: LEGACY`) với `Flyout` chứa `ControlMastershipPopoverView` (`Acquire` / `Release` / `Refresh` / masked `PasswordChar='•'` `AdminPasscodeBox` + `Admin Takeover`, tự xóa trắng passcode ở đủ 6 tình huống, `0` trường plaintext, `0` thuộc tính Token/Passcode trên `CobotControlAuthoritySnapshot`).
   - Fail-closed UI gating trên `PolyScopeXFooterBar`, `RobotStatePopoverView`, `ModeRoleDrawerView`, `MoveSidebarView`, `HeaderBar.AckFaultButton`, trong khi `■ STOP`, `Stop Homing`, `PANIC` luôn vô điều kiện.
   - `CobotBackendAndCapabilities`: `SdkVersionDisplay = "v0.1.6"`, động `Authority: LEASE_SCOPED_ROLE` / `DAEMON_GLOBAL_ROLE` và dòng `Mastership:` trên System Info.
   - Đóng `2/2` **`KABOT-IPC-CAPS-U4B-DEBT-01`**: (`#1`) `RobotStatePopoverView.cs:99` hiển thị `backendBadge` sống thay cho `[SIM]` cứng; (`#2`) `CobotShellHost.cs:151` thu hẹp về `_freshness == ConnectionFreshnessState.ConnectedFresh` (`347 L <= 350 L`).

---

## 3. Dual Independent Read-Only Review (`2/2 VERDICT: READY`)

- **Round 1:** `brand-spec-reviewer` (`edbed3a7`) `READY (0/0/5 MINOR)`; `brand-code-reviewer` (`5e36ee37`) `CHANGES_REQUIRED (0/4 MAJOR/4 MINOR)` — phát hiện `MAJOR-1` (silent steal trên jog/keepalive không nhả Touch Deadman + `MoveSidebarView` hold lock), `MAJOR-2` (`FlushAuthorityChanged` drain trước `_eventLock` + 3 nhánh wire-disconnect thiếu flush), `MAJOR-3` (5 nhánh post-refresh/renew/cut thiếu kiểm `!_client.IsConnected` + `HasPendingJogStop()` trong `CutMotionIoLocked`), `MAJOR-4` (shared `Stopwatch` tránh cộng dồn `_pollBudgetMs` > F058 250 ms).
- **Round 2 (sau khi vá trọn `4/4 MAJOR` + `MINOR`, bổ sung regression tests & nén diff về `763 L`):**
  - `brand-spec-reviewer` (`edbed3a7-c705-41e4-b0e7-1c71ffb808b4`): **`VERDICT: READY`** (`0 BLOCKER, 0 MAJOR, 1 MINOR` phi-chặn về `OmniCoreMainWindow` 18 L thêm+xóa / net +6 L).
  - `brand-code-reviewer` (`5e36ee37-3aad-46d2-a7cf-8ab26752bcf7`): **`VERDICT: READY`** (`0 BLOCKER, 0 MAJOR, 0 MINOR, 2 NOTE`).

---

## 4. Bằng chứng Kiểm chứng Hậu Hợp nhất Trực tiếp trên Root `repo-hmi-cobot @ d17c4112`

| Hạng mục | Kết quả | Chi tiết đo đạc |
|---|---|---|
| **3-Target Release Build (`/WarnAsError`)** | **PASS (`0W/0E`)** | `default` (`21.15 s`), `win-x64` (`6.33 s`), `linux-x64` (`3.84 s`) |
| **Root Non-Live Test Suite** | **PASS (`186/186`)** | `0` failed, `0` skipped (`41 s`), `COBOT_U3B_F058_TIMING iterations=15 max_ms=0.88`, headless smoke `schema=ipc/1.2 backend=[SIM] hw_val=False` |
| **Root Live 3-Process E2E (`2da6f198` + `ac0dc88b`)** | **PASS (`7/7`)** | `U3B` compat+strict (`renewal=ok role_reset=OPERATOR takeover=ok f058_kill_ms=34.08`), `U4B` (`f058_kill_ms=47.28`), `B25` (`deadman_ms=1.78 f058_kill_ms=49.89`), `CI_U10` (`8/8_PASS audit_us=63.1`), `3RealRobots` (`21 STLs 0.000E+000 mm f058_ms=86.88`), `Standalone`, `StudioJob`; **`LEAKED_PROCESSES = 0`** |
| **Root Isolation Gate A (`Cobot -> KUKA`, `v0.1.6`)** | **PASS (`4/4`)** | `PRECHECK` 5/5 SHA-256, Gate 1 `186/186` (`max_ms=6.38`) + `win-x64`/`linux-x64` + smoke, Gate 2 `0` PDB/PInvoke/unsafe/WPF/NetMQ/MockServer, Gate 3 **`CROSS_REPO_2UI=PASS: 4-core v0.1.6 SHA-256 Cobot==KUKA, KUKA 0-Avalonia, Cobot 5-pkg`**, Gate 4 `69/69` (`max_ms=6.79`) |
| **Root Isolation Gate B (`KUKA -> Cobot`, `v0.1.6`)** | **PASS (`4/4`)** | `PRECHECK` 4/4 SHA-256 (`0` Avalonia), Gate 1 `1068/1068`, Gate 2 `0` leak/PInvoke/Avalonia, Gate 3 **`CROSS_REPO_2UI=PASS: 4-core v0.1.6 SHA-256 KUKA==Cobot, KUKA 0-Avalonia, Cobot 5-pkg`**, Gate 4 `85/85` |
| **Standalone `./scripts/gate_local.sh --strict`** | **PASS (`9/9`)** | `Protected checksums: 9/9 PASS`; `repo-contracts 4/4 [0.12 s]` + `repo-core-kernel 43/43 [37.55 s]` + `repo-hardware 8/8 [3.04 s]` |
| **9/9 Root Code Repos & Live Processes** | **CLEAN** | `9/9 dirty = 0`, `FINAL_OWN_LIVE_PROCS = 0` (`repo-controller-app @ 2da6f198`, `repo-hmi @ b7d15275`, `repo-hmi-kuka @ bba1ff70`, `repo-hmi-cobot @ d17c4112`, `repo-hmi-studio @ 5c1ad9cd`, `repo-core-kernel @ 96dbb2af`, `repo-contracts @ 6be4158c`, `repo-hardware @ fb76110e`, `repo-perception-ai @ ac0dc88b`) |

---

## 5. Giới hạn Bảo lưu

- Giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`.
- Toàn bộ chuỗi 4 tầng `KABOT-CONTROL-AUTH` (`U1` controller + `U2` HMI SDK `v0.1.6` + `U3A` KUKA + `U3B` Cobot) và cổng đối xứng hai chiều `CROSS_REPO_2UI = PASS` ở `v0.1.6` đã khép kín sạch trên `main`.
