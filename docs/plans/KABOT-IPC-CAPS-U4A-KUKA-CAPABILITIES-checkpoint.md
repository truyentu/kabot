# Checkpoint — `KABOT-IPC-CAPS-U4A-KUKA-CAPABILITIES` (`R2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Windows/MSVC & .NET 8 Release simulation; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`)
- **Date:** 2026-12-14
- **Risk Tier:** `R2` (KUKA HMI SDK `v0.1.5` upgrade, `ipc/1.2` capability consumption, decoupled backend identity honesty, thuần `repo-hmi-kuka`)
- **Approved Decisions:** `D1-A` (fail-closed honesty badge `SIMULATED -> [SIM]`, `ETHERCAT_CIA402 -> [UNVALIDATED — CiA-402]`/`[HW — CiA-402]`, `SMC606_STREAM -> [UNVALIDATED — SMC606]`/`[HW — SMC606]`, bỏ hoàn toàn `_detectedCia402Hw`), `D2-A` (đóng `B24-DEBT-03 #3`: offline/`ipc/1.0` -> `0` TechPacks; `ipc/1.2` -> dẫn xuất 100% từ `ControllerCapabilitiesDto.Process`; legacy `ipc/1.1` fallback có kiểm soát sau `HELLO`), `D3-A` (đóng trọn `3/3` `AV3D-SDK-U3B-DEBT-01`), `D4` (thay 4 `.0.1.4.nupkg` bằng 4 lõi `.0.1.5.nupkg` `0`-Avalonia + local commit + `--no-ff` merge + cập nhật `shared_status`, `0` xóa mã nguồn, `0` push remote).
- **Target Repo / Commits:**
  - Base: `repo-hmi-kuka main @ d0fac6d5d89a5dcd55925d106c655f3af95ea0d6` (`d0fac6d5`)
  - Worktree / Branch: `debug_output/KABOT-IPC-CAPS-U4A/kuka-wt` (`r2/kabot-ipc-caps-u4a-kuka-capabilities`)
  - Feature commit: `05324fb3b11618e4f0ce4aa903260a916f4102a8` (`05324fb3`, parent `d0fac6d5`, tree `c7ab4b9f57ade99d9245ba483858ea6c27db6ede`, `WT_POST_DIRTY=0`)
  - Root `--no-ff` merge commit: `a7fea4aca6b59016dbdacd773b4481ac5483efdf` (`a7fea4ac`, parents `d0fac6d5` + `05324fb3`, tree `c7ab4b9f57ade99d9245ba483858ea6c27db6ede`, **`TREE_EQUAL = True`**, **`ROOT_POST_DIRTY = 0`**)

---

## 1. Phạm vi & Thay đổi (`29` file đúng Scope Fence, Product diff `741 L < 800 L`, `src/` `702 L`)

| Nhóm / File (`repo-hmi-kuka`) | Vai trò | Tóm tắt |
|---|---|---|
| `local-sdk-feed/RobotHmi.{Abstractions,MockServer,Protocol,Scene3D.Core}.0.1.5.nupkg` & `SDK_FEED_SHA256.txt` | Thay 4 `.0.1.4.nupkg` (đã duyệt `D4`) | Ghim chính xác 4/4 gói lõi SDK `v0.1.5` từ `debug_output/KABOT-IPC-CAPS-U3/nupkg_015_main/`, `0` Avalonia (`ADR-012`) |
| `src/RobotHmi.Kuka.App/RobotHmi.Kuka.App.csproj`, `tests/RobotHmi.Kuka.Tests/RobotHmi.Kuka.Tests.csproj`, `scripts/verify_kuka_isolation_gate.ps1` | Upgrade `0.1.4 -> 0.1.5` + `D3-A` | Đóng `AV3D-SDK-U3B-DEBT-01 #2` (`-LiteralPath` + `$seenPkgs.SetEquals(...)` & `$cobotSeen.SetEquals(...)`), thêm `KukaCapabilitiesU4aTests` vào Gate 4 |
| `src/RobotHmi.Kuka.Contracts/Messages/Payloads.cs` | Modified (`+12`) | Thêm 4 thuộc tính JSON tùy chọn trên `StatusPayload`: `backend_kind`, `driver_family`, `execution_model`, `hardware_validated` |
| `src/RobotHmi.Kuka.App/Hmi/Foundation/KukaBackendAndAxisProjection.cs` | Modified (`+92/-18`) | Thêm `SMC606_STREAM`, `FormatBackendBadge(kind, hardwareValidated)` fail-closed (`[UNVALIDATED — CiA-402]` / `[UNVALIDATED — SMC606]` / `[UNKNOWN]`), `IsAllowedStatusBackend` 3 tham số chặn `ipc/1.2+` thiếu 4 trường & reset `out hardwareValidated=false` khi fail |
| `src/RobotHmi.Kuka.App/Hmi/Foundation/HmiSessionContext.cs` | Modified (`+51/-11`) | Theo dõi `DriverFamily`/`ExecutionModel`/`HardwareValidated`, đăng ký `GenericDaemonIpcAdapter.Disconnected` (gỡ trong `Dispose`), xóa `Status=null`, gate `Quality`/`BackendDisplayBadge`/`RefreshQuality` theo `ad.IsConnected` |
| `src/RobotHmi.Kuka.App/Hmi/Foundation/HmiSimRuntimeClient.cs` | Modified (`+18/-4`) | Từ chối fail-closed `"backend_kind": ""` & kiểm `TryValidateOptionalBackendTuple` trên `HMI_SIM SYNC` |
| `src/RobotHmi.Kuka.App/Hmi/Bridge/GenericDaemonIpcAdapter.cs` | Modified (`+178/-35`) | Gỡ bỏ hoàn toàn `_detectedCia402Hw`, thương lượng `ipc/1.2` (giữ `ipc/1.1` cho `IHmiIpcTransport` không triển khai `ISchemaNegotiableIpcTransport`), `_sessionEpoch` chống TOCTOU, fail-closed `JOG_STOP` + ngắt phiên ngay khi `STATUS` lỗi/bán phần/mâu thuẫn `HELLO_ACK`, `SubPumpLoopAsync` tự thoát khi `snap.Status == null`, `GetIoStateAsync().SimulationOnly = !hwVal \|\| sim`, `GetCapabilitySnapshot`/`GetSyncBackendSnapshot` nguyên tử |
| `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.cs` | Modified (`+11/-1`) | Phát 3 trường backend mới trên `SYNC` từ snapshot nguyên tử; refresh `RefreshControllerCapabilitiesIo()` sau `SELECT_ROBOT_MODEL` |
| `src/RobotHmi.Kuka.App/Hmi/TechPacks/KukaShellHostAndTechPacks.cs` | Modified (`+148/-40`) | Đóng `B24-DEBT-03 #3`: `DeriveTechPackCapabilities`, `SyncTechPacksFromCapabilities`, `DynamicShellRouteRegistry`, `CapturingRouteRegistry` chống chiếm route ngoại, `RegisterPackRoutesAtomicLocked` rollback nguyên tử, `_hostSync` + `_tickGen` chống tick cũ sau F058, `CadMultiSeamTechPack.ResetForUnload()` |
| `src/RobotHmi.Kuka.App/Hmi/Shell/HmiShellViewModel{.cs,.Presentation.cs,.Routing.cs}` | Modified (`+66/-11`) | Gỡ đăng ký tĩnh `DefaultIpcV11Capabilities` trong ctor, gọi `SyncDynamicCapabilitiesFromAdapter()` dưới `_refreshGate`, dọn `CadMultiSeamPack` & `cad:workpiece` khi unload, cập nhật `LinkStatusText` (`[SIM] · ipc/1.2`) & `PopupDetails["identity"]` |
| `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaCapabilitiesU4aTests.cs` (NEW, `840 L`) + cập nhật có chủ đích 6 file test (`KukaCleanCutContractTests`, `KukaSdk012UpgradeTests`, `KukaSdk013UpgradeTests`, `KukaFoundationAndAdapterTests`, `Kuka3DAndTechPacksTests`, `KukaThreeProcessLiveE2eTests`) | Tests | Phủ toàn diện `D1-A`/`D2-A`/`D3-A`, 4 mode wire fault + `JOG_STOP`, `SuddenDisconnect` + reconnect, `SimulationOnly=true`, external registry + `_tickGen`, `5dof_e1` model refresh, và Live C++ daemon `9ce0b179` (`F058 <= 250 ms`) |

- **Hygiene & Scope OUT:** `DIFF_CHECK_RC = 0`, `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..013` / `Robot_controller` / `SafetyShield` / `RtCycle`; `0` xóa mã nguồn (giữ `EngineeringMeshResolver.cs`); `0` Avalonia / `0` NetMQ / `0` push remote.

---

## 2. Dual Independent Read-Only Review (`AGENTS.md §12`)

- **Round 1:** `brand-spec-reviewer` (`5e65d3de`: `READY`, `0/0/4`) & `brand-code-reviewer` (`eea6f92c`: `NOT_READY`, `0/5/5` — `MAJOR-1` wire `STATUS` malformed/partial fail-closed; `MAJOR-2` `_sessionEpoch` TOCTOU & `SubPumpLoopAsync` leak; `MAJOR-3` `HmiSessionContext` mid-session disconnect propagation; `MAJOR-4` `GetIoStateAsync().SimulationOnly`; `MAJOR-5` `KukaShellHost` external registry / atomic register / `_tickGen` / `CadMultiSeamPack` unload). Đã đóng trọn vẹn 100% `MAJOR-1..5` + mọi `MINOR` trong scope và tái kiểm chứng toàn phần (`task-906`).
- **Round 2 (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`5e65d3de`): **`0 BLOCKER / 0 MAJOR / 2 deferred out-of-scope MINOR / 2 NOTE` -> `VERDICT: READY`**
  - `brand-code-reviewer` (`eea6f92c`): **`0 BLOCKER / 0 MAJOR / 3 optional defense-in-depth MINOR / 1 NOTE` -> `VERDICT: READY`**
  - 2 `MINOR` giao diện ngoài Scope Fence (`StatusPopoverViewModel.cs`, `KukaTwinObserverView.cs:149`) + 3 `MINOR-R2-1..3` defense-in-depth được ghi nhận minh bạch tại `KABOT-IPC-CAPS-U4A-DEBT-01` trong `DEBT.md`.

---

## 3. Bằng chứng Kiểm chứng Hậu Hợp nhất (Root `repo-hmi-kuka main @ a7fea4ac`)

| Hạng mục | Kết quả | Chi tiết |
|---|---|---|
| Worktree (`task-906`) & Root (`task-930`) `dotnet build RobotHmi.Kuka.sln` (`Release /WarnAsError`) | **PASS (`0W/0E`)** | Đủ 3/3 project (`Contracts`, `App`, `Tests`) |
| Worktree & Root KUKA Unit Tests (`Category!=Live3ProcessE2E`) | **1058/1058 PASS** | `0` failed, `0` skipped |
| Worktree (`task-906`) & Root (`task-930`) Live 3-Process E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1`, nối root `9ce0b179` + `ac0dc88b`) | **8/8 PASS** | `[KUKA_U4A_LIVE_PASS] schema=ipc/1.2 f058_kill_ms=28.77`, `[B24_3PROC_E2E_PASS] f058_kill_ms=29.24`, `0.000E+000 mm` FK parity, `f058=28.77..86.67 ms <= 250 ms`, `LEAKED_PROCESSES=0` |
| Worktree & Root `scripts/verify_kuka_isolation_gate.ps1` | **4/4 PASS** | `[PRECHECK] 4/4 v0.1.5 SHA-256 0-Avalonia`, `[GATE 1] 1058/1058 + --sta-smoke`, `[GATE 2] PASS`, `[GATE 3] KUKA_ISOLATED_PASS; CROSS_REPO_2UI=DEFER_SIBLING_NOT_SUPPLIED`, `[GATE 4] 75/75`, `OWN_LIVE_PROCS=0` |
| Pre-Commit (`task-920`) & Post-Merge (`task-935`) `./scripts/gate_local.sh --strict` (`High`) | **PASS (`9/9`)** | Protected checksums `9/9 PASS`; `4/4 [0.11 s] + 43/43 [27.13 s] + 8/8 [3.03 s]` |

---

## 4. Giới hạn Bảo lưu & Next Task

- **Bảo lưu:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`, tách 4 mốc thời gian (`60/100/250/250 ms`), `CROSS_REPO_2UI=DEFER_TO_U4B_COBOT` cho tới khi `repo-hmi-cobot` nâng lên SDK `v0.1.5`.
- **Next Task:** `KABOT-IPC-CAPS-U4B-COBOT-CAPABILITIES` (`R2`, thuần `repo-hmi-cobot @ 2a703242`) — nâng Cobot PolyScope X lên 5 gói HMI SDK `v0.1.5` (`debug_output/KABOT-IPC-CAPS-U3/nupkg_015_main/`), thương lượng `ipc/1.2`, dùng `ControllerCapabilities` động + 4 trường backend identity trên `STATUS`, và chốt lại `CROSS_REPO_2UI = PASS` (`4-core v0.1.5 SHA-256 KUKA==Cobot`).
