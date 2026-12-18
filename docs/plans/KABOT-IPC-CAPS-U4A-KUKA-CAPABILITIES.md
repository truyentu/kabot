# Plan — `KABOT-IPC-CAPS-U4A-KUKA-CAPABILITIES` (`R2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Approved Scope Fence 2026-12-14: `D1-A`, `D2-A`, `D3-A`, `D4`; merged `--no-ff` vào `repo-hmi-kuka main @ a7fea4ac`, feature `05324fb3`, `TREE_EQUAL = True`)
- **Last updated:** 2026-12-14
- **Risk Tier:** `R2` (HMI consumer SDK upgrade, `ipc/1.2` capability consumption, backend identity decoupling, thuần `repo-hmi-kuka`)
- **Base / Worktree / Branch:** `repo-hmi-kuka main @ d0fac6d5` -> `debug_output/KABOT-IPC-CAPS-U4A/kuka-wt` (`r2/kabot-ipc-caps-u4a-kuka-capabilities`)

## 1. Mục tiêu & Quyết định đã chốt

1. **HMI SDK `v0.1.5` (`ADR-012` 4-core, `0`-Avalonia):**
   - Thay 4 file `.0.1.4.nupkg` bằng 4 file lõi `.0.1.5.nupkg` từ `debug_output/KABOT-IPC-CAPS-U3/nupkg_015_main/` (đã duyệt tường minh tại `D4`) và cập nhật `SDK_FEED_SHA256.txt`, `RobotHmi.Kuka.App.csproj`, `RobotHmi.Kuka.Tests.csproj`, `scripts/verify_kuka_isolation_gate.ps1`.
   - Đóng `AV3D-SDK-U3B-DEBT-01` (`D3-A`): assert `new Version(0, 1, 5, 0)`, `-LiteralPath` + `$seenPkgs.SetEquals(...)`, và outer `try/catch` quanh `RunStaAsync`.
2. **`ipc/1.2` & Backend Identity trung thực (`D1-A`):**
   - `GenericDaemonIpcAdapter` thương lượng `IpcCodec.SchemaV12` (tương thích ngược fail-closed với `ipc/1.1` / `ipc/1.0`), gỡ bỏ hoàn toàn `_detectedCia402Hw` khỏi `Wave8.Cia402Armed/Cia402FaultLatched`.
   - Đọc 4 trường phẳng từ `StatusSnapshotDto` (`backend_kind`, `driver_family`, `execution_model`, `hardware_validated`) và `ControllerCapabilitiesDto.Backend`:
     - `SIMULATED` (`hardware_validated=false`) -> `[SIM]` (ngay cả khi `STEP_CIA402_DRIVE_STATE` bật `Wave8.Cia402Armed=true`).
     - `ETHERCAT_CIA402` -> `[UNVALIDATED — CiA-402]` khi `hardware_validated=false`; chỉ `[HW — CiA-402]` khi `hardware_validated=true`.
     - `SMC606_STREAM` -> `[UNVALIDATED — SMC606]` khi `hardware_validated=false`; chỉ `[HW — SMC606]` khi `hardware_validated=true`.
     - Mâu thuẫn (`SIMULATED && hardware_validated=true`, `SMC606_STREAM && CYCLIC_SETPOINT`, `SIMULATED/ETHERCAT_CIA402 && SEGMENT_STREAM`, mismatch driver/backend) -> fail-closed `[UNKNOWN]` / reject `STATUS`.
     - Legacy daemon `ipc/1.1`/`1.0` không có 4 trường backend -> fallback fail-closed `[SIM]` (`hardware_validated=false`).
   - Phản chiếu trung thực trên `StatusPayload`, `HmiSessionContext`, `HmiSimRuntimeClient`, `HmiSimOpTranslator` (`SYNC` + refresh `GetControllerCapabilities` sau `SELECT_ROBOT_MODEL`), `LinkStatusText`, và `PopupDetails["identity"]`.
3. **Dynamic TechPacks & đóng `B24-DEBT-03 #3` (`D2-A`):**
   - Gỡ đăng ký tĩnh `DefaultIpcV11Capabilities` trong constructor `HmiShellViewModel` (`LoadedTechPacks.Count == 0` khi offline/`ipc/1.0`).
   - `KukaShellHost` quản lý đăng ký/thu hồi động TechPacks và routes (kèm `DynamicShellRouteRegistry` nội bộ mặc định + `_activePackRoutes` guard trong `NavigateTo`):
     - `ipc/1.2`: dẫn xuất 100% từ `ControllerCapabilitiesDto.Process` (`BoundedAutonomy` -> `Vision6D` & `BeadQa`; `ArcWelding && StagedWeldJob` -> `CadMultiSeam`).
     - Legacy `ipc/1.1` (`caps == null`): fallback có kiểm soát sau khi `HELLO` xác nhận `ipc/1.1`.
     - Disconnect / mất capability: thu hồi sạch `LoadedTechPacks`, `ActiveControllerCapabilities = null`, vô hiệu hóa route cũ.

## 2. Scope OUT & Bất biến
- `0` sửa 8 sibling repos, `ADR-001..013`, 9 file niêm phong, `SafetyShield`, `RtCycle`, `abi_rt_v1.h`, `Robot_controller`.
- `0` Avalonia / NetMQ / `unsafe` / P/Invoke; `0` xóa file mã nguồn (giữ `EngineeringMeshResolver.cs`); `0` push remote.
- Giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`.

## 3. Kiểm chứng bắt buộc
1. `dotnet build RobotHmi.Kuka.sln -c Release -p:TreatWarningsAsErrors=true` (`0W/0E`).
2. Toàn bộ unit tests + `KukaCapabilitiesU4aTests` `100% PASS`.
3. `scripts/verify_kuka_isolation_gate.ps1` `4/4 PASS` (`KUKA_ISOLATED_PASS; CROSS_REPO_2UI=DEFER_TO_U4B_COBOT`).
4. Live 3-Process E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1`) nối root `robotcontroller_daemon.exe` (`9ce0b179`) + `robotperception_daemon.exe` (`ac0dc88b`) `100% PASS` (`F058 <= 250 ms`, `OWN_LIVE_PROCS=0`).
5. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) `2/2 VERDICT: READY`, re-verify, local commit + `--no-ff` merge vào root `repo-hmi-kuka main`, và `./scripts/gate_local.sh --strict` `9/9 PASS`.
