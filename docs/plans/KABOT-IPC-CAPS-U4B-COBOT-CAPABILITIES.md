# Plan — `KABOT-IPC-CAPS-U4B-COBOT-CAPABILITIES` (`R2`)

- **Trạng thái:** `DONE (CONSOLIDATED ON MAIN @ da4cc343)` (`R2`, thuần `repo-hmi-cobot`, Windows/.NET 8 Release simulation; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`)
- **Last updated:** 2026-12-14
- **Base:** `repo-hmi-cobot main @ 2a703242` (`debug_output/KABOT-IPC-CAPS-U4B/cobot-wt`, nhánh `r2/kabot-ipc-caps-u4b-cobot-capabilities`)
- **Approved Decisions:** `D1-A`, `D2-A`, `D3-A`, `D4` (thay 5 `.0.1.4.nupkg` -> 5 `.0.1.5.nupkg` từ `debug_output/KABOT-IPC-CAPS-U3/nupkg_015_main/`, local commit + `--no-ff` merge + cập nhật `shared_status`, `0` xóa mã nguồn, `0` push remote).

## 1. Kiến trúc triển khai gọn (`<= 800 L` product diff, không phình `OmniCoreMainWindow`/`CobotShellHost`)

1. **SDK `v0.1.5` & Cổng đối xứng (`D3-A`, `D4`):**
   - Thay 5 gói `.0.1.4.nupkg` trong `local-sdk-feed/` bằng 5 gói `.0.1.5.nupkg` chính thức + cập nhật `SDK_FEED_SHA256.txt`, `RobotHmi.Cobot.App.csproj`, `RobotHmi.Cobot.Tests.csproj`.
   - Nâng `scripts/verify_cobot_isolation_gate.ps1` lên `v0.1.5`, thêm `-LiteralPath` + `$seenPkgs.SetEquals(...)` + `$kukaSeen.SetEquals(...)`, đưa `CobotCapabilitiesU4bTests` vào Gate 4, `-NoNewWindow` cho smoke, và chạy xUnit với `-- xUnit.MaxParallelThreads=2` (Gate 1) / `=1` (Gate 4 timing-sensitive, chống nghẽn CPU host, không nới bất kỳ threshold/assertion nào).
2. **Helper tập trung `Bridge/CobotBackendAndCapabilities.cs` (NEW):**
   - Chuẩn hóa 6 nhãn honesty: `[DISCONNECTED]`, `[SIM]`, `[UNVALIDATED — CiA-402]`, `[HW — CiA-402]`, `[UNVALIDATED — SMC606]`, `[HW — SMC606]`, `[UNKNOWN]`.
   - `FormatBackendBadge(StatusBackendIdentityDto?, string? schemaVersion, bool connected)` fail-closed (`ipc/1.2+` thiếu backend identity -> `[UNKNOWN]`; `SIMULATED && hardware_validated=true` -> `[UNKNOWN]`).
   - `IsSimBackendAllowed(bool fresh, string? badge, string? dcBadge, string? hostBadge, in TelemetrySnapshotV11 snap)` (bảo vệ `Vision6dAndBeadQaView` theo `D1-A`: khóa `SIM_PRESET_FORBIDDEN_ON_HW` trên mọi backend ngoài `SIMULATED`, `hardware_validated=true`, và `Wave8.Cia402Armed/FaultLatched`).
   - `DeriveCobotCapabilities(ControllerCapabilitiesDto? caps, string? schemaVersion)` & `DynamicShellRouteRegistry` (thu hồi route sạch, bảo vệ route nền/ngoại, rollback nguyên tử khi đăng ký TechPack thất bại).
3. **Nâng cấp `CobotDaemonClient.cs` (`D1-A`, `D2-A`):**
   - Gỡ hoàn toàn `_detectedCia402Hw`.
   - Thương lượng `IpcCodec.SchemaV12` khi `_supportsSchemaNegotiation` (TCP hoặc `ISchemaNegotiableIpcTransport`), giữ `SchemaV11` cho wrapper test `IHmiIpcTransport` thuần.
   - Cache nguyên tử `LastCapabilities`, `LastBackendIdentity`, `HardwareValidated` dưới `_stateLock` (xóa sạch trong `ResetSessionStateLocked()`), giữ đúng thứ tự DAG khóa `_eventLock -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock`.
   - **Fail-closed protocol violation trong `PollTelemetryWithWave78IoLocked()`:** khi `GET_STATUS` trả payload có tuple backend sai/bán phần/mâu thuẫn (`TryReadStatus == null`), hoặc `ipc/1.2+` thiếu 4 trường backend, hoặc mâu thuẫn với `LastCapabilities.Backend` -> lập tức trả cờ `protocolViolation`, xả `STOP_HOMING`/`JOG_STOP` và `ForceDisconnectIoLocked` (`UnknownDisconnected`, xóa `LastCapabilities` & badge về `[DISCONNECTED]`).
   - Thêm `RefreshControllerCapabilities()` gọi `_client.GetControllerCapabilities(_requestTimeoutMs)` (kiểm `_sessionEpoch` chống TOCTOU, tự động chạy sau `SendCommand("SELECT_ROBOT_MODEL", ...)` thành công trên `ipc/1.2+`, phát sự kiện `CapabilitiesUpdated` ngoài khóa I/O).
4. **Cập nhật Shell, TechPacks, Toolbox & Views (`D1-A`, `D2-A`):**
   - `CobotShellHost.cs` (`<= 350 L`): gỡ `_detectedCia402Hw`, dùng `DynamicShellRouteRegistry`, hỗ trợ `UnregisterTechPack` (thu hồi route + dọn overlay 3D tức thời) và `BackendDisplayBadge` thuần theo `StatusSnapshotDto` / `StatusBackendIdentityDto`.
   - `CobotTechPacks.cs`: bổ sung `DynamicCobotTechPackLoader.SyncStandardCobotTechPacks` (đồng bộ động qua `CobotBackendAndCapabilities.SyncWindowCapabilities`, giữ nguyên custom dynamic pack, serialized qua `_syncOp`).
   - `OmniCoreMainWindow.cs` (`<= 18 L` sửa): kết nối `CapabilitiesUpdated`, đồng bộ động khi nối/đổi model/ngắt kết nối; `App.cs`: `CreateStandaloneDesktopSession()` khởi tạo `autoLoadStandardTechPacks: false` theo `D2-A`.
   - `PolyScopeWorkspacePanel.cs`: thêm `SyncPaletteBlocks(...)` đồng bộ thanh palette khi TechPack nạp/gỡ động.
   - `CommandsToolboxModal.cs:26`: sửa so khớp `SchemaV11` sang `TryParseSchemaV1Minor >= 1`.
   - `PolyScopeXHeaderBar.cs`, `RobotModelAndBackupView.cs`, `Vision6dAndBeadQaView.cs`, `Program.cs`: cập nhật nhãn SDK `v0.1.5`, hiển thị System Info đầy đủ backend/morphology/authority và thêm `backend=` / `hw_val=` vào `--headless-smoke`.
5. **Kiểm chứng & Dual Review (`AGENTS.md §12–14`):**
   - Thêm `tests/RobotHmi.Cobot.Tests/CobotCapabilitiesU4bTests.cs` và cập nhật có chủ đích 8 file test (`0` xóa/nới safety assertion).
   - Build 3 target `Release /WarnAsError` (`0W/0E`), full unit tests + Live 3-Process E2E (`9ce0b179` + `ac0dc88b`), đối xứng `verify_cobot_isolation_gate.ps1 -KukaRepoRoot repo-hmi-kuka` & `verify_kuka_isolation_gate.ps1 -CobotRepoRoot repo-hmi-cobot` (`CROSS_REPO_2UI = PASS`), Dual Read-Only Review `2/2 READY`, `./scripts/gate_local.sh --strict` (`9/9 PASS`).
