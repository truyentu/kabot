# Plan — `KABOT-IPC-CAPS-U3-HMI-SDK-015` (`R2`)

**Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` — Approved (`D1-A`, `D2-A`, `D3: commit + merge --no-ff`)
**Last updated:** 2026-12-14
**Risk Tier:** `R2` (HMI SDK Protocol `ipc/1.2`, MockServer parity, packaging `v0.1.5`)
**Target Repo / Base:** `repo-hmi main @ 52a2a91` → consolidated `main @ 6600d420` (`e093f423`, `TREE_EQUAL = True`)
**Worktree / Branch:** `debug_output/KABOT-IPC-CAPS-U3/hmi-wt` (`r2/kabot-ipc-caps-u3-hmi-sdk-015`)

---

## 1. Goal & Scope Fence

Nâng `repo-hmi` từ HMI SDK `v0.1.4` (`ipc/1.1`) lên **`v0.1.5` (`ipc/1.2`)** tương thích ngược 100% với `ipc/1.0`/`ipc/1.1` và consumer `v0.1.4`:
1. Bổ sung DTO & Codec fail-closed trong `RobotHmi.Protocol` cho 4 nhóm `ControllerCapabilities` (`morphology`, `process`, `backend`, `control_authority`) trong `HELLO_ACK` & lệnh mới `GET_CONTROLLER_CAPABILITIES` (`CONTROLLER_CAPABILITIES`), cùng 4 trường phẳng backend identity (`backend_kind`, `driver_family`, `execution_model`, `hardware_validated`) trên `STATUS` (`D1-A`, `D2-A`).
2. Đồng bộ `RobotHmi.MockServer` (`DeterministicMockCellState`, `InMemoryMockTransport`, `MockServerOptions`) đạt parity 1:1 với C++ daemon `repo-controller-app main @ 9ce0b179`.
3. Kiểm chứng unit tests + live integration test nối trực tiếp root `repo-controller-app/build/Release/robotcontroller_daemon.exe` (`9ce0b179`) và đóng gói 5 gói `.nupkg` HMI SDK `v0.1.5` qua `scripts/pack_hmi_sdk.ps1 -Version 0.1.5 -RunIsolationGate`.

- **Files Allowed (worktree `repo-hmi`):**
  - `src/RobotHmi.Protocol/ControllerCapabilitiesContracts.cs` (NEW)
  - `src/RobotHmi.Protocol/IpcV11Client.Capabilities.cs` (NEW)
  - `src/RobotHmi.Protocol/IpcContractsDto.cs`
  - `src/RobotHmi.Protocol/IpcV11ContractsDto.cs`
  - `src/RobotHmi.Protocol/IpcV11Codec.cs`
  - `src/RobotHmi.Protocol/IpcV11Client.cs`
  - `src/RobotHmi.MockServer/DeterministicMockCellState.Capabilities.cs` (NEW)
  - `src/RobotHmi.MockServer/DeterministicMockCellState.cs` (`<= 500 L`)
  - `src/RobotHmi.MockServer/MockServerScenarios.cs`
  - `src/RobotHmi.MockServer/InMemoryMockTransport.cs`
  - `Directory.Build.props`, `scripts/pack_hmi_sdk.ps1`
  - `tests/RobotHmi.SdkTests/ControllerCapabilitiesSdk015Tests.cs` (NEW)
  - `tests/RobotHmi.SdkTests/Program.cs`, `tests/RobotHmi.SdkTests/RealRobotSdk012Tests.cs`
- **Root docs/status:** `docs/plans/KABOT-IPC-CAPS-U3-HMI-SDK-015.md`, `docs/plans/KABOT-IPC-CAPS-U3-HMI-SDK-015-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md`, `shared_status/FROM_GENERIC_CONTROLLER.md`, `shared_status/SHARED_DECISIONS_AND_ICD.md` (`ICD-05`).
- **Scope OUT:** `0` sửa `repo-hmi-kuka`/`repo-hmi-cobot`/`repo-hmi-studio`/`repo-controller-app`/sibling repos/`SafetyShield`/`RtCycle`/`ADR-001..013`/9 file niêm phong/`Robot_controller`/`PendantViewModel*.cs`/`RobotHmi.App`/`RobotHmi.Scene3D.*`; `0` xóa file; `0` push remote; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms` và tách 4 mốc thời gian (`60/100/250/250 ms`).

---

## 2. Thiết kế `ipc/1.2` & Hợp đồng Fail-Closed (`D1-A`, `D2-A`)

- **Schema Negotiation (`D1-A`):**
  - `IpcCodec.SchemaV12 = "ipc/1.2"`; `IsClientSupportedSchema`: `ipc/1.0 | ipc/1.1 | ipc/1.2`; `ValidateHelloAck`: `neg <= pref && neg <= srvMax && neg <= 2`.
  - Giữ mặc định `preferredVersion = IpcCodec.SchemaV11` trên `ZmtpIpcV11Client.Connect` & `ZmtpReqClient.NegotiateHello` để bảo toàn 100% tương thích caller/test cũ.
  - Khi `HELLO_ACK` có khóa `"capabilities"` → bắt buộc parse hợp lệ qua `ControllerCapabilitiesCodec.TryReadCapabilities` (lỗi → `null` fail-closed). Khi `negotiated_version == "ipc/1.2"` (`nm >= 2`) → bắt buộc phải có `"capabilities"` hợp lệ.
- **Backend Identity trên `STATUS` (`D2-A`):**
  - `StatusSnapshotDto` mở rộng 4 tham số tùy chọn ở cuối (`BackendKind = ""`, `DriverFamily = ""`, `ExecutionModel = ""`, `HardwareValidated = false`) + thuộc tính `HasBackendIdentity`.
  - Thiếu cả 4 khóa (daemon `1.0`/`1.1` cũ) → fallback `HasBackendIdentity = false`, `HardwareValidated = false`.
  - Có ít nhất 1 trong 4 khóa → bắt buộc đủ cả 4 khóa hợp lệ và nhất quán chéo (`SIMULATED` ↔ `SIMULATED_DRIVE` + `CYCLIC_SETPOINT` + `hardware_validated == false`; `ETHERCAT_CIA402` ↔ `ETHERCAT_CIA402` + `CYCLIC_SETPOINT`; `SMC606_STREAM` ↔ `SMC606_IEC` + `SEGMENT_STREAM`), sai hoặc mâu thuẫn → trả `null` fail-closed.
- **4 Nhóm `ControllerCapabilitiesDto` & `ZmtpIpcV11Client.Capabilities.cs`:**
  - `Morphology`, `Process`, `Backend`, `ControlAuthority` ánh xạ 1:1 C++ `repo-controller-app/src/ipc/ControllerCapabilities.cpp` (`9ce0b179`), fail-closed toàn bộ trường số/chuỗi/enum và quan hệ bất biến (`configured==false` → `UNCONFIGURED`, `arm_dof=0,num_joints=0,num_external_axes=0,joint_kind_mask11=0,supports_*=false`; `configured==true` → `arm_dof in [3..7]`, `num_joints in [3..11]`, `num_external_axes == num_joints - arm_dof`, `joint_kind_mask11 < (1u << num_joints)`).
  - `ZmtpIpcV11Client`: lưu `LastCapabilities` (cập nhật khi `Connect` / `GetControllerCapabilities`, xóa về `null` trên `DisconnectCore()`), `GetControllerCapabilities(int? timeoutMs = null)` gửi `GET_CONTROLLER_CAPABILITIES` → parse `CONTROLLER_CAPABILITIES`.

---

## 3. Kiểm chứng & Bàn giao

1. `dotnet build` Release `/WarnAsError` (`0W/0E`, product diff `<= 800 L`, `DeterministicMockCellState.cs <= 500 L`, 100% CRLF `lf_only = 0`).
2. `RobotHmi.SdkTests` (offline + live nối trực tiếp root `robotcontroller_daemon.exe` `9ce0b179`) + `RobotHmi.Scene3D.Avalonia.Tests` + `RobotHmi.Tests` **`100% PASS`**.
3. `scripts/pack_hmi_sdk.ps1 -OutputDir ... -Version 0.1.5 -RunIsolationGate` **`PASS`** (5 gói `.nupkg`, Gate 1/2/4 PASS).
4. `./scripts/gate_local.sh --strict` (`High`) **`LOCAL_GATE: PASS (9/9)`**.
5. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) **`2/2 VERDICT: READY`** → local commit `r2/kabot-ipc-caps-u3-hmi-sdk-015` → `--no-ff` merge vào root `repo-hmi main` → re-verify trên root + xuất feed chính thức `debug_output/KABOT-IPC-CAPS-U3/nupkg_015_main` → cập nhật checkpoint, `CURRENT_STATE.md`, `DEBT.md`, `shared_status/{FROM_GENERIC_CONTROLLER,SHARED_DECISIONS_AND_ICD}.md`.
