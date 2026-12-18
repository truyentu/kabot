# Plan: `HMI-SDK-011-U1-PRODUCER` (`R2`)
Trạng thái: CONSOLIDATED_ON_MAIN (repo-hmi main @ 0df849c1, from b9abfef2)
Last updated: 2026-12-09

## 1. Mục tiêu & Phạm vi (Scope Fence đã duyệt)
- **Risk Tier:** `R2` (Packaging + Protocol/MockServer/Scene3D SDK hardening; không chạm RT/Safety Shield/C++ core; bắt buộc Dual Independent Read-Only Review trước local commit).
- **Repo / Worktree / Nhánh:** `repo-hmi` → `debug_output/HMI-SDK-011/hmi-sdk-011-wt`, nhánh `debt/hmi-sdk-011-producer` (từ `main @ 0ea5600b6a3e5fa64d70ee4be71d3ecb8fbdab13`).
- **Mục nợ xử lý (tầng Producer `repo-hmi`):**
  1. **`B23-DEBT-01` (4/4 mục):**
     - `DeterministicMockCellState.cs`: áp `IsMotionBlocked()` cho `START_HOMING` và `STEP_BACKWARD_HOLD_LEASE`; `ApplyFaultScenario` dọn `_arcCmd`/`_arcOn`/`_powerLockedOff`/`_driveRun`/`_bstepLeaseActive` trên mọi nhánh lỗi; reset `_weldIntAck`/`_overlapReady` giữa các chu kỳ `START_JOB`/`PAUSE_JOB`/`RESUME_JOB`/`STOP_JOB`; sửa `COMPILE_BURST_PROGRAM` inline `skill_flow_json` SHA & bỏ qua program đã xóa (`CI-U5-DEBT-01 #2`).
     - `ZmtpMockServer.cs`: capture cục bộ `ct`/`rep`/`pub` trong `Start()` thay vì đọc trực tiếp field `_cts`; sửa race thêm/xóa `_workers` bằng cờ `done` bảo vệ bởi `_clientsSync`.
     - `InMemoryMockTransport.cs`: gắn `volatile` cho `_schemaVersion`.
     - `SceneGraphAndOverlayBuilder.cs`: chống tràn `HalfExtentsMm` & `localMid` trong `BuildWorkspaceZoneObb` ở cực trị `±1e308` (kiểm hữu hạn + cận `<= 1e6 mm`).
     - `RobotPackageAndMeshLoader.cs`: chuẩn hóa `SafeFaceNormal` trong `double` có scale chống tràn `LengthSquared()` ở `>= 2e19f` (bảo toàn ngưỡng `1e-6` và luôn trả vector đơn vị hữu hạn).
  2. **`B25-DEBT-01` (gốc SDK):**
     - `IpcContractsDto.cs`: nâng trần `IsSafeText` lên `1024` ký tự printable cho `last_logbook_message` trong `TryReadWave8CellOpsState` (và `message` trong `TryReadLogbookEntries` để nhất quán logbook), giữ nguyên fail-closed với non-printable hoặc `> 1024`.
  3. **`B25-DEBT-02` (gốc SDK, 100% tương thích ngược ABI + source với `0.1.0`):**
     - `ZmtpIpcClient.cs`: tách `_ioSync` (tuần tự hóa khung ZMTP) vs `_stateSync` (nanosecond swap tham chiếu `Conn` + pending connect handles) để `ZmtpReqClient.Disconnect()` và `ZmtpSubClient.Disconnect()` đóng socket ngay lập tức (`< 100 ms`), không bị nghẽn chờ `_ioSync` khi RPC dài đang bay; cắt lát `Socket.Poll` (`<= 20 ms`) trong `ZmtpSubClient.TryReceive` và giữ `IsConnected` lock-free.
     - `IpcV11Client.cs`: giữ nguyên 100% chữ ký mọi method `0.1.0` (không thêm default arg phá IL ABI); bổ sung additive property `DefaultRequestTimeoutMs` (mặc định `1500`, kiểm `> 0`) áp cho `SendAndParse` (toàn bộ typed wrappers) + `SetOperatingMode`/`SendJogStop`, và bổ sung các overload tường minh `GetBackwardTraceState(int timeoutMs)`, `StepBackwardHoldLease(uint leaseMs, double speedMmS, int timeoutMs)`, `SetOperatingMode(CellOperatingMode mode, int timeoutMs)`, `SendJogStop(int timeoutMs)`.
  4. **Đóng gói SDK `0.1.1`:**
     - `Directory.Build.props` (`0.1.0` → `0.1.1`) và `scripts/pack_hmi_sdk.ps1` (default `Version = "0.1.1"`).

## 2. Files Allowed & Trần Diff (`PROD_DIFF <= 300 L`)
- `Directory.Build.props`
- `scripts/pack_hmi_sdk.ps1`
- `src/RobotHmi.Protocol/{IpcContractsDto.cs,ZmtpIpcClient.cs,IpcV11Client.cs}`
- `src/RobotHmi.MockServer/{DeterministicMockCellState.cs,ZmtpMockServer.cs,InMemoryMockTransport.cs}`
- `src/RobotHmi.Scene3D.Core/{SceneGraphAndOverlayBuilder.cs,RobotPackageAndMeshLoader.cs}`
- `tests/RobotHmi.SdkTests/{Program.cs,HmiSdk011HardeningTests.cs}` (`0` xóa/nới assertion cũ)
- **Scope OUT:** `0` sửa 8 sibling repos, `RobotHmi.App`, `RobotHmi.Abstractions`, 9 file niêm phong, `ADR-001..011`; `0` xóa file; `0` merge `main`; `0` push remote; giữ `PENDING_LINUX_HW`.

## 3. Kế hoạch Kiểm chứng (TDD Red → Green → Pack Isolation → Gate → Dual Review)
1. **Red phase:** thêm `tests/RobotHmi.SdkTests/HmiSdk011HardeningTests.cs` (gọi từ `Program.cs`) phủ mọi lỗi hiện tại trên `0.1.0` (`START_HOMING`/`STEP_BACKWARD_HOLD_LEASE` dưới `ZoneViolation`/`BeadReject`/`AutExtSafeStop`, reset arc & `_weldIntAck`/`_overlapReady`, inline `SKILL_FLOW_JSON` SHA, `BuildWorkspaceZoneObb` `±1e308`, `SafeFaceNormal` `3e19f`, `last_logbook_message` `251..1024` vs `1025`, `ZmtpReqClient`/`ZmtpSubClient` `Disconnect()` non-blocking `< 150 ms` khi RPC treo `3000 ms`, `ZmtpMockServer` rapid Start/Stop stress); chạy `RobotHmi.SdkTests` xác nhận FAIL đúng triệu chứng trước khi vá.
2. **Implement & Green phase:** triển khai đủ hạng mục, bổ sung kiểm thử cho API mới (`DefaultRequestTimeoutMs`, overloads `timeoutMs`, kiểm phản xạ `volatile` trên `InMemoryMockTransport._schemaVersion`), kiểm `PROD_DIFF <= 300 L`.
3. **Full verification:**
   - `dotnet build` & chạy `RobotHmi.SdkTests` + `RobotHmi.Tests` Release (`TreatWarningsAsErrors=true`, `0W/0E`, `100% PASS`, `0` skip; chạy lặp 3 lần các ca đồng thời).
   - `scripts/pack_hmi_sdk.ps1 -OutputDir ../../debug_output/HMI-SDK-011/nupkg -Version 0.1.1 -RunIsolationGate` (Gate 1 + Gate 2 + Odd UTF-16 probe + Gate 4 F058 PASS).
   - `./scripts/gate_local.sh --strict` (Git Bash, 9/9 checksums + 4/4 + 42/42 + 8/8).
4. **Dual Independent Read-Only Review (`R2`):** gọi song song `brand-spec-reviewer` và `brand-code-reviewer`, đóng mọi `BLOCKER`/`MAJOR` (và `MINOR` hợp lý), re-verify sau lần sửa cuối, local commit sạch trên `debt/hmi-sdk-011-producer`, cập nhật checkpoint/`CURRENT_STATE.md`/`DEBT.md` và dừng trước khi merge `main`.
