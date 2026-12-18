# Plan: E3-U8-HMI-IPC-CLIENT — Isolated `.NET 8` ZMTP 3.0 `ipc/1.0` Client, DTOs & Freshness Monitor (`M-HMI`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B7 (`E3-HMI-B7-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U8-HMI-IPC-CLIENT` (Unit 3/5 của Batch B7 `E3-HMI-B7-V4`)
- **Risk:** `R2` (giao thức mạng ZMTP 3.0 `REQ`/`SUB`, schema DTO `ipc/1.0`, quy đổi đơn vị biên `rad <-> deg` và máy trạng thái độ tươi kết nối cho nhà thầu UI cô lập `F059`; bắt buộc `./scripts/gate_local.sh --strict` PASS, build offline `-warnaserror` PASS, `0` core source/SDK dependency, và dual read-only review PASS `0 BLOCKER / 0 MAJOR`).
- **Repo / Branch:** Repo Git cô lập mới `repo-hmi` tại `debug_output/E3-HMI-B7-V4/u8-hmi-client-wt/repo-hmi`, nhánh `e3/hmi-ipc-client` (`local_commit: true`, `0` xóa file, không chạm 6 repo gốc hay 9 file niêm phong).
- **Files Allowed (ngoại lệ bootstrap đã duyệt tối đa 7 files cho lần khởi tạo repo `.NET 8`, tổng diff <= 800 dòng):**
  1. `.gitignore`
  2. `RobotHmi.sln`
  3. `src/RobotHmi.Protocol/RobotHmi.Protocol.csproj` *(`net8.0`, `TreatWarningsAsErrors=true`, `0` NuGet ngoài BCL)*
  4. `src/RobotHmi.Protocol/ZmtpIpcClient.cs` *(< 350 dòng — RFC 23 / ZMTP 3.0 NULL `REQ` & `SUB` trên `TcpClient`)*
  5. `src/RobotHmi.Protocol/IpcContractsDto.cs` *(< 250 dòng — envelope `ipc/1.0`, monotonic `ts_ms`, DTOs, `RadToDeg`/`DegToRad`, `ConnectionFreshnessTracker`)*
  6. `tests/RobotHmi.Tests/RobotHmi.Tests.csproj` *(`net8.0`, `TreatWarningsAsErrors=true`)*
  7. `tests/RobotHmi.Tests/Program.cs` *(< 250 dòng — test runner tự chứa + unit/property/fuzz tests)*
- **Scope OUT:** Không tham chiếu `repo-core-kernel`, `repo-hardware`, `repo-contracts` C headers hay DLL native; không tính FK/IK trong HMI; không sửa 6 repo gốc hay 9 file niêm phong.

## Design & Contract Invariants (`F024`, `F058`, `F059`, `IPC_CONTRACTS.md` §2)
1. **Wire-Compatible RFC 23 / ZMTP 3.0 `REQ` + `SUB` Client:**
   - Trao đổi greeting 64 byte (`0xFF ... 0x7F`, version `3.0`, mechanism `NULL`), frame lệnh `READY` (`Socket-Type: REQ` hoặc `SUB`), frame đăng ký `\x00\x01\x01` (subscribe all `""`) cho `SUB`, và cặp delimiter rỗng `\x01\x00` + payload frame cho `REQ` ↔ `ZMQ_REP`.
   - Bảo vệ kích thước frame tối đa `<= 64 KiB`, timeout đọc/ghi xác định, đóng/kết nối lại sạch không treo luồng.
2. **Typed `ipc/1.0` Envelope, Units & Freshness:**
   - Tự động gắn `schema_version = "ipc/1.0"`, `correlation_id` in được không rỗng, `ts_ms` đơn điệu không giảm từ `Stopwatch.GetTimestamp()`.
   - Chuyển đổi hai chiều `DegToRad` / `RadToDeg` kiểm `double.IsFinite` (từ chối `NaN`/`±Infinity`); giữ nguyên `mm`.
   - `ConnectionFreshnessTracker`: phân biệt rõ `DISCONNECTED`, `CONNECTED_FRESH` và `STALE_TELEMETRY` khi quá ngưỡng `staleTimeoutMs` kể từ bản tin hợp lệ cuối cùng.
