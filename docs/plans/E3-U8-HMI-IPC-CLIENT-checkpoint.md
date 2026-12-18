# E3-U8-HMI-IPC-CLIENT checkpoint — Isolated `.NET 8` ZMTP 3.0 `ipc/1.0` Client, DTOs & Freshness Monitor (`M-HMI`)

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B7 (`E3-HMI-B7-V4`), Unit 3/5, `local_commit: true`, ngoại lệ bootstrap 7 files cho lần khởi tạo repo `.NET 8` đã duyệt, `0` xóa file.
- **Risk:** `R2` (giao thức dây ZMTP 3.0 `REQ`/`SUB`, schema DTO `ipc/1.0`, quy đổi biên `rad <-> deg` và máy trạng thái độ tươi kết nối cho nhà thầu UI cô lập `F059`).
- **Repo / Worktree / Branch:** Repo Git cô lập `repo-hmi` tại `debug_output/E3-HMI-B7-V4/u8-hmi-client-wt/repo-hmi`, nhánh `e3/hmi-ipc-client`.
- **Local commit (root commit trên `repo-hmi`):** `fb4614ac84e0d2989faff2464da56daa7db556e7` (`local_commit: true`, không push/merge/hardware).

## Files & Diff Summary (7 files, +776/-0 = 776 lines <= 800, 0 xóa file)
1. `.gitignore` *(5 dòng)*: loại trừ `bin/`, `obj/`, `.vs/`, `*.user`.
2. `RobotHmi.sln` *(24 dòng)*: solution `.NET 8` cho `RobotHmi.Protocol` và `RobotHmi.Tests`.
3. `src/RobotHmi.Protocol/RobotHmi.Protocol.csproj` *(9 dòng)*: `net8.0`, `Nullable=enable`, `TreatWarningsAsErrors=true`, `Deterministic=true`, `0` NuGet ngoài BCL.
4. `src/RobotHmi.Protocol/IpcContractsDto.cs` *(236 dòng < 250)*: `HmiUnits` (`RadToDeg`/`DegToRad` kiểm hữu hạn đầu vào & chống tràn đầu ra), `MonotonicClock` (`Int128` `Stopwatch`), `IpcCodec` (`ipc/1.0` envelope + `StatusSnapshotDto`, `IoStateSnapshotDto` ánh xạ ABI `uint8_t` `safety_verdict` `0..3` sang `ACCEPT/CLAMP/REJECT/UNKNOWN`, `JointPositionsDto` không default an toàn giả `F058` / không bịa tọa độ TCP), và `ConnectionFreshnessTracker` (`Disconnected`, `ConnectedFresh`, `StaleTelemetry`).
5. `src/RobotHmi.Protocol/ZmtpIpcClient.cs` *(295 dòng < 350)*: `ZmtpReqClient` & `ZmtpSubClient` thuần `TcpClient` tương thích dây RFC 23 / ZMTP 3.0 `NULL` với `libzmq 4.3` (greeting 64B, `READY` `Socket-Type` scan trọn metadata, subscribe-all `\x00\x01\x01`, delimiter `\x01\x00`, trần frame `<= 64 KiB`, deadline tổng `Stopwatch`, giới hạn `MaxConsecutiveCommands = 8`, đáp `PING -> PONG` giữ trọn `SAFETY_EVENT` nối tiếp, chặn `COMMAND|MORE` & `ERROR` command frame, ngắt kết nối fail-closed).
6. `tests/RobotHmi.Tests/RobotHmi.Tests.csproj` *(13 dòng)*: runner thực thi kiểm thử độc lập `net8.0`, `TreatWarningsAsErrors=true`.
7. `tests/RobotHmi.Tests/Program.cs` *(194 dòng < 250)*: bộ kiểm thử unit/property/fuzz/wire/negative đầy đủ.

## Verification Evidence (Windows `.NET SDK 8.0.303`, `-warnaserror`)
- **Clean Rebuild & Tests (`u8_clean_build.log`, `u8_tests.log`):** `0 Warning(s)`, `0 Error(s)`; `[E3-U8] ALL PROTOCOL TESTS PASSED` (`[E3U8_CODEC_1000_US] elapsed_us=4082.8`).
- **Live `libzmq 4.3` Wire Check (`u8_live_libzmq_wire.log`):** Kết nối TCP thực tới `robotcontroller_daemon.exe`: `PONG=PONG MODEL=robot_package_e2_valid ST=IDLE IO_VERDICT=ACCEPT JP_FRAME=base PUB=STATUS`.
- **Zero-Core-Leak Audit (`u8_checks.json`):** `0` tham chiếu tới `repo-core-kernel`/`repo-hardware`/PInvoke/`unsafe`.
- **Strict Local Gate (`u8_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 18/18 + 4/4` PASS).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/2`); `brand-code-reviewer` FAIL (`1/3/4`).
  - Vòng 2 (sau khi đóng toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits
- Môi trường kiểm chứng Windows `.NET 8` + `MSVC` simulation; giữ nguyên `PENDING_LINUX_HW`.
