# E3-U9-HMI-PENDANT-VM checkpoint — Teach Pendant Safety ViewModel, Deadman Coordinator & 2-Step Fault Recovery (`M-HMI`)

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B7 (`E3-HMI-B7-V4`), Unit 4/5, `local_commit: true`, `0` xóa file.
- **Risk:** `R3` (logic an toàn phía Pendant cho công tắc Deadman 3 trạng thái, bơm `JOG_KEEPALIVE` `100 ms < 250 ms` controller watchdog, ngắt khẩn khi mất focus/mất kết nối/panic/lùi đồng hồ, chặn hiển thị an toàn giả `F058` và quy trình 2 bước `ACKNOWLEDGE_SAFETY_FAULT`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-hmi` tại `debug_output/E3-HMI-B7-V4/u9-hmi-vm-wt/repo-hmi`, nhánh `e3/hmi-pendant-vm`.
- **Parent commit:** `fb4614ac84e0d2989faff2464da56daa7db556e7` (`e3/hmi-ipc-client`).
- **Local commit:** `da490316221c205dce6d7f097a622d462f16fa67` (`local_commit: true`, không push/merge/hardware).

## Files & Diff Summary (4 files, +740/-3 = 743 lines <= 800, 0 xóa file)
1. `src/RobotHmi.Protocol/JogDeadmanCoordinator.cs` *(116 dòng < 220)*: `DeadmanSwitchPosition` (`Released`, `CenterEnabled`, `PanicPressed`), `JogSafetyGateState` và `JogDeadmanCoordinator` (khóa chặt `PermitsNewJog`/`PermitsActiveJog`, trần `MaxManualT1Scale = 0.10`, bơm `JOG_KEEPALIVE` chu kỳ `100 ms`, ngắt khẩn + gửi `JOG_STOP` best-effort khi nhả nút, nhả/panic deadman, `OnWindowDeactivated`, đổi sang `AUTO`, nhận `SAFETY_EVENT`, lỗi keepalive, lùi đồng hồ `now < _lastKeepaliveMs` hoặc mất freshness/IO).
2. `src/RobotHmi.Protocol/PendantViewModel.cs` *(377 dòng < 380)*: `IHmiIpcTransport`, `ZmtpHmiTransport` (ràng buộc đồng thời `_req.IsConnected && _sub.IsConnected`) và `PendantViewModel` (`INotifyPropertyChanged`, banner `COMMUNICATION LOST / STALE — STATE UNKNOWN` xóa chỉ báo an toàn giả `F058`, quy đổi nguyên tử `TryApplyJointPose` chống tràn `1e308` rad, đồng bộ `PUB` 64 gói theo `latestSafetyTs >= stEnv.TsMs`, và khóa cứng 2 bước `OperatorPhysicalCheckConfirmed` / `AcknowledgeSafetyFault()` trả về `IsSystemSafeReady`).
3. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs` *(243 dòng < 250)*: kiểm chứng đủ 4 nhóm R3 (Unit interlocks + 2-step Ack + `ReleaseJog`/`Released`/`PanicPressed`/`OnWindowDeactivated`/`Disconnect`/`SAFETY_EVENT`, Property 1.200 bước bất biến `JOG_KEEPALIVE`, Fuzz 1.000 bước hai chiều kèm tràn `1e308` rad & hậu kiểm `fake.Sent`, Timing 10.000 chu kỳ active-jog `p50 = 0.100 µs, p99 = 0.700 µs, keepalives = 2000`).
4. `tests/RobotHmi.Tests/Program.cs` *(195 dòng < 250, +4/-3)*: đăng ký `PendantSafetyVmTests.RunAll()` và khóa đồng bộ mock TCP socket U8.

## Verification Evidence (Windows `.NET SDK 8.0.303`, `-warnaserror`)
- **TDD RED (`u9_tdd_red.log`):** `NotImplementedException` xác định trước khi cài đặt GREEN.
- **Clean Rebuild & R3 Tests (`u9_clean_build.log`, `u9_tests.log`):** `0 Warning(s)`, `0 Error(s)`; `[E3-U9] ALL PENDANT SAFETY VM TESTS PASSED` (`p50_us=0.100 p99_us=0.700 keepalives=2000`).
- **Zero-Core-Leak Audit (`u9_checks.json`):** `0` tham chiếu tới `repo-core-kernel`/`repo-hardware`/PInvoke/`unsafe`.
- **Strict Local Gate (`u9_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 18/18 + 4/4` PASS).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/3/2`); `brand-code-reviewer` FAIL (`0/2/2`).
  - Vòng 2 (sau khi đóng triệt để toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
