# E3-U10-HMI-WPF-E2E checkpoint — Industrial WPF Teach Pendant (`net8.0-windows`) & Cross-Process E2E Commissioning Verification (`M-HMI`)

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B7 (`E3-HMI-B7-V4`), Unit 5/5, `local_commit: true`, ngoại lệ hẹp 6 files cho cặp XAML WPF đã duyệt, `0` xóa file.
- **Risk:** `R3` (giao diện WPF vận hành chuyển động Jog/Deadman/Homing/Override/Fault-Ack và kiểm chứng E2E 2 tiến trình thật giữa `.NET 8` HMI và `robotcontroller_daemon.exe` C++ qua TCP ZeroMQ + SPSC `Mailbox` + `SimulatedDrive`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-hmi` tại `debug_output/E3-HMI-B7-V4/u10-hmi-wpf-wt/repo-hmi`, nhánh `e3/hmi-wpf-e2e`.
- **Parent commit:** `da490316221c205dce6d7f097a622d462f16fa67` (`e3/hmi-pendant-vm`).
- **Local commit:** `27269abbee3f9d796298bda7db49053a48cd45a4` (`local_commit: true`, không push/merge/hardware).

## Files & Diff Summary (6 files, +728/-0 = 728 lines <= 800, 0 xóa file)
1. `RobotHmi.sln` *(30 dòng, +6/-0)*: thêm project `RobotHmi.App`.
2. `src/RobotHmi.App/RobotHmi.App.csproj` *(15 dòng)*: `net8.0-windows`, `UseWPF=true`, `OutputType=WinExe`, `TreatWarningsAsErrors=true`, `Nullable=enable`, `Deterministic=true`, `0` NuGet ngoài BCL.
3. `src/RobotHmi.App/MainWindow.xaml` *(229 dòng < 300)*: bố cục công nghiệp lấy cảm hứng KUKA SmartPAD (Top Connection/Mode/Runner/Homed/Live Speed Override `0% HOLD / 25% / 50% / 100%` + Slider, Banner an toàn chống false-safe `F058`, Left Catalog/Tool/Homing/Teach/Job, Center 3-State Deadman + `J1..J6` & `X/Y/Z` Press-and-Hold Jog Pad, Right 6-Axis `deg`/`deg/s` + Authoritative Base→TCP `mm`/`deg` + Trusted Hardware I/O `ESTOP`/`DRIVE`/`RUNNING`/`VERDICT`/`SEQ`, Bottom Alarm + 2-Step `ACKNOWLEDGE_SAFETY_FAULT`).
4. `src/RobotHmi.App/MainWindow.xaml.cs` *(255 dòng < 260)*: điểm vào `[STAThread] Main` (hỗ trợ cả GUI `--rep`/`--pub` lẫn chế độ tự kiểm `[STAThread]` `--sta-smoke`), khóa `CaptureMouse()` + `LostMouseCapture` + `MouseLeave` + `LostKeyboardFocus` + `IsEnabledChanged` chống kẹt Jog, hook `Deactivated` / `PreviewLostKeyboardFocus` / `Closing` / `Closed` cắt Deadman & Jog tức thời, và chốt `_disposed` trên `DispatcherTimer`.
5. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs` *(222 dòng < 230)*: kiểm chứng liên tiến trình hoàn chỉnh với `robotcontroller_daemon.exe` thật (rút bất đồng bộ `StandardOutput`/`StandardError` chống deadlock pipe, không để mồ côi tiến trình):
   - `[STA_WPF_SMOKE_PASS]` trên luồng `[STAThread]` kiểm tra trực tiếp routed `LostKeyboardFocusEvent` (nội bộ -> cắt Jog) và `PreviewLostKeyboardFocusEvent` (rời cửa sổ -> cắt cả Deadman lẫn Jog).
   - E2E Commissioning: `GET_ROBOT_CATALOG` -> `SELECT_ROBOT_MODEL` -> `UPSERT_TOOL` & `SELECT_ACTIVE_TOOL` -> `START_HOMING` -> Deadman `CenterEnabled` + `PressJointJog` duy trì `> 300 ms` nhờ `JOG_KEEPALIVE` -> `RECORD_WAYPOINT` (`JOINT` + `CARTESIAN`) -> `SAVE_TEACH_PATH` -> `AUTO` `LOAD_JOB`/`START_JOB` + live mid-flight `0%` feed-hold (`SetSpeedOverride(0.0)`) dừng giữa hành trình -> `50% -> 100% -> COMPLETED`.
   - Safety & Recovery: chạm tường không gian làm việc Cartesian qua `SafetyShield` 1 kHz (`RT_V_CARTESIAN` -> `FAULT_LATCHED`, cắt Jog, dừng trước biên an toàn) -> khóa chặn trước Step 1 -> xác nhận 2 bước `AcknowledgeSafetyFault()` khôi phục `IDLE`; kèm Fuzz liên tiến trình, đo RTT vòng poll đầy đủ (`p50 = 1.80 ms, p99 = 3.30 ms`), chân phần cứng `estop_assert` khóa cứng Step 1/Step 2, tắt daemon êm (`exit 0`) và hậu kiểm nội dung JSONL `summary.json`, `meta.json`, `operator_events.jsonl`, `ui_events.jsonl`, `safety_events.jsonl` (`CARTESIAN`), `critical_safety.jsonl` (`E_STOP`) trên đường dẫn Unicode `dữ_liệu_việt`.
6. `tests/RobotHmi.Tests/Program.cs` *(196 dòng, +1/-0)*: đăng ký `CrossProcessDaemonE2eTests.RunAll()`.

## Verification Evidence (Windows `.NET SDK 8.0.303` + `MSVC 19.40`, `-warnaserror`)
- **TDD RED (`u10_tdd_red.log`):** `NotImplementedException: E3-U10 RED stub` xác định trước khi cài đặt GREEN.
- **Clean Rebuild & E2E Tests (`u10_clean_build.log`, `u10_tests.log`):** `0 Warning(s)`, `0 Error(s)`; `[STA_WPF_SMOKE_PASS]` + `[E3-U10] ALL WPF STA & CROSS-PROCESS E2E TESTS PASSED` (`[E3U10_E2E_POLL_MS] p50_ms=1.80 p99_ms=3.30`).
- **Zero-Core-Leak Audit (`u10_checks.json`):** **`0` leaks** trên toàn bộ **94 files** của `repo-hmi` (cả source lẫn `bin/`/`obj/`).
- **Strict Local Gate (`u10_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 18/18 + 4/4` PASS).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/1/2`); `brand-code-reviewer` FAIL (`0/2/2`).
  - Vòng 2 (sau khi đóng triệt để toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`. Hai ghi nhận ngoài scope (`E3-DEBT-01`, `E3-DEBT-02`) đã ghi vào `DEBT.md`.
