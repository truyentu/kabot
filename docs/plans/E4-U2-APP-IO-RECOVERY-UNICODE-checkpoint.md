# E4-U2-APP-IO-RECOVERY-UNICODE checkpoint — Hardware E-Stop/Fault Pin Recovery (`E3-DEBT-01`) & Unicode Catalog E2E

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B8 (`E4-WELD-B8-V4`), Unit 2/6, `local_commit: true`, đóng **`E3-DEBT-01`** và kiểm chứng E2E **`E3-DEBT-02`**, `0` sửa `CMakeLists.txt`, `0` xóa file.
- **Risk:** `R3` (chuẩn hóa cờ phần cứng `IO_STATE` & chu trình khôi phục 2 bước sau E-stop/Servo-Fault vật lý theo `SAFETY_MODEL.md §5.1`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E4-WELD-B8-V4/u2-app-io-recovery-wt/repo-controller-app`, nhánh `e4/app-io-recovery`.
- **Parent commit:** `980963d7ecb3faffc733a9f81434468fc6531cf1` (`e3/app-daemon-host`).
- **Local commit:** `d416cdc5b0ada07506ed42085dc2afad2bec7631` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.2` @ `e5d1187d`, `robot_hardware_sim 0.1.0` @ `0c37156c`.

## Files & Diff Summary (7 files, +342/-12 = 354 lines <= 800, 0 sửa CMakeLists.txt, 0 xóa file)
1. `include/robotcontroller/jobs/MotionSimRunner.hpp` *(98 dòng < 100)*: bổ sung `drive_fault_pin_active` và `drive_fault_latched` vào `IoStateSnapshot` (giữ `drive_fault_active` tương thích ngược).
2. `src/jobs/MotionSimRunner.cpp` *(495 dòng < 500)*: đồng bộ `SimulatedFeedbackPort::ReadIoSnapshot`.
3. `src/adapters/MailboxFeedbackPort.cpp` *(211 dòng < 240)*: trong `NormalizeFeedback`, xóa `RT_STATUS_ESTOP` khi `!estop` và khôi phục `RT_STATUS_IDLE`/`RT_VERDICT_ACCEPT`/`RT_V_NONE` chỉ khi `!fault_latched && violation_code == RT_V_ESTOP` (bảo toàn 100% các mã vi phạm khác); xuất rõ `drive_fault_pin_active = fault_pin_` và `drive_fault_latched = fault` trong `ConsumeFeedbackMailboxLocked`.
4. `src/ipc/IpcDispatcher.cpp` *(489 dòng < 500)*: xuất thêm `"drive_fault_pin_active"` & `"drive_fault_latched"` trong `IO_STATE` và đổi `yaml_path.string()` sang `yaml_path.u8string()` trong `SELECT_ROBOT_MODEL` để mở khóa đường dẫn `packages_dir` Unicode trên Windows.
5. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(78 dòng < 100)*: thêm cờ `pin_fault_latched_`.
6. `src/ipc/ControllerDaemonHost.cpp` *(272 dòng < 300)*: reset sạch trạng thái pin lúc khởi tạo phiên và bổ sung `fault_assert` / `fault_release` vào `PollSimPins()`.
7. `tests/test_io_recovery_unicode.cpp` *(314 dòng < 320)*: đủ 4 nhóm R3 (Unit nhả chân E-stop/Servo-Fault không bước `StepCycle` vẫn giữ `FAULT_LATCHED` chặn cứng `START_JOB`/`LOAD_JOB`/`RESUME_JOB`/`JOG_JOINT`/`START_HOMING` cho tới `ACKNOWLEDGE_SAFETY_FAULT` + giữ `JobState::FAULTED` chống auto-resume, Property `1,000` bước chuyển ngẫu nhiên, Subprocess `robotcontroller_daemon` nạp `packages_dir` tiếng Việt `xưởng_hàn_việt/gói_robot_việt` + sim-pins + `300` gói PRNG fuzz 5 biến thể, Timing `snap_p50=0.00 µs, snap_p99=0.10 µs, rtt_p50=177.8 µs, rtt_p99=336.1 µs, sim_pin_cycles=126`).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **TDD RED (`u2_tdd_red.log`):** xác nhận lỗi giữ kẹt `estop_active == true` và thiếu `drive_fault_pin_active` trước khi sửa.
- **Clean Rebuild & CTest (`u2_clean_build.log`, `u2_ctest.log`):** `--clean-first` `0` warning / `0` error; **9/9 CTest PASS**.
- **Zero-Leak Audit (`u2_checks.json`):** **`0` path leaks** trên **171 build files**.
- **Strict Local Gate (`u2_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 19/19 + 4/4` PASS).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/2/1`); `brand-code-reviewer` PASS (`0/0/1`).
  - Vòng 2 (sau khi đóng toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits
- Đóng **`E3-DEBT-01`** và xác nhận E2E **`E3-DEBT-02`** trên chuỗi nhánh isolated.
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
