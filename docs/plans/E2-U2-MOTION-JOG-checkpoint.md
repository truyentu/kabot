# E2-U2-MOTION-JOG checkpoint — Safe Motion-Sim Port, Mode Policy Subset & Jog Runner trên SDK `0.2.0`

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B5 (`E2-APP-B5-V4`), Unit 2/4, `local_commit: true`.
- **Risk:** `R3` (điều phối Jog Joint/Cartesian, mode `MANUAL_T1`/`AUTO`, deadman/stop `STOPPING_HOLD`, và ranh giới `RtCycle::Prepare` + `SafetyShield`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E2-APP-B5-V4/u2-motion-jog-wt/repo-controller-app`, nhánh `e2/app-motion-jog`.
- **Parent commit:** `d2562045a1961cc6ac4fe9cf88db780e0fd80565` (`e2/app-cmake-data`).
- **Local commit:** `51a23f4a8483266fa37e53585d1c60a4b104296d` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `robotcore_kernel 0.2.0` @ `77a145a54b238fb17fd59f9ffd11dac9402d9b0c`.

## Files & Diff Summary (4 files, +795/-0 = 795 lines <= 800, 0 sửa CMakeLists.txt, 0 xóa file)
1. `include/robotcontroller/jobs/MotionSimRunner.hpp` *(99 dòng < 100)*: khai báo `OperationMode` (`MANUAL_T1`, `AUTO`, reject `MANUAL_T2`/`EXT`), `RunnerState`, `MotionStatus`, `IMotionFeedbackPort` / `SimulatedFeedbackPort` và `MotionSimRunner` (`kManualT1MaxScale = 0.25`).
2. `src/jobs/MotionSimRunner.cpp` *(449 dòng < 500)*: dẫn xuất `JointMotionCap6` theo tầm với DH + trần TCP `250 mm/s` (T1), probe `pre_fb` đủ 11 slot trước khi `SyncInitialJoints`, thực thi `StartJogJoint`/`StartJogCartesian` (`PieperIK`) & `StartPlannedTrajectory` (kiểm đủ biên vị trí/vận tốc/gia tốc/jerk cho cả `T1` & `AUTO`), giảm tốc đồng bộ tỷ lệ dưới `Strictness::HARD_REJECT` trong `STOPPING_HOLD` trước khi chốt `RT_OP_HOLD` về `qd == 0`, không tự ghi đè keepalive trong `RunUntilSettled`, và ghi `SafetyEventRecord` cho mọi chu kỳ `verdict != RT_VERDICT_ACCEPT`.
3. `tests/fixtures/robot_package_e2_valid.yaml` *(58 dòng)*: synthetic 6R spherical-wrist fixture bật đủ 5 cờ safety `HARD_REJECT` và 6/6 `max_jerk_deg_s3`.
4. `tests/test_motion_jog_sim.cpp` *(189 dòng < 500)*: kiểm chứng mode policy, Jog Joint/Cartesian, `RequestHoldStop` ở tốc độ cao `> 0.020 rad/s`, deadman watchdog ở tốc độ `> 0.010 rad/s` + `RunUntilSettled` không spoof keepalive, failed reload giữ nguyên trạng thái, `RT_V_ESTOP`/`RT_V_SERVO_FAULT`/`RT_V_STALE_FEEDBACK` và 4 bản ghi `critical_safety.jsonl`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u2_clean_build.log`, `u2_ctest.log`):** `--clean-first` 0 warning / 0 error; **2/2 CTest PASS** (`test_dataplane_jsonl`, `test_motion_jog_sim`).
- **Strict Local Gate (`u2_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS).
- **Zero-Leak Audit (`u2_checks.json`):** **`0` path leaks** trên **69 files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`1/2/1`); `brand-code-reviewer` FAIL (`2/3/1`).
  - Sau khi xử lý triệt để toàn bộ findings và re-verify:
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
