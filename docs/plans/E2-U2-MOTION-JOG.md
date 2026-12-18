# Plan: E2-U2-MOTION-JOG — Safe Motion-Sim Port, Mode Policy Subset & Jog Runner trên SDK `0.2.0`

Trạng thái: APPROVED_IN_EXECUTION — Batch B5 (`E2-APP-B5-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E2-U2-MOTION-JOG` (Unit 2/4 của Batch B5 `E2-APP-B5-V4`)
- **Risk:** `R3` (điều phối lệnh Jog Joint/Cartesian, mode `MANUAL_T1`/`AUTO`, deadman/stop `RT_OP_HOLD`, và ranh giới `RtCycle::Prepare` + `SafetyShield`; bắt buộc `./scripts/gate_local.sh --strict`, kiểm chứng safety invariants, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3` trước merge/hardware).
- **Base & SDK Baseline:**
  - Parent branch: `e2/app-cmake-data` (`E2-U1-CMAKE-DATA`)
  - Installed relocated SDKs: `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.0` @ `77a145a5`
- **Isolated Worktree / Branch:** `debug_output/E2-APP-B5-V4/u2-motion-jog-wt/repo-controller-app`, nhánh `e2/app-motion-jog` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (4 files trên `repo-controller-app`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng, 0 sửa `CMakeLists.txt`):**
  1. `include/robotcontroller/jobs/MotionSimRunner.hpp` *(mới, < 100 dòng)*
  2. `src/jobs/MotionSimRunner.cpp` *(mới, < 500 dòng)*
  3. `tests/fixtures/robot_package_e2_valid.yaml` *(mới: synthetic 6R spherical-wrist fixture hợp lệ đủ 5 cờ safety `HARD_REJECT` + 6/6 `max_jerk_deg_s3`)*
  4. `tests/test_motion_jog_sim.cpp` *(mới, < 500 dòng)*

## Design & Safety Invariants (`F002`, `F020`, `F021`, `F023` subset, `F050`, `F055`)
1. **Trusted Feedback Authority:** `SimulatedFeedbackPort` là nguồn duy nhất cung cấp `RtFeedbackV1` và các cờ phần cứng tin cậy (`RT_STATUS_ESTOP`, `RT_STATUS_FAULT`). Lệnh ứng dụng/UI **không có phương thức clear** E-stop khi feedback vẫn báo `RT_STATUS_ESTOP`.
2. **Config & Mode Policy (`F002`, `F023`):**
   - `LoadRobotPackageFromFile` chỉ cho phép khi trạng thái `UNCONFIGURED` hoặc `IDLE` (`qd == 0`); từ chối fail-closed nếu đang active motion.
   - `OperationMode` hỗ trợ `MANUAL_T1` (áp trần tốc độ `JointMotionCap6` T1 & `plan_speed_scale <= 0.25`, cho phép Jog) và `AUTO` (cấm Jog trực tiếp, chỉ cho phép chạy trajectory của Job ở U3); `T2` và `EXT` từ chối tường minh `UNSUPPORTED_MODE`.
3. **Every Motion Command Through `RtCycle::Prepare` & `SafetyShield` (`F050`):**
   - `JogJoint` (`F020`) và `JogCartesian` (`F021` qua `ComputeForwardKinematics` + `SolvePieperIk6` + `SelectNearestPieperSolution`) lập quỹ đạo `PlanJointPtp6` dưới `JointMotionLimits6`, thực thi từng bước qua `SampleJointPtp6Step` -> `RtCycle::Prepare` (`override_pct = 1.0f`).
   - `JogStop` hoặc quá hạn deadman/jog-watchdog phát `RT_OP_HOLD` qua `RtCycle::Prepare` giảm tốc an toàn về `qd == 0`.
   - Mọi chu kỳ `verdict != RT_VERDICT_ACCEPT` hoặc `publish == false` tự động ghi `SafetyEventRecord` vào `SessionEventLogger` (D10 + `critical_safety.jsonl`) và chuyển `FAULT_LATCHED` / `HOLD` fail-closed.

## Verification Plan
1. TDD Red → Green trên `test_motion_jog_sim` (load config khi stopped vs reject khi busy, mode `MANUAL_T1`/`AUTO`/`T2`/`EXT`, `JogJoint` & `JogCartesian` valid + unreachable/limit reject, deadman timeout `RT_OP_HOLD`, tiêm `RT_STATUS_ESTOP` & stale feedback fail-closed + kiểm tra `critical_safety.jsonl`).
2. Clean rebuild `--clean-first`, `ctest -C Release` (`2/2` PASS), quét zero-leak, `./scripts/gate_local.sh --strict` PASS, và dual subagent review PASS trước khi local commit trên `e2/app-motion-jog`.
