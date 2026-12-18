# Plan: E2-U3-JOB-LIFECYCLE — Waypoint-Job Schema, Preflight & Execution Lifecycle trên SDK `0.2.0`

Trạng thái: APPROVED_IN_EXECUTION — Batch B5 (`E2-APP-B5-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E2-U3-JOB-LIFECYCLE` (Unit 3/4 của Batch B5 `E2-APP-B5-V4`)
- **Risk:** `R3` (quản lý vòng đời Job/Teach, kiểm tra preflight toàn tuyến trước khi chạy `AUTO`, phân quyền mode và xử lý dừng khẩn/lỗi giữa chừng; bắt buộc `./scripts/gate_local.sh --strict`, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3` trước merge/hardware).
- **Base & SDK Baseline:**
  - Parent branch: `e2/app-motion-jog` (`E2-U2-MOTION-JOG`)
  - Installed relocated SDKs: `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.0` @ `77a145a5`
- **Isolated Worktree / Branch:** `debug_output/E2-APP-B5-V4/u3-job-lifecycle-wt/repo-controller-app`, nhánh `e2/app-job-lifecycle` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (3 files trên `repo-controller-app`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng, 0 sửa `CMakeLists.txt`):**
  1. `include/robotcontroller/jobs/JobManager.hpp` *(mới, < 100 dòng)*
  2. `src/jobs/JobManager.cpp` *(mới, < 500 dòng)*
  3. `tests/test_job_lifecycle.cpp` *(mới, < 500 dòng)*

## Design & Safety Invariants (`F026`, `F029`, `F031`–`F034`, `F036`–`F037`)
1. **Explicit Policy for `F034` & Provenance (`waypoint-job/0.1`):** Không ngầm thêm ngôn ngữ lập trình robot (KRL/G-code giữ `DEFER`). Định dạng Job JSON versioned `waypoint-job/0.1` bắt buộc khai báo tường minh `robot_name`, `tcp_id`, `frame_id` (`"base"`), `units` (`length: "mm"`, `angle: "rad"`) và danh sách waypoints (`JOINT` 6 trục rad hoặc `CARTESIAN` xyz mm + unit quaternion wxyz). Lưu bền vững theo staged-write (`*.tmp` -> `rename`, `0` xóa file).
2. **Mandatory Preflight Before Execution (`F031`):**
   - `LoadAndPreflightJob` đối chiếu khớp `robot_name` & active `tcp_id`, giải thử toàn bộ Cartesian waypoints bằng `PoseToFkTransform` + `SolvePieperIk6` + `SelectNearestPieperSolution` (liên tục nhánh từ chặng trước), lập thử `PlanJointPtp6` từng chặng và kiểm tĩnh qua `SafetyShield::Verify` trước khi cấp trạng thái `PREFLIGHT_OK`.
   - `StartJob` bắt buộc `OperationMode::AUTO` (hoặc dry-run T1 khi chỉ định rõ) **và** trạng thái `PREFLIGHT_OK`; từ chối mọi Job chưa qua preflight hoặc khi robot đã đổi cấu hình sau lúc preflight.
3. **Lifecycle & Fault Authority (`F032`, `F037`):**
   - Hỗ trợ đầy đủ `StartJob` / `StepJob` / `PauseJob` / `ResumeJob` / `StopJob` kèm tiến độ `JobProgress` và ghi `OperatorEvent` (D7).
   - Khi `PauseJob` hoặc `StopJob`, phát `RT_OP_HOLD` qua `MotionSimRunner` giảm tốc về `qd == 0`; khi gặp `RT_STATUS_ESTOP` / `SAFETY_REJECT`, chốt `JobState::FAULTED` và cấm `ResumeJob` tự động.

## Verification Plan
1. TDD Red → Green trên `test_job_lifecycle` (record/save/load round-trip, corrupt/wrong-version/wrong-units/wrong-robot reject, preflight reject cho điểm unreachable/vượt giới hạn, `START`/`PAUSE`/`RESUME`/`STOP` transitions, E-stop giữa chừng -> `FAULTED` không thể resume mù).
2. Clean rebuild `--clean-first`, `ctest -C Release` (`3/3` PASS), quét zero-leak, `./scripts/gate_local.sh --strict` PASS, và dual subagent review PASS trước khi local commit trên `e2/app-job-lifecycle`.
