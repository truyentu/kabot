# E2-U3-JOB-LIFECYCLE checkpoint — Waypoint-Job Schema, Preflight & Execution Lifecycle trên SDK `0.2.0`

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B5 (`E2-APP-B5-V4`), Unit 3/4, `local_commit: true`.
- **Risk:** `R3` (quản lý vòng đời Job/Teach `waypoint-job/0.1`, preflight toàn tuyến qua `PieperIK` + `JointPtp6` + `SafetyShield::Verify`, phân quyền `MANUAL_T1`/`AUTO`, và xử lý dừng/lỗi giữa chừng; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E2-APP-B5-V4/u3-job-lifecycle-wt/repo-controller-app`, nhánh `e2/app-job-lifecycle`.
- **Parent commit:** `51a23f4a8483266fa37e53585d1c60a4b104296d` (`e2/app-motion-jog`).
- **Local commit:** `d9c08082ba62255fe321c50ea4b1de00fe8bc32c` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `robotcore_kernel 0.2.0` @ `77a145a54b238fb17fd59f9ffd11dac9402d9b0c`.

## Files & Diff Summary (3 files, +742/-0 = 742 lines <= 800, 0 sửa CMakeLists.txt, 0 xóa file)
1. `include/robotcontroller/jobs/JobManager.hpp` *(89 dòng < 100)*: khai báo `WaypointKind`, `JobState`, `JobStatus`, `ToolFrameSnapshot`, `WaypointSpec`, `WaypointJob`, `JobProgress` và `JobManager` (`kMaxWaypoints = 256`).
2. `src/jobs/JobManager.cpp` *(456 dòng < 500)*: cài đặt chuyển đổi `RotToUnitQuatWxyz` 4 nhánh Shepperd, khóa provenance `teach_robot_name_` / `teach_tool_` cho `teach_waypoints_`, lưu staged-write `*.tmp` -> `rename` không ghi đè/không xóa file, preflight toàn tuyến (`PoseToFkTransform` + `SolvePieperIk6` + `SelectNearestPieperSolution` liên tục nhánh + `PlanJointPtp6` + `VerifyStaticPoseThroughShield` tại đầu mút & 15 điểm nội suy trung gian mỗi chặng), và điều phối `StartJob`/`StepJob`/`PauseJob`/`ResumeJob`/`StopJob` đồng bộ chặt với `MotionSimRunner` kèm bảo toàn `active_corr_id_`.
3. `tests/test_job_lifecycle.cpp` *(197 dòng < 500)*: kiểm chứng teach provenance, round-trip đủ 12 phần tử ma trận 4x4 `FkTransform` ở góc quay lớn (`j6 = +2.20 rad`, `tr <= 0`), từ chối JSON hỏng / quaternion sai / sai version (`krl/1.0`) / sai đơn vị / vượt giới hạn khớp / kỳ dị cổ tay `j5 == 0` / đổi mode `PREFLIGHT_STALE`, dừng ngoài `RequestHoldStop` -> `ABORTED`, E-stop giữa chừng -> `FAULTED` cấm tự resume, và đọc lại `operator_events.jsonl` & `critical_safety.jsonl`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u3_clean_build.log`, `u3_ctest.log`):** `--clean-first` 0 warning / 0 error; **3/3 CTest PASS** (`test_dataplane_jsonl`, `test_job_lifecycle`, `test_motion_jog_sim`).
- **Strict Local Gate (`u3_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS).
- **Zero-Leak Audit (`u3_checks.json`):** **`0` path leaks** trên **81 files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/2/2`); `brand-code-reviewer` FAIL (`0/2/2`).
  - Sau khi xử lý triệt để toàn bộ findings và re-verify:
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
