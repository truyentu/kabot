# Plan — `AI-TEACH-01-CF02` (`R3` — `ScanToWeldCoordinator` & `WorkcellPoseCalibCoordinator`: Full Verified World Capture & Nominal/Observed Pose Separation)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Human Safety Review `R3 Simulation` đã ký duyệt & hợp nhất `--no-ff` vào root `repo-controller-app main @ 2d7a93c` [`2d7a93c53b0ccf32de84c61f1c24264778dfe72a`], `parents: 46d9031 + c19bbaa`, `TREE_EQUAL = True`, `ROOT_POST_DIRTY = 0`, `2/2` Round-2 `VERDICT: READY`, hậu kiểm trực tiếp trên root PASS 100%, `2026-12-15`)
- **Last updated:** 2026-12-15
- **Risk Tier:** `R3` (Safety/World Boundary — bắt buộc 4 nhóm test Unit/Property/Fuzz/Timing + V4 dual read-only review `brand-spec-reviewer` & `brand-code-reviewer` + **HOLD merge vào root `main` chờ Human Safety Review `R3 Simulation`**)
- **Repo / Base / Branch / Worktree / Build:**
  - Repo: `repo-controller-app`, base root `main @ 46d9031` (`46d9031698d0a5e85dcb5ab52ac587e478129d59`)
  - Feature branch: `r3/ai-teach-01-cf02-world-capture`
  - Isolated worktree: `debug_output/AI-TEACH-01/cf02-controller-wt`
  - Isolated build tree: `debug_output/AI-TEACH-01/cf02-build`

## Scope Fence (đúng 4 file được duyệt; `0` sửa `CMakeLists.txt`, `TeachingWorldSnapshot.*`, `WorkcellPoseCalibCoordinator.hpp`, `CollisionPreflightChecker.*`, `BurstPreflightPipeline.*`, `SH01–SH04`, 8 sibling repos, 9 file niêm phong)
1. `[MODIFY] include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` (`< 100 L`, `0 friend class`, `0 <windows.h>`):
   - Bổ sung `ObservedWorkpiecePoseOverlay` (tách `T_base_workpiece_observed`, `observation_revision`, `nominal_calibration_revision`, `scene_revision`, `ts_ns`, `confidence`, `rms_residual_mm`, `valid` khỏi nominal calibration trong `frame_reg_`).
   - Bổ sung `std::string sensor_calibration_id{};` cuối `PendingProposal` (tương thích aggregate init cũ).
   - Bổ sung API: `CaptureVerifiedWorldSnapshot(...) noexcept`, `LastVerifiedWorldSnapshot() const noexcept`, `ClearVerifiedWorldSnapshot() noexcept`, `RecordObservedWorkpiecePose(...) noexcept`, `ObservedWorkpiecePose() const noexcept`, `ClearObservedWorkpiecePose() noexcept`, `NominalCalibrationRevision() const noexcept`.
   - Thêm tham số mặc định cuối `bool mutate_nominal_frame = true` trên `AcceptLocalizedPoseAsWeldJob` / `BuildAndPreflightAcceptedWeldJob` để giữ 100% tương thích ngược legacy `REVIEW_WORKPIECE_POSE` đồng thời mở đường `observation_only: true` không đụng `frame_reg_`.
2. `[MODIFY] src/ipc/ScanToWeldCoordinator.cpp` (`<= 500 L`):
   - Ctor nạp trước `frame_reg_.LoadFromDisk()` trong `try/catch` (tự động đồng bộ `NominalCalibrationRevision()` sau restart nếu đĩa hợp lệ; giữ `loaded_ = false` fail-closed nếu đĩa hỏng).
   - Triển khai `CaptureVerifiedWorldSnapshot(...)`: gọi `BuildVerifiedTeachingWorldSnapshot(...)` trước khi flatten và publish nguyên tử `std::atomic_store_explicit(&verified_world_, ..., memory_order_release)`; tách hoàn toàn khỏi legacy `last_scene_`/`scene_captured_ns_` để không gây freshness restamp, obstacle substitution, `SIMULATION` clock-domain poisoning hay data race.
   - Bảo toàn `CaptureSceneSnapshot()` / `LastScene()` cho legacy consumers; tuyệt đối không nâng `ValidatedSceneView`/`LastScene()` thành `verified_world_`.
   - Triển khai `RecordObservedWorkpiecePose(...)` fail-closed (kiểm `frame_reg_.ListFrames` trước để chặn registry hỏng trên đĩa, `IsSafeCatalogId`, `frame_id != "base"`, `ts_ns > 0`, `confidence ∈ (0,1]`, `rms_residual_mm >= 0`, `VerifyRigidTransformAndInverse`, chuẩn hóa `-0.0 -> +0.0`, khớp `nominal_calibration_revision` nếu khác 0, `observation_revision_seq_` đơn điệu không ABA, không bao giờ gọi `frame_reg_.UpsertFrame`).
   - Xóa `verified_world_` và `observed_pose_overlay_` khi `SELECT_ROBOT_MODEL`; xóa `observed_pose_overlay_` khi nominal calibration thay đổi hoặc positioner xoay (`FINISH_BASE_CALIBRATION`, `CALIBRATE_BASE_INDIRECT_4PT`, `SET_POSITIONER_ANGLE`).
   - Tách rõ `mutate_nominal_frame` trong `BuildAndPreflightAcceptedWeldJob` (tiền kiểm `ListFrames` + `ValidateObservedPoseOverlay` trước `IMPORT_WELD_JOB`, xóa overlay cũ ngay sau `UpsertFrame` khi `mutate_nominal_frame == true`), dùng RAII rollback guard khôi phục `last_scene_`/`pending_` trong `AcceptLocalizedPoseAsWeldJob`, và bổ sung trường đọc-chỉ trên `GET_SCAN_STATE` / `WORKPIECE_POSE_REVIEWED`.
3. `[MODIFY] src/ipc/WorkcellPoseCalibCoordinator.cpp` (`<= 400 L`):
   - Xóa `observed_pose_overlay_` sau khi `CALIBRATE_BASE_INDIRECT_4PT` cập nhật nominal `frame_reg_`.
   - Hỗ trợ cờ tùy chọn `"observation_only"` (boolean chặt) trong `REVIEW_WORKPIECE_POSE` truyền `mutate_nominal_frame = !obs_only` xuống `AcceptLocalizedPoseAsWeldJob` và truyền `sensor_calib_id`; giữ nguyên hành vi legacy khi không truyền `"observation_only"`.
   - Bổ sung telemetry đọc-chỉ của observed pose overlay & verified world vào `GET_WORKCELL_6D_STATE`; dọn `accepted_t_base_wp_` khi `SELECT_ROBOT_MODEL`.
4. `[NEW] tests/test_teaching_world_capture.cpp`:
   - 4 nhóm test `R3`: Unit (full capture trước flatten, golden parity `semantic-world-b22.json`, atomicity khi reject/OOM-free, không nâng `LastScene()`/`SCAN_START`/`LOCATE_WORKPIECE_6D`/`REVIEW_WORKPIECE_POSE` thành verified world, lifetime handle bất biến sau overwrite/clear/`SELECT_ROBOT_MODEL`, tách nominal vs observed overlay qua cả API trực tiếp lẫn daemon IPC `REVIEW_WORKPIECE_POSE(observation_only: true)` và nominal recalibration invalidation, concurrency reader/writer), Property (`>= 1,000` chuyển trạng thái ngẫu nhiên đối chiếu oracle), Fuzz (`>= 10,000` biến thể vào `CaptureVerifiedWorldSnapshot` và `RecordObservedWorkpiecePose`, `0` crash, trạng thái nguyên vẹn khi reject), và Timing (`p50 < 10 µs`, `p99 < 50 µs` trên `LastVerifiedWorldSnapshot()` và `ObservedWorkpiecePose()` / overlay lookup).

## Verification & Governance Gates
- Diff 3 file sản phẩm `<= 250 L` (`<< 800 L`), `ScanToWeldCoordinator.hpp < 100 L`, `ScanToWeldCoordinator.cpp <= 500 L`, `WorkcellPoseCalibCoordinator.cpp <= 400 L`, 100% CRLF, `git diff --cached --check = 0`.
- MSVC 2022 x64 Release `/W4 /WX` `0W/0E` + GCC 14.2 strict PASS.
- `test_teaching_world_capture --gtest_repeat=3` PASS; CTest `A(test_teaching_world_capture)` + `test_teaching_world_snapshot` + `test_scan_to_weld_ipc` + `test_workcell_6d_daemon_ipc` + `AR (7/7)` (`--no-tests=error --timeout 60`) PASS 100%.
- `./scripts/gate_local.sh --strict` (`9/9`) PASS; `sha256sum -c .audit/protected_checksums.sha256 = 9/9 OK`; `9/9` root code repos `dirty = 0`.
- V4 Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Local commit CHỈ trên nhánh feature `r3/ai-teach-01-cf02-world-capture`; **HOLD merge vào root `main`** chờ Human Safety Review (`R3 Simulation`).
