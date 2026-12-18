# Plan — `AI-TEACH-01-CF08C` (`R3` — `TeachingSimTraceReplay` & `TeachingPoseReverification`, Unit 6/12 Mốc `M2`)

- **Trạng thái:** `COMMITTED_ON_ISOLATED_BRANCH_HOLD_HSR_R3_SIM` (Đã hoàn tất triển khai & kiểm chứng 100% PASS theo `D1-A`/`D2-A`/`D3-A`, đạt Round-2 Independent Dual Read-Only Review `2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR / 1 MINOR`], commit cục bộ `1c88aa5062556ec3e5a7515bd61f4d9b30156699` trên nhánh cô lập `r3/ai-teach-01-cf08c-trace-replay` từ `repo-controller-app main @ 1dac9f17457e2b553e3122c885113c5d50d7b127`; **`HOLD` merge vào root `main` chờ Human Safety Review `R3 Simulation`** — xem `docs/plans/AI-TEACH-01-CF08C-checkpoint.md`)
- **Last updated:** 2026-12-18
- **Phân tầng rủi ro:** `R3` (SIM-Only Verified Trace Replay Backend & Post-Approval Pose Drift Reverification: cách ly phần cứng ở mức compile-time trên cả `TeachingTraceReplay.hpp` & `TeachingTraceReplay.cpp` [`0` motion engine / `0` welding command / `0` mutable frame registry], chỉ đọc `TeachingPreviewArtifact` đã xác thực toàn vẹn, tách biệt structural drift vs pose drift theo §1.a.6 & `G5-03`/`G5-04`, bắt buộc reverify trọn vẹn preflight 6 tầng + continuity + branch-flip khi pose phôi dịch trong envelope sau approval và chặn tuyệt đối tái dùng quỹ đạo cũ, dừng tức thì khi Cancel / E-stop với `0` AB-BA deadlock — bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 VERDICT: READY`, `./scripts/gate_local.sh --strict 9/9`, và Human Safety Review `R3 Simulation` trước merge)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit `6/12` của **Mốc `M2`** (`SH08 @ b46bd7c` ✅ → `SH09 @ 059264e` ✅ → `SH10 @ 6170c4a` ✅ → `CF08 @ e3a48ed` ✅ → `CF08B @ 1dac9f1` ✅ → **`CF08C`** → `SH11`, `CF09..CF11`, `SH12`, `SH13`).

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` từ root `main @ 1dac9f17457e2b553e3122c885113c5d50d7b127` (`1dac9f1`, giữ nguyên root sạch untouched).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-cf08c-trace-replay`
  - Worktree: `debug_output/AI-TEACH-01/cf08c-controller-wt`
  - Build: `debug_output/AI-TEACH-01/cf08c-build`
- **Files Allowed (đúng 6 file, `0` sửa `CMakeLists.txt` / `TeachingPreviewWorker` / `TeachingPreviewArtifact` / `TeachingArtifactHasher` / `TeachingIdempotencyStore` / `TeachingOperationTransitions` / `test_teaching_operation_lifecycle` / `test_teaching_idempotency` / 8 sibling code repos / 9 file niêm phong):**
  1. `[NEW] include/robotcontroller/exec/TeachingTraceReplay.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, compile-time hardware-isolated)
  2. `[NEW] src/exec/TeachingTraceReplay.cpp` (`<= 330 L`, compile-time hardware-isolated)
  3. `[NEW] src/exec/TeachingPoseReverification.cpp` (`<= 330 L`)
  4. `[MODIFY] include/robotcontroller/exec/TeachingOperationManager.hpp` (`<= 98 L < 100 L`, `diff <= 8 L`, `0` include mới)
  5. `[MODIFY] src/exec/TeachingOperationManager.cpp` (`<= 498 L < 500 L`, `diff <= 35 L`)
  6. `[NEW] tests/test_teaching_trace_replay.cpp` (đủ 4 nhóm `R3`, không tính vào product diff)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 780 < 800 L`, `.hpp < 100 L`, `.cpp < 500 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check = 0`, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không triển khai `SH11`, `CF09–CF11`, `SH12–SH13`, `FI01–FI07`; giữ nguyên `Blocker B1 = OPEN`, `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.

---

## 2. Khóa Thiết kế (`D1-A`, `D2-A`, `D3-A`)

### `D1-A` — Compile-Time Hardware-Isolated `TeachingTraceReplay.{hpp,cpp}` & Tích hợp Gọn Tương thích Ngược với `TeachingOperationManager`
- Cả `TeachingTraceReplay.hpp` (`< 100 L`) lẫn `TeachingTraceReplay.cpp` (`<= 330 L`) đều cách ly phần cứng ở mức compile-time: không kéo `MotionSimRunner`, `JobManager`, `HybridBurstOrchestrator`, `BoundedAutonomyGateEngine`, `VlaServoStreamEngine`, `BurstStepTrackerN`, `CellSharedContext`, `IWeldProcessPort`, `WeldProcessController`, `ApprovedSkillTemplateRegistry`, `ExternalCalibAndZoneRegistry`, `ToolCatalogRegistry`, `TeachingTransactionJournal`, `ITeachingJournalStorageOps`, hardware ports, `<windows.h>`, hay `<nlohmann/json.hpp>` (chứng minh bằng `22+` SFINAE `!IsComplete` tại `cf08c_header_isolation_check.cpp` và `static_assert` nội tuyến trong `TeachingTraceReplay.cpp`).
- `TeachingOperationManager.hpp` giữ `<= 98 L < 100 L` (`diff <= 8 L`, `0` include mới): chỉ forward-declare `TeachingPoseObservation` & `TeachingPoseReverificationArtifact`, thêm hook ảo có thân mặc định `AuthorizePoseReverifiedReplay(...)` trên `ITeachingReplayBackend` (100% tương thích ngược `CF08`/`CF08B`), và thêm `ReverifyApprovedPose(...)` trên `TeachingOperationManager`.
- `TeachingOperationManager.cpp` giữ `<= 498 L < 500 L` (`diff <= 35 L`): lưu `TeachingPreviewRequest` đã duyệt trong `OpEntry`, điều phối `ReverifyApprovedPose` ngoài `impl_->mtx`, cập nhật `preview_hash` và `reverified_artifact` khi pose drift hợp lệ (chặn tuyệt đối tái dùng `preview_hash` / quỹ đạo cũ tại `StartSimulation` & `GetPreviewArtifact`), và vô hiệu hóa fail-closed sang `INVALIDATED` khi drift ngoài envelope hoặc sai lệch structural/safety.

### `D2-A` — Post-Approval Pose Drift vs Structural Drift Reverification (`TeachingPoseReverification.cpp`, §1.a.6 & `G5-03`/`G5-04`)
- **Phân loại chặt structural drift vs pose drift (§1.a.6):** đối chiếu toàn vẹn `TeachingPreviewContext`, `LoweredTeachingProgram`, `draft_sha256`, toàn bộ 7 structural `TeachingExecutionPins` (`scene_geometry_hash` thuần nominal, 13/13 `WeldRecipe`, `RobotPackage`, `SkillCatalog`, `VerificationPolicy`, `Calibration`), `nominal_calibration_revision` (không cho observation ghi đè nominal calibration), và nếu có `observed_world` thì kiểm chứng `ComputeTeachingSceneGeometryHash` + bất biến cố định `fixtures`/`clamps`/`tables` `<= 1e-12`. Mọi thay đổi structural/calibration/recipe/fixture/clamp/OBB → `STRUCTURAL_OR_CALIBRATION_DRIFT` → thu hồi approval (`WORLD_OR_PIN_DRIFT`) & chuyển operation sang `INVALIDATED`.
- **7 bước Reverification bắt buộc (§1.a.6 lines 452–462):**
  1. Kiểm tra monotonic `observation_revision`, rigid SE(3) (`VerifyRigidTransformAndInverse`, $\det(R)=+1$), provenance (`SIM_FIXTURE`/`SIMULATION` hoặc `CALIBRATED_SCAN`/`MONOTONIC` kèm `confidence`, `rms_residual_mm`, `perception_model_sha256`), freshness (`observed_ts_ns <= now_observation_ns`, `age <= max_observation_age_ns`), và envelope cục bộ $\Delta T_{\text{local}} = T_{\text{nom}}^{-1} T_{\text{obs}}$ nằm trọn trong `TeachingPreviewPoseEnvelope`.
  2. Dịch IR bằng `planning::ApplyWorkpiecePoseShiftToIr(...)` và kiểm `ValidateTeachingRestrictedIr` + khớp hoàn toàn `WELD_BARRIER`.
  3. Dịch OBB thuộc phôi qua `planning::BuildShiftedTeachingCornerWorld(...)`.
  4. Giữ nguyên tuyệt đối `fixtures`, `clamps`, `tables` cố định.
  5. Chạy lại toàn bộ 6 tầng `RunBurstPreflightPipeline` (`REQUIRED_VERIFIED_WORLD`, `is_t1_mode = true`, T1 `<= 250 mm/s`, collision `FULL_TRAJECTORY`, workspace zones `CLEAR`, `SafetyShield` `ACCEPT`, singularity enabled) nối chuỗi `cur_q` qua các burst kèm kiểm liên tục biên khớp & 5-checkpoint branch-flip so với nominal.
  6. Sinh `TeachingPreviewArtifactHandle` thực thi mới qua `detail::BuildPassPreviewArtifact` (`0` nhân bản ODR `TeachingPreviewTraceStore`) và niêm phong SHA-256 `TeachingPoseReverificationArtifact` gắn chặt `approval_id`, `approved_preview_hash`, `reverified_preview_hash`, `reverified_trajectory_digest_sha256`, và `observation_revision`.
  7. Giữ design approval (`APPROVED_SIM`), nhưng khóa cả `TeachingOperationManager` lẫn `TeachingSimTraceReplay` **chỉ** chấp nhận `reverified_preview_hash` / quỹ đạo mới vừa kiểm chứng — từ chối mọi nỗ lực replay bằng `preview_hash` / trajectory tại pose cũ hoặc `observation_revision` cũ.

### `D3-A` — Verified-Trace-Only SIM Replay, Simulation Clock, Visual Timeline Markers & Zero-Deadlock Stop/E-stop Precedence
- `TeachingSimTraceReplay` (`ITeachingReplayBackend`) chỉ đọc mẫu quỹ đạo `q_rad`/`qd_rad_s`/`path_s_mm` và `TeachingSimulationTimelineMarker` từ `TeachingPreviewArtifact` đã qua `VerifyTeachingPreviewArtifactIntegrity` và khớp cryptographic binding với `TeachingApprovalTransaction` (hoặc `TeachingPoseReverificationArtifact` mới nhất); kiểm mọi mẫu finite, `0` digital I/O trigger mask, `0` arc switch, và giới hạn `1` active SIM replay trên mỗi workcell.
- `WELD_BARRIER` chỉ phát timeline marker mô phỏng (`ARC_START_MARKER` / `ARC_END_MARKER` cập nhật trạng thái hiển thị 3D `sim_arc_visual_active` & `active_recipe_id`), **`0` lệnh xuống motion engine hoặc welding controller**.
- Hỗ trợ đồng hồ mô phỏng tất định `MANUAL_STEP` (`StepReplay`) và Non-RT worker `ASYNC_SIM_CLOCK` (`1` luồng/workcell, cooperative stop trước từng mẫu/batch, self-join/self-wait safe), cung cấp snapshot đọc-chỉ `GetReplaySnapshot` và đọc chunk `<= 65536 B` `ReadVerifiedReplayChunk` (chặn đọc stale sau `STOPPED`/`FAULTED`).
- Tách khóa tuyệt đối: `TeachingOperationManager` không giữ `impl_->mtx` khi gọi `ITeachingReplayBackend`; `TeachingSimTraceReplay` không giữ mutex nội bộ khi gọi `CompleteReplay` / `AcknowledgeReplayStopped` → `0` AB-BA deadlock, dừng tức thì trên `CancelOperation` (`REPLAYING -> CANCELLING -> CANCELLED`, `0` publish `COMPLETED` sau cancel) và `OnSafetyInterlock` E-stop (`REPLAYING -> INVALIDATED`, `0` auto-resume).

---

## 3. Kế hoạch Kiểm chứng `R3`
1. **Hygiene & Compile-Time Isolation:** đúng 6 file, `PRODUCT_DIFF_LINES <= 780 < 800 L`, `.hpp < 100 L`, `.cpp < 500 L` (`TeachingTraceReplay.cpp <= 330 L`, `TeachingPoseReverification.cpp <= 330 L`, `TeachingOperationManager.hpp <= 98 L` diff `<= 8 L` `0` include mới, `TeachingOperationManager.cpp <= 498 L` diff `<= 35 L`), `100%` CRLF, `0` forbidden tokens, `cf08c_header_isolation_check.cpp` (`22+` SFINAE `!IsComplete` + macro guards), `git diff --check = 0`.
2. **GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`):** `100% PASS`.
3. **MSVC 2022 x64 Release `/W4 /WX`:** build `29/29` targets `0W/0E` trong `debug_output/AI-TEACH-01/cf08c-build`.
4. **4 nhóm test `R3` (`test_teaching_trace_replay --gtest_repeat=3`):**
   - **Unit:** nominal E2E `Create -> Validate -> Preview -> BeginApproval -> CommitApproval -> StartSimulation -> Replay -> COMPLETED` khớp từng mẫu & `trajectory_digest_sha256` + `ReadVerifiedReplayChunk` + visual `ARC_START_MARKER`/`ARC_END_MARKER` (`0` motion/weld commands); tamper artifact/approval/workcell-busy reject; post-approval pose drift trong envelope giữ design approval (`APPROVED_SIM`), tạo artifact mới gắn `observation_revision`, chặn tuyệt đối replay bằng `preview_hash`/trajectory cũ (kể cả multi-step `obs_rev 1 -> 2`), dịch đúng OBB phôi & giữ cố định fixture/clamp; chặn fail-closed `INVALIDATED` cho pose ngoài envelope (6 trục), non-rigid/reflection SE(3), stale observation, bad provenance/confidence/RMS/unapproved model hash, va chạm với clamp cố định tại pose mới, và structural/recipe/calibration/fixture drift (`G5-03`/`G5-04`), kèm bảo vệ ownership/anti-oracle chống `TEACHING_PROPOSAL_ONLY` & HMI khác; async worker replay + concurrent `CancelOperation` race (`0` `COMPLETED` sau cancel) + concurrent `OnSafetyInterlock` E-stop (`0` mẫu phát thêm sau stop, `0` auto-resume) + idempotency dedup `StartSimulation` (`started_count == 1`).
   - **Property:** `>= 512` kịch bản ngẫu nhiên kiểm tra phân loại pose drift trong/ngoài envelope, bất biến cố định fixture/clamp, monotonic `observation_revision`, cấm tái dùng trajectory cũ, và parity từng mẫu replay vs verified artifact.
   - **Fuzz:** `>= 12,000` (`>= 10,000`) biến thể đối nghịch trên ma trận SE(3) (`NaN`/`Inf`/singular/reflection/non-zero bottom row), provenance/timestamps/revisions, tampered artifacts/chunks, và interleaving step/stop/chunk commands (`0` crash / `0` throw / `0` bypass).
   - **Timing:** đo bền vững `replay_start`, `replay_step_100`, `chunk_read`, `pose_reverify_fast_reject`, và `pose_reverify_valid_pass` (`0` nới ngưỡng).
5. **Regression & Gates:** `test_teaching_idempotency --gtest_repeat=3`, `test_teaching_operation_lifecycle --gtest_repeat=3`, `test_teaching_approval_atomicity --gtest_repeat=3`, CTest `27/27` (`AR 7/7` + `20` teaching suites, `LEAKED_DAEMON_PROCS = 0`), `./scripts/gate_local.sh --strict` (`9/9`).
6. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`), tái kiểm chứng toàn phần sau lần sửa cuối.
7. **1 Local Commit** trên `r3/ai-teach-01-cf08c-trace-replay`, **`HOLD` merge** vào root `repo-controller-app main @ 1dac9f1` chờ Human Safety Review (`R3 Simulation`).
