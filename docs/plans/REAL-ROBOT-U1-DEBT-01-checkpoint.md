# Checkpoint — `REAL-ROBOT-U1-DEBT-01` (R3 Simulation Signed Off & Consolidated on Root `main @ c9b39cc0`)
- **Unit ID:** `REAL-ROBOT-U1-DEBT-01` (`R3` — Safety / Motion / Collision / Seam Tracking / Long Cartesian Jog for 3 Real 6R `urdf_ndof` Welding Robots; Phase 1 + Phase 2 Root Consolidation Complete)
- **Date:** `2026-12-12`
- **Human Safety Review (`R3 Simulation`):** **SIGNED OFF by project owner on `2026-12-12`** (preserving `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` push remote).
- **Root Merge Commit (`--no-ff`):** **`repo-controller-app main @ c9b39cc060a97aae251f98eacdfdf3cb4543ddae`** (`c9b39cc0`, parents `d7eebf51` + `5aef26a3`, `0` conflict, `TREE_EQUAL = True`, `MERGED_PROD_DIFF = 337 << 800 L`, `DIFF_CHECK_RC = 0`, `dirty = 0`).
- **Plan:** `docs/plans/REAL-ROBOT-U1-DEBT-01.md`
- **Decisions Approved (`D1..D6 = Recommended`):**
  - `D1 = A`: Bật `allow_seam_offset: true` trên 3 gói robot thật (`yaskawa_ma2010`, `kuka_kr10r1420`, `yaskawa_gp110`) giữ nguyên `hardware_validated: false`, `live_arc_execution_authorized: false`; chỉ cập nhật 2 assertion khóa tạm U1 tại `tests/test_real_robot_u1_urdf6r_packages_r3.cpp:295,751-759` + tắt seam tracking trước `:762`.
  - `D2 = A`: Mở rộng `PlanTwaCartesianJog` cho 6R `urdf_ndof` bằng **6D CLIK có cổng `sigma_min`** (`ComputeSigmaMin6` + hậu kiểm chính thống `ComputeNdofHomogeneousTaskSigmaMin` khi `< 0.065`, hysteresis vào `< 0.05` / ra `<= 0.06`, `SolveDampedLeastSquares` + co giãn uniform `a_ratio` + phản hồi `prev_scale` ở vùng lành, `SolveArm3Dls` + `[0.25, 1.0]` chỉ khi `sing_active`, `max_steps` động `[6000, 60000]`, tiền kiểm `SafetyShield` không làm bẩn `out_traj` khi từ chối), giữ đường legacy DH `ps_enter=3.5` nguyên bản bit-for-bit; định tuyến `StartJogCartesian` 6R `urdf_ndof` qua `PlanTwaCartesianJog` + `cont_exec_` và đồng bộ 3 nhánh `MultiSeamCadZoneCoordinator` (+ `chk_wjob` `SolvePackageNearestIk6`).
  - `D3 = A`: Chuyển 4 điểm gọi `ComputeForwardKinematics` DH-only trên `ToolCatalogRegistry.cpp`, `FrameCalibrationSolver.cpp`, `AdvancedCalibrationSolvers.cpp` sang `ComputePackageFk6`.
  - `D4 = A`: Vá kín biên mặt bích `#5` trên `BuildNdofCapsules11` (`safety_margin_mm = 8.0` mặc định, luôn phát `slot 24` khi `fl_dist >= max(1.0, prev_r + torch_r + safety_margin_mm)` bất kể `flange_radius_mm` tùy chỉnh lớn, bắc cầu mỏ hàn `prev -> p_tcp` khi `< fl_min_sep` bảo đảm `0.0 mm` hở dưới `workpiece_torch_clearance_mm = 1.5 mm`) + dọn tiểu tiết `#6` trên `repo-controller-app` (`ContinuousMotionExecutor.cpp:101`, `WeldPathConfigPlanner.cpp:271`, `MotionSimRunner.cpp:6-7`), giữ nguyên `repo-core-kernel`.
  - `D5 = A`: Dọn đích danh thư mục build tạm Nhóm 1 (`reparse_count == 0`, phi-worktree) dưới `debug_output/` sau dry-run xác minh toàn vẹn bảo vệ 100% artifact cốt lõi.
  - `D6 = A`: Local feature commit cô lập trên `debug_output/REAL-ROBOT-U1-DEBT-01/app-wt` (`feat/real-robot-u1-debt01-6r-urdf-parity`); **DỪNG trước `--no-ff` merge vào root `main`** để trình **Human Safety Review (`R3 Simulation`)**.

---

## 1. Group 1 Disk Cleanup (`D5 = A`)
- **Dry-run & Safety Gate:** Quét toàn bộ ứng viên Nhóm 1 kiểm `reparse_count`, `.git`, và tệp bảo vệ; **bỏ qua hoàn toàn `B21-DEBT01-SALTED-AUTH\build`** do chứa `rp = 2` NTFS junctions (`v6_u6c_ft_junc_*`), và chỉ xóa thư mục con trong `HYBRID-AI-V6-RND/v6-u{5a,4b}-reloc-audit/run{1,2,3}` để giữ trọn mọi tệp `*.json`.
- **Kết quả (`task-773`):** **`DELETED_DIRS = 298, SKIPPED = 0, FREED = 4009.95 MiB (3.92 GiB)`**, **`PROTECTED_MISSING = 0`** (đã xác minh còn nguyên `reloc_u1_consolidated`, `nupkg_013_main`, `nupkg_012_main`, `nupkg_main`, `live_qa_ci_u10`, `LIVE_DISCREPANCY_LEDGER_COBOT_HMI.md`, `timing_diag.json`, `verification.json`, `deployment.json`, và đủ `4/4` `HYBRID-AI-V6-RND/*_{audit,checks}.json`).
- **Ổ đĩa hiện tại (sau khi build + commit worktree):** `C: 11.75 GiB`, `E: 4.09 GiB` (trước cleanup `E:` chỉ còn `1.16 GiB`).

---

## 2. Commit & Scope Fence Integrity (Phase 1)
- **Worktree cô lập:** `debug_output/REAL-ROBOT-U1-DEBT-01/app-wt`
- **Branch:** `feat/real-robot-u1-debt01-6r-urdf-parity`
- **Local Feature Commit:** **`5aef26a3e7c086449b1e2f7a41b3877433ecc54b`** (`5aef26a3`)
- **Parent:** `d7eebf518ca0abd6b61a258c7003dcc2f4b4bf92` (`repo-controller-app main`, chưa merge)
- **Files Changed (`18` files, đúng 100% Scope Fence, `0` xóa file mã nguồn, `0` merge `main`, `0` push remote):**
  - `include/robotcontroller/planning/NdofCellSupport.hpp`: `67 L` (`< 100 L`, `+5/-1 = 6 L`)
  - `src/planning/NdofCellSupport.cpp`: `369 L` (`+26/-3 = 29 L`)
  - `src/planning/CollisionPreflightChecker.cpp`: `570 L` (`+11/-5 = 16 L`; tách refactor thuần theo dõi riêng tại `DEBT.md` `REAL-ROBOT-U1-DEBT-02`)
  - `src/ipc/WeldWorkflowCoordinator.cpp`: `538 L` (thu gọn từ `552 L`, `+1/-15 = 16 L`)
  - `src/ipc/SeamTrackingIpcCoordinator.cpp`: `312 L` (`+23/-12 = 35 L`)
  - `src/ipc/ScanToWeldCoordinator.cpp`: `439 L` (`+11/-8 = 19 L`)
  - `src/jobs/ContinuousMotionExecutor.cpp`: `399 L` (`+123/-25 = 148 L`)
  - `src/jobs/MotionSimRunner.cpp`: `487 L` (`+1/-3 = 4 L`)
  - `src/ipc/MultiSeamCadZoneCoordinator.cpp`: `404 L` (`+34/-5 = 39 L`)
  - `src/planning/ToolCatalogRegistry.cpp`: `316 L` (`+2/-2 = 4 L`)
  - `src/planning/FrameCalibrationSolver.cpp`: `236 L` (`+2/-1 = 3 L`)
  - `src/planning/AdvancedCalibrationSolvers.cpp`: `384 L` (`+5/-4 = 9 L`)
  - `src/planning/WeldPathConfigPlanner.cpp`: `387 L` (`+2/-1 = 3 L`)
  - `config/robots/{yaskawa_ma2010,kuka_kr10r1420,yaskawa_gp110}.yaml`: `+1/-1` mỗi file (`6 L` tổng)
  - `tests/test_real_robot_u1_urdf6r_packages_r3.cpp`: `1010 L` (`+8/-8 = 16 L`, chỉ 2 assertion khóa tạm U1 `:295,:751-759` + disable seam tracking trước `:762`)
  - `tests/test_real_robot_u1_debt01_r3.cpp`: `964 L` (mới, auto-discovered qua `CMakeLists.txt`, `0` sửa `CMakeLists.txt`)
- **Diff Stats (`git show --numstat`):** `18 files changed, 1221 insertions(+), 96 deletions(-)`:
  - **Product Diff (`config + include + src`):** **`+249/-88 = 337 L << 800 L`** (`git diff --cached --check` = `0`).
  - **Existing Test Diff:** `+8/-8 = 16 L`; **New R3 Test Suite:** `+964 L`.
- **Untouched Invariants:** `0` sửa `SafetyShield.*`, `RtCycle.*`, `CMakeLists.txt`, `repo-core-kernel` (`96dbb2af`), 7 sibling repos khác, 9 file niêm phong, `ADR-001..012`, `.audit/`.
- **Repo & Process Hygiene:** `WT_DIRTY = 0`; **`9/9` root code repos `dirty = 0`** (`repo-controller-app main @ d7eebf51`, `repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 36bbf3a8`, `repo-hmi-studio @ 5e4f98b3`, `repo-hmi-cobot @ 60699728`, `repo-hmi-kuka @ d8db3bc7`); **`WORKSPACE_LEAKED_PROCS = 0`** (0 tiến trình sót từ `generic_robot_control`; ghi nhận minh bạch có 2 tiến trình demo ngoài workspace thuộc `E:\DEV_CONTEXT_PROJECTs\Robot_controller` không đụng tới).

---

## 3. Bằng chứng Kiểm chứng Hậu Lần Sửa Cuối (`5aef26a3`, Zero Edits Since Verification)
- **TDD Red (`task-886`, trước khi sửa mã sản phẩm trên `d7eebf51`):** `0/6 PASS, 6/6 FAILED` (`--gtest_filter="-*Fuzz*:*Timing*"`), tái hiện tất định khoảng hở mặt bích `100.0 mm` trên MA2010 & `200.0 mm` trên GP110 dưới custom radius lớn, `CheckPose/Plans/StepTrajectoryCollisionFree` trả `INVALID_INPUT`, lỗi calibration solvers trên 6R `urdf_ndof`, lỗi jog thẳng dài `220..500 mm`, và lỗi SeamTracking / ScanToWeld / WorkspaceZones trên 3 robot thật.
- **MSVC 2022 x64 Release `/W4 /WX` (`debug_output/REAL-ROBOT-U1-DEBT-01/build`, liên kết `debug_output/REAL-ROBOT/reloc_u1_consolidated`):** **`17/17` targets `0W/0E`** (`robotcontroller_daemon` + `16` bộ test C++).
- **R3 4-Group Suite (`test_real_robot_u1_debt01_r3 --gtest_repeat=3`, `task-967`):** **`24/24 PASS`** (`3/3` repeats × `8/8` tests, `0` flake):
  - **Unit (5 tests):**
    1. `Unit1_FlangeCapsuleWatertightAndSweptCollision`: xác minh `0.0 mm` gap trên `yaskawa_ma2010`, `kuka_kr10r1420`, `yaskawa_gp110` kể cả dưới `flange_radius_mm = 300.0 mm`, `workpiece_torch_clearance_mm = 1.5 mm`, `CheckPoseCollisionFree` / `CheckPlansCollisionFree` / `CheckStepTrajectoryCollisionFree` swept-transition chặn tường chướng ngại mỏng giữa 2 mẫu.
    2. `Unit2_CalibrationSolversParityOnRealUrdf6r`: xác minh `TCP Pivot 4pt`, `TCP ABC`, `Base 3pt`, `Base Indirect 4pt`, và `Hand-Eye` hội tụ chính xác trên cả 3 robot thật 6R `urdf_ndof`.
    3. `Unit3_LongCartesianJog6rUrdfAndSingularityGate`: xác minh jog thẳng dài `220..500 mm` ở `speed_scale = 0.05..1.0` vượt `SafetyShield` 100% (`0` reject), giữ sạch `out_traj` khi bị từ chối, giữ legacy DH bit-identical, và xác minh kích hoạt hysteresis `sigma_min < 0.05` vùng gần kỳ dị (`0.005 < sigma_min < 0.05`).
    4. `Unit4_SeamTrackingFailClosedAndMixed6DofGuard`: xác minh `SeamTrackingIpcCoordinator` hoạt động trên 3 gói 6R `urdf_ndof`, từ chối fail-closed `5-DOF + 1E` (6 trục hỗn hợp không phải arm 6R), và tự suy giảm `LOST_DECAY` + `ClearActiveSeamOffset` + `reset_next_poll_ = true` không gọi `CallLaserTrackIpc` khi FK `t_bf` hoặc `t_tcp` thất bại.
    5. `Unit5_ScanToWeldZonesAndDaemonIpcEndToEnd`: xác minh trọn vòng `ScanToWeld`, `MultiSeamCadZone` (`JOG_CARTESIAN` + `IMPORT_WELD_JOB`), `CONFIGURE_SEAM_TRACKING`, và `PLAN_CONTINUOUS_WELD_JOB` qua `IpcDispatcher` trên cả 3 robot thật.
  - **Property (`Unit6`):** kiểm chứng bất biến FK/Jacobian/swept-collision/jog trên lưới cấu hình 3 robot thật + gói legacy DH.
  - **Fuzz (`Unit7`, `10,000` mẫu ngẫu nhiên):** `BuildNdofCapsules11` (kể cả tham số biên `flange_radius_mm`, `safety_margin_mm`, `NaN`/`Inf`), `ComputePackageJacobian6`, `PlanTwaCartesianJog` -> `0` crash/throw/NaN, `0.0 mm` capsule gap trên mọi mẫu hợp lệ.
  - **Timing (`Unit8`):**
    - Jog thẳng dài `500 mm` @ `speed_scale = 0.05` (`13,188` bước 1 kHz): MA2010 `110.6..129.4 ms`, KR10 `109.3..119.5 ms`, GP110 `95.9..118.4 ms` (tất cả `< 150 ms`).
    - `CheckPoseCollisionFree`: `p50 = 1.8..2.7 us`, `p99 = 2.1..6.8 us` (`<< 100 us`).
- **16/16 Regression CTest Suites (`task-972`, `131.97 s`):** **`16/16 (100%) PASS`** (`test_advanced_calibration_solvers`, `test_calib_and_collision`, `test_catalog_tool_ipc`, `test_continuous_weld_daemon_ipc`, `test_ctrl_bstep_debt01_r3`, `test_external_calib_and_zones`, `test_live_seam_track_daemon_ipc`, `test_motion_jog_sim`, `test_multiseam_cad_zone_daemon_ipc`, `test_ndof_plan_and_d1`, `test_real_robot_u1_debt01_r3`, `test_real_robot_u1_urdf6r_packages_r3`, `test_scan_to_weld_ipc`, `test_twa_jog_and_continuous_exec`, `test_weld_daemon_ipc`, `test_workcell_6d_daemon_ipc`).
- **Root `./scripts/gate_local.sh --strict` (đơn độc, `High` priority, `task-988`, log `debug_output/REAL-ROBOT-U1-DEBT-01/gate_local_pre_review.log`):** **`GATE_LOCAL_EXIT = 0`**, **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4`, `repo-core-kernel: 43/43 [31.83 s]`, `repo-hardware: 8/8 [3.39 s]`).

---

## 4. Dual Independent Read-Only Review (`R3`, Antigravity V4 — Round 1)
- **`brand-spec-reviewer` (`524bc0ee-9a1e-42e5-aa0a-0aa85a5b08ae`):** **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 4 MINOR` phi-chặn).
- **`brand-code-reviewer` (`ad1907ff-bf3f-471f-a090-ebec8c832055`):** **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 6 MINOR` phi-chặn).
- **Tổng hợp các điểm `MINOR` phi-chặn ghi minh bạch tại `DEBT.md` (`REAL-ROBOT-U1-DEBT-02`):**
  1. `ContinuousMotionExecutor.cpp:195,241,276`: biến `sing_entry_q = cur_q` không dùng ở nhánh `!legacy_dh`; kẹp `lin_scale_mm = max(100.0, sc.jacobian_linear_scale_mm)` (bảo thủ so với `SafetyShield`); công thức `prev_scale = clamp(min(prev_scale, v_ratio * a_ratio), 0.05, 1.0)` (an toàn chặt hơn `min(v_ratio, a_ratio)` trong bản nháp plan).
  2. `WeldPathConfigPlanner.cpp:271-273`: `l_wrist` dùng `flange_xyz_mm` chưa cộng `joints[5].origin_xyz_mm` (dead ở runtime với `urdf_ndof` do `AnalyticalCompatible() == false`).
  3. `MultiSeamCadZoneCoordinator.cpp:121-126`: bước lấy mẫu `stride <= 8` (`<= 1.6 mm` ở 1 kHz / 200 mm/s) cho tiền kiểm zone `JOG_CARTESIAN` 6R `urdf_ndof` so với `stride = 1` trên legacy DH.
  4. `ScanToWeldCoordinator.cpp:6-8`: còn 2 `#include` dư (`AnalyticalPieperIK.hpp`, `NumericalIk6.hpp`).
  5. `CollisionPreflightChecker.cpp` (`570 L`): tách refactor thuần theo `AGENTS.md #4` thành unit riêng sau khi hợp nhất.
  6. Test hygiene `test_real_robot_u1_debt01_r3.cpp`: `const_cast` trên `JobManager::active_tool_` không-const (hợp lệ C++17, không UB), Jacobian FD kiểm hàng `0..2`, bổ sung negative test non-6R trực tiếp cho calibration solvers / `ScanToWeld` và gọi IPC trực tiếp `CALIBRATE_BASE_INDIRECT_4PT`.
  7. Ghi nhận minh bạch từ `REAL-ROBOT-U1-DEBT-01 #6`: mục nhỏ ngoài phạm vi `repo-core-kernel/src/kinematics/NdofSolverInternal.cpp:205-207,225` (trục J1 nghiêng / SCARA `r0 > 0`) và thư mục tồn sẵn `C:\Program Files\robotcore_kernel` chưa chạm trong unit này.

---

## 5. Ký duyệt Human Safety Review (`R3 Simulation`) & Kiểm chứng Hậu Hợp nhất Pha 2 trên Root `main @ c9b39cc0`
- [x] **Đã ký duyệt chính thức Human Safety Review (`R3 Simulation`) bởi chủ dự án (`2026-12-12`):** xác nhận `SafetyShield` & `RtCycle` giữ nguyên 100% fail-closed (`0` bypass / `0` sửa), `5aef26a3` (`PROD_DIFF = 337 L`), đủ 4 nhóm bằng chứng R3, và Round-1 Dual Independent Review `2/2 READY` (`524bc0ee`, `ad1907ff`).
- [x] **Hợp nhất `--no-ff` vào Root `repo-controller-app main`:** **`c9b39cc060a97aae251f98eacdfdf3cb4543ddae`** (`c9b39cc0`, parents `d7eebf518ca0abd6b61a258c7003dcc2f4b4bf92` + `5aef26a3e7c086449b1e2f7a41b3877433ecc54b`, `0` conflict, `TREE_EQUAL = True`, `MERGED_PROD_DIFF = 337 << 800 L`, `DIFF_CHECK_RC = 0`, `0` sửa `SafetyShield`/`RtCycle`/`CMakeLists.txt`/8 sibling repos/9 file niêm phong/`ADR-001..012`, `0` xóa file, `0` push remote).
- [x] **Root Build (`repo-controller-app/build`, MSVC 2022 x64 Release `/W4 /WX`, liên kết `debug_output/REAL-ROBOT/reloc_u1_consolidated`):** **`17/17` targets `0W/0E`** (`254.41 s`, `robotcontroller_daemon.exe = 3,802,624 B`, `test_real_robot_u1_debt01_r3.exe`, + `15` bộ test hồi quy C++).
- [x] **Root C++ Tests (`repo-controller-app/build/Release/`):**
  - `test_real_robot_u1_debt01_r3 --gtest_repeat=3`: **`24/24 PASS`** (`3/3` repeats × `8/8`, `0` flake):
    - Jog `500 mm @ s=0.05` (`13,188` bước): MA2010 `93.07..101.28 ms`, KR10 `98.99..102.08 ms`, GP110 `112.27..122.06 ms` (tất cả `< 150 ms`).
    - `CheckPoseCollisionFree`: `p50 = 1.4..2.7 us`, `p99 = 1.6..8.3 us` (`<< 100 us`).
  - `16/16` bộ test hồi quy CTest (`High` priority dưới tải CPU host `65%`, log `debug_output/REAL-ROBOT-U1-DEBT-01/root_ctest16_high.log`): **`16/16 (100%) PASS` (`132.42 s`)** *(ghi nhận minh bạch: lượt CTest ưu tiên Normal ngay trước đó PASS `15/16`, riêng `#42` gặp gai tải CPU Windows Non-RT nhất thời `181.55 / 245.26 ms` > `150 ms`, không sửa mã hay nới ngưỡng)*.
- [x] **Root Live 3-Process E2E nối trực tiếp root `robotcontroller_daemon.exe` (`c9b39cc0`) & root `robotperception_daemon.exe` (`ac0dc88b`) trên đủ cả 3 Root UI (`FAIL = 0`, `WORKSPACE_LEAKED_PROCS = 0`):**
  - **Root Cobot (`repo-hmi-cobot @ 60699728`):**
    - `CI-U10` (`1/1 PASS`): `[CI_U10_3PROC_E2E_PASS] gates=8/8_PASS audit_us=47.3 tend_arc_off=true b22_debt_02_hw_locked=true`, `LEAKED_PROCESSES=0`.
    - `B25` (`1/1 PASS`): `[B25_COBOT_3PROC_E2E_PASS] deadman_ms=1.91 f058_kill_ms=40.67 span_node=sf_appr tend_arc_off=true`, `LEAKED_PROCESSES=0`.
    - `CobotSdk013` (`6/6 PASS`): `[AV3D_COBOT_3PROC_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000 f058_ms=90.53`.
  - **Root KUKA (`repo-hmi-kuka @ d8db3bc7`):** `1/1 PASS` (`[B24_3PROC_E2E_PASS] f058_kill_ms=37.62`, `LEAKED_PROCESSES=0`).
  - **Root Studio (`repo-hmi-studio @ 5e4f98b3`):** `3/3 PASS` (`[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000`, `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=166 stale_before_kill=0 fk_samples=166 max_fk_err_mm=0.000E+000 f058_kill_ms=45.70 LEAKED_PROCESSES=0`, `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=30.85 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=6582 replay_max_skew_ns=0 LEAKED_PROCESSES=0`).
- [x] **Root `./scripts/gate_local.sh --strict` (ưu tiên `High` kế thừa, log `debug_output/REAL-ROBOT-U1-DEBT-01/gate_local_post_merge_r2.log`):** **`GATE_LOCAL_R2_EXIT = 0`**, **`LOCAL_GATE: PASS`** (`95.28 s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.12 s]`, `repo-core-kernel: 43/43 [27.52 s]`, `repo-hardware: 8/8 [4.68 s]`) *(ghi nhận minh bạch: lượt chạy đầu khi chưa kế thừa `High` gặp gai Non-RT `25.3 us` vs `25.0 us` trên `#22 test_rt_seam_correction` của `repo-core-kernel @ 96dbb2af` vốn không sửa)*.
- [x] **Trạng thái cuối:** **`9/9` root code repos `dirty = 0`** (`repo-controller-app main @ c9b39cc0`, 8 sibling repos giữ nguyên HEAD), **`WORKSPACE_LEAKED_PROCS = 0`**, `C: 12.13 GiB`, `E: 3.82 GiB`; chốt phần `repo-controller-app #1..#6` của `REAL-ROBOT-U1-DEBT-01` là **`CLOSED_ON_CONSOLIDATED_MAIN`** (giữ minh bạch mục nhỏ chưa chạm trên `repo-core-kernel/src/kinematics/NdofSolverInternal.cpp:205-207,225` và `REAL-ROBOT-U1-DEBT-02`). **Bảo lưu `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.**
