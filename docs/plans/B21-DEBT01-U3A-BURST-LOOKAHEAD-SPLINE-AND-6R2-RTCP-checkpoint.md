# Checkpoint `B21-DEBT01-U3A-BURST-LOOKAHEAD-SPLINE-AND-6R2-RTCP` (`R3`)
Trạng thái: `R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN` (Human Safety Review `R3 Simulation` signed off `2026-12-12`; hợp nhất `--no-ff` vào root **`repo-controller-app main @ 24b79d23`**; đóng **`B21-DEBT-01 #1`** trên `main`; giữ `PENDING_LINUX_HW`, `0` push remote)
Last updated: 2026-12-12

## 1. Thông tin Commit & Phạm vi Đã Khóa
- **Task ID / Risk Tier:** `B21-DEBT01-U3A-BURST-LOOKAHEAD-SPLINE-AND-6R2-RTCP` (**`R3`** — triển khai mục `#1` của `B21-DEBT-01`; mục `#2b` giữ nguyên cho unit R3 riêng `B21-DEBT01-U3B`).
- **Worktree & Nhánh Feature:** `debug_output/B21-DEBT01-U3A/app-wt` trên nhánh `feat/b21-debt01-u3a-lookahead-spline-rtcp`.
- **Commit SHA Feature:** **`28e995e28b26298072c89783c61ba9c362c04d0d`** (`28e995e2`), parent `aa2aa0a52b8d338de4e879c65323fc0bdf234ec0`.
- **Root `--no-ff` Merge Commit:** **`24b79d23850de06534da15ad8cbd434f6f78cd65`** (`24b79d23`, `repo-controller-app main`, parents `aa2aa0a5` + `28e995e2`, `0` xung đột, **`TREE_EQUAL = True`**, **`MERGED_PROD_DIFF = 789 < 800 L`**, **`DIFF_CHECK_RC = 0`**, `9/9` root code repos `dirty = 0`).
- **Dọn đĩa Tier 1 (`D3=A`):** Đã xóa đích danh `4` thư mục `build/` đã hợp nhất `main` (`reparse_count == 0`, giữ nguyên `debug_output/REAL-ROBOT/reloc_u1_consolidated` và mọi thư mục bảo vệ, `PROTECTED_MISSING = 0`), giải phóng `2.218 GiB` trên `E:`.
- **Thống kê Diff & Giới hạn Kích thước (`STAGED_PROD_DIFF = 789 < 800 L`, `LF_ONLY_TOTAL = 0`, `CACHED_DIFF_CHECK_EXIT = 0`):**
  1. `include/robotcontroller/exec/BurstPreflightPipeline.hpp`: `41 L` (`< 100 L`, `+2/-0`, thêm `optional_pos_cfg` cuối `BurstPreflightContext`).
  2. `include/robotcontroller/exec/HybridBurstOrchestrator.hpp`: `97 L` (`< 100 L`, `+3/-2`, `SetPositionerConfig` lưu by-value `PositionerConfigPod pos_cfg_{}` + `has_pos_cfg_`).
  3. `src/exec/BurstPreflightPipeline.cpp`: `140 L` (`<= 450 L`, `+41/-274`, tách builder sang helper nội bộ, căn khớp `is_ptp` cho `LIN`/`LIN_REL` + `JOINT_RAD`, guard `int16_t` `ARC_SWITCH`, fail-closed P4 `DYNAMIC_OBB_FK_FAILED`, giữ P6 `SafetyShield` + dual-frame T1 `max(v_base, v_wp) <= 250 mm/s`).
  4. `src/exec/BurstTrajectoryBuildersInternal.hpp`: `28 L` (`<= 120 L`, mới, nội bộ `src/exec/`).
  5. `src/exec/BurstTrajectoryBuildersInternal.cpp`: `427 L` (`<= 450 L`, mới, nội bộ `src/exec/`):
     - Nối lõi `repo-core-kernel`: 4-pass `OptimizeVelocityLookAhead` (vòng hội tụ đảm bảo dừng `pass <= m`, ngưỡng đảo chiều `dot > -1.0 + 2.0e-5`, biên `le_eff * (1 - 1e-6)`), `PlanCartesianCornerBlend` (Bezier), `PlanMoveL`, `PlanMoveC` (kẹp hướng tâm), `PlanCartesianSpline` (`SLIN`, `<= 32` knots/chunk), `PlanJointSplineN` (`PTP_SPLINE` & multi-`PTP` `c_dis > 0`), `PlanJointPtpN` (`PTP`/`PTP_REL`/`LIN_REL` joint-space).
     - `6R+2` legacy Standard DH RTCP: bảo toàn `external_axes`/`positioner_frame`, hợp nhất `optional_pos_cfg` (`base` + `faceplate * workpiece_mount`, kiểm `isfinite`, `VerifyRigidTransformAndInverse`, `ComputePositionerFk`, giao giới hạn E1/E2), dùng `ComputeNdofWorkcellRelativeFkAndJacobian` + `ComputeNdofArmFk` + `PolishSe3Ik` (Gauss-Newton SE(3) `<= 1e-8 mm / 1e-10 rad` trên 9-DOF).
     - Hỗ trợ xoay trục ngoài tại chỗ (`ExtDurForMove`, C2 quintic `1.875`/`5.774`), `CIRC` `p_via` kiểm tại `ext_mid`, `AccumTcpRatio` fail-closed `bool`, `TransformSceneForPositionerPose` fail-closed `bool` xoay động OBB `workpiece`/`pos_*`/`faceplate*` cho cả `6R+2` & `9-DOF`, cô lập `use_rtcp` trong `AppendJointGroup`, và `PushSamplesAndTriggers` (`prev_i1` cho `< 1 ms` + chặn `NaN`/âm `tr.path_mm`).
  6. `src/exec/HybridBurstOrchestrator.cpp`: `499 L` (`<= 500 L`, `+2/-2` tại L146 & L200 truyền `has_pos_cfg_ ? &pos_cfg_ : nullptr`, `0` sửa `#2b`).
  7. `src/ipc/CellSharedContext.cpp`: `152 L` (`+7/-1`, gọi `SyncPackageCalibrationState` và chỉ truyền `pos_->Calib().Config()` khi `num_joints == 8 && verified && !CalibCorrupt()`).
  8. `tests/test_b21_debt01_u3a_lookahead_rtcp_r3.cpp`: `1085 L` (mới, bộ test 4 nhóm R3: Unit + Round-2 Hardening Regressions + Property + Fuzz 10k + Timing; **`0` sửa test cũ**).
- **Bất biến giữ nguyên (`0` sửa):** `SafetyShield.*`, `RtCycle.*`, `repo-core-kernel`, `repo-contracts`, `repo-hardware`, `repo-perception-ai`, `repo-hmi*`, `CMakeLists.txt`, `WeldProcessController.*`, `BurstStepTrackerN.*`, `BackwardTraceRingBuffer.*`, các file IPC của `#2b`, 9 file niêm phong, `ADR-001..012`, mọi test cũ.

## 2. Bằng chứng Kiểm chứng Hậu Chỉnh sửa Cuối
- **MSVC 2022 x64 Release `/W4 /WX` (`debug_output/B21-DEBT01-U3A/build`, liên kết `reloc_u1_consolidated`):** `BUILD_EXIT = 0`, **`0W/0E`** trên toàn bộ target.
- **Bộ test 4 nhóm R3 (`--gtest_repeat=3`, `$env:PATH` có đủ DLL `core_kdl_on\bin;C:\vcpkg\installed\x64-windows\bin`, 0 hộp thoại DLL):** **`75/75 PASS`**:
  - `test_b21_debt01_u3a_lookahead_rtcp_r3`: **`18/18 PASS`** (`6 tests × 3`):
    - `65pt_lookahead_envelope_ms = 784.1..984.0 ms << 5000 ms` (`64` góc)
    - `legacy_6r2_rtcp_ms = 16.9..23.4 ms << 1000 ms`
    - `ndof_9dof_rtcp_ms = 12.2..22.6 ms << 2500 ms` (+ 9-DOF 64-corner base envelope PASS)
    - `tracker_plus_shield_8axis_us`: `p50 = 3.9..4.6 us`, `p99 = 5.0..5.6 us` (`<< 10 / 50 us`)
    - `Fuzz10kAdversarialInputsZeroCrashAndFailClosed`: `56 ms` (`> 9500` fail-closed, 0 crash, 0 sample leak)
    - `UnitRound2HardeningRegressionsAndCellContextWiring`: PASS (`MAJOR-1..7`, `MINOR`, `workpiece_mount` xoay `Rz(30°)`, stack-corruption value-copy lifetime, `CellSharedContext::SyncOrchestratorContext` unverified / verified / `CalibCorrupt()`).
  - `test_hybrid_burst_orchestrator_isr`: **`27/27 PASS`** (`9 tests × 3`, file test cũ giữ nguyên).
  - `test_skill_template_gate_r3`: **`9/9 PASS`** (`3 tests × 3`).
  - `test_bounded_autonomy_8gate_r3`: **`21/21 PASS`** (`7 tests × 3`, gồm 6R + 9-DOF `RegressionFix2`).
- **CTest toàn phần worktree (`-j1` tuần tự, `58` bài):** **`57/58 PASS`** (`0` flake, `0` DLL popup).
  - Bài duy nhất không pass: `#42 test_positioner_calib_and_rtcp_plan` dòng `46` do drift SHA-256 ở file repo ngoài `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/motion/CoordinatedMotion.cpp` (`f3315d50...` vs kỳ vọng cứng `40eea5ab...`, đã ghi nhận sẵn tại `DEBT.md` `V6-U1-DEBT-01 #3`, xác nhận tái hiện y hệt `ROOT_POS_EXIT=1` trên root chưa sửa `aa2aa0a5`; 3/4 nhóm Property/Fuzz10k/Timing của `#42` vẫn PASS).
- **Root `./scripts/gate_local.sh --strict` (Git Bash):** **`LOCAL_GATE: PASS`** (`9/9` protected checksums, `repo-contracts 4/4`, `repo-core-kernel 43/43`, `repo-hardware 8/8`).
- **Quét RT & Hệ thống:** `RT_HEADER_FORBIDDEN_HITS = 0`, `WORKSPACE_LEAKED_PROCS = 0`, `9/9` root code repos `dirty = 0`.

## 3. Dual Independent Read-Only Review (`2/2 VERDICT: READY`)
- **Round 1:** `brand-spec-reviewer` (`24ae6ab9`, `0/4/4`) & `brand-code-reviewer` (`3855c220`, `0/7/5`) → `CHANGES_REQUIRED`; toàn bộ 7 `MAJOR` + `MINOR` quan trọng đã được vá triệt để và thêm regression test.
- **Round 2–3 (hậu chỉnh sửa cuối):**
  - `brand-code-reviewer` (`3855c220`): **`VERDICT: READY`** (`0 BLOCKER`, `0 MAJOR`, `1 MINOR` nhắc chuẩn hóa CRLF trên `BurstPreflightPipeline.cpp` — đã xử lý xong ngay trước commit).
  - `brand-spec-reviewer` (`24ae6ab9`): Round 2 phát hiện `MAJOR-R2-1` (LF-only trên `BurstPreflightPipeline.cpp`) → đã sửa raw-byte `CR=140/LF=140/CRLF=140/LF_ONLY=0`, build lại `0W/0E`, tái chạy `--gtest_repeat=3` (`18/18` + `27/27` PASS) → Round 3 xác nhận trực tiếp trên đĩa **`VERDICT: READY`** (`0 BLOCKER`, `0 MAJOR`, `1 MINOR` phi-chặn).

## 4. Kiểm chứng Hậu Hợp nhất Trực tiếp trên Root `repo-controller-app main @ 24b79d23`
- **Root MSVC 2022 x64 Release `/W4 /WX` (`repo-controller-app/build`, liên kết `reloc_u1_consolidated`):** **`17/17` targets `0W/0E`** (`robotcontroller_daemon.exe = 3,920,384 B`).
- **Root `--gtest_repeat=3` (`75/75 PASS`, 0 hộp thoại DLL):**
  - `test_b21_debt01_u3a_lookahead_rtcp_r3`: **`18/18 PASS`** (`65pt = 885.3..936.6 ms << 5000 ms`, `6R+2 = 13.2..14.3 ms`, `9-DOF = 14.7..17.6 ms`, `tracker+shield p50=4.0..4.9 us, p99=5.1..12.2 us`).
  - `test_hybrid_burst_orchestrator_isr`: **`27/27 PASS`**.
  - `test_skill_template_gate_r3` (`High`): **`9/9 PASS`** (`65pt = 926.8..988.1 ms`, `verify p50=72.5..81.2 us, p99=123.7..169.5 us < 500 us`; lượt 3 đầu chạy ở Normal bị gai Windows OS preempt `1418.8 us`).
  - `test_bounded_autonomy_8gate_r3` (`High`): **`21/21 PASS`**.
- **Root CTest Hồi quy (`16` bài, tuần tự `-j1`):** **`16/16 PASS`** (`15/16` lượt đầu + `#43 test_real_robot_u1_debt01_r3` `8/8 PASS` ở `High` priority: `123.8 / 125.7 / 131.8 ms < 150 ms`, `21.8 / 23.0 / 22.5 ms < 25 ms`, `p50=2.2..2.4 us, p99=3.9..5.7 us` sau khi hạ tải nền host `48%`).
- **Root Live 3-Process E2E nối trực tiếp root `robotcontroller_daemon.exe` (`24b79d23`) & `robotperception_daemon.exe` (`ac0dc88b`) trên đủ 3 Root UI (`8/8 PASS`, `LEAKED_DAEMON_PROCS = 0`):**
  - **Root Cobot (`60699728`, `3/3 PASS`, `19.27 s`):** `B25` (`deadman=2.58 ms, f058_kill=45.80 ms, leak=0`), `CobotSdk013` (`robots=3, stls=21, max_fk_err=0.000E+000 mm, f058=80.84 ms`), `CI-U10` (`gates=8/8_PASS, audit=546.1 us, leak=0`).
  - **Root KUKA (`d8db3bc7`, `2/2 PASS`, `12.98 s`):** `LiveThreeProcessE2e` (`f058_kill=44.91 ms, leak=0`) + `MockServer_RealTcpZmtpV11` PASS.
  - **Root Studio (`5e4f98b3`, `3/3 PASS`, `26.78 s`):** `LiveRealRobotThreePackages` (`robots=3, stls=21, 0.000E+000 mm`), `LiveDualClient_Sw08DigitalTwinSil` (`fresh_ticks=130, 0.000E+000 mm, f058_kill=150.34 ms, leak=0`), `B25_STUDIO` (`f058_kill=45.88 ms, shadow_d9_rows=2, replay_d1=17695, replay_max_skew_ns=0, leak=0`).
- **Root `./scripts/gate_local.sh --strict` (Git Bash, `High`):** **`LOCAL_GATE: PASS (9/9 protected checksums)`** (`repo-contracts 4/4 [0.28 s]`, `repo-core-kernel 43/43 [35.80 s]`, `repo-hardware 8/8 [3.96 s]`).

## 5. Trạng thái Đóng Nợ & Giới hạn Bảo lưu
- **Đã đóng trên `repo-controller-app main @ 24b79d23`:** **`B21-DEBT-01 #1`** (Human Safety Review `R3 Simulation` đã ký duyệt `2026-12-12`).
- **Còn OPEN cho unit kế tiếp `B21-DEBT01-U3B` (`R3`):** `B21-DEBT-01 #2b` (Burst Weld Timers `PREFLOW`/`IGNITING`/`ARC_LOSS`) + `B21-DEBT01-U3A-DEBT-01 #1` (IPC `CalibCorrupt()` & khóa `*_POSITIONER_CALIB` giữa burst).
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` push remote.
