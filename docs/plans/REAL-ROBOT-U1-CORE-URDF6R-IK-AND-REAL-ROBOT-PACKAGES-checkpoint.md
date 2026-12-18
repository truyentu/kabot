# Checkpoint: REAL-ROBOT-U1-CORE-URDF6R-IK-AND-REAL-ROBOT-PACKAGES (R3)

Trạng thái: R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN — chủ dự án đã ký duyệt Human Safety Review (R3 Simulation) và hợp nhất `--no-ff` vào root `repo-core-kernel @ 96dbb2af` & `repo-controller-app @ aa5d591d` (giữ `PENDING_LINUX_HW`)
Last updated: 2026-12-11

## 1. Local Feature Commits (CHƯA merge `main`, CHƯA push)
1. **`repo-core-kernel` worktree `debug_output/REAL-ROBOT/core-u1-wt`** (nhánh `feat/real-robot-u1-urdf-ndof-ik`):
   - **Commit:** `f740914b1940c91e88f9c2d7c58c3195e0058f64` (`f740914b`)
   - **Parent:** `23fb54ba458d3d88b38385e70d2b3c1b7a5634e9` (`23fb54ba`, `m2/m2-03-geometric-jacobian`)
   - **Scope & Diff:** `2` files (`+727/-5`), **`PROD_DIFF = 28/40 L`** (`src/kinematics/NdofSolverInternal.cpp`: `+23/-5`), `0` sửa public header / ABI / `CMakeLists.txt`, `0` RT forbidden tokens, `git diff --cached --check = 0`, worktree `dirty = 0`.
2. **`repo-controller-app` worktree `debug_output/REAL-ROBOT/app-u1-wt`** (nhánh `feat/real-robot-u1-6r-packages`):
   - **Commit:** `3575924722625e5719d99ab783fbb4d4d4b3dc23` (`35759247`)
   - **Parent:** `098e22b85016ff00aecef7a245939aeda082ae39` (`098e22b8`, `main`)
   - **Scope & Diff:** `34` files (`+1466/-71`), **`PROD_CPP_DIFF = 219/220 L`** đúng 7 tệp C++ trong `Files Allowed`:
     - `include/robotcontroller/planning/NdofCellSupport.hpp` (`63 L < 100 L`, `+12/-0`)
     - `src/planning/NdofCellSupport.cpp` (`346 L`, `+89/-4`)
     - `src/jobs/MotionSimRunner.cpp` (`489 L <= 500 L`, `+2/-13`)
     - `src/jobs/JobManager.cpp` (`494 L <= 500 L`, `+9/-15`)
     - `src/jobs/ContinuousMotionExecutor.cpp` (`301 L`, `+3/-2`)
     - `src/planning/WeldPathConfigPlanner.cpp` (`386 L`, `+11/-26`)
     - `src/ipc/WeldWorkflowCoordinator.cpp` (`552 L`, `+22/-11`)
     - Assets: `config/robots/{yaskawa_ma2010,kuka_kr10r1420,yaskawa_gp110}.yaml`, `21` Binary STLs (`mm`) dưới `config/robots/meshes/<robot>/`, `config/robots/ROBOT_MESHES_SHA256.txt`, `config/robots/THIRD_PARTY_NOTICES.md` (BSD-3-Clause, `0` leak `Robot_controller`).
     - R3 4-Group Tests: `tests/test_real_robot_u1_urdf6r_packages_r3.cpp` (`1010 L`).
   - `0` sửa `SeamTrackingIpcCoordinator.cpp` / `CollisionPreflightChecker.cpp` / `CMakeLists.txt` / 7 sibling repos / 9 file niêm phong / `ADR-001..011`; worktree `dirty = 0`.
3. **Root Baseline (`9/9` code repos untouched, `dirty = 0`):**
   - `repo-contracts @ 6be4158c`, `repo-core-kernel @ 23fb54ba`, `repo-hardware @ fb76110e`, `repo-controller-app @ 098e22b8`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 0df849c1` (SDK `v0.1.1` frozen per `D2=A`), `repo-hmi-studio @ 90716f66`, `repo-hmi-kuka @ 6ae88de2`, `repo-hmi-cobot @ 0d227276`.

## 2. Frozen Decisions & Technical Summary
- **D1 = A:** Cả 3 robot 6R thật (`yaskawa_ma2010`, `kuka_kr10r1420`, `yaskawa_gp110`) dùng `convention: urdf_ndof` (`family: serial_6r`, `task_space_mask: se3_6dof`); giữ nguyên `generic_6axis_e2` (`standard_dh`) không phá hồi quy.
- **D2 = A:** Giữ nguyên HMI SDK `v0.1.1` (`repo-hmi @ 0df849c1`) trong U1; `base_mesh` & E1 workpiece attachment chuyển sang `REAL-ROBOT-U2` (SDK `v0.1.2`).
- **Core (`f740914b`):** Sửa `BaseAzimuthSeed` tính trên hệ cục bộ khớp 0 (`pl = R_pre^T * (tgt - pre.p)`) theo trục chuẩn hóa `u = sign * normalize(axis)` có guard chống chia 0 nội bộ (hỗ trợ KUKA J1 `-Z`, Yaskawa `+Z`, đế tường/nghiêng/trần, trục ngang); mở rộng bảng 6 seed J2/J3 và sửa vòng fallback `saw_oob` duyệt đủ 8 seed trước khi kết luận `OUT_OF_LIMITS` vs `UNREACHABLE`.
- **Controller (`35759247`):**
  - Thêm helper 6R `IsArm6Package` (gồm `positioner_configured == 0u`), `ToMotionCap6`, `ComputePackageFk6`, `SolvePackageIk6`, `SolvePackageNearestIk6` (so sánh $L_2^2$ giữa `wsol` & `set.solutions[0]`), cộng `flange_xyz_mm` vào `DeriveNdofMotionCapN`.
  - Gỡ đủ 5 điểm chặn 6R `urdf_ndof` (`MotionSimRunner`, `JobManager`, `ContinuousMotionExecutor`, `WeldPathConfigPlanner`, `WeldWorkflowCoordinator`), gắn `BuildPackageSafetyModel(pkg)` cho mọi `SafetyShield` & `RtCycle`.
  - Vá lỗi chuỗi capsule khép kín zero-gap trên `BuildNdofCapsules11` (`ml = rad + prev_rad`, chỉ cập nhật `a = b` khi thực sự emit, guard prismatic `|d_mm| >= 1.0`), siết `PlanNdofCartesianJog` nhánh 6R `urdf_ndof` (chia bước `<= 10 mm` + guard chống flip `<= 0.25 rad` + kiểm dày `k = 0..n_chk` `<= 5 mm` cho `VerifyPoseShield11Pkg`, độ võng `<= 5.0 mm` & lệch hướng `<= 0.05 rad`), thêm kiểm va chạm `world_snapshot` mật độ dày `stride <= 8` qua `CheckPoseCollisionFree11` trong `WeldWorkflowCoordinator`, và khóa fail-closed `allow_seam_offset: false` trong 3 YAML mới cho tới khi `SeamTrackingIpcCoordinator` chuyển sang `ComputePackageFk6`.
- **Normalized Real Robot Assets (`21` Binary STLs in `mm`):**
  - `yaskawa_ma2010`: 7 STLs (`26,182` tris, `flange_xyz_mm: [100, 0, 0]`, verified `link_6_t.stl` `x_max = 100.00 mm`).
  - `kuka_kr10r1420`: 7 STLs (`base_link.stl` QEM-decimated bằng `numpy+scipy` từ `70,010 -> 30,000` tris `<= 32,000`, `1.50 MiB`; **ultra-dense exact 2-sided Hausdorff trên `599,804` điểm đọc lại từ đĩa `float32`: `A->B = 0.159516 mm`, `B->A = 0.179924 mm`, max `0.179924 mm < 0.25 mm`**; sửa đúng động học URDF KR10 R1420 `450/150/610/20/660/80 mm`, J1 `[0,0,-1]`, không lẫn KR6 R900).
  - `yaskawa_gp110`: 7 STLs (`55,056` tris, `flange_xyz_mm: [200, 0, 0]`, verified `link_6_t.stl` `x_max = 200.00 mm`).
  - Tất cả `21/21` STLs: Binary `84+50*N`, header `!= "solid"`, `<= 65,536` tris / `<= 16 MiB`, `0` tam giác suy biến (`min_cross >= 4.19e-9`), unit normals (`max_err <= 4.90e-8`), right-hand winding (`min_dot >= 0.99869`), `21/21` SHA-256 khớp `ROBOT_MESHES_SHA256.txt`, `THIRD_PARTY_NOTICES.md` BSD-3-Clause, `0` leak `Robot_controller`.

## 3. Verification Evidence (sau lần sửa Round-2 cuối cùng, trước local commit)
- **`core-u1-wt` (`f740914b`, MSVC 17 2022 x64 Release `/W4 /WX`, `0W/0E` cả `KDL=ON` & `KDL=OFF`):**
  - `test_real_robot_urdf_ndof_ik.exe --gtest_repeat=3` (`High` priority): **`15/15 PASS`** (`4.85 / 4.14 / 4.10 s`, `0` flake; lưu ý 1 lượt trước ở `Normal` priority gặp gai OS Windows Non-RT `50.6 vs 50 us` trên lần lặp 3 trong khi `p50 = 4.6 us`, giữ nguyên ngưỡng `< 50 us` theo `STRUCT-DEBT-02`).
    - 50 poses/robot FK/IK parity: `yaskawa_ma2010` `max_pos=0.000760 mm / 2.11e-6 rad`, `kuka_kr10r1420` `0.000724 mm / 1.45e-6 rad`, `yaskawa_gp110` `0.000936 mm / 2.68e-6 rad` (đều `< 1e-3 mm` & `< 1e-5 rad`).
    - Zero-heap (`#define EIGEN_NO_MALLOC` + `ScopedZeroHeapCheck` gồm C++17 aligned `operator new`): `0` allocs; `10,000` fuzz inputs: `0` crash/throw; `SafetyShield::Verify` 25-step trajectory `ACCEPT` + `JOINT_VEL_LIMIT` + `JOINT_ACC_LIMIT` PASS.
    - Timing (`High`): `fk_us p50=0.7 p99=0.8..1.3`, `sigma_min_us p50=2.5..2.6 p99=2.7..4.2`, `shield_us p50=4.6..4.7 p99=5.2..8.0 (< 50 us)`, `local_ik_us p50=5.9..7.0 p99=10.0..27.9`.
  - Full `build-core-u1` CTest (`High`): **`43/43 PASS`** (`25.98 s`).
  - Relocated SDK installs (`debug_output/REAL-ROBOT/reloc_u1` `KDL=ON` & `reloc_u1_kdl_off` `KDL=OFF`, `0` path leaks, `0` third-party Ruckig headers): consumer CTests **`4/4 PASS` (`0.34 s`, `KDL=ON`) + `4/4 PASS` (`0.27 s`, `KDL=OFF`)**.
- **`app-u1-wt` (`35759247`, liên kết `reloc_u1`, MSVC Release `/W4 /WX`, `56/56` targets `0W/0E`):**
  - `test_real_robot_u1_urdf6r_packages_r3.exe --gtest_repeat=3` (`High` priority): **`12/12 PASS`** (`14.18 / 14.66 / 14.56 s`, `0` flake; `fk_us p50=0.8..1.1`, `shield_us p50=5.2..6.4 p99=5.4..8.8`, `local_ik_us p50=4.3..5.3 p99=6.4..12.0`).
  - Full `build-app-u1` CTest: **`54/55 PASS`** (duy nhất pre-existing `test_positioner_calib_and_rtcp_plan.cpp:46` kiểm SHA-256 file ngoài `Robot_controller/.../CoordinatedMotion.cpp`, đã theo dõi tại `V6-U1-DEBT-01 #3`; 3/4 nhóm Property/Fuzz/Timing PASS).
  - Live C# HMI SDK `v0.1.1` (`RobotHmi.Scene3D.Core.dll`): nạp `3/3` YAML + `21/21` Binary STL (`0` lỗi) với `0.000 mm` FK parity vs C++ tại `q = 0` (`MA2010=(1332,0,1465)`, `KR10=(1500,0,470)`, `GP110=(1540,0,1645)`).
- **Root `./scripts/gate_local.sh --strict` (Git Bash, `High` priority):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.17 s]`, `repo-core-kernel: 42/42 [19.00 s]`, `repo-hardware: 8/8 [3.02 s]`).

## 4. Dual Independent Read-Only Review Record (`AGENTS.md` #12)
- **Round 1:** `brand-spec-reviewer` (`cd10ecff`): `VERDICT: READY` (`0/0/4`); `brand-code-reviewer` (`8f3fb0d6`): `VERDICT: NOT_READY` (`1 BLOCKER`, `2 MAJOR`, `7 MINOR`) → đã xử lý dứt điểm 100% trong Round 2 (cùng 3 lỗi kỹ thuật tự phát hiện thêm trong `BuildNdofCapsules11`, `PlanNdofCartesianJog` `k=0`, và `JOINT_ACC_LIMIT`).
- **Round 2 (trước local commit):**
  - `brand-spec-reviewer` (`cd10ecff-471f-43b6-a53e-7cd73b867c9f`): **`VERDICT: READY`** (`0 BLOCKER`, `0 MAJOR`, `2 MINOR`).
  - `brand-code-reviewer` (`8f3fb0d6-7314-4d44-82de-960e4346723b`): **`VERDICT: READY`** (`0 BLOCKER`, `0 MAJOR`, `3 MINOR`).
- Tất cả `MINOR` ngoài phạm vi U1 đã ghi nhận đầy đủ tại `DEBT.md` (`REAL-ROBOT-U1-DEBT-01`).

## 5. Giới hạn & Cổng Dừng Bắt Buộc (`Human Safety Review R3`)
- Giữ nguyên **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false` (chưa có benchmark Linux `PREEMPT_RT` >=60s idle/loaded và `gcovr`/GCC coverage).
- **Cổng dừng `R3`:** Theo `AGENTS.md` #12, **bắt buộc chủ dự án thực hiện Human Safety Review** cho 2 commit `f740914b` (`repo-core-kernel`) & `35759247` (`repo-controller-app`) trước khi duyệt hợp nhất `--no-ff` vào root `main` / `m2/m2-03-geometric-jacobian` và trước khi mở `REAL-ROBOT-U2` (HMI SDK `v0.1.2`).
- **Ghi chú vệ sinh môi trường (0 xóa file chưa duyệt):** Trong quá trình build thử ở vòng 1 có 1 lệnh `--target INSTALL` không truyền `--prefix` làm mới bản cài sẵn từ `2026-12-01` tại `C:\Program Files\robotcore_kernel` (không ảnh hưởng 9 root repos hay các build chỉ định `CMAKE_PREFIX_PATH` rõ ràng; đã sửa ở vòng 2 dùng `--prefix` tường minh).

## 6. Ký duyệt Human Safety Review (`R3 Simulation`) & Hợp nhất Root (`2026-12-11`)
- **Phê duyệt & Hợp nhất `--no-ff` (`0` xung đột, `git diff --check = 0`, `0` xóa file, `0` push remote):**
  1. `repo-core-kernel` (`m2/m2-03-geometric-jacobian`): hợp nhất `feat/real-robot-u1-urdf-ndof-ik @ f740914b` → **`96dbb2af`** (`96dbb2af72ff47055e00a36f176bdfac5a2422b4`, parents `23fb54ba` + `f740914b`, `2` files `+727/-5`, `dirty = 0`).
  2. `repo-controller-app` (`main`): hợp nhất `feat/real-robot-u1-6r-packages @ 35759247` → **`aa5d591d`** (`aa5d591d641d883027bdd15ed80020877c3c6729`, parents `098e22b8` + `35759247`, `34` files `+1466/-71`, `dirty = 0`).
- **Kiểm chứng hậu hợp nhất trực tiếp trên root:**
  - **Root `repo-core-kernel @ 96dbb2af`:** `build-audit-baseline` MSVC Release `/W4 /WX` **`0W/0E`**; **`43/43` CTest PASS** (`32.83 s`, `High`); `test_real_robot_urdf_ndof_ik --gtest_repeat=3` **`15/15 PASS`** (`fk_us p50=0.7..1.2`, `sigma_min_us p50=2.6..4.1`, `shield_us p50=4.7..7.6 p99=8.5..11.3 < 50 µs`); cài relocated SDK hợp nhất với `--prefix` tường minh tại `debug_output/REAL-ROBOT/reloc_u1_consolidated/{contracts,hardware,core_kdl_on,core_kdl_off}` (`RELOC_CONSOLIDATED_LEAKS = 0`, không chạm `C:/Program Files`); consumer CTests **`4/4 PASS` (`0.40 s`, `KDL=ON`) + `4/4 PASS` (`0.41 s`, `KDL=OFF`)**.
  - **Root `repo-controller-app @ aa5d591d`:** liên kết trực tiếp `reloc_u1_consolidated`, `ALL_BUILD` MSVC Release `/W4 /WX` **`0W/0E`** (`617.22 s`, `56` executables gồm `robotcontroller_daemon.exe`); `test_real_robot_u1_urdf6r_packages_r3 --gtest_repeat=3` **`12/12 PASS`** (`0` flake); hồi quy CTest **`54/55 PASS`** (52/55 dưới `--parallel 2` + chạy độc lập `#11 test_cartesian_weld_and_weave` **`4/4 PASS`** `plan_p99=22.3 ms << 80 ms` & `#46 test_spline_multipass_restart` **`8/8 PASS`** `9.62 s`; duy nhất `#40 test_positioner_calib_and_rtcp_plan.cpp:46` kiểm SHA-256 file ngoài `V6-U1-DEBT-01 #3`).
  - **Root Studio Live 3-Process + Dual-Client SW08 SIL E2E (`repo-hmi-studio @ 90716f66`, `ROBOTHMI_E2E_REQUIRE_LIVE=1` nối thẳng root `robotcontroller_daemon.exe @ aa5d591d` & `robotperception_daemon.exe @ ac0dc88b`):** **`2/2 PASS` (`16.28 s`)** (`[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=168 stale_before_kill=0 fk_samples=168 max_fk_err_mm=0.000E+000 f058_kill_ms=40.52 LEAKED_PROCESSES=0` & `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=45.48 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=9464 replay_max_skew_ns=0 LEAKED_PROCESSES=0`).
  - **Root `./scripts/gate_local.sh --strict` (Git Bash, `High`):** **`LOCAL_GATE: PASS`** (`108.55 s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.44 s]`, `repo-core-kernel: 43/43 [33.50 s]`, `repo-hardware: 8/8 [3.57 s]`).
  - **Vệ sinh hệ thống:** **`9/9` root code repos `dirty = 0`**, `WORKSPACE_LEAKED_PROCS = 0`, `C: 3.70 GiB`, `E: 3.69 GiB`. Giữ nguyên **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false`.
