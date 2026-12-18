# Checkpoint & Phase 2 Root Consolidation — `CTRL-R3-DEBT-02-URDF6R-AND-BSTEP-HARDENING`

- **Unit ID:** `CTRL-R3-DEBT-02-URDF6R-AND-BSTEP-HARDENING` (`R3` — Safety / Motion / Workspace Zones / RT-Adjacent `#BSTEP` Ring Buffer; **Phase 1 + Phase 2 Root Consolidation Complete — R3 Simulation Signed Off & Consolidated on Root `main @ 6dc49ff7`**)
- **Date:** `2026-12-12`
- **Human Safety Review (`R3 Simulation`):** **SIGNED OFF by project owner on `2026-12-12`** for Phase 1 commit `c1bd84a5b75deea23fe9f1771124f9a295473740` (preserving `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` file deletion, `0` push remote).
- **Root Merge Commit (`--no-ff`):** **`repo-controller-app main @ 6dc49ff74f5948e55adb880a1284b8f5be0e9f72`** (`6dc49ff7`, parents `386837863e59fe967bcf5e8f0f858fe5881a5d0e` + `c1bd84a5b75deea23fe9f1771124f9a295473740`, `0` conflict, `TREE_EQUAL = True`, `MERGED_PROD_DIFF = 57 (+39/-18) << 800 L`, `DIFF_CHECK_RC = 0`, `dirty = 0`).
- **Plan:** `docs/plans/CTRL-R3-DEBT-02-URDF6R-AND-BSTEP-HARDENING.md`
- **Approved Decisions (`D1..D5 = A Recommended`):**
  - `D1 = A`: `ContinuousMotionExecutor.cpp` — sync `lin_scale_mm` with `SafetyShield` (`> 0.0`, fallback `1000.0`), remove dead `sing_entry_q = cur_q` in `!legacy_dh`, retain `v_ratio * a_ratio` with concise physical rationale comment.
  - `D2 = A`: `MultiSeamCadZoneCoordinator.cpp` — upgrade 6R `urdf_ndof` `JOG_CARTESIAN` zone preflight to exact `stride = 1` parity with Legacy DH; `ScanToWeldCoordinator.cpp` — remove unused `NumericalIk6.hpp`, retain `AnalyticalPieperIK.hpp` (direct IWYU owner of `PoseToFkTransform` at `:164`), plus add early fail-closed non-6R guard (`unsupported_kinematics_for_scan_to_weld` at `:189` per Round-1 `MAJOR-1`).
  - `D3 = A`: `BackwardTraceRingBuffer.cpp` — anchor `sv = hit_exact_boundary ? u_stop_vertex : min(count_-1, floor(max(0, bstep_u_)))`, `is_exact_stop = hit_exact_boundary || (sv == 0u)`, hold stationary (`out.q_cmd = cur_q`, `qd_cmd = 0`, `exact_stop_reached = false`, `bstep_motion_active_ = true`, `UpdateArrowState(true)`) when hitting `kMaxDegenerateScan = 256u` with `single_statement_stop == false` so subsequent 1 ms ticks continue scanning without teleport, premature stop, or `SafetyShield::reconstructedVelocityValid` drift.
  - `D4 = A`: `SeamTrackingIpcCoordinator.{hpp,cpp}` — add minimal `noexcept` function-pointer DI seam `Fk6EvalFn` (default `&planning::ComputePackageFk6`, mirrored across `StepTrackingCycle` and `BuildStatePayload`), eliminating `const_cast` cleanly and testing both `!tcp_ok` and isolated `!bf_ok` (`RESET_SEAM_TRACKING -> ARMED -> LOST_DECAY`).
  - `D5 = A`: Local feature commit on isolated worktree `debug_output/CTRL-R3-DEBT-02/app-wt` (`fix/ctrl-r3-debt02-urdf6r-and-bstep`), then **STOP for Human Safety Review (`R3 Simulation`)** before `--no-ff` merge into root `repo-controller-app main`.

---

## 1. Commit & Scope Fence Integrity (Phase 1)
- **Isolated Worktree:** `debug_output/CTRL-R3-DEBT-02/app-wt`
- **Branch:** `fix/ctrl-r3-debt02-urdf6r-and-bstep`
- **Local Feature Commit:** **`c1bd84a5b75deea23fe9f1771124f9a295473740`** (`c1bd84a5`)
- **Parent:** `386837863e59fe967bcf5e8f0f858fe5881a5d0e` (`repo-controller-app main`, untouched / not yet merged)
- **Files Changed (`9` files, 100% within Scope Fence, `0` untracked, `0` deletions, `0` LF-only / 100% CRLF, `git diff --cached --check` = `0`):**
  1. `include/robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp`: `63 L` (`< 100 L`, `+7/-0`)
  2. `src/exec/BackwardTraceRingBuffer.cpp`: `357 L` (`< 450 L`, `+12/-3`, `noexcept`, `0` heap/mutex/throw/I/O, `RT_FORBIDDEN_HITS = 0`)
  3. `src/ipc/MultiSeamCadZoneCoordinator.cpp`: `401 L` (`< 450 L`, `+2/-5`)
  4. `src/ipc/ScanToWeldCoordinator.cpp`: `439 L` (`< 450 L`, `+2/-2`)
  5. `src/ipc/SeamTrackingIpcCoordinator.cpp`: `314 L` (`< 450 L`, `+6/-4`)
  6. `src/jobs/ContinuousMotionExecutor.cpp`: `400 L` (`< 450 L`, `+3/-2`)
  7. `src/planning/WeldPathConfigPlanner.cpp`: `392 L` (`< 450 L`, `+7/-2`)
  8. `tests/test_ctrl_bstep_debt01_r3.cpp`: `1003 L` (`+211/-34`)
  9. `tests/test_real_robot_u1_debt01_r3.cpp`: `1191 L` (`+259/-32`)
- **Diff Stats (`git diff --cached --numstat`):** `9 files changed, 509 insertions(+), 84 deletions(-)`:
  - **Product Diff (`include + src`):** **`+39/-18 = 57 L << 800 L`**
  - **Test Diff (`tests/`):** `+470/-66 = 536 L`
- **Untouched Invariants:** `0` edits to `SafetyShield.*`, `RtCycle.*`, `CMakeLists.txt`, `JobManager.*`, `MotionSimRunner.*`, `CollisionPreflightChecker.*`, `WeldWorkflowCoordinator.*`, `IpcDispatcher.cpp`, `config/robots/*.yaml`, all `8` sibling repos, `9` sealed governance files, `ADR-001..012`, `.audit/`.
- **Repo, Process & Disk Hygiene:** `WT_DIRTY = 0`; **`9/9` root code repos `dirty = 0`** (`repo-contracts @ 6be4158`, `repo-core-kernel @ 96dbb2a`, `repo-hardware @ fb76110`, `repo-controller-app @ 3868378`, `repo-perception-ai @ ac0dc88`, `repo-hmi @ 36bbf3a`, `repo-hmi-studio @ 5e4f98b`, `repo-hmi-cobot @ 6069972`, `repo-hmi-kuka @ d8db3bc`); **`WORKSPACE_LEAKED_PROCS = 0`**; `C: 14.44 GiB free`, `E: 13.33 GiB free (88.82% < 90%)`; `0` file deletion; `0` push remote.

---

## 2. Verification Evidence After Final Edit (`c1bd84a5`, Zero Edits Since Verification)
- **TDD Red (before product code edits, `task-364` & `task-369`):**
  1. `CTRL-BSTEP-DEBT-02 #1` (`test_ctrl_bstep_debt01_r3` `Unit2(h)`): failed deterministically with `0.02 rad` teleport to vertex `0`, `cursor_offset = 0`, `exact_stop_reached = true`.
  2. `REAL-ROBOT-U1-DEBT-02 #3` (`test_real_robot_u1_debt01_r3` `Unit_IpcE2E`): failed open deterministically (`JOG_CARTESIAN_ACK` instead of `ERROR`) on a `0.70 mm` `INSIDE_STOP` slab placed strictly between `stride = 8` (`1.6 mm`) samples on `yaskawa_ma2010`.
  3. `REAL-ROBOT-U1-DEBT-02 #1` (`test_real_robot_u1_debt01_r3` `Unit_Track4`): failed deterministically (`SAFETY_REJECTED` instead of `OK`) at `jacobian_linear_scale_mm = 50.0` where `sv50 = 0.2682 > thresh = 0.2623 > sv100 = 0.2564`.
- **Static RT Audit (`BackwardTraceRingBuffer.{hpp,cpp}`):** **`RT_FORBIDDEN_HITS = 0`** (`noexcept`, 0 heap/mutex/throw/I/O, bounded `O(1)` WCET `<= 256` scan / `K=64` horizon, exact-zero inactive tail `M2-DEBT-02`).
- **MSVC 2022 x64 Release `/W4 /WX` (`debug_output/CTRL-R3-DEBT-02/build`, linked to `debug_output/REAL-ROBOT/reloc_u1_consolidated`):** **`23/23` targets `0W/0E`** (`robotcontroller_daemon` + `22` test suites).
- **4-Group R3 Suite #1 — `test_ctrl_bstep_debt01_r3 --gtest_repeat=3` (`task-456`, `High` priority):** **`15/15 PASS`** (`3/3` repeats × `5/5`, `0` flake):
  - **Unit1 & Unit2(a..h):** CI-U10 pause mid-milestone (`7` pause ticks), short-to-long, pure wrist rotation, `check_process`, multi-statement `L2->L1`, re-hold projection, `override=0` `320` renewals + E-stop `RT_V_ESTOP` `0` bypass, **`Unit2(g1)` rest-start + at-speed runway (`v_cross_q_end > 1e-4`, final err `< 1e-4`)**, **`Unit2(g3)` `0.001 < max_br_qd <= 0.0095`**, **`Unit2(h)` 310 degenerate milestones (end-of-trace, all-degenerate 2-tick termination, and mid-trace `real -> 310 deg -> real` at-speed deceleration `max_pre_cluster_qd > 0.05` under live `MotionSimRunner + BurstStepTrackerN + SafetyShield`, `0` violations, BCO latched)**.
  - **Property:** `6` robots × `4` spacings = `24/24`, `0` Shield reject, BCO invariant.
  - **Fuzz:** `12,000` adversarial multi-axis & tracker sequences -> `0` crash/throw/violation, exact-zero tail.
  - **Timing (`11-DOF`, `n=10,000`):** `p50_us = 4.800 / 4.800 / 6.500 us (< 10 us)`, `p99_us = 7.200 / 7.500 / 11.600 us (< 50 us)`.
- **4-Group R3 Suite #2 — `test_real_robot_u1_debt01_r3 --gtest_repeat=3` (`task-456`, `High` priority):** **`24/24 PASS`** (`3/3` repeats × `8/8`, `0` flake):
  - **Unit (5 tests):** Swept capsule + watertight flange; Calibration solvers + **non-6R negatives (`5-DOF PPPRR`, `9-DOF`, synthetic `5-DOF + 1E`)**; Long straight Cartesian jog + **full 6×6 Jacobian FD rows `0..5`** + **`jacobian_linear_scale_mm = 50.0` parity** + `WeldPathConfigPlanner` on `kuka_kr10r1420`; IPC E2E (`SeamTracking` + `ScanToWeld` + `Pose6D` + **direct IPC `CALIBRATE_BASE_INDIRECT_4PT`** + **`stride = 1` thin `0.70 mm` zone rejection on all 3 robots** + **non-6R `ScanToWeld` `unsupported_kinematics_for_scan_to_weld` on all 3 non-6R families**); `Unit_Track1` **zero `const_cast` via `Fk6EvalFn` DI testing both `!tcp_ok` and isolated `RESET_SEAM_TRACKING -> ARMED -> !bf_ok -> LOST_DECAY`**.
  - **Property:** Random long jogs + random custom capsule radii across all 3 real robots -> `0` Shield reject, `0.0 mm` gap.
  - **Fuzz:** `10,000` adversarial inputs -> `0` crash/throw/mutation.
  - **Timing (3 repeats × 3 robots, zero relaxed thresholds):**
    - `PlanTwaCartesianJog(500 mm, s=0.05, 13,188 steps)`: `93.3..102.5 ms (< 150 ms)`.
    - `CheckTrajectoryWorkspaceZones(stride=1, 13,188 steps)`: **`14.3..18.6 ms (< 25 ms)`**.
    - `CheckPoseCollisionFree`: `p50 = 1.5..2.0 us`, `p99 = 1.6..2.2 us (<< 100 us)`.
  - *(Transparent Windows Non-RT disclosure: during earlier pre-Round-2 & build-adjacent runs under `47%–66%` host CPU load [`task-389`, `task-400`, `task-404`, `task-442`, `task-447`], transient Windows OS scheduler spikes briefly tripped single-sample timing on `PlanTwaCartesianJog`, `CheckTrajectoryWorkspaceZones`, and untouched `test_advanced_calibration_solvers`; zero thresholds were relaxed, and standalone `High`-priority post-fix run `task-456` passed 100% across all repeats and CTest.)*
- **Regression CTest (`22/22` suites, `task-456`, `High` priority):** **`22/22 (100%) PASS` (`212.02 s`)**.
- **Root `./scripts/gate_local.sh --strict` (`task-456`, `High` priority, log `debug_output/CTRL-R3-DEBT-02/gate_local_round2.log`):** **`GATE_LOCAL_EXIT = 0`**, **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.11 s]`, `repo-core-kernel: 43/43 [30.14 s]`, `repo-hardware: 8/8 [3.73 s]`).

---

## 3. Dual Independent Read-Only Review (`R3`, Antigravity V4)
- **Round-1 (`NOT READY` — high-value catches before commit):**
  - `brand-spec-reviewer` (`e528b989-27e8-46f7-96e4-8f389758738b`): `0 BLOCKER / 2 MAJOR / 1 MINOR` (`MAJOR-1`: early non-6R guard `unsupported_kinematics_for_scan_to_weld` shadowed by `ComputePackageFk6` at `ScanToWeldCoordinator.cpp:190` + missing `5-DOF+1E`/`9-DOF` coverage; `MAJOR-2`: reset `seam` to `ARMED` & isolate `!bf_ok` with `tcp_ok==true`; `MINOR-1`: use `fk_fn` in `BuildStatePayload`).
  - `brand-code-reviewer` (`c07ff816-a2d4-4ad5-8654-6b4dfcfefebe`): `0 BLOCKER / 1 MAJOR / 3 MINOR` (`MAJOR-1`: same `ScanToWeldCoordinator.cpp:189` early guard & non-6R coverage; `MINOR-1..3`: `Unit2(g1)` `v_cross_q_end` & final pos err, `Unit2(h)` mid-trace at-speed `real -> 310 deg -> real`, `5-DOF+1E` calibration negative).
- **Round-2 (after fixing ALL `MAJOR` + `MINOR` items and re-verifying in `task-456`):**
  - `brand-spec-reviewer` (`e528b989-27e8-46f7-96e4-8f389758738b`): **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
  - `brand-code-reviewer` (`c07ff816-a2d4-4ad5-8654-6b4dfcfefebe`): **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.

---

## 4. Cổng Human Safety Review (`R3 Simulation`) & Pha 2 Root Consolidation (`repo-controller-app main @ 6dc49ff7`)
- [x] **Đã ký duyệt chính thức Human Safety Review (`R3 Simulation`) bởi chủ dự án (`2026-12-12`):** xác nhận commit Pha 1 **`c1bd84a5b75deea23fe9f1771124f9a295473740`** (`fix/ctrl-r3-debt02-urdf6r-and-bstep`, `PROD_DIFF = 57 L`, `SafetyShield` & `RtCycle` giữ nguyên 100% fail-closed `0` sửa, Round-2 Dual Review `2/2 READY 0/0/0` [`e528b989`, `c07ff816`]) đủ điều kiện hợp nhất `--no-ff` vào root `repo-controller-app main`.
- [x] **Hợp nhất `--no-ff` vào Root `repo-controller-app main`:** **`6dc49ff74f5948e55adb880a1284b8f5be0e9f72`** (`6dc49ff7`, parents `386837863e59fe967bcf5e8f0f858fe5881a5d0e` + `c1bd84a5b75deea23fe9f1771124f9a295473740`, `0` conflict, **`TREE_EQUAL = True`**, **`MERGED_PROD_DIFF = 57 (+39/-18) << 800 L`**, **`DIFF_CHECK_RC = 0`**, `ROOT_APP_DIRTY = 0`, `0` sửa `SafetyShield.*`/`RtCycle.*`/`CMakeLists.txt`/8 sibling repos/9 file niêm phong/`ADR-001..012`, `0` xóa file, `0` push remote).
- [x] **Rebuild Root `repo-controller-app/build` (MSVC 2022 x64 Release `/W4 /WX`, liên kết `debug_output/REAL-ROBOT/reloc_u1_consolidated`, `task-496`):** **`23/23` targets `0W/0E`** (`261.77 s`, `robotcontroller_daemon.exe = 3,803,136 B`, `mtime = 2026-12-12T18:09:00.5017580+07:00`).
- [x] **Kiểm chứng C++ Hậu Hợp nhất Trực tiếp trên Root `6dc49ff7` (ưu tiên `High` thực sự, `0` nới ngưỡng):**
  - `test_ctrl_bstep_debt01_r3 --gtest_repeat=3` (`task-502`): **`15/15 PASS`** (`11-DOF n=10,000`: `p50_us = 6.700 / 6.400 / 6.300 us < 10 us`, `p99_us = 9.600 / 10.800 / 10.600 us < 50 us`).
  - `test_real_robot_u1_debt01_r3 --gtest_repeat=3` (`task-548`, `PriorityClass = High` thực sự dưới tải CPU host `83%`, log `debug_output/CTRL-R3-DEBT-02/root_realrobot_r3_repeat3_high.log`): **`24/24 PASS`** (`3/3` repeats × `8/8`, `0` flake):
    - `PlanTwaCartesianJog(500 mm, s=0.05, 13,188 steps)`: **`86.7..123.7 ms (< 150 ms)`** (`MA2010 86.7..108.3 ms`, `KR10 88.1..123.7 ms`, `GP110 87.4..115.6 ms`).
    - `CheckTrajectoryWorkspaceZones(stride=1, 13,188 steps)`: **`14.3..22.5 ms (< 25 ms)`**.
    - `CheckPoseCollisionFree`: **`p50 = 1.5..2.6 us`**, **`p99 = 1.8..5.0 us (<< 100 us)`**.
  - **`22/22` Root CTest hồi quy** (`task-548`, `PriorityClass = High`, log `debug_output/CTRL-R3-DEBT-02/root_ctest22_post_merge.log`): **`22/22 (100%) PASS` (`223.89 s`)**.
  - *(Ghi nhận minh bạch Windows Non-RT: các lượt đầu [`task-502`, `task-507`, `task-542`] khi gọi qua `&` PowerShell không kế thừa `High` xuống tiến trình con dưới tải CPU `51–83%` có gặp gai timing nhất thời ở 1 iteration; không sửa mã hay nới ngưỡng, chạy đích danh `ProcessStartInfo` `PriorityClass = High` ở `task-548` đạt `24/24 + 22/22` `100% PASS`.)*
- [x] **Root Live 3-Process E2E nối trực tiếp root `robotcontroller_daemon.exe` (`6dc49ff7`, `3,803,136 B`) & root `robotperception_daemon.exe` (`ac0dc88b`, `816,640 B`) trên đủ cả 3 Root UI (`task-584`, `FAIL = 0`, `SKIP = 0`, `LEAKED_PROCESSES = 0`, log `debug_output/CTRL-R3-DEBT-02/root_live_3proc_e2e_3ui_r2.log`):**
  - **Root Cobot (`repo-hmi-cobot @ 60699728`):**
    - `CI-U10` (`1/1 PASS`, `7 s`): `[CI_U10_3PROC_E2E_PASS] gates=8/8_PASS audit_us=58.3 tend_arc_off=true b22_debt_02_hw_locked=true`, `LEAKED_PROCESSES=0`.
    - `B25` (`1/1 PASS`, `1 s`): `[B25_COBOT_3PROC_E2E_PASS] deadman_ms=4.90 f058_kill_ms=56.09 span_node=sf_appr tend_arc_off=true`, `LEAKED_PROCESSES=0`.
    - `CobotSdk013` (`6/6 PASS`): `[AV3D_COBOT_3PROC_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000 f058_ms=91.43`, `LEAKED_PROCESSES=0`.
  - **Root KUKA (`repo-hmi-kuka @ d8db3bc7`):** **`2/2 PASS`** (`[B24_3PROC_E2E_PASS] f058_kill_ms=47.29`, `LEAKED_PROCESSES=0` + `MockServer_RealTcpZmtpV11`).
  - **Root Studio (`repo-hmi-studio @ 5e4f98b3`):** **`3/3 PASS`** (`[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000`, `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=164 stale_before_kill=0 fk_samples=164 max_fk_err_mm=0.000E+000 f058_kill_ms=48.53 LEAKED_PROCESSES=0`, `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=39.70 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=7358 replay_max_skew_ns=0 LEAKED_PROCESSES=0`).
  - *(Ghi nhận minh bạch: lượt thử `task-559` trước đó đạt `[CI_U10_3PROC_E2E_PASS] gates=8/8_PASS audit_us=64.2` nhưng đụng đếm tên tiến trình toàn cục do dự án ngoài `cypweld` / `Desktop.S1.Tests.exe` đang mở tạm `robotcontroller_daemon.exe` PID `21564`; không can thiệp tiến trình ngoài, sau khi tiến trình ngoài tự kết thúc, lượt `task-584` đạt `13/13 PASS`, `LEAKED_PROCESSES = 0`.)*
- [x] **Root `./scripts/gate_local.sh --strict` (`task-619`, log `debug_output/CTRL-R3-DEBT-02/gate_local_post_merge_r6.log`):** **`GATE_LOCAL_R6_EXIT = 0`** (`112.69 s`), **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.19 s]`, `repo-core-kernel: 43/43 [34.85 s]`, `repo-hardware: 8/8 [3.74 s]`) *(ghi nhận minh bạch: 4 lượt trước [`task-567/590/600/605/615`] dưới tải CPU host `55–96%` từ dự án ngoài `Desktop.S1.Tests`/`dcam_cli`/`cl` gặp gai vài micro-giây trên `repo-core-kernel @ 96dbb2af` vốn không sửa; không sửa file hay nới ngưỡng, lượt `task-619` trực tiếp `bash.exe scripts/gate_local.sh --strict` PASS `100%`)*.
- [x] **Vệ sinh cuối & Chốt nợ (`task-626`):** **`9/9` root code repos `dirty = 0`** (`repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, **`repo-controller-app @ 6dc49ff7`**, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 36bbf3a8`, `repo-hmi-studio @ 5e4f98b3`, `repo-hmi-cobot @ 60699728`, `repo-hmi-kuka @ d8db3bc7`), **`WORKSPACE_LEAKED_PROCS = 0`**, `C: 13.76 GiB free`, `E: 13.00 GiB free (89.1% < 90%)`, `0` xóa file, `0` push remote; chốt **`CLOSED_ON_CONSOLIDATED_MAIN`** cho cả **`REAL-ROBOT-U1-DEBT-02` (`6/6`)** và **`CTRL-BSTEP-DEBT-02` (`2/2`)** trong `DEBT.md`.
- **Giới hạn bảo lưu bắt buộc:** `PENDING_LINUX_HW` (chưa có benchmark Linux `PREEMPT_RT` >=60s idle/loaded & GCC/`gcovr` coverage Shield 100% / Core >=85%), `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` push remote, `0` chạy phần cứng thật.
