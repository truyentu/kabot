# Implementation Plan — `CTRL-R3-DEBT-02-URDF6R-AND-BSTEP-HARDENING`

- **Unit ID:** `CTRL-R3-DEBT-02-URDF6R-AND-BSTEP-HARDENING`
- **Risk Tier:** **`R3`** (Safety / Motion / Workspace Zones / RT-adjacent `#BSTEP` Ring Buffer)
- **Date:** `2026-12-12`
- **Baseline:** Root `repo-controller-app main @ 38683786` (`9/9` root code repos clean, `C02-SIL-U2-DEBT-01` consolidated)
- **Approved Decisions:** `D1=A`, `D2=A`, `D3=A`, `D4=A`, `D5=A` (all Recommended)
- **Worktree / Branch / Build:**
  - Worktree: `debug_output/CTRL-R3-DEBT-02/app-wt`
  - Branch: `fix/ctrl-r3-debt02-urdf6r-and-bstep`
  - Build: `debug_output/CTRL-R3-DEBT-02/build` (MSVC 2022 x64 Release `/W4 /WX`, linked against `debug_output/REAL-ROBOT/reloc_u1_consolidated`)

---

## 1. Objective & Scope Fence
Close 100% of open items in **`REAL-ROBOT-U1-DEBT-02 (#1..#4, #6)`** (recall `#5` closed in `b9d0849d`) and **`CTRL-BSTEP-DEBT-02 (#1..#2)`** on `repo-controller-app`:

### Product Files Allowed (CRLF preserved, all `.cpp < 450 L`, all `.hpp < 100 L`, total product diff `<< 800 L`)
1. `src/jobs/ContinuousMotionExecutor.cpp` (`D1=A`):
   - `:241`: Remove dead `if (!was_sing && sing_active) sing_entry_q = cur_q;` inside `!legacy_dh`.
   - `:195`: Sync `lin_scale_mm` with `SafetyShield` (`(IsFin(sc.jacobian_linear_scale_mm) && sc.jacobian_linear_scale_mm > 0.0) ? sc.jacobian_linear_scale_mm : 1000.0`).
   - `:276`: Retain `prev_scale = std::clamp(std::min(prev_scale, v_ratio * a_ratio), 0.05, 1.0);` with concise physical rationale comment (`next_qd = v_ratio * a_ratio * cmd_qd` from rest).
2. `src/planning/WeldPathConfigPlanner.cpp` (`#2`):
   - `:271-273`: Include `||pkg.ndof_urdf.joints[5].origin_xyz_mm||` (guarded by `pkg.ndof_urdf.arm_dof >= 6u`) alongside `||pkg.ndof_urdf.flange_xyz_mm||` and `||eff_safety.tcp_xyz_mm||` in `l_wrist` so `kuka_kr10r1420` (`joints[5].origin_xyz_mm=[80,0,0]`, `flange=[0,0,0]`) gets the accurate `230 mm` upper bound instead of `150 mm`.
3. `src/ipc/MultiSeamCadZoneCoordinator.cpp` (`D2=A`):
   - `:121-126`: Upgrade 6R `urdf_ndof` `JOG_CARTESIAN` zone preflight from `stride <= 8` downsampling to exact **`stride = 1`** parity with Legacy DH (`CheckZones11` on every step).
4. `src/ipc/ScanToWeldCoordinator.cpp` (`D2=A`):
   - `:6-8`: Remove unused `#include <robotcore/kinematics/NumericalIk6.hpp>`; retain `#include <robotcore/kinematics/AnalyticalPieperIK.hpp>` (direct IWYU owner of `PoseToFkTransform` at `:165`) with explicit comment.
5. `src/exec/BackwardTraceRingBuffer.cpp` (`D3=A`, RT-safe `noexcept`, 0 heap/mutex/throw/I/O, `RT_FORBIDDEN_HITS = 0`):
   - `:279-285`: When `n_segs == 0u && !hit_exact_boundary` (hit `kMaxDegenerateScan = 256u` with `single_statement_stop == false`), anchor `sv = std::min(count_ - 1u, static_cast<std::size_t>(std::floor(std::max(0.0, bstep_u_))))`, compute `is_exact_stop = hit_exact_boundary || (sv == 0u)`. When `!is_exact_stop`, hold stationary (`out.q_cmd = cur_q`, `out.qd_cmd.fill(0.0)`), set `out.exact_stop_reached = false`, keep `bstep_prev_q_ = out.q_cmd`, `bstep_prev_qd_.fill(0.0)`, `bstep_motion_active_ = true`, `UpdateArrowState(true)` so subsequent 1 ms ticks continue scanning seamlessly without teleport, premature stop, or `SafetyShield::reconstructedVelocityValid` drift. Preserve existing exact-stop branch identically when `is_exact_stop == true`.
6. `include/robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp` & `src/ipc/SeamTrackingIpcCoordinator.cpp` (`D4=A`):
   - Add minimal `noexcept` function-pointer DI seam `Fk6EvalFn` (defaulting to `&planning::ComputePackageFk6`, mirroring `ControllerDaemonConfig::disk_probe_fn`) so tests exercise `!bf_ok` and `!tcp_ok -> LOST_DECAY` cleanly with zero `const_cast` and zero weakening of `JobManager` / `SafetyShield` validation.

### Test Files Allowed
7. `tests/test_real_robot_u1_debt01_r3.cpp`:
   - Replace `const_cast` (`:820`) with `Fk6EvalFn` DI testing both `!bf_ok` and `!tcp_ok -> LOST_DECAY` without polling perception.
   - Extend Jacobian FD (`:418-429`) from rows `0..2` to full 6×6 rows `0..5` (spatial angular velocity `[omega_j]_x = ((R_p - R_m)/(2*eps)) * R_0^T`).
   - Add direct non-6R negative tests (`ndof_gantry_ppprr_5dof`, `ndof_workcell_6r_track_pos_9dof`, synthetic `5-DOF + 1E`) for calibration solvers (`ComputeAuthoritativeTcpPose`, `SolveTcpPivotCalibration`, `SolveTcpOrientationAbc2Point`, `SolveHandEyeAxXbFromJoints`) and `ScanToWeld` (`unsupported_kinematics_for_scan_to_weld`).
   - Add direct IPC E2E test for `CALIBRATE_BASE_INDIRECT_4PT` (using `joint_samples_rad`) across all 3 real 6R `urdf_ndof` robots.
   - Add targeted regressions for `#1` (`jacobian_linear_scale_mm = 50.0`), `#2` (`kuka_kr10r1420` `PlanContinuousWeldPath` wrist geometry), `#3` (thin `1.0 mm` keepout zone between `stride = 8` grid points caught fail-closed by `stride = 1`), Group 4 Timing measurement of `CheckTrajectoryWorkspaceZones` (`stride = 1` over `~13,188` steps), and document Windows Non-RT host CPU noise / `High` priority (preserving `< 150 ms` and `< 100 us` thresholds unchanged).
8. `tests/test_ctrl_bstep_debt01_r3.cpp`:
   - `Unit2(g1)`: Retain rest-start corner test and add at-speed runway approaching `L_short` (`EXPECT_GT(max_approach_qd, 0.05)`) into `78.5° / 87° / 89.99° / 90°` corners with zero acc violations.
   - `Unit2(g3)`: Add lower bound `EXPECT_GT(max_br_qd, 0.001)` alongside `EXPECT_LE(max_br_qd, 0.0095)`.
   - `Unit2(h)`: Add `>= 300` consecutive degenerate milestones (`> kMaxDegenerateScan = 256`) after real segments `0..10` with `single_statement_stop = false` (direct + live `MotionSimRunner + BurstStepTrackerN + SafetyShield`: zero teleport, zero premature stop, zero Shield violations, BCO latched) + all-degenerate bounded termination test (`AT_TRACE_START` in `ceil(N/256)` ticks).

### Scope OUT
- `SafetyShield.*`, `RtCycle.*`, `CMakeLists.txt`, `JobManager.*`, `MotionSimRunner.*`, `CollisionPreflightChecker.*`, `WeldWorkflowCoordinator.*`, `IpcDispatcher.cpp`, `config/robots/*.yaml`.
- All 8 sibling code repos (including `repo-core-kernel/src/kinematics/NdofSolverInternal.cpp:205-207,225`), 9 sealed governance files, `ADR-001..012`, `.audit/`.
- Preserve `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` file deletion, `0` push remote, `0` merge to root `main` until Human Safety Review (`R3 Simulation`) sign-off.

---

## 2. Verification & Governance Gates (`R3`, Phase 1)
1. **TDD Red:** Write failing regressions (`#3` thin `1.0 mm` keepout slab missed by `stride = 8`, `CTRL-BSTEP-DEBT-02 #1` teleport on `310` degenerate milestones, `#1` `jacobian_linear_scale_mm = 50.0` mismatch), build and observe deterministic failures before editing product code.
2. **Product Fix & Build:** Apply minimal CRLF-clean edits; MSVC 2022 x64 Release `/W4 /WX` `0W/0E`.
3. **RT Static Audit:** `RT_FORBIDDEN_HITS = 0` on `BackwardTraceRingBuffer.cpp`.
4. **4-Group R3 Verification (`High` priority, `--gtest_repeat=3`):**
   - `test_real_robot_u1_debt01_r3`: `Unit / Property / Fuzz (>=10k) / Timing (<150 ms jog, p99 <100 us collision, zone stride=1 latency)`.
   - `test_ctrl_bstep_debt01_r3`: `Unit / Property / Fuzz (12k) / Timing (11-DOF p50 <10 us, p99 <50 us)`.
5. **Regression CTest:** All affected C++ test suites of `repo-controller-app` `100% PASS`.
6. **Root Strict Gate:** `./scripts/gate_local.sh --strict` (`High` priority) `PASS` (`9/9` protected checksums, `0` forbidden tokens, `100%` CTest).
7. **Dual Independent Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` `2/2 READY` (`0 BLOCKER / 0 MAJOR`), re-verify after any fix.
8. **Phase 1 Local Commit & Stop Gate (`D5=A`):** Commit cleanly on `fix/ctrl-r3-debt02-urdf6r-and-bstep`, verify `WT_DIRTY = 0` and `9/9` root code repos `dirty = 0`, write `docs/plans/CTRL-R3-DEBT-02-URDF6R-AND-BSTEP-HARDENING-checkpoint.md`, and **STOP for Human Safety Review (`R3 Simulation`) sign-off** before `--no-ff` merge into root `main`.
