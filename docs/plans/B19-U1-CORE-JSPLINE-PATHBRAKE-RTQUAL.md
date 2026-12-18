# Plan: B19-U1-CORE-JSPLINE-PATHBRAKE-RTQUAL

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Last updated:** `2026-11-29`
- **Risk Tier:** `R3` (Core $C^2$ Multi-Axis `PTP_SPLINE` & `$EX_AX_IGNORE` + KUKA `STOP 2` Path-Maintaining Brake `F013`/`F017`/`F018`/`F076` + Zero-Heap RT Platform Qualification Gate `F045`/`F047`/`F086`)
- **Target Repo / Branch:** `repo-core-kernel` / `b19/core-jspline-pathbrake-rtqual` (from `fb5c39f96c0ff967bfe32eed95613db539503450`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
1. **`JointSplinePlannerN` (`#define EIGEN_NO_MALLOC`, POD, `noexcept`):**
   - Clean-room fixed-capacity (`<= 32` knots, `num_joints in [6, 11]`) Thomas tridiagonal $C^2$ natural cubic joint spline $Q_i(u)$ with optional `TIME_BLOCK` segment parameterization and KSS 8.3 §11.6.11 `external_axis_ignore_mask` (`$EX_AX_IGNORE` freezing ignored external axes `E1..E5` at initial knot angle with zero derivatives; inactive slots `num_joints..10` fail-closed `== 0.0`).
   - Exact closed-form segment polynomial extremum checks for joint position bounds `[q_min_rad, q_max_rad]` plus analytic suprema $(D_{1,i}, D_{2,i}, D_{3,i})$ bounding global scalar Double-S profile $(V_u, A_u, J_u)$ under `plan_speed_scale` and `accel_jerk_scale`.
   - KUKA `STOP 2` (`#PATH_MAINTAINING`) controlled braking (`InitPathMaintainingBrakeN` + `StepPathMaintainingBrakeN`) decelerating $u(t)$ monotonically to standstill ($|\dot{q}_i| \le \ddot{q}_{\max,i}\Delta t$) strictly on $Q(u)$ without chord shortcut or limit violation.
2. **`RtPlatformQualification` (`#define EIGEN_NO_MALLOC`, POD, `noexcept`, `0` prohibited RT tokens):**
   - `SanitizeRtLoopConfig` clamping OSADL safe `SCHED_FIFO` priority `[1, 90]` (never `99`), CPU core `[-1, 1023]`, stack prefault `[0, 1024] KB`, and `SplitAbsMonotonicNs` for `clock_nanosleep(TIMER_ABSTIME)`.
   - `ProbeRtPlatform` / `ActivateCurrentThreadRt` (`#ifdef __linux__` `uname`/`mlockall`/`pthread_setschedparam`/`pthread_setaffinity_np`; honest `preempt_rt_detected = false`, `hard_rt_certified = false` on Windows preserving `PENDING_LINUX_HW`) + deterministic `EvaluateRtQualificationGate` over `RtCycleTimingStatsPod`.

## 2. Scope Fence
- **Files Allowed (`5` new files, `0` edits to `CMakeLists.txt`, `SafetyConfig.hpp`, or `SafetyShield.cpp`):**
  1. `include/robotcore/trajectory/JointSplinePlannerN.hpp` (`< 100` lines)
  2. `src/trajectory/JointSplinePlannerN.cpp` (`<= 500` lines, `#define EIGEN_NO_MALLOC`)
  3. `include/robotcore/rt/RtPlatformQualification.hpp` (`< 100` lines)
  4. `src/rt/RtPlatformQualification.cpp` (`<= 500` lines, `#define EIGEN_NO_MALLOC`)
  5. `tests/test_joint_spline_and_rt_qual.cpp`
- **Budget:** `PROD_DIFF <= 800`, `ALL_DIFF <= 800`; `0` deletions; `sizeof(SafetyConfig) == 792`.

## 3. Verification Criteria
1. TDD Red (`u1_tdd_red.log`) -> TDD Green (`u1_test_joint_spline_rt_qual.log`: Unit $C^2$ continuity / `$EX_AX_IGNORE` / `STOP 2` on-curve braking / RT qual failure flags, Property v/a/j/q bounds & OSADL `[1, 90]` clamp & Windows `hard_rt_qualified == false`, Fuzz `10,000`, Timing `p99 < 15 µs`).
2. Full worktree CTest `33/33` PASS (`u1_ctest.log`), `0` prohibited RT/safety tokens, root `./scripts/gate_local.sh --strict` PASS (`u1_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
