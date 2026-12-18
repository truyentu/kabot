# Plan: E1-TRJ-PTP6 — Clean-Room 6-Axis Joint-Space Synchronized PTP Trajectory

Trạng thái: AUTHORIZED_BATCH_B2_EXECUTION
Last updated: 2026-11-22

## Scope & Governance
- **Task ID:** `E1-TRJ-PTP6` | **Risk:** `R3` (RT 6-axis sampler + motion-limit/override boundary; 4 safety test groups + closed-loop `RtCycle -> SafetyShield` integration test + mandatory human safety review before merge/hardware)
- **Target Repo / Branch / Worktree:** `repo-core-kernel` / `e1/trj-ptp6` (parent: `e1/trj-scalar` commit) / `debug_output/E1-TRJ-KIN-B2-V4/u2-ptp6-workspace/repo-core-kernel`
- **Read-only Siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a`
- **Files Allowed (`repo-core-kernel`, <= 800 lines total, each `.cpp` < 500 lines):**
  1. `src/trajectory/JointMotionLimits6.hpp` *(new internal header, NOT in `include/`)*
  2. `src/trajectory/JointPtp6.hpp` *(new internal header, NOT in `include/`)*
  3. `src/trajectory/JointPtp6.cpp` *(new clean-room implementation)*
  4. `tests/test_ptp6_trajectory.cpp` *(new auto-discovered test suite, no `CMakeLists.txt` edit)*

## Design (Clean-Room, Decoupled from `CHAR-DEBT-02`, Resolving `M-TRJ` Scope of `CHAR-DEBT-03`)
1. **Validated Motion Limits (`JointMotionLimits6.hpp`):**
   - POD struct `JointMotionLimits6` (6 active revolute joints; units `rad`, `rad/s`, `rad/s^2`, `rad/s^3`, `cycle_ns`, `dt_s`; default `valid = false`, zero hardcoded defaults).
   - `JointMotionCap6` (optional tighter planner cap `qd_max_rad_s`, `qdd_max_rad_s2`).
   - `BuildJointMotionLimits6(const safety::SafetyConfig& safety_cfg, const std::array<double, 6>& qddd_max_rad_s3, JointMotionLimits6& out, const JointMotionCap6* optional_cap = nullptr) noexcept`:
     - Enforces `safety_cfg.num_joints == 6`, valid `cycle_ns` in `[1, 1000000000]`, finite `q_min < q_max`, `qd_max > 0`, `qdd_max > 0` sourced authoritatively from `SafetyConfig`, and explicitly supplied finite `qddd_max_rad_s3[i] > 0`.
     - If `optional_cap != nullptr`: rejects fail-closed if any cap is nonfinite, `<= 0`, or exceeds `SafetyConfig`'s `qd_max`/`qdd_max`.
     - Preserves `SafetyConfig` layout (792 bytes), `SafetyShield`, `RobotPackageLoader`, and `abi_rt_v1.h` 100% untouched. Failure leaves `out` unchanged.
2. **Synchronized 6-Axis Joint-Space PTP (`JointPtp6.hpp` / `JointPtp6.cpp`):**
   - Consumes `DoubleSScalar` leaf (`src/trajectory/DoubleSScalar.hpp`), zero Eigen/KDL/yaml/spdlog/legacy coordinator dependencies (`CHAR-DEBT-02`).
   - Explicit `plan_speed_scale` in `(0, 1]` (NOT named `override_pct`): rejects fail-closed on nonfinite, `<= 0`, or `> 1.0`.
   - Validates `limits.valid`, `q0[i]` & `q1[i]` finite and inside `[q_min[i], q_max[i]]`.
   - Every moving axis (`q0[i] != q1[i]`) planned via `PlanRestToRest`; no arbitrary `minMoveDeg` threshold dropping slow/small axes (`CASE-15`).
   - All-stationary (`q0 == q1` on all 6 axes within valid bounds) produces a valid stationary snapshot (`total_duration = 0`, `num_steps = 0`, `Sample(0)` returns `q0, 0, 0, 0`).
   - Common synchronized duration: `T_i_cand = T_i_native / plan_speed_scale`, `T_raw = max_i T_i_cand`, `num_steps = ceil(T_raw / dt_s)` with `uint64_t` overflow check (`<= 2^52` for exact IEEE-754 double step arithmetic!), `total_duration = num_steps * dt_s`, ensuring `total_duration >= T_i_native` for all axes (incrementing step if IEEE-754 rounding under-shoots) and `time_scale[i] = T_i_native / total_duration` in `(0, 1]` with `r_i <= 1.0`.
   - RT Read-Only Samplers (`SampleJointPtp6(plan, t, out) noexcept` and `SampleJointPtp6Step(plan, step_index, out) noexcept`):
     - Fail-closed on `!plan.valid`, corrupted snapshot invariants, `!isfinite(t)`, `t < 0 || t > total_duration`, `step_index > num_steps`. Failure leaves `out` unchanged.
     - Chain-rule scaling: `tau_i = clamp_to_native(r_i * t)`, `q_i = s.q`, `qd_i = r_i * s.v`, `qdd_i = r_i^2 * s.a`, `qddd_i = r_i^3 * s.j`; exact boundary endpoints at `t == 0` / `t == total_duration`.
   - **Boundary with `RtCycle::override_pct`:** Feed `Ptp6Sample` into `RtCommandV1` with mandatory `cmd.override_pct = 1.0f` (never double-scale with `RtCycle`'s feedback-relative override); E-stop/hold remains governed by `SafetyShield`/`RtCycle`.

## Verification Plan
1. Auto-discovered `test_ptp6_trajectory` (13/13 CTest PASS, MSVC Release `/W4 /WX`):
   - **Unit + Independent Chain-Rule Oracle:** `BuildJointMotionLimits6` validation/fail-closed/immutability; mixed directions + stationary axes (`CASE-14`), slow tiny-move axis stretching `T_common` (`CASE-15`), `dt = 1/4/7.5/20 ms` & step-count overflow (`CASE-16`), `plan_speed_scale` (`0.25/0.5/1.0`, reject `0/<0/>1/NaN/Inf`) & frozen snapshot after config mutation (`CASE-17`), independent chain-rule + central finite-difference cross-check, corrupted snapshot & out-of-range fail-closed.
   - **Property:** per-axis bounds `q in [q_min, q_max]`, `|qd| <= V`, `|qdd| <= A`, `|qddd| <= J`, synchronized arrival at `T_common`, `T_common >= T_i_native`, exact Simpson integration agreement over `SampleJointPtp6` outputs.
   - **Fuzz:** `>= 10,000` seeded random trials (valid + all 6 special fault values independently in `limits`, `req`, `t`, `step`) -> 0 crash, 0 throw, 0 nonfinite on `OK`, unchanged `out` on failure.
   - **Timing:** `>= 100,000` calls to `SampleJointPtp6` with warmup & anti-DCE checksum: `p50 < 10 us`, `p99 < 50 us` (`PENDING_LINUX_HW` preserved).
   - **Closed-Loop Integration:** `JointPtp6` -> `RtCommandV1(override_pct = 1.0f)` -> `RtCycle::Prepare` -> `SafetyShield` (`HARD_REJECT`, 0 edits to Shield/RtCycle): 100% `RT_VERDICT_ACCEPT` across valid trajectory (`scale=0.99`), explicit boundary check at `scale=1.0`, and immediate `RT_VERDICT_REJECT` on injected E-stop / stale feedback.
2. Exact RT-prohibited token scan over `repo-core-kernel/src/trajectory/**` -> 0 hits; `./scripts/gate_local.sh --strict` PASS (9/9, 2/2 + 13/13 + 4/4).
3. Native read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS (0 BLOCKER, 0 MAJOR), re-verify after final edit, local commit on `e1/trj-ptp6`.
