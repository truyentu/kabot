# Plan: E1-TRJ-SCALAR — Clean-Room 1D Double-S 7-Segment Trajectory Leaf

Trạng thái: AUTHORIZED_BATCH_B2_EXECUTION
Last updated: 2026-11-22

## Scope & Governance
- **Task ID:** `E1-TRJ-SCALAR` | **Risk:** `R3` (RT hot-path sampler `noexcept`/no-heap; 4 safety test groups + mandatory human safety review before merge/hardware)
- **Target Repo / Branch / Worktree:** `repo-core-kernel` / `e1/trj-scalar` (parent `145c2f9d66c2d749bde6e64e36ba26228b521dea`) / `debug_output/E1-TRJ-KIN-B2-V4/u1-scalar-workspace/repo-core-kernel`
- **Read-only Siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a`
- **Files Allowed (`repo-core-kernel`, <= 800 lines total, each `.cpp` < 500 lines):**
  1. `src/trajectory/DoubleSScalar.hpp` *(new internal header, NOT in `include/`)*
  2. `src/trajectory/DoubleSScalar.cpp` *(new clean-room implementation)*
  3. `tests/test_double_s_scalar.cpp` *(new auto-discovered test suite, no `CMakeLists.txt` edit)*

## Design (Clean-Room, Zero Legacy Copy)
- **Domain:** Rest-to-rest symmetric 7-segment constant-jerk Double-S profile ($v_0 = v_1 = 0, a_0 = a_1 = 0$), unit-agnostic (`U`, `U/s`, `U/s^2`, `U/s^3`, `s`), exact O(1) closed-form duration solver (0 iterative loops):
  1. `ZERO`: $D = |q_1 - q_0| = 0 \implies T = 0$, all phase durations 0.
  2. `CRUISE_TRAP_ACCEL`: $V \cdot J \ge A^2$ and $D \ge V (A/J + V/A) \implies T_j = A/J, T_a = V/A - T_j, T_v = (D - V(T_j + V/A))/V$.
  3. `CRUISE_TRI_ACCEL`: $V \cdot J < A^2$ and $D \ge 2 V \sqrt{V/J} \implies T_j = \sqrt{V/J}, T_a = 0, T_v = (D - 2 V T_j)/V$.
  4. `ACC`: no cruise ($T_v = 0$) and $D \ge 2 A^3 / J^2 \implies T_j = A/J$, cancellation-free quadratic $T_a = \frac{2(D/A - 2 T_j^2)}{\sqrt{T_j^2 + 4 D/A} + 3 T_j}$.
  5. `TRI`: no cruise, peak accel $< A \implies T_j = \sqrt[3]{D / (2 J)}, T_a = T_v = 0$.
- **Immutable Snapshot & Fail-Closed Contract (closes `CHAR-DEBT-01`):**
  - `DoubleSScalarPlan` & `DoubleSScalarSample`: fixed-size trivially-copyable POD (`static_assert(std::is_trivially_copyable_v<...>)`), default `valid = false`.
  - `PlanRestToRest(const DoubleSScalarRequest& req, DoubleSScalarPlan& out) noexcept`: Non-RT construction into local `candidate`, verifies all inputs finite, limits `> 0`, finite `q1 - q0`, finite phase times/knots, integrated terminal closure within frozen tolerance, and non-overflowing `total_duration`. On any error, returns explicit `PlanStatus != OK` and leaves `out` untouched.
  - `Sample(const DoubleSScalarPlan& plan, double t, DoubleSScalarSample& out) noexcept`: RT read-only evaluation on immutable snapshot. Returns `SampleStatus`:
    - `!plan.valid` -> `INVALID_PLAN` (out unchanged)
    - `!std::isfinite(t)` -> `NONFINITE_TIME` (out unchanged; rejects `NaN`, `+Inf`, `-Inf`)
    - `t < 0.0 || t > plan.total_duration` -> `OUT_OF_RANGE` (out unchanged; fail-closed, no silent clamping)
    - Exact endpoints `t == 0.0` -> `(q0, 0, 0, 0)`, `t == total_duration` -> `(q1, 0, 0, 0)`; interior `t` evaluated from precomputed phase knot `(t_k, q_k, v_k, a_k)` and `j_k` using Horner form, verifying finite output before writing `out`.

## Verification Plan
1. Auto-discovered `test_double_s_scalar` (12/12 CTest PASS, MSVC Release `/W4 /WX`):
   - **Unit + Independent Analytic Oracle** (pre-flight self-checks fatal before SUT; all 5 regimes; reflection/translation/unit scaling; two-sided continuity via `nextafter` at all 8 phase boundaries; unclamped `T-minus`; all invalid inputs, overflow, `!valid`, `NaN/±Inf`, out-of-range `t`, failed-replan immutability).
   - **Property:** monotonicity, bounds $|v| \le V$, $|a| \le A$, $|j| \le J$, independent integration agreement under frozen budgets.
   - **Fuzz:** `>= 10,000` seeded random trials (valid + extreme/NaN/Inf/negative/overflow) across `PlanRestToRest` & `Sample`: 0 crash, 0 throw, 0 nonfinite on `OK`.
   - **Timing:** `>= 100,000` calls to `Sample` with warmup: `p50 < 10 us`, `p99 < 50 us` (`PENDING_LINUX_HW` preserved).
2. Exact `gate_local.sh` RT-prohibited token regex scan over `repo-core-kernel/src/trajectory/**` -> 0 hits.
3. `./scripts/gate_local.sh --strict` via Git Bash -> PASS (9/9 checksums, 2/2 + 12/12 + 4/4).
4. Native read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS (0 BLOCKER, 0 MAJOR), re-verify after final edit, local commit on `e1/trj-scalar`.
