# Plan: B18-U1-CORE-SPLINE-PAYLOAD-TIMING

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Core $C^2$ Arc-Length Cartesian Spline & `CONST_VEL` Scheduler `F017`/`F042` + KSS §5.11 Tool Payload Envelope Derater `F030` + Zero-Heap Phase-Locked RT Cycle Timing Window `F045`/`F047`)
- **Target Repo / Branch:** `repo-core-kernel` / `b18/core-spline-payload-timing` (from `61d41f432ef827cc87b8d7e2dce5ffc00c0d9c97`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Closes curved 3D welding velocity-ripple, uncompensated tool payload inertia, and RT phase-drift telemetry gaps while preserving `abi_rt_v1.h` (`rad`/`rad_s`) and `sizeof(SafetyConfig) == 792`:
1. **`CartesianSplineInterpolator` (`#define EIGEN_NO_MALLOC`, POD, `noexcept`):**
   - Clean-room fixed-capacity (`<= 32` knots) Thomas tridiagonal $C^2$ cubic spline $\mathbf{p}(u)$ (natural or clamped endpoint tangents) + smooth $C^1$ Lie-group $SO(3)$ cubic Hermite orientation interpolation.
   - 5-point Gauss–Legendre cumulative arc-length LUT $s(u)$ with monotone Newton–bisection $u(s)$ inversion (`< 1e-4 mm` accuracy) and curvature-bounded `CONST_VEL` speed cap $v_{\text{eff}} = \min(v_{\text{prog}}, \sqrt{a_{\text{centrip},\max} / \kappa_{\max}})$ coupled to `DoubleSScalar`.
2. **`PayloadAndCycleTiming` (`#define EIGEN_NO_MALLOC`, POD, `noexcept`, `0` `throw`):**
   - `EvaluateToolPayloadEnvelope` (`F030`): KSS §5.11 check on `0 <= mass_kg <= rated_mass_kg`, explicit radial/axial CoG moment $(L_{xy}, L_z) \to (M_{xy}, M_z, M_{\text{static}})$, principal inertia positivity + triangle inequality ($I_x + I_y \ge I_z$ cyclic), Steiner flange inertia, and deterministic conservative joint velocity/acceleration/jerk derating scales (`velocity_scale`, `accel_jerk_scale` $\in [\text{min\_derating\_scale}, 1.0]$; fail-closed on overload / non-physical inertia).
   - `RtCycleTimingWindowPod` (`F045`/`F047`, `M1_ACCEPTANCE` I4): zero-heap ring buffer (`RT_TIMING_RING_CAPACITY = 512`) + `AdvancePhaseLockedDeadlineNs` (prevents catch-up burst after late wake-up) + O(1) `RecordCycleTimingNs` + deterministic `ComputeCycleTimingStats` (`p50`, `p95`, `p99`, `p999`, `max`, `p99_jitter_ns`, `overrun_cycles`). `SafetyShield` retains 100% final Hard-RT servo authority.

## 2. Scope Fence
- **Files Allowed (`5` new files, `0` edits to `CMakeLists.txt`, `SafetyConfig.hpp`, or `SafetyShield.cpp`):**
  1. `include/robotcore/trajectory/CartesianSplineInterpolator.hpp` (`< 90` lines)
  2. `src/trajectory/CartesianSplineInterpolator.cpp` (`<= 300` lines, `#define EIGEN_NO_MALLOC`)
  3. `include/robotcore/safety/PayloadAndCycleTiming.hpp` (`< 85` lines)
  4. `src/safety/PayloadAndCycleTiming.cpp` (`<= 195` lines, `#define EIGEN_NO_MALLOC`)
  5. `tests/test_spline_payload_and_timing.cpp` (`<= 240` lines)
- **Budget:** `PROD_DIFF <= 580 <= 800`, `ALL_DIFF <= 795 <= 800`; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u1_tdd_red.log`) -> TDD Green (`u1_test_spline_payload_timing.log`: Unit $C^2$ knot continuity & arc-length `< 1e-4 mm` + payload/timing branches, Property curvature `CONST_VEL` bound & inertia triangle & phase-locked deadline invariants, Fuzz `10,000`, Timing `p99 < 10 µs`).
2. Full worktree CTest `32/32` PASS (`u1_ctest.log`), `0` prohibited RT/safety tokens, root `./scripts/gate_local.sh --strict` PASS (`u1_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
