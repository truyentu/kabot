# Checkpoint: B18-U1-CORE-SPLINE-PAYLOAD-TIMING

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Risk Tier:** `R3` (Core $C^2$ Arc-Length Cartesian Spline & `CONST_VEL` Scheduler `F017`/`F042` + KSS §5.11 Tool Payload Envelope Derater `F030` + Zero-Heap Phase-Locked RT Cycle Timing Window `F045`/`F047`)
- **Repo / Branch:** `repo-core-kernel` / `b18/core-spline-payload-timing`
- **Base Commit:** `61d41f432ef827cc87b8d7e2dce5ffc00c0d9c97`
- **Unit Commit:** `a1a69de075abfb9835a6934d2fc5ad3d198febd9`
- **Status:** `COMMITTED_ON_UNIT_BRANCH` (`dirty=0`, `0` file deletions, `PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget
- `include/robotcore/trajectory/CartesianSplineInterpolator.hpp` (new, `79 < 90 < 100` lines)
- `src/trajectory/CartesianSplineInterpolator.cpp` (new, `281 <= 300 <= 500` lines, `#define EIGEN_NO_MALLOC`)
- `include/robotcore/safety/PayloadAndCycleTiming.hpp` (new, `71 < 85 < 100` lines)
- `src/safety/PayloadAndCycleTiming.cpp` (new, `130 <= 195 <= 500` lines, `#define EIGEN_NO_MALLOC`)
- `tests/test_spline_payload_and_timing.cpp` (new, `230 <= 240` lines)
- **Diff Summary:** `5` new files (`0` edits to `CMakeLists.txt`, `SafetyConfig.hpp`, or `SafetyShield.cpp`), `PROD_DIFF = 561 <= 580 <= 800`, `ALL_DIFF = 791 <= 795 <= 800`, `sizeof(SafetyConfig) == 792` unchanged.

## 2. Technical Summary & Safety Invariants
- Implemented clean-room POD zero-heap `#define EIGEN_NO_MALLOC` `CartesianSplineInterpolator`:
  - Fixed-capacity (`<= 32` knots) Thomas tridiagonal $C^2$ cubic spline $\mathbf{p}(u)$ (natural & clamped endpoint tangents) + $C^1$ Lie-group $SO(3)$ cubic Hermite orientation via exact right Jacobian $J_r(\boldsymbol{\phi})$ / $J_r^{-1}(\mathbf{r}_k)$ on $\theta \in [0, \pi]$.
  - 5-point Gauss–Legendre cumulative arc-length LUT ($8$ subdivisions/segment) with O(1) structural header/bracket validation (`IsValidSplineHeader`, `IsValidSegmentFast`), safeguarded Newton–bisection inversion (`< 1e-4 mm`), and 65-point curvature-bounded `CONST_VEL` `DoubleSScalar` scheduling (`PlanRestToRest` & `PlanBoundarySpeeds`).
- Implemented clean-room POD zero-heap `#define EIGEN_NO_MALLOC` `PayloadAndCycleTiming` (`0` `throw`):
  - `EvaluateToolPayloadEnvelope` (`F030`, KSS §5.11): explicit radial/axial CoG arms $(L_{xy}, L_z)$ and wrist moments $(M_{xy}, M_z, M_{\text{static}})$, rigid-body principal inertia triangle inequality, Steiner flange inertia, and monotone conservative velocity/accel/jerk derating (`[min_derating_scale, 1.0]`; fail-closed `0.0` on overload/fault).
  - `RtCycleTimingWindowPod` (`RT_TIMING_RING_CAPACITY = 512`): `AdvancePhaseLockedDeadlineNs` (`uint64_t`-overflow-safe phase-locked deadline without catch-up bursts), O(1) `RecordCycleTimingNs` (`IsValidTimingWindow`), and stack-only `ComputeCycleTimingStats`. `SafetyShield` retains 100% final Hard-RT servo authority.

## 3. Verification & Independent Dual Subagent Review
- **TDD Red -> Green:** [u1_tdd_red.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u1_tdd_red.log) (`0` passed, `4` failed) -> [u1_test_spline_payload_timing.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u1_test_spline_payload_timing.log) (`4/4` `R3` suites PASS: Unit $C^2$/off-LUT `< 1e-6 mm`/3D RPY $\boldsymbol{\omega}_{\text{base}}$ finite-diff/$\theta=\pi$/`PlanBoundarySpeeds`/KSS radial vs axial moment, Property curvature clamp/sub-arc `< 1e-4 mm`/cuboid inertia triangle/200-cycle phase-locked deadline, Fuzz `10,000`, Timing `p99 < 10 µs`).
- **Worktree CTest & Strict Gate:** `32/32` CTest PASS (`9.25 s`, [u1_ctest.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u1_ctest.log)); root `./scripts/gate_local.sh --strict` PASS (`9/9` protected checksums, [u1_gate_local.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u1_gate_local.log)).
- **Dual Read-Only Review (Round 2 Final Verification):**
  - `brand-spec-reviewer` ([2f32e970](conversation://2f32e970-8d44-4fc1-82ae-4f95ae354f99)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([ae299f19](conversation://ae299f19-abca-4447-9169-37f82ca31722)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
