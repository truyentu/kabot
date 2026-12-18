# Checkpoint: `B12-U3-CORE-CARTESIAN-LIN-CIRC-BLEND` (`R3`)

- **Date:** 2026-11-24
- **Repo / Branch:** `repo-core-kernel` / `b12/core-cartesian-interp`
- **Commit:** `65a7d66fa6eff73859aab57011c27be2ba5b352d` (parent `7323af1aa90ddcb5346eb17d4f713a87704a1183`, merged `--no-ff` into `m2/m2-03-geometric-jacobian` @ `c13b394fcb24175628679cf7c5280d0309ed1362`, `dirty=[]`)
- **Risk Tier:** `R3` (Core Trajectory / RT Sampler — `PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)

## Scope & Diff Summary (`3` new files, `796 <= 800` lines, `0` `CMakeLists.txt` edits)
1. `include/robotcore/trajectory/CartesianInterpolator.hpp` (`93 < 100` lines POD, `static_assert` trivial/standard-layout & `noexcept` on all 6 structs and 7 public functions)
2. `src/trajectory/CartesianInterpolator.cpp` (`416 <= 500` lines, `0` RT forbidden tokens):
   - `PlanMoveL` / `SampleMoveL`: boundary-speed S-curve + Lie-group SLERP with exact analytical base-frame angular velocity, 0-ULP convex-hull clamp, `orientation_only` ($180^\circ$ antipodal-safe) and `stationary` support.
   - `PlanMoveC` / `SampleMoveC`: 3-point circumcenter + positive sweep around oriented plane normal $\hat{\mathbf{n}} = \frac{(p_2-p_1)\times(p_3-p_1)}{\|\dots\|}$ (smooth across $\pi$, handles short & $>180^\circ$ long arcs) + exact centripetal acceleration $-\dot{s}^2/R\,\hat{\mathbf{r}}$.
   - `PlanCartesianCornerBlend` / `SampleCartesianCornerBlend`: Quadratic Bezier corner blend bounded strictly by `radius_mm`, 16-interval 4-point Gauss–Legendre arc-length LUT + safeguarded Newton–bisection (`|err| <= s_tol`), and $C^\infty$ **De Casteljau Quadratic SLERP on $SO(3)$** with analytical Left-Jacobian (`RodriguesRot`, `LeftJacSO3`, `LeftJacInvSO3`) base-frame angular velocity.
3. `tests/test_cartesian_interpolator.cpp` (`287` lines): 4-group `R3` tests (Unit + 6-DOF closed-loop `MoveL1 -> CornerBlend -> MoveL2 -> MoveC` through `PieperIK` + `WristSingularityHandler` + `RtCycle::Prepare` + `SafetyShield` `HARD_REJECT` + 10k Fuzz + Timing).

## Verification & Dual Independent Review
- **TDD Red -> Green:** `debug_output/B12-CORE-ALGO-WAVE1-V4/u3_tdd_red.log` -> `u3_ctest.log` (`22/22` CTest PASS)
- **RT Timing (`5,000` samples after warmup):** `movel_p99 = 0.3 us`, `movec_p99 = 0.4 us`, `blend_p99 = 1.0 us` (`<< 50 us`)
- **Differential Parity vs SHA-256-locked Legacy (`u3_char_cartesian.log`):** `checks=6900 fails=0` (`1/1` PASS, `legacy_sha256_unchanged=true`)
- **Strict Gate (`u3_gate_local.log`):** `9/9` protected checksums PASS, `LOCAL_GATE: PASS`
- **Dual Review:**
  - `B12-U3 Spec Reviewer` (`2b8bf7bf-d4df-481f-a016-a0771e3ea09e`): Round-1 & Round-2 `PASS` (`0/0/0`)
  - `B12-U3 Code Reviewer` (`2eaa8bd9-4391-4ee9-93b0-c9bd6a7201c6`): Round-1 caught $C^0$ angular velocity jump at `u=0.5` (`MAJOR-1`) + `MINOR-1..4`; all resolved via De Casteljau $SO(3)$ + Left-Jacobian -> Round-2 `PASS` (`0/0/0`)
