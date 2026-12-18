# Checkpoint: B12-U2-CORE-DOUBLES-LOOKAHEAD (`R3`)

- **Status:** MERGED_ON_CONSOLIDATED_MAIN (`m2/m2-03-geometric-jacobian` @ `c13b394fcb24175628679cf7c5280d0309ed1362`); `PENDING_HUMAN_SAFETY_REVIEW_R3`; `PENDING_LINUX_HW`
- **Repo / Branch:** `repo-core-kernel` / `b12/core-doubles-lookahead`
- **Commit:** `7323af1aa90ddcb5346eb17d4f713a87704a1183` (parent `b620e4e5245ccb6ddd7e3cd98fe54001f29416c4`, `dirty=[]`)
- **Diff Summary:** `7` files changed, `total_diff = 790 <= 800` lines; `0` root `CMakeLists.txt` edits; public headers `91 < 100` & `69 < 100` lines POD; `sizeof(DoubleSScalarPlan) == 448` ABI layout preserved.

## Delivered Scope
1. **`DoubleSScalar.{hpp,cpp}`:** Added `DoubleSBoundaryRequest`, `PlanStatus::INFEASIBLE_BOUNDARY_SPEED`, `DoubleSRegime::BOUNDARY_SPEED`, and `PlanBoundarySpeeds` (Biagiotti–Melchiorri Alg 3.1 + 100-iteration monotone lower-bracket bisection + fail-closed IEEE-754 mantissa exhaustion guard), preserving `PlanRestToRest` 100% (`sample_p99 = 0.1 µs`, `boundary_ds_p99 = 1.8 µs`).
2. **`VelocityLookAhead.{hpp,cpp}`:** Inspired Ni et al. (2015) `CornerAngle`, `MaxCornerVelocity`, `TransitionDistance`, `MaxReachableVelocity`, and atomic 4-pass `OptimizeVelocityLookAhead` (`MAX_LOOKAHEAD_SEGMENTS = 2048`, zero heap, `noexcept`), upgraded with exact 0-ULP `TransitionDistance` inversion so 100% of output segments plan cleanly in `PlanBoundarySpeeds` (`lookahead16_p99 = 55.7 µs`).
3. **Verification & Dual Review:**
   - Worktree CTest: `21/21` PASS (`debug_output/B12-CORE-ALGO-WAVE1-V4/u2_ctest.log`).
   - 1-1 Differential Harness (`char_double_s_scalar`): `1/1` PASS (`math_checks=36039 fail=0`, `domain_checks=2880 fail=0`, 4/4 legacy SHA-256 locked).
   - Strict Gate: `./scripts/gate_local.sh --strict` `9/9` sealed checksums PASS.
   - Dual Read-Only Review (`R3`): `brand-spec-reviewer` Round-2 `PASS` (`0/0/0`) & `brand-code-reviewer` Round-2 `PASS` (`0/0/0`).
