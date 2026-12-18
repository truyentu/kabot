# Checkpoint: B12-U1-CORE-WELD-IK-WRIST (`R3`)

- **Status:** MERGED_ON_CONSOLIDATED_MAIN (`m2/m2-03-geometric-jacobian` @ `c13b394fcb24175628679cf7c5280d0309ed1362`); `PENDING_HUMAN_SAFETY_REVIEW_R3`; `PENDING_LINUX_HW`
- **Repo / Branch:** `repo-core-kernel` / `b12/core-weld-ik-wrist`
- **Commit:** `b620e4e5245ccb6ddd7e3cd98fe54001f29416c4` (parent `9be240e9cfb2d302ce092534e0f485e0235a3232`, `dirty=[]`)
- **Diff Summary:** `7` files changed, `+756 / -37` (`793 <= 800` lines); `0` root `CMakeLists.txt` edits; public headers `98 < 100` & `85 < 100` lines POD.

## Delivered Scope
1. **`AnalyticalPieperIK.{hpp,cpp}`:** Added `WeldingPieperIkResult`, `RotateTargetAroundToolZ`, and 12-unique-spin `SolveWeldingPieperIk6` with shared `SolvePieperCore` precomputation and exact 0-ULP branch-and-bound pruning (`weld_ik_p50 = 21.6 µs`, `weld_ik_p99 = 38.8 µs < 100 µs`).
2. **`WristSingularityHandler.{hpp,cpp}`:** Inspired 2-level KUKA/ABB/FANUC spherical-wrist singularity handler (`PrepareWristSingularity`, `PrepareWristSingularityAdaptive`, `ComputeWristBlendFactor`, `ShouldApplyWristOverride`, `ApplyWristSingularityOverride`) normalized to `rad` with 0-ULP convex-hull clamping (`wrist_p99 = 0.3 µs`).
3. **Verification & Dual Review:**
   - Worktree CTest: `20/20` PASS (`debug_output/B12-CORE-ALGO-WAVE1-V4/u1_ctest.log`).
   - 1-1 Differential Harness (`char_kinematics`): `1/1` PASS (`ik=1238 fail=0`, `domain=210 fail=0`, 4/4 legacy SHA-256 locked).
   - Strict Gate: `./scripts/gate_local.sh --strict` `9/9` sealed checksums PASS.
   - Dual Read-Only Review (`R3`): `brand-spec-reviewer` Round-2 `PASS` (`0/0/0`) & `brand-code-reviewer` Round-2 `PASS` (`0/0/0`).
