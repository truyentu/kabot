# Checkpoint: B15-U2-CORE-RT-SEAM-CORRECTION

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Risk Tier:** `R3` (`PENDING_HUMAN_SAFETY_REVIEW_R3` before real hardware; `PENDING_LINUX_HW` retained)
- **Repo / Branch:** `repo-core-kernel` / `b15/core-rt-seam-correction`
- **Commit:** `d93b569081868548a3399caa937b2cde8e96b83b` (parent `93eb3a4da8dce7e7fed8908b63562d5c247e05af`, `dirty=0`)
- **Diff Summary:** `7` files (`PROD_DIFF = 381 <= 800`, `ALL_DIFF = 712 <= 800`, `0` `CMakeLists.txt` edits, `0` deletions):
  - `include/robotcore/safety/SafetyConfig.hpp` (`39` lines — `bool allow_seam_offset = false` at padding `offset 391`, `sizeof == 792`, `alignof == 8`, `offsetof(dh) == 392`)
  - `include/robotcore/rt/RtSeamCorrection.hpp` (`61` lines — POD `RtSeamStatePod` & `RtSeamCorrector`, `<= 5.0 mm` / `<= 5 deg` envelope, `<= 20%` `ADR-004` authority cap)
  - `src/rt/RtSeamCorrection.cpp` (`269` lines — `#define EIGEN_NO_MALLOC`, `0` RT forbidden tokens, fast analytical Standard-DH SI Jacobian + manipulability-adaptive DLS `LDLT<Matrix6>`, discrete deadbeat acceleration-bounded stopping & superposition into `(target_q, target_qd)`)
  - `include/robotcore/rt/RtCycle.hpp` (`25` lines) & `src/rt/RtCycle.cpp` (`96` lines — state rollback on stale/replay, velocity halt on `REJECT`/`RT_OP_HOLD`, 100% `SafetyShield::Verify` enforcement, published command clears `seam_offset_enabled = 0`)
  - `src/config/RobotPackageLoader.cpp` (`495` lines — optional `safety.allow_seam_offset` boolean defaulting `false`)
  - `tests/test_rt_seam_correction.cpp` (`331` lines — 4 `R3` groups: Unit, Property closed-loop + 20% cap + decay, Fuzz 10k, Timing)
- **Verification Evidence:**
  - TDD Red (`u2_tdd_red.log`) -> TDD Green (`u2_test_seam.log`: `4/4` PASS, `RtCycle+SeamOffset p50 = 7.7 µs`, `p99 = 10.0 µs < 25 µs`).
  - Worktree CTest (`u2_ctest.log`): `29/29` PASS (`9.41 s`); RT forbidden-token scan: `0` failures.
  - Root Strict Gate (`u2_gate_local.log`): `9/9` protected checksums PASS, `2/2 + 27/27 + 4/4` CTest PASS.
- **Dual Independent Review (`AGENTS.md` Rule 12–13):**
  - `brand-spec-reviewer` (`88f471f4-a06c-45d4-9f93-da27925a112a`): Round 1 `1 MAJOR / 2 MINOR / 1 NIT` -> fixed & re-verified -> Round 2 **`PASS` (`0/0/0/0`)**.
  - `brand-code-reviewer` (`97a3d69d-be34-4982-8856-8b48a005811f`): Round 1 `1 MAJOR / 3 MINOR` -> fixed & re-verified -> Round 2 **`PASS` (`0/0/0/0`)**.
