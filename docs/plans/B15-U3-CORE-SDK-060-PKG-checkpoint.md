# Checkpoint: B15-U3-CORE-SDK-060-PKG

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Unit:** `B15-U3-CORE-SDK-060-PKG` (`R2`)
- **Repo / Unit Branch:** `repo-core-kernel` / `b15/core-sdk-060`
- **Parent -> Unit Commit:** `d93b569081868548a3399caa937b2cde8e96b83b` -> **`31deda575cb35113c280c79519b92f61d32e0264`**
- **Consolidated Root Branch (`m2/m2-03-geometric-jacobian`) Merge (`--no-ff`):** `6eadcf32cf0e99f73fc7a65907d7524fee88dc79` + `31deda575cb35113c280c79519b92f61d32e0264` -> **`f1aa2e1db8b2c4d5fd950cf9417ba853b5eacc38`**
- **Status:** `COMMITTED_AND_CONSOLIDATED` (`PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget
- **Exact 5 files (`+189 / -39 = 228 <= 800`, `PROD_DIFF = 68 <= 800`, `0` edits to `src/` or `include/`, `0` deletions):**
  1. `CMakeLists.txt` (`+1 / -1`: `project(robotcore_kernel VERSION 0.6.0)`)
  2. `README.md` (`+34 / -32`: SDK `0.6.0` public header allowlist `22` `.hpp`, `20` `.obj` in `robotcore_kernel.lib`, `27` installed files, `24` `!IsComplete` assertions)
  3. `tests/sdk_consumer/CMakeLists.txt` (`+2 / -2`: `VERSION 0.6.0`, `ROBOTCORE_FIND_VERSION "0.6"`)
  4. `tests/sdk_consumer/main.cpp` (`+101 / -3`: `TestB15Wave4NumIkAndRtSeamSurface` covering both `MA2010` `ANALYTICAL` & `UR10e` `NUMERICAL` `SelectEffectiveIkSolver` / `SolveRobotIk6` / `SolveWeldingRobotIk6` + 180-cycle closed-loop `RtSeamCorrection` step & smooth decay to `0.0` under 5-flag `SafetyShield` `HARD_REJECT` + `> 5 mm` `RT_V_PROCESS` reject + `24` `!IsComplete` compile-time decoupling checks)
  5. `tests/test_kinematics_public_api.cpp` (`+51 / -1`: `NumericalIk6.hpp` decoupling & `MA2010`/`UR10e` dispatch tests)

## 2. Verification & Independent Dual Review Evidence
- **Worktree CTest:** `29/29` PASS (`debug_output/B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4/u3_ctest.log`).
- **Relocated Split-Prefix Consumer Verification (`ADR-003`):**
  - `KDL=ON` (`u3_relocated_kdl_on.log`): `27` installed files (`22` `.hpp`, `4` `.cmake`, `1` `.lib`), `20` `.obj`, `0` `.pdb`, `3/3` consumer CTest PASS, `6/6` negative `find_package` checks (`0.5`, `0.6.1`, `0.7`, `1.0`, `0.0`, `NonExistent`) fail-closed (`exit=1`), `0` source/path leaks.
  - Real `KDL=OFF` (`u3_relocated_kdl_off.log`): `KDL_OFF_CONFIG_VERIFIED=OFF`, `3/3` consumer CTest PASS, `ZERO_LEAK_MATCH_COUNT=0`.
- **Dual Read-Only Review (Round 2):**
  - `brand-spec-reviewer` (`f5eac9b4-31da-4b56-8299-7b4622e25d45`): **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).
  - `brand-code-reviewer` (`2da8eefa-0a08-475f-bcb7-2744f29c554c`): **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).
- **Post-Merge Root Strict Gate (`u3_gate_local_post_merge.log`):** `9/9` protected checksums PASS, `repo-contracts` `2/2` PASS, `repo-core-kernel` `29/29` PASS, `repo-hardware` `4/4` PASS (`LOCAL_GATE: PASS`).
