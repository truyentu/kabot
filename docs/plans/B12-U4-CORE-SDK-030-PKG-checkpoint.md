# Checkpoint: `B12-U4-CORE-SDK-030-PKG` (`R2` + Root Consolidation)

- **Date:** 2026-11-24
- **Repo / Worktree Branch:** `repo-core-kernel` / `b12/core-sdk-030` @ `69b34365840063f4bf44eefe9b7ea7d062173590` (parent `65a7d66fa6eff73859aab57011c27be2ba5b352d`)
- **Root Consolidated Branch:** `m2/m2-03-geometric-jacobian` @ **`c13b394fcb24175628679cf7c5280d0309ed1362`** (`dirty=[]`)
- **Risk Tier:** `R2` Packaging (`PENDING_HUMAN_SAFETY_REVIEW_R3` retained for `B12-U1..U3` `R3` code; `PENDING_LINUX_HW`)

## Scope & Diff Summary (`4` files, `+94 / -31 = 125 <= 800` lines)
1. `CMakeLists.txt`: approved 1-line bump `VERSION 0.2.2` -> `VERSION 0.3.0` (`SameMinorVersion`).
2. `README.md`: documented SDK `0.3.0` surface, **15 `.hpp`** public header allowlist (`20` installed files total), **13 `.obj`** archive inventory, `KDL=OFF` `-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, and `6/6` negative checks.
3. `tests/sdk_consumer/CMakeLists.txt`: `VERSION 0.3.0` and `ROBOTCORE_FIND_VERSION "0.3"`.
4. `tests/sdk_consumer/main.cpp`: extended `SDK_CONSUMER_SAFETY_CONFIG_ONLY` compile-time decoupling (`14` `!IsComplete` assertions) and added `TestB12Wave1Surface` exercising `RotateTargetAroundToolZ`, `SolveWeldingPieperIk6`, `WristSingularityHandler`, `PlanBoundarySpeeds`, `OptimizeVelocityLookAhead`, `PlanMoveL`/`SampleMoveL`, `PlanMoveC`/`SampleMoveC` (incl. `DEGENERATE_ARC`), `PlanCartesianCornerBlend`/`SampleCartesianCornerBlend`, and `RtTrajectoryTracker`.

## Verification & Dual Independent Review
- **In-Tree CTest (`u4_ctest.log`):** `22/22` PASS
- **Relocated Split-Prefix Consumer (`u4_consumer_kdl_on.log`, `u4_consumer_kdl_off.log`, `u4_checks.json`):**
  - `orig/*` moved (`Move-Item`, `0` deletions) to `relocated/{contracts=4, hardware=7, core-kdl-on=20, core-kdl-off=20}` (`15` `.hpp`, `13` `.obj` in `robotcore_kernel.lib`).
  - `3/3` consumer CTest PASS on both `KDL=ON` and `KDL=OFF` (`ROBOTKERNEL_HAS_OROCOS_KDL OFF`, `0` `orocos-kdl` in targets/cache/link).
  - `6/6` negative `find_package` checks (`0.2`, `0.3.1`, `0.4`, `1.0`, `0.0`, `COMPONENTS NonExistent`) fail-closed (`exit_code = 1`).
  - `zero_leak_hits = 0`, `legacy_sha256_unchanged = true`.
- **Dual Review:**
  - `B12-U4 Spec Reviewer` (`c2d9841f-7bc5-431c-b4c7-5b2eb87487d0`): `PASS` (`0 BLOCKER / 0 MAJOR / 2 MINOR`)
  - `B12-U4 Code Reviewer` (`48053fd1-5e9a-4a5a-92a9-3171a192e235`): `PASS` (`0 BLOCKER / 0 MAJOR / 2 MINOR`)
- **Post-Merge Root Strict Gate (`u4_root_merged_gate_local.log`):** `9/9` protected checksums PASS, `repo-contracts` `2/2` PASS, `repo-core-kernel` **`22/22` PASS**, `repo-hardware` `4/4` PASS, `LOCAL_GATE: PASS`.
