# Plan: B18-U2-CORE-SDK-090-PKG

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R2` (SDK `0.9.0` Relocatable Packaging & Consolidated Root Merge)
- **Target Repo / Branch:** `repo-core-kernel` / `b18/core-sdk-090` (from `B18-U1`) -> `--no-ff` merge to `m2/m2-03-geometric-jacobian`
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Package `robotcore_kernel` **SDK `0.9.0`** (`SameMinorVersion`, x64 static library) under `ADR-003` exporting `CartesianSplineInterpolator.hpp` and `PayloadAndCycleTiming.hpp` alongside prior E0–B17 public headers (`27` `.hpp`, `26` `.obj`, `32` installed files) without leaking private `UrdfPackageValidator.hpp`, and record the user's Batch B17 `R3` simulation sign-off in `README.md`.

## 2. Scope Fence
- **Files Allowed (`5` files, explicit 1-line `VERSION 0.9.0` bump in `CMakeLists.txt`, `0` edits to `include/**` or `src/**`):**
  1. `CMakeLists.txt` (`+1/-1`)
  2. `README.md`
  3. `tests/sdk_consumer/CMakeLists.txt`
  4. `tests/sdk_consumer/main.cpp`
  5. `tests/test_kinematics_public_api.cpp`
- **Budget:** `PROD_DIFF <= 90 <= 800`, `ALL_DIFF <= 240 <= 800`, `0` deletions.

## 3. Verification Criteria
1. Worktree CTest `32/32` PASS (`u2_ctest.log`) + relocated split-prefix consumer `3/3` PASS for both `KDL=ON` (`u2_relocated_kdl_on.log`) and real `KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, `u2_relocated_kdl_off.log`) with `28` `!IsComplete` compile-time decoupling assertions, `6/6` negative `find_package` checks (`0.8`, `0.9.1`, `1.0`, `1.1`, `0.0`, `COMPONENTS NonExistent`), and `0` path leaks.
2. Dual read-only review `0 BLOCKER / 0 MAJOR`, `--no-ff` merge to `m2/m2-03-geometric-jacobian`, and post-merge consolidated strict gate PASS (`u2_gate_local_post_merge.log`).
