# Plan: B17-U2-CORE-SDK-080-PKG

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R2` (SDK `0.8.0` Relocatable Packaging & Consolidated Root Merge)
- **Target Repo / Branch:** `repo-core-kernel` / `b17/core-sdk-080` (from `B17-U1` `5289de350a3ca39d0ced51b544a9f19843491616` -> commit `0939a2341df2a5df9d8136e62fa040c3197c67aa`) -> merged `--no-ff` into `m2/m2-03-geometric-jacobian` (`61d41f432ef827cc87b8d7e2dce5ffc00c0d9c97`)
- **Status:** `DONE`

## 1. Goal & Architecture Boundary
Package `robotcore_kernel` **SDK `0.8.0`** (`COMPATIBILITY SameMinorVersion`, architecture-dependent x64) under `ADR-003` exporting `RedundantWorkcellQp8.hpp` and `WorkspaceZoneMonitor.hpp` (`25` public `.hpp`, `24` `.obj`, `30` installed files), record the user's Batch B16 `R3` sign-off in `README.md`, verify true relocated split-prefix consumer builds (`KDL=ON` & real `KDL=OFF` with `orig_*` prefixes moved away), and merge `--no-ff` into `repo-core-kernel` (`m2/m2-03-geometric-jacobian`).

## 2. Scope Fence
- **Files Allowed (`5` files, 1-line `VERSION 0.8.0` exception in `CMakeLists.txt`; `0` edits to `include/**` or `src/**`):**
  1. `CMakeLists.txt` (`+1/-1`: `VERSION 0.8.0`)
  2. `README.md` (document SDK `0.8.0`, B16 `R3` sign-off, `25` `.hpp`, `24` `.obj`, `30` installed files)
  3. `tests/sdk_consumer/CMakeLists.txt` (`0.8.0` / `0.8`)
  4. `tests/sdk_consumer/main.cpp` (add `TestB17Wave6RedundantQpAndZonesSurface` + `2` new `!IsComplete` decoupling assertions -> `26` total)
  5. `tests/test_kinematics_public_api.cpp` (add public QP8 & WorkspaceZoneMonitor contract test)
- **Budget:** `PROD_DIFF <= 120 <= 800`, `ALL_DIFF <= 260 <= 800`, `0` file deletions.

## 3. Verification Criteria
1. Worktree `31/31` CTest PASS (`u2_ctest.log`).
2. True relocated split-prefix consumer builds (`ORIG_PREFIX_ABSENT=True`) for both `KDL=ON` (`u2_relocated_kdl_on.log`) and real `KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, `u2_relocated_kdl_off.log`): `30` installed files (`25` `.hpp`, `4` `.cmake`, `1` `.lib`), `24` `.obj`, `3/3` consumer CTest PASS, `6/6` negative `find_package` checks (`0.7`, `0.8.1`, `0.9`, `1.0`, `0.0`, `COMPONENTS NonExistent`) fail-closed (`EXIT=1`), `0` leaks.
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`, local commit, `--no-ff` merge to consolidated `repo-core-kernel`, and post-merge `./scripts/gate_local.sh --strict` PASS (`31/31` CTest).
