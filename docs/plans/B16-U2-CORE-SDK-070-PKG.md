# Plan: B16-U2-CORE-SDK-070-PKG

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R2` (SDK `0.7.0` Relocatable Packaging & Consolidated Root Merge)
- **Target Repo / Branch:** `repo-core-kernel` / `b16/core-sdk-070` -> merge `--no-ff` into `m2/m2-03-geometric-jacobian`
- **Status:** `DONE`

## 1. Goal & Packaging Contract
Packages `robotcore_kernel` **SDK `0.7.0`** (`SameMinorVersion`) exporting `UrdfForwardKinematics.hpp` (`23` public `.hpp`, `22` `.obj` in `robotcore_kernel.lib`, `28` installed files) under `ADR-003` with zero source/build-path/PDB leakage, and merges Wave 5 Core cleanly into consolidated `repo-core-kernel`.

## 2. Scope Fence
- **Files Allowed (5 files):**
  1. `CMakeLists.txt` (1-line version bump `0.6.0` -> `0.7.0`)
  2. `README.md`
  3. `tests/sdk_consumer/CMakeLists.txt`
  4. `tests/sdk_consumer/main.cpp`
  5. `tests/test_kinematics_public_api.cpp`
- **Scope OUT:** No edits to `include/**` or `src/**`; `0` deletions.

## 3. Verification Criteria
1. Worktree CTest `30/30` PASS (`u2_ctest.log`).
2. True relocated split-prefix consumer (`orig/*` renamed away) for both `KDL=ON` (`u2_relocated_kdl_on.log`) and real `KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, `u2_relocated_kdl_off.log`): `28` installed files (`23` `.hpp`, `4` `.cmake`, `1` `.lib`, `0` `.pdb`), `22` `.obj`, `3/3` consumer CTest PASS, `6/6` negative `find_package` checks (`0.6`, `0.7.1`, `0.8`, `1.0`, `0.0`, `NonExistent`) fail-closed, `0` leaks.
3. Dual read-only review PASS -> commit -> merge `--no-ff` into root `repo-core-kernel` -> post-merge `./scripts/gate_local.sh --strict` PASS (`30/30` CTest).
