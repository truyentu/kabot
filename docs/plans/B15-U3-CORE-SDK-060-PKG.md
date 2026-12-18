# Plan: B15-U3-CORE-SDK-060-PKG

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R2` (SDK Packaging, Relocatable CMake Export & Consolidated Merge of `R3` Wave 4 Core Units)
- **Target Repo / Branch:** `repo-core-kernel` / `b15/core-sdk-060` -> merge `--no-ff` into consolidated `m2/m2-03-geometric-jacobian`
- **Status:** `DONE`

## 1. Goal & Packaging Contract
Packages `robotcore_kernel` **SDK `0.6.0`** (`SameMinorVersion`) exporting the complete Wave 4 generic 6R numerical IK & Hard-RT 1 kHz seam-offset surface (`NumericalIk6.hpp`, `RtSeamCorrection.hpp`, `SafetyConfig::allow_seam_offset`) cleanly under `ADR-003` without source, test, or build-path leakage:
1. Bumps `project(robotcore_kernel VERSION 0.6.0)` in `CMakeLists.txt` (1-line change) and `find_package(robotcore_kernel 0.6 CONFIG REQUIRED)` in `tests/sdk_consumer/CMakeLists.txt`.
2. Extends `tests/sdk_consumer/main.cpp` (both full consumer & `SDK_CONSUMER_SAFETY_CONFIG_ONLY` compile-time decoupling checks) and `tests/test_kinematics_public_api.cpp` to verify:
   - `NumericalIk6.hpp` (`SelectEffectiveIkSolver`, `SolveRobotIk6`, `SolveWeldingRobotIk6`) on an offset-wrist cobot (`UR10e` DH) and spherical-wrist arm (`MA2010` DH);
   - `RtSeamCorrection.hpp` + `RtCycle` (`allow_seam_offset = true`, `<= 20%` `ADR-004` authority cap, smooth decay to `0.0`) under 5-flag `SafetyShield` `HARD_REJECT`;
   - Compile-time decoupling (`!IsComplete<NumericalIkConfigPod>`, `!IsComplete<RtSeamStatePod>`, `!IsComplete<RtSeamCorrector>` when including `RobotPackageLoader.hpp` only, and `!IsComplete<SafetyShield>` when including `NumericalIk6.hpp`).
3. Updates `README.md` with exact SDK `0.6.0` public header allowlist (**`22` `.hpp`**), static archive object count (**`20` `.obj`**), installed prefix count (**`27` files**, `0` `.pdb`), negative version checks (`0.5`, `0.6.1`, `0.7`, `1.0`, `0.0`, `NonExistent`), and `KDL=ON` / `KDL=OFF` split-prefix consumer evidence.

## 2. Scope Fence
- **Files Allowed (5 files):**
  1. `CMakeLists.txt` (1-line version bump `0.5.0` -> `0.6.0`)
  2. `README.md`
  3. `tests/sdk_consumer/CMakeLists.txt`
  4. `tests/sdk_consumer/main.cpp`
  5. `tests/test_kinematics_public_api.cpp`
- **Scope OUT:** No algorithm or safety edits in `src/`, no changes to `repo-contracts` or `repo-hardware`, `0` file deletions.

## 3. Verification Criteria
1. Worktree CTest `29/29` PASS (`u3_ctest.log`).
2. True relocated split-prefix consumer verification (`orig/*` renamed away) for both `KDL=ON` (`u3_relocated_kdl_on.log`) and real `KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, `u3_relocated_kdl_off.log`): `27` installed files (`22` `.hpp`, `4` `.cmake`, `1` `.lib`), `20` `.obj` in `robotcore_kernel.lib`, `3/3` consumer CTest PASS, `6/6` negative `find_package` checks fail-closed, `0` path/source/PDB leaks.
3. Dual read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR` -> commit on `b15/core-sdk-060` -> merge `--no-ff` into root `repo-core-kernel` (`m2/m2-03-geometric-jacobian`) -> root `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `2/2 + 29/29 + 4/4` CTest PASS).
