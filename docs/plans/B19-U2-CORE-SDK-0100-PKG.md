# Plan: B19-U2-CORE-SDK-0100-PKG

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Last updated:** `2026-11-29`
- **Risk Tier:** `R2` (SDK `0.10.0` Relocatable Packaging, Split-Prefix Consumer Verification & Consolidated Root Merge `F083`–`F085`)
- **Target Repo / Branch:** `repo-core-kernel` / `b19/core-sdk-0100` -> `--no-ff` merge into `m2/m2-03-geometric-jacobian`
- **Status:** `DONE`

## 1. Goal & Scope Fence
Package `robotcore_kernel` **SDK `0.10.0`** (`COMPATIBILITY SameMinorVersion`) exporting the 29 public headers (including `JointSplinePlannerN.hpp` and `RtPlatformQualification.hpp`, keeping private `UrdfPackageValidator.hpp` unexposed), 28 `.obj` archive members, and 34 installed files; also record User's Human Safety Review (`R3`) simulation sign-off for Batch B18 in `repo-core-kernel/README.md`.
- **Files Allowed (`5` files, `0` edits to `include/**` or `src/**`, narrow 1-line `VERSION 0.10.0` exception):**
  1. `CMakeLists.txt` (`VERSION 0.9.0` -> `0.10.0`)
  2. `README.md`
  3. `tests/sdk_consumer/CMakeLists.txt` (`0.10.0` / `0.10`)
  4. `tests/sdk_consumer/main.cpp` (add `TestB19Wave8JointSplineAndRtQualSurface()` + `30` `!IsComplete` compile-time decoupling assertions)
  5. `tests/test_kinematics_public_api.cpp` (add `PublicJointSplineAndRtQualificationContract`)
- **Budget:** `PROD_DIFF <= 200 <= 800`, `ALL_DIFF <= 300 <= 800`; `0` deletions.

## 2. Verification Criteria
1. True relocated split-prefix consumer verification (`ORIG_CONTRACTS_ABSENT=True`, `ORIG_CORE_ABSENT=True`) on both `KDL=ON` and real `KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`): `34` installed files (`29` `.hpp`, `4` `.cmake`, `1` `.lib`), `28` `.obj`, `3/3` consumer CTest PASS, `6/6` negative version checks (`0.9`, `0.10.1`, `1.0`, `1.1`, `0.0`, `COMPONENTS NonExistent`) fail-closed, `0` leaks.
2. Worktree CTest `33/33` PASS, strict gate PASS, dual read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`, local commit, `--no-ff` merge into `m2/m2-03-geometric-jacobian`, and post-merge root strict gate `33/33` PASS.
