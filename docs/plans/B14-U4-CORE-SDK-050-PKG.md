# Plan: B14-U4-CORE-SDK-050-PKG

- **Batch:** `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
- **Risk Tier:** `R2` (SDK Packaging + Merge `--no-ff` into root `repo-core-kernel` `m2/m2-03-geometric-jacobian`)
- **Target Repo / Branch:** `repo-core-kernel` / `b14/core-sdk-050` (stacked on `b14/core-multiaxis-ptp-tracker`)
- **Status:** `DONE` (unit `42ecd92c1512ba89a1bc374a6bfe3be0d6b6b521`, root merge `6eadcf32cf0e99f73fc7a65907d7524fee88dc79`)
- **Last updated:** 2026-11-25

## 1. Goal & Packaging Invariants (`robotcore_kernel 0.5.0`)
Bump `robotcore_kernel` to `0.5.0` (`SameMinorVersion`) exporting all Wave 3 External Axes, Positioner PA/1G Gravity & RTCP Kinematics, and Multi-Axis `JointPtpN` + `RtTrajectoryTrackerN` surfaces cleanly under `ADR-003` binary SDK decoupling:
- **Installed Surface (`25` files):** `20` public `.hpp` headers under `include/robotcore/`, `1` static archive `robotcore_kernel.lib` (`18` `.obj` members), and `4` CMake config files (`robotcore_kernelConfig.cmake`, `robotcore_kernelConfigVersion.cmake`, `robotcore_kernel-targets.cmake`, `robotcore_kernel-targets-release.cmake`).
- **True Split-Prefix Relocated Consumer:** Install `robotcontracts` (`4` files), `robot_hardware_sim` (`7` files), `robotcore_kernel` (`KDL=ON` `25` files & `KDL=OFF` `25` files) into `orig/*`, relocate via `Move-Item` (`0` deletions) to `relocated/*`, and run `sdk_consumer` `3/3` CTest PASS on both `KDL=ON` and real `KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`).
- **Negative Version Matrix (`6/6` fail-closed):** `0.4`, `0.5.1`, `0.6`, `1.0`, `0.0`, and `COMPONENTS NonExistent`.
- **Zero Leaks:** `0` `.cpp`/private header/`yaml-cpp`/`spdlog`/`orocos_kdl`/build-path leaks in installed tree.

## 2. Scope Fence
- **Files Allowed (5 files, diff `<= 800` lines):**
  1. `CMakeLists.txt` (`VERSION 0.5.0`)
  2. `README.md` (document SDK `0.5.0` surface: `20` `.hpp`, `18` `.obj`, `25` installed files)
  3. `tests/sdk_consumer/CMakeLists.txt` (`find_package(robotcore_kernel 0.5 CONFIG REQUIRED)`)
  4. `tests/sdk_consumer/fixtures/robot_package_8axis_valid.yaml`
  5. `tests/sdk_consumer/main.cpp` (compile-time `!IsComplete` private decoupling + runtime `TestB14Wave3ExtAxisRtcpSurface`)
- **Scope OUT:** `0` edits to `src/` or `include/`; `0` file deletions.

## 3. Verification & Merge Criteria
1. Worktree CTest `27/27` PASS + split-prefix relocated consumer `3/3` PASS on `KDL=ON` & `KDL=OFF` + `6/6` negative `find_package` checks + `0` leaks.
2. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
3. Local commit on `b14/core-sdk-050`, merge `--no-ff` into root `repo-core-kernel` (`m2/m2-03-geometric-jacobian`), and re-run root `./scripts/gate_local.sh --strict` (`27/27` CTest PASS at root).
