# Plan: `B13-U3-CORE-SDK-040-PKG` (`R2` + Root Consolidation)
Trạng thái: DONE
Last updated: 2026-11-25

- **Repo / Branch:** `repo-core-kernel` / `b13/core-sdk-040` (parent: `B13-U2`) → `merge --no-ff` into `m2/m2-03-geometric-jacobian`
- **Files Allowed (`4` files, approved 1-line `VERSION 0.4.0` bump, diff `<= 800`):**
  1. `CMakeLists.txt` (`VERSION 0.4.0`, `SameMinorVersion`)
  2. `README.md` (`17` `.hpp`, `15` `.obj`, `22` installed files inventory)
  3. `tests/sdk_consumer/CMakeLists.txt` (`0.4.0` / `0.4`)
  4. `tests/sdk_consumer/main.cpp` (`16` `!IsComplete` assertions + `TestB13Wave2Surface` exercising `WeldTorchOrientation` & `TwistDecomposition`)
- **Verification:** In-tree CTest `24/24` PASS, relocated split-prefix consumer (`4/7/22/22`, `orig/*` moved away) `3/3` PASS on both `KDL=ON` & `KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`), `6/6` negative checks (`0.3`, `0.4.1`, `0.5`, `1.0`, `0.0`, `COMPONENTS NonExistent`) fail-closed, `0` leaks, post-merge root strict gate PASS.
