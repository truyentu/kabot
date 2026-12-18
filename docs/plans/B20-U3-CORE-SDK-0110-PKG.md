# Plan: B20-U3-CORE-SDK-0110-PKG

- **Trạng thái:** `DONE` (commit `75ab4ff3f16edecf41374090356006d092069af4` on `b20/core-sdk-0110`, `--no-ff` merge `c1160d25b31d294dcdba81d6fe9e52c6dc00c2b1` on `m2/m2-03-geometric-jacobian`)
- **Last updated:** `2026-12-01`
- **Batch:** `B20-NDOF-MORPHOLOGY-3TO11-V4`
- **Risk Tier:** `R2` (SDK `0.11.0` Packaging, Relocated Split-Prefix Consumer Verification `KDL=ON/OFF`, `6/6` Negative Version Gates, `--no-ff` Merge into `repo-core-kernel`)
- **Target Repo / Branch:** `repo-core-kernel` / `b20/core-sdk-0110` -> `--no-ff` merge into `m2/m2-03-geometric-jacobian`

## 1. Goal & Packaging Invariants
1. **SDK `0.11.0` Version Bump (`CMakeLists.txt`):** Approved 1-line `VERSION 0.11.0` (`SameMinorVersion` rejects `0.10`, `0.11.1`, `1.0`, `1.1`, `0.0`, and unknown `COMPONENTS NonExistent`).
2. **Documentation & B19 R3 Sign-Off Record (`README.md`):** Record Human Safety Review (`R3`) sign-off in Simulation / SDK `0.10.0` / Local Consolidated Main for B19 commits (`46ce61c4`, `9a10d978`, `0d253be3`, `0b779b26`, `e56d227b` + R2 `b3c9d3f5`, `bd5a0902`) and document SDK `0.11.0` N-DOF `3..11` surface (`30` `.hpp`, `30` `.obj`, `35` installed files).
3. **Relocated Consumer & Public API Tests (`tests/sdk_consumer/{CMakeLists.txt,main.cpp}`, `tests/test_kinematics_public_api.cpp`):**
   - Preserve all `!IsComplete` compile-time decoupling checks (plus `!IsComplete<SafetyKinematicsModelPod>` without `SafetyShield.hpp`).
   - Verify `NdofKinematics`, `PPPRR` 5D `SafetyShield`, `0.010 m` `RtSeamCorrector` cap, `WorkspaceZoneMonitor` N-DOF, and `urdf_ndof` `LoadRobotPackage` across relocated split prefixes (`ORIG_CONTRACTS_ABSENT=True`, `ORIG_CORE_ABSENT=True`, `KDL=ON` and `-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, `0` path leaks).
4. **Consolidation:** Merge `--no-ff` into `repo-core-kernel` (`m2/m2-03-geometric-jacobian`), rebuild root `build-audit-baseline` in Release, and verify `./scripts/gate_local.sh --strict` (`35/35` core CTest).

## 2. Scope Fence
- **Files Allowed (`5` files, `0` edits to `include/**` & `src/**`):**
  `CMakeLists.txt`, `README.md`, `tests/sdk_consumer/CMakeLists.txt`, `tests/sdk_consumer/main.cpp`, `tests/test_kinematics_public_api.cpp`.
