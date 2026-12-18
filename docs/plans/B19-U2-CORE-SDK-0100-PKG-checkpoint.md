# Checkpoint: B19-U2-CORE-SDK-0100-PKG

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Risk Tier:** `R2` (SDK `0.10.0` Relocatable Packaging, Split-Prefix Consumer Verification & Consolidated Root Merge `F083`–`F085`)
- **Branch / Commit:** `b19/core-sdk-0100` @ `b3c9d3f5823b9b9c49ea969afff9c0378412890e` (parent `46ce61c41c0db9bbee25495b5482539bd2d4727f`)
- **Consolidated Root Merge (`m2/m2-03-geometric-jacobian`):** `3b9c03e9b7db23a32d1fcefaa72272f498e7371b` (`--no-ff`)
- **Status:** `DONE` (`dirty=0` on worktree and root; `0` file deletions)

## 1. Files & Diff Summary (`PROD_DIFF = 66 <= 800`, `ALL_DIFF = 150 <= 800`)
- `CMakeLists.txt` (`+1/-1`, narrow 1-line bump `VERSION 0.10.0`)
- `README.md` (`+33/-31`, records Batch B18 `R3` Simulation/SDK `0.9.0` sign-off, `29` `.hpp` allowlist, `28` `.obj`, `34` installed files, `30` `!IsComplete` assertions)
- `tests/sdk_consumer/CMakeLists.txt` (`+2/-2`, `0.10.0` / `0.10`)
- `tests/sdk_consumer/main.cpp` (`+48/-2`, `30` `!IsComplete` compile-time decoupling checks + `TestB19Wave8JointSplineAndRtQualSurface`)
- `tests/test_kinematics_public_api.cpp` (`+28/-2`, `PublicJointSplineAndRtQualificationContract`)

## 2. Verification & Independent Review Evidence
- **Relocated Split-Prefix Consumer (`KDL=ON` & `KDL=OFF`):** `debug_output/B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4/u2_relocated_kdl_on.log` & `u2_relocated_kdl_off.log` (`ORIG_CONTRACTS_ABSENT=True`, `ORIG_CORE_ABSENT=True`, `34` installed files, `29` `.hpp`, `28` `.obj`, `0` private headers/PDBs, `3/3` consumer CTest PASS, `6/6` negative checks `0.9`/`0.10.1`/`1.0`/`1.1`/`0.0`/`COMPONENTS NonExistent` fail-closed, `0/84` leaks).
- **CTest & Strict Gate:** `u2_ctest.log` (`33/33` worktree PASS), `u2_gate_local.log` (`LOCAL_GATE: PASS`), `u2_gate_local_post_merge.log` (`9/9` protected checksums PASS, `2/2` contracts + `33/33` core + `4/4` hardware PASS).
- **Dual Read-Only Review:**
  - `brand-spec-reviewer` (`c29911a2-85f5-4b04-a67f-87c080bb5d37`): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NIT`)**.
  - `brand-code-reviewer` (`4fc2212d-755c-4381-b263-05d22e7da2e9`): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
- **Explicit Limits:** Preserves `PENDING_LINUX_HW` and `PENDING_HUMAN_SAFETY_REVIEW_R3` for `B19-U1`.
