# Checkpoint: B16-U2-CORE-SDK-070-PKG

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Risk Tier:** `R2` (SDK `0.7.0` Relocatable Packaging & Consolidated Root Merge)
- **Repo / Branch:** `repo-core-kernel` / `b16/core-sdk-070` -> merged `--no-ff` into `m2/m2-03-geometric-jacobian`
- **Base Commit:** `9117e82d47760a91033fc819f216b348e6c77d5f` (`B16-U1`)
- **Unit Commit:** `91d5c46d0edb2f2a462d8e5567de48e05eeddd88`
- **Consolidated Root Merge Commit:** `f7d350f45a17bb67da5c1583f958f9cb6075c1a4`
- **Status:** `MERGED_TO_CONSOLIDATED_CORE_MAIN` (`dirty=0`, `0` deletions, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget
- `CMakeLists.txt` (`231` lines, `+1/-1` — 1-line version bump `0.6.0` -> `0.7.0`)
- `README.md` (`110` lines, `+33/-32`)
- `tests/sdk_consumer/CMakeLists.txt` (`44` lines, `+2/-2`)
- `tests/sdk_consumer/main.cpp` (`827` lines, `+58/-0`)
- `tests/test_kinematics_public_api.cpp` (`340` lines, `+23/-0`)
- **Diff Summary:** `5` files (`0` edits to `include/**` or `src/**`), `PROD_DIFF = 67 <= 800` (`2` code lines), `ALL_DIFF = 152 <= 800`.

## 2. Technical Summary & Relocated SDK Evidence
- Packaged `robotcore_kernel` **SDK `0.7.0`** (`COMPATIBILITY SameMinorVersion`, architecture-dependent x64) under `ADR-003` exporting `UrdfForwardKinematics.hpp` alongside prior E0–B15 public headers without leaking private `UrdfPackageValidator.hpp`.
- Verified true relocated split-prefix consumer builds (`orig_core_070_*` moved away, `ORIG_PREFIX_ABSENT=True`) for both **`KDL=ON`** ([u2_relocated_kdl_on.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u2_relocated_kdl_on.log)) and real **`KDL=OFF`** (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, [u2_relocated_kdl_off.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u2_relocated_kdl_off.log)):
  - Installed prefix inventory: **`28` files** (`23` `.hpp` allowlist, `4` `.cmake`, `1` `robotcore_kernel.lib`, `0` `.pdb`, `0` `src/`).
  - Static archive inventory: **`22` `.obj`** production objects (adding `UrdfForwardKinematics.obj`, `UrdfPackageValidator.obj`).
  - Consumer CTest: **`3/3` PASS** (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only` with `24` `!IsComplete` compile-time decoupling assertions).
  - Negative `find_package` checks: **`6/6` fail-closed (`EXIT=1`)** (`0.6`, `0.7.1`, `0.8`, `1.0`, `0.0`, `COMPONENTS NonExistent`).
  - Zero-leak audit across `78` installed & consumer metadata files: **`0` leaks**.

## 3. Verification & Independent Dual Subagent Review
- **Worktree CTest:** `30/30` PASS (`9.80 s`, [u2_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u2_ctest.log)).
- **Dual Read-Only Review:**
  - `brand-spec-reviewer` ([5f08094e](conversation://5f08094e-a6a5-4633-b9e2-6e27c00933f4)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 2 NIT`)**.
  - `brand-code-reviewer` ([478c28bc](conversation://478c28bc-66ec-4e9e-a93e-748bd7baa712)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 2 NIT`)**.
- **Post-Merge Consolidated Strict Gate:** [u2_gate_local_post_merge.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u2_gate_local_post_merge.log) — `9/9` protected checksums PASS, `repo-contracts` `2/2` PASS, `repo-core-kernel` **`30/30` PASS**, `repo-hardware` `4/4` PASS (`LOCAL_GATE: PASS`).
