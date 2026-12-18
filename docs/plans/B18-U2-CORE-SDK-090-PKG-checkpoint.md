# Checkpoint: B18-U2-CORE-SDK-090-PKG

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Risk Tier:** `R2` (SDK `0.9.0` Relocatable Packaging & Consolidated Root Merge)
- **Repo / Branch:** `repo-core-kernel` / `b18/core-sdk-090` -> merged `--no-ff` into `m2/m2-03-geometric-jacobian`
- **Base Commit:** `a1a69de075abfb9835a6934d2fc5ad3d198febd9` (`B18-U1`)
- **Unit Commit:** `f2636af20279336919e6940b338b1c9e74663cb4`
- **Consolidated Root Merge Commit:** `fb5c39f96c0ff967bfe32eed95613db539503450`
- **Status:** `MERGED_TO_CONSOLIDATED_CORE_MAIN` (`dirty=0`, `0` file deletions, `PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget
- `CMakeLists.txt` (`231` lines, `+1/-1` — 1-line version bump `0.8.0` -> `0.9.0`)
- `README.md` (`114` lines, `+27/-25` — documents SDK `0.9.0`, records user's Batch B17 `R3` simulation sign-off, `27` `.hpp`, `26` `.obj`, `32` installed files)
- `tests/sdk_consumer/CMakeLists.txt` (`44` lines, `+2/-2`)
- `tests/sdk_consumer/main.cpp` (`932` lines, `+42/-2`)
- `tests/test_kinematics_public_api.cpp` (`404` lines, `+27/-2`)
- **Diff Summary:** `5` files (`0` edits to `include/**` or `src/**`), `PROD_DIFF = 54 <= 90 <= 800` (`2` code lines), `ALL_DIFF = 131 <= 240 <= 800`, `0` file deletions.

## 2. Technical Summary & Relocated SDK Evidence
- Packaged `robotcore_kernel` **SDK `0.9.0`** (`COMPATIBILITY SameMinorVersion`, architecture-dependent x64) under `ADR-003` exporting `CartesianSplineInterpolator.hpp` and `PayloadAndCycleTiming.hpp` alongside prior E0–B17 public headers without leaking private `UrdfPackageValidator.hpp`.
- Verified true relocated split-prefix consumer builds (`ORIG_CONTRACTS_ABSENT=True`, `ORIG_CORE_ABSENT=True`) for both **`KDL=ON`** ([u2_relocated_kdl_on.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u2_relocated_kdl_on.log)) and real **`KDL=OFF`** (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, [u2_relocated_kdl_off.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u2_relocated_kdl_off.log)):
  - Installed prefix inventory: **`32` files** (`27` `.hpp` allowlist, `4` `.cmake`, `1` `robotcore_kernel.lib`, `0` `.pdb`, `0` `src/`).
  - Static archive inventory: **`26` `.obj`** production objects (adding `CartesianSplineInterpolator.obj`, `PayloadAndCycleTiming.obj`).
  - Consumer CTest: **`3/3` PASS** (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only` with `28` `!IsComplete` compile-time decoupling assertions).
  - Negative `find_package` checks: **`6/6` fail-closed (`EXIT=1`)** (`0.8`, `0.9.1`, `1.0`, `1.1`, `0.0`, `COMPONENTS NonExistent`).
  - Zero-leak audit across `82` installed & consumer metadata files: **`0` leaks**.

## 3. Verification & Independent Dual Subagent Review
- **Worktree CTest:** `32/32` PASS (`12.52 s`, [u2_ctest.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u2_ctest.log)).
- **Dual Read-Only Review:**
  - `brand-spec-reviewer` ([c2b42576](conversation://c2b42576-fb3c-44ae-8353-580402999313)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([f64205b5](conversation://f64205b5-d0d1-4f0c-93d7-3c73f7650c6f)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
- **Post-Merge Consolidated Strict Gate:** [u2_gate_local_post_merge.log](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4/u2_gate_local_post_merge.log) — `9/9` protected checksums PASS, `repo-contracts` `2/2` PASS, `repo-core-kernel` **`32/32` PASS**, `repo-hardware` `4/4` PASS (`LOCAL_GATE: PASS`).
