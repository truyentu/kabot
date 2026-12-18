# Checkpoint: `B13-U3-CORE-SDK-040-PKG` (`R2` + Root Consolidation)
Trạng thái: DONE (`PENDING_LINUX_HW`, B13 `R3` `PENDING_HUMAN_SAFETY_REVIEW_R3`)
Last updated: 2026-11-25

## 1. Scope & Commits (`4` files, `0` deletions)
- **Repo / Unit Branch:** `repo-core-kernel` / `b13/core-sdk-040` @ `e63beb10e3f24466050eec902b7d8b89dd432f50` (parent: `ae3b9894bc2a1d3e5a26529bc231964b4b4df27c`)
- **Consolidated Root Branch:** `m2/m2-03-geometric-jacobian` @ **`994192458a2d3ce19eb7496866c3ffcb3537e842`** (`dirty=[]`)
- **Files (`+84 / -30 = 114 <= 800` lines):**
  1. `CMakeLists.txt`: approved 1-line bump `VERSION 0.3.0` -> `VERSION 0.4.0` (`SameMinorVersion`).
  2. `README.md`: documented SDK `0.4.0` surface, **17 `.hpp`** public header allowlist (`22` installed files total), **15 `.obj`** archive inventory, `KDL=ON` & `KDL=OFF`, and `6/6` negative checks.
  3. `tests/sdk_consumer/CMakeLists.txt`: `VERSION 0.4.0` and `ROBOTCORE_FIND_VERSION "0.4"`.
  4. `tests/sdk_consumer/main.cpp`: `16` `!IsComplete` compile-time decoupling checks + `TestB13Wave2Surface` exercising `WeldTorchOrientation` and `TwistDecomposition`.

## 2. Verification & Independent Review Evidence
- **In-Tree CTest (`u3_ctest.log`):** `24/24` PASS (`100%`).
- **Relocated Split-Prefix Consumer (`u3_checks.json`, `u3_consumer_kdl_on.log`, `u3_consumer_kdl_off.log`):**
  - `orig/*` moved (`Move-Item`, `0` deletions) to `u3-sdk-relocated/{contracts=4, hardware=7, core-kdl-on=22, core-kdl-off=22}` (`17` `.hpp`, `15` `.obj` in `robotcore_kernel.lib`).
  - `3/3` consumer CTest PASS on both `KDL=ON` and `KDL=OFF` (`kdl_off_link_hits = 0`).
  - `6/6` negative `find_package` checks (`0.3`, `0.4.1`, `0.5`, `1.0`, `0.0`, `COMPONENTS NonExistent`) fail-closed; `zero_leak_hits = 0`.
- **Dual Read-Only Subagent Review (`R2`):**
  - `brand-spec-reviewer` (`conversation://b7ccbe01-cc34-44fd-a71c-b62bcdfef91e`): **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NIT`).
  - `brand-code-reviewer` (`conversation://c888e358-1168-4625-8358-80cbfb21c9c0`): **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NIT`).
- **Post-Merge Root Strict Gate (`u3_root_merged_gate_local.log`):** `9/9` protected checksums PASS, `repo-contracts` `2/2` PASS, `repo-core-kernel` **`24/24` PASS**, `repo-hardware` `4/4` PASS, `LOCAL_GATE: PASS`.
