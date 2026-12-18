# Checkpoint: B20-U3-CORE-SDK-0110-PKG

- **Trạng thái:** `DONE` (`PENDING_LINUX_HW`)
- **Date:** `2026-12-01`
- **Repo / Branch / Commit:** `repo-core-kernel` / `b20/core-sdk-0110` (`b5e849ea32b06228951a6530a3275275d6948417`, atop `75ab4ff3f16edecf41374090356006d092069af4`) -> `--no-ff` merge `fb14ba0ea251571a92e9f35b756d8ad0c0e106ea` on `m2/m2-03-geometric-jacobian`

## 1. Files Changed & Scope Metrics
- `5` files (`CMakeLists.txt`, `README.md`, `tests/sdk_consumer/CMakeLists.txt`, `tests/sdk_consumer/main.cpp`, `tests/test_kinematics_public_api.cpp`), `0` edits to `include/**` & `src/**`, `PROD_DIFF = 124` (`<= 800`), 1-line `VERSION 0.11.0` bump in `CMakeLists.txt`.

## 2. Verification Evidence
- Worktree CTest (`build-u3`): `35/35 PASS` (`u3_ctest.log`).
- Relocated Split-Prefix Consumer (`KDL=ON` & `KDL=OFF`, `ORIG_CONTRACTS_ABSENT=True`, `ORIG_CORE_ABSENT=True`): `3/3 PASS` in both modes (`u3_consumer_kdl_on.log`, `u3_consumer_kdl_off.log`).
- Installed inventory & zero-leak audit (`u3_relocated_audit.log`): `35` installed files (`30` `.hpp` + `4` `.cmake` + `1` `.lib`), `30` `.obj` in `robotcore_kernel.lib`, `0` path leaks, `31` `!IsComplete` compile-time decoupling assertions.
- Negative SDK version gates (`0.10`, `0.11.1`, `1.0`, `1.1`, `0.0`, `COMPONENTS NonExistent`): `6/6` fail-closed.
- Post-merge root `./scripts/gate_local.sh --strict`: `PASS` (`9/9` protected checksums, `2/2` contracts, `35/35` root `repo-core-kernel`, `4/4` hardware; `u3_gate_local_postmerge.log`).
