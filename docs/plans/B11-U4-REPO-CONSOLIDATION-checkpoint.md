# Checkpoint: B11-U4-REPO-CONSOLIDATION

- **Batch / Milestone:** `B11-CONSOLIDATION-DEBT-V4` (Option `(a)` — Consolidated 7-Repo Integration on Root Active Branches)
- **Risk Tier:** `R3` (Cross-repo integration across all 6 original root repos + top-level `repo-hmi` — **mandatory Human Safety Review `R3` required before production/hardware or remote push**)
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
- **Date:** 2026-11-24
- **Backup Tag Created on All 6 Original Root Repos:** `archive/pre-b11-consolidation`

## Consolidation Summary (Option `(a)` — Zero File Deletions, Zero Remote Push, 9/9 Sealed Files Intact)
1. **Pre-Consolidation Backup Tags (`archive/pre-b11-consolidation`):**
   - `repo-contracts` @ `053982fdd9bed66688ea129036ee38969e3c1048` (`main`)
   - `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (`m1/simulator`)
   - `repo-core-kernel` @ `7f35b9d47619e22b0bc8a05e011f262b2dde1ee5` (`m2/m2-03-geometric-jacobian`)
   - `repo-docs` @ `1005ff1a93f028f3aa54991de684306cf9770582` (`main`)
   - `repo-perception-ai` @ `b37096bbb9fa2d8a4f47edc50a481ccf0501554d` (`main`)
   - `repo-controller-app` @ `6729ff3b9af4fd23b50321357159ffbecd4cbb0a` (`main`)
2. **Clean `STRUCT-01` Commits in 4 Dirty Root Repos (staged exact files only):**
   - `repo-core-kernel`: `1b2b7df6c365258c66368397df35d521c2d3561f` (3 `README.md` files)
   - `repo-docs`: `969fe793f624d7276d8684e3b3030ec26a1666d0` (6 `STRUCT-01` files; `M1_ACCEPTANCE.md` untouched)
   - `repo-controller-app`: `4f46eb5295a0ad572c40c91871559e3dbffe22a5` (8 `README.md` files)
   - `repo-perception-ai`: `70be00ce35a35753cd510db534094f90e77871a8` (6 `README.md` files)
3. **Sequential `--no-ff` Merges into Root Active Branches (only 1 non-code README merge conflict resolved cleanly in `repo-controller-app/README.md`):**
   - `repo-contracts` (`main`): merged `be960cf7c5af539b2f7774121e24e288a37c6256` -> **`80cc42a45f5cb08687f0bd5183ec8e6f141ef3d7`** (`dirty=[]`)
   - `repo-hardware` (`m1/simulator`): merged `0c37156cea941336abd08ed8002676cde931bb24` -> **`00080f746222876eb8ca3aa3b7a0eaf1f50b884a`** (`dirty=[]`)
   - `repo-core-kernel` (`m2/m2-03-geometric-jacobian`): merged `e5d1187d015bb68f0f939519787e6ab4f246b70e` -> **`9be240e9cfb2d302ce092534e0f485e0235a3232`** (`dirty=[]`)
   - `repo-perception-ai` (`main`): merged `254696ab8fc3d70301088670da3eda56aa00989d` -> **`68cd663c2f9f723714963809be631634eddb453d`** (`dirty=[]`)
   - `repo-controller-app` (`main`): merged `fd4adeae72be53398c182d11f776080da0fdb4bd` (`B11-U1`) -> **`f8a910101a44146e919b619411b867262763dcd9`** (`dirty=[]`)
4. **Top-Level `repo-hmi/` Clean Clone:**
   - Cloned `B11-U2` (`e6/hmi-direct-flywheel-e2e` @ `49115ce5fd346839c51dfc6f96e948c048e2b885`, 7 commits `fb4614ac..49115ce5`) to `repo-hmi/` on local branch `main`, removed temporary local `origin` remote pointing into `debug_output/`, verified `dirty=[]`.
   - Detailed git graph artifact: `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_git_consolidation.json`.

## Full Consolidated System Verification Evidence (Round 2 — True Split-Prefix Relocation + True KDL=OFF)
- **Root Strict Local Gate (`./scripts/gate_local.sh --strict`):**
  - `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_v2_gate_final.log` (and `u4_gate_strict.log`):
  - `Protected checksums: 9/9 PASS`
  - `CTEST repo-contracts: 2/2 PASS`
  - `CTEST repo-core-kernel: 19/19 PASS`
  - `CTEST repo-hardware: 4/4 PASS`
  - `LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`
- **Consolidated True Split-Prefix Relocated SDK `0.2.2` Acceptance (`u4-sdk-v2/`):**
  - Installed into `u4-sdk-v2/orig/{contracts,hardware,core-kdl-on,core-kdl-off}` with `-DROBOTHARDWARE_USE_INSTALLED_CONTRACTS=ON -DBUILD_TESTING=OFF`, `-DROBOTKERNEL_USE_INSTALLED_CONTRACTS=ON -DROBOTKERNEL_BUILD_TESTS=OFF`, and `-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON` for `core-kdl-off`, then moved (`Move-Item`) to `u4-sdk-v2/relocated/*` (all 4 `orig/*` directories absent).
  - Proof artifact `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_sdk_v2_checks.json`:
    - Exact file counts: `contracts=4`, `hardware=7`, `core-kdl-on=17`, `core-kdl-off=17` (`expected_counts_exact: true`, `all_orig_absent: true`).
    - True `KDL=ON`/`KDL=OFF` verification: `core_on_has_kdl_on: true`, `core_off_has_kdl_off: true`, `core_off_no_orocos_target: true`, `consumer_off_no_orocos_dir: true`.
    - Zero path leaks: `0` leaks across `42` installed `.cmake`/`.hpp`/`.h` files AND `0` leaks across `26` consumer `CMakeCache.txt`/`*.vcxproj` metadata files.
  - `KDL=ON`: `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_v2_consumer_kdl-on_ctest.log` — **`3/3 PASS`** (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only`).
  - `KDL=OFF`: `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_v2_consumer_kdl-off_ctest.log` — **`3/3 PASS`**.
- **Consolidated `repo-perception-ai`:**
  - `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_per_ctest.log` — **`3/3 CTest PASS`** (`Total Test time (real) = 0.74 s`).
  - `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_per_pytest.log` — **`18/18 pytest PASS`** (`10.16 s`).
- **Consolidated `repo-controller-app` (consuming ONLY relocated split SDKs `u4-sdk-v2/relocated/{contracts,hardware,core-kdl-on}`):**
  - `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_v2_app_ctest.log` — **`17/17 CTest PASS`** (`Total Test time (real) = 64.39 s`, `test_scan_to_weld_ipc = 9.44 s`).
- **Consolidated Top-Level `repo-hmi` (against ONLY relocated-SDK `robotcontroller_daemon.exe`, consolidated `robotperception_daemon.exe`, fixtures, and `repo-perception-ai/flywheel`):**
  - Clean build (`-warnaserror --no-incremental`): `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_hmi_bld.log` (`RC=0`, `0W/0E`).
  - Full 3-Process + Direct `< 1 ms` Python Flywheel CLI E2E: `debug_output/B11-CONSOLIDATION-DEBT-V4/u4_v2_hmi_e2e.log` (`RC=0`):
    - `[STA_WPF_SMOKE_PASS]`
    - `[E4U6_E2E_POLL_MS] p50_ms=8.71 p99_ms=16.38`
    - `[E6U5_D1_MODE] direct_raw_d1_written=142835 disk_pct=50.00`
    - `[B11U2_DIRECT_FLYWHEEL] joints=142835 weld=11374 d7=82 d8=3199 d10=5 d9=3 interventions=19 max_skew_ns=0`
    - `[B11U2_SHED_CHECK] disk_pct=95.00 dropped_d1=285 d10_protected=true`
    - `[E6-U5] ALL WPF STA, UNICODE/RECOVERY, WELD, E5 & CLOSED-LOOP DATA FLYWHEEL E2E TESTS PASSED`
- **All 7 Top-Level Repos Post-Build Clean Audit:** `dirty=[]` across all 7 repos.
- **Dual Read-Only Review (`B11-U4`):**
  - `brand-spec-reviewer` (`cb719f05-420b-4617-b824-fc1fab1c4069`): Round 1 FAIL (`MAJOR-1` KDL=OFF flag, `MAJOR-2` split-prefix relocation) -> Round 2 **PASS (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
  - `brand-code-reviewer` (`f1376013-add7-43cd-b982-84c1147bc119`): Round 1 PASS (`0/0/3`) -> Round 2 **PASS (`0 BLOCKER / 0 MAJOR / 0 new MINOR`)**.

## Limitations & Pending Gates
- `PENDING_LINUX_HW` explicitly retained (Windows MSVC Release / .NET 8 / Python 3.13 simulation only; no Linux `PREEMPT_RT` >=60s jitter benchmark or GCC `gcovr` coverage).
- **Mandatory Human Safety Review (`R3`) required** for `B11-U1` (`fd4adeae`) and `B11-U4` consolidated merges before production/hardware use or remote push.
