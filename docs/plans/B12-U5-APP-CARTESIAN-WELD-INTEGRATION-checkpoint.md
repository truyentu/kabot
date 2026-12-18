# Checkpoint: `B12-U5-APP-CARTESIAN-WELD-INTEGRATION` (`R3` + Root Consolidation)

- **Date:** 2026-11-24
- **Repo / Worktree Branch:** `repo-controller-app` / `b12/app-cartesian-weld` @ **`76b3ae4f2644da8ab337aeea3316614fefe78c7b`** (parent `f8a910101a44146e919b619411b867262763dcd9`, `dirty=[]`)
- **Root Consolidated Branch:** `main` @ **`a0caadb8136331d4c50c2ca6c1658dd3a60d4fef`** (`dirty=[]`)
- **Risk Tier:** `R3` (Application Continuous Cartesian Weld Planning, T1 Speed Cap & Weave Trajectory Generation — **`PENDING_HUMAN_SAFETY_REVIEW_R3`**, **`PENDING_LINUX_HW`**)

## Scope & Diff Summary (`6` files, `+730 / -20 = 750 <= 800` lines, approved 1-line `CMakeLists.txt` bump)
1. `CMakeLists.txt`: approved 1-line bump `find_package(robotcore_kernel 0.3 CONFIG REQUIRED)`.
2. `include/robotcontroller/welding/WeldProcessTypes.hpp` (`60 < 100` lines): extended `WeavePattern` to `NONE` + all **6 active weave modes** (`TRIANGULAR`, `SINUSOIDAL`, `LINEAR`, `CIRCULAR`, `FIGURE8`, `CRESCENT`) + `figure8_ratio` on `WeaveConfig`.
3. `src/welding/WeldProcessController.cpp` (`284 <= 500` lines): analytical peak TCP speed validation (`<= max_v`, `<= 250 mm/s` in `MANUAL_T1`), atomic `cand_wps` error-safe output preservation, `per_cyc = 8u` anti-aliasing, and periodic $C^0$-continuous lateral + clamped longitudinal waypoint generation across all 6 active patterns (eliminating legacy `CIRCULAR` start jump and `CRESCENT` $p=0.5$ longitudinal jump).
4. `include/robotcontroller/planning/WeldPathConfigPlanner.hpp` (`82 < 100` lines, new) & `src/planning/WeldPathConfigPlanner.cpp` (`384 <= 500` lines, new):
   - `AnalyzeWeldPathConfig`: 13-sample $\psi$-spin $\times$ up to 8 analytical Pieper IK branches with admissible branch-and-bound seed-rolling, config-driven `RobotPackage` limits (`0` hardcoded MA2010 constants), full seam pose & non-zero chord validation, 1-ULP hysteresis guard, completely decoupled from G-code.
   - `PlanContinuousWeldPath`: maximal $G^1$-tangent chain decomposition over `MoveL`, `MoveC`, and `CartesianCornerBlend` (including touching adjacent blends and rest-to-rest split for `orientation_only`), curvature speed caps ($\kappa_{\max}$ Bezier & circular centripetal), continuous-chain `WristSingularityAdaptive` override with `raw_seed` branch tracking and wrist lever-arm (`|d6| + ||tcp_xyz||`) speed capping, `Strictness::HARD_REJECT` inside `RtCycle`, and mandatory per-cycle FK TCP speed enforcement (`<= 250 mm/s` in `MANUAL_T1` even when `check_process == false`).
5. `tests/test_cartesian_weld_and_weave.cpp` (`216` lines, new): 4-group `R3` tests (`NONE` + all 6 weave modes executed through `JobManager::StartJob` + `RunJobUntilHalted` `RtTrajectoryTracker` + `SafetyShield`, `AnalyzeWeldPathConfig` -> `PlanContinuousWeldPath` chaining, wrist singularity + touching blends + `orientation_only` + gooseneck `T1`, 20 random property paths, 5,000 PRNG fuzz across all 4 entry points, and timing).

## Verification, Consolidation & Dual Independent Review
- **Worktree & Consolidated Root CTest (`u5_ctest.log`, `u5_root_app_ctest.log`):** **`18/18` PASS** (`79.02 s` worktree, `75.22 s` consolidated root against relocated split SDK `0.3.0`).
- **Timing (`u5_test_cartesian_weld.log`):** `analyze_p50 = 110.1 µs`, `analyze_p99 = 324.7 µs`; `plan_p50 = 9676.5 µs`, `plan_p99 = 19564.6 µs`.
- **Top-Level `repo-hmi` Full 3-Process + Direct `< 1 ms` Flywheel CLI E2E (`u5_root_hmi_e2e.log`):** `0W/0E`, `[STA_WPF_SMOKE_PASS]`, `joints=143507 weld=11331 d7=82 d8=3168 d10=5 d9=3 interventions=19 max_skew_ns=0`, `disk_pct=95.00 dropped_d1=268 d10_protected=true`, poll `p50=9.06 ms, p99=11.05 ms`.
- **Final Strict Gate (`b12_final_gate_local.log`):** `9/9` protected checksums PASS, `repo-contracts 2/2`, `repo-core-kernel 22/22`, `repo-hardware 4/4`, `LOCAL_GATE: PASS`.
- **Legacy Read-Only Audit (`legacy_sha256_after.json`):** `17/17` SHA-256 hashes identical to `legacy_sha256_before.json`; `0` leaks (`u5_checks.json`).
- **Dual Review (`R3`):**
  - `B12-U5 Spec Reviewer` (`6672c8dc-33c3-48e3-9ded-aa0954e2abc7`): Round-1 FAIL (`0/2/2`) -> Round-2 **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
  - `B12-U5 Code Reviewer` (`55991399-4bcd-4a36-8358-4f558ebdd024`): Round-1 FAIL (`2/3/3`) -> Round-2 **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
