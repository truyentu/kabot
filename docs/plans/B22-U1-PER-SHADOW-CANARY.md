# Plan: B22-U1-PER-SHADOW-CANARY

- **Trạng thái:** `DONE_ON_CONSOLIDATED_MAIN_DUAL_REVIEW_PASS` (`3f9337bf` → `fix1` `1fccbf12` → `fix2` `6aa76edc` → `fix3` `90b65aa6` → `--no-ff` `repo-perception-ai main` @ `18544f2d`; Round-2 dual read-only review `5212e773` & `007db1e3` `0 BLOCKER / 0 MAJOR`)
- **Last updated:** `2026-12-03`
- **Batch:** `B22-VISION-VLA-TWO-TIER-AUTONOMY-V4`
- **Risk Tier:** `R2` (Non-RT Inference Quality Metrics & Non-Blocking `SHADOW_CANARY` Runner + D9 Audit)
- **Target Repo / Branch:** `repo-perception-ai` / `b22/per-shadow-canary` (from `main` @ `fbda89d610c77ef3a0d78088538301c7ea5f60fe`)
- **Worktree:** `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/u1-per-shadow-canary-wt`

## 1. Design & Safety Invariants (`ADR-010` §3, `04_VISION_VLA_TWO_TIER_AUTONOMY.md` §4)
1. **Quality Metrics Extension:** Emit `inlier_ratio`, `icp_rms_mm`, `confidence`, and `latency_ms` alongside existing fields on `LOCATE_WORKPIECE_6D` & `SCAN_EXTRACT_SEAM` proposals (`review_status == "proposal"` preserved, 100% backward compatible).
2. **Non-Blocking Default `SHADOW_CANARY` Runner (`ShadowCanaryRunner`):**
   - Enabled by default (`enabled = true`, toggled/configured via `SET_CANARY_SHADOW_MODE` with bounded `budget_ms` in `[10, 450]`); triggers automatically on active (`use_canary == false`) inference when `registry_.HasCanary()`.
   - Executes asynchronously on a dedicated background worker thread over a deep-cloned copy of sensor inputs with bounded queue depth (`0` blocking on Active path, `0` robot control authority, `0` mutation of `current_world_`/`registry_`).
   - Isolates Canary errors, exceptions, NaN/invalid SE(3), and timeouts (`> budget_ms`) completely from Active latency (`<< 500 ms` `F068`) and Active result bit-exactness.
   - Bumps `shadow_epoch_` on `REGISTER_CANARY_MODEL` / `PROMOTE_CANARY_MODEL` / `ROLLBACK_MODEL` / `SET_CANARY_SHADOW_MODE(false)` so stale in-flight shadow runs never leak out-of-date D9 records after rollout transitions.
3. **Monotonic D9 Audit (`ai_predictions.jsonl`):**
   - Synchronized monotonic `ts_ns` allocation and JSONL append (`schema_version: "ai-d9/0.1"`) writing `{ active_pose, canary_pose, delta_mm, delta_deg, canary_latency_ms, role: "shadow_canary", ... }` compatible with `flywheel/dataset_builder.py`.

## 2. Scope Fence (`PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`, `0` edits to `CMakeLists.txt` or old tests)
- **Allowed:** `include/robotperception/contracts/PerceptionContracts.hpp`, `include/robotperception/policy/{PerceptionDaemonHost,ShadowCanaryRunner}.hpp`, `src/pose_est/PlanarFilletSeamExtractor.cpp`, `src/policy/{PerceptionDaemonHost,ShadowCanaryRunner}.cpp`, `tests/test_shadow_canary_runner.cpp`, `tests/test_shadow_canary_d9_flywheel.py`.
- **Verification:** CTest `repo-perception-ai` 100% PASS + `pytest` 100% PASS (including simulated Canary hang/timeout/crash proving `0` Active impact).
