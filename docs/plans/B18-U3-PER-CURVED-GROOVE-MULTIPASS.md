# Plan: B18-U3-PER-CURVED-GROOVE-MULTIPASS

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R2` (Non-RT 3D Curved Groove Cross-Section Analyzer & Multi-Pass Layer Proposal Generator `F064`, `F067`, `F068`, `F075`)
- **Target Repo / Branch:** `repo-perception-ai` / `b18/per-curved-groove-multipass` (from `af439883f5117d6e81d5c3cd66f2036c7ad913ac`) -> `--no-ff` merge to `main`
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Implement clean-room `CurvedGrooveMultiPassExtractor` in isolated `repo-perception-ai` (`0` dependencies on `repo-core-kernel` or `repo-hardware`):
1. Reconstructs 3D curved groove geometry from calibrated laser profile stations: measures per-station root gap $g(s)$, groove cross-sectional area $A(s)$, hi-lo mismatch $h(s)$, and smoothed 3D spline knot stations in workpiece & base coordinates (`VerifyRigidTransformSE3`).
2. Computes multi-pass layer schedule proposals (`ROOT`, `FILL`, `CAP` lateral/normal offsets $(\Delta y_k, \Delta z_k)$ and bounded adaptive travel-speed / wire-feed trim ratios strictly clamped to `[-0.20, +0.20]` per `ADR-004 <= 20%`), unconditionally enforcing `review_status == "proposal"`.
3. Exposes `ANALYZE_CURVED_GROOVE -> CURVED_GROOVE_PROPOSAL` on `PerceptionDaemonHost` (keeping `PerceptionDaemonHost.cpp <= 498 <= 500` lines via helper delegation and logging full provenance to `D9` `ai_predictions.jsonl`).

## 2. Scope Fence
- **Files Allowed (`5` files, `0` edits to `CMakeLists.txt`):**
  1. `include/robotperception/pose_est/CurvedGrooveMultiPassExtractor.hpp` (`< 90` lines)
  2. `src/pose_est/CurvedGrooveMultiPassExtractor.cpp` (`<= 340` lines)
  3. `include/robotperception/policy/PerceptionDaemonHost.hpp` (`< 75` lines)
  4. `src/policy/PerceptionDaemonHost.cpp` (`<= 498 <= 500` lines)
  5. `tests/test_curved_groove_multipass.cpp` (`<= 220` lines)
- **Budget:** `PROD_DIFF <= 460 <= 800`, `ALL_DIFF <= 690 <= 800`, `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u3_tdd_red.log`) -> TDD Green (`u3_test_curved_groove.log`); worktree & post-merge consolidated `7/7` CTest + `18/18` pytest PASS, strict gate `9/9` PASS, dual read-only review `0 BLOCKER / 0 MAJOR`, `--no-ff` merge to `repo-perception-ai` `main`.
