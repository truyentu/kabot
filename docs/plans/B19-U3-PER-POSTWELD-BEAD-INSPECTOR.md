# Plan: B19-U3-PER-POSTWELD-BEAD-INSPECTOR

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Last updated:** `2026-11-29`
- **Risk Tier:** `R2` (Isolated Non-RT 3D Post-Weld Bead Profile Inspector & `D9` Quality Loop `F064`/`F070`/`F075`/`F080`)
- **Target Repo / Branch:** `repo-perception-ai` / `b19/per-postweld-bead-inspector` (from `6cd21b444a9deffd70cb77e8537d4e8c8830c0b4`) -> `--no-ff` merge into `main`
- **Status:** `DONE`

## 1. Goal & First-Principles Design
1. **`PostWeldBeadInspector` (`include/robotperception/pose_est/PostWeldBeadInspector.hpp` & `src/pose_est/PostWeldBeadInspector.cpp`):**
   - Zero dependency on `repo-core-kernel` / `repo-hardware`; validates rigid $SE(3)$ transforms (`VerifyRigidTransformSE3`) for `T_base_workpiece`, `T_flange_sensor`, and each station `T_base_flange`.
   - Robust outer-plate baseline regression (trimmed median + Huber IRLS line fit on left & right base metal wings + 9-point median/MAD despiker rejecting `>= 20%` spatter/arc-glare outliers) per calibrated 2D laser station (`3..32` stations).
   - Extracts deterministic geometric bead metrics per station and across seam: `bead_width_mm`, `reinforcement_height_mm`, `undercut_left_mm`, `undercut_right_mm`, `toe_angle_left_deg`, `toe_angle_right_deg`, `concavity_mm`, and spatter outlier count/ratio.
   - Classifies against ISO 5817 Level B/C thresholds into `PASS_QUALITY`, `REWORK_CAP_PROPOSAL` (excessive concavity / underfill within bounded single-cap repair window, clamping adaptive travel/wire trim to `[-0.20, +0.20]` per `ADR-004` and emitting `>= 4` rework spline knots), or `REJECT_DEFECT` (excessive undercut / excess crown / burn-through / cold-lap toe `< min_toe_angle_deg` requiring manual NDT/intervention).
   - Unconditionally sets `review_status = "proposal"` (`ADR-004`: perception never directly commands robot rework without explicit operator approval).
2. **`PerceptionDaemonHost` Integration:**
   - Exposes `INSPECT_WELD_BEAD -> WELD_BEAD_INSPECTION` on `PerceptionDaemonHost` while keeping `PerceptionDaemonHost.cpp <= 500` lines and recording `D9` `ai_predictions.jsonl` (`model_id = "postweld_bead_inspector_v1"`).

## 2. Scope Fence
- **Files Allowed (`5` files, `0` edits to `CMakeLists.txt`):**
  1. `include/robotperception/pose_est/PostWeldBeadInspector.hpp` (`< 100` lines)
  2. `src/pose_est/PostWeldBeadInspector.cpp` (`<= 500` lines)
  3. `include/robotperception/policy/PerceptionDaemonHost.hpp` (`< 100` lines)
  4. `src/policy/PerceptionDaemonHost.cpp` (`<= 500` lines)
  5. `tests/test_postweld_bead_inspector.cpp`
- **Budget:** `PROD_DIFF <= 800`, `ALL_DIFF <= 800`; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u3_tdd_red.log`) -> TDD Green (`u3_test_postweld_bead.log`: clean ISO 5817 B pass, `>= 20%` spatter robustness, underfill `REWORK_CAP_PROPOSAL` trim clamp `<= ±20%`, deep undercut / cold-lap `REJECT_DEFECT`, non-rigid $SE(3)$ fail-closed, `D9` JSONL write).
2. Full `8/8` CTest + `18/18` pytest PASS on worktree & consolidated root, strict gate PASS, dual review `0 BLOCKER / 0 MAJOR`.
