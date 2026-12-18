# Plan: B16-U3-PER-6DOF-WORKPIECE-POSE-HAND-EYE

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R2` (Non-RT 6-DoF Metal Workpiece Pose Estimation `F065`, Calibrated Sensor Scan Stitching & Perception Daemon IPC)
- **Target Repo / Branch:** `repo-perception-ai` / `b16/per-6dof-workpiece-pose` -> merge `--no-ff` into `main`
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Delivers `F065` (`M5 / E5` randomly placed metal workpiece 6-DoF localization) & calibrated `T_flange_sensor` scan stitching in isolated `repo-perception-ai`:
1. `WorkpiecePoseEstimator6D`:
   - Deterministic flat-hash/sorted voxel downsampling + AABB crop, multi-start PCA/yaw coarse alignment + **Point-to-Plane Huber/Trimmed ICP on $SE(3)$** resilient to `>= 20%` metallic specular outliers, verifying $\det(R)=+1$, inlier ratio, and `rms_residual_mm <= max_rms_mm`.
   - Transforms reference seam polylines into the localized workpiece frame while strictly locking `review_status == "proposal"` (`ADR-004`).
   - Multi-profile 3D laser scan stitching `StitchCalibratedLaserProfiles` applying validated $SE(3)$ `T_flange_sensor`.
2. Extends `PerceptionDaemonHost` with `LOCATE_WORKPIECE_6D` -> `WORKPIECE_POSE_PROPOSAL` (appending `D9` `ai_predictions.jsonl` with active/canary model card provenance, fail-closed `LOG_ERROR`), `SET_SENSOR_CALIBRATION`, and `GET_SENSOR_CALIBRATION`.

## 2. Scope Fence
- **Files Allowed (5 files, `0` edits to `CMakeLists.txt`):**
  1. `include/robotperception/pose_est/WorkpiecePoseEstimator6D.hpp` (`< 95` lines)
  2. `src/pose_est/WorkpiecePoseEstimator6D.cpp` (`<= 380` lines)
  3. `include/robotperception/policy/PerceptionDaemonHost.hpp` (`<= 75 < 100` lines)
  4. `src/policy/PerceptionDaemonHost.cpp` (`<= 465 <= 500` lines)
  5. `tests/test_workpiece_pose_6d.cpp` (`<= 270` lines)
- **Scope OUT:** Zero imports from `repo-core-kernel` or `repo-hardware`; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u3_tdd_red.log`) -> TDD Green (`u3_test_pose6d.log`: `< 0.5 mm` & `< 0.5 deg` error under `20%` specular outliers, non-$SE(3)$ sensor calib rejected).
2. Worktree & post-merge root `5/5` CTest + `18/18` pytest PASS, `0` leaks, root `./scripts/gate_local.sh --strict` PASS, dual review PASS.
