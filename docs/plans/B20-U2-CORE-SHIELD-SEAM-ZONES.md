# Plan: B20-U2-CORE-SHIELD-SEAM-ZONES

- **Trạng thái:** `DONE` (commit `5ee33936e3e0fd194a0e2d8322e97a30b6787e6c` on `b20/core-shield-seam-zones`)
- **Last updated:** `2026-12-01`
- **Batch:** `B20-NDOF-MORPHOLOGY-3TO11-V4`
- **Risk Tier:** `R3` (`SafetyShield` N-DOF `3..11` Mixed Geometry & Task-Masked Gramian $\sigma_{\min}$, `RtSeamCorrection` `0.35 rad` vs `0.010 m` Cap, `WorkspaceZoneMonitor` `3..11` DOF, `RobotPackageLoader` `urdf_ndof`)
- **Target Repo / Branch:** `repo-core-kernel` / `b20/core-shield-seam-zones` (from `95d42267aa3b7c9bfe8dbd593251454342be9ce6`)

## 1. First-Principles Design & Safety Invariants
1. **Zero ABI Drift & Compile-Time Decoupling:**
   - `0` edits to `SafetyConfig.hpp` (`sizeof(SafetyConfig) == 792`, `25 offsetof` unchanged) and `0` edits to `CMakeLists.txt`.
   - `RobotPackageLoader.hpp` includes `NdofKinematics.hpp` (NOT `SafetyShield.hpp` / `WorkspaceZoneMonitor.hpp`), preserving all `30` `!IsComplete<...>` compile-time decoupling assertions.
2. **`SafetyShield` (`SafetyShield.{hpp,cpp}`, `< 100` lines header, `#define EIGEN_NO_MALLOC`, `0` prohibited RT tokens):**
   - Add `SafetyKinematicsModelPod` (`kinematics::UrdfChain11Pod chain{}`, `uint8_t enabled = 0`, `reserved[7]{}`) + constructor `(const SafetyConfig&, const SafetyKinematicsModelPod&)` + `UpdateKinematicsModel` / `GetKinematicsModel`.
   - When `model_.enabled == 0`: `100%` identical legacy 6R Standard-DH behavior.
   - When `model_.enabled == 1`: validate `IsValidUrdfChain11(model_.chain)`, `arm_dof in [3,7]`, `ext_dof == c.num_external_axes`, `arm_dof + ext_dof == c.num_joints in [3,11]`; compute world-or-base TCP via `ComputeNdofArmFk` (or workcell arm+track chain when `ext_track_count > 0`), check workspace box (`CARTESIAN_LIMIT`), check task-masked static Gramian $\sigma_{\min}$ (`SINGULARITY` — accepting `PPPRR` 5D under `XYZ_TOOL_AXIS_5DOF` while rejecting 6D `SE3_6DOF` on 5-DOF!), and check `PROCESS_LIMIT` (`torch_angle_max_deg`, `travel_speed_max_mm_s`, `wire_feed_max_mm_min`).
3. **`RtSeamCorrection` & `RtCycle` (`RtSeamCorrection.{hpp,cpp}`, `RtCycle.{hpp,cpp}`, `0` prohibited RT tokens):**
   - Extend `RtSeamStatePod` / `RtSeamCorrector` and `RtCycle` with optional `kinematics::UrdfChain11Pod` N-DOF model (`SetKinematicsModel` / constructor overload), keeping default 6R DH path `100%` unchanged!
   - Support `arm_dof in [3, 7]` (storing joint-7 seam state in `active_dq_j7` / `active_dqd_j7_s` while preserving `active_dq_rad[0..5]` & `active_dqd_rad_s[0..5]`), task-masked homogenized DLS Jacobian, ADR-004 `<= 20%` `qd_max`/`qdd_max` cap, and per-joint cumulative offset clamp: **`0.35 rad`** (`REVOLUTE`) vs **`0.010 m` (`10 mm`)** (`PRISMATIC`)!
4. **`WorkspaceZoneMonitor` (`WorkspaceZoneMonitor.{hpp,cpp}`):**
   - Add `noexcept` overloads accepting `const kinematics::UrdfChain11Pod& ndof_chain` for `IsValidWorkspaceZoneSet` and `EvaluateWorkspaceZones` across `3..11` mixed joints (`TCP`, `FLANGE`, `WRIST_CENTER`, plus axis zones in `rad` or `SI m`), preserving `100%` existing 2-arg/3-arg 6R DH API.
5. **`RobotPackageLoader` & `UrdfPackageValidator` (`RobotPackageLoader.{hpp,cpp}`, `UrdfPackageValidator.{hpp,cpp}`):**
   - Add `ExternalAxisKind::PRISMATIC = 1` and `kinematics::UrdfChain11Pod ndof_urdf{}` on `RobotPackage`.
   - Keep `convention == "standard_dh"` `100%` strict (6 revolute arm joints + rotary external axes, also populating `ndof_urdf`).
   - Add `convention == "urdf_ndof"` supporting `3..7` mixed `revolute` (`deg -> rad`) / `prismatic` (`mm -> SI m * 1e-3`) arm joints + `0..5` `rotary` / `prismatic` external axes (`total in [3, 11]`, all-or-none jerk limits `max_jerk_deg_s3` / `max_jerk_mm_s3`, home inside limits & workspace), and fail-closed `LoadError::UNSUPPORTED` for `"delta"`, `"parallel"`, `"dual_arm"`, or `> 11` joints.

## 2. Scope Fence
- **Files Allowed (`<= 13` files, `PROD_DIFF <= 800`, `0` edits to `CMakeLists.txt` & `SafetyConfig.hpp`):**
  `SafetyShield.{hpp,cpp}`, `RtCycle.{hpp,cpp}`, `RtSeamCorrection.{hpp,cpp}`, `WorkspaceZoneMonitor.{hpp,cpp}`, `RobotPackageLoader.{hpp,cpp}`, `UrdfPackageValidator.{hpp,cpp}`, `tests/test_safety_ndof_shield_seam_zones.cpp`.
