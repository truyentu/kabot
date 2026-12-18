# Plan: B20-U1-CORE-NDOF-KIN-TRJ

- **Trạng thái:** `DONE` (commit `95d42267aa3b7c9bfe8dbd593251454342be9ce6` on `b20/core-ndof-kin-trj`)
- **Last updated:** `2026-12-01`
- **Batch:** `B20-NDOF-MORPHOLOGY-3TO11-V4`
- **Risk Tier:** `R3` (Core N-DOF `3..11` Mixed Revolute `rad` + Prismatic `SI m` Kinematics, 4-Mode `TaskSpaceMask` Gramian $\sigma_{\min}$, 6-Family IK/QP & `MIN_JOINTS = 3` Trajectory/Tracker)
- **Target Repo / Branch:** `repo-core-kernel` / `b20/core-ndof-kin-trj` (from `3b9c03e9b7db23a32d1fcefaa72272f498e7371b`)

## 1. Goal & First-Principles Design
1. **Unit Comment Fix (`KinematicsTypes.hpp:171-174`):**
   - Clarify `JointConfig` limits/velocity/acceleration comments to `rad` (`revolute`) or `m` (`prismatic, SI`) per `ADR-009`.
2. **Zero-Heap POD N-DOF Kinematics (`NdofKinematics.{hpp,cpp}`, `NdofSolverInternal.{hpp,cpp}`, `#define EIGEN_NO_MALLOC`):**
   - Define `JointKind` (`REVOLUTE=0`, `PRISMATIC=1`), `KinematicFamily` (`SERIAL_6R`, `COBOT_7R`, `SCARA_4DOF`, `GANTRY_CARTESIAN_3_TO_5`, `EXT_TRACK_AND_POSITIONER`), `TaskSpaceMask` (`XYZ_3DOF=3`, `XYZ_YAW_4DOF=4`, `XYZ_TOOL_AXIS_5DOF=5`, `SE3_6DOF=6`), `UrdfJoint11Pod`, and `UrdfChain11Pod` (`arm_dof in [3, 7]`, `ext_dof in [0, 5]`, `arm_dof + ext_dof in [3, 11]`).
   - Exact mixed FK (`REVOLUTE`: $\operatorname{Rot}(\hat{\mathbf{a}}_k, s_k q_k)$; `PRISMATIC`: $\operatorname{Trans}(1000 s_k q_k \hat{\mathbf{a}}_k)$ in `mm` from `SI m`), physical Jacobian $J_{\text{raw}}$ (`mm/rad`, `mm/m`), dimensionless homogenized Jacobian $J_{\text{homog}}$ (`ADR-009`), and zero-heap static Gramian $G_m = J_{\text{task}} J_{\text{task}}^T$ ($m \in \{3,4,5,6\}$) $\sigma_{\min}$ solver via `Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, M, M>>`.
   - Family-dispatched IK (`SolveNdofArmIk`, including closed-form + polish for `GANTRY_CARTESIAN_3_TO_5` `PPP`/`PPPR`/`PPPRR` and 2-branch `SCARA_4DOF`, multi-seed Sugihara LMA for `SERIAL_6R`, null-space redundant solver for `COBOT_7R`) and `3..11`-axis workcell relative FK/Jacobian + primal active-set Cholesky box QP (`SolveNdofWorkcellQp11`) for `EXT_TRACK_AND_POSITIONER`.
3. **Trajectory & Hard-RT Tracker Lowering to `MIN_JOINTS = 3` (`JointPtpN`, `JointSplinePlannerN`, `RtTrajectoryTrackerN`):**
   - Lower `PTPN_MIN_JOINTS = 3` while preserving `num_joints = 6` default request initializers, 6R DH validation invariants, inactive-slot `== 0.0` fail-closed guards, and backward-compatible `$EX_AX_IGNORE` (`arm_dof = 0` default or explicit `arm_dof in [3, 7]`).

## 2. Scope Fence
- **Files Allowed (`<= 11` files, `0` edits to `CMakeLists.txt` & `SafetyConfig.hpp`):**
  1. `include/robotcore/kinematics/KinematicsTypes.hpp` (lines 171-174 comment only)
  2. `include/robotcore/kinematics/NdofKinematics.hpp` (`< 100` lines)
  3. `src/kinematics/NdofKinematics.cpp` (`<= 500` lines)
  4. `src/kinematics/NdofSolverInternal.hpp`
  5. `src/kinematics/NdofSolverInternal.cpp` (`<= 500` lines)
  6. `include/robotcore/trajectory/JointPtpN.hpp` (`< 100` lines)
  7. `src/trajectory/JointPtpN.cpp` (`<= 500` lines)
  8. `include/robotcore/trajectory/JointSplinePlannerN.hpp` (`< 100` lines)
  9. `src/trajectory/JointSplinePlannerN.cpp` (`<= 500` lines)
  10. `src/rt/RtTrajectoryTrackerN.cpp` (`<= 500` lines, `0` prohibited RT tokens)
  11. `tests/test_safety_ndof_kinematics_and_traj.cpp`
- **Budget:** `PROD_DIFF <= 800`, `0` file deletions, `sizeof(SafetyConfig) == 792`.

## 3. Verification Criteria
1. 4-group safety tests (`test_safety_ndof_kinematics_and_traj`): Unit (all 6 families FK/IK/Jacobian finite-diff, `PPP` $\sigma_{\min}=1.0$, `PPPRR` 5D vs 6D, `SCARA` 2-branch & elbow singularity, `3..5`-axis `JointPtpN`/`JointSplinePlannerN`/`RtTrajectoryTrackerN`), Property (bounds, `EIGEN_NO_MALLOC` zero-heap, inactive-slot fail-closed), Fuzz (`10,000` adversarial inputs, `0` crash / `0` throw), Timing (`FK+SigmaMin p99 < 15 µs`, `QP11 p99 < 35 µs`).
2. Worktree CTest `34/34` PASS (`0` prohibited RT/safety tokens) + `./scripts/gate_local.sh --strict` PASS.
