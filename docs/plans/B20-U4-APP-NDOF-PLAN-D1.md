# Plan: B20-U4-APP-NDOF-PLAN-D1

- **Trạng thái:** `IN_PROGRESS`
- **Last updated:** `2026-12-01`
- **Batch:** `B20-NDOF-MORPHOLOGY-3TO11-V4`
- **Risk Tier:** `R3` (App SDK `0.11` Upgrade, `NdofCellSupport`, Mixed-Unit `T1 <= 0.250 m/s` Prismatic Cap, N-DOF Capsule Collision, `D1` `joint_kind_mask11`/`q11`, IPC Telemetry & 4 N-DOF Fixtures)
- **Target Repo / Branch:** `repo-controller-app` / `b20/app-ndof-plan-d1` (from `8b0052965bb8cedc991f8b26ff312dc82af2496d`) -> `--no-ff` merge into `main`

## 1. First-Principles Design & Backward-Compatibility Invariants
1. **SDK `0.11` Upgrade (`CMakeLists.txt`):** Approved 1-line `find_package(robotcore_kernel 0.11 CONFIG REQUIRED)`.
2. **`NdofCellSupport.{hpp,cpp}` (`< 100` lines header, `<= 500` lines `.cpp`):**
   - `ComputeJointKindMask11(const RobotPackage&)`: bit `k = 1` if joint `k` is `PRISMATIC`, `0` if `REVOLUTE`.
   - `BuildSafetyShieldForPackage(const RobotPackage&)`: enables `SafetyKinematicsModelPod` when `pkg.ndof_urdf.configured == 1u` and non-6R-legacy (`convention == urdf_ndof` or `num_joints != 6 + rotary_only`), preserving 100% 6R DH behavior while enabling `3..11` mixed R/P Shield & `RtCycle`.
   - `EnforceT1PrismaticVelocityCap`: caps `PRISMATIC` joints in `MANUAL_T1` to **`<= 0.250 m/s` (`250 mm/s`, ISO 10218-1)**.
   - `ComputeNdofCapsuleChain`: builds link + prismatic-extension + tool capsules in world/cell frame (`3..11` axes) for `CollisionPreflightChecker`.
   - `PlanNdofCartesianJog`: plans safe `3..11`-axis Cartesian jog via `SolveNdofWorkcellQp11` + `SafetyShield` substep verification.
3. **D1 Logger Flywheel Compatibility (`JointStateLogger.{hpp,cpp}`):**
   - Preserve `"num_joints": 6` and 6-slot `"q"`, `"qd"`, `"cmd_q"` (`repo-perception-ai/flywheel/dataset_builder.py` compatibility!) while adding `"active_joints"` (`3..11`), `"joint_kind_mask11"`, `"q11"`, `"qd11"`, `"cmd_q11"` (inactive slots `== 0.0`).
4. **Catalog, Zone Registry, Runner & IPC (`ToolCatalogRegistry`, `ExternalCalibAndZoneRegistry`, `MotionSimRunner`, `ControllerDaemonHost`, `IpcDispatcher`, `PositionerRtcpCoordinator`, `MultiSeamCadZoneCoordinator`):**
   - Support `3..11` mixed R/P robot packages in catalog, homing, `JOG_JOINT` (`0..num_joints-1`), `JOG_CARTESIAN`, `GET_JOINT_POSITIONS`, `GET_ACTIVE_ROBOT`, `GET_EXTERNAL_AXES` (`rotary` + `prismatic`), and `WorkspaceZoneRegistry`.
5. **Fixtures & Tests:** `ndof_scara_4dof.yaml`, `ndof_gantry_ppprr_5dof.yaml`, `ndof_cobot_7r.yaml`, `ndof_workcell_6r_track_pos_9dof.yaml` + `tests/test_ndof_plan_and_d1.cpp`.

## 2. Scope Fence
- **Files Allowed (`<= 22` files, `PROD_DIFF <= 800`):**
  `CMakeLists.txt`, `NdofCellSupport.{hpp,cpp}`, `CollisionPreflightChecker.{hpp,cpp}`, `JointStateLogger.{hpp,cpp}`, `ToolCatalogRegistry.{hpp,cpp}`, `ExternalCalibAndZoneRegistry.{hpp,cpp}`, `MotionSimRunner.{hpp,cpp}`, `ControllerDaemonHost.cpp`, `IpcDispatcher.cpp`, `PositionerRtcpCoordinator.cpp`, `MultiSeamCadZoneCoordinator.cpp`, 4 YAML fixtures, `tests/test_ndof_plan_and_d1.cpp`.
