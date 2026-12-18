# Plan: B17-U6-APP-MULTISEAM-CAD-IPC-CONSOLIDATION

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Wave 6 Multi-Seam CAD-to-Weld, 4-Pin External Root Calib, Workspace Zones & QP Coordinated RTCP Jog IPC + `repo-controller-app` Consolidation)
- **Target Repo / Branch:** `repo-controller-app` / `b17/app-multiseam-cad-ipc` (from `b17/app-multiseam-qp-planner`) -> `--no-ff` merge to `main`
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Wire Wave 6 capabilities into `robotcontroller_daemon` (`ipc/1.0` + `perception-ipc/0.1`) without touching near-500-line files (`IpcDispatcher.cpp`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, `ControllerDaemonHost.cpp`, `MotionSimRunner.cpp`, `ScanToWeldCoordinator.cpp`):
1. `MultiSeamCadZoneCoordinator`:
   - `GET_MULTISEAM_CAD_ZONE_STATE`, `CONFIGURE_WORKSPACE_ZONES`, `GET_WORKSPACE_ZONES` (persisted via append-only `WorkspaceZoneRegistry` under `tools/zones/<model_id>`).
   - `CALIBRATE_EXTERNAL_ROOT_4PIN` (`MANUAL_T1` + `IDLE` + `HOMED`, solves KSS §5.10.6.2 4-pin `T_base_posroot`, persists to `PositionerCalibRegistry` & updates `PositionerRtcpCoordinator`).
   - `EXTRACT_CAD_WELD_SEAMS` (pushes `SET_WORLD_SNAPSHOT` + `EXTRACT_CAD_SEAMS` to `robotperception_daemon` within `< 450 ms` bounded deadline, verifies `review_status == "proposal"` & rigid $SE(3)$ consistency, stages `has_cad_seam_proposals_ = true`).
   - `REVIEW_CAD_SEAM_PROPOSALS` (`accept` / `reject`; unreviewed proposals block `START_JOB`, `RESUME_JOB`, and `PLAN_MULTISEAM_WELD_JOB`).
   - `PLAN_MULTISEAM_WELD_JOB` (`OPTIMAL_TSP` or `SYMMETRIC_ALTERNATING`, checks active `WorkspaceZoneSetPod` + `ValidatedSceneView` dynamic OBB + `SafetyShield`, arms multi-window `PositionerRtcpCoordinator`).
   - `JOG_RTCP_COORDINATED` (`LOCKED_TCP_POSITIONER` / `WORKPIECE_TWIST` in `MANUAL_T1 <= 250 mm/s` + workspace zone preflight).
2. `PositionerRtcpCoordinator`:
   - Enforces active `WorkspaceZoneSetPod` preflight on motion/jog/plan commands, supports `ApplyExternalRoot4PinCalib` & `ArmMultiSeamPlan`, and executes multi-window `WELD_ARC_START` / `WELD_ARC_STOP` cycling across disjoint `SeamStepWindow`s while keeping `ARC_OFF` bridges arc-inhibited.

## 2. Scope Fence
- **Files Allowed (`<= 7` files coordinator exception, `0` edits to `CMakeLists.txt`):**
  1. `include/robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp` (`< 90` lines)
  2. `src/ipc/MultiSeamCadZoneCoordinator.cpp` (`<= 365` lines)
  3. `include/robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp` (`< 75` lines)
  4. `src/ipc/WorkcellPoseCalibCoordinator.cpp` (`<= 360 <= 500` lines)
  5. `include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` (`< 75` lines)
  6. `src/ipc/PositionerRtcpCoordinator.cpp` (`<= 495 <= 500` lines)
  7. `tests/test_multiseam_cad_zone_daemon_ipc.cpp` (`<= 280` lines)
- **Budget:** `PROD_DIFF <= 520 <= 800`, `ALL_DIFF <= 795 <= 800`, `0` file deletions.

## 3. Verification Criteria
1. TDD Red -> Green (`u6_test_multiseam_ipc.log`) covering hermetic + live 2-daemon `robotperception_daemon` Wave 6 E2E (`CALIBRATE_EXTERNAL_ROOT_4PIN`, `CONFIGURE_WORKSPACE_ZONES` bridge blocking & clearing, `EXTRACT_CAD_WELD_SEAMS` -> premature `START_JOB` block -> `accept` -> `PLAN_MULTISEAM_WELD_JOB` -> live `AUTO` multi-seam weld proving distinct `ARC_ACTIVE` windows & `ARC_OFF` bridges, `JOG_RTCP_COORDINATED` Locked-TCP `< 0.05 mm`, `F068` perception crash isolation, `< 1 ms` `D1..D10` clock sync).
2. Full worktree & consolidated root `30/30` CTest PASS against relocated SDK `0.8.0`, `./scripts/gate_local.sh --strict` PASS, dual subagent review `0 BLOCKER / 0 MAJOR`, `--no-ff` merge to `repo-controller-app` `main`.
