# Checkpoint: B16-U6-APP-WORKCELL-6D-IPC-CONSOLIDATION

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Unit:** `B16-U6-APP-WORKCELL-6D-IPC-CONSOLIDATION`
- **Risk Tier:** `R3` (Workcell 6D Calibration, Hand-Eye, 6-DoF Pose Review & DP RTCP Daemon IPC + Consolidated Merge — `PENDING_LINUX_HW`, requires Human Safety Review before real hardware)
- **Repo / Branch:** `repo-controller-app` / `b16/app-workcell-6d-ipc` -> merged `--no-ff` into `main`
- **Unit Commit:** `c779aa3643515b00c2064e859d528b5846807f2b` (parent `0827f6befcb1f1ad2ff3840884cb4b4b0e3db813`)
- **Consolidated `main` Merge Head:** `223589718e8a58f73a8efb33b005627ea09c0bd0` (merges `B16-U4` `6e57be2a` + `B16-U5` `0827f6be` + `B16-U6` `c779aa36` into `d89b53c2`)
- **Status:** `MERGED_TO_LOCAL_CONSOLIDATED_MAIN`

## 1. Delivered Scope & Diff Metrics
- `include/robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp` (`56 < 95` lines)
- `src/ipc/WorkcellPoseCalibCoordinator.cpp` (`335 <= 380` lines)
- `include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` (`82 <= 85` lines)
- `src/ipc/ScanToWeldCoordinator.cpp` (`424 <= 430` lines)
- `include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` (`50 <= 60` lines)
- `src/ipc/PositionerRtcpCoordinator.cpp` (`441 <= 445` lines)
- `src/ipc/IpcDispatcher.cpp` (`498 <= 500` lines)
- `src/ipc/ControllerDaemonHost.cpp` (`494 <= 499` lines)
- `tests/test_workcell_6d_daemon_ipc.cpp` (`279 <= 280` lines)
- **Diff Stats:** `9` files, `PROD_DIFF = 497 <= 800`, `ALL_DIFF = 776 <= 800`, `0` edits to `CMakeLists.txt` / `JobManager.cpp` / `MotionSimRunner.cpp` / `WeldWorkflowCoordinator.cpp`, `0` deletions.

## 2. Safety & Technical Highlights
1. **Wave 5 `ipc/1.0` Orchestration (`WorkcellPoseCalibCoordinator`):** Exposes `GET_WORKCELL_6D_STATE`, `GET_HAND_EYE_STATE`, `CALIBRATE_TCP_ORIENTATION_ABC`, `CALIBRATE_BASE_INDIRECT_4PT`, `CALIBRATE_HAND_EYE`, `LOCATE_WORKPIECE_6D`, `REVIEW_WORKPIECE_POSE`, and `OPTIMIZE_RTCP_WELD_JOB` with strict `MANUAL_T1 + IDLE + HOMED` calibration gates, `[q_min, q_max]` joint bounds (`InQ6`), bidirectional `ToolCatalogRegistry` disk synchronization (`UPSERT_TOOL` <-> `CALIBRATE_TCP_ORIENTATION_ABC`), and certified active safety TCP protection.
2. **Fail-Closed 6D Pose Review, Hand-Eye Sync & `< 1 ms` Data-Plane Alignment:** Pushes `SET_SENSOR_CALIBRATION` (`<= 450 ms` shared monotonic deadline), verifies `sensor_calibration_id` + rigid $SE(3)$ seam consistency ($\|\mathbf{T}_{\text{base,wp}}\mathbf{p}_{\text{wp}} - \mathbf{p}_{\text{base}}\|_2 \le 10^{-2}\text{ mm}$), blocks `START_JOB`/`RESUME_JOB` while a 6D pose proposal is unreviewed, runs full `SolveRobotIk6` + localized OBB `CollisionPreflightChecker` + 16-substep `SafetyShield` preflight upon `accept`, arms `PositionerRtcpCoordinator` via `ArmExternalRtcpPlan` (`use_dp_optimizer: true`), isolates `F068` perception crashes, and brackets `PollOnce` (`1200ULL` `500 µs` samples) + `was_online` transitions so `D1/D3/D7/D8/D9/D10` skew stays `< 1 ms`.

## 3. Verification & Independent Dual Review
- **TDD Red -> Green:** [u6_tdd_red.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u6_tdd_red.log) -> [u6_test_workcell_ipc.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u6_test_workcell_ipc.log) (`4/4` hermetic PASS) & [u6_test_workcell_ipc_real_perc.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u6_test_workcell_ipc_real_perc.log) (`4/4` live 2-daemon PASS).
- **Worktree, Post-Merge Root Suite & Strict Gate:** [u6_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u6_ctest.log) (`27/27` PASS), [u6_root_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u6_root_ctest.log) (`27/27` post-merge root `main` PASS), [u6_gate_local.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4/u6_gate_local.log) (`9/9` checksums, `LOCAL_GATE: PASS`).
- **Dual Review (Round 2):** `brand-spec-reviewer` (`8e917908-cc1a-4905-9694-f508f4c8d701`): `PASS` (`0/0/0/0`); `brand-code-reviewer` (`e97748c9-d268-430a-a113-fbc335f1852a`): `PASS` (`0/0/0/0`).
