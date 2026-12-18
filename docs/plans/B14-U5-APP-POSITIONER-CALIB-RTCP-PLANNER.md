# Plan: B14-U5-APP-POSITIONER-CALIB-RTCP-PLANNER

- **Batch:** `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
- **Risk Tier:** `R3` (Multi-axis motion execution through `RtCycle` + `SafetyShield` `HARD_REJECT`, 3-phase positioner calibration, and PA/1G RTCP continuous weld planner closing `CHAR-DEBT-02`)
- **Target Repo / Branch:** `repo-controller-app` / `b14/app-positioner-rtcp-planner`
- **Status:** `DONE`

## 1. Goal & Safety Architecture
1. **SDK `0.5` Upgrade & Multi-Axis (`6..8` joints) `MotionSimRunner` + `MailboxFeedbackPort`:**
   - Bump `find_package(robotcore_kernel 0.5 CONFIG REQUIRED)` in `CMakeLists.txt`.
   - Extend `IMotionFeedbackPort`, `SimulatedFeedbackPort`, and `MailboxFeedbackPort` with 11-axis initial pose sync (`ConfigureFromSafety11`, `SyncInitialJoints11`, `SetInitialJointPose11`) preserving 100% backward compatibility with all existing 6-axis callers/tests.
   - Extend `MotionSimRunner` (`< 100` lines `.hpp`, `<= 500` lines `.cpp`) to load `6..8`-axis `RobotPackage`s, run `StartHoming`, `StartJogJoint(0..num_joints-1)`, `StartPlannedMultiAxisTrajectory(JointPtpNPlan)`, and `StartMultiAxisDiscreteTrajectory(MultiAxisStepTrajectory)` via `JointMotionLimitsN` / `RtTrajectoryTrackerN` / `MultiAxisStepExecutor`, routing every 1 kHz setpoint through `RtCycle::Prepare` + `SafetyShield` (`Strictness::HARD_REJECT`).
2. **3-Phase Positioner Calibration & PA/1G RTCP Continuous Weld Planner (`RtcpWeldPlanner`):**
   - Clean-room 3-phase calibration solver (`Phase A`: 3-point positioner base $T_{\text{base}\leftarrow\text{posBase}}$, `Phase B`: 3-point workpiece mounting $T_{\text{faceplate}\leftarrow\text{workpiece}}$, `Phase C`: multi-angle touch-rotate-retouch verification residual in mm) + atomic staged `PositionerCalibRegistry` (`positioner_calib_rev_NNNNNN.json`).
   - `PlanRtcpContinuousWeld` closing `CHAR-DEBT-02`: solves `SolveConstrainedPositionerStep` / `SolvePositionerGravityBest` along workpiece seam points, smooths `E1/E2`, maps each workpiece seam + weave pose to robot base via `TransformWorkpiecePoseToRobotBase`, solves 6-axis IK (`SolveWeldingPieperIk6` + `WristSingularityHandler`), dilates cycle count so robot TCP speed (`<= 250 mm/s` in `MANUAL_T1`) and all `8` joint velocities/accelerations satisfy `SafetyShield` `HARD_REJECT` margins with exact `0` boundary velocities, and checks dynamic OBB collision rotating `"workpiece"`/`"faceplate"` OBBs by $T_{\text{posFK}}(e_1, e_2)$.

## 2. Scope Fence (Approved 8-file Exception)
- **Files Allowed (8 files, diff `<= 800` lines):**
  1. `CMakeLists.txt` (`1`-line bump to `robotcore_kernel 0.5`)
  2. `include/robotcontroller/adapters/MailboxFeedbackPort.hpp` (`< 95` lines)
  3. `src/adapters/MailboxFeedbackPort.cpp` (`<= 240` lines)
  4. `include/robotcontroller/jobs/MotionSimRunner.hpp` (`< 100` lines)
  5. `src/jobs/MotionSimRunner.cpp` (`<= 500` lines)
  6. `include/robotcontroller/planning/RtcpWeldPlanner.hpp` (`< 98` lines)
  7. `src/planning/RtcpWeldPlanner.cpp` (`<= 480` lines)
  8. `tests/test_positioner_calib_and_rtcp_plan.cpp` (`<= 300` lines, 4 `R3` groups: Unit, Property, Fuzz, Timing + legacy SHA-256 read-only check)
- **Scope OUT:** `0` edits to `IpcDispatcher.cpp`, `JobManager.cpp`, or sealed governance files; `0` file deletions.

## 3. Verification Criteria
1. TDD Red (`u5_tdd_red.log`) -> TDD Green (`u5_test_rtcp_plan.log`).
2. Full `repo-controller-app` CTest `21/21` PASS against relocated SDK `0.5.0` (`u5_ctest.log`) + root `./scripts/gate_local.sh --strict` PASS (`u5_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
