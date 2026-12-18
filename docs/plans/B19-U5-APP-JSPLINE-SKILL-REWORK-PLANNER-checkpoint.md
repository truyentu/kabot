# Checkpoint: B19-U5-APP-JSPLINE-SKILL-REWORK-PLANNER

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Risk Tier:** `R3` (Multi-Axis $C^2$ Joint Spline Motion Planner, KUKA `STOP 2` Path-Maintaining Brake, Milestone `E7` Non-Weld Machine-Tending Skill & `ADR-004` Approved Cap Rework Runner `F013`/`F018`/`F067`/`F070`/`F076`/`F080`)
- **Repo / Branch:** `repo-controller-app` / `b19/app-jspline-skill-rework` (`debug_output/B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4/u5-app-jspline-skill-wt`)
- **Base Commit:** `9a10d978a858bd772028854ee0e26f994761a777` (`B19-U4`)
- **Unit Commit:** `0d253be3666b88a6b7106f2621ede966d5ac09fa` (`dirty=0`)
- **Status:** `COMMITTED_LOCAL` (`0` file deletions, `PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget (`3` new files, `0` edits to `CMakeLists.txt`, `PROD_DIFF = 505 <= 800`, `ALL_DIFF = 691 <= 800`)
1. `include/robotcontroller/planning/JointSplineSkillAndReworkPlanner.hpp` (`88 < 95` lines)
2. `src/planning/JointSplineSkillAndReworkPlanner.cpp` (`417 <= 500` lines)
3. `tests/test_jspline_skill_rework_planner.cpp` (`186` lines)

## 2. Technical Summary & Safety Invariants
1. **Multi-Axis Joint Spline & `STOP 2` Path Brake (`PlanJointSplineMotionJob`, `PlanStop2PathBrakeTrajectory`):**
   - Wraps `PlanJointSplineN`, `SampleJointSplineN`, `InitPathMaintainingBrakeN`, `StepPathMaintainingBrakeN`, and `EvaluateJointSplineAtParamN` across `6..8` axes (`$EX_AX_IGNORE`, `TIME_BLOCK`, payload derating `[0.25, 1.0]` / `[0.0625, 1.0]`).
   - Enforces rotating-faceplate non-contact OBB collision (`SweepNonContactCollisionN`, `allow_workpiece_proximity = false`), `WorkspaceZoneMonitor`, and `1 kHz` `RtCycle::Prepare` + `SafetyShield` `HARD_REJECT` including ISO 10218-1 `T1 <= 250.0 mm/s` workpiece-relative TCP speed on 7/8-axis cells even when `optional_pos_cfg == nullptr`.
2. **`TypedSkillLifecycleRunner` (`E7` Machine-Tending, Optical Laser Sweep & `ADR-004` Cap Rework):**
   - Explicit lifecycle `IDLE -> PREFLIGHTED -> RUNNING -> PAUSED_PATH_BRAKE -> COMPLETED / CANCELLED / FAULT_RECOVERY`, disarming cleanly on any rejected `PreflightSkill` or `LatchFault`.
   - `MACHINE_TEND_PICK_PLACE` audits gripper `$OUT` masks against `SPS.SUB` (`AuditSharedOutputConflicts`) with zero welding coupling (`arc_enabled == false`, `weld_window_count == 0`).
   - `POSTWELD_LASER_INSPECT_SWEEP` shifts scan knots along `+inspect_standoff_mm * n_unit` (`[10, 150] mm`) and enforces full non-contact OBB clearance (`allow_workpiece_proximity = false`).
   - `APPROVED_CAP_REWORK_PASS` strictly requires `review_status == "accepted"`, `quality_class == "REWORK_CAP_PROPOSAL"`, and `rework_permitted == true`, clamps adaptive travel/wire trims to `[-0.20, +0.20]` per `ADR-004`, inhibits arc in `T1`, and supports Hermite virtual-time on-path pause braking (`TriggerPausePathBrake`).

## 3. Verification & Independent Dual Subagent Review
- **TDD Red -> Green:** [u5_tdd_red.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4/u5_tdd_red.log) (`4/5` failed) -> [u5_test_jspline_skill_rework.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4/u5_test_jspline_skill_rework.log) (`5/5` PASS: Unit, Property, Fuzz, Timing `14 ms < 250 ms`).
- **Worktree CTest & Strict Gate:** [u5_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4/u5_ctest.log) (`35/35` PASS), [u5_gate_local.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4/u5_gate_local.log) (`9/9` protected checksums PASS, `LOCAL_GATE: PASS`).
- **Dual Read-Only Review (Round 2):**
  - `brand-spec-reviewer` ([ca25e060](conversation://ca25e060-bbd9-42ca-80c3-8baea6dac2c5)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([76841501](conversation://76841501-e74e-4b82-8874-b53340b26b44)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
