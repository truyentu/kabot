# Plan: B19-U5-APP-JSPLINE-SKILL-REWORK-PLANNER

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Last updated:** `2026-11-29`
- **Risk Tier:** `R3` (Multi-Axis Joint Spline Motion Planner, `STOP 2` Path Brake, Non-Weld Machine-Tending Skill `E7` & Approved Cap Rework Planner `F013`/`F018`/`F067`/`F070`/`F076`/`F080`)
- **Target Repo / Branch:** `repo-controller-app` / `b19/app-jspline-skill-rework` (from `B19-U4` commit)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
1. **Multi-Axis Joint Spline & `STOP 2` Path Brake Planner:**
   - Wraps `robotcore::trajectory::PlanJointSplineN`, `SampleJointSplineN`, `InitPathMaintainingBrakeN`, and `StepPathMaintainingBrakeN` across `6..8` axes (`$EX_AX_IGNORE`, `TIME_BLOCK`, payload derating `[0.25, 1.0]`).
   - Enforces full preflight over OBB collision scene (`CollisionSceneChecker`), `WorkspaceZoneMonitor`, and `1 kHz` `RtCycle::Prepare` + `SafetyShield` (`HARD_REJECT`).
2. **`TypedSkillLifecycleRunner` (Milestone `E7` Generalization & `ADR-004` Cap Rework):**
   - Explicit lifecycle `IDLE -> PREFLIGHTED -> RUNNING -> PAUSED_PATH_BRAKE -> COMPLETED / CANCELLED / FAULT_RECOVERY`.
   - Supports three typed skills:
     1. `MACHINE_TEND_PICK_PLACE` (pure non-welding multi-axis `PTP_SPLINE` + gripper `$OUT` conflict audit against `SPS.SUB`, proving zero welding coupling for Milestone `E7`).
     2. `POSTWELD_LASER_INSPECT_SWEEP` (non-arc laser inspection scan trajectory).
     3. `APPROVED_CAP_REWORK_PASS` (single bounded cap repair pass strictly requiring an operator-`accepted` `REWORK_CAP_PROPOSAL`, clamping adaptive speed/wire trims to `[-0.20, +0.20]` per `ADR-004`, and rejecting `REJECT_DEFECT` or unreviewed proposals fail-closed).

## 2. Scope Fence
- **Files Allowed (`3` new files, `0` edits to `CMakeLists.txt`):**
  1. `include/robotcontroller/planning/JointSplineSkillAndReworkPlanner.hpp` (`< 95` lines)
  2. `src/planning/JointSplineSkillAndReworkPlanner.cpp` (`<= 500` lines)
  3. `tests/test_jspline_skill_rework_planner.cpp` (4 `R3` groups: Unit, Property, Fuzz, Timing)
- **Budget:** `PROD_DIFF <= 800`, `ALL_DIFF <= 800`; `0` deletions.
