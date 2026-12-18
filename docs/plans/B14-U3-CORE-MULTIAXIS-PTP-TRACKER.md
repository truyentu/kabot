# Plan: B14-U3-CORE-MULTIAXIS-PTP-TRACKER

- **Batch:** `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
- **Risk Tier:** `R3` (Touches `src/rt/` & `SafetyShield` `HARD_REJECT` execution; closes Core side of `CHAR-DEBT-02` & `M1_ACCEPTANCE C5` `ptp_with_external`)
- **Target Repo / Branch:** `repo-core-kernel` / `b14/core-multiaxis-ptp-tracker` (stacked on `b14/core-positioner-rtcp-kin`)
- **Status:** `DONE` (`10c1670e1545b409b89b2b798db0ed2639cf11da`)

## 1. Goal & Safety Architecture
Clean-room POD 0-heap multi-axis (`num_joints ∈ [6, 11]`) synchronized Double-S PTP planner (`JointPtpN`) and 1 kHz hard-RT virtual-time trajectory tracker (`RtTrajectoryTrackerN`), leaving existing 6-axis `JointPtp6` and `RtTrajectoryTracker` 100% untouched.

1. **`JointPtpN` (`include/robotcore/trajectory/JointPtpN.hpp` + `src/trajectory/JointPtpN.cpp`):**
   - `JointMotionCapN`, `JointMotionLimitsN`, `BuildJointMotionLimitsN` deriving synchronized motion limits for `num_joints ∈ [6, 11]` from `safety::SafetyConfig` + `qddd_max_rad_s3`, zero-filling inactive slots `num_joints..10`.
   - `JointPtpNRequest`, `JointPtpNSample`, `JointPtpNPlan`, `PlanJointPtpN`, `SampleJointPtpN`, `SampleJointPtpNStep`: plans each active axis `0..num_joints-1` with `PlanRestToRest`, synchronizes to cycle-aligned `total_duration = num_steps * dt_s`, enforces `0.0` on inactive slots `num_joints..10` in both requests and samples, and guarantees exact `0` boundary velocity/acceleration at `t = 0` and `t = total_duration`.
2. **`RtTrajectoryTrackerN` (`include/robotcore/rt/RtTrajectoryTrackerN.hpp` + `src/rt/RtTrajectoryTrackerN.cpp`):**
   - Zero prohibited RT tokens (`gate_local.sh` regex clean), `noexcept`, `trivially_copyable`, `standard_layout`, `0` heap/mutex/throw/I/O.
   - Tracks an immutable `JointPtpNPlan` (`num_joints ∈ [6, 11]`) at 1 kHz under dynamic `target_override ∈ [0, 1]` (including `0%` feed-hold deceleration & resume) with 3-tier bound clamping (`q`, `qd`, `qdd`) compatible with `RtCycle::Prepare` + `SafetyShield` `HARD_REJECT`.
   - Rejects non-zero inactive feedback slots `num_joints..10` fail-closed (`INVALID_FEEDBACK`) and guarantees `BuildTrackedCommandN` emits `0.0` on `q[num_joints..10]` and `qd[num_joints..10]`.

## 2. Scope Fence
- **Files Allowed (5 files, diff `<= 800` lines):**
  1. `include/robotcore/trajectory/JointPtpN.hpp` (`< 95` lines)
  2. `src/trajectory/JointPtpN.cpp` (`<= 240` lines)
  3. `include/robotcore/rt/RtTrajectoryTrackerN.hpp` (`< 95` lines)
  4. `src/rt/RtTrajectoryTrackerN.cpp` (`<= 250` lines, `0` prohibited RT tokens)
  5. `tests/test_multiaxis_ptp_tracker.cpp` (`<= 230` lines, 4 `R3` groups: Unit, Property, Fuzz, Timing)
- **Scope OUT:** `0` edits to `JointPtp6.*`, `RtTrajectoryTracker.*`, `SafetyShield.*`, `RtCycle.*`, or sealed governance files; `0` file deletions.

## 3. Verification Criteria
1. TDD Red (`u3_tdd_red.log`) -> TDD Green (`u3_test_ptpn.log`).
2. Full worktree CTest `27/27` PASS (`u3_ctest.log`), worktree RT/safety token scan `0` violations, root `./scripts/gate_local.sh --strict` PASS (`u3_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
