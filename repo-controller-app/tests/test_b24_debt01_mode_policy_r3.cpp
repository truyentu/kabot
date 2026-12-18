#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/exec/VlaServoStreamEngine.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/jobs/OperationModePolicy.hpp"
#include "robotcontroller/planning/RtcpWeldPlanner.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <robotcore/trajectory/JointPtp6.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::exec;
using namespace robotcontroller::jobs;
using namespace robotcontroller::welding;

std::string ValidFixturePath() {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").string();
}
std::string SeamOffsetFixturePath() {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_cobot_7r.yaml").string();
}

WeldRecipe MakeValidRecipe() {
    WeldRecipe r{};
    r.recipe_id = "b24_mig_er70s6";
    r.wire_feed_mm_min = 6000.0;
    r.voltage_v = 21.0;
    r.current_a = 180.0;
    r.travel_speed_mm_s = 12.0;
    r.crater_wire_feed_mm_min = 4000.0;
    r.crater_voltage_v = 18.0;
    r.preflow_ns = 3000000ULL;
    r.ignition_timeout_ns = 15000000ULL;
    r.crater_fill_ns = 4000000ULL;
    r.postflow_ns = 5000000ULL;
    r.stale_feedback_ns = 6000000ULL;
    return r;
}

WaypointJob MakeTwoSegJob(const MotionSimRunner& runner, double speed_scale = 0.80) {
    WaypointJob job{};
    job.job_id = "b24_mode_job";
    job.robot_name = runner.Package().kinematics.name;
    job.tcp_id = "welding_torch";
    job.frame_id = "base";
    auto q1 = runner.CurrentJointPositions();
    auto q2 = q1;
    q1[0] += 0.14;
    q2[0] += 0.04;
    job.waypoints.push_back({WaypointKind::JOINT, q1, {}, {1.0, 0.0, 0.0, 0.0}, speed_scale});
    job.waypoints.push_back({WaypointKind::JOINT, q2, {}, {1.0, 0.0, 0.0, 0.0}, speed_scale});
    return job;
}

SourceSpanPod MakeSpan(uint32_t line_no, const char* id) {
    SourceSpanPod sp{};
    sp.module_id = 0u;
    sp.line_no = line_no;
    sp.dialect = SourceDialect::KRL_SRC;
    for (std::size_t i = 0; i + 1u < sizeof(sp.node_id) && id[i] != '\0'; ++i) sp.node_id[i] = id[i];
    return sp;
}

BurstProgramIr MakeWeldBurstProgram(const MotionSimRunner& runner, bool include_arc, double vel_scale = 0.65) {
    BurstProgramIr ir{};
    ir.schema_version = "burst-ir/1.0";
    ir.program_id = include_arc ? "b24_weld_burst" : "b24_move_burst";
    ir.module_table = {"MAIN"};

    auto q_start = runner.CurrentAllJointPositions();
    auto q_end = q_start;
    q_end[0] += 0.10;

    if (include_arc) {
        IrBlock b_on{};
        b_on.kind = IrBlockKind::WELD_BARRIER;
        b_on.span = MakeSpan(10u, "arc_on");
        b_on.weld.op = WeldBarrierOpKind::ARC_START;
        b_on.weld.has_inline_recipe = true;
        b_on.weld.inline_recipe = MakeValidRecipe();
        ir.blocks.push_back(b_on);
    }

    IrBlock b_mv{};
    b_mv.kind = IrBlockKind::MOTION_BURST;
    b_mv.span = MakeSpan(20u, "move_1");
    MotionSegmentIr seg{};
    seg.kind = MotionPrimitiveKind::PTP;
    seg.space = TargetSpaceKind::JOINT_RAD;
    seg.target_q_rad = q_end;
    seg.vel_scale = vel_scale;
    seg.span = b_mv.span;
    b_mv.motion_segments.push_back(seg);
    ir.blocks.push_back(b_mv);

    if (include_arc) {
        IrBlock b_off{};
        b_off.kind = IrBlockKind::WELD_BARRIER;
        b_off.span = MakeSpan(30u, "arc_off");
        b_off.weld.op = WeldBarrierOpKind::ARC_END;
        ir.blocks.push_back(b_off);
    }
    return ir;
}

// ============================================================================
// GROUP 1: UNIT TESTS (1A MANUAL_T2, 2A EXT, 3A VLA, Interlocks & Transitions)
// ============================================================================

TEST(B24Debt01ModePolicyR3Test, Unit_ModeTransitionsInterlockDefaultsAndNoAutoRestart) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 30000000ULL);
    EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::UNCONFIGURED);
    EXPECT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::UNCONFIGURED);
    runner.SetDeadmanHeld(true);
    runner.SetAutExtMotionPermitted(true);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);

    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    EXPECT_EQ(runner.Mode(), OperationMode::MANUAL_T1);
    EXPECT_TRUE(runner.Interlocks().user_saf_closed);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_TRUE(runner.IsModeMotionPermitted());

    // Cannot arm T2 deadman or EXT permission while in MANUAL_T1.
    runner.SetDeadmanHeld(true);
    runner.SetAutExtMotionPermitted(true);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);

    // Out-of-range enum is rejected fail-closed.
    EXPECT_EQ(runner.SetOperationMode(static_cast<OperationMode>(4)), MotionStatus::UNSUPPORTED_MODE);
    EXPECT_EQ(runner.SetOperationMode(static_cast<OperationMode>(255)), MotionStatus::UNSUPPORTED_MODE);

    // T1 -> T2: deadman starts false, only arms when user_saf_closed == true.
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::OK);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    EXPECT_EQ(runner.RefreshJogKeepalive(), MotionStatus::MODE_FORBIDDEN);
    runner.SetDeadmanHeld(true);
    EXPECT_TRUE(runner.Interlocks().deadman_held);
    EXPECT_TRUE(runner.IsModeMotionPermitted());
    EXPECT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);

    // ISO 13849-1 no-auto-restart: opening user_saf drops deadman; re-closing does NOT resurrect deadman.
    runner.SetUserSafClosed(false);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    runner.SetDeadmanHeld(true);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    runner.SetUserSafClosed(true);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.IsModeMotionPermitted());

    // T2 -> EXT: aut_ext starts false; arms only in EXT with user_saf_closed; user_saf open latches off.
    ASSERT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    runner.SetAutExtMotionPermitted(true);
    EXPECT_TRUE(runner.IsModeMotionPermitted());
    runner.SetUserSafClosed(false);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    runner.SetUserSafClosed(true);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_FALSE(runner.IsModeMotionPermitted());

    // Switching out of EXT clears aut_ext permission; switching back to EXT starts fail-closed.
    runner.SetAutExtMotionPermitted(true);
    EXPECT_TRUE(runner.IsModeMotionPermitted());
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_TRUE(runner.IsModeMotionPermitted());
    runner.SetUserSafClosed(false);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    runner.SetUserSafClosed(true);

    // E-stop fault immediately clears interlock permissions and blocks mode change.
    ASSERT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    runner.SetAutExtMotionPermitted(true);
    fb.SetHardwareEstop(true);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::FAULT_LATCHED);
    fb.SetHardwareEstop(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);
}

TEST(B24Debt01ModePolicyR3Test, Unit_Decision1A_ManualT2DryRunDeadmanWatchdogAndForbids) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 15000000ULL);  // 15 ms watchdog
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    JobManager jobs(runner);
    ASSERT_EQ(jobs.SetActiveToolSnapshot(
                  {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}),
              JobStatus::OK);

    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::OK);

    // 1A forbids manual jog, homing, teach, BSTEP, manual DO, live arc.
    EXPECT_EQ(runner.StartJogJoint(0, 0.04, 0.25), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(runner.StartJogCartesian(5.0, 0.0, 0.0, 0.25), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(runner.StartHoming(0.25), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(jobs.RecordCurrentWaypoint(WaypointKind::JOINT, 0.25), JobStatus::MODE_FORBIDDEN);

    SimulatedWeldProcessPort wport;
    wport.SetIgnitionDelayNs(2000000ULL);
    WeldProcessController wctrl(wport);
    ASSERT_EQ(wctrl.ConfigureRecipe(MakeValidRecipe(), runner.Package().safety), WeldStatus::OK);
    EXPECT_EQ(wctrl.RequestArcStart(10000000ULL, {OperationMode::MANUAL_T2, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false}),
              WeldStatus::MODE_FORBIDDEN);
    ASSERT_EQ(wctrl.RequestArcStart(10000000ULL, {OperationMode::MANUAL_T2, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, true}),
              WeldStatus::OK);
    ASSERT_EQ(wctrl.StepCycle(14000000ULL, {OperationMode::MANUAL_T2, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, true}),
              WeldStatus::OK);
    EXPECT_FALSE(wctrl.LastCommand().arc_enable_cmd);
    EXPECT_FALSE(wport.ReadProcessFeedback(14000000ULL).arc_established);
    ASSERT_EQ(wctrl.RequestArcStop(15000000ULL), WeldStatus::OK);

    // Preflight at 80% programmed speed (> T1 25% cap) succeeds in T2.
    const auto job = MakeTwoSegJob(runner, 0.80);
    ASSERT_EQ(jobs.LoadAndPreflightJob(job, "t2-pf"), JobStatus::OK);
    // StartJob without dry-run flag or without deadman MUST fail-closed.
    EXPECT_EQ(jobs.StartJob(false, "t2-no-dry"), JobStatus::MODE_FORBIDDEN);
    EXPECT_EQ(jobs.StartJob(true, "t2-no-dm"), JobStatus::MODE_FORBIDDEN);
    runner.SetDeadmanHeld(true);
    EXPECT_EQ(jobs.StartJob(false, "t2-dm-no-dry"), JobStatus::MODE_FORBIDDEN);
    ASSERT_EQ(jobs.StartJob(true, "t2-run"), JobStatus::OK);
    EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::BUSY);

    // Step until cruising above T1 speed cap (derived from AutoLimits, never hardcoded), then release deadman -> multi-tick STOP 2.
    const double cruise_v = 0.65 * runner.AutoLimits().qd_max_rad_s[0];
    for (int i = 0; i < 400 && std::fabs(runner.CurrentJointVelocities()[0]) < cruise_v; ++i) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    }
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), cruise_v);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), runner.T1Limits().qd_max_rad_s[0]);
    EXPECT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);
    runner.SetDeadmanHeld(false);
    ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    ASSERT_EQ(jobs.RunJobUntilHalted(5000ULL), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::ABORTED);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);

    // Low-speed 1-tick interlock drop also transitions cleanly to ABORTED (never FAULTED or COMPLETED).
    ASSERT_EQ(jobs.LoadAndPreflightJob(MakeTwoSegJob(runner, 0.80), "t2-low-pf"), JobStatus::OK);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(jobs.StartJob(true, "t2-low-run"), JobStatus::OK);
    ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    runner.SetDeadmanHeld(false);
    ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    ASSERT_EQ(jobs.RunJobUntilHalted(5000ULL), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::ABORTED);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);

    // Watchdog timeout without keepalive at cruise speed in T2 triggers STOP 2 and latches deadman off.
    ASSERT_EQ(jobs.LoadAndPreflightJob(MakeTwoSegJob(runner, 0.80), "t2-wd-pf"), JobStatus::OK);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(jobs.StartJob(true, "t2-wd-run"), JobStatus::OK);
    for (int i = 0; i < 400 && std::fabs(runner.CurrentJointVelocities()[0]) < cruise_v; ++i) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    }
    bool entered_stop2 = false;
    for (int i = 0; i < 30; ++i) {
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        if (runner.State() == RunnerState::STOPPING_HOLD) { entered_stop2 = true; break; }
    }
    EXPECT_TRUE(entered_stop2);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    ASSERT_EQ(jobs.RunJobUntilHalted(5000ULL), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::ABORTED);

    // Pause -> drop deadman -> ResumeJob forbidden; re-hold deadman -> completes!
    ASSERT_EQ(jobs.LoadAndPreflightJob(MakeTwoSegJob(runner, 0.80), "t2-pr-pf"), JobStatus::OK);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(jobs.StartJob(true, "t2-pr-run"), JobStatus::OK);
    for (int i = 0; i < 15; ++i) { ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK); ASSERT_EQ(jobs.StepJob(), JobStatus::OK); }
    ASSERT_EQ(jobs.PauseJob("t2-pause"), JobStatus::OK);
    while (jobs.State() == JobState::PAUSING) { ASSERT_EQ(jobs.StepJob(), JobStatus::OK); }
    EXPECT_EQ(jobs.State(), JobState::PAUSED);
    runner.SetDeadmanHeld(false);
    EXPECT_EQ(jobs.ResumeJob("t2-res-nodm"), JobStatus::MODE_FORBIDDEN);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(jobs.ResumeJob("t2-res-ok"), JobStatus::OK);
    while (jobs.State() == JobState::RUNNING) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    }
    EXPECT_EQ(jobs.State(), JobState::COMPLETED);

    // HybridBurstOrchestrator in MANUAL_T2: BSTEP/DO/live-program forbidden; dry-run program runs & mid-run dry_run=false faults closed.
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    EXPECT_EQ(orch.SetStepMode(StepExecMode::BSTEP), OrchestratorStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.StepBackwardHoldLease(50000000ULL, 50.0), BstepStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.SetDigitalOutputSafe(1u, true), OrchestratorStatus::MODE_FORBIDDEN);
    ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldBurstProgram(runner, true), true), OrchestratorStatus::OK);
    runner.SetDeadmanHeld(true);
    orch.SetDryRun(false);
    EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MODE_FORBIDDEN);
    orch.SetDryRun(true);
    runner.SetDeadmanHeld(false);
    EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MODE_FORBIDDEN);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    for (int i = 0; i < 5; ++i) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    }
    // Adversarially disabling dry_run mid-burst in MANUAL_T2 MUST fault closed immediately with 0 arc!
    orch.SetDryRun(false);
    EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
}

TEST(B24Debt01ModePolicyR3Test, Unit_Decision2A_ExtFailClosedAndLiveWeldProduction) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 50000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    JobManager jobs(runner);
    ASSERT_EQ(jobs.SetActiveToolSnapshot(
                  {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}),
              JobStatus::OK);

    ASSERT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    EXPECT_FALSE(runner.IsModeMotionPermitted());

    // Direct motion APIs and Job/Burst start MUST fail-closed before AUT_EXT permission.
    auto q_goal = runner.CurrentJointPositions();
    q_goal[0] += 0.08;
    robotcore::trajectory::JointPtp6Plan plan6{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(runner.AutoLimits(), {runner.CurrentJointPositions(), q_goal, 0.70}, plan6),
              robotcore::trajectory::Ptp6PlanStatus::OK);
    EXPECT_EQ(runner.StartPlannedTrajectory(plan6, "ext-unarmed"), MotionStatus::MODE_FORBIDDEN);

    auto q_goal11 = runner.CurrentAllJointPositions();
    q_goal11[0] += 0.08;
    robotcore::trajectory::JointPtpNPlan plan_n{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtpN(runner.AutoLimitsN(), {runner.CurrentAllJointPositions(), q_goal11, 0.70, 6, {}}, plan_n),
              robotcore::trajectory::PtpNPlanStatus::OK);
    EXPECT_EQ(runner.StartPlannedMultiAxisTrajectory(plan_n, "ext-unarmed-n"), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(jobs.RecordCurrentWaypoint(WaypointKind::JOINT, 0.25), JobStatus::MODE_FORBIDDEN);

    ASSERT_EQ(jobs.LoadAndPreflightJob(MakeTwoSegJob(runner, 0.75), "ext-pf"), JobStatus::OK);
    EXPECT_EQ(jobs.StartJob(false, "ext-unarmed-job"), JobStatus::MODE_FORBIDDEN);
    EXPECT_EQ(jobs.StartJob(true, "ext-unarmed-job-dry"), JobStatus::MODE_FORBIDDEN);

    // Arm AUT_EXT permission -> live production job + live welding work cleanly.
    runner.SetAutExtMotionPermitted(true);
    EXPECT_TRUE(runner.IsModeMotionPermitted());

    SimulatedWeldProcessPort wport;
    wport.SetIgnitionDelayNs(2000000ULL);
    WeldProcessController wctrl(wport);
    ASSERT_EQ(wctrl.ConfigureRecipe(MakeValidRecipe(), runner.Package().safety), WeldStatus::OK);

    ASSERT_EQ(jobs.StartJob(false, "ext-live-job"), JobStatus::OK);
    ASSERT_EQ(wctrl.RequestArcStart(runner.CurrentTimeNs(), {OperationMode::EXT, runner.State(), 1.0, false, false, false}),
              WeldStatus::OK);
    const double ext_cruise_v = 0.60 * runner.AutoLimits().qd_max_rad_s[0];
    for (int i = 0; i < 400 && (wctrl.State() != WeldState::ARC_ACTIVE || std::fabs(runner.CurrentJointVelocities()[0]) < ext_cruise_v); ++i) {
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        ASSERT_EQ(wctrl.StepCycle(runner.CurrentTimeNs(), {OperationMode::EXT, runner.State(), 1.0, false, false, false}),
                  WeldStatus::OK);
    }
    EXPECT_EQ(wctrl.State(), WeldState::ARC_ACTIVE);
    EXPECT_TRUE(wctrl.LastCommand().arc_enable_cmd);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), ext_cruise_v);

    // Dropping AUT_EXT permission mid-weld -> STOP 2 immediately & WeldProcessController cuts arc via FEED_HOLD_ABORT!
    runner.SetAutExtMotionPermitted(false);
    ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    EXPECT_EQ(wctrl.StepCycle(runner.CurrentTimeNs(), {OperationMode::EXT, runner.State(), 1.0, false, false, false}),
              WeldStatus::FAULT_LATCHED);
    EXPECT_EQ(wctrl.LastFaultCode(), WeldFaultCode::FEED_HOLD_ABORT);
    EXPECT_FALSE(wctrl.LastCommand().arc_enable_cmd);
    ASSERT_EQ(jobs.RunJobUntilHalted(5000ULL), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::ABORTED);
    ASSERT_EQ(wctrl.ClearFaultWhenSafe(runner.CurrentTimeNs() + 1000000ULL, {OperationMode::EXT, runner.State(), 1.0, false, false, false}),
              WeldStatus::OK);

    // HybridBurstOrchestrator live weld burst in EXT: blocked unarmed, succeeds armed, faults closed on user_saf open.
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    EXPECT_EQ(orch.SetStepMode(StepExecMode::BSTEP), OrchestratorStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.StepBackwardHoldLease(50000000ULL, 50.0), BstepStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.SetDigitalOutputSafe(1u, true), OrchestratorStatus::MODE_FORBIDDEN);
    ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldBurstProgram(runner, true), true), OrchestratorStatus::OK);
    orch.SetDryRun(false);
    EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MODE_FORBIDDEN);
    runner.SetAutExtMotionPermitted(true);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    for (int i = 0; i < 12 && !orch.Snapshot().arc_enable_cmd; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    EXPECT_TRUE(orch.Snapshot().arc_enable_cmd);
    ASSERT_EQ(orch.RunUntilBlockedOrDone(15000ULL), OrchestratorStatus::OK);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);

    // Mid-burst user_saf open in EXT cuts live arc immediately!
    ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldBurstProgram(runner, true), true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    for (int i = 0; i < 12; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    EXPECT_TRUE(orch.Snapshot().arc_enable_cmd);
    runner.SetUserSafClosed(false);
    EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    EXPECT_FALSE(runner.Interlocks().aut_ext_motion_permitted);
}

TEST(B24Debt01ModePolicyR3Test, Unit_Decision3A_VlaActiveStreamAutoOnly) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 50000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    VlaServoStreamEngine vla;

    // MANUAL_T1 -> MODE_FORBIDDEN
    EXPECT_EQ(runner.StartVlaStream(vla, "vla-t1"), MotionStatus::MODE_FORBIDDEN);

    // MANUAL_T2 (even with deadman + user_saf) -> MODE_FORBIDDEN
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::OK);
    runner.SetDeadmanHeld(true);
    EXPECT_EQ(runner.StartVlaStream(vla, "vla-t2"), MotionStatus::MODE_FORBIDDEN);

    // EXT (even with aut_ext + user_saf) -> MODE_FORBIDDEN (Decision 3A!)
    ASSERT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    runner.SetAutExtMotionPermitted(true);
    EXPECT_EQ(runner.StartVlaStream(vla, "vla-ext"), MotionStatus::MODE_FORBIDDEN);

    // AUTO with user_saf open -> MODE_FORBIDDEN
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    runner.SetUserSafClosed(false);
    EXPECT_EQ(runner.StartVlaStream(vla, "vla-auto-open"), MotionStatus::MODE_FORBIDDEN);

    // Armed ACTIVE_LEAF_SKILL VLA in AUTO: opening user_saf mid-stream triggers RequestStop2("interlock_lost") & DISARMED.
    runner.SetUserSafClosed(true);
    VlaStreamConfig vcfg{};
    vcfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
    vcfg.weld_arc_locked_off = true;
    ASSERT_TRUE(vla.Arm(runner.Package(), vcfg, runner.CurrentAllJointPositions()));
    ASSERT_EQ(runner.StartVlaStream(vla, "vla-auto-live"), MotionStatus::OK);
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);
    runner.SetUserSafClosed(false);
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_EQ(std::string(vla.Telemetry().last_stop_reason), "interlock_lost");
    EXPECT_EQ(vla.WriterGate().Lane(), VlaExecutionLane::DISARMED);
    EXPECT_EQ(vla.Phase(), VlaStreamPhase::STANDSTILL);

    // < 1 ms user_saf bounce (false -> true before StepCycle) during active VLA MUST still trip STOP 2!
    runner.SetUserSafClosed(true);
    VlaServoStreamEngine vla2;
    ASSERT_TRUE(vla2.Arm(runner.Package(), vcfg, runner.CurrentAllJointPositions()));
    ASSERT_EQ(runner.StartVlaStream(vla2, "vla-bounce"), MotionStatus::OK);
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    runner.SetUserSafClosed(false);
    runner.SetUserSafClosed(true);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_EQ(std::string(vla2.Telemetry().last_stop_reason), "interlock_lost");
    EXPECT_EQ(vla2.WriterGate().Lane(), VlaExecutionLane::DISARMED);

    // Seam offset policy on seam-offset-enabled fixture (7R cobot, allow_seam_offset=true):
    // Allowed in AUTO & armed EXT; forbidden in T1, T2 (even with deadman), unarmed EXT, and user_saf open.
    SimulatedFeedbackPort fb7;
    MotionSimRunner r7(fb7, nullptr, 50000000ULL);
    ASSERT_EQ(r7.LoadRobotPackageFromFile(SeamOffsetFixturePath()), MotionStatus::OK);
    EXPECT_EQ(r7.SetActiveSeamOffset(true, {0.5f, 0, 0, 0, 0, 0}), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(r7.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::OK);
    r7.SetDeadmanHeld(true);
    EXPECT_EQ(r7.SetActiveSeamOffset(true, {0.5f, 0, 0, 0, 0, 0}), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(r7.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    EXPECT_EQ(r7.SetActiveSeamOffset(true, {0.5f, 0, 0, 0, 0, 0}), MotionStatus::MODE_FORBIDDEN);
    r7.SetAutExtMotionPermitted(true);
    EXPECT_EQ(r7.SetActiveSeamOffset(true, {0.5f, 0, 0, 0, 0, 0}), MotionStatus::OK);
    r7.ClearActiveSeamOffset();
    ASSERT_EQ(r7.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    r7.SetUserSafClosed(false);
    EXPECT_EQ(r7.SetActiveSeamOffset(true, {0.5f, 0, 0, 0, 0, 0}), MotionStatus::MODE_FORBIDDEN);
    r7.SetUserSafClosed(true);
    EXPECT_EQ(r7.SetActiveSeamOffset(true, {0.5f, 0, 0, 0, 0, 0}), MotionStatus::OK);
}

TEST(B24Debt01ModePolicyR3Test, Unit_ReviewRegressions_WatchdogMultiSegWaitIoBounceAndDirectGuards) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 15000000ULL);  // 15 ms watchdog
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    JobManager jobs(runner);
    ASSERT_EQ(jobs.SetActiveToolSnapshot(
                  {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}),
              JobStatus::OK);

    // 1. BLOCKER-1a: SetDeadmanHeld(true) expires while IDLE if StepCycle advances > watchdog (no Start* spoofing!).
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::OK);
    runner.SetDeadmanHeld(true);
    for (int i = 0; i < 20; ++i) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    EXPECT_FALSE(runner.Interlocks().deadman_held);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    EXPECT_EQ(runner.RefreshJogKeepalive(), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(jobs.LoadAndPreflightJob(MakeTwoSegJob(runner, 0.80), "idle-exp"), JobStatus::OK);
    EXPECT_EQ(jobs.StartJob(true, "idle-exp-start"), JobStatus::MODE_FORBIDDEN);

    // 2. BLOCKER-1b: Short multi-segment job in MANUAL_T2 MUST NOT silently refresh watchdog across segment boundaries.
    WaypointJob multi_short{};
    multi_short.job_id = "t2_multi_short";
    multi_short.robot_name = runner.Package().kinematics.name;
    multi_short.tcp_id = "welding_torch";
    multi_short.frame_id = "base";
    auto qs = runner.CurrentJointPositions();
    for (int s = 1; s <= 6; ++s) {
        auto qn = qs;
        qn[0] += ((s & 1) ? 0.0001 : 0.0);
        multi_short.waypoints.push_back({WaypointKind::JOINT, qn, {}, {1.0, 0.0, 0.0, 0.0}, 0.80});
    }
    ASSERT_EQ(jobs.LoadAndPreflightJob(multi_short, "ms-pf"), JobStatus::OK);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(jobs.StartJob(true, "ms-run"), JobStatus::OK);
    ASSERT_EQ(jobs.RunJobUntilHalted(5000ULL), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::ABORTED);
    EXPECT_FALSE(runner.Interlocks().deadman_held);

    // 3. BLOCKER-1c & BLOCKER-2: Burst T2 WAITING_IO expiry + low-speed 1-tick burst watchdog MUST FaultClosed & NOT set trailing $OUT!
    SimulatedWeldProcessPort wport;
    wport.SetIgnitionDelayNs(2000000ULL);
    WeldProcessController wctrl(wport);
    ASSERT_EQ(wctrl.ConfigureRecipe(MakeValidRecipe(), runner.Package().safety), WeldStatus::OK);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    auto make_t2_guard_prog = [&](bool with_wait) {
        BurstProgramIr ir{};
        ir.schema_version = "burst-ir/1.0";
        ir.program_id = with_wait ? "t2_wait_out" : "t2_burst_out";
        ir.module_table = {"MAIN"};
        if (with_wait) {
            IrBlock bw{};
            bw.kind = IrBlockKind::IO_SYNC_BARRIER;
            bw.span = MakeSpan(5u, "wait_50ms");
            bw.io_sync.op = IoSyncOpKind::WAIT_SEC;
            bw.io_sync.wait_sec = 0.05;
            ir.blocks.push_back(bw);
        }
        auto mv = MakeWeldBurstProgram(runner, false, 0.50);
        ir.blocks.push_back(mv.blocks.front());
        IrBlock bo{};
        bo.kind = IrBlockKind::IO_SYNC_BARRIER;
        bo.span = MakeSpan(40u, "set_out2");
        bo.io_sync.op = IoSyncOpKind::SET_OUT;
        bo.io_sync.pin = 2u;
        bo.io_sync.val = true;
        ir.blocks.push_back(bo);
        return ir;
    };
    // 3a. WAITING_IO expiry in T2 (0 keepalive during 50 ms wait > 15 ms watchdog) -> FaultClosed, $OUT[2] stays 0.
    ASSERT_EQ(orch.LoadAndSelectProgram(make_t2_guard_prog(true), true), OrchestratorStatus::OK);
    orch.SetDryRun(true);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);
    EXPECT_EQ(orch.RunUntilBlockedOrDone(100ULL), OrchestratorStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
    EXPECT_EQ(orch.DigitalOutMask64() & (1ULL << 1u), 0ULL);

    // 3b. Low-speed 1-tick settle on T2 burst watchdog expiry -> FaultClosed (NEVER COMPLETED!), $OUT[2] stays 0.
    ASSERT_EQ(runner.SetSpeedOverride(0.05), MotionStatus::OK);
    ASSERT_EQ(orch.LoadAndSelectProgram(make_t2_guard_prog(false), true), OrchestratorStatus::OK);
    orch.SetDryRun(true);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    EXPECT_EQ(orch.RunUntilBlockedOrDone(100ULL), OrchestratorStatus::MODE_FORBIDDEN);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
    EXPECT_EQ(orch.DigitalOutMask64() & (1ULL << 1u), 0ULL);
    ASSERT_EQ(runner.SetSpeedOverride(1.0), MotionStatus::OK);

    // 4. IpcPauseJob -> drop interlock -> IpcResumeJob MUST return MODE_FORBIDDEN in both T2 and EXT!
    ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldBurstProgram(runner, false, 0.50), true), OrchestratorStatus::OK);
    orch.SetDryRun(true);
    runner.SetDeadmanHeld(true);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
    while (orch.Snapshot().state != OrchestratorState::PAUSED) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    }
    runner.SetDeadmanHeld(false);
    EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::MODE_FORBIDDEN);
    orch.ResetProgram();

    ASSERT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    runner.SetAutExtMotionPermitted(true);
    ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldBurstProgram(runner, false, 0.50), true), OrchestratorStatus::OK);
    orch.SetDryRun(false);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
    while (orch.Snapshot().state != OrchestratorState::PAUSED) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    runner.SetAutExtMotionPermitted(false);
    EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::MODE_FORBIDDEN);
    orch.ResetProgram();

    // 5. MAJOR-1: < 1 ms bounce (false -> true before StepJob) MUST still trip STOP 2 in AUTO, T2, and EXT!
    for (OperationMode bm : {OperationMode::AUTO, OperationMode::MANUAL_T2, OperationMode::EXT}) {
        ASSERT_EQ(runner.SetOperationMode(bm), MotionStatus::OK);
        runner.SetUserSafClosed(true);
        if (bm == OperationMode::MANUAL_T2) runner.SetDeadmanHeld(true);
        if (bm == OperationMode::EXT) runner.SetAutExtMotionPermitted(true);
        ASSERT_EQ(jobs.LoadAndPreflightJob(MakeTwoSegJob(runner, 0.70), "bounce-pf"), JobStatus::OK);
        ASSERT_EQ(jobs.StartJob(bm == OperationMode::MANUAL_T2, "bounce-run"), JobStatus::OK);
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        if (bm == OperationMode::AUTO) { runner.SetUserSafClosed(false); runner.SetUserSafClosed(true); }
        else if (bm == OperationMode::MANUAL_T2) { runner.SetDeadmanHeld(false); runner.SetDeadmanHeld(true); }
        else { runner.SetAutExtMotionPermitted(false); runner.SetAutExtMotionPermitted(true); }
        EXPECT_FALSE(runner.IsModeMotionPermitted());
        ASSERT_EQ(jobs.RunJobUntilHalted(5000ULL), JobStatus::OK);
        EXPECT_EQ(jobs.State(), JobState::ABORTED);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
    }

    // 6. Direct fail-closed guards: StartDiscreteTrajectory, StartMultiAxisDiscreteTrajectory, StartBurstStepTracking.
    ASSERT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    DiscreteStepTrajectory dtraj{};
    dtraj.valid = true;
    dtraj.cycle_ns = runner.Package().safety.cycle_ns;
    dtraj.start_q = runner.CurrentJointPositions();
    dtraj.q_steps.push_back(dtraj.start_q);
    EXPECT_EQ(runner.StartDiscreteTrajectory(dtraj, "ext-disc-unarmed"), MotionStatus::MODE_FORBIDDEN);
    robotcontroller::planning::MultiAxisStepTrajectory mtraj{};
    mtraj.valid = true;
    mtraj.num_joints = runner.Package().safety.num_joints;
    mtraj.cycle_ns = runner.Package().safety.cycle_ns;
    mtraj.start_q = runner.CurrentAllJointPositions();
    mtraj.q_steps.push_back(mtraj.start_q);
    EXPECT_EQ(runner.StartMultiAxisDiscreteTrajectory(mtraj, "ext-mdisc-unarmed"), MotionStatus::MODE_FORBIDDEN);
    BurstStepTrackerN btrk;
    ASSERT_EQ(btrk.Init(runner.Package().safety, runner.CurrentAllJointPositions(), true, 1.0), BurstTrackerStatus::OK);
    BurstTrajectorySamplePod smp{};
    for (int j = 0; j < 6; ++j) smp.q_rad[j] = runner.CurrentAllJointPositions()[static_cast<std::size_t>(j)];
    ASSERT_EQ(btrk.PushWindowSamples(&smp, 1u, true), BurstTrackerStatus::OK);
    EXPECT_EQ(runner.StartBurstStepTracking(btrk, "ext-burst-unarmed"), MotionStatus::MODE_FORBIDDEN);

    // 7. WeldProcessController mid-live-arc switch to MANUAL_T2 -> MODE_VIOLATION + arc off!
    uint64_t wnow = runner.CurrentTimeNs() + 1000000ULL;
    ASSERT_EQ(wctrl.ClearFaultWhenSafe(wnow, {OperationMode::AUTO, RunnerState::IDLE, 1.0, false, false, false}), WeldStatus::OK);
    ASSERT_EQ(wctrl.RequestArcStart(wnow, {OperationMode::EXT, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false}), WeldStatus::OK);
    wnow += 4000000ULL;
    ASSERT_EQ(wctrl.StepCycle(wnow, {OperationMode::EXT, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false}), WeldStatus::OK);
    wnow += 3000000ULL;
    ASSERT_EQ(wctrl.StepCycle(wnow, {OperationMode::EXT, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false}), WeldStatus::OK);
    EXPECT_EQ(wctrl.State(), WeldState::ARC_ACTIVE);
    wnow += 1000000ULL;
    EXPECT_EQ(wctrl.StepCycle(wnow, {OperationMode::MANUAL_T2, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false}), WeldStatus::FAULT_LATCHED);
    EXPECT_EQ(wctrl.LastFaultCode(), WeldFaultCode::MODE_VIOLATION);
    EXPECT_FALSE(wctrl.LastCommand().arc_enable_cmd);

    // 8. Defense-in-depth PublishWeldPort in MANUAL_T1: gas & arc stay false even if dry_run=false!
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldBurstProgram(runner, true, 0.20), true), OrchestratorStatus::OK);
    orch.SetDryRun(false);
    EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MODE_FORBIDDEN);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    EXPECT_FALSE(wport.ReadProcessFeedback(runner.CurrentTimeNs()).arc_established);
}

// ============================================================================
// GROUP 2: PROPERTY TESTS (Exhaustive 256 enum values x 8 interlock states)
// ============================================================================

TEST(B24Debt01ModePolicyR3Test, Property_Exhaustive256ModesAnd8InterlockStates) {
    for (int raw = 0; raw < 256; ++raw) {
        const auto m = static_cast<OperationMode>(raw);
        const bool known = (raw >= 0 && raw <= 3);
        EXPECT_EQ(IsKnownOperationMode(m), known);
        if (!known) {
            EXPECT_FALSE(IsManualMode(m));
            EXPECT_FALSE(IsAutoOrExtMode(m));
            EXPECT_FALSE(RequiresT1SpeedCap(m));
            EXPECT_FALSE(AllowsManualTeachOrJog(m));
            EXPECT_FALSE(AllowsBstep(m));
            EXPECT_FALSE(AllowsManualDigitalOutput(m));
            EXPECT_FALSE(AllowsProgramPreflight(m));
            EXPECT_FALSE(AllowsLiveWeldArc(m));
            EXPECT_FALSE(AllowsDryRunWeld(m));
            EXPECT_FALSE(RequiresUserSafClosed(m));
            EXPECT_FALSE(RequiresDeadmanHold(m));
            EXPECT_FALSE(RequiresAutExtPermission(m));
        } else {
            EXPECT_NE(IsManualMode(m), IsAutoOrExtMode(m));
            EXPECT_EQ(AllowsLiveWeldArc(m), IsAutoOrExtMode(m));
            EXPECT_EQ(AllowsManualTeachOrJog(m), m == OperationMode::MANUAL_T1);
            EXPECT_EQ(AllowsBstep(m), m == OperationMode::MANUAL_T1);
            EXPECT_EQ(AllowsManualDigitalOutput(m), m == OperationMode::MANUAL_T1);
        }
        for (int mask = 0; mask < 8; ++mask) {
            const CellInterlockState il{(mask & 1) != 0, (mask & 2) != 0, (mask & 4) != 0};
            const bool perm = IsModeMotionPermitted(m, il);
            const bool vla = AllowsVlaActiveStream(m, il);
            if (!known) {
                EXPECT_FALSE(perm);
                EXPECT_FALSE(vla);
                EXPECT_FALSE(AllowsJobStart(m, false, il));
                EXPECT_FALSE(AllowsJobStart(m, true, il));
                continue;
            }
            if (RequiresUserSafClosed(m) && !il.user_saf_closed) {
                EXPECT_FALSE(perm);
                EXPECT_FALSE(vla);
                EXPECT_FALSE(AllowsJobStart(m, true, il));
            }
            if (RequiresDeadmanHold(m) && !il.deadman_held) {
                EXPECT_FALSE(perm);
                EXPECT_FALSE(AllowsJobStart(m, true, il));
            }
            if (RequiresAutExtPermission(m) && !il.aut_ext_motion_permitted) {
                EXPECT_FALSE(perm);
                EXPECT_FALSE(AllowsJobStart(m, true, il));
            }
            if (IsManualMode(m)) {
                EXPECT_FALSE(AllowsJobStart(m, false, il));
                EXPECT_FALSE(AllowsLiveWeldArc(m));
                EXPECT_FALSE(vla);
            }
            EXPECT_EQ(vla, (m == OperationMode::AUTO && il.user_saf_closed));
        }
    }
}

// ============================================================================
// GROUP 3: FUZZ TEST (10,000 adversarial steps, 0 live-arc leak / 0 bad motion)
// ============================================================================

TEST(B24Debt01ModePolicyR3Test, Fuzz_TenThousandAdversarialModeAndInterlockTransitions) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 10000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    SimulatedWeldProcessPort wport;
    wport.SetIgnitionDelayNs(2000000ULL);
    WeldProcessController wctrl(wport);
    ASSERT_EQ(wctrl.ConfigureRecipe(MakeValidRecipe(), runner.Package().safety), WeldStatus::OK);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);

    std::mt19937 rng(20261210u);
    const std::array<OperationMode, 6> modes = {
        OperationMode::MANUAL_T1, OperationMode::AUTO, OperationMode::MANUAL_T2,
        OperationMode::EXT, static_cast<OperationMode>(7), static_cast<OperationMode>(200)};
    uint64_t t2_active_hits = 0, ext_live_arc_hits = 0, stop2_hits = 0;

    for (int step = 0; step < 10000; ++step) {
        const uint32_t op = rng() % 18u;
        if (op == 0u) {
            (void)runner.SetOperationMode(modes[rng() % modes.size()]);
        } else if (op == 1u) {
            runner.SetUserSafClosed((rng() & 1u) != 0u);
        } else if (op == 2u) {
            runner.SetDeadmanHeld((rng() & 1u) != 0u);
        } else if (op == 3u) {
            runner.SetAutExtMotionPermitted((rng() & 1u) != 0u);
        } else if (op == 4u) {
            (void)runner.StartJogJoint(0, 0.01, 0.20);
        } else if (op == 5u) {
            (void)runner.StartHoming(0.20);
        } else if (op == 6u) {
            (void)runner.RefreshJogKeepalive();
        } else if (op == 7u) {
            orch.SetDryRun((rng() & 1u) != 0u);
        } else if (op == 8u) {
            if (orch.Snapshot().state == OrchestratorState::IDLE || orch.Snapshot().state == OrchestratorState::COMPLETED ||
                orch.Snapshot().state == OrchestratorState::FAULTED) {
                (void)orch.LoadAndSelectProgram(MakeWeldBurstProgram(runner, true, 0.40), true);
            }
            (void)orch.StartProgram();
        } else if (op == 9u) {
            (void)orch.SetDigitalOutputSafe(1u, (rng() & 1u) != 0u);
        } else if (op == 10u) {
            (void)orch.StepBackwardHoldLease(20000000ULL, 50.0);
        } else if (op == 11u) {
            const bool dry = (rng() & 1u) != 0u;
            (void)wctrl.RequestArcStart(runner.CurrentTimeNs(), {runner.Mode(), runner.State(), 1.0, false, false, dry});
        } else if (op == 12u) {
            (void)runner.RequestHoldStop("fuzz_hold");
        } else {
            (void)orch.StepTick1ms();
            (void)runner.StepCycle();
            if (wctrl.State() != WeldState::IDLE && wctrl.State() != WeldState::FAULT_LATCHED) {
                (void)wctrl.StepCycle(runner.CurrentTimeNs(), {runner.Mode(), runner.State(), 1.0, false, false, wctrl.IsDryRunActive()});
            }
        }

        // Core safety invariants MUST hold after every single adversarial operation.
        const auto m = runner.Mode();
        const auto il = runner.Interlocks();
        ASSERT_TRUE(IsKnownOperationMode(m));
        if (!il.user_saf_closed) {
            ASSERT_FALSE(il.deadman_held);
            ASSERT_FALSE(il.aut_ext_motion_permitted);
        }
        if (m != OperationMode::MANUAL_T1) {
            ASSERT_NE(runner.State(), RunnerState::JOGGING);
            ASSERT_NE(runner.State(), RunnerState::HOMING);
        }
        if (m == OperationMode::MANUAL_T2 && runner.State() == RunnerState::TRAJECTORY_ACTIVE) ++t2_active_hits;
        if (m == OperationMode::EXT && (orch.Snapshot().arc_enable_cmd || wctrl.LastCommand().arc_enable_cmd)) ++ext_live_arc_hits;
        if (runner.State() == RunnerState::STOPPING_HOLD) ++stop2_hits;
        if (IsManualMode(m)) {
            ASSERT_FALSE(orch.Snapshot().arc_enable_cmd);
            ASSERT_FALSE(wctrl.LastCommand().arc_enable_cmd);
            ASSERT_FALSE(wport.ReadProcessFeedback(runner.CurrentTimeNs()).arc_established);
            if (wctrl.State() == WeldState::IGNITING || wctrl.State() == WeldState::ARC_ACTIVE) {
                ASSERT_TRUE(wctrl.IsDryRunActive());
            }
        }
        if (runner.State() == RunnerState::FAULT_LATCHED) {
            (void)runner.ResetFaultWhenHardwareSafe();
        }
        if (wctrl.State() == WeldState::FAULT_LATCHED && runner.State() == RunnerState::IDLE) {
            (void)wctrl.ClearFaultWhenSafe(runner.CurrentTimeNs() + 1000000ULL, {m, runner.State(), 1.0, false, false, false});
        }
    }
    EXPECT_GT(t2_active_hits, 0ULL);
    EXPECT_GT(ext_live_arc_hits, 0ULL);
    EXPECT_GT(stop2_hits, 0ULL);
}

// ============================================================================
// GROUP 4: TIMING BENCHMARK (Deterministic 0-heap policy evaluation budget)
// ============================================================================

TEST(B24Debt01ModePolicyR3Test, Timing_PolicyPredicatesUnderSafetyBudget) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 50000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::OK);
    runner.SetDeadmanHeld(true);

    constexpr int kBatches = 1000;
    constexpr int kPerBatch = 100;
    volatile uint8_t mode_tbl[8] = {0, 1, 2, 3, 4, 2, 3, 255};
    volatile uint8_t mask_tbl[8] = {0, 1, 3, 5, 7, 2, 4, 6};
    std::vector<double> per_call_us;
    per_call_us.reserve(kBatches);
    volatile uint32_t sink = 0;

    for (int b = 0; b < kBatches; ++b) {
        const auto t0 = std::chrono::steady_clock::now();
        uint32_t acc = 0;
        for (int i = 0; i < kPerBatch; ++i) {
            const auto m = static_cast<OperationMode>(mode_tbl[(b + i) & 7]);
            const uint8_t mk = mask_tbl[(b * 3 + i) & 7];
            const CellInterlockState il{(mk & 1u) != 0u, (mk & 2u) != 0u, (mk & 4u) != 0u};
            acc += static_cast<uint32_t>(IsModeMotionPermitted(m, il));
            acc += static_cast<uint32_t>(AllowsJobStart(m, (mk & 2u) != 0u, il));
            acc += static_cast<uint32_t>(AllowsLiveWeldArc(m));
            acc += static_cast<uint32_t>(AllowsVlaActiveStream(m, il));
            acc += static_cast<uint32_t>(AllowsManualTeachOrJog(m));
            acc += static_cast<uint32_t>(runner.IsModeMotionPermitted());
        }
        const auto t1 = std::chrono::steady_clock::now();
        sink ^= acc;
        const double batch_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
        per_call_us.push_back(batch_us / static_cast<double>(kPerBatch));
    }
    EXPECT_NE(sink, 0xFFFFFFFFu);
    std::sort(per_call_us.begin(), per_call_us.end());
    const double p50 = per_call_us[per_call_us.size() / 2u];
    const double p99 = per_call_us[(per_call_us.size() * 99u) / 100u];
    EXPECT_LT(p50, 1.0);
    EXPECT_LT(p99, 10.0);
}

}  // namespace
