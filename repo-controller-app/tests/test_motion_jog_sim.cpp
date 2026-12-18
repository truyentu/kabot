#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::jobs;
using robotcontroller::dataplane::SafetyEventRecord;
using robotcontroller::dataplane::SessionEventLogger;

std::atomic<uint64_t> g_u2_seq{1ULL};
std::string ValidFixturePath() {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").string();
}
std::filesystem::path MakeLogDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("u2_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_u2_seq.fetch_add(1ULL)));
}

TEST(MotionSimRunnerTest, ConfigLoadModePolicyAndControlledStopAtSpeed) {
    SimulatedFeedbackPort fb;
    SessionEventLogger logger(MakeLogDir("jog_ok"));
    ASSERT_EQ(logger.OpenSession({"u2_s1", "generic_6axis_e2", "torch", "op1", "", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);

    MotionSimRunner runner(fb, &logger, 500000000ULL);
    EXPECT_EQ(runner.State(), RunnerState::UNCONFIGURED);
    EXPECT_EQ(runner.StartJogJoint(0, 0.05), MotionStatus::UNCONFIGURED);
    EXPECT_EQ(runner.LoadRobotPackageFromFile("missing_fixture.yaml"), MotionStatus::INVALID_CONFIG);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_EQ(runner.Mode(), OperationMode::MANUAL_T1);
    EXPECT_EQ(runner.SetOperationMode(static_cast<OperationMode>(99)), MotionStatus::UNSUPPORTED_MODE);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T2), MotionStatus::OK);
    EXPECT_EQ(runner.StartJogJoint(0, 0.04, 0.25), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(runner.StartJogCartesian(5.0, 0.0, 0.0, 0.25), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(runner.StartHoming(0.25), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::EXT), MotionStatus::OK);
    EXPECT_FALSE(runner.IsModeMotionPermitted());
    EXPECT_EQ(runner.StartJogJoint(0, 0.04, 0.25), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    EXPECT_EQ(runner.StartJogJoint(0, 0.04, 0.50), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(runner.StartJogCartesian(5.0, 0.0, 0.0, 0.50), MotionStatus::MODE_FORBIDDEN);
    const auto q_before = runner.CurrentJointPositions();
    ASSERT_EQ(runner.StartJogJoint(0, 0.04, 0.25, "jog-j1"), MotionStatus::OK);
    EXPECT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::BUSY);
    EXPECT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::BUSY);
    while (runner.State() != RunnerState::IDLE) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    }
    const auto q_after_j1 = runner.CurrentJointPositions();
    EXPECT_NEAR(q_after_j1[0], q_before[0] + 0.04, 1e-9);
    robotcore::kinematics::FkTransform fk_start{}, fk_end{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
        runner.Package().kinematics, q_after_j1, runner.Package().safety.tcp_xyz_mm,
        runner.Package().safety.tcp_rpy_rad, fk_start));
    ASSERT_EQ(runner.StartJogCartesian(15.0, -10.0, 12.0, 0.25, "jog-cart"), MotionStatus::OK);
    while (runner.State() != RunnerState::IDLE) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    }
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
        runner.Package().kinematics, runner.CurrentJointPositions(),
        runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad, fk_end));
    EXPECT_NEAR(fk_end[3] - fk_start[3], 15.0, 1e-6);
    EXPECT_NEAR(fk_end[7] - fk_start[7], -10.0, 1e-6);
    EXPECT_NEAR(fk_end[11] - fk_start[11], 12.0, 1e-6);

    // T1 rejects trajectory exceeding T1 speed scale OR T1 acceleration cap (even with tampered scale).
    auto q_goal = runner.CurrentJointPositions();
    q_goal[0] += 0.20;
    robotcore::trajectory::JointPtp6Plan fast_plan{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(
                  runner.AutoLimits(), {runner.CurrentJointPositions(), q_goal, 0.99}, fast_plan),
              robotcore::trajectory::Ptp6PlanStatus::OK);
    EXPECT_EQ(runner.StartPlannedTrajectory(fast_plan, "fast-in-t1"), MotionStatus::MODE_FORBIDDEN);
    auto spoofed_t1 = fast_plan;
    spoofed_t1.plan_speed_scale = 0.20;
    EXPECT_EQ(runner.StartPlannedTrajectory(spoofed_t1, "acc-over-t1"), MotionStatus::MODE_FORBIDDEN);

    // AUTO rejects trajectory exceeding AutoLimits, forbids Jog, and preserves state on failed reload.
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    const auto q_saved = runner.CurrentJointPositions();
    EXPECT_EQ(runner.LoadRobotPackageFromFile("missing_fixture.yaml"), MotionStatus::INVALID_CONFIG);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_EQ(runner.Mode(), OperationMode::AUTO);
    EXPECT_EQ(runner.CurrentJointPositions(), q_saved);

    robotcore::trajectory::JointMotionLimits6 unthrottled_lim{};
    ASSERT_EQ(robotcore::trajectory::BuildJointMotionLimits6(
                  runner.Package().safety, runner.Package().motion.max_jerk_rad_s3, unthrottled_lim),
              robotcore::trajectory::LimitsStatus::OK);
    robotcore::trajectory::JointPtp6Plan over_auto{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(unthrottled_lim, {q_saved, q_goal, 0.99}, over_auto),
              robotcore::trajectory::Ptp6PlanStatus::OK);
    EXPECT_EQ(runner.StartPlannedTrajectory(over_auto, "over-auto"), MotionStatus::INVALID_ARGUMENT);

    // Run fast_plan up to full AUTO cruise speed (> 4x qdd_max * dt), then RequestHoldStop -> smooth decel!
    ASSERT_EQ(runner.StartPlannedTrajectory(fast_plan, "fast-in-auto"), MotionStatus::OK);
    for (int c = 0; c < 80; ++c) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), 0.020);
    ASSERT_EQ(runner.RequestHoldStop("manual_stop"), MotionStatus::OK);
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    ASSERT_EQ(runner.RunUntilSettled(5000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_NEAR(runner.CurrentJointVelocities()[0], 0.0, 1e-12);
    EXPECT_LT(runner.CurrentJointPositions()[0], q_goal[0] - 0.05);
}

TEST(MotionSimRunnerTest, DeadmanWatchdogDeceleratesAtSpeedAndRunUntilSettledNeverSpoofsKeepalive) {
    SimulatedFeedbackPort fb;
    SessionEventLogger logger(MakeLogDir("watchdog"));
    ASSERT_EQ(logger.OpenSession({"u2_s2", "generic_6axis_e2", "torch", "op1", "", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);

    MotionSimRunner runner(fb, &logger, 40000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(runner.StartJogJoint(-1, 0.1), MotionStatus::INVALID_ARGUMENT);
    EXPECT_EQ(runner.StartJogJoint(0, nan), MotionStatus::INVALID_ARGUMENT);
    EXPECT_EQ(runner.StartJogJoint(0, 10.0), MotionStatus::PLAN_FAILED);
    EXPECT_EQ(runner.StartJogCartesian(50000.0, 0.0, 0.0), MotionStatus::IK_FAILED);

    // 1) Step 41 cycles (> 40 ms watchdog) on J2 at T1 max scale -> velocity > 2.5x qdd_max*dt -> STOPPING_HOLD!
    const double q1_start = runner.CurrentJointPositions()[1];
    ASSERT_EQ(runner.StartJogJoint(1, 0.15, 0.25, "jog-deadman-step"), MotionStatus::OK);
    for (int i = 0; i < 40; ++i) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[1]), 0.010);
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    ASSERT_EQ(runner.RunUntilSettled(2000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_LT(runner.CurrentJointPositions()[1], q1_start + 0.02);

    // 2) Calling RunUntilSettled() directly after StartJogJoint must NOT spoof keepalive!
    const double q1_second = runner.CurrentJointPositions()[1];
    ASSERT_EQ(runner.StartJogJoint(1, 0.15, 0.25, "jog-deadman-auto"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(5000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_LT(runner.CurrentJointPositions()[1], q1_second + 0.02);
    EXPECT_NEAR(runner.CurrentJointVelocities()[1], 0.0, 1e-12);
}

TEST(MotionSimRunnerTest, HardwareEstopServoFaultAndStaleFeedbackLatchAndAudit) {
    SimulatedFeedbackPort fb;
    SessionEventLogger logger(MakeLogDir("estop"));
    ASSERT_EQ(logger.OpenSession({"u2_s3", "generic_6axis_e2", "torch", "op1", "", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);

    MotionSimRunner runner(fb, &logger, 500000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    ASSERT_EQ(runner.StartJogJoint(1, 0.05, 0.25, "corr-estop"), MotionStatus::OK);
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    fb.SetHardwareEstop(true);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    EXPECT_EQ(runner.LastViolationCode(), RT_V_ESTOP);
    EXPECT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::FAULT_LATCHED);
    fb.SetHardwareEstop(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    fb.SetHardwareServoFault(true);
    ASSERT_EQ(runner.StartJogJoint(0, 0.02, 0.20, "corr-fault"), MotionStatus::OK);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.LastViolationCode(), RT_V_SERVO_FAULT);
    fb.SetHardwareServoFault(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    fb.SetStaleFeedbackLagNs(runner.Package().safety.stale_feedback_ns + 100000ULL);
    ASSERT_EQ(runner.StartJogJoint(0, 0.02, 0.20, "corr-stale"), MotionStatus::OK);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.LastViolationCode(), RT_V_STALE_FEEDBACK);
    EXPECT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::FAULT_LATCHED);
    std::vector<SafetyEventRecord> crit_events;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(logger.CriticalSafetyLogPath(), crit_events),
              robotcontroller::dataplane::LogStatus::OK);
    ASSERT_EQ(crit_events.size(), 4u);
    EXPECT_EQ(crit_events[0].violation_code, RT_V_ESTOP);
    EXPECT_EQ(crit_events[0].correlation_id, "corr-estop");
    EXPECT_EQ(crit_events[1].violation_code, RT_V_SERVO_FAULT);
    EXPECT_EQ(crit_events[2].violation_code, RT_V_STALE_FEEDBACK);
    EXPECT_EQ(crit_events[2].correlation_id, "corr-stale");
    EXPECT_EQ(crit_events[2].action, "REJECT");
    EXPECT_EQ(crit_events[3].violation_code, RT_V_STALE_FEEDBACK);
    EXPECT_EQ(crit_events[3].correlation_id, "fault_reset");
}

}  // namespace
