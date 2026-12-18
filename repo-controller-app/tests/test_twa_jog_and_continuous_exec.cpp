#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/planning/WeldPathConfigPlanner.hpp"
#include <gtest/gtest.h>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;
using robotcore::kinematics::FkTransform;
using robotcore::trajectory::CartesianPose;

std::string FixtureYamlPath() {
    const auto p = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    return std::string(p.begin(), p.end());
}

CartesianPose FkPoseOf(const robotcore::config::RobotPackage& pkg, const std::array<double, 6>& q) {
    FkTransform tf{};
    EXPECT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, tf));
    const double tr = tf[0] + tf[5] + tf[10];
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) { const double s = 0.5 / std::sqrt(tr + 1.0); qw = 0.25 / s; qx = (tf[9] - tf[6]) * s; qy = (tf[2] - tf[8]) * s; qz = (tf[4] - tf[1]) * s; }
    else if (tf[0] > tf[5] && tf[0] > tf[10]) { const double s = 2.0 * std::sqrt(1.0 + tf[0] - tf[5] - tf[10]); qw = (tf[9] - tf[6]) / s; qx = 0.25 * s; qy = (tf[1] + tf[4]) / s; qz = (tf[2] + tf[8]) / s; }
    else if (tf[5] > tf[10]) { const double s = 2.0 * std::sqrt(1.0 + tf[5] - tf[0] - tf[10]); qw = (tf[2] - tf[8]) / s; qx = (tf[1] + tf[4]) / s; qy = 0.25 * s; qz = (tf[6] + tf[9]) / s; }
    else { const double s = 2.0 * std::sqrt(1.0 + tf[10] - tf[0] - tf[5]); qw = (tf[4] - tf[1]) / s; qx = (tf[2] + tf[8]) / s; qy = (tf[6] + tf[9]) / s; qz = 0.25 * s; }
    const double n = std::hypot(std::hypot(qw, qx), std::hypot(qy, qz));
    return {{tf[3], tf[7], tf[11]}, {qw / n, qx / n, qy / n, qz / n}};
}

TEST(TwaJogAndContinuousExecR3, Unit_TwaCartesianJogNearSingularityRepeatedPauseResumeAndHighAccelCone) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr, 500000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixtureYamlPath()), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);

    const auto q_home = runner.CurrentJointPositions();
    ASSERT_EQ(runner.StartJogJoint(4, 0.008726646 - q_home[4], 0.25, "to-j5-05deg"), MotionStatus::OK);
    while (runner.State() != RunnerState::IDLE) { (void)runner.RefreshJogKeepalive(); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
    const auto q_sing_start = runner.CurrentJointPositions();
    const auto fk_s = FkPoseOf(runner.Package(), q_sing_start);

    ASSERT_EQ(runner.StartJogCartesian(14.0, -9.0, 8.0, 0.20, "twa-sing-jog"), MotionStatus::OK);
    EXPECT_GT(runner.LastJogDiagnostics().max_ps_index, 3.5);
    EXPECT_GT(runner.LastJogDiagnostics().singularity_steps, 0u);
    EXPECT_GT(runner.LastJogDiagnostics().dls_steps, 0u);
    const double dt_s = static_cast<double>(runner.Package().safety.cycle_ns) * 1.0e-9;
    auto prev_q = q_sing_start; auto prev_pose = fk_s;
    while (runner.State() != RunnerState::IDLE) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        const auto cur_q = runner.CurrentJointPositions();
        EXPECT_LT(std::fabs(cur_q[3] - prev_q[3]), 0.05);
        EXPECT_LT(std::fabs(cur_q[5] - prev_q[5]), 0.05);
        const auto cur_pose = FkPoseOf(runner.Package(), cur_q);
        EXPECT_LE(std::hypot(cur_pose.xyz_mm[0] - prev_pose.xyz_mm[0], std::hypot(cur_pose.xyz_mm[1] - prev_pose.xyz_mm[1], cur_pose.xyz_mm[2] - prev_pose.xyz_mm[2])) / dt_s, 250.0 + 1e-4);
        prev_q = cur_q; prev_pose = cur_pose;
    }
    const auto fk_e = FkPoseOf(runner.Package(), runner.CurrentJointPositions());
    EXPECT_LT(std::fabs(runner.CurrentJointPositions()[3] - q_sing_start[3]), 0.15);
    EXPECT_LT(std::fabs(runner.CurrentJointPositions()[5] - q_sing_start[5]), 0.15);
    EXPECT_NEAR(fk_e.xyz_mm[0] - fk_s.xyz_mm[0], 14.0, 1e-4);
    EXPECT_NEAR(fk_e.xyz_mm[1] - fk_s.xyz_mm[1], -9.0, 1e-4);
    EXPECT_NEAR(fk_e.xyz_mm[2] - fk_s.xyz_mm[2], 8.0, 1e-4);

    // High-acceleration +0.90*qdd_max -> -0.90*qdd_max sign reversal on J6 at override=0.95 (MAJOR-3 regression!)
    DiscreteStepTrajectory hi_acc{}; hi_acc.start_q = q_home; hi_acc.cycle_ns = runner.Package().safety.cycle_ns; hi_acc.valid = true;
    double q6 = q_home[5], v6 = 0.0; const double a6 = 0.90 * runner.Package().safety.qdd_max[5];
    for (int s = 0; s < 800; ++s) {
        const double acc = (s < 200 || s >= 600) ? a6 : -a6;
        v6 += ((s < 400) ? ((s < 200) ? a6 : -a6) : 0.0) * dt_s;
        (void)acc; q6 += v6 * dt_s;
        auto qs = q_home; qs[5] = q6; std::array<double, 6> vs{}; vs[5] = v6;
        hi_acc.q_steps.push_back(qs); hi_acc.qd_steps.push_back(vs);
    }
    ContinuousMotionExecutor hex{};
    ASSERT_EQ(hex.Init(runner.Package().safety, hi_acc, q_home, 0.95), robotcore::rt::TrackerStatus::OK);
    std::array<double, 6> hfq = q_home, hfqd{};
    for (int s = 0; s < 1200 && !hex.IsFinished(); ++s) {
        robotcore::rt::TrackerStepOutput hso{};
        ASSERT_EQ(hex.Step(hfq, hfqd, 0.95, hso), robotcore::rt::TrackerStatus::OK);
        hfq = hso.target_q; hfqd = hso.target_qd;
    }
    EXPECT_TRUE(hex.IsFinished());

    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    const auto& pkg = runner.Package(); const auto q0 = runner.CurrentJointPositions(); const auto p0 = FkPoseOf(pkg, q0);
    CartesianPose p1 = p0, p2 = p0, p_via = p0, p3 = p0, p4 = p0, p_far = p0;
    p1.xyz_mm[1] += 30.0; p2.xyz_mm[0] += 25.0; p2.xyz_mm[1] += 30.0; p_via.xyz_mm[0] += 35.0; p_via.xyz_mm[1] += 40.0;
    p3.xyz_mm[0] += 25.0; p3.xyz_mm[1] += 50.0; p4.xyz_mm[0] += 25.0; p4.xyz_mm[1] += 68.0; p_far.xyz_mm[1] += 240.0;

    ContinuousWeldTrajectory ctraj0{}, ctraj1{}, fast_w{};
    ASSERT_EQ(PlanContinuousWeldPath(pkg, p0, {{WeldSegKind::MOVE_L, p1, {}, 40.0, 200.0, 1500.0, 6.0},
        {WeldSegKind::MOVE_L, p2, {}, 40.0, 200.0, 1500.0, 0.0}, {WeldSegKind::MOVE_C, p3, p_via, 35.0, 180.0, 1200.0, 0.0}}, q0, false, 0.0, ctraj0), WeldPathPlanStatus::OK);
    ASSERT_EQ(PlanContinuousWeldPath(pkg, FkPoseOf(pkg, ctraj0.q_steps.back()), {{WeldSegKind::MOVE_L, p4, {}, 35.0, 180.0, 1200.0, 0.0}}, ctraj0.q_steps.back(), false, 0.0, ctraj1), WeldPathPlanStatus::OK);
    DiscreteStepTrajectory dtraj0{ctraj0.q_steps, ctraj0.qd_steps, q0, pkg.safety.cycle_ns, false, true};
    DiscreteStepTrajectory dtraj1{ctraj1.q_steps, ctraj1.qd_steps, ctraj0.q_steps.back(), pkg.safety.cycle_ns, false, true};

    EXPECT_EQ(runner.StartDiscreteTrajectory(dtraj0, "forbid-t1"), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(PlanContinuousWeldPath(pkg, p0, {{WeldSegKind::MOVE_L, p_far, {}, 320.0, 900.0, 6000.0, 0.0}}, q0, false, 0.0, fast_w), WeldPathPlanStatus::OK);
    EXPECT_EQ(runner.StartDiscreteTrajectory({fast_w.q_steps, fast_w.qd_steps, q0, pkg.safety.cycle_ns, true, true}, "spoof-t1"), MotionStatus::MODE_FORBIDDEN);

    // Multi-segment continuous job + 0% feed-hold + TWO consecutive PauseJob -> ResumeJob cycles on same segment!
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    JobManager jm(runner);
    ASSERT_EQ(jm.SetActiveToolSnapshot({"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad}), JobStatus::OK);
    ASSERT_EQ(jm.LoadContinuousSegmentsJob("cont_weld_01", pkg.kinematics.name, "welding_torch", {dtraj0, dtraj1}, "pf1"), JobStatus::OK);
    ASSERT_EQ(jm.StartJob(false, "run1"), JobStatus::OK);

    for (int i = 0; i < 400; ++i) ASSERT_EQ(jm.StepJob(), JobStatus::OK);
    ASSERT_EQ(runner.SetSpeedOverride(0.0, "hold0"), MotionStatus::OK);
    for (int i = 0; i < 280; ++i) ASSERT_EQ(jm.StepJob(), JobStatus::OK);
    const auto q_held = runner.CurrentJointPositions();
    for (int i = 0; i < 20; ++i) ASSERT_EQ(jm.StepJob(), JobStatus::OK);
    for (int j = 0; j < 6; ++j) { EXPECT_NEAR(runner.CurrentJointPositions()[j], q_held[j], 1e-9); EXPECT_NEAR(runner.CurrentJointVelocities()[j], 0.0, 1e-9); }

    ASSERT_EQ(runner.SetSpeedOverride(0.8, "ovr80"), MotionStatus::OK);
    for (int i = 0; i < 150; ++i) ASSERT_EQ(jm.StepJob(), JobStatus::OK);
    ASSERT_EQ(jm.PauseJob("pause1"), JobStatus::OK);
    ASSERT_EQ(jm.RunJobUntilHalted(5000ULL), JobStatus::OK);
    const auto pose_pz1 = FkPoseOf(pkg, runner.CurrentJointPositions());
    ASSERT_EQ(jm.ResumeJob("resume1"), JobStatus::OK);
    for (int i = 0; i < 120; ++i) ASSERT_EQ(jm.StepJob(), JobStatus::OK);
    ASSERT_EQ(jm.PauseJob("pause2"), JobStatus::OK);
    ASSERT_EQ(jm.RunJobUntilHalted(5000ULL), JobStatus::OK);
    const auto pose_pz2 = FkPoseOf(pkg, runner.CurrentJointPositions());
    EXPECT_GT(std::hypot(pose_pz2.xyz_mm[0] - p0.xyz_mm[0], pose_pz2.xyz_mm[1] - p0.xyz_mm[1]),
              std::hypot(pose_pz1.xyz_mm[0] - p0.xyz_mm[0], pose_pz1.xyz_mm[1] - p0.xyz_mm[1]) - 1.0);
    ASSERT_EQ(runner.SetSpeedOverride(1.0, "ovr100"), MotionStatus::OK);
    ASSERT_EQ(jm.ResumeJob("resume2"), JobStatus::OK);
    for (int s = 0; s < 80; ++s) {
        ASSERT_EQ(jm.StepJob(), JobStatus::OK);
        const auto pr = FkPoseOf(pkg, runner.CurrentJointPositions());
        EXPECT_GT(std::hypot(pr.xyz_mm[0] - p0.xyz_mm[0], pr.xyz_mm[1] - p0.xyz_mm[1]), 10.0);  // never jumps back to start!
    }
    ASSERT_EQ(jm.RunJobUntilHalted(60000ULL), JobStatus::OK);
    EXPECT_EQ(jm.State(), JobState::COMPLETED);
    for (int j = 0; j < 6; ++j) EXPECT_NEAR(runner.CurrentJointPositions()[j], ctraj1.q_steps.back()[j], 1e-5);
}

TEST(TwaJogAndContinuousExecR3, Property_RandomTwaCartesianJogsRespectT1SpeedAndSafetyShield) {
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb, nullptr, 500000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixtureYamlPath()), MotionStatus::OK);
    std::mt19937_64 rng(0xB1305A1ULL);
    std::uniform_real_distribution<double> dj(-12.0, 12.0), j5_dist(0.008, 0.045), sc_dist(0.05, 0.25);
    const double dt_s = static_cast<double>(runner.Package().safety.cycle_ns) * 1.0e-9;
    int accepted = 0;
    for (int trial = 0; trial < 18; ++trial) {
        ASSERT_EQ(runner.StartHoming(), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        const double target_j5 = (trial % 2 == 0) ? j5_dist(rng) : 0.45;
        if (runner.StartJogJoint(4, target_j5 - runner.CurrentJointPositions()[4], 0.25) == MotionStatus::OK)
            while (runner.State() != RunnerState::IDLE) { (void)runner.RefreshJogKeepalive(); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
        if (runner.StartJogCartesian(dj(rng), dj(rng), dj(rng), sc_dist(rng)) != MotionStatus::OK) continue;
        ++accepted;
        auto prev_p = FkPoseOf(runner.Package(), runner.CurrentJointPositions());
        while (runner.State() != RunnerState::IDLE) {
            ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            const auto cur_p = FkPoseOf(runner.Package(), runner.CurrentJointPositions());
            EXPECT_LE(std::hypot(cur_p.xyz_mm[0] - prev_p.xyz_mm[0], std::hypot(cur_p.xyz_mm[1] - prev_p.xyz_mm[1], cur_p.xyz_mm[2] - prev_p.xyz_mm[2])) / dt_s, 250.0 + 1e-4);
            prev_p = cur_p;
        }
    }
    EXPECT_GE(accepted, 14);
}

TEST(TwaJogAndContinuousExecR3, Fuzz_10000AdversarialInputsFailClosedWithoutMutation) {
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixtureYamlPath()), MotionStatus::OK);
    const auto& pkg = runner.Package(); const auto q0 = runner.CurrentJointPositions();
    DiscreteStepTrajectory good{{q0, q0}, {{}, {}}, q0, pkg.safety.cycle_ns, true, true};
    std::mt19937_64 rng(0xB1305F2ULL);
    const double weird[8] = {0.0, -1.5, 50000.0, 1.5e308, -1.5e308, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
    DiscreteStepTrajectory sentinel{}; sentinel.cycle_ns = 777ULL;
    for (int i = 0; i < 10000; ++i) {
        const double a = weird[rng() & 7ULL], b = weird[(rng() >> 3) & 7ULL], c = weird[(rng() >> 6) & 7ULL], ovr = weird[(rng() >> 9) & 7ULL];
        DiscreteStepTrajectory out = sentinel, r_out = sentinel;
        if (PlanTwaCartesianJog(pkg, runner.T1Limits(), q0, a, b, c, ovr, out) != MotionStatus::OK) EXPECT_EQ(out.cycle_ns, 777ULL);
        auto nan_qd = good; nan_qd.qd_steps[0][i % 6] = (i & 1) ? std::numeric_limits<double>::quiet_NaN() : 99.0;
        ContinuousMotionExecutor exec{};
        EXPECT_NE(exec.Init(pkg.safety, nan_qd, q0, 1.0), robotcore::rt::TrackerStatus::OK);
        ASSERT_EQ(exec.Init(pkg.safety, good, q0, 1.0), robotcore::rt::TrackerStatus::OK);
        robotcore::rt::TrackerStepOutput so{}; so.virtual_time_s = -42.0;
        std::array<double, 6> bad_fb = q0, bad_pz = q0;
        bad_fb[i % 6] = (i & 1) ? a : (q0[i % 6] + 0.5); bad_pz[i % 6] = weird[4u + (rng() & 3ULL)];
        if (exec.Step(bad_fb, {}, ovr, so) != robotcore::rt::TrackerStatus::OK) { EXPECT_TRUE(exec.IsFaulted()); EXPECT_DOUBLE_EQ(so.virtual_time_s, -42.0); }
        if (BuildResumedDiscreteTrajectory(pkg, runner.T1Limits(), good, bad_pz, 0u, true, r_out) != MotionStatus::OK) EXPECT_EQ(r_out.cycle_ns, 777ULL);
    }
}

TEST(TwaJogAndContinuousExecR3, Timing_ContinuousMotionExecutorStepSub50Us) {
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixtureYamlPath()), MotionStatus::OK);
    DiscreteStepTrajectory traj{};
    ASSERT_EQ(PlanTwaCartesianJog(runner.Package(), runner.T1Limits(), runner.CurrentJointPositions(), 15.0, -10.0, 8.0, 0.25, traj), MotionStatus::OK);
    ContinuousMotionExecutor exec{};
    ASSERT_EQ(exec.Init(runner.Package().safety, traj, runner.CurrentJointPositions(), 1.0), robotcore::rt::TrackerStatus::OK);
    std::vector<double> us; us.reserve(2000);
    std::array<double, 6> fq = runner.CurrentJointPositions(), fqd{};
    for (int i = 0; i < 2000; ++i) {
        if (exec.IsFinished()) { ASSERT_EQ(exec.Init(runner.Package().safety, traj, runner.CurrentJointPositions(), 1.0), robotcore::rt::TrackerStatus::OK); fq = runner.CurrentJointPositions(); fqd.fill(0.0); }
        const double ovr = (i % 300 < 100) ? 1.0 : ((i % 300 < 200) ? 0.45 : 0.0);
        robotcore::rt::TrackerStepOutput out{};
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(exec.Step(fq, fqd, ovr, out), robotcore::rt::TrackerStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        fq = out.target_q; fqd = out.target_qd;
    }
    std::sort(us.begin(), us.end());
    const double p50 = us[us.size() / 2u], p99 = us[(us.size() * 99u) / 100u];
    std::cout << "[B13-U5 TIMING] exec_step_p50_us=" << p50 << " exec_step_p99_us=" << p99 << std::endl;
    EXPECT_LT(p99, 50.0);
}

}  // namespace
