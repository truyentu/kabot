#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/planning/WeldPathConfigPlanner.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <gtest/gtest.h>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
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
using namespace robotcontroller::welding;
using robotcore::kinematics::FkTransform;
using robotcore::trajectory::CartesianPose;

robotcore::config::RobotPackage LoadValidPkg() {
    robotcore::config::RobotPackage pkg{};
    const auto yaml = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(std::string(yaml.begin(), yaml.end()), pkg).ok);
    return pkg;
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
bool SameAnalysis(const PathConfigAnalysis& a, const PathConfigAnalysis& b) {
    return a.valid == b.valid && a.switch_recommended == b.switch_recommended && a.optimal_start_q == b.optimal_start_q &&
           a.config.shoulder == b.config.shoulder && a.config.elbow == b.config.elbow && a.config.wrist == b.config.wrist &&
           a.best_psi_rad == b.best_psi_rad && a.optimal_cost == b.optimal_cost && a.current_cost == b.current_cost && a.sample_count == b.sample_count;
}
double PosDistMm(const CartesianPose& a, const CartesianPose& b) {
    return std::hypot(a.xyz_mm[0] - b.xyz_mm[0], std::hypot(a.xyz_mm[1] - b.xyz_mm[1], a.xyz_mm[2] - b.xyz_mm[2]));
}

TEST(CartesianWeldAndWeaveR3, Unit_AllWeaveModesTrackerExecutionAndFailClosed) {
    const auto pkg = LoadValidPkg();
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
    const auto yaml = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    ASSERT_EQ(runner.LoadRobotPackageFromFile(std::string(yaml.begin(), yaml.end())), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    JobManager jm(runner);
    ASSERT_EQ(jm.SetActiveToolSnapshot({"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad}), JobStatus::OK);
    const auto p0_pose = FkPoseOf(pkg, {0.0, 0.35, 0.15, 0.0, 0.55, 0.0});
    WaypointSpec s0{WaypointKind::CARTESIAN, {}, p0_pose.xyz_mm, p0_pose.quat_wxyz, 0.25}, s1 = s0; s1.pos_mm[1] += 24.0;

    const std::array<WeavePattern, 7> kAll{
        WeavePattern::NONE, WeavePattern::TRIANGULAR, WeavePattern::SINUSOIDAL, WeavePattern::LINEAR,
        WeavePattern::CIRCULAR, WeavePattern::FIGURE8, WeavePattern::CRESCENT};
    for (WeavePattern pat : kAll) {
        EXPECT_STRNE(ToString(pat), "UNKNOWN");
        std::vector<WaypointSpec> wps;
        ASSERT_EQ(GenerateWeaveWaypoints(s0, s1, {pat, (pat == WeavePattern::NONE) ? 0.0 : 2.0, 12.0, {1.0, 0.0, 0.0}, 0.5}, pkg.safety, 15.0, false, wps), WeldStatus::OK);
        ASSERT_EQ(wps.size(), (pat == WeavePattern::NONE) ? 1u : 16u);
        for (int a = 0; a < 3; ++a) EXPECT_DOUBLE_EQ(wps.back().pos_mm[a], s1.pos_mm[a]);
        if (pat != WeavePattern::NONE) {
            double max_lat = 0.0, max_lon_dev = 0.0;
            for (std::size_t k = 0; k + 1u < wps.size(); ++k) {
                const double alpha = static_cast<double>(k + 1u) / static_cast<double>(wps.size());
                max_lat = std::max(max_lat, std::abs(wps[k].pos_mm[0] - s0.pos_mm[0]));
                max_lon_dev = std::max(max_lon_dev, std::abs((wps[k].pos_mm[1] - s0.pos_mm[1]) - alpha * 24.0));
            }
            EXPECT_GT(max_lat, 1.0);
            if (pat == WeavePattern::CIRCULAR || pat == WeavePattern::FIGURE8 || pat == WeavePattern::CRESCENT) EXPECT_GT(max_lon_dev, 0.2);
            else EXPECT_NEAR(max_lon_dev, 0.0, 1e-12);
        }
        WaypointJob job{"weave_exec", pkg.kinematics.name, "welding_torch", "base", {s0}};
        job.waypoints.insert(job.waypoints.end(), wps.begin(), wps.end());
        ASSERT_EQ(jm.LoadAndPreflightJob(job), JobStatus::OK);
        ASSERT_EQ(jm.StartJob(), JobStatus::OK);
        ASSERT_EQ(jm.RunJobUntilHalted(250000), JobStatus::OK);
        EXPECT_EQ(jm.State(), JobState::COMPLETED);
    }
    std::vector<WaypointSpec> w_tri, w_lin, keep_wps{s0};
    ASSERT_EQ(GenerateWeaveWaypoints(s0, s1, {WeavePattern::TRIANGULAR, 2.0, 12.0, {1, 0, 0}}, pkg.safety, 12.0, false, w_tri), WeldStatus::OK);
    ASSERT_EQ(GenerateWeaveWaypoints(s0, s1, {WeavePattern::LINEAR, 2.0, 12.0, {1, 0, 0}}, pkg.safety, 12.0, false, w_lin), WeldStatus::OK);
    EXPECT_GT(std::abs(w_lin[0].pos_mm[0] - w_tri[0].pos_mm[0]), 0.1);
    EXPECT_EQ(GenerateWeaveWaypoints(s0, s1, {WeavePattern::CIRCULAR, 6.0, 10.0, {1, 0, 0}}, pkg.safety, 80.0, true, keep_wps), WeldStatus::SAFETY_LIMIT_EXCEEDED);
    ASSERT_EQ(keep_wps.size(), 1u);
    EXPECT_EQ(ValidateWeaveConfig({WeavePattern::FIGURE8, 2.0, 10.0, {1, 0, 0}, 0.0}, 12.0, pkg.safety, false), WeldStatus::INVALID_WEAVE);
}

TEST(CartesianWeldAndWeaveR3, Unit_PathConfigAnalyzerAndContinuousPlannerCases) {
    const auto pkg = LoadValidPkg();
    std::array<double, 6> q_edge{0.05, 0.35, 0.15, 0.10, 0.50, pkg.safety.q_max[5] - 0.02};
    std::vector<CartesianPose> seam_edge;
    for (int i = 0; i < 10; ++i) { auto p = FkPoseOf(pkg, q_edge); p.xyz_mm[1] += 8.0 * i; seam_edge.push_back(p); }
    PathConfigAnalysis ana_edge{};
    ASSERT_EQ(AnalyzeWeldPathConfig(pkg, seam_edge, q_edge, ana_edge, 1.1), WeldPathPlanStatus::OK);
    ASSERT_TRUE(ana_edge.valid && ana_edge.switch_recommended && ana_edge.sample_count == 8u && ana_edge.best_psi_rad != 0.0);

    ContinuousWeldTrajectory traj_psi{};
    ASSERT_EQ(PlanContinuousWeldPath(pkg, seam_edge.front(), {{WeldSegKind::MOVE_L, seam_edge.back(), {}, 45.0, 200.0, 1500.0, 0.0}},
                                     ana_edge.optimal_start_q, false, ana_edge.best_psi_rad, traj_psi), WeldPathPlanStatus::OK);
    EXPECT_LT(PosDistMm(FkPoseOf(pkg, traj_psi.q_steps.back()), seam_edge.back()), 0.05);

    const std::array<double, 6> q_good{0.0, 0.35, 0.15, 0.0, 0.50, 0.0};
    std::vector<CartesianPose> seam_good{FkPoseOf(pkg, q_good), FkPoseOf(pkg, q_good)}; seam_good[1].xyz_mm[1] += 20.0;
    PathConfigAnalysis ana_opt{};
    ASSERT_EQ(AnalyzeWeldPathConfig(pkg, seam_good, q_good, ana_opt, 1.0), WeldPathPlanStatus::OK);
    EXPECT_TRUE(ana_opt.valid && !ana_opt.switch_recommended);

    const std::array<double, 6> q_wrist{0.05, 0.38, 0.12, 0.25, 0.04, -0.25};
    const CartesianPose c0 = FkPoseOf(pkg, q_wrist);
    CartesianPose c1 = c0, c2 = c0, cv = c0, c3 = c0;
    c1.xyz_mm[1] += 30.0; c2.xyz_mm[0] += 25.0; c2.xyz_mm[1] += 30.0; cv.xyz_mm[0] += 35.0; cv.xyz_mm[1] += 40.0; c3.xyz_mm[0] += 25.0; c3.xyz_mm[1] += 50.0;
    ContinuousWeldTrajectory traj{};
    ASSERT_EQ(PlanContinuousWeldPath(pkg, c0, {
        {WeldSegKind::MOVE_L, c1, {}, 40.0, 200.0, 1500.0, 6.0},
        {WeldSegKind::MOVE_L, c2, {}, 40.0, 200.0, 1500.0, 0.0},
        {WeldSegKind::MOVE_C, c3, cv, 35.0, 180.0, 1200.0, 0.0}}, q_wrist, false, 0.0, traj), WeldPathPlanStatus::OK);
    ASSERT_TRUE(traj.valid && traj.q_steps.size() == traj.qd_steps.size() && traj.wrist_override_steps > 0u);
    EXPECT_LT(PosDistMm(FkPoseOf(pkg, traj.q_steps.back()), c3), 0.05);

    CartesianPose z1 = c0, z2 = c0, z3 = c0, z_rot = FkPoseOf(pkg, {0.05, 0.38, 0.12, 0.25, 0.04, 0.05});
    z1.xyz_mm[1] += 20.0; z2.xyz_mm[0] += 12.0; z2.xyz_mm[1] += 20.0; z3.xyz_mm[0] += 12.0; z3.xyz_mm[1] += 40.0; z_rot.xyz_mm = z3.xyz_mm;
    ContinuousWeldTrajectory traj_z{};
    ASSERT_EQ(PlanContinuousWeldPath(pkg, c0, {
        {WeldSegKind::MOVE_L, z1, {}, 35.0, 180.0, 1200.0, 10.0},
        {WeldSegKind::MOVE_L, z2, {}, 35.0, 180.0, 1200.0, 10.0},
        {WeldSegKind::MOVE_L, z3, {}, 35.0, 180.0, 1200.0, 0.0},
        {WeldSegKind::MOVE_L, z_rot, {}, 30.0, 150.0, 1000.0, 0.0}}, q_wrist, false, 0.0, traj_z), WeldPathPlanStatus::OK);

    auto pkg_goose = pkg; pkg_goose.safety.tcp_xyz_mm = {80.0, 0.0, 100.0}; pkg_goose.safety.check_process = false;
    const CartesianPose g0 = FkPoseOf(pkg_goose, q_wrist); CartesianPose g1 = g0; g1.xyz_mm[1] += 25.0;
    ContinuousWeldTrajectory traj_t1{};
    ASSERT_EQ(PlanContinuousWeldPath(pkg_goose, g0, {{WeldSegKind::MOVE_L, g1, {}, 180.0, 300.0, 1500.0, 0.0}}, q_wrist, true, 0.0, traj_t1), WeldPathPlanStatus::OK);
    CartesianPose prev_gp = g0;
    for (const auto& qs : traj_t1.q_steps) {
        const CartesianPose gp = FkPoseOf(pkg_goose, qs);
        EXPECT_LE(PosDistMm(gp, prev_gp) * 1000.0, 250.0);
        prev_gp = gp;
    }

    ContinuousWeldTrajectory keep{}; keep.psi_applied_rad = 3.21;
    EXPECT_EQ(PlanContinuousWeldPath(pkg, c0, {{WeldSegKind::MOVE_L, c0, {}, 30.0, 150.0, 1000.0, 0.0}}, q_wrist, false, 0.0, keep), WeldPathPlanStatus::INVALID_PATH);
    EXPECT_EQ(PlanContinuousWeldPath(pkg, c0, {{static_cast<WeldSegKind>(99), c1, {}, 30.0, 150.0, 1000.0, 0.0}}, q_wrist, false, 0.0, keep), WeldPathPlanStatus::INVALID_PATH);
    EXPECT_EQ(PlanContinuousWeldPath(pkg, c0, {{WeldSegKind::MOVE_L, c1, {}, 280.0, 400.0, 2000.0, 0.0}}, q_wrist, true, 0.0, keep), WeldPathPlanStatus::SAFETY_REJECTED);
    EXPECT_DOUBLE_EQ(keep.psi_applied_rad, 3.21);
}

TEST(CartesianWeldAndWeaveR3, Property_RandomValidPathsRespectJointAndTcpSafetyBounds) {
    const auto pkg = LoadValidPkg();
    std::mt19937_64 rng(0xB1205A11ULL);
    std::uniform_real_distribution<double> dq(-0.18, 0.18), dxy(12.0, 28.0), dv(20.0, 90.0), br(0.0, 5.0);
    const double dt = static_cast<double>(pkg.safety.cycle_ns) * 1e-9;
    for (int trial = 0; trial < 20; ++trial) {
        const std::array<double, 6> q0{dq(rng), 0.35 + 0.3 * dq(rng), 0.15 + 0.3 * dq(rng), dq(rng), 0.35 + dq(rng), dq(rng)};
        const CartesianPose p0 = FkPoseOf(pkg, q0);
        CartesianPose p1 = p0, p2 = p0; p1.xyz_mm[1] += dxy(rng); p2.xyz_mm[0] += dxy(rng); p2.xyz_mm[1] = p1.xyz_mm[1];
        const bool t1 = (trial % 2) == 0; const double vmax = dv(rng);
        ContinuousWeldTrajectory tr{};
        ASSERT_EQ(PlanContinuousWeldPath(pkg, p0, {{WeldSegKind::MOVE_L, p1, {}, vmax, 220.0, 1500.0, br(rng)}, {WeldSegKind::MOVE_L, p2, {}, vmax, 220.0, 1500.0, 0.0}}, q0, t1, 0.0, tr), WeldPathPlanStatus::OK);
        std::array<double, 6> pqd{}; CartesianPose pp = p0;
        for (std::size_t k = 0; k < tr.q_steps.size(); ++k) {
            for (std::size_t j = 0; j < 6; ++j) {
                EXPECT_GE(tr.q_steps[k][j], pkg.safety.q_min[j]); EXPECT_LE(tr.q_steps[k][j], pkg.safety.q_max[j]);
                EXPECT_LE(std::abs(tr.qd_steps[k][j]), pkg.safety.qd_max[j] + 1e-9);
                EXPECT_LE(std::abs(tr.qd_steps[k][j] - pqd[j]) / dt, pkg.safety.qdd_max[j] + 1e-6);
            }
            const CartesianPose cp = FkPoseOf(pkg, tr.q_steps[k]);
            EXPECT_LE(PosDistMm(cp, pp) / dt, t1 ? 250.0 : pkg.safety.travel_speed_max_mm_s);
            pqd = tr.qd_steps[k]; pp = cp;
        }
        EXPECT_LT(PosDistMm(pp, p2), 0.05);
    }
}

TEST(CartesianWeldAndWeaveR3, Fuzz5000AndTiming_AllEntryPointsFailClosed) {
    const auto pkg = LoadValidPkg();
    std::mt19937_64 rng(0xB1205F00ULL);
    const double bad[8] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity(), -25.0, 0.0, 1e200, -1e-9, 99999.0};
    const std::array<double, 6> q0{0.05, 0.35, 0.15, 0.10, 0.50, -0.10};
    const CartesianPose p0 = FkPoseOf(pkg, q0); CartesianPose p1 = p0; p1.xyz_mm[1] += 20.0;
    WaypointSpec ws0{WaypointKind::CARTESIAN, {}, p0.xyz_mm, p0.quat_wxyz, 0.25}, ws1 = ws0; ws1.pos_mm[1] += 20.0;
    PathConfigAnalysis ana_sent{}; ana_sent.best_psi_rad = 7.7;
    ContinuousWeldTrajectory tr_sent{}; tr_sent.psi_applied_rad = 4.4;
    for (int i = 0; i < 5000; ++i) {
        const uint64_t r = rng();
        const WeaveConfig wc{static_cast<WeavePattern>(1u + (r % 9u)), bad[r & 7u], bad[(r >> 3) & 7u], {1.0, 0.0, 0.0}, bad[(r >> 6) & 7u]};
        EXPECT_NE(ValidateWeaveConfig(wc, 15.0, pkg.safety, (r & 1u) != 0u), WeldStatus::OK);
        std::vector<WaypointSpec> w_out{ws0};
        if (GenerateWeaveWaypoints(ws0, ws1, wc, pkg.safety, 15.0, true, w_out) != WeldStatus::OK) EXPECT_EQ(w_out.size(), 1u);
        CartesianPose p_bad{{bad[(r >> 9) & 7u], 0.0, 500.0}, {(r & 2u) ? 0.0 : 1.0, 0.0, 0.0, 0.0}};
        PathConfigAnalysis ana_out = ana_sent;
        EXPECT_NE(AnalyzeWeldPathConfig(pkg, {p_bad, p_bad}, q0, ana_out, bad[(r >> 12) & 3u]), WeldPathPlanStatus::OK);
        EXPECT_TRUE(SameAnalysis(ana_out, ana_sent));
        ContinuousWeldTrajectory tr_out = tr_sent;
        const WeldPathSegmentSpec bseg{static_cast<WeldSegKind>((r >> 15) & 7u), (r & 4u) ? p0 : p_bad, p_bad, bad[(r >> 18) & 7u], 200.0, 1500.0, bad[(r >> 21) & 7u]};
        if (PlanContinuousWeldPath(pkg, p0, {bseg}, q0, true, 0.0, tr_out) != WeldPathPlanStatus::OK) EXPECT_DOUBLE_EQ(tr_out.psi_applied_rad, 4.4);
    }
    std::vector<double> ana_us(100), plan_us(50);
    for (double& us : ana_us) { PathConfigAnalysis a{}; const auto t0 = std::chrono::steady_clock::now(); ASSERT_EQ(AnalyzeWeldPathConfig(pkg, {p0, p1}, q0, a), WeldPathPlanStatus::OK); us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count(); }
    for (double& us : plan_us) { ContinuousWeldTrajectory tr{}; const auto t0 = std::chrono::steady_clock::now(); ASSERT_EQ(PlanContinuousWeldPath(pkg, p0, {{WeldSegKind::MOVE_L, p1, {}, 40.0, 200.0, 1500.0, 0.0}}, q0, false, 0.0, tr), WeldPathPlanStatus::OK); us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count(); }
    std::sort(ana_us.begin(), ana_us.end()); std::sort(plan_us.begin(), plan_us.end());
    std::cout << "[B12U5_TIMING_US] analyze_p50=" << ana_us[50] << " analyze_p99=" << ana_us[99] << " plan_p50=" << plan_us[25] << " plan_p99=" << plan_us[49] << "\n";
    EXPECT_LT(ana_us[50], 2000.0); EXPECT_LT(ana_us[99], 15000.0); EXPECT_LT(plan_us[25], 25000.0); EXPECT_LT(plan_us[49], 80000.0);
}
}  // namespace
