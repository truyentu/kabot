#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/WeldPathConfigPlanner.hpp"
#include "robotcontroller/welding/LiveSeamTrackerSupervisor.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <gtest/gtest.h>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;
using namespace robotcontroller::welding;

std::filesystem::path WriteUr10eCobotYaml() {
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "b15_u4_cobot";
    std::filesystem::create_directories(dir);
    const auto path = dir / "ur10e_cobot_weld.yaml";
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out << "name: ur10e_cobot_weld\nkinematics:\n  convention: standard_dh\n  ik_solver: auto\n  wrist_type: offset\n"
           "  home_position_deg: [0.0, -75.0, 95.0, -110.0, -90.0, 0.0]\n  tcp_xyz_mm: [0.0, 0.0, 120.0]\n  tcp_rpy_deg: [0.0, 0.0, 0.0]\n  joints:\n"
           "    - {name: j1, revolute: true, dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 180.7, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 120, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1800}}\n"
           "    - {name: j2, revolute: true, dh: {a_mm: -612.7, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 120, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1800}}\n"
           "    - {name: j3, revolute: true, dh: {a_mm: -571.55, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 400, max_jerk_deg_s3: 2400}}\n"
           "    - {name: j4, revolute: true, dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 174.15, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 450, max_jerk_deg_s3: 2700}}\n"
           "    - {name: j5, revolute: true, dh: {a_mm: 0.0, alpha_deg: -90.0, d_mm: 119.85, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 450, max_jerk_deg_s3: 2700}}\n"
           "    - {name: j6, revolute: true, dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 116.55, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 3000}}\n"
           "safety:\n  cycle_ns: 1000000\n  stale_feedback_ns: 5000000\n  stale_command_ns: 2000000\n  strictness: hard_reject\n  allow_seam_offset: true\n"
           "  check_velocity: true\n  check_acceleration: true\n  check_cartesian: true\n  check_singularity: true\n  check_process: true\n"
           "  workspace_x_min: -1800\n  workspace_x_max: 1800\n  workspace_y_min: -1800\n  workspace_y_max: 1800\n  workspace_z_min: -600\n  workspace_z_max: 1800\n"
           "  sigma_min_threshold: 0.005\n  jacobian_linear_scale_mm: 1000\n  torch_angle_max_deg: 120\n  travel_speed_max_mm_s: 400\n  wire_feed_max_mm_min: 12000\n  work_normal: [0, 0, -1]\n";
    out.flush();
    return path;
}

std::array<double, 4> FkToQuatWxyz(const robotcore::kinematics::FkTransform& tf) noexcept {
    const double r00 = tf[0], r01 = tf[1], r02 = tf[2], r10 = tf[4], r11 = tf[5], r12 = tf[6];
    const double r20 = tf[8], r21 = tf[9], r22 = tf[10], tr = r00 + r11 + r22;
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) { const double s = 0.5 / std::sqrt(tr + 1.0); qw = 0.25 / s; qx = (r21 - r12) * s; qy = (r02 - r20) * s; qz = (r10 - r01) * s; }
    else if (r00 > r11 && r00 > r22) { const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22); qw = (r21 - r12) / s; qx = 0.25 * s; qy = (r01 + r10) / s; qz = (r02 + r20) / s; }
    else if (r11 > r22) { const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22); qw = (r02 - r20) / s; qx = (r01 + r10) / s; qy = 0.25 * s; qz = (r12 + r21) / s; }
    else { const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11); qw = (r10 - r01) / s; qx = (r02 + r20) / s; qy = (r12 + r21) / s; qz = 0.25 * s; }
    const double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    return {qw / n, qx / n, qy / n, qz / n};
}
}  // namespace

TEST(MultiRobotIkAndSeamUnit, CobotConfigSupervisorDarbouxClampModeAndFreshnessGates) {
    const auto cobot_yaml = WriteUr10eCobotYaml();
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(cobot_yaml.string()), MotionStatus::OK);
    EXPECT_EQ(robotcore::kinematics::SelectEffectiveIkSolver(runner.Package().kinematics), robotcore::kinematics::IKSolverType::NUMERICAL);
    EXPECT_TRUE(runner.Package().safety.allow_seam_offset);
    EXPECT_EQ(runner.SetActiveSeamOffset(true, {6.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}), MotionStatus::INVALID_ARGUMENT);
    EXPECT_EQ(runner.SetActiveSeamOffset(true, {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    EXPECT_EQ(runner.SetActiveSeamOffset(true, {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    EXPECT_FALSE(runner.ActiveSeamState().active);

    SimulatedFeedbackPort fb_sph; MotionSimRunner sph_runner(fb_sph);
    const auto sph_yaml = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml";
    ASSERT_EQ(sph_runner.LoadRobotPackageFromFile(sph_yaml.string()), MotionStatus::OK);
    EXPECT_FALSE(sph_runner.Package().safety.allow_seam_offset);
    EXPECT_EQ(sph_runner.SetActiveSeamOffset(true, {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}), MotionStatus::INVALID_CONFIG);

    LiveSeamTrackerSupervisor sup;
    const SeamTrackSupervisorConfig cfg{true, true, 5.0, 5.0, 25.0, 150000000ULL};
    EXPECT_FALSE(sup.Configure(cfg, false));
    EXPECT_EQ(sup.State(), SeamTrackSupervisorState::OFF);
    ASSERT_TRUE(sup.Configure(cfg, true));
    EXPECT_EQ(sup.State(), SeamTrackSupervisorState::ARMED);

    const std::array<double, 3> tangent{1.0, 0.0, 0.0}, normal{0.0, 0.0, 1.0};
    sup.IngestProposal({100000000ULL, 2.0, -1.5, 0.92, 0u, true, false, true});
    EXPECT_EQ(sup.Evaluate(105000000ULL, true, false, tangent, normal).state, SeamTrackSupervisorState::ARMED);
    EXPECT_EQ(sup.Evaluate(106000000ULL, true, true, tangent, {1000.0, 0.0, 2.0e-6}).state, SeamTrackSupervisorState::LOST_DECAY);

    SeamSupervisorDecision d_track{};
    uint64_t t_ns = 110000000ULL;
    for (int k = 0; k < 150; ++k) {
        t_ns += 1000000ULL;
        sup.IngestProposal({t_ns, 2.0, -1.5, 0.92, 0u, true, false, true});
        d_track = sup.Evaluate(t_ns, true, true, tangent, normal);
    }
    EXPECT_EQ(d_track.state, SeamTrackSupervisorState::TRACKING);
    EXPECT_TRUE(d_track.apply_rt_offset);
    EXPECT_NEAR(d_track.base_offset_mm_rad[1], 2.0f, 1e-3f);
    EXPECT_NEAR(d_track.base_offset_mm_rad[2], -1.5f, 1e-3f);

    sup.IngestProposal({t_ns - 5000000ULL, 2.0, -1.5, 0.92, 0u, true, false, true});
    EXPECT_EQ(sup.Evaluate(t_ns - 2000000ULL, true, true, tangent, normal).state, SeamTrackSupervisorState::LOST_DECAY);

    t_ns += 1000000ULL;
    sup.IngestProposal({t_ns, 8.0, -7.0, 0.90, 0u, true, false, true});
    const auto d_clamp = sup.Evaluate(t_ns, true, true, tangent, normal);
    EXPECT_TRUE(d_clamp.clamped_envelope);
    EXPECT_LE(std::hypot(d_clamp.base_offset_mm_rad[0], std::hypot(d_clamp.base_offset_mm_rad[1], d_clamp.base_offset_mm_rad[2])), 5.0);

    const auto d_stale = sup.Evaluate(t_ns + 160000000ULL, true, true, tangent, normal);
    EXPECT_EQ(d_stale.state, SeamTrackSupervisorState::LOST_DECAY);
    EXPECT_FALSE(d_stale.apply_rt_offset);
    for (float v : d_stale.base_offset_mm_rad) EXPECT_EQ(v, 0.0f);

    sup.IngestProposal({t_ns + 170000000ULL, 1.0, 1.0, 0.0, 5u, false, true, false});
    const auto d_off = sup.Evaluate(t_ns + 170000000ULL, true, true, tangent, normal);
    EXPECT_EQ(d_off.state, SeamTrackSupervisorState::PERCEPTION_OFFLINE);
    EXPECT_FALSE(d_off.apply_rt_offset);
}

TEST(MultiRobotIkAndSeamProperty, CobotJogWaypointContinuousWeaveAndClosedLoopThermalDriftTracking) {
    const auto cobot_yaml = WriteUr10eCobotYaml();
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(cobot_yaml.string()), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "home-cobot"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    EXPECT_TRUE(runner.IsHomed());

    ASSERT_EQ(runner.StartJogJoint(0, 0.04, 0.20, "jog-j0"), MotionStatus::OK);
    for (int i = 0; i < 6000 && runner.State() != RunnerState::IDLE; ++i) {
        if ((i % 100) == 0) ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    }
    ASSERT_EQ(runner.StartJogCartesian(15.0, -10.0, 8.0, 0.20, "jog-cart"), MotionStatus::OK);
    for (int i = 0; i < 6000 && runner.State() != RunnerState::IDLE; ++i) {
        if ((i % 100) == 0) ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    }
    EXPECT_EQ(runner.State(), RunnerState::IDLE);

    JobManager jobs(runner);
    const ToolFrameSnapshot tool{"torch_cobot", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    ASSERT_EQ(jobs.SetActiveToolSnapshot(tool), JobStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    robotcore::kinematics::FkTransform fk0{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
        runner.Package().kinematics, runner.CurrentJointPositions(), tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk0));
    const auto quat0 = FkToQuatWxyz(fk0);

    WaypointJob wp_job{"cobot_cart_job", "ur10e_cobot_weld", "torch_cobot", "base",
        {{WaypointKind::CARTESIAN, {}, {fk0[3] + 35.0, fk0[7] + 20.0, fk0[11] - 15.0}, quat0, 0.40},
         {WaypointKind::CARTESIAN, {}, {fk0[3], fk0[7], fk0[11]}, quat0, 0.40}}};
    ASSERT_EQ(jobs.LoadAndPreflightJob(wp_job, "wp-cobot"), JobStatus::OK);
    ASSERT_EQ(jobs.StartJob(false, "wp-cobot-run"), JobStatus::OK);
    ASSERT_EQ(jobs.RunJobUntilHalted(30000ULL), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::COMPLETED);

    const auto q_weld_start = runner.CurrentJointPositions();
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
        runner.Package().kinematics, q_weld_start, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk0));
    const robotcore::trajectory::CartesianPose p_start{{fk0[3], fk0[7], fk0[11]}, FkToQuatWxyz(fk0)};
    const robotcore::trajectory::CartesianPose p_mid{{fk0[3], fk0[7] + 30.0, fk0[11]}, p_start.quat_wxyz};
    const robotcore::trajectory::CartesianPose p_end{{fk0[3] + 25.0, fk0[7] + 30.0, fk0[11]}, p_start.quat_wxyz};
    const robotcore::trajectory::CartesianPose p_arc_via{{fk0[3] + 35.0, fk0[7] + 40.0, fk0[11]}, p_start.quat_wxyz};
    const robotcore::trajectory::CartesianPose p_arc_end{{fk0[3] + 25.0, fk0[7] + 50.0, fk0[11]}, p_start.quat_wxyz};

    for (auto pat : {WeavePattern::TRIANGULAR, WeavePattern::SINUSOIDAL, WeavePattern::LINEAR,
                     WeavePattern::CIRCULAR, WeavePattern::FIGURE8, WeavePattern::CRESCENT}) {
        std::vector<WaypointSpec> wps;
        EXPECT_EQ(GenerateWeaveWaypoints({WaypointKind::CARTESIAN, {}, p_start.xyz_mm, p_start.quat_wxyz, 0.25},
                                         {WaypointKind::CARTESIAN, {}, p_mid.xyz_mm, p_mid.quat_wxyz, 0.25},
                                         {pat, 1.8, 12.0, {1.0, 0.0, 0.0}, 0.5}, runner.Package().safety, 30.0, false, wps), WeldStatus::OK);
        EXPECT_GE(wps.size(), 4u);
    }

    PathConfigAnalysis ana{};
    const auto t_ana0 = std::chrono::steady_clock::now();
    ASSERT_EQ(AnalyzeWeldPathConfig(runner.Package(), {p_start, p_mid, p_end}, q_weld_start, ana, 1.1), WeldPathPlanStatus::OK);
    const double ana_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_ana0).count();
    std::cout << "[TIMING] cobot_analyze_ms=" << ana_ms << "\n";
    EXPECT_TRUE(ana.valid);
    EXPECT_LT(ana_ms, 25.0);

    ContinuousWeldTrajectory cw_multi{}, cw_line{}, cw_ret{};
    ASSERT_EQ(PlanContinuousWeldPath(runner.Package(), p_start,
        {{WeldSegKind::MOVE_L, p_mid, {}, 18.0, 200.0, 1500.0, 6.0},
         {WeldSegKind::MOVE_L, p_end, {}, 18.0, 200.0, 1500.0, 0.0},
         {WeldSegKind::MOVE_C, p_arc_end, p_arc_via, 18.0, 180.0, 1200.0, 0.0}},
        q_weld_start, false, 0.0, cw_multi), WeldPathPlanStatus::OK);
    EXPECT_EQ(cw_multi.wrist_override_steps, 0u);

    const robotcore::trajectory::CartesianPose p_line_end{{fk0[3] + 80.0, fk0[7], fk0[11]}, p_start.quat_wxyz};
    ASSERT_EQ(PlanContinuousWeldPath(runner.Package(), p_start, {{WeldSegKind::MOVE_L, p_line_end, {}, 35.0, 180.0, 1200.0, 0.0}},
        q_weld_start, false, 0.0, cw_line), WeldPathPlanStatus::OK);
    ASSERT_EQ(PlanContinuousWeldPath(runner.Package(), p_line_end, {{WeldSegKind::MOVE_L, p_start, {}, 35.0, 180.0, 1200.0, 0.0}},
        cw_line.q_steps.back(), false, 0.0, cw_ret), WeldPathPlanStatus::OK);
    DiscreteStepTrajectory dseg1{cw_line.q_steps, cw_line.qd_steps, q_weld_start, runner.Package().safety.cycle_ns, false, true};
    DiscreteStepTrajectory dseg2{cw_ret.q_steps, cw_ret.qd_steps, cw_line.q_steps.back(), runner.Package().safety.cycle_ns, false, true};
    ASSERT_EQ(jobs.LoadContinuousSegmentsJob("cobot_live_seam", "ur10e_cobot_weld", "torch_cobot", {dseg1, dseg2}, "seam-load"), JobStatus::OK);
    ASSERT_EQ(jobs.StartJob(false, "seam-start"), JobStatus::OK);

    LiveSeamTrackerSupervisor sup;
    ASSERT_TRUE(sup.Configure({true, true, 5.0, 5.0, 20.0, 150000000ULL}, runner.Package().safety.allow_seam_offset));
    const std::array<double, 3> tangent{1.0, 0.0, 0.0}, normal{0.0, 0.0, 1.0};

    double max_tracked_dy_mm = 0.0, min_tracked_dz_mm = 0.0;
    bool paused_once = false;
    const std::size_t seg1_nom = cw_line.q_steps.size();
    for (int step = 0; step < 20000 && jobs.State() != JobState::COMPLETED; ++step) {
        const uint64_t now_ns = runner.CurrentTimeNs();
        const bool in_seg2 = (jobs.Progress().current_segment == 1u);
        const bool inject_lost = (!in_seg2 && step > static_cast<int>(seg1_nom * 0.75));
        sup.IngestProposal({now_ns, 2.5, -1.5, inject_lost ? 0.0 : 0.95, inject_lost ? 4u : 0u, !inject_lost, inject_lost, true});
        const auto dec = sup.Evaluate(now_ns, runner.State() == RunnerState::TRAJECTORY_ACTIVE, true, in_seg2 ? std::array<double, 3>{-1.0, 0.0, 0.0} : tangent, normal);
        ASSERT_EQ(runner.SetActiveSeamOffset(dec.apply_rt_offset, dec.base_offset_mm_rad), MotionStatus::OK);
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);

        const auto st = runner.ActiveSeamState();
        for (std::size_t j = 0; j < 6; ++j) EXPECT_LE(std::fabs(st.active_dqd_rad_s[j]), 0.20 * runner.Package().safety.qd_max[j] + 1e-6);
        robotcore::kinematics::FkTransform cur_fk{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
            runner.Package().kinematics, runner.CurrentJointPositions(), tool.tcp_xyz_mm, tool.tcp_rpy_rad, cur_fk));
        max_tracked_dy_mm = std::max(max_tracked_dy_mm, cur_fk[7] - fk0[7]);
        min_tracked_dz_mm = std::min(min_tracked_dz_mm, cur_fk[11] - fk0[11]);

        if (!paused_once && step == 450 && max_tracked_dy_mm > 2.0) {
            paused_once = true;
            ASSERT_EQ(jobs.PauseJob("seam-pause"), JobStatus::OK);
            ASSERT_EQ(jobs.RunJobUntilHalted(2000ULL), JobStatus::OK);
            ASSERT_EQ(jobs.State(), JobState::PAUSED);
            EXPECT_FALSE(runner.ActiveSeamState().active);
            for (int idle_c = 0; idle_c < 50; ++idle_c) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            ASSERT_EQ(jobs.ResumeJob("seam-resume"), JobStatus::OK);
        }
    }
    EXPECT_TRUE(paused_once);
    EXPECT_EQ(jobs.State(), JobState::COMPLETED);
    EXPECT_EQ(runner.LastViolationCode(), RT_V_NONE);
    EXPECT_NEAR(max_tracked_dy_mm, 2.5, 0.15);
    EXPECT_NEAR(min_tracked_dz_mm, -1.5, 0.15);
    EXPECT_FALSE(runner.ActiveSeamState().active);
}

TEST(MultiRobotIkAndSeamFuzzAndTiming, Fuzz5kProposalsAndSupervisorLatency) {
    LiveSeamTrackerSupervisor sup;
    ASSERT_TRUE(sup.Configure({true, true, 5.0, 5.0, 25.0, 150000000ULL}, true));
    std::mt19937_64 rng(0xB1540004ULL);
    std::uniform_real_distribution<double> u_off(-25.0, 25.0), u_vec(-2.0, 2.0);

    uint64_t now_ns = 10000000ULL;
    for (int i = 0; i < 5000; ++i) {
        now_ns += (i % 9 == 0) ? 200000000ULL : 1000000ULL;
        SeamSensorProposalInput p{
            (i % 17 == 0) ? (now_ns + 5000000ULL) : now_ns,
            (i % 29 == 0) ? std::numeric_limits<double>::quiet_NaN() : u_off(rng),
            (i % 31 == 0) ? std::numeric_limits<double>::infinity() : u_off(rng),
            0.85, 0u, (i % 5 != 0), (i % 7 == 0), (i % 13 != 0)};
        sup.IngestProposal(p);
        const std::array<double, 3> t = (i % 23 == 0) ? std::array<double, 3>{0, 0, 0} : std::array<double, 3>{u_vec(rng), u_vec(rng), u_vec(rng)};
        const std::array<double, 3> n = (i % 19 == 0) ? t : std::array<double, 3>{u_vec(rng), u_vec(rng), u_vec(rng)};
        const auto d = sup.Evaluate(now_ns, (i % 4 != 0), (i % 3 != 0), t, n);
        for (float v : d.base_offset_mm_rad) { ASSERT_TRUE(std::isfinite(v)); if (!d.apply_rt_offset) ASSERT_EQ(v, 0.0f); }
        ASSERT_LE(std::hypot(d.base_offset_mm_rad[0], std::hypot(d.base_offset_mm_rad[1], d.base_offset_mm_rad[2])), 5.0 + 1e-5);
    }

    std::vector<double> us_samples; us_samples.reserve(2000);
    const std::array<double, 3> tx{1.0, 0.0, 0.0}, nz{0.0, 0.0, 1.0};
    for (int i = 0; i < 2000; ++i) {
        now_ns += 1000000ULL;
        sup.IngestProposal({now_ns, 1.8, -1.2, 0.95, 0u, true, false, true});
        const auto t0 = std::chrono::steady_clock::now();
        const auto d = sup.Evaluate(now_ns, true, true, tx, nz);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_TRUE(d.apply_rt_offset);
        us_samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us_samples.begin(), us_samples.end());
    std::cout << "[TIMING] supervisor_eval_p50_us=" << us_samples[1000] << " p99_us=" << us_samples[1980] << "\n";
    EXPECT_LT(us_samples[1980], 20.0);
}
