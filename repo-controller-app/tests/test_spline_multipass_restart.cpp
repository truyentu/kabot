#include "robotcontroller/planning/SplineMultiPassAndRestartPlanner.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <vector>
namespace {
using namespace robotcontroller;
robotcore::config::RobotPackage LoadPkg(bool with_positioner, bool offset_wrist = false, const char* ik_mode = "auto") {
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b18_u5_pkg_" + std::to_string(ticks));
    std::filesystem::create_directories(dir);
    const auto p = dir / "robot.yaml";
    {
        std::ofstream out(p, std::ios::binary | std::ios::trunc);
        out << "name: " << (with_positioner ? "ma2010_d500_8axis" : (offset_wrist ? "cobot_offset_6ax" : "ma2010_6axis"))
            << "\nkinematics: {convention: standard_dh, ik_solver: " << ik_mode << ", wrist_type: " << (offset_wrist ? "offset" : "spherical")
            << ", tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
            << "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
            << "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j5, revolute: true, dh: {a_mm: " << (offset_wrist ? 35 : 0) << ", alpha_deg: 90, d_mm: " << (offset_wrist ? 45 : 0) << ", theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n";
        if (with_positioner) {
            out << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: ["
                << "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},"
                << "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n";
        }
        out << "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    }
    robotcore::config::RobotPackage pkg{}; EXPECT_TRUE(robotcore::config::LoadRobotPackage(p.string(), pkg).ok); return pkg;
}
std::array<double, 11> HomeQ11(const robotcore::config::RobotPackage& pkg) {
    std::array<double, 11> q{}; for (std::size_t i = 0; i < 6u; ++i) q[i] = pkg.kinematics.home_position[i]; return q;
}
std::vector<std::array<double, 3>> MakeCurvedKnotsWp() {
    std::vector<std::array<double, 3>> k;
    for (int i = 0; i < 5; ++i) { const double th = -0.35 + 0.175 * static_cast<double>(i); k.push_back({110.0 * std::cos(th) - 90.0, 110.0 * std::sin(th), 30.0}); }
    return k;
}
}  // namespace

TEST(SplineMultiPassRestartUnit, CurvedSplineConstVelPayloadDeratingWeaveAnd6AxisPlusOffsetWristDispatch) {
    const auto pkg8 = LoadPkg(true);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8); const auto knots = MakeCurvedKnotsWp();
    planning::CurvedSplinePlannerConfig cfg{}; planning::CurvedSplinePlanOutput full_out{}, derated_out{}, weave_out{}; welding::WeaveConfig no_wv{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, no_wv, q0, 45.0, false, cfg, full_out), jobs::MotionStatus::OK);
    EXPECT_GT(full_out.spline_arc_length_mm, 70.0);
    EXPECT_NEAR(full_out.effective_const_vel_mm_s, 45.0, 1.0);
    EXPECT_LT(full_out.max_gravity_residual_deg, 2.5);
    EXPECT_LT(full_out.seam_start_step, full_out.seam_end_step);

    cfg.payload_velocity_scale = 0.50; cfg.payload_accel_jerk_scale = 0.25;
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, no_wv, q0, 45.0, false, cfg, derated_out), jobs::MotionStatus::OK);
    EXPECT_LE(derated_out.effective_const_vel_mm_s, 22.6);
    EXPECT_GT(derated_out.seam_start_step, full_out.seam_start_step * 13u / 10u);  // Approach PTP bridge also derated
    EXPECT_GT(derated_out.seam_end_step - derated_out.seam_start_step, (full_out.seam_end_step - full_out.seam_start_step) * 17u / 10u);

    cfg.payload_velocity_scale = 0.10;
    EXPECT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, no_wv, q0, 45.0, false, cfg, derated_out), jobs::MotionStatus::SAFETY_REJECTED);
    cfg = {}; welding::WeaveConfig wv{}; wv.pattern = welding::WeavePattern::SINUSOIDAL; wv.amplitude_mm = 2.0; wv.wavelength_mm = 10.0;
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, wv, q0, 35.0, false, cfg, weave_out), jobs::MotionStatus::OK);

    const auto pkg6 = LoadPkg(false);
    const jobs::ToolFrameSnapshot tool6{"torch_default", "base", pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad};
    const auto q6_0 = HomeQ11(pkg6);
    const std::vector<std::array<double, 3>> knots6{{-920.0, -60.0, 960.0}, {-940.0, -20.0, 965.0}, {-940.0, 20.0, 965.0}, {-920.0, 60.0, 960.0}};
    planning::CurvedSplinePlanOutput out6{}, out_cobot{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg6, tool6, nullptr, knots6, {0.0, 0.0, 1.0}, no_wv, q6_0, 40.0, true, cfg, out6), jobs::MotionStatus::OK);
    EXPECT_LE(out6.max_tcp_speed_mm_s, 250.0);
    EXPECT_EQ(out6.trajectory.num_joints, 6);

    auto bad_pkg6 = pkg6; bad_pkg6.safety.cycle_ns = 0ULL;  // Malformed 6-axis SafetyConfig must fail closed (no UB)
    EXPECT_EQ(planning::PlanCurvedSplineWeldJob(bad_pkg6, tool6, nullptr, knots6, {0.0, 0.0, 1.0}, no_wv, q6_0, 40.0, true, cfg, out6), jobs::MotionStatus::INVALID_CONFIG);

    const auto pkg_cobot = LoadPkg(false, true, "auto");  // Offset-wrist numerical IK ADR-005 dispatch
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg_cobot, tool6, nullptr, knots6, {0.0, 0.0, 1.0}, no_wv, q6_0, 35.0, true, cfg, out_cobot), jobs::MotionStatus::OK);
    auto bad_cobot = pkg_cobot; bad_cobot.kinematics.ik_solver = robotcore::kinematics::IKSolverType::ANALYTICAL;
    EXPECT_EQ(planning::PlanCurvedSplineWeldJob(bad_cobot, tool6, nullptr, knots6, {0.0, 0.0, 1.0}, no_wv, q6_0, 35.0, true, cfg, out_cobot), jobs::MotionStatus::INVALID_CONFIG);
}

TEST(SplineMultiPassRestartProperty, MultiPassLayersAdr004TrimZonesCollisionAndKss616BackwardOverlapRestart) {
    const auto pkg8 = LoadPkg(true);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8); const auto knots = MakeCurvedKnotsWp();
    const std::vector<planning::GroovePassSpec> passes{
        {1, planning::GrooveLayerRole::ROOT, 0.0, 1.2, -0.10, -0.05, 0.0, false},
        {2, planning::GrooveLayerRole::FILL, -1.8, 3.8, 0.0, 0.05, 1.6, true},
        {3, planning::GrooveLayerRole::CAP, 0.0, 6.2, 0.10, 0.12, 2.4, false}};
    planning::CurvedSplinePlannerConfig cfg{}; cfg.min_interpass_bridge_steps = 250;
    planning::MultiPassGroovePlanOutput mp_out{}, rej_out{};
    welding::WeaveConfig base_wv{}; base_wv.pattern = welding::WeavePattern::SINUSOIDAL; base_wv.wavelength_mm = 10.0;
    ASSERT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, passes, base_wv, q0, 40.0, false, cfg, mp_out), jobs::MotionStatus::OK);
    ASSERT_EQ(mp_out.seam_windows.size(), 3u);
    ASSERT_EQ(mp_out.pass_windows.size(), 3u);
    EXPECT_GE(mp_out.seam_windows[1].start_step - mp_out.seam_windows[0].end_step, 250u);
    EXPECT_GE(mp_out.seam_windows[2].start_step - mp_out.seam_windows[1].end_step, 250u);

    auto bad_trim = passes; bad_trim[1].travel_speed_trim_ratio = 0.25;
    EXPECT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, bad_trim, base_wv, q0, 40.0, false, cfg, rej_out), jobs::MotionStatus::SAFETY_REJECTED);
    auto bad_order = passes; std::swap(bad_order[0], bad_order[2]);
    EXPECT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, bad_order, base_wv, q0, 40.0, false, cfg, rej_out), jobs::MotionStatus::INVALID_ARGUMENT);

    const auto& q_mid = mp_out.trajectory.q_steps[mp_out.seam_windows[0].start_step + 10u];
    robotcore::kinematics::FkTransform fk_m{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg8.kinematics, {q_mid[0], q_mid[1], q_mid[2], q_mid[3], q_mid[4], q_mid[5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_m));
    planning::ValidatedSceneView scene{}; scene.valid = true; scene.scene_revision = 1; scene.ts_ns = 1000ULL;
    scene.obstacles_base.push_back({"pos_fixture_clamp", "fixture", {fk_m[3], fk_m[7], fk_m[11]}, {45.0, 45.0, 45.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
    EXPECT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, passes, base_wv, q0, 40.0, false, cfg, rej_out, &scene, 1000ULL), jobs::MotionStatus::SAFETY_REJECTED);

    robotcore::safety::WorkspaceZoneSetPod zones{}; zones.cartesian_count = 1; zones.cartesian[0].id = 3; zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
    zones.cartesian[0].min_xyz_mm = {-2500.0, -2500.0, -2500.0}; zones.cartesian[0].max_xyz_mm = {2500.0, 2500.0, 2500.0};
    EXPECT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, passes, base_wv, q0, 40.0, false, cfg, rej_out, nullptr, 0ULL, {}, &zones), jobs::MotionStatus::SAFETY_REJECTED);

    const std::size_t k_halt = (mp_out.seam_windows[1].start_step + 2u * mp_out.seam_windows[1].end_step) / 3u;
    auto q_halt = mp_out.trajectory.q_steps[k_halt]; q_halt[2] += 4.0e-4;  // Nonzero sub-mrad halt error blended smoothly
    planning::BackwardRetraceRequest breq{k_halt, 18.0, 45.0, false, true}; planning::BackwardRetraceOutput bout{};
    EXPECT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, mp_out.trajectory, q_halt, true, breq, bout, &pos), jobs::MotionStatus::MODE_FORBIDDEN);
    breq.warning_acknowledged = true;
    EXPECT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, mp_out.trajectory, q_halt, false, breq, bout, &pos), jobs::MotionStatus::MODE_FORBIDDEN);
    breq.arc_is_off = false;
    EXPECT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, mp_out.trajectory, q_halt, true, breq, bout, &pos), jobs::MotionStatus::SAFETY_REJECTED);
    breq.arc_is_off = true; breq.t1_retrace_speed_mm_s = 265.0;
    EXPECT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, mp_out.trajectory, q_halt, true, breq, bout, &pos), jobs::MotionStatus::MODE_FORBIDDEN);
    auto bad_cycle_traj = mp_out.trajectory; bad_cycle_traj.cycle_ns = 2000000ULL; breq.t1_retrace_speed_mm_s = 45.0;
    EXPECT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, bad_cycle_traj, q_halt, true, breq, bout, &pos), jobs::MotionStatus::INVALID_ARGUMENT);

    ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, mp_out.trajectory, q_halt, true, breq, bout, &pos), jobs::MotionStatus::OK);
    EXPECT_LT(bout.overlap_step, k_halt); EXPECT_GE(bout.actual_retrace_mm, 18.0); EXPECT_LE(bout.max_tcp_speed_mm_s, 250.0);
    planning::MultiAxisStepExecutor ex_bwd{}, ex_rst{};
    EXPECT_EQ(ex_bwd.Init(pkg8, bout.retrace_trajectory, q_halt, true, 1.0), jobs::MotionStatus::OK);

    auto q_ov = bout.retrace_trajectory.q_steps.back(); q_ov[1] -= 4.0e-4;
    planning::SeamOverlapRestartOutput rout{}, short_rout{};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, mp_out.trajectory, mp_out.seam_windows, k_halt, bout.overlap_step, q_ov, rout, &pos), jobs::MotionStatus::OK);
    EXPECT_NEAR(rout.overlap_distance_mm, bout.actual_retrace_mm, 0.5);
    ASSERT_GE(rout.shifted_windows.size(), 2u);
    for (const auto& sw : rout.shifted_windows) { EXPECT_LT(sw.start_step, sw.end_step); EXPECT_LT(sw.end_step, rout.restart_trajectory.q_steps.size()); }
    EXPECT_EQ(ex_rst.Init(pkg8, rout.restart_trajectory, q_ov, false, 1.0), jobs::MotionStatus::OK);

    // Short-tail rem <= 44 branch (200 mm/s = 0.20 mm/step -> 38 steps = 7.6 mm overlap) + window mapping check
    planning::CurvedSplinePlanOutput fast_out{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, {}, q0, 200.0, false, cfg, fast_out), jobs::MotionStatus::OK);
    planning::MultiAxisStepTrajectory tail_src = fast_out.trajectory;
    const std::size_t cut_end = (fast_out.seam_start_step + fast_out.seam_end_step) / 2u;
    ASSERT_GT(cut_end, 45u);
    tail_src.q_steps.resize(cut_end + 1u); tail_src.qd_steps.resize(cut_end + 1u); tail_src.qd_steps.back() = {};
    const std::size_t sh_ov = cut_end - 40u, sh_halt = cut_end - 2u;
    const std::vector<planning::SeamStepWindow> sh_wins{{"tail_seam", 0, sh_ov + 2u, cut_end - 1u, false}};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, tail_src, sh_wins, sh_halt, sh_ov, tail_src.q_steps[sh_ov], short_rout, &pos), jobs::MotionStatus::OK);
    ASSERT_EQ(short_rout.shifted_windows.size(), 1u);
    EXPECT_GT(short_rout.shifted_windows[0].end_step, short_rout.restart_trajectory.q_steps.size() / 2u);
}

TEST(SplineMultiPassRestartFuzz, TwoThousandMutatedAdversarialInputsAcrossAllFourApisFailClosed) {
    const auto pkg8 = LoadPkg(true), pkg6 = LoadPkg(false);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8); const auto knots = MakeCurvedKnotsWp();
    planning::CurvedSplinePlannerConfig cfg{}; planning::CurvedSplinePlanOutput base_plan{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, {}, q0, 45.0, false, cfg, base_plan), jobs::MotionStatus::OK);
    std::mt19937_64 rng(20261128ULL);
    for (std::size_t i = 0; i < 2000u; ++i) {
        const uint64_t r = rng(); const double noise = static_cast<double>(r % 1000u) * 0.01;
        if (i % 4u == 0u) {
            planning::CurvedSplinePlanOutput co{}; auto bad_cfg = cfg; auto bad_pkg = (r & 1u) ? pkg8 : pkg6;
            if ((r & 3u) == 0u) bad_pkg.safety.cycle_ns = 0ULL;
            bad_cfg.payload_velocity_scale = ((r & 4u) != 0u) ? std::numeric_limits<double>::quiet_NaN() : (0.01 + 0.22 * ((r % 10u) / 10.0));
            EXPECT_NE(planning::PlanCurvedSplineWeldJob(bad_pkg, tool, (r & 1u) ? &pos : nullptr, knots, {0, 0, 1}, {}, q0, 20.0 + noise, (r & 8u) != 0u, bad_cfg, co), jobs::MotionStatus::OK);
        } else if (i % 4u == 1u) {
            planning::MultiPassGroovePlanOutput mo{};
            std::vector<planning::GroovePassSpec> bp{{1, (r & 1u) ? planning::GrooveLayerRole::CAP : planning::GrooveLayerRole::ROOT, noise, 1.0, 0.25 + 0.01 * noise, 0.0, 0.0, false}};
            EXPECT_NE(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0, 0, 1}, bp, {}, q0, ((r & 2u) ? -5.0 : 40.0), false, cfg, mo), jobs::MotionStatus::OK);
        } else if (i % 4u == 2u) {
            planning::BackwardRetraceOutput bo{}; auto bad_tr = base_plan.trajectory; if ((r & 1u) != 0u) bad_tr.cycle_ns = 2000000ULL;
            const std::size_t kh = static_cast<std::size_t>(r % (base_plan.trajectory.q_steps.size() + 25u));
            const double dist = ((r & 2u) != 0u) ? (0.5 + (r % 4u)) : (85.0 + noise), spd = ((r & 4u) != 0u) ? (255.0 + noise) : 40.0;
            planning::BackwardRetraceRequest br{kh, dist, spd, (r & 8u) == 0u ? false : ((r & 1u) != 0u), (r & 16u) != 0u};
            EXPECT_NE(planning::PlanBackwardOnSeamPath(pkg8, tool, bad_tr, q0, (r & 32u) != 0u, br, bo, &pos), jobs::MotionStatus::OK);
        } else {
            planning::SeamOverlapRestartOutput ro{};
            const std::size_t ov = static_cast<std::size_t>(1u + (r % 50u)), hl = (r & 1u) ? (ov - 1u) : (ov + 1u);
            std::vector<planning::SeamStepWindow> bw{{"bad_win", 0, 50u, 10u, false}};
            EXPECT_NE(planning::BuildSeamOverlapRestartPlan(pkg8, tool, base_plan.trajectory, (r & 2u) ? bw : std::vector<planning::SeamStepWindow>{}, hl, ov, q0, ro, &pos), jobs::MotionStatus::OK);
        }
    }
}

TEST(SplineMultiPassRestartTiming, CurvedSplineAndBackwardRetraceMedianWithinBudget) {
    const auto pkg8 = LoadPkg(true);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8); const auto knots = MakeCurvedKnotsWp(); planning::CurvedSplinePlannerConfig cfg{};
    planning::CurvedSplinePlanOutput warm{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, {}, q0, 45.0, false, cfg, warm), jobs::MotionStatus::OK);
    std::vector<double> sp_ms, bw_ms;
    const std::size_t kh = (warm.seam_start_step + warm.seam_end_step) / 2u;
    for (int i = 0; i < 5; ++i) {
        const auto t0 = std::chrono::steady_clock::now(); planning::CurvedSplinePlanOutput ts{};
        ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, {}, q0, 45.0, false, cfg, ts), jobs::MotionStatus::OK);
        sp_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const auto tb0 = std::chrono::steady_clock::now(); planning::BackwardRetraceOutput tb{};
        ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, warm.trajectory, warm.trajectory.q_steps[kh], true, {kh, 12.0, 45.0, true, true}, tb, &pos), jobs::MotionStatus::OK);
        bw_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tb0).count());
    }
    std::sort(sp_ms.begin(), sp_ms.end()); std::sort(bw_ms.begin(), bw_ms.end());
    EXPECT_LT(sp_ms[2], 120.0);
    EXPECT_LT(bw_ms[2], 80.0);
}

TEST(SplineMultiPassRestartUnit, AdaptiveOverlapRestartAcrossSteepInterpassBridgeQErrShortTailAndPayloadDerating) {
    const auto pkg8 = LoadPkg(true);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8);
    // Curved pipe groove matching B21-DEBT-02 multi-pass scenario (55 mm/s, 160-step interpass bridge, weave on Pass 2)
    std::vector<std::array<double, 3>> knots;
    for (int i = 0; i < 6; ++i) {
        const double a = -0.30 + 0.12 * static_cast<double>(i);
        knots.push_back({80.0 * (std::cos(a) - 1.0), 80.0 * std::sin(a), 18.0 + 3.0 * std::sin(2.0 * a)});
    }
    const std::vector<planning::GroovePassSpec> passes{
        {1, planning::GrooveLayerRole::ROOT, 0.0, 0.0, 0.0, 0.0, 0.8, false},
        {2, planning::GrooveLayerRole::CAP, 0.0, 2.5, -0.08, 0.06, 1.8, true}};
    planning::CurvedSplinePlannerConfig cfg{}; cfg.min_interpass_bridge_steps = 160u;
    welding::WeaveConfig base_wv{}; base_wv.pattern = welding::WeavePattern::SINUSOIDAL; base_wv.wavelength_mm = 10.0;
    planning::MultiPassGroovePlanOutput mp_out{};
    ASSERT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, passes, base_wv, q0, 55.0, false, cfg, mp_out), jobs::MotionStatus::OK);
    ASSERT_EQ(mp_out.seam_windows.size(), 2u);
    const auto& src = mp_out.trajectory;
    const std::size_t w0_end = mp_out.seam_windows[0].end_step, w1_start = mp_out.seam_windows[1].start_step;
    ASSERT_LT(w0_end + 160u, w1_start);

    // Find peak-velocity step inside the interpass retract/bridge (exact B21-DEBT-02 steep transition zone)
    std::size_t peak_step = w0_end + 20u;
    double peak_ratio = 0.0;
    for (std::size_t k = w0_end; k < w1_start; ++k) {
        double r = 0.0;
        for (int j = 0; j < 8; ++j) r = std::max(r, std::fabs(src.qd_steps[k][static_cast<std::size_t>(j)]) / pkg8.safety.qd_max[static_cast<std::size_t>(j)]);
        if (r > peak_ratio) { peak_ratio = r; peak_step = k; }
    }
    ASSERT_GT(peak_ratio, 0.03) << "Expected nontrivial retract/bridge joint velocity in interpass leg";

    // Also test a high-velocity non-reversed interpass PTP bridge (fly-back across the groove)
    const std::vector<planning::GroovePassSpec> flyback_passes{
        {1, planning::GrooveLayerRole::ROOT, 0.0, 0.0, 0.0, 0.0, 0.8, false},
        {2, planning::GrooveLayerRole::CAP, 0.0, 2.5, 0.0, 0.0, 1.6, false}};
    planning::MultiPassGroovePlanOutput fb_out{};
    ASSERT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, flyback_passes, base_wv, q0, 55.0, false, cfg, fb_out), jobs::MotionStatus::OK);
    const auto& fb_src = fb_out.trajectory;
    std::size_t fb_peak = fb_out.seam_windows[0].end_step + 20u;
    double fb_peak_ratio = 0.0;
    for (std::size_t k = fb_out.seam_windows[0].end_step; k < fb_out.seam_windows[1].start_step; ++k) {
        double r = 0.0;
        for (int j = 0; j < 8; ++j) r = std::max(r, std::fabs(fb_src.qd_steps[k][static_cast<std::size_t>(j)]) / pkg8.safety.qd_max[static_cast<std::size_t>(j)]);
        if (r > fb_peak_ratio) { fb_peak_ratio = r; fb_peak = k; }
    }
    ASSERT_GT(fb_peak_ratio, 0.05);
    auto q_fb = fb_src.q_steps[fb_peak]; q_fb[0] += 9.0e-4; q_fb[2] -= 9.0e-4;
    planning::SeamOverlapRestartOutput fb_rst{};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, fb_src, fb_out.seam_windows, std::min(fb_src.q_steps.size() - 2u, fb_peak + 140u), fb_peak, q_fb, fb_rst, &pos), jobs::MotionStatus::OK);
    planning::MultiAxisStepExecutor fb_ex{};
    EXPECT_EQ(fb_ex.Init(pkg8, fb_rst.restart_trajectory, q_fb, false, 1.0), jobs::MotionStatus::OK);

    // High-velocity approach PTP segment (>15% qd_max): mathematically impossible at fixed h_ramp=40 -> proves adaptive h_ramp > 40 fires
    std::size_t ptp_peak = 20u;
    double ptp_peak_ratio = 0.0;
    for (std::size_t k = 20u; k < fb_out.seam_windows[0].start_step; ++k) {
        double r = 0.0;
        for (int j = 0; j < 8; ++j) r = std::max(r, std::fabs(fb_src.qd_steps[k][static_cast<std::size_t>(j)]) / pkg8.safety.qd_max[static_cast<std::size_t>(j)]);
        if (r > ptp_peak_ratio) { ptp_peak_ratio = r; ptp_peak = k; }
    }
    ASSERT_GT(ptp_peak_ratio, 0.15) << "Expected >15% qd_max on approach PTP bridge";
    std::size_t ptp_halt = ptp_peak + 20u;
    while (ptp_halt + 1u < fb_src.q_steps.size() && ptp_halt < ptp_peak + 160u) {
        robotcore::kinematics::FkTransform fk_a{}, fk_b{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg8.kinematics, {fb_src.q_steps[ptp_peak][0], fb_src.q_steps[ptp_peak][1], fb_src.q_steps[ptp_peak][2], fb_src.q_steps[ptp_peak][3], fb_src.q_steps[ptp_peak][4], fb_src.q_steps[ptp_peak][5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_a));
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg8.kinematics, {fb_src.q_steps[ptp_halt][0], fb_src.q_steps[ptp_halt][1], fb_src.q_steps[ptp_halt][2], fb_src.q_steps[ptp_halt][3], fb_src.q_steps[ptp_halt][4], fb_src.q_steps[ptp_halt][5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_b));
        const double dist = std::hypot(fk_b[3] - fk_a[3], std::hypot(fk_b[7] - fk_a[7], fk_b[11] - fk_a[11]));
        if (dist >= 12.0) break;
        ++ptp_halt;
    }
    auto q_ptp = fb_src.q_steps[ptp_peak]; q_ptp[1] += 8.5e-4;
    planning::SeamOverlapRestartOutput ptp_rst{};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, fb_src, fb_out.seam_windows, ptp_halt, ptp_peak, q_ptp, ptp_rst, &pos), jobs::MotionStatus::OK);
    EXPECT_EQ(fb_ex.Init(pkg8, ptp_rst.restart_trajectory, q_ptp, false, 1.0), jobs::MotionStatus::OK);
    EXPECT_GT(ptp_rst.restart_trajectory.q_steps.size(), (fb_src.q_steps.size() - 1u - ptp_peak) + 41u);
    // MAJOR-1 regression (A): decoupled q_err blend window vanishes in ~80 ms even when h_ramp > 40, and does not falsely trigger SAFETY_REJECTED near q_max
    auto pkg_tight_lim = pkg8;
    const double q1_peak_end = std::max(fb_src.q_steps[ptp_peak][1], fb_src.q_steps[ptp_peak + 20u][1]);
    double q1_max_all = q1_peak_end;
    for (std::size_t k = ptp_peak; k < fb_src.q_steps.size(); ++k) q1_max_all = std::max(q1_max_all, fb_src.q_steps[k][1]);
    pkg_tight_lim.safety.q_max[1] = std::max(q1_max_all + 2.5e-4, fb_src.q_steps[ptp_peak][1] + 9.0e-4);
    planning::SeamOverlapRestartOutput tight_lim_rst{};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg_tight_lim, tool, fb_src, fb_out.seam_windows, ptp_halt, ptp_peak, q_ptp, tight_lim_rst, &pos), jobs::MotionStatus::OK);
    EXPECT_EQ(fb_ex.Init(pkg_tight_lim, tight_lim_rst.restart_trajectory, q_ptp, false, 1.0), jobs::MotionStatus::OK);
    // MAJOR-1 regression (B): DoubleSScalar fallback on a longer rem (420 steps, forced by tight qdd_max) converges q_err within s_err (<= 240 ms) instead of dragging across rem
    planning::MultiAxisStepTrajectory long_ds = fb_src;
    const std::size_t ds_end = std::min(fb_src.q_steps.size() - 1u, ptp_peak + 420u);
    long_ds.q_steps.resize(ds_end + 1u); long_ds.qd_steps.resize(ds_end + 1u); long_ds.qd_steps.back() = {};
    auto pkg_force_ds = pkg8;
    for (int j = 0; j < 8; ++j) pkg_force_ds.safety.qdd_max[static_cast<std::size_t>(j)] *= 0.35;
    planning::SeamOverlapRestartOutput ds_rst{};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg_force_ds, tool, long_ds, {{"ds_win", 0, ptp_peak + 5u, ds_end - 2u, false}}, ptp_halt, ptp_peak, q_ptp, ds_rst, &pos), jobs::MotionStatus::OK);
    EXPECT_EQ(fb_ex.Init(pkg_force_ds, ds_rst.restart_trajectory, q_ptp, false, 1.0), jobs::MotionStatus::OK);
    ASSERT_GT(ds_rst.restart_trajectory.q_steps.size(), 300u);
    // Verify q_err (+8.5e-4 rad on j1) has vanished well before the midpoint of the DoubleSScalar trajectory (L_inf across all 8 joints against source curve)
    const std::size_t mid_k = ds_rst.restart_trajectory.q_steps.size() / 2u;
    double min_dist_q8 = 1.0;
    for (std::size_t k = ptp_peak; k <= ds_end; ++k) {
        double d8 = 0.0;
        for (int j = 0; j < 8; ++j) d8 = std::max(d8, std::fabs(ds_rst.restart_trajectory.q_steps[mid_k][static_cast<std::size_t>(j)] - long_ds.q_steps[k][static_cast<std::size_t>(j)]));
        min_dist_q8 = std::min(min_dist_q8, d8);
    }
    EXPECT_LT(min_dist_q8, 2.0e-4) << "q_err must not linger at midpoint of DoubleSScalar fallback";

    // Direct steep-bridge overlap restart right at peak velocity + worst-case q_err = ±9.5e-4 rad
    std::size_t steep_halt = std::min(src.q_steps.size() - 2u, peak_step + 160u);
    auto q_steep = src.q_steps[peak_step]; q_steep[1] += 9.5e-4; q_steep[2] -= 9.5e-4; q_steep[6] += 8.0e-4;
    planning::SeamOverlapRestartOutput steep_out{};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, src, mp_out.seam_windows, steep_halt, peak_step, q_steep, steep_out, &pos), jobs::MotionStatus::OK);
    planning::MultiAxisStepExecutor ex{};
    EXPECT_EQ(ex.Init(pkg8, steep_out.restart_trajectory, q_steep, false, 1.0), jobs::MotionStatus::OK);
    ASSERT_GE(steep_out.shifted_windows.size(), 1u);

    // Also test end-of-Pass-1 -> retract lift retrace + overlap restart sweep (halted_step across w0_end..bridge)
    for (std::size_t kh : {w0_end - 10u, w0_end + 10u, w0_end + 60u, w0_end + 140u, peak_step + 40u}) {
        if (kh >= src.q_steps.size() - 10u) continue;
        planning::BackwardRetraceOutput bo{}; planning::SeamOverlapRestartOutput ro{};
        ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, src, src.q_steps[kh], true, {kh, 12.0, 45.0, true, true}, bo, &pos), jobs::MotionStatus::OK) << "kh=" << kh;
        auto q_ov = bo.retrace_trajectory.q_steps.back(); q_ov[0] -= 9.0e-4; q_ov[4] += 9.0e-4;
        ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, src, mp_out.seam_windows, kh, bo.overlap_step, q_ov, ro, &pos), jobs::MotionStatus::OK) << "kh=" << kh << " ov=" << bo.overlap_step;
        EXPECT_EQ(ex.Init(pkg8, ro.restart_trajectory, q_ov, false, 1.0), jobs::MotionStatus::OK) << "kh=" << kh;
    }

    // Fast steep short-tail (forces DoubleSScalar fallback on >15% qd_max PTP velocity with rem=38<=44 and nonzero q_err)
    planning::MultiAxisStepTrajectory short_steep = fb_src;
    const std::size_t cut_end = std::min(fb_src.q_steps.size() - 1u, ptp_peak + 38u);
    short_steep.q_steps.resize(cut_end + 1u); short_steep.qd_steps.resize(cut_end + 1u); short_steep.qd_steps.back() = {};
    const std::vector<planning::SeamStepWindow> sh_wins{{"steep_tail", 0, ptp_peak + 2u, cut_end - 1u, false}};
    planning::SeamOverlapRestartOutput sh_out{};
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, short_steep, sh_wins, cut_end - 1u, ptp_peak, q_ptp, sh_out, &pos), jobs::MotionStatus::OK);
    EXPECT_EQ(ex.Init(pkg8, sh_out.restart_trajectory, q_ptp, false, 1.0), jobs::MotionStatus::OK);
    ASSERT_EQ(sh_out.shifted_windows.size(), 1u);
    EXPECT_LT(sh_out.shifted_windows[0].start_step, sh_out.shifted_windows[0].end_step);
    EXPECT_LT(sh_out.shifted_windows[0].end_step, sh_out.restart_trajectory.q_steps.size());

    // 6-axis T1 trajectory + payload-derated 8-axis trajectory overlap restart
    const auto pkg6 = LoadPkg(false);
    const jobs::ToolFrameSnapshot tool6{"torch_default", "base", pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad};
    const std::vector<std::array<double, 3>> knots6{{-920.0, -60.0, 960.0}, {-940.0, -20.0, 965.0}, {-940.0, 20.0, 965.0}, {-920.0, 60.0, 960.0}};
    planning::CurvedSplinePlanOutput out6{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg6, tool6, nullptr, knots6, {0.0, 0.0, 1.0}, {}, HomeQ11(pkg6), 60.0, true, {}, out6), jobs::MotionStatus::OK);
    const std::size_t kh6 = out6.seam_end_step + 20u;
    planning::BackwardRetraceOutput bo6{}; planning::SeamOverlapRestartOutput ro6{};
    ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg6, tool6, out6.trajectory, out6.trajectory.q_steps[kh6], true, {kh6, 10.0, 40.0, true, true}, bo6), jobs::MotionStatus::OK);
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg6, tool6, out6.trajectory, {{"s6", 0, out6.seam_start_step, out6.seam_end_step, false}}, kh6, bo6.overlap_step, bo6.retrace_trajectory.q_steps.back(), ro6), jobs::MotionStatus::OK);
    EXPECT_LE(ro6.max_tcp_speed_mm_s, 250.0);
    EXPECT_EQ(ex.Init(pkg6, ro6.restart_trajectory, bo6.retrace_trajectory.q_steps.back(), true, 1.0), jobs::MotionStatus::OK);

    cfg.payload_velocity_scale = 0.65; cfg.payload_accel_jerk_scale = 0.45;
    planning::MultiPassGroovePlanOutput der_out{};
    ASSERT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, passes, base_wv, q0, 55.0, false, cfg, der_out), jobs::MotionStatus::OK);
    const std::size_t kh_der = der_out.seam_windows[0].end_step + 40u;
    planning::BackwardRetraceOutput bo_der{}; planning::SeamOverlapRestartOutput ro_der{};
    ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, der_out.trajectory, der_out.trajectory.q_steps[kh_der], true, {kh_der, 12.0, 45.0, true, true}, bo_der, &pos), jobs::MotionStatus::OK);
    ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, der_out.trajectory, der_out.seam_windows, kh_der, bo_der.overlap_step, bo_der.retrace_trajectory.q_steps.back(), ro_der, &pos), jobs::MotionStatus::OK);
    EXPECT_EQ(ex.Init(pkg8, ro_der.restart_trajectory, bo_der.retrace_trajectory.q_steps.back(), false, 1.0), jobs::MotionStatus::OK);
}

TEST(SplineMultiPassRestartProperty, DenseMultiPassOverlapRestartSweepPreservesShieldBoundsAndFailClosedZones) {
    const auto pkg8 = LoadPkg(true);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8); const auto knots = MakeCurvedKnotsWp();
    const std::vector<planning::GroovePassSpec> passes{
        {1, planning::GrooveLayerRole::ROOT, 0.0, 1.2, -0.10, -0.05, 0.0, false},
        {2, planning::GrooveLayerRole::FILL, -1.8, 3.8, 0.0, 0.05, 1.6, true},
        {3, planning::GrooveLayerRole::CAP, 0.0, 6.2, 0.10, 0.12, 2.4, false}};
    planning::CurvedSplinePlannerConfig cfg{}; cfg.min_interpass_bridge_steps = 200u;
    welding::WeaveConfig base_wv{}; base_wv.pattern = welding::WeavePattern::SINUSOIDAL; base_wv.wavelength_mm = 10.0;
    planning::MultiPassGroovePlanOutput mp{};
    ASSERT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, passes, base_wv, q0, 48.0, false, cfg, mp), jobs::MotionStatus::OK);
    const auto& src = mp.trajectory;
    const double dt_s = static_cast<double>(pkg8.safety.cycle_ns) * 1.0e-9;
    const std::size_t n_src = src.q_steps.size();
    std::size_t checked = 0u;
    for (std::size_t step_i = 0u; step_i < 16u; ++step_i) {
        const std::size_t kh = mp.seam_windows[0].start_step + ((n_src - 60u - mp.seam_windows[0].start_step) * step_i) / 15u;
        planning::BackwardRetraceOutput bo{}; planning::SeamOverlapRestartOutput ro{};
        if (planning::PlanBackwardOnSeamPath(pkg8, tool, src, src.q_steps[kh], true, {kh, 14.0, 45.0, true, true}, bo, &pos) != jobs::MotionStatus::OK) continue;
        auto q_ov = bo.retrace_trajectory.q_steps.back();
        const double sgn = (step_i & 1u) ? 1.0 : -1.0;
        q_ov[1] += sgn * 8.0e-4; q_ov[3] -= sgn * 8.0e-4;
        ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, src, mp.seam_windows, kh, bo.overlap_step, q_ov, ro, &pos), jobs::MotionStatus::OK) << "step_i=" << step_i << " kh=" << kh << " ov=" << bo.overlap_step;
        planning::MultiAxisStepExecutor ex{};
        ASSERT_EQ(ex.Init(pkg8, ro.restart_trajectory, q_ov, false, 1.0), jobs::MotionStatus::OK) << "step_i=" << step_i;
        const auto& tr = ro.restart_trajectory;
        ASSERT_FALSE(tr.q_steps.empty());
        ASSERT_EQ(tr.q_steps.size(), tr.qd_steps.size());
        for (int j = 0; j < 8; ++j) EXPECT_NEAR(tr.q_steps.back()[static_cast<std::size_t>(j)], src.q_steps.back()[static_cast<std::size_t>(j)], 1.0e-9);
        for (double v : tr.qd_steps.back()) EXPECT_EQ(v, 0.0);
        std::array<double, 11> pq = tr.start_q, pqd{};
        for (std::size_t k = 0; k < tr.q_steps.size(); ++k) {
            for (int j = 0; j < 11; ++j) {
                const auto u = static_cast<std::size_t>(j);
                if (j >= 8) { EXPECT_EQ(tr.q_steps[k][u], 0.0); EXPECT_EQ(tr.qd_steps[k][u], 0.0); continue; }
                EXPECT_GE(tr.q_steps[k][u], pkg8.safety.q_min[u]); EXPECT_LE(tr.q_steps[k][u], pkg8.safety.q_max[u]);
                EXPECT_NEAR(tr.qd_steps[k][u], (tr.q_steps[k][u] - pq[u]) / dt_s, 1.0e-4);
                EXPECT_LE(std::fabs(tr.qd_steps[k][u]), 0.999 * pkg8.safety.qd_max[u]);
                EXPECT_LE(std::fabs(tr.qd_steps[k][u] - pqd[u]), 0.995 * pkg8.safety.qdd_max[u] * dt_s);
            }
            pq = tr.q_steps[k]; pqd = tr.qd_steps[k];
        }
        std::size_t prev_end = 0u;
        for (const auto& sw : ro.shifted_windows) {
            EXPECT_LT(sw.start_step, sw.end_step); EXPECT_LT(sw.end_step, tr.q_steps.size());
            EXPECT_GE(sw.start_step, prev_end); prev_end = sw.end_step;
        }
        ++checked;
    }
    EXPECT_GE(checked, 12u);

    // Zone violation must still fail-closed SAFETY_REJECTED (0 bypass)
    robotcore::safety::WorkspaceZoneSetPod zones{}; zones.cartesian_count = 1; zones.cartesian[0].id = 9;
    zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
    zones.cartesian[0].min_xyz_mm = {-2500.0, -2500.0, -2500.0}; zones.cartesian[0].max_xyz_mm = {2500.0, 2500.0, 2500.0};
    const std::size_t kh_z = mp.seam_windows[0].end_step + 40u;
    planning::BackwardRetraceOutput bo_z{}; planning::SeamOverlapRestartOutput ro_z{};
    ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, src, src.q_steps[kh_z], true, {kh_z, 12.0, 45.0, true, true}, bo_z, &pos), jobs::MotionStatus::OK);
    EXPECT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, src, mp.seam_windows, kh_z, bo_z.overlap_step, bo_z.retrace_trajectory.q_steps.back(), ro_z, &pos, &zones), jobs::MotionStatus::SAFETY_REJECTED);
}

TEST(SplineMultiPassRestartFuzz, TwoThousandAdversarialOverlapRestartMutationsAlwaysFailClosed) {
    const auto pkg8 = LoadPkg(true);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8); const auto knots = MakeCurvedKnotsWp();
    planning::CurvedSplinePlanOutput base_plan{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, {}, q0, 45.0, false, {}, base_plan), jobs::MotionStatus::OK);
    const std::vector<planning::SeamStepWindow> ok_wins{{"w0", 0, base_plan.seam_start_step, base_plan.seam_end_step, false}};
    const std::size_t n_steps = base_plan.trajectory.q_steps.size();
    const std::size_t mid_ov = base_plan.seam_start_step + 20u, mid_hl = base_plan.seam_start_step + 320u;
    std::mt19937_64 rng(20261209ULL);
    for (std::size_t i = 0; i < 2000u; ++i) {
        const uint64_t r = rng();
        planning::MultiAxisStepTrajectory tr = base_plan.trajectory;
        auto q_cur = tr.q_steps[mid_ov];
        std::size_t ov = mid_ov, hl = mid_hl;
        auto wins = ok_wins;
        switch (i % 11u) {
            case 0u: q_cur[static_cast<std::size_t>(r % 8u)] += ((r & 1u) ? 2.5e-3 : -2.5e-3); break;  // >1e-3 halt offset
            case 1u: q_cur[8u + static_cast<std::size_t>(r % 3u)] = 1.0e-5; break;  // nonzero inactive slot
            case 2u: tr.q_steps[ov + 2u][static_cast<std::size_t>(r % 8u)] = ((r & 1u) ? std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity()); break;
            case 3u: ov = n_steps - 3u; hl = n_steps - 2u; q_cur = tr.q_steps[ov]; break;  // rem < 4 & tiny ov_mm
            case 4u: tr.q_steps[ov + 1u][0] = pkg8.safety.q_max[0] + 0.5; break;  // joint limit breach
            case 5u: tr.cycle_ns = (r & 1u) ? 0ULL : 2000000ULL; break;
            case 6u: tr.qd_steps.pop_back(); break;  // size mismatch
            case 7u: tr.q_steps[std::min(n_steps - 2u, hl + 2u)][static_cast<std::size_t>(r % 8u)] = ((r & 1u) ? std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity()); break;  // post-halted_step NaN/Inf
            case 8u: tr.q_steps[n_steps - 2u][0] = pkg8.safety.q_max[0] + 0.5; break;  // tail joint limit breach
            case 9u: tr.q_steps[ov + 3u][8u + static_cast<std::size_t>(r % 3u)] = 1.0e-4; break;  // corrupt inactive slot in source_traj
            default: wins = {{"../bad", 0, 10u, 20u, false}}; break;
        }
        planning::SeamOverlapRestartOutput ro{};
        EXPECT_NE(planning::BuildSeamOverlapRestartPlan(pkg8, tool, tr, wins, hl, ov, q_cur, ro, &pos), jobs::MotionStatus::OK) << "i=" << i;
    }
}

TEST(SplineMultiPassRestartTiming, OverlapRestartNominalAndSteepBridgeMedianWithinBudget) {
    const auto pkg8 = LoadPkg(true);
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pos));
    const auto q0 = HomeQ11(pkg8); const auto knots = MakeCurvedKnotsWp();
    const std::vector<planning::GroovePassSpec> passes{
        {1, planning::GrooveLayerRole::ROOT, 0.0, 0.0, 0.0, 0.0, 0.8, false},
        {2, planning::GrooveLayerRole::CAP, 0.0, 2.5, -0.08, 0.06, 1.8, true}};
    planning::CurvedSplinePlannerConfig cfg{}; cfg.min_interpass_bridge_steps = 160u;
    planning::MultiPassGroovePlanOutput mp{};
    ASSERT_EQ(planning::PlanMultiPassGrooveWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, passes, {}, q0, 55.0, false, cfg, mp), jobs::MotionStatus::OK);
    const std::size_t kh_nom = (mp.seam_windows[0].start_step + mp.seam_windows[0].end_step) / 2u;
    const std::size_t kh_stp = mp.seam_windows[0].end_step + 120u;
    planning::BackwardRetraceOutput bo_nom{}, bo_stp{};
    ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, mp.trajectory, mp.trajectory.q_steps[kh_nom], true, {kh_nom, 12.0, 45.0, true, true}, bo_nom, &pos), jobs::MotionStatus::OK);
    ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, mp.trajectory, mp.trajectory.q_steps[kh_stp], true, {kh_stp, 12.0, 45.0, true, true}, bo_stp, &pos), jobs::MotionStatus::OK);
    planning::CurvedSplinePlanOutput single_p{};
    ASSERT_EQ(planning::PlanCurvedSplineWeldJob(pkg8, tool, &pos, knots, {0.0, 0.0, 1.0}, {}, q0, 45.0, false, {}, single_p), jobs::MotionStatus::OK);
    const std::size_t kh_s1 = (single_p.seam_start_step + single_p.seam_end_step) / 2u;
    planning::BackwardRetraceOutput bo_s1{};
    ASSERT_EQ(planning::PlanBackwardOnSeamPath(pkg8, tool, single_p.trajectory, single_p.trajectory.q_steps[kh_s1], true, {kh_s1, 12.0, 45.0, true, true}, bo_s1, &pos), jobs::MotionStatus::OK);
    const std::vector<planning::SeamStepWindow> s1_wins{{"s1", 0, single_p.seam_start_step, single_p.seam_end_step, false}};
    std::vector<double> s1_ms, nom_ms, stp_ms;
    for (int i = 0; i < 5; ++i) {
        const auto ts0 = std::chrono::steady_clock::now(); planning::SeamOverlapRestartOutput rs{};
        ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, single_p.trajectory, s1_wins, kh_s1, bo_s1.overlap_step, bo_s1.retrace_trajectory.q_steps.back(), rs, &pos), jobs::MotionStatus::OK);
        s1_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - ts0).count());
        const auto t0 = std::chrono::steady_clock::now(); planning::SeamOverlapRestartOutput r0{};
        ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, mp.trajectory, mp.seam_windows, kh_nom, bo_nom.overlap_step, bo_nom.retrace_trajectory.q_steps.back(), r0, &pos), jobs::MotionStatus::OK);
        nom_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const auto t1 = std::chrono::steady_clock::now(); planning::SeamOverlapRestartOutput r1{};
        ASSERT_EQ(planning::BuildSeamOverlapRestartPlan(pkg8, tool, mp.trajectory, mp.seam_windows, kh_stp, bo_stp.overlap_step, bo_stp.retrace_trajectory.q_steps.back(), r1, &pos), jobs::MotionStatus::OK);
        stp_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count());
    }
    std::sort(s1_ms.begin(), s1_ms.end()); std::sort(nom_ms.begin(), nom_ms.end()); std::sort(stp_ms.begin(), stp_ms.end());
    EXPECT_LT(s1_ms[2], 60.0);
    EXPECT_LT(nom_ms[2], 150.0);
    EXPECT_LT(stp_ms[2], 150.0);
}
