#include "robotcontroller/planning/MultiSeamWeldPlanner.hpp"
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
constexpr double kPi = 3.14159265358979323846;

robotcore::config::RobotPackage LoadMa2010Pkg8() {
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b17_u5_pkg_" + std::to_string(ticks));
    std::filesystem::create_directories(dir);
    const auto p = dir / "ma2010_d500_8axis.yaml";
    {
        std::ofstream out(p, std::ios::binary | std::ios::trunc);
        out << "name: ma2010_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
            << "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
            << "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
            << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: ["
            << "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},"
            << "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n"
            << "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    }
    robotcore::config::RobotPackage pkg{};
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(p.string(), pkg).ok);
    return pkg;
}
double GravErrRad(const robotcore::kinematics::PositionerConfigPod& pos, const std::array<double, 3>& n_wp, double e1, double e2) {
    robotcore::kinematics::GravityJacobian2x8 jg{}; std::array<double, 2> ge{};
    EXPECT_EQ(robotcore::kinematics::ComputeWorkcellGravityJacobian8(pos, n_wp, {0, 0, -1}, e1, e2, jg, ge), robotcore::kinematics::WorkcellQpStatus::OK);
    return std::hypot(ge[0], ge[1]);
}
}  // namespace

TEST(MultiSeamWeldPlannerUnit, HeldKarpOptimalTourTiltPenaltyDuplicateIdAndSymmetricAlternating) {
    const std::vector<planning::MultiSeamSpec> seams{
        {"seam_far", {{180.0, 40.0, 0.0}, {220.0, 40.0, 0.0}}, {0, 0, 1}, true},
        {"seam_mid_rev", {{140.0, 10.0, 0.0}, {90.0, 10.0, 0.0}}, {0, 0, 1}, true},
        {"seam_near", {{10.0, 0.0, 0.0}, {50.0, 0.0, 0.0}}, {0, 0, 1}, true},
        {"seam_fixed_dir", {{150.0, 25.0, 0.0}, {170.0, 25.0, 0.0}}, {0, 0, 1}, false}};
    planning::MultiSeamPlannerConfig cfg{};
    std::vector<std::size_t> order; std::vector<bool> rev; double air_mm = 0.0;
    ASSERT_EQ(planning::SequenceMultiSeams(seams, {0.0, 0.0, 0.0}, cfg, order, rev, air_mm), jobs::MotionStatus::OK);
    ASSERT_EQ(order.size(), 4u);
    EXPECT_EQ(order[0], 2u); EXPECT_FALSE(rev[0]);
    EXPECT_EQ(order[1], 1u); EXPECT_TRUE(rev[1]);
    EXPECT_EQ(order[2], 3u); EXPECT_FALSE(rev[2]);
    EXPECT_EQ(order[3], 0u);
    const double unopt_air = std::hypot(180.0, 40.0) + std::hypot(220.0 - 140.0, 30.0) + std::hypot(90.0 - 10.0, 10.0) + std::hypot(50.0 - 150.0, 25.0);
    EXPECT_LT(air_mm, 0.5 * unopt_air);

    auto dup_seams = seams; dup_seams[3].seam_id = "seam_far";
    EXPECT_EQ(planning::SequenceMultiSeams(dup_seams, {0, 0, 0}, cfg, order, rev, air_mm), jobs::MotionStatus::INVALID_ARGUMENT);

    const std::vector<planning::MultiSeamSpec> tilt_seams{
        {"s_ref", {{0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}}, {0.0, 0.0, 1.0}, false},
        {"s_tilted", {{30.0, -5.0, 0.0}, {50.0, -5.0, 0.0}}, {0.0, 0.8, 0.6}, false},
        {"s_coplanar", {{30.0, 15.0, 0.0}, {50.0, 15.0, 0.0}}, {0.0, 0.0, 1.0}, false}};
    cfg.tilt_weight_mm_per_rad = 120.0;
    ASSERT_EQ(planning::SequenceMultiSeams(tilt_seams, {-5.0, 0.0, 0.0}, cfg, order, rev, air_mm), jobs::MotionStatus::OK);
    EXPECT_EQ(order[0], 0u); EXPECT_EQ(order[1], 2u); EXPECT_EQ(order[2], 1u);

    const std::vector<planning::MultiSeamSpec> sym_seams{
        {"q_pos_x1", {{90.0, 10.0, 0.0}, {110.0, 10.0, 0.0}}, {0, 0, 1}, true},
        {"q_pos_x2", {{95.0, -10.0, 0.0}, {115.0, -10.0, 0.0}}, {0, 0, 1}, true},
        {"q_neg_x1", {{-110.0, -10.0, 0.0}, {-90.0, -10.0, 0.0}}, {0, 0, 1}, true},
        {"q_neg_x2", {{-115.0, 10.0, 0.0}, {-95.0, 10.0, 0.0}}, {0, 0, 1}, true}};
    cfg.sequence_mode = planning::MultiSeamSequenceMode::SYMMETRIC_ALTERNATING;
    std::vector<std::size_t> sym_ord; std::vector<bool> sym_rev; double sym_air = 0.0;
    ASSERT_EQ(planning::SequenceMultiSeams(sym_seams, {100.0, 0.0, 0.0}, cfg, sym_ord, sym_rev, sym_air), jobs::MotionStatus::OK);
    ASSERT_EQ(sym_ord.size(), 4u);
    EXPECT_NE(sym_ord[0] < 2u, sym_ord[1] < 2u);
}

TEST(MultiSeamWeldPlannerProperty, WorkpieceObbClearDpPerSeamBridgeZoneFixtureRejectAndQpGravityJog) {
    const auto pkg = LoadMa2010Pkg8();
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{};
    ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg, pos));
    robotcore::kinematics::PositionerFkResultPod fk_home{};
    ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pos, 0.0, 0.0, fk_home, true), robotcore::kinematics::PositionerStatus::OK);
    const std::array<double, 11> start_q{0.0, -20.0 * kPi / 180.0, 35.0 * kPi / 180.0, 0.0, -75.0 * kPi / 180.0, 0.0, 0.0, 0.0, 0, 0, 0};
    const std::vector<planning::MultiSeamSpec> seams{
        {"s_left", {{-30.0, -28.0, 20.0}, {30.0, -28.0, 20.0}}, {0.0, -0.25, 0.9682458}, true},
        {"s_right", {{30.0, 28.0, 20.0}, {-30.0, 28.0, 20.0}}, {0.0, 0.25, 0.9682458}, true}};
    welding::WeaveConfig wv{}; wv.pattern = welding::WeavePattern::SINUSOIDAL; wv.amplitude_mm = 1.2; wv.wavelength_mm = 10.0;
    planning::ValidatedSceneView wp_scene{}; wp_scene.valid = true; wp_scene.ts_ns = 1000000ULL; wp_scene.scene_revision = 1u;
    wp_scene.obstacles_base.push_back({"wp_plate", "workpiece", {fk_home.world_to_workpiece[3], fk_home.world_to_workpiece[7], fk_home.world_to_workpiece[11] + 5.0}, {50.0, 50.0, 10.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
    planning::MultiSeamPlannerConfig cfg{}; cfg.bridge_clearance_mm = 70.0; cfg.standoff_mm = 30.0; cfg.min_bridge_steps = 220;
    planning::MultiSeamPlanOutput plan{}, dp_plan{};
    ASSERT_EQ(planning::PlanMultiSeamWeldJob(pkg, tool, pos, seams, wv, start_q, 35.0, false, cfg, plan, &wp_scene, 1000000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(plan.seam_windows.size(), 2u);
    EXPECT_EQ(plan.collision.verdict, planning::CollisionVerdict::CLEAR);
    EXPECT_LT(plan.seam_windows[0].start_step, plan.seam_windows[0].end_step);
    EXPECT_GE(plan.seam_windows[1].start_step - plan.seam_windows[0].end_step, cfg.min_bridge_steps);
    EXPECT_LT(plan.seam_windows[1].end_step, plan.trajectory.q_steps.size());
    auto dp_cfg = cfg; dp_cfg.use_dp_per_seam = true;
    ASSERT_EQ(planning::PlanMultiSeamWeldJob(pkg, tool, pos, seams, {}, start_q, 40.0, false, dp_cfg, dp_plan, &wp_scene, 1000000ULL), jobs::MotionStatus::OK);
    EXPECT_EQ(dp_plan.seam_windows.size(), 2u);

    const std::size_t mid_bridge_step = (plan.seam_windows[0].end_step + plan.seam_windows[1].start_step) / 2u;
    const auto& q_bridge = plan.trajectory.q_steps[mid_bridge_step];
    robotcore::kinematics::FkTransform fk_b{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {q_bridge[0], q_bridge[1], q_bridge[2], q_bridge[3], q_bridge[4], q_bridge[5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_b));
    robotcore::safety::WorkspaceZoneSetPod bad_zones{}; bad_zones.cartesian_count = 1u;
    bad_zones.cartesian[0] = {5u, robotcore::safety::ZoneMode::INSIDE_STOP, true, {}, {fk_b[3], fk_b[7], fk_b[11]}, {0, 0, 0}, {-45, -45, -45}, {45, 45, 45}};
    planning::MultiSeamPlanOutput z_rej{};
    EXPECT_EQ(planning::PlanMultiSeamWeldJob(pkg, tool, pos, seams, wv, start_q, 35.0, false, cfg, z_rej, nullptr, 0ULL, {}, &bad_zones), jobs::MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(z_rej.zone_report.verdict, robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    EXPECT_EQ(z_rej.zone_report.violated_zone_id, 5u);

    auto col_scene = wp_scene;
    col_scene.obstacles_base.push_back({"bridge_clamp", "fixture", {fk_b[3], fk_b[7], fk_b[11]}, {35.0, 35.0, 35.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
    planning::MultiSeamPlanOutput col_rej{};
    EXPECT_EQ(planning::PlanMultiSeamWeldJob(pkg, tool, pos, seams, wv, start_q, 35.0, false, cfg, col_rej, &col_scene, 1000000ULL), jobs::MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(col_rej.collision.verdict, planning::CollisionVerdict::OBB_COLLISION);
    EXPECT_EQ(col_rej.collision.colliding_id, "bridge_clamp");

    planning::CoordinatedRtcpJogRequest lreq{};
    lreq.mode = planning::CoordinatedRtcpJogMode::LOCKED_TCP_POSITIONER;
    lreq.delta_e1_rad = 0.05; lreq.delta_e2_rad = -0.08; lreq.duration_s = 0.45; lreq.speed_scale = 0.20;
    planning::CoordinatedRtcpJogOutput lout{};
    const std::array<double, 11> q_far{2.8, start_q[1], start_q[2], start_q[3], start_q[4], start_q[5], 0, 0, 0, 0, 0};
    EXPECT_NE(planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q_far, true, lreq, lout), jobs::MotionStatus::OK);
    const auto q_on_wp = plan.trajectory.q_steps[plan.seam_windows[0].start_step];
    ASSERT_EQ(planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q_on_wp, true, lreq, lout), jobs::MotionStatus::OK);
    EXPECT_LT(lout.max_locked_tcp_pos_err_mm, 0.05);
    EXPECT_LE(lout.max_base_tcp_speed_mm_s, 250.0);
    EXPECT_NEAR(lout.target_q11[6], q_on_wp[6] + 0.05, 1.0e-4);
    EXPECT_NEAR(lout.target_q11[7], q_on_wp[7] - 0.08, 1.0e-4);
    const auto q_tilted = lout.target_q11;
    robotcore::kinematics::FkTransform fk_wp{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {q_on_wp[0], q_on_wp[1], q_on_wp[2], q_on_wp[3], q_on_wp[4], q_on_wp[5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_wp));
    robotcore::safety::WorkspaceZoneSetPod jog_zones{}; jog_zones.cartesian_count = 1u;
    jog_zones.cartesian[0] = {7u, robotcore::safety::ZoneMode::INSIDE_STOP, true, {}, {fk_wp[3], fk_wp[7], fk_wp[11]}, {0, 0, 0}, {-20, -20, -20}, {20, 20, 20}};
    planning::CoordinatedRtcpJogOutput z_jout{};
    EXPECT_EQ(planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q_on_wp, true, lreq, z_jout, &jog_zones), jobs::MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(z_jout.zone_report.violated_zone_id, 7u);
    planning::CoordinatedRtcpJogRequest tw_req{};
    tw_req.mode = planning::CoordinatedRtcpJogMode::WORKPIECE_TWIST;
    tw_req.seam_normal_wp = seams[plan.ordered_indices[0]].surface_normal_wp;
    tw_req.duration_s = 0.35; tw_req.speed_scale = 0.20;
    tw_req.twist_wp_mm_rad_s = {280.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    EXPECT_EQ(planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q_tilted, true, tw_req, lout), jobs::MotionStatus::MODE_FORBIDDEN);
    tw_req.twist_wp_mm_rad_s = {30.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const double g0 = GravErrRad(pos, tw_req.seam_normal_wp, q_tilted[6], q_tilted[7]);
    ASSERT_GT(g0, 0.03);
    ASSERT_EQ(planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q_tilted, true, tw_req, lout), jobs::MotionStatus::OK);
    const double g1 = GravErrRad(pos, tw_req.seam_normal_wp, lout.target_q11[6], lout.target_q11[7]);
    EXPECT_LT(g1, g0);
    EXPECT_LE(lout.max_base_tcp_speed_mm_s, 250.0);
    EXPECT_LE(lout.max_wp_tcp_speed_mm_s, 250.0);
}

TEST(MultiSeamWeldPlannerFuzz, TwoThousandRandomMultiSeamPlanAndJogInputsFailClosed) {
    const auto pkg = LoadMa2010Pkg8();
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{};
    ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg, pos));
    const std::array<double, 11> q0{0.0, -20.0 * kPi / 180.0, 35.0 * kPi / 180.0, 0.0, -75.0 * kPi / 180.0, 0.0, 0.0, 0.0, 0, 0, 0};
    std::mt19937_64 rng(2026112705ULL);
    std::uniform_real_distribution<double> u_xy(-120.0, 120.0), u_n(-1.0, 1.0);
    const double bads[2] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
    for (int it = 0; it < 2000; ++it) {
        const std::size_t m = 2u + static_cast<std::size_t>(it % 4);
        const bool bad_id = (it % 13 == 0), bad_num = (it % 17 == 0);
        std::vector<planning::MultiSeamSpec> specs(m);
        for (std::size_t i = 0; i < m; ++i) {
            specs[i].seam_id = bad_id ? "bad/id" : ("s_" + std::to_string(i));
            specs[i].points_wp_mm = {{u_xy(rng), u_xy(rng), 10.0}, {u_xy(rng) + 35.0, u_xy(rng), 10.0}};
            if (bad_num && i == 0u) specs[i].points_wp_mm[0][0] = bads[it % 2];
            const double nx = 0.2 * u_n(rng), ny = 0.2 * u_n(rng), nz = 1.0, nn = std::hypot(nx, std::hypot(ny, nz));
            specs[i].surface_normal_wp = {nx / nn, ny / nn, nz / nn};
            specs[i].reversible = (i % 2 == 0);
        }
        std::vector<std::size_t> ord; std::vector<bool> rev; double air = 0.0;
        planning::MultiSeamPlannerConfig scfg{};
        scfg.sequence_mode = (it % 2 == 0) ? planning::MultiSeamSequenceMode::OPTIMAL_TSP : planning::MultiSeamSequenceMode::SYMMETRIC_ALTERNATING;
        const auto st = planning::SequenceMultiSeams(specs, {0, 0, 0}, scfg, ord, rev, air);
        if (bad_id || bad_num) EXPECT_NE(st, jobs::MotionStatus::OK);
        else if (st == jobs::MotionStatus::OK) { EXPECT_EQ(ord.size(), m); EXPECT_TRUE(std::isfinite(air) && air >= 0.0); }

        planning::CoordinatedRtcpJogRequest jreq{}; planning::CoordinatedRtcpJogOutput jout{};
        jreq.mode = (it % 2 == 0) ? planning::CoordinatedRtcpJogMode::LOCKED_TCP_POSITIONER : planning::CoordinatedRtcpJogMode::WORKPIECE_TWIST;
        jreq.delta_e1_rad = bad_num ? bads[0] : (0.02 * u_n(rng)); jreq.delta_e2_rad = 0.02 * u_n(rng);
        jreq.twist_wp_mm_rad_s = {bad_id ? 400.0 : (30.0 * u_n(rng)), 10.0 * u_n(rng), 0, 0, 0, 0};
        jreq.seam_normal_wp = (it % 19 == 0) ? std::array<double, 3>{0, 0, 0} : std::array<double, 3>{0, 0, 1};
        jreq.duration_s = (it % 23 == 0) ? -0.1 : 0.04; jreq.speed_scale = (it % 29 == 0) ? 0.8 : 0.20;
        const auto jst = planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q0, true, jreq, jout);
        if (bad_num || (it % 19 == 0 && jreq.mode == planning::CoordinatedRtcpJogMode::WORKPIECE_TWIST) || (it % 23 == 0) || (it % 29 == 0) || (bad_id && jreq.mode == planning::CoordinatedRtcpJogMode::WORKPIECE_TWIST))
            EXPECT_NE(jst, jobs::MotionStatus::OK);
        if (it % 40 == 0) {
            planning::MultiSeamPlanOutput pout{};
            auto pspecs = specs; pspecs[0].seam_id = "bad/seam";
            EXPECT_NE(planning::PlanMultiSeamWeldJob(pkg, tool, pos, pspecs, {}, q0, 40.0, false, scfg, pout), jobs::MotionStatus::OK);
        }
    }
}

TEST(MultiSeamWeldPlannerTiming, TenSeamHeldKarpThreeSeamPlanAndQpJogUnderBudget) {
    std::vector<planning::MultiSeamSpec> ten_seams(10);
    for (std::size_t i = 0; i < 10u; ++i) {
        const double y = -90.0 + 20.0 * static_cast<double>(i);
        ten_seams[i] = {"seam_" + std::to_string(i), {{-40.0, y, 15.0}, {40.0, y, 15.0}}, {0, 0, 1}, true};
    }
    std::vector<std::size_t> ord; std::vector<bool> rev; double air = 0.0;
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_EQ(planning::SequenceMultiSeams(ten_seams, {0, 0, 0}, {}, ord, rev, air), jobs::MotionStatus::OK);
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()), 15.0);

    const auto pkg = LoadMa2010Pkg8();
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{};
    ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg, pos));
    const std::vector<planning::MultiSeamSpec> three_seams{
        {"s0", {{-3.0, -8.0, 15.0}, {3.0, -8.0, 15.0}}, {0, 0, 1}, true},
        {"s1", {{3.0, 0.0, 15.0}, {-3.0, 0.0, 15.0}}, {0, 0, 1}, true},
        {"s2", {{-3.0, 8.0, 15.0}, {3.0, 8.0, 15.0}}, {0, 0, 1}, true}};
    planning::MultiSeamPlannerConfig tcfg{}; tcfg.standoff_mm = 6.0; tcfg.bridge_clearance_mm = 16.0; tcfg.min_bridge_steps = 20;
    planning::MultiSeamPlanOutput warm{}, plan{};
    ASSERT_EQ(planning::PlanMultiSeamWeldJob(pkg, tool, pos, three_seams, {}, {0.0, -20.0 * kPi / 180.0, 35.0 * kPi / 180.0, 0.0, -75.0 * kPi / 180.0, 0.0, 0, 0, 0, 0, 0}, 240.0, false, tcfg, warm), jobs::MotionStatus::OK);
    const auto q_near = warm.trajectory.q_steps[warm.seam_windows[0].start_step];
    const auto t1 = std::chrono::steady_clock::now();
    ASSERT_EQ(planning::PlanMultiSeamWeldJob(pkg, tool, pos, three_seams, {}, q_near, 240.0, false, tcfg, plan), jobs::MotionStatus::OK);
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count()), 60.0);

    planning::CoordinatedRtcpJogRequest j1{}, j2{}; planning::CoordinatedRtcpJogOutput jo{};
    j1.mode = planning::CoordinatedRtcpJogMode::LOCKED_TCP_POSITIONER; j1.delta_e1_rad = 0.02; j1.duration_s = 0.25; j1.speed_scale = 0.20;
    j2.mode = planning::CoordinatedRtcpJogMode::WORKPIECE_TWIST; j2.twist_wp_mm_rad_s = {25.0, 0, 0, 0, 0, 0}; j2.duration_s = 0.25; j2.speed_scale = 0.20;
    const auto tj = std::chrono::steady_clock::now();
    ASSERT_EQ(planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q_near, true, j1, jo), jobs::MotionStatus::OK);
    ASSERT_EQ(planning::PlanQpCoordinatedRtcpJogStep(pkg, tool, pos, q_near, true, j2, jo), jobs::MotionStatus::OK);
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tj).count()), 25.0);
}
