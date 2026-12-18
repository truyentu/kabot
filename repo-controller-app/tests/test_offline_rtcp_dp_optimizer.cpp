#include "robotcontroller/planning/OfflineRtcpDpOptimizer.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <gtest/gtest.h>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcontroller::planning;
using namespace robotcontroller::jobs;
using robotcontroller::welding::WeaveConfig;
using robotcontroller::welding::WeavePattern;

std::filesystem::path Write8AxisCellYaml(const std::string& tag, bool offset_wrist_cobot) {
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b16_u5_" + std::to_string(ticks));
    std::filesystem::create_directories(dir);
    const auto p = dir / (tag + ".yaml");
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    if (!offset_wrist_cobot) {
        out << "name: ma2010_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
            << "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
            << "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
            << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: ["
            << "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},"
            << "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n";
    } else {
        out << "name: ur10e_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: offset, tcp_xyz_mm: [0, 0, 120], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -75, 95, -110, -90, 0], joints: ["
            << "{name: j1, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 180.7, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 120, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1800}},"
            << "{name: j2, revolute: true, dh: {a_mm: -612.7, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 120, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1800}},"
            << "{name: j3, revolute: true, dh: {a_mm: -571.55, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 400, max_jerk_deg_s3: 2400}},"
            << "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 174.15, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 450, max_jerk_deg_s3: 2700}},"
            << "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 119.85, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 450, max_jerk_deg_s3: 2700}},"
            << "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 116.55, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 3000}}]}\n"
            << "external_axes: {base_xyz_mm: [-720, 0, 220], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 80], faceplate_rpy_deg: [0, 0, 0], joints: ["
            << "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 180], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},"
            << "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n";
    }
    out << "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    return p;
}
}  // namespace

TEST(OfflineRtcpDpOptimizerTest, UnitDpCost4GOverheadFixFivePhasesWeaveAndCobot8Axis) {
    SimulatedFeedbackPort sim{};
    MotionSimRunner runner(sim);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(Write8AxisCellYaml("ma2010_u5", false).u8string()), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{};
    ASSERT_TRUE(BuildPositionerConfigFromPackage(runner.Package(), pcfg));
    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};

    // T1 > 250 mm/s -> MODE_FORBIDDEN; NaN/empty tool -> INVALID_ARGUMENT; 4G overhead (0,0,-1) -> IK_FAILED.
    RtcpWeldPlanOutput neg_plan{};
    EXPECT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, pcfg, {{-20, 0, 12}, {20, 0, 12}}, {0, 0, 1}, {}, runner.CurrentAllJointPositions(), 265.0, true, neg_plan), MotionStatus::MODE_FORBIDDEN);
    ToolFrameSnapshot nan_tool = tool; nan_tool.tcp_xyz_mm[2] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), nan_tool, pcfg, {{-15, 0, 12}, {15, 0, 12}}, {0, 0, 1}, {}, runner.CurrentAllJointPositions(), 35.0, true, neg_plan), MotionStatus::INVALID_ARGUMENT);
    auto locked_e1 = pcfg; locked_e1.e1.q_min_rad = -0.02; locked_e1.e1.q_max_rad = 0.02;
    DpRtcpOptimizerConfig strict_grav{}; strict_grav.max_gravity_deviation_deg = 25.0;
    EXPECT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, locked_e1, {{-15, 0, 12}, {15, 0, 12}}, {0, 0, -1}, {}, runner.CurrentAllJointPositions(), 35.0, true, neg_plan, strict_grav), MotionStatus::IK_FAILED);

    // Bellman DP cost recurrence parity & strict global improvement over locked-table on tilted seam.
    RtcpWeldPlanOutput tilt_dp{}, tilt_locked{};
    DpRtcpPlanDiagnostics diag_dp{}, diag_locked{};
    const std::array<double, 3> tilt_n{0.36, 0.0, std::sqrt(1.0 - 0.36 * 0.36)};
    ASSERT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, pcfg, {{-16, 0, 12}, {16, 0, 12}}, tilt_n, {},
                                     runner.CurrentAllJointPositions(), 35.0, true, tilt_dp, {}, &diag_dp),
              MotionStatus::OK);
    ASSERT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, locked_e1, {{-16, 0, 12}, {16, 0, 12}}, tilt_n, {},
                                     runner.CurrentAllJointPositions(), 35.0, true, tilt_locked, {}, &diag_locked),
              MotionStatus::OK);
    EXPECT_LT(diag_dp.max_knot_gravity_deg, 1.0);
    EXPECT_LT(diag_dp.total_dp_cost, diag_locked.total_dp_cost);
    const auto q0 = runner.CurrentAllJointPositions();
    double bellman_sum = diag_dp.knots[0].node_cost + 0.15 * 0.5 * (std::fabs(diag_dp.knots[0].e1_rad - q0[6]) + std::fabs(diag_dp.knots[0].e2_rad - q0[7]));
    for (std::size_t a = 0; a < 6u; ++a) bellman_sum += 0.15 * std::fabs(diag_dp.knots[0].q_arm_rad[a] - q0[a]);
    for (std::size_t m = 1; m < diag_dp.knots.size(); ++m) {
        double arm_l1 = 0.0;
        for (std::size_t a = 0; a < 6u; ++a) arm_l1 += std::fabs(diag_dp.knots[m].q_arm_rad[a] - diag_dp.knots[m - 1].q_arm_rad[a]);
        bellman_sum += 2.0 * arm_l1 + 1.2 * (std::fabs(diag_dp.knots[m].e1_rad - diag_dp.knots[m - 1].e1_rad) + std::fabs(diag_dp.knots[m].e2_rad - diag_dp.knots[m - 1].e2_rad)) +
                       0.25 * std::fabs(diag_dp.knots[m].psi_rad - diag_dp.knots[m - 1].psi_rad) + diag_dp.knots[m].node_cost;
    }
    EXPECT_NEAR(diag_dp.total_dp_cost, bellman_sum, 1.0e-9);

    // Verify all 5 industrial phases (APPROACH -> PLUNGE -> SEAM -> CRATER -> RETRACT) & all weave patterns.
    for (WeavePattern pat : {WeavePattern::NONE, WeavePattern::SINUSOIDAL, WeavePattern::TRIANGULAR,
                             WeavePattern::CIRCULAR, WeavePattern::FIGURE8, WeavePattern::CRESCENT, WeavePattern::LINEAR}) {
        WeaveConfig wv{};
        wv.pattern = pat;
        wv.amplitude_mm = (pat == WeavePattern::NONE) ? 0.0 : 1.2;
        wv.wavelength_mm = 10.0;
        RtcpWeldPlanOutput plan{};
        DpRtcpPlanDiagnostics diag{};
        ASSERT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, pcfg, {{-18.0, 0.0, 12.0}, {18.0, 0.0, 12.0}}, {0.0, 0.0, 1.0},
                                         wv, runner.CurrentAllJointPositions(), 35.0, true, plan, {}, &diag),
                  MotionStatus::OK);
        EXPECT_LE(plan.max_tcp_speed_mm_s, 250.0);
        EXPECT_LT(diag.max_knot_gravity_deg, 1.0);
        EXPECT_GT(diag.min_sigma_min, runner.Package().safety.sigma_min_threshold);
        EXPECT_LT(diag.plunge_start_step, plan.seam_start_step);
        EXPECT_LT(plan.seam_start_step, diag.crater_start_step);
        EXPECT_LT(diag.crater_start_step, plan.seam_end_step);
        EXPECT_LT(plan.seam_end_step, diag.retract_end_step);
        EXPECT_EQ(diag.retract_end_step, plan.trajectory.q_steps.size() - 1u);
        for (double v : plan.trajectory.qd_steps.back()) EXPECT_DOUBLE_EQ(v, 0.0);
    }

    // Offset-wrist 8-axis cobot cell (UR10e + D500): ADR-005 NUMERICAL IK dispatch + ANALYTICAL-on-OFFSET fail-closed check.
    SimulatedFeedbackPort sim_cobot{};
    MotionSimRunner cobot_runner(sim_cobot);
    ASSERT_EQ(cobot_runner.LoadRobotPackageFromFile(Write8AxisCellYaml("ur10e_u5", true).u8string()), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod cobot_pcfg{};
    ASSERT_TRUE(BuildPositionerConfigFromPackage(cobot_runner.Package(), cobot_pcfg));
    const ToolFrameSnapshot cobot_tool{"welding_torch", "base", cobot_runner.Package().safety.tcp_xyz_mm, cobot_runner.Package().safety.tcp_rpy_rad};
    auto bad_cobot_pkg = cobot_runner.Package();
    bad_cobot_pkg.kinematics.ik_solver = robotcore::kinematics::IKSolverType::ANALYTICAL;
    EXPECT_EQ(OptimizeRtcpWeldPathDp(bad_cobot_pkg, cobot_tool, cobot_pcfg, {{-15.0, 0.0, 10.0}, {15.0, 0.0, 10.0}},
                                     {0.0, 0.0, 1.0}, {}, cobot_runner.CurrentAllJointPositions(), 30.0, true, neg_plan),
              MotionStatus::INVALID_CONFIG);
    RtcpWeldPlanOutput cobot_plan{};
    DpRtcpPlanDiagnostics cobot_diag{};
    ASSERT_EQ(OptimizeRtcpWeldPathDp(cobot_runner.Package(), cobot_tool, cobot_pcfg, {{-15.0, 0.0, 10.0}, {15.0, 0.0, 10.0}},
                                     {0.0, 0.0, 1.0}, {}, cobot_runner.CurrentAllJointPositions(), 30.0, true, cobot_plan, {}, &cobot_diag),
              MotionStatus::OK);
    EXPECT_TRUE(cobot_diag.used_numerical_ik);
    MultiAxisStepExecutor cobot_ex{};
    EXPECT_EQ(cobot_ex.Init(cobot_runner.Package(), cobot_plan.trajectory, cobot_runner.CurrentAllJointPositions(), true, 1.0), MotionStatus::OK);
}

TEST(OfflineRtcpDpOptimizerTest, PropertyCurved3dSaddleBranchContinuityRtCycleShieldAndDynamicObb) {
    const auto yaml_path = Write8AxisCellYaml("ma2010_prop", false).u8string();
    SimulatedFeedbackPort sim{};
    MotionSimRunner runner(sim);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(yaml_path), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "home-u5"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(12000), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{};
    ASSERT_TRUE(BuildPositionerConfigFromPackage(runner.Package(), pcfg));
    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};

    std::vector<std::array<double, 3>> saddle_pts, saddle_norms;
    for (int i = 0; i < 5; ++i) {
        const double u = -1.0 + 0.5 * i, nx = -0.22 * u, ny = 0.18 * (1.0 - u * u);
        saddle_pts.push_back({24.0 * u, 8.0 * std::sin(1.2 * u), 14.0 + 4.0 * u * u});
        saddle_norms.push_back({nx, ny, std::sqrt(1.0 - nx * nx - ny * ny)});
    }
    RtcpWeldPlanOutput dp_plan{};
    DpRtcpPlanDiagnostics diag{};
    ASSERT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, pcfg, saddle_pts, saddle_norms[0], {},
                                     runner.CurrentAllJointPositions(), 40.0, false, dp_plan, {}, &diag, nullptr, 0ULL, {}, &saddle_norms),
              MotionStatus::OK);
    ASSERT_GE(diag.knots.size(), 5u);
    EXPECT_LT(diag.max_knot_gravity_deg, 5.0);
    for (std::size_t k = 1; k < diag.knots.size(); ++k) {
        double max_dq = 0.0;
        for (std::size_t j = 0; j < 6u; ++j) max_dq = std::max(max_dq, std::fabs(diag.knots[k].q_arm_rad[j] - diag.knots[k - 1].q_arm_rad[j]));
        EXPECT_LT(max_dq, 0.85);
        EXPECT_GE(diag.knots[k].q_arm_rad[4] * diag.knots[k - 1].q_arm_rad[4], -1.0e-4);
    }
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    ASSERT_EQ(runner.StartMultiAxisDiscreteTrajectory(dp_plan.trajectory, "dp-saddle-exec"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(40000), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);

    // >42 mm (50 mm) seam with workpiece OBB + rotating fixture clamp OBB & stale scene rejection.
    SimulatedFeedbackPort sim_obb{};
    MotionSimRunner obb_runner(sim_obb);
    ASSERT_EQ(obb_runner.LoadRobotPackageFromFile(yaml_path), MotionStatus::OK);
    ASSERT_EQ(obb_runner.StartHoming(0.25, "home-obb"), MotionStatus::OK);
    ASSERT_EQ(obb_runner.RunUntilSettled(12000), MotionStatus::OK);
    robotcore::kinematics::PositionerFkResultPod fk0{};
    ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, 0.0, 0.0, fk0), robotcore::kinematics::PositionerStatus::OK);
    const std::array<double, 3> o_fp{fk0.world_to_faceplate[3], fk0.world_to_faceplate[7], fk0.world_to_faceplate[11]};
    ValidatedSceneView clamp_scene{1000ULL, 1ULL, {{"wp_plate", "workpiece", {o_fp[0], o_fp[1], o_fp[2] + 2.0}, {25.0, 35.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}},
                                                   {"pos_clamp", "fixture", {o_fp[0] + 64.0, o_fp[1], o_fp[2] + 55.0}, {14.0, 40.0, 16.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    RtcpWeldPlanOutput clear_out{}, col_out{}, stale_out{};
    EXPECT_EQ(OptimizeRtcpWeldPathDp(obb_runner.Package(), tool, pcfg, {{0.0, -25.0, 12.0}, {0.0, 25.0, 12.0}}, {0.0, 0.0, 1.0},
                                     {}, obb_runner.CurrentAllJointPositions(), 35.0, true, clear_out, {}, nullptr, &clamp_scene, 1500ULL),
              MotionStatus::OK) << clear_out.collision.colliding_id << ":" << clear_out.collision.link_index << ":" << clear_out.collision.min_clearance_mm;
    EXPECT_EQ(OptimizeRtcpWeldPathDp(obb_runner.Package(), tool, pcfg, {{0.0, -25.0, 12.0}, {0.0, 25.0, 12.0}}, {0.6, 0.0, 0.8},
                                     {}, obb_runner.CurrentAllJointPositions(), 35.0, true, col_out, {}, nullptr, &clamp_scene, 1500ULL),
              MotionStatus::PLAN_FAILED);
    EXPECT_EQ(col_out.collision.verdict, CollisionVerdict::OBB_COLLISION);
    EXPECT_EQ(OptimizeRtcpWeldPathDp(obb_runner.Package(), tool, pcfg, {{0.0, -25.0, 12.0}, {0.0, 25.0, 12.0}}, {0.0, 0.0, 1.0},
                                     {}, obb_runner.CurrentAllJointPositions(), 35.0, true, stale_out, {}, nullptr, &clamp_scene, 5000000000ULL),
              MotionStatus::PLAN_FAILED);
    EXPECT_EQ(stale_out.collision.verdict, CollisionVerdict::SCENE_STALE);
}

TEST(OfflineRtcpDpOptimizerTest, FuzzTwoThousandMalformedAndAdversarialInputsFailClosed) {
    SimulatedFeedbackPort sim{};
    MotionSimRunner runner(sim);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(Write8AxisCellYaml("ma2010_fuzz", false).u8string()), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{};
    ASSERT_TRUE(BuildPositionerConfigFromPackage(runner.Package(), pcfg));
    const ToolFrameSnapshot base_tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    std::mt19937_64 rng(0xB1605DF00ULL);
    const double bads[] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -1.0e300, 0.0};
    for (int i = 0; i < 2000; ++i) {
        const uint64_t rv = rng();
        const double bad = bads[rv & 3ULL];
        auto q = runner.CurrentAllJointPositions();
        auto tl = base_tool;
        std::vector<std::array<double, 3>> pts{{-10.0, 0.0, 12.0}, {10.0, 0.0, 12.0}};
        std::array<double, 3> nrm{0.0, 0.0, 1.0};
        DpRtcpOptimizerConfig cfg{};
        double spd = 35.0;
        auto pos = pcfg;
        switch (rv % 8ULL) {
            case 0: pts[1][rv % 3ULL] = (bad == 0.0) ? 1.0e8 : bad; break;
            case 1: nrm = {0.0, 0.0, ((rv >> 4) & 1ULL) ? 0.0 : 5.0}; break;
            case 2: q[rv % 11ULL] = ((rv >> 5) & 1ULL) ? bad : 99.0; if (bad == 0.0) q[8] = 0.2; break;
            case 3: spd = ((rv >> 6) & 1ULL) ? -10.0 : bad; break;
            case 4: cfg.local_e1_steps = 0; break;
            case 5: cfg.w_gravity = -1.0; break;
            case 6: pos.workpiece_mount[0] = -1.0; break;
            case 7: tl.tcp_xyz_mm[rv % 3ULL] = (bad == 0.0) ? 999.0 : bad; break;
        }
        RtcpWeldPlanOutput out{};
        EXPECT_NE(OptimizeRtcpWeldPathDp(runner.Package(), tl, pos, pts, nrm, {}, q, spd, true, out, cfg), MotionStatus::OK);
    }
}

TEST(OfflineRtcpDpOptimizerTest, TimingDpOptimizeCurvedSeamUnder50Milliseconds) {
    SimulatedFeedbackPort sim{};
    MotionSimRunner runner(sim);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(Write8AxisCellYaml("ma2010_tim", false).u8string()), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{};
    ASSERT_TRUE(BuildPositionerConfigFromPackage(runner.Package(), pcfg));
    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    const std::vector<std::array<double, 3>> pts{{-15, -3, 12}, {-5, 2, 13}, {5, 2, 13}, {15, -3, 12}};
    const std::vector<std::array<double, 3>> nrms{{-0.12, -0.1, std::sqrt(1.0 - 0.0244)}, {-0.15, 0.05, std::sqrt(1.0 - 0.025)},
                                                  {0.10, 0.05, std::sqrt(1.0 - 0.0125)}, {0.14, -0.1, std::sqrt(1.0 - 0.0296)}};
    RtcpWeldPlanOutput warm{};
    DpRtcpPlanDiagnostics warm_diag{};
    ASSERT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, pcfg, pts, nrms[0], {},
                                     runner.CurrentAllJointPositions(), 80.0, false, warm, {}, &warm_diag, nullptr, 0ULL, {}, &nrms),
              MotionStatus::OK);
    const auto q_workcell = warm.trajectory.q_steps[warm_diag.plunge_start_step];
    std::vector<double> ms_samples;
    ms_samples.reserve(40);
    for (int i = 0; i < 40; ++i) {
        RtcpWeldPlanOutput out{};
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(OptimizeRtcpWeldPathDp(runner.Package(), tool, pcfg, pts, nrms[0], {},
                                         q_workcell, 80.0, false, out, {}, nullptr, nullptr, 0ULL, {}, &nrms),
                  MotionStatus::OK);
        ms_samples.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(ms_samples.begin(), ms_samples.end());
    EXPECT_LT(ms_samples[20], 35.0) << "p50_dp_ms=" << ms_samples[20];
    EXPECT_LT(ms_samples[38], 50.0) << "p95_dp_ms=" << ms_samples[38];
}
