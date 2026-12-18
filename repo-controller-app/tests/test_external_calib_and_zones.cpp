#include "robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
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
constexpr double Deg(double d) { return d * (kPi / 180.0); }
robotcore::config::RobotPackage LoadMa2010Pkg8() {
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b17_u4_pkg_" + std::to_string(ticks));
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
std::array<double, 16> RpySe3(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp, cp * sr, cp * cr, xyz[2], 0, 0, 0, 1};
}
std::array<double, 3> Xform(const std::array<double, 16>& t, const std::array<double, 3>& p) {
    return {t[0] * p[0] + t[1] * p[1] + t[2] * p[2] + t[3], t[4] * p[0] + t[5] * p[1] + t[6] * p[2] + t[7], t[8] * p[0] + t[9] * p[1] + t[10] * p[2] + t[11]};
}
double RotErrDeg(const std::array<double, 16>& a, const std::array<double, 16>& b) {
    double tr = 0.0;
    for (int col = 0; col < 3; ++col) tr += a[col] * b[col] + a[4 + col] * b[4 + col] + a[8 + col] * b[8 + col];
    return std::acos(std::clamp(0.5 * (tr - 1.0), -1.0, 1.0)) * (180.0 / kPi);
}
}  // namespace
TEST(ExternalCalibAndZonesUnit, FourPinExternalRootThreePtOffsetStationaryTcpAndStagedZones) {
    const auto pkg = LoadMa2010Pkg8();
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod true_pos{};
    ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg, true_pos));
    true_pos.base_xyz_mm = {-955.0, -55.0, 815.0};
    true_pos.base_rpy_rad = {Deg(2.5), Deg(-3.0), Deg(135.0)};
    const std::array<double, 3> true_pin_fp{125.0, -90.0, 35.0};
    const std::array<std::pair<double, double>, 6> postures{
        {{0.0, 0.0}, {Deg(25.0), Deg(40.0)}, {Deg(-25.0), Deg(-55.0)}, {Deg(32.0), Deg(-95.0)}, {Deg(-30.0), Deg(85.0)}, {Deg(18.0), Deg(130.0)}}};
    std::vector<planning::ExternalRoot4PinSample> samples;
    for (const auto& [e1, e2] : postures) {
        robotcore::kinematics::PositionerFkResultPod fk{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(true_pos, e1, e2, fk, true), robotcore::kinematics::PositionerStatus::OK);
        samples.push_back({Xform(fk.world_to_faceplate, true_pin_fp), e1, e2});
    }
    auto uncal_pos = true_pos;
    uncal_pos.base_xyz_mm = {-1100.0, 180.0, 700.0}; uncal_pos.base_rpy_rad = {0.0, 0.0, Deg(-45.0)};  // 180 deg opposite of 135 deg & 45 deg off all OctSeeds
    planning::ExternalRoot4PinResult root_res{};
    ASSERT_EQ(planning::SolveExternalRoot4Pin(uncal_pos, samples, root_res), planning::CalibrationStatus::OK);
    for (int d = 0; d < 3; ++d) {
        EXPECT_NEAR(root_res.base_xyz_mm[d], true_pos.base_xyz_mm[d], 0.02);
        EXPECT_NEAR(root_res.pin_faceplate_mm[d], true_pin_fp[d], 0.02);
    }
    EXPECT_LT(RotErrDeg(root_res.T_base_posroot, RpySe3(true_pos.base_xyz_mm, true_pos.base_rpy_rad)), 0.01);
    EXPECT_LT(root_res.rms_error_mm, 1.0e-4);
    std::vector<std::array<double, 8>> q8_samples;
    const std::array<double, 6> q_seed{0.0, Deg(-20.0), Deg(35.0), 0.0, Deg(-75.0), 0.0};
    for (const auto& s : samples) {
        auto tf = RpySe3(s.tcp_base_mm, {Deg(180.0), 0.0, 0.0});
        robotcore::kinematics::PieperIkSolutionSet ik{};
        ASSERT_EQ(robotcore::kinematics::SolveRobotIk6(pkg.kinematics, tf, tool.tcp_xyz_mm, tool.tcp_rpy_rad, ik, &q_seed), robotcore::kinematics::PieperIkStatus::OK);
        ASSERT_GE(ik.count, 1u);
        const auto& q6 = ik.solutions[0].q;
        q8_samples.push_back({q6[0], q6[1], q6[2], q6[3], q6[4], q6[5], s.e1_rad, s.e2_rad});
    }
    planning::ExternalRoot4PinResult joint_root{};
    ASSERT_EQ(planning::SolveExternalRoot4PinFromJoints(pkg, tool, uncal_pos, q8_samples, joint_root), planning::CalibrationStatus::OK);
    for (int d = 0; d < 3; ++d) EXPECT_NEAR(joint_root.base_xyz_mm[d], true_pos.base_xyz_mm[d], 0.05);
    const auto true_mount = RpySe3({40.0, -25.0, 65.0}, {Deg(5.0), Deg(-4.0), Deg(30.0)});
    auto cal_pos = true_pos; cal_pos.workpiece_mount = true_mount;
    const std::array<std::array<double, 3>, 3> wp_pts{{{0, 0, 0}, {120.0, 0, 0}, {40.0, 90.0, 0}}};
    const std::array<std::pair<double, double>, 3> off_ext{{{Deg(15.0), Deg(-25.0)}, {Deg(-20.0), Deg(40.0)}, {Deg(25.0), Deg(75.0)}}};
    std::array<planning::ExternalRoot4PinSample, 3> off_samples{};
    for (std::size_t k = 0; k < 3u; ++k) {
        robotcore::kinematics::PositionerFkResultPod fk{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(cal_pos, off_ext[k].first, off_ext[k].second, fk, true), robotcore::kinematics::PositionerStatus::OK);
        off_samples[k] = {Xform(fk.world_to_workpiece, wp_pts[k]), off_ext[k].first, off_ext[k].second};
    }
    planning::ExternalOffset3PtResult off_res{};
    ASSERT_EQ(planning::SolveExternalOffset3Pt("wp_fixture_ext", true_pos, off_samples, off_res), planning::CalibrationStatus::OK);
    EXPECT_EQ(planning::SolveExternalOffset3Pt("../escape", true_pos, off_samples, off_res), planning::CalibrationStatus::INVALID_ARGUMENT);
    EXPECT_EQ(planning::SolveExternalOffset3Pt("CON", true_pos, off_samples, off_res), planning::CalibrationStatus::INVALID_ARGUMENT);
    EXPECT_EQ(planning::SolveExternalOffset3Pt("base", true_pos, off_samples, off_res), planning::CalibrationStatus::INVALID_ARGUMENT);
    EXPECT_EQ(planning::SolveExternalOffset3Pt("faceplate", true_pos, off_samples, off_res), planning::CalibrationStatus::INVALID_ARGUMENT);
    EXPECT_EQ(off_res.frame.parent_id, "faceplate");
    EXPECT_LT(RotErrDeg(off_res.workpiece_mount, true_mount), 0.01);
    for (int d : {3, 7, 11}) EXPECT_NEAR(off_res.workpiece_mount[d], true_mount[d], 0.01);
    robotcore::kinematics::FkTransform fk_home{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_seed, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_home));
    const std::array<double, 3> fixed_pin_base{fk_home[3], fk_home[7], fk_home[11]};
    const std::array<std::array<double, 3>, 5> touch_rpys{{{0, Deg(90), 0}, {Deg(18), Deg(78), Deg(15)}, {Deg(-18), Deg(102), Deg(-15)}, {Deg(14), Deg(104), Deg(20)}, {Deg(-16), Deg(76), Deg(-22)}}};
    std::vector<std::array<double, 6>> stat_qs;
    for (const auto& drpy : touch_rpys) {
        auto tf = fk_home;
        const auto r_pert = RpySe3({0, 0, 0}, {drpy[0], drpy[1] - Deg(90), drpy[2]});
        std::array<double, 16> tf_rot{0,0,0,fixed_pin_base[0], 0,0,0,fixed_pin_base[1], 0,0,0,fixed_pin_base[2], 0,0,0,1};
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) for (int k = 0; k < 3; ++k) tf_rot[4 * r + c] += tf[4 * r + k] * r_pert[4 * k + c];
        robotcore::kinematics::PieperIkSolutionSet ik{};
        ASSERT_EQ(robotcore::kinematics::SolveRobotIk6(pkg.kinematics, tf_rot, tool.tcp_xyz_mm, tool.tcp_rpy_rad, ik, &q_seed), robotcore::kinematics::PieperIkStatus::OK);
        stat_qs.push_back(ik.solutions[0].q);
    }
    planning::FixedStationaryTcpResult stat_res{}, known_res{};
    ASSERT_EQ(planning::SolveFixedStationaryTcp(pkg, stat_qs, 0.5, stat_res, nullptr), planning::CalibrationStatus::OK);
    ASSERT_EQ(planning::SolveFixedStationaryTcp(pkg, stat_qs, 0.5, known_res, &tool.tcp_xyz_mm), planning::CalibrationStatus::OK);
    for (int d = 0; d < 3; ++d) {
        EXPECT_NEAR(stat_res.pin_base_mm[d], fixed_pin_base[d], 0.05);
        EXPECT_NEAR(stat_res.tool_xyz_flange_mm[d], tool.tcp_xyz_mm[d], 0.05);
        EXPECT_NEAR(known_res.pin_base_mm[d], fixed_pin_base[d], 0.02);
    }
    const auto tag = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto zdir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b17_u4_zones_" + tag);
    planning::WorkspaceZoneRegistry reg(zdir);
    robotcore::safety::WorkspaceZoneSetPod zset{}, loaded{};
    EXPECT_EQ(reg.LoadLatest(pkg.safety, loaded), planning::CalibrationStatus::NOT_FOUND);
    zset.cartesian_count = 2u;
    zset.cartesian[0] = {1u, robotcore::safety::ZoneMode::INSIDE_STOP, true, {}, {1100.0, 0.0, 500.0}, {0.0, 0.0, Deg(15.0)}, {-90, -90, -90}, {90, 90, 90}};
    zset.cartesian[1] = {2u, robotcore::safety::ZoneMode::INSIDE_PERMITTED, true, {}, {0.0, 0.0, 0.0}, {0, 0, 0}, {-3500, -3500, -1500}, {3500, 3500, 3500}};
    zset.axis_count = 1u;
    zset.axis[0] = {3u, robotcore::safety::ZoneMode::OUTSIDE_STOP, 0x00FFu, {}, {-4, -4, -4, -4, -4, -4, -4, -4, 0, 0, 0}, {4, 4, 4, 4, 4, 4, 4, 4, 0, 0, 0}};
    ASSERT_EQ(reg.Save(pkg.safety, zset), planning::CalibrationStatus::OK);
    EXPECT_EQ(reg.Revision(), 1ULL);
    zset.cartesian[0].max_xyz_mm = {120.0, 120.0, 120.0};
    ASSERT_EQ(reg.Save(pkg.safety, zset), planning::CalibrationStatus::OK);
    EXPECT_EQ(reg.Revision(), 2ULL);
    EXPECT_TRUE(std::filesystem::exists(zdir / "workspace_zones_rev_000001.json"));
    EXPECT_TRUE(std::filesystem::exists(zdir / "workspace_zones_rev_000002.json"));
    ASSERT_EQ(reg.LoadLatest(pkg.safety, loaded), planning::CalibrationStatus::OK);
    EXPECT_EQ(loaded.cartesian_count, 2u);
    EXPECT_DOUBLE_EQ(loaded.cartesian[0].max_xyz_mm[0], 120.0);
    { std::ofstream corrupt(zdir / "workspace_zones_rev_000003.json", std::ios::binary); corrupt << "{corrupt_json"; }
    EXPECT_EQ(reg.LoadLatest(pkg.safety, loaded), planning::CalibrationStatus::PARSE_ERROR);
}
TEST(ExternalCalibAndZonesProperty, MirrorReflectionCoupledRankDegeneracyAndTrajectoryZoneBlocking) {
    const auto pkg = LoadMa2010Pkg8();
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{};
    ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg, pos));
    const std::array<double, 3> pin_fp{200.0, 80.0, 30.0};
    std::vector<planning::ExternalRoot4PinSample> valid_s, refl_s, one_axis_s, cluster_s, coupled_deg_s;
    const std::array<std::pair<double, double>, 5> ext5{{{0, 0}, {0.5, 0.6}, {-0.45, -0.7}, {0.6, -1.1}, {-0.5, 1.2}}};
    for (std::size_t k = 0; k < 5u; ++k) {
        robotcore::kinematics::PositionerFkResultPod fk{}, fk1{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pos, ext5[k].first, ext5[k].second, fk, true), robotcore::kinematics::PositionerStatus::OK);
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pos, 0.2, -1.2 + 0.6 * static_cast<double>(k), fk1, true), robotcore::kinematics::PositionerStatus::OK);
        const auto p = Xform(fk.world_to_faceplate, pin_fp);
        valid_s.push_back({p, ext5[k].first, ext5[k].second});
        refl_s.push_back({{-p[0], p[1], p[2]}, ext5[k].first, ext5[k].second});
        one_axis_s.push_back({Xform(fk1.world_to_faceplate, pin_fp), 0.2, -1.2 + 0.6 * static_cast<double>(k)});
        cluster_s.push_back({{p[0], p[1], p[2]}, ext5[0].first, ext5[0].second});
    }
    // Coupled 9-DOF rank-8 degeneracy at non-identity base_rpy_rad: pin on E2 spin axis (0,0,50)
    auto rot_pos = pos; rot_pos.base_rpy_rad = {Deg(90.0), Deg(-20.0), Deg(135.0)};
    for (const auto& [e1d, e2d] : std::array<std::pair<double, double>, 4>{{{-120, -45}, {-40, 45}, {40, 45}, {120, -45}}}) {
        robotcore::kinematics::PositionerFkResultPod fk{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(rot_pos, Deg(e1d), Deg(e2d), fk, true), robotcore::kinematics::PositionerStatus::OK);
        coupled_deg_s.push_back({Xform(fk.world_to_faceplate, {0.0, 0.0, 50.0}), Deg(e1d), Deg(e2d)});
    }
    planning::ExternalRoot4PinResult sentinel{}; sentinel.rms_error_mm = 77.0;
    EXPECT_EQ(planning::SolveExternalRoot4Pin(pos, refl_s, sentinel), planning::CalibrationStatus::HIGH_RESIDUAL);
    EXPECT_EQ(planning::SolveExternalRoot4Pin(pos, one_axis_s, sentinel), planning::CalibrationStatus::DEGENERATE_POSES);
    EXPECT_EQ(planning::SolveExternalRoot4Pin(pos, cluster_s, sentinel), planning::CalibrationStatus::DEGENERATE_POSES);
    EXPECT_EQ(planning::SolveExternalRoot4Pin(pos, coupled_deg_s, sentinel), planning::CalibrationStatus::DEGENERATE_POSES);
    EXPECT_DOUBLE_EQ(sentinel.rms_error_mm, 77.0);
    std::array<double, 11> q0{0.0, 0.2, -0.2, 0.0, 0.5, 0.0, 0.0, 0.0, 0, 0, 0}, q1 = q0;
    q1[0] = 0.25; q1[6] = 0.4;
    robotcore::kinematics::FkTransform fk_mid{};
    const std::array<double, 6> q6_mid{0.125, 0.2, -0.2, 0.0, 0.5, 0.0};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q6_mid, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_mid));
    std::vector<std::array<double, 11>> steps11{q0, {0.125, 0.2, -0.2, 0.0, 0.5, 0.0, 0.2, 0.0, 0, 0, 0}, q1};
    robotcore::safety::WorkspaceZoneSetPod zs{};
    zs.cartesian_count = 1u;
    zs.cartesian[0] = {7u, robotcore::safety::ZoneMode::INSIDE_STOP, true, {}, {fk_mid[3], fk_mid[7], fk_mid[11]}, {0, 0, 0}, {-40, -40, -40}, {40, 40, 40}};
    const auto zrep = planning::CheckTrajectoryWorkspaceZones(pkg.safety, tool, zs, steps11, &q0);
    EXPECT_EQ(zrep.verdict, robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    EXPECT_EQ(zrep.violated_zone_id, 7u);
    EXPECT_EQ(zrep.violating_step, 1u);
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones(pkg.safety, tool, zs, {q0}, &steps11[1]).verdict, robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    const jobs::ToolFrameSnapshot dual_tool{"alt_torch", "base", {0.0, 0.0, 450.0}, {0.0, 0.0, 0.0}};
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones(pkg.safety, dual_tool, zs, steps11, &q0).verdict, robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    auto bad_sc = pkg.safety; bad_sc.num_joints = 0;
    const std::vector<std::array<double, 6>> steps6{{0, 0.2, -0.2, 0, 0.5, 0}, q6_mid};
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones6(bad_sc, tool, zs, steps6).verdict, robotcore::safety::ZoneVerdict::INVALID_CONFIG);
    const jobs::ToolFrameSnapshot bad_tool{"torch_default", "flange", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones(pkg.safety, bad_tool, zs, steps11).verdict, robotcore::safety::ZoneVerdict::INVALID_INPUT);
    zs.cartesian[0].origin_xyz_mm = {fk_mid[3] + 900.0, fk_mid[7], fk_mid[11]};
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones(pkg.safety, tool, zs, steps11, &q0).verdict, robotcore::safety::ZoneVerdict::CLEAR);
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones6(pkg.safety, tool, zs, steps6).verdict, robotcore::safety::ZoneVerdict::CLEAR);
    zs.axis_count = 1u;
    zs.axis[0] = {9u, robotcore::safety::ZoneMode::OUTSIDE_STOP, 0x00C0u, {}, {0, 0, 0, 0, 0, 0, -1.0, -1.0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 1.0, 1.0, 0, 0, 0}};
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones6(pkg.safety, tool, zs, steps6).verdict, robotcore::safety::ZoneVerdict::INVALID_INPUT);
    const std::array<double, 5> ext_ok{0.2, -0.3, 0, 0, 0}, ext_bad{1.5, 0.0, 0, 0, 0};
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones6(pkg.safety, tool, zs, steps6, nullptr, &ext_ok).verdict, robotcore::safety::ZoneVerdict::CLEAR);
    EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones6(pkg.safety, tool, zs, steps6, nullptr, &ext_bad).verdict, robotcore::safety::ZoneVerdict::AXIS_ZONE_VIOLATION);
}
TEST(ExternalCalibAndZonesFuzz, FiveThousandAdversarialSamplesAndZonePayloadsNeverCrash) {
    const auto pkg = LoadMa2010Pkg8();
    const jobs::ToolFrameSnapshot tool{"torch_default", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos{};
    ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg, pos));
    std::mt19937_64 rng(20261127ULL);
    std::uniform_real_distribution<double> u_mm(-2500.0, 2500.0), u_ang(-4.0, 4.0);
    const double specials[3] = {0.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
    for (int it = 0; it < 5000; ++it) {
        const std::size_t n = static_cast<std::size_t>(it % 7);
        std::vector<planning::ExternalRoot4PinSample> samps(n);
        for (std::size_t k = 0; k < n; ++k) {
            samps[k] = {{u_mm(rng), u_mm(rng), u_mm(rng)}, u_ang(rng), u_ang(rng)};
            if ((it % 11) == 0 && k == 0u) samps[k].tcp_base_mm[0] = specials[it % 3];
        }
        planning::ExternalRoot4PinResult r4{};
        const auto st = planning::SolveExternalRoot4Pin(pos, samps, r4);
        if (st == planning::CalibrationStatus::OK) EXPECT_TRUE(std::isfinite(r4.rms_error_mm) && r4.rms_error_mm <= 1.0);
        robotcore::safety::WorkspaceZoneSetPod fz{};
        fz.cartesian_count = static_cast<uint8_t>(it % 10);
        fz.cartesian[0].mode = static_cast<robotcore::safety::ZoneMode>(it % 5);
        fz.cartesian[0].min_xyz_mm = {u_mm(rng), u_mm(rng), u_mm(rng)};
        fz.cartesian[0].max_xyz_mm = {u_mm(rng), u_mm(rng), u_mm(rng)};
        const std::vector<std::array<double, 11>> q11{{u_ang(rng), 0, 0, 0, 0, 0, 0, 0, 0, 0, (it % 13 == 0) ? 0.5 : 0.0}};
        const auto zr = planning::CheckTrajectoryWorkspaceZones(pkg.safety, tool, fz, q11);
        EXPECT_LE(static_cast<unsigned>(zr.verdict), 4u);
    }
}
TEST(ExternalCalibAndZonesTiming, Sub150usFourPinRootCalibrationLatency) {
    const auto pkg = LoadMa2010Pkg8();
    robotcore::kinematics::PositionerConfigPod pos{};
    ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg, pos));
    std::vector<planning::ExternalRoot4PinSample> samples;
    const std::array<std::pair<double, double>, 5> ext5{{{0, 0}, {0.4, 0.5}, {-0.35, -0.6}, {0.5, -1.0}, {-0.45, 1.1}}};
    for (const auto& [e1, e2] : ext5) {
        robotcore::kinematics::PositionerFkResultPod fk{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pos, e1, e2, fk, true), robotcore::kinematics::PositionerStatus::OK);
        samples.push_back({Xform(fk.world_to_faceplate, {175.0, -110.0, 40.0}), e1, e2});
    }
    planning::ExternalRoot4PinResult res{};
    for (int w = 0; w < 64; ++w) (void)planning::SolveExternalRoot4Pin(pos, samples, res);
    std::vector<double> lat_us; lat_us.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(planning::SolveExternalRoot4Pin(pos, samples, res), planning::CalibrationStatus::OK);
        lat_us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(lat_us.begin(), lat_us.end());
    EXPECT_LT(lat_us[990], 150.0);
}
