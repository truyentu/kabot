#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/FrameCalibrationSolver.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>

namespace {
using namespace robotcontroller::planning;

robotcore::config::RobotPackage LoadFixturePkg() {
    robotcore::config::RobotPackage pkg{};
    if (!robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok) std::abort();
    return pkg;
}
std::array<double, 6> SolvePivotPose(const robotcore::config::RobotPackage& pkg, const std::array<double, 3>& tcp, const std::array<double, 3>& piv, double r, double p, double y, const std::array<double, 6>& seed) {
    const double cr = std::cos(r * 0.5), sr = std::sin(r * 0.5), cp = std::cos(p * 0.5), sp = std::sin(p * 0.5), cy = std::cos(y * 0.5), sy = std::sin(y * 0.5);
    robotcore::kinematics::FkTransform tgt{};
    if (!robotcore::kinematics::PoseToFkTransform(piv[0], piv[1], piv[2], cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr, cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr, tgt)) std::abort();
    robotcore::kinematics::PieperIkSolutionSet ik{};
    if (robotcore::kinematics::SolvePieperIk6(pkg.kinematics, tgt, tcp, {0, 0, 0}, ik, &seed) != robotcore::kinematics::PieperIkStatus::OK || ik.count == 0) std::abort();
    robotcore::kinematics::PieperIkSolution sol{};
    if (robotcore::kinematics::SelectNearestPieperSolution(ik, seed, sol) != robotcore::kinematics::PieperIkStatus::OK) std::abort();
    return sol.q;
}
std::array<double, 9> MakeRot3(double r, double p, double y) {
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr};
}
std::array<double, 3> ApplySE3(const std::array<double, 9>& r, const std::array<double, 3>& t, const std::array<double, 3>& v) {
    return {t[0] + r[0] * v[0] + r[1] * v[1] + r[2] * v[2], t[1] + r[3] * v[0] + r[4] * v[1] + r[5] * v[2], t[2] + r[6] * v[0] + r[7] * v[1] + r[8] * v[2]};
}
}  // namespace

TEST(CalibAndCollisionTest, UnitTcp4PointWorkpiece3PointRegistryAndCapsuleObbCollision) {
    const auto pkg = LoadFixturePkg();
    const std::array<double, 6> home_q{0.0, 0.4014257, 0.1047198, 0.0, 0.5061455, 0.0};
    robotcore::kinematics::FkTransform home_fk{};
    const std::array<double, 3> true_tcp{12.5, -8.0, 145.0};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, home_q, true_tcp, {0, 0, 0}, home_fk));
    const std::array<double, 3> pivot{home_fk[3], home_fk[7], home_fk[11]};
    const double kPi = 3.14159265358979323846;
    std::vector<std::array<double, 6>> samples = {
        SolvePivotPose(pkg, true_tcp, pivot, 0.0, kPi * 0.5, 0.0, home_q), SolvePivotPose(pkg, true_tcp, pivot, 0.45, kPi * 0.42, 0.35, home_q),
        SolvePivotPose(pkg, true_tcp, pivot, -0.45, kPi * 0.58, -0.35, home_q), SolvePivotPose(pkg, true_tcp, pivot, 0.30, kPi * 0.65, -0.40, home_q),
        SolvePivotPose(pkg, true_tcp, pivot, -0.35, kPi * 0.35, 0.45, home_q)};

    TcpCalibrationResult tcp_res{};
    ASSERT_EQ(SolveTcpPivotCalibration(pkg, samples, 2.0, tcp_res), CalibrationStatus::OK);
    EXPECT_NEAR(tcp_res.tcp_xyz_mm[0], true_tcp[0], 0.05); EXPECT_NEAR(tcp_res.tcp_xyz_mm[1], true_tcp[1], 0.05); EXPECT_NEAR(tcp_res.tcp_xyz_mm[2], true_tcp[2], 0.05);
    EXPECT_LT(tcp_res.rms_residual_mm, 0.05);
    EXPECT_EQ(SolveTcpPivotCalibration(pkg, {samples[0], samples[1], samples[2]}, 2.0, tcp_res), CalibrationStatus::INSUFFICIENT_POINTS);
    EXPECT_EQ(SolveTcpPivotCalibration(pkg, std::vector<std::array<double, 6>>(4, samples[0]), 2.0, tcp_res), CalibrationStatus::DEGENERATE_POSES);
    std::vector<std::array<double, 6>> single_axis = {
        SolvePivotPose(pkg, true_tcp, pivot, 0.0, kPi * 0.5, -0.4, home_q), SolvePivotPose(pkg, true_tcp, pivot, 0.0, kPi * 0.5, -0.1, home_q),
        SolvePivotPose(pkg, true_tcp, pivot, 0.0, kPi * 0.5, 0.2, home_q), SolvePivotPose(pkg, true_tcp, pivot, 0.0, kPi * 0.5, 0.5, home_q)};
    EXPECT_EQ(SolveTcpPivotCalibration(pkg, single_axis, 2.0, tcp_res), CalibrationStatus::DEGENERATE_POSES);
    auto corrupted = samples; corrupted[2][0] += 0.15;
    EXPECT_EQ(SolveTcpPivotCalibration(pkg, corrupted, 1.5, tcp_res), CalibrationStatus::HIGH_RESIDUAL);

    CalibratedFrameEntry wp_entry{};
    ASSERT_EQ(SolveWorkpieceFrame3Point("wp_cell_01", {500.0, 100.0, 200.0}, {600.0, 100.0, 200.0}, {520.0, 250.0, 200.0}, wp_entry), CalibrationStatus::OK);
    std::array<double, 16> inv{}; double inv_err = 1.0;
    EXPECT_TRUE(robotcontroller::adapters::VerifyRigidTransformAndInverse(wp_entry.transform_parent_to_frame, inv, inv_err));
    EXPECT_EQ(SolveWorkpieceFrame3Point("wp_bad", {0, 0, 0}, {50, 0, 0}, {100, 0, 0}, wp_entry), CalibrationStatus::DEGENERATE_POSES);

    const auto reg_dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("u3_frames_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(reg_dir);
    { std::ofstream f(reg_dir / "frame_registry_rev_000001.json.tmp", std::ios::binary); f << "orphan"; }
    FrameCatalogRegistry reg(reg_dir);
    ASSERT_EQ(reg.UpsertFrame(wp_entry), CalibrationStatus::OK); EXPECT_EQ(reg.Revision(), 2ULL);
    FrameCatalogRegistry reg2(reg_dir); CalibratedFrameEntry loaded_wp{};
    ASSERT_EQ(reg2.FindFrame("wp_cell_01", loaded_wp), CalibrationStatus::OK); EXPECT_NEAR(loaded_wp.transform_parent_to_frame[3], 500.0, 1e-9);

    const robotcontroller::jobs::ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    robotcore::kinematics::FkTransform tcp_home{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, home_q, tool.tcp_xyz_mm, tool.tcp_rpy_rad, tcp_home));

    nlohmann::json ws_clean = {
        {"schema_version", "world-snapshot/0.1"}, {"ts_ns", 1000000000ULL}, {"scene_revision", 1ULL}, {"producer", "robotperception"}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
        {"frames", nlohmann::json::array({
            {{"frame_id", "fixture"}, {"parent_id", "base"}, {"transform_parent_to_frame", {1, 0, 0, tcp_home[3], 0, 1, 0, tcp_home[7], 0, 0, 1, 0, 0, 0, 0, 1}}},
            {{"frame_id", "workpiece"}, {"parent_id", "fixture"}, {"transform_parent_to_frame", {0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1, tcp_home[11], 0, 0, 0, 1}}}})},
        {"obstacles", nlohmann::json::array({
            {{"obstacle_id", "wp_plate"}, {"frame_id", "workpiece"}, {"kind", "workpiece"}, {"center_mm", {45.0 * tcp_home[6], -45.0 * tcp_home[2], 45.0 * tcp_home[10]}}, {"half_extents_mm", {20.0, 20.0, 20.0}}, {"quat_wxyz", {0.9238795, 0.0, 0.0, 0.3826834}}}})}};
    ValidatedSceneView scene_clean{};
    ASSERT_EQ(ParseWorldSnapshotForPlanning(ws_clean.dump(), scene_clean), CollisionVerdict::CLEAR);
    CollisionCheckConfig ccfg{};
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, home_q, scene_clean, 1200000000ULL, ccfg, false).verdict, CollisionVerdict::OBB_COLLISION);
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, home_q, scene_clean, 1200000000ULL, ccfg, true).verdict, CollisionVerdict::CLEAR);
    CollisionCheckConfig zero_wp = ccfg; zero_wp.workpiece_torch_clearance_mm = 0.0;
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, home_q, scene_clean, 1200000000ULL, zero_wp, true).verdict, CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, home_q, scene_clean, 5000000000ULL, ccfg, true).verdict, CollisionVerdict::SCENE_STALE);
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, {0.0, 0.0, -kPi * 0.5, 0.0, -kPi * 0.5, 0.0}, scene_clean, 1200000000ULL, ccfg, true).verdict, CollisionVerdict::SELF_COLLISION);

    nlohmann::json ws_cycle = ws_clean; ws_cycle["frames"][0]["parent_id"] = "workpiece";
    EXPECT_EQ(ParseWorldSnapshotForPlanning(ws_cycle.dump(), scene_clean), CollisionVerdict::SCENE_PARSE_ERROR);
    EXPECT_FALSE(scene_clean.valid);
    ASSERT_EQ(ParseWorldSnapshotForPlanning(ws_clean.dump(), scene_clean), CollisionVerdict::CLEAR);

    nlohmann::json ws_blocked = ws_clean;
    ws_blocked["obstacles"].push_back({{"obstacle_id", "clamp_block"}, {"frame_id", "workpiece"}, {"kind", "fixture"}, {"center_mm", {0.0, 0.0, 0.0}}, {"half_extents_mm", {45.0, 45.0, 45.0}}, {"quat_wxyz", {1, 0, 0, 0}}});
    ValidatedSceneView scene_blocked{};
    ASSERT_EQ(ParseWorldSnapshotForPlanning(ws_blocked.dump(), scene_blocked), CollisionVerdict::CLEAR);
    const auto rep_hit = CheckPoseCollisionFree(pkg, tool, home_q, scene_blocked, 1200000000ULL, ccfg, true);
    EXPECT_EQ(rep_hit.verdict, CollisionVerdict::OBB_COLLISION); EXPECT_EQ(rep_hit.colliding_id, "clamp_block");

    CollisionCheckConfig high_floor = ccfg; high_floor.floor_z_mm = tcp_home[11] + 50.0;
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, home_q, scene_clean, 1200000000ULL, high_floor, true).verdict, CollisionVerdict::FLOOR_COLLISION);
}

TEST(CalibAndCollisionTest, PropertyFuzzAndTrajectoryCollisionTiming) {
    const auto pkg = LoadFixturePkg();
    const robotcontroller::jobs::ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    const std::array<double, 6> q0{0.0, 0.4014257, 0.1047198, 0.0, 0.5061455, 0.0};
    std::array<double, 6> q1 = q0, q_mid = q0; q1[0] += 0.36; q_mid[0] += 0.18;
    robotcore::trajectory::JointMotionLimits6 lim{};
    ASSERT_EQ(robotcore::trajectory::BuildJointMotionLimits6(pkg.safety, pkg.motion.max_jerk_rad_s3, lim), robotcore::trajectory::LimitsStatus::OK);
    robotcore::trajectory::JointPtp6Plan plan{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(lim, {q0, q1, 0.5}, plan), robotcore::trajectory::Ptp6PlanStatus::OK);

    robotcore::kinematics::FkTransform fk_mid{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_mid, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_mid));
    nlohmann::json ws_mid = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", 1000000000ULL}, {"scene_revision", 2ULL}, {"producer", "robotperception"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
                             {"obstacles", nlohmann::json::array({{{"obstacle_id", "mid_clamp"}, {"frame_id", "base"}, {"kind", "fixture"}, {"center_mm", {fk_mid[3], fk_mid[7], fk_mid[11]}}, {"half_extents_mm", {25.0, 25.0, 25.0}}, {"quat_wxyz", {1, 0, 0, 0}}}})}};
    ValidatedSceneView scene_mid{};
    ASSERT_EQ(ParseWorldSnapshotForPlanning(ws_mid.dump(), scene_mid), CollisionVerdict::CLEAR);
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, q0, scene_mid, 1100000000ULL, {}, false).verdict, CollisionVerdict::CLEAR);
    EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, q1, scene_mid, 1100000000ULL, {}, false).verdict, CollisionVerdict::CLEAR);
    EXPECT_EQ(CheckPlansCollisionFree(pkg, tool, {plan}, {false}, scene_mid, 1100000000ULL, {}).verdict, CollisionVerdict::OBB_COLLISION);

    std::mt19937_64 rng(0xE503B9ULL);
    std::uniform_real_distribution<double> u_coord(-200.0, 200.0), u_ang(-3.1, 3.1);
    for (int i = 0; i < 1000; ++i) {
        const auto r_obb = MakeRot3(u_ang(rng), u_ang(rng), u_ang(rng)), r_iso = MakeRot3(u_ang(rng), u_ang(rng), u_ang(rng));
        const std::array<double, 3> t_iso{u_coord(rng), u_coord(rng), u_coord(rng)}, p0{u_coord(rng), u_coord(rng), u_coord(rng)}, p1{u_coord(rng), u_coord(rng), u_coord(rng)};
        SceneObbInBase obb{"b", "fixture", {u_coord(rng), u_coord(rng), u_coord(rng)}, {20.0, 30.0, 40.0}, r_obb};
        std::array<double, 9> r_prod{};
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) r_prod[static_cast<std::size_t>(3 * r + c)] = r_iso[static_cast<std::size_t>(3 * r)] * r_obb[static_cast<std::size_t>(c)] + r_iso[static_cast<std::size_t>(3 * r + 1)] * r_obb[static_cast<std::size_t>(3 + c)] + r_iso[static_cast<std::size_t>(3 * r + 2)] * r_obb[static_cast<std::size_t>(6 + c)];
        const double d_fwd = SegmentToObbDistanceMm(p0, p1, obb), d_rev = SegmentToObbDistanceMm(p1, p0, obb);
        const double d_iso = SegmentToObbDistanceMm(ApplySE3(r_iso, t_iso, p0), ApplySE3(r_iso, t_iso, p1), {"b", "fixture", ApplySE3(r_iso, t_iso, obb.center_base_mm), obb.half_extents_mm, r_prod});
        EXPECT_GE(d_fwd, 0.0); EXPECT_NEAR(d_fwd, d_rev, 1e-6); EXPECT_NEAR(d_fwd, d_iso, 1e-5);
    }
    for (int i = 0; i < 1000; ++i) {
        std::string fuzz((rng() % 120u) + 1u, '\0');
        for (char& ch : fuzz) ch = static_cast<char>(rng() & 0xFFu);
        ValidatedSceneView sv{}; if (ParseWorldSnapshotForPlanning(fuzz, sv) != CollisionVerdict::CLEAR) EXPECT_FALSE(sv.valid);
        std::array<double, 6> bad_q = q0; bad_q[i % 6] = (i % 3 == 0) ? std::numeric_limits<double>::quiet_NaN() : (i % 3 == 1 ? std::numeric_limits<double>::infinity() : 1.0e160);
        auto bad_tool = tool; if (i % 3 == 2) bad_tool.tcp_xyz_mm[0] = 1.0e160;
        EXPECT_EQ(CheckPoseCollisionFree(pkg, bad_tool, bad_q, sv, 1000ULL, {}, false).verdict, CollisionVerdict::INVALID_INPUT);
    }
    nlohmann::json ws = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", 1000000000ULL}, {"scene_revision", 2ULL}, {"producer", "robotperception"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
                         {"obstacles", nlohmann::json::array({{{"obstacle_id", "tbl"}, {"frame_id", "base"}, {"kind", "table"}, {"center_mm", {600.0, 0.0, -300.0}}, {"half_extents_mm", {800.0, 800.0, 25.0}}, {"quat_wxyz", {1, 0, 0, 0}}}})}};
    ValidatedSceneView scene{}; ASSERT_EQ(ParseWorldSnapshotForPlanning(ws.dump(), scene), CollisionVerdict::CLEAR);
    std::vector<double> us_samples; us_samples.reserve(400);
    for (int i = 0; i < 400; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto r = CheckPlansCollisionFree(pkg, tool, {plan}, {true}, scene, 1100000000ULL, {});
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(r.verdict, CollisionVerdict::CLEAR); us_samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us_samples.begin(), us_samples.end());
    std::cout << "[E5U3_COLLISION_PLAN_US] p50=" << us_samples[200] << " p99=" << us_samples[396] << "\n";
    EXPECT_LT(us_samples[396], 5000.0);
}
