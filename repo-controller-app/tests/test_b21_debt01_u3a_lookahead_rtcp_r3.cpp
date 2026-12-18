#include <gtest/gtest.h>
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/RtcpWeldPlanner.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/NdofKinematics.hpp>
#include <robotcore/kinematics/PositionerKinematics.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::exec;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;

constexpr double kPi = 3.14159265358979323846;

std::string FixturePath(const char* name) {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / name).string();
}

robotcore::config::RobotPackage LoadPkg(const std::string& path) {
    robotcore::config::RobotPackage pkg{};
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(path, pkg).ok) << path;
    return pkg;
}

std::filesystem::path WriteLegacy6r2Yaml(const std::string& name) {
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "b21_u3a";
    std::filesystem::create_directories(dir);
    const auto p = dir / (name + ".yaml");
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    out << "name: ma2010_d500_8axis_u3a\n"
           "kinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, "
           "tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
           "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, "
           "limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
           "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, "
           "limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
           "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, "
           "limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
           "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, "
           "limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
           "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, "
           "limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
           "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, "
           "limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
           "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: ["
           "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, "
           "limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},"
           "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, "
           "limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n"
           "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, "
           "check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, "
           "workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, "
           "sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, "
           "wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    return p;
}

ToolFrameSnapshot DefaultTool(const robotcore::config::RobotPackage& pkg) {
    return {"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
}

void ExtractPoseRpy(const robotcore::kinematics::FkTransform& tf, std::array<double, 3>& xyz, std::array<double, 3>& rpy) noexcept {
    xyz = {tf[3], tf[7], tf[11]};
    const double cp = std::hypot(tf[0], tf[4]);
    const double pitch = std::atan2(-tf[8], cp);
    if (cp > 1.0e-7) rpy = {std::atan2(tf[9], tf[10]), pitch, std::atan2(tf[4], tf[0])};
    else rpy = {0.0, pitch, std::atan2(-tf[1], tf[5])};
}

double Dist3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
    return std::hypot(a[0] - b[0], std::hypot(a[1] - b[1], a[2] - b[2]));
}

double MaxDistToSegment(const std::array<double, 3>& p, const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
    const double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
    const double l2 = dx * dx + dy * dy + dz * dz;
    if (l2 <= 1.0e-12) return Dist3(p, a);
    const double t = std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy + (p[2] - a[2]) * dz) / l2, 0.0, 1.0);
    return Dist3(p, {a[0] + t * dx, a[1] + t * dy, a[2] + t * dz});
}

void AssertSampleInvariants(const robotcore::config::RobotPackage& pkg, const ToolFrameSnapshot& tool,
                            const BurstPreflightResult& res, const std::array<double, 11>& q_start, bool is_t1) {
    ASSERT_FALSE(res.samples.empty());
    const int nj = pkg.safety.num_joints;
    const double dt = static_cast<double>(pkg.safety.cycle_ns) * 1.0e-9;
    for (int j = 0; j < nj; ++j) {
        EXPECT_NEAR(res.samples.front().q_rad[j], q_start[static_cast<std::size_t>(j)], 1.0e-5);
        EXPECT_NEAR(res.samples.front().qd_rad_s[j], 0.0, 1.0e-4);
        EXPECT_NEAR(res.samples.back().qd_rad_s[j], 0.0, 1.0e-3);
    }
    for (const auto& s : res.samples) {
        for (int j = nj; j < 11; ++j) {
            EXPECT_DOUBLE_EQ(s.q_rad[j], 0.0);
            EXPECT_DOUBLE_EQ(s.qd_rad_s[j], 0.0);
            EXPECT_DOUBLE_EQ(s.qdd_rad_s2[j], 0.0);
        }
    }
    if (is_t1) {
        std::array<double, 3> prev_b{}, prev_r{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, q_start, prev_b, prev_r));
        for (const auto& s : res.samples) {
            std::array<double, 11> q{};
            for (int j = 0; j < 11; ++j) q[static_cast<std::size_t>(j)] = s.q_rad[j];
            std::array<double, 3> cur_b{}, cur_r{};
            ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, q, cur_b, cur_r));
            const double vb = Dist3(cur_b, prev_b) / dt;
            EXPECT_LE(vb, 250.0 + 1.0e-2);
            prev_b = cur_b;
        }
    }
}

MotionSegmentIr MakeLinSeg(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy,
                           double speed_mm_s, double c_dis_mm, uint32_t line_no, bool use_rtcp = false) {
    MotionSegmentIr s{};
    s.kind = MotionPrimitiveKind::LIN;
    s.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
    s.target_xyz_rpy_mm_rad = {xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2]};
    s.speed_mm_s = speed_mm_s;
    s.c_dis_mm = c_dis_mm;
    s.use_rtcp = use_rtcp;
    s.span.line_no = line_no;
    std::snprintf(s.span.node_id, sizeof(s.span.node_id), "lin_%u", line_no);
    return s;
}
}  // namespace

// ============================================================================
// GROUP 1 (UNIT): 4-Pass Lookahead + Bezier Blend + CIRC + SLIN + PTP_SPLINE
// ============================================================================
TEST(B21Debt01U3aLookaheadRtcpR3, UnitLookaheadCornerBlendReversalOrientationCircAndSplines) {
    const auto pkg = LoadPkg(FixturePath("robot_package_e2_valid.yaml"));
    const auto tool = DefaultTool(pkg);
    const auto q_home = BuildPackageHomeJoints11(pkg);
    std::array<double, 3> p0{}, r0{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, q_home, p0, r0));

    // 1. 90-deg L-shape LIN-LIN: c_dis=0 (exact stop) vs c_dis=8 mm (4-pass Lookahead + Bezier blend)
    const std::array<double, 3> p1{p0[0] + 55.0, p0[1], p0[2]};
    const std::array<double, 3> p2{p0[0] + 55.0, p0[1] + 55.0, p0[2]};
    const double dt = static_cast<double>(pkg.safety.cycle_ns) * 1.0e-9;

    BurstPreflightContext ctx_auto{pkg, tool, q_home, false, 1.0, 1.0};
    BurstPreflightResult res_exact{}, res_blend{};
    ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {MakeLinSeg(p1, r0, 120.0, 0.0, 10u), MakeLinSeg(p2, r0, 120.0, 0.0, 11u)}, res_exact),
              BurstPreflightStatus::OK) << res_exact.diagnostic_code << ":" << res_exact.detail;
    ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {MakeLinSeg(p1, r0, 120.0, 8.0, 20u), MakeLinSeg(p2, r0, 120.0, 0.0, 21u)}, res_blend),
              BurstPreflightStatus::OK) << res_blend.diagnostic_code << ":" << res_blend.detail;

    AssertSampleInvariants(pkg, tool, res_exact, q_home, false);
    AssertSampleInvariants(pkg, tool, res_blend, q_home, false);
    EXPECT_LT(res_blend.samples.size(), res_exact.samples.size());

    // Measure corner geometry and continuous speed through Bezier corner (no stop-and-go ripple!)
    double min_dist_to_corner_exact = 1.0e9, min_dist_to_corner_blend = 1.0e9;
    double speed_at_corner_blend = 0.0, speed_at_corner_exact = 1.0e9;
    double max_straight_err = 0.0;
    std::array<double, 3> prev_pt = p0;
    for (std::size_t i = 0; i < res_blend.samples.size(); ++i) {
        std::array<double, 11> qi{}; for (int j = 0; j < 6; ++j) qi[static_cast<std::size_t>(j)] = res_blend.samples[i].q_rad[j];
        std::array<double, 3> pt{}, rt{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, qi, pt, rt));
        const double v = (i > 0u) ? (Dist3(pt, prev_pt) / dt) : 0.0;
        const double dc = Dist3(pt, p1);
        if (dc < min_dist_to_corner_blend) { min_dist_to_corner_blend = dc; speed_at_corner_blend = v; }
        // Far from corner (> 10 mm), straightness must be exact (< 0.15 mm)
        if (dc > 10.0) max_straight_err = std::max(max_straight_err, std::min(MaxDistToSegment(pt, p0, p1), MaxDistToSegment(pt, p1, p2)));
        prev_pt = pt;
    }
    prev_pt = p0;
    for (std::size_t i = 0; i < res_exact.samples.size(); ++i) {
        std::array<double, 11> qi{}; for (int j = 0; j < 6; ++j) qi[static_cast<std::size_t>(j)] = res_exact.samples[i].q_rad[j];
        std::array<double, 3> pt{}, rt{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, qi, pt, rt));
        const double v = (i > 0u) ? (Dist3(pt, prev_pt) / dt) : 0.0;
        const double dc = Dist3(pt, p1);
        if (dc < min_dist_to_corner_exact) { min_dist_to_corner_exact = dc; speed_at_corner_exact = v; }
        prev_pt = pt;
    }
    EXPECT_LT(min_dist_to_corner_exact, 0.10);
    EXPECT_LT(speed_at_corner_exact, 2.0);
    // Symmetric quadratic Bezier with d=8mm at 90 deg has exact midpoint deviation d/2 * sin(45 deg) = 2.828 mm <= c_dis
    EXPECT_GT(min_dist_to_corner_blend, 1.5);
    EXPECT_LE(min_dist_to_corner_blend, 8.0 * 0.5 * std::sin(kPi * 0.25) + 0.35);
    EXPECT_GT(speed_at_corner_blend, 25.0);  // Real 4-pass lookahead cruises smoothly through the corner!
    EXPECT_LT(max_straight_err, 0.15);

    // 2. 180-deg reversal with c_dis > 0 -> gracefully downgrades to exact stop (no DEGENERATE_CORNER crash)
    BurstPreflightResult res_rev{};
    ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {MakeLinSeg(p1, r0, 100.0, 8.0, 30u), MakeLinSeg(p0, r0, 100.0, 0.0, 31u)}, res_rev),
              BurstPreflightStatus::OK) << res_rev.diagnostic_code << ":" << res_rev.detail;
    AssertSampleInvariants(pkg, tool, res_rev, q_home, false);

    // 3. Orientation-only LIN & Stationary LIN -> PlanMoveL handles cleanly without Lookahead rejection
    const std::array<double, 3> r_rot{r0[0], r0[1], r0[2] + 0.18};
    BurstPreflightResult res_ori{};
    ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {MakeLinSeg(p0, r_rot, 60.0, 5.0, 35u), MakeLinSeg(p0, r_rot, 60.0, 0.0, 36u)}, res_ori),
              BurstPreflightStatus::OK) << res_ori.diagnostic_code << ":" << res_ori.detail;
    AssertSampleInvariants(pkg, tool, res_ori, q_home, false);

    // 4. Tight-radius CIRC -> centripetal speed clamped v <= sqrt(a_max * R), exact circular arc (< 0.20 mm radial error)
    MotionSegmentIr circ{};
    circ.kind = MotionPrimitiveKind::CIRC; circ.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
    const double R = 18.0;
    const std::array<double, 3> c_ctr{p0[0], p0[1] + R, p0[2]};
    circ.aux_xyz_rpy_mm_rad = {c_ctr[0] + R, c_ctr[1], c_ctr[2], r0[0], r0[1], r0[2]};
    circ.target_xyz_rpy_mm_rad = {c_ctr[0], c_ctr[1] + R, c_ctr[2], r0[0], r0[1], r0[2]};
    circ.speed_mm_s = 350.0; circ.span.line_no = 40u;
    BurstPreflightResult res_circ{};
    ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {circ}, res_circ), BurstPreflightStatus::OK) << res_circ.diagnostic_code << ":" << res_circ.detail;
    AssertSampleInvariants(pkg, tool, res_circ, q_home, false);
    double max_rad_err = 0.0;
    for (const auto& s : res_circ.samples) {
        std::array<double, 11> qi{}; for (int j = 0; j < 6; ++j) qi[static_cast<std::size_t>(j)] = s.q_rad[j];
        std::array<double, 3> pt{}, rt{}; ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, qi, pt, rt));
        max_rad_err = std::max(max_rad_err, std::fabs(Dist3(pt, c_ctr) - R));
    }
    EXPECT_LT(max_rad_err, 0.25);
    // Centripetal speed cap check: v <= sqrt(0.88 * 650 * 18) + margin ~ 101.5 mm/s (strictly << requested 350 mm/s!)
    EXPECT_LT(res_circ.max_tcp_speed_mm_s, 120.0);

    // 4b. Collinear CIRC MUST fail-closed with CIRC_DEGENERATE_ARC
    MotionSegmentIr circ_deg = circ;
    circ_deg.aux_xyz_rpy_mm_rad = {p0[0] + 15.0, p0[1], p0[2], r0[0], r0[1], r0[2]};
    circ_deg.target_xyz_rpy_mm_rad = {p0[0] + 30.0, p0[1], p0[2], r0[0], r0[1], r0[2]};
    BurstPreflightResult res_circ_deg{};
    EXPECT_EQ(RunBurstPreflightPipeline(ctx_auto, {circ_deg}, res_circ_deg), BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS);
    EXPECT_EQ(res_circ_deg.diagnostic_code, "CIRC_DEGENERATE_ARC");
    EXPECT_TRUE(res_circ_deg.samples.empty());

    // 5. SLIN 4-knot C2 Cartesian spline (no stop at interior knots) + duplicate knot fail-closed DEGENERATE_CORNER
    auto make_slin = [&](const std::array<double, 3>& p, uint32_t ln) {
        auto s = MakeLinSeg(p, r0, 110.0, 0.0, ln); s.kind = MotionPrimitiveKind::SLIN; return s;
    };
    const std::array<double, 3> sk1{p0[0] + 25.0, p0[1] + 12.0, p0[2]};
    const std::array<double, 3> sk2{p0[0] + 50.0, p0[1] + 15.0, p0[2] + 8.0};
    const std::array<double, 3> sk3{p0[0] + 75.0, p0[1] + 5.0, p0[2] + 12.0};
    BurstPreflightResult res_slin{};
    ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {make_slin(sk1, 50u), make_slin(sk2, 51u), make_slin(sk3, 52u)}, res_slin),
              BurstPreflightStatus::OK) << res_slin.diagnostic_code << ":" << res_slin.detail;
    AssertSampleInvariants(pkg, tool, res_slin, q_home, false);
    double min_d_sk1 = 1.0e9, v_at_sk1 = 0.0, min_d_sk2 = 1.0e9, v_at_sk2 = 0.0;
    prev_pt = p0;
    for (std::size_t i = 0; i < res_slin.samples.size(); ++i) {
        std::array<double, 11> qi{}; for (int j = 0; j < 6; ++j) qi[static_cast<std::size_t>(j)] = res_slin.samples[i].q_rad[j];
        std::array<double, 3> pt{}, rt{}; ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, qi, pt, rt));
        const double v = (i > 0u) ? (Dist3(pt, prev_pt) / dt) : 0.0;
        if (Dist3(pt, sk1) < min_d_sk1) { min_d_sk1 = Dist3(pt, sk1); v_at_sk1 = v; }
        if (Dist3(pt, sk2) < min_d_sk2) { min_d_sk2 = Dist3(pt, sk2); v_at_sk2 = v; }
        prev_pt = pt;
    }
    EXPECT_LT(min_d_sk1, 0.25);
    EXPECT_LT(min_d_sk2, 0.25);
    EXPECT_GT(v_at_sk1, 20.0);  // Real C2 CartesianSpline does NOT stop at interior knots!
    EXPECT_GT(v_at_sk2, 20.0);

    // Duplicate SLIN knot (< 1e-3 mm) MUST fail-closed DEGENERATE_CORNER
    BurstPreflightResult res_slin_deg{};
    EXPECT_EQ(RunBurstPreflightPipeline(ctx_auto, {make_slin(sk1, 55u), make_slin(sk1, 56u)}, res_slin_deg),
              BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS);
    EXPECT_EQ(res_slin_deg.diagnostic_code, "DEGENERATE_CORNER");
    EXPECT_TRUE(res_slin_deg.samples.empty());

    // 6. PTP_SPLINE 4-knot C2 JointSplineN + degenerate duplicate knot fail-closed
    auto make_ps = [&](const std::array<double, 11>& q, uint32_t ln) {
        MotionSegmentIr s{}; s.kind = MotionPrimitiveKind::PTP_SPLINE; s.space = TargetSpaceKind::JOINT_RAD;
        s.target_q_rad = q; s.vel_scale = 0.6; s.span.line_no = ln; return s;
    };
    auto qk1 = q_home; qk1[0] += 0.12; qk1[1] -= 0.05;
    auto qk2 = q_home; qk2[0] += 0.24; qk2[1] -= 0.08; qk2[2] += 0.06;
    auto qk3 = q_home; qk3[0] += 0.32; qk3[1] -= 0.04; qk3[2] += 0.09;
    BurstPreflightResult res_ps{};
    ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {make_ps(qk1, 60u), make_ps(qk2, 61u), make_ps(qk3, 62u)}, res_ps),
              BurstPreflightStatus::OK) << res_ps.diagnostic_code << ":" << res_ps.detail;
    AssertSampleInvariants(pkg, tool, res_ps, q_home, false);
    double min_q_d = 1.0e9, qd_at_qk2 = 0.0;
    for (const auto& s : res_ps.samples) {
        double d2 = 0.0, v2 = 0.0;
        for (int j = 0; j < 6; ++j) { const double dq = s.q_rad[j] - qk2[static_cast<std::size_t>(j)]; d2 += dq * dq; v2 += s.qd_rad_s[j] * s.qd_rad_s[j]; }
        if (std::sqrt(d2) < min_q_d) { min_q_d = std::sqrt(d2); qd_at_qk2 = std::sqrt(v2); }
    }
    EXPECT_LT(min_q_d, 0.01);
    EXPECT_GT(qd_at_qk2, 0.05);  // Continuous C2 JointSplineN speed through interior knot!

    BurstPreflightResult res_ps_deg{};
    EXPECT_EQ(RunBurstPreflightPipeline(ctx_auto, {make_ps(qk1, 65u), make_ps(qk1, 66u)}, res_ps_deg),
              BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS);
    EXPECT_EQ(res_ps_deg.diagnostic_code, "DEGENERATE_KNOTS");
}

// ============================================================================
// GROUP 1B (UNIT): 6R+2 Legacy DH RTCP + Prescribed E1/E2 + ExAxIgnore +
//                  Dynamic OBB Collision (6R+2 & 9-DOF) + T1 Dual-Frame Cap
// ============================================================================
TEST(B21Debt01U3aLookaheadRtcpR3, UnitLegacy6r2RtcpDynamicObbExAxIgnoreAndT1DualFrame) {
    const auto pkg8 = LoadPkg(WriteLegacy6r2Yaml("pkg8_u3a").string());
    ASSERT_TRUE(IsLegacy6rStandardDh(pkg8));
    ASSERT_EQ(pkg8.safety.num_joints, 8);
    ASSERT_EQ(pkg8.ndof_urdf.configured, 1u);
    ASSERT_EQ(pkg8.ndof_urdf.ext_dof, 2u);
    ASSERT_EQ(pkg8.ndof_urdf.positioner_configured, 1u);

    const auto tool8 = DefaultTool(pkg8);
    const auto q_home8 = BuildPackageHomeJoints11(pkg8);
    robotcore::kinematics::FkTransform wp_home_tf{}, w_home_tf{};
    robotcore::kinematics::NdofJacobian6x11 jrel{};
    ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
                  pkg8.ndof_urdf, q_home8, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wp_home_tf, jrel, &w_home_tf),
              robotcore::kinematics::NdofStatus::OK);
    std::array<double, 3> wp0_xyz{}, wp0_rpy{};
    ExtractPoseRpy(wp_home_tf, wp0_xyz, wp0_rpy);

    // 1. 6R+2 Legacy DH RTCP redundant (!has_ext_axes): move +40 mm in workpiece frame with use_rtcp=true
    {
        MotionSegmentIr seg = MakeLinSeg({wp0_xyz[0] + 40.0, wp0_xyz[1] + 20.0, wp0_xyz[2]}, wp0_rpy, 80.0, 0.0, 101u, true);
        BurstPreflightContext ctx{pkg8, tool8, q_home8, false, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        AssertSampleInvariants(pkg8, tool8, res, q_home8, false);
        std::array<double, 11> q_end{};
        for (int j = 0; j < 8; ++j) q_end[static_cast<std::size_t>(j)] = res.samples.back().q_rad[j];
        robotcore::kinematics::FkTransform wp_end_tf{};
        ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
                      pkg8.ndof_urdf, q_end, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wp_end_tf, jrel),
                  robotcore::kinematics::NdofStatus::OK);
        EXPECT_NEAR(wp_end_tf[3], wp0_xyz[0] + 40.0, 0.25);
        EXPECT_NEAR(wp_end_tf[7], wp0_xyz[1] + 20.0, 0.25);
        EXPECT_NEAR(wp_end_tf[11], wp0_xyz[2], 0.25);
    }

    // 2. 6R+2 Legacy DH RTCP with explicit prescribed E1/E2 (has_ext_axes == true)
    {
        MotionSegmentIr seg = MakeLinSeg({wp0_xyz[0] + 25.0, wp0_xyz[1], wp0_xyz[2]}, wp0_rpy, 70.0, 0.0, 102u, true);
        seg.has_ext_axes = true;
        seg.target_q_rad[6] = 0.22;   // E1 tilt +12.6 deg
        seg.target_q_rad[7] = -0.28;  // E2 rotate -16.0 deg
        BurstPreflightContext ctx{pkg8, tool8, q_home8, false, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        AssertSampleInvariants(pkg8, tool8, res, q_home8, false);
        std::array<double, 11> q_end{};
        for (int j = 0; j < 8; ++j) q_end[static_cast<std::size_t>(j)] = res.samples.back().q_rad[j];
        EXPECT_NEAR(q_end[6], 0.22, 1.0e-4);
        EXPECT_NEAR(q_end[7], -0.28, 1.0e-4);
        robotcore::kinematics::FkTransform wp_end_tf{};
        ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
                      pkg8.ndof_urdf, q_end, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wp_end_tf, jrel),
                  robotcore::kinematics::NdofStatus::OK);
        EXPECT_NEAR(wp_end_tf[3], wp0_xyz[0] + 25.0, 0.25);
        EXPECT_NEAR(wp_end_tf[7], wp0_xyz[1], 0.25);
        EXPECT_NEAR(wp_end_tf[11], wp0_xyz[2], 0.25);
    }

    // 3. 6R+2 RTCP + ex_ax_ignore_mask:
    //    (a) full positioner freeze (0x03) -> E1/E2 held at seed AND workpiece TCP hits exact target (< 0.25 mm)
    //    (b) partial positioner freeze (0x01, !has_ext_axes) -> fail-closed RTCP_PARTIAL_EXT_IGNORE_UNSUPPORTED
    {
        MotionSegmentIr seg = MakeLinSeg({wp0_xyz[0] + 30.0, wp0_xyz[1] - 15.0, wp0_xyz[2]}, wp0_rpy, 75.0, 0.0, 103u, true);
        seg.ex_ax_ignore_mask = 0x03u;
        BurstPreflightContext ctx{pkg8, tool8, q_home8, false, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        for (const auto& s : res.samples) {
            EXPECT_NEAR(s.q_rad[6], q_home8[6], 1.0e-9);
            EXPECT_NEAR(s.q_rad[7], q_home8[7], 1.0e-9);
        }
        std::array<double, 11> q_end{};
        for (int j = 0; j < 8; ++j) q_end[static_cast<std::size_t>(j)] = res.samples.back().q_rad[j];
        robotcore::kinematics::FkTransform wp_end_tf{};
        ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
                      pkg8.ndof_urdf, q_end, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wp_end_tf, jrel),
                  robotcore::kinematics::NdofStatus::OK);
        EXPECT_NEAR(wp_end_tf[3], wp0_xyz[0] + 30.0, 0.25);
        EXPECT_NEAR(wp_end_tf[7], wp0_xyz[1] - 15.0, 0.25);

        MotionSegmentIr seg_partial = seg; seg_partial.ex_ax_ignore_mask = 0x01u;
        BurstPreflightResult res_part{};
        EXPECT_NE(RunBurstPreflightPipeline(ctx, {seg_partial}, res_part), BurstPreflightStatus::OK);
        EXPECT_EQ(res_part.diagnostic_code, "RTCP_PARTIAL_EXT_IGNORE_UNSUPPORTED");
        EXPECT_TRUE(res_part.samples.empty());
    }

    // 4. P4 Dynamic OBB Collision on 6R+2 legacy DH: workpiece OBB CLEAR at home E1=0, swings into TCP when E1 rotates!
    {
        robotcore::kinematics::PositionerConfigPod pcfg{};
        ASSERT_TRUE(BuildPositionerConfigFromPackage(pkg8, pcfg));
        robotcore::kinematics::PositionerFkResultPod fk0{}, fk1{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, 0.0, 0.0, fk0, true), robotcore::kinematics::PositionerStatus::OK);
        const double e1_rot = 0.85;
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, e1_rot, 0.0, fk1, true), robotcore::kinematics::PositionerStatus::OK);
        // Compute a point fixed on the workpiece that lands EXACTLY on the stationary robot's home TCP when E1 = 0.60!
        // p_wp_in_fp = inv(T_fp(e1_rot)) * p_tcp_home -> at home E1=0, p_home = T_fp(0) * p_wp_in_fp (far from TCP!).
        const auto& m1 = fk1.world_to_faceplate;
        const std::array<double, 3> p_tcp{w_home_tf[3], w_home_tf[7], w_home_tf[11]};
        const std::array<double, 3> d1{p_tcp[0] - m1[3], p_tcp[1] - m1[7], p_tcp[2] - m1[11]};
        const std::array<double, 3> p_fp{m1[0] * d1[0] + m1[4] * d1[1] + m1[8] * d1[2],
                                         m1[1] * d1[0] + m1[5] * d1[1] + m1[9] * d1[2],
                                         m1[2] * d1[0] + m1[6] * d1[1] + m1[10] * d1[2]};
        const auto& m0 = fk0.world_to_faceplate;
        const std::array<double, 3> obb_home{m0[0] * p_fp[0] + m0[1] * p_fp[1] + m0[2] * p_fp[2] + m0[3],
                                             m0[4] * p_fp[0] + m0[5] * p_fp[1] + m0[6] * p_fp[2] + m0[7],
                                             m0[8] * p_fp[0] + m0[9] * p_fp[1] + m0[10] * p_fp[2] + m0[11]};
        ASSERT_GT(Dist3(obb_home, p_tcp), 150.0);  // Far away and clear at home E1=0!

        ValidatedSceneView scene{};
        scene.valid = true; scene.ts_ns = 1000000ULL;
        scene.obstacles_base.push_back({"wp_swing_clash", "workpiece", obb_home, {25.0, 25.0, 25.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
        // Confirm CLEAR at home
        ASSERT_EQ(CheckPoseCollisionFree11(pkg8, tool8, q_home8, scene, 1000000ULL, {}, false).verdict, CollisionVerdict::CLEAR);

        // Now rotate E1 from 0 -> 0.60 while arm stays at home -> dynamic workpiece OBB MUST hit TCP at P4_COLLISION!
        MotionSegmentIr rot_e1{};
        rot_e1.kind = MotionPrimitiveKind::PTP; rot_e1.space = TargetSpaceKind::JOINT_RAD;
        rot_e1.target_q_rad = q_home8; rot_e1.target_q_rad[6] = e1_rot; rot_e1.vel_scale = 0.25; rot_e1.span.line_no = 104u;
        BurstPreflightContext ctx{pkg8, tool8, q_home8, false, 1.0, 1.0, nullptr, &scene, 1000000ULL, {}, nullptr};
        BurstPreflightResult res{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {rot_e1}, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_TRUE(res.samples.empty());
    }

    // 5. T1 Dual-Frame Cap: fast E1 swing with slow workpiece speed -> base TCP speed MUST stay <= 250 mm/s in T1!
    {
        MotionSegmentIr seg = MakeLinSeg({wp0_xyz[0] + 5.0, wp0_xyz[1], wp0_xyz[2]}, wp0_rpy, 20.0, 0.0, 105u, true);
        seg.has_ext_axes = true;
        seg.target_q_rad[6] = 0.35;  // large tilt relative to 5mm workpiece move -> high world-frame TCP speed if unscaled!
        seg.target_q_rad[7] = 0.0;
        BurstPreflightContext ctx_t1{pkg8, tool8, q_home8, true, 1.0, 1.0};
        BurstPreflightResult res{};
        const auto st = RunBurstPreflightPipeline(ctx_t1, {seg}, res);
        if (st == BurstPreflightStatus::OK) {
            AssertSampleInvariants(pkg8, tool8, res, q_home8, true);
            EXPECT_LE(res.max_tcp_speed_mm_s, 250.0 + 1.0e-3);
        } else {
            EXPECT_EQ(st, BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED);
            EXPECT_TRUE(res.samples.empty());
        }
    }

    // 6. P4 Dynamic OBB Collision on 9-DOF urdf_ndof (6R + 1P track + 2R positioner)
    {
        const auto pkg9 = LoadPkg(FixturePath("ndof_workcell_6r_track_pos_9dof.yaml"));
        const auto tool9 = DefaultTool(pkg9);
        const auto q_home9 = BuildPackageHomeJoints11(pkg9);
        robotcore::kinematics::FkTransform wp9_0{}, w9_0{}, wp9_1{}, w9_1{};
        ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
                      pkg9.ndof_urdf, q_home9, tool9.tcp_xyz_mm, tool9.tcp_rpy_rad, wp9_0, jrel, &w9_0),
                  robotcore::kinematics::NdofStatus::OK);
        auto q_rot9 = q_home9; q_rot9[7] += 0.70;  // pos_tilt rotates +0.70 rad
        ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
                      pkg9.ndof_urdf, q_rot9, tool9.tcp_xyz_mm, tool9.tcp_rpy_rad, wp9_1, jrel, &w9_1),
                  robotcore::kinematics::NdofStatus::OK);
        // T_wp(q) = T_world_tcp * inv(T_wp_to_tcp); find obb_home that lands on w9_0 TCP at q_rot9!
        auto inv_se3 = [](const robotcore::kinematics::FkTransform& t) {
            return robotcore::kinematics::FkTransform{
                t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]),
                t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]),
                t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0, 0, 0, 1};
        };
        auto mul_se3 = [](const robotcore::kinematics::FkTransform& a, const robotcore::kinematics::FkTransform& b) {
            robotcore::kinematics::FkTransform c{};
            for (int r = 0; r < 4; ++r) for (int col = 0; col < 4; ++col) for (int k = 0; k < 4; ++k) c[4 * r + col] += a[4 * r + k] * b[4 * k + col];
            return c;
        };
        const auto twp0 = mul_se3(w9_0, inv_se3(wp9_0));
        const auto twp1 = mul_se3(w9_1, inv_se3(wp9_1));
        const auto inv_delta = mul_se3(twp0, inv_se3(twp1));
        const std::array<double, 3> p_tcp9{w9_0[3], w9_0[7], w9_0[11]};
        const std::array<double, 3> obb9_home{
            inv_delta[0] * p_tcp9[0] + inv_delta[1] * p_tcp9[1] + inv_delta[2] * p_tcp9[2] + inv_delta[3],
            inv_delta[4] * p_tcp9[0] + inv_delta[5] * p_tcp9[1] + inv_delta[6] * p_tcp9[2] + inv_delta[7],
            inv_delta[8] * p_tcp9[0] + inv_delta[9] * p_tcp9[1] + inv_delta[10] * p_tcp9[2] + inv_delta[11]};
        ASSERT_GT(Dist3(obb9_home, p_tcp9), 150.0);

        ValidatedSceneView scene9{}; scene9.valid = true; scene9.ts_ns = 1000000ULL;
        scene9.obstacles_base.push_back({"pos_fixture_9dof", "workpiece", obb9_home, {25.0, 25.0, 25.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
        ASSERT_EQ(CheckPoseCollisionFree11(pkg9, tool9, q_home9, scene9, 1000000ULL, {}, false).verdict, CollisionVerdict::CLEAR);

        MotionSegmentIr seg9{}; seg9.kind = MotionPrimitiveKind::PTP; seg9.space = TargetSpaceKind::JOINT_RAD;
        seg9.target_q_rad = q_rot9; seg9.vel_scale = 0.25; seg9.span.line_no = 106u;
        BurstPreflightContext ctx9{pkg9, tool9, q_home9, false, 1.0, 1.0, nullptr, &scene9, 1000000ULL, {}, nullptr};
        BurstPreflightResult res9{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx9, {seg9}, res9), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res9.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_TRUE(res9.samples.empty());
    }

    // 7. D2=A Calibrated PositionerConfigPod (non-identity workpiece_mount + HybridBurstOrchestrator::SetPositionerConfig)
    {
        robotcore::kinematics::PositionerConfigPod pcfg{};
        ASSERT_TRUE(BuildPositionerConfigFromPackage(pkg8, pcfg));
        pcfg.workpiece_mount = {1, 0, 0, 30.0, 0, 1, 0, -20.0, 0, 0, 1, 15.0, 0, 0, 0, 1};
        // Same TCP at home expressed in shifted workpiece_mount frame is shifted by (-30, +20, -15)!
        MotionSegmentIr seg = MakeLinSeg({wp0_xyz[0] - 30.0 + 20.0, wp0_xyz[1] + 20.0, wp0_xyz[2] - 15.0}, wp0_rpy, 70.0, 0.0, 107u, true);
        seg.has_ext_axes = true; seg.target_q_rad[6] = 0.12; seg.target_q_rad[7] = -0.10;
        BurstPreflightContext ctx_cal{pkg8, tool8, q_home8, false, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, &pcfg};
        BurstPreflightResult res_cal{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_cal, {seg}, res_cal), BurstPreflightStatus::OK) << res_cal.diagnostic_code << ":" << res_cal.detail;
        // Verify world TCP matches PositionerKinematics TransformWorkpiecePoseToRobotBase(pcfg, I, target_wp, E1, E2) to < 0.25 mm!
        std::array<double, 11> qe{}; for (int j = 0; j < 8; ++j) qe[static_cast<std::size_t>(j)] = res_cal.samples.back().q_rad[j];
        std::array<double, 3> b_xyz{}, b_rpy{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg8, tool8, qe, b_xyz, b_rpy));
        robotcore::kinematics::FkTransform pfk_base{}, wp_tgt{}, id4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        const double cr = std::cos(wp0_rpy[0]), sr = std::sin(wp0_rpy[0]), cp = std::cos(wp0_rpy[1]), sp = std::sin(wp0_rpy[1]), cy = std::cos(wp0_rpy[2]), sy = std::sin(wp0_rpy[2]);
        wp_tgt = {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, wp0_xyz[0] - 10.0,
                  sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, wp0_xyz[1] + 20.0,
                  -sp, cp * sr, cp * cr, wp0_xyz[2] - 15.0, 0, 0, 0, 1};
        ASSERT_EQ(robotcore::kinematics::TransformWorkpiecePoseToRobotBase(pcfg, id4, wp_tgt, 0.12, -0.10, pfk_base),
                  robotcore::kinematics::PositionerStatus::OK);
        EXPECT_NEAR(b_xyz[0], pfk_base[3], 0.25);
        EXPECT_NEAR(b_xyz[1], pfk_base[7], 0.25);
        EXPECT_NEAR(b_xyz[2], pfk_base[11], 0.25);

        // Non-rigid (reflected det=-1) workpiece_mount MUST fail-closed INVALID_POSITIONER_CONFIG!
        auto bad_pcfg = pcfg; bad_pcfg.workpiece_mount[0] = -1.0;
        BurstPreflightContext ctx_bad{pkg8, tool8, q_home8, false, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, &bad_pcfg};
        BurstPreflightResult res_bad{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx_bad, {seg}, res_bad), BurstPreflightStatus::INVALID_CONFIG);
        EXPECT_EQ(res_bad.diagnostic_code, "INVALID_POSITIONER_CONFIG");
        EXPECT_TRUE(res_bad.samples.empty());

        // HybridBurstOrchestrator::SetPositionerConfig propagates pcfg cleanly to BurstPreflightPipeline
        jobs::SimulatedFeedbackPort fb8{}; jobs::MotionSimRunner run8(fb8);
        ASSERT_EQ(run8.LoadRobotPackageFromFile(WriteLegacy6r2Yaml("pkg8_orch").string()), jobs::MotionStatus::OK);
        ASSERT_EQ(run8.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
        HybridBurstOrchestrator orch8(run8); orch8.SetToolSnapshot(tool8); orch8.SetPositionerConfig(&pcfg);
        BurstProgramIr ir8{}; ir8.blocks.resize(1); ir8.blocks[0].kind = IrBlockKind::MOTION_BURST; ir8.blocks[0].motion_segments = {seg};
        ASSERT_EQ(orch8.LoadAndSelectProgram(ir8, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch8.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch8.RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch8.Snapshot().state, OrchestratorState::COMPLETED);
    }

    // 8. > 32 knots chunking (35 SLIN segments + 35 PTP_SPLINE segments -> rest-to-rest clean chunk boundary)
    {
        const auto pkg6 = LoadPkg(FixturePath("robot_package_e2_valid.yaml"));
        const auto tool6 = DefaultTool(pkg6);
        const auto q_home6 = BuildPackageHomeJoints11(pkg6);
        std::array<double, 3> p60{}, r60{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg6, tool6, q_home6, p60, r60));
        std::vector<MotionSegmentIr> slins, psplines;
        for (int k = 1; k <= 35; ++k) {
            auto s = MakeLinSeg({p60[0] + 1.5 * k, p60[1] + 4.0 * std::sin(0.25 * k), p60[2]}, r60, 120.0, 0.0, static_cast<uint32_t>(500 + k));
            s.kind = MotionPrimitiveKind::SLIN; slins.push_back(s);
            MotionSegmentIr p{}; p.kind = MotionPrimitiveKind::PTP_SPLINE; p.space = TargetSpaceKind::JOINT_RAD;
            p.target_q_rad = q_home6; p.target_q_rad[0] += 0.004 * k; p.vel_scale = 0.5; p.span.line_no = static_cast<uint32_t>(600 + k);
            psplines.push_back(p);
        }
        BurstPreflightContext ctx6{pkg6, tool6, q_home6, false, 1.0, 1.0};
        BurstPreflightResult r_sl{}, r_ps{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx6, slins, r_sl), BurstPreflightStatus::OK) << r_sl.diagnostic_code << ":" << r_sl.detail;
        ASSERT_EQ(RunBurstPreflightPipeline(ctx6, psplines, r_ps), BurstPreflightStatus::OK) << r_ps.diagnostic_code << ":" << r_ps.detail;
        AssertSampleInvariants(pkg6, tool6, r_sl, q_home6, false);
        AssertSampleInvariants(pkg6, tool6, r_ps, q_home6, false);
    }
}

// ============================================================================
// GROUP 2 (PROPERTY): Sweep corner angles, c_dis, payload derating, T1/AUTO
// ============================================================================
TEST(B21Debt01U3aLookaheadRtcpR3, PropertyInvariantsAcrossCornerAnglesDeratingAndRobotFamilies) {
    const auto pkg6 = LoadPkg(FixturePath("robot_package_e2_valid.yaml"));
    const auto tool6 = DefaultTool(pkg6);
    const auto q_home6 = BuildPackageHomeJoints11(pkg6);
    std::array<double, 3> p0{}, r0{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg6, tool6, q_home6, p0, r0));

    for (double deg : {20.0, 60.0, 90.0, 135.0, 170.0}) {
        const double ang = deg * (kPi / 180.0);
        const std::array<double, 3> p1{p0[0] + 40.0, p0[1], p0[2]};
        const std::array<double, 3> p2{p1[0] + 40.0 * std::cos(ang), p1[1] + 40.0 * std::sin(ang), p1[2]};
        for (double cdis : {0.0, 5.0, 12.0}) {
            for (double pv : {0.5, 1.0}) {
                for (bool is_t1 : {true, false}) {
                    BurstPreflightContext ctx{pkg6, tool6, q_home6, is_t1, pv, pv};
                    BurstPreflightResult res{};
                    ASSERT_EQ(RunBurstPreflightPipeline(ctx, {MakeLinSeg(p1, r0, 120.0, cdis, 200u), MakeLinSeg(p2, r0, 120.0, 0.0, 201u)}, res),
                              BurstPreflightStatus::OK) << "deg=" << deg << " cdis=" << cdis << " pv=" << pv << " t1=" << is_t1 << " err=" << res.diagnostic_code << ":" << res.detail;
                    AssertSampleInvariants(pkg6, tool6, res, q_home6, is_t1);
                    if (is_t1) EXPECT_TRUE(res.is_t1_compatible);
                }
            }
        }
    }
}

// ============================================================================
// GROUP 3 (FUZZ): >= 10,000 adversarial inputs (0 crash, 0 throw, fail-closed)
// ============================================================================
TEST(B21Debt01U3aLookaheadRtcpR3, Fuzz10kAdversarialInputsZeroCrashAndFailClosed) {
    const auto pkg6 = LoadPkg(FixturePath("robot_package_e2_valid.yaml"));
    const auto tool6 = DefaultTool(pkg6);
    const auto q_home6 = BuildPackageHomeJoints11(pkg6);
    const auto pkg8 = LoadPkg(WriteLegacy6r2Yaml("pkg8_fuzz").string());
    const auto tool8 = DefaultTool(pkg8);
    const auto q_home8 = BuildPackageHomeJoints11(pkg8);

    std::mt19937_64 rng(0xB21003AULL);
    auto rf = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    int rejected = 0;
    for (int iter = 0; iter < 10200; ++iter) {
        const bool use8 = (iter % 3 == 0);
        const auto& pkg = use8 ? pkg8 : pkg6;
        const auto& tool = use8 ? tool8 : tool6;
        auto q0 = use8 ? q_home8 : q_home6;
        const uint64_t mode = rng() % 10u;

        BurstPreflightContext ctx{pkg, tool, q0, (iter % 2 == 0), 1.0, 1.0};
        std::vector<MotionSegmentIr> segs;
        if (mode == 0) {
            // NaN / Inf pose or speed
            auto s = MakeLinSeg({nan, 0.0, 0.0}, {0.0, 0.0, 0.0}, 50.0, 5.0, 300u, use8);
            if (iter % 2 == 0) s.speed_mm_s = inf;
            segs.push_back(s);
        } else if (mode == 1) {
            // Invalid payload derating or inactive tail nonzero
            if (iter % 2 == 0) ctx.payload_velocity_scale = (rng() % 2 == 0) ? 0.1 : nan;
            else ctx.start_q11[10] = 1.0e-3;
            segs.push_back(MakeLinSeg({500.0, 0.0, 500.0}, {0.0, 0.0, 0.0}, 50.0, 0.0, 301u));
        } else if (mode == 2) {
            // Duplicate / degenerate SLIN knots
            auto s1 = MakeLinSeg({400.0, 0.0, 500.0}, {0.0, 0.0, 0.0}, 60.0, 0.0, 302u); s1.kind = MotionPrimitiveKind::SLIN;
            segs = {s1, s1};
        } else if (mode == 3) {
            // Degenerate collinear CIRC
            MotionSegmentIr c{}; c.kind = MotionPrimitiveKind::CIRC; c.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
            c.aux_xyz_rpy_mm_rad = {500.0, 0.0, 500.0, 0.0, 0.0, 0.0};
            c.target_xyz_rpy_mm_rad = {500.0, 0.0, 500.0, 0.0, 0.0, 0.0};
            c.speed_mm_s = 60.0; segs.push_back(c);
        } else if (mode == 4) {
            // Negative or huge c_dis / T1 overspeed
            auto s = MakeLinSeg({500.0, 10.0, 500.0}, {0.0, 0.0, 0.0}, ctx.is_t1_mode ? 400.0 : -5.0, -2.0, 304u);
            segs.push_back(s);
        } else if (mode == 5) {
            // Partial ext_axis_ignore on RTCP
            auto s = MakeLinSeg({10.0, 10.0, 10.0}, {0.0, 0.0, 0.0}, 50.0, 0.0, 305u, true);
            s.ex_ax_ignore_mask = 0x01u;
            segs.push_back(s);
        } else if (mode == 6) {
            // Empty burst
        } else if (mode == 7) {
            // Unreachable giant target
            segs.push_back(MakeLinSeg({rf(5000.0, 20000.0), rf(-5000.0, 5000.0), rf(-5000.0, 5000.0)}, {0, 0, 0}, 80.0, 5.0, 307u, use8));
        } else if (mode == 8) {
            // Out-of-limits PTP_SPLINE / duplicate knots
            MotionSegmentIr s{}; s.kind = MotionPrimitiveKind::PTP_SPLINE; s.space = TargetSpaceKind::JOINT_RAD;
            s.target_q_rad = q0; if (rng() % 2 == 0) s.target_q_rad[0] = 9.0;
            s.vel_scale = 0.2; segs.push_back(s);
        } else {
            // Invalid trigger pin or weave on SLIN/RTCP
            auto s = MakeLinSeg({500.0, 0.0, 500.0}, {0, 0, 0}, 60.0, 5.0, 309u, true);
            s.has_weave = true; s.weave.pattern = welding::WeavePattern::SINUSOIDAL; s.weave.amplitude_mm = 2.0; s.weave.wavelength_mm = 10.0;
            segs.push_back(s);
        }

        BurstPreflightResult res{};
        const auto st = RunBurstPreflightPipeline(ctx, segs, res);
        if (st != BurstPreflightStatus::OK) {
            ++rejected;
            EXPECT_TRUE(res.samples.empty());
        } else {
            EXPECT_FALSE(res.samples.empty());
        }
    }
    EXPECT_GT(rejected, 9500);
}

// ============================================================================
// GROUP 1C (UNIT): Round-2 Review Regressions (MAJOR-1..7, MINOR, CellSharedContext)
// ============================================================================
TEST(B21Debt01U3aLookaheadRtcpR3, UnitRound2HardeningRegressionsAndCellContextWiring) {
    const auto pkg6 = LoadPkg(FixturePath("robot_package_e2_valid.yaml"));
    const auto tool6 = DefaultTool(pkg6);
    const auto q_home6 = BuildPackageHomeJoints11(pkg6);
    std::array<double, 3> p0{}, r0{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg6, tool6, q_home6, p0, r0));
    const double dt6 = static_cast<double>(pkg6.safety.cycle_ns) * 1.0e-9;

    // 1. MAJOR-1: LIN_REL in JOINT_RAD MUST execute RELATIVE (not absolute!) AND enforce T1 vel_scale cap
    {
        MotionSegmentIr lr{};
        lr.kind = MotionPrimitiveKind::LIN_REL; lr.space = TargetSpaceKind::JOINT_RAD;
        lr.target_q_rad[0] = 0.08; lr.vel_scale = 0.20; lr.span.line_no = 501u;
        BurstPreflightContext ctx_t1{pkg6, tool6, q_home6, true, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_t1, {lr}, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        EXPECT_NEAR(res.samples.back().q_rad[0], q_home6[0] + 0.08, 1.0e-4);
        EXPECT_NEAR(res.samples.back().q_rad[1], q_home6[1], 1.0e-4);
        EXPECT_NE(res.samples.back().span.flags & kSpanFlagRelativeMotion, 0u);

        // High vel_scale on LIN / LIN_REL in JOINT_RAD MUST be rejected in T1 mode!
        lr.vel_scale = 0.85;
        BurstPreflightResult rej{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx_t1, {lr}, rej), BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED);
        EXPECT_EQ(rej.diagnostic_code, "T1_SPEED_LIMIT_EXCEEDED");
        EXPECT_TRUE(rej.samples.empty());

        // Invalid vel_scale=0 on LIN+JOINT_RAD MUST be rejected
        lr.kind = MotionPrimitiveKind::LIN; lr.vel_scale = 0.0;
        BurstPreflightResult rej2{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx_t1, {lr}, rej2), BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED);
        EXPECT_EQ(rej2.diagnostic_code, "INVALID_SEGMENT_SPEED");
    }

    // 2. MAJOR-2: 3-segment LIN chain with corner 1 blended (60 deg) + corner 2 near-180 deg hairpin (179.95 deg)
    //    plus exact 180 deg reversal -> zero stale blend velocity jump, SafetyShield ACCEPT, apex speed ~ 0!
    {
        const double ang_rad = (180.0 - 179.95) * kPi / 180.0;  // 0.05 deg deviation from exact reversal
        const std::array<double, 3> q1{p0[0] + 40.0, p0[1], p0[2]};
        const std::array<double, 3> q2{q1[0] + 20.0, q1[1] + 34.641016, q1[2]};  // 60 deg turn from +X
        const double u1x = (q2[0] - q1[0]) / 40.0, u1y = (q2[1] - q1[1]) / 40.0;
        const double ux_back = -(u1x * std::cos(ang_rad) - u1y * std::sin(ang_rad));
        const double uy_back = -(u1x * std::sin(ang_rad) + u1y * std::cos(ang_rad));
        const std::array<double, 3> q3{q2[0] + 35.0 * ux_back, q2[1] + 35.0 * uy_back, q2[2]};

        BurstPreflightContext ctx_auto{pkg6, tool6, q_home6, false, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {MakeLinSeg(q1, r0, 140.0, 6.0, 510u), MakeLinSeg(q2, r0, 140.0, 6.0, 511u), MakeLinSeg(q3, r0, 140.0, 0.0, 512u)}, res),
                  BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        AssertSampleInvariants(pkg6, tool6, res, q_home6, false);

        // Verify speed at q2 (179.95 deg hairpin) drops to ~0 mm/s while corner q1 stays blended (> 25 mm/s)
        double min_d1 = 1e9, v_q1 = 0.0, min_d2 = 1e9, v_q2 = 1e9;
        std::array<double, 3> prev_p = p0;
        for (std::size_t i = 0; i < res.samples.size(); ++i) {
            std::array<double, 11> qi{}; for (int j = 0; j < 6; ++j) qi[static_cast<std::size_t>(j)] = res.samples[i].q_rad[j];
            std::array<double, 3> pt{}, rt{}; ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg6, tool6, qi, pt, rt));
            const double v = (i > 0u) ? (Dist3(pt, prev_p) / dt6) : 0.0;
            if (Dist3(pt, q1) < min_d1) { min_d1 = Dist3(pt, q1); v_q1 = v; }
            if (Dist3(pt, q2) < min_d2) { min_d2 = Dist3(pt, q2); v_q2 = v; }
            prev_p = pt;
        }
        EXPECT_GT(v_q1, 25.0);
        EXPECT_LT(v_q2, 8.0);
    }

    // 3. 6R+2 legacy DH regressions: MAJOR-3 (mixed use_rtcp in PTP_SPLINE/blended PTP),
    //    MAJOR-4 (SetPositionerConfig value-copy + rotated workpiece_mount + CellSharedContext sync),
    //    MAJOR-5 (CIRC RTCP with large E1/E2 rotation), MAJOR-6 (in-place RTCP tilt poses[0]==poses[1]),
    //    MINOR (NaN trigger path_mm + +/-INF pos_cfg limits).
    const auto pkg8_path = WriteLegacy6r2Yaml("pkg8_u3a_r2").string();
    const auto pkg8 = LoadPkg(pkg8_path);
    const auto tool8 = DefaultTool(pkg8);
    const auto q_home8 = BuildPackageHomeJoints11(pkg8);
    robotcore::kinematics::FkTransform wp0_tf{}; robotcore::kinematics::NdofJacobian6x11 jrel{};
    ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(pkg8.ndof_urdf, q_home8, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wp0_tf, jrel), robotcore::kinematics::NdofStatus::OK);
    std::array<double, 3> wp0_xyz{}, wp0_rpy{}; ExtractPoseRpy(wp0_tf, wp0_xyz, wp0_rpy);

    // 3a. MAJOR-3: Mixed use_rtcp=false -> use_rtcp=true across PTP_SPLINE & blended PTP in T1
    {
        MotionSegmentIr s0{}, s1{};
        s0.kind = s1.kind = MotionPrimitiveKind::PTP_SPLINE; s0.space = s1.space = TargetSpaceKind::JOINT_RAD;
        s0.vel_scale = s1.vel_scale = 0.20;
        s0.target_q_rad = q_home8; s0.target_q_rad[0] += 0.08; s0.use_rtcp = false; s0.span.line_no = 520u;
        s1.target_q_rad = q_home8; s1.target_q_rad[0] += 0.16; s1.target_q_rad[6] += 0.10; s1.use_rtcp = true; s1.span.line_no = 521u;
        BurstPreflightContext ctx_t1{pkg8, tool8, q_home8, true, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_t1, {s0, s1}, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        EXPECT_LE(res.max_tcp_speed_mm_s, 250.0 + 1.0e-3);

        s0.kind = s1.kind = MotionPrimitiveKind::PTP; s0.c_dis_mm = 5.0; s1.c_dis_mm = 0.0;
        BurstPreflightResult res_ptp{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_t1, {s0, s1}, res_ptp), BurstPreflightStatus::OK) << res_ptp.diagnostic_code << ":" << res_ptp.detail;
        EXPECT_LE(res_ptp.max_tcp_speed_mm_s, 250.0 + 1.0e-3);
    }

    // 3b. MAJOR-6: In-place RTCP positioner tilt (poses[0] == poses[1] + has_ext_axes=true) in BOTH LIN and weave-LIN
    {
        auto tilt_lin = MakeLinSeg(wp0_xyz, wp0_rpy, 80.0, 0.0, 530u, true);
        tilt_lin.has_ext_axes = true; tilt_lin.target_q_rad[6] = 0.30; tilt_lin.target_q_rad[7] = -0.25;
        BurstPreflightContext ctx_auto{pkg8, tool8, q_home8, false, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {tilt_lin}, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        EXPECT_GT(res.samples.size(), 100u);
        EXPECT_NEAR(res.samples.back().q_rad[6], 0.30, 1.0e-4);
        EXPECT_NEAR(res.samples.back().q_rad[7], -0.25, 1.0e-4);
        for (const auto& s : res.samples) {
            std::array<double, 11> qi{}; for (int j = 0; j < 8; ++j) qi[static_cast<std::size_t>(j)] = s.q_rad[j];
            robotcore::kinematics::FkTransform tf_i{};
            ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(pkg8.ndof_urdf, qi, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, tf_i, jrel), robotcore::kinematics::NdofStatus::OK);
            EXPECT_LT(Dist3({tf_i[3], tf_i[7], tf_i[11]}, wp0_xyz), 0.35);
        }

        // Also stationary weave/AppendCircOrWeave path with ext axis motion (non-RTCP base-frame stationary tilt)
        std::array<double, 3> b8_xyz{}, b8_rpy{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg8, tool8, q_home8, b8_xyz, b8_rpy));
        auto tilt_wv = MakeLinSeg(b8_xyz, b8_rpy, 80.0, 0.0, 531u, false);
        tilt_wv.has_weave = true; tilt_wv.weave.pattern = welding::WeavePattern::SINUSOIDAL; tilt_wv.weave.amplitude_mm = 1.5; tilt_wv.weave.wavelength_mm = 10.0;
        tilt_wv.has_ext_axes = true; tilt_wv.target_q_rad[6] = 0.25; tilt_wv.target_q_rad[7] = 0.0;
        BurstPreflightResult res_wv{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {tilt_wv}, res_wv), BurstPreflightStatus::OK) << res_wv.diagnostic_code << ":" << res_wv.detail;
        EXPECT_GT(res_wv.samples.size(), 100u);
        EXPECT_NEAR(res_wv.samples.back().q_rad[6], 0.25, 1.0e-4);
    }

    // 3c. MAJOR-5: CIRC RTCP with simultaneous E1/E2 rotation (p_via prechecked at ext_mid)
    {
        MotionSegmentIr circ8{};
        circ8.kind = MotionPrimitiveKind::CIRC; circ8.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
        circ8.use_rtcp = true; circ8.has_ext_axes = true; circ8.speed_mm_s = 70.0; circ8.span.line_no = 540u;
        circ8.target_q_rad = q_home8; circ8.target_q_rad[6] = 0.30; circ8.target_q_rad[7] = -0.35;
        const double r8 = 20.0;
        circ8.aux_xyz_rpy_mm_rad = {wp0_xyz[0] + r8, wp0_xyz[1] + r8, wp0_xyz[2], wp0_rpy[0], wp0_rpy[1], wp0_rpy[2]};
        circ8.target_xyz_rpy_mm_rad = {wp0_xyz[0], wp0_xyz[1] + 2.0 * r8, wp0_xyz[2], wp0_rpy[0], wp0_rpy[1], wp0_rpy[2]};
        BurstPreflightContext ctx_auto{pkg8, tool8, q_home8, false, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_auto, {circ8}, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        EXPECT_NEAR(res.samples.back().q_rad[6], 0.30, 1.0e-4);
        EXPECT_NEAR(res.samples.back().q_rad[7], -0.35, 1.0e-4);
    }

    // 3d. Non-identity 3D rotation in workpiece_mount + MINOR fail-closed checks (NaN trigger path & +/-INF pos_cfg)
    {
        robotcore::kinematics::PositionerConfigPod rot_cfg{};
        ASSERT_TRUE(BuildPositionerConfigFromPackage(pkg8, rot_cfg));
        const double ang = 30.0 * kPi / 180.0, ca = std::cos(ang), sa = std::sin(ang);
        rot_cfg.workpiece_mount = {ca, -sa, 0.0, 15.0, sa, ca, 0.0, -10.0, 0.0, 0.0, 1.0, 35.0, 0.0, 0.0, 0.0, 1.0};
        robotcore::kinematics::PositionerFkResultPod pfk{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(rot_cfg, 0.0, 0.0, pfk, true), robotcore::kinematics::PositionerStatus::OK);
        robotcore::kinematics::FkTransform w0_tf{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg8.kinematics, {q_home8[0], q_home8[1], q_home8[2], q_home8[3], q_home8[4], q_home8[5]}, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, w0_tf));
        // Compute home TCP in rotated+translated workpiece frame: inv(world_to_workpiece) * w0_tf
        const auto& tw = pfk.world_to_workpiece;
        const std::array<double, 3> dp{w0_tf[3] - tw[3], w0_tf[7] - tw[7], w0_tf[11] - tw[11]};
        const std::array<double, 3> wp_rot0{tw[0] * dp[0] + tw[4] * dp[1] + tw[8] * dp[2],
                                            tw[1] * dp[0] + tw[5] * dp[1] + tw[9] * dp[2],
                                            tw[2] * dp[0] + tw[6] * dp[1] + tw[10] * dp[2]};
        // Target +25 mm along rotated workpiece X axis (LIN_REL preserves exact orientation in rotated workpiece frame)
        MotionSegmentIr seg_rel = MakeLinSeg({25.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 80.0, 0.0, 551u, true);
        seg_rel.kind = MotionPrimitiveKind::LIN_REL; seg_rel.has_ext_axes = true; seg_rel.target_q_rad[6] = 0.12;
        BurstPreflightContext ctx_rot{pkg8, tool8, q_home8, false, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, &rot_cfg};
        BurstPreflightResult res_rot{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_rot, {seg_rel}, res_rot), BurstPreflightStatus::OK) << res_rot.diagnostic_code << ":" << res_rot.detail;
        // Verify final TCP in rotated workpiece frame matches wp_rot0 + (25, 0, 0)!
        robotcore::kinematics::PositionerFkResultPod pfk_end{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(rot_cfg, res_rot.samples.back().q_rad[6], res_rot.samples.back().q_rad[7], pfk_end, true), robotcore::kinematics::PositionerStatus::OK);
        robotcore::kinematics::FkTransform w_end{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg8.kinematics, {res_rot.samples.back().q_rad[0], res_rot.samples.back().q_rad[1], res_rot.samples.back().q_rad[2], res_rot.samples.back().q_rad[3], res_rot.samples.back().q_rad[4], res_rot.samples.back().q_rad[5]}, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, w_end));
        const auto& twe = pfk_end.world_to_workpiece;
        const std::array<double, 3> dpe{w_end[3] - twe[3], w_end[7] - twe[7], w_end[11] - twe[11]};
        const std::array<double, 3> wp_rot_end{twe[0] * dpe[0] + twe[4] * dpe[1] + twe[8] * dpe[2],
                                               twe[1] * dpe[0] + twe[5] * dpe[1] + twe[9] * dpe[2],
                                               twe[2] * dpe[0] + twe[6] * dpe[1] + twe[10] * dpe[2]};
        EXPECT_NEAR(wp_rot_end[0], wp_rot0[0] + 25.0, 0.35);
        EXPECT_NEAR(wp_rot_end[1], wp_rot0[1], 0.35);
        EXPECT_NEAR(wp_rot_end[2], wp_rot0[2], 0.35);

        // MINOR: +/-INF limits on optional_pos_cfg MUST fail-closed INVALID_POSITIONER_CONFIG
        auto inf_cfg = rot_cfg; inf_cfg.e1.q_min_rad = -std::numeric_limits<double>::infinity();
        BurstPreflightContext ctx_inf{pkg8, tool8, q_home8, false, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, &inf_cfg};
        BurstPreflightResult res_inf{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx_inf, {seg_rel}, res_inf), BurstPreflightStatus::INVALID_CONFIG);
        EXPECT_EQ(res_inf.diagnostic_code, "INVALID_POSITIONER_CONFIG");

        // MINOR: NaN / negative trigger path_mm MUST fail-closed INVALID_TRIGGER_PATH
        MotionSegmentIr bad_trig = seg_rel; bad_trig.triggers.push_back({std::numeric_limits<double>::quiet_NaN(), 5u, true, false, seg_rel.span});
        BurstPreflightResult res_bt{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx_rot, {bad_trig}, res_bt), BurstPreflightStatus::INVALID_CONFIG);
        EXPECT_EQ(res_bt.diagnostic_code, "INVALID_TRIGGER_PATH");

        // MAJOR-4: HybridBurstOrchestrator::SetPositionerConfig value-copy lifetime safety + CellSharedContext::SyncOrchestratorContext
        SimulatedFeedbackPort fb8{};
        MotionSimRunner runner(fb8);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(pkg8_path), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        JobManager jmgr(runner);
        ipc::IpcWorkspaceConfig ws{};
        const auto ws_dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "b21_u3a_cell_ctx";
        std::filesystem::remove_all(ws_dir);
        ws.jobs_dir = ws_dir / "jobs"; ws.tools_dir = ws_dir / "tools";
        ipc::CellSharedContext cell(runner, jmgr, nullptr, ws, "", nullptr, 50u, nullptr, "u3a_r2", true);

        // (a) Lifetime test: pass local stack copy, then corrupt stack variable BEFORE running program!
        {
            auto local_cfg = rot_cfg;
            cell.Orchestrator().SetPositionerConfig(&local_cfg);
            local_cfg.workpiece_mount.fill(std::numeric_limits<double>::quiet_NaN());
            local_cfg.e1.q_min_rad = std::numeric_limits<double>::quiet_NaN();
        }
        BurstProgramIr ir{}; ir.program_id = "u3a_r2_valcopy";
        IrBlock blk{}; blk.kind = IrBlockKind::MOTION_BURST; blk.span = seg_rel.span; blk.motion_segments.push_back(seg_rel);
        ir.blocks.push_back(blk);
        ASSERT_EQ(cell.Orchestrator().LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(cell.Orchestrator().StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(cell.Orchestrator().RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(cell.Orchestrator().Snapshot().state, OrchestratorState::COMPLETED);

        // (b) CellSharedContext::SyncOrchestratorContext wiring: verified vs corrupt/unverified!
        ASSERT_EQ(runner.LoadRobotPackageFromFile(pkg8_path), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        cell.Positioner()->ClearSyncedModel();
        cell.SyncOrchestratorContext("ma2010_d500_8axis_u3a");
        ASSERT_FALSE(cell.Positioner()->Calib().Status().verified);
        // Save a verified calibration with rot_cfg.workpiece_mount and sync -> must wire into orchestrator!
        PersistedPositionerCalib pcal{};
        pcal.base_xyz_mm = rot_cfg.base_xyz_mm; pcal.base_rpy_rad = rot_cfg.base_rpy_rad;
        pcal.workpiece_mount = rot_cfg.workpiece_mount;
        pcal.base_calibrated = true; pcal.workpiece_calibrated = true; pcal.verified = true;
        ASSERT_EQ(cell.Positioner()->CalibReg().Save(pcal), CalibrationStatus::OK);
        cell.Positioner()->ClearSyncedModel();
        cell.SyncOrchestratorContext("ma2010_d500_8axis_u3a");
        ASSERT_TRUE(cell.Positioner()->Calib().Status().verified);
        ASSERT_FALSE(cell.Positioner()->CalibCorrupt());
        ASSERT_EQ(cell.Orchestrator().LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(cell.Orchestrator().StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(cell.Orchestrator().RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(cell.Orchestrator().Snapshot().state, OrchestratorState::COMPLETED);
        // Verify executed endpoint matches rotated workpiece_mount (+25 mm in rotated frame)!
        const auto q_exec = runner.CurrentAllJointPositions();
        robotcore::kinematics::PositionerFkResultPod pfk_c{};
        ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(rot_cfg, q_exec[6], q_exec[7], pfk_c, true), robotcore::kinematics::PositionerStatus::OK);
        robotcore::kinematics::FkTransform wc_end{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg8.kinematics, {q_exec[0], q_exec[1], q_exec[2], q_exec[3], q_exec[4], q_exec[5]}, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wc_end));
        const auto& twc = pfk_c.world_to_workpiece;
        const std::array<double, 3> dpc{wc_end[3] - twc[3], wc_end[7] - twc[7], wc_end[11] - twc[11]};
        EXPECT_NEAR(twc[0] * dpc[0] + twc[4] * dpc[1] + twc[8] * dpc[2], wp_rot0[0] + 25.0, 0.40);
        // Corrupt flag -> SyncOrchestratorContext MUST clear pos_cfg_ back to nullptr (fail-closed -> uses unrotated package frame!)
        ASSERT_EQ(runner.LoadRobotPackageFromFile(pkg8_path), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        cell.Positioner()->CalibCorrupt() = true;
        cell.SyncOrchestratorContext("ma2010_d500_8axis_u3a");
        ASSERT_EQ(cell.Orchestrator().LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(cell.Orchestrator().StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(cell.Orchestrator().RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::OK);
        const auto q_unrot = runner.CurrentAllJointPositions();
        robotcore::kinematics::FkTransform wp_unrot{};
        ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(pkg8.ndof_urdf, q_unrot, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wp_unrot, jrel), robotcore::kinematics::NdofStatus::OK);
        EXPECT_NEAR(wp_unrot[3], wp0_xyz[0] + 25.0, 0.40);
        EXPECT_NEAR(wp_unrot[7], wp0_xyz[1], 0.40);
        cell.Positioner()->CalibCorrupt() = false;
    }
}

// ============================================================================
// GROUP 4 (TIMING): 65-corner Offline Envelope < 5000 ms + 6R+2 & 9-DOF Latency
// ============================================================================
TEST(B21Debt01U3aLookaheadRtcpR3, Timing65CornerEnvelopeAnd6r2NdofPreflightBudget) {
    const auto pkg6 = LoadPkg(FixturePath("robot_package_e2_valid.yaml"));
    const auto tool6 = DefaultTool(pkg6);
    const auto q_home6 = BuildPackageHomeJoints11(pkg6);
    std::array<double, 3> p0{}, r0{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg6, tool6, q_home6, p0, r0));

    // 1. 65-corner offline envelope sweep on generic_6axis_e2 (must stay << 5000 ms via Pieper analytical IK!)
    const std::string sf_json = nlohmann::json{
        {"schema_version", "skill-flow/1.0"},
        {"program_id", "u3a_65pt_bench"},
        {"module_name", "U3A_BENCH"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {p0[0] + 15.0, p0[1], p0[2], r0[0], r0[1], r0[2]}}, {"speed_mm_s", 120.0}, {"c_dis_mm", 4.0}},
            {{"type", "lin"}, {"node_id", "n2"}, {"target_xyz_rpy_mm_rad", {p0[0] + 30.0, p0[1] + 15.0, p0[2], r0[0], r0[1], r0[2]}}, {"speed_mm_s", 100.0}, {"c_dis_mm", 0.0}}
        }}}.dump();
    SkillTemplateManifest m{};
    m.schema_version = kSkillTemplateSchemaV10; m.template_id = "u3a_bench_v1"; m.skill_flow_json = sf_json;
    m.robot_model_id = "robot_package_e2_valid"; m.tcp_id = "welding_torch"; m.tcp_revision = 1;
    m.workpiece_frame_id = "wf"; m.workpiece_frame_revision = 1; m.sensor_calibration_id = "sc"; m.sensor_calib_revision = 1;
    m.workspace_zones_revision = 1; m.payload_id = "pl"; m.payload_revision = 1;
    m.approved_perception_model_hashes = {ComputeSha256Hex("m", 1u)};
    m.allowed_pose_envelope = {6.0, 6.0, 4.0, 2.0, 2.0, 3.0};
    ApprovedSkillTemplateRegistry reg{}; SkillTemplateRecord rec{}, frozen{};
    ASSERT_EQ(reg.RegisterDraft(m, rec), TemplateGateStatus::OK);
    const std::array<double, 16> nom_wp{1, 0, 0, p0[0], 0, 1, 0, p0[1], 0, 0, 1, p0[2], 0, 0, 0, 1};
    EnvelopeVerificationContext vctx{pkg6, tool6, q_home6, nom_wp, true, 1.0, 1.0};
    EnvelopeVerificationReport vrep{};
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, true, 1000, frozen, vrep), TemplateGateStatus::OK) << vrep.detail;
    const double env_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "[U3A_TIMING] 65pt_lookahead_envelope_ms=" << env_ms << " corners=" << vrep.corners_checked << "\n";
    EXPECT_EQ(vrep.corners_checked, 64u);
    EXPECT_LT(env_ms, 5000.0);

    // 2. 6R+2 Legacy DH RTCP preflight latency
    const auto pkg8 = LoadPkg(WriteLegacy6r2Yaml("pkg8_timing").string());
    const auto tool8 = DefaultTool(pkg8);
    const auto q_home8 = BuildPackageHomeJoints11(pkg8);
    robotcore::kinematics::FkTransform wp8{}; robotcore::kinematics::NdofJacobian6x11 jr{};
    ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(pkg8.ndof_urdf, q_home8, tool8.tcp_xyz_mm, tool8.tcp_rpy_rad, wp8, jr),
              robotcore::kinematics::NdofStatus::OK);
    std::array<double, 3> wp8_xyz{}, wp8_rpy{}; ExtractPoseRpy(wp8, wp8_xyz, wp8_rpy);
    auto seg8 = MakeLinSeg({wp8_xyz[0] + 40.0, wp8_xyz[1], wp8_xyz[2]}, wp8_rpy, 80.0, 0.0, 401u, true);
    seg8.has_ext_axes = true; seg8.target_q_rad[6] = 0.20; seg8.target_q_rad[7] = -0.15;
    BurstPreflightContext ctx8{pkg8, tool8, q_home8, false, 1.0, 1.0};
    BurstPreflightResult res8{};
    const auto t8 = std::chrono::steady_clock::now();
    ASSERT_EQ(RunBurstPreflightPipeline(ctx8, {seg8}, res8), BurstPreflightStatus::OK) << res8.diagnostic_code << ":" << res8.detail;
    const double ms_8 = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t8).count();
    std::cout << "[U3A_TIMING] legacy_6r2_rtcp_ms=" << ms_8 << " samples=" << res8.samples.size() << "\n";
    EXPECT_LT(ms_8, 1000.0);

    // 3. 9-DOF urdf_ndof RTCP preflight latency
    const auto pkg9 = LoadPkg(FixturePath("ndof_workcell_6r_track_pos_9dof.yaml"));
    const auto tool9 = DefaultTool(pkg9);
    const auto q_home9 = BuildPackageHomeJoints11(pkg9);
    robotcore::kinematics::FkTransform wp9{};
    ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(pkg9.ndof_urdf, q_home9, tool9.tcp_xyz_mm, tool9.tcp_rpy_rad, wp9, jr),
              robotcore::kinematics::NdofStatus::OK);
    std::array<double, 3> wp9_xyz{}, wp9_rpy{}; ExtractPoseRpy(wp9, wp9_xyz, wp9_rpy);
    auto seg9 = MakeLinSeg({wp9_xyz[0] + 35.0, wp9_xyz[1] + 15.0, wp9_xyz[2]}, wp9_rpy, 80.0, 0.0, 402u, true);
    BurstPreflightContext ctx9{pkg9, tool9, q_home9, false, 1.0, 1.0};
    BurstPreflightResult res9{};
    const auto t9 = std::chrono::steady_clock::now();
    ASSERT_EQ(RunBurstPreflightPipeline(ctx9, {seg9}, res9), BurstPreflightStatus::OK) << res9.diagnostic_code << ":" << res9.detail;
    const double ms_9 = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t9).count();
    std::cout << "[U3A_TIMING] ndof_9dof_rtcp_ms=" << ms_9 << " samples=" << res9.samples.size() << "\n";
    EXPECT_LT(ms_9, 2500.0);

    // 3b. 9-DOF urdf_ndof base-frame 64-corner envelope regression (mirrors B22 U3 RegressionFix2)
    {
        std::array<double, 3> h9_xyz{}, h9_rpy{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg9, tool9, q_home9, h9_xyz, h9_rpy));
        const nlohmann::json sf9 = {{"schema_version", "skill-flow/1.0"}, {"program_id", "u3a_9dof_env"}, {"module_name", "U3A9"},
            {"nodes", nlohmann::json::array({
                {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {h9_xyz[0] + 5.0, h9_xyz[1], h9_xyz[2], h9_rpy[0], h9_rpy[1], h9_rpy[2]}}, {"speed_mm_s", 120.0}},
                {{"type", "arc_start"}, {"node_id", "as1"}, {"recipe_id", "mig_steel"}},
                {{"type", "lin"}, {"node_id", "n2"}, {"target_xyz_rpy_mm_rad", {h9_xyz[0] + 15.0, h9_xyz[1], h9_xyz[2], h9_rpy[0], h9_rpy[1], h9_rpy[2]}}, {"speed_mm_s", 90.0}},
                {{"type", "arc_end"}, {"node_id", "ae1"}}
            })}};
        SkillTemplateManifest m9 = m; m9.template_id = "u3a_9dof_env_v1"; m9.skill_flow_json = sf9.dump(); m9.robot_model_id = "ndof_workcell_6r_track_pos_9dof";
        ApprovedSkillTemplateRegistry reg9{}; SkillTemplateRecord rec9{}, frz9{};
        ASSERT_EQ(reg9.RegisterDraft(m9, rec9), TemplateGateStatus::OK);
        const std::array<double, 16> nom9{1, 0, 0, h9_xyz[0], 0, 1, 0, h9_xyz[1], 0, 0, 1, h9_xyz[2], 0, 0, 0, 1};
        EnvelopeVerificationContext vctx9{pkg9, tool9, q_home9, nom9, true, 1.0, 1.0};
        EnvelopeVerificationReport vrep9{};
        ASSERT_EQ(reg9.VerifyAndFreezeTemplate(m9.template_id, vctx9, true, true, 1000, frz9, vrep9), TemplateGateStatus::OK)
            << "code=" << vrep9.diagnostic_code << " detail=" << vrep9.detail << " corner=" << vrep9.failed_corner_index
            << " stage=" << ToString(vrep9.failed_stage);
    }

    // 4. Verify SafetyShield P6 + BurstStepTrackerN 1 kHz step timing & noexcept RT contracts
    static_assert(noexcept(std::declval<BurstStepTrackerN&>().Step(
        std::declval<const std::array<double, 11>&>(), std::declval<const std::array<double, 11>&>(),
        1.0, std::declval<robotcore::rt::TrackerStepOutputN&>())));
    BurstStepTrackerN tracker{};
    ASSERT_EQ(tracker.Init(pkg8.safety, q_home8, true, 1.0, nullptr), BurstTrackerStatus::OK);
    const std::size_t w0 = std::min<std::size_t>(kBurstWindowCapacity, res8.samples.size());
    ASSERT_EQ(tracker.PushWindowSamples(res8.samples.data(), w0, w0 == res8.samples.size()), BurstTrackerStatus::OK);
    const robotcore::safety::SafetyShield shield8(pkg8.safety, BuildPackageSafetyModel(pkg8));
    std::array<double, 11> cur_q = q_home8, cur_qd{};
    std::vector<double> step_us; step_us.reserve(w0);
    uint64_t ts = 1000000ULL;
    for (std::size_t k = 0; k + 1u < w0; ++k) {
        ts += pkg8.safety.cycle_ns;
        robotcore::rt::TrackerStepOutputN tout{};
        const auto ts0 = std::chrono::steady_clock::now();
        ASSERT_EQ(tracker.Step(cur_q, cur_qd, 1.0, tout), robotcore::rt::TrackerStatus::OK);
        robotcore::safety::SafetyInput sin{};
        sin.estop_active = false; sin.timestamp_ns = sin.last_feedback_ns = sin.command_ts_ns = ts;
        sin.current_q = cur_q; sin.current_qd = cur_qd; sin.target_q = tout.target_q; sin.target_qd = tout.target_qd;
        const auto sv = shield8.Verify(sin);
        step_us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - ts0).count());
        ASSERT_EQ(sv.verdict, robotcore::safety::Verdict::ACCEPT) << robotcore::safety::ToString(sv.primary_violation);
        cur_q = sv.clamped_q; cur_qd = sv.clamped_qd;
    }
    std::sort(step_us.begin(), step_us.end());
    const double p50 = step_us[step_us.size() / 2u];
    const double p99 = step_us[(step_us.size() * 99u) / 100u];
    std::cout << "[U3A_TIMING] tracker_plus_shield_8axis_us p50=" << p50 << " p99=" << p99 << "\n";
    EXPECT_LT(p50, 25.0);
    EXPECT_LT(p99, 100.0);
}
