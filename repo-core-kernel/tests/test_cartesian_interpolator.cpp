#include "robotcore/trajectory/CartesianInterpolator.hpp"
#include "robotcore/trajectory/VelocityLookAhead.hpp"
#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/WristSingularityHandler.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include <gtest/gtest.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

namespace robotcore::trajectory {
namespace {
constexpr double kPi = 3.14159265358979323846;

kinematics::RobotKinConfig MakeMA2010(safety::SafetyConfig& sc_out) {
    constexpr double d = kinematics::DEG_TO_RAD;
    kinematics::RobotKinConfig cfg; cfg.name = "ma2010"; cfg.num_joints = 6;
    cfg.dh_table.convention = kinematics::DHConvention::STANDARD_DH; cfg.dh_table.num_joints = 6;
    cfg.dh_table.params = {{
        {150.0, -90.0 * d, 505.0, 0.0, +1.0, -3.1416, 3.1416}, {760.0, 0.0, 0.0, -90.0 * d, +1.0, -1.8326, 2.7052},
        {200.0, -90.0 * d, 0.0, 0.0, -1.0, -1.5009, 2.7925},   {0.0, 90.0 * d, 1082.0, 0.0, -1.0, -2.6180, 2.6180},
        {0.0, -90.0 * d, 0.0, 0.0, -1.0, -2.3562, 1.5708},     {0.0, 0.0, 100.0, 0.0, -1.0, -3.6652, 3.6652},
    }};
    cfg.joints.resize(6); sc_out = {}; sc_out.num_joints = 6; sc_out.cycle_ns = 1000000ULL;
    sc_out.stale_feedback_ns = 5000000ULL; sc_out.stale_command_ns = 2000000ULL;
    sc_out.strictness = safety::Strictness::HARD_REJECT; sc_out.kinematics_configured = true;
    sc_out.check_velocity = true; sc_out.check_acceleration = true; sc_out.check_cartesian = true; sc_out.check_singularity = true;
    sc_out.workspace_x_min = -2500.0; sc_out.workspace_x_max = 2500.0;
    sc_out.workspace_y_min = -2500.0; sc_out.workspace_y_max = 2500.0;
    sc_out.workspace_z_min = -500.0;  sc_out.workspace_z_max = 2600.0;
    sc_out.sigma_min_threshold = 0.01; sc_out.jacobian_linear_scale_mm = 1000.0; sc_out.tcp_xyz_mm = {0.0, 0.0, 100.0};
    for (int i = 0; i < 6; ++i) {
        cfg.joints[i].is_revolute = true; cfg.joints[i].dh = cfg.dh_table.params[i];
        const auto& p = cfg.dh_table.params[i];
        sc_out.dh[i] = {p.a, p.alpha, p.d, p.theta_offset, p.sign};
        sc_out.q_min[i] = p.q_min; sc_out.q_max[i] = p.q_max; sc_out.qd_max[i] = 3.5; sc_out.qdd_max[i] = 20.0;
    }
    return cfg;
}

CartesianPose FkToPose(const kinematics::FkTransform& tf) {
    Eigen::Matrix3d R;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) R(r, c) = tf[4 * r + c];
    const Eigen::Quaterniond q(R);
    return {{tf[3], tf[7], tf[11]}, {q.w(), q.x(), q.y(), q.z()}};
}

TEST(CartesianInterpolatorUnit, MoveLSlerpExactAngularVelocityOrientationOnlyStationaryAndFailClosed) {
    const Eigen::Quaterniond q0 = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond q1(Eigen::AngleAxisd(0.8, Eigen::Vector3d(0.0, 0.0, 1.0)));
    const CartesianPose p0{{100.0, -50.0, 300.0}, {q0.w(), q0.x(), q0.y(), q0.z()}};
    const CartesianPose p1{{180.0,  10.0, 300.0}, {-q1.w(), -q1.x(), -q1.y(), -q1.z()}};

    MoveLPlan plan{};
    ASSERT_EQ(PlanMoveL(p0, p1, {0.0, 0.0, 100.0, 400.0, 2000.0}, plan), CartesianInterpStatus::OK);
    ASSERT_TRUE(plan.valid && !plan.orientation_only && !plan.stationary);
    EXPECT_NEAR(plan.path_length_mm, 100.0, 1e-12); EXPECT_NEAR(plan.rot_angle_rad, 0.8, 1e-12);

    CartesianSample s0{}, sm{}, se{}, sm_p{}, sm_m{};
    ASSERT_EQ(SampleMoveL(plan, 0.0, s0), SampleStatus::OK);
    ASSERT_EQ(SampleMoveL(plan, plan.profile.total_duration, se), SampleStatus::OK);
    EXPECT_NEAR(s0.pose.xyz_mm[0], 100.0, 1e-12); EXPECT_NEAR(se.pose.xyz_mm[0], 180.0, 1e-12);
    const double t_mid = 0.5 * plan.profile.total_duration, dt = 1e-6;
    ASSERT_EQ(SampleMoveL(plan, t_mid, sm), SampleStatus::OK);
    ASSERT_EQ(SampleMoveL(plan, t_mid + dt, sm_p), SampleStatus::OK);
    ASSERT_EQ(SampleMoveL(plan, t_mid - dt, sm_m), SampleStatus::OK);
    const Eigen::Quaterniond qm(sm.pose.quat_wxyz[0], sm.pose.quat_wxyz[1], sm.pose.quat_wxyz[2], sm.pose.quat_wxyz[3]);
    const Eigen::Quaterniond qp(sm_p.pose.quat_wxyz[0], sm_p.pose.quat_wxyz[1], sm_p.pose.quat_wxyz[2], sm_p.pose.quat_wxyz[3]);
    const Eigen::Quaterniond qn(sm_m.pose.quat_wxyz[0], sm_m.pose.quat_wxyz[1], sm_m.pose.quat_wxyz[2], sm_m.pose.quat_wxyz[3]);
    const Eigen::Matrix3d skew = ((qp.toRotationMatrix() - qn.toRotationMatrix()) / (2.0 * dt)) * qm.toRotationMatrix().transpose();
    EXPECT_NEAR(sm.angular_vel_rad_s[0], 0.5 * (skew(2, 1) - skew(1, 2)), 1e-6);
    EXPECT_NEAR(sm.angular_vel_rad_s[1], 0.5 * (skew(0, 2) - skew(2, 0)), 1e-6);
    EXPECT_NEAR(sm.angular_vel_rad_s[2], 0.5 * (skew(1, 0) - skew(0, 1)), 1e-6);

    const Eigen::Quaterniond q180(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitY()));
    MoveLPlan p_ori{}; CartesianSample s_ori{};
    ASSERT_EQ(PlanMoveL(p0, {p0.xyz_mm, {q180.w(), q180.x(), q180.y(), q180.z()}}, {0, 0, 90.0, 300.0, 1500.0}, p_ori), CartesianInterpStatus::OK);
    ASSERT_TRUE(p_ori.orientation_only && p_ori.profile.total_duration > 0.0);
    ASSERT_EQ(SampleMoveL(p_ori, 0.5 * p_ori.profile.total_duration, s_ori), SampleStatus::OK);
    EXPECT_NEAR(std::hypot(std::hypot(s_ori.pose.quat_wxyz[0], s_ori.pose.quat_wxyz[1]), std::hypot(s_ori.pose.quat_wxyz[2], s_ori.pose.quat_wxyz[3])), 1.0, 1e-12);
    EXPECT_GT(std::abs(s_ori.angular_vel_rad_s[1]), 0.1);
    MoveLPlan p_stat{}; CartesianSample s_stat{};
    ASSERT_EQ(PlanMoveL(p0, p0, {0, 0, 50, 200, 1000}, p_stat), CartesianInterpStatus::OK);
    ASSERT_TRUE(p_stat.stationary && p_stat.profile.total_duration == 0.0);
    ASSERT_EQ(SampleMoveL(p_stat, 0.0, s_stat), SampleStatus::OK);
    EXPECT_NEAR(s_stat.pose.xyz_mm[0], p0.xyz_mm[0], 1e-12);
    const MoveLPlan sent = plan; MoveLPlan keep = sent;
    EXPECT_EQ(PlanMoveL({{0, 0, 0}, {0, 0, 0, 0}}, p1, {0, 0, 50, 200, 1000}, keep), CartesianInterpStatus::INVALID_POSE);
    EXPECT_EQ(PlanMoveL(p0, p0, {10.0, 0.0, 50, 200, 1000}, keep), CartesianInterpStatus::INFEASIBLE_PROFILE);
    EXPECT_EQ(std::memcmp(&keep, &sent, sizeof(sent)), 0);
}

TEST(CartesianInterpolatorUnit, MoveCShortAndLongArcsCentripetalAccelAndDeCasteljauCornerBlend) {
    const CartesianPose p_start{{150.0, 100.0, 200.0}, {1, 0, 0, 0}}, p_via_short{{100.0, 150.0, 200.0}, {1, 0, 0, 0}};
    const CartesianPose p_via_long{{100.0, 50.0, 200.0}, {1, 0, 0, 0}}, p_end{{50.0, 100.0, 200.0}, {0.7071067811865476, 0, 0, 0.7071067811865476}};
    MoveCPlan arc_short{}, arc_long{}, arc_270{};
    ASSERT_EQ(PlanMoveC(p_start, p_via_short, p_end, {0, 0, 80.0, 300.0, 2000.0}, arc_short), CartesianInterpStatus::OK);
    ASSERT_EQ(PlanMoveC(p_start, p_via_long, p_end, {0, 0, 80.0, 300.0, 2000.0}, arc_long), CartesianInterpStatus::OK);
    ASSERT_EQ(PlanMoveC(p_start, p_end, p_via_short, {0, 0, 80.0, 300.0, 2000.0}, arc_270), CartesianInterpStatus::OK);
    EXPECT_NEAR(arc_short.radius_mm, 50.0, 1e-9);
    EXPECT_NEAR(arc_short.normal[2], 1.0, 1e-12); EXPECT_NEAR(arc_long.normal[2], -1.0, 1e-12); EXPECT_NEAR(arc_270.normal[2], -1.0, 1e-12);
    EXPECT_NEAR(arc_short.sweep_angle_rad, kPi, 1e-9); EXPECT_NEAR(arc_long.sweep_angle_rad, kPi, 1e-9); EXPECT_NEAR(arc_270.sweep_angle_rad, 1.5 * kPi, 1e-9);
    CartesianSample cm{}, cm_long{};
    ASSERT_EQ(SampleMoveC(arc_short, 0.5 * arc_short.profile.total_duration, cm), SampleStatus::OK);
    ASSERT_EQ(SampleMoveC(arc_long, 0.5 * arc_long.profile.total_duration, cm_long), SampleStatus::OK);
    EXPECT_NEAR(cm.pose.xyz_mm[0], 100.0, 1e-6); EXPECT_NEAR(cm.pose.xyz_mm[1], 150.0, 1e-6);
    EXPECT_NEAR(cm_long.pose.xyz_mm[0], 100.0, 1e-6); EXPECT_NEAR(cm_long.pose.xyz_mm[1], 50.0, 1e-6);
    EXPECT_NEAR(cm.linear_acc_mm_s2[1], -(cm.path_v_mm_s * cm.path_v_mm_s) / 50.0, 1e-6);
    MoveCPlan keep_c = arc_short;
    EXPECT_EQ(PlanMoveC({{0, 0, 0}, {1, 0, 0, 0}}, {{10, 0, 0}, {1, 0, 0, 0}}, {{20, 0, 0}, {1, 0, 0, 0}}, {0, 0, 50, 200, 1000}, keep_c), CartesianInterpStatus::DEGENERATE_ARC);
    EXPECT_EQ(std::memcmp(&keep_c, &arc_short, sizeof(arc_short)), 0);
    const Eigen::Quaterniond qb1(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond qb2 = qb1 * Eigen::Quaterniond(Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitX()));
    CartesianBlendPlan blend{};
    ASSERT_EQ(PlanCartesianCornerBlend({{0, 0, 0}, {1, 0, 0, 0}}, {{50, 0, 0}, {-qb1.w(), -qb1.x(), -qb1.y(), -qb1.z()}},
                                       {{50, 50, 0}, {qb2.w(), qb2.x(), qb2.y(), qb2.z()}}, 10.0, {30.0, 30.0, 60.0, 300.0, 2000.0}, blend), CartesianInterpStatus::OK);
    EXPECT_NEAR(blend.effective_radius_mm, 10.0, 1e-12);
    for (int i = 0; i <= 20; ++i) {
        CartesianSample bs{}; ASSERT_EQ(SampleCartesianCornerBlend(blend, blend.profile.total_duration * (i / 20.0), bs), SampleStatus::OK);
        EXPECT_LE(std::hypot(bs.pose.xyz_mm[0] - 50.0, std::hypot(bs.pose.xyz_mm[1], bs.pose.xyz_mm[2])), 10.0 + 1e-9);
    }
    for (double f : {0.25, 0.5, 0.75}) {
        const double tb = f * blend.profile.total_duration, dt = 1e-6;
        CartesianSample bm{}, bp{}, bn{};
        ASSERT_EQ(SampleCartesianCornerBlend(blend, tb, bm), SampleStatus::OK);
        ASSERT_EQ(SampleCartesianCornerBlend(blend, tb + dt, bp), SampleStatus::OK);
        ASSERT_EQ(SampleCartesianCornerBlend(blend, tb - dt, bn), SampleStatus::OK);
        const Eigen::Quaterniond qm(bm.pose.quat_wxyz[0], bm.pose.quat_wxyz[1], bm.pose.quat_wxyz[2], bm.pose.quat_wxyz[3]);
        const Eigen::Quaterniond qp(bp.pose.quat_wxyz[0], bp.pose.quat_wxyz[1], bp.pose.quat_wxyz[2], bp.pose.quat_wxyz[3]);
        const Eigen::Quaterniond qn(bn.pose.quat_wxyz[0], bn.pose.quat_wxyz[1], bn.pose.quat_wxyz[2], bn.pose.quat_wxyz[3]);
        const Eigen::Matrix3d sk = ((qp.toRotationMatrix() - qn.toRotationMatrix()) / (2.0 * dt)) * qm.toRotationMatrix().transpose();
        EXPECT_NEAR(bm.angular_vel_rad_s[0], 0.5 * (sk(2, 1) - sk(1, 2)), 1e-5);
        EXPECT_NEAR(bm.angular_vel_rad_s[1], 0.5 * (sk(0, 2) - sk(2, 0)), 1e-5);
        EXPECT_NEAR(bm.angular_vel_rad_s[2], 0.5 * (sk(1, 0) - sk(0, 1)), 1e-5);
    }
    // Verify C-infinity angular velocity continuity across u = 0.5 (no step jump)
    CartesianSample b_pre{}, b_post{};
    ASSERT_EQ(SampleCartesianCornerBlend(blend, 0.5 * blend.profile.total_duration - 1e-4, b_pre), SampleStatus::OK);
    ASSERT_EQ(SampleCartesianCornerBlend(blend, 0.5 * blend.profile.total_duration + 1e-4, b_post), SampleStatus::OK);
    for (int a = 0; a < 3; ++a) EXPECT_LT(std::abs(b_post.angular_vel_rad_s[a] - b_pre.angular_vel_rad_s[a]), 1e-2);

    CartesianBlendPlan keep_b = blend;
    EXPECT_EQ(PlanCartesianCornerBlend({{0, 0, 0}, {1, 0, 0, 0}}, {{50, 0, 0}, {1, 0, 0, 0}}, {{0, 0, 0}, {1, 0, 0, 0}}, 5.0, {10, 10, 50, 200, 1000}, keep_b), CartesianInterpStatus::DEGENERATE_CORNER);
    EXPECT_EQ(std::memcmp(&keep_b, &blend, sizeof(blend)), 0);
    CartesianSample s_sent{}; s_sent.path_s_mm = 42.0; CartesianSample s_keep = s_sent;
    EXPECT_EQ(SampleMoveL(MoveLPlan{}, 0.0, s_keep), SampleStatus::INVALID_PLAN);
    EXPECT_EQ(SampleMoveC(MoveCPlan{}, 0.0, s_keep), SampleStatus::INVALID_PLAN);
    EXPECT_EQ(SampleCartesianCornerBlend(CartesianBlendPlan{}, 0.0, s_keep), SampleStatus::INVALID_PLAN);
    EXPECT_EQ(SampleCartesianCornerBlend(blend, -1.0, s_keep), SampleStatus::OUT_OF_RANGE);
    EXPECT_EQ(SampleCartesianCornerBlend(blend, std::numeric_limits<double>::quiet_NaN(), s_keep), SampleStatus::NONFINITE_TIME);
    EXPECT_EQ(std::memcmp(&s_keep, &s_sent, sizeof(s_sent)), 0);
    for (auto st : {CartesianInterpStatus::OK, CartesianInterpStatus::INVALID_POSE, CartesianInterpStatus::INVALID_LIMITS,
                    CartesianInterpStatus::DEGENERATE_ARC, CartesianInterpStatus::DEGENERATE_CORNER, CartesianInterpStatus::INFEASIBLE_PROFILE, CartesianInterpStatus::NUMERICAL_FAULT}) {
        EXPECT_NE(ToString(st)[0], '\0');
    }
}

TEST(CartesianInterpolatorClosedLoopPropertyFuzzTiming, ClosedLoopMoveLBlendMoveCRtShield10kFuzzAndTiming) {
    safety::SafetyConfig sc{}; const auto kin = MakeMA2010(sc);
    const std::array<double, 6> q_seed{0.1, -0.35, 0.35, 0.15, -0.55, 0.2};
    kinematics::FkTransform tf0{}; ASSERT_TRUE(kinematics::ComputeForwardKinematics(kin, q_seed, sc.tcp_xyz_mm, sc.tcp_rpy_rad, tf0));
    const CartesianPose w0 = FkToPose(tf0);
    const Eigen::Quaterniond qw0(w0.quat_wxyz[0], w0.quat_wxyz[1], w0.quat_wxyz[2], w0.quat_wxyz[3]);
    const Eigen::Quaterniond qw1 = qw0 * Eigen::Quaterniond(Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond qw2 = qw1 * Eigen::Quaterniond(Eigen::AngleAxisd(-0.10, Eigen::Vector3d::UnitX()));
    const Eigen::Quaterniond qw3 = qw2 * Eigen::Quaterniond(Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitY()));
    CartesianPose w1{{w0.xyz_mm[0], w0.xyz_mm[1] + 40.0, w0.xyz_mm[2]}, {qw1.w(), qw1.x(), qw1.y(), qw1.z()}};
    CartesianPose w2{{w0.xyz_mm[0] - 30.0, w0.xyz_mm[1] + 40.0, w0.xyz_mm[2]}, {qw2.w(), qw2.x(), qw2.y(), qw2.z()}};
    CartesianPose w_via{{w0.xyz_mm[0] - 45.0, w0.xyz_mm[1] + 55.0, w0.xyz_mm[2]}, {qw2.w(), qw2.x(), qw2.y(), qw2.z()}};
    CartesianPose w3{{w0.xyz_mm[0] - 30.0, w0.xyz_mm[1] + 70.0, w0.xyz_mm[2]}, {qw3.w(), qw3.x(), qw3.y(), qw3.z()}};

    CartesianBlendPlan blend{};
    ASSERT_EQ(PlanCartesianCornerBlend(w0, w1, w2, 8.0, {0, 0, 80.0, 300.0, 2000.0}, blend), CartesianInterpStatus::OK);
    std::array<LookAheadSegment, 3> segs{{{32.0, 0, 1, 0, 80.0, 300.0, 2000.0, 0, 0, 0},
        {blend.approx_arc_mm, -0.70710678, 0.70710678, 0, 60.0, 300.0, 2000.0, 0, 0, 0},
        {22.0, -1, 0, 0, 80.0, 300.0, 2000.0, 0, 0, 0}}};
    ASSERT_EQ(OptimizeVelocityLookAhead(segs.data(), segs.size(), 0.0, 0.0, 0.5), LookAheadStatus::OK);
    EXPECT_GT(segs[0].v_end, 10.0); EXPECT_GT(segs[1].v_end, 10.0);
    MoveLPlan l1{}, l2{}; MoveCPlan c3{};
    ASSERT_EQ(PlanMoveL(w0, blend.p0, {segs[0].v_start, segs[0].v_end, 80.0, 300.0, 2000.0}, l1), CartesianInterpStatus::OK);
    ASSERT_EQ(PlanCartesianCornerBlend(w0, w1, w2, 8.0, {segs[1].v_start, segs[1].v_end, 60.0, 300.0, 2000.0}, blend), CartesianInterpStatus::OK);
    ASSERT_EQ(PlanMoveL(blend.p2, w2, {segs[2].v_start, segs[2].v_end, 80.0, 300.0, 2000.0}, l2), CartesianInterpStatus::OK);
    ASSERT_EQ(PlanMoveC(w2, w_via, w3, {0.0, 0.0, 60.0, 250.0, 1500.0}, c3), CartesianInterpStatus::OK);

    rt::RtCycle rt_cycle(sc); std::array<double, 6> cur_q = q_seed, cur_qd{};
    kinematics::WristSingularityPlan wrist_plan{};
    ASSERT_EQ(kinematics::PrepareWristSingularityAdaptive(q_seed, q_seed, wrist_plan), kinematics::WristSingularityStatus::OK);
    uint64_t now_ns = 10000000ULL; uint32_t seq = 0;
    const double total_t = l1.profile.total_duration + blend.profile.total_duration + l2.profile.total_duration + c3.profile.total_duration;
    const int steps = static_cast<int>(std::ceil(total_t / 0.001));
    for (int k = 1; k <= steps; ++k) {
        const double t = std::min(total_t, 0.001 * static_cast<double>(k));
        CartesianSample cs{};
        if (t <= l1.profile.total_duration) ASSERT_EQ(SampleMoveL(l1, t, cs), SampleStatus::OK);
        else if (t <= l1.profile.total_duration + blend.profile.total_duration)
            ASSERT_EQ(SampleCartesianCornerBlend(blend, t - l1.profile.total_duration, cs), SampleStatus::OK);
        else if (t <= l1.profile.total_duration + blend.profile.total_duration + l2.profile.total_duration)
            ASSERT_EQ(SampleMoveL(l2, t - l1.profile.total_duration - blend.profile.total_duration, cs), SampleStatus::OK);
        else
            ASSERT_EQ(SampleMoveC(c3, t - l1.profile.total_duration - blend.profile.total_duration - l2.profile.total_duration, cs), SampleStatus::OK);
        kinematics::FkTransform tf_k{};
        ASSERT_TRUE(kinematics::PoseToFkTransform(cs.pose.xyz_mm[0], cs.pose.xyz_mm[1], cs.pose.xyz_mm[2],
            cs.pose.quat_wxyz[0], cs.pose.quat_wxyz[1], cs.pose.quat_wxyz[2], cs.pose.quat_wxyz[3], tf_k));
        kinematics::PieperIkSolutionSet ik_set{}; kinematics::PieperIkSolution ik_sol{};
        ASSERT_EQ(kinematics::SolvePieperIk6(kin, tf_k, sc.tcp_xyz_mm, sc.tcp_rpy_rad, ik_set, &cur_q), kinematics::PieperIkStatus::OK);
        ASSERT_EQ(kinematics::SelectNearestPieperSolution(ik_set, cur_q, ik_sol), kinematics::PieperIkStatus::OK);
        ASSERT_EQ(kinematics::ApplyWristSingularityOverride(wrist_plan, t / total_t, ik_sol.q), kinematics::WristSingularityStatus::OK);
        now_ns += sc.cycle_ns; ++seq;
        RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0};
        cmd.seq = seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = now_ns; cmd.override_pct = 1.0f;
        RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
        fb.seq = seq; fb.status_flags = RT_STATUS_RUNNING; fb.ts_ns = now_ns;
        for (int j = 0; j < 6; ++j) {
            cmd.q[j] = ik_sol.q[j]; cmd.qd[j] = (ik_sol.q[j] - cur_q[j]) / 0.001;
            fb.q[j] = cur_q[j]; fb.qd[j] = cur_qd[j];
        }
        const auto prep = rt_cycle.Prepare(cmd, fb, now_ns);
        ASSERT_TRUE(prep.publish); ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        for (int j = 0; j < 6; ++j) { cur_q[j] = prep.command.q[j]; cur_qd[j] = prep.command.qd[j]; }
    }

    std::mt19937_64 rng(0xB1203FULL);
    std::uniform_real_distribution<double> u_xyz(-400.0, 400.0), u_ang(-kPi, kPi), u_r(1.0, 25.0);
    const double bad_vals[5] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                                -std::numeric_limits<double>::infinity(), 0.0, 1e300};
    int ok_cnt = 0, fail_cnt = 0;
    MoveLPlan l_sent{}; l_sent.path_length_mm = 77.0;
    MoveCPlan c_sent{}; c_sent.radius_mm = 88.0;
    CartesianBlendPlan b_sent{}; b_sent.effective_radius_mm = 99.0;
    for (int i = 0; i < 10000; ++i) {
        const Eigen::Quaterniond qa(Eigen::AngleAxisd(u_ang(rng), Eigen::Vector3d::UnitZ()));
        const Eigen::Quaterniond qb(Eigen::AngleAxisd(u_ang(rng), Eigen::Vector3d::UnitX()));
        CartesianPose pa{{u_xyz(rng), u_xyz(rng), u_xyz(rng)}, {qa.w(), qa.x(), qa.y(), qa.z()}};
        CartesianPose pb{{u_xyz(rng), u_xyz(rng), u_xyz(rng)}, {qb.w(), qb.x(), qb.y(), qb.z()}};
        CartesianPose pc{{u_xyz(rng), u_xyz(rng), u_xyz(rng)}, {qa.w(), qa.x(), qa.y(), qa.z()}};
        CartesianMotionLimits lim{0.0, 0.0, 120.0, 500.0, 4000.0};
        const double rad = (i % 8 == 7) ? bad_vals[i % 5] : u_r(rng);
        if (i % 4 == 1) pa.xyz_mm[0] = bad_vals[i % 5];
        else if (i % 4 == 2) pb.quat_wxyz = {0, 0, 0, 0};
        else if (i % 4 == 3) lim.v_max_mm_s = bad_vals[i % 5];
        MoveLPlan lp = l_sent;
        if (PlanMoveL(pa, pb, lim, lp) == CartesianInterpStatus::OK) {
            ++ok_cnt; CartesianSample s{}; ASSERT_EQ(SampleMoveL(lp, 0.5 * lp.profile.total_duration, s), SampleStatus::OK);
            for (double v : s.pose.xyz_mm) ASSERT_TRUE(std::isfinite(v));
        } else { ++fail_cnt; ASSERT_EQ(std::memcmp(&lp, &l_sent, sizeof(l_sent)), 0); }
        MoveCPlan cp = c_sent;
        if (PlanMoveC(pa, pb, pc, lim, cp) == CartesianInterpStatus::OK) {
            ++ok_cnt; CartesianSample s{}; ASSERT_EQ(SampleMoveC(cp, 0.5 * cp.profile.total_duration, s), SampleStatus::OK);
            for (double v : s.linear_acc_mm_s2) ASSERT_TRUE(std::isfinite(v));
        } else { ++fail_cnt; ASSERT_EQ(std::memcmp(&cp, &c_sent, sizeof(c_sent)), 0); }
        CartesianBlendPlan bp = b_sent;
        if (PlanCartesianCornerBlend(pa, pb, pc, rad, lim, bp) == CartesianInterpStatus::OK) {
            ++ok_cnt; CartesianSample s{}; ASSERT_EQ(SampleCartesianCornerBlend(bp, 0.5 * bp.profile.total_duration, s), SampleStatus::OK);
            for (double v : s.pose.xyz_mm) ASSERT_TRUE(std::isfinite(v));
        } else { ++fail_cnt; ASSERT_EQ(std::memcmp(&bp, &b_sent, sizeof(b_sent)), 0); }
    }
    EXPECT_GT(ok_cnt, 5000); EXPECT_GT(fail_cnt, 15000);

    volatile double sink = 0.0;
    for (int w = 0; w < 2000; ++w) { CartesianSample s{}; (void)SampleMoveC(c3, 0.5 * c3.profile.total_duration, s); sink += s.pose.xyz_mm[0]; }
    std::vector<int64_t> ml_ns(5000), mc_ns(5000), mb_ns(5000);
    for (std::size_t i = 0; i < ml_ns.size(); ++i) {
        CartesianSample s{};
        auto t0 = std::chrono::steady_clock::now(); ASSERT_EQ(SampleMoveL(l1, 0.5 * l1.profile.total_duration, s), SampleStatus::OK);
        auto t1 = std::chrono::steady_clock::now(); sink += s.pose.xyz_mm[1]; ml_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
        t0 = std::chrono::steady_clock::now(); ASSERT_EQ(SampleMoveC(c3, 0.5 * c3.profile.total_duration, s), SampleStatus::OK);
        t1 = std::chrono::steady_clock::now(); sink += s.linear_acc_mm_s2[0]; mc_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
        t0 = std::chrono::steady_clock::now(); ASSERT_EQ(SampleCartesianCornerBlend(blend, 0.5 * blend.profile.total_duration, s), SampleStatus::OK);
        t1 = std::chrono::steady_clock::now(); sink += s.pose.xyz_mm[0]; mb_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
    }
    (void)sink;
    std::sort(ml_ns.begin(), ml_ns.end()); std::sort(mc_ns.begin(), mc_ns.end()); std::sort(mb_ns.begin(), mb_ns.end());
    std::cout << "[B12U3_TIMING_NS] movel_p99=" << ml_ns[4950] << " movec_p99=" << mc_ns[4950] << " blend_p99=" << mb_ns[4950] << "\n";
    EXPECT_LT(ml_ns[4950], 50000); EXPECT_LT(mc_ns[4950], 50000); EXPECT_LT(mb_ns[4950], 50000);
}
}  // namespace
}  // namespace robotcore::trajectory
