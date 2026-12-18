#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/WristSingularityHandler.hpp"
#include <gtest/gtest.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

namespace robotcore::kinematics {
namespace {
RobotKinConfig MakeMA2010() {
    constexpr double d = DEG_TO_RAD;
    RobotKinConfig cfg; cfg.name = "ma2010"; cfg.num_joints = 6;
    cfg.dh_table.convention = DHConvention::STANDARD_DH; cfg.dh_table.num_joints = 6;
    cfg.dh_table.params = {{
        {150.0, -90.0 * d, 505.0, 0.0, +1.0, -3.1416, 3.1416}, {760.0, 0.0, 0.0, -90.0 * d, +1.0, -1.8326, 2.7052},
        {200.0, -90.0 * d, 0.0, 0.0, -1.0, -1.5009, 2.7925},   {0.0, 90.0 * d, 1082.0, 0.0, -1.0, -2.6180, 2.6180},
        {0.0, -90.0 * d, 0.0, 0.0, -1.0, -2.3562, 1.5708},     {0.0, 0.0, 100.0, 0.0, -1.0, -3.6652, 3.6652},
    }};
    cfg.joints.resize(6);
    for (int i = 0; i < 6; ++i) { cfg.joints[i].is_revolute = true; cfg.joints[i].dh = cfg.dh_table.params[i]; }
    return cfg;
}
struct UrdfJointSpec { Eigen::Vector3d xyz_mm, rpy_rad, axis; };
Eigen::Matrix4d EvalUrdfChain(const std::array<UrdfJointSpec, 6>& joints, const std::array<double, 6>& q_rad,
                              const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity(), T_tcp = Eigen::Matrix4d::Identity();
    for (std::size_t i = 0; i < 6; ++i) {
        Eigen::Matrix4d Tj = Eigen::Matrix4d::Identity(); Tj.block<3, 1>(0, 3) = joints[i].xyz_mm;
        Tj.block<3, 3>(0, 0) = (Eigen::AngleAxisd(joints[i].rpy_rad[2], Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(joints[i].rpy_rad[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(joints[i].rpy_rad[0], Eigen::Vector3d::UnitX())).toRotationMatrix() *
            Eigen::AngleAxisd(q_rad[i], joints[i].axis).toRotationMatrix();
        T = T * Tj;
    }
    T_tcp.block<3, 1>(0, 3) = Eigen::Vector3d(tcp_xyz_mm[0], tcp_xyz_mm[1], tcp_xyz_mm[2]);
    T_tcp.block<3, 3>(0, 0) = (Eigen::AngleAxisd(tcp_rpy_rad[2], Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(tcp_rpy_rad[1], Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(tcp_rpy_rad[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
    return T * T_tcp;
}

TEST(WeldingIkAndWristUnit, WeldingSpinIkPreservesPositionAndToolZAndFailClosed) {
    const auto cfg = MakeMA2010();
    const std::array<double, 3> tcp_xyz{12.0, -8.0, 135.0}, tcp_rpy{0.15, -0.25, 0.40};
    const std::array<double, 6> q_seed{0.25, -0.35, 0.45, 2.50, -0.75, 3.55};
    FkTransform base_target{}, spun_target{}, solved_fk{};
    ASSERT_TRUE(ComputeForwardKinematics(cfg, q_seed, tcp_xyz, tcp_rpy, base_target));
    ASSERT_TRUE(RotateTargetAroundToolZ(base_target, 1.2, spun_target));
    Eigen::Matrix3d R_sp; for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) R_sp(r, c) = spun_target[4 * r + c];
    EXPECT_LT((R_sp.transpose() * R_sp - Eigen::Matrix3d::Identity()).lpNorm<Eigen::Infinity>(), 1e-14);
    EXPECT_NEAR(R_sp.determinant(), 1.0, 1e-14);
    WeldingPieperIkResult wres{};
    ASSERT_EQ(SolveWeldingPieperIk6(cfg, spun_target, tcp_xyz, tcp_rpy, q_seed, wres, 0.1), PieperIkStatus::OK);
    ASSERT_TRUE(wres.valid && wres.solution.valid && std::abs(wres.psi_rad) > 0.1);
    ASSERT_TRUE(ComputeForwardKinematics(cfg, wres.solution.q, tcp_xyz, tcp_rpy, solved_fk));
    const double pos_err = std::hypot(solved_fk[3] - spun_target[3], std::hypot(solved_fk[7] - spun_target[7], solved_fk[11] - spun_target[11]));
    const double z_dot = solved_fk[2] * spun_target[2] + solved_fk[6] * spun_target[6] + solved_fk[10] * spun_target[10];
    EXPECT_LT(pos_err, 1e-6); EXPECT_GT(z_dot, 1.0 - 1e-11);
    for (std::size_t j = 0; j < 6; ++j) { EXPECT_GE(wres.solution.q[j], cfg.dh_table.params[j].q_min); EXPECT_LE(wres.solution.q[j], cfg.dh_table.params[j].q_max); }
    const WeldingPieperIkResult sentinel = wres; WeldingPieperIkResult check_out = sentinel;
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(SolveWeldingPieperIk6(cfg, spun_target, tcp_xyz, tcp_rpy, {nan_v, 0, 0, 0, 0, 0}, check_out), PieperIkStatus::INVALID_REFERENCE);
    EXPECT_EQ(SolveWeldingPieperIk6(cfg, spun_target, tcp_xyz, tcp_rpy, q_seed, check_out, -0.1), PieperIkStatus::INVALID_REFERENCE);
    FkTransform huge_t = spun_target; huge_t[3] = 1e308;
    EXPECT_EQ(SolveWeldingPieperIk6(cfg, huge_t, tcp_xyz, tcp_rpy, q_seed, check_out), PieperIkStatus::NUMERICAL_FAULT);
    EXPECT_EQ(SolveWeldingPieperIk6(cfg, spun_target, tcp_xyz, tcp_rpy, {1e200, 0, 0, 0, 0, 0}, check_out), PieperIkStatus::NUMERICAL_FAULT);
    EXPECT_EQ(std::memcmp(&check_out, &sentinel, sizeof(sentinel)), 0);
    FkTransform rot_sent = base_target;
    EXPECT_FALSE(RotateTargetAroundToolZ(base_target, nan_v, rot_sent)); EXPECT_EQ(rot_sent, base_target);
}

TEST(WeldingIkAndWristUnit, TwoLevelWristSingularityHandlerZeroUlpHullAndFailClosed) {
    const double thresh = 10.0 * DEG_TO_RAD;
    EXPECT_TRUE(IsWristSingular({0, 0, 0, 0, 5.0 * DEG_TO_RAD, 0}, thresh));
    EXPECT_FALSE(IsWristSingular({0, 0, 0, 0, 12.0 * DEG_TO_RAD, 0}, thresh));

    WristSingularityPlan p1{}, p2{};
    const std::array<double, 6> q_s1{0.1, -0.2, 0.3, 0.4, 3.0 * DEG_TO_RAD, -0.6}, q_e1{0.2, -0.1, 0.4, -0.8, 25.0 * DEG_TO_RAD, 1.0};
    ASSERT_EQ(PrepareWristSingularity(q_s1, q_e1, p1, thresh), WristSingularityStatus::OK);
    EXPECT_TRUE(p1.valid && p1.active && !p1.mid_segment && ShouldApplyWristOverride(p1, 0.8));
    std::array<double, 6> q_mid{0.15, -0.15, 0.35, 2.9, 14.0 * DEG_TO_RAD, -2.5};
    ASSERT_EQ(ApplyWristSingularityOverride(p1, 0.5, q_mid), WristSingularityStatus::OK);
    EXPECT_NEAR(q_mid[3], -0.2, 1e-12); EXPECT_NEAR(q_mid[5], 0.2, 1e-12);

    const std::array<double, 6> q_s2{0, 0, 0, -0.5, 20.0 * DEG_TO_RAD, 0.5}, q_e2{0, 0, 0, 0.5, -20.0 * DEG_TO_RAD, -0.5};
    ASSERT_EQ(PrepareWristSingularityAdaptive(q_s2, q_e2, p2, thresh), WristSingularityStatus::OK);
    EXPECT_TRUE(p2.valid && p2.active && p2.mid_segment && !ShouldApplyWristOverride(p2, 0.1));
    EXPECT_DOUBLE_EQ(ComputeWristBlendFactor(p2, 0.1), 0.0);
    std::array<double, 6> q_u01{0, 0, 0, 1.234, 16.0 * DEG_TO_RAD, -2.345}, q_u05{0, 0, 0, 3.10, 0.0, -3.10};
    ASSERT_EQ(ApplyWristSingularityOverride(p2, 0.1, q_u01), WristSingularityStatus::OK);
    EXPECT_DOUBLE_EQ(q_u01[3], 1.234); EXPECT_DOUBLE_EQ(q_u01[5], -2.345);
    EXPECT_TRUE(ShouldApplyWristOverride(p2, 0.5));
    ASSERT_EQ(ApplyWristSingularityOverride(p2, 0.5, q_u05), WristSingularityStatus::OK);
    EXPECT_NEAR(q_u05[3], 0.0, 1e-12); EXPECT_NEAR(q_u05[5], 0.0, 1e-12);

    const double q_odd = 1.5 + std::ldexp(1.0, -52), u_odd = 0.25 + std::ldexp(1.0, -54);
    WristSingularityPlan p_ulp{};
    ASSERT_EQ(PrepareWristSingularityAdaptive({0, 0, 0, q_odd, -0.05, q_odd}, {0, 0, 0, q_odd, 0.05, q_odd}, p_ulp, thresh), WristSingularityStatus::OK);
    std::array<double, 6> q_ulp{0, 0, 0, q_odd, 0.0, q_odd};
    ASSERT_EQ(ApplyWristSingularityOverride(p_ulp, u_odd, q_ulp), WristSingularityStatus::OK);
    EXPECT_EQ(q_ulp[3], q_odd); EXPECT_EQ(q_ulp[5], q_odd);

    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    WristSingularityPlan p_keep = p2, p_inv{};
    EXPECT_EQ(PrepareWristSingularity(q_s1, q_e1, p_keep, -0.1), WristSingularityStatus::INVALID_THRESHOLD);
    EXPECT_EQ(PrepareWristSingularity({nan_v, 0, 0, 0, 0, 0}, q_e1, p_keep, thresh), WristSingularityStatus::INVALID_JOINTS);
    EXPECT_EQ(PrepareWristSingularityAdaptive(q_s2, q_e2, p_keep, 0.0), WristSingularityStatus::INVALID_THRESHOLD);
    EXPECT_EQ(PrepareWristSingularityAdaptive({nan_v, 0, 0, 0, 0, 0}, q_e2, p_keep, thresh), WristSingularityStatus::INVALID_JOINTS);
    EXPECT_EQ(std::memcmp(&p_keep, &p2, sizeof(p2)), 0);
    std::array<double, 6> q_keep{1, 2, 3, 4, 5, 6};
    EXPECT_EQ(ApplyWristSingularityOverride(p_inv, 0.5, q_keep), WristSingularityStatus::INVALID_PLAN);
    EXPECT_EQ(ApplyWristSingularityOverride(p2, -0.01, q_keep), WristSingularityStatus::INVALID_PARAMETER);
    EXPECT_EQ(ApplyWristSingularityOverride(p2, nan_v, q_keep), WristSingularityStatus::INVALID_PARAMETER);
    EXPECT_EQ(q_keep[3], 4.0);
    EXPECT_STREQ(ToString(WristSingularityStatus::OK), "OK");
    EXPECT_STREQ(ToString(WristSingularityStatus::INVALID_PLAN), "INVALID_PLAN");
}

TEST(WeldingIkAndWristUnit, UrdfVsStandardDhEquivalenceUnder001mmAnd0001radOnMA2010) {
    const auto ma2010 = MakeMA2010();
    const std::array<UrdfJointSpec, 6> ma2010_urdf{{
        {Eigen::Vector3d(0, 0, 505), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 1)},
        {Eigen::Vector3d(150, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 1, 0)},
        {Eigen::Vector3d(0, 0, 760), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, -1, 0)},
        {Eigen::Vector3d(0, 0, 200), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(-1, 0, 0)},
        {Eigen::Vector3d(1082, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, -1, 0)},
        {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(-1, 0, 0)},
    }};
    const std::array<double, 3> tcp_dh{15.0, -20.0, 120.0}, rpy_dh{0.2, -0.3, 0.5};
    std::mt19937_64 rng(0xB1201AULL); std::uniform_real_distribution<double> u(-1.2, 1.2);
    for (int i = 0; i < 200; ++i) {
        std::array<double, 6> q{u(rng), u(rng), u(rng), u(rng), u(rng), u(rng)};
        FkTransform fk_dh{}; ASSERT_TRUE(ComputeForwardKinematics(ma2010, q, tcp_dh, rpy_dh, fk_dh));
        const Eigen::Matrix4d T_u6 = EvalUrdfChain(ma2010_urdf, q, {0, 0, 0}, {0, 0, 0});
        Eigen::Matrix4d T_u6_to_dh6 = Eigen::Matrix4d::Identity(), T_tcp = Eigen::Matrix4d::Identity();
        T_u6_to_dh6.block<3, 1>(0, 3) = Eigen::Vector3d(100.0, 0.0, 0.0);
        T_u6_to_dh6.block<3, 3>(0, 0) = (Eigen::AngleAxisd(PI * 0.5, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(PI, Eigen::Vector3d::UnitZ())).toRotationMatrix();
        T_tcp.block<3, 1>(0, 3) = Eigen::Vector3d(tcp_dh[0], tcp_dh[1], tcp_dh[2]);
        T_tcp.block<3, 3>(0, 0) = (Eigen::AngleAxisd(rpy_dh[2], Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(rpy_dh[1], Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(rpy_dh[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
        const Eigen::Matrix4d T_urdf = T_u6 * T_u6_to_dh6 * T_tcp;
        Eigen::Matrix3d R_dh; for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) R_dh(r, c) = fk_dh[4 * r + c];
        const Eigen::AngleAxisd dR(R_dh.transpose() * T_urdf.block<3, 3>(0, 0));
        EXPECT_LT(std::hypot(fk_dh[3] - T_urdf(0, 3), std::hypot(fk_dh[7] - T_urdf(1, 3), fk_dh[11] - T_urdf(2, 3))), 1e-9);
        EXPECT_LT(std::abs(dR.angle()), 1e-9);
    }
}

TEST(WeldingIkAndWristPropertyFuzzAndTiming, PropertyConvexHull10kFuzzAndSub100UsTiming) {
    const auto cfg = MakeMA2010();
    const std::array<double, 3> tcp_xyz{0.0, 0.0, 120.0}, tcp_rpy{0.0, 0.0, 0.0};
    std::mt19937_64 rng(0xB1201FULL);
    std::uniform_real_distribution<double> u_q(-1.0, 1.0), u_01(0.0, 1.0), u_j6(3.35, 3.65);

    for (int i = 0; i < 300; ++i) {
        const double sj5 = (i % 2 == 0) ? (-0.20 - 0.25 * u_01(rng)) : (-0.10 * u_01(rng)), sgn = (i % 3 == 0) ? -1.0 : 1.0;
        std::array<double, 6> qs{u_q(rng), u_q(rng), u_q(rng), sgn * 2.4 * u_01(rng), sj5, sgn * u_j6(rng)}, qe = qs;
        qe[3] = sgn * 2.5 * u_01(rng); qe[4] = +0.20 + 0.25 * u_01(rng); qe[5] = sgn * u_j6(rng);
        WristSingularityPlan plan{};
        ASSERT_EQ(PrepareWristSingularityAdaptive(qs, qe, plan), WristSingularityStatus::OK);
        ASSERT_TRUE(plan.active); ASSERT_EQ(plan.mid_segment, (i % 2 == 0));
        for (int k = 0; k <= 10; ++k) {
            std::array<double, 6> qk = qs; qk[5] = sgn * u_j6(rng);
            const double lo4 = std::min({qs[3], qe[3], qk[3]}), hi4 = std::max({qs[3], qe[3], qk[3]});
            const double lo6 = std::min({qs[5], qe[5], qk[5]}), hi6 = std::max({qs[5], qe[5], qk[5]});
            ASSERT_EQ(ApplyWristSingularityOverride(plan, 0.1 * static_cast<double>(k), qk), WristSingularityStatus::OK);
            ASSERT_GE(qk[3], lo4); ASSERT_LE(qk[3], hi4); ASSERT_GE(qk[5], lo6); ASSERT_LE(qk[5], hi6);
            ASSERT_GE(qk[5], cfg.dh_table.params[5].q_min); ASSERT_LE(qk[5], cfg.dh_table.params[5].q_max);
        }
    }

    for (int i = 0; i < 100; ++i) {
        std::array<double, 6> qc{0.4 * u_q(rng), 0.4 * u_q(rng), 0.4 * u_q(rng), 0.6 * u_q(rng), -0.5 + 0.2 * u_q(rng), 0.8 * u_q(rng)};
        FkTransform t0{}, ts{};
        ASSERT_TRUE(ComputeForwardKinematics(cfg, qc, tcp_xyz, tcp_rpy, t0));
        ASSERT_TRUE(RotateTargetAroundToolZ(t0, PI * u_q(rng), ts));
        WeldingPieperIkResult wr{};
        ASSERT_EQ(SolveWeldingPieperIk6(cfg, ts, tcp_xyz, tcp_rpy, qc, wr, 0.1), PieperIkStatus::OK);
        PieperIkSolutionSet set0{};
        if (SolvePieperIk6(cfg, ts, tcp_xyz, tcp_rpy, set0, &qc) == PieperIkStatus::OK) {
            for (uint8_t k = 0; k < set0.count; ++k) {
                double c0 = 0.0, jl = 0.0;
                for (std::size_t j = 0; j < 6; ++j) {
                    const double dq = set0.solutions[k].q[j] - qc[j], lo = cfg.dh_table.params[j].q_min, hi = cfg.dh_table.params[j].q_max;
                    const double n = (set0.solutions[k].q[j] - 0.5 * (lo + hi)) / (hi - lo);
                    c0 += dq * dq; jl += n * n;
                }
                EXPECT_LE(wr.total_cost, c0 + 0.1 * jl + 1e-11);
            }
        }
    }

    const double bad_vals[5] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                                -std::numeric_limits<double>::infinity(), 0.0, 1e300};
    int weld_ok = 0, weld_fail = 0;
    WeldingPieperIkResult wr_sent{}; wr_sent.psi_rad = -7.75; wr_sent.total_cost = 42.5;
    WristSingularityPlan fp_sent{}; fp_sent.threshold_rad = 0.333;
    for (int i = 0; i < 10000; ++i) {
        std::array<double, 6> qa{u_q(rng), u_q(rng), u_q(rng), u_q(rng), u_q(rng), u_q(rng)}, qb = qa;
        FkTransform ft{}; ASSERT_TRUE(ComputeForwardKinematics(cfg, qa, tcp_xyz, tcp_rpy, ft));
        if (i % 5 == 1) ft[3] = 9000.0;
        else if (i % 5 == 2) ft[3] = bad_vals[i % 5];
        else if (i % 5 == 3) qb[i % 6] = bad_vals[i % 5];
        else if (i % 5 == 4) ft[0] = 2.0;
        WeldingPieperIkResult wr = wr_sent;
        if (SolveWeldingPieperIk6(cfg, ft, tcp_xyz, tcp_rpy, qb, wr, (i % 17 == 0) ? bad_vals[i % 5] : 0.1) == PieperIkStatus::OK) {
            ++weld_ok;
            for (std::size_t j = 0; j < 6; ++j) {
                ASSERT_TRUE(std::isfinite(wr.solution.q[j]) && wr.solution.q[j] >= cfg.dh_table.params[j].q_min && wr.solution.q[j] <= cfg.dh_table.params[j].q_max);
            }
        } else { ++weld_fail; ASSERT_EQ(std::memcmp(&wr, &wr_sent, sizeof(wr_sent)), 0); }
        WristSingularityPlan fp = fp_sent;
        if (PrepareWristSingularityAdaptive(qa, qb, fp, (i % 11 == 0) ? bad_vals[i % 5] : 0.17) == WristSingularityStatus::OK) {
            const auto qa_keep = qa;
            if (ApplyWristSingularityOverride(fp, (i % 13 == 0) ? bad_vals[i % 5] : u_01(rng), qa) == WristSingularityStatus::OK) {
                for (double v : qa) ASSERT_TRUE(std::isfinite(v));
            } else { ASSERT_EQ(qa, qa_keep); }
        } else { ASSERT_EQ(std::memcmp(&fp, &fp_sent, sizeof(fp_sent)), 0); }
    }
    EXPECT_GT(weld_ok, 1500); EXPECT_GT(weld_fail, 5000);

    const std::array<double, 6> q0{0.2, -0.3, 0.4, 0.1, -0.6, 0.2};
    FkTransform tgt{}; ASSERT_TRUE(ComputeForwardKinematics(cfg, q0, tcp_xyz, tcp_rpy, tgt));
    WristSingularityPlan wp{};
    ASSERT_EQ(PrepareWristSingularityAdaptive(q0, {0.2, -0.3, 0.4, -0.2, 0.05, 0.4}, wp), WristSingularityStatus::OK);
    volatile double sink = 0.0;
    for (int w = 0; w < 2000; ++w) { WeldingPieperIkResult wr{}; (void)SolveWeldingPieperIk6(cfg, tgt, tcp_xyz, tcp_rpy, q0, wr); sink += wr.total_cost; }
    std::vector<int64_t> weld_ns(10000), wrist_ns(10000);
    for (std::size_t i = 0; i < weld_ns.size(); ++i) {
        WeldingPieperIkResult wr{};
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = SolveWeldingPieperIk6(cfg, tgt, tcp_xyz, tcp_rpy, q0, wr);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, PieperIkStatus::OK); sink += wr.psi_rad;
        weld_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
    }
    std::array<double, 6> qw = q0;
    for (std::size_t i = 0; i < wrist_ns.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = ApplyWristSingularityOverride(wp, 0.5, qw);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, WristSingularityStatus::OK); sink += qw[3];
        wrist_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
    }
    (void)sink;
    std::sort(weld_ns.begin(), weld_ns.end()); std::sort(wrist_ns.begin(), wrist_ns.end());
    std::cout << "[B12U1_TIMING_NS] weld_ik_p50=" << weld_ns[5000] << " weld_ik_p99=" << weld_ns[9900]
              << " wrist_p50=" << wrist_ns[5000] << " wrist_p99=" << wrist_ns[9900] << "\n";
    EXPECT_LT(weld_ns[5000], 50000); EXPECT_LT(weld_ns[9900], 100000);
    EXPECT_LT(wrist_ns[9900], 50000);
}

}  // namespace
}  // namespace robotcore::kinematics
