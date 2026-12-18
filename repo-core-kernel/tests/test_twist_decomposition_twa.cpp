#include <gtest/gtest.h>
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/GeometricJacobian.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include "robotcore/kinematics/TwistDecomposition.hpp"
#include "robotcore/rt/RtCycle.hpp"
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

namespace {
using namespace robotcore::kinematics;
constexpr double kDeg = 3.14159265358979323846 / 180.0;

RobotKinConfig MakeMA2010() {
    RobotKinConfig cfg;
    cfg.name = "ma2010";
    cfg.num_joints = 6;
    cfg.dh_table.convention = DHConvention::STANDARD_DH;
    cfg.dh_table.num_joints = 6;
    cfg.dh_table.params = {{
        {150.0, -90.0 * kDeg, 505.0, 0.0, +1.0, -3.1416, 3.1416},
        {760.0, 0.0, 0.0, -90.0 * kDeg, +1.0, -1.8326, 2.7052},
        {200.0, -90.0 * kDeg, 0.0, 0.0, -1.0, -1.5009, 2.7925},
        {0.0, 90.0 * kDeg, 1082.0, 0.0, -1.0, -2.6180, 2.6180},
        {0.0, -90.0 * kDeg, 0.0, 0.0, -1.0, -2.3562, 1.5708},
        {0.0, 0.0, 100.0, 0.0, -1.0, -3.6652, 3.6652},
    }};
    cfg.joints.resize(6);
    for (int i = 0; i < 6; ++i) { cfg.joints[i].is_revolute = true; cfg.joints[i].dh = cfg.dh_table.params[i]; }
    return cfg;
}

GeometricJacobian Identity6() {
    GeometricJacobian m{};
    for (std::size_t i = 0; i < 6; ++i) m[7 * i] = 1.0;
    return m;
}

std::array<double, 6> Mul6x6Vec(const GeometricJacobian& m, const std::array<double, 6>& v) {
    std::array<double, 6> out{};
    for (std::size_t r = 0; r < 6; ++r)
        for (std::size_t c = 0; c < 6; ++c) out[r] += m[6 * r + c] * v[c];
    return out;
}

TEST(TwistDecompositionTest, UnitProjectorPsHysteresisDlsAndFailClosedSentinels) {
    // [v (0..2); omega (3..5)] ordering: torch along +Z preserves v_xyz and omega_xy, blocks omega_z (row/col 5).
    GeometricJacobian T{};
    ASSERT_EQ(ComputeTwistProjector({0.0, 0.0, 1.0}, T), TwaStatus::OK);
    for (std::size_t i = 0; i < 5; ++i) EXPECT_NEAR(T[7 * i], 1.0, 1e-12);
    EXPECT_NEAR(T[35], 0.0, 1e-12);

    // Identity SI Jacobian (linear_scale = 1.0) -> PS = 1.0; rank-deficient -> PS = 1e6.
    GeometricJacobian J = Identity6();
    double ps = 0.0;
    ASSERT_EQ(ComputePsIndex(J, 1.0, ps), TwaStatus::OK);
    EXPECT_NEAR(ps, 1.0, 1e-9);
    GeometricJacobian J_sing = J;
    J_sing[35] = 0.0;
    ASSERT_EQ(ComputePsIndex(J_sing, 1.0, ps), TwaStatus::OK);
    EXPECT_DOUBLE_EQ(ps, 1.0e6);

    // Hysteresis & velocity clamp: ps_enter=0.3, ps_exit=0.2, velocity_scale_min=0.25.
    // When was_singularity_active=true and ps=0.25 in [ps_exit, ps_enter], stays active AND velocity_scale == 1.0 (never > 1.0!).
    TwaConfigPod cfg{};
    cfg.ps_enter = 0.3; cfg.ps_exit = 0.2; cfg.velocity_scale_min = 0.25; cfg.linear_scale = 1.0;
    std::array<double, 6> h{};
    ASSERT_EQ(ComputeTwaGradient({0, 0, 0, 2.5, 0.05, 0}, cfg.joint_mid_rad, {0, 0, 0, 0, 0.5, 0},
                                 cfg.joint_limit_weights, cfg.singularity_weights, 100.0, h), TwaStatus::OK);
    EXPECT_LT(h[3], 0.0);
    EXPECT_GT(h[4], 40.0);

    TwaResultPod r_inactive{}, r_hyst{}, r_high{};
    ASSERT_EQ(ResolveTwa(J, T, {10.0, 0, 0, 0, 0, 0}, {}, cfg, 0.25, false, r_inactive), TwaStatus::OK);
    EXPECT_FALSE(r_inactive.singularity_active);
    EXPECT_DOUBLE_EQ(r_inactive.velocity_scale, 1.0);
    ASSERT_EQ(ResolveTwa(J, T, {10.0, 0, 0, 0, 0, 0}, {}, cfg, 0.25, true, r_hyst), TwaStatus::OK);
    EXPECT_TRUE(r_hyst.singularity_active);
    EXPECT_DOUBLE_EQ(r_hyst.velocity_scale, 1.0);
    ASSERT_EQ(ResolveTwa(J, T, {10.0, 0, 0, 0, 0, 0}, {}, cfg, 0.60, false, r_high), TwaStatus::OK);
    EXPECT_TRUE(r_high.singularity_active);
    EXPECT_NEAR(r_high.velocity_scale, 1.0 - 0.75 * (1.0 - 0.25), 1e-12);

    // DLS bounded at exact singularity + pole guard (raw_ps >= 1e5 while |det(JJT)| >= 1e-10).
    std::array<double, 6> qdot{9.0, 9.0, 9.0, 9.0, 9.0, 9.0};
    ASSERT_EQ(SolveDampedLeastSquares(J_sing, {0, 0, 0, 0, 0, 5.0}, 0.1, 1.0, qdot), TwaStatus::OK);
    EXPECT_NEAR(qdot[5], 0.0, 1e-12);
    const auto qdot_bak = qdot;
    EXPECT_EQ(SolveDampedLeastSquares(J_sing, {0, 0, 0, 0, 0, 5.0}, 0.0, 1.0, qdot), TwaStatus::SINGULAR_UNRECOVERABLE);
    EXPECT_EQ(SolveDampedLeastSquares(J_sing, {0, 0, 0, 0, 0, 5.0}, 1e-200, 1.0, qdot), TwaStatus::SINGULAR_UNRECOVERABLE);
    EXPECT_EQ(qdot, qdot_bak);

    GeometricJacobian J_pole{};
    J_pole[0] = 2.0; J_pole[7] = 2.0; J_pole[14] = 2.0; J_pole[21] = 1.0; J_pole[28] = 1.0; J_pole[35] = 5.0e-6;
    TwaResultPod r_pole{};
    ASSERT_EQ(ComputeSafeTwaVelocity(J_pole, {1.0, 0.0, 0.0}, {0, 0, 0, 0, 0, 1.0}, {}, {}, cfg, false, r_pole), TwaStatus::OK);
    EXPECT_GT(r_pole.ps_index, 1.0e5);
    EXPECT_TRUE(r_pole.dls_fallback_used);
    EXPECT_LT(std::abs(r_pole.joint_delta_or_vel[5]), 1.0e-3);
    const auto r_pole_bak = r_pole;
    TwaConfigPod zero_dls = cfg; zero_dls.dls_lambda_max = 0.0;
    EXPECT_EQ(ComputeSafeTwaVelocity(J_pole, {1.0, 0.0, 0.0}, {0, 0, 0, 0, 0, 1.0}, {}, {}, zero_dls, false, r_pole),
              TwaStatus::SINGULAR_UNRECOVERABLE);
    EXPECT_EQ(std::memcmp(&r_pole, &r_pole_bak, sizeof(r_pole)), 0);

    // Uniform direction-preserving rate cap: q_capped == s * q_uncapped across all 6 joints.
    TwaConfigPod cap_cfg = cfg; cap_cfg.max_joint_vel_rad_s = 2.0;
    TwaResultPod r_uncap{}, r_cap{};
    ASSERT_EQ(ResolveTwa(J, T, {10.0, -6.0, 4.0, 1.0, -0.5, 0.0}, {}, cfg, 0.1, false, r_uncap), TwaStatus::OK);
    ASSERT_EQ(ResolveTwa(J, T, {10.0, -6.0, 4.0, 1.0, -0.5, 0.0}, {}, cap_cfg, 0.1, false, r_cap), TwaStatus::OK);
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(r_cap.joint_delta_or_vel[i], 0.2 * r_uncap.joint_delta_or_vel[i], 1e-12);

    int32_t crit = -99;
    ASSERT_EQ(FindCriticalJoint({0, 0, 0, 0, 2.95, 0}, cfg.joint_min_rad, cfg.joint_max_rad, 0.9, crit), TwaStatus::OK);
    EXPECT_EQ(crit, 4);

    // Sentinel byte-exact non-mutation on zero axis, NaN, out-of-bounds mid/scale, and 1.5e308 overflow.
    const auto T_bak = T;
    const auto r_bak = r_high;
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputeTwistProjector({0.0, 0.0, 0.0}, T), TwaStatus::DEGENERATE_AXIS);
    EXPECT_EQ(ComputeTwistProjector({1.5e308, 1.5e308, 0.0}, T), TwaStatus::INVALID_INPUT);
    EXPECT_EQ(std::memcmp(T.data(), T_bak.data(), sizeof(T)), 0);
    EXPECT_EQ(ComputeSafeTwaVelocity(J, {nan_v, 0, 1}, {1, 0, 0, 0, 0, 0}, {}, {}, cfg, false, r_high), TwaStatus::INVALID_INPUT);
    TwaConfigPod bad_cfg = cfg; bad_cfg.ps_exit = 0.5;
    EXPECT_EQ(ComputeSafeTwaVelocity(J, {0, 0, 1}, {1, 0, 0, 0, 0, 0}, {}, {}, bad_cfg, false, r_high), TwaStatus::INVALID_INPUT);
    TwaConfigPod bad_mid = cfg; bad_mid.joint_min_rad[0] = 1.0; bad_mid.joint_max_rad[0] = 2.0; bad_mid.joint_mid_rad[0] = 0.0;
    EXPECT_EQ(ComputeSafeTwaVelocity(J, {0, 0, 1}, {1, 0, 0, 0, 0, 0}, {}, {}, bad_mid, false, r_high), TwaStatus::INVALID_INPUT);
    EXPECT_EQ(std::memcmp(&r_high, &r_bak, sizeof(r_high)), 0);
    EXPECT_STREQ(ToString(TwaStatus::SINGULAR_UNRECOVERABLE), "SINGULAR_UNRECOVERABLE");
}

TEST(TwistDecompositionTest, PropertyProjectorIdempotenceAndClosedLoopJogAcrossWristSingularity) {
    std::mt19937_64 rng(0xB1302A11ULL);
    std::uniform_real_distribution<double> ud(-2.0, 2.0), vd(-200.0, 200.0);

    // Property 1: T^2 = T, T^T = T, T*[0; e] = 0, T*[v; 0] = [v; 0] across 300 random axes.
    for (int k = 0; k < 300; ++k) {
        std::array<double, 3> ax{ud(rng), ud(rng), ud(rng) + 2.5};
        GeometricJacobian T{};
        ASSERT_EQ(ComputeTwistProjector(ax, T), TwaStatus::OK);
        const double n = std::hypot(ax[0], std::hypot(ax[1], ax[2]));
        const std::array<double, 6> spin_only{0, 0, 0, ax[0] / n, ax[1] / n, ax[2] / n};
        const std::array<double, 6> lin_only{vd(rng), vd(rng), vd(rng), 0, 0, 0};
        const auto p_spin = Mul6x6Vec(T, spin_only);
        const auto p_lin = Mul6x6Vec(T, lin_only);
        for (std::size_t i = 0; i < 6; ++i) {
            EXPECT_NEAR(p_spin[i], 0.0, 1e-12);
            EXPECT_NEAR(p_lin[i], lin_only[i], 1e-11);
            for (std::size_t j = 0; j < 6; ++j) {
                EXPECT_NEAR(T[6 * i + j], T[6 * j + i], 1e-12);
                double t2 = 0.0;
                for (std::size_t m = 0; m < 6; ++m) t2 += T[6 * i + m] * T[6 * m + j];
                EXPECT_NEAR(t2, T[6 * i + j], 1e-12);
            }
        }
    }

    // Property 2: Closed-loop 1 kHz MA2010 Cartesian Jog (+Y 80 mm/s) right across wrist singularity (J5 = 0.3 deg)
    // routed 100% through RtCycle::Prepare (SafetyShield): 0 velocity blowup, 0 SafetyShield REJECT, < 0.2 deg torch tilt!
    const auto kcfg = MakeMA2010();
    TwaConfigPod tcfg{};
    for (std::size_t j = 0; j < 6; ++j) {
        tcfg.joint_min_rad[j] = kcfg.dh_table.params[j].q_min;
        tcfg.joint_max_rad[j] = kcfg.dh_table.params[j].q_max;
        tcfg.joint_mid_rad[j] = 0.5 * (tcfg.joint_min_rad[j] + tcfg.joint_max_rad[j]);
    }
    tcfg.velocity_scale_min = 0.35;
    tcfg.max_joint_vel_rad_s = 2.0;
    robotcore::safety::SafetyConfig scfg;
    scfg.num_joints = 6; scfg.q_min.fill(-3.7); scfg.q_max.fill(3.7); scfg.qd_max.fill(2.5); scfg.qdd_max.fill(100.0);
    scfg.strictness = robotcore::safety::Strictness::HARD_REJECT;
    robotcore::rt::RtCycle cycle(scfg);

    std::array<double, 6> q{0.0, 0.2, -0.3, 0.15, 0.3 * kDeg, -0.15}, qd{}, q_entry = q;
    const std::array<double, 3> tcp_xyz{0.0, 0.0, 150.0}, tcp_rpy{0.0, 0.0, 0.0};
    FkTransform fk0{};
    ASSERT_TRUE(ComputeForwardKinematics(kcfg, q, tcp_xyz, tcp_rpy, fk0));
    const std::array<double, 3> z0{fk0[2], fk0[6], fk0[10]};
    bool was_sing = false;
    constexpr double dt = 0.001;
    for (uint32_t step = 1; step <= 400; ++step) {
        FkTransform fk{};
        GeometricJacobian J{};
        ASSERT_TRUE(ComputeForwardKinematics(kcfg, q, tcp_xyz, tcp_rpy, fk));
        ASSERT_TRUE(ComputeGeometricJacobian(kcfg, q, tcp_xyz, tcp_rpy, J));
        const std::array<double, 3> torch_ax{fk[2], fk[6], fk[10]};
        const double vy_cmd = 80.0 * std::min(1.0, static_cast<double>(step) / 40.0);
        TwaResultPod res{};
        ASSERT_EQ(ComputeSafeTwaVelocity(J, torch_ax, {0.0, vy_cmd, 0.0, 0.0, 0.0, 0.0}, q, q_entry, tcfg, was_sing, res),
                  TwaStatus::OK);
        if (res.singularity_active && !was_sing) q_entry = q;
        was_sing = res.singularity_active;
        const uint64_t ts = 1000000000ULL + static_cast<uint64_t>(step) * 1000000ULL;
        RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, 1, sizeof(fb), 0}; fb.seq = step; fb.ts_ns = ts;
        fb.status_flags = RT_STATUS_IDLE; fb.safety.verdict = RT_VERDICT_ACCEPT;
        RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, 1, sizeof(cmd), 0}; cmd.seq = step; cmd.ts_ns = ts;
        cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0;
        for (std::size_t j = 0; j < 6; ++j) {
            EXPECT_LE(std::abs(res.joint_delta_or_vel[j]), 2.0 + 1e-12);
            fb.q[j] = q[j]; fb.qd[j] = qd[j];
            cmd.qd[j] = res.joint_delta_or_vel[j];
            cmd.q[j] = q[j] + cmd.qd[j] * dt;
        }
        const auto prep = cycle.Prepare(cmd, fb, ts);
        ASSERT_TRUE(prep.publish);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        for (std::size_t j = 0; j < 6; ++j) { q[j] = prep.command.q[j]; qd[j] = prep.command.qd[j]; }
    }
    FkTransform fk_end{};
    ASSERT_TRUE(ComputeForwardKinematics(kcfg, q, tcp_xyz, tcp_rpy, fk_end));
    EXPECT_GT(fk_end[7] - fk0[7], 5.0);
    const double z_dot = std::clamp(fk_end[2] * z0[0] + fk_end[6] * z0[1] + fk_end[10] * z0[2], -1.0, 1.0);
    EXPECT_LT(std::acos(z_dot), 0.2 * kDeg);
}

TEST(TwistDecompositionTest, Fuzz10kFailClosedAndSub50UsTiming) {
    std::mt19937_64 rng(0xB1302F02ULL);
    std::uniform_real_distribution<double> jd(-800.0, 800.0), qd(-3.0, 3.0), td(-250.0, 250.0);
    const double nan_v = std::numeric_limits<double>::quiet_NaN(), inf_v = std::numeric_limits<double>::infinity();
    const TwaConfigPod cfg{};
    for (int f = 0; f < 10000; ++f) {
        GeometricJacobian J{};
        for (double& v : J) v = jd(rng);
        std::array<double, 3> ax{qd(rng), qd(rng), qd(rng)};
        std::array<double, 6> tw{td(rng), td(rng), td(rng), qd(rng), qd(rng), qd(rng)};
        std::array<double, 6> q{qd(rng), qd(rng), qd(rng), qd(rng), qd(rng), qd(rng)};
        if (f % 9 == 0) ax = {0.0, 0.0, 0.0};
        if (f % 11 == 0) J[17] = nan_v;
        if (f % 13 == 0) tw[2] = inf_v;
        if (f % 17 == 0) J[0] = 1.5e308;
        if (f % 19 == 0) for (int c = 0; c < 6; ++c) J[30 + c] = 0.0;
        TwaResultPod sent{}; sent.valid = true; sent.ps_index = 42.0;
        const auto sent_bak = sent;
        const auto st = ComputeSafeTwaVelocity(J, ax, tw, q, q, cfg, (f & 1) != 0, sent);
        if (st == TwaStatus::OK) {
            ASSERT_TRUE(sent.valid);
            ASSERT_TRUE(std::isfinite(sent.ps_index) && std::isfinite(sent.velocity_scale));
            for (double v : sent.joint_delta_or_vel) ASSERT_TRUE(std::isfinite(v));
        } else {
            EXPECT_EQ(std::memcmp(&sent, &sent_bak, sizeof(sent)), 0);
        }
    }

    const auto kcfg = MakeMA2010();
    const std::array<double, 6> q_b{0.1, 0.2, -0.3, 0.1, 0.05, -0.2};
    GeometricJacobian J_b{};
    ASSERT_TRUE(ComputeGeometricJacobian(kcfg, q_b, {0, 0, 150.0}, {0, 0, 0}, J_b));
    TwaResultPod bench{};
    for (int w = 0; w < 200; ++w)
        ASSERT_EQ(ComputeSafeTwaVelocity(J_b, {0, 0, -1}, {50, 20, 0, 0, 0, 0}, q_b, q_b, cfg, true, bench), TwaStatus::OK);
    std::vector<double> samples_us(5000);
    for (std::size_t k = 0; k < samples_us.size(); ++k) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(ComputeSafeTwaVelocity(J_b, {0, 0, -1}, {50, 20, 0, 0, 0, 0}, q_b, q_b, cfg, true, bench), TwaStatus::OK);
        samples_us[k] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    std::sort(samples_us.begin(), samples_us.end());
    std::cout << "[TIMING] twa_p50_us=" << samples_us[2500] << " twa_p99_us=" << samples_us[4950] << "\n";
    EXPECT_LT(samples_us[4950], 50.0);
}
}  // namespace
