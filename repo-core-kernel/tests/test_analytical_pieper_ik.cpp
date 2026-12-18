#include "../src/kinematics/AnalyticalPieperIK.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <utility>
#include <vector>

using namespace robotcore::kinematics;

namespace {
using Vec6 = std::array<double, 6>;
using Vec3 = std::array<double, 3>;
constexpr double POS_TOL_MM = 1e-6, ORI_TOL_RAD = 1e-9;

FkTransform Mat4Mul(const FkTransform& a, const FkTransform& b) {
    FkTransform c{};
    for (int r = 0; r < 4; ++r)
        for (int col = 0; col < 4; ++col) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) s += a[4 * r + k] * b[4 * k + col];
            c[4 * r + col] = s;
        }
    return c;
}

// Independent Standard-DH FK oracle (does not share implementation with SUT).
FkTransform OracleFK(const RobotKinConfig& cfg, const Vec6& q, const Vec3& xyz, const Vec3& rpy) {
    FkTransform T{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    for (std::size_t i = 0; i < 6; ++i) {
        const auto& d = cfg.dh_table.params[i];
        const double th = d.sign * q[i] + d.theta_offset;
        const double ct = std::cos(th), st = std::sin(th), ca = std::cos(d.alpha), sa = std::sin(d.alpha);
        T = Mat4Mul(T, {ct, -st * ca, st * sa, d.a * ct, st, ct * ca, -ct * sa, d.a * st, 0, sa, ca, d.d, 0, 0, 0, 1});
    }
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
    const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return Mat4Mul(T, {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
                       sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
                           -sp,                cp * sr,                cp * cr, xyz[2], 0, 0, 0, 1});
}

double PosErrMm(const FkTransform& a, const FkTransform& b) {
    const double dx = a[3] - b[3], dy = a[7] - b[7], dz = a[11] - b[11];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double OriErrRad(const FkTransform& a, const FkTransform& b) {
    double R[3][3]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) R[i][j] += a[4 * k + i] * b[4 * k + j];
    const double sx = 0.5 * (R[2][1] - R[1][2]), sy = 0.5 * (R[0][2] - R[2][0]), sz = 0.5 * (R[1][0] - R[0][1]);
    return std::atan2(std::sqrt(sx * sx + sy * sy + sz * sz), 0.5 * (R[0][0] + R[1][1] + R[2][2] - 1.0));
}

RobotKinConfig MakeConfig(const char* name, const std::array<DHParam, 6>& p) {
    RobotKinConfig cfg;
    cfg.name = name; cfg.num_joints = 6; cfg.dh_table.convention = DHConvention::STANDARD_DH;
    cfg.dh_table.num_joints = 6; cfg.dh_table.params = p;
    cfg.wrist_type = WristType::SPHERICAL; cfg.ik_solver = IKSolverType::AUTO; cfg.joints.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        cfg.joints[i].is_revolute = true; cfg.joints[i].dh = p[i];
        cfg.joints[i].min_limit = p[i].q_min; cfg.joints[i].max_limit = p[i].q_max;
    }
    return cfg;
}

RobotKinConfig MakeMA2010() {
    return MakeConfig("ma2010", {{
        {150, -PI / 2,  505,     0, +1, -3.1416, 3.1416}, {760,     0,    0, -PI / 2, +1, -1.8326, 2.7052},
        {200, -PI / 2,    0,     0, -1, -1.5009, 2.7925}, {  0,  PI / 2, 1082,     0, -1, -2.6180, 2.6180},
        {  0, -PI / 2,    0,     0, -1, -2.3562, 1.5708}, {  0,     0,  100,     0, -1, -3.6652, 3.6652}}});
}

RobotKinConfig MakeGeneric6R() {
    return MakeConfig("generic_6r", {{
        {150, -PI / 2, 505,     0, +1, -PI, PI}, {760,     0,   0, -PI / 2, +1, -2 * PI / 3, 2 * PI / 3},
        {  0,  PI / 2,   0,     0, +1, -5 * PI / 6, 5 * PI / 6}, {  0, -PI / 2, 900, 0, +1, -PI, PI},
        {  0,  PI / 2,   0,     0, +1, -2 * PI / 3, 2 * PI / 3}, {  0,     0, 100, 0, -1, -2 * PI, 2 * PI}}});
}

RobotKinConfig MakePumaOffset6R() {
    // Non-zero shoulder offset d2+d3=150 mm, alpha1=+90, alpha4=+90, alpha5=+90.
    return MakeConfig("puma_offset", {{
        {  0,  PI / 2, 400, 0, +1, -PI, PI}, {450,      0, 110, 0, +1, -PI, PI},
        { 40, -PI / 2,  40, 0, +1, -PI, PI}, {  0,  PI / 2, 420, 0, +1, -PI, PI},
        {  0,  PI / 2,   0, 0, +1, -PI, PI}, {  0,      0,  80, 0, +1, -2 * PI, 2 * PI}}});
}

PieperIkSolutionSet MakeSentinelSet() {
    PieperIkSolutionSet s{}; s.count = 3; s.solutions[0].q.fill(9.9); s.solutions[0].valid = true; return s;
}

void ExpectSetEq(const PieperIkSolutionSet& a, const PieperIkSolutionSet& b) {
    EXPECT_EQ(a.count, b.count);
    for (std::size_t i = 0; i < PIEPER_MAX_SOLUTIONS; ++i) {
        EXPECT_EQ(a.solutions[i].valid, b.solutions[i].valid);
        EXPECT_EQ(a.solutions[i].q, b.solutions[i].q);
    }
}

void VerifySet(const RobotKinConfig& cfg, const FkTransform& target, const Vec3& xyz, const Vec3& rpy,
               const PieperIkSolutionSet& set, const Vec6* expected_seed) {
    ASSERT_GT(set.count, 0u); ASSERT_LE(set.count, PIEPER_MAX_SOLUTIONS);
    bool matched = (expected_seed == nullptr);
    for (uint8_t i = 0; i < set.count; ++i) {
        const auto& sol = set.solutions[i];
        ASSERT_TRUE(sol.valid);
        for (std::size_t j = 0; j < 6; ++j) {
            ASSERT_TRUE(std::isfinite(sol.q[j]));
            EXPECT_GE(sol.q[j], cfg.dh_table.params[j].q_min);
            EXPECT_LE(sol.q[j], cfg.dh_table.params[j].q_max);
        }
        const FkTransform chk = OracleFK(cfg, sol.q, xyz, rpy);
        EXPECT_LE(PosErrMm(chk, target), POS_TOL_MM); EXPECT_LE(OriErrRad(chk, target), ORI_TOL_RAD);
        EXPECT_LE(sol.pos_residual_mm, POS_TOL_MM);   EXPECT_LE(sol.ori_residual_rad, ORI_TOL_RAD);
        for (uint8_t k = i + 1; k < set.count; ++k) {
            double md = 0.0;
            for (std::size_t j = 0; j < 6; ++j) md = std::max(md, std::abs(sol.q[j] - set.solutions[k].q[j]));
            EXPECT_GT(md, 1e-7);
        }
        if (expected_seed != nullptr) {
            double sd = 0.0;
            for (std::size_t j = 0; j < 6; ++j) sd = std::max(sd, std::abs(sol.q[j] - (*expected_seed)[j]));
            if (sd < 1e-6) matched = true;
        }
    }
    EXPECT_TRUE(matched);
}
}  // namespace

TEST(AnalyticalPieperIKUnit, MultiFamilyOracleRoundTripNonZeroTcpPolesAndMultiBranch) {
    const auto ma = MakeMA2010(), g6 = MakeGeneric6R(), pm = MakePumaOffset6R();
    // Pre-flight independent oracle check at MA2010 (1332,0,1465) and Generic6R (-950,0,1265).
    const FkTransform ma0 = OracleFK(ma, {}, {0, 0, 0}, {0, 0, 0}), g60 = OracleFK(g6, {}, {0, 0, 100}, {0, 0, 0});
    ASSERT_NEAR(ma0[3], 1332.0, 1e-9); ASSERT_NEAR(ma0[7], 0.0, 1e-9); ASSERT_NEAR(ma0[11], 1465.0, 1e-9);
    ASSERT_NEAR(g60[3], -950.0, 1e-9); ASSERT_NEAR(g60[7], 0.0, 1e-9); ASSERT_NEAR(g60[11], 1265.0, 1e-9);

    struct Case { RobotKinConfig cfg; Vec6 q; Vec3 xyz; Vec3 rpy; bool expect_eight; };
    const Case cases[] = {
        {ma, {0.3, -0.4, 0.5, -0.6, 0.7, -0.8}, {0, 0, 0}, {0, 0, 0}, false},
        {ma, {0.2, 0.25, -0.35, 0.4, -0.9, 1.1}, {35, -20, 140}, {0.25, -0.4, 0.65}, false},
        {g6, {0.35, -0.45, 0.55, -0.7, 0.85, 5.2}, {15, -25, 110}, {0.3, -0.5, 0.8}, false},
        {pm, {0.4, 0.5, -0.6, 0.7, -0.8, 0.9}, {20, 10, 60}, {-0.2, 0.3, -0.4}, true},
    };
    for (const auto& tc : cases) {
        ASSERT_TRUE(IsPieperSphericalWristCompatible(tc.cfg));
        const FkTransform target = OracleFK(tc.cfg, tc.q, tc.xyz, tc.rpy);
        PieperIkSolutionSet set{};
        ASSERT_EQ(SolvePieperIk6(tc.cfg, target, tc.xyz, tc.rpy, set, &tc.q), PieperIkStatus::OK);
        VerifySet(tc.cfg, target, tc.xyz, tc.rpy, set, &tc.q);
        if (tc.expect_eight) EXPECT_EQ(set.count, 8u);
        PieperIkSolution nearest{};
        ASSERT_EQ(SelectNearestPieperSolution(set, tc.q, nearest), PieperIkStatus::OK);
        for (std::size_t j = 0; j < 6; ++j) EXPECT_NEAR(nearest.q[j], tc.q[j], 1e-7);
    }

    // Wrist poles (q5=0 and q5=pi), PoseToFkTransform round-trip, and shoulder overhead pole.
    const Vec6 q_p0{0.2, 0.3, -0.2, 0.45, 0.0, -0.35}, q_pi{0.25, 0.35, -0.45, 0.6, PI, -0.5};
    const Vec3 pxyz{10, -15, 95}, prpy{0.1, -0.2, 0.3};
    PieperIkSolutionSet s0{}, spi{}, sq{}, soh{};
    const FkTransform t_p0 = OracleFK(g6, q_p0, pxyz, prpy), t_pi = OracleFK(pm, q_pi, {0, 0, 0}, {0, 0, 0});
    ASSERT_EQ(SolvePieperIk6(g6, t_p0, pxyz, prpy, s0, &q_p0), PieperIkStatus::OK);
    VerifySet(g6, t_p0, pxyz, prpy, s0, &q_p0);
    ASSERT_EQ(SolvePieperIk6(pm, t_pi, {0, 0, 0}, {0, 0, 0}, spi, &q_pi), PieperIkStatus::OK);
    VerifySet(pm, t_pi, {0, 0, 0}, {0, 0, 0}, spi, &q_pi);

    FkTransform q_tf{};
    ASSERT_TRUE(PoseToFkTransform(500, 200, 900, std::cos(0.35), 0, std::sin(0.35), 0, q_tf));
    ASSERT_EQ(SolvePieperIk6(g6, q_tf, {0, 0, 100}, {0, 0, 0}, sq), PieperIkStatus::OK);
    VerifySet(g6, q_tf, {0, 0, 100}, {0, 0, 0}, sq, nullptr);

    auto oh = MakeGeneric6R();
    oh.dh_table.params[0].a = 0.0; oh.dh_table.params[3].d = 0.0; oh.dh_table.params[2].a = 400.0;
    const Vec6 q_oh{0.55, 0.0, 0.0, 0.3, 0.6, -0.4};
    const FkTransform t_oh = OracleFK(oh, q_oh, {0, 0, 0}, {0, 0, 0});
    ASSERT_EQ(SolvePieperIk6(oh, t_oh, {0, 0, 0}, {0, 0, 0}, soh, &q_oh), PieperIkStatus::OK);
    VerifySet(oh, t_oh, {0, 0, 0}, {0, 0, 0}, soh, &q_oh);
    FkTransform core_fk{};
    ASSERT_TRUE(ComputeForwardKinematics(g6, s0.solutions[0].q, pxyz, prpy, core_fk));
    EXPECT_LE(PosErrMm(core_fk, t_p0), POS_TOL_MM); EXPECT_LE(OriErrRad(core_fk, t_p0), ORI_TOL_RAD);
}

TEST(AnalyticalPieperIKUnit, FailClosedOnNonFiniteZeroQuatNonSO3LimitsAndUnsupportedGeometry) {
    const double nan_v = std::numeric_limits<double>::quiet_NaN(), inf_v = std::numeric_limits<double>::infinity();
    const auto g6 = MakeGeneric6R();
    const Vec3 z3{0, 0, 0}, tcp{0, 0, 100};
    const FkTransform valid_t = OracleFK(g6, {0.2, 0.3, -0.2, 0.4, 0.5, -0.3}, tcp, z3);
    const PieperIkSolutionSet sentinel = MakeSentinelSet();

    FkTransform tf_s; tf_s.fill(77.0); const FkTransform tf_saved = tf_s;
    EXPECT_FALSE(PoseToFkTransform(100, 200, 300, 0, 0, 0, 0, tf_s));
    EXPECT_FALSE(PoseToFkTransform(100, 200, 300, 2, 0, 0, 0, tf_s));
    EXPECT_FALSE(PoseToFkTransform(nan_v, 0, 0, 1, 0, 0, 0, tf_s));
    EXPECT_FALSE(PoseToFkTransform(0, 0, 0, nan_v, 0, 0, 0, tf_s));
    EXPECT_FALSE(PoseToFkTransform(inf_v, 0, 0, 1, 0, 0, 0, tf_s));
    EXPECT_FALSE(PoseToFkTransform(0, 0, 0, 1, 0, 0, 0, tf_s, -1e-6));
    EXPECT_FALSE(PoseToFkTransform(0, 0, 0, 1, 0, 0, 0, tf_s, 0.05));
    EXPECT_EQ(tf_s, tf_saved);

    auto check_pose = [&](FkTransform bad, PieperIkStatus exp) {
        auto out = sentinel; EXPECT_EQ(SolvePieperIk6(g6, bad, tcp, z3, out), exp); ExpectSetEq(out, sentinel);
    };
    { auto t = valid_t; t[3] = nan_v; check_pose(t, PieperIkStatus::INVALID_TARGET_POSE); }
    { auto t = valid_t; t[3] = inf_v; check_pose(t, PieperIkStatus::INVALID_TARGET_POSE); }
    { auto t = valid_t; t[0] = -t[0]; t[4] = -t[4]; t[8] = -t[8]; check_pose(t, PieperIkStatus::INVALID_TARGET_POSE); }
    { auto t = valid_t; t[0] *= 2.0; check_pose(t, PieperIkStatus::INVALID_TARGET_POSE); }
    { auto t = valid_t; t[15] = 0.0; check_pose(t, PieperIkStatus::INVALID_TARGET_POSE); }
    { auto t = valid_t; t[12] = 1e-3; check_pose(t, PieperIkStatus::INVALID_TARGET_POSE); }

    auto out = sentinel;
    EXPECT_EQ(SolvePieperIk6(g6, valid_t, {nan_v, 0, 0}, z3, out), PieperIkStatus::INVALID_TCP);
    EXPECT_EQ(SolvePieperIk6(g6, valid_t, z3, {0, inf_v, 0}, out), PieperIkStatus::INVALID_TCP);
    const Vec6 bad_ref{0, -inf_v, 0, 0, 0, 0};
    EXPECT_EQ(SolvePieperIk6(g6, valid_t, tcp, z3, out, &bad_ref), PieperIkStatus::INVALID_REFERENCE);
    ExpectSetEq(out, sentinel);

    auto far_t = valid_t; far_t[3] = 5000.0;
    EXPECT_EQ(SolvePieperIk6(g6, far_t, tcp, z3, out), PieperIkStatus::UNREACHABLE);
    auto dead_t = valid_t; dead_t[3] = 10; dead_t[7] = 10; dead_t[11] = 400;
    EXPECT_EQ(SolvePieperIk6(MakePumaOffset6R(), dead_t, z3, z3, out), PieperIkStatus::UNREACHABLE);
    auto tight = g6; tight.dh_table.params[0].q_min = 0.9; tight.dh_table.params[0].q_max = 1.0;
    EXPECT_EQ(SolvePieperIk6(tight, valid_t, tcp, z3, out), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    auto ovf_t = valid_t; ovf_t[3] = std::numeric_limits<double>::max();
    EXPECT_EQ(SolvePieperIk6(g6, ovf_t, tcp, z3, out), PieperIkStatus::NUMERICAL_FAULT);
    ExpectSetEq(out, sentinel);

    auto check_unsup = [&](auto mut) {
        auto c = g6; mut(c); EXPECT_FALSE(IsPieperSphericalWristCompatible(c));
        auto o = sentinel; EXPECT_EQ(SolvePieperIk6(c, valid_t, tcp, z3, o), PieperIkStatus::UNSUPPORTED_GEOMETRY);
        ExpectSetEq(o, sentinel);
    };
    check_unsup([](auto& c) { c.wrist_type = WristType::OFFSET; });
    check_unsup([](auto& c) { c.wrist_type = WristType::NON_SPHERICAL; });
    check_unsup([](auto& c) { c.ik_solver = IKSolverType::NUMERICAL; });
    check_unsup([](auto& c) { c.ik_solver = static_cast<IKSolverType>(255); });
    check_unsup([](auto& c) { c.dh_table.convention = DHConvention::MODIFIED_DH; });
    check_unsup([](auto& c) { c.joints[2].is_revolute = false; });
    check_unsup([](auto& c) { c.num_joints = 5; });
    check_unsup([](auto& c) { c.dh_table.params[3].a = 15.0; });
    check_unsup([](auto& c) { c.dh_table.params[4].d = 25.0; });
    check_unsup([](auto& c) { c.dh_table.params[1].alpha = 0.2; });
    check_unsup([](auto& c) { c.dh_table.params[5].alpha = PI; });
    check_unsup([](auto& c) { c.dh_table.params[1].a = 0.0; });

    PieperIkSolution s_out{}; s_out.q.fill(42.0); const auto s_saved = s_out;
    EXPECT_EQ(SelectNearestPieperSolution(PieperIkSolutionSet{}, {}, s_out), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    EXPECT_EQ(SelectNearestPieperSolution(sentinel, {nan_v, 0, 0, 0, 0, 0}, s_out), PieperIkStatus::INVALID_REFERENCE);
    EXPECT_EQ(s_out.q, s_saved.q);

    const std::pair<PieperIkStatus, const char*> smap[] = {
        {PieperIkStatus::OK, "OK"}, {PieperIkStatus::UNSUPPORTED_GEOMETRY, "UNSUPPORTED_GEOMETRY"},
        {PieperIkStatus::INVALID_TARGET_POSE, "INVALID_TARGET_POSE"}, {PieperIkStatus::INVALID_TCP, "INVALID_TCP"},
        {PieperIkStatus::INVALID_REFERENCE, "INVALID_REFERENCE"}, {PieperIkStatus::UNREACHABLE, "UNREACHABLE"},
        {PieperIkStatus::NO_SOLUTION_IN_LIMITS, "NO_SOLUTION_IN_LIMITS"},
        {PieperIkStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"}, {static_cast<PieperIkStatus>(255), "UNKNOWN"}};
    for (const auto& kv : smap) EXPECT_STREQ(ToString(kv.first), kv.second);
}

TEST(AnalyticalPieperIKProperty, SeededMultiFamilyRoundTripBoundsAndDistinctBranches) {
    std::mt19937_64 rng(0xAF071B3EULL);
    const RobotKinConfig families[3] = {MakeMA2010(), MakeGeneric6R(), MakePumaOffset6R()};
    const Vec3 xyzs[3] = {{30, -15, 120}, {15, -25, 110}, {-10, 20, 75}};
    const Vec3 rpys[3] = {{0.2, -0.3, 0.4}, {0.3, -0.5, 0.8}, {-0.4, 0.25, -0.6}};
    uint32_t total_ok = 0;
    for (int f = 0; f < 3; ++f) {
        for (int trial = 0; trial < 80; ++trial) {
            Vec6 q{};
            for (std::size_t j = 0; j < 6; ++j) {
                std::uniform_real_distribution<double> d(families[f].dh_table.params[j].q_min + 0.05,
                                                         families[f].dh_table.params[j].q_max - 0.05);
                q[j] = d(rng);
            }
            const FkTransform target = OracleFK(families[f], q, xyzs[f], rpys[f]);
            PieperIkSolutionSet set{};
            ASSERT_EQ(SolvePieperIk6(families[f], target, xyzs[f], rpys[f], set, &q), PieperIkStatus::OK);
            VerifySet(families[f], target, xyzs[f], rpys[f], set, &q);
            ++total_ok;
        }
    }
    EXPECT_EQ(total_ok, 240u);
}

TEST(AnalyticalPieperIKFuzz, TenThousandSeededTrialsZeroHangZeroNaNSolution) {
    std::mt19937_64 rng(0xF0221000ULL);
    const auto cfg = MakeGeneric6R();
    const Vec3 base_xyz{15, -25, 110}, base_rpy{0.3, -0.5, 0.8};
    const double specials[6] = {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::max()};
    const PieperIkSolutionSet sentinel = MakeSentinelSet();
    std::uniform_real_distribution<double> u_pos(-2500.0, 2500.0), u_ang(-PI, PI);
    uint32_t ok_cnt = 0, fail_cnt = 0, quat_h[6]{}, pose_h[6]{}, tcp_h[6]{}, ref_h[6]{};

    auto check_fuzz_out = [&](PieperIkStatus st, const PieperIkSolutionSet& out) {
        if (st == PieperIkStatus::OK) {
            ++ok_cnt; ASSERT_GT(out.count, 0u); ASSERT_LE(out.count, PIEPER_MAX_SOLUTIONS);
            for (uint8_t k = 0; k < out.count; ++k) {
                ASSERT_TRUE(out.solutions[k].valid);
                for (std::size_t j = 0; j < 6; ++j) {
                    ASSERT_TRUE(std::isfinite(out.solutions[k].q[j]));
                    ASSERT_GE(out.solutions[k].q[j], cfg.dh_table.params[j].q_min);
                    ASSERT_LE(out.solutions[k].q[j], cfg.dh_table.params[j].q_max);
                }
            }
        } else { ++fail_cnt; ExpectSetEq(out, sentinel); }
    };

    for (int i = 0; i < 10000; ++i) {
        if (i % 10 == 0) {
            const int m = i / 10, sidx = m % 6, ch = (m / 6) % 4;
            const double sp = specials[sidx];
            if (ch == 0) {
                ++quat_h[sidx]; FkTransform tf{};
                const bool qok = PoseToFkTransform(u_pos(rng), u_pos(rng), u_pos(rng), sp, 0, 0, 0, tf);
                if (sidx != 1) EXPECT_FALSE(qok); else EXPECT_TRUE(qok);
                continue;
            }
            const Vec6 q_ok{0.2, 0.3, -0.2, 0.4, 0.5, -0.3};
            FkTransform tgt = OracleFK(cfg, q_ok, base_xyz, base_rpy);
            Vec3 xyz = base_xyz; Vec6 ref = q_ok; const Vec6* rptr = nullptr;
            if (ch == 1) { ++pose_h[sidx]; tgt[3] = sp; }
            else if (ch == 2) { ++tcp_h[sidx]; xyz[0] = sp; }
            else { ++ref_h[sidx]; ref[2] = sp; rptr = &ref; }
            auto out = sentinel;
            const PieperIkStatus st = SolvePieperIk6(cfg, tgt, xyz, base_rpy, out, rptr);
            if (!std::isfinite(sp)) ASSERT_NE(st, PieperIkStatus::OK);
            check_fuzz_out(st, out);
            continue;
        }
        FkTransform target{};
        if ((i % 3) != 0) {
            Vec6 q{};
            for (std::size_t j = 0; j < 6; ++j) {
                std::uniform_real_distribution<double> dq(cfg.dh_table.params[j].q_min, cfg.dh_table.params[j].q_max);
                q[j] = dq(rng);
            }
            target = OracleFK(cfg, q, base_xyz, base_rpy);
        } else {
            const double a = u_ang(rng);
            ASSERT_TRUE(PoseToFkTransform(u_pos(rng), u_pos(rng), u_pos(rng),
                                          std::cos(0.5 * a), 0, std::sin(0.5 * a), 0, target));
        }
        auto out = sentinel;
        check_fuzz_out(SolvePieperIk6(cfg, target, base_xyz, base_rpy, out), out);
    }
    EXPECT_GT(ok_cnt, 5000u); EXPECT_GT(fail_cnt, 1000u);
    for (int s = 0; s < 6; ++s) {
        EXPECT_GT(quat_h[s], 30u); EXPECT_GT(pose_h[s], 30u);
        EXPECT_GT(tcp_h[s], 30u);  EXPECT_GT(ref_h[s], 30u);
    }
}

TEST(AnalyticalPieperIKTiming, HotPathUnderRealTimeBudget) {
    const auto cfg = MakeGeneric6R();
    const Vec3 xyz{15, -25, 110}, rpy{0.3, -0.5, 0.8};
    std::array<FkTransform, 64> targets{};
    for (std::size_t i = 0; i < targets.size(); ++i) {
        const double s = static_cast<double>(i) / 64.0;
        const Vec6 q{-0.8 + 1.6 * s, -0.5 + 1.0 * s, -0.6 + 1.2 * s, -1.0 + 2.0 * s, 0.3 + 0.8 * s, -1.2 + 2.4 * s};
        targets[i] = OracleFK(cfg, q, xyz, rpy);
    }
    PieperIkSolutionSet sink{}; volatile double checksum = 0.0;
    for (int i = 0; i < 2000; ++i) {
        ASSERT_EQ(SolvePieperIk6(cfg, targets[static_cast<std::size_t>(i & 63)], xyz, rpy, sink), PieperIkStatus::OK);
        checksum += sink.solutions[0].q[0];
    }
    constexpr int N = 50000;
    std::vector<int64_t> samples; samples.reserve(N); int64_t total_ns = 0;
    for (int i = 0; i < N; ++i) {
        const auto& tgt = targets[static_cast<std::size_t>(i & 63)];
        const auto t0 = std::chrono::steady_clock::now();
        const PieperIkStatus st = SolvePieperIk6(cfg, tgt, xyz, rpy, sink);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, PieperIkStatus::OK);
        checksum += sink.solutions[0].q[0] + sink.solutions[0].q[5];
        const int64_t dt_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
        total_ns += dt_ns; samples.push_back(dt_ns);
    }
    EXPECT_TRUE(std::isfinite(static_cast<double>(checksum))); std::sort(samples.begin(), samples.end());
    std::cout << "PIEPER_IK_SOLVE_NS avg=" << (static_cast<double>(total_ns) / N)
              << " p50=" << samples[N / 2] << " p99=" << samples[99 * N / 100]
              << " p999=" << samples[999 * N / 1000] << " max=" << samples.back() << std::endl;
    EXPECT_LT(samples[N / 2], 10000); EXPECT_LT(samples[99 * N / 100], 50000);
}
