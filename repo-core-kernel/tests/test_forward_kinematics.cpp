#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/config/RobotPackageLoader.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

using namespace robotcore::kinematics;
namespace {
constexpr double POSITION_TOL = 1e-9;
constexpr double ROTATION_TOL = 1e-12;
const FkTransform IDENTITY{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
const std::array<double, 3> ZERO{};

RobotKinConfig Config() {
    RobotKinConfig c;
    c.num_joints = 6;
    c.joints.resize(6);
    return c;
}

void ExpectRigid(const FkTransform& t) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double dot = 0;
            for (int k = 0; k < 3; ++k) dot += t[4*k+i]*t[4*k+j];
            EXPECT_NEAR(dot, i == j ? 1.0 : 0.0, ROTATION_TOL);
        }
    }
    const double det = t[0]*(t[5]*t[10]-t[6]*t[9]) -
        t[1]*(t[4]*t[10]-t[6]*t[8]) + t[2]*(t[4]*t[9]-t[5]*t[8]);
    EXPECT_NEAR(det, 1.0, ROTATION_TOL);
    for (int j = 0; j < 4; ++j) EXPECT_DOUBLE_EQ(t[12+j], j == 3 ? 1.0 : 0.0);
}

void ExpectTransform(const FkTransform& actual, const FkTransform& golden) {
    for (int i = 0; i < 12; ++i) {
        EXPECT_NEAR(actual[i], golden[i], i % 4 == 3 ? POSITION_TOL : ROTATION_TOL) << i;
    }
    ExpectRigid(actual);
}

void ExpectFailure(const RobotKinConfig& c, const std::array<double,6>& q = {},
                   const std::array<double,3>& xyz = ZERO,
                   const std::array<double,3>& rpy = ZERO) {
    FkTransform out;
    out.fill(12345.0);
    const auto sentinel = out;
    EXPECT_FALSE(ComputeForwardKinematics(c, q, xyz, rpy, out));
    EXPECT_EQ(out, sentinel);
}
}

TEST(ForwardKinematics, ZeroAndQuarterTurnHaveIndependentPlanarGoldens) {
    auto c = Config();
    c.dh_table.params[0].a = 100;
    c.dh_table.params[1].a = 200;
    FkTransform out{};
    ASSERT_TRUE(ComputeForwardKinematics(c, {}, ZERO, ZERO, out));
    auto golden = IDENTITY; golden[3] = 300;
    ExpectTransform(out, golden);
    for (double direction : {-1.0, 1.0}) {
        std::array<double,6> q{}; q[0] = direction*PI/2;
        ASSERT_TRUE(ComputeForwardKinematics(c, q, ZERO, ZERO, out));
        golden = {0,-direction,0,0, direction,0,0,direction*300, 0,0,1,0, 0,0,0,1};
        ExpectTransform(out, golden);
    }
}

TEST(ForwardKinematics, SignAndThetaOffsetAreAppliedInRadians) {
    auto c = Config(); auto& dh = c.dh_table.params[0];
    dh.a = 100; dh.sign = -1; dh.theta_offset = PI/2;
    std::array<double,6> q{}; q[0] = PI;
    FkTransform out{};
    ASSERT_TRUE(ComputeForwardKinematics(c, q, ZERO, ZERO, out));
    ExpectTransform(out, {0,1,0,0, -1,0,0,-100, 0,0,1,0, 0,0,0,1});
}

TEST(ForwardKinematics, EachOfSixJointAnglesAffectsTheToolTransform) {
    const auto c = Config();
    for (int joint = 0; joint < 6; ++joint) {
        SCOPED_TRACE(joint);
        std::array<double,6> q{}; q[joint] = PI/2;
        FkTransform out{};
        ASSERT_TRUE(ComputeForwardKinematics(c, q, {10,0,0}, ZERO, out));
        // Six coincident z axes: rotating any one maps tool +x onto base +y.
        ExpectTransform(out, {0,-1,0,0, 1,0,0,10, 0,0,1,0, 0,0,0,1});
    }
}

TEST(ForwardKinematics, TwistAndLinkOffsetUseStandardDhOrder) {
    auto c = Config();
    c.dh_table.params[0].a = 10; c.dh_table.params[0].d = 20;
    c.dh_table.params[0].alpha = PI/2;
    c.dh_table.params[1].d = 30;
    std::array<double,6> q{}; q[1] = PI/2;
    FkTransform out{};
    ASSERT_TRUE(ComputeForwardKinematics(c, q, ZERO, ZERO, out));
    // Rx(90) Rz(90); the second d translates along the rotated z axis.
    ExpectTransform(out, {0,-1,0,10, 0,0,-1,-30, 1,0,0,20, 0,0,0,1});
}

TEST(ForwardKinematics, TcpTranslationIsInFlangeFrameAndRotationIsZyx) {
    auto c = Config(); std::array<double,6> q{}; q[0] = PI/2;
    FkTransform out{};
    ASSERT_TRUE(ComputeForwardKinematics(c, q, {10,20,30}, {PI/2,PI/2,0}, out));
    // Rz(90) Ry(90) Rx(90), not Rx Ry Rz; xyz is rotated only by flange R.
    ExpectTransform(out, {0,0,1,-20, 0,1,0,10, -1,0,0,30, 0,0,0,1});
}

TEST(ForwardKinematics, LoaderFixtureMatchesIndependentBaseToTcpGolden) {
    robotcore::config::RobotPackage package;
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(
        ROBOT_PACKAGE_FIXTURE_DIR "/robot_package_valid.yaml", package).ok);
    FkTransform out{};
    ASSERT_TRUE(ComputeForwardKinematics(package.kinematics, {},
        package.safety.tcp_xyz_mm, package.safety.tcp_rpy_rad, out));
    // Hand-derived at q=0: flange (-850,0,1265), Ry(-90), TCP local z=100.
    ExpectTransform(out, {0,0,-1,-950, 0,1,0,0, 1,0,0,1265, 0,0,0,1});
}

TEST(ForwardKinematics, MixedToolAnglesMatchIndependentThirtySixtyNinetyGolden) {
    FkTransform out{};
    ASSERT_TRUE(ComputeForwardKinematics(Config(), {}, {1,2,3}, {PI/6,PI/3,PI/2}, out));
    const double root3 = std::sqrt(3.0);
    // Exact special-angle entries from Rz(90) Ry(60) Rx(30).
    ExpectTransform(out, {0,-root3/2,0.5,1, 0.5,root3/4,0.75,2,
        -root3/2,0.25,root3/4,3, 0,0,0,1});
}

TEST(ForwardKinematics, RejectsEveryNonfiniteJointDhAndTcpField) {
    const double badValues[] = {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
    double DHParam::* const fields[] = {&DHParam::a, &DHParam::alpha, &DHParam::d,
        &DHParam::theta_offset, &DHParam::sign, &DHParam::q_min, &DHParam::q_max};
    for (double bad : badValues) {
        for (int i = 0; i < 6; ++i) {
            SCOPED_TRACE(i);
            std::array<double,6> q{}; q[i] = bad; ExpectFailure(Config(), q);
            for (auto field : fields) {
                auto c = Config(); c.dh_table.params[i].*field = bad;
                ExpectFailure(c);
            }
        }
        for (int i = 0; i < 3; ++i) {
            auto tcp = ZERO; tcp[i] = bad;
            ExpectFailure(Config(), {}, tcp, ZERO);
            ExpectFailure(Config(), {}, ZERO, tcp);
        }
    }
}

TEST(ForwardKinematics, RejectsUnsupportedCountsConventionJointTypeAndSigns) {
    for (int count : {-1,0,5,7,11}) {
        auto c = Config(); c.num_joints = count; ExpectFailure(c);
        c = Config(); c.dh_table.num_joints = count; ExpectFailure(c);
    }
    for (std::size_t count : {0u,5u,7u}) {
        auto c = Config(); c.joints.resize(count); ExpectFailure(c);
    }
    for (auto convention : {DHConvention::MODIFIED_DH, static_cast<DHConvention>(255)}) {
        auto c = Config(); c.dh_table.convention = convention; ExpectFailure(c);
    }
    for (int i = 0; i < 6; ++i) {
        auto c = Config(); c.joints[i].is_revolute = false; ExpectFailure(c);
        for (double sign : {0.0,2.0,-2.0}) {
            c = Config(); c.dh_table.params[i].sign = sign; ExpectFailure(c);
        }
    }
}

TEST(ForwardKinematics, RejectsOverflowAtAngleChainAndTcpStages) {
    const double huge = std::numeric_limits<double>::max();
    auto c = Config(); c.dh_table.params[0].theta_offset = huge;
    std::array<double,6> q{}; q[0] = huge; ExpectFailure(c, q);
    c = Config(); c.dh_table.params[0].a = huge; c.dh_table.params[1].a = huge;
    // Later links could cancel an overflowing partial sum: still reject immediately.
    c.dh_table.params[2].a = -huge; ExpectFailure(c);
    c = Config(); c.dh_table.params[0].a = huge; ExpectFailure(c, {}, {huge,0,0});
    c = Config(); q = {}; q[0] = PI/4;
    ExpectFailure(c, q, {huge,-huge,0});
}

TEST(ForwardKinematics, RejectsInvalidDhBoundsWithoutClampingJointAngles) {
    auto c = Config(); c.dh_table.params[0].q_min = c.dh_table.params[0].q_max;
    ExpectFailure(c);
    c.dh_table.params[0].q_min += 1; ExpectFailure(c);
    c = Config(); std::array<double,6> q{}; q[0] = 4*PI;
    FkTransform out{};
    // FK is geometry, not permission to move; finite angles are not silently clamped.
    ASSERT_TRUE(ComputeForwardKinematics(c, q, ZERO, ZERO, out));
    ExpectTransform(out, IDENTITY);
}

TEST(ForwardKinematics, RepeatedCallsAreDeterministicAndRemainProperRotations) {
    auto c = Config();
    for (int i = 0; i < 6; ++i) {
        c.dh_table.params[i].a = 10.0*(i+1);
        c.dh_table.params[i].alpha = 0.13*(i-2);
    }
    const std::array<double,6> q{0.1,-0.2,0.3,-0.4,0.5,-0.6};
    FkTransform first{};
    ASSERT_TRUE(ComputeForwardKinematics(c, q, {1,2,3}, {0.2,-0.3,0.4}, first));
    ExpectRigid(first);
    for (int i = 0; i < 1000; ++i) {
        FkTransform out{};
        ASSERT_TRUE(ComputeForwardKinematics(c, q, {1,2,3}, {0.2,-0.3,0.4}, out));
        EXPECT_EQ(out, first);
        ExpectRigid(out);
    }
}
