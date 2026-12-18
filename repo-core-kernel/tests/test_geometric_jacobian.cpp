#include "robotcore/kinematics/GeometricJacobian.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace robotcore::kinematics;
namespace {
const std::array<double, 3> ZERO{};
RobotKinConfig Config() {
    RobotKinConfig c; c.num_joints = 6; c.joints.resize(6);
    return c;
}
void Column(const GeometricJacobian& j, int col, const std::array<double,3>& v,
            const std::array<double,3>& w = {0,0,1}) {
    for (int r = 0; r < 3; ++r) {
        EXPECT_NEAR(j[6*r+col], v[r], 1e-9) << r << ',' << col;
        EXPECT_NEAR(j[6*(r+3)+col], w[r], 1e-12) << r << ',' << col;
    }
}
void Failure(const RobotKinConfig& c, const std::array<double,6>& q = {},
             const std::array<double,3>& xyz = ZERO, const std::array<double,3>& rpy = ZERO) {
    GeometricJacobian out; out.fill(12345.0);
    const auto sentinel = out;
    EXPECT_FALSE(ComputeGeometricJacobian(c, q, xyz, rpy, out));
    EXPECT_EQ(out, sentinel);
}
}

TEST(GeometricJacobian, PlanarZeroAndQuarterTurnMatchIndependentGoldens) {
    auto c = Config(); c.dh_table.params[0].a = 100; c.dh_table.params[1].a = 200;
    GeometricJacobian j{};
    ASSERT_TRUE(ComputeGeometricJacobian(c, {}, ZERO, ZERO, j));
    Column(j,0,{0,300,0}); Column(j,1,{0,200,0});
    for (int i = 2; i < 6; ++i) Column(j,i,ZERO);
    std::array<double,6> q{}; q[0] = PI/2;
    ASSERT_TRUE(ComputeGeometricJacobian(c, q, ZERO, ZERO, j));
    Column(j,0,{-300,0,0}); Column(j,1,{-200,0,0});
    for (int i = 2; i < 6; ++i) Column(j,i,ZERO);
}

TEST(GeometricJacobian, TcpTranslationAndEachJointSignAffectTheEntireColumn) {
    auto c = Config(); c.dh_table.params[0].a = 100; c.dh_table.params[1].a = 200;
    const double lever[] = {310,210,10,10,10,10};
    for (int negative = -1; negative < 6; ++negative) {
        auto variant = c;
        if (negative >= 0) variant.dh_table.params[negative].sign = -1;
        GeometricJacobian j{};
        ASSERT_TRUE(ComputeGeometricJacobian(variant, {}, {10,0,0}, ZERO, j));
        for (int i = 0; i < 6; ++i) {
            const double sign = i == negative ? -1.0 : 1.0;
            Column(j,i,{0,sign*lever[i],0},{0,0,sign});
        }
    }
}

TEST(GeometricJacobian, ThetaOffsetAndNegativeSignUseRadians) {
    auto c = Config(); c.dh_table.params[0].a = 100; c.dh_table.params[1].a = 200;
    c.dh_table.params[0].theta_offset = PI/2; c.dh_table.params[0].sign = -1;
    std::array<double,6> q{}; q[0] = PI;
    GeometricJacobian j{};
    ASSERT_TRUE(ComputeGeometricJacobian(c, q, ZERO, ZERO, j));
    Column(j,0,{-300,0,0},{0,0,-1}); Column(j,1,{200,0,0});
    for (int i = 2; i < 6; ++i) Column(j,i,ZERO);
}

TEST(GeometricJacobian, NonparallelAxesKeepOriginsBeforeLinksIncludingD0) {
    auto c = Config(); auto& d0 = c.dh_table.params[0];
    d0.a = 10; d0.d = 20; d0.alpha = PI/2;
    c.dh_table.params[1].d = 30; c.dh_table.params[1].a = 40;
    GeometricJacobian j{};
    ASSERT_TRUE(ComputeGeometricJacobian(c, {}, ZERO, ZERO, j));
    // o1=(10,0,20), p=(50,-30,20): (0,-1,0) cross (40,-30,0)=(0,0,40).
    Column(j,0,{30,50,0}); Column(j,1,{0,0,40},{0,-1,0});
    for (int i = 2; i < 6; ++i) Column(j,i,ZERO,{0,-1,0});
}

TEST(GeometricJacobian, TcpRotationDoesNotChangeBaseFrameVelocityJacobian) {
    auto c = Config(); c.dh_table.params[0].alpha = 0.7; c.dh_table.params[1].a = 200;
    const std::array<double,6> q{0.1,-0.2,0.3,-0.4,0.5,-0.6};
    GeometricJacobian first{}, rotated{};
    ASSERT_TRUE(ComputeGeometricJacobian(c, q, {10,20,30}, ZERO, first));
    ASSERT_TRUE(ComputeGeometricJacobian(c, q, {10,20,30}, {0.2,-0.4,0.6}, rotated));
    EXPECT_EQ(first, rotated);
}

TEST(GeometricJacobian, AllColumnsMatchPositionAndSpatialRotationFiniteDifferences) {
    auto c = Config();
    for (int i = 0; i < 6; ++i) {
        auto& d = c.dh_table.params[i];
        d.a = 40.0*(i+1); d.d = 30.0*(i+1); d.alpha = 0.17*(i-2);
        d.theta_offset = 0.1*(i-2); d.sign = i%2 == 0 ? 1.0 : -1.0;
    }
    const std::array<double,3> xyz{17,-23,41}, rpy{0.2,-0.3,0.4};
    const std::array<double,6> poses[] = {{}, {0.1,-0.2,0.3,-0.4,0.5,-0.6},
                                        {-0.7,0.6,-0.5,0.4,-0.3,0.2}};
    constexpr double h = 1e-6;
    for (const auto& q : poses) {
        GeometricJacobian j{}; FkTransform center{};
        ASSERT_TRUE(ComputeGeometricJacobian(c, q, xyz, rpy, j));
        ASSERT_TRUE(ComputeForwardKinematics(c, q, xyz, rpy, center));
        for (int col = 0; col < 6; ++col) {
            SCOPED_TRACE(col);
            auto qp = q, qm = q; qp[col] += h; qm[col] -= h;
            FkTransform plus{}, minus{};
            ASSERT_TRUE(ComputeForwardKinematics(c, qp, xyz, rpy, plus));
            ASSERT_TRUE(ComputeForwardKinematics(c, qm, xyz, rpy, minus));
            for (int r = 0; r < 3; ++r)
                EXPECT_NEAR(j[6*r+col], (plus[4*r+3]-minus[4*r+3])/(2*h), 1e-5);
            // W = dR/dq * transpose(R): spatial angular velocity, not Euler rates.
            std::array<double,9> w{};
            for (int r = 0; r < 3; ++r)
                for (int s = 0; s < 3; ++s)
                    for (int k = 0; k < 3; ++k)
                        w[3*r+s] += (plus[4*r+k]-minus[4*r+k])/(2*h)*center[4*s+k];
            EXPECT_NEAR(j[18+col], w[7], 1e-8);
            EXPECT_NEAR(j[24+col], w[2], 1e-8);
            EXPECT_NEAR(j[30+col], w[3], 1e-8);
        }
    }
}

TEST(GeometricJacobian, RejectsAllNonfiniteJointDhAndTcpFieldsWithoutPublishing) {
    const double bads[] = {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
    double DHParam::* const fields[] = {&DHParam::a,&DHParam::alpha,&DHParam::d,
        &DHParam::theta_offset,&DHParam::sign,&DHParam::q_min,&DHParam::q_max};
    for (double bad : bads) {
        for (int i = 0; i < 6; ++i) {
            std::array<double,6> q{}; q[i] = bad; Failure(Config(),q);
            for (auto field : fields) {
                auto c = Config(); c.dh_table.params[i].*field = bad; Failure(c);
            }
        }
        for (int i = 0; i < 3; ++i) {
            auto tcp = ZERO; tcp[i] = bad;
            Failure(Config(),{},tcp,ZERO); Failure(Config(),{},ZERO,tcp);
        }
    }
}

TEST(GeometricJacobian, RejectsUnsupportedShapeConventionJointFlagsSignsAndBounds) {
    for (int count : {-1,0,5,7,11}) {
        auto c = Config(); c.num_joints = count; Failure(c);
        c = Config(); c.dh_table.num_joints = count; Failure(c);
    }
    for (std::size_t count : {0u,5u,7u}) {
        auto c = Config(); c.joints.resize(count); Failure(c);
    }
    for (auto convention : {DHConvention::MODIFIED_DH,static_cast<DHConvention>(255)}) {
        auto c = Config(); c.dh_table.convention = convention; Failure(c);
    }
    for (int i = 0; i < 6; ++i) {
        auto c = Config(); c.joints[i].is_revolute = false; Failure(c);
        for (double sign : {0.0,2.0,-2.0}) {
            c = Config(); c.dh_table.params[i].sign = sign; Failure(c);
        }
        for (double extra : {0.0,1.0}) {
            c = Config(); c.dh_table.params[i].q_min = c.dh_table.params[i].q_max+extra; Failure(c);
        }
    }
}

TEST(GeometricJacobian, RejectsTipMinusOriginOverflowEvenWhenFkIsFinite) {
    auto c = Config(); const double huge = std::numeric_limits<double>::max();
    c.dh_table.params[0].a = huge;
    c.dh_table.params[1].a = -huge; c.dh_table.params[2].a = -huge;
    FkTransform tip{};
    ASSERT_TRUE(ComputeForwardKinematics(c, {}, ZERO, ZERO, tip));
    // tip.x=-huge, origin1.x=+huge: subtraction overflows before the cross product.
    Failure(c);
}

TEST(GeometricJacobian, RejectsCrossProductOverflowEvenWhenFkAndLeverAreFinite) {
    auto c = Config(); const double huge = std::numeric_limits<double>::max();
    c.dh_table.params[0].alpha = PI/4;
    c.dh_table.params[1].a = huge*0.6; c.dh_table.params[2].a = huge*0.6;
    std::array<double,6> q{}; q[1] = PI/2;
    FkTransform tip{};
    ASSERT_TRUE(ComputeForwardKinematics(c, q, ZERO, ZERO, tip));
    // axis1=(0,-sqrt(.5),sqrt(.5)), tip.y=tip.z~.8485*huge.
    // Both cross terms are finite (~.6*huge), their difference exceeds DBL_MAX.
    Failure(c,q);
}

TEST(GeometricJacobian, RejectsAngleChainAndTcpOverflowDelegatedToFk) {
    const double huge = std::numeric_limits<double>::max();
    auto c = Config(); c.dh_table.params[0].theta_offset = huge;
    std::array<double,6> q{}; q[0] = huge; Failure(c,q);
    c = Config(); c.dh_table.params[0].a = huge; c.dh_table.params[1].a = huge;
    Failure(c);
    c = Config(); c.dh_table.params[0].a = huge; Failure(c,{}, {huge,0,0});
}

TEST(GeometricJacobian, SingularGeometryAndOutOfLimitAnglesRemainValidAndDeterministic) {
    auto c = Config(); std::array<double,6> q{}; q[0] = 4*PI;
    GeometricJacobian first{};
    static_assert(noexcept(ComputeGeometricJacobian(c,q,ZERO,ZERO,first)), "noexcept API");
    ASSERT_TRUE(ComputeGeometricJacobian(c, q, ZERO, ZERO, first));
    for (int i = 0; i < 6; ++i) Column(first,i,ZERO);
    for (int repeat = 0; repeat < 1000; ++repeat) {
        GeometricJacobian j{};
        ASSERT_TRUE(ComputeGeometricJacobian(c, q, ZERO, ZERO, j));
        EXPECT_EQ(j,first);
    }
}

TEST(GeometricJacobian, DhTableIsAuthoritativeInsteadOfJointConfigCopies) {
    auto c = Config(); c.dh_table.params[0].a = 100;
    for (auto& joint : c.joints) joint.dh.a = std::numeric_limits<double>::quiet_NaN();
    GeometricJacobian j{};
    ASSERT_TRUE(ComputeGeometricJacobian(c, {}, ZERO, ZERO, j));
    Column(j,0,{0,100,0});
    for (int i = 1; i < 6; ++i) Column(j,i,ZERO);
}
