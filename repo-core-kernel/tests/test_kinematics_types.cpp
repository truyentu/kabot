#include <gtest/gtest.h>
#include <limits>
#include "robotcore/kinematics/KinematicsTypes.hpp"
using namespace robotcore::kinematics;
TEST(KinematicsTypes, PublicValueHelpers) {
 EXPECT_EQ(ConfigFlags::decode(7).encode(),7);
 Pose p; EXPECT_TRUE(p.IsValid()); EXPECT_TRUE(p.IsOrientationValid());
 p.x=std::numeric_limits<double>::quiet_NaN(); EXPECT_FALSE(p.IsValid());
 p.qw=2; EXPECT_FALSE(p.IsOrientationValid());
 EXPECT_NEAR(DegToRad(180),PI,1e-12); EXPECT_NEAR(RadToDeg(PI),180,1e-12);
 EXPECT_NEAR(NormalizeAngle(3*PI),PI,1e-12); EXPECT_TRUE(IsNearZero(1e-12));
 RobotKinConfig c; EXPECT_TRUE(c.AnalyticalCompatible());
 c.ik_solver=IKSolverType::NUMERICAL; EXPECT_FALSE(c.AnalyticalCompatible());
}
TEST(KinematicsTypes, NonRtClosestSolution) {
 IKSolutionSet set; EXPECT_FALSE(set.HasAnySolution()); EXPECT_EQ(set.ValidCount(),0u);
 IKSolution a; a.valid=true; a.joints={1,2}; set.solutions.push_back(a);
 IKSolution b; b.valid=true; b.joints={0,1}; set.solutions.push_back(b);
 EXPECT_EQ(set.ValidCount(),2u); ASSERT_TRUE(set.ClosestTo({0,0}).has_value());
 EXPECT_NEAR(set.ClosestTo({0,0})->joints[0],0,1e-12);
}
