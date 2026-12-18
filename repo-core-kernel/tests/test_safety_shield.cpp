#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>
#include "robotcore/safety/SafetyShield.hpp"
using namespace robotcore::safety;
namespace {
SafetyConfig Config() {
 SafetyConfig c; c.num_joints=6; c.q_min.fill(-3); c.q_max.fill(3);
 c.qd_max.fill(2); c.qdd_max.fill(10); return c;
}
SafetyInput Input() {
 SafetyInput s; s.estop_active=false; s.timestamp_ns=1000000000;
 s.last_feedback_ns=s.command_ts_ns=s.timestamp_ns; return s;
}
SafetyConfig Geometry() {
 auto c=Config(); c.kinematics_configured=true;
 // Synthetic planar chain, only first link nonzero. FK at zero = [100,0,0].
 c.dh[0].a_mm=100; c.check_cartesian=true;
 c.workspace_x_min=-101; c.workspace_x_max=101;
 c.workspace_y_min=-101; c.workspace_y_max=101;
 c.workspace_z_min=-1; c.workspace_z_max=1;
 c.jacobian_linear_scale_mm=100; c.sigma_min_threshold=0.01;
 return c;
}
SafetyVerdict Verify(SafetyConfig c, SafetyInput s) { return SafetyShield(c).Verify(s); }
void Rejected(SafetyConfig c,SafetyInput s,ViolationCode code) {
 auto v=Verify(c,s); EXPECT_EQ(v.verdict,Verdict::REJECT); EXPECT_EQ(v.primary_violation,code);
}
}
TEST(SafetyShield, AcceptNormalCommand) {
 auto v=Verify(Config(),Input()); EXPECT_EQ(v.verdict,Verdict::ACCEPT);
 EXPECT_EQ(v.primary_violation,ViolationCode::NONE);
}
TEST(SafetyShield, EstopRejectsEveryStrictness) {
 for(auto mode:{Strictness::SOFT_CLAMP,Strictness::HARD_REJECT,Strictness::MIXED}) {
  auto c=Config(); c.strictness=mode; auto s=Input(); s.estop_active=true;
  Rejected(c,s,ViolationCode::E_STOP);
 }
 SafetyInput defaults; Rejected(Config(),defaults,ViolationCode::E_STOP);
}
TEST(SafetyShield, ServoAndCollisionAlwaysReject) {
 auto s=Input(); s.servo_fault=true; Rejected(Config(),s,ViolationCode::SERVO_FAULT);
 s.servo_fault=false; s.collision_detected=true; Rejected(Config(),s,ViolationCode::COLLISION);
}
TEST(SafetyShield, ClampJointPosLimit) {
 auto c=Config(); c.check_velocity=c.check_acceleration=false; c.q_max[2]=2.5;
 auto s=Input(); s.target_q[2]=3;
 auto v=Verify(c,s); EXPECT_EQ(v.verdict,Verdict::CLAMP);
 EXPECT_EQ(v.primary_violation,ViolationCode::JOINT_POS_LIMIT);
 EXPECT_NEAR(v.clamped_q[2],2.5,1e-12);
 c.strictness=Strictness::HARD_REJECT; Rejected(c,s,ViolationCode::JOINT_POS_LIMIT);
}
TEST(SafetyShield, ClampVelocity) {
 auto c=Config(); c.check_acceleration=false; c.qd_max[0]=1;
 auto s=Input(); s.target_q[0]=0.5;
 auto v=Verify(c,s); EXPECT_EQ(v.primary_violation,ViolationCode::JOINT_VEL_LIMIT);
 EXPECT_EQ(v.verdict,Verdict::CLAMP); EXPECT_NEAR(v.clamped_q[0],0.001,1e-12);
 EXPECT_NEAR(v.clamped_qd[0],1,1e-12);
 c.strictness=Strictness::HARD_REJECT; Rejected(c,s,ViolationCode::JOINT_VEL_LIMIT);
}
TEST(SafetyShield, TargetVelocityMustAlsoRespectLimits) {
 auto c=Config(); c.check_acceleration=false; auto s=Input(); s.target_qd[0]=3;
 auto v=Verify(c,s); EXPECT_EQ(v.verdict,Verdict::CLAMP);
 EXPECT_EQ(v.primary_violation,ViolationCode::JOINT_VEL_LIMIT);
}
TEST(SafetyShield, ClampAccelerationAndRejectInHardMode) {
 auto c=Config(); auto s=Input(); s.target_q[0]=0.001;
 auto v=Verify(c,s); EXPECT_EQ(v.verdict,Verdict::CLAMP);
 EXPECT_EQ(v.primary_violation,ViolationCode::JOINT_ACC_LIMIT);
 EXPECT_NEAR(v.clamped_q[0],0.00001,1e-12);
 c.strictness=Strictness::HARD_REJECT; Rejected(c,s,ViolationCode::JOINT_ACC_LIMIT);
}
TEST(SafetyShield, EmptyFeasibleIntervalRejects) {
 auto c=Config(); auto s=Input(); s.current_q[0]=3; s.current_qd[0]=2;
 s.target_q[0]=3; Rejected(c,s,ViolationCode::JOINT_ACC_LIMIT);
}
TEST(SafetyShield, StaleAndFutureTimestampsReject) {
 auto c=Config(); auto s=Input(); s.last_feedback_ns-=c.stale_feedback_ns+1;
 Rejected(c,s,ViolationCode::STALE_FEEDBACK);
 s=Input(); s.last_feedback_ns++; Rejected(c,s,ViolationCode::STALE_FEEDBACK);
 s=Input(); s.command_ts_ns-=c.stale_command_ns+1; Rejected(c,s,ViolationCode::STALE_COMMAND);
 s=Input(); s.command_ts_ns++; Rejected(c,s,ViolationCode::STALE_COMMAND);
 s=Input(); s.last_feedback_ns-=c.stale_feedback_ns; EXPECT_EQ(Verify(c,s).verdict,Verdict::ACCEPT);
}
TEST(SafetyShield, RejectCurrentOutsideBounds) {
 auto s=Input(); s.current_q[0]=3.1; Rejected(Config(),s,ViolationCode::JOINT_POS_LIMIT);
}
TEST(SafetyShield, InvalidConfigurationFailsClosed) {
 auto s=Input(); auto c=Config(); c.num_joints=12; Rejected(c,s,ViolationCode::INVALID_CONFIG);
 c=Config(); c.num_joints=0; Rejected(c,s,ViolationCode::INVALID_CONFIG);
 c=Config(); c.q_min[0]=4; Rejected(c,s,ViolationCode::INVALID_CONFIG);
 c=Config(); c.qd_max[0]=0; Rejected(c,s,ViolationCode::INVALID_CONFIG);
 c=Config(); c.qdd_max[0]=-1; Rejected(c,s,ViolationCode::INVALID_CONFIG);
 c=Config(); c.cycle_ns=0; Rejected(c,s,ViolationCode::INVALID_CONFIG);
 c=Config(); c.strictness=static_cast<Strictness>(255); Rejected(c,s,ViolationCode::INVALID_CONFIG);
 c=Config(); c.q_max[0]=std::numeric_limits<double>::infinity(); Rejected(c,s,ViolationCode::INVALID_CONFIG);
}
TEST(SafetyShield, GeometryRequiresModel) {
 auto c=Geometry(); c.kinematics_configured=false;
 Rejected(c,Input(),ViolationCode::INVALID_CONFIG);
 c=Geometry(); c.num_joints=11; Rejected(c,Input(),ViolationCode::INVALID_CONFIG);
}
TEST(SafetyShield, CartesianLimitsUseForwardKinematics) {
 auto c=Geometry(); EXPECT_EQ(Verify(c,Input()).verdict,Verdict::ACCEPT);
 c.workspace_x_max=99; Rejected(c,Input(),ViolationCode::CARTESIAN_LIMIT);
 c=Geometry(); c.tcp_xyz_mm[0]=2; Rejected(c,Input(),ViolationCode::CARTESIAN_LIMIT);
 c=Geometry(); auto s=Input(); s.current_q[0]=s.target_q[0]=1.5707963267948966;
 c.workspace_y_max=99; Rejected(c,s,ViolationCode::CARTESIAN_LIMIT);
}
TEST(SafetyShield, RejectSingularityFromJacobian) {
 auto c=Geometry(); c.check_singularity=true;
 Rejected(c,Input(),ViolationCode::SINGULARITY);
}
TEST(SafetyShield, ProcessAngleSpeedAndWireReject) {
 auto c=Geometry(); c.check_process=true; c.torch_angle_max_deg=45;
 c.travel_speed_max_mm_s=100; c.wire_feed_max_mm_min=1000;
 EXPECT_EQ(Verify(c,Input()).verdict,Verdict::ACCEPT);
 auto s=Input(); s.wire_feed_mm_min=1001; Rejected(c,s,ViolationCode::PROCESS_LIMIT);
 s=Input(); s.wire_feed_mm_min=-1; Rejected(c,s,ViolationCode::PROCESS_LIMIT);
 c.tcp_rpy_rad[0]=1.5707963267948966; Rejected(c,Input(),ViolationCode::PROCESS_LIMIT);
 c=Geometry(); c.check_process=true; c.torch_angle_max_deg=45;
 c.travel_speed_max_mm_s=0.1; c.wire_feed_max_mm_min=1000;
 c.check_velocity=c.check_acceleration=false; s=Input(); s.target_q[0]=0.001;
 Rejected(c,s,ViolationCode::PROCESS_LIMIT);
}
TEST(SafetyShield, StrictnessModes) {
 for(auto mode:{Strictness::SOFT_CLAMP,Strictness::HARD_REJECT,Strictness::MIXED}) {
  auto c=Config(); c.strictness=mode; auto s=Input(); s.target_q[0]=4;
  EXPECT_EQ(Verify(c,s).verdict,mode==Strictness::HARD_REJECT?Verdict::REJECT:Verdict::CLAMP);
 }
}
TEST(SafetyShield, ConfigUpdatesOnlyBetweenCycles) {
 auto c=Config(); SafetyShield shield(c); c.q_max[0]=-1; shield.UpdateConfig(c);
 EXPECT_EQ(shield.GetConfig().q_max[0],-1);
 EXPECT_EQ(shield.Verify(Input()).verdict,Verdict::REJECT);
}
TEST(SafetyShieldProperty, NonfiniteAnyActiveInputRejected) {
 for(auto bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()})
  for(int i=0;i<MAX_JOINTS;i++) for(int which=0;which<4;which++) {
   auto s=Input();
   std::array<double,MAX_JOINTS>* arrays[]={&s.target_q,&s.target_qd,&s.current_q,&s.current_qd};
   (*arrays[which])[i]=bad; Rejected(Config(),s,ViolationCode::INVALID_INPUT);
  }
}
TEST(SafetyShieldProperty, BoundsVelocityAccelerationAndDeterminism10k) {
 auto c=Config(); SafetyShield shield(c); uint32_t seed=42;
 for(int n=0;n<10000;n++) {
  auto s=Input(); for(int i=0;i<c.num_joints;i++) {
   seed=1664525u*seed+1013904223u;
   s.target_q[i]=(static_cast<double>(seed)/UINT32_MAX-0.5)*20;
  }
  auto v=shield.Verify(s); auto again=shield.Verify(s);
  ASSERT_NE(v.verdict,Verdict::REJECT);
  EXPECT_EQ(v.verdict,again.verdict); EXPECT_EQ(v.clamped_q,again.clamped_q);
  for(int i=0;i<c.num_joints;i++) {
   EXPECT_GE(v.clamped_q[i],c.q_min[i]); EXPECT_LE(v.clamped_q[i],c.q_max[i]);
   EXPECT_LE(std::abs(v.clamped_qd[i]),c.qd_max[i]+1e-12);
   EXPECT_LE(std::abs(v.clamped_qd[i]-s.current_qd[i])/0.001,c.qdd_max[i]+1e-9);
  }
 }
}
TEST(SafetyShieldFuzz, NoCrashNoThrow10kBitPatterns) {
 static_assert(noexcept(std::declval<const SafetyShield&>().Verify(std::declval<const SafetyInput&>())));
 SafetyShield shield(Config()); uint64_t bits=777;
 auto next=[&](){bits=bits*6364136223846793005ULL+1;return bits;};
 for(int n=0;n<10000;n++) {
  auto s=Input(); for(int i=0;i<MAX_JOINTS;i++) {
   auto b=next(); std::memcpy(&s.target_q[i],&b,sizeof b);
   b=next(); std::memcpy(&s.current_q[i],&b,sizeof b);
   b=next(); std::memcpy(&s.current_qd[i],&b,sizeof b);
  }
  s.timestamp_ns=next(); s.last_feedback_ns=next(); s.command_ts_ns=next();
  auto v=shield.Verify(s);
  EXPECT_TRUE(v.verdict==Verdict::ACCEPT||v.verdict==Verdict::CLAMP||v.verdict==Verdict::REJECT);
 }
}
TEST(SafetyShieldTiming, Under50usWorstCase) {
 auto c=Geometry(); c.check_singularity=true; SafetyShield shield(c); auto s=Input();
 std::vector<int64_t> samples; samples.reserve(100000); uint32_t rejected=0;
 for(int n=0;n<100000;n++) {
  const auto begin=std::chrono::steady_clock::now();
  auto v=shield.Verify(s);
  const auto end=std::chrono::steady_clock::now();
  rejected+=v.verdict==Verdict::REJECT?1u:0u;
  samples.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(end-begin).count());
 }
 ASSERT_EQ(rejected,100000u); std::sort(samples.begin(),samples.end());
 std::cout<<"SAFETY_NS p50="<<samples[50000]<<" p99="<<samples[99000]<<" p999="<<samples[99900]<<" max="<<samples.back()<<std::endl;
 EXPECT_LT(samples[50000],10000); EXPECT_LT(samples[99000],50000);
}

TEST(SafetyShield, FewUlpVelocityReconstructionIsBounded) {
 auto c=Config(); c.check_acceleration=false; auto s=Input();
 s.current_q[0]=0.007; s.target_q[0]=1;
 const auto v=Verify(c,s);
 ASSERT_EQ(v.verdict,Verdict::CLAMP);
 EXPECT_LE(v.clamped_qd[0],2);
 EXPECT_NEAR(v.clamped_qd[0],2,1e-13);
 EXPECT_NEAR((v.clamped_q[0]-s.current_q[0])/0.001,v.clamped_qd[0],1e-13);
}

TEST(SafetyShield, LargeVelocityReconstructionErrorFailsClosed) {
 auto c=Config(); c.q_min.fill(-2e16); c.q_max.fill(2e16);
 auto s=Input(); s.current_q[0]=s.target_q[0]=1e16; s.current_qd[0]=2;
 Rejected(c,s,ViolationCode::INVALID_INPUT);
}

TEST(SafetyShield, CoarsePositionQuantizationCannotHideVelocityError) {
 auto c=Config(); c.q_min.fill(-2e13); c.q_max.fill(2e13);
 auto s=Input(); s.current_q[0]=1e13; s.target_q[0]=1e13+1; s.current_qd[0]=2;
 Rejected(c,s,ViolationCode::INVALID_INPUT);
}
