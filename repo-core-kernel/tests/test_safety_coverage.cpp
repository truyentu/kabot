#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>
#include "robotcore/safety/SafetyShield.hpp"

using namespace robotcore::safety;
namespace {
constexpr double PI=3.14159265358979323846;
SafetyConfig config() {
 SafetyConfig c; c.num_joints=6; c.q_min.fill(-3); c.q_max.fill(3);
 c.qd_max.fill(2); c.qdd_max.fill(10); return c;
}
SafetyInput input() {
 SafetyInput s; s.estop_active=false; s.timestamp_ns=1000000000;
 s.last_feedback_ns=s.command_ts_ns=s.timestamp_ns; return s;
}
SafetyConfig geometry() {
 auto c=config(); c.kinematics_configured=true;
 // Synthetic standard-DH fixture, not a production robot package.
 const double a[]={0,300,250,0,0,0},alpha[]={PI/2,0,PI/2,-PI/2,PI/2,0};
 const double d[]={300,0,0,250,0,100};
 for(int i=0;i<6;++i) c.dh[i]={a[i],alpha[i],d[i],0,1};
 c.check_cartesian=c.check_singularity=c.check_process=true;
 c.workspace_x_min=c.workspace_y_min=c.workspace_z_min=-2000;
 c.workspace_x_max=c.workspace_y_max=c.workspace_z_max=2000;
 c.jacobian_linear_scale_mm=500; c.sigma_min_threshold=0.001;
 c.torch_angle_max_deg=180; c.travel_speed_max_mm_s=10000; c.wire_feed_max_mm_min=1000;
 return c;
}
SafetyInput pose() {
 auto s=input(); const double q[]={0.3,-0.7,0.8,0.4,0.6,-0.2};
 for(int i=0;i<6;++i) s.current_q[i]=s.target_q[i]=q[i];
 return s;
}
void reject(const SafetyConfig& c,const SafetyInput& s,ViolationCode code) {
 const auto r=SafetyShield(c).Verify(s);
 EXPECT_EQ(r.verdict,Verdict::REJECT); EXPECT_EQ(r.primary_violation,code);
 for(int i=0;i<MAX_JOINTS;++i) { EXPECT_EQ(r.clamped_q[i],0); EXPECT_EQ(r.clamped_qd[i],0); }
}
}

TEST(SafetyCoverage, EveryToStringCaseAndUnknownValue) {
 const std::pair<Verdict,const char*> verdicts[]={
  {Verdict::ACCEPT,"ACCEPT"},{Verdict::CLAMP,"CLAMP"},{Verdict::REJECT,"REJECT"},
  {static_cast<Verdict>(255),"UNKNOWN"}};
 for(const auto& item:verdicts) EXPECT_STREQ(ToString(item.first),item.second);
 const std::pair<ViolationCode,const char*> codes[]={
  {ViolationCode::NONE,"NONE"},{ViolationCode::JOINT_POS_LIMIT,"JOINT_POS_LIMIT"},
  {ViolationCode::JOINT_VEL_LIMIT,"JOINT_VEL_LIMIT"},{ViolationCode::JOINT_ACC_LIMIT,"JOINT_ACC_LIMIT"},
  {ViolationCode::CARTESIAN_LIMIT,"CARTESIAN_LIMIT"},{ViolationCode::SINGULARITY,"SINGULARITY"},
  {ViolationCode::STALE_FEEDBACK,"STALE_FEEDBACK"},{ViolationCode::SERVO_FAULT,"SERVO_FAULT"},
  {ViolationCode::E_STOP,"E_STOP"},{ViolationCode::PROCESS_LIMIT,"PROCESS_LIMIT"},
  {ViolationCode::COLLISION,"COLLISION"},{ViolationCode::INVALID_INPUT,"INVALID_INPUT"},
  {ViolationCode::INVALID_CONFIG,"INVALID_CONFIG"},{ViolationCode::STALE_COMMAND,"STALE_COMMAND"},
  {ViolationCode::INVALID_ABI,"INVALID_ABI"},{static_cast<ViolationCode>(65535),"UNKNOWN"}};
 for(const auto& item:codes) EXPECT_STREQ(ToString(item.first),item.second);
}

TEST(SafetyCoverage, ScalarConfigValidationAndInclusiveBoundaries) {
 for(int kind=0;kind<7;++kind) {
  SCOPED_TRACE(kind); auto c=config();
  switch(kind) {
   case 0:c.num_joints=-1;break; case 1:c.num_joints=12;break;
   case 2:c.cycle_ns=0;break; case 3:c.cycle_ns=1000000001;break;
   case 4:c.stale_command_ns=0;break; case 5:c.stale_feedback_ns=0;break;
   default:c.strictness=static_cast<Strictness>(3);break;
  }
  reject(c,input(),ViolationCode::INVALID_CONFIG);
 }
 auto c=config(); c.cycle_ns=1000000000;
 EXPECT_EQ(SafetyShield(c).Verify(input()).verdict,Verdict::ACCEPT);
 c.cycle_ns=1; c.q_min.fill(0); c.q_max.fill(0);
 EXPECT_EQ(SafetyShield(c).Verify(input()).verdict,Verdict::ACCEPT);
 auto s=input(); s.command_ts_ns-=c.stale_command_ns; s.last_feedback_ns-=c.stale_feedback_ns;
 EXPECT_EQ(SafetyShield(c).Verify(s).verdict,Verdict::ACCEPT);
}

TEST(SafetyCoverage, EveryActiveJointConfigFieldRejectsNonfinite) {
 for(int joint:{0,5}) for(int field=0;field<4;++field)
  for(double bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
   SCOPED_TRACE(joint);
   SCOPED_TRACE(field); auto c=config();
   std::array<double,MAX_JOINTS>* fields[]={&c.q_min,&c.q_max,&c.qd_max,&c.qdd_max};
   (*fields[field])[joint]=bad; reject(c,input(),ViolationCode::INVALID_CONFIG);
  }
 for(int field=0;field<3;++field) {
  auto c=config();
  if(field==0)c.q_min[5]=4; else if(field==1)c.qd_max[5]=-1; else c.qdd_max[5]=0;
  reject(c,input(),ViolationCode::INVALID_CONFIG);
 }
}

TEST(SafetyCoverage, EveryDhAndTcpFieldIsValidated) {
 for(int joint=0;joint<6;++joint) for(int field=0;field<5;++field) {
  SCOPED_TRACE(joint);
  SCOPED_TRACE(field); auto c=geometry(); auto& d=c.dh[joint];
  double* fields[]={&d.a_mm,&d.alpha_rad,&d.d_mm,&d.theta_offset_rad,&d.sign};
  *fields[field]=std::numeric_limits<double>::quiet_NaN();
  reject(c,pose(),ViolationCode::INVALID_CONFIG);
 }
 for(int axis=0;axis<3;++axis) for(bool rotation:{false,true}) {
  auto c=geometry(); (rotation?c.tcp_rpy_rad:c.tcp_xyz_mm)[axis]=std::numeric_limits<double>::infinity();
  reject(c,pose(),ViolationCode::INVALID_CONFIG);
 }
 auto c=geometry(); c.dh[0].sign=0; reject(c,pose(),ViolationCode::INVALID_CONFIG);
 c=geometry(); c.dh[0].sign=-1; c.tcp_xyz_mm={1,2,3}; c.tcp_rpy_rad={0.1,0.2,0.3};
 EXPECT_NE(SafetyShield(c).Verify(pose()).verdict,Verdict::REJECT);
}

TEST(SafetyCoverage, WorkspaceConfigAndAllCartesianFaces) {
 for(int axis=0;axis<3;++axis) for(int kind=0;kind<3;++kind) {
  auto c=geometry(); double* lo[]={&c.workspace_x_min,&c.workspace_y_min,&c.workspace_z_min};
  double* hi[]={&c.workspace_x_max,&c.workspace_y_max,&c.workspace_z_max};
  if(kind==0)*lo[axis]=std::numeric_limits<double>::quiet_NaN();
  else if(kind==1)*hi[axis]=std::numeric_limits<double>::infinity(); else *lo[axis]=3000;
  reject(c,pose(),ViolationCode::INVALID_CONFIG);
 }
 for(int axis=0;axis<3;++axis) for(bool lower:{false,true}) {
  auto c=geometry(); double* lo[]={&c.workspace_x_min,&c.workspace_y_min,&c.workspace_z_min};
  double* hi[]={&c.workspace_x_max,&c.workspace_y_max,&c.workspace_z_max};
  if(lower)*lo[axis]=1900; else *hi[axis]=-1900;
  reject(c,pose(),ViolationCode::CARTESIAN_LIMIT);
 }
}

TEST(SafetyCoverage, SingularityConfigAndNonsingularJacobian) {
 for(int field=0;field<2;++field) for(double bad:{0.0,std::numeric_limits<double>::quiet_NaN()}) {
  auto c=geometry(); (field==0?c.sigma_min_threshold:c.jacobian_linear_scale_mm)=bad;
  reject(c,pose(),ViolationCode::INVALID_CONFIG);
 }
 // Independent reference SVD: sigma_min = 0.003694884043324296.
 auto c=geometry(); c.sigma_min_threshold=0.003;
 EXPECT_EQ(SafetyShield(c).Verify(pose()).verdict,Verdict::ACCEPT);
 c.sigma_min_threshold=0.004; reject(c,pose(),ViolationCode::SINGULARITY);
 c.check_cartesian=c.check_process=false; c.sigma_min_threshold=0.003;
 EXPECT_EQ(SafetyShield(c).Verify(pose()).verdict,Verdict::ACCEPT);
}

TEST(SafetyCoverage, ProcessConfigAndTrustedWireInput) {
 for(int field=0;field<3;++field) for(double bad:{-1.0,std::numeric_limits<double>::quiet_NaN()}) {
  auto c=geometry(); double* fields[]={&c.torch_angle_max_deg,&c.travel_speed_max_mm_s,&c.wire_feed_max_mm_min};
  *fields[field]=bad; reject(c,pose(),ViolationCode::INVALID_CONFIG);
 }
 auto c=geometry(); c.torch_angle_max_deg=181; reject(c,pose(),ViolationCode::INVALID_CONFIG);
 for(int field=0;field<2;++field) {
  c=geometry(); (field==0?c.travel_speed_max_mm_s:c.wire_feed_max_mm_min)=0;
  reject(c,pose(),ViolationCode::INVALID_CONFIG);
 }
 for(int kind=0;kind<3;++kind) {
  c=geometry(); c.work_normal=kind==0?std::array<double,3>{0,0,0}:
   kind==1?std::array<double,3>{std::numeric_limits<double>::infinity(),0,1}:
           std::array<double,3>{std::numeric_limits<double>::max(),0,1};
  reject(c,pose(),ViolationCode::INVALID_CONFIG);
 }
 c=geometry(); c.check_cartesian=c.check_singularity=false;
 auto s=pose(); s.wire_feed_mm_min=1000;
 EXPECT_EQ(SafetyShield(c).Verify(s).verdict,Verdict::ACCEPT);
 for(double bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
  s.wire_feed_mm_min=bad; reject(c,s,ViolationCode::INVALID_INPUT);
 }
 c=geometry(); c.check_cartesian=c.check_singularity=c.check_process=false; c.kinematics_configured=false;
 EXPECT_EQ(SafetyShield(c).Verify(pose()).verdict,Verdict::ACCEPT);
}

TEST(SafetyCoverage, FiniteInputsThatOverflowFailClosed) {
 const double maximum=std::numeric_limits<double>::max();
 auto c=config(); auto s=input(); c.q_min.fill(-maximum); c.q_max.fill(maximum);
 s.target_q[0]=maximum; reject(c,s,ViolationCode::INVALID_INPUT);
 c=config(); c.cycle_ns=1000000000; c.qdd_max.fill(maximum); c.qd_max.fill(maximum);
 s=input(); s.current_qd[0]=maximum; reject(c,s,ViolationCode::INVALID_INPUT);
 c=geometry(); c.dh[0].a_mm=c.dh[1].a_mm=maximum;
 reject(c,input(),ViolationCode::INVALID_INPUT);
 c=geometry(); c.q_max[0]=maximum; c.dh[0].theta_offset_rad=maximum;
 s=input(); s.current_q[0]=s.target_q[0]=maximum; reject(c,s,ViolationCode::INVALID_INPUT);
 c=geometry(); c.jacobian_linear_scale_mm=std::numeric_limits<double>::denorm_min();
 reject(c,pose(),ViolationCode::INVALID_INPUT);
 // Target FK remains finite, but the measured pose overflows theta + offset.
 c=geometry(); c.check_cartesian=c.check_singularity=false;
 c.check_velocity=c.check_acceleration=false; c.cycle_ns=1000000000;
 c.q_min.fill(-maximum); c.q_max.fill(maximum); c.dh[0].theta_offset_rad=maximum;
 s=input(); s.current_q[0]=maximum; reject(c,s,ViolationCode::INVALID_INPUT);
 // Finite TCP coordinates can still overflow the travel-speed norm.
 c=geometry(); c.check_cartesian=c.check_singularity=false;
 c.check_velocity=c.check_acceleration=false; c.dh[0].a_mm=1e200;
 s=input(); s.target_q[0]=0.001; reject(c,s,ViolationCode::PROCESS_LIMIT);
}

TEST(SafetyCoverage, TinyResidualVelocityAtEndOfDecelerationIsRepresentable) {
 auto s=input(); s.current_q[0]=1.1980000000008768; s.target_q[0]=1;
 s.current_qd[0]=0.010000000009012808;
 const auto r=SafetyShield(config()).Verify(s);
 ASSERT_EQ(r.verdict,Verdict::CLAMP);
 EXPECT_LE(std::abs(r.clamped_qd[0]-s.current_qd[0])/0.001,10+1e-10);
 EXPECT_NEAR((r.clamped_q[0]-s.current_q[0])/0.001,r.clamped_qd[0],1e-12);
}

TEST(SafetyShieldTiming, NonsingularGeometryAndProcessUnder50us) {
 SafetyShield shield(geometry()); auto s=pose();
 std::vector<int64_t> samples; samples.reserve(100000); uint32_t accepted=0;
 for(int n=0;n<100000;++n) {
  s=pose(); const double shift=static_cast<double>(n%16)*0.001;
  for(int i=0;i<6;++i) s.current_q[i]=s.target_q[i]=s.current_q[i]+shift;
  const auto begin=std::chrono::steady_clock::now(); const auto r=shield.Verify(s);
  const auto end=std::chrono::steady_clock::now();
  accepted+=r.verdict==Verdict::ACCEPT?1u:0u;
  samples.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(end-begin).count());
 }
 ASSERT_EQ(accepted,100000u); std::sort(samples.begin(),samples.end());
 std::cout<<"NONSINGULAR_SAFETY_NS p50="<<samples[50000]<<" p99="<<samples[99000]
          <<" p999="<<samples[99900]<<" max="<<samples.back()<<std::endl;
 EXPECT_LT(samples[50000],10000); EXPECT_LT(samples[99000],50000);
}
