#include <gtest/gtest.h>
#include <iomanip>
#include "robotcore/rt/RtCycle.hpp"
#include "simulator/SimulatedDrive.hpp"
TEST(SimulatedLoop, ThousandCyclesThroughShieldAndHardwareModel) {
 robotcore::safety::SafetyConfig c; c.num_joints=11;
 c.q_min.fill(-3); c.q_max.fill(3); c.qd_max.fill(2); c.qdd_max.fill(10);
 simulator::Limits limits; limits.joints=11; limits.minimum=c.q_min;
 limits.maximum=c.q_max; limits.max_velocity=c.qd_max;
 simulator::SimulatedDrive drive(limits); robotcore::rt::RtCycle cycle(c);
 uint64_t now=1000000000; auto fb=drive.Step(nullptr,now);
 for(uint32_t n=1;n<=1000;++n) {
  now+=1000000; RtCommandV1 cmd{}; cmd.header={RT_MAGIC_V1,1,sizeof(cmd),0};
  cmd.seq=n; cmd.ts_ns=now; cmd.opcode=RT_OP_SETPOINT; cmd.override_pct=1;
  // Adversarial jump; the shield must reduce it before the hardware sees it.
  cmd.q[0]=1; const auto r=cycle.Prepare(cmd,fb,now);
  ASSERT_TRUE(r.publish); ASSERT_NE(r.safety.verdict,RT_VERDICT_REJECT)
   << "cycle=" << n << " violation=" << r.safety.violation_code
   << " q=" << std::setprecision(17) << fb.q[0] << " qd=" << fb.qd[0];
  const double previous=fb.q[0];
  fb=drive.Step(&r.command,now);
  ASSERT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT) << "cycle=" << n << " violation=" << fb.safety.violation_code
   << " previous=" << std::setprecision(17) << previous << " target=" << r.command.q[0] << " qd=" << r.command.qd[0];
  ASSERT_EQ(fb.last_cmd_seq,n);
  EXPECT_LE(std::abs(fb.qd[0]),2+1e-9); EXPECT_GE(fb.q[0],-3); EXPECT_LE(fb.q[0],3);
 }
}

TEST(SimulatedLoop, HoldDeceleratesThroughDriveWithoutInstantVelocityReset) {
 robotcore::safety::SafetyConfig c; c.num_joints=11;
 c.q_min.fill(-3); c.q_max.fill(3); c.qd_max.fill(2); c.qdd_max.fill(10);
 simulator::Limits limits; limits.joints=11; limits.minimum=c.q_min;
 limits.maximum=c.q_max; limits.max_velocity=c.qd_max;
 simulator::SimulatedDrive drive(limits); robotcore::rt::RtCycle cycle(c);
 uint64_t now=1000000000; RtCommandV1 moving{};
 moving.header={RT_MAGIC_V1,1,sizeof(moving),0}; moving.seq=1; moving.ts_ns=now;
 moving.override_pct=1; moving.opcode=RT_OP_SETPOINT; moving.q[0]=0.001; moving.qd[0]=1;
 auto fb=drive.Step(&moving,now); ASSERT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT);
 for(uint32_t n=2;n<=102;++n) {
  now+=1000000; RtCommandV1 stop{}; stop.header=moving.header;
  stop.seq=n; stop.ts_ns=now; stop.opcode=RT_OP_HOLD; stop.override_pct=1;
  const auto r=cycle.Prepare(stop,fb,now);
  ASSERT_TRUE(r.publish); ASSERT_NE(r.safety.verdict,RT_VERDICT_REJECT) << "cycle=" << n;
  EXPECT_EQ(r.command.opcode,RT_OP_SETPOINT);
  const double previousQ=fb.q[0],previousVelocity=fb.qd[0];
  fb=drive.Step(&r.command,now);
  ASSERT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT);
  if(n==2) EXPECT_NEAR(fb.qd[0],0.99,1e-14);
  EXPECT_GE(fb.qd[0],0); EXPECT_LE(fb.qd[0],previousVelocity);
  EXPECT_LE(std::abs(fb.qd[0]-previousVelocity)/0.001,10+1e-10);
  EXPECT_NEAR((fb.q[0]-previousQ)/0.001,fb.qd[0],1e-12);
 }
 EXPECT_NEAR(fb.qd[0],0,1e-12);
}
