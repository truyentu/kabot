#include <gtest/gtest.h>
#include <limits>
#include <cstring>
#include <cmath>
#include "robotcore/rt/RtCycle.hpp"
using namespace robotcore;
namespace {
safety::SafetyConfig config() {
 safety::SafetyConfig c; c.num_joints=11; c.q_min.fill(-3); c.q_max.fill(3);
 c.qd_max.fill(2); c.qdd_max.fill(10); return c;
}
RtCommandV1 command() {
 RtCommandV1 c{}; c.header={RT_MAGIC_V1,1,sizeof(c),0}; c.seq=1;
 c.ts_ns=1000000000; c.opcode=RT_OP_SETPOINT; c.override_pct=1; return c;
}
RtFeedbackV1 feedback() {
 RtFeedbackV1 f{}; f.header={RT_MAGIC_V1,1,sizeof(f),0}; f.ts_ns=1000000000;
 f.status_flags=RT_STATUS_IDLE; f.safety.verdict=RT_VERDICT_ACCEPT; return f;
}
}
TEST(RtCycle, EveryPublishedMotionPassesShield) {
 rt::RtCycle cycle(config()); auto cmd=command(); cmd.q[0]=0.5;
 auto r=cycle.Prepare(cmd,feedback(),cmd.ts_ns);
 ASSERT_TRUE(r.publish); EXPECT_EQ(r.safety.verdict,RT_VERDICT_CLAMP);
 EXPECT_NEAR(r.command.q[0],0.00001,1e-12);
 EXPECT_NEAR(r.command.qd[0],0.01,1e-12);
}
TEST(RtCycle, EstopProducesHoldAndStaleFeedbackPublishesNothing) {
 auto cmd=command(); auto fb=feedback(); fb.status_flags=RT_STATUS_ESTOP;
 rt::RtCycle cycle(config()); auto r=cycle.Prepare(cmd,fb,cmd.ts_ns);
 ASSERT_TRUE(r.publish); EXPECT_EQ(r.command.opcode,RT_OP_HOLD);
 EXPECT_EQ(r.safety.violation_code,RT_V_ESTOP);
 fb=feedback(); fb.ts_ns-=5000001;
 r=cycle.Prepare(cmd,fb,cmd.ts_ns); EXPECT_FALSE(r.publish);
 EXPECT_EQ(r.safety.violation_code,RT_V_STALE_FEEDBACK);
}
TEST(RtCycle, WrongHeadersInvalidPayloadAndSeamFailClosed) {
 auto cmd=command(); rt::RtCycle cycle(config()); auto fb=feedback();
 cmd.header.abi_version=2;
 auto r=cycle.Prepare(cmd,fb,1000000000); EXPECT_EQ(r.safety.violation_code,RT_V_INVALID_ABI);
 cmd=command(); fb.header.struct_size=0; EXPECT_FALSE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
 fb=feedback(); cmd.q[0]=std::numeric_limits<double>::quiet_NaN();
 r=cycle.Prepare(cmd,fb,cmd.ts_ns); EXPECT_EQ(r.command.opcode,RT_OP_HOLD);
 cmd=command(); cmd.seam_offset_enabled=1;
 EXPECT_EQ(cycle.Prepare(cmd,fb,cmd.ts_ns).safety.violation_code,RT_V_INVALID_INPUT);
 cmd=command(); cmd.opcode=999;
 EXPECT_EQ(cycle.Prepare(cmd,fb,cmd.ts_ns).safety.violation_code,RT_V_INVALID_INPUT);
 cmd=command(); cmd.override_pct=-1;
 EXPECT_EQ(cycle.Prepare(cmd,fb,cmd.ts_ns).safety.violation_code,RT_V_INVALID_INPUT);
}
TEST(RtCycle, InvalidAbiFuzz10kAlwaysHoldsWithDiagnostic) {
 rt::RtCycle cycle(config()); uint32_t seed=3;
 for(int n=0;n<10000;n++) {
  seed=seed*1664525u+1013904223u; auto cmd=command();
  cmd.header.magic=seed^RT_MAGIC_V1; if(cmd.header.magic==RT_MAGIC_V1) cmd.header.magic++;
  auto r=cycle.Prepare(cmd,feedback(),cmd.ts_ns);
  ASSERT_TRUE(r.publish); EXPECT_EQ(r.command.opcode,RT_OP_HOLD);
  EXPECT_EQ(r.safety.violation_code,RT_V_INVALID_ABI);
 }
}
TEST(RtCycle, UnknownHardwareSafetyNeverPermitsMotion) {
 rt::RtCycle cycle(config()); auto fb=feedback(); fb.safety.verdict=RT_VERDICT_UNKNOWN;
 auto cmd=command(); auto r=cycle.Prepare(cmd,fb,cmd.ts_ns);
 EXPECT_EQ(r.safety.verdict,RT_VERDICT_REJECT); EXPECT_EQ(r.command.opcode,RT_OP_HOLD);
}
TEST(RtCycle, ReplayedFeedbackCannotRefreshTimestampOrClearEstop) {
 rt::RtCycle cycle(config()); auto fb=feedback(); fb.seq=10; fb.status_flags=RT_STATUS_ESTOP;
 auto cmd=command(); EXPECT_EQ(cycle.Prepare(cmd,fb,cmd.ts_ns).safety.violation_code,RT_V_ESTOP);
 fb.status_flags=RT_STATUS_IDLE;
 EXPECT_EQ(cycle.Prepare(cmd,fb,cmd.ts_ns).safety.violation_code,RT_V_ESTOP);
 fb.ts_ns+=1000000; cmd.ts_ns=fb.ts_ns;
 EXPECT_FALSE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
 fb.seq=9; EXPECT_FALSE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
}

TEST(RtCycle, HoldUsesAccelerationLimitedSetpointWhileMoving) {
 rt::RtCycle cycle(config()); auto cmd=command(); auto fb=feedback();
 cmd.opcode=RT_OP_HOLD; fb.qd[0]=1;
 const auto r=cycle.Prepare(cmd,fb,cmd.ts_ns);
 ASSERT_TRUE(r.publish); ASSERT_EQ(r.safety.verdict,RT_VERDICT_CLAMP);
 EXPECT_EQ(r.command.opcode,RT_OP_SETPOINT);
 EXPECT_NEAR(r.command.q[0],0.00099,1e-15);
 EXPECT_NEAR(r.command.qd[0],0.99,1e-14);
 EXPECT_LE(std::abs(r.command.qd[0]-fb.qd[0])/0.001,10+1e-10);
}

TEST(RtCycle, ReplayAndBackwardSequenceNeverPublishOrRefreshWatchdog) {
 rt::RtCycle cycle(config()); auto cmd=command(); auto fb=feedback(); cmd.seq=10;
 ASSERT_TRUE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
 for(uint32_t seq:{10u,9u,UINT32_C(0x8000000a)}) {
  cmd.seq=seq; cmd.ts_ns+=100000; fb.seq++; fb.ts_ns=cmd.ts_ns;
  const auto r=cycle.Prepare(cmd,fb,cmd.ts_ns);
  EXPECT_FALSE(r.publish); EXPECT_EQ(r.safety.verdict,RT_VERDICT_REJECT);
  EXPECT_EQ(r.safety.violation_code,RT_V_STALE_COMMAND);
 }
 cmd.seq=11; cmd.ts_ns+=100000; fb.seq++; fb.ts_ns=cmd.ts_ns;
 EXPECT_TRUE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
}

TEST(RtCycle, ForwardWrapWorksAndReverseWrapIsRejected) {
 rt::RtCycle cycle(config()); auto cmd=command(); auto fb=feedback(); cmd.seq=UINT32_MAX;
 ASSERT_TRUE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
 cmd.seq=0; cmd.ts_ns+=1000000; fb.seq++; fb.ts_ns=cmd.ts_ns;
 ASSERT_TRUE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
 cmd.seq=UINT32_MAX; cmd.ts_ns+=1000000; fb.seq++; fb.ts_ns=cmd.ts_ns;
 EXPECT_FALSE(cycle.Prepare(cmd,fb,cmd.ts_ns).publish);
}

TEST(RtCycle, StaleAndFutureCommandsNeverAcquireFreshPublicationTimestamp) {
 for(bool future:{false,true}) {
  rt::RtCycle cycle(config()); auto cmd=command(); auto fb=feedback();
  const uint64_t now=cmd.ts_ns;
  cmd.ts_ns=future?now+1:now-config().stale_command_ns-1;
  const auto r=cycle.Prepare(cmd,fb,now);
  EXPECT_FALSE(r.publish); EXPECT_EQ(r.safety.violation_code,RT_V_STALE_COMMAND);
 }
}

TEST(RtCycle, FreshCommandIsStampedWithCoreCycleTime) {
 rt::RtCycle cycle(config()); auto cmd=command(); auto fb=feedback();
 const auto r=cycle.Prepare(cmd,fb,cmd.ts_ns+100000);
 ASSERT_TRUE(r.publish); EXPECT_EQ(r.command.ts_ns,cmd.ts_ns+100000);
 EXPECT_EQ(r.command.seq,cmd.seq);
}
