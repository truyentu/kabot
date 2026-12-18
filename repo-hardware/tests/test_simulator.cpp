#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>
#include "simulator/SimulatedDrive.hpp"
namespace {
simulator::Limits limits() {
 simulator::Limits l; l.joints=11; l.minimum.fill(-3); l.maximum.fill(3);
 l.max_velocity.fill(2); return l;
}
RtCommandV1 cmd() {
 RtCommandV1 c{}; c.header={RT_MAGIC_V1,1,sizeof(c),0}; c.seq=1;
 c.ts_ns=1000000000; c.opcode=RT_OP_SETPOINT; c.override_pct=1;
 c.q[0]=0.001; c.qd[0]=1; return c;
}
}
TEST(Simulator, SetpointRoundTripAndHold) {
 simulator::SimulatedDrive d(limits()); auto c=cmd(); auto fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.last_cmd_seq,1u); EXPECT_NEAR(fb.q[0],0.001,1e-12);
 c.seq++; c.ts_ns+=1000000; c.opcode=RT_OP_HOLD; c.q[0]=2;
 fb=d.Step(&c,c.ts_ns); EXPECT_NEAR(fb.q[0],0.001,1e-12); EXPECT_NEAR(fb.qd[0],0,1e-12);
}
TEST(Simulator, TimeoutHoldsAndThreeFailuresLatchFault) {
 simulator::SimulatedDrive d(limits()); auto c=cmd(); d.Step(&c,c.ts_ns);
 auto fb=d.Step(nullptr,c.ts_ns+2000001);
 EXPECT_EQ(fb.safety.violation_code,RT_V_STALE_COMMAND); EXPECT_NE(fb.status_flags&RT_STATUS_SAFETY_HOLD,0u);
 d.Step(nullptr,c.ts_ns+3000001); fb=d.Step(nullptr,c.ts_ns+4000001);
 EXPECT_NE(fb.status_flags&RT_STATUS_FAULT,0u);
 c.seq++; c.ts_ns+=5000000; fb=d.Step(&c,c.ts_ns);
 EXPECT_NE(fb.status_flags&RT_STATUS_FAULT,0u); EXPECT_NEAR(fb.q[0],0.001,1e-12);
}
TEST(Simulator, ReplayDoesNotRefreshWatchdogAndWrapWorks) {
 simulator::SimulatedDrive d(limits()); auto c=cmd(); c.seq=UINT32_MAX; d.Step(&c,c.ts_ns);
 c.seq=0; c.ts_ns+=1000000; EXPECT_EQ(d.Step(&c,c.ts_ns).last_cmd_seq,0u);
 c.ts_ns+=3000000; auto fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.violation_code,RT_V_STALE_COMMAND);
}
TEST(Simulator, RejectsBadHeaderNaNOutOfBoundsAndExcessVelocity) {
 for(int kind=0;kind<5;kind++) {
  simulator::SimulatedDrive d(limits()); auto c=cmd();
  if(kind==0)c.header.abi_version=2;
  if(kind==1)c.q[0]=std::numeric_limits<double>::quiet_NaN();
  if(kind==2)c.q[0]=4;
  if(kind==3)c.q[0]=0.1;
  if(kind==4)c.seam_offset_enabled=1;
  auto fb=d.Step(&c,c.ts_ns); EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
  EXPECT_NEAR(fb.q[0],0,1e-12); EXPECT_EQ(fb.last_cmd_seq,0u);
 }
}
TEST(Simulator, InvalidPayloadFuzz10k) {
 simulator::SimulatedDrive d(limits()); uint32_t x=1;
 for(int i=0;i<10000;i++) { auto c=cmd(); x=x*1664525u+1013904223u;
  c.header.struct_size=x|1u; auto fb=d.Step(&c,c.ts_ns);
  EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT); EXPECT_NEAR(fb.q[0],0,1e-12);
 }
}

TEST(Simulator, E3UnitInitialPosePositiveRangeAndInactiveSlots) {
 simulator::Limits l{}; l.joints=6;
 for(int i=0;i<6;++i) { l.minimum[i]=-3.0; l.maximum[i]=3.0; l.max_velocity[i]=2.5; }
 // Axis 1 has strictly positive range [0.2, 2.0] not containing 0.0; axis 4 has non-singular home 0.5 rad.
 l.minimum[1]=0.20; l.maximum[1]=2.00; l.initial_q[1]=0.40; l.initial_q[4]=0.50;
 simulator::SimulatedDrive d(l);
 EXPECT_FALSE(d.IsFaultLatched());
 EXPECT_NEAR(d.LastFeedback().q[1],0.40,1e-12);
 EXPECT_NEAR(d.LastFeedback().q[4],0.50,1e-12);

 RtCommandV1 c{}; c.header={RT_MAGIC_V1,1,sizeof(c),0}; c.seq=1;
 c.ts_ns=1000000000ULL; c.opcode=RT_OP_SETPOINT; c.override_pct=1.0f;
 for(int i=0;i<6;++i) c.q[i]=l.initial_q[i];
 c.q[1]=0.401; c.qd[1]=1.0;
 auto fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT);
 EXPECT_NEAR(fb.q[1],0.401,1e-12);

 // Non-zero inactive joint slot (index 6 when joints == 6) must fail closed with RT_V_INVALID_INPUT.
 c.seq=2; c.ts_ns+=1000000ULL; c.q[6]=0.01;
 fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
 EXPECT_EQ(fb.safety.violation_code,RT_V_INVALID_INPUT);
 EXPECT_EQ(fb.q[6],0.0);
 c.q[6]=0.0; c.qd[6]=0.01;
 fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
 EXPECT_EQ(fb.safety.violation_code,RT_V_INVALID_INPUT);
 EXPECT_EQ(fb.qd[6],0.0);
 // Bad ABI header + non-zero inactive slot must preserve RT_V_INVALID_ABI precedence.
 c.header.abi_version=99;
 fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
 EXPECT_EQ(fb.safety.violation_code,RT_V_INVALID_ABI);

 // Invalid config cases: initial_q out of bounds, NaN initial_q, non-zero inactive initial_q, cycle_ns > 1e9.
 for(int bad=0;bad<4;++bad) {
  simulator::Limits bl=l;
  if(bad==0) bl.initial_q[1]=0.10;
  if(bad==1) bl.initial_q[0]=std::numeric_limits<double>::quiet_NaN();
  if(bad==2) bl.initial_q[6]=0.05;
  if(bad==3) bl.cycle_ns=2000000000ULL;
  simulator::SimulatedDrive bd(bl);
  EXPECT_TRUE(bd.IsFaultLatched());
  EXPECT_FALSE(bd.ResetFaultWhenSafe());
  auto bfb=bd.Step(nullptr,1000000000ULL);
  EXPECT_EQ(bfb.safety.verdict,RT_VERDICT_REJECT);
  EXPECT_NE(bfb.status_flags&RT_STATUS_FAULT,0u);
 }
}

TEST(Simulator, E3UnitTrustedEstopFaultLatchAndReplaySafeReset) {
 simulator::SimulatedDrive d(limits());
 auto c=cmd(); c.seq=42;
 auto fb=d.Step(&c,c.ts_ns);
 ASSERT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT);
 EXPECT_EQ(fb.last_cmd_seq,42u);

 // Hardware E-stop blocks motion and zeroes qd; releasing E-stop holds stopped q without auto-moving.
 d.SetHardwareEstop(true);
 EXPECT_TRUE(d.IsEstopActive());
 c.seq=43; c.ts_ns+=1000000ULL; c.q[0]=0.002;
 fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
 EXPECT_EQ(fb.safety.violation_code,RT_V_ESTOP);
 EXPECT_NE(fb.status_flags&RT_STATUS_ESTOP,0u);
 EXPECT_NE(fb.status_flags&RT_STATUS_SAFETY_HOLD,0u);
 EXPECT_NEAR(fb.q[0],0.001,1e-12);
 EXPECT_EQ(fb.last_cmd_seq,42u);

 d.SetHardwareEstop(false);
 EXPECT_FALSE(d.IsEstopActive());
 // Even after 5 seconds paused in E-stop, unpolled step holds safely without spurious watchdog fault.
 fb=d.Step(nullptr,c.ts_ns+5000000000ULL);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT);
 EXPECT_FALSE(d.IsFaultLatched());
 EXPECT_NEAR(fb.q[0],0.001,1e-12);
 EXPECT_EQ(fb.qd[0],0.0);

 // Replaying pre-E-stop seq 42 must still be rejected!
 c.seq=42; c.ts_ns+=5001000000ULL; c.q[0]=0.0015;
 fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
 EXPECT_EQ(fb.safety.violation_code,RT_V_STALE_COMMAND);

 // Hardware servo fault latches even after hardware input clears; ResetFaultWhenSafe requires !estop && !hw_fault.
 d.SetHardwareFault(true);
 EXPECT_TRUE(d.IsFaultLatched());
 EXPECT_FALSE(d.ResetFaultWhenSafe());
 d.SetHardwareFault(false);
 EXPECT_TRUE(d.IsFaultLatched());
 fb=d.Step(nullptr,c.ts_ns+1000000ULL);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
 EXPECT_EQ(fb.safety.violation_code,RT_V_SERVO_FAULT);
 EXPECT_NE(fb.status_flags&RT_STATUS_FAULT,0u);

 d.SetHardwareEstop(true);
 fb=d.Step(nullptr,c.ts_ns+1500000ULL);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
 EXPECT_EQ(fb.safety.violation_code,RT_V_ESTOP);
 EXPECT_NE(fb.status_flags&RT_STATUS_ESTOP,0u);
 EXPECT_NE(fb.status_flags&RT_STATUS_FAULT,0u);
 EXPECT_FALSE(d.ResetFaultWhenSafe());
 d.SetHardwareEstop(false);
 EXPECT_TRUE(d.ResetFaultWhenSafe());
 EXPECT_FALSE(d.IsFaultLatched());

 // Fresh sequence 43 moves cleanly from held position 0.001 after safe reset and re-arms watchdog.
 c.seq=43; c.ts_ns+=2000000ULL; c.q[0]=0.002; c.qd[0]=1.0;
 fb=d.Step(&c,c.ts_ns);
 EXPECT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT);
 EXPECT_NEAR(fb.q[0],0.002,1e-12);
 EXPECT_EQ(fb.last_cmd_seq,43u);
 (void)d.Step(nullptr,c.ts_ns+2000001ULL);
 (void)d.Step(nullptr,c.ts_ns+3000001ULL);
 fb=d.Step(nullptr,c.ts_ns+4000001ULL);
 EXPECT_TRUE(d.IsFaultLatched());
 EXPECT_NE(fb.status_flags&RT_STATUS_FAULT,0u);
}

TEST(Simulator, E3Property10kBoundsNoMotionUnderEstopOrFault) {
 simulator::Limits l{}; l.joints=6;
 for(int i=0;i<6;++i) { l.minimum[i]=-2.0; l.maximum[i]=2.0; l.max_velocity[i]=1.5; l.initial_q[i]=0.1*i; }
 simulator::SimulatedDrive d(l);
 uint32_t rng=0xC0FFEE11u, seq=0;
 uint64_t now=1000000000ULL;
 for(int iter=0;iter<10000;++iter) {
  rng=rng*1664525u+1013904223u;
  now+=1000000ULL;
  if((rng&0x3Fu)==1u) d.SetHardwareEstop(!d.IsEstopActive());
  if((rng&0x7Fu)==2u) d.SetHardwareFault(true);
  if((rng&0x7Fu)==3u) { d.SetHardwareFault(false); if(!d.IsEstopActive()) (void)d.ResetFaultWhenSafe(); }
  std::array<double,RT_MAX_JOINTS> prev_q{};
  std::memcpy(prev_q.data(),d.LastFeedback().q,sizeof(prev_q));
  const bool blocked=d.IsEstopActive()||d.IsFaultLatched();
  RtCommandV1 c{}; c.header={RT_MAGIC_V1,1,sizeof(c),0}; c.seq=++seq; c.ts_ns=now;
  c.opcode=((rng&7u)==0u)?RT_OP_HOLD:RT_OP_SETPOINT; c.override_pct=1.0f;
  const double step=((static_cast<int>((rng>>8)&0xFFu)-128)/128.0)*0.002;
  for(int j=0;j<6;++j) { c.q[j]=prev_q[j]+step; c.qd[j]=step/0.001; }
  if((rng&0x1FFu)==7u) c.q[0]=std::numeric_limits<double>::quiet_NaN();
  const auto fb=d.Step(&c,now);
  for(int j=0;j<RT_MAX_JOINTS;++j) { EXPECT_TRUE(std::isfinite(fb.q[j])); EXPECT_TRUE(std::isfinite(fb.qd[j])); }
  for(int j=6;j<RT_MAX_JOINTS;++j) { EXPECT_EQ(fb.q[j],0.0); EXPECT_EQ(fb.qd[j],0.0); }
  if(blocked||!std::isfinite(c.q[0])) {
   EXPECT_EQ(fb.safety.verdict,RT_VERDICT_REJECT);
   for(int j=0;j<6;++j) { EXPECT_EQ(fb.q[j],prev_q[j]); EXPECT_EQ(fb.qd[j],0.0); }
  } else if(fb.safety.verdict==RT_VERDICT_ACCEPT) {
   for(int j=0;j<6;++j) {
    EXPECT_GE(fb.q[j],l.minimum[j]); EXPECT_LE(fb.q[j],l.maximum[j]);
    EXPECT_LE(std::abs(fb.qd[j]),l.max_velocity[j]+1e-12);
   }
  }
 }
}

TEST(Simulator, E3AdversarialBitFuzz10kAndStepTimingUnder50us) {
 simulator::SimulatedDrive d(limits());
 uint64_t s=0x9E3779B97F4A7C15ULL, now=2000000000ULL;
 for(int i=0;i<10000;++i) {
  std::array<uint64_t,sizeof(RtCommandV1)/sizeof(uint64_t)> words{};
  static_assert(sizeof(words)==sizeof(RtCommandV1));
  for(auto& w:words) { s^=s<<13; s^=s>>7; s^=s<<17; w=s; }
  RtCommandV1 raw{};
  std::memcpy(&raw,words.data(),sizeof(raw));
  if((i&1)==0) raw.header={RT_MAGIC_V1,1,sizeof(RtCommandV1),0};
  now+=500000ULL;
  const auto fb=d.Step(&raw,now);
  EXPECT_TRUE(fb.safety.verdict==RT_VERDICT_ACCEPT||fb.safety.verdict==RT_VERDICT_REJECT);
  for(int j=0;j<RT_MAX_JOINTS;++j) { EXPECT_TRUE(std::isfinite(fb.q[j])); EXPECT_TRUE(std::isfinite(fb.qd[j])); }
 }

 simulator::SimulatedDrive bench(limits());
 RtCommandV1 bc=cmd();
 constexpr std::size_t kIters=100000;
 std::vector<uint64_t> ns_samples(kIters);
 uint64_t t_ns=bc.ts_ns;
 for(std::size_t i=0;i<kIters;++i) {
  bc.seq=static_cast<uint32_t>(i+1); t_ns+=1000000ULL; bc.ts_ns=t_ns;
  bc.q[0]=0.0005*std::sin(static_cast<double>(i)*0.01); bc.qd[0]=0.0;
  const auto t0=std::chrono::steady_clock::now();
  const auto fb=bench.Step(&bc,t_ns);
  const auto t1=std::chrono::steady_clock::now();
  ASSERT_EQ(fb.safety.verdict,RT_VERDICT_ACCEPT);
  ns_samples[i]=static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1-t0).count());
 }
 std::sort(ns_samples.begin(),ns_samples.end());
 const uint64_t p50=ns_samples[kIters/2], p99=ns_samples[(kIters*99)/100];
 std::cout<<"[SIM_DRIVE_STEP_NS] p50="<<p50<<" p99="<<p99<<" max="<<ns_samples.back()<<"\n";
 EXPECT_LT(p50,10000ULL);
 EXPECT_LT(p99,50000ULL);
}
