#include "robotcore/rt/RtCycle.hpp"
#include "PosixChannel.hpp"
#include "LinuxRuntime.hpp"
#include "SimulationConfig.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
struct Sample { uint64_t jitter=0,work=0,safety=0,rtt=0; };
uint64_t percentile(std::vector<uint64_t> values,double quantile) {
 std::sort(values.begin(),values.end());
 if(values.empty()) return 0;
 return values[static_cast<std::size_t>(std::ceil(quantile*static_cast<double>(values.size())))-1];
}
void metrics(std::ostream& out,const char* label,const std::vector<uint64_t>& data) {
 out<<'"'<<label<<"\":{\"p50\":"<<percentile(data,0.50)<<",\"p99\":"<<percentile(data,0.99)
    <<",\"p999\":"<<percentile(data,0.999)<<",\"max\":"<<(data.empty()?0:*std::max_element(data.begin(),data.end()))<<'}';
}
}
int main(int argc,char** argv) {
 if(argc!=7) { std::cerr<<"usage: rt_benchmark CONFIG CYCLES OUTPUT PREFIX REQUIRE_RT CPU\n"; return 2; }
 try {
  const auto settings=simulator::LoadSettings(argv[1]);
  const uint32_t cycles=static_cast<uint32_t>(std::stoul(argv[2]));
  if(cycles<1000||cycles>10000000) throw std::runtime_error("cycles must be 1000..10000000 (target script uses >=60000)");
  const std::string output=argv[3],prefix=argv[4]; const bool requireRt=std::stoi(argv[5])!=0;
  const int cpu=std::stoi(argv[6]);
  simulator::PosixChannel<RtCommandV1> commands(prefix+"_cmd",true);
  simulator::PosixChannel<RtFeedbackV1> feedback(prefix+"_fb",true);
  robotcore::safety::SafetyConfig cfg;
  cfg.num_joints=settings.limits.joints; cfg.q_min=settings.limits.minimum; cfg.q_max=settings.limits.maximum;
  cfg.qd_max=settings.limits.max_velocity; cfg.qdd_max=settings.max_acceleration;
  cfg.cycle_ns=settings.limits.cycle_ns; cfg.stale_command_ns=cfg.stale_feedback_ns=settings.limits.timeout_ns;
  robotcore::rt::RtCycle cycle(cfg);
  std::vector<Sample> samples(cycles);
  std::vector<uint64_t> sendTimes(static_cast<std::size_t>(cycles)+2,0);
  RtFeedbackV1 fb{};
  std::cout<<"SHM_READY "<<prefix<<std::endl;
  const uint64_t startup=simulator::Now();
  while(!feedback.box().TryRead(fb)) {
   if(simulator::Now()-startup>5000000000ULL) throw std::runtime_error("simulator startup timeout");
   if(!simulator::SleepUntil(simulator::Now()+100000)) throw std::runtime_error("startup sleep failed");
  }
  uint64_t misses=0,drops=0,rejects=0,acks=0; uint32_t lastAck=0;
  uint32_t completed=0;
  // No allocation, I/O or exception can leave this runtime body. Startup errors
  // return a status and are reported only after the scheduling policy is restored.
  const auto measure=[&]() noexcept {
   const uint64_t refreshStart=simulator::Now();
   // mlockall may take longer than the feedback age limit. No command has been
   // published yet, so obtain a fresh frame before starting the drive watchdog.
   while(true) {
    const uint64_t now=simulator::Now();
    feedback.box().TryRead(fb);
    if(fb.ts_ns<=now&&now-fb.ts_ns<=settings.limits.timeout_ns) break;
    if(now-refreshStart>5000000000ULL) return false;
    if(!feedback.box().TryRead(fb)&&!simulator::SleepUntil(now+100000)) return false;
   }
   RtCommandV1 warm{}; warm.header={RT_MAGIC_V1,1,sizeof(warm),0}; warm.opcode=RT_OP_HOLD;
   warm.seq=1; warm.ts_ns=simulator::Now(); warm.override_pct=1;
   const auto prepared=cycle.Prepare(warm,fb,warm.ts_ns);
   if(!prepared.publish||prepared.safety.verdict==RT_VERDICT_REJECT||
      !commands.box().TryWrite(prepared.command)) return false;
   // Drain feedback until the warm command is acknowledged; otherwise a full
   // feedback mailbox can postpone command consumption beyond the watchdog.
   while(fb.last_cmd_seq!=warm.seq) {
    const uint64_t now=simulator::Now();
    if(now-warm.ts_ns>5000000000ULL) return false;
    feedback.box().TryRead(fb);
    if((fb.status_flags&(RT_STATUS_FAULT|RT_STATUS_ESTOP))!=0||fb.safety.verdict==RT_VERDICT_REJECT)
     return false;
    if(fb.last_cmd_seq!=warm.seq&&!simulator::SleepUntil(now+100000)) return false;
   }
   uint64_t scheduled=simulator::Now();
   for(uint32_t i=0;i<cycles;++i) {
    scheduled+=settings.limits.cycle_ns;
    if(!simulator::SleepUntil(scheduled)) break;
    const uint64_t begin=simulator::Now();
    auto& sample=samples[i]; sample.jitter=begin>=scheduled?begin-scheduled:scheduled-begin;
    RtFeedbackV1 incoming{};
    if(feedback.box().TryRead(incoming)) {
     fb=incoming;
     if(fb.last_cmd_seq!=lastAck&&fb.last_cmd_seq>1&&fb.last_cmd_seq<sendTimes.size()&&sendTimes[fb.last_cmd_seq]!=0) {
      sample.rtt=begin-sendTimes[fb.last_cmd_seq]; ++acks; lastAck=fb.last_cmd_seq;
     }
    }
    RtCommandV1 desired{}; desired.header={RT_MAGIC_V1,1,sizeof(desired),0};
    desired.seq=i+2; desired.ts_ns=begin; desired.opcode=RT_OP_SETPOINT; desired.override_pct=1;
    // Small trajectory in configured joint units, only a synthetic joint-space fixture.
    const double phase=static_cast<double>(i)*0.001;
    desired.q[0]=0.0001*std::sin(phase); desired.qd[0]=0.0001*std::cos(phase);
    const uint64_t safetyBegin=simulator::Now();
    const auto r=cycle.Prepare(desired,fb,begin);
    sample.safety=simulator::Now()-safetyBegin;
    if(r.safety.verdict==RT_VERDICT_REJECT) ++rejects;
    if(r.publish&&commands.box().TryWrite(r.command)) sendTimes[desired.seq]=begin;
    else ++drops;
    const uint64_t end=simulator::Now(); sample.work=end-begin;
    if(end>scheduled+settings.limits.cycle_ns) ++misses;
    ++completed;
   }
   return true;
  };
  simulator::EnterRuntime(requireRt,cpu,80);
  const bool startupOk=measure();
  simulator::LeaveRuntime();
  if(!startupOk) throw std::runtime_error("runtime startup handshake failed");
  std::vector<uint64_t> jitter,work,safety,rtt;
  jitter.reserve(cycles); work.reserve(cycles); safety.reserve(cycles); rtt.reserve(cycles);
  for(uint32_t i=0;i<completed;++i) { const auto& s=samples[i]; jitter.push_back(s.jitter); work.push_back(s.work); safety.push_back(s.safety); if(s.rtt) rtt.push_back(s.rtt); }
  std::ofstream out(output); if(!out) throw std::runtime_error("cannot open benchmark output");
  out<<"{\"cycles\":"<<completed<<",\"period_ns\":1000000,\"rt_requested\":"<<(requireRt?"true":"false")
     <<",\"deadline_misses\":"<<misses<<",\"publish_drops\":"<<drops<<",\"safety_rejects\":"<<rejects<<",\"acknowledged\":"<<acks<<',';
  metrics(out,"jitter_ns",jitter); out<<','; metrics(out,"work_ns",work); out<<',';
  metrics(out,"safety_path_ns",safety); out<<','; metrics(out,"round_trip_ns",rtt); out<<"}\n";
  if(!out) throw std::runtime_error("output write failed");
  std::cout<<"MEASURED cycles="<<completed<<" p50="<<percentile(jitter,0.50)<<" p99="<<percentile(jitter,0.99)
           <<" p99.9="<<percentile(jitter,0.999)<<" max="<<(jitter.empty()?0:*std::max_element(jitter.begin(),jitter.end()))<<" missed="<<misses<<'\n';
  return (completed==cycles&&rejects==0&&acks>=1000&&drops==0)?0:4;
 } catch(const std::exception& e) { simulator::LeaveRuntime(); std::cerr<<e.what()<<'\n'; return 1; }
}
