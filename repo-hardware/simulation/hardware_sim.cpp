#include "PosixChannel.hpp"
#include "LinuxRuntime.hpp"
#include "SimulationConfig.hpp"
#include <csignal>
#include <iostream>
namespace { volatile sig_atomic_t running=1; void stop(int){running=0;} }
int main(int argc,char** argv) {
 if(argc!=5) { std::cerr<<"usage: hardware_sim CONFIG PREFIX REQUIRE_RT CPU\n"; return 2; }
 try {
  const auto settings=simulator::LoadSettings(argv[1]);
  const std::string prefix=argv[2]; const bool rt=std::stoi(argv[3])!=0;
  simulator::PosixChannel<RtCommandV1> cmd(prefix+"_cmd",false);
  simulator::PosixChannel<RtFeedbackV1> fb(prefix+"_fb",false);
  simulator::SimulatedDrive drive(settings.limits);
  std::signal(SIGTERM,stop); std::signal(SIGINT,stop);
  simulator::EnterRuntime(rt,std::stoi(argv[4]),70);
  uint64_t next=simulator::Now();
  while(running) {
   next+=settings.limits.cycle_ns;
   const bool feedbackEmpty=fb.box().full.load(std::memory_order_acquire)==0;
   RtCommandV1 c{}; const bool got=feedbackEmpty&&cmd.box().TryRead(c);
   auto state=drive.Step(got?&c:nullptr,simulator::Now());
   const bool sent=fb.box().TryWrite(state); (void)sent;
   if(!simulator::SleepUntil(next)) { simulator::LeaveRuntime(); return 3; }
  }
  simulator::LeaveRuntime(); return 0;
 } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
