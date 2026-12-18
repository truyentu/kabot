#pragma once
#include <cerrno>
#include <cstdint>
#include <stdexcept>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>
namespace simulator {
inline uint64_t Now() noexcept {
 timespec t{}; if(clock_gettime(CLOCK_MONOTONIC,&t)!=0) return 0;
 return static_cast<uint64_t>(t.tv_sec)*1000000000ULL+static_cast<uint64_t>(t.tv_nsec);
}
inline bool SleepUntil(uint64_t ns) noexcept {
 timespec t{}; t.tv_sec=static_cast<time_t>(ns/1000000000ULL); t.tv_nsec=static_cast<long>(ns%1000000000ULL);
 int e; do { e=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr); } while(e==EINTR);
 return e==0;
}
inline void EnterRuntime(bool required,int cpu,int priority) {
 if(cpu<0||cpu>=CPU_SETSIZE) throw std::runtime_error("invalid CPU");
 cpu_set_t cpus; CPU_ZERO(&cpus); CPU_SET(cpu,&cpus);
 if(sched_setaffinity(0,sizeof(cpus),&cpus)!=0) throw std::runtime_error("CPU affinity failed");
 if(required) {
  if(mlockall(MCL_CURRENT|MCL_FUTURE)!=0) throw std::runtime_error("mlockall failed; check memlock limit");
  sched_param p{}; p.sched_priority=priority;
  if(sched_setscheduler(0,SCHED_FIFO,&p)!=0) throw std::runtime_error("SCHED_FIFO failed; check rtprio permissions");
 }
}
inline void LeaveRuntime() noexcept {
 sched_param p{}; sched_setscheduler(0,SCHED_OTHER,&p); munlockall();
}
}
