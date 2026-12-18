#include "simulator/SimulatedDrive.hpp"
#include <cmath>
#include <cstddef>

namespace simulator {
namespace {
constexpr uint64_t MAX_CYCLE_NS=1000000000ULL;
template<std::size_t N> bool zero(const uint8_t (&bytes)[N]) noexcept {
 for(auto b:bytes) if(b!=0) return false;
 return true;
}
} // namespace

SimulatedDrive::SimulatedDrive(const Limits& l) noexcept:limits_(l) {
 feedback_.header={RT_MAGIC_V1,RT_ABI_VERSION_V1,sizeof(RtFeedbackV1),0};
 feedback_.status_flags=RT_STATUS_IDLE;
 feedback_.safety.verdict=RT_VERDICT_ACCEPT;
 if(l.joints<1||l.joints>RT_MAX_JOINTS||l.cycle_ns==0||l.cycle_ns>MAX_CYCLE_NS||l.timeout_ns==0) {
  config_fault_=true;
 }
 for(int i=0;i<l.joints&&i<RT_MAX_JOINTS;++i) {
  if(!std::isfinite(l.minimum[i])||!std::isfinite(l.maximum[i])||l.minimum[i]>l.maximum[i]||
     !std::isfinite(l.initial_q[i])||l.initial_q[i]<l.minimum[i]||l.initial_q[i]>l.maximum[i]||
     !std::isfinite(l.max_velocity[i])||l.max_velocity[i]<=0) config_fault_=true;
 }
 for(int i=(l.joints>0?l.joints:0);i<RT_MAX_JOINTS;++i) {
  if(!std::isfinite(l.initial_q[i])||l.initial_q[i]!=0.0) config_fault_=true;
 }
 if(config_fault_) {
  fault_=true;
  feedback_.status_flags=RT_STATUS_SAFETY_HOLD|RT_STATUS_FAULT;
  feedback_.safety.verdict=RT_VERDICT_REJECT;
  feedback_.safety.violation_code=RT_V_SERVO_FAULT;
 } else {
  for(int i=0;i<l.joints;++i) feedback_.q[i]=l.initial_q[i];
 }
}

void SimulatedDrive::SetHardwareEstop(bool active) noexcept {
 estop_=active;
 if(active) {
  watchdog_armed_=false;
  timeouts_=0;
  for(auto& v:feedback_.qd) v=0.0;
 }
}

void SimulatedDrive::SetHardwareFault(bool active) noexcept {
 hw_fault_=active;
 if(active) {
  fault_=true;
  watchdog_armed_=false;
  for(auto& v:feedback_.qd) v=0.0;
 }
}

bool SimulatedDrive::ResetFaultWhenSafe() noexcept {
 if(config_fault_||estop_||hw_fault_) return false;
 for(int i=0;i<limits_.joints;++i) {
  if(!std::isfinite(feedback_.q[i])||feedback_.q[i]<limits_.minimum[i]||feedback_.q[i]>limits_.maximum[i]) {
   return false;
  }
 }
 for(int i=limits_.joints;i<RT_MAX_JOINTS;++i) {
  if(!std::isfinite(feedback_.q[i])||feedback_.q[i]!=0.0) return false;
 }
 for(auto& v:feedback_.qd) v=0.0;
 fault_=false;
 timeouts_=0;
 watchdog_armed_=false;
 feedback_.status_flags=RT_STATUS_IDLE;
 feedback_.safety.verdict=RT_VERDICT_ACCEPT;
 feedback_.safety.violation_code=RT_V_NONE;
 return true;
}

RtFeedbackV1 SimulatedDrive::Step(const RtCommandV1* c,uint64_t now) noexcept {
 feedback_.seq++; feedback_.ts_ns=now;
 for(auto& v:feedback_.qd) v=0;
 if(config_fault_||hw_fault_) fault_=true;
 if(estop_) {
  watchdog_armed_=false;
  timeouts_=0;
  feedback_.status_flags=RT_STATUS_SAFETY_HOLD|RT_STATUS_ESTOP|(fault_?RT_STATUS_FAULT:0u);
  feedback_.safety.verdict=RT_VERDICT_REJECT;
  feedback_.safety.violation_code=RT_V_ESTOP;
  return feedback_;
 }
 uint16_t error=RT_V_NONE;
 if(fault_) error=RT_V_SERVO_FAULT;
 if(c&&!fault_) {
  if(c->header.magic!=RT_MAGIC_V1||c->header.abi_version!=RT_ABI_VERSION_V1||
     c->header.struct_size!=sizeof(RtCommandV1)||c->header.reserved!=0||
     !zero(c->reserved)||!zero(c->reserved_flags)) error=RT_V_INVALID_ABI;
  else if(c->opcode!=RT_OP_SETPOINT&&c->opcode!=RT_OP_HOLD) error=RT_V_INVALID_INPUT;
  else if(c->ts_ns>now||now-c->ts_ns>limits_.timeout_ns) error=RT_V_STALE_COMMAND;
  else if(c->seam_offset_enabled!=0||!std::isfinite(c->override_pct)||c->override_pct!=1) error=RT_V_INVALID_INPUT;
  if(error==RT_V_NONE) {
   for(auto x:c->seam_offset) if(!std::isfinite(x)||x!=0) error=RT_V_INVALID_INPUT;
   for(int i=0;i<RT_MAX_JOINTS;++i) if(!std::isfinite(c->q[i])||!std::isfinite(c->qd[i])) error=RT_V_INVALID_INPUT;
   for(int i=limits_.joints;i<RT_MAX_JOINTS;++i) if(c->q[i]!=0.0||c->qd[i]!=0.0) error=RT_V_INVALID_INPUT;
  }
  const uint32_t distance=c->seq-feedback_.last_cmd_seq;
  if(error==0&&have_command_&&(distance==0||distance>=UINT32_C(0x80000000))) error=RT_V_STALE_COMMAND;
  if(error==0&&c->opcode==RT_OP_SETPOINT) {
   const double dt=static_cast<double>(limits_.cycle_ns)*1e-9;
   for(int i=0;i<limits_.joints;++i) {
    if(c->q[i]<limits_.minimum[i]||c->q[i]>limits_.maximum[i]) error=RT_V_POSITION;
    else if(std::abs(c->qd[i])>limits_.max_velocity[i]||
            !std::isfinite((c->q[i]-feedback_.q[i])/dt)||
            std::abs((c->q[i]-feedback_.q[i])/dt)>limits_.max_velocity[i]+1e-12) error=RT_V_VELOCITY;
   }
  }
  if(error==0) {
   last_command_ns_=c->ts_ns; have_command_=true; watchdog_armed_=true; feedback_.last_cmd_seq=c->seq;
   if(c->opcode==RT_OP_SETPOINT) for(int i=0;i<limits_.joints;++i) {
    feedback_.q[i]=c->q[i]; feedback_.qd[i]=c->qd[i];
   }
   feedback_.status_flags=c->opcode==RT_OP_HOLD?RT_STATUS_SAFETY_HOLD:RT_STATUS_RUNNING;
   timeouts_=0;
  }
 }
 if(!fault_&&watchdog_armed_&&(last_command_ns_>now||now-last_command_ns_>limits_.timeout_ns)) error=RT_V_STALE_COMMAND;
 if(error==RT_V_STALE_COMMAND) { if(timeouts_<3) ++timeouts_; if(timeouts_>=3) fault_=true; }
 if(error!=0||fault_) {
  feedback_.status_flags=RT_STATUS_SAFETY_HOLD;
  if(error==RT_V_STALE_COMMAND) feedback_.status_flags|=RT_STATUS_STALE_COMMAND;
  if(fault_) feedback_.status_flags|=RT_STATUS_FAULT;
  for(auto& v:feedback_.qd) v=0;
  feedback_.safety.verdict=RT_VERDICT_REJECT;
  feedback_.safety.violation_code=(error!=0)?error:RT_V_SERVO_FAULT;
 } else {
  if(!watchdog_armed_) feedback_.status_flags=RT_STATUS_IDLE;
  feedback_.safety.verdict=RT_VERDICT_ACCEPT; feedback_.safety.violation_code=RT_V_NONE;
 }
 return feedback_;
}

} // namespace simulator
