#include "robotcore/rt/RtCycle.hpp"
#include <cmath>
#include <cstddef>
namespace robotcore::rt {
namespace {
bool header(const RtHeaderV1& h,uint32_t size) noexcept {
 return h.magic==RT_MAGIC_V1&&h.abi_version==RT_ABI_VERSION_V1&&h.struct_size==size&&h.reserved==0;
}
template<std::size_t N> bool zero(const uint8_t (&a)[N]) noexcept {
 for(auto x:a) if(x!=0) return false;
 return true;
}
RtRollbackEventPod MakeRollbackEvent(
 uint64_t now_ns,uint32_t in_op,uint32_t out_op,uint16_t viol,uint8_t verdict,
 bool publish,bool fb_valid,bool hard_halt,int num_joints,
 const RtFeedbackV1* fb,const RtCommandV1* out_cmd) noexcept {
 RtRollbackEventPod ev{};
 ev.timestamp_ns=now_ns; ev.input_opcode=in_op; ev.output_opcode=out_op;
 ev.violation_code=viol; ev.verdict=verdict;
 ev.publish=publish?1u:0u; ev.fb_valid=fb_valid?1u:0u; ev.hard_halt=hard_halt?1u:0u;
 const int nj=(num_joints>=1&&num_joints<=RT_MAX_JOINTS)?num_joints:0;
 ev.num_joints=static_cast<uint8_t>(nj);
 if(fb_valid&&fb!=nullptr) {
  for(int i=0;i<nj;++i) {
   ev.ref_q[static_cast<std::size_t>(i)]=fb->q[i];
   ev.ref_qd[static_cast<std::size_t>(i)]=fb->qd[i];
  }
 }
 if(publish&&out_cmd!=nullptr) {
  for(int i=0;i<nj;++i) {
   ev.clamped_q[static_cast<std::size_t>(i)]=out_cmd->q[i];
   ev.clamped_qd[static_cast<std::size_t>(i)]=out_cmd->qd[i];
  }
 }
 return ev;
}
}
RtCycle::RtCycle(const safety::SafetyConfig& c) noexcept:shield_(c) {}
RtCycle::RtCycle(const safety::SafetyConfig& c,const safety::SafetyKinematicsModelPod& m) noexcept:shield_(c,m) {}
bool RtCycle::RegisterRollbackHook(RtRollbackHookFn fn,void* ctx) noexcept {
 if(fn==nullptr||rollback_hook_count_>=kMaxRollbackHooks) return false;
 for(std::size_t i=0;i<rollback_hook_count_;++i) {
  if(rollback_hooks_[i].fn==fn&&rollback_hooks_[i].ctx==ctx) return false;
 }
 rollback_hooks_[rollback_hook_count_++]={fn,ctx};
 return true;
}
bool RtCycle::UnregisterRollbackHook(RtRollbackHookFn fn,void* ctx) noexcept {
 for(std::size_t i=0;i<rollback_hook_count_;++i) {
  if(rollback_hooks_[i].fn==fn&&rollback_hooks_[i].ctx==ctx) {
   for(std::size_t j=i+1u;j<rollback_hook_count_;++j) rollback_hooks_[j-1u]=rollback_hooks_[j];
   rollback_hooks_[--rollback_hook_count_]={};
   return true;
  }
 }
 return false;
}
void RtCycle::ClearRollbackHooks() noexcept {
 rollback_hooks_.fill({});
 rollback_hook_count_=0u;
}
bool RtCycle::UpdateDynamicLimits(const safety::SafetyDynamicLimitsPod& limits) noexcept {
 return shield_.UpdateDynamicLimits(limits);
}
bool RtCycle::UpdateWorkspaceZones(const safety::WorkspaceZoneSetPod& zones) noexcept {
 return shield_.UpdateWorkspaceZones(zones);
}
bool RtCycle::UpdateV2Policy(const safety::SafetyV2PolicyPod& policy) noexcept {
 return shield_.UpdateV2Policy(policy);
}
bool RtCycle::SetInitialAcceleration(const std::array<double,safety::MAX_JOINTS>& qdd) noexcept {
 const int nj=shield_.GetConfig().num_joints;
 if(nj<1||nj>RT_MAX_JOINTS) { ResetAccelerationTracking(); return false; }
 for(int i=0;i<RT_MAX_JOINTS;++i) {
  const double a=qdd[static_cast<std::size_t>(i)];
  if(!std::isfinite(a)||(i>=nj&&a!=0.0)) { ResetAccelerationTracking(); return false; }
 }
 last_applied_qdd_=qdd;
 have_applied_qdd_=true;
 return true;
}
void RtCycle::ResetAccelerationTracking() noexcept {
 last_applied_qdd_.fill(0.0);
 have_applied_qdd_=false;
}
void RtCycle::DispatchRollback(const RtRollbackEventPod& ev) noexcept {
 const auto snapshot=rollback_hooks_;
 const std::size_t count=rollback_hook_count_;
 for(std::size_t i=0;i<count&&i<kMaxRollbackHooks;++i) {
  if(snapshot[i].fn!=nullptr) snapshot[i].fn(snapshot[i].ctx,ev);
 }
}
PreparedCycle RtCycle::Prepare(const RtCommandV1& cmd,const RtFeedbackV1& incoming,uint64_t now) noexcept {
 PreparedCycle r{};
 r.safety.verdict=RT_VERDICT_REJECT;
 last_v2_diag_={};
 const auto& cfg=shield_.GetConfig();
 if(!header(incoming.header,sizeof(incoming))||!zero(incoming.reserved)||!zero(incoming.safety.reserved)||incoming.safety.reserved_byte!=0||
    (incoming.status_flags&~RT_STATUS_MASK)!=0||incoming.safety.verdict>RT_VERDICT_UNKNOWN||incoming.safety.violation_code>RT_V_INVALID_ABI) {
  ResetAccelerationTracking();
  r.safety.violation_code=RT_V_INVALID_ABI;
  if(rollback_hook_count_!=0u) DispatchRollback(MakeRollbackEvent(now,cmd.opcode,RT_OP_NONE,r.safety.violation_code,RT_VERDICT_REJECT,false,false,true,cfg.num_joints,nullptr,nullptr));
  return r;
 }
 if(incoming.ts_ns>now||now-incoming.ts_ns>cfg.stale_feedback_ns) {
  ResetAccelerationTracking();
  r.safety.violation_code=RT_V_STALE_FEEDBACK;
  if(rollback_hook_count_!=0u) DispatchRollback(MakeRollbackEvent(now,cmd.opcode,RT_OP_NONE,r.safety.violation_code,RT_VERDICT_REJECT,false,false,true,cfg.num_joints,nullptr,nullptr));
  return r;
 }
 const int active_joints=cfg.num_joints;
 const bool bounded_joints=active_joints>=1&&active_joints<=RT_MAX_JOINTS;
 for(int i=0;i<RT_MAX_JOINTS;++i) {
  if(!std::isfinite(incoming.q[i])||!std::isfinite(incoming.qd[i])||
     (bounded_joints&&i>=active_joints&&(incoming.q[i]!=0.0||incoming.qd[i]!=0.0))) {
   ResetAccelerationTracking();
   r.safety.violation_code=RT_V_INVALID_INPUT;
   if(rollback_hook_count_!=0u) DispatchRollback(MakeRollbackEvent(now,cmd.opcode,RT_OP_NONE,r.safety.violation_code,RT_VERDICT_REJECT,false,false,true,cfg.num_joints,nullptr,nullptr));
   return r;
  }
 }
 bool fb_seq_advanced=false;
 if(have_feedback_) {
  const uint32_t delta=incoming.seq-last_feedback_.seq;
  if(delta>=UINT32_C(0x80000000)||(delta==0&&incoming.ts_ns!=last_feedback_.ts_ns)) {
   ResetAccelerationTracking();
   r.safety.violation_code=RT_V_STALE_FEEDBACK;
   if(rollback_hook_count_!=0u) DispatchRollback(MakeRollbackEvent(now,cmd.opcode,RT_OP_NONE,r.safety.violation_code,RT_VERDICT_REJECT,false,false,true,cfg.num_joints,nullptr,nullptr));
   return r;
  }
  // An identical sequence never refreshes time or clears previously observed
  // E-stop/fault state, even when the caller changes other fields.
  if(delta!=0) { last_feedback_=incoming; fb_seq_advanced=true; }
 } else { last_feedback_=incoming; have_feedback_=true; fb_seq_advanced=true; }
 const auto& fb=last_feedback_;
 const RtSeamCorrector seam_backup=seam_;
 uint16_t malformed=RT_V_NONE;
 if(!header(cmd.header,sizeof(cmd))||!zero(cmd.reserved)||!zero(cmd.reserved_flags)) malformed=RT_V_INVALID_ABI;
 else if((cmd.opcode!=RT_OP_SETPOINT&&cmd.opcode!=RT_OP_HOLD)||
         !std::isfinite(cmd.override_pct)||cmd.override_pct<0||cmd.override_pct>1) malformed=RT_V_INVALID_INPUT;
 for(int i=0;i<RT_MAX_JOINTS&&malformed==RT_V_NONE;++i) {
  if(!std::isfinite(cmd.q[i])||!std::isfinite(cmd.qd[i])||
     (bounded_joints&&i>=active_joints&&(cmd.q[i]!=0.0||cmd.qd[i]!=0.0))) malformed=RT_V_INVALID_INPUT;
 }
 safety::SafetyInputV2 in_v2{};
 auto& in=in_v2.base;
 in.timestamp_ns=now; in.last_feedback_ns=fb.ts_ns; in.command_ts_ns=cmd.ts_ns;
 in.estop_active=(fb.status_flags&RT_STATUS_ESTOP)!=0;
 in.servo_fault=(fb.status_flags&RT_STATUS_FAULT)!=0||fb.safety.verdict==RT_VERDICT_REJECT||fb.safety.verdict==RT_VERDICT_UNKNOWN;
 for(int i=0;i<RT_MAX_JOINTS;++i) { in.current_q[i]=fb.q[i]; in.current_qd[i]=fb.qd[i]; }
 if(have_applied_qdd_) {
  in_v2.current_qdd=last_applied_qdd_; in_v2.has_current_qdd=1u;
 } else if(bounded_joints) {
  bool stationary=true;
  for(int i=0;i<active_joints;++i) if(fb.qd[i]!=0.0) { stationary=false; break; }
  if(stationary) { in_v2.current_qdd.fill(0.0); in_v2.has_current_qdd=1u; }
 }
 if(malformed==RT_V_NONE) malformed=seam_.StepSuperposition(cfg,cmd,fb,in.target_q,in.target_qd,&shield_.GetKinematicsModel());
 if(malformed!=RT_V_NONE) {
  for(int i=0;i<RT_MAX_JOINTS;++i) { in.target_q[i]=fb.q[i]; in.target_qd[i]=0; }
 }
 const auto verdict=shield_.Verify(in_v2,&last_v2_diag_);
 r.safety.verdict=static_cast<uint8_t>(verdict.verdict);
 r.safety.violation_code=static_cast<uint16_t>(verdict.primary_violation);
 const bool missing_qdd=(r.safety.violation_code==RT_V_INVALID_INPUT&&last_v2_diag_.reason==safety::SafetyV2Reason::MISSING_CURRENT_QDD);
 if(malformed!=0&&(r.safety.verdict!=RT_VERDICT_REJECT||missing_qdd)) {
  r.safety.verdict=RT_VERDICT_REJECT; r.safety.violation_code=malformed; last_v2_diag_={};
 }
 if(malformed==RT_V_NONE) {
  // Validate the source time before assigning the publication time. Rejected
  // freshness/sequence checks never publish, so cannot refresh the watchdog.
  const bool fresh=cmd.ts_ns<=now&&now-cmd.ts_ns<=cfg.stale_command_ns;
  const uint32_t delta=cmd.seq-last_command_seq_;
  if(!fresh||(have_command_&&(delta==0||delta>=UINT32_C(0x80000000)))) {
   seam_=seam_backup;
   ResetAccelerationTracking();
   last_v2_diag_.clamped_qdd.fill(0.0);
   if(r.safety.verdict!=RT_VERDICT_REJECT||missing_qdd) {
    r.safety.verdict=RT_VERDICT_REJECT; r.safety.violation_code=RT_V_STALE_COMMAND; last_v2_diag_={};
   }
   if(rollback_hook_count_!=0u) DispatchRollback(MakeRollbackEvent(now,cmd.opcode,RT_OP_NONE,r.safety.violation_code,RT_VERDICT_REJECT,false,bounded_joints,true,cfg.num_joints,&fb,nullptr));
   return r;
  }
  last_command_seq_=cmd.seq; have_command_=true;
 }
 const bool do_rollback=(r.safety.verdict==RT_VERDICT_REJECT||r.safety.verdict==RT_VERDICT_CLAMP||cmd.opcode==RT_OP_HOLD);
 if(do_rollback) {
  seam_=seam_backup; seam_.HaltVelocityKeepOffset();
 }
 r.command.header={RT_MAGIC_V1,RT_ABI_VERSION_V1,sizeof(RtCommandV1),0};
 r.command.seq=cmd.seq; r.command.ts_ns=now; r.command.override_pct=1;
 // A valid HOLD is a stop request. Its acceleration-limited step is a setpoint;
 // simulator HOLD freezes immediately and is reserved for rejected inputs.
 r.command.opcode=r.safety.verdict==RT_VERDICT_REJECT?RT_OP_HOLD:RT_OP_SETPOINT;
 for(int i=0;i<cfg.num_joints&&i<RT_MAX_JOINTS;++i) {
  r.command.q[i]=r.command.opcode==RT_OP_HOLD?fb.q[i]:verdict.clamped_q[i];
  r.command.qd[i]=r.command.opcode==RT_OP_HOLD?0:verdict.clamped_qd[i];
 }
 r.publish=true;
 if(r.safety.verdict==RT_VERDICT_REJECT) {
  ResetAccelerationTracking();
  last_v2_diag_.clamped_qdd.fill(0.0);
 } else if(r.publish&&r.command.opcode==RT_OP_SETPOINT&&fb_seq_advanced&&bounded_joints&&cfg.cycle_ns>0ULL) {
  const double dt=static_cast<double>(cfg.cycle_ns)*1.0e-9;
  std::array<double,safety::MAX_JOINTS> next_qdd{};
  bool all_ok=std::isfinite(dt)&&dt>0.0;
  for(int i=0;i<active_joints&&all_ok;++i) {
   const double a=(r.command.qd[i]-fb.qd[i])/dt;
   if(!std::isfinite(a)) { all_ok=false; break; }
   next_qdd[static_cast<std::size_t>(i)]=a;
  }
  if(all_ok) { last_applied_qdd_=next_qdd; have_applied_qdd_=true; }
  else ResetAccelerationTracking();
 }
 if(do_rollback&&rollback_hook_count_!=0u) {
  const bool hard_halt=(r.safety.verdict==RT_VERDICT_REJECT||r.command.opcode==RT_OP_HOLD);
  DispatchRollback(MakeRollbackEvent(now,cmd.opcode,r.command.opcode,r.safety.violation_code,r.safety.verdict,true,bounded_joints,hard_halt,cfg.num_joints,&fb,&r.command));
 }
 return r;
}
}
