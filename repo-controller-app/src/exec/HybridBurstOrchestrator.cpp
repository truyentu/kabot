#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "BurstWeldProcessInternal.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
namespace robotcontroller::exec { namespace {
std::string UpperStr(std::string s) { for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c))); return s; }
uint64_t SatAddNs(uint64_t a, uint64_t b) noexcept { return (b > std::numeric_limits<uint64_t>::max() - a) ? std::numeric_limits<uint64_t>::max() : (a + b); }
bool IsBusyExecState(OrchestratorState st) noexcept { return st == OrchestratorState::RUNNING_BURST || st == OrchestratorState::ISR_BRAKING || st == OrchestratorState::ISR_ACTIVE; }
int FindIsrIdx(const BurstProgramIr& ir, const std::string& name) {
    const std::string u = UpperStr(name);
    for (std::size_t i = 0; i < ir.isr_subroutines.size(); ++i) if (UpperStr(ir.isr_subroutines[i].name) == u) return static_cast<int>(i);
    return -1;
}
robotcore::safety::SafetyConfig MakeBstepSafety(const jobs::MotionSimRunner& runner, const jobs::ToolFrameSnapshot& tl) noexcept {
    auto bsc = runner.Package().safety; bsc.tcp_xyz_mm = tl.tcp_xyz_mm; bsc.tcp_rpy_rad = tl.tcp_rpy_rad;
    for (int j = 0; j < bsc.num_joints && j < 11; ++j) bsc.qd_max[static_cast<std::size_t>(j)] = runner.T1LimitsN().qd_max_rad_s[static_cast<std::size_t>(j)];
    return bsc;
}
bool IsHwOrCellStopped(const jobs::MotionSimRunner& r, bool ext_stop) noexcept {
    if (!r.IsConfigured() || r.State() == jobs::RunnerState::FAULT_LATCHED || ext_stop) return true;
    const auto io = r.ReadIoState(); return io.estop_active || io.drive_fault_active;
}
BurstTrajectorySamplePod MakeBstepPod(const BackwardStepOutput& b, double s_mm) noexcept {
    BurstTrajectorySamplePod smp{}; smp.path_s_mm = s_mm; smp.span = b.active_span;
    for (int j = 0; j < 11; ++j) { smp.q_rad[j] = b.q_cmd[static_cast<std::size_t>(j)]; smp.qd_rad_s[j] = b.qd_cmd[static_cast<std::size_t>(j)]; }
    return smp;
}
}  // namespace
const char* ToString(OrchestratorState s) noexcept { static const char* const k[] = {"IDLE", "LOADED_BCO_REQUIRED", "READY", "RUNNING_BURST", "WAITING_IO", "PAUSED", "ISR_BRAKING", "ISR_ACTIVE", "COMPLETED", "FAULTED"}; return static_cast<unsigned>(s) < 10u ? k[static_cast<unsigned>(s)] : "UNKNOWN"; }
const char* ToString(StepExecMode m) noexcept { static const char* const k[] = {"GO", "MSTEP", "ISTEP", "BSTEP"}; return static_cast<unsigned>(m) < 4u ? k[static_cast<unsigned>(m)] : "UNKNOWN"; }
const char* ToString(OrchestratorStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_STATE", "INVALID_ARGUMENT", "BCO_REQUIRED", "MODE_FORBIDDEN", "PREFLIGHT_REJECTED", "SUBMIT_IO_CONFLICT",
        "IO_WAIT_TIMEOUT", "LOOP_LIMIT_EXCEEDED", "ILLEGAL_ISR_RESUME", "WELD_UNCLOSED_ARC", "WELD_INTERRUPT_ACK_REQUIRED", "SEAM_OVERLAP_RESTART_REQUIRED", "PERCEPTION_FAILED", "MOTION_OR_WELD_FAULT"};
    return static_cast<unsigned>(s) < 15u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
HybridBurstOrchestrator::HybridBurstOrchestrator(jobs::MotionSimRunner& r, welding::WeldProcessController* wc, welding::IWeldProcessPort* wp)
    : runner_(r), weld_ctrl_(wc), weld_port_(wp), burst_tracker_(std::make_unique<BurstStepTrackerN>()), bstep_tracker_(std::make_unique<BurstStepTrackerN>()),
      bstep_ring_(std::make_unique<BackwardTraceRingBuffer>()), burst_weld_(std::make_unique<detail::BurstWeldStateMachine>()) {}
HybridBurstOrchestrator::~HybridBurstOrchestrator() = default;
jobs::ToolFrameSnapshot HybridBurstOrchestrator::EffectiveTool() const noexcept {
    return (tool_set_ || !runner_.IsConfigured()) ? active_tool_ : jobs::ToolFrameSnapshot{"welding_torch", "base", runner_.Package().safety.tcp_xyz_mm, runner_.Package().safety.tcp_rpy_rad};
}
void HybridBurstOrchestrator::SyncWeldFlags() noexcept { arc_enable_cmd_ = burst_weld_->IsArcCmdOn(); postflow_hold_ = burst_weld_->IsPostFlowActive(); }
void HybridBurstOrchestrator::CutArcToPostFlowImmediate(bool emergency_kill_gas) noexcept { pending_seam_ignite_ = false; burst_weld_->CutImmediate(weld_port_, weld_ctrl_, runner_.IsConfigured() ? runner_.CurrentTimeNs() : 0ULL, emergency_kill_gas, !dry_run_ && jobs::AllowsLiveWeldArc(runner_.Mode())); SyncWeldFlags(); }
bool HybridBurstOrchestrator::CancelWeldHoldToSaved(bool for_pause) noexcept {
    if (weld_hold_launch_) {
        StopRunnerToIdleClean(); saved_burst_samples_ = std::move(active_samples_); active_samples_.clear(); weld_hold_launch_ = stop2_for_pause_ = false;
        pos_ret_ = {runner_.CurrentAllJointPositions(), 0.0, saved_burst_samples_.empty() ? 0.0 : saved_burst_samples_.front().path_s_mm, active_span_, true}; if (for_pause) state_ = OrchestratorState::PAUSED; return true;
    }
    if (weld_crater_hold_) { StopRunnerToIdleClean(); weld_crater_hold_ = seam_arc_open_ = stop2_for_pause_ = false; ++pc_; if (for_pause) state_ = OrchestratorState::PAUSED; return true; }
    return false;
}
OrchestratorStatus HybridBurstOrchestrator::StartStationaryWeldHold() {
    StopRunnerToIdleClean(); const auto tl = EffectiveTool(); const auto q_h = runner_.CurrentAllJointPositions();
    robotcore::safety::SafetyConfig sc = runner_.Package().safety; sc.tcp_xyz_mm = tl.tcp_xyz_mm; sc.tcp_rpy_rad = tl.tcp_rpy_rad;
    BurstTrajectorySamplePod h{}; h.span = active_span_; for (int j = 0; j < sc.num_joints && j < 11; ++j) h.q_rad[j] = q_h[static_cast<std::size_t>(j)];
    const BurstTrajectorySamplePod pair[2]{h, h};
    if (burst_tracker_->Init(sc, q_h, true, 1.0, nullptr) != BurstTrackerStatus::OK || burst_tracker_->PushWindowSamples(pair, 2u, false) != BurstTrackerStatus::OK) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WELD_HOLD_TRACKER_FAILED", "stationary_weld_hold_init_failed", active_span_);
    burst_tracker_->TriggerStop2Brake();
    if (runner_.StartBurstStepTracking(*burst_tracker_, ir_.program_id) != jobs::MotionStatus::OK) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WELD_HOLD_TRACKING_FAILED", "runner_rejected_stationary_weld_hold", active_span_);
    return OrchestratorStatus::OK;
}
OrchestratorStatus HybridBurstOrchestrator::StepBurstWeldTick(bool postflow_only) {
    if (burst_weld_->State() == welding::WeldState::IDLE || (postflow_only && !burst_weld_->IsPostFlowActive())) { SyncWeldFlags(); return OrchestratorStatus::OK; }
    const bool ok = burst_weld_->StepCycle(weld_port_, weld_ctrl_, runner_.CurrentTimeNs(), !dry_run_ && jobs::AllowsLiveWeldArc(runner_.Mode()), IsHwOrCellStopped(runner_, ext_stop_latched_), runner_.SpeedOverride()); SyncWeldFlags();
    if (!ok) { const auto fc = burst_weld_->FaultCode(); return FaultClosed(fc == welding::WeldFaultCode::MODE_VIOLATION ? OrchestratorStatus::MODE_FORBIDDEN : OrchestratorStatus::MOTION_OR_WELD_FAULT, detail::BurstWeldStateMachine::FaultToOrchCode(fc), welding::ToString(fc), active_span_, fc); }
    return OrchestratorStatus::OK;
}
void HybridBurstOrchestrator::StopRunnerToIdleClean() noexcept { if (runner_.IsConfigured() && runner_.State() != jobs::RunnerState::IDLE && runner_.State() != jobs::RunnerState::FAULT_LATCHED) { (void)runner_.RequestHoldStop("orch_settle"); (void)runner_.RunUntilSettled(600ULL); } }
OrchestratorStatus HybridBurstOrchestrator::FaultClosed(OrchestratorStatus st, const char* code, const std::string& det, const SourceSpanPod& sp, welding::WeldFaultCode wf) {
    const uint64_t now_ns = runner_.IsConfigured() ? runner_.CurrentTimeNs() : 0ULL;
    if (burst_weld_->State() == welding::WeldState::FAULT_LATCHED) burst_weld_->FaultAbort(weld_port_, weld_ctrl_, now_ns, burst_weld_->FaultCode());
    else if (wf != welding::WeldFaultCode::NONE || burst_weld_->State() != welding::WeldState::IDLE || seam_arc_open_) burst_weld_->FaultAbort(weld_port_, weld_ctrl_, now_ns, wf != welding::WeldFaultCode::NONE ? wf : (st == OrchestratorStatus::MODE_FORBIDDEN ? welding::WeldFaultCode::MODE_VIOLATION : welding::WeldFaultCode::MOTION_SAFETY_FAULT));
    else CutArcToPostFlowImmediate(true);
    SyncWeldFlags(); bstep_ring_->ReleaseDeadman(); seam_arc_open_ = pending_seam_ignite_ = isr_motion_active_ = stop2_for_pause_ = bstep_streaming_ = weld_hold_launch_ = weld_crater_hold_ = bridge_to_seam_active_ = false;
    if (runner_.IsConfigured() && (runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE || runner_.State() == jobs::RunnerState::JOGGING)) (void)runner_.RequestHoldStop(code);
    active_span_ = sp; fault_code_ = code; fault_detail_ = det; state_ = OrchestratorState::FAULTED; return (last_status_ = st);
}
void HybridBurstOrchestrator::ResetProgram() noexcept {
    CutArcToPostFlowImmediate(true); burst_weld_->Reset(); SyncWeldFlags(); StopRunnerToIdleClean();
    ir_ = {}; call_stack_.clear(); isr_stack_.clear(); isr_table_.clear(); loop_counts_.clear(); active_samples_.clear(); saved_burst_samples_.clear(); burst_arc_switches_.clear();
    pos_ret_ = {}; active_span_ = {}; pc_ = 0u; run_world_gen_ = 0ULL; run_hardened_ = false; seam_arc_open_ = paused_in_seam_ = bco_complete_ = weld_interrupt_acked_ = seam_overlap_restart_ready_ = bstep_streaming_ = weld_hold_launch_ = weld_crater_hold_ = bridge_to_seam_active_ = isr_cut_live_seam_ = stop2_for_pause_ = isr_motion_active_ = false;
    fault_code_.clear(); fault_detail_.clear(); bstep_ring_->SilentClear(SilentClearReason::PROGRAM_RESET); state_ = OrchestratorState::IDLE; last_status_ = OrchestratorStatus::OK;
}
OrchestratorStatus HybridBurstOrchestrator::LoadAndSelectProgram(BurstProgramIr ir, bool bco_confirmed) {
    if (ir.schema_version != "burst-ir/1.0" || ir.blocks.empty()) return (last_status_ = OrchestratorStatus::INVALID_ARGUMENT);
    ResetProgram(); ir_ = std::move(ir); active_span_ = ir_.blocks.front().span; bco_complete_ = bco_confirmed;
    if (bco_confirmed) bstep_ring_->AcknowledgeExplicitBco(active_span_);
    state_ = bco_confirmed ? OrchestratorState::READY : OrchestratorState::LOADED_BCO_REQUIRED; return (last_status_ = OrchestratorStatus::OK);
}
OrchestratorStatus HybridBurstOrchestrator::ConfirmBco() noexcept {
    if (state_ == OrchestratorState::IDLE || ir_.blocks.empty()) return (last_status_ = OrchestratorStatus::INVALID_STATE);
    bco_complete_ = true; bstep_ring_->AcknowledgeExplicitBco(active_span_);
    if (state_ == OrchestratorState::LOADED_BCO_REQUIRED) state_ = OrchestratorState::READY;
    return (last_status_ = OrchestratorStatus::OK);
}
OrchestratorStatus HybridBurstOrchestrator::BlockSelectLine(uint32_t module_id, uint32_t line_no, bool bco_confirmed) {
    if (ir_.blocks.empty() || IsBusyExecState(state_) || state_ == OrchestratorState::WAITING_IO || state_ == OrchestratorState::FAULTED || bstep_streaming_) return (last_status_ = OrchestratorStatus::INVALID_STATE);
    for (std::size_t i = 0; i < ir_.blocks.size(); ++i) {
        const auto& b = ir_.blocks[i]; bool hit = (b.span.module_id == module_id && b.span.line_no == line_no);
        if (!hit && b.kind == IrBlockKind::MOTION_BURST) for (const auto& s : b.motion_segments) if (s.span.module_id == module_id && s.span.line_no == line_no) { hit = true; break; }
        if (hit) {
            CutArcToPostFlowImmediate(false); seam_arc_open_ = paused_in_seam_ = weld_hold_launch_ = weld_crater_hold_ = bridge_to_seam_active_ = false; saved_burst_samples_.clear(); loop_counts_.clear();
            pc_ = static_cast<uint32_t>(i); active_span_ = b.span; bco_complete_ = bco_confirmed;
            if (bco_confirmed) bstep_ring_->AcknowledgeExplicitBco(active_span_);
            state_ = bco_confirmed ? OrchestratorState::READY : OrchestratorState::LOADED_BCO_REQUIRED; return (last_status_ = OrchestratorStatus::OK);
        }
    }
    return (last_status_ = OrchestratorStatus::INVALID_ARGUMENT);
}
OrchestratorStatus HybridBurstOrchestrator::SetStepMode(StepExecMode mode) noexcept {
    if (mode == StepExecMode::BSTEP && !jobs::AllowsBstep(runner_.Mode())) return (last_status_ = OrchestratorStatus::MODE_FORBIDDEN);
    if (step_mode_ == StepExecMode::BSTEP && mode != StepExecMode::BSTEP) ReleaseBackwardHold();
    step_mode_ = mode; return (last_status_ = OrchestratorStatus::OK);
}
void HybridBurstOrchestrator::SetSymbolInt(const std::string& name, int64_t val) { sym_int_[UpperStr(name)] = val; }
void HybridBurstOrchestrator::SetToolSnapshot(const jobs::ToolFrameSnapshot& tool) noexcept {
    if (tool_set_ && (active_tool_.tcp_id != tool.tcp_id || active_tool_.tcp_xyz_mm != tool.tcp_xyz_mm || active_tool_.tcp_rpy_rad != tool.tcp_rpy_rad))
        bstep_ring_->SilentClear(SilentClearReason::TOOL_OR_BASE_CHANGE);
    active_tool_ = tool; if (active_tool_.frame_id.empty()) active_tool_.frame_id = "base"; tool_set_ = true;
}
void HybridBurstOrchestrator::SetVerifiedWorldPolicy(SceneRequirement req, planning::TeachingWorldHandle world, const planning::TeachingWorldRuntimeCheck& check) {
    std::string wid(check.expected_world_id), wsha(check.expected_world_sha256), ssha(check.expected_snapshot_sha256), ghash(check.expected_scene_geometry_hash);
    planning::TeachingWorldRuntimeCheck next{};
    next.require_sim_phase1 = check.require_sim_phase1; next.require_fixture = check.require_fixture; next.require_clamp = check.require_clamp;
    next.now_monotonic_ns = check.now_monotonic_ns; next.max_age_ns = check.max_age_ns;
    next.expected_revision = check.expected_revision; next.expected_calibration_revision = check.expected_calibration_revision;
    next.required_object_ids = check.required_object_ids;
    if (verified_world_ && scene_ == &verified_world_->collision_view) { scene_ = nullptr; scene_ns_ = 0ULL; }
    exp_world_id_ = std::move(wid); exp_world_sha_ = std::move(wsha); exp_snap_sha_ = std::move(ssha); exp_geom_hash_ = std::move(ghash);
    world_check_ = std::move(next);
    world_check_.expected_world_id = exp_world_id_; world_check_.expected_world_sha256 = exp_world_sha_;
    world_check_.expected_snapshot_sha256 = exp_snap_sha_; world_check_.expected_scene_geometry_hash = exp_geom_hash_;
    scene_req_ = req; verified_world_ = std::move(world); world_sync_ns_ = runner_.CurrentTimeNs(); ++world_policy_gen_;
}
void HybridBurstOrchestrator::ClearVerifiedWorldPolicy() noexcept {
    if (verified_world_ && scene_ == &verified_world_->collision_view) { scene_ = nullptr; scene_ns_ = 0ULL; }
    scene_req_ = SceneRequirement::LEGACY_OPTIONAL; verified_world_.reset(); world_check_ = {};
    exp_world_id_.clear(); exp_world_sha_.clear(); exp_snap_sha_.clear(); exp_geom_hash_.clear(); world_sync_ns_ = 0ULL; ++world_policy_gen_;
}
planning::TeachingWorldRuntimeCheck HybridBurstOrchestrator::EffectiveWorldCheck() const {
    planning::TeachingWorldRuntimeCheck c = world_check_;
    c.expected_world_id = exp_world_id_; c.expected_world_sha256 = exp_world_sha_;
    c.expected_snapshot_sha256 = exp_snap_sha_; c.expected_scene_geometry_hash = exp_geom_hash_;
    if (c.now_monotonic_ns > 0ULL && runner_.IsConfigured()) {
        const uint64_t r_now = runner_.CurrentTimeNs();
        if (r_now >= world_sync_ns_) c.now_monotonic_ns = SatAddNs(c.now_monotonic_ns, r_now - world_sync_ns_);
        else c.now_monotonic_ns = (verified_world_ && verified_world_->captured_ns > 1ULL) ? 1ULL : 0ULL;
    }
    return c;
}
BurstPreflightContext HybridBurstOrchestrator::MakePreflightContext(const std::array<double, 11>& q_start) const {
    const uint64_t r_now = runner_.IsConfigured() ? runner_.CurrentTimeNs() : 0ULL;
    const uint64_t sc_now = SatAddNs(scene_ns_, r_now >= scene_sync_ns_ ? (r_now - scene_sync_ns_) : 0ULL);
    const bool hardened = (scene_req_ != SceneRequirement::LEGACY_OPTIONAL || verified_world_ != nullptr);
    BurstPreflightContext pctx{runner_.Package(), EffectiveTool(), q_start, jobs::RequiresT1SpeedCap(runner_.Mode()), payload_v_, payload_aj_,
                               &submit_rules_, hardened ? (verified_world_ ? &verified_world_->collision_view : nullptr) : scene_,
                               hardened ? 0ULL : sc_now, col_cfg_, zones_, has_pos_cfg_ ? &pos_cfg_ : nullptr};
    if (hardened) { pctx.scene_requirement = scene_req_; pctx.verified_world = verified_world_; pctx.world_check = EffectiveWorldCheck(); }
    return pctx;
}
OrchestratorStatus HybridBurstOrchestrator::ValidateWorldPolicyOrFault(const SourceSpanPod& sp, bool check_run_gen) {
    auto fail_world = [&](BurstPreflightStatus pst, planning::TeachingWorldStatus wst, const char* code, const char* det) {
        last_preflight_ = {}; last_preflight_.status = pst; last_preflight_.failed_stage = BurstPreflightStage::WORLD_VALIDATION;
        last_preflight_.offending_span = sp; last_preflight_.diagnostic_code = code; last_preflight_.detail = det; last_preflight_.world_status = wst;
        return FaultClosed(OrchestratorStatus::PREFLIGHT_REJECTED, code, det, sp);
    };
    if (check_run_gen && (run_hardened_ || scene_req_ != SceneRequirement::LEGACY_OPTIONAL || verified_world_) && world_policy_gen_ != run_world_gen_) {
        const bool dropped = (scene_req_ == SceneRequirement::LEGACY_OPTIONAL && !verified_world_);
        return fail_world(BurstPreflightStatus::WORLD_REJECTED,
                          dropped ? planning::TeachingWorldStatus::WORLD_REQUIRED : planning::TeachingWorldStatus::WORLD_REVISION_MISMATCH,
                          dropped ? "WORLD_POLICY_DROPPED" : "WORLD_REVISION_MISMATCH",
                          dropped ? "world_policy_dropped_mid_operation" : "world_policy_changed_since_burst_preflight");
    }
    if (scene_req_ == SceneRequirement::LEGACY_OPTIONAL && !verified_world_) return OrchestratorStatus::OK;
    if ((scene_req_ != SceneRequirement::LEGACY_OPTIONAL && scene_req_ != SceneRequirement::REQUIRED_VERIFIED_WORLD) ||
        (scene_req_ == SceneRequirement::LEGACY_OPTIONAL && verified_world_ != nullptr))
        return fail_world(BurstPreflightStatus::INVALID_CONFIG, planning::TeachingWorldStatus::WORLD_REQUIRED, "INVALID_SCENE_REQUIREMENT", "invalid_scene_requirement_policy");
    if (!verified_world_)
        return fail_world(BurstPreflightStatus::WORLD_REJECTED, planning::TeachingWorldStatus::WORLD_REQUIRED, "WORLD_REQUIRED", "verified_world_missing");
    const auto wst = planning::VerifyTeachingWorldHandle(verified_world_, EffectiveWorldCheck());
    if (wst != planning::TeachingWorldStatus::OK)
        return fail_world(BurstPreflightStatus::WORLD_REJECTED, wst, planning::ToString(wst), planning::ToString(wst));
    if (!planning::VerifyTeachingWorldDigestIntegrity(*verified_world_))
        return fail_world(BurstPreflightStatus::WORLD_REJECTED, planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "world_digest_integrity_failed");
    return OrchestratorStatus::OK;
}
OrchestratorStatus HybridBurstOrchestrator::SetDigitalOutputSafe(uint16_t pin, bool val) noexcept {
    if (pin < 1u || pin > 64u) return (last_status_ = OrchestratorStatus::INVALID_ARGUMENT);
    if (!jobs::AllowsManualDigitalOutput(runner_.Mode())) return (last_status_ = OrchestratorStatus::MODE_FORBIDDEN);
    if (IsBusyExecState(state_)) return (last_status_ = OrchestratorStatus::INVALID_STATE);
    const uint64_t bit = 1ULL << (pin - 1u);
    if (!submit_rules_.empty() && planning::AuditSharedOutputConflicts(bit, submit_rules_) != 0ULL) return (last_status_ = OrchestratorStatus::SUBMIT_IO_CONFLICT);
    dout_mask64_ = val ? (dout_mask64_ | bit) : (dout_mask64_ & ~bit); return (last_status_ = OrchestratorStatus::OK);
}
OrchestratorStatus HybridBurstOrchestrator::RequestArcStopSafe(bool kill_gas) noexcept {
    CutArcToPostFlowImmediate(kill_gas);
    if (seam_arc_open_ && !dry_run_) { paused_in_seam_ = true; weld_interrupt_acked_ = seam_overlap_restart_ready_ = false; }
    if ((state_ == OrchestratorState::RUNNING_BURST || state_ == OrchestratorState::WAITING_IO) && CancelWeldHoldToSaved(true)) return (last_status_ = OrchestratorStatus::OK);
    if (state_ == OrchestratorState::RUNNING_BURST && burst_tracker_->IsInitialized()) { burst_tracker_->TriggerStop2Brake(); stop2_for_pause_ = true; }
    else if (state_ == OrchestratorState::WAITING_IO) { StopRunnerToIdleClean(); state_ = OrchestratorState::PAUSED; }
    return (last_status_ = OrchestratorStatus::OK);
}
OrchestratorStatus HybridBurstOrchestrator::PrepareReturnBridge(const std::vector<BurstTrajectorySamplePod>& target_seam, std::vector<BurstTrajectorySamplePod>& out_bridge) {
    out_bridge.clear(); if (target_seam.empty() || !runner_.IsConfigured()) return OrchestratorStatus::OK;
    const auto q_now = runner_.CurrentAllJointPositions(); double max_diff = 0.0;
    for (int j = 0; j < runner_.Package().safety.num_joints; ++j) max_diff = std::max(max_diff, std::fabs(q_now[static_cast<std::size_t>(j)] - target_seam.front().q_rad[j]));
    if (max_diff <= 1.0e-4) return OrchestratorStatus::OK;
    MotionSegmentIr ret{}; ret.kind = MotionPrimitiveKind::PTP; ret.space = TargetSpaceKind::JOINT_RAD; ret.vel_scale = 0.25;
    ret.span = target_seam.front().span; ret.span.flags &= static_cast<uint8_t>(~kSpanFlagInsideSeam);
    for (int j = 0; j < runner_.Package().safety.num_joints; ++j) ret.target_q_rad[static_cast<std::size_t>(j)] = target_seam.front().q_rad[j];
    BurstPreflightResult rpf{};
    const auto pctx = MakePreflightContext(q_now);
    if (RunBurstPreflightPipeline(pctx, {ret}, rpf) != BurstPreflightStatus::OK) {
        last_preflight_ = rpf;
        const char* code = (rpf.failed_stage == BurstPreflightStage::WORLD_VALIDATION) ? rpf.diagnostic_code.c_str() : "RETURN_BCO_REJECTED";
        return FaultClosed(OrchestratorStatus::PREFLIGHT_REJECTED, code, rpf.detail, ret.span);
    }
    last_preflight_.is_t1_compatible = last_preflight_.is_t1_compatible && rpf.is_t1_compatible; out_bridge = std::move(rpf.samples); return OrchestratorStatus::OK;
}
OrchestratorStatus HybridBurstOrchestrator::RefillBurstWindow() {
    if (pushed_samples_ < active_samples_.size() && burst_tracker_->AvailableWindowSlots() >= 64u) {
        const std::size_t chunk = std::min<std::size_t>(burst_tracker_->AvailableWindowSlots(), active_samples_.size() - pushed_samples_);
        if (burst_tracker_->PushWindowSamples(active_samples_.data() + pushed_samples_, chunk, pushed_samples_ + chunk == active_samples_.size()) != BurstTrackerStatus::OK)
            return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WINDOW_REFILL_FAILED", "burst_window_refill_failed", active_span_);
        pushed_samples_ += chunk;
    }
    return OrchestratorStatus::OK;
}
OrchestratorStatus HybridBurstOrchestrator::StartTrackerWithActiveSamples(bool record_bstep, bool for_isr) {
    StopRunnerToIdleClean(); const auto tl = EffectiveTool(); robotcore::safety::SafetyConfig sc = runner_.Package().safety; sc.tcp_xyz_mm = tl.tcp_xyz_mm; sc.tcp_rpy_rad = tl.tcp_rpy_rad;
    const bool t1_ok = !jobs::RequiresT1SpeedCap(runner_.Mode()) || last_preflight_.is_t1_compatible; pushed_samples_ = last_trig_applied_ = 0u;
    if (burst_tracker_->Init(sc, runner_.CurrentAllJointPositions(), t1_ok, runner_.SpeedOverride(), record_bstep ? bstep_ring_.get() : nullptr) != BurstTrackerStatus::OK) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "TRACKER_INIT_FAILED", "burst_tracker_init_failed", active_samples_.front().span);
    const std::size_t n0 = std::min<std::size_t>(kBurstWindowCapacity, active_samples_.size());
    if (burst_tracker_->PushWindowSamples(active_samples_.data(), n0, n0 == active_samples_.size()) != BurstTrackerStatus::OK) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WINDOW_PUSH_FAILED", "window_push_failed", active_samples_.front().span);
    pushed_samples_ = n0;
    if (runner_.StartBurstStepTracking(*burst_tracker_, ir_.program_id) != jobs::MotionStatus::OK) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "START_TRACKING_FAILED", "runner_rejected_burst", active_samples_.front().span);
    isr_motion_active_ = for_isr; stop2_for_pause_ = false; active_span_ = active_samples_.front().span; state_ = for_isr ? OrchestratorState::ISR_ACTIVE : OrchestratorState::RUNNING_BURST; return (last_status_ = OrchestratorStatus::OK);
}
OrchestratorStatus HybridBurstOrchestrator::LaunchSamples(std::vector<BurstTrajectorySamplePod> samples, bool record_bstep, bool for_isr) {
    if (samples.empty() || !runner_.IsConfigured()) return FaultClosed(OrchestratorStatus::PREFLIGHT_REJECTED, "EMPTY_SAMPLES", "empty_samples", active_span_);
    if (for_isr && (arc_enable_cmd_ || seam_arc_open_ || weld_hold_launch_ || weld_crater_hold_)) { if (!dry_run_) isr_cut_live_seam_ = true; CutArcToPostFlowImmediate(false); (void)CancelWeldHoldToSaved(false); }
    active_samples_ = std::move(samples);
    if (!for_isr && !bridge_to_seam_active_ && seam_arc_open_ && pending_seam_ignite_ && !dry_run_) {
        StopRunnerToIdleClean(); pending_seam_ignite_ = false; active_span_ = active_samples_.front().span;
        if (runner_.SpeedOverride() <= 1.0e-6) { saved_burst_samples_ = std::move(active_samples_); active_samples_.clear(); paused_in_seam_ = true; weld_interrupt_acked_ = seam_overlap_restart_ready_ = false; pos_ret_ = {runner_.CurrentAllJointPositions(), 0.0, saved_burst_samples_.front().path_s_mm, active_span_, true}; state_ = OrchestratorState::PAUSED; return (last_status_ = OrchestratorStatus::OK); }
        if (const auto hs = StartStationaryWeldHold(); hs != OrchestratorStatus::OK) return hs;
        if (!burst_weld_->BeginSeamIgnition(weld_port_, weld_ctrl_, runner_.CurrentTimeNs(), active_recipe_, false, jobs::AllowsLiveWeldArc(runner_.Mode()))) { const auto fc = burst_weld_->FaultCode(); SyncWeldFlags(); return FaultClosed(fc == welding::WeldFaultCode::MODE_VIOLATION ? OrchestratorStatus::MODE_FORBIDDEN : OrchestratorStatus::MOTION_OR_WELD_FAULT, detail::BurstWeldStateMachine::FaultToOrchCode(fc), welding::ToString(fc), active_span_, fc); }
        SyncWeldFlags(); weld_hold_launch_ = true; isr_motion_active_ = stop2_for_pause_ = false; state_ = OrchestratorState::RUNNING_BURST; return (last_status_ = OrchestratorStatus::OK);
    }
    return StartTrackerWithActiveSamples(record_bstep, for_isr);
}
OrchestratorStatus HybridBurstOrchestrator::PreflightAndLaunchBurst(const std::vector<MotionSegmentIr>& segs, const SourceSpanPod& bspan, bool for_isr) {
    if (for_isr) {
        bridge_to_seam_active_ = false; if (arc_enable_cmd_ || seam_arc_open_ || weld_hold_launch_ || weld_crater_hold_) { if (!dry_run_) isr_cut_live_seam_ = true; CutArcToPostFlowImmediate(false); (void)CancelWeldHoldToSaved(false); }
        StopRunnerToIdleClean();
        if (!isr_motion_active_ && saved_burst_samples_.empty() && !active_samples_.empty() && burst_tracker_->IsInitialized() && !burst_tracker_->IsFinished()) {
            const double tau = std::max(0.0, burst_tracker_->CurrentTau());
            const auto i0 = std::min(active_samples_.size() - 1u, static_cast<std::size_t>(std::floor(tau)));
            pos_ret_ = {runner_.CurrentAllJointPositions(), tau, active_samples_[i0].path_s_mm, active_span_, true}; SliceRemainingFromPosRet();
        }
    }
    std::vector<welding::WeldRecipe> switches;
    for (const auto& s : segs) if (s.kind == MotionPrimitiveKind::ARC_SWITCH) {
        welding::WeldRecipe sw = detail::DefaultSafeBurstRecipe(s.recipe_id, runner_.Package().safety);
        if ((recipe_cb_ && !recipe_cb_(s.recipe_id, sw)) || (runner_.Package().safety.check_process && welding::ValidateWeldRecipe(sw, runner_.Package().safety) != welding::WeldStatus::OK))
            return FaultClosed(OrchestratorStatus::PREFLIGHT_REJECTED, "INVALID_ARCSWITCH_RECIPE", s.recipe_id, s.span);
        switches.push_back(std::move(sw));
    }
    if (const auto ws = ValidateWorldPolicyOrFault(bspan, true); ws != OrchestratorStatus::OK) return ws;
    const auto pctx = MakePreflightContext(runner_.CurrentAllJointPositions());
    if (RunBurstPreflightPipeline(pctx, segs, last_preflight_) != BurstPreflightStatus::OK) {
        const auto ost = (last_preflight_.failed_stage == BurstPreflightStage::P3_SUBMIT_IO_CONFLICT) ? OrchestratorStatus::SUBMIT_IO_CONFLICT : OrchestratorStatus::PREFLIGHT_REJECTED;
        return FaultClosed(ost, last_preflight_.diagnostic_code.c_str(), last_preflight_.detail, (last_preflight_.offending_span.line_no != 0u || last_preflight_.offending_span.node_id[0] != '\0') ? last_preflight_.offending_span : bspan);
    }
    if (!for_isr) burst_arc_switches_ = std::move(switches);
    return LaunchSamples(last_preflight_.samples, !for_isr, for_isr);
}
void HybridBurstOrchestrator::SliceRemainingFromPosRet() {
    if (bridge_to_seam_active_) { bridge_to_seam_active_ = false; return; }
    saved_burst_samples_.clear(); if (!pos_ret_.valid || active_samples_.empty()) return;
    const auto i0 = std::min(active_samples_.size() - 1u, static_cast<std::size_t>(std::floor(std::max(0.0, pos_ret_.tau_samples))));
    BurstTrajectorySamplePod head = active_samples_[i0];
    for (int j = 0; j < 11; ++j) { head.q_rad[j] = pos_ret_.q_rad[static_cast<std::size_t>(j)]; head.qd_rad_s[j] = head.qdd_rad_s2[j] = 0.0; }
    head.path_s_mm = pos_ret_.path_s_mm; head.trigger_set_mask64 = head.trigger_clr_mask64 = 0ULL; head.arc_switch_idx = -1;
    saved_burst_samples_.push_back(head); for (std::size_t k = i0 + 1u; k < active_samples_.size(); ++k) saved_burst_samples_.push_back(active_samples_[k]);
}
void HybridBurstOrchestrator::ApplyCrossedTriggers() noexcept {
    if (!burst_tracker_->IsInitialized() || active_samples_.empty()) return;
    const auto cur_idx = std::min(active_samples_.size() - 1u, static_cast<std::size_t>(std::floor(std::max(0.0, burst_tracker_->CurrentTau()))));
    while (last_trig_applied_ <= cur_idx && last_trig_applied_ < active_samples_.size()) {
        const auto& s = active_samples_[last_trig_applied_++]; dout_mask64_ = (dout_mask64_ | s.trigger_set_mask64) & ~s.trigger_clr_mask64;
        if (!isr_motion_active_ && !bridge_to_seam_active_ && s.arc_switch_idx >= 0 && static_cast<std::size_t>(s.arc_switch_idx) < burst_arc_switches_.size()) {
            active_recipe_ = burst_arc_switches_[static_cast<std::size_t>(s.arc_switch_idx)];
            if (seam_arc_open_ && !stop2_for_pause_) burst_weld_->UpdateRecipeLive(active_recipe_);
        }
    }
}
bool HybridBurstOrchestrator::CheckAndFireEdgeInterrupt() {
    int best_ti = -1; uint8_t best_prio = 255u; const uint8_t cur_prio = isr_stack_.empty() ? 255u : isr_stack_.back().prio;
    for (std::size_t i = 0; i < isr_table_.size(); ++i) {
        auto& e = isr_table_[i]; const bool lvl = GetInPin(e.in_pin), edge = e.armed && (e.last_pin_level != e.edge_val) && (lvl == e.edge_val);
        e.last_pin_level = lvl; if (edge && e.priority < best_prio && e.priority < cur_prio) { best_prio = e.priority; best_ti = static_cast<int>(i); }
    }
    if (best_ti < 0) return false;
    const auto& ent = isr_table_[static_cast<std::size_t>(best_ti)]; const int sidx = FindIsrIdx(ir_, ent.isr_subroutine);
    if (sidx < 0) { (void)FaultClosed(OrchestratorStatus::INVALID_ARGUMENT, "MISSING_ISR", ent.isr_subroutine, ent.decl_span); return true; }
    if (!call_stack_.empty()) { call_stack_.back().block_pc = isr_stack_.empty() ? pc_ : isr_stack_.back().pc; call_stack_.back().interrupted_burst = (state_ == OrchestratorState::RUNNING_BURST); }
    isr_stack_.push_back({sidx, ent.priority, 0u, {}});
    call_stack_.push_back({ir_.isr_subroutines[static_cast<std::size_t>(sidx)].name, 0u, ent.decl_depth, ir_.isr_subroutines[static_cast<std::size_t>(sidx)].decl_span, true, state_ == OrchestratorState::RUNNING_BURST});
    state_ = OrchestratorState::ISR_ACTIVE; return true;
}
OrchestratorStatus HybridBurstOrchestrator::AdvanceBlocks() {
    auto eval_cond = [&](const FlowConditionIr& c) -> bool {
        if (c.use_digital_in) return GetInPin(c.in_pin) == c.expected_val;
        if (!c.symbol.empty()) { const auto it = sym_int_.find(UpperStr(c.symbol)); const int64_t lhs = (it != sym_int_.end()) ? it->second : 0; return (c.less_than ? (lhs < c.rhs_int) : (lhs == c.rhs_int)) == c.expected_val; }
        return c.const_val;
    };
    for (std::size_t guard = 0; guard < 1024u; ++guard) {
        const bool in_isr = !isr_stack_.empty();
        auto& blocks = in_isr ? ir_.isr_subroutines[static_cast<std::size_t>(isr_stack_.back().sub_idx)].blocks : ir_.blocks;
        uint32_t& cur_pc = in_isr ? isr_stack_.back().pc : pc_; auto& lcounts = in_isr ? isr_stack_.back().loops : loop_counts_;
        if (cur_pc >= blocks.size()) {
            if (!in_isr) {
                if (seam_arc_open_) return FaultClosed(OrchestratorStatus::WELD_UNCLOSED_ARC, "WELD_UNCLOSED_ARC", "seam_not_closed_at_end", active_span_);
                StopRunnerToIdleClean(); state_ = OrchestratorState::COMPLETED; return (last_status_ = OrchestratorStatus::OK);
            }
            const bool had_burst = (call_stack_.size() >= 2u) && call_stack_[call_stack_.size() - 2u].interrupted_burst;
            call_stack_.pop_back(); isr_stack_.pop_back(); isr_motion_active_ = false;
            if (!isr_stack_.empty()) continue;
            if (const auto ws = ValidateWorldPolicyOrFault(saved_burst_samples_.empty() ? active_span_ : saved_burst_samples_.front().span, true); ws != OrchestratorStatus::OK) return ws;
            if (isr_cut_live_seam_) { isr_cut_live_seam_ = false; StopRunnerToIdleClean(); paused_in_seam_ = true; weld_interrupt_acked_ = seam_overlap_restart_ready_ = false; state_ = OrchestratorState::PAUSED; return (last_status_ = OrchestratorStatus::OK); }
            if (had_burst && !saved_burst_samples_.empty()) {
                std::vector<BurstTrajectorySamplePod> br; if (const auto st = PrepareReturnBridge(saved_burst_samples_, br); st != OrchestratorStatus::OK) return st;
                if (!br.empty()) { bridge_to_seam_active_ = true; burst_weld_->CutImmediate(weld_port_, weld_ctrl_, runner_.CurrentTimeNs(), true, false); SyncWeldFlags(); return LaunchSamples(std::move(br), true, false); }
                bridge_to_seam_active_ = false; auto rem = std::move(saved_burst_samples_); saved_burst_samples_.clear(); return LaunchSamples(std::move(rem), true, false);
            }
            if (had_burst && (runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE || weld_hold_launch_ || weld_crater_hold_)) { state_ = OrchestratorState::RUNNING_BURST; return (last_status_ = OrchestratorStatus::OK); }
            state_ = OrchestratorState::RUNNING_BURST; continue;
        }
        const IrBlock& blk = blocks[cur_pc]; active_span_ = blk.span;
        if (!call_stack_.empty()) { call_stack_.back().block_pc = cur_pc; call_stack_.back().span = blk.span; }
        if (blk.kind == IrBlockKind::MOTION_BURST) return PreflightAndLaunchBurst(blk.motion_segments, blk.span, in_isr);
        if ((blk.kind == IrBlockKind::IO_SYNC_BARRIER && blk.io_sync.op == IoSyncOpKind::SET_OUT) || (blk.kind == IrBlockKind::WELD_BARRIER && blk.weld.op == WeldBarrierOpKind::ARC_START) || blk.kind == IrBlockKind::PERCEPTION_CALL) {
            if (const auto ws = ValidateWorldPolicyOrFault(blk.span, true); ws != OrchestratorStatus::OK) return ws;
        }
        if (blk.kind == IrBlockKind::FLOW_BRANCH) {
            if (blk.branch.op == BranchOpKind::JUMP) { cur_pc = blk.branch.target_block; continue; }
            if (blk.branch.op == BranchOpKind::SWITCH_DISPATCH) {
                const auto it = sym_int_.find(UpperStr(blk.branch.switch_symbol)); const int64_t lhs = (it != sym_int_.end()) ? it->second : 0;
                uint32_t npc = blk.branch.false_block; for (const auto& sc : blk.branch.switch_cases) if (sc.value == lhs) { npc = sc.target_block; break; }
                if (npc > blocks.size()) return FaultClosed(OrchestratorStatus::INVALID_ARGUMENT, "INVALID_SWITCH_TARGET", "switch_target_out_of_range", blk.span);
                cur_pc = npc;
            } else if (blk.branch.op == BranchOpKind::WHILE_HEAD) {
                if (blk.branch.max_loop_iterations == 0u) return FaultClosed(OrchestratorStatus::LOOP_LIMIT_EXCEEDED, "UNBOUNDED_WHILE", "zero_loop_bound", blk.span);
                if (eval_cond(blk.branch.cond)) { if (++lcounts[cur_pc] > blk.branch.max_loop_iterations) return FaultClosed(OrchestratorStatus::LOOP_LIMIT_EXCEEDED, "LOOP_LIMIT_EXCEEDED", "while_cap_exceeded", blk.span); cur_pc = blk.branch.target_block; }
                else { lcounts[cur_pc] = 0u; cur_pc = blk.branch.false_block; }
            } else cur_pc = eval_cond(blk.branch.cond) ? blk.branch.target_block : blk.branch.false_block;
        } else if (blk.kind == IrBlockKind::IO_SYNC_BARRIER) {
            if (blk.io_sync.op == IoSyncOpKind::SET_OUT) {
                if (blk.io_sync.pin == 0u || blk.io_sync.pin > 64u) return FaultClosed(OrchestratorStatus::INVALID_ARGUMENT, "BAD_OUT_PIN", "pin_range", blk.span);
                const uint64_t bit = 1ULL << (blk.io_sync.pin - 1u);
                if (!submit_rules_.empty() && planning::AuditSharedOutputConflicts(bit, submit_rules_) != 0ULL) return FaultClosed(OrchestratorStatus::SUBMIT_IO_CONFLICT, "SUBMIT_IO_CONFLICT", "set_out_conflicts_with_sps_sub", blk.span);
                dout_mask64_ = blk.io_sync.val ? (dout_mask64_ | bit) : (dout_mask64_ & ~bit); ++cur_pc;
            } else if (blk.io_sync.op == IoSyncOpKind::WAIT_FOR_IN && GetInPin(blk.io_sync.pin) == blk.io_sync.val) {
                ++cur_pc;
            } else {
                wait_is_pin_ = (blk.io_sync.op == IoSyncOpKind::WAIT_FOR_IN); wait_pin_ = blk.io_sync.pin; wait_val_ = blk.io_sync.val;
                const double raw_sec = wait_is_pin_ ? blk.io_sync.timeout_sec : blk.io_sync.wait_sec;
                if (!std::isfinite(raw_sec) || raw_sec < 0.0 || raw_sec > 86400.0) return FaultClosed(OrchestratorStatus::INVALID_ARGUMENT, "INVALID_WAIT_DURATION", "non_finite_or_out_of_range_wait_sec", blk.span);
                const double sec = wait_is_pin_ ? std::max(0.001, raw_sec) : raw_sec; if (!wait_is_pin_ && sec <= 0.0) { ++cur_pc; continue; }
                if (seam_arc_open_ && !dry_run_ && (burst_weld_->IsArcCmdOn() || burst_weld_->IsGasOn()) && runner_.State() == jobs::RunnerState::IDLE) { if (const auto hs = StartStationaryWeldHold(); hs != OrchestratorStatus::OK) return hs; }
                wait_deadline_ns_ = SatAddNs(runner_.CurrentTimeNs(), static_cast<uint64_t>(sec * 1.0e9)); state_ = OrchestratorState::WAITING_IO; return (last_status_ = OrchestratorStatus::OK);
            }
        } else if (blk.kind == IrBlockKind::WELD_BARRIER) {
            if (blk.weld.op == WeldBarrierOpKind::ARC_START) {
                if (!dry_run_ && !jobs::AllowsLiveWeldArc(runner_.Mode())) return FaultClosed(OrchestratorStatus::MODE_FORBIDDEN, "ARC_FORBIDDEN_IN_MANUAL", "live_arc_requires_auto_or_dry_run", blk.span, welding::WeldFaultCode::MODE_VIOLATION);
                if (!dry_run_ && runner_.SpeedOverride() <= 1.0e-6) return FaultClosed(OrchestratorStatus::INVALID_STATE, "ZERO_OVERRIDE_LIVE_ARC_FORBIDDEN", "cannot_ignite_arc_at_zero_override", blk.span, welding::WeldFaultCode::FEED_HOLD_ABORT);
                welding::WeldRecipe r = blk.weld.has_inline_recipe ? blk.weld.inline_recipe : detail::DefaultSafeBurstRecipe(blk.weld.recipe_id, runner_.Package().safety);
                if ((!blk.weld.has_inline_recipe && recipe_cb_ && !recipe_cb_(blk.weld.recipe_id, r)) || (runner_.Package().safety.check_process && welding::ValidateWeldRecipe(r, runner_.Package().safety) != welding::WeldStatus::OK))
                    return FaultClosed(OrchestratorStatus::PREFLIGHT_REJECTED, "INVALID_WELD_RECIPE", blk.weld.recipe_id, blk.span);
                welding::WeldFaultCode sfc = welding::WeldFaultCode::NONE;
                if (!burst_weld_->ValidateStartFeedback(weld_port_, runner_.CurrentTimeNs(), r.stale_feedback_ns, dry_run_, sfc))
                    return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, detail::BurstWeldStateMachine::FaultToOrchCode(sfc), welding::ToString(sfc), blk.span, sfc);
                active_recipe_ = r; seam_arc_open_ = true; pending_seam_ignite_ = !dry_run_;
                if (dry_run_) (void)burst_weld_->BeginSeamIgnition(weld_port_, weld_ctrl_, runner_.CurrentTimeNs(), active_recipe_, true, false);
                SyncWeldFlags(); ++cur_pc;
            } else {
                pending_seam_ignite_ = false; if (in_isr) { CutArcToPostFlowImmediate(false); seam_arc_open_ = false; ++cur_pc; continue; }
                if (!dry_run_ && burst_weld_->State() == welding::WeldState::ARC_ACTIVE && active_recipe_.crater_fill_ns > 0ULL) { if (const auto hs = StartStationaryWeldHold(); hs != OrchestratorStatus::OK) return hs; }
                burst_weld_->RequestNormalArcEnd(weld_port_, weld_ctrl_, runner_.CurrentTimeNs(), !dry_run_ && jobs::AllowsLiveWeldArc(runner_.Mode())); SyncWeldFlags();
                if (burst_weld_->State() == welding::WeldState::FAULT_LATCHED) { const auto fc = burst_weld_->FaultCode(); return FaultClosed(fc == welding::WeldFaultCode::MODE_VIOLATION ? OrchestratorStatus::MODE_FORBIDDEN : OrchestratorStatus::MOTION_OR_WELD_FAULT, detail::BurstWeldStateMachine::FaultToOrchCode(fc), welding::ToString(fc), blk.span, fc); }
                if (burst_weld_->IsHoldingForCrater()) { weld_crater_hold_ = true; state_ = OrchestratorState::RUNNING_BURST; return (last_status_ = OrchestratorStatus::OK); }
                StopRunnerToIdleClean(); seam_arc_open_ = false; ++cur_pc;
            }
        } else if (blk.kind == IrBlockKind::PERCEPTION_CALL) {
            if (perception_cb_ && !perception_cb_(blk.perception)) return FaultClosed(OrchestratorStatus::PERCEPTION_FAILED, "PERCEPTION_CALL_FAILED", blk.perception.target_id, blk.span);
            ++cur_pc;
        } else if (blk.kind == IrBlockKind::INTERRUPT_CONTROL) {
            const auto op = blk.interrupt.op;
            if (op == InterruptOpKind::DECL) {
                if (FindIsrIdx(ir_, blk.interrupt.isr_subroutine) < 0) return FaultClosed(OrchestratorStatus::INVALID_ARGUMENT, "MISSING_ISR_SUB", blk.interrupt.isr_subroutine, blk.span);
                InterruptTableEntry ent{blk.interrupt.priority, blk.interrupt.in_pin, blk.interrupt.edge_val, false, GetInPin(blk.interrupt.in_pin), static_cast<uint32_t>(call_stack_.empty() ? 0u : call_stack_.size() - 1u), blk.interrupt.isr_subroutine, blk.span};
                bool upd = false; for (auto& e : isr_table_) if (e.priority == ent.priority) { e = ent; upd = true; break; }
                if (!upd) isr_table_.push_back(std::move(ent));
                ++cur_pc; continue;
            }
            if (op == InterruptOpKind::ON || op == InterruptOpKind::OFF) {
                for (auto& e : isr_table_) if (e.priority == blk.interrupt.priority) { e.armed = (op == InterruptOpKind::ON); e.last_pin_level = GetInPin(e.in_pin); }
                ++cur_pc; continue;
            }
            if (!in_isr || call_stack_.size() < 2u || !call_stack_.back().is_isr) return FaultClosed(OrchestratorStatus::ILLEGAL_ISR_RESUME, "ISR_ONLY_OP", "brake_or_resume_outside_isr", blk.span);
            if (op == InterruptOpKind::BRAKE || op == InterruptOpKind::BRAKE_F) {
                if (seam_arc_open_ || arc_enable_cmd_ || weld_hold_launch_ || weld_crater_hold_) { if (!dry_run_) isr_cut_live_seam_ = true; CutArcToPostFlowImmediate(false); (void)CancelWeldHoldToSaved(false); }
                ++cur_pc;
                if (runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE && burst_tracker_->IsInitialized() && !isr_motion_active_) { burst_tracker_->TriggerStop2Brake(); state_ = OrchestratorState::ISR_BRAKING; return (last_status_ = OrchestratorStatus::OK); }
                if (!pos_ret_.valid) { pos_ret_ = {runner_.CurrentAllJointPositions(), 0.0, 0.0, active_span_, true}; } continue;
            }
            if (op == InterruptOpKind::KRL_ISR_RESUME) {
                CutArcToPostFlowImmediate(false); StopRunnerToIdleClean();
                const uint32_t target_depth = call_stack_.back().decl_depth; const bool was_crater = weld_crater_hold_;
                while (call_stack_.size() > target_depth + 1u) { if (call_stack_.back().is_isr && !isr_stack_.empty()) isr_stack_.pop_back(); call_stack_.pop_back(); }
                isr_motion_active_ = isr_cut_live_seam_ = paused_in_seam_ = weld_hold_launch_ = weld_crater_hold_ = bridge_to_seam_active_ = false; saved_burst_samples_.clear(); active_samples_.clear(); burst_arc_switches_.clear();
                if (!isr_stack_.empty()) { ++isr_stack_.back().pc; state_ = OrchestratorState::ISR_ACTIVE; continue; }
                pc_ = call_stack_.empty() ? static_cast<uint32_t>(ir_.blocks.size()) : (call_stack_.back().block_pc + 1u);
                if (seam_arc_open_) { seam_arc_open_ = false; if (!was_crater) while (pc_ < ir_.blocks.size()) { if (ir_.blocks[pc_].kind == IrBlockKind::WELD_BARRIER && ir_.blocks[pc_].weld.op == WeldBarrierOpKind::ARC_END) { ++pc_; break; } ++pc_; } }
                state_ = OrchestratorState::RUNNING_BURST; continue;
            }
            continue;
        }
        if (step_mode_ == StepExecMode::ISTEP && !in_isr) {
            if (seam_arc_open_ && (arc_enable_cmd_ || burst_weld_->IsGasOn()) && !dry_run_) { CutArcToPostFlowImmediate(false); paused_in_seam_ = true; weld_interrupt_acked_ = seam_overlap_restart_ready_ = false; }
            StopRunnerToIdleClean(); state_ = OrchestratorState::PAUSED; return (last_status_ = OrchestratorStatus::OK);
        }
    }
    return FaultClosed(OrchestratorStatus::LOOP_LIMIT_EXCEEDED, "STEP_GUARD_EXCEEDED", "excessive_transitions", active_span_);
}
OrchestratorStatus HybridBurstOrchestrator::StartProgram() {
    if (IsHwOrCellStopped(runner_, ext_stop_latched_)) return (last_status_ = OrchestratorStatus::MOTION_OR_WELD_FAULT);
    if ((runner_.Mode() == jobs::OperationMode::MANUAL_T2 && !dry_run_) || !runner_.IsModeMotionPermitted()) return (last_status_ = OrchestratorStatus::MODE_FORBIDDEN);
    if (step_mode_ == StepExecMode::BSTEP || (state_ != OrchestratorState::READY && state_ != OrchestratorState::LOADED_BCO_REQUIRED)) return (last_status_ = OrchestratorStatus::INVALID_STATE);
    if (!bco_complete_ || !bstep_ring_->CanStartForward()) return (last_status_ = OrchestratorStatus::BCO_REQUIRED);
    SourceSpanPod start_sp = active_span_;
    if (pc_ < ir_.blocks.size() && ir_.blocks[pc_].kind == IrBlockKind::MOTION_BURST && !ir_.blocks[pc_].motion_segments.empty() &&
        start_sp.line_no == 0u && start_sp.node_id[0] == '\0')
        start_sp = ir_.blocks[pc_].motion_segments.front().span;
    if (const auto ws = ValidateWorldPolicyOrFault(start_sp, false); ws != OrchestratorStatus::OK) return ws;
    run_hardened_ = (scene_req_ != SceneRequirement::LEGACY_OPTIONAL || verified_world_ != nullptr); run_world_gen_ = world_policy_gen_;
    bstep_ring_->NotifyOperationMode(runner_.Mode()); call_stack_ = {{ir_.module_table.empty() ? "MAIN" : ir_.module_table.front(), pc_, 0u, active_span_, false, false}};
    fault_code_.clear(); fault_detail_.clear(); return AdvanceBlocks();
}
OrchestratorStatus HybridBurstOrchestrator::IpcPauseJob() {
    if (state_ == OrchestratorState::PAUSED) return (last_status_ = OrchestratorStatus::OK);
    if (state_ != OrchestratorState::RUNNING_BURST && state_ != OrchestratorState::WAITING_IO) return (last_status_ = OrchestratorStatus::INVALID_STATE);
    if (seam_arc_open_ && !dry_run_) { CutArcToPostFlowImmediate(false); paused_in_seam_ = true; weld_interrupt_acked_ = seam_overlap_restart_ready_ = false; }
    if (CancelWeldHoldToSaved(true)) return (last_status_ = OrchestratorStatus::OK);
    if (state_ == OrchestratorState::WAITING_IO) { StopRunnerToIdleClean(); state_ = OrchestratorState::PAUSED; return (last_status_ = OrchestratorStatus::OK); }
    burst_tracker_->TriggerStop2Brake(); stop2_for_pause_ = true; return (last_status_ = OrchestratorStatus::OK);
}
OrchestratorStatus HybridBurstOrchestrator::IpcResumeJob() {
    if (state_ != OrchestratorState::PAUSED) return (last_status_ = OrchestratorStatus::INVALID_STATE);
    if (IsHwOrCellStopped(runner_, ext_stop_latched_)) return (last_status_ = OrchestratorStatus::MOTION_OR_WELD_FAULT);
    if ((runner_.Mode() == jobs::OperationMode::MANUAL_T2 && !dry_run_) || !runner_.IsModeMotionPermitted()) return (last_status_ = OrchestratorStatus::MODE_FORBIDDEN);
    if (!bco_complete_ || !bstep_ring_->CanStartForward()) return (last_status_ = OrchestratorStatus::BCO_REQUIRED);
    const bool need_seam_ignite = (paused_in_seam_ || pending_seam_ignite_) && seam_arc_open_ && !dry_run_;
    if (paused_in_seam_ && !weld_interrupt_acked_) return (last_status_ = OrchestratorStatus::WELD_INTERRUPT_ACK_REQUIRED);
    if (paused_in_seam_ && !dry_run_ && !seam_overlap_restart_ready_) return (last_status_ = OrchestratorStatus::SEAM_OVERLAP_RESTART_REQUIRED);
    if (need_seam_ignite && !jobs::AllowsLiveWeldArc(runner_.Mode())) return (last_status_ = OrchestratorStatus::MODE_FORBIDDEN);
    if (need_seam_ignite && runner_.SpeedOverride() <= 1.0e-6) return (last_status_ = OrchestratorStatus::INVALID_STATE);
    if (const auto ws = ValidateWorldPolicyOrFault(active_span_, true); ws != OrchestratorStatus::OK) return ws;
    welding::WeldFaultCode rfc = welding::WeldFaultCode::NONE;
    if (need_seam_ignite && !burst_weld_->ValidateStartFeedback(weld_port_, runner_.CurrentTimeNs(), active_recipe_.stale_feedback_ns, false, rfc))
        return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, detail::BurstWeldStateMachine::FaultToOrchCode(rfc), welding::ToString(rfc), active_span_, rfc);
    if (!saved_burst_samples_.empty()) {
        std::vector<BurstTrajectorySamplePod> bridge; if (const auto st = PrepareReturnBridge(saved_burst_samples_, bridge); st != OrchestratorStatus::OK) return st;
        paused_in_seam_ = false; if (need_seam_ignite) pending_seam_ignite_ = true;
        if (!bridge.empty()) { bridge_to_seam_active_ = true; burst_weld_->CutImmediate(weld_port_, weld_ctrl_, runner_.CurrentTimeNs(), true, false); SyncWeldFlags(); return LaunchSamples(std::move(bridge), true, false); }
        bridge_to_seam_active_ = false; auto rem = std::move(saved_burst_samples_); saved_burst_samples_.clear(); return LaunchSamples(std::move(rem), true, false);
    }
    const bool was_paused_seam = paused_in_seam_; paused_in_seam_ = false; if (need_seam_ignite) pending_seam_ignite_ = true;
    const auto st = AdvanceBlocks(); if (st != OrchestratorStatus::OK && was_paused_seam && state_ == OrchestratorState::PAUSED) paused_in_seam_ = true;
    return st;
}
BstepStatus HybridBurstOrchestrator::StepBackwardHoldLease(uint64_t requested_lease_ns, double speed_mm_s) {
    if (!runner_.IsConfigured() || IsBusyExecState(state_) || state_ == OrchestratorState::WAITING_IO || state_ == OrchestratorState::FAULTED) return BstepStatus::INVALID_ARGUMENT;
    if (!jobs::AllowsBstep(runner_.Mode())) { ReleaseBackwardHold(); return BstepStatus::MODE_FORBIDDEN; }
    if (IsHwOrCellStopped(runner_, ext_stop_latched_) || requested_lease_ns == 0ULL || requested_lease_ns > kMaxBstepDeadmanLeaseNs) { if (IsHwOrCellStopped(runner_, ext_stop_latched_)) ReleaseBackwardHold(); return BstepStatus::INVALID_ARGUMENT; }
    const auto sc_tl = MakeBstepSafety(runner_, EffectiveTool());
    const bool start_new = !bstep_streaming_ || runner_.State() == jobs::RunnerState::IDLE;
    if (const auto pv = bstep_ring_->ValidateBackwardStepPreconditions(sc_tl, runner_.Mode(), !arc_enable_cmd_, speed_mm_s, start_new ? runner_.CurrentAllJointPositions() : bstep_last_q_); pv != BstepStatus::OK) { ReleaseBackwardHold(); return pv; }
    if (start_new) { StopRunnerToIdleClean(); bstep_last_q_ = runner_.CurrentAllJointPositions(); }
    if (const auto lr = bstep_ring_->RenewDeadmanLease(runner_.CurrentTimeNs(), requested_lease_ns); lr != BstepStatus::OK) return lr;
    if (!start_new && (bstep_tracker_->IsFinalBatchPushed() || bstep_tracker_->WindowCount() >= 6u)) { bstep_speed_mm_s_ = speed_mm_s; return BstepStatus::OK; }
    BackwardStepOutput probe{};
    if (const auto st = bstep_ring_->StepBackward1ms(sc_tl, runner_.Mode(), !arc_enable_cmd_, runner_.CurrentTimeNs(), speed_mm_s, true, bstep_last_q_, probe); st != BstepStatus::OK) { if (st == BstepStatus::AT_TRACE_START && !start_new) (void)bstep_tracker_->PushWindowSamples(nullptr, 0u, true); else ReleaseBackwardHold(); return st; }
    bstep_speed_mm_s_ = speed_mm_s; active_span_ = probe.active_span; const auto q0 = bstep_last_q_; bstep_last_q_ = probe.q_cmd;
    const auto s1 = MakeBstepPod(probe, start_new ? (bstep_cum_s_ = 0.05) : (bstep_cum_s_ += 0.05));
    if (start_new) {
        BurstTrajectorySamplePod pair[2]{{}, s1}; pair[0].span = probe.active_span; for (int j = 0; j < 11; ++j) pair[0].q_rad[j] = q0[static_cast<std::size_t>(j)];
        if (bstep_tracker_->Init(sc_tl, q0, true, 1.0, nullptr) != BurstTrackerStatus::OK || bstep_tracker_->PushWindowSamples(pair, 2u, probe.exact_stop_reached) != BurstTrackerStatus::OK || runner_.StartBurstStepTracking(*bstep_tracker_, "bstep") != jobs::MotionStatus::OK) { ReleaseBackwardHold(); return BstepStatus::INVALID_ARGUMENT; }
        bstep_streaming_ = true;
    } else if (bstep_tracker_->PushWindowSamples(&s1, 1u, probe.exact_stop_reached) != BurstTrackerStatus::OK) { ReleaseBackwardHold(); return BstepStatus::INVALID_ARGUMENT; }
    return BstepStatus::OK;
}
void HybridBurstOrchestrator::ReleaseBackwardHold() noexcept { bstep_ring_->ReleaseDeadman(); if (bstep_streaming_) { bstep_streaming_ = false; StopRunnerToIdleClean(); } }
OrchestratorStatus HybridBurstOrchestrator::StepTick1ms() {
    bstep_ring_->NotifyOperationMode(runner_.Mode());
    if (IsHwOrCellStopped(runner_, ext_stop_latched_) && (IsBusyExecState(state_) || state_ == OrchestratorState::WAITING_IO || arc_enable_cmd_ || bstep_streaming_)) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "CELL_OR_HW_SAFETY_FAULT", "estop_drive_or_stop_latch", active_span_, welding::WeldFaultCode::MOTION_SAFETY_FAULT);
    auto mode_il_ok = [&]() noexcept { return runner_.IsModeMotionPermitted() && !(runner_.Mode() == jobs::OperationMode::MANUAL_T2 && !dry_run_); };
    if ((!mode_il_ok() && (IsBusyExecState(state_) || state_ == OrchestratorState::WAITING_IO || arc_enable_cmd_)) || (arc_enable_cmd_ && (dry_run_ || !jobs::AllowsLiveWeldArc(runner_.Mode())))) return FaultClosed(OrchestratorStatus::MODE_FORBIDDEN, "CELL_MODE_INTERLOCK_LOST", "mode_interlock_or_t2_dry_run_violated", active_span_, welding::WeldFaultCode::MODE_VIOLATION);
    if (bstep_streaming_) {
        if (!bstep_ring_->Snapshot(runner_.CurrentTimeNs()).lease_active) { ReleaseBackwardHold(); (void)StepBurstWeldTick(true); return last_status_; }
        if (!bstep_tracker_->IsFinalBatchPushed() && bstep_tracker_->WindowCount() < 6u && !bstep_tracker_->IsFinished()) {
            BackwardStepOutput bout{}; const auto bst = bstep_ring_->StepBackward1ms(MakeBstepSafety(runner_, EffectiveTool()), runner_.Mode(), !arc_enable_cmd_, runner_.CurrentTimeNs(), bstep_speed_mm_s_, true, bstep_last_q_, bout);
            if (bst == BstepStatus::AT_TRACE_START) (void)bstep_tracker_->PushWindowSamples(nullptr, 0u, true);
            else if (bst != BstepStatus::OK) { ReleaseBackwardHold(); (void)StepBurstWeldTick(true); return last_status_; }
            else { bstep_last_q_ = bout.q_cmd; active_span_ = bout.active_span; const auto smp = MakeBstepPod(bout, bstep_cum_s_ += 0.05); if (bstep_tracker_->PushWindowSamples(&smp, 1u, bout.exact_stop_reached) != BurstTrackerStatus::OK) { ReleaseBackwardHold(); (void)StepBurstWeldTick(true); return last_status_; } }
        }
        if (runner_.StepCycle() != jobs::MotionStatus::OK) { ReleaseBackwardHold(); return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "BSTEP_STEP_FAULT", "runner_shield_fault_during_bstep", active_span_); }
        if (runner_.State() == jobs::RunnerState::IDLE) { bstep_streaming_ = false; } (void)StepBurstWeldTick(true); return last_status_;
    }
    if (state_ == OrchestratorState::WAITING_IO) {
        if (arc_enable_cmd_ && runner_.State() != jobs::RunnerState::TRAJECTORY_ACTIVE) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WELD_FEED_HOLD_ABORT", "external_hold_stop_during_wait", active_span_, welding::WeldFaultCode::FEED_HOLD_ABORT);
        if (runner_.StepCycle() != jobs::MotionStatus::OK) { return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WAIT_IO_CYCLE_FAULT", "runner_fault_during_wait", active_span_); } if (!mode_il_ok()) return FaultClosed(OrchestratorStatus::MODE_FORBIDDEN, "CELL_MODE_INTERLOCK_LOST", "mode_interlock_lost_in_wait", active_span_, welding::WeldFaultCode::MODE_VIOLATION);
        if (const auto ws = StepBurstWeldTick(); ws != OrchestratorStatus::OK) { return ws; } if (CheckAndFireEdgeInterrupt()) return AdvanceBlocks();
        const bool in_isr = !isr_stack_.empty(); uint32_t& cur_pc = in_isr ? isr_stack_.back().pc : pc_;
        if (wait_is_pin_ && GetInPin(wait_pin_) == wait_val_) { if (const auto ws = ValidateWorldPolicyOrFault(active_span_, true); ws != OrchestratorStatus::OK) return ws; ++cur_pc; state_ = in_isr ? OrchestratorState::ISR_ACTIVE : OrchestratorState::RUNNING_BURST; return AdvanceBlocks(); }
        if (runner_.CurrentTimeNs() >= wait_deadline_ns_) { if (wait_is_pin_) return FaultClosed(OrchestratorStatus::IO_WAIT_TIMEOUT, "IO_WAIT_TIMEOUT", "wait_for_in_timeout", active_span_); if (const auto ws = ValidateWorldPolicyOrFault(active_span_, true); ws != OrchestratorStatus::OK) return ws; ++cur_pc; state_ = in_isr ? OrchestratorState::ISR_ACTIVE : OrchestratorState::RUNNING_BURST; return AdvanceBlocks(); }
        return (last_status_ = OrchestratorStatus::OK);
    }
    if (state_ == OrchestratorState::ISR_BRAKING) {
        if (const auto rf = RefillBurstWindow(); rf != OrchestratorStatus::OK) return rf;
        if (runner_.StepCycle() != jobs::MotionStatus::OK) { return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "ISR_BRAKE_FAULT", "runner_fault_during_stop2", active_span_); } if (!mode_il_ok()) return FaultClosed(OrchestratorStatus::MODE_FORBIDDEN, "CELL_MODE_INTERLOCK_LOST", "mode_interlock_lost_in_isr_brake", active_span_, welding::WeldFaultCode::MODE_VIOLATION);
        (void)StepBurstWeldTick(true);
        if (burst_tracker_->IsStop2Settled()) { pos_ret_ = burst_tracker_->PosRet(); SliceRemainingFromPosRet(); StopRunnerToIdleClean(); state_ = OrchestratorState::ISR_ACTIVE; return AdvanceBlocks(); }
        return (last_status_ = OrchestratorStatus::OK);
    }
    if (state_ == OrchestratorState::RUNNING_BURST && (weld_hold_launch_ || weld_crater_hold_)) {
        if (CheckAndFireEdgeInterrupt()) { return AdvanceBlocks(); } if (runner_.SpeedOverride() <= 1.0e-6) return IpcPauseJob();
        if (runner_.State() != jobs::RunnerState::TRAJECTORY_ACTIVE) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WELD_FEED_HOLD_ABORT", "external_hold_stop_during_weld_hold", active_span_, welding::WeldFaultCode::FEED_HOLD_ABORT);
        if (runner_.StepCycle() != jobs::MotionStatus::OK) { return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "BURST_STEP_FAULT", "runner_shield_fault", active_span_, welding::WeldFaultCode::MOTION_SAFETY_FAULT); } if (!mode_il_ok()) return FaultClosed(OrchestratorStatus::MODE_FORBIDDEN, "CELL_MODE_INTERLOCK_LOST", "mode_interlock_lost_in_cycle", active_span_, welding::WeldFaultCode::MODE_VIOLATION);
        if (runner_.State() != jobs::RunnerState::TRAJECTORY_ACTIVE) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WELD_FEED_HOLD_ABORT", "runner_left_active_during_weld_hold", active_span_, welding::WeldFaultCode::FEED_HOLD_ABORT);
        if (const auto ws = StepBurstWeldTick(); ws != OrchestratorStatus::OK) return ws;
        if (weld_hold_launch_ && burst_weld_->State() == welding::WeldState::ARC_ACTIVE) { if (const auto ws = ValidateWorldPolicyOrFault(active_span_, true); ws != OrchestratorStatus::OK) return ws; weld_hold_launch_ = false; return StartTrackerWithActiveSamples(true, false); }
        if (weld_crater_hold_ && !burst_weld_->IsHoldingForCrater()) { StopRunnerToIdleClean(); weld_crater_hold_ = seam_arc_open_ = false; ++pc_; return AdvanceBlocks(); }
        return (last_status_ = OrchestratorStatus::OK);
    }
    if (state_ == OrchestratorState::RUNNING_BURST || (state_ == OrchestratorState::ISR_ACTIVE && isr_motion_active_)) {
        if (!stop2_for_pause_ && CheckAndFireEdgeInterrupt()) return AdvanceBlocks();
        if (state_ == OrchestratorState::RUNNING_BURST && !bridge_to_seam_active_ && !stop2_for_pause_ && (arc_enable_cmd_ || burst_weld_->IsGasOn()) && !dry_run_) { if (runner_.SpeedOverride() <= 1.0e-6) return IpcPauseJob(); if (runner_.State() != jobs::RunnerState::TRAJECTORY_ACTIVE && !burst_tracker_->IsFinished()) return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "WELD_FEED_HOLD_ABORT", "external_hold_stop_during_seam", active_span_, welding::WeldFaultCode::FEED_HOLD_ABORT); }
        if (const auto rf = RefillBurstWindow(); rf != OrchestratorStatus::OK) return rf;
        if (runner_.StepCycle() != jobs::MotionStatus::OK) { return FaultClosed(OrchestratorStatus::MOTION_OR_WELD_FAULT, "BURST_STEP_FAULT", "runner_shield_fault", active_span_); } if (!mode_il_ok()) return FaultClosed(OrchestratorStatus::MODE_FORBIDDEN, "CELL_MODE_INTERLOCK_LOST", "mode_interlock_lost_in_cycle", active_span_, welding::WeldFaultCode::MODE_VIOLATION);
        ApplyCrossedTriggers(); active_span_ = burst_tracker_->ActiveSpan();
        if (const auto ws = StepBurstWeldTick(bridge_to_seam_active_ || isr_motion_active_ || stop2_for_pause_); ws != OrchestratorStatus::OK) return ws;
        if (stop2_for_pause_ && burst_tracker_->IsStop2Settled()) { pos_ret_ = burst_tracker_->PosRet(); SliceRemainingFromPosRet(); stop2_for_pause_ = false; StopRunnerToIdleClean(); state_ = OrchestratorState::PAUSED; return (last_status_ = OrchestratorStatus::OK); }
        if (runner_.State() == jobs::RunnerState::IDLE || burst_tracker_->IsFinished()) {
            StopRunnerToIdleClean();
            if (isr_motion_active_) { isr_motion_active_ = false; if (!isr_stack_.empty()) ++isr_stack_.back().pc; return AdvanceBlocks(); }
            if (bridge_to_seam_active_) { bridge_to_seam_active_ = false; active_samples_.clear(); auto rem = std::move(saved_burst_samples_); saved_burst_samples_.clear(); if (const auto ws = ValidateWorldPolicyOrFault(rem.empty() ? active_span_ : rem.front().span, true); ws != OrchestratorStatus::OK) return ws; return rem.empty() ? AdvanceBlocks() : LaunchSamples(std::move(rem), true, false); }
            active_samples_.clear(); ++pc_;
            if (step_mode_ == StepExecMode::MSTEP || step_mode_ == StepExecMode::ISTEP) { if (seam_arc_open_ && (arc_enable_cmd_ || burst_weld_->IsGasOn()) && !dry_run_) { CutArcToPostFlowImmediate(false); paused_in_seam_ = true; weld_interrupt_acked_ = seam_overlap_restart_ready_ = false; } state_ = OrchestratorState::PAUSED; return (last_status_ = OrchestratorStatus::OK); }
            return AdvanceBlocks();
        }
        return (last_status_ = OrchestratorStatus::OK);
    }
    if (postflow_hold_) { (void)runner_.StepCycle(); (void)StepBurstWeldTick(true); }
    return last_status_;
}
OrchestratorStatus HybridBurstOrchestrator::RunUntilBlockedOrDone(uint64_t max_ticks) {
    for (uint64_t t = 0; t < max_ticks; ++t) {
        if (!IsBusyExecState(state_) && state_ != OrchestratorState::WAITING_IO && !postflow_hold_) break;
        if (const auto st = StepTick1ms(); st != OrchestratorStatus::OK) return st;
    }
    return last_status_;
}
OrchestratorSnapshot HybridBurstOrchestrator::Snapshot() const {
    return {state_, step_mode_, last_status_, pc_, active_span_, pos_ret_, ir_.program_id, fault_code_, fault_detail_, bco_complete_, dry_run_, arc_enable_cmd_, postflow_hold_, !arc_enable_cmd_, paused_in_seam_, weld_interrupt_acked_, seam_overlap_restart_ready_, burst_weld_->State(), burst_weld_->FaultCode()};
}
}  // namespace robotcontroller::exec
