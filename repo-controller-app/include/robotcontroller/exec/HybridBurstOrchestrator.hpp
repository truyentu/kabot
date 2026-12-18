// Non-RT HybridBurstOrchestrator executing BurstProgramIr with 6-stage preflight, <=256 window streaming,
// KUKA STOP 2 ISR ($POS_RET), KRL_ISR_RESUME stack unwind + Burst Weld Timers, and IPC_RESUME_JOB dual gate (B21-U4/U3B).
#pragma once
#include "robotcontroller/exec/BackwardTraceRingBuffer.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace robotcontroller::exec { namespace detail { class BurstWeldStateMachine; }
enum class OrchestratorState : uint8_t {
    IDLE = 0, LOADED_BCO_REQUIRED = 1, READY = 2, RUNNING_BURST = 3, WAITING_IO = 4, PAUSED = 5, ISR_BRAKING = 6, ISR_ACTIVE = 7, COMPLETED = 8, FAULTED = 9
};
enum class StepExecMode : uint8_t { GO = 0, MSTEP = 1, ISTEP = 2, BSTEP = 3 };
enum class OrchestratorStatus : uint8_t {
    OK = 0, INVALID_STATE = 1, INVALID_ARGUMENT = 2, BCO_REQUIRED = 3, MODE_FORBIDDEN = 4, PREFLIGHT_REJECTED = 5, SUBMIT_IO_CONFLICT = 6,
    IO_WAIT_TIMEOUT = 7, LOOP_LIMIT_EXCEEDED = 8, ILLEGAL_ISR_RESUME = 9, WELD_UNCLOSED_ARC = 10, WELD_INTERRUPT_ACK_REQUIRED = 11,
    SEAM_OVERLAP_RESTART_REQUIRED = 12, PERCEPTION_FAILED = 13, MOTION_OR_WELD_FAULT = 14
};
const char* ToString(OrchestratorState s) noexcept; const char* ToString(StepExecMode m) noexcept; const char* ToString(OrchestratorStatus s) noexcept;

struct CallerStackFrame { std::string routine_name; uint32_t block_pc = 0, decl_depth = 0; SourceSpanPod span{}; bool is_isr = false, interrupted_burst = false; };
struct InterruptTableEntry { uint8_t priority = 1; uint16_t in_pin = 1; bool edge_val = true, armed = false, last_pin_level = false; uint32_t decl_depth = 0; std::string isr_subroutine; SourceSpanPod decl_span{}; };
struct OrchestratorSnapshot {
    OrchestratorState state = OrchestratorState::IDLE; StepExecMode step_mode = StepExecMode::GO; OrchestratorStatus last_status = OrchestratorStatus::OK;
    uint32_t pc = 0; SourceSpanPod active_span{}; PosRetSnapshot pos_ret{}; std::string program_id, fault_code, fault_detail;
    bool bco_complete = false, dry_run = false, arc_enable_cmd = false, postflow_gas_active = false, power_source_locked_off = true;
    bool paused_in_seam = false, weld_interrupt_acked = false, seam_overlap_restart_ready = false;
    welding::WeldState weld_state = welding::WeldState::IDLE; welding::WeldFaultCode weld_fault_code = welding::WeldFaultCode::NONE;
};

class HybridBurstOrchestrator {
public:
    HybridBurstOrchestrator(jobs::MotionSimRunner& runner, welding::WeldProcessController* weld_ctrl = nullptr, welding::IWeldProcessPort* weld_port = nullptr); ~HybridBurstOrchestrator();
    OrchestratorStatus LoadAndSelectProgram(BurstProgramIr ir, bool bco_confirmed = true);
    void ResetProgram() noexcept; OrchestratorStatus ConfirmBco() noexcept;
    OrchestratorStatus BlockSelectLine(uint32_t module_id, uint32_t line_no, bool bco_confirmed);
    OrchestratorStatus SetStepMode(StepExecMode mode) noexcept;
    void SetDryRun(bool dry_run) noexcept { dry_run_ = dry_run; }
    void AcknowledgeWeldInterrupt(bool overlap_ready = false) noexcept { weld_interrupt_acked_ = true; if (overlap_ready) seam_overlap_restart_ready_ = true; }
    void SetSymbolInt(const std::string& name, int64_t val);
    void SetSubmitRules(std::vector<planning::SubmitIoRule> rules) { submit_rules_ = std::move(rules); }
    void SetExternalStopLatch(bool latched) noexcept { ext_stop_latched_ = latched; }
    void SetPayloadDerating(double vel_scale, double aj_scale) noexcept { payload_v_ = vel_scale; payload_aj_ = aj_scale; }
    void SetSceneAndZones(const planning::ValidatedSceneView* s, uint64_t ns, const robotcore::safety::WorkspaceZoneSetPod* z) noexcept { scene_ = s; scene_ns_ = ns; scene_sync_ns_ = runner_.IsConfigured() ? runner_.CurrentTimeNs() : 0ULL; zones_ = z; }
    void SetVerifiedWorldPolicy(SceneRequirement req, planning::TeachingWorldHandle world, const planning::TeachingWorldRuntimeCheck& check = {}); void ClearVerifiedWorldPolicy() noexcept;
    SceneRequirement GetSceneRequirement() const noexcept { return scene_req_; } planning::TeachingWorldHandle VerifiedWorld() const noexcept { return verified_world_; } planning::TeachingWorldRuntimeCheck EffectiveWorldCheck() const; uint64_t WorldPolicyGeneration() const noexcept { return world_policy_gen_; } void SetCollisionCheckConfig(const planning::CollisionCheckConfig& cfg) noexcept { col_cfg_ = cfg; } const planning::CollisionCheckConfig& CollisionCheckConfig() const noexcept { return col_cfg_; }
    void SetPositionerConfig(const robotcore::kinematics::PositionerConfigPod* cfg) noexcept { has_pos_cfg_ = (cfg != nullptr); pos_cfg_ = has_pos_cfg_ ? *cfg : robotcore::kinematics::PositionerConfigPod{}; }
    void SetToolSnapshot(const jobs::ToolFrameSnapshot& tool) noexcept;
    void NotifyContextSilentClear(SilentClearReason reason) noexcept { bstep_ring_->SilentClear(reason); }
    void SetPerceptionCallback(std::function<bool(const PerceptionCallIr&)> cb) { perception_cb_ = std::move(cb); }
    void SetRecipeResolver(std::function<bool(const std::string&, welding::WeldRecipe&)> cb) { recipe_cb_ = std::move(cb); }
    void SetDigitalInMask64(uint64_t mask) noexcept { din_mask64_ = mask; }
    uint64_t DigitalInMask64() const noexcept { return din_mask64_; } uint64_t DigitalOutMask64() const noexcept { return dout_mask64_; }
    OrchestratorStatus SetDigitalOutputSafe(uint16_t pin, bool val) noexcept;
    OrchestratorStatus StartProgram(); OrchestratorStatus StepTick1ms(); OrchestratorStatus RunUntilBlockedOrDone(uint64_t max_ticks = 25000ULL);
    OrchestratorStatus IpcPauseJob(); OrchestratorStatus IpcResumeJob(); OrchestratorStatus StopAndResetJob() { ResetProgram(); return OrchestratorStatus::OK; }
    OrchestratorStatus RequestArcStopSafe(bool kill_gas = false) noexcept;
    const welding::WeldRecipe& ActiveRecipe() const noexcept { return active_recipe_; }
    BstepStatus StepBackwardHoldLease(uint64_t requested_lease_ns, double speed_mm_s); void ReleaseBackwardHold() noexcept;
    BackwardTraceRingBuffer& BstepRing() noexcept { return *bstep_ring_; } const BackwardTraceRingBuffer& BstepRing() const noexcept { return *bstep_ring_; }
    const BurstPreflightResult& LastPreflight() const noexcept { return last_preflight_; }
    const std::vector<CallerStackFrame>& CallerStack() const noexcept { return call_stack_; }
    const std::vector<InterruptTableEntry>& InterruptTable() const noexcept { return isr_table_; }
    OrchestratorSnapshot Snapshot() const;
private:
    struct IsrFrame { int sub_idx = -1; uint8_t prio = 255u; uint32_t pc = 0; std::unordered_map<uint32_t, uint32_t> loops; };
    bool GetInPin(uint16_t p) const noexcept { return (p >= 1u && p <= 64u) ? (((din_mask64_ >> (p - 1u)) & 1ULL) != 0ULL) : false; }
    jobs::ToolFrameSnapshot EffectiveTool() const noexcept;
    void SyncWeldFlags() noexcept; void CutArcToPostFlowImmediate(bool emergency_kill_gas = false) noexcept; void StopRunnerToIdleClean() noexcept;
    bool CancelWeldHoldToSaved(bool for_pause) noexcept; OrchestratorStatus StartStationaryWeldHold(); OrchestratorStatus StepBurstWeldTick(bool postflow_only = false);
    OrchestratorStatus FaultClosed(OrchestratorStatus st, const char* code, const std::string& det, const SourceSpanPod& sp, welding::WeldFaultCode wf = welding::WeldFaultCode::NONE);
    OrchestratorStatus StartTrackerWithActiveSamples(bool record_bstep, bool for_isr);
    OrchestratorStatus LaunchSamples(std::vector<BurstTrajectorySamplePod> samples, bool record_bstep, bool for_isr);
    OrchestratorStatus PrepareReturnBridge(const std::vector<BurstTrajectorySamplePod>& target_seam, std::vector<BurstTrajectorySamplePod>& out_bridge);
    OrchestratorStatus RefillBurstWindow(); OrchestratorStatus PreflightAndLaunchBurst(const std::vector<MotionSegmentIr>& segs, const SourceSpanPod& bspan, bool for_isr); BurstPreflightContext MakePreflightContext(const std::array<double, 11>& q_start) const; OrchestratorStatus ValidateWorldPolicyOrFault(const SourceSpanPod& sp, bool check_run_gen = false);
    void SliceRemainingFromPosRet(); void ApplyCrossedTriggers() noexcept; bool CheckAndFireEdgeInterrupt(); OrchestratorStatus AdvanceBlocks();
    jobs::MotionSimRunner& runner_; welding::WeldProcessController* weld_ctrl_; welding::IWeldProcessPort* weld_port_;
    std::unique_ptr<BurstStepTrackerN> burst_tracker_, bstep_tracker_; std::unique_ptr<BackwardTraceRingBuffer> bstep_ring_; std::unique_ptr<detail::BurstWeldStateMachine> burst_weld_;
    BurstProgramIr ir_{}; BurstPreflightResult last_preflight_{}; jobs::ToolFrameSnapshot active_tool_{}; welding::WeldRecipe active_recipe_{}; std::array<double, 11> bstep_last_q_{};
    std::vector<BurstTrajectorySamplePod> active_samples_, saved_burst_samples_; std::vector<welding::WeldRecipe> burst_arc_switches_;
    std::size_t pushed_samples_ = 0, last_trig_applied_ = 0;
    std::vector<CallerStackFrame> call_stack_; std::vector<IsrFrame> isr_stack_; std::vector<InterruptTableEntry> isr_table_;
    std::vector<planning::SubmitIoRule> submit_rules_; std::unordered_map<std::string, int64_t> sym_int_; std::unordered_map<uint32_t, uint32_t> loop_counts_;
    const planning::ValidatedSceneView* scene_ = nullptr; const robotcore::safety::WorkspaceZoneSetPod* zones_ = nullptr; robotcore::kinematics::PositionerConfigPod pos_cfg_{}; planning::CollisionCheckConfig col_cfg_{}; planning::TeachingWorldHandle verified_world_{}; planning::TeachingWorldRuntimeCheck world_check_{};
    std::function<bool(const PerceptionCallIr&)> perception_cb_; std::function<bool(const std::string&, welding::WeldRecipe&)> recipe_cb_;
    uint64_t scene_ns_ = 0, scene_sync_ns_ = 0, world_sync_ns_ = 0, world_policy_gen_ = 0, run_world_gen_ = 0, din_mask64_ = 0, dout_mask64_ = 0, wait_deadline_ns_ = 0;
    double payload_v_ = 1.0, payload_aj_ = 1.0, bstep_speed_mm_s_ = 50.0, bstep_cum_s_ = 0.0; uint32_t pc_ = 0; uint16_t wait_pin_ = 1;
    OrchestratorState state_ = OrchestratorState::IDLE; StepExecMode step_mode_ = StepExecMode::GO; OrchestratorStatus last_status_ = OrchestratorStatus::OK; SceneRequirement scene_req_ = SceneRequirement::LEGACY_OPTIONAL;
    SourceSpanPod active_span_{}; PosRetSnapshot pos_ret_{}; std::string fault_code_, fault_detail_, exp_world_id_, exp_world_sha_, exp_snap_sha_, exp_geom_hash_;
    bool bco_complete_ = false, dry_run_ = false, seam_arc_open_ = false, arc_enable_cmd_ = false, postflow_hold_ = false, paused_in_seam_ = false, weld_hold_launch_ = false;
    bool weld_interrupt_acked_ = false, seam_overlap_restart_ready_ = false, stop2_for_pause_ = false, isr_motion_active_ = false, pending_seam_ignite_ = false, weld_crater_hold_ = false;
    bool isr_cut_live_seam_ = false, wait_is_pin_ = false, wait_val_ = true, ext_stop_latched_ = false, bstep_streaming_ = false, tool_set_ = false, has_pos_cfg_ = false, bridge_to_seam_active_ = false, run_hardened_ = false;
};
}  // namespace robotcontroller::exec
