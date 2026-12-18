// Internal deterministic burst welding process timer state machine (B21-DEBT01-U3B, D1=A/D2=A).
#pragma once
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <cstdint>

namespace robotcontroller::exec::detail {
welding::WeldRecipe DefaultSafeBurstRecipe(const std::string& id, const robotcore::safety::SafetyConfig& sc);
class BurstWeldStateMachine {
public:
    void Reset() noexcept;
    bool ValidateStartFeedback(welding::IWeldProcessPort* port, uint64_t now_ns, uint64_t stale_limit_ns,
                               bool dry_run, welding::WeldFaultCode& out_fault) noexcept;
    bool BeginSeamIgnition(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                           uint64_t now_ns, const welding::WeldRecipe& recipe, bool dry_run, bool live_arc_allowed) noexcept;
    bool StepCycle(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                   uint64_t now_ns, bool live_arc_allowed, bool hw_stopped, double speed_override) noexcept;
    void RequestNormalArcEnd(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl, uint64_t now_ns, bool live_arc_allowed) noexcept;
    void CutImmediate(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                      uint64_t now_ns, bool emergency_kill_gas, bool live_arc_allowed) noexcept;
    void FaultAbort(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                    uint64_t now_ns, welding::WeldFaultCode code) noexcept;
    void UpdateRecipeLive(const welding::WeldRecipe& recipe) noexcept;
    welding::WeldState State() const noexcept { return state_; }
    welding::WeldFaultCode FaultCode() const noexcept { return fault_code_; }
    bool IsArcCmdOn() const noexcept { return !dry_run_ && (state_ == welding::WeldState::IGNITING || state_ == welding::WeldState::ARC_ACTIVE || state_ == welding::WeldState::CRATER_FILL); }
    bool IsGasOn() const noexcept { return !dry_run_ && (state_ == welding::WeldState::PREFLOW || state_ == welding::WeldState::POSTFLOW || IsArcCmdOn()); }
    bool IsHoldingForIgnition() const noexcept { return !dry_run_ && (state_ == welding::WeldState::PREFLOW || state_ == welding::WeldState::IGNITING); }
    bool IsHoldingForCrater() const noexcept { return !dry_run_ && state_ == welding::WeldState::CRATER_FILL; }
    bool IsPostFlowActive() const noexcept { return !dry_run_ && state_ == welding::WeldState::POSTFLOW; }
    static const char* FaultToOrchCode(welding::WeldFaultCode code) noexcept;
private:
    struct RecipePod {
        double wire_feed_mm_min = 0.0, voltage_v = 0.0, current_a = 0.0, travel_speed_mm_s = 0.0, crater_wire_feed_mm_min = 0.0, crater_voltage_v = 0.0;
        uint64_t preflow_ns = 0ULL, ignition_timeout_ns = 0ULL, arc_loss_timeout_ns = 0ULL, crater_fill_ns = 0ULL, postflow_ns = 0ULL, stale_feedback_ns = 0ULL;
    };
    static RecipePod ToRecipePod(const welding::WeldRecipe& r) noexcept;
    void Publish(welding::IWeldProcessPort* port, uint64_t now_ns, bool gas_on, bool arc_on, bool dry_run,
                 bool live_arc_allowed, double wf, double volt, double curr, double travel) noexcept;
    bool CheckArcLossTripped(uint64_t now_ns) noexcept;
    RecipePod recipe_{};
    welding::WeldCommandOutput last_cmd_{};
    welding::WeldProcessFeedback last_fb_{};
    uint64_t phase_enter_ns_ = 0ULL, last_step_ns_ = 0ULL, arc_loss_since_ns_ = 0ULL;
    uint32_t cmd_seq_ = 0u;
    welding::WeldState state_ = welding::WeldState::IDLE;
    welding::WeldFaultCode fault_code_ = welding::WeldFaultCode::NONE;
    bool dry_run_ = false;
};
}  // namespace robotcontroller::exec::detail
