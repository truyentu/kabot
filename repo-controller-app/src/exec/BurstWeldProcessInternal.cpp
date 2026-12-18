#include "BurstWeldProcessInternal.hpp"
#include <algorithm>
#include <cmath>

namespace robotcontroller::exec::detail {
welding::WeldRecipe DefaultSafeBurstRecipe(const std::string& id, const robotcore::safety::SafetyConfig& sc) {
    welding::WeldRecipe r{}; r.recipe_id = id.empty() ? "mig_default" : id;
    r.wire_feed_mm_min = std::min(5500.0, sc.wire_feed_max_mm_min > 0.0 ? sc.wire_feed_max_mm_min * 0.6 : 5500.0);
    r.travel_speed_mm_s = std::min(15.0, sc.travel_speed_max_mm_s > 0.0 ? sc.travel_speed_max_mm_s * 0.5 : 15.0);
    r.voltage_v = 20.0; r.current_a = 165.0; r.preflow_ns = 10000000ULL; r.postflow_ns = 30000000ULL; return r;
}
namespace {
bool IsFeedbackValidAndFresh(const welding::WeldProcessFeedback& fb, uint64_t now_ns, uint64_t max_age_ns) noexcept {
    return now_ns > 0ULL && fb.ts_ns > 0ULL && std::isfinite(fb.measured_current_a) &&
           std::isfinite(fb.measured_voltage_v) && std::isfinite(fb.measured_wire_feed_mm_min) &&
           now_ns >= fb.ts_ns && (now_ns - fb.ts_ns) <= max_age_ns;
}
bool IsValidLiveOverride(double ov) noexcept { return std::isfinite(ov) && ov > 1.0e-6 && ov <= 1.0; }
}  // namespace

const char* BurstWeldStateMachine::FaultToOrchCode(welding::WeldFaultCode code) noexcept {
    switch (code) {
        case welding::WeldFaultCode::GAS_LOSS:
        case welding::WeldFaultCode::POWER_SOURCE_FAULT: return "WELD_PROCESS_FAULT";
        case welding::WeldFaultCode::STALE_FEEDBACK: return "WELD_STALE_FEEDBACK";
        case welding::WeldFaultCode::ARC_IGNITION_TIMEOUT: return "WELD_IGNITION_TIMEOUT";
        case welding::WeldFaultCode::ARC_LOSS: return "WELD_ARC_LOSS";
        case welding::WeldFaultCode::MODE_VIOLATION: return "ARC_FORBIDDEN_IN_MANUAL";
        case welding::WeldFaultCode::FEED_HOLD_ABORT: return "WELD_FEED_HOLD_ABORT";
        case welding::WeldFaultCode::MOTION_SAFETY_FAULT: return "CELL_OR_HW_SAFETY_FAULT";
        default: return "WELD_PROCESS_FAULT";
    }
}

BurstWeldStateMachine::RecipePod BurstWeldStateMachine::ToRecipePod(const welding::WeldRecipe& r) noexcept {
    return {r.wire_feed_mm_min, r.voltage_v, r.current_a, r.travel_speed_mm_s, r.crater_wire_feed_mm_min, r.crater_voltage_v,
            r.preflow_ns, r.ignition_timeout_ns, r.arc_loss_timeout_ns, r.crater_fill_ns, r.postflow_ns, r.stale_feedback_ns};
}

void BurstWeldStateMachine::Reset() noexcept {
    state_ = welding::WeldState::IDLE; fault_code_ = welding::WeldFaultCode::NONE;
    phase_enter_ns_ = last_step_ns_ = arc_loss_since_ns_ = 0ULL; dry_run_ = false;
    last_cmd_ = {}; last_fb_ = {};
}

void BurstWeldStateMachine::Publish(welding::IWeldProcessPort* port, uint64_t now_ns, bool gas_on, bool arc_on,
                                    bool dry_run, bool live_arc_allowed, double wf, double volt,
                                    double curr, double travel) noexcept {
    if (now_ns > last_step_ns_) last_step_ns_ = now_ns;
    const uint64_t ts = (now_ns > 0ULL) ? now_ns : last_step_ns_;
    const bool en = !dry_run && live_arc_allowed;
    last_cmd_ = {ts, ++cmd_seq_, gas_on && en, arc_on && en, dry_run,
                 (arc_on && en) ? wf : 0.0, (arc_on && en) ? volt : 0.0, (arc_on && en) ? curr : 0.0, travel};
    if (port != nullptr) port->ApplyWeldCommand(last_cmd_, ts);
}

bool BurstWeldStateMachine::CheckArcLossTripped(uint64_t now_ns) noexcept {
    if (last_fb_.arc_established) { arc_loss_since_ns_ = 0ULL; return false; }
    if (recipe_.arc_loss_timeout_ns == 0ULL) return true;
    if (arc_loss_since_ns_ == 0ULL) { arc_loss_since_ns_ = now_ns; return false; }
    return now_ns >= arc_loss_since_ns_ && (now_ns - arc_loss_since_ns_) >= recipe_.arc_loss_timeout_ns;
}

bool BurstWeldStateMachine::ValidateStartFeedback(welding::IWeldProcessPort* port, uint64_t now_ns,
                                                  uint64_t stale_limit_ns, bool dry_run,
                                                  welding::WeldFaultCode& out_fault) noexcept {
    out_fault = welding::WeldFaultCode::NONE;
    if (dry_run) return true;
    if (port == nullptr || now_ns == 0ULL) { out_fault = welding::WeldFaultCode::STALE_FEEDBACK; return false; }
    last_fb_ = port->ReadProcessFeedback(now_ns);
    if (!IsFeedbackValidAndFresh(last_fb_, now_ns, stale_limit_ns)) { out_fault = welding::WeldFaultCode::STALE_FEEDBACK; return false; }
    if (last_fb_.power_source_fault) { out_fault = welding::WeldFaultCode::POWER_SOURCE_FAULT; return false; }
    if (!last_fb_.gas_pressure_ok) { out_fault = welding::WeldFaultCode::GAS_LOSS; return false; }
    return true;
}

bool BurstWeldStateMachine::BeginSeamIgnition(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                                              uint64_t now_ns, const welding::WeldRecipe& recipe,
                                              bool dry_run, bool live_arc_allowed) noexcept {
    if (state_ == welding::WeldState::FAULT_LATCHED) {
        Publish(port, now_ns, false, false, false, false, 0.0, 0.0, 0.0, 0.0);
        return false;
    }
    recipe_ = ToRecipePod(recipe); arc_loss_since_ns_ = 0ULL;
    if (dry_run) {
        dry_run_ = true; state_ = welding::WeldState::IDLE; fault_code_ = welding::WeldFaultCode::NONE;
        Publish(port, now_ns, false, false, true, false, 0.0, 0.0, 0.0, 0.0);
        return true;
    }
    if (!live_arc_allowed) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::MODE_VIOLATION); return false; }
    if (now_ns == 0ULL || now_ns < last_step_ns_) { FaultAbort(port, ctrl, last_step_ns_ > 0ULL ? last_step_ns_ : now_ns, welding::WeldFaultCode::STALE_FEEDBACK); return false; }
    welding::WeldFaultCode fc = welding::WeldFaultCode::NONE;
    if (!ValidateStartFeedback(port, now_ns, recipe_.stale_feedback_ns, false, fc)) { FaultAbort(port, ctrl, now_ns, fc); return false; }
    dry_run_ = false; fault_code_ = welding::WeldFaultCode::NONE; phase_enter_ns_ = now_ns;
    if (recipe_.preflow_ns > 0ULL) {
        state_ = welding::WeldState::PREFLOW;
        Publish(port, now_ns, true, false, false, true, 0.0, 0.0, 0.0, recipe_.travel_speed_mm_s);
    } else {
        state_ = welding::WeldState::IGNITING;
        Publish(port, now_ns, true, true, false, true, recipe_.wire_feed_mm_min, recipe_.voltage_v, recipe_.current_a, recipe_.travel_speed_mm_s);
    }
    return true;
}

bool BurstWeldStateMachine::StepCycle(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                                      uint64_t now_ns, bool live_arc_allowed, bool hw_stopped,
                                      double speed_override) noexcept {
    if (state_ == welding::WeldState::IDLE) return true;
    if (state_ == welding::WeldState::FAULT_LATCHED) { Publish(port, now_ns, false, false, false, false, 0.0, 0.0, 0.0, 0.0); return false; }
    if (hw_stopped) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::MOTION_SAFETY_FAULT); return false; }
    if (now_ns == 0ULL || now_ns < last_step_ns_ || now_ns < phase_enter_ns_) {
        FaultAbort(port, ctrl, last_step_ns_ > 0ULL ? last_step_ns_ : now_ns, welding::WeldFaultCode::STALE_FEEDBACK); return false;
    }
    if (state_ == welding::WeldState::POSTFLOW) {
        if (!live_arc_allowed || (now_ns - phase_enter_ns_) >= recipe_.postflow_ns) {
            state_ = welding::WeldState::IDLE; arc_loss_since_ns_ = 0ULL;
            Publish(port, now_ns, false, false, false, false, 0.0, 0.0, 0.0, 0.0);
        } else { Publish(port, now_ns, true, false, false, true, 0.0, 0.0, 0.0, 0.0); }
        return true;
    }
    if (!live_arc_allowed) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::MODE_VIOLATION); return false; }
    if (!IsValidLiveOverride(speed_override)) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::FEED_HOLD_ABORT); return false; }
    if (port == nullptr) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::STALE_FEEDBACK); return false; }
    last_fb_ = port->ReadProcessFeedback(now_ns);
    if (!IsFeedbackValidAndFresh(last_fb_, now_ns, recipe_.stale_feedback_ns)) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::STALE_FEEDBACK); return false; }
    if (last_fb_.power_source_fault) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::POWER_SOURCE_FAULT); return false; }
    if (!last_fb_.gas_pressure_ok) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::GAS_LOSS); return false; }
    const uint64_t elapsed = now_ns - phase_enter_ns_;
    if (state_ == welding::WeldState::PREFLOW) {
        if (elapsed >= recipe_.preflow_ns) {
            state_ = welding::WeldState::IGNITING; phase_enter_ns_ = now_ns; arc_loss_since_ns_ = 0ULL;
            Publish(port, now_ns, true, true, false, true, recipe_.wire_feed_mm_min, recipe_.voltage_v, recipe_.current_a, recipe_.travel_speed_mm_s);
        } else { Publish(port, now_ns, true, false, false, true, 0.0, 0.0, 0.0, recipe_.travel_speed_mm_s); }
    } else if (state_ == welding::WeldState::IGNITING) {
        if (last_fb_.arc_established) { state_ = welding::WeldState::ARC_ACTIVE; phase_enter_ns_ = now_ns; arc_loss_since_ns_ = 0ULL; }
        else if (elapsed >= recipe_.ignition_timeout_ns) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::ARC_IGNITION_TIMEOUT); return false; }
        Publish(port, now_ns, true, true, false, true, recipe_.wire_feed_mm_min, recipe_.voltage_v, recipe_.current_a, recipe_.travel_speed_mm_s);
    } else if (state_ == welding::WeldState::ARC_ACTIVE) {
        if (CheckArcLossTripped(now_ns)) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::ARC_LOSS); return false; }
        Publish(port, now_ns, true, true, false, true, recipe_.wire_feed_mm_min, recipe_.voltage_v, recipe_.current_a, recipe_.travel_speed_mm_s);
    } else if (state_ == welding::WeldState::CRATER_FILL) {
        if (CheckArcLossTripped(now_ns)) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::ARC_LOSS); return false; }
        if (elapsed >= recipe_.crater_fill_ns) {
            phase_enter_ns_ = now_ns; arc_loss_since_ns_ = 0ULL;
            state_ = (recipe_.postflow_ns > 0ULL) ? welding::WeldState::POSTFLOW : welding::WeldState::IDLE;
            Publish(port, now_ns, state_ == welding::WeldState::POSTFLOW, false, false, true, 0.0, 0.0, 0.0, 0.0);
        } else { Publish(port, now_ns, true, true, false, true, recipe_.crater_wire_feed_mm_min, recipe_.crater_voltage_v, recipe_.current_a * 0.7, recipe_.travel_speed_mm_s); }
    }
    return true;
}

void BurstWeldStateMachine::RequestNormalArcEnd(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                                                uint64_t now_ns, bool live_arc_allowed) noexcept {
    if (state_ == welding::WeldState::FAULT_LATCHED) return;
    if (dry_run_ || state_ == welding::WeldState::IDLE || state_ == welding::WeldState::PREFLOW || state_ == welding::WeldState::IGNITING) {
        arc_loss_since_ns_ = 0ULL; state_ = welding::WeldState::IDLE;
        if (ctrl != nullptr && ctrl->State() != welding::WeldState::IDLE) (void)ctrl->RequestArcStop(now_ns);
        Publish(port, now_ns, false, false, dry_run_, false, 0.0, 0.0, 0.0, 0.0); return;
    }
    if (state_ == welding::WeldState::ARC_ACTIVE) {
        if (now_ns == 0ULL || now_ns < last_step_ns_) { FaultAbort(port, ctrl, last_step_ns_ > 0ULL ? last_step_ns_ : now_ns, welding::WeldFaultCode::STALE_FEEDBACK); return; }
        if (!live_arc_allowed) { FaultAbort(port, ctrl, now_ns, welding::WeldFaultCode::MODE_VIOLATION); return; }
        phase_enter_ns_ = now_ns;
        if (recipe_.crater_fill_ns > 0ULL) {
            state_ = welding::WeldState::CRATER_FILL;
            Publish(port, now_ns, true, true, false, true, recipe_.crater_wire_feed_mm_min, recipe_.crater_voltage_v, recipe_.current_a * 0.7, recipe_.travel_speed_mm_s);
        } else if (recipe_.postflow_ns > 0ULL) {
            arc_loss_since_ns_ = 0ULL; state_ = welding::WeldState::POSTFLOW;
            if (ctrl != nullptr && ctrl->State() != welding::WeldState::IDLE) (void)ctrl->RequestArcStop(now_ns);
            Publish(port, now_ns, true, false, false, true, 0.0, 0.0, 0.0, 0.0);
        } else {
            arc_loss_since_ns_ = 0ULL; state_ = welding::WeldState::IDLE;
            if (ctrl != nullptr && ctrl->State() != welding::WeldState::IDLE) (void)ctrl->RequestArcStop(now_ns);
            Publish(port, now_ns, false, false, false, false, 0.0, 0.0, 0.0, 0.0);
        }
    }
}

void BurstWeldStateMachine::CutImmediate(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                                         uint64_t now_ns, bool emergency_kill_gas, bool live_arc_allowed) noexcept {
    const bool had_active_arc = !dry_run_ && (state_ == welding::WeldState::ARC_ACTIVE || state_ == welding::WeldState::CRATER_FILL || state_ == welding::WeldState::IGNITING);
    arc_loss_since_ns_ = 0ULL;
    if (emergency_kill_gas || !had_active_arc || !live_arc_allowed || recipe_.postflow_ns == 0ULL) {
        if (state_ != welding::WeldState::FAULT_LATCHED) state_ = welding::WeldState::IDLE;
        if (ctrl != nullptr && ctrl->State() != welding::WeldState::IDLE) ctrl->AbortArcImmediately(welding::WeldFaultCode::FEED_HOLD_ABORT, now_ns);
        Publish(port, now_ns, false, false, dry_run_, false, 0.0, 0.0, 0.0, 0.0);
    } else {
        state_ = welding::WeldState::POSTFLOW; phase_enter_ns_ = now_ns;
        if (ctrl != nullptr && ctrl->State() != welding::WeldState::IDLE) (void)ctrl->RequestArcStop(now_ns);
        Publish(port, now_ns, true, false, false, true, 0.0, 0.0, 0.0, 0.0);
    }
}

void BurstWeldStateMachine::FaultAbort(welding::IWeldProcessPort* port, welding::WeldProcessController* ctrl,
                                       uint64_t now_ns, welding::WeldFaultCode code) noexcept {
    state_ = welding::WeldState::FAULT_LATCHED; fault_code_ = code; arc_loss_since_ns_ = 0ULL;
    if (ctrl != nullptr && ctrl->State() != welding::WeldState::IDLE) ctrl->AbortArcImmediately(code, now_ns);
    Publish(port, now_ns, false, false, false, false, 0.0, 0.0, 0.0, 0.0);
}

void BurstWeldStateMachine::UpdateRecipeLive(const welding::WeldRecipe& recipe) noexcept {
    if (state_ == welding::WeldState::ARC_ACTIVE && !dry_run_) recipe_ = ToRecipePod(recipe);
}
}  // namespace robotcontroller::exec::detail
