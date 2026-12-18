// Clean-room deterministic Non-RT welding state machine, weave discretizer, and sim port (M-WELD, E4-U3).
#pragma once
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/welding/WeldProcessTypes.hpp"
#include <vector>

namespace robotcontroller::welding {
WeldStatus ValidateWeldRecipe(const WeldRecipe& recipe, const robotcore::safety::SafetyConfig& safety_cfg) noexcept;
WeldStatus ValidateWeaveConfig(const WeaveConfig& weave, double travel_speed_mm_s, const robotcore::safety::SafetyConfig& safety_cfg, bool is_t1_dry_run = false) noexcept;
WeldStatus DeriveWeldSpeedScale(double travel_speed_mm_s, const robotcore::safety::SafetyConfig& safety_cfg, bool is_t1_dry_run, double& out_speed_scale) noexcept;
WeldStatus GenerateWeaveWaypoints(const jobs::WaypointSpec& start_cart, const jobs::WaypointSpec& end_cart, const WeaveConfig& weave,
                                  const robotcore::safety::SafetyConfig& safety_cfg, double travel_speed_mm_s, bool is_t1_dry_run, std::vector<jobs::WaypointSpec>& out_waypoints);
class SimulatedWeldProcessPort final : public IWeldProcessPort {
public:
    void SetGasPressureOk(bool ok) noexcept { gas_ok_ = ok; }
    void SetPowerSourceFault(bool fault) noexcept { power_fault_ = fault; }
    void SetSimulatedArcLoss(bool loss) noexcept { force_arc_loss_ = loss; }
    void SetForceArcContactorWelded(bool welded) noexcept { force_arc_welded_ = welded; }
    void SetStaleFeedbackLagNs(uint64_t lag_ns) noexcept { stale_lag_ns_ = lag_ns; }
    void SetIgnitionDelayNs(uint64_t delay_ns) noexcept { ignition_delay_ns_ = delay_ns; }
    WeldProcessFeedback ReadProcessFeedback(uint64_t now_ns) noexcept override;
    void ApplyWeldCommand(const WeldCommandOutput& cmd, uint64_t now_ns) noexcept override;
private:
    WeldCommandOutput last_cmd_{}; uint64_t arc_enable_since_ns_ = 0, stale_lag_ns_ = 0, ignition_delay_ns_ = 5000000ULL;
    uint32_t fb_seq_ = 0; bool gas_ok_ = true, power_fault_ = false, force_arc_loss_ = false, force_arc_welded_ = false, arc_was_enabled_ = false;
};
class WeldProcessController {
public:
    explicit WeldProcessController(IWeldProcessPort& port) noexcept;
    WeldStatus ConfigureRecipe(const WeldRecipe& recipe, const robotcore::safety::SafetyConfig& safety_cfg);
    WeldStatus ConfigureWeave(const WeaveConfig& weave, const robotcore::safety::SafetyConfig& safety_cfg) noexcept;
    WeldStatus RequestArcStart(uint64_t now_ns, const WeldMotionContext& ctx) noexcept;
    WeldStatus RequestArcStop(uint64_t now_ns) noexcept;
    void AbortArcImmediately(WeldFaultCode code, uint64_t now_ns) noexcept;
    WeldStatus ClearFaultWhenSafe(uint64_t now_ns, const WeldMotionContext& ctx) noexcept;
    WeldStatus StepCycle(uint64_t now_ns, const WeldMotionContext& ctx) noexcept;
    bool IsRecipeConfigured() const noexcept { return recipe_configured_; }
    bool IsDryRunActive() const noexcept { return dry_run_active_; }
    WeldState State() const noexcept { return state_; }
    WeldFaultCode LastFaultCode() const noexcept { return fault_code_; }
    const WeldRecipe& ActiveRecipe() const noexcept { return recipe_; }
    const WeaveConfig& ActiveWeave() const noexcept { return weave_; }
    const WeldCommandOutput& LastCommand() const noexcept { return last_cmd_; }
    const WeldProcessFeedback& LastFeedback() const noexcept { return last_fb_; }
private:
    void PublishCommand(uint64_t now_ns, bool gas_on, bool arc_on, bool dry_run, double wire_mm_min, double volt_v, double curr_a, double travel_mm_s) noexcept;
    IWeldProcessPort& port_; WeldRecipe recipe_{}; WeaveConfig weave_{}; WeldCommandOutput last_cmd_{}; WeldProcessFeedback last_fb_{};
    uint64_t phase_enter_ns_ = 0, last_step_ns_ = 0, arc_loss_since_ns_ = 0; uint32_t cmd_seq_ = 0;
    WeldState state_ = WeldState::IDLE; WeldFaultCode fault_code_ = WeldFaultCode::NONE; bool recipe_configured_ = false, dry_run_active_ = false;
};
}  // namespace robotcontroller::welding
