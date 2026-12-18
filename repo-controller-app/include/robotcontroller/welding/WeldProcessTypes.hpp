// Clean-room Non-RT welding process types, requested-vs-measured contracts, and port (M-WELD, E4-U3).
#pragma once
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <array>
#include <cstdint>
#include <string>

namespace robotcontroller::welding {
enum class WeldStatus : uint8_t {
    OK = 0, INVALID_RECIPE = 1, SAFETY_LIMIT_EXCEEDED = 2, INVALID_WEAVE = 3,
    MODE_FORBIDDEN = 4, FAULT_LATCHED = 5, BUSY = 6, NOT_READY = 7, LOG_ERROR = 8
};
enum class WeldState : uint8_t { IDLE = 0, PREFLOW = 1, IGNITING = 2, ARC_ACTIVE = 3, CRATER_FILL = 4, POSTFLOW = 5, FAULT_LATCHED = 6 };
enum class WeldFaultCode : uint8_t {
    NONE = 0, MOTION_SAFETY_FAULT = 1, FEED_HOLD_ABORT = 2, GAS_LOSS = 3,
    POWER_SOURCE_FAULT = 4, ARC_IGNITION_TIMEOUT = 5, ARC_LOSS = 6, STALE_FEEDBACK = 7, MODE_VIOLATION = 8
};
enum class WeavePattern : uint8_t {
    NONE = 0, TRIANGULAR = 1, SINUSOIDAL = 2, LINEAR = 3, CIRCULAR = 4, FIGURE8 = 5, CRESCENT = 6
};
const char* ToString(WeldStatus s) noexcept;
const char* ToString(WeldState s) noexcept;
const char* ToString(WeldFaultCode c) noexcept;
const char* ToString(WeavePattern p) noexcept;
struct WeldRecipe {
    std::string recipe_id = "mig_steel_default";
    double wire_feed_mm_min = 0.0, voltage_v = 0.0, current_a = 0.0, travel_speed_mm_s = 0.0;
    double crater_wire_feed_mm_min = 0.0, crater_voltage_v = 0.0;
    uint64_t preflow_ns = 50000000ULL, ignition_timeout_ns = 100000000ULL, crater_fill_ns = 0ULL;
    uint64_t postflow_ns = 60000000ULL, arc_loss_timeout_ns = 0ULL, stale_feedback_ns = 15000000ULL;
};
struct WeaveConfig {
    WeavePattern pattern = WeavePattern::NONE;
    double amplitude_mm = 0.0, wavelength_mm = 10.0;
    std::array<double, 3> lateral_dir_base{0.0, 1.0, 0.0};
    double figure8_ratio = 0.5;
};
struct WeldCommandOutput {  // Requested setpoints — never conflated with measured feedback (F042).
    uint64_t ts_ns = 0; uint32_t seq = 0;
    bool gas_valve_cmd = false, arc_enable_cmd = false, dry_run_active = false;
    double requested_wire_feed_mm_min = 0.0, requested_voltage_v = 0.0, requested_current_a = 0.0, requested_travel_speed_mm_s = 0.0;
};
struct WeldProcessFeedback {  // Fail-closed defaults (ts_ns=0, gas_pressure_ok=false) prevent false-safe F058.
    uint64_t ts_ns = 0; uint32_t seq = 0;
    bool gas_pressure_ok = false, power_source_fault = false, arc_established = false;
    double measured_current_a = 0.0, measured_voltage_v = 0.0, measured_wire_feed_mm_min = 0.0;
};
struct WeldMotionContext {
    jobs::OperationMode mode = jobs::OperationMode::MANUAL_T1;
    jobs::RunnerState runner_state = jobs::RunnerState::IDLE;
    double speed_override = 1.0;
    bool estop_active = false, drive_fault_active = false, dry_run = false;
};
class IWeldProcessPort {
public:
    virtual ~IWeldProcessPort() = default;
    virtual WeldProcessFeedback ReadProcessFeedback(uint64_t now_ns) noexcept = 0;
    virtual void ApplyWeldCommand(const WeldCommandOutput& cmd, uint64_t now_ns) noexcept = 0;
};
}  // namespace robotcontroller::welding
