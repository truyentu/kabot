#include "robotcontroller/welding/WeldProcessController.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <algorithm>
#include <cmath>

namespace robotcontroller::welding {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr uint64_t kMaxTimeoutNs = 60000000000ULL;
bool IsMotionFaulted(const WeldMotionContext& c) noexcept {
    return c.estop_active || c.drive_fault_active || c.runner_state == jobs::RunnerState::FAULT_LATCHED;
}
bool IsValidOverride(double ov) noexcept { return std::isfinite(ov) && ov > 0.0 && ov <= 1.0; }
bool IsFeedbackValidAndFresh(const WeldProcessFeedback& fb, uint64_t now_ns, uint64_t max_age_ns) noexcept {
    return now_ns > 0ULL && fb.ts_ns > 0ULL && std::isfinite(fb.measured_current_a) && std::isfinite(fb.measured_voltage_v) &&
           std::isfinite(fb.measured_wire_feed_mm_min) && now_ns >= fb.ts_ns && (now_ns - fb.ts_ns) <= max_age_ns;
}
}  // namespace

const char* ToString(WeldStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_RECIPE", "SAFETY_LIMIT_EXCEEDED", "INVALID_WEAVE", "MODE_FORBIDDEN", "FAULT_LATCHED", "BUSY", "NOT_READY", "LOG_ERROR"};
    return static_cast<unsigned>(s) < 9u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(WeldState s) noexcept {
    static const char* const k[] = {"IDLE", "PREFLOW", "IGNITING", "ARC_ACTIVE", "CRATER_FILL", "POSTFLOW", "FAULT_LATCHED"};
    return static_cast<unsigned>(s) < 7u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(WeldFaultCode c) noexcept {
    static const char* const k[] = {"NONE", "MOTION_SAFETY_FAULT", "FEED_HOLD_ABORT", "GAS_LOSS", "POWER_SOURCE_FAULT", "ARC_IGNITION_TIMEOUT", "ARC_LOSS", "STALE_FEEDBACK", "MODE_VIOLATION"};
    return static_cast<unsigned>(c) < 9u ? k[static_cast<unsigned>(c)] : "UNKNOWN";
}
const char* ToString(WeavePattern p) noexcept {
    static const char* const k[] = {"NONE", "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT"};
    return static_cast<unsigned>(p) < 7u ? k[static_cast<unsigned>(p)] : "UNKNOWN";
}

WeldStatus ValidateWeldRecipe(const WeldRecipe& r, const robotcore::safety::SafetyConfig& sc) noexcept {
    if (!planning::IsSafeCatalogId(r.recipe_id) || !sc.check_process ||
        !std::isfinite(sc.wire_feed_max_mm_min) || sc.wire_feed_max_mm_min <= 0.0 ||
        !std::isfinite(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0 ||
        !std::isfinite(r.wire_feed_mm_min) || r.wire_feed_mm_min <= 0.0 || !std::isfinite(r.travel_speed_mm_s) || r.travel_speed_mm_s <= 0.0 ||
        !std::isfinite(r.voltage_v) || r.voltage_v < 5.0 || r.voltage_v > 60.0 || !std::isfinite(r.current_a) || r.current_a < 10.0 || r.current_a > 600.0 ||
        !std::isfinite(r.crater_wire_feed_mm_min) || r.crater_wire_feed_mm_min < 0.0 || !std::isfinite(r.crater_voltage_v) || r.crater_voltage_v < 0.0 || r.crater_voltage_v > 60.0 ||
        (r.crater_fill_ns > 0ULL && (r.crater_wire_feed_mm_min <= 0.0 || r.crater_voltage_v < 5.0)) ||
        r.ignition_timeout_ns == 0ULL || r.ignition_timeout_ns > kMaxTimeoutNs || r.arc_loss_timeout_ns > kMaxTimeoutNs ||
        r.stale_feedback_ns == 0ULL || r.stale_feedback_ns > kMaxTimeoutNs || r.preflow_ns > kMaxTimeoutNs ||
        r.crater_fill_ns > kMaxTimeoutNs || r.postflow_ns > kMaxTimeoutNs) return WeldStatus::INVALID_RECIPE;
    return (r.wire_feed_mm_min <= sc.wire_feed_max_mm_min && r.crater_wire_feed_mm_min <= sc.wire_feed_max_mm_min &&
            r.travel_speed_mm_s <= sc.travel_speed_max_mm_s) ? WeldStatus::OK : WeldStatus::SAFETY_LIMIT_EXCEEDED;
}

WeldStatus ValidateWeaveConfig(const WeaveConfig& w, double travel_speed_mm_s, const robotcore::safety::SafetyConfig& sc, bool is_t1_dry_run) noexcept {
    if (!sc.check_process || !std::isfinite(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0 ||
        !std::isfinite(travel_speed_mm_s) || travel_speed_mm_s <= 0.0 || static_cast<unsigned>(w.pattern) > 6u ||
        !std::isfinite(w.figure8_ratio) || w.figure8_ratio < 0.0 || w.figure8_ratio > 1.0) return WeldStatus::INVALID_WEAVE;
    const double max_v = is_t1_dry_run ? std::min(sc.travel_speed_max_mm_s, 250.0) : sc.travel_speed_max_mm_s;
    if (travel_speed_mm_s > max_v) return WeldStatus::SAFETY_LIMIT_EXCEEDED;
    if (w.pattern == WeavePattern::NONE) {
        return (std::isfinite(w.amplitude_mm) && w.amplitude_mm >= 0.0 && std::isfinite(w.wavelength_mm) && w.wavelength_mm >= 0.0) ? WeldStatus::OK : WeldStatus::INVALID_WEAVE;
    }
    if (!std::isfinite(w.amplitude_mm) || w.amplitude_mm <= 0.0 || w.amplitude_mm > 25.0 ||
        !std::isfinite(w.wavelength_mm) || w.wavelength_mm < 2.0 || w.wavelength_mm > 500.0 ||
        (w.pattern == WeavePattern::FIGURE8 && w.figure8_ratio <= 0.0)) return WeldStatus::INVALID_WEAVE;
    for (double c : w.lateral_dir_base) if (!std::isfinite(c)) return WeldStatus::INVALID_WEAVE;
    const double bn = std::hypot(w.lateral_dir_base[0], std::hypot(w.lateral_dir_base[1], w.lateral_dir_base[2]));
    if (!std::isfinite(bn) || bn <= 1e-6) return WeldStatus::INVALID_WEAVE;
    const double ratio = w.amplitude_mm / w.wavelength_mm;
    double v_peak = 0.0;
    if (w.pattern == WeavePattern::TRIANGULAR) v_peak = std::hypot(travel_speed_mm_s, 4.0 * ratio * travel_speed_mm_s);
    else if (w.pattern == WeavePattern::SINUSOIDAL) v_peak = std::hypot(travel_speed_mm_s, 2.0 * kPi * ratio * travel_speed_mm_s);
    else if (w.pattern == WeavePattern::LINEAR) v_peak = std::hypot(travel_speed_mm_s, 5.0 * ratio * travel_speed_mm_s);
    else if (w.pattern == WeavePattern::CIRCULAR) v_peak = travel_speed_mm_s * (1.0 + 2.0 * kPi * ratio);
    else if (w.pattern == WeavePattern::FIGURE8) v_peak = std::hypot(travel_speed_mm_s * (1.0 + 2.0 * kPi * ratio * w.figure8_ratio), 2.0 * kPi * ratio * travel_speed_mm_s);
    else v_peak = std::hypot(travel_speed_mm_s * (1.0 + 1.2 * kPi * ratio), 2.0 * kPi * ratio * travel_speed_mm_s);
    return !std::isfinite(v_peak) ? WeldStatus::INVALID_WEAVE : ((v_peak <= max_v) ? WeldStatus::OK : WeldStatus::SAFETY_LIMIT_EXCEEDED);
}

WeldStatus DeriveWeldSpeedScale(double travel_speed_mm_s, const robotcore::safety::SafetyConfig& sc, bool is_t1_dry_run, double& out_speed_scale) noexcept {
    if (!sc.check_process || !std::isfinite(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0 ||
        !std::isfinite(travel_speed_mm_s) || travel_speed_mm_s <= 0.0) return WeldStatus::INVALID_RECIPE;
    if (travel_speed_mm_s > (is_t1_dry_run ? std::min(sc.travel_speed_max_mm_s, 250.0) : sc.travel_speed_max_mm_s)) return WeldStatus::SAFETY_LIMIT_EXCEEDED;
    out_speed_scale = std::clamp(travel_speed_mm_s / sc.travel_speed_max_mm_s, 1e-3, is_t1_dry_run ? jobs::MotionSimRunner::kManualT1MaxScale : 1.0);
    return WeldStatus::OK;
}

WeldStatus GenerateWeaveWaypoints(const jobs::WaypointSpec& s0, const jobs::WaypointSpec& s1, const WeaveConfig& weave,
                                  const robotcore::safety::SafetyConfig& sc, double travel_speed_mm_s, bool is_t1_dry_run,
                                  std::vector<jobs::WaypointSpec>& out_wps) {
    robotcore::kinematics::FkTransform tf0{}, tf1{};
    if (s0.kind != jobs::WaypointKind::CARTESIAN || s1.kind != jobs::WaypointKind::CARTESIAN ||
        !robotcore::kinematics::PoseToFkTransform(s0.pos_mm[0], s0.pos_mm[1], s0.pos_mm[2], s0.quat_wxyz[0], s0.quat_wxyz[1], s0.quat_wxyz[2], s0.quat_wxyz[3], tf0) ||
        !robotcore::kinematics::PoseToFkTransform(s1.pos_mm[0], s1.pos_mm[1], s1.pos_mm[2], s1.quat_wxyz[0], s1.quat_wxyz[1], s1.quat_wxyz[2], s1.quat_wxyz[3], tf1)) return WeldStatus::INVALID_WEAVE;
    if (const auto ws = ValidateWeaveConfig(weave, travel_speed_mm_s, sc, is_t1_dry_run); ws != WeldStatus::OK) return ws;
    double scale = 0.25;
    if (const auto ss = DeriveWeldSpeedScale(travel_speed_mm_s, sc, is_t1_dry_run, scale); ss != WeldStatus::OK) return ss;
    const std::array<double, 3> d{s1.pos_mm[0] - s0.pos_mm[0], s1.pos_mm[1] - s0.pos_mm[1], s1.pos_mm[2] - s0.pos_mm[2]};
    const double len = std::hypot(d[0], std::hypot(d[1], d[2]));
    if (!std::isfinite(len)) return WeldStatus::INVALID_WEAVE;
    if (weave.pattern == WeavePattern::NONE || len <= 1e-6) { jobs::WaypointSpec ep = s1; ep.speed_scale = scale; out_wps.assign(1u, ep); return WeldStatus::OK; }
    const double bn = std::hypot(weave.lateral_dir_base[0], std::hypot(weave.lateral_dir_base[1], weave.lateral_dir_base[2]));
    const std::array<double, 3> b{weave.lateral_dir_base[0] / bn, weave.lateral_dir_base[1] / bn, weave.lateral_dir_base[2] / bn}, t{d[0] / len, d[1] / len, d[2] / len};
    const double proj = b[0] * t[0] + b[1] * t[1] + b[2] * t[2];
    std::array<double, 3> u{b[0] - proj * t[0], b[1] - proj * t[1], b[2] - proj * t[2]};
    const double un = std::hypot(u[0], std::hypot(u[1], u[2])), raw_cyc = len / weave.wavelength_mm;
    if (!std::isfinite(un) || un <= 1e-3 || !std::isfinite(raw_cyc) || raw_cyc > static_cast<double>((jobs::JobManager::kMaxWaypoints - 1u) / 8u)) return WeldStatus::INVALID_WEAVE;
    for (double& c : u) c /= un;
    const auto n_cyc = std::max<std::size_t>(1u, static_cast<std::size_t>(std::llround(raw_cyc)));
    const std::size_t per_cyc = 8u, steps = per_cyc * n_cyc;
    if (steps + 1u > jobs::JobManager::kMaxWaypoints) return WeldStatus::INVALID_WEAVE;
    const double sgn = ((s0.quat_wxyz[0] * s1.quat_wxyz[0] + s0.quat_wxyz[1] * s1.quat_wxyz[1] + s0.quat_wxyz[2] * s1.quat_wxyz[2] + s0.quat_wxyz[3] * s1.quat_wxyz[3]) < 0.0) ? -1.0 : 1.0;
    std::vector<jobs::WaypointSpec> cand_wps; cand_wps.reserve(steps);
    for (std::size_t k = 1; k <= steps; ++k) {
        jobs::WaypointSpec wp{jobs::WaypointKind::CARTESIAN, {}, s1.pos_mm, s1.quat_wxyz, scale};
        if (k < steps) {
            const double alpha = static_cast<double>(k) / static_cast<double>(steps);
            const double ph = std::fmod(static_cast<double>(k % per_cyc) / static_cast<double>(per_cyc), 1.0);
            const double A = weave.amplitude_mm, ang = 2.0 * kPi * ph;
            double lat = 0.0, lon = 0.0;
            if (weave.pattern == WeavePattern::TRIANGULAR) {
                lat = (ph < 0.25) ? (4.0 * A * ph) : ((ph < 0.75) ? (A * (2.0 - 4.0 * ph)) : (A * (4.0 * ph - 4.0)));
            } else if (weave.pattern == WeavePattern::SINUSOIDAL) {
                lat = A * std::sin(ang);
            } else if (weave.pattern == WeavePattern::LINEAR) {
                if (ph < 0.20) lat = 5.0 * A * ph;
                else if (ph < 0.30) lat = A;
                else if (ph < 0.70) lat = A * (1.0 - 5.0 * (ph - 0.30));
                else if (ph < 0.80) lat = -A;
                else lat = -A * (1.0 - 5.0 * (ph - 0.80));
            } else if (weave.pattern == WeavePattern::CIRCULAR) {
                lat = A * std::sin(ang); lon = A * (1.0 - std::cos(ang));
            } else if (weave.pattern == WeavePattern::FIGURE8) {
                lat = A * std::sin(ang); lon = 0.5 * A * weave.figure8_ratio * std::sin(2.0 * ang);
            } else {
                lat = A * std::sin(ang); lon = 0.3 * A * (1.0 - std::cos(2.0 * ang));
            }
            const double s_lon = std::clamp(alpha * len + lon, 0.0, len);
            for (std::size_t a = 0; a < 3; ++a) wp.pos_mm[a] = s0.pos_mm[a] + s_lon * t[a] + lat * u[a];
            double qn = 0.0;
            for (std::size_t i = 0; i < 4; ++i) { wp.quat_wxyz[i] = (1.0 - alpha) * s0.quat_wxyz[i] + alpha * sgn * s1.quat_wxyz[i]; qn += wp.quat_wxyz[i] * wp.quat_wxyz[i]; }
            qn = std::sqrt(qn);
            for (double& qi : wp.quat_wxyz) qi = (qn > 1e-12) ? (qi / qn) : 0.0;
            if (qn <= 1e-12) wp.quat_wxyz[0] = 1.0;
        }
        cand_wps.push_back(wp);
    }
    out_wps = std::move(cand_wps);
    return WeldStatus::OK;
}

WeldProcessFeedback SimulatedWeldProcessPort::ReadProcessFeedback(uint64_t now_ns) noexcept {
    WeldProcessFeedback fb{(now_ns > stale_lag_ns_) ? (now_ns - stale_lag_ns_) : 0ULL, ++fb_seq_, gas_ok_, power_fault_, false};
    fb.arc_established = force_arc_welded_ || (arc_was_enabled_ && gas_ok_ && !power_fault_ && !force_arc_loss_ &&
                                               now_ns >= arc_enable_since_ns_ && (now_ns - arc_enable_since_ns_) >= ignition_delay_ns_);
    if (fb.arc_established) {
        fb.measured_wire_feed_mm_min = last_cmd_.requested_wire_feed_mm_min * 0.985;
        fb.measured_voltage_v = last_cmd_.requested_voltage_v * 0.99 + 0.15;
        fb.measured_current_a = last_cmd_.requested_current_a * 0.98 + 1.25;
    }
    return fb;
}
void SimulatedWeldProcessPort::ApplyWeldCommand(const WeldCommandOutput& cmd, uint64_t now_ns) noexcept {
    last_cmd_ = cmd;
    if (cmd.arc_enable_cmd && !cmd.dry_run_active) {
        if (!arc_was_enabled_) { arc_enable_since_ns_ = now_ns; arc_was_enabled_ = true; }
    } else { arc_was_enabled_ = false; arc_enable_since_ns_ = 0ULL; }
}

WeldProcessController::WeldProcessController(IWeldProcessPort& port) noexcept : port_(port) {}
void WeldProcessController::PublishCommand(uint64_t now_ns, bool gas_on, bool arc_on, bool dry_run,
                                           double wire_mm_min, double volt_v, double curr_a, double travel_mm_s) noexcept {
    if (now_ns > last_step_ns_) last_step_ns_ = now_ns;
    last_cmd_ = {last_step_ns_, ++cmd_seq_, gas_on && !dry_run, arc_on && !dry_run, dry_run, wire_mm_min, volt_v, curr_a, travel_mm_s};
    port_.ApplyWeldCommand(last_cmd_, last_step_ns_);
}
WeldStatus WeldProcessController::ConfigureRecipe(const WeldRecipe& recipe, const robotcore::safety::SafetyConfig& sc) {
    if (state_ == WeldState::FAULT_LATCHED) return WeldStatus::FAULT_LATCHED;
    if (state_ != WeldState::IDLE) return WeldStatus::BUSY;
    if (const auto s = ValidateWeldRecipe(recipe, sc); s != WeldStatus::OK) return s;
    if (weave_.pattern != WeavePattern::NONE) {
        if (const auto ws = ValidateWeaveConfig(weave_, recipe.travel_speed_mm_s, sc); ws != WeldStatus::OK) return ws;
    }
    recipe_ = recipe; recipe_configured_ = true; return WeldStatus::OK;
}
WeldStatus WeldProcessController::ConfigureWeave(const WeaveConfig& weave, const robotcore::safety::SafetyConfig& sc) noexcept {
    if (!recipe_configured_) return WeldStatus::NOT_READY;
    if (state_ == WeldState::FAULT_LATCHED) return WeldStatus::FAULT_LATCHED;
    if (state_ != WeldState::IDLE) return WeldStatus::BUSY;
    if (const auto s = ValidateWeaveConfig(weave, recipe_.travel_speed_mm_s, sc); s != WeldStatus::OK) return s;
    weave_ = weave; return WeldStatus::OK;
}
void WeldProcessController::AbortArcImmediately(WeldFaultCode code, uint64_t now_ns) noexcept {
    state_ = WeldState::FAULT_LATCHED; fault_code_ = code; dry_run_active_ = false; arc_loss_since_ns_ = 0ULL;
    PublishCommand(now_ns, false, false, false, 0.0, 0.0, 0.0, 0.0);
}
WeldStatus WeldProcessController::ClearFaultWhenSafe(uint64_t now_ns, const WeldMotionContext& ctx) noexcept {
    if (state_ != WeldState::FAULT_LATCHED && state_ != WeldState::IDLE) return WeldStatus::BUSY;
    if (now_ns == 0ULL || now_ns < last_step_ns_ || IsMotionFaulted(ctx) || ctx.runner_state != jobs::RunnerState::IDLE) return WeldStatus::NOT_READY;
    last_fb_ = port_.ReadProcessFeedback(now_ns);
    if (!IsFeedbackValidAndFresh(last_fb_, now_ns, recipe_configured_ ? recipe_.stale_feedback_ns : 15000000ULL) ||
        last_fb_.power_source_fault || !last_fb_.gas_pressure_ok || last_fb_.arc_established) return WeldStatus::NOT_READY;
    state_ = WeldState::IDLE; fault_code_ = WeldFaultCode::NONE; dry_run_active_ = false; arc_loss_since_ns_ = 0ULL;
    PublishCommand(now_ns, false, false, false, 0.0, 0.0, 0.0, 0.0);
    return WeldStatus::OK;
}
WeldStatus WeldProcessController::RequestArcStart(uint64_t now_ns, const WeldMotionContext& ctx) noexcept {
    if (!recipe_configured_) return WeldStatus::NOT_READY;
    if (state_ == WeldState::FAULT_LATCHED) return WeldStatus::FAULT_LATCHED;
    if (state_ != WeldState::IDLE) return WeldStatus::BUSY;
    if (now_ns == 0ULL || now_ns < last_step_ns_) { AbortArcImmediately(WeldFaultCode::STALE_FEEDBACK, last_step_ns_); return WeldStatus::FAULT_LATCHED; }
    if (IsMotionFaulted(ctx)) { AbortArcImmediately(WeldFaultCode::MOTION_SAFETY_FAULT, now_ns); return WeldStatus::FAULT_LATCHED; }
    if ((!ctx.dry_run && !jobs::AllowsLiveWeldArc(ctx.mode)) || (ctx.dry_run && !jobs::AllowsDryRunWeld(ctx.mode))) return WeldStatus::MODE_FORBIDDEN;
    if (!IsValidOverride(ctx.speed_override) || ctx.runner_state != jobs::RunnerState::TRAJECTORY_ACTIVE) return WeldStatus::NOT_READY;
    last_fb_ = port_.ReadProcessFeedback(now_ns);
    if (!IsFeedbackValidAndFresh(last_fb_, now_ns, recipe_.stale_feedback_ns)) { AbortArcImmediately(WeldFaultCode::STALE_FEEDBACK, now_ns); return WeldStatus::FAULT_LATCHED; }
    if (last_fb_.power_source_fault) { AbortArcImmediately(WeldFaultCode::POWER_SOURCE_FAULT, now_ns); return WeldStatus::FAULT_LATCHED; }
    if (!ctx.dry_run && !last_fb_.gas_pressure_ok) { AbortArcImmediately(WeldFaultCode::GAS_LOSS, now_ns); return WeldStatus::FAULT_LATCHED; }
    dry_run_active_ = ctx.dry_run; fault_code_ = WeldFaultCode::NONE; state_ = WeldState::PREFLOW; phase_enter_ns_ = now_ns; arc_loss_since_ns_ = 0ULL;
    PublishCommand(now_ns, !dry_run_active_, false, dry_run_active_, 0.0, 0.0, 0.0, recipe_.travel_speed_mm_s);
    return WeldStatus::OK;
}
WeldStatus WeldProcessController::RequestArcStop(uint64_t now_ns) noexcept {
    if (state_ == WeldState::FAULT_LATCHED) return WeldStatus::FAULT_LATCHED;
    if (state_ == WeldState::IDLE || state_ == WeldState::CRATER_FILL || state_ == WeldState::POSTFLOW) return WeldStatus::OK;
    if (now_ns == 0ULL || now_ns < last_step_ns_) { AbortArcImmediately(WeldFaultCode::STALE_FEEDBACK, last_step_ns_); return WeldStatus::FAULT_LATCHED; }
    if (dry_run_active_ || state_ == WeldState::PREFLOW || state_ == WeldState::IGNITING) {
        state_ = WeldState::IDLE; dry_run_active_ = false; arc_loss_since_ns_ = 0ULL; PublishCommand(now_ns, false, false, false, 0, 0, 0, 0); return WeldStatus::OK;
    }
    phase_enter_ns_ = now_ns;
    if (recipe_.crater_fill_ns > 0ULL) {
        state_ = WeldState::CRATER_FILL;
        PublishCommand(now_ns, true, true, false, recipe_.crater_wire_feed_mm_min, recipe_.crater_voltage_v, recipe_.current_a * 0.7, recipe_.travel_speed_mm_s);
    } else {
        arc_loss_since_ns_ = 0ULL;
        state_ = (recipe_.postflow_ns > 0ULL) ? WeldState::POSTFLOW : WeldState::IDLE;
        PublishCommand(now_ns, state_ == WeldState::POSTFLOW, false, false, 0, 0, 0, 0);
    }
    return WeldStatus::OK;
}
WeldStatus WeldProcessController::StepCycle(uint64_t now_ns, const WeldMotionContext& ctx) noexcept {
    last_fb_ = port_.ReadProcessFeedback(now_ns);
    if (state_ == WeldState::FAULT_LATCHED) { PublishCommand(now_ns, false, false, false, 0, 0, 0, 0); return WeldStatus::FAULT_LATCHED; }
    if (state_ == WeldState::IDLE) { PublishCommand(now_ns, false, false, false, 0, 0, 0, 0); return WeldStatus::OK; }
    if (now_ns < last_step_ns_ || now_ns < phase_enter_ns_ || !IsFeedbackValidAndFresh(last_fb_, now_ns, recipe_.stale_feedback_ns)) {
        AbortArcImmediately(WeldFaultCode::STALE_FEEDBACK, last_step_ns_); return WeldStatus::FAULT_LATCHED;
    }
    if (IsMotionFaulted(ctx)) { AbortArcImmediately(WeldFaultCode::MOTION_SAFETY_FAULT, now_ns); return WeldStatus::FAULT_LATCHED; }
    if (last_fb_.power_source_fault) { AbortArcImmediately(WeldFaultCode::POWER_SOURCE_FAULT, now_ns); return WeldStatus::FAULT_LATCHED; }
    if (!dry_run_active_ && !last_fb_.gas_pressure_ok) { AbortArcImmediately(WeldFaultCode::GAS_LOSS, now_ns); return WeldStatus::FAULT_LATCHED; }
    if (ctx.dry_run != dry_run_active_ || (!dry_run_active_ && !jobs::AllowsLiveWeldArc(ctx.mode)) ||
        (dry_run_active_ && !jobs::AllowsDryRunWeld(ctx.mode))) {
        AbortArcImmediately(WeldFaultCode::MODE_VIOLATION, now_ns); return WeldStatus::FAULT_LATCHED;
    }
    if (state_ != WeldState::POSTFLOW && (ctx.runner_state != jobs::RunnerState::TRAJECTORY_ACTIVE || !IsValidOverride(ctx.speed_override))) {
        AbortArcImmediately(WeldFaultCode::FEED_HOLD_ABORT, now_ns); return WeldStatus::FAULT_LATCHED;
    }
    auto check_arc_loss_tripped = [&]() noexcept -> bool {
        if (last_fb_.arc_established) { arc_loss_since_ns_ = 0ULL; return false; }
        if (recipe_.arc_loss_timeout_ns == 0ULL) return true;
        if (arc_loss_since_ns_ == 0ULL) { arc_loss_since_ns_ = now_ns; return false; }
        return now_ns >= arc_loss_since_ns_ && (now_ns - arc_loss_since_ns_) >= recipe_.arc_loss_timeout_ns;
    };
    const uint64_t elapsed = now_ns - phase_enter_ns_;
    if (state_ == WeldState::PREFLOW) {
        if (elapsed >= recipe_.preflow_ns) {
            phase_enter_ns_ = now_ns; arc_loss_since_ns_ = 0ULL; state_ = dry_run_active_ ? WeldState::ARC_ACTIVE : WeldState::IGNITING;
            PublishCommand(now_ns, !dry_run_active_, !dry_run_active_, dry_run_active_, dry_run_active_ ? 0.0 : recipe_.wire_feed_mm_min,
                           dry_run_active_ ? 0.0 : recipe_.voltage_v, dry_run_active_ ? 0.0 : recipe_.current_a, recipe_.travel_speed_mm_s);
        } else { PublishCommand(now_ns, !dry_run_active_, false, dry_run_active_, 0.0, 0.0, 0.0, recipe_.travel_speed_mm_s); }
    } else if (state_ == WeldState::IGNITING) {
        if (last_fb_.arc_established) { state_ = WeldState::ARC_ACTIVE; phase_enter_ns_ = now_ns; arc_loss_since_ns_ = 0ULL; }
        else if (elapsed >= recipe_.ignition_timeout_ns) { AbortArcImmediately(WeldFaultCode::ARC_IGNITION_TIMEOUT, now_ns); return WeldStatus::FAULT_LATCHED; }
        PublishCommand(now_ns, true, true, false, recipe_.wire_feed_mm_min, recipe_.voltage_v, recipe_.current_a, recipe_.travel_speed_mm_s);
    } else if (state_ == WeldState::ARC_ACTIVE) {
        if (!dry_run_active_ && check_arc_loss_tripped()) { AbortArcImmediately(WeldFaultCode::ARC_LOSS, now_ns); return WeldStatus::FAULT_LATCHED; }
        PublishCommand(now_ns, !dry_run_active_, !dry_run_active_, dry_run_active_, dry_run_active_ ? 0.0 : recipe_.wire_feed_mm_min,
                       dry_run_active_ ? 0.0 : recipe_.voltage_v, dry_run_active_ ? 0.0 : recipe_.current_a, recipe_.travel_speed_mm_s);
    } else if (state_ == WeldState::CRATER_FILL) {
        if (check_arc_loss_tripped()) { AbortArcImmediately(WeldFaultCode::ARC_LOSS, now_ns); return WeldStatus::FAULT_LATCHED; }
        if (elapsed >= recipe_.crater_fill_ns) {
            phase_enter_ns_ = now_ns; arc_loss_since_ns_ = 0ULL; state_ = (recipe_.postflow_ns > 0ULL) ? WeldState::POSTFLOW : WeldState::IDLE;
            PublishCommand(now_ns, state_ == WeldState::POSTFLOW, false, false, 0.0, 0.0, 0.0, 0.0);
        } else { PublishCommand(now_ns, true, true, false, recipe_.crater_wire_feed_mm_min, recipe_.crater_voltage_v, recipe_.current_a * 0.7, recipe_.travel_speed_mm_s); }
    } else if (state_ == WeldState::POSTFLOW) {
        if (elapsed >= recipe_.postflow_ns) { state_ = WeldState::IDLE; dry_run_active_ = false; arc_loss_since_ns_ = 0ULL; PublishCommand(now_ns, false, false, false, 0, 0, 0, 0); }
        else { PublishCommand(now_ns, true, false, false, 0.0, 0.0, 0.0, 0.0); }
    }
    return WeldStatus::OK;
}
}  // namespace robotcontroller::welding
