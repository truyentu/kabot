#include "robotcontroller/welding/LiveSeamTrackerSupervisor.hpp"
#include <algorithm>
#include <cmath>

namespace robotcontroller::welding {
namespace {
constexpr double kSafeFloatCapMm = 4.9999;

bool Normalize3(const std::array<double, 3>& v, std::array<double, 3>& out) noexcept {
    if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) return false;
    const double n = std::hypot(v[0], std::hypot(v[1], v[2]));
    if (!std::isfinite(n) || n <= 1.0e-6) return false;
    out = {v[0] / n, v[1] / n, v[2] / n};
    return true;
}

bool BuildDarbouxAxes(const std::array<double, 3>& tangent_in, const std::array<double, 3>& normal_in,
                      std::array<double, 3>& out_cross, std::array<double, 3>& out_normal) noexcept {
    std::array<double, 3> t{}, n_u{};
    if (!Normalize3(tangent_in, t) || !Normalize3(normal_in, n_u)) return false;
    const double proj = n_u[0] * t[0] + n_u[1] * t[1] + n_u[2] * t[2];
    if (!Normalize3({n_u[0] - proj * t[0], n_u[1] - proj * t[1], n_u[2] - proj * t[2]}, out_normal)) return false;
    return Normalize3({out_normal[1] * t[2] - out_normal[2] * t[1], out_normal[2] * t[0] - out_normal[0] * t[2], out_normal[0] * t[1] - out_normal[1] * t[0]}, out_cross);
}
}  // namespace

const char* ToString(SeamTrackSupervisorState s) noexcept {
    static const char* const kNames[] = {"OFF", "ARMED", "TRACKING", "LOST_DECAY", "PERCEPTION_OFFLINE", "FAULT_ABORTED"};
    return static_cast<unsigned>(s) < 6u ? kNames[static_cast<unsigned>(s)] : "UNKNOWN";
}

bool LiveSeamTrackerSupervisor::Configure(const SeamTrackSupervisorConfig& cfg, bool allow_seam_offset) noexcept {
    if (!std::isfinite(cfg.max_lateral_mm) || cfg.max_lateral_mm <= 0.0 || cfg.max_lateral_mm > kHardMaxOffsetMm ||
        !std::isfinite(cfg.max_height_mm) || cfg.max_height_mm <= 0.0 || cfg.max_height_mm > kHardMaxOffsetMm ||
        !std::isfinite(cfg.max_step_rate_mm_s) || cfg.max_step_rate_mm_s <= 0.0 || cfg.max_step_rate_mm_s > kHardMaxStepRateMmS ||
        cfg.max_stale_ns < kMinStaleNs || cfg.max_stale_ns > kMaxStaleNs || (cfg.enabled && !allow_seam_offset)) {
        return false;
    }
    cfg_ = cfg;
    if (!cfg_.enabled) {
        cmd_lat_mm_ = cmd_hgt_mm_ = 0.0; state_ = SeamTrackSupervisorState::OFF; last_decision_ = {};
    } else if (state_ == SeamTrackSupervisorState::OFF || state_ == SeamTrackSupervisorState::FAULT_ABORTED) {
        cmd_lat_mm_ = cmd_hgt_mm_ = 0.0; state_ = SeamTrackSupervisorState::ARMED;
        last_decision_ = {state_, false, false, {}, 0.0, 0.0, 0.0, 0u};
    }
    return true;
}

void LiveSeamTrackerSupervisor::Reset() noexcept {
    has_prop_ = false; prop_ = {}; last_eval_ns_ = 0; cmd_lat_mm_ = cmd_hgt_mm_ = 0.0;
    state_ = cfg_.enabled ? SeamTrackSupervisorState::ARMED : SeamTrackSupervisorState::OFF;
    last_decision_ = {state_, false, false, {}, 0.0, 0.0, 0.0, 0u};
}

void LiveSeamTrackerSupervisor::LatchFaultAbort() noexcept {
    cfg_.enabled = false; cmd_lat_mm_ = cmd_hgt_mm_ = 0.0; state_ = SeamTrackSupervisorState::FAULT_ABORTED;
    last_decision_ = {state_, false, false, {}, 0.0, 0.0, 0.0, has_prop_ ? prop_.lost_frames : 0u};
}

void LiveSeamTrackerSupervisor::IngestProposal(const SeamSensorProposalInput& prop) noexcept { prop_ = prop; has_prop_ = true; }

SeamSupervisorDecision LiveSeamTrackerSupervisor::Evaluate(
    uint64_t now_ns, bool trajectory_active, bool arc_on,
    const std::array<double, 3>& seam_tangent_base, const std::array<double, 3>& surface_normal_base) noexcept {
    const uint64_t prev_eval_ns = last_eval_ns_;
    const bool mono_ok = (prev_eval_ns == 0ULL || now_ns >= prev_eval_ns);
    const double dt_s = (prev_eval_ns == 0ULL) ? 1.0e-3
                        : ((now_ns > prev_eval_ns) ? std::clamp(static_cast<double>(now_ns - prev_eval_ns) * 1.0e-9, 0.0, 0.1) : 0.0);
    if (mono_ok) last_eval_ns_ = now_ns;

    auto make_zero = [&](SeamTrackSupervisorState st) noexcept {
        cmd_lat_mm_ = cmd_hgt_mm_ = 0.0; state_ = st;
        const double conf = (has_prop_ && std::isfinite(prop_.confidence)) ? std::clamp(prop_.confidence, 0.0, 1.0) : 0.0;
        last_decision_ = {st, false, false, {}, 0.0, 0.0, conf, has_prop_ ? prop_.lost_frames : 0u};
        return last_decision_;
    };

    if (state_ == SeamTrackSupervisorState::FAULT_ABORTED) return make_zero(SeamTrackSupervisorState::FAULT_ABORTED);
    if (!cfg_.enabled) return make_zero(SeamTrackSupervisorState::OFF);
    if (!trajectory_active || (cfg_.require_arc_on && !arc_on)) {
        return make_zero((has_prop_ && !prop_.perception_online) ? SeamTrackSupervisorState::PERCEPTION_OFFLINE : SeamTrackSupervisorState::ARMED);
    }
    if (!has_prop_) return make_zero(SeamTrackSupervisorState::ARMED);
    if (!prop_.perception_online) return make_zero(SeamTrackSupervisorState::PERCEPTION_OFFLINE);

    std::array<double, 3> cross_axis{}, normal_axis{};
    const bool fresh = mono_ok && (prop_.ts_ns > 0ULL && now_ns >= prop_.ts_ns && (now_ns - prop_.ts_ns) <= cfg_.max_stale_ns);
    const bool finite_prop = std::isfinite(prop_.lateral_offset_mm) && std::isfinite(prop_.height_offset_mm) &&
                             std::isfinite(prop_.confidence) && prop_.confidence >= 0.0;
    if (!fresh || !finite_prop || !prop_.valid || prop_.tracking_lost ||
        !BuildDarbouxAxes(seam_tangent_base, surface_normal_base, cross_axis, normal_axis)) {
        return make_zero(SeamTrackSupervisorState::LOST_DECAY);
    }

    double tgt_lat = std::clamp(prop_.lateral_offset_mm, -cfg_.max_lateral_mm, cfg_.max_lateral_mm);
    double tgt_hgt = std::clamp(prop_.height_offset_mm, -cfg_.max_height_mm, cfg_.max_height_mm);
    const double user_rad = std::hypot(tgt_lat, tgt_hgt);
    const bool clamped = (std::fabs(tgt_lat - prop_.lateral_offset_mm) > 1.0e-9) ||
                         (std::fabs(tgt_hgt - prop_.height_offset_mm) > 1.0e-9) || (user_rad > kHardMaxOffsetMm + 1.0e-9);
    tgt_lat = std::clamp(tgt_lat, -kSafeFloatCapMm, kSafeFloatCapMm);
    tgt_hgt = std::clamp(tgt_hgt, -kSafeFloatCapMm, kSafeFloatCapMm);
    if (const double rad = std::hypot(tgt_lat, tgt_hgt); rad > kSafeFloatCapMm) {
        tgt_lat *= (kSafeFloatCapMm / rad); tgt_hgt *= (kSafeFloatCapMm / rad);
    }

    const double d_lat = tgt_lat - cmd_lat_mm_, d_hgt = tgt_hgt - cmd_hgt_mm_;
    const double step_dist = std::hypot(d_lat, d_hgt), max_step = cfg_.max_step_rate_mm_s * dt_s;
    if (step_dist > max_step && step_dist > 1.0e-12) {
        const double r = max_step / step_dist; cmd_lat_mm_ += d_lat * r; cmd_hgt_mm_ += d_hgt * r;
    } else if (dt_s > 0.0 || prev_eval_ns == 0ULL) {
        cmd_lat_mm_ = tgt_lat; cmd_hgt_mm_ = tgt_hgt;
    }

    SeamSupervisorDecision dec{SeamTrackSupervisorState::TRACKING, true, clamped, {}, cmd_lat_mm_, cmd_hgt_mm_,
                               std::clamp(prop_.confidence, 0.0, 1.0), prop_.lost_frames};
    for (std::size_t k = 0; k < 3u; ++k) {
        dec.base_offset_mm_rad[k] = static_cast<float>(std::clamp(cmd_lat_mm_ * cross_axis[k] + cmd_hgt_mm_ * normal_axis[k], -kSafeFloatCapMm, kSafeFloatCapMm));
    }
    state_ = SeamTrackSupervisorState::TRACKING; last_decision_ = dec;
    return dec;
}

}  // namespace robotcontroller::welding
