#include "robotcore/safety/SafetyDynamicLimits.hpp"
#include "robotcore/config/RobotPackageLoader.hpp"
#include <algorithm>
#include <cmath>

namespace robotcore::safety {
namespace {

constexpr uint64_t kMaxCycleNs = 1000000000ULL;
constexpr double kInvSqrt2 = 0.70710678118654752440;

bool Finite(double v) noexcept { return std::isfinite(v); }
double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

bool ValidateSafetyBounds(const SafetyConfig& cfg) noexcept {
    if (cfg.num_joints < DYNAMIC_LIMITS_MIN_JOINTS || cfg.num_joints > MAX_JOINTS ||
        cfg.num_external_axes < 0 || cfg.num_external_axes > MAX_EXTERNAL_AXES ||
        cfg.cycle_ns == 0ULL || cfg.cycle_ns > kMaxCycleNs) return false;
    const int arm_dof = cfg.num_joints - cfg.num_external_axes;
    if (arm_dof < DYNAMIC_LIMITS_MIN_JOINTS || arm_dof > 7) return false;
    for (int i = 0; i < MAX_JOINTS; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!Finite(cfg.q_min[u]) || !Finite(cfg.q_max[u]) ||
            !Finite(cfg.qd_max[u]) || !Finite(cfg.qdd_max[u])) return false;
        if (i < cfg.num_joints &&
            (!(cfg.q_min[u] < cfg.q_max[u]) || !(cfg.qd_max[u] > 0.0) || !(cfg.qdd_max[u] > 0.0))) {
            return false;
        }
    }
    return true;
}

bool BrakeFromZeroAccel(double v_in, double a_max, double j_max, double& dq, double& dt) noexcept {
    if (!Finite(v_in) || v_in < 0.0) return false;
    if (v_in == 0.0) { dq = dt = 0.0; return true; }
    const double s_v = std::sqrt(v_in), s_j = std::sqrt(j_max);
    const double a_peak = s_v * s_j;
    if (Finite(a_peak) && a_peak <= a_max) {
        const double t_j_tri = s_v / s_j;
        if (!Finite(t_j_tri)) return false;
        dt = 2.0 * t_j_tri;
        dq = v_in * t_j_tri;
    } else {
        dt = (v_in / a_max) + (a_max / j_max);
        dq = 0.5 * v_in * dt;
    }
    return Finite(dt) && dt >= 0.0 && Finite(dq) && dq >= 0.0;
}

}  // namespace

const char* ToString(DynamicLimitsStatus status) noexcept {
    static constexpr const char* kNames[] = {
        "OK", "INVALID_SAFETY_CONFIG", "MISSING_JERK_LIMITS",
        "INVALID_JERK_LIMITS", "INVALID_MARGIN_SCALE", "INVALID_INPUT", "NUMERICAL_OVERFLOW"
    };
    const auto idx = static_cast<std::size_t>(status);
    return (idx < sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "UNKNOWN";
}

bool IsValidSafetyDynamicLimits(const SafetyConfig& cfg, const SafetyDynamicLimitsPod& limits) noexcept {
    if (!ValidateSafetyBounds(cfg) || limits.enabled != 1u || limits.num_joints != cfg.num_joints ||
        !Finite(limits.braking_margin_scale) || limits.braking_margin_scale < 1.0) return false;
    for (uint8_t b : limits.reserved) if (b != 0u) return false;
    for (int i = 0; i < MAX_JOINTS; ++i) {
        const double j = limits.j_max[static_cast<std::size_t>(i)];
        if (!Finite(j) || (i < cfg.num_joints ? !(j > 0.0) : (j != 0.0))) return false;
    }
    return true;
}

DynamicLimitsStatus BuildSafetyDynamicLimits(
    const SafetyConfig& cfg, const std::array<double, MAX_JOINTS>& j_max,
    SafetyDynamicLimitsPod& out, double braking_margin_scale) noexcept {
    if (!ValidateSafetyBounds(cfg)) return DynamicLimitsStatus::INVALID_SAFETY_CONFIG;
    if (!Finite(braking_margin_scale) || braking_margin_scale < 1.0) return DynamicLimitsStatus::INVALID_MARGIN_SCALE;
    SafetyDynamicLimitsPod cand{};
    cand.braking_margin_scale = braking_margin_scale;
    cand.num_joints = cfg.num_joints;
    for (int i = 0; i < MAX_JOINTS; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!Finite(j_max[u]) || (i < cfg.num_joints ? !(j_max[u] > 0.0) : (j_max[u] != 0.0))) {
            return DynamicLimitsStatus::INVALID_JERK_LIMITS;
        }
        cand.j_max[u] = (i < cfg.num_joints) ? j_max[u] : 0.0;
    }
    cand.enabled = 1u;
    out = cand;
    return DynamicLimitsStatus::OK;
}

DynamicLimitsStatus BuildSafetyDynamicLimits(
    const config::RobotPackage& pkg, SafetyDynamicLimitsPod& out, double braking_margin_scale) noexcept {
    if (!ValidateSafetyBounds(pkg.safety)) return DynamicLimitsStatus::INVALID_SAFETY_CONFIG;
    if (!pkg.motion.has_jerk_limits) return DynamicLimitsStatus::MISSING_JERK_LIMITS;
    return BuildSafetyDynamicLimits(pkg.safety, pkg.motion.all_max_jerk_rad_s3, out, braking_margin_scale);
}

bool ComputeJerkLimitedStoppingEnvelope(
    double v0, double a0, double a_max, double j_max,
    double braking_margin_scale, JerkStoppingEnvelopePod& out) noexcept {
    if (!Finite(v0) || !Finite(a0) || !Finite(a_max) || !Finite(j_max) || !Finite(braking_margin_scale) ||
        !(a_max > 0.0) || !(j_max > 0.0) || !(braking_margin_scale >= 1.0)) return false;
    if (v0 == 0.0 && a0 == 0.0) { out = JerkStoppingEnvelopePod{}; return true; }

    const double sign = (v0 > 0.0) ? 1.0 : ((v0 < 0.0) ? -1.0 : ((a0 > 0.0) ? 1.0 : -1.0));
    const double v = sign * v0, a = sign * a0;
    double raw_final = 0.0, raw_min = 0.0, raw_max = 0.0, raw_time = 0.0;

    if (a >= 0.0) {
        // Case 1: a0 == 0 or pre-brake phase (a0 * v0 > 0 or v0 == 0, a0 != 0).
        const double t0 = a / j_max, v1 = v + 0.5 * a * t0, dq0 = t0 * (v + (a * t0) / 3.0);
        double dq_dec = 0.0, t_dec = 0.0;
        if (!Finite(t0) || !Finite(v1) || !Finite(dq0) ||
            !BrakeFromZeroAccel(v1, a_max, j_max, dq_dec, t_dec)) return false;
        raw_final = dq0 + dq_dec; raw_max = std::max(0.0, raw_final); raw_time = t0 + t_dec;
    } else {
        // Case 2: already decelerating against velocity (a = -b < 0).
        const double b = -a, t_ramp = b / j_max, dv_min = 0.5 * b * t_ramp;
        if (!Finite(t_ramp) || !Finite(dv_min)) return false;
        if (v >= dv_min) {
            if (b > a_max) {
                const double t_pre = (b - a_max) / j_max;
                const double dq_pre = t_pre * (v - t_pre * (b / 3.0 + a_max / 6.0));
                const double v_rem = v - 0.5 * (b + a_max) * t_pre;
                const double t_j = a_max / j_max, v2 = 0.5 * a_max * t_j;
                const double t_c = std::max(0.0, (v_rem - v2) / a_max);
                raw_final = dq_pre + 0.5 * (v_rem + v2) * t_c + (v2 * t_j) / 3.0;
                raw_max = std::max(0.0, raw_final); raw_time = t_pre + t_c + t_j;
            } else {
                const double a_p_raw = std::hypot(std::sqrt(j_max) * std::sqrt(v), b * kInvSqrt2);
                if (Finite(a_p_raw) && a_p_raw <= a_max) {
                    const double a_p = std::clamp(a_p_raw, b, a_max);
                    const double t1 = (a_p - b) / j_max, t2 = a_p / j_max;
                    raw_final = t1 * (v - t1 * (b / 3.0 + a_p / 6.0)) + (a_p * t2 * t2) / 6.0;
                    raw_max = std::max(0.0, raw_final); raw_time = t1 + t2;
                } else {
                    const double t_jm = a_max / j_max, t_to = (a_max - b) / j_max;
                    const double dv_to = 0.5 * (b + a_max) * t_to, dv_fr = 0.5 * a_max * t_jm;
                    if (!Finite(t_jm) || !Finite(dv_to) || !Finite(dv_fr)) return false;
                    const double dq1 = t_to * (v - t_to * (b / 3.0 + a_max / 6.0));
                    const double v1 = v - dv_to, t_c = std::max(0.0, (v1 - dv_fr) / a_max);
                    raw_final = dq1 + 0.5 * (v1 + dv_fr) * t_c + (a_max * t_jm * t_jm) / 6.0;
                    raw_max = std::max(0.0, raw_final); raw_time = t_to + t_c + t_jm;
                }
            }
        } else {
            // Strong deceleration forces velocity zero-crossing & reverse overshoot.
            const double r = (dv_min > 0.0) ? std::clamp(v / dv_min, 0.0, 1.0) : 0.0;
            const double t_zero = t_ramp * (r / (1.0 + std::sqrt(std::max(0.0, 1.0 - r))));
            const double dq_fwd = std::max(0.0, t_zero * (v + t_zero * (-0.5 * b + (j_max * t_zero) / 6.0)));
            const double dq_az = t_ramp * (v - (b * t_ramp) / 3.0);
            double dq_rev = 0.0, t_rev = 0.0;
            if (!Finite(t_zero) || !Finite(dq_fwd) || !Finite(dq_az) ||
                !BrakeFromZeroAccel(dv_min - v, a_max, j_max, dq_rev, t_rev)) return false;
            raw_final = dq_az - dq_rev;
            raw_max = std::max(0.0, std::max(dq_fwd, raw_final));
            raw_min = std::min(0.0, raw_final);
            raw_time = t_ramp + t_rev;
        }
    }

    const double s_final = (sign > 0.0) ? raw_final : -raw_final;
    const double s_min = (sign > 0.0) ? raw_min : -raw_max;
    const double s_max = (sign > 0.0) ? raw_max : -raw_min;
    JerkStoppingEnvelopePod res{
        CleanZero(std::max(std::abs(s_min), std::abs(s_max)) * braking_margin_scale),
        CleanZero(raw_time), CleanZero(s_final),
        CleanZero(s_min * braking_margin_scale), CleanZero(s_max * braking_margin_scale)};
    if (!Finite(res.stopping_distance) || res.stopping_distance < 0.0 ||
        !Finite(res.stopping_time_s) || res.stopping_time_s < 0.0 || !Finite(res.final_delta_q) ||
        !Finite(res.min_delta_q) || res.min_delta_q > 0.0 ||
        !Finite(res.max_delta_q) || res.max_delta_q < 0.0) return false;
    out = res;
    return true;
}

bool ComputeJerkLimitedStoppingDistance(
    double v0, double a0, double a_max, double j_max,
    double braking_margin_scale, double& out_distance) noexcept {
    JerkStoppingEnvelopePod env{};
    if (!ComputeJerkLimitedStoppingEnvelope(v0, a0, a_max, j_max, braking_margin_scale, env)) return false;
    out_distance = env.stopping_distance;
    return true;
}

}  // namespace robotcore::safety
