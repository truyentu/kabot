#include "robotcore/kinematics/WristSingularityHandler.hpp"
#include <algorithm>
#include <cmath>

namespace robotcore::kinematics {
namespace {

constexpr double MAX_THRESHOLD_RAD = 0.5 * PI;

bool AllFinite6(const std::array<double, MAX_ROBOT_JOINTS>& q) noexcept {
    for (double v : q) if (!std::isfinite(v)) return false;
    return true;
}

bool ValidThreshold(double threshold_rad) noexcept {
    return std::isfinite(threshold_rad) && threshold_rad > 0.0 && threshold_rad <= MAX_THRESHOLD_RAD;
}

bool ValidPlan(const WristSingularityPlan& p) noexcept {
    return p.valid && ValidThreshold(p.threshold_rad) &&
           std::isfinite(p.start_j4_rad) && std::isfinite(p.start_j5_rad) && std::isfinite(p.start_j6_rad) &&
           std::isfinite(p.end_j4_rad) && std::isfinite(p.end_j5_rad) && std::isfinite(p.end_j6_rad);
}

double LerpSafe(double a, double b, double u) noexcept {
    const double v = (1.0 - u) * a + u * b;
    return std::isfinite(v) ? std::clamp(v, std::min(a, b), std::max(a, b)) : v;
}

}  // namespace

bool IsWristSingular(const std::array<double, MAX_ROBOT_JOINTS>& q_rad, double threshold_rad) noexcept {
    return ValidThreshold(threshold_rad) && AllFinite6(q_rad) && std::abs(q_rad[4]) < threshold_rad;
}

WristSingularityStatus PrepareWristSingularity(
    const std::array<double, MAX_ROBOT_JOINTS>& start_q_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& end_q_rad,
    WristSingularityPlan& out, double threshold_rad) noexcept {
    if (!ValidThreshold(threshold_rad)) return WristSingularityStatus::INVALID_THRESHOLD;
    if (!AllFinite6(start_q_rad) || !AllFinite6(end_q_rad)) return WristSingularityStatus::INVALID_JOINTS;

    WristSingularityPlan p{};
    p.threshold_rad = threshold_rad;
    p.start_j4_rad = start_q_rad[3];
    p.start_j5_rad = start_q_rad[4];
    p.start_j6_rad = start_q_rad[5];
    p.end_j4_rad = end_q_rad[3];
    p.end_j5_rad = end_q_rad[4];
    p.end_j6_rad = end_q_rad[5];
    p.active = (std::abs(start_q_rad[4]) < threshold_rad);
    p.mid_segment = false;
    p.valid = true;
    out = p;
    return WristSingularityStatus::OK;
}

WristSingularityStatus PrepareWristSingularityAdaptive(
    const std::array<double, MAX_ROBOT_JOINTS>& start_q_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& end_q_rad,
    WristSingularityPlan& out, double threshold_rad) noexcept {
    if (!ValidThreshold(threshold_rad)) return WristSingularityStatus::INVALID_THRESHOLD;
    if (!AllFinite6(start_q_rad) || !AllFinite6(end_q_rad)) return WristSingularityStatus::INVALID_JOINTS;

    const bool start_in = (std::abs(start_q_rad[4]) < threshold_rad);
    const bool end_in = (std::abs(end_q_rad[4]) < threshold_rad);
    const bool crosses_zero = (start_q_rad[4] < 0.0 && end_q_rad[4] > 0.0) ||
                              (start_q_rad[4] > 0.0 && end_q_rad[4] < 0.0);

    WristSingularityPlan p{};
    p.threshold_rad = threshold_rad;
    p.start_j4_rad = start_q_rad[3];
    p.start_j5_rad = start_q_rad[4];
    p.start_j6_rad = start_q_rad[5];
    p.end_j4_rad = end_q_rad[3];
    p.end_j5_rad = end_q_rad[4];
    p.end_j6_rad = end_q_rad[5];
    p.active = (start_in || end_in || crosses_zero);
    p.mid_segment = (p.active && !start_in);
    p.valid = true;
    out = p;
    return WristSingularityStatus::OK;
}

double ComputeWristBlendFactor(const WristSingularityPlan& plan, double u) noexcept {
    if (!ValidPlan(plan) || !plan.active || !std::isfinite(u) || u < 0.0 || u > 1.0) return 0.0;
    if (!plan.mid_segment) return 1.0;
    const double j5 = std::abs(LerpSafe(plan.start_j5_rad, plan.end_j5_rad, u));
    if (!std::isfinite(j5) || j5 >= plan.threshold_rad) return 0.0;
    const double blend = (plan.threshold_rad - j5) / plan.threshold_rad;
    return std::isfinite(blend) ? std::clamp(blend, 0.0, 1.0) : 0.0;
}

bool ShouldApplyWristOverride(const WristSingularityPlan& plan, double u) noexcept {
    if (!ValidPlan(plan) || !plan.active || !std::isfinite(u) || u < 0.0 || u > 1.0) return false;
    if (!plan.mid_segment) return true;
    const double j5 = std::abs(LerpSafe(plan.start_j5_rad, plan.end_j5_rad, u));
    return std::isfinite(j5) && (j5 < plan.threshold_rad);
}

WristSingularityStatus ApplyWristSingularityOverride(
    const WristSingularityPlan& plan, double u,
    std::array<double, MAX_ROBOT_JOINTS>& in_out_q_rad) noexcept {
    if (!ValidPlan(plan)) return WristSingularityStatus::INVALID_PLAN;
    if (!std::isfinite(u) || u < 0.0 || u > 1.0) return WristSingularityStatus::INVALID_PARAMETER;
    if (!AllFinite6(in_out_q_rad)) return WristSingularityStatus::INVALID_JOINTS;
    if (!plan.active) return WristSingularityStatus::OK;

    const double interp_j4 = LerpSafe(plan.start_j4_rad, plan.end_j4_rad, u);
    const double interp_j6 = LerpSafe(plan.start_j6_rad, plan.end_j6_rad, u);
    if (!std::isfinite(interp_j4) || !std::isfinite(interp_j6)) return WristSingularityStatus::INVALID_JOINTS;

    double q4_new = in_out_q_rad[3], q6_new = in_out_q_rad[5];
    if (!plan.mid_segment) {
        q4_new = interp_j4;
        q6_new = interp_j6;
    } else {
        const double blend = ComputeWristBlendFactor(plan, u);
        if (blend <= 0.0) return WristSingularityStatus::OK;
        q4_new = LerpSafe(in_out_q_rad[3], interp_j4, blend);
        q6_new = LerpSafe(in_out_q_rad[5], interp_j6, blend);
    }
    if (!std::isfinite(q4_new) || !std::isfinite(q6_new)) return WristSingularityStatus::INVALID_JOINTS;
    in_out_q_rad[3] = q4_new;
    in_out_q_rad[5] = q6_new;
    return WristSingularityStatus::OK;
}

const char* ToString(WristSingularityStatus status) noexcept {
    switch (status) {
        case WristSingularityStatus::OK: return "OK";
        case WristSingularityStatus::INVALID_THRESHOLD: return "INVALID_THRESHOLD";
        case WristSingularityStatus::INVALID_JOINTS: return "INVALID_JOINTS";
        case WristSingularityStatus::INVALID_PARAMETER: return "INVALID_PARAMETER";
        case WristSingularityStatus::INVALID_PLAN: return "INVALID_PLAN";
        default: return "UNKNOWN";
    }
}

}  // namespace robotcore::kinematics
