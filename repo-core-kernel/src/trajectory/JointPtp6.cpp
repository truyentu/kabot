#include "trajectory/JointPtp6.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::trajectory {
namespace {

constexpr uint64_t MAX_CYCLE_NS = 1000000000ULL;
constexpr uint64_t MAX_EXACT_STEPS_U64 = (UINT64_C(1) << 52);
constexpr double MAX_EXACT_STEPS_D = 4503599627370496.0;

bool IsFinite(double v) noexcept { return std::isfinite(v); }

double Ulp(double v) noexcept {
    const double mag = std::abs(v);
    if (!std::isfinite(mag)) return std::numeric_limits<double>::infinity();
    return std::max(mag - std::nextafter(mag, 0.0), std::numeric_limits<double>::denorm_min());
}

bool ValidateLimitsSnapshot(const JointMotionLimits6& limits) noexcept {
    if (!limits.valid || limits.cycle_ns == 0 || limits.cycle_ns > MAX_CYCLE_NS) return false;
    const double expected_dt = static_cast<double>(limits.cycle_ns) * 1e-9;
    if (!IsFinite(limits.dt_s) || limits.dt_s <= 0.0 || limits.dt_s != expected_dt) return false;
    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(limits.q_min_rad[i]) || !IsFinite(limits.q_max_rad[i]) ||
            limits.q_min_rad[i] >= limits.q_max_rad[i] ||
            !IsFinite(limits.qd_max_rad_s[i]) || limits.qd_max_rad_s[i] <= 0.0 ||
            !IsFinite(limits.qdd_max_rad_s2[i]) || limits.qdd_max_rad_s2[i] <= 0.0 ||
            !IsFinite(limits.qddd_max_rad_s3[i]) || limits.qddd_max_rad_s3[i] <= 0.0) return false;
    }
    return true;
}

bool ValidatePlanSnapshot(const JointPtp6Plan& plan) noexcept {
    if (!plan.valid || plan.cycle_ns == 0 || plan.cycle_ns > MAX_CYCLE_NS) return false;
    const double expected_dt = static_cast<double>(plan.cycle_ns) * 1e-9;
    if (!IsFinite(plan.dt_s) || plan.dt_s <= 0.0 || plan.dt_s != expected_dt) return false;
    if (!IsFinite(plan.total_duration) || plan.total_duration < 0.0 ||
        !IsFinite(plan.plan_speed_scale) || plan.plan_speed_scale <= 0.0 ||
        plan.plan_speed_scale > 1.0 || plan.num_steps > MAX_EXACT_STEPS_U64) return false;
    if (plan.total_duration == 0.0) {
        if (plan.num_steps != 0) return false;
    } else if (plan.num_steps == 0 ||
               plan.total_duration != static_cast<double>(plan.num_steps) * plan.dt_s) {
        return false;
    }
    bool any_moving = false;
    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        const auto& ax = plan.axes[i];
        const double r = plan.time_scale[i];
        if (!ax.valid || !IsFinite(ax.total_duration) || ax.total_duration < 0.0 ||
            !IsFinite(r) || r < 0.0 || r > 1.0) return false;
        const bool ax_zero = (ax.total_duration == 0.0);
        if (ax_zero != (r == 0.0)) return false;
        if (ax_zero) {
            if (!IsFinite(ax.q0) || !IsFinite(ax.q1) || ax.q0 != ax.q1) return false;
        } else {
            any_moving = true;
            if (plan.total_duration < ax.total_duration) return false;
            if (r != ax.total_duration / plan.total_duration) return false;
        }
    }
    if (plan.total_duration > 0.0 && !any_moving) return false;
    return true;
}

SampleStatus SampleJointPtp6Validated(const JointPtp6Plan& plan, double t, JointPtp6Sample& out) noexcept {
    if (!IsFinite(t)) return SampleStatus::NONFINITE_TIME;
    if (t < 0.0 || t > plan.total_duration) return SampleStatus::OUT_OF_RANGE;

    JointPtp6Sample res{};
    if (plan.total_duration == 0.0 || t == 0.0 || t == plan.total_duration) {
        const bool at_end = (plan.total_duration > 0.0 && t == plan.total_duration);
        for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
            const double q = at_end ? plan.axes[i].q1 : plan.axes[i].q0;
            if (!IsFinite(q)) return SampleStatus::NUMERICAL_FAULT;
            res.q[i] = q;
        }
        out = res;
        return SampleStatus::OK;
    }

    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        const auto& ax = plan.axes[i];
        const double r = plan.time_scale[i];
        if (r == 0.0) {
            if (!IsFinite(ax.q0)) return SampleStatus::NUMERICAL_FAULT;
            res.q[i] = ax.q0;
            continue;
        }
        double tau = r * t;
        if (!IsFinite(tau) || tau < 0.0) return SampleStatus::NUMERICAL_FAULT;
        if (tau > ax.total_duration) {
            if (tau > ax.total_duration + 4.0 * Ulp(ax.total_duration)) return SampleStatus::NUMERICAL_FAULT;
            tau = ax.total_duration;
        }
        DoubleSScalarSample s{};
        const SampleStatus st = Sample(ax, tau, s);
        if (st != SampleStatus::OK) return st;
        const double r2 = r * r, r3 = r2 * r;
        const double qd = r * s.v, qdd = r2 * s.a, qddd = r3 * s.j;
        if (!IsFinite(s.q) || !IsFinite(qd) || !IsFinite(qdd) || !IsFinite(qddd)) {
            return SampleStatus::NUMERICAL_FAULT;
        }
        res.q[i] = s.q; res.qd[i] = qd; res.qdd[i] = qdd; res.qddd[i] = qddd;
    }
    out = res;
    return SampleStatus::OK;
}

}  // namespace

LimitsStatus BuildJointMotionLimits6(
    const safety::SafetyConfig& safety_cfg,
    const std::array<double, PTP6_NUM_JOINTS>& qddd_max_rad_s3,
    JointMotionLimits6& out,
    const JointMotionCap6* optional_cap) noexcept {
    if (safety_cfg.num_joints != PTP6_NUM_JOINTS) return LimitsStatus::UNSUPPORTED_JOINT_COUNT;
    if (safety_cfg.cycle_ns == 0 || safety_cfg.cycle_ns > MAX_CYCLE_NS) return LimitsStatus::INVALID_CYCLE;
    JointMotionLimits6 candidate{};
    candidate.cycle_ns = safety_cfg.cycle_ns;
    candidate.dt_s = static_cast<double>(safety_cfg.cycle_ns) * 1e-9;
    if (!IsFinite(candidate.dt_s) || candidate.dt_s <= 0.0) return LimitsStatus::INVALID_CYCLE;
    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(safety_cfg.q_min[i]) || !IsFinite(safety_cfg.q_max[i]) ||
            safety_cfg.q_min[i] >= safety_cfg.q_max[i] ||
            !IsFinite(safety_cfg.qd_max[i]) || safety_cfg.qd_max[i] <= 0.0 ||
            !IsFinite(safety_cfg.qdd_max[i]) || safety_cfg.qdd_max[i] <= 0.0) return LimitsStatus::INVALID_SAFETY_CONFIG;
        if (!IsFinite(qddd_max_rad_s3[i]) || qddd_max_rad_s3[i] <= 0.0) return LimitsStatus::INVALID_JERK_LIMITS;
        double qd_lim = safety_cfg.qd_max[i], qdd_lim = safety_cfg.qdd_max[i];
        if (optional_cap != nullptr) {
            const double cv = optional_cap->qd_max_rad_s[i], ca = optional_cap->qdd_max_rad_s2[i];
            if (!IsFinite(cv) || cv <= 0.0 || !IsFinite(ca) || ca <= 0.0) return LimitsStatus::INVALID_CAP;
            if (cv > qd_lim || ca > qdd_lim) return LimitsStatus::CAP_EXCEEDS_SAFETY;
            qd_lim = cv; qdd_lim = ca;
        }
        candidate.q_min_rad[i] = safety_cfg.q_min[i]; candidate.q_max_rad[i] = safety_cfg.q_max[i];
        candidate.qd_max_rad_s[i] = qd_lim; candidate.qdd_max_rad_s2[i] = qdd_lim;
        candidate.qddd_max_rad_s3[i] = qddd_max_rad_s3[i];
    }
    candidate.valid = true; out = candidate; return LimitsStatus::OK;
}

Ptp6PlanStatus PlanJointPtp6(const JointMotionLimits6& limits,
                             const JointPtp6Request& req,
                             JointPtp6Plan& out) noexcept {
    if (!ValidateLimitsSnapshot(limits)) return Ptp6PlanStatus::INVALID_LIMITS;
    if (!IsFinite(req.plan_speed_scale) || req.plan_speed_scale <= 0.0 ||
        req.plan_speed_scale > 1.0) return Ptp6PlanStatus::INVALID_SPEED_SCALE;
    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(req.q0_rad[i]) || !IsFinite(req.q1_rad[i])) return Ptp6PlanStatus::INVALID_INPUT;
    }
    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        if (req.q0_rad[i] < limits.q_min_rad[i] || req.q0_rad[i] > limits.q_max_rad[i] ||
            req.q1_rad[i] < limits.q_min_rad[i] || req.q1_rad[i] > limits.q_max_rad[i]) {
            return Ptp6PlanStatus::OUT_OF_JOINT_LIMITS;
        }
    }

    JointPtp6Plan candidate{};
    candidate.cycle_ns = limits.cycle_ns; candidate.dt_s = limits.dt_s;
    candidate.plan_speed_scale = req.plan_speed_scale;

    double t_raw = 0.0, max_native = 0.0;
    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        const DoubleSScalarRequest ax_req{
            req.q0_rad[i], req.q1_rad[i],
            limits.qd_max_rad_s[i], limits.qdd_max_rad_s2[i], limits.qddd_max_rad_s3[i]};
        if (PlanRestToRest(ax_req, candidate.axes[i]) != PlanStatus::OK) {
            return Ptp6PlanStatus::AXIS_PLAN_FAILED;
        }
        const double t_nat = candidate.axes[i].total_duration;
        const double t_cand = t_nat / req.plan_speed_scale;
        if (!IsFinite(t_cand) || t_cand < 0.0) return Ptp6PlanStatus::NUMERICAL_FAULT;
        max_native = std::max(max_native, t_nat);
        t_raw = std::max(t_raw, t_cand);
    }

    if (t_raw == 0.0) { candidate.valid = true; out = candidate; return Ptp6PlanStatus::OK; }

    const double steps_f = std::ceil(t_raw / limits.dt_s);
    if (!IsFinite(steps_f) || steps_f < 1.0 || steps_f > MAX_EXACT_STEPS_D) return Ptp6PlanStatus::STEP_COUNT_OVERFLOW;
    uint64_t num_steps = static_cast<uint64_t>(steps_f);
    double total_t = static_cast<double>(num_steps) * limits.dt_s;
    const double min_required_t = std::max(t_raw, max_native);
    while (total_t < min_required_t) {
        if (num_steps >= MAX_EXACT_STEPS_U64) return Ptp6PlanStatus::STEP_COUNT_OVERFLOW;
        ++num_steps; total_t = static_cast<double>(num_steps) * limits.dt_s;
    }
    if (!IsFinite(total_t) || total_t <= 0.0 || static_cast<double>(num_steps - 1) * limits.dt_s >= total_t) {
        return Ptp6PlanStatus::NUMERICAL_FAULT;
    }
    candidate.num_steps = num_steps; candidate.total_duration = total_t;
    for (int i = 0; i < PTP6_NUM_JOINTS; ++i) {
        const double t_nat = candidate.axes[i].total_duration;
        if (t_nat == 0.0) { candidate.time_scale[i] = 0.0; continue; }
        const double r = t_nat / total_t;
        if (!IsFinite(r) || r <= 0.0 || r > 1.0) return Ptp6PlanStatus::NUMERICAL_FAULT;
        candidate.time_scale[i] = r;
    }
    candidate.valid = true;
    if (!ValidatePlanSnapshot(candidate)) return Ptp6PlanStatus::NUMERICAL_FAULT;
    out = candidate; return Ptp6PlanStatus::OK;
}

SampleStatus SampleJointPtp6(const JointPtp6Plan& plan, double t, JointPtp6Sample& out) noexcept {
    if (!ValidatePlanSnapshot(plan)) return SampleStatus::INVALID_PLAN;
    return SampleJointPtp6Validated(plan, t, out);
}

SampleStatus SampleJointPtp6Step(const JointPtp6Plan& plan, uint64_t step_index, JointPtp6Sample& out) noexcept {
    if (!ValidatePlanSnapshot(plan)) return SampleStatus::INVALID_PLAN;
    if (step_index > plan.num_steps) return SampleStatus::OUT_OF_RANGE;
    const double t = (step_index == plan.num_steps)
                         ? plan.total_duration : static_cast<double>(step_index) * plan.dt_s;
    return SampleJointPtp6Validated(plan, t, out);
}

const char* ToString(LimitsStatus s) noexcept {
    switch (s) {
        case LimitsStatus::OK: return "OK";
        case LimitsStatus::UNSUPPORTED_JOINT_COUNT: return "UNSUPPORTED_JOINT_COUNT";
        case LimitsStatus::INVALID_CYCLE: return "INVALID_CYCLE";
        case LimitsStatus::INVALID_SAFETY_CONFIG: return "INVALID_SAFETY_CONFIG";
        case LimitsStatus::INVALID_JERK_LIMITS: return "INVALID_JERK_LIMITS";
        case LimitsStatus::INVALID_CAP: return "INVALID_CAP";
        case LimitsStatus::CAP_EXCEEDS_SAFETY: return "CAP_EXCEEDS_SAFETY";
        default: return "UNKNOWN";
    }
}
const char* ToString(Ptp6PlanStatus s) noexcept {
    switch (s) {
        case Ptp6PlanStatus::OK: return "OK";
        case Ptp6PlanStatus::INVALID_LIMITS: return "INVALID_LIMITS";
        case Ptp6PlanStatus::INVALID_SPEED_SCALE: return "INVALID_SPEED_SCALE";
        case Ptp6PlanStatus::INVALID_INPUT: return "INVALID_INPUT";
        case Ptp6PlanStatus::OUT_OF_JOINT_LIMITS: return "OUT_OF_JOINT_LIMITS";
        case Ptp6PlanStatus::AXIS_PLAN_FAILED: return "AXIS_PLAN_FAILED";
        case Ptp6PlanStatus::STEP_COUNT_OVERFLOW: return "STEP_COUNT_OVERFLOW";
        case Ptp6PlanStatus::NUMERICAL_FAULT: return "NUMERICAL_FAULT";
        default: return "UNKNOWN";
    }
}
}  // namespace robotcore::trajectory
