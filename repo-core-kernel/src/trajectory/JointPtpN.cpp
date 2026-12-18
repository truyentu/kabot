#include "robotcore/trajectory/JointPtpN.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::trajectory {
namespace {

constexpr uint64_t MAX_CYCLE_NS = 1000000000ULL;
constexpr uint64_t MAX_EXACT_STEPS_U64 = (UINT64_C(1) << 52);
constexpr double MAX_EXACT_STEPS_D = 4503599627370496.0;

bool IsFinite(double v) noexcept { return std::isfinite(v); }
double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

double Ulp(double v) noexcept {
    const double mag = std::abs(v);
    if (!std::isfinite(mag)) return std::numeric_limits<double>::infinity();
    return std::max(mag - std::nextafter(mag, 0.0), std::numeric_limits<double>::denorm_min());
}

bool ValidateLimitsSnapshotN(const JointMotionLimitsN& lim) noexcept {
    if (!lim.valid || lim.num_joints < PTPN_MIN_JOINTS || lim.num_joints > PTPN_MAX_JOINTS ||
        lim.cycle_ns == 0 || lim.cycle_ns > MAX_CYCLE_NS) return false;
    const double expected_dt = static_cast<double>(lim.cycle_ns) * 1e-9;
    if (!IsFinite(lim.dt_s) || lim.dt_s <= 0.0 || lim.dt_s != expected_dt) return false;
    for (int i = 0; i < lim.num_joints; ++i) {
        if (!IsFinite(lim.q_min_rad[i]) || !IsFinite(lim.q_max_rad[i]) || lim.q_min_rad[i] >= lim.q_max_rad[i] ||
            !IsFinite(lim.qd_max_rad_s[i]) || lim.qd_max_rad_s[i] <= 0.0 ||
            !IsFinite(lim.qdd_max_rad_s2[i]) || lim.qdd_max_rad_s2[i] <= 0.0 ||
            !IsFinite(lim.qddd_max_rad_s3[i]) || lim.qddd_max_rad_s3[i] <= 0.0) return false;
    }
    for (int i = lim.num_joints; i < PTPN_MAX_JOINTS; ++i) {
        if (lim.q_min_rad[i] != 0.0 || lim.q_max_rad[i] != 0.0 || lim.qd_max_rad_s[i] != 0.0 ||
            lim.qdd_max_rad_s2[i] != 0.0 || lim.qddd_max_rad_s3[i] != 0.0) return false;
    }
    return true;
}

bool ValidatePlanSnapshotN(const JointPtpNPlan& plan) noexcept {
    if (!plan.valid || plan.num_joints < PTPN_MIN_JOINTS || plan.num_joints > PTPN_MAX_JOINTS ||
        plan.cycle_ns == 0 || plan.cycle_ns > MAX_CYCLE_NS) return false;
    const double expected_dt = static_cast<double>(plan.cycle_ns) * 1e-9;
    if (!IsFinite(plan.dt_s) || plan.dt_s <= 0.0 || plan.dt_s != expected_dt ||
        !IsFinite(plan.total_duration) || plan.total_duration < 0.0 ||
        !IsFinite(plan.plan_speed_scale) || plan.plan_speed_scale <= 0.0 ||
        plan.plan_speed_scale > 1.0 || plan.num_steps > MAX_EXACT_STEPS_U64) return false;
    if (plan.total_duration == 0.0) {
        if (plan.num_steps != 0) return false;
    } else if (plan.num_steps == 0 || plan.total_duration != static_cast<double>(plan.num_steps) * plan.dt_s) {
        return false;
    }
    bool any_moving = false;
    for (int i = 0; i < plan.num_joints; ++i) {
        const auto& ax = plan.axes[i];
        const double r = plan.time_scale[i];
        if (!ax.valid || !IsFinite(ax.q0) || !IsFinite(ax.q1) || !IsFinite(ax.total_duration) || ax.total_duration < 0.0 ||
            !IsFinite(ax.peak_velocity) || ax.peak_velocity < 0.0 || !IsFinite(ax.peak_acceleration) || ax.peak_acceleration < 0.0 ||
            !IsFinite(r) || r < 0.0 || r > 1.0) return false;
        const bool ax_zero = (ax.total_duration == 0.0);
        if (ax_zero != (r == 0.0)) return false;
        if (ax_zero) {
            if (ax.regime != DoubleSRegime::ZERO || ax.q0 != ax.q1 || ax.peak_velocity != 0.0 || ax.peak_acceleration != 0.0) return false;
        } else {
            const auto rg = static_cast<uint8_t>(ax.regime);
            if (rg < static_cast<uint8_t>(DoubleSRegime::TRI) || rg > static_cast<uint8_t>(DoubleSRegime::CRUISE_TRAP_ACCEL) ||
                ax.peak_velocity <= 0.0 || ax.peak_acceleration <= 0.0) return false;
            any_moving = true;
            if (plan.total_duration < ax.total_duration || r != ax.total_duration / plan.total_duration) return false;
        }
    }
    for (int i = plan.num_joints; i < PTPN_MAX_JOINTS; ++i) {
        const auto& ax = plan.axes[i];
        if (ax.valid || ax.regime != DoubleSRegime::INVALID || ax.total_duration != 0.0 || ax.q0 != 0.0 || ax.q1 != 0.0 ||
            ax.peak_velocity != 0.0 || ax.peak_acceleration != 0.0 || plan.time_scale[i] != 0.0) return false;
    }
    return !(plan.total_duration > 0.0 && !any_moving);
}

SampleStatus SampleJointPtpNValidated(const JointPtpNPlan& plan, double t, JointPtpNSample& out) noexcept {
    if (!IsFinite(t)) return SampleStatus::NONFINITE_TIME;
    if (t < 0.0 || t > plan.total_duration) return SampleStatus::OUT_OF_RANGE;
    JointPtpNSample res{};
    if (plan.total_duration == 0.0 || t == 0.0 || t == plan.total_duration) {
        const bool at_end = (plan.total_duration > 0.0 && t == plan.total_duration);
        for (int i = 0; i < plan.num_joints; ++i) {
            const double q = at_end ? plan.axes[i].q1 : plan.axes[i].q0;
            if (!IsFinite(q)) return SampleStatus::NUMERICAL_FAULT;
            res.q[i] = CleanZero(q);
        }
        out = res; return SampleStatus::OK;
    }
    for (int i = 0; i < plan.num_joints; ++i) {
        const auto& ax = plan.axes[i];
        const double r = plan.time_scale[i];
        if (r == 0.0) {
            if (!IsFinite(ax.q0)) return SampleStatus::NUMERICAL_FAULT;
            res.q[i] = CleanZero(ax.q0); continue;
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
        const double r2 = r * r, qd = r * s.v, qdd = r2 * s.a, qddd = r2 * r * s.j;
        if (!IsFinite(s.q) || !IsFinite(qd) || !IsFinite(qdd) || !IsFinite(qddd)) return SampleStatus::NUMERICAL_FAULT;
        res.q[i] = CleanZero(s.q); res.qd[i] = CleanZero(qd); res.qdd[i] = CleanZero(qdd); res.qddd[i] = CleanZero(qddd);
    }
    out = res; return SampleStatus::OK;
}

bool HasPopulatedStandardDh6(const safety::SafetyConfig& sc) noexcept {
    bool any = false;
    for (const auto& d : sc.dh) {
        if (d.sign != 1.0 && d.sign != -1.0) return false;
        if (d.a_mm != 0.0 || d.alpha_rad != 0.0 || d.d_mm != 0.0 || d.theta_offset_rad != 0.0 || d.sign == -1.0) any = true;
    }
    return any;
}

}  // namespace

LimitsStatus BuildJointMotionLimitsN(const safety::SafetyConfig& sc,
    const std::array<double, PTPN_MAX_JOINTS>& qddd_max_rad_s3,
    JointMotionLimitsN& out, const JointMotionCapN* optional_cap) noexcept {
    const int min_j = HasPopulatedStandardDh6(sc) ? safety::MAX_ROBOT_JOINTS : PTPN_MIN_JOINTS;
    if (sc.num_joints < min_j || sc.num_joints > PTPN_MAX_JOINTS) return LimitsStatus::UNSUPPORTED_JOINT_COUNT;
    const int arm_dof = sc.num_joints - sc.num_external_axes;
    if (sc.num_external_axes < 0 || sc.num_external_axes > safety::MAX_EXTERNAL_AXES ||
        (min_j == safety::MAX_ROBOT_JOINTS ? (arm_dof != safety::MAX_ROBOT_JOINTS) : (arm_dof < PTPN_MIN_JOINTS || arm_dof > 7))) {
        return LimitsStatus::INVALID_SAFETY_CONFIG;
    }
    if (sc.cycle_ns == 0 || sc.cycle_ns > MAX_CYCLE_NS) return LimitsStatus::INVALID_CYCLE;
    JointMotionLimitsN cand{};
    cand.cycle_ns = sc.cycle_ns; cand.dt_s = static_cast<double>(sc.cycle_ns) * 1e-9; cand.num_joints = sc.num_joints;
    if (!IsFinite(cand.dt_s) || cand.dt_s <= 0.0) return LimitsStatus::INVALID_CYCLE;
    for (int i = 0; i < sc.num_joints; ++i) {
        if (!IsFinite(sc.q_min[i]) || !IsFinite(sc.q_max[i]) || sc.q_min[i] >= sc.q_max[i] ||
            !IsFinite(sc.qd_max[i]) || sc.qd_max[i] <= 0.0 ||
            !IsFinite(sc.qdd_max[i]) || sc.qdd_max[i] <= 0.0) return LimitsStatus::INVALID_SAFETY_CONFIG;
        if (!IsFinite(qddd_max_rad_s3[i]) || qddd_max_rad_s3[i] <= 0.0) return LimitsStatus::INVALID_JERK_LIMITS;
        double qd_lim = sc.qd_max[i], qdd_lim = sc.qdd_max[i];
        if (optional_cap != nullptr) {
            const double cv = optional_cap->qd_max_rad_s[i], ca = optional_cap->qdd_max_rad_s2[i];
            if (!IsFinite(cv) || cv <= 0.0 || !IsFinite(ca) || ca <= 0.0) return LimitsStatus::INVALID_CAP;
            if (cv > qd_lim || ca > qdd_lim) return LimitsStatus::CAP_EXCEEDS_SAFETY;
            qd_lim = cv; qdd_lim = ca;
        }
        cand.q_min_rad[i] = sc.q_min[i]; cand.q_max_rad[i] = sc.q_max[i];
        cand.qd_max_rad_s[i] = qd_lim; cand.qdd_max_rad_s2[i] = qdd_lim; cand.qddd_max_rad_s3[i] = qddd_max_rad_s3[i];
    }
    for (int i = sc.num_joints; i < PTPN_MAX_JOINTS; ++i) {
        if (!IsFinite(sc.q_min[i]) || !IsFinite(sc.q_max[i]) || !IsFinite(sc.qd_max[i]) || !IsFinite(sc.qdd_max[i])) {
            return LimitsStatus::INVALID_SAFETY_CONFIG;
        }
        if (!IsFinite(qddd_max_rad_s3[i]) || qddd_max_rad_s3[i] != 0.0) return LimitsStatus::INVALID_JERK_LIMITS;
        if (optional_cap != nullptr && (optional_cap->qd_max_rad_s[i] != 0.0 || optional_cap->qdd_max_rad_s2[i] != 0.0)) {
            return LimitsStatus::INVALID_CAP;
        }
    }
    cand.valid = true; out = cand; return LimitsStatus::OK;
}

PtpNPlanStatus PlanJointPtpN(const JointMotionLimitsN& lim, const JointPtpNRequest& req, JointPtpNPlan& out) noexcept {
    if (!ValidateLimitsSnapshotN(lim)) return PtpNPlanStatus::INVALID_LIMITS;
    if (!IsFinite(req.plan_speed_scale) || req.plan_speed_scale <= 0.0 || req.plan_speed_scale > 1.0) {
        return PtpNPlanStatus::INVALID_SPEED_SCALE;
    }
    if (req.num_joints != lim.num_joints) return PtpNPlanStatus::INVALID_INPUT;
    for (int i = 0; i < PTPN_MAX_JOINTS; ++i) {
        if (!IsFinite(req.q0_rad[i]) || !IsFinite(req.q1_rad[i])) return PtpNPlanStatus::INVALID_INPUT;
        if (i >= lim.num_joints && (req.q0_rad[i] != 0.0 || req.q1_rad[i] != 0.0)) return PtpNPlanStatus::INVALID_INPUT;
    }
    for (int i = 0; i < lim.num_joints; ++i) {
        if (req.q0_rad[i] < lim.q_min_rad[i] || req.q0_rad[i] > lim.q_max_rad[i] ||
            req.q1_rad[i] < lim.q_min_rad[i] || req.q1_rad[i] > lim.q_max_rad[i]) return PtpNPlanStatus::OUT_OF_JOINT_LIMITS;
    }
    JointPtpNPlan cand{};
    cand.cycle_ns = lim.cycle_ns; cand.dt_s = lim.dt_s; cand.plan_speed_scale = req.plan_speed_scale; cand.num_joints = lim.num_joints;
    double t_raw = 0.0, max_native = 0.0;
    for (int i = 0; i < lim.num_joints; ++i) {
        const DoubleSScalarRequest ax_req{CleanZero(req.q0_rad[i]), CleanZero(req.q1_rad[i]),
            lim.qd_max_rad_s[i], lim.qdd_max_rad_s2[i], lim.qddd_max_rad_s3[i]};
        if (PlanRestToRest(ax_req, cand.axes[i]) != PlanStatus::OK) return PtpNPlanStatus::AXIS_PLAN_FAILED;
        const double t_nat = cand.axes[i].total_duration, t_cand = t_nat / req.plan_speed_scale;
        if (!IsFinite(t_cand) || t_cand < 0.0) return PtpNPlanStatus::NUMERICAL_FAULT;
        max_native = std::max(max_native, t_nat); t_raw = std::max(t_raw, t_cand);
    }
    if (t_raw == 0.0) { cand.valid = true; out = cand; return PtpNPlanStatus::OK; }
    const double steps_f = std::ceil(t_raw / lim.dt_s);
    if (!IsFinite(steps_f) || steps_f < 1.0 || steps_f > MAX_EXACT_STEPS_D) return PtpNPlanStatus::STEP_COUNT_OVERFLOW;
    uint64_t num_steps = static_cast<uint64_t>(steps_f);
    double total_t = static_cast<double>(num_steps) * lim.dt_s;
    const double min_required_t = std::max(t_raw, max_native);
    while (total_t < min_required_t) {
        if (num_steps >= MAX_EXACT_STEPS_U64) return PtpNPlanStatus::STEP_COUNT_OVERFLOW;
        ++num_steps; total_t = static_cast<double>(num_steps) * lim.dt_s;
    }
    if (!IsFinite(total_t) || total_t <= 0.0 || static_cast<double>(num_steps - 1) * lim.dt_s >= total_t) {
        return PtpNPlanStatus::NUMERICAL_FAULT;
    }
    cand.num_steps = num_steps; cand.total_duration = total_t;
    for (int i = 0; i < lim.num_joints; ++i) {
        const double t_nat = cand.axes[i].total_duration;
        if (t_nat == 0.0) { cand.time_scale[i] = 0.0; continue; }
        const double r = t_nat / total_t;
        if (!IsFinite(r) || r <= 0.0 || r > 1.0) return PtpNPlanStatus::NUMERICAL_FAULT;
        cand.time_scale[i] = r;
    }
    cand.valid = true;
    if (!ValidatePlanSnapshotN(cand)) return PtpNPlanStatus::NUMERICAL_FAULT;
    out = cand; return PtpNPlanStatus::OK;
}

SampleStatus SampleJointPtpN(const JointPtpNPlan& plan, double t, JointPtpNSample& out) noexcept {
    return ValidatePlanSnapshotN(plan) ? SampleJointPtpNValidated(plan, t, out) : SampleStatus::INVALID_PLAN;
}

SampleStatus SampleJointPtpNStep(const JointPtpNPlan& plan, uint64_t step_index, JointPtpNSample& out) noexcept {
    if (!ValidatePlanSnapshotN(plan)) return SampleStatus::INVALID_PLAN;
    if (step_index > plan.num_steps) return SampleStatus::OUT_OF_RANGE;
    return SampleJointPtpNValidated(plan, (step_index == plan.num_steps) ? plan.total_duration : static_cast<double>(step_index) * plan.dt_s, out);
}

}  // namespace robotcore::trajectory
