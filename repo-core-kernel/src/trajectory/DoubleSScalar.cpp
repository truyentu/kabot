#include "trajectory/DoubleSScalar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::trajectory {
namespace {

bool IsFinite(double v) noexcept { return std::isfinite(v); }

double Ulp(double v) noexcept {
    const double mag = std::abs(v);
    if (!std::isfinite(mag)) return std::numeric_limits<double>::infinity();
    return std::max(mag - std::nextafter(mag, 0.0), std::numeric_limits<double>::denorm_min());
}

bool ValidateKnotsAndClosure(const DoubleSScalarPlan& plan, double delta, double v_end_signed = 0.0) noexcept {
    const double d = std::abs(delta);
    if (!IsFinite(plan.total_duration) || plan.total_duration < 0.0 ||
        !IsFinite(plan.peak_velocity) || !IsFinite(plan.peak_acceleration) ||
        plan.peak_velocity < 0.0 || plan.peak_acceleration < 0.0) {
        return false;
    }
    if (d > 0.0 && plan.total_duration <= 0.0) return false;
    for (int k = 0; k < DOUBLE_S_NUM_PHASES; ++k) {
        if (!IsFinite(plan.phase_durations[k]) || plan.phase_durations[k] < 0.0 ||
            !IsFinite(plan.phase_jerk[k])) return false;
    }
    for (int k = 0; k < DOUBLE_S_NUM_KNOTS; ++k) {
        if (!IsFinite(plan.knot_t[k]) || !IsFinite(plan.knot_dq[k]) ||
            !IsFinite(plan.knot_v[k]) || !IsFinite(plan.knot_a[k]) ||
            !IsFinite(plan.q0 + plan.knot_dq[k])) return false;
        if (k > 0 && plan.knot_t[k] < plan.knot_t[k - 1]) return false;
    }
    if (plan.knot_t[0] != 0.0 || plan.knot_t[DOUBLE_S_NUM_KNOTS - 1] != plan.total_duration) {
        return false;
    }

    const double q_mag = std::max(std::abs(plan.q0), std::abs(plan.q1));
    const bool is_bnd = (plan.regime == DoubleSRegime::BOUNDARY_SPEED);
    const double t_ulp = is_bnd ? Ulp(plan.total_duration) : 0.0;
    if (is_bnd && (!IsFinite(t_ulp) || 16.0 * plan.j_max * t_ulp > 1e-6 * plan.a_max ||
                   16.0 * plan.a_max * t_ulp > 1e-6 * plan.v_max)) {
        return false;
    }
    const double v_scale = is_bnd ? std::max(std::max(plan.peak_velocity, std::abs(v_end_signed)), 1e-12 * plan.v_max) : plan.peak_velocity;
    const double a_scale = is_bnd ? std::max(plan.peak_acceleration, 1e-12 * plan.a_max) : plan.peak_acceleration;
    const double eps_dq = 1e-9 * d + 16.0 * Ulp(d) + 16.0 * v_scale * t_ulp;
    const double eps_q_end = 1e-9 * std::max(1.0, d) + 16.0 * Ulp(q_mag) + 16.0 * v_scale * t_ulp;
    const double eps_v = 1e-9 * v_scale + 16.0 * Ulp(v_scale) + 16.0 * plan.a_max * t_ulp;
    const double eps_a = 1e-9 * a_scale + 16.0 * Ulp(a_scale) + 16.0 * plan.j_max * t_ulp;

    for (int k = 0; k < DOUBLE_S_NUM_PHASES; ++k) {
        if (plan.phase_durations[k] == 0.0) continue;
        const double dt_rep = plan.knot_t[k + 1] - plan.knot_t[k];
        if (!IsFinite(dt_rep) || dt_rep <= 0.0) return false;
        const double j = plan.phase_jerk[k], a0 = plan.knot_a[k], v0 = plan.knot_v[k], dq0 = plan.knot_dq[k];
        const double a_rep = a0 + j * dt_rep;
        const double v_rep = v0 + dt_rep * (a0 + 0.5 * j * dt_rep);
        const double dq_rep = dq0 + dt_rep * (v0 + dt_rep * (0.5 * a0 + (1.0 / 6.0) * j * dt_rep));
        if (!IsFinite(a_rep) || !IsFinite(v_rep) || !IsFinite(dq_rep) ||
            std::abs(a_rep - plan.knot_a[k + 1]) > eps_a ||
            std::abs(v_rep - plan.knot_v[k + 1]) > eps_v ||
            std::abs(dq_rep - plan.knot_dq[k + 1]) > eps_dq) return false;
    }

    const double dq_end = plan.knot_dq[DOUBLE_S_NUM_KNOTS - 1];
    if (std::abs(dq_end - delta) > eps_dq ||
        std::abs((plan.q0 + dq_end) - plan.q1) > eps_q_end ||
        std::abs(plan.knot_v[DOUBLE_S_NUM_KNOTS - 1] - v_end_signed) > eps_v ||
        std::abs(plan.knot_a[DOUBLE_S_NUM_KNOTS - 1]) > eps_a) {
        return false;
    }
    const double v_cap = plan.v_max * (1.0 + 1e-9) + 16.0 * Ulp(plan.v_max);
    const double a_cap = plan.a_max * (1.0 + 1e-9) + 16.0 * Ulp(plan.a_max);
    return plan.peak_velocity <= v_cap && plan.peak_acceleration <= a_cap;
}

}  // namespace

PlanStatus PlanRestToRest(const DoubleSScalarRequest& req, DoubleSScalarPlan& out) noexcept {
    if (!IsFinite(req.q0) || !IsFinite(req.q1)) return PlanStatus::INVALID_INPUT;
    if (!IsFinite(req.v_max) || !IsFinite(req.a_max) || !IsFinite(req.j_max) ||
        req.v_max <= 0.0 || req.a_max <= 0.0 || req.j_max <= 0.0) {
        return PlanStatus::INVALID_LIMITS;
    }

    const double delta = req.q1 - req.q0;
    if (!IsFinite(delta)) return PlanStatus::NUMERICAL_OVERFLOW;
    const double d = std::abs(delta);

    DoubleSScalarPlan candidate{};
    candidate.q0 = req.q0;
    candidate.q1 = req.q1;
    candidate.v_max = req.v_max;
    candidate.a_max = req.a_max;
    candidate.j_max = req.j_max;

    if (d == 0.0) {
        candidate.regime = DoubleSRegime::ZERO;
        candidate.valid = true;
        out = candidate;
        return PlanStatus::OK;
    }
    candidate.direction = (delta > 0.0) ? 1.0 : -1.0;

    const double tj_a = req.a_max / req.j_max;
    const double ta_v = req.v_max / req.a_max;
    double tj = 0.0, ta = 0.0, tv = 0.0;

    if (ta_v >= tj_a) {
        const double d_ad = req.v_max * (ta_v + tj_a);
        if (IsFinite(tj_a) && IsFinite(ta_v) && IsFinite(d_ad) && d >= d_ad) {
            tj = tj_a;
            ta = std::max(0.0, ta_v - tj_a);
            tv = std::max(0.0, (d - d_ad) / req.v_max);
            candidate.regime = DoubleSRegime::CRUISE_TRAP_ACCEL;
        } else {
            const double d_over_a = d / req.a_max;
            const double thresh_over_a = 2.0 * tj_a * tj_a;
            if (IsFinite(tj_a) && IsFinite(d_over_a) && IsFinite(thresh_over_a) &&
                d_over_a >= thresh_over_a) {
                const double disc = tj_a * tj_a + 4.0 * d_over_a;
                if (!IsFinite(disc)) return PlanStatus::NUMERICAL_OVERFLOW;
                const double root = std::sqrt(disc);
                const double num = 2.0 * (d_over_a - thresh_over_a);
                const double den = root + 3.0 * tj_a;
                if (!IsFinite(root) || !IsFinite(num) || !IsFinite(den) || den <= 0.0) {
                    return PlanStatus::NUMERICAL_OVERFLOW;
                }
                tj = tj_a;
                ta = std::max(0.0, num / den);
                candidate.regime = DoubleSRegime::ACC;
            } else {
                const double ratio = (d / req.j_max) * 0.5;
                if (!IsFinite(ratio)) return PlanStatus::NUMERICAL_OVERFLOW;
                tj = std::cbrt(ratio);
                candidate.regime = DoubleSRegime::TRI;
            }
        }
    } else {
        const double v_over_j = req.v_max / req.j_max;
        if (!IsFinite(v_over_j)) return PlanStatus::NUMERICAL_OVERFLOW;
        const double tj_v = std::sqrt(v_over_j);
        const double d_ad = 2.0 * req.v_max * tj_v;
        if (IsFinite(tj_v) && IsFinite(d_ad) && d >= d_ad) {
            tj = tj_v;
            tv = std::max(0.0, (d - d_ad) / req.v_max);
            candidate.regime = DoubleSRegime::CRUISE_TRI_ACCEL;
        } else {
            const double ratio = (d / req.j_max) * 0.5;
            if (!IsFinite(ratio)) return PlanStatus::NUMERICAL_OVERFLOW;
            tj = std::cbrt(ratio);
            candidate.regime = DoubleSRegime::TRI;
        }
    }

    if (!IsFinite(tj) || !IsFinite(ta) || !IsFinite(tv) || tj < 0.0 || ta < 0.0 || tv < 0.0) {
        return PlanStatus::NUMERICAL_OVERFLOW;
    }
    const double s_j = candidate.direction * req.j_max;
    if (!IsFinite(s_j)) return PlanStatus::NUMERICAL_OVERFLOW;

    candidate.phase_durations = {tj, ta, tj, tv, tj, ta, tj};
    candidate.phase_jerk = {s_j, 0.0, -s_j, 0.0, -s_j, 0.0, s_j};

    double peak_v = 0.0, peak_a = 0.0;
    for (int k = 0; k < DOUBLE_S_NUM_PHASES; ++k) {
        const double dt = candidate.phase_durations[k], j = candidate.phase_jerk[k];
        const double a0 = candidate.knot_a[k], v0 = candidate.knot_v[k], dq0 = candidate.knot_dq[k];
        const double t_next = candidate.knot_t[k] + dt;
        double a_next = a0 + j * dt;
        if ((k == 2 || k == 6) && std::abs(a_next) <= 4.0 * Ulp(std::abs(a0))) a_next = 0.0;
        const double v_next = v0 + dt * (a0 + 0.5 * j * dt);
        const double dq_next = dq0 + dt * (v0 + dt * (0.5 * a0 + (1.0 / 6.0) * j * dt));
        if (!IsFinite(t_next) || !IsFinite(a_next) || !IsFinite(v_next) || !IsFinite(dq_next)) {
            return PlanStatus::NUMERICAL_OVERFLOW;
        }
        candidate.knot_t[k + 1] = t_next; candidate.knot_a[k + 1] = a_next;
        candidate.knot_v[k + 1] = v_next; candidate.knot_dq[k + 1] = dq_next;
        peak_v = std::max(peak_v, std::abs(v_next));
        peak_a = std::max(peak_a, std::abs(a_next));
    }

    candidate.total_duration = candidate.knot_t[DOUBLE_S_NUM_KNOTS - 1];
    candidate.peak_velocity = peak_v;
    candidate.peak_acceleration = peak_a;
    if (!ValidateKnotsAndClosure(candidate, delta)) return PlanStatus::NUMERICAL_FAULT;

    candidate.valid = true;
    out = candidate;
    return PlanStatus::OK;
}

PlanStatus PlanBoundarySpeeds(const DoubleSBoundaryRequest& req, DoubleSScalarPlan& out) noexcept {
    if (!IsFinite(req.q0) || !IsFinite(req.q1) || !IsFinite(req.v0) || !IsFinite(req.v1))
        return PlanStatus::INVALID_INPUT;
    if (!IsFinite(req.v_max) || !IsFinite(req.a_max) || !IsFinite(req.j_max) ||
        req.v_max <= 0.0 || req.a_max <= 0.0 || req.j_max <= 0.0 ||
        req.v0 < 0.0 || req.v1 < 0.0 || req.v0 > req.v_max || req.v1 > req.v_max) {
        return PlanStatus::INVALID_LIMITS;
    }

    const double delta = req.q1 - req.q0;
    if (!IsFinite(delta)) return PlanStatus::NUMERICAL_OVERFLOW;
    const double h = std::abs(delta);

    DoubleSScalarPlan candidate{};
    candidate.q0 = req.q0; candidate.q1 = req.q1;
    candidate.v_max = req.v_max; candidate.a_max = req.a_max; candidate.j_max = req.j_max;

    if (h == 0.0) {
        if (req.v0 > 0.0 || req.v1 > 0.0) return PlanStatus::INFEASIBLE_BOUNDARY_SPEED;
        candidate.regime = DoubleSRegime::ZERO;
        candidate.valid = true;
        out = candidate;
        return PlanStatus::OK;
    }
    candidate.direction = (delta > 0.0) ? 1.0 : -1.0;

    auto ramp = [&](double dv, double& tj, double& dur) noexcept {
        tj = std::min(std::sqrt(dv / req.j_max), req.a_max / req.j_max);
        dur = (dv > 0.0 && tj > 0.0) ? (tj + dv / (req.j_max * tj)) : 0.0;
    };
    auto dist_at = [&](double peak, double& tj1, double& ta, double& tj2, double& td) noexcept {
        ramp(std::max(0.0, peak - req.v0), tj1, ta);
        ramp(std::max(0.0, peak - req.v1), tj2, td);
        return (0.5 * req.v0 + 0.5 * peak) * ta + (0.5 * req.v1 + 0.5 * peak) * td;
    };

    double tj1 = 0.0, ta = 0.0, tj2 = 0.0, td = 0.0;
    const double min_peak = std::max(req.v0, req.v1);
    const double min_dist = dist_at(min_peak, tj1, ta, tj2, td);
    if (!IsFinite(min_dist)) return PlanStatus::NUMERICAL_OVERFLOW;
    if (h < min_dist) return PlanStatus::INFEASIBLE_BOUNDARY_SPEED;

    double v_lim = req.v_max;
    double dist = dist_at(v_lim, tj1, ta, tj2, td);
    if (!IsFinite(dist)) return PlanStatus::NUMERICAL_OVERFLOW;
    double tv = 0.0;
    if (dist <= h) {
        tv = (h - dist) / req.v_max;
    } else {
        double lo = min_peak, hi = req.v_max;
        for (int iter = 0; iter < 100; ++iter) {
            v_lim = lo + 0.5 * (hi - lo);
            dist = dist_at(v_lim, tj1, ta, tj2, td);
            if (dist > h) hi = v_lim;
            else lo = v_lim;
        }
        v_lim = lo;
        dist = dist_at(v_lim, tj1, ta, tj2, td);
        if (v_lim > 0.0) tv = std::max(0.0, h - dist) / v_lim;
    }

    const double s_j = candidate.direction * req.j_max;
    if (!IsFinite(s_j) || !IsFinite(tv) || tv < 0.0) return PlanStatus::NUMERICAL_OVERFLOW;

    candidate.phase_durations = {
        std::max(0.0, tj1), std::max(0.0, ta - 2.0 * tj1), std::max(0.0, tj1),
        std::max(0.0, tv),
        std::max(0.0, tj2), std::max(0.0, td - 2.0 * tj2), std::max(0.0, tj2)};
    candidate.phase_jerk = {s_j, 0.0, -s_j, 0.0, -s_j, 0.0, s_j};
    candidate.regime = DoubleSRegime::BOUNDARY_SPEED;
    candidate.knot_v[0] = (req.v0 == 0.0) ? 0.0 : (candidate.direction * req.v0);

    double peak_v = std::abs(candidate.knot_v[0]), peak_a = 0.0;
    for (int k = 0; k < DOUBLE_S_NUM_PHASES; ++k) {
        double dt = candidate.phase_durations[k];
        const double j = candidate.phase_jerk[k];
        if (!IsFinite(dt) || dt < 0.0) return PlanStatus::NUMERICAL_OVERFLOW;
        const double a0 = candidate.knot_a[k], v0 = candidate.knot_v[k], dq0 = candidate.knot_dq[k];
        const double t_next = candidate.knot_t[k] + dt;
        if (!IsFinite(t_next)) return PlanStatus::NUMERICAL_OVERFLOW;
        if (t_next == candidate.knot_t[k]) {
            if (dt * req.j_max > 1e-9 * req.a_max || dt * req.v_max > 1e-9 * std::max(1.0, h))
                return PlanStatus::NUMERICAL_FAULT;
            dt = 0.0;
            candidate.phase_durations[k] = 0.0;
        }
        double a_next = a0 + j * dt;
        if ((k == 2 || k == 6) && std::abs(a_next) <= 4.0 * Ulp(std::abs(a0))) a_next = 0.0;
        const double v_next = v0 + dt * (a0 + 0.5 * j * dt);
        const double dq_next = dq0 + dt * (v0 + dt * (0.5 * a0 + (1.0 / 6.0) * j * dt));
        if (!IsFinite(t_next) || !IsFinite(a_next) || !IsFinite(v_next) || !IsFinite(dq_next))
            return PlanStatus::NUMERICAL_OVERFLOW;
        candidate.knot_t[k + 1] = t_next; candidate.knot_a[k + 1] = a_next;
        candidate.knot_v[k + 1] = v_next; candidate.knot_dq[k + 1] = dq_next;
        peak_v = std::max(peak_v, std::abs(v_next));
        peak_a = std::max(peak_a, std::abs(a_next));
    }

    candidate.total_duration = candidate.knot_t[DOUBLE_S_NUM_KNOTS - 1];
    candidate.peak_velocity = peak_v;
    candidate.peak_acceleration = peak_a;
    const double v_end_signed = (req.v1 == 0.0) ? 0.0 : (candidate.direction * req.v1);
    if (!ValidateKnotsAndClosure(candidate, delta, v_end_signed)) return PlanStatus::NUMERICAL_FAULT;
    candidate.knot_v[DOUBLE_S_NUM_KNOTS - 1] = v_end_signed;

    candidate.valid = true;
    out = candidate;
    return PlanStatus::OK;
}

SampleStatus Sample(const DoubleSScalarPlan& plan, double t, DoubleSScalarSample& out) noexcept {
    if (!plan.valid || !IsFinite(plan.total_duration) || plan.total_duration < 0.0 ||
        plan.knot_t[0] != 0.0 || plan.knot_t[DOUBLE_S_NUM_KNOTS - 1] != plan.total_duration) {
        return SampleStatus::INVALID_PLAN;
    }
    for (int k = 1; k < DOUBLE_S_NUM_KNOTS; ++k) {
        if (!IsFinite(plan.knot_t[k]) || plan.knot_t[k] < plan.knot_t[k - 1]) {
            return SampleStatus::INVALID_PLAN;
        }
    }
    if (!IsFinite(t)) return SampleStatus::NONFINITE_TIME;
    if (t < 0.0 || t > plan.total_duration) return SampleStatus::OUT_OF_RANGE;

    const bool is_bnd = (plan.regime == DoubleSRegime::BOUNDARY_SPEED);
    if (plan.total_duration == 0.0 || t == 0.0) {
        const double v0 = (is_bnd && plan.total_duration > 0.0) ? plan.knot_v[0] : 0.0;
        if (!IsFinite(plan.q0) || !IsFinite(v0)) return SampleStatus::NUMERICAL_FAULT;
        out = {plan.q0, v0, 0.0, 0.0};
        return SampleStatus::OK;
    }
    if (t == plan.total_duration) {
        const double ve = is_bnd ? plan.knot_v[DOUBLE_S_NUM_KNOTS - 1] : 0.0;
        if (!IsFinite(plan.q1) || !IsFinite(ve)) return SampleStatus::NUMERICAL_FAULT;
        out = {plan.q1, ve, 0.0, 0.0};
        return SampleStatus::OK;
    }

    int phase = -1;
    for (int k = 0; k < DOUBLE_S_NUM_PHASES; ++k) {
        if (t < plan.knot_t[k + 1]) { phase = k; break; }
    }
    if (phase < 0) return SampleStatus::NUMERICAL_FAULT;

    const double tau = t - plan.knot_t[phase];
    if (!IsFinite(tau) || tau < 0.0) return SampleStatus::NUMERICAL_FAULT;

    const double j = plan.phase_jerk[phase];
    const double a0 = plan.knot_a[phase];
    const double v0 = plan.knot_v[phase];
    const double dq0 = plan.knot_dq[phase];

    const double a = a0 + j * tau;
    const double v = v0 + tau * (a0 + 0.5 * j * tau);
    const double dq = dq0 + tau * (v0 + tau * (0.5 * a0 + (1.0 / 6.0) * j * tau));
    const double q = plan.q0 + dq;
    if (!IsFinite(q) || !IsFinite(v) || !IsFinite(a) || !IsFinite(j)) {
        return SampleStatus::NUMERICAL_FAULT;
    }
    out = {q, v, a, j};
    return SampleStatus::OK;
}

const char* ToString(PlanStatus s) noexcept {
    switch (s) {
        case PlanStatus::OK: return "OK";
        case PlanStatus::INVALID_INPUT: return "INVALID_INPUT";
        case PlanStatus::INVALID_LIMITS: return "INVALID_LIMITS";
        case PlanStatus::NUMERICAL_OVERFLOW: return "NUMERICAL_OVERFLOW";
        case PlanStatus::NUMERICAL_FAULT: return "NUMERICAL_FAULT";
        case PlanStatus::INFEASIBLE_BOUNDARY_SPEED: return "INFEASIBLE_BOUNDARY_SPEED";
        default: return "UNKNOWN";
    }
}

const char* ToString(SampleStatus s) noexcept {
    switch (s) {
        case SampleStatus::OK: return "OK";
        case SampleStatus::INVALID_PLAN: return "INVALID_PLAN";
        case SampleStatus::NONFINITE_TIME: return "NONFINITE_TIME";
        case SampleStatus::OUT_OF_RANGE: return "OUT_OF_RANGE";
        case SampleStatus::NUMERICAL_FAULT: return "NUMERICAL_FAULT";
        default: return "UNKNOWN";
    }
}

const char* ToString(DoubleSRegime r) noexcept {
    switch (r) {
        case DoubleSRegime::INVALID: return "INVALID";
        case DoubleSRegime::ZERO: return "ZERO";
        case DoubleSRegime::TRI: return "TRI";
        case DoubleSRegime::ACC: return "ACC";
        case DoubleSRegime::CRUISE_TRI_ACCEL: return "CRUISE_TRI_ACCEL";
        case DoubleSRegime::CRUISE_TRAP_ACCEL: return "CRUISE_TRAP_ACCEL";
        case DoubleSRegime::BOUNDARY_SPEED: return "BOUNDARY_SPEED";
        default: return "UNKNOWN";
    }
}

}  // namespace robotcore::trajectory
