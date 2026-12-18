#define EIGEN_NO_MALLOC
#include "robotcore/trajectory/JointSplinePlannerN.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::trajectory {
namespace {
constexpr uint64_t kMaxCycleNs = 1000000000ULL, kMaxExactStepsU64 = (UINT64_C(1) << 52);
constexpr double kMaxExactStepsD = 4503599627370496.0, kEps = 1.0e-12;
double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
int ResolveArmDof(int nj, uint8_t raw_arm_dof) noexcept {
    if (raw_arm_dof == 0u) return (nj >= 6) ? 6 : nj;
    const int ad = static_cast<int>(raw_arm_dof);
    return (ad >= PTPN_MIN_JOINTS && ad <= 7 && ad <= nj && (nj - ad) <= safety::MAX_EXTERNAL_AXES) ? ad : -1;
}
bool IsIgnoredExtAxis(int j, int arm_dof, uint8_t mask) noexcept {
    return (j >= arm_dof) && (((mask >> (j - arm_dof)) & 1u) != 0u);
}
uint8_t AllowedExtMask(int nj, int arm_dof) noexcept {
    return (nj > arm_dof) ? static_cast<uint8_t>((1u << (nj - arm_dof)) - 1u) : 0u;
}
double CapRatio(double cur, double num, double den) noexcept {
    if (!(den > 0.0)) return cur;
    const double q = num / den;
    return (std::isfinite(q) && q > 0.0) ? std::min(cur, q) : cur;
}

bool ValidateLimitsN(const JointMotionLimitsN& lim) noexcept {
    if (!lim.valid || lim.num_joints < PTPN_MIN_JOINTS || lim.num_joints > PTPN_MAX_JOINTS ||
        lim.cycle_ns == 0ULL || lim.cycle_ns > kMaxCycleNs || lim.dt_s != static_cast<double>(lim.cycle_ns) * 1.0e-9) return false;
    for (int i = 0; i < PTPN_MAX_JOINTS; ++i) {
        if (i < lim.num_joints) {
            if (!std::isfinite(lim.q_min_rad[i]) || !std::isfinite(lim.q_max_rad[i]) || lim.q_min_rad[i] >= lim.q_max_rad[i] ||
                !std::isfinite(lim.qd_max_rad_s[i]) || lim.qd_max_rad_s[i] <= 0.0 || !std::isfinite(lim.qdd_max_rad_s2[i]) ||
                lim.qdd_max_rad_s2[i] <= 0.0 || !std::isfinite(lim.qddd_max_rad_s3[i]) || lim.qddd_max_rad_s3[i] <= 0.0) return false;
        } else if (lim.q_min_rad[i] != 0.0 || lim.q_max_rad[i] != 0.0 || lim.qd_max_rad_s[i] != 0.0 ||
                   lim.qdd_max_rad_s2[i] != 0.0 || lim.qddd_max_rad_s3[i] != 0.0) return false;
    }
    return true;
}

void EvalSegAxis(const JointSplineSegmentPodN& seg, int j, int arm_dof, uint8_t ign_mask, double u, double& q, double& d1, double& d2, double& d3) noexcept {
    const double q0 = seg.q0_rad[j], q1 = seg.q1_rad[j], m0 = seg.m0[j], m1 = seg.m1[j], h = seg.u1 - seg.u0;
    if (IsIgnoredExtAxis(j, arm_dof, ign_mask) || (q0 == q1 && m0 == 0.0 && m1 == 0.0) || !(h > 0.0)) { q = CleanZero(q0); d1 = d2 = d3 = 0.0; return; }
    const double uc = std::clamp(u, seg.u0, seg.u1), a = (seg.u1 - uc) / h, b = (uc - seg.u0) / h;
    q = CleanZero(a * q0 + b * q1 + ((h * h) / 6.0) * ((a * a * a - a) * m0 + (b * b * b - b) * m1));
    d1 = CleanZero((q1 - q0) / h + (h / 6.0) * ((1.0 - 3.0 * a * a) * m0 + (3.0 * b * b - 1.0) * m1));
    d2 = CleanZero(a * m0 + b * m1); d3 = CleanZero((m1 - m0) / h);
}

bool ValidateSplinePlanN(const JointSplinePlanN& plan) noexcept {
    const int eff_arm = ResolveArmDof(plan.num_joints, plan.arm_dof);
    if (!plan.valid || plan.num_joints < PTPN_MIN_JOINTS || plan.num_joints > PTPN_MAX_JOINTS || eff_arm < 0 ||
        plan.segment_count == 0u || plan.segment_count > MAX_SPLINE_SEGMENTS || !plan.u_profile.valid ||
        plan.cycle_ns == 0ULL || plan.cycle_ns > kMaxCycleNs || plan.dt_s != static_cast<double>(plan.cycle_ns) * 1.0e-9 ||
        (plan.external_axis_ignore_mask & static_cast<uint8_t>(~AllowedExtMask(plan.num_joints, eff_arm))) != 0u ||
        !std::isfinite(plan.total_param_u) || plan.total_param_u <= 0.0 ||
        !std::isfinite(plan.u_profile.total_duration) || plan.u_profile.total_duration <= 0.0 ||
        plan.u_profile.q0 != 0.0 || std::fabs(plan.u_profile.q1 - plan.total_param_u) > 1.0e-9 ||
        !std::isfinite(plan.total_duration_s) || plan.total_duration_s < plan.u_profile.total_duration ||
        plan.num_steps == 0ULL || plan.num_steps > kMaxExactStepsU64 ||
        plan.total_duration_s != static_cast<double>(plan.num_steps) * plan.dt_s ||
        !std::isfinite(plan.max_u_dot) || plan.max_u_dot <= 0.0 || !std::isfinite(plan.max_u_ddot) || plan.max_u_ddot <= 0.0 ||
        !std::isfinite(plan.max_u_dddot) || plan.max_u_dddot <= 0.0) return false;
    for (int j = 0; j < PTPN_MAX_JOINTS; ++j) {
        if (j < plan.num_joints) {
            if (!std::isfinite(plan.q_min_rad[j]) || !std::isfinite(plan.q_max_rad[j]) || plan.q_min_rad[j] >= plan.q_max_rad[j]) return false;
        } else if (plan.q_min_rad[j] != 0.0 || plan.q_max_rad[j] != 0.0) return false;
    }
    for (std::size_t k = 0; k < plan.segment_count; ++k) {
        const auto& s = plan.segments[k];
        if (!std::isfinite(s.u0) || !std::isfinite(s.u1) || !(s.u1 > s.u0) || (k == 0u ? (s.u0 != 0.0) : (s.u0 != plan.segments[k - 1u].u1))) return false;
        for (int j = 0; j < PTPN_MAX_JOINTS; ++j) {
            if (!std::isfinite(s.q0_rad[j]) || !std::isfinite(s.q1_rad[j]) || !std::isfinite(s.m0[j]) || !std::isfinite(s.m1[j])) return false;
            if (j >= plan.num_joints && (s.q0_rad[j] != 0.0 || s.q1_rad[j] != 0.0 || s.m0[j] != 0.0 || s.m1[j] != 0.0)) return false;
        }
    }
    return std::fabs(plan.segments[plan.segment_count - 1u].u1 - plan.total_param_u) <= 1.0e-9;
}

std::size_t FindSegmentIndex(const JointSplinePlanN& plan, double uc) noexcept {
    std::size_t lo = 0u, hi = static_cast<std::size_t>(plan.segment_count - 1u);
    while (lo < hi) { const std::size_t mid = lo + (hi - lo) / 2u; if (uc <= plan.segments[mid].u1) hi = mid; else lo = mid + 1u; }
    return lo;
}

SampleStatus SampleChainRuleValidated(const JointSplinePlanN& plan, double uc, double ud, double udd, double uddd, JointPtpNSample& out) noexcept {
    const int eff_arm = ResolveArmDof(plan.num_joints, plan.arm_dof);
    const auto& seg = plan.segments[FindSegmentIndex(plan, uc)];
    JointPtpNSample cand{};
    for (int j = 0; j < plan.num_joints; ++j) {
        double q = 0, d1 = 0, d2 = 0, d3 = 0;
        EvalSegAxis(seg, j, eff_arm, plan.external_axis_ignore_mask, uc, q, d1, d2, d3);
        const double qd = CleanZero(d1 * ud), qdd = CleanZero(d1 * udd + d2 * ud * ud);
        const double qddd = CleanZero(d1 * uddd + 3.0 * d2 * ud * udd + d3 * ud * ud * ud);
        if (!std::isfinite(q) || !std::isfinite(qd) || !std::isfinite(qdd) || !std::isfinite(qddd) ||
            q < plan.q_min_rad[j] - 2.0 * kEps || q > plan.q_max_rad[j] + 2.0 * kEps) return SampleStatus::NUMERICAL_FAULT;
        cand.q[j] = CleanZero(std::clamp(q, plan.q_min_rad[j], plan.q_max_rad[j]));
        cand.qd[j] = qd; cand.qdd[j] = qdd; cand.qddd[j] = qddd;
    }
    out = cand;
    return SampleStatus::OK;
}
}  // namespace

const char* ToString(JointSplineStatus status) noexcept {
    static const char* const kNames[] = {"OK", "INVALID_LIMITS", "INVALID_INPUT", "OUT_OF_JOINT_LIMITS",
                                         "DEGENERATE_KNOTS", "INFEASIBLE_PROFILE", "NUMERICAL_FAULT"};
    const auto idx = static_cast<unsigned>(status);
    return idx < 7u ? kNames[idx] : "INVALID_INPUT";
}

JointSplineStatus PlanJointSplineN(const JointMotionLimitsN& limits, const JointSplineRequestN& req, JointSplinePlanN& out) noexcept {
    if (!ValidateLimitsN(limits)) return JointSplineStatus::INVALID_LIMITS;
    const int nj = limits.num_joints, eff_arm = ResolveArmDof(nj, req.arm_dof);
    if (req.num_joints != nj || eff_arm < 0 || req.knot_count < 2u || req.knot_count > MAX_SPLINE_KNOTS ||
        !std::isfinite(req.plan_speed_scale) || req.plan_speed_scale <= 0.0 || req.plan_speed_scale > 1.0 ||
        !std::isfinite(req.accel_jerk_scale) || req.accel_jerk_scale <= 0.0 || req.accel_jerk_scale > 1.0 ||
        !std::isfinite(req.min_total_duration_s) || req.min_total_duration_s < 0.0 || req.min_total_duration_s > 1.0e6 ||
        (req.external_axis_ignore_mask & static_cast<uint8_t>(~AllowedExtMask(nj, eff_arm))) != 0u) return JointSplineStatus::INVALID_INPUT;

    const std::size_t n_knots = req.knot_count, m = n_knots - 1u;
    std::array<std::array<double, PTPN_MAX_JOINTS>, MAX_SPLINE_KNOTS> qk{};
    for (std::size_t k = 0; k < n_knots; ++k) {
        for (int j = 0; j < PTPN_MAX_JOINTS; ++j) {
            const double raw = req.q_knots_rad[k][j];
            if (!std::isfinite(raw) || (j >= nj && raw != 0.0)) return JointSplineStatus::INVALID_INPUT;
            if (j >= nj) continue;
            const double eff = IsIgnoredExtAxis(j, eff_arm, req.external_axis_ignore_mask) ? req.q_knots_rad[0][j] : raw;
            if (eff < limits.q_min_rad[j] || eff > limits.q_max_rad[j]) return JointSplineStatus::OUT_OF_JOINT_LIMITS;
            qk[k][j] = CleanZero(eff);
        }
    }

    std::array<double, MAX_SPLINE_KNOTS> u_knot{}, lower{}, diag{}, upper{};
    std::array<double, MAX_SPLINE_SEGMENTS> h{};
    for (std::size_t k = 0; k < m; ++k) {
        double sq = 0.0;
        for (int j = 0; j < nj; ++j) { const double dq = qk[k + 1u][j] - qk[k][j]; sq += dq * dq; }
        const double chord = std::sqrt(sq);
        if (!std::isfinite(chord) || chord < 1.0e-4) return JointSplineStatus::DEGENERATE_KNOTS;
        if (req.use_time_blocks) {
            const double tb = req.segment_time_block_s[k];
            if (!std::isfinite(tb) || tb < 1.0e-3 || tb > 1.0e5) return JointSplineStatus::INVALID_INPUT;
            h[k] = tb;
        } else h[k] = chord;
        u_knot[k + 1u] = u_knot[k] + h[k];
    }

    diag[0] = diag[m] = 1.0;
    for (std::size_t k = 1u; k < m; ++k) { lower[k] = h[k - 1u]; diag[k] = 2.0 * (h[k - 1u] + h[k]); upper[k] = h[k]; }
    std::array<std::array<double, PTPN_MAX_JOINTS>, MAX_SPLINE_KNOTS> m_sec{};
    if (m >= 2u) {
        for (int j = 0; j < nj; ++j) {
            if (IsIgnoredExtAxis(j, eff_arm, req.external_axis_ignore_mask)) continue;
            std::array<double, MAX_SPLINE_KNOTS> rhs{}, cp{}, dp{};
            for (std::size_t k = 1u; k < m; ++k) rhs[k] = 6.0 * (((qk[k + 1u][j] - qk[k][j]) / h[k]) - ((qk[k][j] - qk[k - 1u][j]) / h[k - 1u]));
            for (std::size_t k = 1u; k <= m; ++k) {
                const double den = diag[k] - lower[k] * cp[k - 1u];
                if (!std::isfinite(den) || std::fabs(den) <= kEps) return JointSplineStatus::NUMERICAL_FAULT;
                cp[k] = (k < m) ? (upper[k] / den) : 0.0; dp[k] = (rhs[k] - lower[k] * dp[k - 1u]) / den;
            }
            m_sec[m][j] = dp[m];
            for (std::size_t k = m; k-- > 0u;) m_sec[k][j] = dp[k] - cp[k] * m_sec[k + 1u][j];
        }
    }

    JointSplinePlanN cand{};
    cand.cycle_ns = limits.cycle_ns; cand.dt_s = limits.dt_s; cand.num_joints = nj; cand.arm_dof = req.arm_dof;
    cand.segment_count = static_cast<uint8_t>(m); cand.external_axis_ignore_mask = req.external_axis_ignore_mask;
    cand.total_param_u = u_knot[m]; cand.q_min_rad = limits.q_min_rad; cand.q_max_rad = limits.q_max_rad;
    for (int j = 0; j < nj; ++j) {
        cand.qd_cap_rad_s[j] = limits.qd_max_rad_s[j] * req.plan_speed_scale;
        cand.qdd_cap_rad_s2[j] = limits.qdd_max_rad_s2[j] * req.accel_jerk_scale;
        cand.qddd_cap_rad_s3[j] = limits.qddd_max_rad_s3[j] * req.accel_jerk_scale;
    }

    std::array<double, PTPN_MAX_JOINTS> d1_sup{}, d2_sup{}, d3_sup{};
    for (std::size_t k = 0; k < m; ++k) {
        auto& seg = cand.segments[k];
        seg = {u_knot[k], u_knot[k + 1u], qk[k], qk[k + 1u], m_sec[k], m_sec[k + 1u]};
        const double hk = h[k], h2 = hk * hk;
        for (int j = 0; j < nj; ++j) {
            double qa = 0, d1a = 0, d2a = 0, d3a = 0, qb = 0, d1b = 0, d2b = 0, d3b = 0;
            EvalSegAxis(seg, j, eff_arm, cand.external_axis_ignore_mask, seg.u0, qa, d1a, d2a, d3a);
            EvalSegAxis(seg, j, eff_arm, cand.external_axis_ignore_mask, seg.u1, qb, d1b, d2b, d3b);
            d1_sup[j] = std::max(d1_sup[j], std::max(std::fabs(d1a), std::fabs(d1b)));
            d2_sup[j] = std::max(d2_sup[j], std::max(std::fabs(d2a), std::fabs(d2b)));
            d3_sup[j] = std::max(d3_sup[j], std::fabs(d3a));
            if (seg.m0[j] * seg.m1[j] < 0.0) {
                const double tv = -seg.m0[j] / (seg.m1[j] - seg.m0[j]);
                if (tv > 0.0 && tv < 1.0) { double qv = 0, d1v = 0, d2v = 0, d3v = 0; EvalSegAxis(seg, j, eff_arm, cand.external_axis_ignore_mask, seg.u0 + tv * hk, qv, d1v, d2v, d3v); d1_sup[j] = std::max(d1_sup[j], std::fabs(d1v)); }
            }
            const double c2 = 0.5 * h2 * (seg.m1[j] - seg.m0[j]), c1 = h2 * seg.m0[j];
            const double c0 = (seg.q1_rad[j] - seg.q0_rad[j]) - (h2 / 6.0) * (2.0 * seg.m0[j] + seg.m1[j]), disc = c1 * c1 - 4.0 * c2 * c0;
            if (!std::isfinite(disc)) return JointSplineStatus::NUMERICAL_FAULT;
            double roots[2]{-1.0, -1.0};
            if (disc >= 0.0) {
                const double sd = std::sqrt(disc), qq = -0.5 * (c1 + ((c1 < 0.0) ? -sd : sd));
                if (std::fabs(c2) > 0.0) roots[0] = qq / c2;
                if (std::fabs(qq) > 0.0) roots[1] = c0 / qq;
            }
            for (double tr : roots) {
                if (std::isfinite(tr) && tr > 0.0 && tr < 1.0) {
                    double qr = 0, d1r = 0, d2r = 0, d3r = 0;
                    EvalSegAxis(seg, j, eff_arm, cand.external_axis_ignore_mask, seg.u0 + tr * hk, qr, d1r, d2r, d3r);
                    if (qr < limits.q_min_rad[j] - kEps || qr > limits.q_max_rad[j] + kEps) return JointSplineStatus::OUT_OF_JOINT_LIMITS;
                }
            }
        }
    }

    double v_u = req.use_time_blocks ? 1.0 : 1.0e6, a_u = 1.0e6, j_u = 1.0e6;
    if (req.min_total_duration_s > 0.0) v_u = CapRatio(v_u, cand.total_param_u, req.min_total_duration_s);
    for (int j = 0; j < nj; ++j) {
        v_u = CapRatio(v_u, 0.99 * cand.qd_cap_rad_s[j], d1_sup[j]);
        if (d2_sup[j] > 0.0) v_u = std::min(v_u, std::sqrt(0.45 * cand.qdd_cap_rad_s2[j] / d2_sup[j]));
        if (d3_sup[j] > 0.0) v_u = std::min(v_u, std::cbrt(0.24 * cand.qddd_cap_rad_s3[j] / d3_sup[j]));
    }
    if (!std::isfinite(v_u) || v_u <= 0.0) return JointSplineStatus::INFEASIBLE_PROFILE;
    for (int j = 0; j < nj; ++j) {
        a_u = CapRatio(a_u, ((d2_sup[j] > 0.0) ? 0.48 : 0.98) * cand.qdd_cap_rad_s2[j], d1_sup[j]);
        a_u = CapRatio(a_u, 0.24 * cand.qddd_cap_rad_s3[j], 3.0 * d2_sup[j] * v_u);
        j_u = CapRatio(j_u, ((d2_sup[j] > 0.0 || d3_sup[j] > 0.0) ? 0.48 : 0.98) * cand.qddd_cap_rad_s3[j], d1_sup[j]);
    }
    if (!std::isfinite(a_u) || a_u <= 0.0 || !std::isfinite(j_u) || j_u <= 0.0 ||
        PlanRestToRest({0.0, cand.total_param_u, v_u, a_u, j_u}, cand.u_profile) != PlanStatus::OK || !cand.u_profile.valid)
        return JointSplineStatus::INFEASIBLE_PROFILE;

    const double min_dur = std::max(cand.u_profile.total_duration, req.min_total_duration_s), steps_f = std::ceil(min_dur / limits.dt_s);
    if (!std::isfinite(steps_f) || steps_f < 1.0 || steps_f > kMaxExactStepsD) return JointSplineStatus::INFEASIBLE_PROFILE;
    uint64_t num_steps = static_cast<uint64_t>(steps_f);
    double total_t = static_cast<double>(num_steps) * limits.dt_s;
    while (total_t < min_dur) { if (num_steps >= kMaxExactStepsU64) return JointSplineStatus::INFEASIBLE_PROFILE; ++num_steps; total_t = static_cast<double>(num_steps) * limits.dt_s; }
    cand.num_steps = num_steps; cand.total_duration_s = total_t;
    cand.max_u_dot = v_u; cand.max_u_ddot = a_u; cand.max_u_dddot = j_u; cand.valid = true;
    if (!ValidateSplinePlanN(cand)) return JointSplineStatus::NUMERICAL_FAULT;
    out = cand;
    return JointSplineStatus::OK;
}

SampleStatus EvaluateJointSplineAtParamN(const JointSplinePlanN& plan, double u, std::array<double, PTPN_MAX_JOINTS>& out_q,
                                         std::array<double, PTPN_MAX_JOINTS>* out_dq_du, std::array<double, PTPN_MAX_JOINTS>* out_d2q_du2) noexcept {
    if (!ValidateSplinePlanN(plan)) return SampleStatus::INVALID_PLAN;
    if (!std::isfinite(u)) return SampleStatus::NONFINITE_TIME;
    if (u < -1.0e-6 || u > plan.total_param_u + 1.0e-6) return SampleStatus::OUT_OF_RANGE;
    const int eff_arm = ResolveArmDof(plan.num_joints, plan.arm_dof);
    const double uc = std::clamp(u, 0.0, plan.total_param_u);
    const auto& seg = plan.segments[FindSegmentIndex(plan, uc)];
    std::array<double, PTPN_MAX_JOINTS> q{}, d1{}, d2{};
    for (int j = 0; j < plan.num_joints; ++j) {
        double d3 = 0.0;
        EvalSegAxis(seg, j, eff_arm, plan.external_axis_ignore_mask, uc, q[j], d1[j], d2[j], d3);
        if (!std::isfinite(q[j]) || !std::isfinite(d1[j]) || !std::isfinite(d2[j]) ||
            q[j] < plan.q_min_rad[j] - 2.0 * kEps || q[j] > plan.q_max_rad[j] + 2.0 * kEps) return SampleStatus::NUMERICAL_FAULT;
        q[j] = CleanZero(std::clamp(q[j], plan.q_min_rad[j], plan.q_max_rad[j]));
    }
    out_q = q;
    if (out_dq_du != nullptr) *out_dq_du = d1;
    if (out_d2q_du2 != nullptr) *out_d2q_du2 = d2;
    return SampleStatus::OK;
}

SampleStatus SampleJointSplineN(const JointSplinePlanN& plan, double t_s, JointPtpNSample& out) noexcept {
    if (!ValidateSplinePlanN(plan)) return SampleStatus::INVALID_PLAN;
    if (!std::isfinite(t_s)) return SampleStatus::NONFINITE_TIME;
    if (t_s < 0.0 || t_s > plan.total_duration_s) return SampleStatus::OUT_OF_RANGE;
    const double r = plan.u_profile.total_duration / plan.total_duration_s;
    const double tau = (t_s >= plan.total_duration_s) ? plan.u_profile.total_duration : std::clamp(r * t_s, 0.0, plan.u_profile.total_duration);
    DoubleSScalarSample ds{};
    if (const SampleStatus st = Sample(plan.u_profile, tau, ds); st != SampleStatus::OK) return st;
    return SampleChainRuleValidated(plan, std::clamp(ds.q, 0.0, plan.total_param_u), r * ds.v, r * r * ds.a, r * r * r * ds.j, out);
}

SampleStatus InitPathMaintainingBrakeN(const JointSplinePlanN& plan, double trigger_t_s, PathMaintainingBrakeStateN& out_state) noexcept {
    if (!ValidateSplinePlanN(plan)) return SampleStatus::INVALID_PLAN;
    if (!std::isfinite(trigger_t_s)) return SampleStatus::NONFINITE_TIME;
    if (trigger_t_s < 0.0 || trigger_t_s > plan.total_duration_s) return SampleStatus::OUT_OF_RANGE;
    const double r = plan.u_profile.total_duration / plan.total_duration_s;
    const double tau = (trigger_t_s >= plan.total_duration_s) ? plan.u_profile.total_duration : std::clamp(r * trigger_t_s, 0.0, plan.u_profile.total_duration);
    DoubleSScalarSample ds{};
    if (const SampleStatus st = Sample(plan.u_profile, tau, ds); st != SampleStatus::OK) return st;
    const double u0 = std::clamp(ds.q, 0.0, plan.total_param_u), v0 = std::max(0.0, r * ds.v);
    const bool done = (v0 <= kEps || u0 >= plan.total_param_u);
    out_state = {u0, done ? 0.0 : v0, done ? 0.0 : (r * r * ds.a), 0ULL, true, done, {}};
    return SampleStatus::OK;
}

SampleStatus StepPathMaintainingBrakeN(const JointSplinePlanN& plan, PathMaintainingBrakeStateN& io_state, JointPtpNSample& out_sample) noexcept {
    if (!ValidateSplinePlanN(plan) || !io_state.active || !std::isfinite(io_state.u) || !std::isfinite(io_state.u_dot) ||
        !std::isfinite(io_state.u_ddot) || io_state.u < -1.0e-9 || io_state.u > plan.total_param_u + 1.0e-9 ||
        io_state.u_dot < -1.0e-9 || io_state.u_dot > plan.max_u_dot * 1.01 + 1.0e-9 ||
        std::fabs(io_state.u_ddot) > plan.max_u_ddot * 1.01 + 1.0e-9 ||
        (io_state.standstill_reached && (io_state.u_dot != 0.0 || io_state.u_ddot != 0.0))) return SampleStatus::INVALID_PLAN;
    const double dt = plan.dt_s;
    double j_eff = 0.0;
    if (!io_state.standstill_reached) {
        const double u_rem = std::max(0.0, plan.total_param_u - io_state.u);
        double a_next = std::max(-plan.max_u_ddot, io_state.u_ddot - plan.max_u_dddot * dt);
        if (u_rem <= kEps || io_state.u_dot * io_state.u_dot >= 1.92 * plan.max_u_ddot * u_rem) a_next = -plan.max_u_ddot;
        const double v_cand = io_state.u_dot + a_next * dt;
        if (v_cand <= 0.0) {
            const double t_stop = (-a_next > kEps) ? std::min(dt, io_state.u_dot / (-a_next)) : 0.0;
            io_state.u = std::min(plan.total_param_u, io_state.u + 0.5 * io_state.u_dot * t_stop);
            io_state.u_dot = 0.0; io_state.u_ddot = 0.0; io_state.standstill_reached = true;
        } else if (const double du = 0.5 * (io_state.u_dot + v_cand) * dt; io_state.u + du >= plan.total_param_u) {
            io_state.u = plan.total_param_u; io_state.u_dot = 0.0; io_state.u_ddot = 0.0; io_state.standstill_reached = true;
        } else {
            j_eff = (a_next - io_state.u_ddot) / dt; io_state.u += du; io_state.u_dot = v_cand; io_state.u_ddot = a_next;
        }
        ++io_state.brake_steps;
    }
    return SampleChainRuleValidated(plan, std::clamp(io_state.u, 0.0, plan.total_param_u), io_state.u_dot, io_state.u_ddot, j_eff, out_sample);
}
}  // namespace robotcore::trajectory
