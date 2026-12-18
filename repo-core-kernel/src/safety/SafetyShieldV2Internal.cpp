#include "safety/SafetyShieldV2Internal.hpp"
#include <cmath>
#include <cstring>
#include <limits>

namespace robotcore::safety {

const char* ToString(SafetyV2Reason reason) noexcept {
    static constexpr const char* kNames[] = {
        "NONE", "INVALID_V2_POLICY", "MISSING_DYNAMIC_LIMITS", "INVALID_DYNAMIC_LIMITS",
        "MISSING_WORKSPACE_ZONES", "INVALID_WORKSPACE_ZONES", "MISSING_CURRENT_QDD",
        "INVALID_CURRENT_QDD", "JERK_LIMIT", "BRAKING_ENVELOPE",
        "CARTESIAN_ZONE", "AXIS_ZONE", "ZONE_EVAL_ERROR", "NUMERICAL_OVERFLOW"
    };
    const auto idx = static_cast<std::size_t>(reason);
    return (idx < sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "UNKNOWN";
}

namespace detail {
namespace {

constexpr uint8_t kFailUpper = 0x01u;
constexpr uint8_t kFailLower = 0x02u;
constexpr uint8_t kFailJerk = 0x04u;
constexpr uint8_t kFailOmega = 0x08u;
constexpr uint8_t kFailOverflow = 0x80u;

bool Fin(double v) noexcept { return std::isfinite(v); }
double MinD(double a, double b) noexcept { return (a < b) ? a : b; }
double MaxD(double a, double b) noexcept { return (a > b) ? a : b; }
double ClampD(double v, double lo, double hi) noexcept { return (v < lo) ? lo : ((v > hi) ? hi : v); }

double Ulp(double v) noexcept {
    const double m = std::abs(v);
    return MaxD(m - std::nextafter(m, 0.0), std::numeric_limits<double>::denorm_min());
}

bool ReconstructedVelocityValid(double prev, double pos, double vel, double app, double dt, double cfg_scale) noexcept {
    const double err = std::abs(app - vel);
    const double budget = 8.0 * ((Ulp(prev) + Ulp(pos) + Ulp(vel * dt)) / dt + Ulp(vel));
    const double scale = MaxD(cfg_scale, MaxD(std::abs(vel), std::abs(app)));
    constexpr double kRelBudget = 0x1p-26;
    return Fin(err) && Fin(budget) && err <= budget && err <= kRelBudget * scale;
}

template <std::size_t N>
bool AllZero(const uint8_t (&a)[N]) noexcept {
    uint8_t acc = 0u;
    for (std::size_t i = 0; i < N; ++i) acc |= a[i];
    return acc == 0u;
}

bool EvalOmega(double q0, double v0, double dt, double q_min, double q_max, double a_max, double j_max,
               double margin_scale, double v, JerkStoppingEnvelopePod& env, double& u_excess, double& l_deficit) noexcept {
    const double q1 = q0 + v * dt;
    const double a1 = (v - v0) / dt;
    if (!Fin(q1) || !Fin(a1) || !ComputeJerkLimitedStoppingEnvelope(v, a1, a_max, j_max, margin_scale, env)) {
        return false;
    }
    const double u_reach = q1 + env.max_delta_q;
    const double l_reach = q1 + env.min_delta_q;
    if (!Fin(u_reach) || !Fin(l_reach)) return false;
    u_excess = u_reach - q_max;
    l_deficit = q_min - l_reach;
    return Fin(u_excess) && Fin(l_deficit);
}

// Safeguarded Illinois / secant-bisection for strictly increasing f(v):
// upper=true:  f(v) = U(v) - q_max, f(a) <= 0 < f(b), returns safe endpoint a (f(a) <= 0).
// upper=false: f(v) = L(v) - q_min, f(a) < 0 <= f(b), returns safe endpoint b (f(b) >= 0).
bool SolveOmegaRoot(bool upper, double q0, double v0, double dt, double q_min, double q_max, double a_max, double j_max,
                    double margin_scale, double a_in, double fa_in, double b_in, double fb_in,
                    double& out_v, JerkStoppingEnvelopePod& out_env, double& out_u, double& out_l,
                    uint8_t& out_iters) noexcept {
    double a = a_in, b = b_in, fa = fa_in, fb = fb_in, wfa = fa_in, wfb = fb_in;
    int last_side = 0;
    bool force_bisect = false;
    out_iters = 0u;
    for (uint8_t iter = 0u; iter < 64u; ++iter) {
        if (b <= std::nextafter(a, b)) break;
        const double width = b - a;
        const double tol = 1.0e-13 * MaxD(1.0, MaxD(std::abs(a), std::abs(b)));
        if (width <= tol && std::abs(upper ? fa : fb) <= 1.0e-12) break;
        const double mid = a + 0.5 * width;
        double x = mid;
        const double denom = wfb - wfa;
        if (!force_bisect && Fin(denom) && denom > 0.0) {
            const double sec = a - wfa * (width / denom);
            const double pad = 0.02 * width;
            if (Fin(sec) && sec > a + pad && sec < b - pad) x = sec;
        }
        if (!(x > a && x < b)) x = mid;
        if (!(x > a && x < b)) break;
        JerkStoppingEnvelopePod env_x{};
        double u_x = 0.0, l_x = 0.0;
        if (!EvalOmega(q0, v0, dt, q_min, q_max, a_max, j_max, margin_scale, x, env_x, u_x, l_x)) return false;
        out_iters = static_cast<uint8_t>(iter + 1u);
        const double fx = upper ? u_x : -l_x;
        const bool update_a = upper ? (fx <= 0.0) : (fx < 0.0);
        if (update_a) {
            a = x; fa = fx; wfa = fx;
            if (upper) { out_env = env_x; out_u = u_x; out_l = l_x; }
            if (last_side == 1) wfb *= 0.5;
            last_side = 1;
        } else {
            b = x; fb = fx; wfb = fx;
            if (!upper) { out_env = env_x; out_u = u_x; out_l = l_x; }
            if (last_side == -1) wfa *= 0.5;
            last_side = -1;
        }
        if (fx == 0.0) break;
        force_bisect = ((b - a) > 0.5 * width);
    }
    out_v = upper ? a : b;
    return true;
}

}  // namespace

SafetyShieldV2Header LoadV2Header(const uint8_t* storage) noexcept {
    SafetyShieldV2Header hdr{};
    std::memcpy(&hdr, storage + kV2HeaderOffset, sizeof(hdr));
    return hdr;
}

bool IsValidV2Policy(const SafetyV2PolicyPod& p) noexcept {
    return p.enforce_jerk <= 1u && p.enforce_braking_envelope <= 1u &&
           p.enforce_workspace_zones <= 1u && AllZero(p.reserved);
}

bool IsValidV2Header(const SafetyShieldV2Header& h) noexcept {
    return IsValidV2Policy(h.policy) && h.has_dynamic_limits <= 1u &&
           h.has_workspace_zones <= 1u && AllZero(h.reserved);
}

bool HasAnyV2Enforced(const SafetyV2PolicyPod& p) noexcept {
    return p.enforce_jerk != 0u || p.enforce_braking_envelope != 0u || p.enforce_workspace_zones != 0u;
}

bool StoreDynamicLimits(const SafetyConfig& cfg, const SafetyDynamicLimitsPod& limits, uint8_t* storage) noexcept {
    SafetyShieldV2Header hdr = LoadV2Header(storage);
    std::memcpy(storage + kV2DynLimitsOffset, &limits, sizeof(limits));
    hdr.has_dynamic_limits = 1u;
    std::memcpy(storage + kV2HeaderOffset, &hdr, sizeof(hdr));
    return IsValidSafetyDynamicLimits(cfg, limits);
}

bool StoreWorkspaceZones(const SafetyConfig& cfg, const SafetyKinematicsModelPod& model,
                         const WorkspaceZoneSetPod& zones, uint8_t* storage) noexcept {
    SafetyShieldV2Header hdr = LoadV2Header(storage);
    std::memcpy(storage + kV2ZonesOffset, &zones, sizeof(zones));
    hdr.has_workspace_zones = 1u;
    std::memcpy(storage + kV2HeaderOffset, &hdr, sizeof(hdr));
    if (model.enabled == 0u) return IsValidWorkspaceZoneSet(cfg, zones);
    if (model.enabled == 1u) return IsValidWorkspaceZoneSet(cfg, model.chain11, zones);
    return false;
}

bool StoreV2Policy(const SafetyV2PolicyPod& policy, uint8_t* storage) noexcept {
    SafetyShieldV2Header hdr = LoadV2Header(storage);
    hdr.policy = policy;
    std::memcpy(storage + kV2HeaderOffset, &hdr, sizeof(hdr));
    return IsValidV2Policy(policy);
}

bool ValidateV2ConfigAndLoadDyn(const SafetyConfig& cfg, const SafetyKinematicsModelPod& model,
                                const uint8_t* storage, const SafetyShieldV2Header& hdr,
                                SafetyDynamicLimitsPod& out_dyn, SafetyV2Reason& out_reason) noexcept {
    if (!IsValidV2Header(hdr)) { out_reason = SafetyV2Reason::INVALID_V2_POLICY; return false; }
    if (hdr.policy.enforce_jerk != 0u || hdr.policy.enforce_braking_envelope != 0u) {
        if (hdr.has_dynamic_limits == 0u) { out_reason = SafetyV2Reason::MISSING_DYNAMIC_LIMITS; return false; }
        std::memcpy(&out_dyn, storage + kV2DynLimitsOffset, sizeof(out_dyn));
        if (!IsValidSafetyDynamicLimits(cfg, out_dyn)) { out_reason = SafetyV2Reason::INVALID_DYNAMIC_LIMITS; return false; }
    }
    if (hdr.policy.enforce_workspace_zones != 0u) {
        if (hdr.has_workspace_zones == 0u) { out_reason = SafetyV2Reason::MISSING_WORKSPACE_ZONES; return false; }
        WorkspaceZoneSetPod zones{};
        std::memcpy(&zones, storage + kV2ZonesOffset, sizeof(zones));
        const bool ok = (model.enabled == 0u) ? IsValidWorkspaceZoneSet(cfg, zones)
                                              : IsValidWorkspaceZoneSet(cfg, model.chain11, zones);
        if (!ok) { out_reason = SafetyV2Reason::INVALID_WORKSPACE_ZONES; return false; }
    }
    return true;
}

bool ValidateV2InputFields(const SafetyConfig& cfg, const SafetyInputV2& in,
                           SafetyV2Reason& out_reason) noexcept {
    if (in.has_current_qdd > 1u || !AllZero(in.reserved)) {
        out_reason = SafetyV2Reason::INVALID_CURRENT_QDD;
        return false;
    }
    for (int i = 0; i < MAX_JOINTS; ++i) {
        const double a = in.current_qdd[static_cast<std::size_t>(i)];
        if (!Fin(a) || (i >= cfg.num_joints && a != 0.0)) {
            out_reason = SafetyV2Reason::INVALID_CURRENT_QDD;
            return false;
        }
    }
    return true;
}

V2JointStatus FinalizeV2JointStep(
    int joint_idx, const SafetyConfig& cfg, const SafetyDynamicLimitsPod& dyn, const SafetyV2PolicyPod& policy,
    double dt, double q0, double v0, double a0, double wanted, double& low, double& high,
    Verdict& verdict, ViolationCode& primary_violation, SafetyV2DiagnosticsPod& diag,
    double& out_q, double& out_qd, double& out_qdd, bool& out_has_omega_margin, double& out_omega_margin) noexcept {
    const auto u = static_cast<std::size_t>(joint_idx);
    const double q_min = cfg.q_min[u], q_max = cfg.q_max[u], a_max = cfg.qdd_max[u], j_max = dyn.j_max[u];
    const double m_scale = dyn.braking_margin_scale;
    const uint16_t jbit = static_cast<uint16_t>(1u << static_cast<unsigned>(joint_idx));
    out_has_omega_margin = false;
    out_omega_margin = 0.0;

    const auto mark_viol = [&](ViolationCode code, SafetyV2Reason reason) noexcept {
        if (primary_violation == ViolationCode::NONE) primary_violation = code;
        verdict = Verdict::CLAMP;
        if (diag.reason == SafetyV2Reason::NONE && reason != SafetyV2Reason::NONE) {
            diag.reason = reason;
            diag.worst_joint_index = static_cast<int8_t>(joint_idx);
        }
    };

    if (policy.enforce_jerk != 0u) {
        diag.v2_checks_executed |= kV2CheckJerkBit;
        const double dj = j_max * dt, a_lo = a0 - dj, a_hi = a0 + dj;
        const double j_low = v0 + a_lo * dt, j_high = v0 + a_hi * dt;
        if (!Fin(dj) || !Fin(a_lo) || !Fin(a_hi) || !Fin(j_low) || !Fin(j_high)) {
            diag.worst_joint_index = static_cast<int8_t>(joint_idx);
            return V2JointStatus::REJECT_OVERFLOW;
        }
        if (wanted < j_low || wanted > j_high) {
            mark_viol(ViolationCode::JOINT_ACC_LIMIT, SafetyV2Reason::JERK_LIMIT);
            diag.jerk_violated_mask |= jbit;
        }
        low = MaxD(low, j_low);
        high = MinD(high, j_high);
        if (low > high) {
            diag.jerk_violated_mask |= jbit;
            diag.worst_joint_index = static_cast<int8_t>(joint_idx);
            return V2JointStatus::REJECT_JERK;
        }
    }

    double velocity = ClampD(wanted, low, high);
    bool have_cached = false;
    double cached_v = 0.0, cached_a = 0.0;
    JerkStoppingEnvelopePod cached_env{};

    if (policy.enforce_braking_envelope != 0u) {
        diag.v2_checks_executed |= kV2CheckOmegaBit;
        double u_ex = 0.0, l_def = 0.0;
        JerkStoppingEnvelopePod env_c{};
        if (!EvalOmega(q0, v0, dt, q_min, q_max, a_max, j_max, m_scale, velocity, env_c, u_ex, l_def)) {
            diag.worst_joint_index = static_cast<int8_t>(joint_idx);
            return V2JointStatus::REJECT_OVERFLOW;
        }
        if (u_ex <= 0.0 && l_def <= 0.0) {
            have_cached = true; cached_v = velocity; cached_a = (velocity - v0) / dt; cached_env = env_c;
        } else {
            mark_viol(ViolationCode::JOINT_ACC_LIMIT, SafetyV2Reason::BRAKING_ENVELOPE);
            diag.omega_violated_mask |= jbit;
            const bool is_upper = (u_ex > 0.0);
            if (is_upper && l_def > 0.0) {
                diag.worst_joint_index = static_cast<int8_t>(joint_idx);
                diag.worst_stopping_margin = -MaxD(u_ex, l_def);
                return V2JointStatus::REJECT_OMEGA;
            }
            const double bound_v = is_upper ? low : high;
            double u_b = 0.0, l_b = 0.0;
            JerkStoppingEnvelopePod env_b{};
            if (!EvalOmega(q0, v0, dt, q_min, q_max, a_max, j_max, m_scale, bound_v, env_b, u_b, l_b)) {
                diag.worst_joint_index = static_cast<int8_t>(joint_idx);
                return V2JointStatus::REJECT_OVERFLOW;
            }
            const double bound_viol = is_upper ? u_b : l_b;
            if (bound_viol > 0.0) {
                diag.worst_joint_index = static_cast<int8_t>(joint_idx);
                diag.worst_stopping_margin = -bound_viol;
                return V2JointStatus::REJECT_OMEGA;
            }
            if (cfg.strictness == Strictness::HARD_REJECT) {
                out_has_omega_margin = true; out_omega_margin = -(is_upper ? u_ex : l_def);
                out_q = q0; out_qd = velocity; out_qdd = (velocity - v0) / dt;
                return V2JointStatus::OK;
            }
            uint8_t iters = 0u;
            double v_star = bound_v, u_star = u_b, l_star = l_b;
            JerkStoppingEnvelopePod env_star = env_b;
            if (bound_viol < 0.0) {
                const double a0_b = is_upper ? low : velocity, b0_b = is_upper ? velocity : high;
                const double fa0 = is_upper ? u_b : -l_def, fb0 = is_upper ? u_ex : -l_b;
                if (!SolveOmegaRoot(is_upper, q0, v0, dt, q_min, q_max, a_max, j_max, m_scale,
                                    a0_b, fa0, b0_b, fb0, v_star, env_star, u_star, l_star, iters)) {
                    diag.worst_joint_index = static_cast<int8_t>(joint_idx);
                    return V2JointStatus::REJECT_OVERFLOW;
                }
            }
            if (iters > diag.omega_root_iterations) diag.omega_root_iterations = iters;
            const double other_viol = is_upper ? l_star : u_star;
            if (other_viol > 0.0) {
                diag.worst_joint_index = static_cast<int8_t>(joint_idx);
                diag.worst_stopping_margin = -other_viol;
                return V2JointStatus::REJECT_OMEGA;
            }
            if (is_upper) high = v_star; else low = v_star;
            velocity = v_star;
            have_cached = true; cached_v = velocity; cached_a = (velocity - v0) / dt; cached_env = env_star;
        }
    }

    // Mandatory final ULP post-check on exact (clamped_q, clamped_qd, clamped_qdd).
    const auto eval_final = [&](double v_cmd, double& q_c, double& qd_c, double& qdd_c,
                                double& om_margin, uint8_t& flags) noexcept -> bool {
        flags = 0u; om_margin = 0.0;
        const double q_raw = q0 + v_cmd * dt;
        if (!Fin(q_raw)) { flags = kFailOverflow; return false; }
        q_c = ClampD(q_raw, q_min, q_max);
        const double app_qd = (q_c - q0) / dt;
        if (!Fin(app_qd) || !ReconstructedVelocityValid(q0, q_c, v_cmd, app_qd, dt, cfg.qd_max[u])) {
            flags = kFailOverflow; return false;
        }
        qd_c = ClampD(app_qd, low, high);
        qdd_c = (qd_c - v0) / dt;
        if (!Fin(qd_c) || !Fin(qdd_c)) { flags = kFailOverflow; return false; }
        if (cfg.check_velocity) {
            if (qd_c > cfg.qd_max[u]) flags |= kFailUpper;
            if (qd_c < -cfg.qd_max[u]) flags |= kFailLower;
        }
        if (cfg.check_acceleration) {
            if (qdd_c > a_max) flags |= kFailUpper;
            if (qdd_c < -a_max) flags |= kFailLower;
        }
        if (policy.enforce_jerk != 0u) {
            const double j_act = (qdd_c - a0) / dt;
            if (!Fin(j_act)) { flags = kFailOverflow; return false; }
            if (j_act > j_max) flags |= static_cast<uint8_t>(kFailUpper | kFailJerk);
            if (j_act < -j_max) flags |= static_cast<uint8_t>(kFailLower | kFailJerk);
        }
        if (policy.enforce_braking_envelope != 0u) {
            JerkStoppingEnvelopePod env_act{};
            if (have_cached && qd_c == cached_v && qdd_c == cached_a) {
                env_act = cached_env;
            } else if (!ComputeJerkLimitedStoppingEnvelope(qd_c, qdd_c, a_max, j_max, m_scale, env_act)) {
                flags = kFailOverflow; return false;
            }
            const double u_reach = q_c + env_act.max_delta_q, l_reach = q_c + env_act.min_delta_q;
            if (!Fin(u_reach) || !Fin(l_reach)) { flags = kFailOverflow; return false; }
            om_margin = MinD(q_max - u_reach, l_reach - q_min);
            if (u_reach > q_max) flags |= static_cast<uint8_t>(kFailUpper | kFailOmega);
            if (l_reach < q_min) flags |= static_cast<uint8_t>(kFailLower | kFailOmega);
        }
        return flags == 0u;
    };

    double q_f = 0.0, qd_f = 0.0, qdd_f = 0.0, om_f = 0.0;
    uint8_t fail = 0u;
    if (eval_final(velocity, q_f, qd_f, qdd_f, om_f, fail)) {
        out_q = q_f; out_qd = qd_f; out_qdd = qdd_f;
        out_has_omega_margin = (policy.enforce_braking_envelope != 0u);
        out_omega_margin = om_f;
        return V2JointStatus::OK;
    }
    if ((fail & kFailOverflow) != 0u) {
        diag.worst_joint_index = static_cast<int8_t>(joint_idx);
        return V2JointStatus::REJECT_OVERFLOW;
    }
    const SafetyV2Reason fail_reason = ((fail & kFailJerk) != 0u) ? SafetyV2Reason::JERK_LIMIT
        : (((fail & kFailOmega) != 0u) ? SafetyV2Reason::BRAKING_ENVELOPE : SafetyV2Reason::NONE);
    const V2JointStatus fail_status = ((fail & kFailJerk) != 0u) ? V2JointStatus::REJECT_JERK
        : (((fail & kFailOmega) != 0u) ? V2JointStatus::REJECT_OMEGA : V2JointStatus::REJECT_ACC);
    mark_viol(ViolationCode::JOINT_ACC_LIMIT, fail_reason);
    if ((fail & kFailJerk) != 0u) diag.jerk_violated_mask |= jbit;
    if ((fail & kFailOmega) != 0u) diag.omega_violated_mask |= jbit;
    if (cfg.strictness == Strictness::HARD_REJECT) {
        out_has_omega_margin = (policy.enforce_braking_envelope != 0u);
        out_omega_margin = om_f; out_q = q_f; out_qd = qd_f; out_qdd = qdd_f;
        return V2JointStatus::OK;
    }
    if ((fail & kFailUpper) != 0u && (fail & kFailLower) != 0u) {
        diag.worst_joint_index = static_cast<int8_t>(joint_idx);
        if ((fail & kFailOmega) != 0u) diag.worst_stopping_margin = om_f;
        return fail_status;
    }
    const bool move_down = (fail & kFailUpper) != 0u;
    double dv = MaxD(MaxD(Ulp(velocity), Ulp(v0)), MaxD(Ulp(q0), Ulp(q_f)) / dt);
    if (cfg.check_acceleration) dv = MaxD(dv, MaxD(Ulp(qdd_f), Ulp(a_max)) * dt);
    if (policy.enforce_jerk != 0u) dv = MaxD(dv, MaxD(MaxD(Ulp(qdd_f), Ulp(a0)) * dt, Ulp(j_max) * dt * dt));
    if (Fin(dv) && dv > 0.0) {
        static constexpr double kSteps[6] = {1.0, 2.0, 4.0, 8.0, 16.0, 32.0};
        for (double mult : kSteps) {
            const double v_try = ClampD(move_down ? (velocity - mult * dv) : (velocity + mult * dv), low, high);
            double q_k = 0.0, qd_k = 0.0, qdd_k = 0.0, om_k = 0.0;
            uint8_t f_k = 0u;
            if (eval_final(v_try, q_k, qd_k, qdd_k, om_k, f_k)) {
                out_q = q_k; out_qd = qd_k; out_qdd = qdd_k;
                out_has_omega_margin = (policy.enforce_braking_envelope != 0u);
                out_omega_margin = om_k;
                return V2JointStatus::OK;
            }
        }
    }
    diag.worst_joint_index = static_cast<int8_t>(joint_idx);
    if ((fail & kFailOmega) != 0u) diag.worst_stopping_margin = om_f;
    return fail_status;
}

bool EvaluateV2WorkspaceZones(
    const SafetyConfig& cfg, const SafetyKinematicsModelPod& model, const uint8_t* storage,
    const std::array<double, MAX_JOINTS>& clamped_q,
    ViolationCode& out_violation, SafetyV2DiagnosticsPod& diag) noexcept {
    diag.v2_checks_executed |= kV2CheckZonesBit;
    WorkspaceZoneSetPod zones{};
    std::memcpy(&zones, storage + kV2ZonesOffset, sizeof(zones));
    const WorkspaceZoneReportPod rep = (model.enabled == 0u)
        ? EvaluateWorkspaceZones(cfg, zones, clamped_q)
        : EvaluateWorkspaceZones(cfg, model.chain11, zones, clamped_q);
    diag.active_zones_checked = rep.active_zones_checked;
    diag.zone_signed_margin = Fin(rep.signed_margin_mm_or_rad) ? rep.signed_margin_mm_or_rad : 0.0;
    diag.violated_zone_id = rep.violated_zone_id;
    diag.zone_point_kind = static_cast<uint8_t>(rep.point_kind);
    if (rep.verdict == ZoneVerdict::CLEAR) return true;
    diag.worst_joint_index = rep.violated_axis_index;
    switch (rep.verdict) {
        case ZoneVerdict::CARTESIAN_ZONE_VIOLATION:
            out_violation = ViolationCode::CARTESIAN_LIMIT;
            diag.reason = SafetyV2Reason::CARTESIAN_ZONE;
            return false;
        case ZoneVerdict::AXIS_ZONE_VIOLATION:
            out_violation = ViolationCode::JOINT_POS_LIMIT;
            diag.reason = SafetyV2Reason::AXIS_ZONE;
            return false;
        case ZoneVerdict::INVALID_CONFIG:
            out_violation = ViolationCode::INVALID_CONFIG;
            diag.reason = SafetyV2Reason::INVALID_WORKSPACE_ZONES;
            return false;
        default:
            out_violation = ViolationCode::INVALID_INPUT;
            diag.reason = SafetyV2Reason::ZONE_EVAL_ERROR;
            return false;
    }
}

}  // namespace detail
}  // namespace robotcore::safety
