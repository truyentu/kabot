#include "robotcore/rt/RtTrajectoryTrackerN.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::rt {
namespace {

constexpr uint64_t kMaxCycleNs = 1000000000ULL;
constexpr double kStartMatchTolRad = 1e-6, kTrackPosTolRad = 1e-4, kSettlePosTolRad = 1e-12;
constexpr double kMaxBaseOverrideRatePerS = 4.0;
constexpr double kInitPlanVelRatioMax = 0.995, kInitPlanAccRatioMax = 0.990;
constexpr double kShieldVelMargin = 0.999, kShieldAccMargin = 0.995;

bool IsFinite(double v) noexcept { return std::isfinite(v); }
double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

double Ulp(double v) noexcept {
    const double mag = std::abs(v);
    if (!std::isfinite(mag)) return std::numeric_limits<double>::infinity();
    return std::max(mag - std::nextafter(mag, 0.0), std::numeric_limits<double>::denorm_min());
}

bool HasPopulatedStandardDh6(const safety::SafetyConfig& sc) noexcept {
    bool any = false;
    for (const auto& d : sc.dh) {
        if (d.sign != 1.0 && d.sign != -1.0) return false;
        if (d.a_mm != 0.0 || d.alpha_rad != 0.0 || d.d_mm != 0.0 || d.theta_offset_rad != 0.0 || d.sign == -1.0) any = true;
    }
    return any;
}

bool ValidSafetyBoundsN(const safety::SafetyConfig& sc) noexcept {
    const int min_j = HasPopulatedStandardDh6(sc) ? safety::MAX_ROBOT_JOINTS : trajectory::PTPN_MIN_JOINTS;
    const int arm_dof = sc.num_joints - sc.num_external_axes;
    if (sc.num_joints < min_j || sc.num_joints > trajectory::PTPN_MAX_JOINTS ||
        sc.num_external_axes < 0 || sc.num_external_axes > safety::MAX_EXTERNAL_AXES ||
        (min_j == safety::MAX_ROBOT_JOINTS ? (arm_dof != safety::MAX_ROBOT_JOINTS) : (arm_dof < trajectory::PTPN_MIN_JOINTS || arm_dof > 7)) ||
        sc.cycle_ns == 0 || sc.cycle_ns > kMaxCycleNs || sc.stale_command_ns == 0 ||
        sc.stale_feedback_ns == 0 || static_cast<uint8_t>(sc.strictness) > 2u) return false;
    for (int i = 0; i < sc.num_joints; ++i) {
        if (!IsFinite(sc.q_min[i]) || !IsFinite(sc.q_max[i]) || sc.q_min[i] >= sc.q_max[i] ||
            !IsFinite(sc.qd_max[i]) || sc.qd_max[i] <= 0.0 ||
            !IsFinite(sc.qdd_max[i]) || sc.qdd_max[i] <= 0.0) return false;
    }
    for (int i = sc.num_joints; i < safety::MAX_JOINTS; ++i) {
        if (!IsFinite(sc.q_min[i]) || !IsFinite(sc.q_max[i]) || !IsFinite(sc.qd_max[i]) || !IsFinite(sc.qdd_max[i])) return false;
    }
    return true;
}

bool CheckStepCandidateN(const trajectory::JointPtpNPlan& plan, int32_t num_joints, double tau_base, double dt_s,
    double alpha_try, bool exact_step_time, uint64_t next_step_idx,
    const std::array<double, safety::MAX_JOINTS>& fb_q, const std::array<double, safety::MAX_JOINTS>& fb_qd,
    const std::array<double, safety::MAX_JOINTS>& q_min, const std::array<double, safety::MAX_JOINTS>& q_max,
    const std::array<double, safety::MAX_JOINTS>& qd_max, const std::array<double, safety::MAX_JOINTS>& qdd_max,
    double& out_tau, std::array<double, safety::MAX_JOINTS>& out_q, std::array<double, safety::MAX_JOINTS>& out_qd) noexcept {
    if (!IsFinite(alpha_try) || alpha_try < 0.0 || alpha_try > 1.0) return false;
    double tau_cand = exact_step_time
                          ? ((next_step_idx >= plan.num_steps) ? plan.total_duration : static_cast<double>(next_step_idx) * dt_s)
                          : (tau_base + alpha_try * dt_s);
    if (!IsFinite(tau_cand) || tau_cand < tau_base) return false;
    if (tau_cand >= plan.total_duration || (alpha_try > 0.0 && (plan.total_duration - tau_cand) <= 16.0 * Ulp(plan.total_duration))) {
        tau_cand = plan.total_duration;
    }
    trajectory::JointPtpNSample sp{};
    if (trajectory::SampleJointPtpN(plan, tau_cand, sp) != trajectory::SampleStatus::OK) return false;
    std::array<double, safety::MAX_JOINTS> cand_q{}, cand_qd{};
    for (int i = 0; i < num_joints; ++i) {
        if (!IsFinite(sp.q[i]) || sp.q[i] < q_min[i] || sp.q[i] > q_max[i]) return false;
        const double wanted_qd = (sp.q[i] - fb_q[i]) / dt_s;
        if (!IsFinite(wanted_qd) || std::fabs(wanted_qd) > kShieldVelMargin * qd_max[i] ||
            std::fabs(wanted_qd - fb_qd[i]) > kShieldAccMargin * qdd_max[i] * dt_s) return false;
        cand_q[i] = CleanZero(sp.q[i]); cand_qd[i] = CleanZero(wanted_qd);
    }
    out_tau = tau_cand; out_q = cand_q; out_qd = cand_qd;
    return true;
}

}  // namespace

TrackerStatus RtTrajectoryTrackerN::Init(const safety::SafetyConfig& sc, const trajectory::JointPtpNPlan& plan,
    const std::array<double, safety::MAX_JOINTS>& start_q_rad, double initial_override) noexcept {
    if (!IsFinite(initial_override) || initial_override < 0.0 || initial_override > 1.0) return TrackerStatus::INVALID_OVERRIDE;
    if (!ValidSafetyBoundsN(sc)) return TrackerStatus::INVALID_CONFIG;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1e-9;
    if (!IsFinite(dt_s) || dt_s <= 0.0) return TrackerStatus::INVALID_CONFIG;
    if (!plan.valid || plan.num_joints != sc.num_joints || plan.cycle_ns != sc.cycle_ns || plan.dt_s != dt_s) {
        return TrackerStatus::INVALID_PLAN;
    }
    trajectory::JointPtpNSample s0{}, s1{};
    if (trajectory::SampleJointPtpN(plan, 0.0, s0) != trajectory::SampleStatus::OK ||
        trajectory::SampleJointPtpN(plan, plan.total_duration, s1) != trajectory::SampleStatus::OK) return TrackerStatus::INVALID_PLAN;
    for (int i = 0; i < sc.num_joints; ++i) {
        const double r = plan.time_scale[i], pv = plan.axes[i].peak_velocity, pa = plan.axes[i].peak_acceleration;
        if (!IsFinite(r) || r < 0.0 || r > 1.0 || !IsFinite(pv) || pv < 0.0 || !IsFinite(pa) || pa < 0.0 ||
            s0.q[i] < sc.q_min[i] || s0.q[i] > sc.q_max[i] || s1.q[i] < sc.q_min[i] || s1.q[i] > sc.q_max[i]) return TrackerStatus::INVALID_PLAN;
        const double vp = pv * r, ap = pa * r * r;
        if (!IsFinite(vp) || !IsFinite(ap) || vp > kInitPlanVelRatioMax * sc.qd_max[i] + 1e-12 ||
            ap > kInitPlanAccRatioMax * sc.qdd_max[i] + 1e-12) return TrackerStatus::INVALID_PLAN;
    }
    for (int i = 0; i < safety::MAX_JOINTS; ++i) {
        if (!IsFinite(start_q_rad[i]) || (i >= sc.num_joints && start_q_rad[i] != 0.0) ||
            (i < sc.num_joints && (start_q_rad[i] < sc.q_min[i] || start_q_rad[i] > sc.q_max[i]))) return TrackerStatus::INVALID_FEEDBACK;
    }
    for (int i = 0; i < sc.num_joints; ++i) {
        if (std::fabs(start_q_rad[i] - s0.q[i]) > kStartMatchTolRad) return TrackerStatus::START_MISMATCH;
    }
    RtTrajectoryTrackerN cand{};
    cand.plan_ = plan;
    for (int i = 0; i < sc.num_joints; ++i) {
        cand.q_min_[i] = sc.q_min[i]; cand.q_max_[i] = sc.q_max[i];
        cand.qd_max_[i] = sc.qd_max[i]; cand.qdd_max_[i] = sc.qdd_max[i];
        cand.expected_q_[i] = CleanZero(start_q_rad[i]); cand.end_q_[i] = CleanZero(s1.q[i]);
    }
    cand.dt_s_ = dt_s; cand.alpha_ = CleanZero(initial_override); cand.cycle_ns_ = sc.cycle_ns;
    cand.num_joints_ = sc.num_joints; cand.initialized_ = true; cand.lockstep_nominal_ = (initial_override == 1.0);
    *this = cand;
    return TrackerStatus::OK;
}

TrackerStatus RtTrajectoryTrackerN::Step(const std::array<double, safety::MAX_JOINTS>& fb_q_rad,
    const std::array<double, safety::MAX_JOINTS>& fb_qd_rad_s, double target_override, TrackerStepOutputN& out) noexcept {
    if (!initialized_) return TrackerStatus::NOT_INITIALIZED;
    if (faulted_) return TrackerStatus::FAULTED;
    if (!IsFinite(target_override) || target_override < 0.0 || target_override > 1.0) {
        faulted_ = true; return TrackerStatus::INVALID_OVERRIDE;
    }
    for (int i = num_joints_; i < safety::MAX_JOINTS; ++i) {
        if (!IsFinite(fb_q_rad[i]) || !IsFinite(fb_qd_rad_s[i]) || fb_q_rad[i] != 0.0 || fb_qd_rad_s[i] != 0.0) {
            faulted_ = true; return TrackerStatus::INVALID_FEEDBACK;
        }
    }
    for (int i = 0; i < num_joints_; ++i) {
        if (!IsFinite(fb_q_rad[i]) || !IsFinite(fb_qd_rad_s[i]) || fb_q_rad[i] < q_min_[i] ||
            fb_q_rad[i] > q_max_[i] || std::fabs(fb_qd_rad_s[i]) > qd_max_[i] + 1e-6) {
            faulted_ = true; return TrackerStatus::INVALID_FEEDBACK;
        }
        const double qd_tol = std::max(1e-3, 0.25 * qdd_max_[i] * dt_s_);
        if (std::fabs(fb_q_rad[i] - expected_q_[i]) > kTrackPosTolRad || std::fabs(fb_qd_rad_s[i] - expected_qd_[i]) > qd_tol) {
            faulted_ = true; return TrackerStatus::FEEDBACK_DIVERGED;
        }
    }
    if (target_override != 1.0) lockstep_nominal_ = false;

    if (plan_.total_duration == 0.0 || tau_s_ >= plan_.total_duration) {
        bool can_settle = true;
        for (int i = 0; i < num_joints_; ++i) {
            const double w = (end_q_[i] - fb_q_rad[i]) / dt_s_;
            if (!IsFinite(w) || std::fabs(w) > kShieldVelMargin * qd_max_[i] ||
                std::fabs(w - fb_qd_rad_s[i]) > kShieldAccMargin * qdd_max_[i] * dt_s_) {
                faulted_ = true; return TrackerStatus::NUMERICAL_FAULT;
            }
            if (std::fabs(end_q_[i] - fb_q_rad[i]) > kSettlePosTolRad) can_settle = false;
        }
        TrackerStepOutputN res{};
        res.target_q = end_q_;
        for (int i = 0; i < num_joints_; ++i) res.target_qd[i] = can_settle ? 0.0 : CleanZero((end_q_[i] - fb_q_rad[i]) / dt_s_);
        res.virtual_time_s = plan_.total_duration; res.num_joints = num_joints_; res.finished = can_settle; res.valid = true;
        tau_s_ = plan_.total_duration; alpha_ = 0.0; expected_q_ = res.target_q; expected_qd_ = res.target_qd; finished_ = can_settle;
        out = res; return TrackerStatus::OK;
    }

    if (target_override == 0.0) {
        bool can_hold = true;
        for (int i = 0; i < num_joints_; ++i) {
            if (std::fabs(fb_qd_rad_s[i]) > 0.90 * qdd_max_[i] * dt_s_) { can_hold = false; break; }
        }
        if (can_hold) {
            TrackerStepOutputN res{};
            for (int i = 0; i < num_joints_; ++i) res.target_q[i] = CleanZero(fb_q_rad[i]);
            res.virtual_time_s = tau_s_; res.num_joints = num_joints_; res.valid = true;
            alpha_ = 0.0; expected_q_ = res.target_q; expected_qd_.fill(0.0);
            out = res; return TrackerStatus::OK;
        }
    }

    trajectory::JointPtpNSample sp_cur{};
    if (trajectory::SampleJointPtpN(plan_, tau_s_, sp_cur) != trajectory::SampleStatus::OK) {
        faulted_ = true; return TrackerStatus::NUMERICAL_FAULT;
    }
    double alpha_cand = alpha_;
    if (target_override != alpha_) {
        double max_dalpha = kMaxBaseOverrideRatePerS * dt_s_;
        const double alpha_ref = std::max(alpha_, target_override);
        for (int i = 0; i < num_joints_; ++i) {
            const double v_path = std::fabs(sp_cur.qd[i]), a_path = std::fabs(sp_cur.qdd[i]);
            const double a_avail = std::max(0.004 * qdd_max_[i], 0.985 * qdd_max_[i] - a_path * alpha_ref * alpha_ref);
            if (v_path > 1e-9) max_dalpha = std::min(max_dalpha, (a_avail * dt_s_) / v_path);
        }
        alpha_cand = std::clamp(alpha_ + std::clamp(target_override - alpha_, -max_dalpha, max_dalpha), 0.0, 1.0);
    }

    const bool use_lockstep = (lockstep_nominal_ && alpha_cand == 1.0);
    const uint64_t next_idx = nominal_step_idx_ + 1ULL;
    double chosen_tau = tau_s_, chosen_alpha = alpha_cand;
    std::array<double, safety::MAX_JOINTS> chosen_q{}, chosen_qd{};
    if (!CheckStepCandidateN(plan_, num_joints_, tau_s_, dt_s_, alpha_cand, use_lockstep, next_idx,
                             fb_q_rad, fb_qd_rad_s, q_min_, q_max_, qd_max_, qdd_max_, chosen_tau, chosen_q, chosen_qd)) {
        lockstep_nominal_ = false;
        double safe_alpha = -1.0;
        const double anchors[4] = {alpha_, std::clamp(alpha_ * 0.98, 0.0, 1.0), std::clamp(alpha_ * 1.02, 0.0, 1.0), 0.0};
        for (double anc : anchors) {
            if (CheckStepCandidateN(plan_, num_joints_, tau_s_, dt_s_, anc, false, 0ULL, fb_q_rad, fb_qd_rad_s,
                                    q_min_, q_max_, qd_max_, qdd_max_, chosen_tau, chosen_q, chosen_qd)) {
                safe_alpha = anc; break;
            }
        }
        if (safe_alpha < 0.0) { faulted_ = true; return TrackerStatus::NUMERICAL_FAULT; }
        double bad_alpha = alpha_cand; chosen_alpha = safe_alpha;
        for (int iter = 0; iter < 12; ++iter) {
            const double mid = 0.5 * (chosen_alpha + bad_alpha);
            double mid_tau = tau_s_;
            std::array<double, safety::MAX_JOINTS> mq{}, mqd{};
            if (CheckStepCandidateN(plan_, num_joints_, tau_s_, dt_s_, mid, false, 0ULL, fb_q_rad, fb_qd_rad_s,
                                    q_min_, q_max_, qd_max_, qdd_max_, mid_tau, mq, mqd)) {
                chosen_alpha = mid; chosen_tau = mid_tau; chosen_q = mq; chosen_qd = mqd;
            } else {
                bad_alpha = mid;
            }
        }
    } else if (use_lockstep) {
        nominal_step_idx_ = next_idx;
    }

    const double clean_alpha = CleanZero(chosen_alpha);
    TrackerStepOutputN res{chosen_q, chosen_qd, chosen_tau, clean_alpha, num_joints_, false, true, {}};
    tau_s_ = chosen_tau; alpha_ = clean_alpha; expected_q_ = chosen_q; expected_qd_ = chosen_qd;
    out = res; return TrackerStatus::OK;
}

TrackerStatus BuildTrackedCommandN(const TrackerStepOutputN& step, uint32_t seq, uint64_t ts_ns, RtCommandV1& out_cmd) noexcept {
    if (!step.valid) return TrackerStatus::NOT_INITIALIZED;
    if (step.num_joints < trajectory::PTPN_MIN_JOINTS || step.num_joints > trajectory::PTPN_MAX_JOINTS) return TrackerStatus::INVALID_CONFIG;
    for (int i = 0; i < safety::MAX_JOINTS; ++i) {
        if (!IsFinite(step.target_q[i]) || !IsFinite(step.target_qd[i]) ||
            (i >= step.num_joints && (step.target_q[i] != 0.0 || step.target_qd[i] != 0.0))) return TrackerStatus::NUMERICAL_FAULT;
    }
    RtCommandV1 cmd{};
    cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
    cmd.seq = seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = ts_ns; cmd.override_pct = 1.0f;
    for (int i = 0; i < step.num_joints; ++i) { cmd.q[i] = CleanZero(step.target_q[i]); cmd.qd[i] = CleanZero(step.target_qd[i]); }
    out_cmd = cmd; return TrackerStatus::OK;
}

}  // namespace robotcore::rt
