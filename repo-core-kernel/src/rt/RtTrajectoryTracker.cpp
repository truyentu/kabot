#include "robotcore/rt/RtTrajectoryTracker.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::rt {
namespace {

constexpr uint64_t kMaxCycleNs = 1000000000ULL;
constexpr double kStartMatchTolRad = 1e-6;
constexpr double kTrackPosTolRad = 1e-4;
constexpr double kSettlePosTolRad = 1e-12;
constexpr double kMaxBaseOverrideRatePerS = 4.0;
constexpr double kInitPlanVelRatioMax = 0.995;
constexpr double kInitPlanAccRatioMax = 0.990;
constexpr double kShieldVelMargin = 0.999;
constexpr double kShieldAccMargin = 0.995;

bool IsFinite(double v) noexcept { return std::isfinite(v); }

double Ulp(double v) noexcept {
    const double mag = std::abs(v);
    if (!std::isfinite(mag)) return std::numeric_limits<double>::infinity();
    return std::max(mag - std::nextafter(mag, 0.0), std::numeric_limits<double>::denorm_min());
}

bool ValidSafetyBounds(const safety::SafetyConfig& sc) noexcept {
    if (sc.num_joints != trajectory::PTP6_NUM_JOINTS || sc.cycle_ns == 0 || sc.cycle_ns > kMaxCycleNs ||
        sc.stale_command_ns == 0 || sc.stale_feedback_ns == 0 || static_cast<uint8_t>(sc.strictness) > 2u) {
        return false;
    }
    for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(sc.q_min[i]) || !IsFinite(sc.q_max[i]) || sc.q_min[i] >= sc.q_max[i] ||
            !IsFinite(sc.qd_max[i]) || sc.qd_max[i] <= 0.0 ||
            !IsFinite(sc.qdd_max[i]) || sc.qdd_max[i] <= 0.0) return false;
    }
    return true;
}

bool CheckStepCandidate(
    const trajectory::JointPtp6Plan& plan, double tau_base, double dt_s, double alpha_try,
    bool exact_step_time, uint64_t next_step_idx,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& fb_q,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& fb_qd,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& q_min,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& q_max,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& qd_max,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& qdd_max,
    double& out_tau, std::array<double, trajectory::PTP6_NUM_JOINTS>& out_q,
    std::array<double, trajectory::PTP6_NUM_JOINTS>& out_qd) noexcept {
    if (!IsFinite(alpha_try) || alpha_try < 0.0 || alpha_try > 1.0) return false;
    double tau_cand = exact_step_time
                          ? ((next_step_idx >= plan.num_steps) ? plan.total_duration
                                                               : static_cast<double>(next_step_idx) * dt_s)
                          : (tau_base + alpha_try * dt_s);
    if (!IsFinite(tau_cand) || tau_cand < tau_base) return false;
    if (tau_cand >= plan.total_duration ||
        (alpha_try > 0.0 && (plan.total_duration - tau_cand) <= 16.0 * Ulp(plan.total_duration))) {
        tau_cand = plan.total_duration;
    }
    trajectory::JointPtp6Sample sp{};
    if (trajectory::SampleJointPtp6(plan, tau_cand, sp) != trajectory::SampleStatus::OK) return false;
    std::array<double, trajectory::PTP6_NUM_JOINTS> cand_qd{};
    for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(sp.q[i]) || sp.q[i] < q_min[i] || sp.q[i] > q_max[i]) return false;
        const double wanted_qd = (sp.q[i] - fb_q[i]) / dt_s;
        if (!IsFinite(wanted_qd) || std::fabs(wanted_qd) > kShieldVelMargin * qd_max[i] ||
            std::fabs(wanted_qd - fb_qd[i]) > kShieldAccMargin * qdd_max[i] * dt_s) return false;
        cand_qd[i] = wanted_qd;
    }
    out_tau = tau_cand; out_q = sp.q; out_qd = cand_qd;
    return true;
}

}  // namespace

TrackerStatus RtTrajectoryTracker::Init(
    const safety::SafetyConfig& safety_cfg, const trajectory::JointPtp6Plan& plan,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& start_q_rad,
    double initial_override) noexcept {
    if (!IsFinite(initial_override) || initial_override < 0.0 || initial_override > 1.0) {
        return TrackerStatus::INVALID_OVERRIDE;
    }
    if (!ValidSafetyBounds(safety_cfg)) return TrackerStatus::INVALID_CONFIG;
    const double dt_s = static_cast<double>(safety_cfg.cycle_ns) * 1e-9;
    if (!IsFinite(dt_s) || dt_s <= 0.0) return TrackerStatus::INVALID_CONFIG;
    if (!plan.valid || plan.cycle_ns != safety_cfg.cycle_ns || plan.dt_s != dt_s) {
        return TrackerStatus::INVALID_PLAN;
    }
    trajectory::JointPtp6Sample s0{}, s1{};
    if (trajectory::SampleJointPtp6(plan, 0.0, s0) != trajectory::SampleStatus::OK ||
        trajectory::SampleJointPtp6(plan, plan.total_duration, s1) != trajectory::SampleStatus::OK) {
        return TrackerStatus::INVALID_PLAN;
    }
    for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(start_q_rad[i])) return TrackerStatus::INVALID_FEEDBACK;
        const double r = plan.time_scale[i];
        if (!IsFinite(r) || r < 0.0 || r > 1.0 ||
            s0.q[i] < safety_cfg.q_min[i] || s0.q[i] > safety_cfg.q_max[i] ||
            s1.q[i] < safety_cfg.q_min[i] || s1.q[i] > safety_cfg.q_max[i] ||
            plan.axes[i].peak_velocity * r > kInitPlanVelRatioMax * safety_cfg.qd_max[i] + 1e-12 ||
            plan.axes[i].peak_acceleration * r * r > kInitPlanAccRatioMax * safety_cfg.qdd_max[i] + 1e-12) {
            return TrackerStatus::INVALID_PLAN;
        }
        if (std::fabs(start_q_rad[i] - s0.q[i]) > kStartMatchTolRad) return TrackerStatus::START_MISMATCH;
    }
    RtTrajectoryTracker cand{};
    cand.plan_ = plan;
    for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
        cand.q_min_[i] = safety_cfg.q_min[i]; cand.q_max_[i] = safety_cfg.q_max[i];
        cand.qd_max_[i] = safety_cfg.qd_max[i]; cand.qdd_max_[i] = safety_cfg.qdd_max[i];
    }
    cand.expected_q_ = start_q_rad;
    cand.end_q_ = s1.q;
    cand.dt_s_ = dt_s;
    cand.alpha_ = initial_override;
    cand.cycle_ns_ = safety_cfg.cycle_ns;
    cand.initialized_ = true;
    cand.lockstep_nominal_ = (initial_override == 1.0);
    *this = cand;
    return TrackerStatus::OK;
}

TrackerStatus RtTrajectoryTracker::Step(
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& fb_q_rad,
    const std::array<double, trajectory::PTP6_NUM_JOINTS>& fb_qd_rad_s,
    double target_override, TrackerStepOutput& out) noexcept {
    if (!initialized_) return TrackerStatus::NOT_INITIALIZED;
    if (faulted_) return TrackerStatus::FAULTED;
    if (!IsFinite(target_override) || target_override < 0.0 || target_override > 1.0) {
        faulted_ = true; return TrackerStatus::INVALID_OVERRIDE;
    }
    for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(fb_q_rad[i]) || !IsFinite(fb_qd_rad_s[i]) ||
            fb_q_rad[i] < q_min_[i] || fb_q_rad[i] > q_max_[i] ||
            std::fabs(fb_qd_rad_s[i]) > qd_max_[i] + 1e-6) {
            faulted_ = true; return TrackerStatus::INVALID_FEEDBACK;
        }
        const double qd_tol = std::max(1e-3, 0.25 * qdd_max_[i] * dt_s_);
        if (std::fabs(fb_q_rad[i] - expected_q_[i]) > kTrackPosTolRad ||
            std::fabs(fb_qd_rad_s[i] - expected_qd_[i]) > qd_tol) {
            faulted_ = true; return TrackerStatus::FEEDBACK_DIVERGED;
        }
    }
    if (target_override != 1.0) lockstep_nominal_ = false;

    if (plan_.total_duration == 0.0 || tau_s_ >= plan_.total_duration) {
        bool can_settle_zero = true;
        for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
            const double w = (end_q_[i] - fb_q_rad[i]) / dt_s_;
            if (!IsFinite(w) || std::fabs(w) > kShieldVelMargin * qd_max_[i] ||
                std::fabs(w - fb_qd_rad_s[i]) > kShieldAccMargin * qdd_max_[i] * dt_s_) {
                faulted_ = true; return TrackerStatus::NUMERICAL_FAULT;
            }
            if (std::fabs(end_q_[i] - fb_q_rad[i]) > kSettlePosTolRad) can_settle_zero = false;
        }
        TrackerStepOutput res{};
        res.target_q = end_q_;
        for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
            res.target_qd[i] = can_settle_zero ? 0.0 : ((end_q_[i] - fb_q_rad[i]) / dt_s_);
        }
        res.virtual_time_s = plan_.total_duration;
        res.finished = can_settle_zero;
        res.valid = true;
        tau_s_ = plan_.total_duration; alpha_ = 0.0;
        expected_q_ = res.target_q; expected_qd_ = res.target_qd; finished_ = can_settle_zero;
        out = res;
        return TrackerStatus::OK;
    }

    if (target_override == 0.0) {
        bool can_hold_now = true;
        for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
            if (std::fabs(fb_qd_rad_s[i]) > 0.90 * qdd_max_[i] * dt_s_) { can_hold_now = false; break; }
        }
        if (can_hold_now) {
            TrackerStepOutput res{fb_q_rad, {}, tau_s_, 0.0, false, true};
            alpha_ = 0.0; expected_q_ = fb_q_rad; expected_qd_.fill(0.0);
            out = res;
            return TrackerStatus::OK;
        }
    }

    trajectory::JointPtp6Sample sp_cur{};
    if (trajectory::SampleJointPtp6(plan_, tau_s_, sp_cur) != trajectory::SampleStatus::OK) {
        faulted_ = true; return TrackerStatus::NUMERICAL_FAULT;
    }

    double alpha_cand = alpha_;
    if (target_override != alpha_) {
        double max_dalpha = kMaxBaseOverrideRatePerS * dt_s_;
        const double alpha_ref = std::max(alpha_, target_override);
        for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
            const double v_path = std::fabs(sp_cur.qd[i]), a_path = std::fabs(sp_cur.qdd[i]);
            const double a_avail = std::max(0.004 * qdd_max_[i], 0.985 * qdd_max_[i] - a_path * alpha_ref * alpha_ref);
            if (v_path > 1e-9) max_dalpha = std::min(max_dalpha, (a_avail * dt_s_) / v_path);
        }
        alpha_cand = std::clamp(alpha_ + std::clamp(target_override - alpha_, -max_dalpha, max_dalpha), 0.0, 1.0);
    }

    const bool use_lockstep = (lockstep_nominal_ && alpha_cand == 1.0);
    const uint64_t next_idx = nominal_step_idx_ + 1ULL;
    double chosen_tau = tau_s_, chosen_alpha = alpha_cand;
    std::array<double, trajectory::PTP6_NUM_JOINTS> chosen_q{}, chosen_qd{};
    if (!CheckStepCandidate(plan_, tau_s_, dt_s_, alpha_cand, use_lockstep, next_idx,
                            fb_q_rad, fb_qd_rad_s, q_min_, q_max_, qd_max_, qdd_max_,
                            chosen_tau, chosen_q, chosen_qd)) {
        lockstep_nominal_ = false;
        double safe_alpha = -1.0;
        const double anchors[4] = {alpha_, std::clamp(alpha_ * 0.98, 0.0, 1.0),
                                   std::clamp(alpha_ * 1.02, 0.0, 1.0), 0.0};
        for (double anc : anchors) {
            if (CheckStepCandidate(plan_, tau_s_, dt_s_, anc, false, 0ULL, fb_q_rad, fb_qd_rad_s,
                                   q_min_, q_max_, qd_max_, qdd_max_, chosen_tau, chosen_q, chosen_qd)) {
                safe_alpha = anc; break;
            }
        }
        if (safe_alpha < 0.0) { faulted_ = true; return TrackerStatus::NUMERICAL_FAULT; }
        double bad_alpha = alpha_cand;
        chosen_alpha = safe_alpha;
        for (int iter = 0; iter < 12; ++iter) {
            const double mid = 0.5 * (chosen_alpha + bad_alpha);
            double mid_tau = tau_s_;
            std::array<double, trajectory::PTP6_NUM_JOINTS> mq{}, mqd{};
            if (CheckStepCandidate(plan_, tau_s_, dt_s_, mid, false, 0ULL, fb_q_rad, fb_qd_rad_s,
                                   q_min_, q_max_, qd_max_, qdd_max_, mid_tau, mq, mqd)) {
                chosen_alpha = mid; chosen_tau = mid_tau; chosen_q = mq; chosen_qd = mqd;
            } else {
                bad_alpha = mid;
            }
        }
    } else if (use_lockstep) {
        nominal_step_idx_ = next_idx;
    }

    TrackerStepOutput res{chosen_q, chosen_qd, chosen_tau, chosen_alpha, false, true};
    tau_s_ = chosen_tau; alpha_ = chosen_alpha;
    expected_q_ = chosen_q; expected_qd_ = chosen_qd;
    out = res;
    return TrackerStatus::OK;
}

TrackerStatus BuildTrackedCommand(const TrackerStepOutput& step, uint32_t seq,
                                  uint64_t ts_ns, RtCommandV1& out_cmd) noexcept {
    if (!step.valid) return TrackerStatus::NOT_INITIALIZED;
    for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
        if (!IsFinite(step.target_q[i]) || !IsFinite(step.target_qd[i])) return TrackerStatus::NUMERICAL_FAULT;
    }
    RtCommandV1 cmd{};
    cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
    cmd.seq = seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = ts_ns; cmd.override_pct = 1.0f;
    for (int i = 0; i < trajectory::PTP6_NUM_JOINTS; ++i) {
        cmd.q[i] = step.target_q[i]; cmd.qd[i] = step.target_qd[i];
    }
    out_cmd = cmd;
    return TrackerStatus::OK;
}

const char* ToString(TrackerStatus status) noexcept {
    static const char* const kNames[] = {"OK", "NOT_INITIALIZED", "FAULTED", "INVALID_CONFIG",
                                         "INVALID_PLAN", "START_MISMATCH", "INVALID_OVERRIDE",
                                         "INVALID_FEEDBACK", "FEEDBACK_DIVERGED", "NUMERICAL_FAULT"};
    return static_cast<unsigned>(status) < 10u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
}

}  // namespace robotcore::rt
