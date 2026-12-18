#include "robotcontroller/exec/BurstStepTrackerN.hpp"
#include <algorithm>
#include <cmath>

namespace robotcontroller::exec { namespace {
bool FiniteZeroTail11(const double (&a)[11], int nj) noexcept {
    for (int i = 0; i < 11; ++i) {
        if (!std::isfinite(a[i]) || (i >= nj && std::fabs(a[i]) > 1.0e-9)) return false;
    }
    return true;
}
bool FiniteZeroTailStd11(const std::array<double, 11>& a, int nj) noexcept {
    for (int i = 0; i < 11; ++i) {
        const double v = a[static_cast<std::size_t>(i)];
        if (!std::isfinite(v) || (i >= nj && std::fabs(v) > 1.0e-9)) return false;
    }
    return true;
}
}  // namespace

const char* ToString(BurstTrackerStatus s) noexcept {
    static const char* const k[] = {"OK", "UNINITIALIZED", "INVALID_ARGUMENT", "WINDOW_OVERFLOW",
                                    "NON_FINITE_SAMPLE", "JOINT_LIMIT_EXCEEDED", "WINDOW_STARVED"};
    return static_cast<unsigned>(s) < 7u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}

void BurstStepTrackerN::Reset() noexcept {
    safety_ = {}; trace_buf_ = nullptr;
    start_q_.fill(0.0); prev_cmd_q_.fill(0.0); prev_cmd_qd_.fill(0.0);
    pos_ret_ = {}; active_span_ = {};
    win_head_ = win_count_ = base_global_idx_ = last_trig_idx_ = 0u;
    dt_s_ = 0.001; tau_ = alpha_ = last_path_s_mm_ = 0.0; out_mask64_ = 0ULL;
    initialized_ = is_t1_compatible_ = final_batch_ = false;
    stop2_requested_ = stop2_settled_ = finished_ = trig_init_ = false;
}

BurstTrackerStatus BurstStepTrackerN::Init(const robotcore::safety::SafetyConfig& safety_cfg,
                                           const std::array<double, 11>& start_q11, bool is_t1_compatible,
                                           double initial_override, BackwardTraceRingBuffer* trace_buf) noexcept {
    Reset();
    const int nj = safety_cfg.num_joints;
    if (nj < 3 || nj > 11 || safety_cfg.cycle_ns == 0ULL || !FiniteZeroTailStd11(start_q11, nj) ||
        !std::isfinite(initial_override) || initial_override < 0.0 || initial_override > 1.0) {
        return BurstTrackerStatus::INVALID_ARGUMENT;
    }
    for (int i = 0; i < nj; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!std::isfinite(safety_cfg.q_min[u]) || !std::isfinite(safety_cfg.q_max[u]) ||
            !std::isfinite(safety_cfg.qd_max[u]) || !std::isfinite(safety_cfg.qdd_max[u]) ||
            safety_cfg.q_min[u] > safety_cfg.q_max[u] || safety_cfg.qd_max[u] <= 0.0 || safety_cfg.qdd_max[u] <= 0.0) {
            return BurstTrackerStatus::INVALID_ARGUMENT;
        }
        if (start_q11[u] < safety_cfg.q_min[u] - 1.0e-6 || start_q11[u] > safety_cfg.q_max[u] + 1.0e-6) {
            return BurstTrackerStatus::JOINT_LIMIT_EXCEEDED;
        }
    }
    safety_ = safety_cfg;
    dt_s_ = static_cast<double>(safety_cfg.cycle_ns) * 1.0e-9;
    start_q_ = prev_cmd_q_ = start_q11;
    prev_cmd_qd_.fill(0.0);
    trace_buf_ = trace_buf;
    is_t1_compatible_ = is_t1_compatible;
    alpha_ = 0.0;
    initialized_ = true;
    return BurstTrackerStatus::OK;
}

const BurstTrajectorySamplePod& BurstStepTrackerN::WinAt(std::size_t offset) const noexcept {
    return window_[(win_head_ + offset) % kBurstWindowCapacity];
}

void BurstStepTrackerN::EvictConsumedSamples() noexcept {
    if (win_count_ <= 2u) return;
    const auto safe_floor = static_cast<std::size_t>(std::floor(std::max(0.0, tau_)));
    while (win_count_ > 2u && (base_global_idx_ + 1u) <= safe_floor) {
        win_head_ = (win_head_ + 1u) % kBurstWindowCapacity;
        --win_count_;
        ++base_global_idx_;
    }
}

BurstTrackerStatus BurstStepTrackerN::PushWindowSamples(const BurstTrajectorySamplePod* samples,
                                                        std::size_t count, bool is_final_batch) noexcept {
    if (!initialized_) return BurstTrackerStatus::UNINITIALIZED;
    if (count > 0u && (samples == nullptr || final_batch_)) return BurstTrackerStatus::INVALID_ARGUMENT;
    EvictConsumedSamples();
    if (count > (kBurstWindowCapacity - win_count_)) return BurstTrackerStatus::WINDOW_OVERFLOW;

    const int nj = safety_.num_joints;
    double prev_s = (win_count_ > 0u) ? WinAt(win_count_ - 1u).path_s_mm : last_path_s_mm_;
    for (std::size_t k = 0; k < count; ++k) {
        const auto& s = samples[k];
        if (!FiniteZeroTail11(s.q_rad, nj) || !FiniteZeroTail11(s.qd_rad_s, nj) || !FiniteZeroTail11(s.qdd_rad_s2, nj) ||
            !std::isfinite(s.path_s_mm) || s.path_s_mm + 1.0e-9 < prev_s) {
            return BurstTrackerStatus::NON_FINITE_SAMPLE;
        }
        for (int j = 0; j < nj; ++j) {
            const auto u = static_cast<std::size_t>(j);
            if (s.q_rad[j] < safety_.q_min[u] - 1.0e-6 || s.q_rad[j] > safety_.q_max[u] + 1.0e-6)
                return BurstTrackerStatus::JOINT_LIMIT_EXCEEDED;
        }
        prev_s = s.path_s_mm;
    }
    for (std::size_t k = 0; k < count; ++k) {
        window_[(win_head_ + win_count_) % kBurstWindowCapacity] = samples[k];
        ++win_count_;
    }
    if (is_final_batch) final_batch_ = true;
    return BurstTrackerStatus::OK;
}

void BurstStepTrackerN::TriggerStop2Brake() noexcept {
    if (!initialized_) return;
    stop2_requested_ = true;
}

bool BurstStepTrackerN::ResumeFromStop2() noexcept {
    if (!initialized_ || !stop2_requested_ || finished_) return false;
    stop2_requested_ = false;
    stop2_settled_ = false;
    return true;
}

robotcore::rt::TrackerStatus BurstStepTrackerN::Step(const std::array<double, 11>& fb_q11,
                                                     const std::array<double, 11>& fb_qd11,
                                                     double target_override,
                                                     robotcore::rt::TrackerStepOutputN& out) noexcept {
    out = {};
    const int nj = safety_.num_joints;
    if (!initialized_) return robotcore::rt::TrackerStatus::NOT_INITIALIZED;
    if (!FiniteZeroTailStd11(fb_q11, nj) || !FiniteZeroTailStd11(fb_qd11, nj)) return robotcore::rt::TrackerStatus::INVALID_FEEDBACK;
    if (!std::isfinite(target_override) || target_override < 0.0 || target_override > 1.0) return robotcore::rt::TrackerStatus::INVALID_OVERRIDE;
    out.num_joints = nj;
    if (finished_ || win_count_ == 0u) {
        for (int j = 0; j < nj; ++j) {
            out.target_q[static_cast<std::size_t>(j)] = prev_cmd_q_[static_cast<std::size_t>(j)];
            out.target_qd[static_cast<std::size_t>(j)] = 0.0;
        }
        out.finished = final_batch_ && (win_count_ == 0u || finished_);
        out.valid = out.finished;
        return out.finished ? robotcore::rt::TrackerStatus::OK : robotcore::rt::TrackerStatus::NOT_INITIALIZED;
    }

    EvictConsumedSamples();
    const std::size_t max_global = base_global_idx_ + win_count_ - 1u;
    const double rem_steps = std::max(0.0, static_cast<double>(max_global) - tau_);
    double des_alpha = stop2_requested_ ? 0.0 : target_override;

    const std::size_t cur_off = static_cast<std::size_t>(std::clamp<double>(
        std::floor(tau_) - static_cast<double>(base_global_idx_), 0.0, static_cast<double>(win_count_ - 1u)));
    const auto& s_cur = WinAt(cur_off);
    const auto& s_nxt = WinAt(std::min(win_count_ - 1u, cur_off + 1u));

    double max_dalpha = 0.08;
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j);
        const double seg_qd = std::max({std::fabs(s_cur.qd_rad_s[j]), std::fabs(s_nxt.qd_rad_s[j]),
                                        std::fabs(s_nxt.q_rad[j] - s_cur.q_rad[j]) / dt_s_});
        if (seg_qd > 1.0e-6) max_dalpha = std::min(max_dalpha, (0.60 * safety_.qdd_max[u] * dt_s_) / seg_qd);
    }
    max_dalpha = std::clamp(max_dalpha, 1.0e-4, 0.10);
    if (!stop2_requested_ && final_batch_) des_alpha = std::min(des_alpha, std::sqrt(1.6 * max_dalpha * rem_steps));

    const double prev_alpha = alpha_, prev_tau = tau_;
    double cand_alpha = (prev_alpha < des_alpha) ? std::min(des_alpha, prev_alpha + max_dalpha)
                                                 : std::max(des_alpha, prev_alpha - max_dalpha);
    auto sample_at = [&](double t_val, std::array<double, 11>& q_out) noexcept {
        const double rt = std::clamp(t_val - static_cast<double>(base_global_idx_), 0.0, static_cast<double>(win_count_ - 1u));
        const auto i0 = std::min(win_count_ - 1u, static_cast<std::size_t>(std::floor(rt)));
        const auto i1 = std::min(win_count_ - 1u, i0 + 1u);
        const double f = (i1 > i0) ? std::clamp(rt - static_cast<double>(i0), 0.0, 1.0) : 0.0;
        const auto& a0 = WinAt(i0); const auto& a1 = WinAt(i1);
        q_out = prev_cmd_q_;
        for (int j = 0; j < nj; ++j) q_out[static_cast<std::size_t>(j)] = a0.q_rad[j] + f * (a1.q_rad[j] - a0.q_rad[j]);
    };
    const double a_end = std::clamp(static_cast<double>(max_global) - prev_tau, 0.0, 1.0);
    cand_alpha = std::clamp(cand_alpha, 0.0, a_end);
    const double rel_prev = std::clamp(prev_tau - static_cast<double>(base_global_idx_), 0.0, static_cast<double>(win_count_ - 1u));
    const auto p_i0 = std::min(win_count_ - 1u, static_cast<std::size_t>(std::floor(rel_prev)));
    const double a_split = std::clamp(static_cast<double>(p_i0 + 1u) - rel_prev, 0.0, a_end);
    auto solve_piece = [&](double seg_lo, double seg_hi, std::size_t k0, double base_off, double ma, double& best_a) noexcept {
        if (seg_hi < seg_lo - 1.0e-12) return false;
        const auto k1 = std::min(win_count_ - 1u, k0 + 1u);
        const auto& w0 = WinAt(k0); const auto& w1 = WinAt(k1);
        double lo = seg_lo, hi = seg_hi;
        for (int j = 0; j < nj; ++j) {
            const auto u = static_cast<std::size_t>(j);
            const double m = (k1 > k0) ? (w1.q_rad[j] - w0.q_rad[j]) : 0.0;
            const double c = w0.q_rad[j] + m * base_off;
            const double v_lo = std::max(-0.95 * safety_.qd_max[u], prev_cmd_qd_[u] - ma * safety_.qdd_max[u] * dt_s_);
            const double v_hi = std::min( 0.95 * safety_.qd_max[u], prev_cmd_qd_[u] + ma * safety_.qdd_max[u] * dt_s_);
            const double dq_lo = v_lo * dt_s_ - (c - prev_cmd_q_[u]), dq_hi = v_hi * dt_s_ - (c - prev_cmd_q_[u]);
            if (std::fabs(m) <= 1.0e-15) { if (dq_lo > 1.0e-12 || dq_hi < -1.0e-12) return false; }
            else if (m > 0.0) { lo = std::max(lo, dq_lo / m); hi = std::min(hi, dq_hi / m); }
            else { lo = std::max(lo, dq_hi / m); hi = std::min(hi, dq_lo / m); }
            if (lo > hi + 1.0e-12) return false;
        }
        best_a = std::clamp((lo > hi) ? 0.5 * (lo + hi) : std::clamp(cand_alpha, lo, hi), seg_lo, seg_hi);
        return true;
    };
    bool solved = false;
    for (double ma : {0.90, 0.985}) {
        double a1 = 0.0, a2 = 0.0;
        const bool ok1 = solve_piece(0.0, a_split, p_i0, rel_prev - static_cast<double>(p_i0), ma, a1);
        const bool ok2 = (a_end > a_split + 1.0e-12) && solve_piece(a_split, a_end, std::min(win_count_ - 1u, p_i0 + 1u), -a_split, ma, a2);
        if (ok1 || ok2) {
            cand_alpha = (ok1 && ok2) ? ((std::fabs(a1 - cand_alpha) <= std::fabs(a2 - cand_alpha)) ? a1 : a2) : (ok1 ? a1 : a2);
            solved = true; break;
        }
    }
    if (!solved) cand_alpha = stop2_requested_ ? 0.0 : std::clamp(prev_alpha, 0.0, a_end);
    alpha_ = std::max(0.0, cand_alpha);
    tau_ = std::clamp(prev_tau + alpha_, static_cast<double>(base_global_idx_), static_cast<double>(max_global));
    if (tau_ < prev_tau) tau_ = prev_tau;

    const double rel_tau = tau_ - static_cast<double>(base_global_idx_);
    const auto idx0 = std::min(win_count_ - 1u, static_cast<std::size_t>(std::floor(rel_tau)));
    const auto idx1 = std::min(win_count_ - 1u, idx0 + 1u);
    const double frac = (idx1 > idx0) ? std::clamp(rel_tau - static_cast<double>(idx0), 0.0, 1.0) : 0.0;
    const auto& p0 = WinAt(idx0); const auto& p1 = WinAt(idx1);

    std::array<double, 11> next_q = prev_cmd_q_;
    sample_at(tau_, next_q);
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j);
        out.target_q[u] = next_q[u];
        out.target_qd[u] = (next_q[u] - prev_cmd_q_[u]) / dt_s_;
    }
    out.virtual_time_s = tau_ * dt_s_;
    out.applied_override = alpha_;
    out.valid = true;

    const double cur_path_s = p0.path_s_mm + frac * (p1.path_s_mm - p0.path_s_mm);
    const double ds_mm = std::max(0.0, cur_path_s - last_path_s_mm_);
    last_path_s_mm_ = cur_path_s;
    active_span_ = (frac < 0.5) ? p0.span : p1.span;

    const std::size_t cur_global = base_global_idx_ + idx0;
    const bool first_step = !trig_init_;
    if (first_step) {
        out_mask64_ = (out_mask64_ | p0.trigger_set_mask64) & ~p0.trigger_clr_mask64;
        last_trig_idx_ = cur_global; trig_init_ = true;
    } else {
        while (last_trig_idx_ < cur_global) {
            ++last_trig_idx_;
            if (last_trig_idx_ >= base_global_idx_ && (last_trig_idx_ - base_global_idx_) < win_count_) {
                const auto& ts = WinAt(last_trig_idx_ - base_global_idx_);
                out_mask64_ = (out_mask64_ | ts.trigger_set_mask64) & ~ts.trigger_clr_mask64;
            }
        }
    }

    double max_dq = 0.0;
    for (int j = 0; j < nj; ++j) {
        max_dq = std::max(max_dq, std::fabs(next_q[static_cast<std::size_t>(j)] - prev_cmd_q_[static_cast<std::size_t>(j)]));
    }
    if (trace_buf_ != nullptr && (ds_mm > 0.0 || max_dq > 1.0e-12 || first_step || tau_ >= static_cast<double>(max_global) - 1.0e-9)) {
        (void)trace_buf_->RecordForwardMilestone(next_q, ds_mm, active_span_, first_step || tau_ >= static_cast<double>(max_global) - 1.0e-9);
    }

    bool vel_zero = true;
    for (int j = 0; j < nj; ++j) if (std::fabs(out.target_qd[static_cast<std::size_t>(j)]) > 1.0e-7) vel_zero = false;
    prev_cmd_q_ = next_q;
    for (int j = 0; j < nj; ++j) prev_cmd_qd_[static_cast<std::size_t>(j)] = out.target_qd[static_cast<std::size_t>(j)];

    if (stop2_requested_ && alpha_ <= 1.0e-9 && vel_zero) {
        for (int j = 0; j < nj; ++j) out.target_qd[static_cast<std::size_t>(j)] = prev_cmd_qd_[static_cast<std::size_t>(j)] = 0.0;
        if (!stop2_settled_) {
            pos_ret_ = {prev_cmd_q_, tau_, cur_path_s, active_span_, true};
            stop2_settled_ = true;
            if (trace_buf_ != nullptr) (void)trace_buf_->RecordForwardMilestone(prev_cmd_q_, 0.0, active_span_, true);
        }
    }
    if (!stop2_requested_ && final_batch_ && tau_ >= static_cast<double>(max_global) - 1.0e-5) {
        double max_pos_err = 0.0;
        const auto& pend = WinAt(win_count_ - 1u);
        for (int j = 0; j < nj; ++j) max_pos_err = std::max(max_pos_err, std::fabs(prev_cmd_q_[static_cast<std::size_t>(j)] - pend.q_rad[j]));
        if (max_pos_err <= 1.0e-9 && vel_zero) {
            for (int j = 0; j < nj; ++j) {
                const auto u = static_cast<std::size_t>(j);
                out.target_q[u] = prev_cmd_q_[u] = pend.q_rad[j];
                out.target_qd[u] = prev_cmd_qd_[u] = 0.0;
            }
            finished_ = true;
            out.finished = true;
            if (trace_buf_ != nullptr) (void)trace_buf_->RecordForwardMilestone(prev_cmd_q_, 0.0, active_span_, true);
        }
    }
    return robotcore::rt::TrackerStatus::OK;
}
}  // namespace robotcontroller::exec
