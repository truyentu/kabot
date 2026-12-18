#include "robotcontroller/exec/BackwardTraceRingBuffer.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace robotcontroller::exec { namespace {
constexpr std::size_t kLookaheadMaxSegs = 64u, kProjectMaxSegs = 64u, kMaxDegenerateScan = 256u;
constexpr double kProjectMaxArcMm = 5.0, kProjectMaxJointRad = 0.05, kDegenerateSegEps = 1.0e-12;
constexpr double kVelLimitFrac = 0.22, kAccLimitFrac = 0.35, kAccFallbackFrac = 0.45, kAccCheckFrac = 0.70, kCornerTurnFrac = 0.35;
struct SegInfo { std::size_t idx = 0u; double len = 0.0, full_len = 0.0, v_max = 0.0, a_s = 0.0, t[11]{}; };

bool AllFinite11(const std::array<double, 11>& q, int nj) noexcept {
    for (int i = 0; i < nj && i < 11; ++i) if (!std::isfinite(q[static_cast<std::size_t>(i)])) return false;
    return true;
}
bool SameSpanStmt(const SourceSpanPod& a, const SourceSpanPod& b) noexcept {
    return a.module_id == b.module_id && a.line_no == b.line_no && a.dialect == b.dialect &&
           std::strncmp(a.node_id, b.node_id, sizeof(a.node_id)) == 0;
}
double BrakeEnvSpeed(double d_rem, double v_exit, double a, double dt_s) noexcept {
    const double h = 0.5 * a * dt_s, b = v_exit + h;
    return std::max(0.0, std::sqrt(b * b + 2.0 * a * std::max(0.0, d_rem)) - h);
}
void ZeroInactiveTail(std::array<double, 11>& a, int nj) noexcept { for (int j = nj; j < 11; ++j) a[static_cast<std::size_t>(j)] = 0.0; }
bool ComputeFeasibleScalarSpeed(const SegInfo& seg, const std::array<double, 11>& prev_qd, const robotcore::safety::SafetyConfig& sc,
                                int nj, double dt_s, double acc_frac, double& out_lo, double& out_hi) noexcept {
    double lo = 0.0, hi = seg.v_max;
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j); const double tj = seg.t[j], dv = acc_frac * sc.qdd_max[u] * dt_s;
        if (std::fabs(tj) <= kDegenerateSegEps) { if (std::fabs(prev_qd[u]) > dv + 1.0e-12) { out_lo = 1.0; out_hi = 0.0; return false; } continue; }
        double a = (prev_qd[u] - dv) / tj, b = (prev_qd[u] + dv) / tj; if (a > b) std::swap(a, b);
        lo = std::max(lo, a); hi = std::min(hi, b);
    }
    out_lo = lo; out_hi = hi; return lo <= hi + 1.0e-12;
}
double PickFeasibleSpeed(const SegInfo& seg, const std::array<double, 11>& prev_qd, const robotcore::safety::SafetyConfig& sc,
                         int nj, double dt_s, double v_tgt) noexcept {
    double lo = 0.0, hi = seg.v_max;
    for (double frac : {kAccLimitFrac, kAccFallbackFrac, kAccCheckFrac}) {
        if (ComputeFeasibleScalarSpeed(seg, prev_qd, sc, nj, dt_s, frac, lo, hi)) {
            const double c_lo = std::clamp(lo, 0.0, seg.v_max), c_hi = std::clamp(hi, c_lo, seg.v_max);
            return std::clamp(v_tgt, c_lo, c_hi);
        }
    }
    return 0.0;  // Fail-closed: never return unclamped lo or unbounded v_tgt
}
bool CheckStepKinematics(const std::array<double, 11>& cur_q, const std::array<double, 11>& cand_q, const std::array<double, 11>& prev_qd,
                         const robotcore::safety::SafetyConfig& sc, int nj, double dt_s, double acc_frac) noexcept {
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j); const double qd_c = (cand_q[u] - cur_q[u]) / dt_s;
        if (!std::isfinite(qd_c) || std::fabs(qd_c) > 0.25 * sc.qd_max[u] + 1.0e-9 ||
            std::fabs(qd_c - prev_qd[u]) > acc_frac * sc.qdd_max[u] * dt_s + 1.0e-9) return false;
    }
    return true;
}
void FillSegLimits(SegInfo& si, const robotcore::safety::SafetyConfig& sc, int nj) noexcept {
    si.v_max = 1.0e9; si.a_s = 1.0e9;
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j); const double at = std::fabs(si.t[j]);
        if (at > kDegenerateSegEps) { si.v_max = std::min(si.v_max, (kVelLimitFrac * sc.qd_max[u]) / at); si.a_s = std::min(si.a_s, (kAccLimitFrac * sc.qdd_max[u]) / at); }
    }
}
}  // namespace

const char* ToString(BstepStatus s) noexcept {
    static const char* const k[] = {"OK", "EMPTY_TRACE", "MODE_FORBIDDEN", "ARC_ACTIVE_FORBIDDEN", "WARNING_ACK_REQUIRED",
                                    "DEADMAN_LEASE_EXPIRED", "SPEED_LIMIT_EXCEEDED", "INVALID_ARGUMENT", "AT_TRACE_START", "BCO_REQUIRED"};
    return static_cast<unsigned>(s) < 10u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(BstepArrowState s) noexcept {
    static const char* const k[] = {"HIDDEN", "READY_AT_LINE", "ACTIVE_RETRACING", "BLOCKED_BCO_REQUIRED"};
    return static_cast<unsigned>(s) < 4u ? k[static_cast<unsigned>(s)] : "HIDDEN";
}
const char* ToString(SilentClearReason r) noexcept {
    static const char* const k[] = {"PROGRAM_EDIT", "TOOL_OR_BASE_CHANGE", "ROBOT_MODEL_CHANGE", "MODE_TO_AUTO_OR_EXT", "PROGRAM_RESET"};
    return static_cast<unsigned>(r) < 5u ? k[static_cast<unsigned>(r)] : "PROGRAM_RESET";
}

void BackwardTraceRingBuffer::ResetBstepDynamics() noexcept { bstep_motion_active_ = false; bstep_prev_q_.fill(0.0); bstep_prev_qd_.fill(0.0); }
void BackwardTraceRingBuffer::ConfigureSpacing(double min_arc_spacing_mm) noexcept {
    if (std::isfinite(min_arc_spacing_mm) && min_arc_spacing_mm >= 0.05 && min_arc_spacing_mm <= 50.0) min_spacing_mm_ = min_arc_spacing_mm;
}
void BackwardTraceRingBuffer::SilentClear(SilentClearReason reason) noexcept {
    head_ = count_ = cursor_ = 0u; total_arc_mm_ = 0.0; last_recorded_arc_mm_ = -1.0e9; bstep_u_ = 0.0; ResetBstepDynamics();
    lease_expiry_ns_ = 0ULL; warning_acked_ = lease_active_ = bco_required_ = u_initialized_ = false;
    active_span_ = {}; last_clear_reason_ = reason; ++clear_count_; arrow_state_ = BstepArrowState::HIDDEN;
}
void BackwardTraceRingBuffer::NotifyOperationMode(jobs::OperationMode mode) noexcept {
    if (mode == jobs::OperationMode::AUTO || mode == jobs::OperationMode::EXT) SilentClear(SilentClearReason::MODE_TO_AUTO_OR_EXT);
    else UpdateArrowState(false);
}
BstepStatus BackwardTraceRingBuffer::RenewDeadmanLease(uint64_t now_ns, uint64_t requested_lease_ns) noexcept {
    if (requested_lease_ns == 0ULL || requested_lease_ns > kMaxBstepDeadmanLeaseNs) return BstepStatus::INVALID_ARGUMENT;
    lease_expiry_ns_ = (UINT64_MAX - now_ns < requested_lease_ns) ? UINT64_MAX : (now_ns + requested_lease_ns);
    lease_active_ = true; return BstepStatus::OK;
}
void BackwardTraceRingBuffer::ReleaseDeadman() noexcept { lease_active_ = false; lease_expiry_ns_ = 0ULL; ResetBstepDynamics(); UpdateArrowState(false); }
void BackwardTraceRingBuffer::AcknowledgeExplicitBco(const SourceSpanPod& span) noexcept {
    bco_required_ = false; active_span_ = span; UpdateArrowState(false);
}
const BackwardMilestonePod& BackwardTraceRingBuffer::AtLogical(std::size_t idx) const noexcept {
    return ring_[(head_ + idx) % kBackwardTraceCapacity];
}
void BackwardTraceRingBuffer::UpdateArrowState(bool retracing) noexcept {
    if (bco_required_) arrow_state_ = BstepArrowState::BLOCKED_BCO_REQUIRED;
    else if (count_ == 0u) arrow_state_ = BstepArrowState::HIDDEN;
    else if (retracing && lease_active_) arrow_state_ = BstepArrowState::ACTIVE_RETRACING;
    else arrow_state_ = BstepArrowState::READY_AT_LINE;
}

bool BackwardTraceRingBuffer::RecordForwardMilestone(const std::array<double, 11>& q11, double step_arc_mm,
                                                     const SourceSpanPod& span, bool force_exact) noexcept {
    if (!AllFinite11(q11, 11) || !std::isfinite(step_arc_mm) || step_arc_mm < 0.0 || !std::isfinite(total_arc_mm_ + step_arc_mm)) return false;
    total_arc_mm_ += step_arc_mm;
    const bool span_changed = (count_ == 0u) || !SameSpanStmt(AtLogical(count_ - 1u).span, span);
    const bool flags_changed = (count_ > 0u) && (AtLogical(count_ - 1u).span.flags != span.flags);
    double max_dq = 0.0;
    if (count_ > 0u) {
        const auto& last = AtLogical(count_ - 1u);
        for (std::size_t i = 0; i < 11u; ++i) max_dq = std::max(max_dq, std::fabs(q11[i] - last.q_rad[i]));
        if (!span_changed && max_dq <= kDegenerateSegEps) {
            if (flags_changed) ring_[(head_ + count_ - 1u) % kBackwardTraceCapacity].span.flags |= span.flags;
            cursor_ = count_ - 1u; bstep_u_ = static_cast<double>(cursor_); u_initialized_ = true;
            last_recorded_arc_mm_ = total_arc_mm_; active_span_ = AtLogical(cursor_).span; ResetBstepDynamics(); UpdateArrowState(false); return true;
        }
    }
    if (!force_exact && !span_changed && !flags_changed && std::max(total_arc_mm_ - last_recorded_arc_mm_, max_dq * 1000.0) < min_spacing_mm_) return true;

    BackwardMilestonePod pod{};
    for (std::size_t i = 0; i < 11u; ++i) pod.q_rad[i] = q11[i];
    pod.cum_arc_mm = total_arc_mm_; pod.span = span;
    if (count_ < kBackwardTraceCapacity) {
        ring_[(head_ + count_) % kBackwardTraceCapacity] = pod;
        ++count_;
    } else {
        ring_[head_] = pod;
        head_ = (head_ + 1u) % kBackwardTraceCapacity;
    }
    cursor_ = count_ - 1u; bstep_u_ = static_cast<double>(cursor_); u_initialized_ = true;
    last_recorded_arc_mm_ = total_arc_mm_; active_span_ = span; ResetBstepDynamics(); UpdateArrowState(false);
    return true;
}

BstepStatus BackwardTraceRingBuffer::ValidateBackwardStepPreconditions(
    const robotcore::safety::SafetyConfig& safety_cfg, jobs::OperationMode mode, bool arc_is_off,
    double requested_speed_mm_s, const std::array<double, 11>& current_q11) const noexcept {
    const int nj = safety_cfg.num_joints;
    if (nj < 3 || nj > 11 || safety_cfg.cycle_ns == 0ULL || safety_cfg.cycle_ns > 1000000000ULL ||
        !AllFinite11(current_q11, 11) || !std::isfinite(requested_speed_mm_s) || requested_speed_mm_s <= 0.0) return BstepStatus::INVALID_ARGUMENT;
    for (int j = nj; j < 11; ++j) if (std::fabs(current_q11[static_cast<std::size_t>(j)]) > 1.0e-9) return BstepStatus::INVALID_ARGUMENT;
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j);
        if (!std::isfinite(safety_cfg.qd_max[u]) || safety_cfg.qd_max[u] <= 0.0 ||
            !std::isfinite(safety_cfg.qdd_max[u]) || safety_cfg.qdd_max[u] <= 0.0) return BstepStatus::INVALID_ARGUMENT;
    }
    if (mode != jobs::OperationMode::MANUAL_T1) return BstepStatus::MODE_FORBIDDEN;
    if (requested_speed_mm_s > kMaxBstepT1SpeedMmS) return BstepStatus::SPEED_LIMIT_EXCEEDED;
    if (!arc_is_off) return BstepStatus::ARC_ACTIVE_FORBIDDEN;
    if (!warning_acked_) return BstepStatus::WARNING_ACK_REQUIRED;
    return BstepStatus::OK;
}

BstepStatus BackwardTraceRingBuffer::StepBackward1ms(
    const robotcore::safety::SafetyConfig& safety_cfg, jobs::OperationMode mode, bool arc_is_off,
    uint64_t now_ns, double requested_speed_mm_s, bool single_statement_stop,
    const std::array<double, 11>& current_q11, BackwardStepOutput& out) noexcept {
    out = {}; out.q_cmd = current_q11; out.mutated_io_mask64 = 0ULL;
    const BstepStatus pre = ValidateBackwardStepPreconditions(safety_cfg, mode, arc_is_off, requested_speed_mm_s, current_q11);
    if (pre != BstepStatus::OK) {
        if (pre == BstepStatus::MODE_FORBIDDEN && (mode == jobs::OperationMode::AUTO || mode == jobs::OperationMode::EXT)) SilentClear(SilentClearReason::MODE_TO_AUTO_OR_EXT);
        else if (pre == BstepStatus::ARC_ACTIVE_FORBIDDEN) ReleaseDeadman();
        return pre;
    }
    const int nj = safety_cfg.num_joints;
    std::array<double, 11> cur_q = current_q11; ZeroInactiveTail(cur_q, nj); out.q_cmd = cur_q;
    if (!lease_active_ || now_ns > lease_expiry_ns_) {
        lease_active_ = false; ResetBstepDynamics(); UpdateArrowState(false); out.active_span = active_span_;
        return BstepStatus::DEADMAN_LEASE_EXPIRED;
    }
    if (count_ < 2u) return BstepStatus::EMPTY_TRACE;
    if (!u_initialized_) { cursor_ = count_ - 1u; bstep_u_ = static_cast<double>(cursor_); ResetBstepDynamics(); u_initialized_ = true; }

    auto eval_q = [&](double u_pos) noexcept {
        std::array<double, 11> q{};
        const double uc = std::clamp(u_pos, 0.0, static_cast<double>(count_ - 1u));
        const std::size_t s0 = std::min(count_ - 2u, static_cast<std::size_t>(std::floor(uc)));
        const double fr = std::clamp(uc - static_cast<double>(s0), 0.0, 1.0);
        const auto& pa = AtLogical(s0); const auto& pb = AtLogical(s0 + 1u);
        for (int j = 0; j < nj; ++j) q[static_cast<std::size_t>(j)] = pa.q_rad[j] + fr * (pb.q_rad[j] - pa.q_rad[j]);
        return q;
    };

    // Symmetric local projection (+/-64 segs, <=5mm / <=0.05 rad) BEFORE AT_TRACE_START check
    bool need_project = !bstep_motion_active_;
    if (bstep_motion_active_) {
        double max_jump = 0.0;
        for (int j = 0; j < nj; ++j) max_jump = std::max(max_jump, std::fabs(cur_q[static_cast<std::size_t>(j)] - bstep_prev_q_[static_cast<std::size_t>(j)]));
        if (max_jump > 1.0e-6) { ResetBstepDynamics(); need_project = true; }
    }
    if (need_project) {
        const auto q_at_u = eval_q(bstep_u_); double best_d2 = 0.0, max_e = 0.0;
        for (int j = 0; j < nj; ++j) { const double d = cur_q[static_cast<std::size_t>(j)] - q_at_u[static_cast<std::size_t>(j)]; best_d2 += d * d; max_e = std::max(max_e, std::fabs(d)); }
        if (max_e > 1.0e-6) {
            double best_u = bstep_u_;
            const std::size_t ctr = std::min(count_ - 2u, static_cast<std::size_t>(std::floor(std::clamp(bstep_u_, 0.0, static_cast<double>(count_ - 2u)))));
            auto test_seg = [&](std::size_t k) noexcept {
                const auto& pa = AtLogical(k); const auto& pb = AtLogical(k + 1u);
                double ab2 = 0.0, ap_ab = 0.0, d2 = 0.0;
                for (int j = 0; j < nj; ++j) { const double d = pb.q_rad[j] - pa.q_rad[j]; ab2 += d * d; ap_ab += (cur_q[static_cast<std::size_t>(j)] - pa.q_rad[j]) * d; }
                const double fr = (ab2 > 1.0e-24) ? std::clamp(ap_ab / ab2, 0.0, 1.0) : 0.0;
                for (int j = 0; j < nj; ++j) { const double e = cur_q[static_cast<std::size_t>(j)] - (pa.q_rad[j] + fr * (pb.q_rad[j] - pa.q_rad[j])); d2 += e * e; }
                if (d2 < best_d2) { best_d2 = d2; best_u = static_cast<double>(k) + fr; }
            };
            test_seg(ctr);
            for (int dir : {1, -1}) {
                double arc = 0.0, jdist = 0.0;
                for (std::size_t step = 1u; step <= kProjectMaxSegs && (dir > 0 ? (ctr + step <= count_ - 2u) : (step <= ctr)); ++step) {
                    const std::size_t k = (dir > 0) ? (ctr + step) : (ctr - step);
                    const auto& pa = AtLogical(k); const auto& pb = AtLogical(k + 1u);
                    arc += std::max(0.0, pb.cum_arc_mm - pa.cum_arc_mm);
                    double l2 = 0.0; for (int j = 0; j < nj; ++j) { const double d = pb.q_rad[j] - pa.q_rad[j]; l2 += d * d; }
                    jdist += std::sqrt(l2); test_seg(k);
                    if (arc > kProjectMaxArcMm && jdist > kProjectMaxJointRad) break;
                }
            }
            bstep_u_ = best_u;
        }
        bstep_prev_q_ = cur_q; bstep_prev_qd_.fill(0.0);
    }

    const double dt_s = std::max(1.0e-4, static_cast<double>(safety_cfg.cycle_ns) * 1.0e-9);
    double v_cart_eff = requested_speed_mm_s;
    if (safety_cfg.check_process != 0 && std::isfinite(safety_cfg.travel_speed_max_mm_s) && safety_cfg.travel_speed_max_mm_s > 0.0)
        v_cart_eff = std::min(v_cart_eff, 0.90 * safety_cfg.travel_speed_max_mm_s);
    v_cart_eff = std::max(1.0e-6, v_cart_eff);

    double d0_max = 0.0;
    for (int j = 0; j < nj; ++j) d0_max = std::max(d0_max, std::fabs(cur_q[static_cast<std::size_t>(j)] - AtLogical(0u).q_rad[j]));
    if (bstep_u_ <= 1.0e-9 && d0_max <= 1.0e-6) {
        cursor_ = 0u; bstep_u_ = 0.0; active_span_ = AtLogical(0u).span;
        ResetBstepDynamics(); out.active_span = active_span_; out.exact_stop_reached = true; UpdateArrowState(false); return BstepStatus::AT_TRACE_START;
    }

    // Smooth entry bridge if physical pose cur_q is displaced (>1e-6 rad) from trace point q(bstep_u_)
    const auto q_trace = eval_q(bstep_u_); double bridge_d2 = 0.0;
    for (int j = 0; j < nj; ++j) { const double d = q_trace[static_cast<std::size_t>(j)] - cur_q[static_cast<std::size_t>(j)]; bridge_d2 += d * d; }
    if (const double d_bridge = std::sqrt(bridge_d2); d_bridge > 1.0e-6) {
        SegInfo bseg{}; bseg.len = bseg.full_len = d_bridge;
        for (int j = 0; j < nj; ++j) bseg.t[j] = (q_trace[static_cast<std::size_t>(j)] - cur_q[static_cast<std::size_t>(j)]) / d_bridge;
        FillSegLimits(bseg, safety_cfg, nj);
        if (safety_cfg.check_process != 0) bseg.v_max = std::min(bseg.v_max, v_cart_eff / 2500.0);
        const double ds = PickFeasibleSpeed(bseg, bstep_prev_qd_, safety_cfg, nj, dt_s, std::min(bseg.v_max, BrakeEnvSpeed(d_bridge, 0.0, bseg.a_s, dt_s))) * dt_s;
        const bool snapped = (ds >= d_bridge - 1.0e-12);
        for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); out.q_cmd[u] = snapped ? q_trace[u] : (cur_q[u] + bseg.t[j] * ds); out.qd_cmd[u] = (out.q_cmd[u] - cur_q[u]) / dt_s; }
        ZeroInactiveTail(out.q_cmd, nj); ZeroInactiveTail(out.qd_cmd, nj);
        cursor_ = std::min(count_ - 1u, static_cast<std::size_t>(std::floor(bstep_u_)));
        active_span_ = AtLogical(cursor_).span; out.active_span = active_span_; out.bco_latched = bco_required_;
        out.exact_stop_reached = (snapped && bstep_u_ <= 1.0e-9);
        if (out.exact_stop_reached) { out.qd_cmd.fill(0.0); ResetBstepDynamics(); } else { bstep_prev_q_ = out.q_cmd; bstep_prev_qd_ = out.qd_cmd; bstep_motion_active_ = true; }
        UpdateArrowState(!out.exact_stop_reached); return BstepStatus::OK;
    }

    // Euclidean joint-arc integrator + Receding-Horizon Braking Envelope (K=64, v_horizon=0)
    const std::size_t seg_start = std::max<std::size_t>(1u, std::min(count_ - 1u, static_cast<std::size_t>(std::ceil(std::max(0.0, bstep_u_ - 1.0e-9))))) - 1u;
    SegInfo segs[kLookaheadMaxSegs]{}; std::size_t n_segs = 0u, u_stop_vertex = 0u, scanned = 0u; bool hit_exact_boundary = false;
    for (std::size_t k = seg_start + 1u; k-- > 0u && n_segs < kLookaheadMaxSegs && scanned < kMaxDegenerateScan; ++scanned) {
        const auto& pa = AtLogical(k); const auto& pb = AtLogical(k + 1u);
        double l2 = 0.0; for (int j = 0; j < nj; ++j) { const double d = pa.q_rad[j] - pb.q_rad[j]; l2 += d * d; }
        const double full_len = std::sqrt(l2), seg_len = full_len * ((k == seg_start) ? std::clamp(bstep_u_ - static_cast<double>(k), 0.0, 1.0) : 1.0);
        if (seg_len > kDegenerateSegEps) {
            SegInfo si{}; si.idx = k; si.len = seg_len; si.full_len = full_len;
            for (int j = 0; j < nj; ++j) si.t[j] = (pa.q_rad[j] - pb.q_rad[j]) / full_len;
            FillSegLimits(si, safety_cfg, nj);
            if (const double ds_cart = std::max(0.0, pb.cum_arc_mm - pa.cum_arc_mm); ds_cart > 1.0e-9) si.v_max = std::min(si.v_max, (v_cart_eff * full_len) / ds_cart);
            segs[n_segs++] = si;
        } else if (n_segs == 0u) { if (((pa.span.flags | pb.span.flags) & kSpanFlagRelativeMotion) != 0u) bco_required_ = true; bstep_u_ = static_cast<double>(k); }
        if ((single_statement_stop && (k == 0u || !SameSpanStmt(pa.span, AtLogical(k - 1u).span))) || k == 0u) { u_stop_vertex = k; hit_exact_boundary = true; break; }
    }
    if (n_segs == 0u) {
        const std::size_t sv = hit_exact_boundary ? u_stop_vertex
                                                  : std::min(count_ - 1u, static_cast<std::size_t>(std::floor(std::max(0.0, bstep_u_))));
        const bool is_exact_stop = hit_exact_boundary || (sv == 0u);
        bstep_u_ = static_cast<double>(sv); cursor_ = sv; const auto& ps = AtLogical(sv);
        if (is_exact_stop) {
            for (int j = 0; j < nj; ++j) out.q_cmd[static_cast<std::size_t>(j)] = ps.q_rad[j];
        } else {
            out.q_cmd = cur_q;
        }
        ZeroInactiveTail(out.q_cmd, nj); out.qd_cmd.fill(0.0); active_span_ = ps.span; out.active_span = active_span_;
        out.exact_stop_reached = is_exact_stop; out.bco_latched = bco_required_;
        if (is_exact_stop) { ResetBstepDynamics(); } else { bstep_prev_q_ = out.q_cmd; bstep_prev_qd_.fill(0.0); bstep_motion_active_ = true; }
        UpdateArrowState(!is_exact_stop);
        return (sv == 0u && d0_max <= 1.0e-6) ? BstepStatus::AT_TRACE_START : BstepStatus::OK;
    }

    double v_exit = 0.0;
    for (std::size_t m = n_segs; m-- > 0u; ) {
        if (m + 1u < n_segs) {
            for (int j = 0; j < nj; ++j) if (const double dt_j = std::fabs(segs[m + 1u].t[j] - segs[m].t[j]); dt_j > kDegenerateSegEps)
                v_exit = std::min(v_exit, std::max(0.0, kCornerTurnFrac * safety_cfg.qdd_max[static_cast<std::size_t>(j)] * dt_s - segs[m].a_s * dt_s * dt_j) / dt_j);
        }
        v_exit = std::min(segs[m].v_max, BrakeEnvSpeed(segs[m].len, v_exit, segs[m].a_s, dt_s));
    }
    double ds_rem = PickFeasibleSpeed(segs[0], bstep_prev_qd_, safety_cfg, nj, dt_s, v_exit) * dt_s, new_u = bstep_u_;
    std::array<double, 11> next_q = cur_q;
    for (std::size_t m = 0u; m < n_segs; ++m) {
        const auto& sm = segs[m];
        if (ds_rem <= sm.len + 1.0e-12 || m + 1u == n_segs) {
            const double start_u = (m == 0u) ? bstep_u_ : static_cast<double>(sm.idx + 1u);
            new_u = std::max(static_cast<double>(sm.idx), start_u - (std::min(ds_rem, sm.len) / sm.full_len)); next_q = eval_q(new_u); break;
        }
        const double ds_next = ds_rem - sm.len; const auto& sn = segs[m + 1u];
        const double vtx_u = static_cast<double>(sm.idx), sn_hi = static_cast<double>(sn.idx + 1u);
        const double cand_u = std::max(static_cast<double>(sn.idx), sn_hi - (std::min(ds_next, sn.len) / sn.full_len));
        if (!CheckStepKinematics(cur_q, eval_q(cand_u), bstep_prev_qd_, safety_cfg, nj, dt_s, kAccCheckFrac)) {
            double lo_a = 0.0, hi_a = 1.0, best_u = vtx_u;
            bool ok_vtx = CheckStepKinematics(cur_q, eval_q(vtx_u), bstep_prev_qd_, safety_cfg, nj, dt_s, kAccCheckFrac);
            for (int it = 0; it < 8; ++it) {
                const double mid = ok_vtx ? (0.5 * (lo_a + hi_a)) : (static_cast<double>(it + 1) * 0.125);
                const double try_u = sn_hi - mid * (sn_hi - cand_u);
                if (CheckStepKinematics(cur_q, eval_q(try_u), bstep_prev_qd_, safety_cfg, nj, dt_s, kAccCheckFrac)) { best_u = try_u; ok_vtx = true; lo_a = mid; }
                else if (ok_vtx) hi_a = mid;
            }
            new_u = ok_vtx ? best_u : bstep_u_; next_q = eval_q(new_u); break;
        }
        ds_rem = ds_next;
    }

    const std::size_t k_lo = std::min(count_ - 2u, static_cast<std::size_t>(std::floor(std::max(0.0, new_u))));
    const std::size_t k_hi = std::min(count_ - 2u, seg_start);
    for (std::size_t k = k_lo; k <= k_hi; ++k) if (((AtLogical(k).span.flags | AtLogical(k + 1u).span.flags) & kSpanFlagRelativeMotion) != 0u) bco_required_ = true;

    bstep_u_ = new_u;
    const std::size_t seg_lo = std::min(count_ - 2u, static_cast<std::size_t>(std::floor(bstep_u_)));
    const double frac = std::clamp(bstep_u_ - static_cast<double>(seg_lo), 0.0, 1.0);
    const auto& pa = AtLogical(seg_lo); const auto& pb = AtLogical(seg_lo + 1u);
    out.q_cmd = next_q; ZeroInactiveTail(out.q_cmd, nj);
    if ((hit_exact_boundary && bstep_u_ <= static_cast<double>(u_stop_vertex) + 1.0e-9) || (bstep_u_ <= 1.0e-9)) {
        const std::size_t sv = (bstep_u_ <= 1.0e-9) ? 0u : u_stop_vertex; bstep_u_ = static_cast<double>(sv); cursor_ = sv; const auto& ps = AtLogical(sv);
        for (int j = 0; j < nj; ++j) out.q_cmd[static_cast<std::size_t>(j)] = ps.q_rad[j];
        ZeroInactiveTail(out.q_cmd, nj); out.qd_cmd.fill(0.0); out.exact_stop_reached = true; active_span_ = ps.span; ResetBstepDynamics();
    } else {
        for (int j = 0; j < nj; ++j) out.qd_cmd[static_cast<std::size_t>(j)] = (out.q_cmd[static_cast<std::size_t>(j)] - cur_q[static_cast<std::size_t>(j)]) / dt_s;
        ZeroInactiveTail(out.qd_cmd, nj); cursor_ = seg_lo; active_span_ = (frac < 0.5) ? pa.span : pb.span;
        bstep_prev_q_ = out.q_cmd; bstep_prev_qd_ = out.qd_cmd; bstep_motion_active_ = true;
    }
    out.active_span = active_span_; out.bco_latched = bco_required_; UpdateArrowState(!out.exact_stop_reached);
    return BstepStatus::OK;
}

BackwardTraceSnapshot BackwardTraceRingBuffer::Snapshot(uint64_t now_ns) const noexcept {
    const bool l_ok = lease_active_ && (now_ns == 0ULL || now_ns <= lease_expiry_ns_);
    BstepArrowState st = arrow_state_;
    if (!bco_required_ && !l_ok && st == BstepArrowState::ACTIVE_RETRACING) st = (count_ > 0u) ? BstepArrowState::READY_AT_LINE : BstepArrowState::HIDDEN;
    return {active_span_, st, last_clear_reason_, count_, cursor_, clear_count_, lease_expiry_ns_, warning_acked_, l_ok, bco_required_};
}
}  // namespace robotcontroller::exec
