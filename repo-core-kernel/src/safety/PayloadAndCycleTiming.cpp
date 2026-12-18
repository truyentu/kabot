#define EIGEN_NO_MALLOC
#include "robotcore/safety/PayloadAndCycleTiming.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::safety {
namespace {
constexpr double kGravityMPerS2 = 9.80665, kMaxPhysBound = 1.0e6, kMaxCogMm = 1.0e5, kMaxInertiaKgm2 = 1.0e4, kInertiaTriEps = 1.0e-12;
constexpr uint64_t kMinPeriodNs = 1000ULL, kMaxPeriodNs = 1000000000ULL;

bool ValidPosBound(double v, double hi = kMaxPhysBound) noexcept { return std::isfinite(v) && v > 0.0 && v <= hi; }
uint64_t PercentileSorted(const std::array<uint64_t, RT_TIMING_RING_CAPACITY>& sorted, uint32_t count, double pct) noexcept {
    const auto idx = static_cast<uint32_t>(std::ceil((pct / 100.0) * static_cast<double>(count - 1u)));
    return sorted[std::min(idx, count - 1u)];
}
bool IsValidTimingWindow(const RtCycleTimingWindowPod& win) noexcept {
    constexpr auto kCap = static_cast<uint32_t>(RT_TIMING_RING_CAPACITY);
    if (win.target_period_ns < kMinPeriodNs || win.target_period_ns > kMaxPeriodNs ||
        win.count > kCap || win.head >= kCap || win.total_cycles < win.count || win.overrun_cycles > win.total_cycles) return false;
    return (win.total_cycles < kCap) ? (win.count == win.total_cycles && win.head == win.count) : (win.count == kCap);
}
}  // namespace

const char* ToString(PayloadVerdict verdict) noexcept {
    static const char* const kNames[] = {"VALID", "INVALID_CONFIG", "INVALID_PAYLOAD", "MASS_OVERLOAD",
                                         "MOMENT_OVERLOAD", "INERTIA_OVERLOAD", "NONPHYSICAL_INERTIA"};
    const auto idx = static_cast<unsigned>(verdict);
    return idx < 7u ? kNames[idx] : "INVALID_CONFIG";
}

PayloadEvaluationPod EvaluateToolPayloadEnvelope(const RatedPayloadEnvelopePod& env, const ToolPayloadPod& payload) noexcept {
    PayloadEvaluationPod out{};
    if (!ValidPosBound(env.rated_mass_kg) || !ValidPosBound(env.max_radial_moment_nm) ||
        !ValidPosBound(env.max_axial_moment_nm) || !ValidPosBound(env.max_static_moment_nm) ||
        !ValidPosBound(env.max_flange_inertia_kgm2) || !std::isfinite(env.min_derating_scale) ||
        env.min_derating_scale < 0.10 || env.min_derating_scale > 1.0) {
        out.verdict = PayloadVerdict::INVALID_CONFIG;
        return out;
    }
    if (!payload.load_verified || !std::isfinite(payload.mass_kg) || payload.mass_kg < 0.0 || payload.mass_kg > kMaxPhysBound) {
        out.verdict = PayloadVerdict::INVALID_PAYLOAD;
        return out;
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(payload.cog_xyz_mm[i]) || std::fabs(payload.cog_xyz_mm[i]) > kMaxCogMm ||
            !std::isfinite(payload.principal_inertia_kgm2[i]) || payload.principal_inertia_kgm2[i] < 0.0 ||
            payload.principal_inertia_kgm2[i] > kMaxInertiaKgm2) {
            out.verdict = PayloadVerdict::INVALID_PAYLOAD;
            return out;
        }
    }
    const double jx = payload.principal_inertia_kgm2[0], jy = payload.principal_inertia_kgm2[1], jz = payload.principal_inertia_kgm2[2];
    if ((payload.mass_kg == 0.0 && (jx > kInertiaTriEps || jy > kInertiaTriEps || jz > kInertiaTriEps)) ||
        (jx + jy + kInertiaTriEps < jz) || (jy + jz + kInertiaTriEps < jx) || (jz + jx + kInertiaTriEps < jy)) {
        out.verdict = PayloadVerdict::NONPHYSICAL_INERTIA;
        return out;
    }

    const double l_xy_mm = std::hypot(payload.cog_xyz_mm[0], payload.cog_xyz_mm[1]), l_z_mm = std::fabs(payload.cog_xyz_mm[2]);
    const double r_m = 1.0e-3 * std::hypot(l_xy_mm, l_z_mm);
    out.radial_cog_mm = l_xy_mm;
    out.axial_cog_mm = l_z_mm;
    out.radial_moment_nm = payload.mass_kg * kGravityMPerS2 * (1.0e-3 * l_xy_mm);
    out.axial_moment_nm = payload.mass_kg * kGravityMPerS2 * (1.0e-3 * l_z_mm);
    out.static_moment_nm = payload.mass_kg * kGravityMPerS2 * r_m;
    out.effective_flange_inertia_kgm2 = std::max(jx, std::max(jy, jz)) + payload.mass_kg * r_m * r_m;

    if (payload.mass_kg > env.rated_mass_kg) { out.verdict = PayloadVerdict::MASS_OVERLOAD; return out; }
    if (out.radial_moment_nm > env.max_radial_moment_nm || out.axial_moment_nm > env.max_axial_moment_nm ||
        out.static_moment_nm > env.max_static_moment_nm) {
        out.verdict = PayloadVerdict::MOMENT_OVERLOAD;
        return out;
    }
    if (out.effective_flange_inertia_kgm2 > env.max_flange_inertia_kgm2) { out.verdict = PayloadVerdict::INERTIA_OVERLOAD; return out; }

    const double u_mom = std::max(out.radial_moment_nm / env.max_radial_moment_nm,
                                  std::max(out.axial_moment_nm / env.max_axial_moment_nm, out.static_moment_nm / env.max_static_moment_nm));
    const double u = std::clamp(std::max(payload.mass_kg / env.rated_mass_kg,
                                         std::max(u_mom, out.effective_flange_inertia_kgm2 / env.max_flange_inertia_kgm2)), 0.0, 1.0);
    out.verdict = PayloadVerdict::VALID;
    out.utilization_ratio = u;
    out.velocity_scale = std::clamp(1.0 - 0.30 * u, env.min_derating_scale, 1.0);
    out.accel_jerk_scale = std::clamp(1.0 - 0.55 * u, env.min_derating_scale, 1.0);
    return out;
}

bool InitCycleTimingWindow(RtCycleTimingWindowPod& win, uint64_t target_period_ns) noexcept {
    if (target_period_ns < kMinPeriodNs || target_period_ns > kMaxPeriodNs) return false;
    win = RtCycleTimingWindowPod{};
    win.target_period_ns = target_period_ns;
    return true;
}

uint64_t AdvancePhaseLockedDeadlineNs(uint64_t prev_deadline_ns, uint64_t target_period_ns, uint64_t now_ns, bool& out_overrun) noexcept {
    const uint64_t step = std::clamp(target_period_ns, kMinPeriodNs, kMaxPeriodNs), max_u64 = std::numeric_limits<uint64_t>::max();
    const uint64_t cand = (prev_deadline_ns <= max_u64 - step) ? (prev_deadline_ns + step) : max_u64;
    if (now_ns >= cand) { out_overrun = true; return (now_ns <= max_u64 - step) ? (now_ns + step) : max_u64; }
    out_overrun = false;
    return cand;
}

bool RecordCycleTimingNs(RtCycleTimingWindowPod& win, uint64_t period_ns, uint64_t work_ns, bool deadline_overrun) noexcept {
    if (!IsValidTimingWindow(win)) return false;
    const uint64_t jit = (period_ns >= win.target_period_ns) ? (period_ns - win.target_period_ns) : (win.target_period_ns - period_ns);
    const uint32_t idx = win.head;
    win.period_ns[idx] = period_ns; win.jitter_ns[idx] = jit; win.work_ns[idx] = work_ns;
    win.head = (idx + 1u) % static_cast<uint32_t>(RT_TIMING_RING_CAPACITY);
    if (win.count < static_cast<uint32_t>(RT_TIMING_RING_CAPACITY)) ++win.count;
    ++win.total_cycles;
    if (deadline_overrun || work_ns > win.target_period_ns || period_ns > 2ULL * win.target_period_ns) ++win.overrun_cycles;
    if (work_ns > win.max_work_ns) win.max_work_ns = work_ns;
    return true;
}

bool ComputeCycleTimingStats(const RtCycleTimingWindowPod& win, RtCycleTimingStatsPod& out) noexcept {
    out = RtCycleTimingStatsPod{};
    if (!IsValidTimingWindow(win) || win.count == 0u) return false;
    std::array<uint64_t, RT_TIMING_RING_CAPACITY> s_per{}, s_jit{}, s_wrk{};
    for (uint32_t i = 0; i < win.count; ++i) { s_per[i] = win.period_ns[i]; s_jit[i] = win.jitter_ns[i]; s_wrk[i] = win.work_ns[i]; }
    std::sort(s_per.begin(), s_per.begin() + win.count);
    std::sort(s_jit.begin(), s_jit.begin() + win.count);
    std::sort(s_wrk.begin(), s_wrk.begin() + win.count);
    out = {win.target_period_ns, win.total_cycles, win.overrun_cycles, s_per[0], PercentileSorted(s_per, win.count, 50.0),
           PercentileSorted(s_per, win.count, 95.0), PercentileSorted(s_per, win.count, 99.0), PercentileSorted(s_per, win.count, 99.9),
           s_per[win.count - 1u], PercentileSorted(s_jit, win.count, 99.0), s_jit[win.count - 1u],
           PercentileSorted(s_wrk, win.count, 99.0), std::max(win.max_work_ns, s_wrk[win.count - 1u]), win.count, true, {}};
    return true;
}
}  // namespace robotcore::safety
