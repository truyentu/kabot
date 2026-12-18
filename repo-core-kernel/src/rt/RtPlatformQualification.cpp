#define EIGEN_NO_MALLOC
#include "robotcore/rt/RtPlatformQualification.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/utsname.h>
#endif

namespace robotcore::rt {
namespace {
constexpr uint64_t kNsPerSec = 1000000000ULL, kMinPeriodNs = 1000ULL, kMaxPeriodNs = 1000000000ULL;

template <std::size_t N>
void CopyBoundedStr(std::array<char, N>& dst, const char* src) noexcept {
    dst.fill('\0');
    if (src != nullptr) for (std::size_t i = 0; i + 1u < N && src[i] != '\0'; ++i) dst[i] = src[i];
}
uint32_t PopCount32(uint32_t x) noexcept { uint32_t c = 0u; while (x != 0u) { x &= (x - 1u); ++c; } return c; }

bool IsConsistentTimingStats(const safety::RtCycleTimingStatsPod& s) noexcept {
    return s.valid && s.target_period_ns >= kMinPeriodNs && s.target_period_ns <= kMaxPeriodNs &&
           s.sample_count > 0u && s.sample_count <= safety::RT_TIMING_RING_CAPACITY &&
           s.total_cycles >= s.sample_count && s.overrun_cycles <= s.total_cycles &&
           s.min_period_ns <= s.p50_period_ns && s.p50_period_ns <= s.p95_period_ns &&
           s.p95_period_ns <= s.p99_period_ns && s.p99_period_ns <= s.p999_period_ns &&
           s.p999_period_ns <= s.max_period_ns && s.p99_jitter_ns <= s.max_jitter_ns && s.p99_work_ns <= s.max_work_ns;
}

#ifdef __linux__
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void PrefaultStackPages(uint32_t pages_left) noexcept {
    volatile unsigned char page[4096];
    page[0] = static_cast<unsigned char>(pages_left & 0xFFu); page[4095] = page[0];
    if (pages_left > 1u) PrefaultStackPages(pages_left - 1u);
    page[0] = static_cast<unsigned char>(page[4095] ^ 0x5Au);
}
#endif
}  // namespace

RtLoopActivationConfigPod SanitizeRtLoopConfig(const RtLoopActivationConfigPod& raw) noexcept {
    RtLoopActivationConfigPod out{};
    out.cpu_core = std::clamp(raw.cpu_core, -1, 1023);
    out.sched_fifo_priority = std::clamp(raw.sched_fifo_priority, 1, 90);
    out.stack_prefault_kb = std::min<uint32_t>(raw.stack_prefault_kb, 1024u);
    out.enable_rt = raw.enable_rt;
    return out;
}

bool SplitAbsMonotonicNs(uint64_t abs_ns, int64_t& out_sec, int64_t& out_nsec) noexcept {
    const uint64_t sec_u = abs_ns / kNsPerSec;
    if (sec_u > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) return false;
    out_sec = static_cast<int64_t>(sec_u); out_nsec = static_cast<int64_t>(abs_ns % kNsPerSec);
    return true;
}

RtPlatformInfoPod ProbeRtPlatform() noexcept {
    RtPlatformInfoPod info{}; info.pinned_cpu_core = -1;
#ifdef _WIN32
    CopyBoundedStr(info.host_os, "Windows"); CopyBoundedStr(info.kernel_release, "Windows-NT");
#elif defined(__linux__)
    CopyBoundedStr(info.host_os, "Linux");
    struct utsname uts{};
    if (uname(&uts) == 0) {
        CopyBoundedStr(info.kernel_release, uts.release);
        if (std::strstr(uts.version, "PREEMPT_RT") != nullptr || std::strstr(uts.version, "PREEMPT RT") != nullptr) info.preempt_rt_detected = true;
    } else CopyBoundedStr(info.kernel_release, "Linux-Unknown");
#else
    CopyBoundedStr(info.host_os, "Other"); CopyBoundedStr(info.kernel_release, "Unknown");
#endif
    return info;
}

RtPlatformInfoPod ActivateCurrentThreadRt(const RtLoopActivationConfigPod& cfg) noexcept {
    RtPlatformInfoPod info = ProbeRtPlatform();
    const RtLoopActivationConfigPod san = SanitizeRtLoopConfig(cfg);
    if (!san.enable_rt) return info;
#ifdef __linux__
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) info.mlockall_active = true;
    if (san.stack_prefault_kb > 0u) {
        const uint32_t pages = (san.stack_prefault_kb * 1024u + 4095u) / 4096u;
        PrefaultStackPages(pages); info.stack_prefault_bytes = pages * 4096u;
    }
    if (san.cpu_core >= 0 && san.cpu_core < CPU_SETSIZE) {
        cpu_set_t cpuset; CPU_ZERO(&cpuset); CPU_SET(san.cpu_core, &cpuset);
        if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) == 0) info.pinned_cpu_core = san.cpu_core;
    }
    struct sched_param param{}; param.sched_priority = san.sched_fifo_priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0) { info.rt_priority_active = true; info.active_rt_priority = param.sched_priority; }
#else
    (void)san;
#endif
    return info;
}

RtQualificationVerdictPod EvaluateRtQualificationGate(const RtPlatformInfoPod& platform, const safety::RtCycleTimingStatsPod& stats,
                                                      const RtQualificationGatePod& gate) noexcept {
    RtQualificationVerdictPod out{};
    if (gate.min_total_cycles == 0ULL || gate.max_p99_jitter_ns == 0ULL || gate.max_peak_jitter_ns < gate.max_p99_jitter_ns ||
        !std::isfinite(gate.max_work_fraction) || gate.max_work_fraction <= 0.0 || gate.max_work_fraction > 1.0) {
        out.failure_mask = RT_QUAL_FAIL_INVALID_GATE; out.failure_count = 1u; return out;
    }
    if (!IsConsistentTimingStats(stats)) { out.failure_mask = RT_QUAL_FAIL_INVALID_STATS; out.failure_count = 1u; return out; }
    const uint64_t max_work_ns = static_cast<uint64_t>(std::floor(static_cast<double>(stats.target_period_ns) * gate.max_work_fraction + 0.5));
    uint32_t timing_mask = RT_QUAL_FAIL_NONE, host_mask = RT_QUAL_FAIL_NONE;
    if (stats.total_cycles < gate.min_total_cycles) timing_mask |= RT_QUAL_FAIL_INSUFFICIENT_SAMPLES;
    if (stats.overrun_cycles > 0ULL) timing_mask |= RT_QUAL_FAIL_OVERRUNS_NONZERO;
    if (stats.p99_jitter_ns > gate.max_p99_jitter_ns) timing_mask |= RT_QUAL_FAIL_JITTER_P99_EXCEEDED;
    if (stats.max_jitter_ns > gate.max_peak_jitter_ns) timing_mask |= RT_QUAL_FAIL_JITTER_MAX_EXCEEDED;
    if (stats.max_work_ns > max_work_ns) timing_mask |= RT_QUAL_FAIL_WORK_BUDGET_EXCEEDED;
    if (gate.require_preempt_rt_host) {
        if (!platform.preempt_rt_detected) host_mask |= RT_QUAL_FAIL_NOT_PREEMPT_RT;
        if (!platform.mlockall_active) host_mask |= RT_QUAL_FAIL_MLOCKALL_INACTIVE;
        if (!platform.rt_priority_active || platform.active_rt_priority < 1 || platform.active_rt_priority > 90) host_mask |= RT_QUAL_FAIL_RT_PRIO_INACTIVE;
    }
    const uint32_t total_mask = timing_mask | host_mask;
    out.failure_mask = total_mask; out.failure_count = PopCount32(total_mask); out.max_allowed_work_ns = max_work_ns;
    out.timing_tier_passed = (timing_mask == 0u);
    out.hard_rt_qualified = gate.require_preempt_rt_host && (total_mask == 0u) &&
                            platform.preempt_rt_detected && platform.mlockall_active && platform.rt_priority_active;
    return out;
}
}  // namespace robotcore::rt
