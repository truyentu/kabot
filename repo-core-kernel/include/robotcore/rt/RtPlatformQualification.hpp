/**
 * Clean-room Zero-Heap Hard-RT Platform Activation & Qualification Gate POD (F045, F047, F086; B19-U1).
 * OSADL-safe SCHED_FIFO [1..90] sanitization, monotonic timespec split, POSIX RT probe/activation,
 * and deterministic qualification gate evaluation; preserves PENDING_LINUX_HW honesty on non-RT hosts.
 */
#pragma once
#include "robotcore/safety/PayloadAndCycleTiming.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::rt {
enum RtQualFailureBits : uint32_t {
    RT_QUAL_FAIL_NONE = 0u, RT_QUAL_FAIL_INVALID_GATE = 1u << 0, RT_QUAL_FAIL_INVALID_STATS = 1u << 1,
    RT_QUAL_FAIL_NOT_PREEMPT_RT = 1u << 2, RT_QUAL_FAIL_MLOCKALL_INACTIVE = 1u << 3,
    RT_QUAL_FAIL_RT_PRIO_INACTIVE = 1u << 4, RT_QUAL_FAIL_INSUFFICIENT_SAMPLES = 1u << 5,
    RT_QUAL_FAIL_OVERRUNS_NONZERO = 1u << 6, RT_QUAL_FAIL_JITTER_P99_EXCEEDED = 1u << 7,
    RT_QUAL_FAIL_JITTER_MAX_EXCEEDED = 1u << 8, RT_QUAL_FAIL_WORK_BUDGET_EXCEEDED = 1u << 9
};
struct RtLoopActivationConfigPod {
    int32_t cpu_core = 2, sched_fifo_priority = 80;
    uint32_t stack_prefault_kb = 64;
    bool enable_rt = true;
    uint8_t reserved[3]{};
};
struct RtPlatformInfoPod {
    std::array<char, 16> host_os{};
    std::array<char, 64> kernel_release{};
    int32_t active_rt_priority = 0, pinned_cpu_core = -1;
    uint32_t stack_prefault_bytes = 0;
    bool preempt_rt_detected = false, mlockall_active = false, rt_priority_active = false;
    bool hard_rt_certified = false;  // Always false until EvaluateRtQualificationGate passes on real PREEMPT_RT.
};
struct RtQualificationGatePod {
    uint64_t min_total_cycles = 60000ULL, max_p99_jitter_ns = 50000ULL, max_peak_jitter_ns = 250000ULL;
    double max_work_fraction = 0.50;
    bool require_preempt_rt_host = true;
    uint8_t reserved[7]{};
};
struct RtQualificationVerdictPod {
    uint32_t failure_mask = RT_QUAL_FAIL_INVALID_STATS, failure_count = 1u;
    uint64_t max_allowed_work_ns = 0ULL;
    bool timing_tier_passed = false, hard_rt_qualified = false;
    uint8_t reserved[6]{};
};

RtLoopActivationConfigPod SanitizeRtLoopConfig(const RtLoopActivationConfigPod& raw) noexcept;
bool SplitAbsMonotonicNs(uint64_t abs_ns, int64_t& out_sec, int64_t& out_nsec) noexcept;
RtPlatformInfoPod ProbeRtPlatform() noexcept;
RtPlatformInfoPod ActivateCurrentThreadRt(const RtLoopActivationConfigPod& cfg) noexcept;
RtQualificationVerdictPod EvaluateRtQualificationGate(const RtPlatformInfoPod& platform,
                                                      const safety::RtCycleTimingStatsPod& stats,
                                                      const RtQualificationGatePod& gate) noexcept;

static_assert(std::is_trivially_copyable_v<RtLoopActivationConfigPod> && std::is_standard_layout_v<RtLoopActivationConfigPod> &&
              std::is_trivially_copyable_v<RtPlatformInfoPod> && std::is_standard_layout_v<RtPlatformInfoPod> &&
              std::is_trivially_copyable_v<RtQualificationGatePod> && std::is_standard_layout_v<RtQualificationGatePod> &&
              std::is_trivially_copyable_v<RtQualificationVerdictPod> && std::is_standard_layout_v<RtQualificationVerdictPod>);
static_assert(noexcept(SanitizeRtLoopConfig(std::declval<const RtLoopActivationConfigPod&>())) &&
              noexcept(SplitAbsMonotonicNs(0ULL, std::declval<int64_t&>(), std::declval<int64_t&>())) &&
              noexcept(ProbeRtPlatform()) &&
              noexcept(ActivateCurrentThreadRt(std::declval<const RtLoopActivationConfigPod&>())) &&
              noexcept(EvaluateRtQualificationGate(std::declval<const RtPlatformInfoPod&>(), std::declval<const safety::RtCycleTimingStatsPod&>(), std::declval<const RtQualificationGatePod&>())));
}  // namespace robotcore::rt
