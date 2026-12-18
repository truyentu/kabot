/**
 * Clean-room KSS §5.11 Tool Payload Envelope Derater & Phase-Locked RT Cycle Timing Window
 * (F030, F045, F047; B18-U1). Fixed-size POD, noexcept, zero-heap (#define EIGEN_NO_MALLOC),
 * zero throw, fail-closed. SafetyShield retains 100% final Hard-RT servo authority.
 * Note: EvaluateToolPayloadEnvelope, AdvancePhaseLockedDeadlineNs, RecordCycleTimingNs are O(1)
 * Hard-RT safe; ComputeCycleTimingStats (stack-only sort of <=512 samples) is for periodic telemetry.
 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::safety {
constexpr std::size_t RT_TIMING_RING_CAPACITY = 512;
enum class PayloadVerdict : uint8_t {
    VALID = 0, INVALID_CONFIG = 1, INVALID_PAYLOAD = 2, MASS_OVERLOAD = 3,
    MOMENT_OVERLOAD = 4, INERTIA_OVERLOAD = 5, NONPHYSICAL_INERTIA = 6
};

struct RatedPayloadEnvelopePod {
    double rated_mass_kg = 10.0, max_radial_moment_nm = 25.0, max_axial_moment_nm = 35.0, max_static_moment_nm = 35.0;
    double max_flange_inertia_kgm2 = 0.80, min_derating_scale = 0.25;
};
struct ToolPayloadPod {
    double mass_kg = 0.0;
    std::array<double, 3> cog_xyz_mm{0.0, 0.0, 0.0}, principal_inertia_kgm2{0.0, 0.0, 0.0};
    bool load_verified = false;
    uint8_t reserved[7]{};
};
struct PayloadEvaluationPod {
    PayloadVerdict verdict = PayloadVerdict::INVALID_CONFIG;
    uint8_t reserved[7]{};
    double radial_cog_mm = 0.0, axial_cog_mm = 0.0;
    double radial_moment_nm = 0.0, axial_moment_nm = 0.0, static_moment_nm = 0.0, effective_flange_inertia_kgm2 = 0.0;
    double utilization_ratio = 0.0, velocity_scale = 0.0, accel_jerk_scale = 0.0;
};
struct RtCycleTimingWindowPod {
    uint64_t target_period_ns = 1000000ULL, total_cycles = 0, overrun_cycles = 0, max_work_ns = 0;
    uint32_t head = 0, count = 0;
    std::array<uint64_t, RT_TIMING_RING_CAPACITY> period_ns{}, jitter_ns{}, work_ns{};
};
struct RtCycleTimingStatsPod {
    uint64_t target_period_ns = 0, total_cycles = 0, overrun_cycles = 0;
    uint64_t min_period_ns = 0, p50_period_ns = 0, p95_period_ns = 0, p99_period_ns = 0, p999_period_ns = 0, max_period_ns = 0;
    uint64_t p99_jitter_ns = 0, max_jitter_ns = 0, p99_work_ns = 0, max_work_ns = 0;
    uint32_t sample_count = 0;
    bool valid = false;
    uint8_t reserved[3]{};
};

const char* ToString(PayloadVerdict verdict) noexcept;
PayloadEvaluationPod EvaluateToolPayloadEnvelope(const RatedPayloadEnvelopePod& env, const ToolPayloadPod& payload) noexcept;
bool InitCycleTimingWindow(RtCycleTimingWindowPod& win, uint64_t target_period_ns) noexcept;
uint64_t AdvancePhaseLockedDeadlineNs(uint64_t prev_deadline_ns, uint64_t target_period_ns, uint64_t now_ns, bool& out_overrun) noexcept;
bool RecordCycleTimingNs(RtCycleTimingWindowPod& win, uint64_t period_ns, uint64_t work_ns, bool deadline_overrun = false) noexcept;
bool ComputeCycleTimingStats(const RtCycleTimingWindowPod& win, RtCycleTimingStatsPod& out) noexcept;

static_assert(std::is_trivially_copyable_v<RatedPayloadEnvelopePod> && std::is_standard_layout_v<RatedPayloadEnvelopePod> &&
              std::is_trivially_copyable_v<ToolPayloadPod> && std::is_standard_layout_v<ToolPayloadPod> &&
              std::is_trivially_copyable_v<PayloadEvaluationPod> && std::is_standard_layout_v<PayloadEvaluationPod> &&
              std::is_trivially_copyable_v<RtCycleTimingWindowPod> && std::is_standard_layout_v<RtCycleTimingWindowPod> &&
              std::is_trivially_copyable_v<RtCycleTimingStatsPod> && std::is_standard_layout_v<RtCycleTimingStatsPod>);
static_assert(noexcept(ToString(PayloadVerdict::VALID)) &&
              noexcept(EvaluateToolPayloadEnvelope(std::declval<const RatedPayloadEnvelopePod&>(), std::declval<const ToolPayloadPod&>())) &&
              noexcept(InitCycleTimingWindow(std::declval<RtCycleTimingWindowPod&>(), 1000000ULL)) &&
              noexcept(AdvancePhaseLockedDeadlineNs(0ULL, 1000000ULL, 0ULL, std::declval<bool&>())) &&
              noexcept(RecordCycleTimingNs(std::declval<RtCycleTimingWindowPod&>(), 0ULL, 0ULL, false)) &&
              noexcept(ComputeCycleTimingStats(std::declval<const RtCycleTimingWindowPod&>(), std::declval<RtCycleTimingStatsPod&>())));
}  // namespace robotcore::safety
