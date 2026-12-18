// Fixed-capacity 4096-milestone #BSTEP BackwardTraceRingBuffer enforcing KUKA KSS 8.3
// 5 backward safety invariants, 4 red-arrow UI states, and 5 silent clears (ADR-008, B21-U3).
#pragma once
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace robotcontroller::exec {

inline constexpr std::size_t kBackwardTraceCapacity = 4096u;
inline constexpr uint64_t kMaxBstepDeadmanLeaseNs = 250000000ULL;
inline constexpr double kMaxBstepT1SpeedMmS = 250.0;

enum class BstepStatus : uint8_t {
    OK = 0, EMPTY_TRACE = 1, MODE_FORBIDDEN = 2, ARC_ACTIVE_FORBIDDEN = 3,
    WARNING_ACK_REQUIRED = 4, DEADMAN_LEASE_EXPIRED = 5, SPEED_LIMIT_EXCEEDED = 6,
    INVALID_ARGUMENT = 7, AT_TRACE_START = 8, BCO_REQUIRED = 9
};
enum class BstepArrowState : uint8_t {
    HIDDEN = 0, READY_AT_LINE = 1, ACTIVE_RETRACING = 2, BLOCKED_BCO_REQUIRED = 3
};
enum class SilentClearReason : uint8_t {
    PROGRAM_EDIT = 0, TOOL_OR_BASE_CHANGE = 1, ROBOT_MODEL_CHANGE = 2,
    MODE_TO_AUTO_OR_EXT = 3, PROGRAM_RESET = 4
};
const char* ToString(BstepStatus s) noexcept;
const char* ToString(BstepArrowState s) noexcept;
const char* ToString(SilentClearReason r) noexcept;

struct BackwardMilestonePod {
    double q_rad[11]{};
    double cum_arc_mm = 0.0;
    SourceSpanPod span{};
};
static_assert(std::is_standard_layout_v<BackwardMilestonePod> && std::is_trivially_copyable_v<BackwardMilestonePod>);

struct BackwardTraceSnapshot {
    SourceSpanPod active_span{};
    BstepArrowState arrow_state = BstepArrowState::HIDDEN;
    SilentClearReason last_clear_reason = SilentClearReason::PROGRAM_RESET;
    std::size_t milestone_count = 0, cursor_offset = 0;
    uint64_t clear_count = 0, lease_expiry_ns = 0;
    bool warning_acknowledged = false, lease_active = false, bco_required_for_forward = false;
};

struct BackwardStepOutput {
    std::array<double, 11> q_cmd{};
    std::array<double, 11> qd_cmd{};
    SourceSpanPod active_span{};
    uint64_t mutated_io_mask64 = 0ULL;  // Invariant: always 0 (geometry-only #BSTEP).
    bool exact_stop_reached = false, bco_latched = false;
};

class BackwardTraceRingBuffer {
public:
    BackwardTraceRingBuffer() noexcept = default;
    void ConfigureSpacing(double min_arc_spacing_mm) noexcept;
    void SilentClear(SilentClearReason reason) noexcept;
    void NotifyOperationMode(jobs::OperationMode mode) noexcept;
    void AcknowledgeBackwardWarning(bool ack) noexcept { warning_acked_ = ack; UpdateArrowState(false); }
    BstepStatus RenewDeadmanLease(uint64_t now_ns, uint64_t requested_lease_ns) noexcept;
    void ReleaseDeadman() noexcept;
    void AcknowledgeExplicitBco(const SourceSpanPod& span) noexcept;
    bool CanStartForward() const noexcept { return !bco_required_; }

    bool RecordForwardMilestone(const std::array<double, 11>& q11, double step_arc_mm,
                                const SourceSpanPod& span, bool force_exact = false) noexcept;
    BstepStatus ValidateBackwardStepPreconditions(const robotcore::safety::SafetyConfig& safety_cfg,
        jobs::OperationMode mode, bool arc_is_off, double requested_speed_mm_s,
        const std::array<double, 11>& current_q11) const noexcept;
    BstepStatus StepBackward1ms(const robotcore::safety::SafetyConfig& safety_cfg,
        jobs::OperationMode mode, bool arc_is_off, uint64_t now_ns, double requested_speed_mm_s,
        bool single_statement_stop, const std::array<double, 11>& current_q11, BackwardStepOutput& out) noexcept;

    BackwardTraceSnapshot Snapshot(uint64_t now_ns = 0ULL) const noexcept;
    std::size_t Size() const noexcept { return count_; }

private:
    const BackwardMilestonePod& AtLogical(std::size_t idx) const noexcept;
    void UpdateArrowState(bool retracing) noexcept;
    void ResetBstepDynamics() noexcept;

    std::array<BackwardMilestonePod, kBackwardTraceCapacity> ring_{};
    std::array<double, 11> bstep_prev_q_{}, bstep_prev_qd_{};
    std::size_t head_ = 0, count_ = 0, cursor_ = 0;
    double min_spacing_mm_ = 0.5, total_arc_mm_ = 0.0, last_recorded_arc_mm_ = -1.0e9, bstep_u_ = 0.0;
    uint64_t lease_expiry_ns_ = 0ULL, clear_count_ = 0ULL;
    SourceSpanPod active_span_{};
    BstepArrowState arrow_state_ = BstepArrowState::HIDDEN;
    SilentClearReason last_clear_reason_ = SilentClearReason::PROGRAM_RESET;
    bool warning_acked_ = false, lease_active_ = false, bco_required_ = false, u_initialized_ = false, bstep_motion_active_ = false;
};
}  // namespace robotcontroller::exec
