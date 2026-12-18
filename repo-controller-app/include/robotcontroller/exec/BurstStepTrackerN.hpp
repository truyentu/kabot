// Unified 3..11-Axis BurstStepTrackerN consuming <=256-sample POD sliding windows (C05)
// with 0 step-time heap, monotonic tau(t) override scaling, and KUKA STOP 2 on-path brake (B21-U3).
#pragma once
#include "robotcontroller/exec/BackwardTraceRingBuffer.hpp"
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include <robotcore/rt/RtTrajectoryTrackerN.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace robotcontroller::exec {

inline constexpr std::size_t kBurstWindowCapacity = 256u;

enum class BurstTrackerStatus : uint8_t {
    OK = 0, UNINITIALIZED = 1, INVALID_ARGUMENT = 2, WINDOW_OVERFLOW = 3,
    NON_FINITE_SAMPLE = 4, JOINT_LIMIT_EXCEEDED = 5, WINDOW_STARVED = 6
};
const char* ToString(BurstTrackerStatus s) noexcept;

struct BurstTrajectorySamplePod {
    double q_rad[11]{};
    double qd_rad_s[11]{};
    double qdd_rad_s2[11]{};
    double path_s_mm = 0.0;
    uint64_t trigger_set_mask64 = 0ULL;
    uint64_t trigger_clr_mask64 = 0ULL;
    int16_t arc_switch_idx = -1;
    SourceSpanPod span{};
};
static_assert(std::is_standard_layout_v<BurstTrajectorySamplePod> && std::is_trivially_copyable_v<BurstTrajectorySamplePod>);

struct PosRetSnapshot {
    std::array<double, 11> q_rad{};
    double tau_samples = 0.0, path_s_mm = 0.0;
    SourceSpanPod span{};
    bool valid = false;
};

class BurstStepTrackerN {
public:
    BurstStepTrackerN() noexcept = default;
    BurstTrackerStatus Init(const robotcore::safety::SafetyConfig& safety_cfg,
                            const std::array<double, 11>& start_q11, bool is_t1_compatible,
                            double initial_override, BackwardTraceRingBuffer* trace_buf = nullptr) noexcept;
    void Reset() noexcept;

    BurstTrackerStatus PushWindowSamples(const BurstTrajectorySamplePod* samples, std::size_t count,
                                         bool is_final_batch) noexcept;
    void TriggerStop2Brake() noexcept;
    bool ResumeFromStop2() noexcept;

    robotcore::rt::TrackerStatus Step(const std::array<double, 11>& fb_q11,
                                      const std::array<double, 11>& fb_qd11,
                                      double target_override,
                                      robotcore::rt::TrackerStepOutputN& out) noexcept;

    bool IsInitialized() const noexcept { return initialized_; }
    bool IsT1Compatible() const noexcept { return is_t1_compatible_; }
    bool IsFinished() const noexcept { return finished_; }
    bool IsFinalBatchPushed() const noexcept { return final_batch_; }
    bool IsStop2Braking() const noexcept { return stop2_requested_; }
    bool IsStop2Settled() const noexcept { return stop2_settled_; }
    std::size_t WindowCount() const noexcept { return win_count_; }
    std::size_t AvailableWindowSlots() const noexcept { return kBurstWindowCapacity - win_count_; }
    double CurrentTau() const noexcept { return tau_; }
    uint64_t DigitalOutStateMask64() const noexcept { return out_mask64_; }
    const std::array<double, 11>& StartJoints() const noexcept { return start_q_; }
    const SourceSpanPod& ActiveSpan() const noexcept { return active_span_; }
    const PosRetSnapshot& PosRet() const noexcept { return pos_ret_; }

private:
    const BurstTrajectorySamplePod& WinAt(std::size_t offset) const noexcept;
    void EvictConsumedSamples() noexcept;

    std::array<BurstTrajectorySamplePod, kBurstWindowCapacity> window_{};
    robotcore::safety::SafetyConfig safety_{};
    BackwardTraceRingBuffer* trace_buf_ = nullptr;
    std::array<double, 11> start_q_{}, prev_cmd_q_{}, prev_cmd_qd_{};
    PosRetSnapshot pos_ret_{};
    SourceSpanPod active_span_{};
    std::size_t win_head_ = 0, win_count_ = 0, base_global_idx_ = 0, last_trig_idx_ = 0;
    double dt_s_ = 0.001, tau_ = 0.0, alpha_ = 0.0, last_path_s_mm_ = 0.0;
    uint64_t out_mask64_ = 0ULL;
    bool initialized_ = false, is_t1_compatible_ = false, final_batch_ = false;
    bool stop2_requested_ = false, stop2_settled_ = false, finished_ = false, trig_init_ = false;
};
}  // namespace robotcontroller::exec
