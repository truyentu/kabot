// POD zero-heap 1 kHz hard-RT virtual-time trajectory tracker for N in [6, 11] axes (B14-U3).
#pragma once
#include "robotcore/rt/RtTrajectoryTracker.hpp"
#include "robotcore/trajectory/JointPtpN.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::rt {

struct TrackerStepOutputN {
    std::array<double, safety::MAX_JOINTS> target_q{}, target_qd{};
    double virtual_time_s = 0.0, applied_override = 0.0;
    int32_t num_joints = 0;
    bool finished = false, valid = false;
    uint8_t reserved[2]{};
};

class RtTrajectoryTrackerN {
public:
    TrackerStatus Init(const safety::SafetyConfig& safety_cfg, const trajectory::JointPtpNPlan& plan,
                       const std::array<double, safety::MAX_JOINTS>& start_q_rad, double initial_override = 1.0) noexcept;
    TrackerStatus Step(const std::array<double, safety::MAX_JOINTS>& fb_q_rad,
                       const std::array<double, safety::MAX_JOINTS>& fb_qd_rad_s,
                       double target_override, TrackerStepOutputN& out) noexcept;
    void Reset() noexcept { *this = RtTrajectoryTrackerN{}; }
    bool IsInitialized() const noexcept { return initialized_; }
    bool IsFinished() const noexcept { return finished_; }
    bool IsFaulted() const noexcept { return faulted_; }
    int32_t NumJoints() const noexcept { return num_joints_; }
    double VirtualTimeS() const noexcept { return tau_s_; }
    double CurrentOverride() const noexcept { return alpha_; }

private:
    trajectory::JointPtpNPlan plan_{};
    std::array<double, safety::MAX_JOINTS> q_min_{}, q_max_{}, qd_max_{}, qdd_max_{};
    std::array<double, safety::MAX_JOINTS> expected_q_{}, expected_qd_{}, end_q_{};
    double dt_s_ = 0.0, tau_s_ = 0.0, alpha_ = 0.0;
    uint64_t cycle_ns_ = 0, nominal_step_idx_ = 0;
    int32_t num_joints_ = 0;
    bool initialized_ = false, finished_ = false, faulted_ = false, lockstep_nominal_ = false;
};

TrackerStatus BuildTrackedCommandN(const TrackerStepOutputN& step, uint32_t seq, uint64_t ts_ns, RtCommandV1& out_cmd) noexcept;

static_assert(std::is_trivially_copyable_v<TrackerStepOutputN> && std::is_standard_layout_v<TrackerStepOutputN> &&
              std::is_trivially_copyable_v<RtTrajectoryTrackerN> && std::is_standard_layout_v<RtTrajectoryTrackerN>);
static_assert(noexcept(std::declval<RtTrajectoryTrackerN&>().Init(
    std::declval<const safety::SafetyConfig&>(), std::declval<const trajectory::JointPtpNPlan&>(),
    std::declval<const std::array<double, safety::MAX_JOINTS>&>(), 1.0)) &&
    noexcept(std::declval<RtTrajectoryTrackerN&>().Step(
        std::declval<const std::array<double, safety::MAX_JOINTS>&>(),
        std::declval<const std::array<double, safety::MAX_JOINTS>&>(), 1.0, std::declval<TrackerStepOutputN&>())) &&
    noexcept(BuildTrackedCommandN(std::declval<const TrackerStepOutputN&>(), 1u, 1ULL, std::declval<RtCommandV1&>())));

}  // namespace robotcore::rt
