/**
 * Public clean-room RT virtual-time trajectory tracker for live speed override.
 * Closes M-RT of CHAR-DEBT-03: tracks an immutable JointPtp6Plan in 1 kHz RT
 * under dynamic target_override in [0, 1] (including 0% feed-hold and resume)
 * without heap allocation, exceptions, or bypassing RtCycle / SafetyShield.
 */
#pragma once

#include "robotcore/safety/SafetyConfig.hpp"
#include "robotcore/trajectory/JointPtp6.hpp"
#include <robotcontracts/abi_rt_v1.h>
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::rt {

enum class TrackerStatus : uint8_t {
    OK = 0,
    NOT_INITIALIZED = 1,
    FAULTED = 2,
    INVALID_CONFIG = 3,
    INVALID_PLAN = 4,
    START_MISMATCH = 5,
    INVALID_OVERRIDE = 6,
    INVALID_FEEDBACK = 7,
    FEEDBACK_DIVERGED = 8,
    NUMERICAL_FAULT = 9
};

struct TrackerStepOutput {
    std::array<double, trajectory::PTP6_NUM_JOINTS> target_q{};
    std::array<double, trajectory::PTP6_NUM_JOINTS> target_qd{};
    double virtual_time_s = 0.0;
    double applied_override = 0.0;
    bool finished = false;
    bool valid = false;
};

class RtTrajectoryTracker {
public:
    TrackerStatus Init(const safety::SafetyConfig& safety_cfg,
                       const trajectory::JointPtp6Plan& plan,
                       const std::array<double, trajectory::PTP6_NUM_JOINTS>& start_q_rad,
                       double initial_override = 1.0) noexcept;

    TrackerStatus Step(const std::array<double, trajectory::PTP6_NUM_JOINTS>& fb_q_rad,
                       const std::array<double, trajectory::PTP6_NUM_JOINTS>& fb_qd_rad_s,
                       double target_override,
                       TrackerStepOutput& out) noexcept;

    void Reset() noexcept { *this = RtTrajectoryTracker{}; }
    bool IsInitialized() const noexcept { return initialized_; }
    bool IsFinished() const noexcept { return finished_; }
    bool IsFaulted() const noexcept { return faulted_; }
    double VirtualTimeS() const noexcept { return tau_s_; }
    double CurrentOverride() const noexcept { return alpha_; }

private:
    trajectory::JointPtp6Plan plan_{};
    std::array<double, trajectory::PTP6_NUM_JOINTS> q_min_{}, q_max_{}, qd_max_{}, qdd_max_{};
    std::array<double, trajectory::PTP6_NUM_JOINTS> expected_q_{}, expected_qd_{}, end_q_{};
    double dt_s_ = 0.0, tau_s_ = 0.0, alpha_ = 0.0;
    uint64_t cycle_ns_ = 0, nominal_step_idx_ = 0;
    bool initialized_ = false, finished_ = false, faulted_ = false, lockstep_nominal_ = false;
};

TrackerStatus BuildTrackedCommand(const TrackerStepOutput& step,
                                  uint32_t seq,
                                  uint64_t ts_ns,
                                  RtCommandV1& out_cmd) noexcept;

const char* ToString(TrackerStatus status) noexcept;

static_assert(std::is_trivially_copyable_v<TrackerStatus>);
static_assert(std::is_standard_layout_v<TrackerStatus>);
static_assert(std::is_trivially_copyable_v<TrackerStepOutput>);
static_assert(std::is_standard_layout_v<TrackerStepOutput>);
static_assert(std::is_trivially_copyable_v<RtTrajectoryTracker>);
static_assert(std::is_standard_layout_v<RtTrajectoryTracker>);
static_assert(noexcept(std::declval<RtTrajectoryTracker&>().Init(
    std::declval<const safety::SafetyConfig&>(),
    std::declval<const trajectory::JointPtp6Plan&>(),
    std::declval<const std::array<double, trajectory::PTP6_NUM_JOINTS>&>(), 1.0)));
static_assert(noexcept(std::declval<RtTrajectoryTracker&>().Step(
    std::declval<const std::array<double, trajectory::PTP6_NUM_JOINTS>&>(),
    std::declval<const std::array<double, trajectory::PTP6_NUM_JOINTS>&>(),
    1.0, std::declval<TrackerStepOutput&>())));
static_assert(noexcept(BuildTrackedCommand(std::declval<const TrackerStepOutput&>(), 1u, 1ULL,
                                           std::declval<RtCommandV1&>())));
static_assert(noexcept(ToString(TrackerStatus::OK)));

}  // namespace robotcore::rt
