// Non-RT virtual-time Hermite discrete trajectory executor & TWA/DLS Cartesian jog planner (B13-U5).
// All generated setpoints still pass through RtCycle::Prepare and SafetyShield every 1 kHz cycle.
#pragma once

#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/rt/RtTrajectoryTracker.hpp>
#include <robotcore/trajectory/JointMotionLimits6.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robotcontroller::jobs {

enum class MotionStatus : uint8_t;

struct DiscreteStepTrajectory {
    std::vector<std::array<double, 6>> q_steps;
    std::vector<std::array<double, 6>> qd_steps;
    std::array<double, 6> start_q{};
    uint64_t cycle_ns = 1000000ULL;
    bool is_t1_compatible = false;
    bool valid = false;
};

struct TwaJogDiagnostics {
    double max_ps_index = 0.0;
    double min_velocity_scale = 1.0;
    double max_tcp_speed_mm_s = 0.0;
    double max_wrist_step_rad = 0.0;
    std::size_t singularity_steps = 0;
    std::size_t dls_steps = 0;
};

MotionStatus ValidateDiscreteTrajectoryForMode(
    const robotcore::config::RobotPackage& pkg, const DiscreteStepTrajectory& traj,
    const std::array<double, 6>& current_q, bool is_t1_mode) noexcept;

MotionStatus PlanTwaCartesianJog(
    const robotcore::config::RobotPackage& pkg, const robotcore::trajectory::JointMotionLimits6& t1_limits,
    const std::array<double, 6>& start_q, double dx_mm, double dy_mm, double dz_mm,
    double speed_scale, DiscreteStepTrajectory& out_traj, TwaJogDiagnostics* out_diag = nullptr);

MotionStatus BuildResumedDiscreteTrajectory(
    const robotcore::config::RobotPackage& pkg, const robotcore::trajectory::JointMotionLimits6& lim,
    const DiscreteStepTrajectory& src, const std::array<double, 6>& paused_q,
    std::size_t resume_step_idx, bool is_t1_mode, DiscreteStepTrajectory& out_traj);

class ContinuousMotionExecutor {
public:
    robotcore::rt::TrackerStatus Init(
        const robotcore::safety::SafetyConfig& safety_cfg, DiscreteStepTrajectory traj,
        const std::array<double, 6>& start_q_rad, double initial_override = 1.0,
        double initial_tau_s = 0.0) noexcept;

    robotcore::rt::TrackerStatus Step(
        const std::array<double, 6>& fb_q_rad, const std::array<double, 6>& fb_qd_rad_s,
        double target_override, robotcore::rt::TrackerStepOutput& out) noexcept;

    void Reset() noexcept;
    bool IsInitialized() const noexcept { return initialized_; }
    bool IsFinished() const noexcept { return finished_; }
    bool IsFaulted() const noexcept { return faulted_; }
    double VirtualTimeS() const noexcept { return tau_s_; }
    double CurrentOverride() const noexcept { return alpha_; }
    std::size_t RemainingStepIndex() const noexcept;

private:
    DiscreteStepTrajectory traj_{};
    std::array<double, 6> q_min_{}, q_max_{}, qd_max_{}, qdd_max_{};
    std::array<double, 6> expected_q_{}, expected_qd_{}, end_q_{};
    double dt_s_ = 0.0, total_duration_s_ = 0.0, tau_s_ = 0.0, alpha_ = 0.0;
    std::size_t nominal_idx_ = 0;
    bool initialized_ = false, finished_ = false, faulted_ = false, lockstep_ = false;
};

}  // namespace robotcontroller::jobs
