/**
 * Public clean-room 6-axis joint-space synchronized PTP trajectory (rest-to-rest).
 * plan_speed_scale in (0, 1] belongs to M-TRJ (under HARD_REJECT, apply a small
 * discretization margin such as <= 0.99 or JointMotionCap6); RtCommandV1 must set
 * override_pct = 1.0f, and every cycle remains subject to SafetyShield.
 */
#pragma once
#include "robotcore/trajectory/DoubleSScalar.hpp"
#include "robotcore/trajectory/JointMotionLimits6.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {

enum class Ptp6PlanStatus : uint8_t {
    OK = 0, INVALID_LIMITS = 1, INVALID_SPEED_SCALE = 2, INVALID_INPUT = 3,
    OUT_OF_JOINT_LIMITS = 4, AXIS_PLAN_FAILED = 5, STEP_COUNT_OVERFLOW = 6, NUMERICAL_FAULT = 7
};

struct JointPtp6Request {
    std::array<double, PTP6_NUM_JOINTS> q0_rad{}, q1_rad{};
    double plan_speed_scale = 1.0;
};

struct JointPtp6Sample {
    std::array<double, PTP6_NUM_JOINTS> q{}, qd{}, qdd{}, qddd{};
};

struct JointPtp6Plan {
    std::array<DoubleSScalarPlan, PTP6_NUM_JOINTS> axes{};
    std::array<double, PTP6_NUM_JOINTS> time_scale{};
    double total_duration = 0.0, dt_s = 0.0, plan_speed_scale = 0.0;
    uint64_t cycle_ns = 0, num_steps = 0;
    bool valid = false;
};

Ptp6PlanStatus PlanJointPtp6(const JointMotionLimits6& limits, const JointPtp6Request& req, JointPtp6Plan& out) noexcept;
SampleStatus SampleJointPtp6(const JointPtp6Plan& plan, double t, JointPtp6Sample& out) noexcept;
SampleStatus SampleJointPtp6Step(const JointPtp6Plan& plan, uint64_t step_index, JointPtp6Sample& out) noexcept;
const char* ToString(Ptp6PlanStatus status) noexcept;

static_assert(std::is_trivially_copyable_v<JointPtp6Request>);
static_assert(std::is_trivially_copyable_v<JointPtp6Sample>);
static_assert(std::is_trivially_copyable_v<JointPtp6Plan>);
static_assert(std::is_standard_layout_v<JointPtp6Request>);
static_assert(std::is_standard_layout_v<JointPtp6Sample>);
static_assert(std::is_standard_layout_v<JointPtp6Plan>);
static_assert(noexcept(PlanJointPtp6(std::declval<const JointMotionLimits6&>(),
                                     std::declval<const JointPtp6Request&>(), std::declval<JointPtp6Plan&>())));
static_assert(noexcept(SampleJointPtp6(std::declval<const JointPtp6Plan&>(), 0.0, std::declval<JointPtp6Sample&>())));
static_assert(noexcept(SampleJointPtp6Step(std::declval<const JointPtp6Plan&>(), 0, std::declval<JointPtp6Sample&>())));
static_assert(noexcept(ToString(Ptp6PlanStatus::OK)));

}  // namespace robotcore::trajectory
