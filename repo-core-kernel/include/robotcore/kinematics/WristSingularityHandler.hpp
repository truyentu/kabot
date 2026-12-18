/**
 * Public 2-level Adaptive Spherical-Wrist Singularity Handler (J5 near 0 rad).
 * Inspired by legacy WristSingularityHandler (KUKA/ABB/FANUC joint-space J4/J6 blend),
 * normalized to radians as an immutable POD snapshot, noexcept, zero-heap, fail-closed.
 * Geometric wrist-interpolation helper only — final velocity, acceleration, and
 * singularity safety authority remains exclusively with RtCycle and SafetyShield.
 */
#pragma once
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {

constexpr double DEFAULT_WRIST_SINGULARITY_THRESHOLD_RAD = 10.0 * DEG_TO_RAD;

enum class WristSingularityStatus : uint8_t {
    OK = 0,
    INVALID_THRESHOLD = 1,
    INVALID_JOINTS = 2,
    INVALID_PARAMETER = 3,
    INVALID_PLAN = 4
};

struct WristSingularityPlan {
    double threshold_rad = DEFAULT_WRIST_SINGULARITY_THRESHOLD_RAD;
    double start_j4_rad = 0.0, start_j5_rad = 0.0, start_j6_rad = 0.0;
    double end_j4_rad = 0.0, end_j5_rad = 0.0, end_j6_rad = 0.0;
    bool active = false;
    bool mid_segment = false;
    bool valid = false;
};

// Returns true iff q_rad and threshold_rad are valid and |q_rad[4]| < threshold_rad.
bool IsWristSingular(const std::array<double, MAX_ROBOT_JOINTS>& q_rad,
                     double threshold_rad = DEFAULT_WRIST_SINGULARITY_THRESHOLD_RAD) noexcept;

// Level 1 (start-pose only): activates full-segment J4/J6 joint-space interpolation if |start_q[4]| < threshold_rad.
WristSingularityStatus PrepareWristSingularity(
    const std::array<double, MAX_ROBOT_JOINTS>& start_q_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& end_q_rad,
    WristSingularityPlan& out,
    double threshold_rad = DEFAULT_WRIST_SINGULARITY_THRESHOLD_RAD) noexcept;

// Level 2 (adaptive): activates if start or end has |J5| < threshold_rad or J5 crosses 0 mid-segment.
WristSingularityStatus PrepareWristSingularityAdaptive(
    const std::array<double, MAX_ROBOT_JOINTS>& start_q_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& end_q_rad,
    WristSingularityPlan& out,
    double threshold_rad = DEFAULT_WRIST_SINGULARITY_THRESHOLD_RAD) noexcept;

// Returns blend weight in [0, 1] at normalized parameter u in [0, 1] (0.0 on inactive or invalid input).
double ComputeWristBlendFactor(const WristSingularityPlan& plan, double u) noexcept;

// Returns true iff override modifies J4/J6 at parameter u in [0, 1].
bool ShouldApplyWristOverride(const WristSingularityPlan& plan, double u) noexcept;

// Applies Level 1 or Level 2 J4/J6 override at u in [0, 1]. Non-OK leaves in_out_q_rad unchanged.
WristSingularityStatus ApplyWristSingularityOverride(
    const WristSingularityPlan& plan, double u,
    std::array<double, MAX_ROBOT_JOINTS>& in_out_q_rad) noexcept;

const char* ToString(WristSingularityStatus status) noexcept;

static_assert(std::is_trivially_copyable_v<WristSingularityPlan>);
static_assert(std::is_standard_layout_v<WristSingularityPlan>);
static_assert(noexcept(IsWristSingular(std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>())));
static_assert(noexcept(PrepareWristSingularity(
    std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(),
    std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(),
    std::declval<WristSingularityPlan&>())));
static_assert(noexcept(PrepareWristSingularityAdaptive(
    std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(),
    std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(),
    std::declval<WristSingularityPlan&>())));
static_assert(noexcept(ComputeWristBlendFactor(std::declval<const WristSingularityPlan&>(), 0.0)));
static_assert(noexcept(ShouldApplyWristOverride(std::declval<const WristSingularityPlan&>(), 0.0)));
static_assert(noexcept(ApplyWristSingularityOverride(
    std::declval<const WristSingularityPlan&>(), 0.0,
    std::declval<std::array<double, MAX_ROBOT_JOINTS>&>())));
static_assert(noexcept(ToString(WristSingularityStatus::OK)));

}  // namespace robotcore::kinematics
