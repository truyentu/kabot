/**
 * Companion dynamic safety limits POD (j_max[11], braking_margin_scale >= 1.0)
 * and exact jerk-limited stopping distance/envelope (ADR-009/ADR-011).
 * Preserves SafetyConfig ABI (sizeof == 792) with zero heap / zero throw.
 */
#pragma once
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>
#include "robotcore/safety/SafetyConfig.hpp"

namespace robotcore::config { struct RobotPackage; }

namespace robotcore::safety {

constexpr int DYNAMIC_LIMITS_MIN_JOINTS = 3;

enum class DynamicLimitsStatus : uint8_t {
    OK = 0, INVALID_SAFETY_CONFIG = 1, MISSING_JERK_LIMITS = 2,
    INVALID_JERK_LIMITS = 3, INVALID_MARGIN_SCALE = 4,
    INVALID_INPUT = 5, NUMERICAL_OVERFLOW = 6
};

const char* ToString(DynamicLimitsStatus status) noexcept;

struct SafetyDynamicLimitsPod {
    std::array<double, MAX_JOINTS> j_max{};  // rad/s^3 (REVOLUTE) or SI m/s^3 (PRISMATIC)
    double braking_margin_scale = 1.0;       // Finite, >= 1.0
    int32_t num_joints = 0;                  // [3, MAX_JOINTS]; j_max[num_joints..10] == 0.0
    uint8_t enabled = 0;                     // 1 if validated & active, 0 otherwise
    uint8_t reserved[3]{};                   // MUST be 0
};

struct JerkStoppingEnvelopePod {
    double stopping_distance = 0.0;  // Conservative peak excursion >= 0 (scaled by margin)
    double stopping_time_s = 0.0;    // Exact braking duration >= 0 [s]
    double final_delta_q = 0.0;      // Signed displacement to final rest (v=0, a=0)
    double min_delta_q = 0.0;        // Minimum signed excursion <= 0 along stop (scaled)
    double max_delta_q = 0.0;        // Maximum signed excursion >= 0 along stop (scaled)
};

bool IsValidSafetyDynamicLimits(const SafetyConfig& cfg, const SafetyDynamicLimitsPod& limits) noexcept;

DynamicLimitsStatus BuildSafetyDynamicLimits(
    const SafetyConfig& cfg, const std::array<double, MAX_JOINTS>& j_max,
    SafetyDynamicLimitsPod& out, double braking_margin_scale = 1.0) noexcept;

DynamicLimitsStatus BuildSafetyDynamicLimits(
    const config::RobotPackage& pkg, SafetyDynamicLimitsPod& out,
    double braking_margin_scale = 1.0) noexcept;

bool ComputeJerkLimitedStoppingEnvelope(
    double v0, double a0, double a_max, double j_max,
    double braking_margin_scale, JerkStoppingEnvelopePod& out) noexcept;

bool ComputeJerkLimitedStoppingDistance(
    double v0, double a0, double a_max, double j_max,
    double braking_margin_scale, double& out_distance) noexcept;

static_assert(std::is_trivially_copyable_v<SafetyDynamicLimitsPod> &&
              std::is_standard_layout_v<SafetyDynamicLimitsPod> &&
              sizeof(SafetyDynamicLimitsPod) == 104 && alignof(SafetyDynamicLimitsPod) == 8);
static_assert(std::is_trivially_copyable_v<JerkStoppingEnvelopePod> &&
              std::is_standard_layout_v<JerkStoppingEnvelopePod> &&
              sizeof(JerkStoppingEnvelopePod) == 40 && alignof(JerkStoppingEnvelopePod) == 8);
static_assert(noexcept(IsValidSafetyDynamicLimits(std::declval<const SafetyConfig&>(), std::declval<const SafetyDynamicLimitsPod&>())) &&
              noexcept(BuildSafetyDynamicLimits(std::declval<const SafetyConfig&>(), std::declval<const std::array<double, MAX_JOINTS>&>(), std::declval<SafetyDynamicLimitsPod&>(), 1.0)) &&
              noexcept(BuildSafetyDynamicLimits(std::declval<const config::RobotPackage&>(), std::declval<SafetyDynamicLimitsPod&>(), 1.0)) &&
              noexcept(ComputeJerkLimitedStoppingEnvelope(0.0, 0.0, 1.0, 1.0, 1.0, std::declval<JerkStoppingEnvelopePod&>())) &&
              noexcept(ComputeJerkLimitedStoppingDistance(0.0, 0.0, 1.0, 1.0, 1.0, std::declval<double&>())));

}  // namespace robotcore::safety
