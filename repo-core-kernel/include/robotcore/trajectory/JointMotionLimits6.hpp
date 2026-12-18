/**
 * Public validated 6-axis joint motion limits snapshot for M-TRJ.
 * Derives q/qd/qdd/cycle_ns from SafetyConfig; requires explicit positive qddd_max
 * (zero hardcoded defaults). Rejects optional_cap exceeding SafetyConfig bounds.
 */
#pragma once
#include "robotcore/safety/SafetyConfig.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {

constexpr int PTP6_NUM_JOINTS = 6;
static_assert(PTP6_NUM_JOINTS <= safety::MAX_JOINTS);

enum class LimitsStatus : uint8_t {
    OK = 0, UNSUPPORTED_JOINT_COUNT = 1, INVALID_CYCLE = 2,
    INVALID_SAFETY_CONFIG = 3, INVALID_JERK_LIMITS = 4,
    INVALID_CAP = 5, CAP_EXCEEDS_SAFETY = 6
};

struct JointMotionCap6 {
    std::array<double, PTP6_NUM_JOINTS> qd_max_rad_s{}, qdd_max_rad_s2{};
};

struct JointMotionLimits6 {
    std::array<double, PTP6_NUM_JOINTS> q_min_rad{}, q_max_rad{}, qd_max_rad_s{}, qdd_max_rad_s2{}, qddd_max_rad_s3{};
    uint64_t cycle_ns = 0;
    double dt_s = 0.0;
    bool valid = false;
};

LimitsStatus BuildJointMotionLimits6(const safety::SafetyConfig& safety_cfg,
                                     const std::array<double, PTP6_NUM_JOINTS>& qddd_max_rad_s3,
                                     JointMotionLimits6& out,
                                     const JointMotionCap6* optional_cap = nullptr) noexcept;
const char* ToString(LimitsStatus status) noexcept;

static_assert(std::is_trivially_copyable_v<JointMotionCap6>);
static_assert(std::is_trivially_copyable_v<JointMotionLimits6>);
static_assert(std::is_standard_layout_v<JointMotionCap6>);
static_assert(std::is_standard_layout_v<JointMotionLimits6>);
static_assert(noexcept(BuildJointMotionLimits6(std::declval<const safety::SafetyConfig&>(),
                                               std::declval<const std::array<double, PTP6_NUM_JOINTS>&>(),
                                               std::declval<JointMotionLimits6&>(), nullptr)));
static_assert(noexcept(ToString(LimitsStatus::OK)));

}  // namespace robotcore::trajectory
