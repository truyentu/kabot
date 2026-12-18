// POD zero-heap synchronized multi-axis (N in [3, 11], rad or SI m) Double-S PTP trajectory.
#pragma once
#include "robotcore/trajectory/JointPtp6.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {

constexpr int PTPN_MIN_JOINTS = 3;
constexpr int PTPN_MAX_JOINTS = safety::MAX_JOINTS;
using PtpNPlanStatus = Ptp6PlanStatus;

struct JointMotionCapN {
    std::array<double, PTPN_MAX_JOINTS> qd_max_rad_s{}, qdd_max_rad_s2{};
};

struct JointMotionLimitsN {
    std::array<double, PTPN_MAX_JOINTS> q_min_rad{}, q_max_rad{}, qd_max_rad_s{}, qdd_max_rad_s2{}, qddd_max_rad_s3{};
    uint64_t cycle_ns = 0;
    double dt_s = 0.0;
    int32_t num_joints = 0;
    bool valid = false;
    uint8_t reserved[3]{};
};

struct JointPtpNRequest {
    std::array<double, PTPN_MAX_JOINTS> q0_rad{}, q1_rad{};
    double plan_speed_scale = 1.0;
    int32_t num_joints = safety::MAX_ROBOT_JOINTS;
    uint8_t reserved[4]{};
};

struct JointPtpNSample {
    std::array<double, PTPN_MAX_JOINTS> q{}, qd{}, qdd{}, qddd{};
};

struct JointPtpNPlan {
    std::array<DoubleSScalarPlan, PTPN_MAX_JOINTS> axes{};
    std::array<double, PTPN_MAX_JOINTS> time_scale{};
    double total_duration = 0.0, dt_s = 0.0, plan_speed_scale = 0.0;
    uint64_t cycle_ns = 0, num_steps = 0;
    int32_t num_joints = 0;
    bool valid = false;
    uint8_t reserved[3]{};
};

LimitsStatus BuildJointMotionLimitsN(const safety::SafetyConfig& safety_cfg,
    const std::array<double, PTPN_MAX_JOINTS>& qddd_max_rad_s3,
    JointMotionLimitsN& out, const JointMotionCapN* optional_cap = nullptr) noexcept;
PtpNPlanStatus PlanJointPtpN(const JointMotionLimitsN& limits, const JointPtpNRequest& req, JointPtpNPlan& out) noexcept;
SampleStatus SampleJointPtpN(const JointPtpNPlan& plan, double t, JointPtpNSample& out) noexcept;
SampleStatus SampleJointPtpNStep(const JointPtpNPlan& plan, uint64_t step_index, JointPtpNSample& out) noexcept;

static_assert(std::is_trivially_copyable_v<JointMotionCapN> && std::is_standard_layout_v<JointMotionCapN> &&
              std::is_trivially_copyable_v<JointMotionLimitsN> && std::is_standard_layout_v<JointMotionLimitsN> &&
              std::is_trivially_copyable_v<JointPtpNRequest> && std::is_standard_layout_v<JointPtpNRequest> &&
              std::is_trivially_copyable_v<JointPtpNSample> && std::is_standard_layout_v<JointPtpNSample> &&
              std::is_trivially_copyable_v<JointPtpNPlan> && std::is_standard_layout_v<JointPtpNPlan>);
static_assert(noexcept(BuildJointMotionLimitsN(std::declval<const safety::SafetyConfig&>(),
    std::declval<const std::array<double, PTPN_MAX_JOINTS>&>(), std::declval<JointMotionLimitsN&>(), nullptr)) &&
    noexcept(PlanJointPtpN(std::declval<const JointMotionLimitsN&>(), std::declval<const JointPtpNRequest&>(), std::declval<JointPtpNPlan&>())) &&
    noexcept(SampleJointPtpN(std::declval<const JointPtpNPlan&>(), 0.0, std::declval<JointPtpNSample&>())) &&
    noexcept(SampleJointPtpNStep(std::declval<const JointPtpNPlan&>(), 0, std::declval<JointPtpNSample&>())));

}  // namespace robotcore::trajectory
