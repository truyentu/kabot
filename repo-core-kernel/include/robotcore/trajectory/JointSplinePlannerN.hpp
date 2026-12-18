/**
 * Clean-room POD C2 Multi-Axis Joint Spline (PTP_SPLINE / SPTP), $EX_AX_IGNORE & KUKA STOP 2
 * Path-Maintaining Controlled Braking (F013, F017, F018, F076; B19-U1).
 * Zero-heap (#define EIGEN_NO_MALLOC), noexcept, fail-closed; SafetyShield retains Hard-RT authority.
 */
#pragma once
#include "robotcore/trajectory/CartesianSplineInterpolator.hpp"
#include "robotcore/trajectory/JointPtpN.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {
enum class JointSplineStatus : uint8_t {
    OK = 0, INVALID_LIMITS = 1, INVALID_INPUT = 2, OUT_OF_JOINT_LIMITS = 3,
    DEGENERATE_KNOTS = 4, INFEASIBLE_PROFILE = 5, NUMERICAL_FAULT = 6
};
struct JointSplineRequestN {
    std::array<std::array<double, PTPN_MAX_JOINTS>, MAX_SPLINE_KNOTS> q_knots_rad{};
    std::array<double, MAX_SPLINE_SEGMENTS> segment_time_block_s{};
    double plan_speed_scale = 1.0, accel_jerk_scale = 1.0, min_total_duration_s = 0.0;
    int32_t num_joints = safety::MAX_ROBOT_JOINTS;
    uint8_t knot_count = 0, external_axis_ignore_mask = 0;
    bool use_time_blocks = false;
    uint8_t arm_dof = 0;  // 0 = legacy default (min(6, num_joints)); else explicit [3, 7]
};
struct JointSplineSegmentPodN {
    double u0 = 0.0, u1 = 0.0;
    std::array<double, PTPN_MAX_JOINTS> q0_rad{}, q1_rad{}, m0{}, m1{};
};
struct JointSplinePlanN {
    std::array<JointSplineSegmentPodN, MAX_SPLINE_SEGMENTS> segments{};
    std::array<double, PTPN_MAX_JOINTS> q_min_rad{}, q_max_rad{}, qd_cap_rad_s{}, qdd_cap_rad_s2{}, qddd_cap_rad_s3{};
    DoubleSScalarPlan u_profile{};
    double total_param_u = 0.0, total_duration_s = 0.0, dt_s = 0.0;
    double max_u_dot = 0.0, max_u_ddot = 0.0, max_u_dddot = 0.0;
    uint64_t cycle_ns = 0, num_steps = 0;
    int32_t num_joints = 0;
    uint8_t segment_count = 0, external_axis_ignore_mask = 0;
    bool valid = false;
    uint8_t arm_dof = 0;
};
struct PathMaintainingBrakeStateN {
    double u = 0.0, u_dot = 0.0, u_ddot = 0.0;
    uint64_t brake_steps = 0;
    bool active = false, standstill_reached = false;
    uint8_t reserved[6]{};
};

const char* ToString(JointSplineStatus status) noexcept;
JointSplineStatus PlanJointSplineN(const JointMotionLimitsN& limits, const JointSplineRequestN& req, JointSplinePlanN& out) noexcept;
SampleStatus EvaluateJointSplineAtParamN(const JointSplinePlanN& plan, double u, std::array<double, PTPN_MAX_JOINTS>& out_q,
                                         std::array<double, PTPN_MAX_JOINTS>* out_dq_du = nullptr,
                                         std::array<double, PTPN_MAX_JOINTS>* out_d2q_du2 = nullptr) noexcept;
SampleStatus SampleJointSplineN(const JointSplinePlanN& plan, double t_s, JointPtpNSample& out) noexcept;
SampleStatus InitPathMaintainingBrakeN(const JointSplinePlanN& plan, double trigger_t_s, PathMaintainingBrakeStateN& out_state) noexcept;
SampleStatus StepPathMaintainingBrakeN(const JointSplinePlanN& plan, PathMaintainingBrakeStateN& io_state, JointPtpNSample& out_sample) noexcept;

static_assert(std::is_trivially_copyable_v<JointSplineRequestN> && std::is_standard_layout_v<JointSplineRequestN> &&
              std::is_trivially_copyable_v<JointSplineSegmentPodN> && std::is_standard_layout_v<JointSplineSegmentPodN> &&
              std::is_trivially_copyable_v<JointSplinePlanN> && std::is_standard_layout_v<JointSplinePlanN> &&
              std::is_trivially_copyable_v<PathMaintainingBrakeStateN> && std::is_standard_layout_v<PathMaintainingBrakeStateN>);
static_assert(noexcept(ToString(JointSplineStatus::OK)) &&
              noexcept(PlanJointSplineN(std::declval<const JointMotionLimitsN&>(), std::declval<const JointSplineRequestN&>(), std::declval<JointSplinePlanN&>())) &&
              noexcept(EvaluateJointSplineAtParamN(std::declval<const JointSplinePlanN&>(), 0.0, std::declval<std::array<double, PTPN_MAX_JOINTS>&>(), nullptr, nullptr)) &&
              noexcept(SampleJointSplineN(std::declval<const JointSplinePlanN&>(), 0.0, std::declval<JointPtpNSample&>())) &&
              noexcept(InitPathMaintainingBrakeN(std::declval<const JointSplinePlanN&>(), 0.0, std::declval<PathMaintainingBrakeStateN&>())) &&
              noexcept(StepPathMaintainingBrakeN(std::declval<const JointSplinePlanN&>(), std::declval<PathMaintainingBrakeStateN&>(), std::declval<JointPtpNSample&>())));
}  // namespace robotcore::trajectory
