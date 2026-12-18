/**
 * Clean-room 8-DOF Redundant Workcell Relative Jacobian, Box-Constrained Velocity QP (Coutinho 2024)
 * & Positioner-Locked TCP Null-Space Step Solver (F076; B17-U1). POD, noexcept, zero-heap, fail-closed.
 */
#pragma once
#include "robotcore/kinematics/PositionerKinematics.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {
struct RobotKinConfig;
enum class WorkcellQpStatus : uint8_t {
    OK = 0, INVALID_INPUT = 1, OUT_OF_LIMITS = 2, INFEASIBLE_BOUNDS = 3, NOT_CONVERGED = 4
};
using RelativeJacobian6x8 = std::array<double, 48>;  // Row-major 6x8: [v_wp_mm_s (0..2); w_wp_rad_s (3..5)]
using GravityJacobian2x8 = std::array<double, 16>;   // Row-major 2x8: tangent-plane gravity error rates (rad/s)

struct WorkcellQpConfigPod {
    std::array<double, 8> joint_vel_weights{1.0, 1.0, 1.0, 0.8, 0.8, 0.6, 2.5, 2.0};
    double slack_primary_weight = 1.0e4, slack_gravity_weight = 1.5e2;
    double linear_scale_mm = 1000.0, kp_pos_s = 12.0, ko_ori_s = 10.0, ks_gravity_s = 4.0;
    double nullspace_limit_gain = 0.25, dt_s = 0.001;
};
struct WorkcellQpLimits8Pod {
    std::array<double, 8> q_min_rad{}, q_max_rad{}, qd_max_rad_s{}, qdd_max_rad_s2{};
    bool enforce_acceleration = true;
    uint8_t reserved[7]{};
};
struct WorkcellQpSolutionPod {
    std::array<double, 8> dq_rad_s{}, next_q_rad{};
    std::array<double, 6> primary_slack{};
    std::array<double, 2> gravity_slack{};
    double objective_cost = 0.0, kkt_residual = 0.0;
    uint8_t active_set_iters = 0, feasible = 0, reserved[6]{};
};
struct LockedTcpStepResultPod {
    std::array<double, 6> q_arm_rad{};
    double e1_rad = 0.0, e2_rad = 0.0;
    double tcp_pos_err_mm = 0.0, tcp_ori_err_rad = 0.0, applied_fraction = 0.0;
    bool valid = false;
    uint8_t reserved[7]{};
};

const char* ToString(WorkcellQpStatus status) noexcept;
WorkcellQpStatus ComputeRelativeWorkcellJacobian8(
    const RobotKinConfig& arm_cfg, const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const PositionerConfigPod& pos_cfg, const FkTransform& world_to_robot_base, const std::array<double, 6>& q_arm_rad,
    double e1_rad, double e2_rad, RelativeJacobian6x8& out_j_rel, FkTransform* out_workpiece_to_tcp = nullptr) noexcept;
WorkcellQpStatus ComputeWorkcellGravityJacobian8(
    const PositionerConfigPod& pos_cfg, const std::array<double, 3>& seam_normal_wp, const std::array<double, 3>& gravity_world,
    double e1_rad, double e2_rad, GravityJacobian2x8& out_j_grav, std::array<double, 2>& out_tangent_err_rad) noexcept;
WorkcellQpStatus SolveRedundantWorkcellQp8(
    const RelativeJacobian6x8& j_rel, const GravityJacobian2x8& j_grav, const std::array<double, 6>& desired_twist_wp,
    const std::array<double, 2>& desired_grav_rate, const std::array<double, 8>& current_q_rad, const std::array<double, 8>& current_qd_rad_s,
    const WorkcellQpLimits8Pod& limits, const WorkcellQpConfigPod& qp_cfg, WorkcellQpSolutionPod& out) noexcept;
WorkcellQpStatus SolvePositionerLockedTcpStep8(
    const RobotKinConfig& arm_cfg, const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const PositionerConfigPod& pos_cfg, const FkTransform& world_to_robot_base, const FkTransform& locked_wp_to_tcp,
    const std::array<double, 8>& current_q_rad, const std::array<double, 8>& current_qd_rad_s, double delta_e1_rad, double delta_e2_rad,
    const WorkcellQpLimits8Pod& limits, const WorkcellQpConfigPod& qp_cfg, LockedTcpStepResultPod& out) noexcept;

static_assert(std::is_trivially_copyable_v<WorkcellQpConfigPod> && std::is_standard_layout_v<WorkcellQpConfigPod> &&
              std::is_trivially_copyable_v<WorkcellQpLimits8Pod> && std::is_standard_layout_v<WorkcellQpLimits8Pod> &&
              std::is_trivially_copyable_v<WorkcellQpSolutionPod> && std::is_standard_layout_v<WorkcellQpSolutionPod> &&
              std::is_trivially_copyable_v<LockedTcpStepResultPod> && std::is_standard_layout_v<LockedTcpStepResultPod>);
static_assert(noexcept(ToString(WorkcellQpStatus::OK)) &&
              noexcept(ComputeRelativeWorkcellJacobian8(std::declval<const RobotKinConfig&>(), {}, {}, {}, {}, {}, 0, 0, std::declval<RelativeJacobian6x8&>())) &&
              noexcept(ComputeWorkcellGravityJacobian8({}, {}, {}, 0, 0, std::declval<GravityJacobian2x8&>(), std::declval<std::array<double, 2>&>())) &&
              noexcept(SolveRedundantWorkcellQp8({}, {}, {}, {}, {}, {}, {}, {}, std::declval<WorkcellQpSolutionPod&>())) &&
              noexcept(SolvePositionerLockedTcpStep8(std::declval<const RobotKinConfig&>(), {}, {}, {}, {}, {}, {}, {}, 0, 0, {}, {}, std::declval<LockedTcpStepResultPod&>())));
}  // namespace robotcore::kinematics
