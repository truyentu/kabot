/**
 * POD zero-heap 2-axis positioner FK, analytical row-major 6x2 SI Jacobian (out_jac[2*row+col]:
 * rows 0..2 mm/rad, rows 3..5 rad/rad), closed-form PA/1G gravity IK, 2x2 DLS & RTCP SE(3) (B14-U2).
 */
#pragma once
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {

enum class PositionerChainMode : uint8_t { URDF_CHAIN = 0, PASHKEVICH = 1 };
enum class PositionerStatus : uint8_t {
    OK = 0, INVALID_INPUT = 1, OUT_OF_LIMITS = 2, DEGENERATE_GEOMETRY = 3, NOT_CONVERGED = 4
};

struct PositionerJointPod {
    std::array<double, 3> origin_xyz_mm{}, origin_rpy_rad{}, axis{0.0, 0.0, 1.0};
    double q_min_rad = -3.14159265358979323846, q_max_rad = 3.14159265358979323846;
};

struct PositionerConfigPod {
    PositionerChainMode mode = PositionerChainMode::URDF_CHAIN;
    uint8_t reserved[7]{};
    std::array<double, 3> base_xyz_mm{}, base_rpy_rad{};
    PositionerJointPod e1{}, e2{};
    std::array<double, 3> faceplate_xyz_mm{}, faceplate_rpy_rad{};
    double pash_a1_mm = 0.0, pash_d1_mm = 0.0, pash_alpha_rad = 1.5707963267948966, pash_a2_mm = 0.0, pash_d2_mm = 0.0;
    FkTransform workpiece_mount{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};

struct PositionerFkResultPod {
    FkTransform world_to_faceplate{}, world_to_workpiece{};
    std::array<double, 3> faceplate_xyz_mm{};
    bool valid = false;
    uint8_t reserved[7]{};
};

using PositionerJacobian6x2 = std::array<double, 12>;  // Row-major 6x2: out_jac[2 * row + col]

struct PositionerIkConfigPod {
    std::array<double, 3> gravity_world{0.0, 0.0, -1.0};
    double e1_max_vel_rad_s = 1.3962634015954636, e2_max_vel_rad_s = 2.792526803190927;
    double convergence_tol_rad = 1.0e-6, damping_lambda = 0.01;
    int32_t max_iterations = 40, reserved = 0;
};

struct PositionerIkSolutionPod {
    double e1_rad = 0.0, e2_rad = 0.0, residual_rad = 0.0;
    bool within_limits = false, converged = false;
    uint8_t method = 0, reserved[5]{};
};

struct PositionerGravitySolutionsPod {
    std::array<PositionerIkSolutionPod, 4> solutions{};
    uint32_t count = 0, valid_in_limits_count = 0;
};

const char* ToString(PositionerStatus status) noexcept;
PositionerConfigPod MakeDefaultD500PositionerConfig() noexcept;
PositionerStatus ComputePositionerFk(const PositionerConfigPod& cfg, double e1_rad, double e2_rad, PositionerFkResultPod& out, bool check_limits = true) noexcept;
PositionerStatus ComputePositionerJacobian(const PositionerConfigPod& cfg, double e1_rad, double e2_rad, PositionerJacobian6x2& out_jac) noexcept;
PositionerStatus SolvePositionerGravityAnalytical(const PositionerConfigPod& cfg, const std::array<double, 3>& seam_normal_workpiece, const std::array<double, 3>& gravity_world, PositionerGravitySolutionsPod& out) noexcept;
PositionerStatus SolvePositionerOrientationDls(const PositionerConfigPod& cfg, const FkTransform& desired_world_to_faceplate, double seed_e1_rad, double seed_e2_rad, const PositionerIkConfigPod& ik_cfg, PositionerIkSolutionPod& out) noexcept;
PositionerStatus SolvePositionerGravityBest(const PositionerConfigPod& cfg, const std::array<double, 3>& seam_normal_workpiece, double seed_e1_rad, double seed_e2_rad, const PositionerIkConfigPod& ik_cfg, PositionerIkSolutionPod& out) noexcept;
PositionerStatus SolveConstrainedPositionerStep(const PositionerConfigPod& cfg, const std::array<double, 3>& seam_normal_workpiece, double current_e1_rad, double current_e2_rad, double dt_s, const PositionerIkConfigPod& ik_cfg, PositionerIkSolutionPod& out) noexcept;
PositionerStatus TransformWorkpiecePoseToRobotBase(const PositionerConfigPod& cfg, const FkTransform& world_to_robot_base, const FkTransform& workpiece_pose, double e1_rad, double e2_rad, FkTransform& out_robot_base_pose) noexcept;
PositionerStatus TransformRobotBasePoseToWorkpiece(const PositionerConfigPod& cfg, const FkTransform& world_to_robot_base, const FkTransform& robot_base_pose, double e1_rad, double e2_rad, FkTransform& out_workpiece_pose) noexcept;

static_assert(std::is_trivially_copyable_v<PositionerConfigPod> && std::is_standard_layout_v<PositionerConfigPod> &&
              std::is_trivially_copyable_v<PositionerFkResultPod> && std::is_standard_layout_v<PositionerFkResultPod> &&
              std::is_trivially_copyable_v<PositionerIkConfigPod> && std::is_standard_layout_v<PositionerIkConfigPod> &&
              std::is_trivially_copyable_v<PositionerIkSolutionPod> && std::is_standard_layout_v<PositionerIkSolutionPod> &&
              std::is_trivially_copyable_v<PositionerGravitySolutionsPod> && std::is_standard_layout_v<PositionerGravitySolutionsPod>);
static_assert(noexcept(ToString(PositionerStatus::OK)) && noexcept(MakeDefaultD500PositionerConfig()) &&
              noexcept(ComputePositionerFk({}, 0, 0, std::declval<PositionerFkResultPod&>())) && noexcept(ComputePositionerJacobian({}, 0, 0, std::declval<PositionerJacobian6x2&>())) &&
              noexcept(SolvePositionerGravityAnalytical({}, {}, {}, std::declval<PositionerGravitySolutionsPod&>())) && noexcept(SolvePositionerOrientationDls({}, {}, 0, 0, {}, std::declval<PositionerIkSolutionPod&>())) &&
              noexcept(SolvePositionerGravityBest({}, {}, 0, 0, {}, std::declval<PositionerIkSolutionPod&>())) && noexcept(SolveConstrainedPositionerStep({}, {}, 0, 0, 0.01, {}, std::declval<PositionerIkSolutionPod&>())) &&
              noexcept(TransformWorkpiecePoseToRobotBase({}, {}, {}, 0, 0, std::declval<FkTransform&>())) && noexcept(TransformRobotBasePoseToWorkpiece({}, {}, {}, 0, 0, std::declval<FkTransform&>())));
}  // namespace robotcore::kinematics
