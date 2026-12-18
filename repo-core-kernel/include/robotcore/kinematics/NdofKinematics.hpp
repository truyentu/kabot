/**
 * Clean-room N-DOF Serial & Workcell Kinematics (3..11 axes, Revolute rad + Prismatic SI m, ADR-009).
 * Fixed-size POD, noexcept, zero-heap (#define EIGEN_NO_MALLOC), fail-closed; SafetyShield holds RT authority.
 */
#pragma once
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include <array>
#include <cstdint>
#include <type_traits>

namespace robotcore::kinematics {
constexpr int NDOF_MIN_ARM_JOINTS = 3, NDOF_MAX_ARM_JOINTS = 7;

enum class JointKind : uint8_t { REVOLUTE = 0, PRISMATIC = 1 };
enum class KinematicFamily : uint8_t {
    SERIAL_6R = 0, COBOT_7R = 1, SCARA_4DOF = 2, GANTRY_CARTESIAN_3_TO_5 = 3, EXT_TRACK_AND_POSITIONER = 4
};
enum class TaskSpaceMask : uint8_t { XYZ_3DOF = 3, XYZ_YAW_4DOF = 4, XYZ_TOOL_AXIS_5DOF = 5, SE3_6DOF = 6 };
enum class NdofStatus : uint8_t {
    OK = 0, INVALID_MODEL = 1, INVALID_INPUT = 2, OUT_OF_LIMITS = 3, UNREACHABLE = 4, SINGULAR_OR_NOT_CONVERGED = 5
};
using NdofJacobian6x11 = std::array<double, 66>;  // Row-major 6x11: [v_xyz_mm (0..2); w_xyz_rad (3..5)]
struct UrdfJoint11Pod {
    std::array<double, 3> origin_xyz_mm{0, 0, 0}, origin_rpy_rad{0, 0, 0}, axis{0, 0, 1};
    double sign = 1.0, q_min = -PI, q_max = PI;
    JointKind kind = JointKind::REVOLUTE;
    uint8_t reserved[7]{};
};
struct UrdfChain11Pod {
    std::array<UrdfJoint11Pod, MAX_JOINTS> joints{};
    std::array<double, 3> flange_xyz_mm{}, flange_rpy_rad{};
    std::array<double, 3> positioner_base_xyz_mm{}, positioner_base_rpy_rad{};
    std::array<double, 3> positioner_faceplate_xyz_mm{}, positioner_faceplate_rpy_rad{};
    uint8_t arm_dof = 6, ext_dof = 0, ext_track_count = 0, configured = 0;
    KinematicFamily family = KinematicFamily::SERIAL_6R;
    TaskSpaceMask task_mask = TaskSpaceMask::SE3_6DOF;
    uint8_t positioner_configured = 0, reserved = 0;
};
struct NdofIkSolutionPod {
    std::array<double, MAX_JOINTS> q{};
    double pos_residual_mm = 0.0, ori_residual_rad = 0.0;
    uint16_t iterations = 0;
    uint8_t branch_index = 0, valid = 0, reserved[4]{};
};
struct NdofIkSolutionSetPod { std::array<NdofIkSolutionPod, 8> solutions{}; uint8_t count = 0, reserved[7]{}; };
struct NdofQpLimitsPod {
    std::array<double, MAX_JOINTS> q_min{}, q_max{}, qd_max{}, qdd_max{};
    int32_t num_joints = 6;
    bool enforce_acceleration = true;
    uint8_t reserved[3]{};
};
struct NdofQpConfigPod {
    std::array<double, MAX_JOINTS> joint_vel_weights{1, 1, 1, 1, 1, 1, 1.5, 2, 2, 2, 2};
    double slack_weight = 1.0e4, linear_scale_mm = 1000.0, nullspace_limit_gain = 0.25, dt_s = 0.001;
};
struct NdofQpSolutionPod {
    std::array<double, MAX_JOINTS> dq_dt{}, next_q{};
    std::array<double, 6> task_slack{};
    double objective_cost = 0.0, kkt_residual = 0.0;
    uint8_t active_set_iters = 0, feasible = 0, reserved[6]{};
};
const char* ToString(NdofStatus status) noexcept;
bool IsValidUrdfChain11(const UrdfChain11Pod& chain) noexcept;
bool BuildUrdfChain11FromStandardDh6(const RobotKinConfig& dh_cfg, UrdfChain11Pod& out_chain) noexcept;
NdofStatus ComputeNdofArmFk(const UrdfChain11Pod& chain, const std::array<double, MAX_JOINTS>& q,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad, FkTransform& out_tcp,
    FkTransform* out_flange = nullptr, std::array<double, 3>* out_wrist_mm = nullptr) noexcept;
NdofStatus ComputeNdofArmJacobian(const UrdfChain11Pod& chain, const std::array<double, MAX_JOINTS>& q,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    NdofJacobian6x11& out_jac_raw, FkTransform* out_tcp = nullptr) noexcept;
NdofStatus ComputeNdofHomogeneousTaskSigmaMin(const UrdfChain11Pod& chain, const std::array<double, MAX_JOINTS>& q,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    double linear_scale_mm, double& out_sigma_min, FkTransform* out_tcp = nullptr) noexcept;
NdofStatus SolveNdofArmIk(const UrdfChain11Pod& chain, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_JOINTS>& seed_q, NdofIkSolutionSetPod& out_set) noexcept;
NdofStatus ComputeNdofWorkcellRelativeFkAndJacobian(const UrdfChain11Pod& chain,
    const std::array<double, MAX_JOINTS>& q, const std::array<double, 3>& tcp_xyz_mm,
    const std::array<double, 3>& tcp_rpy_rad, FkTransform& out_wp_to_tcp, NdofJacobian6x11& out_j_rel,
    FkTransform* out_world_to_tcp = nullptr) noexcept;
NdofStatus SolveNdofWorkcellQp11(const UrdfChain11Pod& chain, const NdofJacobian6x11& j_rel,
    const FkTransform& current_wp_to_tcp, const std::array<double, 6>& desired_twist_wp,
    const std::array<double, MAX_JOINTS>& current_q, const std::array<double, MAX_JOINTS>& current_qd,
    const NdofQpLimitsPod& limits, const NdofQpConfigPod& qp_cfg, NdofQpSolutionPod& out) noexcept;
NdofStatus SolveNdofWorkcellIk(const UrdfChain11Pod& chain, const FkTransform& target_wp_to_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_JOINTS>& seed_q, NdofIkSolutionPod& out_sol) noexcept;

static_assert(std::is_trivially_copyable_v<UrdfJoint11Pod> && std::is_standard_layout_v<UrdfJoint11Pod> &&
              std::is_trivially_copyable_v<UrdfChain11Pod> && std::is_standard_layout_v<UrdfChain11Pod> &&
              std::is_trivially_copyable_v<NdofIkSolutionPod> && std::is_standard_layout_v<NdofIkSolutionPod> &&
              std::is_trivially_copyable_v<NdofIkSolutionSetPod> && std::is_standard_layout_v<NdofIkSolutionSetPod> &&
              std::is_trivially_copyable_v<NdofQpLimitsPod> && std::is_standard_layout_v<NdofQpLimitsPod> &&
              std::is_trivially_copyable_v<NdofQpConfigPod> && std::is_standard_layout_v<NdofQpConfigPod> &&
              std::is_trivially_copyable_v<NdofQpSolutionPod> && std::is_standard_layout_v<NdofQpSolutionPod>);
}  // namespace robotcore::kinematics
