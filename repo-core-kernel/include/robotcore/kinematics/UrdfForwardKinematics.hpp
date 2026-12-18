/**
 * Clean-room 6-DOF URDF Forward Kinematics, Analytical Screw Jacobian & ADR-005 DH-vs-URDF Verifier.
 * Fixed-size POD, noexcept, zero-heap (#define EIGEN_NO_MALLOC), fail-closed.
 * Geometry & configuration parity utility only; SafetyShield retains sole motion authority.
 */
#pragma once
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/GeometricJacobian.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {

struct UrdfJoint6Pod {
    std::array<double, 3> origin_xyz_mm{0.0, 0.0, 0.0};
    std::array<double, 3> origin_rpy_rad{0.0, 0.0, 0.0};
    std::array<double, 3> axis{0.0, 0.0, 1.0};
    double q_min_rad = -PI;
    double q_max_rad = PI;
    bool is_revolute = true;
};

struct UrdfChain6Pod {
    std::array<UrdfJoint6Pod, MAX_ROBOT_JOINTS> joints{};
    std::array<double, 3> flange_xyz_mm{0.0, 0.0, 0.0};
    std::array<double, 3> flange_rpy_rad{0.0, 0.0, 0.0};
    bool configured = false;
};

struct UrdfDhParityConfigPod {
    double pos_tol_mm = 1.0e-2;
    double ori_tol_rad = 1.0e-4;
    uint16_t halton_samples = 32;
    uint16_t reserved = 0;
};

struct UrdfDhParityReportPod {
    double max_pos_err_mm = 0.0;
    double max_ori_err_rad = 0.0;
    uint16_t samples_checked = 0;
    bool valid = false;
};

bool IsValidUrdfChain6(const UrdfChain6Pod& chain) noexcept;

// Evaluates T_base_tcp = (prod_{i=0..5} Trans(xyz_i)*RPY_ZYX(rpy_i)*Rot(axis_i, q_i)) * T_flange * T_tool.
bool ComputeUrdfForwardKinematics6(const UrdfChain6Pod& chain,
                                   const std::array<double, MAX_ROBOT_JOINTS>& q_rad,
                                   const std::array<double, 3>& tcp_xyz_mm,
                                   const std::array<double, 3>& tcp_rpy_rad,
                                   FkTransform& out_tcp) noexcept;

// Evaluates exact analytical base-frame geometric Jacobian [v_mm (0..2); omega_rad (3..5)] in one pass.
bool ComputeUrdfGeometricJacobian6(const UrdfChain6Pod& chain,
                                   const std::array<double, MAX_ROBOT_JOINTS>& q_rad,
                                   const std::array<double, 3>& tcp_xyz_mm,
                                   const std::array<double, 3>& tcp_rpy_rad,
                                   GeometricJacobian& out_jac) noexcept;

// Synthesizes canonical URDF chain equivalent to a validated Standard-DH 6R RobotKinConfig.
bool BuildCanonicalUrdfFromStandardDh6(const RobotKinConfig& dh_cfg, UrdfChain6Pod& out_chain) noexcept;

// Deterministically checks FK(Standard-DH) vs FK(URDF) across zero, mid, and Halton postures in [q_min, q_max].
bool VerifyDhAgainstUrdf6(const RobotKinConfig& dh_cfg,
                          const UrdfChain6Pod& urdf_chain,
                          const std::array<double, 3>& tcp_xyz_mm,
                          const std::array<double, 3>& tcp_rpy_rad,
                          UrdfDhParityReportPod& out_report,
                          const UrdfDhParityConfigPod& parity_cfg = {}) noexcept;

static_assert(std::is_trivially_copyable_v<UrdfJoint6Pod> && std::is_standard_layout_v<UrdfJoint6Pod>);
static_assert(std::is_trivially_copyable_v<UrdfChain6Pod> && std::is_standard_layout_v<UrdfChain6Pod>);
static_assert(std::is_trivially_copyable_v<UrdfDhParityConfigPod> && std::is_standard_layout_v<UrdfDhParityConfigPod>);
static_assert(std::is_trivially_copyable_v<UrdfDhParityReportPod> && std::is_standard_layout_v<UrdfDhParityReportPod>);
static_assert(noexcept(IsValidUrdfChain6(std::declval<const UrdfChain6Pod&>())));
static_assert(noexcept(ComputeUrdfForwardKinematics6(
    std::declval<const UrdfChain6Pod&>(), std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(),
    std::declval<const std::array<double, 3>&>(), std::declval<const std::array<double, 3>&>(),
    std::declval<FkTransform&>())));
static_assert(noexcept(VerifyDhAgainstUrdf6(
    std::declval<const RobotKinConfig&>(), std::declval<const UrdfChain6Pod&>(),
    std::declval<const std::array<double, 3>&>(), std::declval<const std::array<double, 3>&>(),
    std::declval<UrdfDhParityReportPod&>())));

}  // namespace robotcore::kinematics
