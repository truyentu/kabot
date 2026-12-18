/**
 * Public clean-room 6-DOF Analytical Spherical-Wrist Pieper IK (Standard-DH).
 * Config-driven, fixed-capacity POD, noexcept, zero-heap, fail-closed.
 * Algorithms are compiled in src/kinematics; callers must pass consistent
 * (tcp_xyz_mm, ZYX tcp_rpy_rad) matching ComputeForwardKinematics and SafetyConfig::tcp_rpy_rad.
 * PieperIkStatus::OK is a geometric solution only, not motion permission;
 * singularity and safety authority remain exclusively with SafetyShield (SVD).
 */
#pragma once
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {

constexpr std::size_t PIEPER_MAX_SOLUTIONS = 8;

enum class PieperIkStatus : uint8_t {
    OK = 0, UNSUPPORTED_GEOMETRY = 1, INVALID_TARGET_POSE = 2, INVALID_TCP = 3,
    INVALID_REFERENCE = 4, UNREACHABLE = 5, NO_SOLUTION_IN_LIMITS = 6, NUMERICAL_FAULT = 7
};

struct PieperIkSolution {
    std::array<double, MAX_ROBOT_JOINTS> q{};
    ConfigFlags config{};
    double pos_residual_mm = 0.0, ori_residual_rad = 0.0;
    bool valid = false;
};

struct PieperIkSolutionSet {
    std::array<PieperIkSolution, PIEPER_MAX_SOLUTIONS> solutions{};
    uint8_t count = 0;
};

struct WeldingPieperIkResult {
    PieperIkSolution solution{};
    double psi_rad = 0.0, total_cost = 0.0;
    bool valid = false;
};

// Fail-closed (position mm, unit quaternion w,x,y,z) -> row-major 4x4 SE(3).
bool PoseToFkTransform(double x_mm, double y_mm, double z_mm,
                       double qw, double qx, double qy, double qz,
                       FkTransform& out, double norm_tol = 1e-6) noexcept;

// Post-multiplies target_tcp by Rz(psi_rad) in the tool frame (preserves TCP position & tool Z-axis).
bool RotateTargetAroundToolZ(const FkTransform& target_tcp, double psi_rad, FkTransform& out) noexcept;

// Explicit Standard-DH 6R spherical-wrist Pieper family compatibility predicate.
bool IsPieperSphericalWristCompatible(const RobotKinConfig& config) noexcept;

// Solves up to 8 analytical branches for T_base_tcp = target_tcp with separated T_flange_tcp.
PieperIkStatus SolvePieperIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
                              const std::array<double, 3>& tcp_xyz_mm,
                              const std::array<double, 3>& tcp_rpy_rad, PieperIkSolutionSet& out,
                              const std::array<double, MAX_ROBOT_JOINTS>* reference_q = nullptr) noexcept;

// Evaluates 13 tool-Z spin samples (0, +-30..+-180 deg) minimizing travel + limit_weight * jointLimitCost.
PieperIkStatus SolveWeldingPieperIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
                                     const std::array<double, 3>& tcp_xyz_mm,
                                     const std::array<double, 3>& tcp_rpy_rad,
                                     const std::array<double, MAX_ROBOT_JOINTS>& current_q,
                                     WeldingPieperIkResult& out, double limit_weight = 0.1) noexcept;

// Selects the valid solution minimizing squared joint-space distance to reference_q; leaves out unchanged on failure.
PieperIkStatus SelectNearestPieperSolution(const PieperIkSolutionSet& set,
                                           const std::array<double, MAX_ROBOT_JOINTS>& reference_q,
                                           PieperIkSolution& out) noexcept;

const char* ToString(PieperIkStatus status) noexcept;

static_assert(std::is_trivially_copyable_v<PieperIkSolution>);
static_assert(std::is_trivially_copyable_v<PieperIkSolutionSet>);
static_assert(std::is_trivially_copyable_v<WeldingPieperIkResult>);
static_assert(std::is_standard_layout_v<PieperIkSolution>);
static_assert(std::is_standard_layout_v<PieperIkSolutionSet>);
static_assert(std::is_standard_layout_v<WeldingPieperIkResult>);
static_assert(noexcept(PoseToFkTransform(0, 0, 0, 1, 0, 0, 0, std::declval<FkTransform&>())));
static_assert(noexcept(RotateTargetAroundToolZ(std::declval<const FkTransform&>(), 0.0, std::declval<FkTransform&>())));
static_assert(noexcept(IsPieperSphericalWristCompatible(std::declval<const RobotKinConfig&>())));
static_assert(noexcept(SolvePieperIk6(
    std::declval<const RobotKinConfig&>(), std::declval<const FkTransform&>(),
    std::declval<const std::array<double, 3>&>(), std::declval<const std::array<double, 3>&>(),
    std::declval<PieperIkSolutionSet&>(), nullptr)));
static_assert(noexcept(SolveWeldingPieperIk6(
    std::declval<const RobotKinConfig&>(), std::declval<const FkTransform&>(),
    std::declval<const std::array<double, 3>&>(), std::declval<const std::array<double, 3>&>(),
    std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(), std::declval<WeldingPieperIkResult&>())));
static_assert(noexcept(SelectNearestPieperSolution(
    std::declval<const PieperIkSolutionSet&>(), std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(),
    std::declval<PieperIkSolution&>())));
static_assert(noexcept(ToString(PieperIkStatus::OK)));

}  // namespace robotcore::kinematics
