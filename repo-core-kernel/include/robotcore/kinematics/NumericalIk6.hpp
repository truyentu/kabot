/**
 * Public clean-room 6-DOF Numerical Levenberg-Marquardt IK & ADR-005 Unified Solver Dispatch.
 * Config-driven Standard-DH 6R (including offset/hollow-wrist cobots & non-spherical wrists),
 * fixed-capacity POD, noexcept, zero-heap (#define EIGEN_NO_MALLOC), fail-closed.
 * Returned solutions are geometric candidates only; SafetyShield (SVD) retains sole motion authority.
 */
#pragma once
#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {

struct NumericalIkConfigPod {
    double pos_tol_mm = 1.0e-3, ori_tol_rad = 1.0e-5, linear_scale_mm = 1000.0;
    double lambda_min = 1.0e-6, max_step_rad = 0.6;
    uint16_t max_iterations = 80, reserved = 0;
};

struct NumericalIkSolutionPod {
    std::array<double, MAX_ROBOT_JOINTS> q{};
    double pos_residual_mm = 0.0, ori_residual_rad = 0.0;
    uint16_t iterations = 0;
    bool valid = false;
};

bool IsValidSixRevoluteDhConfig(const RobotKinConfig& config) noexcept;
IKSolverType SelectEffectiveIkSolver(const RobotKinConfig& config) noexcept;

// Single-seed Sugihara Levenberg-Marquardt numerical IK on SE(3) logarithmic error + analytical Jacobian.
PieperIkStatus SolveNumericalIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& seed_q, NumericalIkSolutionPod& out,
    const NumericalIkConfigPod& solver_cfg = {}) noexcept;

// Multi-seed (up to 8 canonical shoulder/elbow/wrist postures) numerical IK with deduplication.
PieperIkStatus SolveNumericalIk6MultiBranch(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    PieperIkSolutionSet& out, const std::array<double, MAX_ROBOT_JOINTS>* reference_q = nullptr,
    const NumericalIkConfigPod& solver_cfg = {}) noexcept;

// Evaluates 12 distinct SO(3) tool-Z spin angles minimizing travel + limit_weight * jointLimitCost.
PieperIkStatus SolveWeldingNumericalIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& current_q, WeldingPieperIkResult& out,
    double limit_weight = 0.1, const NumericalIkConfigPod& solver_cfg = {}) noexcept;

// Unified ADR-005 rigid 6-DoF & 12-spin continuous-process welding IK dispatch (ANALYTICAL vs NUMERICAL).
PieperIkStatus SolveRobotIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    PieperIkSolutionSet& out, const std::array<double, MAX_ROBOT_JOINTS>* reference_q = nullptr,
    IKSolverType* out_solver_used = nullptr) noexcept;
PieperIkStatus SolveWeldingRobotIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& current_q, WeldingPieperIkResult& out,
    double limit_weight = 0.1, IKSolverType* out_solver_used = nullptr) noexcept;

static_assert(std::is_trivially_copyable_v<NumericalIkConfigPod> && std::is_standard_layout_v<NumericalIkConfigPod>);
static_assert(std::is_trivially_copyable_v<NumericalIkSolutionPod> && std::is_standard_layout_v<NumericalIkSolutionPod>);
static_assert(noexcept(IsValidSixRevoluteDhConfig(std::declval<const RobotKinConfig&>())));
static_assert(noexcept(SelectEffectiveIkSolver(std::declval<const RobotKinConfig&>())));
static_assert(noexcept(SolveNumericalIk6(
    std::declval<const RobotKinConfig&>(), std::declval<const FkTransform&>(),
    std::declval<const std::array<double, 3>&>(), std::declval<const std::array<double, 3>&>(),
    std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(), std::declval<NumericalIkSolutionPod&>())));
static_assert(noexcept(SolveRobotIk6(
    std::declval<const RobotKinConfig&>(), std::declval<const FkTransform&>(),
    std::declval<const std::array<double, 3>&>(), std::declval<const std::array<double, 3>&>(),
    std::declval<PieperIkSolutionSet&>())));
static_assert(noexcept(SolveWeldingRobotIk6(
    std::declval<const RobotKinConfig&>(), std::declval<const FkTransform&>(),
    std::declval<const std::array<double, 3>&>(), std::declval<const std::array<double, 3>&>(),
    std::declval<const std::array<double, MAX_ROBOT_JOINTS>&>(), std::declval<WeldingPieperIkResult&>())));

}  // namespace robotcore::kinematics
