/**
 * POD zero-heap Twist Decomposition Algorithm (TWA) & DLS IK solver (B13-U2).
 * Inspired by Huo & Baron (2005, 2008) & legacy TwistDecomposition.
 * Convention: GeometricJacobian & twist use [v_xyz (0..2); omega_xyz (3..5)] row order.
 * Linear rows (mm/rad, mm/s) are scaled by linear_scale (default 1e-3 -> SI m) before SVD/DLS.
 */
#pragma once

#include "robotcore/kinematics/GeometricJacobian.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {

enum class TwaStatus : uint8_t {
    OK = 0,
    INVALID_INPUT = 1,
    DEGENERATE_AXIS = 2,
    SINGULAR_UNRECOVERABLE = 3
};

struct TwaConfigPod {
    double ps_enter = 0.3;                      // Enter singularity avoidance zone
    double ps_exit = 0.2;                       // Exit singularity avoidance zone (hysteresis <= ps_enter)
    double ps_max_cap = 500.0;                  // Gradient PS saturation cap
    double velocity_scale_min = 0.2;            // Minimum velocity scale in [0.05, 1.0]
    double dls_lambda_max = 0.1;                // DLS damping factor (> 0 for singular recovery)
    double linear_scale = 1.0e-3;               // mm -> m homogenization (1.0 if J/twist already SI)
    double limit_warning_ratio = 0.9;           // Critical joint warning ratio in (0, 1]
    double max_joint_vel_rad_s = 0.0;           // 0 = unscaled; > 0 = uniform direction-preserving rate cap
    std::array<double, 6> joint_limit_weights{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    std::array<double, 6> singularity_weights{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    std::array<double, 6> joint_mid_rad{};
    std::array<double, 6> joint_min_rad{-3.1416, -3.1416, -3.1416, -3.1416, -3.1416, -3.1416};
    std::array<double, 6> joint_max_rad{3.1416, 3.1416, 3.1416, 3.1416, 3.1416, 3.1416};
};

struct TwaResultPod {
    std::array<double, 6> joint_delta_or_vel{}; // Safe delta_q (rad) or qdot (rad/s)
    double ps_index = 0.0;                      // Raw PS index (saturated at 1e6)
    double velocity_scale = 1.0;                // Applied twist scale in (0, 1] ([velocity_scale_min, 1] pre-rate-cap)
    int32_t critical_joint = -1;                // Joint index [0..5] exceeding warning ratio, or -1
    bool singularity_active = false;            // Hysteresis-aware avoidance active state
    bool dls_fallback_used = false;             // True when damped least squares regularized JJT
    bool valid = false;
    uint8_t reserved[1]{};
};

const char* ToString(TwaStatus status) noexcept;
TwaStatus ComputeTwistProjector(const std::array<double, 3>& torch_axis, GeometricJacobian& out_proj) noexcept;
TwaStatus ComputePsIndex(const GeometricJacobian& jacobian, double linear_scale, double& out_ps) noexcept;
TwaStatus ComputeTwaGradient(const std::array<double, 6>& current_q_rad,
    const std::array<double, 6>& mid_q_rad, const std::array<double, 6>& sing_entry_q_rad,
    const std::array<double, 6>& w_limit, const std::array<double, 6>& k_sing,
    double ps_capped, std::array<double, 6>& out_h) noexcept;
TwaStatus SolveDampedLeastSquares(const GeometricJacobian& jacobian, const std::array<double, 6>& twist,
    double lambda, double linear_scale, std::array<double, 6>& out_qdot) noexcept;
TwaStatus FindCriticalJoint(const std::array<double, 6>& current_q_rad, const std::array<double, 6>& min_q_rad,
    const std::array<double, 6>& max_q_rad, double warning_ratio, int32_t& out_joint) noexcept;
TwaStatus ResolveTwa(const GeometricJacobian& jacobian, const GeometricJacobian& projector,
    const std::array<double, 6>& desired_twist, const std::array<double, 6>& gradient_h,
    const TwaConfigPod& config, double raw_ps, bool was_singularity_active, TwaResultPod& out_result) noexcept;
TwaStatus ComputeSafeTwaVelocity(const GeometricJacobian& jacobian, const std::array<double, 3>& torch_axis,
    const std::array<double, 6>& desired_twist, const std::array<double, 6>& current_q_rad,
    const std::array<double, 6>& sing_entry_q_rad, const TwaConfigPod& config,
    bool was_singularity_active, TwaResultPod& out_result) noexcept;

static_assert(std::is_trivially_copyable_v<TwaStatus> && std::is_standard_layout_v<TwaStatus>);
static_assert(std::is_trivially_copyable_v<TwaConfigPod> && std::is_standard_layout_v<TwaConfigPod>);
static_assert(std::is_trivially_copyable_v<TwaResultPod> && std::is_standard_layout_v<TwaResultPod>);
static_assert(noexcept(ToString(TwaStatus::OK)) &&
              noexcept(ComputeTwistProjector({}, std::declval<GeometricJacobian&>())) &&
              noexcept(ComputePsIndex({}, 1e-3, std::declval<double&>())) &&
              noexcept(ComputeTwaGradient({}, {}, {}, {}, {}, 1.0, std::declval<std::array<double, 6>&>())) &&
              noexcept(SolveDampedLeastSquares({}, {}, 0.1, 1e-3, std::declval<std::array<double, 6>&>())) &&
              noexcept(FindCriticalJoint({}, {}, {}, 0.9, std::declval<int32_t&>())) &&
              noexcept(ResolveTwa({}, {}, {}, {}, {}, 1.0, false, std::declval<TwaResultPod&>())) &&
              noexcept(ComputeSafeTwaVelocity({}, {}, {}, {}, {}, {}, false, std::declval<TwaResultPod&>())));

}  // namespace robotcore::kinematics
