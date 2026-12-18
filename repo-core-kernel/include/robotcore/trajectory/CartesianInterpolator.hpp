/**
 * Public POD 3D Cartesian Trajectory Interpolator (MoveL, MoveC, CornerBlend).
 * Lie-group SLERP exact base-frame angular velocity, circular centripetal acceleration,
 * and arc-length Quadratic Bezier corner blend. Zero-heap, noexcept, fail-closed.
 */
#pragma once

#include "robotcore/trajectory/DoubleSScalar.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {

enum class CartesianInterpStatus : uint8_t {
    OK = 0, INVALID_POSE = 1, INVALID_LIMITS = 2, DEGENERATE_ARC = 3,
    DEGENERATE_CORNER = 4, INFEASIBLE_PROFILE = 5, NUMERICAL_FAULT = 6
};

struct CartesianPose {
    std::array<double, 3> xyz_mm{};
    std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
};

struct CartesianMotionLimits {
    double v_start_mm_s = 0.0, v_end_mm_s = 0.0;
    double v_max_mm_s = 0.0, a_max_mm_s2 = 0.0, j_max_mm_s3 = 0.0;
};

struct CartesianSample {
    CartesianPose pose{};
    std::array<double, 3> linear_vel_mm_s{}, angular_vel_rad_s{}, linear_acc_mm_s2{};
    double path_s_mm = 0.0, path_v_mm_s = 0.0, path_a_mm_s2 = 0.0;
};

struct MoveLPlan {
    CartesianPose start{}, end{};
    std::array<double, 3> unit_dir{}, rot_axis_base{0.0, 0.0, 1.0};
    double path_length_mm = 0.0, rot_angle_rad = 0.0;
    DoubleSScalarPlan profile{};
    bool orientation_only = false, stationary = false, valid = false;
};

struct MoveCPlan {
    CartesianPose start{}, end{};
    std::array<double, 3> center_mm{}, normal{}, start_dir{}, rot_axis_base{0.0, 0.0, 1.0};
    double radius_mm = 0.0, sweep_angle_rad = 0.0, arc_length_mm = 0.0, rot_angle_rad = 0.0;
    DoubleSScalarPlan profile{};
    bool valid = false;
};

struct CartesianBlendPlan {
    CartesianPose p0{}, p1{}, p2{};
    std::array<double, 3> rot_axis_01{0.0, 0.0, 1.0}, rot_axis_12{0.0, 0.0, 1.0};
    double rot_angle_01 = 0.0, rot_angle_12 = 0.0;
    double effective_radius_mm = 0.0, entry_fraction = 0.0, exit_fraction = 0.0, approx_arc_mm = 0.0;
    std::array<double, 17> arc_lut_mm{};
    DoubleSScalarPlan profile{};
    bool valid = false;
};

CartesianInterpStatus PlanMoveL(const CartesianPose& start, const CartesianPose& end,
                                const CartesianMotionLimits& limits, MoveLPlan& out) noexcept;
SampleStatus SampleMoveL(const MoveLPlan& plan, double t_s, CartesianSample& out) noexcept;
CartesianInterpStatus PlanMoveC(const CartesianPose& start, const CartesianPose& via, const CartesianPose& end,
                                const CartesianMotionLimits& limits, MoveCPlan& out) noexcept;
SampleStatus SampleMoveC(const MoveCPlan& plan, double t_s, CartesianSample& out) noexcept;
CartesianInterpStatus PlanCartesianCornerBlend(const CartesianPose& prev, const CartesianPose& corner,
                                               const CartesianPose& next, double radius_mm,
                                               const CartesianMotionLimits& limits, CartesianBlendPlan& out) noexcept;
SampleStatus SampleCartesianCornerBlend(const CartesianBlendPlan& plan, double t_s, CartesianSample& out) noexcept;
const char* ToString(CartesianInterpStatus status) noexcept;

static_assert(std::is_trivially_copyable_v<CartesianPose> && std::is_standard_layout_v<CartesianPose>);
static_assert(std::is_trivially_copyable_v<CartesianMotionLimits> && std::is_standard_layout_v<CartesianMotionLimits>);
static_assert(std::is_trivially_copyable_v<CartesianSample> && std::is_standard_layout_v<CartesianSample>);
static_assert(std::is_trivially_copyable_v<MoveLPlan> && std::is_standard_layout_v<MoveLPlan>);
static_assert(std::is_trivially_copyable_v<MoveCPlan> && std::is_standard_layout_v<MoveCPlan>);
static_assert(std::is_trivially_copyable_v<CartesianBlendPlan> && std::is_standard_layout_v<CartesianBlendPlan>);
static_assert(noexcept(PlanMoveL(std::declval<const CartesianPose&>(), std::declval<const CartesianPose&>(),
                                 std::declval<const CartesianMotionLimits&>(), std::declval<MoveLPlan&>())));
static_assert(noexcept(SampleMoveL(std::declval<const MoveLPlan&>(), 0.0, std::declval<CartesianSample&>())));
static_assert(noexcept(PlanMoveC(std::declval<const CartesianPose&>(), std::declval<const CartesianPose&>(),
                                 std::declval<const CartesianPose&>(), std::declval<const CartesianMotionLimits&>(),
                                 std::declval<MoveCPlan&>())));
static_assert(noexcept(SampleMoveC(std::declval<const MoveCPlan&>(), 0.0, std::declval<CartesianSample&>())));
static_assert(noexcept(PlanCartesianCornerBlend(std::declval<const CartesianPose&>(), std::declval<const CartesianPose&>(),
                                                std::declval<const CartesianPose&>(), 1.0,
                                                std::declval<const CartesianMotionLimits&>(), std::declval<CartesianBlendPlan&>())));
static_assert(noexcept(SampleCartesianCornerBlend(std::declval<const CartesianBlendPlan&>(), 0.0, std::declval<CartesianSample&>())));
static_assert(noexcept(ToString(CartesianInterpStatus::OK)));
}  // namespace robotcore::trajectory
