/**
 * Clean-room POD C2 Arc-Length 3D Cartesian Cubic Spline & CONST_VEL Scheduler (F017, F042; B18-U1).
 * Thomas tridiagonal C2 spline + 5-pt Gauss-Legendre arc-length LUT + SO(3) C1 Hermite orientation.
 * Zero-heap (#define EIGEN_NO_MALLOC), noexcept, fail-closed; SafetyShield retains Hard-RT authority.
 */
#pragma once

#include "robotcore/trajectory/CartesianInterpolator.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {

constexpr std::size_t MAX_SPLINE_KNOTS = 32;
constexpr std::size_t MAX_SPLINE_SEGMENTS = MAX_SPLINE_KNOTS - 1;
constexpr std::size_t SPLINE_LUT_SUBDIVS = 8;
constexpr std::size_t MAX_SPLINE_LUT_ENTRIES = MAX_SPLINE_SEGMENTS * SPLINE_LUT_SUBDIVS + 1;

struct CartesianSplineRequest {
    std::array<CartesianPose, MAX_SPLINE_KNOTS> knots{};
    uint8_t knot_count = 0;
    bool clamp_start_tangent = false;
    bool clamp_end_tangent = false;
    uint8_t reserved[5]{};
    std::array<double, 3> start_tangent_dir{1.0, 0.0, 0.0};
    std::array<double, 3> end_tangent_dir{1.0, 0.0, 0.0};
    CartesianMotionLimits limits{};
    double max_centripetal_acc_mm_s2 = 2000.0;
};

struct SplineCubicSegmentPod {
    double u0 = 0.0, u1 = 0.0;
    std::array<double, 3> p0_mm{}, p1_mm{}, m0{}, m1{};
    std::array<double, 4> q0_wxyz{1.0, 0.0, 0.0, 0.0}, q1_wxyz{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> w0_local_rad{}, w1_local_rad{};
};

struct CartesianSplinePlan {
    std::array<SplineCubicSegmentPod, MAX_SPLINE_SEGMENTS> segments{};
    std::array<double, MAX_SPLINE_LUT_ENTRIES> lut_u{}, lut_s_mm{};
    DoubleSScalarPlan profile{};
    double total_arc_length_mm = 0.0;
    double max_curvature_1_per_mm = 0.0;
    double effective_const_vel_mm_s = 0.0;
    double const_vel_start_s_mm = 0.0;
    double const_vel_end_s_mm = 0.0;
    uint16_t lut_count = 0;
    uint8_t segment_count = 0;
    bool velocity_clamped_by_curvature = false;
    bool valid = false;
    uint8_t reserved[3]{};
};

CartesianInterpStatus PlanCartesianSpline(const CartesianSplineRequest& req,
                                          CartesianSplinePlan& out) noexcept;
SampleStatus SampleCartesianSpline(const CartesianSplinePlan& plan, double t_s,
                                   CartesianSample& out) noexcept;
SampleStatus EvaluateCartesianSplineAtArc(const CartesianSplinePlan& plan, double s_mm,
                                          CartesianPose& out_pose,
                                          std::array<double, 3>* out_unit_tangent = nullptr,
                                          double* out_curvature_1_per_mm = nullptr) noexcept;

static_assert(std::is_trivially_copyable_v<CartesianSplineRequest> &&
              std::is_standard_layout_v<CartesianSplineRequest>);
static_assert(std::is_trivially_copyable_v<SplineCubicSegmentPod> &&
              std::is_standard_layout_v<SplineCubicSegmentPod>);
static_assert(std::is_trivially_copyable_v<CartesianSplinePlan> &&
              std::is_standard_layout_v<CartesianSplinePlan>);
static_assert(noexcept(PlanCartesianSpline(std::declval<const CartesianSplineRequest&>(),
                                           std::declval<CartesianSplinePlan&>())));
static_assert(noexcept(SampleCartesianSpline(std::declval<const CartesianSplinePlan&>(), 0.0,
                                             std::declval<CartesianSample&>())));
static_assert(noexcept(EvaluateCartesianSplineAtArc(std::declval<const CartesianSplinePlan&>(), 0.0,
                                                    std::declval<CartesianPose&>(), nullptr, nullptr)));

}  // namespace robotcore::trajectory
