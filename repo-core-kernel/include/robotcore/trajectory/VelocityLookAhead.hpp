/**
 * Public POD Adaptive Velocity Look-Ahead Optimizer for Multi-Segment Paths.
 * Inspired by Ni et al. (RCIM 2015) and legacy LookAheadOptimizer, upgraded with
 * exact TransitionDistance inversion so every output segment is 100% feasible
 * for 7-segment Double-S PlanBoundarySpeeds. Zero-heap, noexcept, fail-closed.
 * Sampled trajectories still require RtCycle and SafetyShield verification.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {

constexpr std::size_t MAX_LOOKAHEAD_SEGMENTS = 2048;

enum class LookAheadStatus : uint8_t {
    OK = 0,
    INVALID_INPUT = 1,
    CAPACITY_EXCEEDED = 2,
    INVALID_LIMITS = 3,
    INVALID_DIRECTION = 4,
    INVALID_BOUNDARY_SPEED = 5,
    INFEASIBLE_BOUNDARY_SPEED = 6,
    NUMERICAL_FAULT = 7
};

struct LookAheadSegment {
    double length = 0.0;
    double dx = 1.0, dy = 0.0, dz = 0.0;
    double v_max = 0.0, a_max = 0.0, j_max = 0.0;
    double v_start = 0.0, v_end = 0.0, v_cruise = 0.0;
};

// Returns angle in [0, pi] between direction vectors d1 and d2, or NaN on invalid/zero vector.
double CornerAngle(double dx1, double dy1, double dz1,
                   double dx2, double dy2, double dz2) noexcept;

// Maximum junction speed at corner angle_rad bounded by geometric deviation and jerk limit.
double MaxCornerVelocity(double angle_rad, double a_max, double j_max,
                         double corner_deviation_mm = 0.5) noexcept;

// Exact minimum distance required for a monotonic S-curve transition between v1 and v2.
double TransitionDistance(double v1, double v2, double a_max, double j_max) noexcept;

// Exact maximum speed >= v_start reachable within distance under S-curve (a_max, j_max).
double MaxReachableVelocity(double v_start, double distance,
                            double a_max, double j_max) noexcept;

// Atomic 4-pass optimizer (corner -> backward -> forward -> exact S-curve peak).
// Non-OK status leaves segments[0..count-1] completely unchanged.
LookAheadStatus OptimizeVelocityLookAhead(LookAheadSegment* segments, std::size_t count,
                                          double v_entry = 0.0, double v_exit = 0.0,
                                          double corner_deviation_mm = 0.5) noexcept;

const char* ToString(LookAheadStatus status) noexcept;

static_assert(std::is_trivially_copyable_v<LookAheadSegment>);
static_assert(std::is_standard_layout_v<LookAheadSegment>);
static_assert(noexcept(CornerAngle(1.0, 0.0, 0.0, 1.0, 0.0, 0.0)));
static_assert(noexcept(MaxCornerVelocity(0.5, 100.0, 1000.0)));
static_assert(noexcept(TransitionDistance(0.0, 10.0, 100.0, 1000.0)));
static_assert(noexcept(MaxReachableVelocity(0.0, 10.0, 100.0, 1000.0)));
static_assert(noexcept(OptimizeVelocityLookAhead(nullptr, 0)));
static_assert(noexcept(ToString(LookAheadStatus::OK)));

}  // namespace robotcore::trajectory
