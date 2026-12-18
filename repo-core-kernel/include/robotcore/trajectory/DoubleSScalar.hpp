/**
 * Public 1D rest-to-rest (v0=v1=0) and boundary-speed (v0,v1>=0 along sign(q1-q0)) Double-S leaf.
 * Non-RT PlanRestToRest / PlanBoundarySpeeds publish immutable POD snapshots; RT Sample is
 * noexcept, zero-allocation, deterministic, and fail-closed. Algorithms are
 * compiled in src/trajectory; sampled targets still require SafetyShield verification.
 */
#pragma once

#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::trajectory {

constexpr int DOUBLE_S_NUM_PHASES = 7;
constexpr int DOUBLE_S_NUM_KNOTS = 8;

enum class DoubleSRegime : uint8_t {
    INVALID = 0,
    ZERO = 1,
    TRI = 2,
    ACC = 3,
    CRUISE_TRI_ACCEL = 4,
    CRUISE_TRAP_ACCEL = 5,
    BOUNDARY_SPEED = 6
};

enum class PlanStatus : uint8_t {
    OK = 0,
    INVALID_INPUT = 1,
    INVALID_LIMITS = 2,
    NUMERICAL_OVERFLOW = 3,
    NUMERICAL_FAULT = 4,
    INFEASIBLE_BOUNDARY_SPEED = 5
};

enum class SampleStatus : uint8_t {
    OK = 0,
    INVALID_PLAN = 1,
    NONFINITE_TIME = 2,
    OUT_OF_RANGE = 3,
    NUMERICAL_FAULT = 4
};

struct DoubleSScalarRequest {
    double q0 = 0.0, q1 = 0.0, v_max = 0.0, a_max = 0.0, j_max = 0.0;
};

struct DoubleSBoundaryRequest {
    double q0 = 0.0, q1 = 0.0, v0 = 0.0, v1 = 0.0, v_max = 0.0, a_max = 0.0, j_max = 0.0;
};

struct DoubleSScalarSample {
    double q = 0.0, v = 0.0, a = 0.0, j = 0.0;
};

struct DoubleSScalarPlan {
    double q0 = 0.0, q1 = 0.0, direction = 0.0;
    double v_max = 0.0, a_max = 0.0, j_max = 0.0;
    double total_duration = 0.0, peak_velocity = 0.0, peak_acceleration = 0.0;
    std::array<double, DOUBLE_S_NUM_PHASES> phase_durations{};
    std::array<double, DOUBLE_S_NUM_PHASES> phase_jerk{};
    std::array<double, DOUBLE_S_NUM_KNOTS> knot_t{};
    std::array<double, DOUBLE_S_NUM_KNOTS> knot_dq{};
    std::array<double, DOUBLE_S_NUM_KNOTS> knot_v{};
    std::array<double, DOUBLE_S_NUM_KNOTS> knot_a{};
    DoubleSRegime regime = DoubleSRegime::INVALID;
    bool valid = false;
};

// Non-RT planners: publish to out only on PlanStatus::OK; failure leaves out unchanged.
PlanStatus PlanRestToRest(const DoubleSScalarRequest& req, DoubleSScalarPlan& out) noexcept;
PlanStatus PlanBoundarySpeeds(const DoubleSBoundaryRequest& req, DoubleSScalarPlan& out) noexcept;

// RT read-only sampler: fail-closed on !valid, nonfinite t, or t outside [0, total_duration].
SampleStatus Sample(const DoubleSScalarPlan& plan, double t, DoubleSScalarSample& out) noexcept;

const char* ToString(PlanStatus status) noexcept;
const char* ToString(SampleStatus status) noexcept;
const char* ToString(DoubleSRegime regime) noexcept;

static_assert(std::is_trivially_copyable_v<DoubleSScalarRequest> && std::is_trivially_copyable_v<DoubleSBoundaryRequest>);
static_assert(std::is_trivially_copyable_v<DoubleSScalarSample> && std::is_trivially_copyable_v<DoubleSScalarPlan>);
static_assert(std::is_standard_layout_v<DoubleSScalarRequest> && std::is_standard_layout_v<DoubleSBoundaryRequest>);
static_assert(std::is_standard_layout_v<DoubleSScalarSample> && std::is_standard_layout_v<DoubleSScalarPlan>);
static_assert(noexcept(PlanRestToRest(std::declval<const DoubleSScalarRequest&>(), std::declval<DoubleSScalarPlan&>())));
static_assert(noexcept(PlanBoundarySpeeds(std::declval<const DoubleSBoundaryRequest&>(), std::declval<DoubleSScalarPlan&>())));
static_assert(noexcept(Sample(std::declval<const DoubleSScalarPlan&>(), 0.0, std::declval<DoubleSScalarSample&>())));
static_assert(noexcept(ToString(PlanStatus::OK)) && noexcept(ToString(SampleStatus::OK)) && noexcept(ToString(DoubleSRegime::ZERO)));
}  // namespace robotcore::trajectory
