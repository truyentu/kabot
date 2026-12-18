#include "robotcore/trajectory/VelocityLookAhead.hpp"
#include "robotcore/trajectory/DoubleSScalar.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace robotcore::trajectory {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool IsPosFinite(double v) noexcept { return std::isfinite(v) && v > 0.0; }

bool NormalizeVec3(double dx, double dy, double dz, double& ux, double& uy, double& uz) noexcept {
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) return false;
    const double n = std::hypot(dx, std::hypot(dy, dz));
    if (!std::isfinite(n) || n <= 1e-9) return false;
    ux = dx / n; uy = dy / n; uz = dz / n;
    return std::isfinite(ux) && std::isfinite(uy) && std::isfinite(uz);
}

}  // namespace

double CornerAngle(double dx1, double dy1, double dz1,
                   double dx2, double dy2, double dz2) noexcept {
    double u1x = 0.0, u1y = 0.0, u1z = 0.0, u2x = 0.0, u2y = 0.0, u2z = 0.0;
    if (!NormalizeVec3(dx1, dy1, dz1, u1x, u1y, u1z) ||
        !NormalizeVec3(dx2, dy2, dz2, u2x, u2y, u2z)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double dot = std::clamp(u1x * u2x + u1y * u2y + u1z * u2z, -1.0, 1.0);
    return std::acos(dot);
}

double MaxCornerVelocity(double angle_rad, double a_max, double j_max,
                         double corner_deviation_mm) noexcept {
    if (!std::isfinite(angle_rad) || angle_rad < 0.0 || angle_rad > kPi + 1e-9 ||
        !IsPosFinite(a_max) || !IsPosFinite(j_max) ||
        !std::isfinite(corner_deviation_mm) || corner_deviation_mm < 0.0) {
        return 0.0;
    }
    if (angle_rad < 1e-6) return std::numeric_limits<double>::max();
    if (angle_rad > kPi - 1e-6 || corner_deviation_mm == 0.0) return 0.0;

    const double half = 0.5 * angle_rad;
    const double sin_h = std::sin(half);
    if (sin_h < 1e-10) return std::numeric_limits<double>::max();
    const double cos_h = std::max(0.0, std::cos(half));
    const double v_dev_sq = 2.0 * a_max * corner_deviation_mm * cos_h / sin_h;
    const double tj = a_max / j_max;
    const double v_jerk = a_max * tj / (2.0 * sin_h);
    if (!std::isfinite(v_dev_sq) || !std::isfinite(v_jerk)) return 0.0;
    return std::min(std::sqrt(std::max(0.0, v_dev_sq)), v_jerk);
}

double TransitionDistance(double v1, double v2, double a_max, double j_max) noexcept {
    if (!std::isfinite(v1) || !std::isfinite(v2) || v1 < 0.0 || v2 < 0.0 ||
        !IsPosFinite(a_max) || !IsPosFinite(j_max)) {
        return std::numeric_limits<double>::infinity();
    }
    const double v_hi = std::max(v1, v2), v_lo = std::min(v1, v2);
    const double dv = v_hi - v_lo;
    if (dv == 0.0) return 0.0;
    const double tj = std::min(std::sqrt(dv / j_max), a_max / j_max);
    if (!std::isfinite(tj) || tj <= 0.0) return std::numeric_limits<double>::infinity();
    const double ta = tj + dv / (j_max * tj);
    const double d = (0.5 * v_hi + 0.5 * v_lo) * ta;
    return std::isfinite(d) ? d : std::numeric_limits<double>::infinity();
}

double MaxReachableVelocity(double v_start, double distance,
                            double a_max, double j_max) noexcept {
    if (!std::isfinite(v_start) || v_start < 0.0 || !std::isfinite(distance) ||
        !IsPosFinite(a_max) || !IsPosFinite(j_max)) {
        return 0.0;
    }
    if (distance <= 0.0) return v_start;

    const double tj = a_max / j_max;
    const double a_tj = a_max * tj;
    const double d_thresh = tj * (2.0 * v_start + a_tj);
    if (!std::isfinite(tj) || !std::isfinite(a_tj) || !std::isfinite(d_thresh)) return v_start;

    double v = v_start;
    if (distance >= d_thresh) {
        const double shifted = v_start - 0.5 * a_tj;
        const double two_ad = 2.0 * a_max * distance;
        if (!std::isfinite(two_ad)) return v_start;
        const double rad = std::hypot(shifted, std::sqrt(two_ad));
        if (!std::isfinite(rad)) return v_start;
        v = std::max(v_start, rad - 0.5 * a_tj);
    } else if (v_start == 0.0) {
        const double cd = std::cbrt(distance);
        v = cd * cd * std::cbrt(j_max);
    } else {
        double lo = 0.0, hi = a_tj;
        for (int iter = 0; iter < 60; ++iter) {
            const double mid = lo + 0.5 * (hi - lo);
            const double req_d = (2.0 * v_start + mid) * std::sqrt(mid / j_max);
            if (req_d <= distance) lo = mid;
            else hi = mid;
        }
        v = v_start + lo;
    }
    if (!std::isfinite(v)) return v_start;

    // 0-ULP conservative clamp ensuring TransitionDistance(v_start, v) <= distance unconditionally.
    for (int guard = 0; guard < 8 && v > v_start; ++guard) {
        if (TransitionDistance(v_start, v, a_max, j_max) <= distance) break;
        v = std::nextafter(v, v_start);
    }
    return (TransitionDistance(v_start, v, a_max, j_max) <= distance) ? std::max(v_start, v) : v_start;
}

LookAheadStatus OptimizeVelocityLookAhead(LookAheadSegment* segments, std::size_t count,
                                          double v_entry, double v_exit,
                                          double corner_deviation_mm) noexcept {
    if (segments == nullptr || count == 0) return LookAheadStatus::INVALID_INPUT;
    if (count > MAX_LOOKAHEAD_SEGMENTS) return LookAheadStatus::CAPACITY_EXCEEDED;
    if (!std::isfinite(corner_deviation_mm) || corner_deviation_mm < 0.0) return LookAheadStatus::INVALID_LIMITS;
    if (!std::isfinite(v_entry) || !std::isfinite(v_exit) || v_entry < 0.0 || v_exit < 0.0)
        return LookAheadStatus::INVALID_BOUNDARY_SPEED;

    std::array<double, MAX_LOOKAHEAD_SEGMENTS> ux{}, uy{}, uz{};
    for (std::size_t i = 0; i < count; ++i) {
        const auto& s = segments[i];
        if (!IsPosFinite(s.length) || !IsPosFinite(s.v_max) || !IsPosFinite(s.a_max) || !IsPosFinite(s.j_max))
            return LookAheadStatus::INVALID_LIMITS;
        if (!NormalizeVec3(s.dx, s.dy, s.dz, ux[i], uy[i], uz[i]))
            return LookAheadStatus::INVALID_DIRECTION;
    }
    if (v_entry > segments[0].v_max || v_exit > segments[count - 1].v_max)
        return LookAheadStatus::INVALID_BOUNDARY_SPEED;

    std::array<double, MAX_LOOKAHEAD_SEGMENTS + 1> vj{};
    vj[0] = v_entry;
    vj[count] = v_exit;

    // Pass 1: Corner velocity limits at interior junctions
    for (std::size_t i = 1; i < count; ++i) {
        const double dot = std::clamp(ux[i - 1] * ux[i] + uy[i - 1] * uy[i] + uz[i - 1] * uz[i], -1.0, 1.0);
        const double vc = MaxCornerVelocity(std::acos(dot),
                                            std::min(segments[i - 1].a_max, segments[i].a_max),
                                            std::min(segments[i - 1].j_max, segments[i].j_max),
                                            corner_deviation_mm);
        vj[i] = std::min({vc, segments[i - 1].v_max, segments[i].v_max});
    }

    // Pass 2: Backward deceleration pass
    for (std::size_t r = count; r > 0; --r) {
        const std::size_t i = r - 1;
        const double vr = std::min(segments[i].v_max,
                                   MaxReachableVelocity(vj[i + 1], segments[i].length, segments[i].a_max, segments[i].j_max));
        if (i == 0 && vj[0] > vr) return LookAheadStatus::INFEASIBLE_BOUNDARY_SPEED;
        vj[i] = std::min(vj[i], vr);
    }

    // Pass 3: Forward acceleration pass
    for (std::size_t i = 0; i < count; ++i) {
        const double vr = std::min(segments[i].v_max,
                                   MaxReachableVelocity(vj[i], segments[i].length, segments[i].a_max, segments[i].j_max));
        if (i + 1 == count && vj[count] > vr) return LookAheadStatus::INFEASIBLE_BOUNDARY_SPEED;
        vj[i + 1] = std::min(vj[i + 1], vr);
    }

    // Pass 4: Exact S-curve peak verification before atomic commit
    std::array<double, MAX_LOOKAHEAD_SEGMENTS> v_cruise{};
    for (std::size_t i = 0; i < count; ++i) {
        DoubleSScalarPlan sp{};
        const auto st = PlanBoundarySpeeds(
            {0.0, segments[i].length, vj[i], vj[i + 1], segments[i].v_max, segments[i].a_max, segments[i].j_max}, sp);
        if (st != PlanStatus::OK || !sp.valid) return LookAheadStatus::NUMERICAL_FAULT;
        v_cruise[i] = sp.peak_velocity;
    }

    for (std::size_t i = 0; i < count; ++i) {
        segments[i].v_start = vj[i];
        segments[i].v_end = vj[i + 1];
        segments[i].v_cruise = v_cruise[i];
    }
    return LookAheadStatus::OK;
}

const char* ToString(LookAheadStatus status) noexcept {
    switch (status) {
        case LookAheadStatus::OK: return "OK";
        case LookAheadStatus::INVALID_INPUT: return "INVALID_INPUT";
        case LookAheadStatus::CAPACITY_EXCEEDED: return "CAPACITY_EXCEEDED";
        case LookAheadStatus::INVALID_LIMITS: return "INVALID_LIMITS";
        case LookAheadStatus::INVALID_DIRECTION: return "INVALID_DIRECTION";
        case LookAheadStatus::INVALID_BOUNDARY_SPEED: return "INVALID_BOUNDARY_SPEED";
        case LookAheadStatus::INFEASIBLE_BOUNDARY_SPEED: return "INFEASIBLE_BOUNDARY_SPEED";
        case LookAheadStatus::NUMERICAL_FAULT: return "NUMERICAL_FAULT";
        default: return "UNKNOWN";
    }
}

}  // namespace robotcore::trajectory
