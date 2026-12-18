#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace robotcontroller::planning::detail {

inline constexpr double kMaxCoordMm = 1.0e6;
inline constexpr double kMaxHalfExtMm = 20000.0;

inline bool BoundedPt(const std::array<double, 3>& p, double cap = kMaxCoordMm) noexcept {
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]) &&
           std::hypot(p[0], std::hypot(p[1], p[2])) <= cap;
}

inline std::array<double, 16> Mul4x4(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (int r = 0; r < 4; ++r)
        for (int col = 0; col < 4; ++col)
            for (int k = 0; k < 4; ++k)
                c[static_cast<std::size_t>(4 * r + col)] +=
                    a[static_cast<std::size_t>(4 * r + k)] * b[static_cast<std::size_t>(4 * k + col)];
    return c;
}

inline bool ValidRot3x3(const std::array<double, 9>& r) noexcept {
    for (double v : r) if (!std::isfinite(v)) return false;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            const double dot = r[static_cast<std::size_t>(i)] * r[static_cast<std::size_t>(j)] +
                               r[static_cast<std::size_t>(3 + i)] * r[static_cast<std::size_t>(3 + j)] +
                               r[static_cast<std::size_t>(6 + i)] * r[static_cast<std::size_t>(6 + j)];
            if (std::fabs(dot - (i == j ? 1.0 : 0.0)) > 1e-4) return false;
        }
    const double det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) +
                       r[2] * (r[3] * r[7] - r[4] * r[6]);
    return std::isfinite(det) && std::fabs(det - 1.0) <= 1e-4;
}

}  // namespace robotcontroller::planning::detail
