#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
namespace robotcore::kinematics::detail {
constexpr std::size_t kGiMaxVars = 11u, kGiMaxIneq = 128u;
enum class GiStatus : uint8_t { OK = 0, INFEASIBLE = 1, MAX_ITERS = 2, NUMERICAL_FAIL = 3 };
struct GiProblem11 {
    int n = 0, m = 0; uint16_t max_iters = 64u;
    std::array<double, kGiMaxVars * kGiMaxVars> H{};
    std::array<double, kGiMaxVars> g{}, lo{}, hi{};
    std::array<double, kGiMaxIneq * kGiMaxVars> C{};
    std::array<double, kGiMaxIneq> d{};
};
struct GiSolution11 {
    std::array<double, kGiMaxVars> x{}; double cost = 0.0, kkt_residual = 0.0;
    uint16_t iterations = 0u; uint8_t active_cbf = 0u, active_box = 0u, unconstrained = 0u;
};
GiStatus SolveGoldfarbIdnani11(const GiProblem11& prob, GiSolution11& out) noexcept;
}  // namespace robotcore::kinematics::detail
