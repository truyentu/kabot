#include "robotcore/kinematics/GeometricJacobian.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include <cmath>

namespace robotcore::kinematics {
namespace {
using Matrix = FkTransform;
using Vector = std::array<double, 3>;
constexpr Matrix IDENTITY{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};

bool Multiply(const Matrix& left, const Matrix& right, Matrix& out) noexcept {
    Matrix candidate{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            double sum = 0;
            for (int k = 0; k < 4; ++k) {
                const double product = left[4*r+k]*right[4*k+c];
                if (!std::isfinite(product)) return false;
                sum += product;
                if (!std::isfinite(sum)) return false;
            }
            candidate[4*r+c] = sum;
        }
    }
    out = candidate;
    return true;
}
}

bool ComputeGeometricJacobian(const RobotKinConfig& config,
    const std::array<double, 6>& q, const std::array<double, 3>& tcp_xyz_mm,
    const std::array<double, 3>& tcp_rpy_rad, GeometricJacobian& out) noexcept {
    Matrix tip{};
    // FK validates shape, finite DH/q/TCP, convention, flags, signs and bounds
    // before any indexing below, using the same authoritative DH table.
    if (!ComputeForwardKinematics(config, q, tcp_xyz_mm, tcp_rpy_rad, tip)) return false;

    Matrix transform = IDENTITY;
    std::array<Vector, 6> origins{}, axes{};
    for (std::size_t i = 0; i < 6; ++i) {
        const auto& d = config.dh_table.params[i];
        for (int r = 0; r < 3; ++r) {
            origins[i][r] = transform[4*r+3];
            axes[i][r] = d.sign*transform[4*r+2];
            if (!std::isfinite(axes[i][r])) return false;
        }
        const double theta = d.sign*q[i] + d.theta_offset;
        if (!std::isfinite(theta)) return false;
        const double ct = std::cos(theta), st = std::sin(theta);
        const double ca = std::cos(d.alpha), sa = std::sin(d.alpha);
        const Matrix link{
            ct,-st*ca,st*sa,d.a*ct,
            st,ct*ca,-ct*sa,d.a*st,
            0,sa,ca,d.d,
            0,0,0,1};
        if (!Multiply(transform, link, transform)) return false;
    }

    GeometricJacobian candidate{};
    for (std::size_t i = 0; i < 6; ++i) {
        Vector lever{};
        for (int r = 0; r < 3; ++r) {
            lever[r] = tip[4*r+3]-origins[i][r];
            if (!std::isfinite(lever[r])) return false;
        }
        for (int r = 0; r < 3; ++r) {
            const int a = (r+1)%3, b = (r+2)%3;
            const double left = axes[i][a]*lever[b], right = axes[i][b]*lever[a];
            if (!std::isfinite(left) || !std::isfinite(right)) return false;
            const double value = left-right;
            if (!std::isfinite(value)) return false;
            candidate[6*r+i] = value;
            candidate[6*(r+3)+i] = axes[i][r];
        }
    }
    // No linear scaling or singularity rejection: this is geometry, not authority to move.
    out = candidate;
    return true;
}
}
