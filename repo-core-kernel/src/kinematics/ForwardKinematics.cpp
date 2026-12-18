#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include <cmath>

namespace robotcore::kinematics {
namespace {
using Matrix = FkTransform;
constexpr Matrix IDENTITY{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};

template <std::size_t N>
bool AllFinite(const std::array<double, N>& values) noexcept {
    for (double value : values) if (!std::isfinite(value)) return false;
    return true;
}

// Check each product and partial sum: later cancellation cannot conceal overflow.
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

bool ValidConfig(const RobotKinConfig& c) noexcept {
    if (c.num_joints != 6 || c.dh_table.num_joints != 6 || c.joints.size() != 6 ||
        c.dh_table.convention != DHConvention::STANDARD_DH) return false;
    for (std::size_t i = 0; i < 6; ++i) {
        const auto& d = c.dh_table.params[i];
        const std::array<double,7> values{d.a,d.alpha,d.d,d.theta_offset,d.sign,d.q_min,d.q_max};
        if (!c.joints[i].is_revolute || !AllFinite(values) ||
            (d.sign != 1.0 && d.sign != -1.0) || d.q_min >= d.q_max) return false;
    }
    return true;
}
}

bool ComputeForwardKinematics(const RobotKinConfig& config,
    const std::array<double, 6>& q, const std::array<double, 3>& tcp_xyz_mm,
    const std::array<double, 3>& tcp_rpy_rad, FkTransform& out) noexcept {
    if (!ValidConfig(config) || !AllFinite(q) ||
        !AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad)) return false;

    Matrix transform = IDENTITY;
    for (std::size_t i = 0; i < 6; ++i) {
        const auto& d = config.dh_table.params[i];
        const double theta = d.sign*q[i] + d.theta_offset;
        if (!std::isfinite(theta)) return false;
        const double ct = std::cos(theta), st = std::sin(theta);
        const double ca = std::cos(d.alpha), sa = std::sin(d.alpha);
        // Rz(theta) Tz(d) Tx(a) Rx(alpha), identical convention to Shield FK.
        const Matrix link{
            ct,-st*ca,st*sa,d.a*ct,
            st,ct*ca,-ct*sa,d.a*st,
            0,sa,ca,d.d,
            0,0,0,1};
        if (!AllFinite(link) || !Multiply(transform, link, transform)) return false;
    }

    const double cr = std::cos(tcp_rpy_rad[0]), sr = std::sin(tcp_rpy_rad[0]);
    const double cp = std::cos(tcp_rpy_rad[1]), sp = std::sin(tcp_rpy_rad[1]);
    const double cy = std::cos(tcp_rpy_rad[2]), sy = std::sin(tcp_rpy_rad[2]);
    // Tool xyz is expressed in flange coordinates; R_tool = Rz(yaw) Ry(pitch) Rx(roll).
    const Matrix tool{
        cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr,tcp_xyz_mm[0],
        sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr,tcp_xyz_mm[1],
        -sp,cp*sr,cp*cr,tcp_xyz_mm[2],
        0,0,0,1};
    Matrix candidate{};
    if (!AllFinite(tool) || !Multiply(transform, tool, candidate)) return false;
    out = candidate;
    return true;
}
}
