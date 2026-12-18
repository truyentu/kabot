#pragma once
#include <array>

namespace robotcore::kinematics {
struct RobotKinConfig;
using GeometricJacobian = std::array<double, 36>;

// Base-frame geometric Jacobian at TCP, row-major: out[6*row+joint].
// Rows 0..2: d(position_mm)/d(q_rad); rows 3..5: base angular velocity
// per joint rate (rad/s per rad/s), NOT derivatives of Euler RPY angles.
// J*qdot gives mm/s and rad/s; linear rows are NOT scaled for singularity checks.
// Standard DH: Rz(sign*q+theta_offset) Tz(d) Tx(a) Rx(alpha).
// TCP xyz is in flange coordinates (mm), RPY in radians with ZYX rotation.
// Changing only TCP rotation does not change this geometric Jacobian.
// Input policy matches ComputeForwardKinematics: exactly six revolute joints,
// matching counts, finite DH/q/TCP, sign +/-1 and valid DH bounds.
// dh_table is authoritative; joints supplies revolute flags. No angle clamping.
// Invalid/unsupported input or nonfinite intermediate returns false, out unchanged.
// Singular geometry is valid; a true result is not a safety verdict.
// Config must remain immutable during the call; no config copy, allocation,
// locks, exceptions or I/O. Joint limits and motion permission belong to Shield.
bool ComputeGeometricJacobian(const RobotKinConfig& config,
    const std::array<double, 6>& q, const std::array<double, 3>& tcp_xyz_mm,
    const std::array<double, 3>& tcp_rpy_rad, GeometricJacobian& out) noexcept;
}
