#pragma once
#include <array>

namespace robotcore::kinematics {
struct RobotKinConfig;
using FkTransform = std::array<double, 16>;

// Computes base -> TCP as a row-major 4x4 homogeneous matrix: element [4*r+c].
// Translation (indices 3,7,11), DH a/d and tcp_xyz_mm are in mm.
// q, DH alpha/theta_offset and tcp_rpy_rad are in rad.
// Standard DH: Rz(sign*q + theta_offset) Tz(d) Tx(a) Rx(alpha).
// Tool rotation is ZYX: Rz(yaw) Ry(pitch) Rx(roll), tcp_rpy_rad={roll,pitch,yaw}.
// T_base_tcp = T_base_flange * T_flange_tcp, matching SafetyShield conventions.
// config.dh_table is authoritative for DH; config.joints supplies revolute flags.
// Exactly six revolute joints, matching counts, finite DH/TCP/q and sign +/-1
// are required. Invalid/unsupported input or nonfinite intermediate returns false
// and leaves out unchanged. Joint-limit enforcement belongs to SafetyShield.
// No allocation/I/O/locks; caller must keep config immutable during evaluation.
// This C++ function is not a serialized RT message or a safety verdict.
bool ComputeForwardKinematics(const RobotKinConfig& config,
    const std::array<double, 6>& q, const std::array<double, 3>& tcp_xyz_mm,
    const std::array<double, 3>& tcp_rpy_rad, FkTransform& out) noexcept;
}
