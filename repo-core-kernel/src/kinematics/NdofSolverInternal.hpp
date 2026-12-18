#pragma once
#include "robotcore/kinematics/NdofKinematics.hpp"

namespace robotcore::kinematics::detail {
struct Rigid34 { double r[9]{1, 0, 0, 0, 1, 0, 0, 0, 1}, p[3]{0, 0, 0}; };
Rigid34 MakeRpyPose(const std::array<double, 3>& xyz_mm, const std::array<double, 3>& rpy_rad) noexcept;
Rigid34 MulRigid34(const Rigid34& a, const Rigid34& b) noexcept;
FkTransform ToFkTransform(const Rigid34& tf) noexcept;
void BuildPerpBasis(const std::array<double, 3>& z_unit, std::array<double, 3>& u1, std::array<double, 3>& u2) noexcept;
NdofStatus SolveArmIkInternal(const UrdfChain11Pod& ch, const FkTransform& tgt, const std::array<double, 3>& tcp_xyz,
    const std::array<double, 3>& tcp_rpy, const std::array<double, MAX_JOINTS>& seed_q, NdofIkSolutionSetPod& out) noexcept;
NdofStatus SolveWorkcellQp11Internal(const UrdfChain11Pod& ch, const NdofJacobian6x11& j_rel, const FkTransform& cur_wp_tcp,
    const std::array<double, 6>& twist_wp, const std::array<double, MAX_JOINTS>& cur_q, const std::array<double, MAX_JOINTS>& cur_qd,
    const NdofQpLimitsPod& lim, const NdofQpConfigPod& cfg, NdofQpSolutionPod& out) noexcept;
NdofStatus SolveWorkcellIkInternal(const UrdfChain11Pod& ch, const FkTransform& tgt_wp_tcp, const std::array<double, 3>& tcp_xyz,
    const std::array<double, 3>& tcp_rpy, const std::array<double, MAX_JOINTS>& seed_q, NdofIkSolutionPod& out) noexcept;
}  // namespace robotcore::kinematics::detail
