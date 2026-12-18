#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "kinematics/NdofSolverInternal.hpp"
#include "robotcore/kinematics/UrdfForwardKinematics.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

namespace robotcore::kinematics {
namespace {
using Vec3 = std::array<double, 3>;
using detail::MakeRpyPose;
using detail::MulRigid34;
using detail::Rigid34;
using detail::ToFkTransform;

bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const Vec3& v, double cap = 1.0e7) noexcept {
    return Fin(v[0]) && Fin(v[1]) && Fin(v[2]) && std::abs(v[0]) <= cap && std::abs(v[1]) <= cap && std::abs(v[2]) <= cap;
}
Vec3 Cross3(const Vec3& a, const Vec3& b) noexcept {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
Vec3 MulRt3(const Rigid34& t, const Vec3& v) noexcept {
    return {t.r[0] * v[0] + t.r[3] * v[1] + t.r[6] * v[2], t.r[1] * v[0] + t.r[4] * v[1] + t.r[7] * v[2], t.r[2] * v[0] + t.r[5] * v[1] + t.r[8] * v[2]};
}
Rigid34 InvRigid34(const Rigid34& t) noexcept {
    const Vec3 ip = MulRt3(t, {-t.p[0], -t.p[1], -t.p[2]});
    return {{t.r[0], t.r[3], t.r[6], t.r[1], t.r[4], t.r[7], t.r[2], t.r[5], t.r[8]}, {ip[0], ip[1], ip[2]}};
}
Rigid34 ApplyAxisRot(const Rigid34& pre, const Vec3& u, double a) noexcept {
    if (a == 0.0) return pre;
    const double c = std::cos(a), s = std::sin(a), v = 1.0 - c, ux = u[0], uy = u[1], uz = u[2];
    return MulRigid34(pre, {{c + ux * ux * v, ux * uy * v - uz * s, ux * uz * v + uy * s,
                             uy * ux * v + uz * s, c + uy * uy * v, uy * uz * v - ux * s,
                             uz * ux * v - uy * s, uz * uy * v + ux * s, c + uz * uz * v}, {0, 0, 0}});
}
bool CheckQ(const UrdfChain11Pod& ch, const std::array<double, MAX_JOINTS>& q) noexcept {
    const int tot = static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof);
    for (int i = 0; i < MAX_JOINTS; ++i) if (!Fin(q[static_cast<std::size_t>(i)]) || (i >= tot && q[static_cast<std::size_t>(i)] != 0.0)) return false;
    return true;
}
bool StepJoint(const UrdfJoint11Pod& j, double qi, Rigid34& tf, Vec3& out_orig, Vec3& out_w) noexcept {
    const Rigid34 pre = MulRigid34(tf, MakeRpyPose(j.origin_xyz_mm, j.origin_rpy_rad));
    const double inv_n = 1.0 / std::hypot(j.axis[0], std::hypot(j.axis[1], j.axis[2]));
    const Vec3 u{j.axis[0] * inv_n, j.axis[1] * inv_n, j.axis[2] * inv_n}, us{j.sign * u[0], j.sign * u[1], j.sign * u[2]};
    out_orig = {pre.p[0], pre.p[1], pre.p[2]};
    out_w = {pre.r[0] * us[0] + pre.r[1] * us[1] + pre.r[2] * us[2], pre.r[3] * us[0] + pre.r[4] * us[1] + pre.r[5] * us[2], pre.r[6] * us[0] + pre.r[7] * us[1] + pre.r[8] * us[2]};
    if (!Fin3(out_orig, 1.0e9) || !Fin3(out_w, 2.0)) return false;
    if (j.kind == JointKind::REVOLUTE) tf = ApplyAxisRot(pre, u, j.sign * qi);
    else { const double d = 1000.0 * qi; tf = pre; tf.p[0] += d * out_w[0]; tf.p[1] += d * out_w[1]; tf.p[2] += d * out_w[2]; }
    return Fin(tf.p[0]) && Fin(tf.p[1]) && Fin(tf.p[2]);
}
template <int M>
bool SigmaMinFromRows(const std::array<double, 66>& rows, int n_cols, double& out_sigma) noexcept {
    Eigen::Matrix<double, M, M> g = Eigen::Matrix<double, M, M>::Zero();
    for (int r = 0; r < M; ++r) for (int s = r; s < M; ++s) {
        double acc = 0.0; for (int c = 0; c < n_cols; ++c) acc += rows[static_cast<std::size_t>(11 * r + c)] * rows[static_cast<std::size_t>(11 * s + c)];
        g(r, s) = g(s, r) = acc;
    }
    if (!g.allFinite()) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, M, M>> es(g, Eigen::EigenvaluesOnly);
    if (es.info() != Eigen::Success || !es.eigenvalues().allFinite()) return false;
    const double ev_min = es.eigenvalues().minCoeff(), ev_max = es.eigenvalues().maxCoeff();
    out_sigma = (ev_min <= 1.0e-15 * std::max(1.0, ev_max)) ? 0.0 : std::sqrt(ev_min);
    return Fin(out_sigma);
}
}  // namespace

const char* ToString(NdofStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_MODEL", "INVALID_INPUT", "OUT_OF_LIMITS", "UNREACHABLE", "SINGULAR_OR_NOT_CONVERGED"};
    return static_cast<unsigned>(s) < 6u ? k[static_cast<unsigned>(s)] : "INVALID_INPUT";
}
bool IsValidUrdfChain11(const UrdfChain11Pod& ch) noexcept {
    const int arm = static_cast<int>(ch.arm_dof), ext = static_cast<int>(ch.ext_dof), m = static_cast<int>(ch.task_mask);
    if (ch.configured != 1u || arm < NDOF_MIN_ARM_JOINTS || arm > NDOF_MAX_ARM_JOINTS || ext < 0 || ext > 5 || (arm + ext) > MAX_JOINTS ||
        ch.ext_track_count > ch.ext_dof || ch.ext_track_count > 3u || static_cast<uint8_t>(ch.family) > 4u || m < 3 || m > 6 ||
        ch.positioner_configured > 1u || !Fin3(ch.flange_xyz_mm) || !Fin3(ch.flange_rpy_rad, 1.0e3) || !Fin3(ch.positioner_base_xyz_mm) ||
        !Fin3(ch.positioner_base_rpy_rad, 1.0e3) || !Fin3(ch.positioner_faceplate_xyz_mm) || !Fin3(ch.positioner_faceplate_rpy_rad, 1.0e3)) return false;
    for (int i = 0; i < arm + ext; ++i) {
        const auto& j = ch.joints[static_cast<std::size_t>(i)]; const double n = std::hypot(j.axis[0], std::hypot(j.axis[1], j.axis[2]));
        if (static_cast<uint8_t>(j.kind) > 1u || !Fin3(j.origin_xyz_mm) || !Fin3(j.origin_rpy_rad, 1.0e3) || !Fin3(j.axis, 2.0) ||
            (j.sign != 1.0 && j.sign != -1.0) || !Fin(j.q_min) || !Fin(j.q_max) || !(j.q_min < j.q_max) ||
            std::abs(j.q_min) > 1.0e5 || std::abs(j.q_max) > 1.0e5 || !Fin(n) || std::abs(n - 1.0) > 1.0e-6) return false;
    }
    return true;
}
bool BuildUrdfChain11FromStandardDh6(const RobotKinConfig& dh_cfg, UrdfChain11Pod& out_chain) noexcept {
    UrdfChain6Pod u6{}; if (!BuildCanonicalUrdfFromStandardDh6(dh_cfg, u6)) return false;
    UrdfChain11Pod c{}; c.arm_dof = 6u; c.ext_dof = 0u; c.configured = 1u; c.flange_xyz_mm = u6.flange_xyz_mm; c.flange_rpy_rad = u6.flange_rpy_rad;
    for (std::size_t i = 0; i < 6u; ++i) c.joints[i] = {u6.joints[i].origin_xyz_mm, u6.joints[i].origin_rpy_rad, u6.joints[i].axis, 1.0, u6.joints[i].q_min_rad, u6.joints[i].q_max_rad, JointKind::REVOLUTE, {}};
    if (!IsValidUrdfChain11(c)) return false;
    out_chain = c; return true;
}
NdofStatus ComputeNdofArmFk(const UrdfChain11Pod& chain, const std::array<double, MAX_JOINTS>& q,
    const Vec3& tcp_xyz, const Vec3& tcp_rpy, FkTransform& out_tcp, FkTransform* out_flange, Vec3* out_wrist) noexcept {
    if (!IsValidUrdfChain11(chain)) return NdofStatus::INVALID_MODEL;
    if (!CheckQ(chain, q) || !Fin3(tcp_xyz) || !Fin3(tcp_rpy, 1.0e3)) return NdofStatus::INVALID_INPUT;
    Rigid34 tf{}; const int arm = static_cast<int>(chain.arm_dof), wi = (arm >= 5) ? (arm - 2) : (arm - 1); Vec3 wp{};
    for (int i = 0; i < arm; ++i) { Vec3 o{}, a{}; if (!StepJoint(chain.joints[static_cast<std::size_t>(i)], q[static_cast<std::size_t>(i)], tf, o, a)) return NdofStatus::INVALID_INPUT; if (i == wi) wp = o; }
    const Rigid34 fl = MulRigid34(tf, MakeRpyPose(chain.flange_xyz_mm, chain.flange_rpy_rad));
    const FkTransform tm = ToFkTransform(MulRigid34(fl, MakeRpyPose(tcp_xyz, tcp_rpy))), fm = ToFkTransform(fl);
    for (double v : tm) if (!Fin(v)) return NdofStatus::INVALID_INPUT;
    out_tcp = tm; if (out_flange != nullptr) *out_flange = fm; if (out_wrist != nullptr) *out_wrist = wp;
    return NdofStatus::OK;
}
NdofStatus ComputeNdofArmJacobian(const UrdfChain11Pod& chain, const std::array<double, MAX_JOINTS>& q,
    const Vec3& tcp_xyz, const Vec3& tcp_rpy, NdofJacobian6x11& out_jac, FkTransform* out_tcp) noexcept {
    if (!IsValidUrdfChain11(chain)) return NdofStatus::INVALID_MODEL;
    if (!CheckQ(chain, q) || !Fin3(tcp_xyz) || !Fin3(tcp_rpy, 1.0e3)) return NdofStatus::INVALID_INPUT;
    Rigid34 tf{}; std::array<Vec3, NDOF_MAX_ARM_JOINTS> orig{}, ax{}; const int arm = static_cast<int>(chain.arm_dof);
    for (int i = 0; i < arm; ++i) { const auto u = static_cast<std::size_t>(i); if (!StepJoint(chain.joints[u], q[u], tf, orig[u], ax[u])) return NdofStatus::INVALID_INPUT; }
    const Rigid34 tcp = MulRigid34(MulRigid34(tf, MakeRpyPose(chain.flange_xyz_mm, chain.flange_rpy_rad)), MakeRpyPose(tcp_xyz, tcp_rpy));
    const FkTransform tm = ToFkTransform(tcp); for (double v : tm) if (!Fin(v)) return NdofStatus::INVALID_INPUT;
    NdofJacobian6x11 cand{};
    for (int i = 0; i < arm; ++i) {
        const auto u = static_cast<std::size_t>(i); const bool rev = (chain.joints[u].kind == JointKind::REVOLUTE);
        const Vec3 v = rev ? Cross3(ax[u], {tcp.p[0] - orig[u][0], tcp.p[1] - orig[u][1], tcp.p[2] - orig[u][2]}) : Vec3{1000.0 * ax[u][0], 1000.0 * ax[u][1], 1000.0 * ax[u][2]};
        const Vec3 w = rev ? ax[u] : Vec3{0, 0, 0};
        for (std::size_t r = 0; r < 3u; ++r) { cand[11u * r + u] = v[r]; cand[11u * (r + 3u) + u] = w[r]; }
    }
    for (double v : cand) if (!Fin(v)) return NdofStatus::INVALID_INPUT;
    out_jac = cand; if (out_tcp != nullptr) *out_tcp = tm; return NdofStatus::OK;
}
NdofStatus ComputeNdofHomogeneousTaskSigmaMin(const UrdfChain11Pod& chain, const std::array<double, MAX_JOINTS>& q,
    const Vec3& tcp_xyz, const Vec3& tcp_rpy, double linear_scale_mm, double& out_sigma, FkTransform* out_tcp) noexcept {
    if (!Fin(linear_scale_mm) || linear_scale_mm <= 0.0) return NdofStatus::INVALID_INPUT;
    NdofJacobian6x11 jr{}; FkTransform tm{};
    if (const auto st = ComputeNdofArmJacobian(chain, q, tcp_xyz, tcp_rpy, jr, &tm); st != NdofStatus::OK) return st;
    const int arm = static_cast<int>(chain.arm_dof); const double inv_l = 1.0 / linear_scale_mm;
    std::array<double, 66> jh{}, rows{};
    for (int c = 0; c < arm; ++c) {
        const auto u = static_cast<std::size_t>(c); const double lm = (chain.joints[u].kind == JointKind::PRISMATIC) ? 1.0e-3 : inv_l;
        for (std::size_t r = 0; r < 3u; ++r) { jh[11u * r + u] = jr[11u * r + u] * lm; jh[11u * (r + 3u) + u] = jr[11u * (r + 3u) + u]; }
    }
    double sig = 0.0; bool ok = false; rows = jh;
    if (chain.task_mask == TaskSpaceMask::XYZ_3DOF) ok = SigmaMinFromRows<3>(rows, arm, sig);
    else if (chain.task_mask == TaskSpaceMask::XYZ_YAW_4DOF) {
        for (int c = 0; c < arm; ++c) rows[33u + static_cast<std::size_t>(c)] = jh[55u + static_cast<std::size_t>(c)];
        ok = SigmaMinFromRows<4>(rows, arm, sig);
    } else if (chain.task_mask == TaskSpaceMask::XYZ_TOOL_AXIS_5DOF) {
        Vec3 u1{}, u2{}; detail::BuildPerpBasis({tm[2], tm[6], tm[10]}, u1, u2);
        for (int c = 0; c < arm; ++c) {
            const auto u = static_cast<std::size_t>(c);
            rows[33u + u] = u1[0] * jh[33u + u] + u1[1] * jh[44u + u] + u1[2] * jh[55u + u];
            rows[44u + u] = u2[0] * jh[33u + u] + u2[1] * jh[44u + u] + u2[2] * jh[55u + u];
        }
        ok = SigmaMinFromRows<5>(rows, arm, sig);
    } else ok = SigmaMinFromRows<6>(jh, arm, sig);
    if (!ok) return NdofStatus::INVALID_INPUT;
    out_sigma = sig; if (out_tcp != nullptr) *out_tcp = tm; return NdofStatus::OK;
}
NdofStatus SolveNdofArmIk(const UrdfChain11Pod& ch, const FkTransform& tgt, const Vec3& xyz, const Vec3& rpy,
    const std::array<double, MAX_JOINTS>& seed, NdofIkSolutionSetPod& out) noexcept {
    return detail::SolveArmIkInternal(ch, tgt, xyz, rpy, seed, out);
}
NdofStatus ComputeNdofWorkcellRelativeFkAndJacobian(const UrdfChain11Pod& chain, const std::array<double, MAX_JOINTS>& q,
    const Vec3& tcp_xyz, const Vec3& tcp_rpy, FkTransform& out_wp, NdofJacobian6x11& out_j, FkTransform* out_w_tcp) noexcept {
    if (!IsValidUrdfChain11(chain)) return NdofStatus::INVALID_MODEL;
    if (!CheckQ(chain, q) || !Fin3(tcp_xyz) || !Fin3(tcp_rpy, 1.0e3)) return NdofStatus::INVALID_INPUT;
    const int arm = static_cast<int>(chain.arm_dof), ext = static_cast<int>(chain.ext_dof), trk = static_cast<int>(chain.ext_track_count), pc = ext - trk;
    Rigid34 tf_r{}; std::array<Vec3, MAX_JOINTS> orig{}, ax{};
    for (int k = 0; k < trk; ++k) { const auto u = static_cast<std::size_t>(arm + k); if (!StepJoint(chain.joints[u], q[u], tf_r, orig[u], ax[u])) return NdofStatus::INVALID_INPUT; }
    for (int i = 0; i < arm; ++i) { const auto u = static_cast<std::size_t>(i); if (!StepJoint(chain.joints[u], q[u], tf_r, orig[u], ax[u])) return NdofStatus::INVALID_INPUT; }
    const Rigid34 w_tcp = MulRigid34(MulRigid34(tf_r, MakeRpyPose(chain.flange_xyz_mm, chain.flange_rpy_rad)), MakeRpyPose(tcp_xyz, tcp_rpy));
    Rigid34 w_wp = (chain.positioner_configured != 0u || pc > 0) ? MakeRpyPose(chain.positioner_base_xyz_mm, chain.positioner_base_rpy_rad) : Rigid34{};
    for (int k = 0; k < pc; ++k) { const auto u = static_cast<std::size_t>(arm + trk + k); if (!StepJoint(chain.joints[u], q[u], w_wp, orig[u], ax[u])) return NdofStatus::INVALID_INPUT; }
    if (chain.positioner_configured != 0u || pc > 0) w_wp = MulRigid34(w_wp, MakeRpyPose(chain.positioner_faceplate_xyz_mm, chain.positioner_faceplate_rpy_rad));
    const FkTransform wpm = ToFkTransform(MulRigid34(InvRigid34(w_wp), w_tcp)), wm = ToFkTransform(w_tcp);
    for (double v : wpm) if (!Fin(v)) return NdofStatus::INVALID_INPUT;
    NdofJacobian6x11 cand{};
    for (int idx = 0; idx < arm + ext; ++idx) {
        const auto u = static_cast<std::size_t>(idx); const double sgn = (idx >= arm + trk) ? -1.0 : 1.0;
        const bool rev = (chain.joints[u].kind == JointKind::REVOLUTE);
        const Vec3 vw = rev ? Cross3(ax[u], {w_tcp.p[0] - orig[u][0], w_tcp.p[1] - orig[u][1], w_tcp.p[2] - orig[u][2]}) : Vec3{1000.0 * ax[u][0], 1000.0 * ax[u][1], 1000.0 * ax[u][2]};
        const Vec3 ww = rev ? ax[u] : Vec3{0, 0, 0};
        const Vec3 vp = MulRt3(w_wp, {sgn * vw[0], sgn * vw[1], sgn * vw[2]}), wpv = MulRt3(w_wp, {sgn * ww[0], sgn * ww[1], sgn * ww[2]});
        for (std::size_t r = 0; r < 3u; ++r) { cand[11u * r + u] = vp[r]; cand[11u * (r + 3u) + u] = wpv[r]; }
    }
    for (double v : cand) if (!Fin(v)) return NdofStatus::INVALID_INPUT;
    out_wp = wpm; out_j = cand; if (out_w_tcp != nullptr) *out_w_tcp = wm; return NdofStatus::OK;
}
NdofStatus SolveNdofWorkcellQp11(const UrdfChain11Pod& ch, const NdofJacobian6x11& jr, const FkTransform& cur,
    const std::array<double, 6>& tw, const std::array<double, MAX_JOINTS>& cq, const std::array<double, MAX_JOINTS>& cqd,
    const NdofQpLimitsPod& lim, const NdofQpConfigPod& cfg, NdofQpSolutionPod& out) noexcept {
    return detail::SolveWorkcellQp11Internal(ch, jr, cur, tw, cq, cqd, lim, cfg, out);
}
NdofStatus SolveNdofWorkcellIk(const UrdfChain11Pod& ch, const FkTransform& tgt, const Vec3& xyz, const Vec3& rpy,
    const std::array<double, MAX_JOINTS>& seed, NdofIkSolutionPod& out) noexcept {
    return detail::SolveWorkcellIkInternal(ch, tgt, xyz, rpy, seed, out);
}
}  // namespace robotcore::kinematics
