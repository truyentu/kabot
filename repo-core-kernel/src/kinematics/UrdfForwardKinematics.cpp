#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/UrdfForwardKinematics.hpp"
#include <algorithm>
#include <cmath>

namespace robotcore::kinematics {
namespace {
using Mat4 = FkTransform;
using Vec3 = std::array<double, 3>;
constexpr double kHalfPi = 0.5 * PI;

template <std::size_t N>
bool AllFinite(const std::array<double, N>& a) noexcept {
    for (double v : a) if (!std::isfinite(v)) return false;
    return true;
}

struct Rigid34 {
    double r[9]{1, 0, 0, 0, 1, 0, 0, 0, 1};
    double p[3]{0, 0, 0};
};

Rigid34 MulRigid(const Rigid34& a, const Rigid34& b) noexcept {
    Rigid34 c{};
    for (int i = 0; i < 3; ++i) {
        const double ai0 = a.r[3 * i], ai1 = a.r[3 * i + 1], ai2 = a.r[3 * i + 2];
        c.r[3 * i]     = ai0 * b.r[0] + ai1 * b.r[3] + ai2 * b.r[6];
        c.r[3 * i + 1] = ai0 * b.r[1] + ai1 * b.r[4] + ai2 * b.r[7];
        c.r[3 * i + 2] = ai0 * b.r[2] + ai1 * b.r[5] + ai2 * b.r[8];
        c.p[i]         = ai0 * b.p[0] + ai1 * b.p[1] + ai2 * b.p[2] + a.p[i];
    }
    return c;
}

Rigid34 ApplyPose(const Rigid34& tf, const Vec3& xyz, const Vec3& rpy) noexcept {
    if (rpy[0] == 0.0 && rpy[1] == 0.0 && rpy[2] == 0.0) {
        Rigid34 out = tf;
        for (int i = 0; i < 3; ++i) {
            out.p[i] += tf.r[3 * i] * xyz[0] + tf.r[3 * i + 1] * xyz[1] + tf.r[3 * i + 2] * xyz[2];
        }
        return out;
    }
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]);
    const double cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
    const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    const Rigid34 m{{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                     sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                     -sp,     cp * sr,                cp * cr},
                    {xyz[0], xyz[1], xyz[2]}};
    return MulRigid(tf, m);
}

Rigid34 ApplyAxisRot(const Rigid34& pre, const Vec3& u, double angle_rad) noexcept {
    if (angle_rad == 0.0) return pre;
    const double c = std::cos(angle_rad), s = std::sin(angle_rad), v = 1.0 - c;
    const double ux = u[0], uy = u[1], uz = u[2];
    const Rigid34 rot{{c + ux * ux * v,      ux * uy * v - uz * s, ux * uz * v + uy * s,
                       uy * ux * v + uz * s, c + uy * uy * v,      uy * uz * v - ux * s,
                       uz * ux * v - uy * s, uz * uy * v + ux * s, c + uz * uz * v},
                      {0.0, 0.0, 0.0}};
    return MulRigid(pre, rot);
}

bool ValidDh6(const RobotKinConfig& c) noexcept {
    if (c.num_joints != MAX_ROBOT_JOINTS || c.dh_table.num_joints != MAX_ROBOT_JOINTS ||
        c.joints.size() != static_cast<std::size_t>(MAX_ROBOT_JOINTS) ||
        c.dh_table.convention != DHConvention::STANDARD_DH) return false;
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const auto& d = c.dh_table.params[i];
        const std::array<double, 7> v{d.a, d.alpha, d.d, d.theta_offset, d.sign, d.q_min, d.q_max};
        if (!c.joints[i].is_revolute || !AllFinite(v) || (d.sign != 1.0 && d.sign != -1.0) || !(d.q_min < d.q_max)) {
            return false;
        }
    }
    return true;
}

Vec3 ExtractRpyZyx(const double (&r)[9]) noexcept {
    const double r20 = std::clamp(r[6], -1.0, 1.0);
    if (r20 <= -1.0 + 1.0e-12) return {std::atan2(r[1], r[4]), kHalfPi, 0.0};
    if (r20 >= 1.0 - 1.0e-12) return {std::atan2(-r[1], r[4]), -kHalfPi, 0.0};
    return {std::atan2(r[7], r[8]), std::asin(-r20), std::atan2(r[3], r[0])};
}

double Halton(uint32_t index, uint32_t base) noexcept {
    double f = 1.0, res = 0.0;
    for (uint32_t i = index; i > 0u; i /= base) {
        f /= static_cast<double>(base);
        res += f * static_cast<double>(i % base);
    }
    return res;
}

bool EvalChain6(const UrdfChain6Pod& chain, const std::array<double, MAX_ROBOT_JOINTS>& q_rad,
                const Vec3& tcp_xyz_mm, const Vec3& tcp_rpy_rad,
                Mat4& out_tcp, std::array<Vec3, 6>* out_origins, std::array<Vec3, 6>* out_axes) noexcept {
    if (!IsValidUrdfChain6(chain) || !AllFinite(q_rad) || !AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad)) return false;
    Rigid34 tf{};
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const auto& j = chain.joints[i];
        const Rigid34 pre = ApplyPose(tf, j.origin_xyz_mm, j.origin_rpy_rad);
        const double inv_n = 1.0 / std::hypot(j.axis[0], std::hypot(j.axis[1], j.axis[2]));
        const Vec3 u{j.axis[0] * inv_n, j.axis[1] * inv_n, j.axis[2] * inv_n};
        if (out_origins != nullptr && out_axes != nullptr) {
            (*out_origins)[i] = {pre.p[0], pre.p[1], pre.p[2]};
            (*out_axes)[i] = {pre.r[0] * u[0] + pre.r[1] * u[1] + pre.r[2] * u[2],
                              pre.r[3] * u[0] + pre.r[4] * u[1] + pre.r[5] * u[2],
                              pre.r[6] * u[0] + pre.r[7] * u[1] + pre.r[8] * u[2]};
            if (!AllFinite((*out_origins)[i]) || !AllFinite((*out_axes)[i])) return false;
        }
        tf = ApplyAxisRot(pre, u, q_rad[i]);
    }
    tf = ApplyPose(ApplyPose(tf, chain.flange_xyz_mm, chain.flange_rpy_rad), tcp_xyz_mm, tcp_rpy_rad);
    const Mat4 cand{tf.r[0], tf.r[1], tf.r[2], tf.p[0],
                    tf.r[3], tf.r[4], tf.r[5], tf.p[1],
                    tf.r[6], tf.r[7], tf.r[8], tf.p[2],
                    0.0,     0.0,     0.0,     1.0};
    if (!AllFinite(cand)) return false;
    out_tcp = cand;
    return true;
}
}  // namespace

bool IsValidUrdfChain6(const UrdfChain6Pod& chain) noexcept {
    if (!chain.configured || !AllFinite(chain.flange_xyz_mm) || !AllFinite(chain.flange_rpy_rad)) return false;
    for (const auto& j : chain.joints) {
        if (!j.is_revolute || !AllFinite(j.origin_xyz_mm) || !AllFinite(j.origin_rpy_rad) || !AllFinite(j.axis) ||
            !std::isfinite(j.q_min_rad) || !std::isfinite(j.q_max_rad) || !(j.q_min_rad < j.q_max_rad)) {
            return false;
        }
        const double n = std::hypot(j.axis[0], std::hypot(j.axis[1], j.axis[2]));
        if (!std::isfinite(n) || std::abs(n - 1.0) > 1.0e-6) return false;
    }
    return true;
}

bool ComputeUrdfForwardKinematics6(const UrdfChain6Pod& chain, const std::array<double, MAX_ROBOT_JOINTS>& q_rad,
                                   const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                                   FkTransform& out_tcp) noexcept {
    Mat4 cand{};
    if (!EvalChain6(chain, q_rad, tcp_xyz_mm, tcp_rpy_rad, cand, nullptr, nullptr)) return false;
    out_tcp = cand;
    return true;
}

bool ComputeUrdfGeometricJacobian6(const UrdfChain6Pod& chain, const std::array<double, MAX_ROBOT_JOINTS>& q_rad,
                                   const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                                   GeometricJacobian& out_jac) noexcept {
    Mat4 tip{};
    std::array<Vec3, 6> origins{}, axes{};
    if (!EvalChain6(chain, q_rad, tcp_xyz_mm, tcp_rpy_rad, tip, &origins, &axes)) return false;
    GeometricJacobian cand{};
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const Vec3 r{tip[3] - origins[i][0], tip[7] - origins[i][1], tip[11] - origins[i][2]};
        const Vec3 v{axes[i][1] * r[2] - axes[i][2] * r[1],
                     axes[i][2] * r[0] - axes[i][0] * r[2],
                     axes[i][0] * r[1] - axes[i][1] * r[0]};
        if (!AllFinite(r) || !AllFinite(v)) return false;
        for (int k = 0; k < 3; ++k) {
            cand[static_cast<std::size_t>(6 * k + i)] = v[static_cast<std::size_t>(k)];
            cand[static_cast<std::size_t>(6 * (k + 3) + i)] = axes[i][static_cast<std::size_t>(k)];
        }
    }
    out_jac = cand;
    return true;
}

bool BuildCanonicalUrdfFromStandardDh6(const RobotKinConfig& dh_cfg, UrdfChain6Pod& out_chain) noexcept {
    if (!ValidDh6(dh_cfg)) return false;
    UrdfChain6Pod c{};
    c.configured = true;
    const auto& d0 = dh_cfg.dh_table.params[0];
    c.joints[0] = {{0.0, 0.0, 0.0}, {0.0, 0.0, d0.theta_offset}, {0.0, 0.0, d0.sign}, d0.q_min, d0.q_max, true};
    for (std::size_t i = 1; i < MAX_ROBOT_JOINTS; ++i) {
        const auto& prev = dh_cfg.dh_table.params[i - 1];
        const auto& cur = dh_cfg.dh_table.params[i];
        const double ca = std::cos(prev.alpha), sa = std::sin(prev.alpha);
        const double ct = std::cos(cur.theta_offset), st = std::sin(cur.theta_offset);
        const double rx_rz[9]{ct, -st, 0.0, ca * st, ca * ct, -sa, sa * st, sa * ct, ca};
        c.joints[i] = {{prev.a, 0.0, prev.d}, ExtractRpyZyx(rx_rz), {0.0, 0.0, cur.sign}, cur.q_min, cur.q_max, true};
    }
    const auto& last = dh_cfg.dh_table.params[MAX_ROBOT_JOINTS - 1];
    c.flange_xyz_mm = {last.a, 0.0, last.d};
    c.flange_rpy_rad = {last.alpha, 0.0, 0.0};
    if (!IsValidUrdfChain6(c)) return false;
    out_chain = c;
    return true;
}

bool VerifyDhAgainstUrdf6(const RobotKinConfig& dh_cfg, const UrdfChain6Pod& urdf_chain,
                          const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                          UrdfDhParityReportPod& out_report, const UrdfDhParityConfigPod& parity_cfg) noexcept {
    out_report = {};
    if (!ValidDh6(dh_cfg) || !IsValidUrdfChain6(urdf_chain) || !AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad) ||
        !std::isfinite(parity_cfg.pos_tol_mm) || parity_cfg.pos_tol_mm <= 0.0 ||
        !std::isfinite(parity_cfg.ori_tol_rad) || parity_cfg.ori_tol_rad <= 0.0 ||
        parity_cfg.halton_samples == 0u || parity_cfg.halton_samples > 1024u) {
        return false;
    }
    constexpr uint32_t kPrimes[6] = {2u, 3u, 5u, 7u, 11u, 13u};
    const uint16_t total = static_cast<uint16_t>(2u + parity_cfg.halton_samples);
    double max_p = 0.0, max_o = 0.0;
    for (uint16_t s = 0; s < total; ++s) {
        std::array<double, 6> q{};
        for (std::size_t j = 0; j < MAX_ROBOT_JOINTS; ++j) {
            const double lo = dh_cfg.dh_table.params[j].q_min, hi = dh_cfg.dh_table.params[j].q_max;
            const double u = (s == 0u) ? std::clamp(0.0, lo, hi)
                           : ((s == 1u) ? (0.5 * lo + 0.5 * hi)
                                        : (lo + (0.1 + 0.8 * Halton(s - 1u, kPrimes[j])) * (hi - lo)));
            q[j] = std::clamp(u, lo, hi);
        }
        Mat4 tf_dh{}, tf_urdf{};
        if (!ComputeForwardKinematics(dh_cfg, q, tcp_xyz_mm, tcp_rpy_rad, tf_dh) ||
            !ComputeUrdfForwardKinematics6(urdf_chain, q, tcp_xyz_mm, tcp_rpy_rad, tf_urdf)) {
            return false;
        }
        const double dp = std::hypot(tf_dh[3] - tf_urdf[3],
                                     std::hypot(tf_dh[7] - tf_urdf[7], tf_dh[11] - tf_urdf[11]));
        double tr = 0.0;
        for (int c = 0; c < 3; ++c) {
            tr += tf_dh[static_cast<std::size_t>(c)] * tf_urdf[static_cast<std::size_t>(c)] +
                  tf_dh[static_cast<std::size_t>(4 + c)] * tf_urdf[static_cast<std::size_t>(4 + c)] +
                  tf_dh[static_cast<std::size_t>(8 + c)] * tf_urdf[static_cast<std::size_t>(8 + c)];
        }
        const double ang = std::acos(std::clamp(0.5 * (tr - 1.0), -1.0, 1.0));
        if (!std::isfinite(dp) || !std::isfinite(ang)) return false;
        max_p = std::max(max_p, dp);
        max_o = std::max(max_o, ang);
    }
    const bool ok = (max_p <= parity_cfg.pos_tol_mm) && (max_o <= parity_cfg.ori_tol_rad);
    out_report = {max_p, max_o, total, ok};
    return ok;
}
}  // namespace robotcore::kinematics
