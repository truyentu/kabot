#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/RedundantWorkcellQp8.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/GeometricJacobian.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include "robotcore/kinematics/NumericalIk6.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace robotcore::kinematics {
namespace {
using Vec3 = std::array<double, 3>;
bool Fin(double v) noexcept { return std::isfinite(v); }
template <std::size_t N> bool AllFin(const std::array<double, N>& a) noexcept { for (double v : a) if (!Fin(v)) return false; return true; }
Vec3 Cross3(const Vec3& a, const Vec3& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double Dot3(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 MulR3(const FkTransform& T, const Vec3& v) noexcept { return {T[0] * v[0] + T[1] * v[1] + T[2] * v[2], T[4] * v[0] + T[5] * v[1] + T[6] * v[2], T[8] * v[0] + T[9] * v[1] + T[10] * v[2]}; }
Vec3 MulRt3(const FkTransform& T, const Vec3& v) noexcept { return {T[0] * v[0] + T[4] * v[1] + T[8] * v[2], T[1] * v[0] + T[5] * v[1] + T[9] * v[2], T[2] * v[0] + T[6] * v[1] + T[10] * v[2]}; }
bool ValidSe3(const FkTransform& t) noexcept {
    if (!AllFin(t) || std::abs(t[12]) > 1e-9 || std::abs(t[13]) > 1e-9 || std::abs(t[14]) > 1e-9 || std::abs(t[15] - 1.0) > 1e-9) return false;
    for (int r = 0; r < 3; ++r) for (int c = r; c < 3; ++c)
        if (std::abs(t[4 * r] * t[4 * c] + t[4 * r + 1] * t[4 * c + 1] + t[4 * r + 2] * t[4 * c + 2] - (r == c ? 1.0 : 0.0)) > 1e-6) return false;
    return std::abs(t[0] * (t[5] * t[10] - t[6] * t[9]) - t[1] * (t[4] * t[10] - t[6] * t[8]) + t[2] * (t[4] * t[9] - t[5] * t[8]) - 1.0) <= 1e-6;
}
FkTransform MulSe3(const FkTransform& a, const FkTransform& b) noexcept {
    FkTransform c{};
    for (std::size_t r = 0; r < 4; ++r) for (std::size_t col = 0; col < 4; ++col) for (std::size_t k = 0; k < 4; ++k) c[4 * r + col] += a[4 * r + k] * b[4 * k + col];
    return c;
}
FkTransform InvSe3(const FkTransform& t) noexcept {
    return {t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]), t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]),
            t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0.0, 0.0, 0.0, 1.0};
}
bool SolveSpdSubspace(std::size_t m, const std::array<double, 64>& A, const std::array<double, 8>& b, std::array<double, 8>& x) noexcept {
    std::array<double, 64> L{}; std::array<double, 8> y{};
    for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t j = 0; j <= i; ++j) {
            double s = A[8 * i + j]; for (std::size_t k = 0; k < j; ++k) s -= L[8 * i + k] * L[8 * j + k];
            if (i == j) { if (!Fin(s) || s <= 1.0e-18) return false; L[9 * i] = std::sqrt(s); } else L[8 * i + j] = s / L[9 * j];
        }
        double sy = b[i]; for (std::size_t k = 0; k < i; ++k) sy -= L[8 * i + k] * y[k];
        y[i] = sy / L[9 * i]; if (!Fin(y[i])) return false;
    }
    for (std::size_t rev = 0; rev < m; ++rev) {
        const std::size_t i = m - 1 - rev; double s = y[i];
        for (std::size_t k = i + 1; k < m; ++k) s -= L[8 * k + i] * x[k];
        x[i] = s / L[9 * i]; if (!Fin(x[i])) return false;
    }
    return true;
}
double ComputeKktResidual(const std::array<double, 64>& H, const std::array<double, 8>& f, const std::array<double, 8>& l,
                          const std::array<double, 8>& h, const std::array<double, 8>& u, std::array<double, 8>& out_g) noexcept {
    double res = 0.0;
    for (std::size_t i = 0; i < 8; ++i) {
        if (!Fin(u[i])) return std::numeric_limits<double>::quiet_NaN();
        double gi = f[i]; for (std::size_t j = 0; j < 8; ++j) gi += H[8 * i + j] * u[j];
        if (!Fin(gi)) return std::numeric_limits<double>::quiet_NaN();
        out_g[i] = gi; if (h[i] - l[i] <= 1.0e-14) continue;
        res = std::max(res, (u[i] <= l[i] + 1.0e-12) ? std::max(0.0, -gi) : ((u[i] >= h[i] - 1.0e-12) ? std::max(0.0, gi) : std::abs(gi)));
    }
    return res;
}
}  // namespace
const char* ToString(WorkcellQpStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_INPUT", "OUT_OF_LIMITS", "INFEASIBLE_BOUNDS", "NOT_CONVERGED"};
    return static_cast<unsigned>(s) < 5u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
WorkcellQpStatus ComputeRelativeWorkcellJacobian8(
    const RobotKinConfig& arm_cfg, const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const PositionerConfigPod& pos_cfg, const FkTransform& world_to_robot_base, const std::array<double, 6>& q_arm_rad,
    double e1_rad, double e2_rad, RelativeJacobian6x8& out_j_rel, FkTransform* out_workpiece_to_tcp) noexcept {
    if (!ValidSe3(world_to_robot_base) || !AllFin(tcp_xyz_mm) || !AllFin(tcp_rpy_rad) || !AllFin(q_arm_rad) || !Fin(e1_rad) || !Fin(e2_rad))
        return WorkcellQpStatus::INVALID_INPUT;
    FkTransform arm_fk{}; GeometricJacobian arm_jac{}; PositionerFkResultPod pfk{}; PositionerJacobian6x2 pos_jac{};
    if (!ComputeForwardKinematics(arm_cfg, q_arm_rad, tcp_xyz_mm, tcp_rpy_rad, arm_fk) ||
        !ComputeGeometricJacobian(arm_cfg, q_arm_rad, tcp_xyz_mm, tcp_rpy_rad, arm_jac) ||
        ComputePositionerFk(pos_cfg, e1_rad, e2_rad, pfk, false) != PositionerStatus::OK ||
        ComputePositionerJacobian(pos_cfg, e1_rad, e2_rad, pos_jac) != PositionerStatus::OK) return WorkcellQpStatus::INVALID_INPUT;
    const FkTransform T_w_tcp = MulSe3(world_to_robot_base, arm_fk), T_wp_tcp = MulSe3(InvSe3(pfk.world_to_workpiece), T_w_tcp);
    if (!AllFin(T_wp_tcp)) return WorkcellQpStatus::INVALID_INPUT;
    RelativeJacobian6x8 cand{};
    for (std::size_t col = 0; col < 6; ++col) {
        const Vec3 v_wp = MulRt3(pfk.world_to_workpiece, MulR3(world_to_robot_base, {arm_jac[col], arm_jac[6 + col], arm_jac[12 + col]}));
        const Vec3 w_wp = MulRt3(pfk.world_to_workpiece, MulR3(world_to_robot_base, {arm_jac[18 + col], arm_jac[24 + col], arm_jac[30 + col]}));
        for (std::size_t r = 0; r < 3; ++r) { cand[8 * r + col] = v_wp[r]; cand[8 * (3 + r) + col] = w_wp[r]; }
    }
    const Vec3 r_fp_tcp{T_w_tcp[3] - pfk.faceplate_xyz_mm[0], T_w_tcp[7] - pfk.faceplate_xyz_mm[1], T_w_tcp[11] - pfk.faceplate_xyz_mm[2]};
    for (std::size_t k = 0; k < 2; ++k) {
        const Vec3 v_fp{pos_jac[k], pos_jac[2 + k], pos_jac[4 + k]}, w_fp{pos_jac[6 + k], pos_jac[8 + k], pos_jac[10 + k]}, cw = Cross3(w_fp, r_fp_tcp);
        const Vec3 neg_v = MulRt3(pfk.world_to_workpiece, {-(v_fp[0] + cw[0]), -(v_fp[1] + cw[1]), -(v_fp[2] + cw[2])});
        const Vec3 neg_w = MulRt3(pfk.world_to_workpiece, {-w_fp[0], -w_fp[1], -w_fp[2]});
        for (std::size_t r = 0; r < 3; ++r) { cand[8 * r + 6 + k] = neg_v[r]; cand[8 * (3 + r) + 6 + k] = neg_w[r]; }
    }
    if (!AllFin(cand)) return WorkcellQpStatus::INVALID_INPUT;
    out_j_rel = cand; if (out_workpiece_to_tcp != nullptr) *out_workpiece_to_tcp = T_wp_tcp;
    return WorkcellQpStatus::OK;
}
WorkcellQpStatus ComputeWorkcellGravityJacobian8(
    const PositionerConfigPod& pos_cfg, const std::array<double, 3>& seam_normal_wp, const std::array<double, 3>& gravity_world,
    double e1_rad, double e2_rad, GravityJacobian2x8& out_j_grav, std::array<double, 2>& out_tangent_err_rad) noexcept {
    if (!AllFin(seam_normal_wp) || !AllFin(gravity_world) || !Fin(e1_rad) || !Fin(e2_rad)) return WorkcellQpStatus::INVALID_INPUT;
    const double nn = std::hypot(seam_normal_wp[0], std::hypot(seam_normal_wp[1], seam_normal_wp[2])), gn = std::hypot(gravity_world[0], std::hypot(gravity_world[1], gravity_world[2]));
    PositionerFkResultPod pfk{}; PositionerJacobian6x2 pjac{};
    if (nn <= 1.0e-9 || gn <= 1.0e-9 || ComputePositionerFk(pos_cfg, e1_rad, e2_rad, pfk, false) != PositionerStatus::OK ||
        ComputePositionerJacobian(pos_cfg, e1_rad, e2_rad, pjac) != PositionerStatus::OK) return WorkcellQpStatus::INVALID_INPUT;
    const Vec3 nw = MulR3(pfk.world_to_workpiece, {seam_normal_wp[0] / nn, seam_normal_wp[1] / nn, seam_normal_wp[2] / nn});
    const Vec3 d{-gravity_world[0] / gn, -gravity_world[1] / gn, -gravity_world[2] / gn};
    Vec3 t1 = Cross3(nw, (std::abs(nw[0]) < 0.9) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
    const double t1n = std::hypot(t1[0], std::hypot(t1[1], t1[2])); t1 = {t1[0] / t1n, t1[1] / t1n, t1[2] / t1n};
    const Vec3 t2 = Cross3(nw, t1), dn0 = Cross3({pjac[6], pjac[8], pjac[10]}, nw), dn1 = Cross3({pjac[7], pjac[9], pjac[11]}, nw);
    out_j_grav.fill(0.0);
    out_j_grav[6] = Dot3(t1, dn0); out_j_grav[7] = Dot3(t1, dn1); out_j_grav[14] = Dot3(t2, dn0); out_j_grav[15] = Dot3(t2, dn1);
    const double dot_nd = std::clamp(Dot3(nw, d), -1.0, 1.0);
    const Vec3 p_tan{d[0] - dot_nd * nw[0], d[1] - dot_nd * nw[1], d[2] - dot_nd * nw[2]};
    const double pn = std::hypot(p_tan[0], std::hypot(p_tan[1], p_tan[2])), theta = std::atan2(pn, dot_nd);
    const double n0 = std::hypot(dn0[0], std::hypot(dn0[1], dn0[2])), n1 = std::hypot(dn1[0], std::hypot(dn1[1], dn1[2]));
    const Vec3 esc = (n0 >= n1 && n0 > 1e-12) ? Vec3{dn0[0] / n0, dn0[1] / n0, dn0[2] / n0} : ((n1 > 1e-12) ? Vec3{dn1[0] / n1, dn1[1] / n1, dn1[2] / n1} : t1);
    const Vec3 v_geo = (pn > 1e-12) ? Vec3{p_tan[0] * (theta / pn), p_tan[1] * (theta / pn), p_tan[2] * (theta / pn)} : Vec3{esc[0] * theta, esc[1] * theta, esc[2] * theta};
    out_tangent_err_rad = {Dot3(t1, v_geo), Dot3(t2, v_geo)};
    return (AllFin(out_j_grav) && AllFin(out_tangent_err_rad)) ? WorkcellQpStatus::OK : WorkcellQpStatus::INVALID_INPUT;
}
WorkcellQpStatus SolveRedundantWorkcellQp8(
    const RelativeJacobian6x8& j_rel, const GravityJacobian2x8& j_grav, const std::array<double, 6>& desired_twist_wp,
    const std::array<double, 2>& desired_grav_rate, const std::array<double, 8>& current_q_rad, const std::array<double, 8>& current_qd_rad_s,
    const WorkcellQpLimits8Pod& limits, const WorkcellQpConfigPod& qp_cfg, WorkcellQpSolutionPod& out) noexcept {
    out = {};
    if (!AllFin(j_rel) || !AllFin(j_grav) || !AllFin(desired_twist_wp) || !AllFin(desired_grav_rate) || !AllFin(current_q_rad) ||
        !AllFin(current_qd_rad_s) || !AllFin(limits.q_min_rad) || !AllFin(limits.q_max_rad) || !AllFin(limits.qd_max_rad_s) ||
        !AllFin(limits.qdd_max_rad_s2) || !AllFin(qp_cfg.joint_vel_weights) || !Fin(qp_cfg.slack_primary_weight) ||
        qp_cfg.slack_primary_weight <= 0.0 || !Fin(qp_cfg.slack_gravity_weight) || qp_cfg.slack_gravity_weight < 0.0 ||
        !Fin(qp_cfg.linear_scale_mm) || qp_cfg.linear_scale_mm <= 0.0 || !Fin(qp_cfg.kp_pos_s) || qp_cfg.kp_pos_s < 0.0 ||
        !Fin(qp_cfg.ko_ori_s) || qp_cfg.ko_ori_s < 0.0 || !Fin(qp_cfg.ks_gravity_s) || qp_cfg.ks_gravity_s < 0.0 ||
        !Fin(qp_cfg.nullspace_limit_gain) || qp_cfg.nullspace_limit_gain < 0.0 || !Fin(qp_cfg.dt_s) || qp_cfg.dt_s <= 0.0 || qp_cfg.dt_s > 1.0)
        return WorkcellQpStatus::INVALID_INPUT;
    std::array<double, 8> lo{}, hi{}, g_null{};
    for (std::size_t i = 0; i < 8; ++i) {
        if (qp_cfg.joint_vel_weights[i] <= 0.0 || limits.q_min_rad[i] >= limits.q_max_rad[i] ||
            limits.qd_max_rad_s[i] <= 0.0 || (limits.enforce_acceleration && limits.qdd_max_rad_s2[i] <= 0.0)) return WorkcellQpStatus::INVALID_INPUT;
        if (current_q_rad[i] < limits.q_min_rad[i] - 1.0e-9 || current_q_rad[i] > limits.q_max_rad[i] + 1.0e-9) return WorkcellQpStatus::OUT_OF_LIMITS;
        double l_i = std::max(-limits.qd_max_rad_s[i], (limits.q_min_rad[i] - current_q_rad[i]) / qp_cfg.dt_s);
        double h_i = std::min(+limits.qd_max_rad_s[i], (limits.q_max_rad[i] - current_q_rad[i]) / qp_cfg.dt_s);
        if (limits.enforce_acceleration) { l_i = std::max(l_i, current_qd_rad_s[i] - limits.qdd_max_rad_s2[i] * qp_cfg.dt_s); h_i = std::min(h_i, current_qd_rad_s[i] + limits.qdd_max_rad_s2[i] * qp_cfg.dt_s); }
        if (!Fin(l_i) || !Fin(h_i)) return WorkcellQpStatus::INVALID_INPUT;
        if (l_i > h_i + 1.0e-9) return WorkcellQpStatus::INFEASIBLE_BOUNDS;
        if (l_i > h_i) { l_i = 0.5 * (l_i + h_i); h_i = l_i; }
        lo[i] = l_i; hi[i] = h_i;
        const double span = std::max(1.0e-6, limits.q_max_rad[i] - limits.q_min_rad[i]);
        g_null[i] = -qp_cfg.nullspace_limit_gain * ((current_q_rad[i] - 0.5 * (limits.q_min_rad[i] + limits.q_max_rad[i])) / (span * span));
    }
    const double inv_lin = 1.0 / qp_cfg.linear_scale_mm;
    std::array<double, 48> js{}; std::array<double, 6> b1{}; std::array<double, 64> H{}; std::array<double, 8> f{};
    for (std::size_t i = 0; i < 8; ++i) { H[9 * i] = qp_cfg.joint_vel_weights[i]; f[i] = -g_null[i]; }
    for (std::size_t r = 0; r < 6; ++r) {
        const double sc = (r < 3) ? inv_lin : 1.0; b1[r] = desired_twist_wp[r] * sc;
        for (std::size_t c = 0; c < 8; ++c) js[8 * r + c] = j_rel[8 * r + c] * sc;
        for (std::size_t i = 0; i < 8; ++i) {
            f[i] -= qp_cfg.slack_primary_weight * js[8 * r + i] * b1[r];
            for (std::size_t k = 0; k < 8; ++k) H[8 * i + k] += qp_cfg.slack_primary_weight * js[8 * r + i] * js[8 * r + k];
        }
    }
    for (std::size_t r = 0; r < 2; ++r) for (std::size_t i = 0; i < 8; ++i) {
        f[i] -= qp_cfg.slack_gravity_weight * j_grav[8 * r + i] * desired_grav_rate[r];
        for (std::size_t k = 0; k < 8; ++k) H[8 * i + k] += qp_cfg.slack_gravity_weight * j_grav[8 * r + i] * j_grav[8 * r + k];
    }
    if (!AllFin(js) || !AllFin(b1) || !AllFin(H) || !AllFin(f)) return WorkcellQpStatus::INVALID_INPUT;
    std::array<double, 8> u{}, neg_f{}, g{}; for (std::size_t i = 0; i < 8; ++i) neg_f[i] = -f[i];
    uint8_t iters = 0; bool unc_ok = SolveSpdSubspace(8u, H, neg_f, u);
    for (std::size_t i = 0; unc_ok && i < 8; ++i) unc_ok = (u[i] >= lo[i] && u[i] <= hi[i]);
    if (!unc_ok) {
        std::array<int8_t, 8> st{};
        for (std::size_t i = 0; i < 8; ++i) { u[i] = std::clamp(0.0, lo[i], hi[i]); st[i] = (hi[i] - lo[i] <= 1.0e-14) ? int8_t{-1} : int8_t{0}; }
        for (uint8_t it = 0; it < 28; ++it) {
            iters = static_cast<uint8_t>(it + 1u);
            if (!Fin(ComputeKktResidual(H, f, lo, hi, u, g))) break;
            std::array<std::size_t, 8> free_idx{}; std::size_t m = 0;
            for (std::size_t i = 0; i < 8; ++i) if (st[i] == 0) free_idx[m++] = i;
            std::array<double, 8> d{}; double max_d = 0.0;
            if (m > 0) {
                std::array<double, 64> Hff{}; std::array<double, 8> rhs{}, df{};
                for (std::size_t a = 0; a < m; ++a) { rhs[a] = -g[free_idx[a]]; for (std::size_t b = 0; b < m; ++b) Hff[8 * a + b] = H[8 * free_idx[a] + free_idx[b]]; }
                if (!SolveSpdSubspace(m, Hff, rhs, df)) break;
                for (std::size_t a = 0; a < m; ++a) { d[free_idx[a]] = df[a]; max_d = std::max(max_d, std::abs(df[a])); }
            }
            if (max_d > 1.0e-12) {
                double alpha = 1.0; int blk = -1; int8_t blk_side = 0;
                for (std::size_t a = 0; a < m; ++a) {
                    const std::size_t idx = free_idx[a];
                    if (d[idx] < -1.0e-15 && (lo[idx] - u[idx]) / d[idx] < alpha) { alpha = std::max(0.0, (lo[idx] - u[idx]) / d[idx]); blk = static_cast<int>(idx); blk_side = -1; }
                    else if (d[idx] > 1.0e-15 && (hi[idx] - u[idx]) / d[idx] < alpha) { alpha = std::max(0.0, (hi[idx] - u[idx]) / d[idx]); blk = static_cast<int>(idx); blk_side = +1; }
                }
                for (std::size_t a = 0; a < m; ++a) { const std::size_t idx = free_idx[a]; u[idx] = std::clamp(u[idx] + alpha * d[idx], lo[idx], hi[idx]); }
                if (blk >= 0) { const auto bi = static_cast<std::size_t>(blk); u[bi] = (blk_side < 0) ? lo[bi] : hi[bi]; st[bi] = blk_side; continue; }
            }
            if (!Fin(ComputeKktResidual(H, f, lo, hi, u, g))) break;
            int rel = -1; double best_viol = 1.0e-11;
            for (std::size_t i = 0; i < 8; ++i) {
                if (hi[i] - lo[i] <= 1.0e-14 || st[i] == 0) continue;
                const double v = (st[i] < 0) ? -g[i] : g[i]; if (v > best_viol) { best_viol = v; rel = static_cast<int>(i); }
            }
            if (rel < 0) break;
            st[static_cast<std::size_t>(rel)] = 0;
        }
    }
    double kkt = ComputeKktResidual(H, f, lo, hi, u, g);
    for (int sw = 0; sw < 40 && Fin(kkt) && kkt > 1.0e-10; ++sw) {
        for (std::size_t i = 0; i < 8; ++i) {
            double gi = f[i]; for (std::size_t j = 0; j < 8; ++j) gi += H[8 * i + j] * u[j];
            if (!Fin(gi) || H[9 * i] <= 0.0) { kkt = std::numeric_limits<double>::quiet_NaN(); break; }
            u[i] = std::clamp(u[i] - gi / H[9 * i], lo[i], hi[i]);
        }
        if (Fin(kkt)) kkt = ComputeKktResidual(H, f, lo, hi, u, g);
    }
    WorkcellQpSolutionPod cand{}; cand.dq_rad_s = u; double cost = 0.0;
    for (std::size_t i = 0; i < 8; ++i) {
        cand.next_q_rad[i] = std::clamp(current_q_rad[i] + u[i] * qp_cfg.dt_s, limits.q_min_rad[i], limits.q_max_rad[i]);
        cost += 0.5 * qp_cfg.joint_vel_weights[i] * u[i] * u[i] - g_null[i] * u[i];
    }
    for (std::size_t r = 0; r < 6; ++r) {
        double ju = 0.0; for (std::size_t c = 0; c < 8; ++c) ju += js[8 * r + c] * u[c];
        const double s1 = b1[r] - ju; cand.primary_slack[r] = (r < 3) ? (s1 * qp_cfg.linear_scale_mm) : s1; cost += 0.5 * qp_cfg.slack_primary_weight * s1 * s1;
    }
    for (std::size_t r = 0; r < 2; ++r) {
        double ju = 0.0; for (std::size_t c = 0; c < 8; ++c) ju += j_grav[8 * r + c] * u[c];
        cand.gravity_slack[r] = desired_grav_rate[r] - ju; cost += 0.5 * qp_cfg.slack_gravity_weight * cand.gravity_slack[r] * cand.gravity_slack[r];
    }
    double f_norm = 1.0; for (std::size_t i = 0; i < 8; ++i) f_norm = std::max(f_norm, std::abs(f[i]) + H[9 * i] * std::abs(u[i]));
    if (!Fin(kkt) || kkt > 1.0e-5 * f_norm || !Fin(cost) || !AllFin(cand.dq_rad_s) || !AllFin(cand.next_q_rad) ||
        !AllFin(cand.primary_slack) || !AllFin(cand.gravity_slack)) return WorkcellQpStatus::NOT_CONVERGED;
    cand.objective_cost = cost; cand.kkt_residual = kkt; cand.active_set_iters = iters; cand.feasible = 1u; out = cand;
    return WorkcellQpStatus::OK;
}
WorkcellQpStatus SolvePositionerLockedTcpStep8(
    const RobotKinConfig& arm_cfg, const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const PositionerConfigPod& pos_cfg, const FkTransform& world_to_robot_base, const FkTransform& locked_wp_to_tcp,
    const std::array<double, 8>& current_q_rad, const std::array<double, 8>& current_qd_rad_s, double delta_e1_rad, double delta_e2_rad,
    const WorkcellQpLimits8Pod& limits, const WorkcellQpConfigPod& qp_cfg, LockedTcpStepResultPod& out) noexcept {
    out = {};
    if (!ValidSe3(world_to_robot_base) || !ValidSe3(locked_wp_to_tcp) || !AllFin(tcp_xyz_mm) || !AllFin(tcp_rpy_rad) || !AllFin(current_q_rad) ||
        !AllFin(current_qd_rad_s) || !Fin(delta_e1_rad) || !Fin(delta_e2_rad) || !Fin(qp_cfg.dt_s) || qp_cfg.dt_s <= 0.0 || qp_cfg.dt_s > 1.0 ||
        arm_cfg.num_joints != 6 || arm_cfg.dh_table.num_joints != 6) return WorkcellQpStatus::INVALID_INPUT;
    const std::array<double, 6> seed6{current_q_rad[0], current_q_rad[1], current_q_rad[2], current_q_rad[3], current_q_rad[4], current_q_rad[5]};
    FkTransform arm0{}; PositionerFkResultPod pfk0{};
    if (!ComputeForwardKinematics(arm_cfg, seed6, tcp_xyz_mm, tcp_rpy_rad, arm0) ||
        ComputePositionerFk(pos_cfg, current_q_rad[6], current_q_rad[7], pfk0, false) != PositionerStatus::OK)
        return WorkcellQpStatus::INVALID_INPUT;
    std::array<double, 8> q_lo{}, q_hi{};
    for (std::size_t i = 0; i < 8; ++i) {
        const double cfg_lo = (i < 6) ? arm_cfg.dh_table.params[i].q_min : ((i == 6) ? pos_cfg.e1.q_min_rad : pos_cfg.e2.q_min_rad);
        const double cfg_hi = (i < 6) ? arm_cfg.dh_table.params[i].q_max : ((i == 6) ? pos_cfg.e1.q_max_rad : pos_cfg.e2.q_max_rad);
        if (!Fin(limits.q_min_rad[i]) || !Fin(limits.q_max_rad[i]) || limits.q_min_rad[i] >= limits.q_max_rad[i] || !Fin(cfg_lo) || !Fin(cfg_hi) ||
            cfg_lo >= cfg_hi || !Fin(limits.qd_max_rad_s[i]) || limits.qd_max_rad_s[i] <= 0.0 || (limits.enforce_acceleration && (!Fin(limits.qdd_max_rad_s2[i]) || limits.qdd_max_rad_s2[i] <= 0.0)))
            return WorkcellQpStatus::INVALID_INPUT;
        const double eff_lo = std::max(limits.q_min_rad[i], cfg_lo), eff_hi = std::min(limits.q_max_rad[i], cfg_hi);
        if (eff_lo > eff_hi) return WorkcellQpStatus::INFEASIBLE_BOUNDS;
        if (current_q_rad[i] < eff_lo - 1.0e-9 || current_q_rad[i] > eff_hi + 1.0e-9) return WorkcellQpStatus::OUT_OF_LIMITS;
        double v_lo = -limits.qd_max_rad_s[i], v_hi = +limits.qd_max_rad_s[i];
        if (limits.enforce_acceleration) { v_lo = std::max(v_lo, current_qd_rad_s[i] - limits.qdd_max_rad_s2[i] * qp_cfg.dt_s); v_hi = std::min(v_hi, current_qd_rad_s[i] + limits.qdd_max_rad_s2[i] * qp_cfg.dt_s); }
        q_lo[i] = std::max(eff_lo, current_q_rad[i] + v_lo * qp_cfg.dt_s); q_hi[i] = std::min(eff_hi, current_q_rad[i] + v_hi * qp_cfg.dt_s);
        if (!Fin(q_lo[i]) || !Fin(q_hi[i])) return WorkcellQpStatus::INVALID_INPUT;
        if (q_lo[i] > q_hi[i] + 1.0e-9) return WorkcellQpStatus::INFEASIBLE_BOUNDS;
        if (q_lo[i] > q_hi[i]) { q_lo[i] = 0.5 * (q_lo[i] + q_hi[i]); q_hi[i] = q_lo[i]; }
    }
    const double de1 = std::clamp(current_q_rad[6] + delta_e1_rad, q_lo[6], q_hi[6]) - current_q_rad[6], de2 = std::clamp(current_q_rad[7] + delta_e2_rad, q_lo[7], q_hi[7]) - current_q_rad[7];
    if (!Fin(de1) || !Fin(de2)) return WorkcellQpStatus::INVALID_INPUT;
    for (double frac : {1.0, 0.5, 0.25, 0.0}) {
        const double e1 = current_q_rad[6] + frac * de1, e2 = current_q_rad[7] + frac * de2;
        FkTransform target_rb{}, arm_fk{}, wp_fk{}; NumericalIkSolutionPod nsol{};
        if (TransformWorkpiecePoseToRobotBase(pos_cfg, world_to_robot_base, locked_wp_to_tcp, e1, e2, target_rb) != PositionerStatus::OK ||
            SolveNumericalIk6(arm_cfg, target_rb, tcp_xyz_mm, tcp_rpy_rad, seed6, nsol) != PieperIkStatus::OK || !nsol.valid) continue;
        bool in_box = true; std::array<double, 6> q_cand{};
        for (std::size_t j = 0; j < 6; ++j) { if (nsol.q[j] < q_lo[j] - 1.0e-9 || nsol.q[j] > q_hi[j] + 1.0e-9) in_box = false; q_cand[j] = std::clamp(nsol.q[j], q_lo[j], q_hi[j]); }
        if (!in_box || !ComputeForwardKinematics(arm_cfg, q_cand, tcp_xyz_mm, tcp_rpy_rad, arm_fk) ||
            TransformRobotBasePoseToWorkpiece(pos_cfg, world_to_robot_base, arm_fk, e1, e2, wp_fk) != PositionerStatus::OK) continue;
        const double dp = std::hypot(wp_fk[3] - locked_wp_to_tcp[3], std::hypot(wp_fk[7] - locked_wp_to_tcp[7], wp_fk[11] - locked_wp_to_tcp[11]));
        double r[9]{};
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r[3 * i + j] = wp_fk[4 * i] * locked_wp_to_tcp[4 * j] + wp_fk[4 * i + 1] * locked_wp_to_tcp[4 * j + 1] + wp_fk[4 * i + 2] * locked_wp_to_tcp[4 * j + 2];
        const double sv = 0.5 * std::hypot(r[7] - r[5], std::hypot(r[2] - r[6], r[3] - r[1])), da = std::atan2(sv, std::clamp(0.5 * (r[0] + r[4] + r[8] - 1.0), -1.0, 1.0));
        if (dp <= 0.05 && da <= 1.0e-3) { out = {q_cand, e1, e2, dp, da, frac, true, {}}; return WorkcellQpStatus::OK; }
    }
    return WorkcellQpStatus::NOT_CONVERGED;
}
}  // namespace robotcore::kinematics
