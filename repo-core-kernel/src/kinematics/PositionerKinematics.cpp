#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/PositionerKinematics.hpp"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace robotcore::kinematics {
namespace {
using Vec3 = Eigen::Vector3d; using Mat3 = Eigen::Matrix3d; using Mat4 = Eigen::Matrix4d;
constexpr double kPi = 3.14159265358979323846;
constexpr double Deg2Rad(double d) noexcept { return d * (kPi / 180.0); }
bool Finite3(const std::array<double, 3>& v) noexcept { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
double WrapPi(double a) noexcept { return std::atan2(std::sin(a), std::cos(a)); }

Mat3 RpyToMat3(const std::array<double, 3>& rpy) noexcept {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
    const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    Mat3 R;
    R << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
         sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
             -sp,                cp * sr,                cp * cr;
    return R;
}
Mat4 PoseXyzRpy(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) noexcept {
    Mat4 T = Mat4::Identity(); T.block<3, 3>(0, 0) = RpyToMat3(rpy);
    T(0, 3) = xyz[0]; T(1, 3) = xyz[1]; T(2, 3) = xyz[2]; return T;
}
Mat3 AxisAngleMat3(const Vec3& u, double q) noexcept {
    const double c = std::cos(q), s = std::sin(q), v = 1.0 - c;
    Mat3 R;
    R << u.x() * u.x() * v + c,          u.x() * u.y() * v - u.z() * s, u.x() * u.z() * v + u.y() * s,
         u.y() * u.x() * v + u.z() * s,  u.y() * u.y() * v + c,         u.y() * u.z() * v - u.x() * s,
         u.z() * u.x() * v - u.y() * s,  u.z() * u.y() * v + u.x() * s, u.z() * u.z() * v + c;
    return R;
}
Mat4 AxisAngleMat4(const Vec3& u, double q) noexcept {
    Mat4 T = Mat4::Identity(); T.block<3, 3>(0, 0) = AxisAngleMat3(u, q); return T;
}
FkTransform ToFk(const Mat4& m) noexcept {
    FkTransform out{}; for (int k = 0; k < 16; ++k) out[static_cast<size_t>(k)] = m(k / 4, k % 4); return out;
}
bool ParseSe3(const FkTransform& t, Mat4& out) noexcept {
    for (double x : t) if (!std::isfinite(x)) return false;
    if (std::abs(t[12]) > 1e-9 || std::abs(t[13]) > 1e-9 || std::abs(t[14]) > 1e-9 || std::abs(t[15] - 1.0) > 1e-9) return false;
    for (int k = 0; k < 12; ++k) out(k / 4, k % 4) = t[static_cast<size_t>(k)];
    out.row(3) << 0.0, 0.0, 0.0, 1.0;
    const Mat3 R = out.block<3, 3>(0, 0);
    return (R.transpose() * R - Mat3::Identity()).lpNorm<Eigen::Infinity>() <= 1e-6 && std::abs(R.determinant() - 1.0) <= 1e-6;
}
Mat4 RigidInverse(const Mat4& T) noexcept {
    Mat4 inv = Mat4::Identity(); const Mat3 Rt = T.block<3, 3>(0, 0).transpose();
    inv.block<3, 3>(0, 0) = Rt; inv.block<3, 1>(0, 3) = -Rt * T.block<3, 1>(0, 3); return inv;
}
PositionerStatus NormalizeVec(const std::array<double, 3>& raw, Vec3& out, bool require_unit) noexcept {
    if (!Finite3(raw)) return PositionerStatus::INVALID_INPUT;
    const Vec3 v(raw[0], raw[1], raw[2]); const double n = v.norm();
    if (!std::isfinite(n) || n <= 1e-9 || (require_unit && std::abs(n - 1.0) > 1e-5)) return PositionerStatus::DEGENERATE_GEOMETRY;
    out = v / n; return PositionerStatus::OK;
}
PositionerStatus ValidateConfig(const PositionerConfigPod& cfg, Vec3& a1, Vec3& a2, Mat4& mount) noexcept {
    if (static_cast<uint8_t>(cfg.mode) > 1u || !Finite3(cfg.base_xyz_mm) || !Finite3(cfg.base_rpy_rad) ||
        !std::isfinite(cfg.e1.q_min_rad) || !std::isfinite(cfg.e1.q_max_rad) || cfg.e1.q_min_rad > cfg.e1.q_max_rad ||
        !std::isfinite(cfg.e2.q_min_rad) || !std::isfinite(cfg.e2.q_max_rad) || cfg.e2.q_min_rad > cfg.e2.q_max_rad ||
        !ParseSe3(cfg.workpiece_mount, mount)) return PositionerStatus::INVALID_INPUT;
    if (cfg.mode == PositionerChainMode::URDF_CHAIN) {
        if (!Finite3(cfg.e1.origin_xyz_mm) || !Finite3(cfg.e1.origin_rpy_rad) || !Finite3(cfg.e2.origin_xyz_mm) ||
            !Finite3(cfg.e2.origin_rpy_rad) || !Finite3(cfg.faceplate_xyz_mm) || !Finite3(cfg.faceplate_rpy_rad)) return PositionerStatus::INVALID_INPUT;
        const auto s1 = NormalizeVec(cfg.e1.axis, a1, true);
        return (s1 != PositionerStatus::OK) ? s1 : NormalizeVec(cfg.e2.axis, a2, true);
    }
    if (!std::isfinite(cfg.pash_a1_mm) || !std::isfinite(cfg.pash_d1_mm) || !std::isfinite(cfg.pash_alpha_rad) ||
        !std::isfinite(cfg.pash_a2_mm) || !std::isfinite(cfg.pash_d2_mm)) return PositionerStatus::INVALID_INPUT;
    a1 = Vec3::UnitZ(); a2 = Vec3::UnitZ(); return PositionerStatus::OK;
}

struct ChainState { Vec3 o1{}, w1{}, o2{}, w2{}, p_fp{}; Mat4 T_fp = Mat4::Identity(), T_wp = Mat4::Identity(); };

PositionerStatus EvalChain(const PositionerConfigPod& cfg, double e1, double e2, bool check_limits, ChainState& st) noexcept {
    if (!std::isfinite(e1) || !std::isfinite(e2)) return PositionerStatus::INVALID_INPUT;
    Vec3 a1, a2; Mat4 mount; const auto vc = ValidateConfig(cfg, a1, a2, mount);
    if (vc != PositionerStatus::OK) return vc;
    if (check_limits && (e1 < cfg.e1.q_min_rad || e1 > cfg.e1.q_max_rad || e2 < cfg.e2.q_min_rad || e2 > cfg.e2.q_max_rad))
        return PositionerStatus::OUT_OF_LIMITS;
    const Mat4 T0 = PoseXyzRpy(cfg.base_xyz_mm, cfg.base_rpy_rad);
    if (cfg.mode == PositionerChainMode::URDF_CHAIN) {
        const Mat4 T10 = T0 * PoseXyzRpy(cfg.e1.origin_xyz_mm, cfg.e1.origin_rpy_rad);
        st.o1 = T10.block<3, 1>(0, 3); st.w1 = T10.block<3, 3>(0, 0) * a1;
        const Mat4 T20 = T10 * AxisAngleMat4(a1, e1) * PoseXyzRpy(cfg.e2.origin_xyz_mm, cfg.e2.origin_rpy_rad);
        st.o2 = T20.block<3, 1>(0, 3); st.w2 = T20.block<3, 3>(0, 0) * a2;
        st.T_fp = T20 * AxisAngleMat4(a2, e2) * PoseXyzRpy(cfg.faceplate_xyz_mm, cfg.faceplate_rpy_rad);
    } else {
        Mat4 Tx1 = Mat4::Identity(), Tx2 = Mat4::Identity();
        Tx1(0, 3) = cfg.pash_a1_mm; Tx1(2, 3) = cfg.pash_d1_mm; Tx2(0, 3) = cfg.pash_a2_mm; Tx2(2, 3) = cfg.pash_d2_mm;
        const Mat4 T10 = T0 * Tx1; st.o1 = T10.block<3, 1>(0, 3); st.w1 = T10.block<3, 1>(0, 2);
        const Mat4 T20 = T10 * AxisAngleMat4(a1, e1) * AxisAngleMat4(Vec3::UnitX(), cfg.pash_alpha_rad) * Tx2;
        st.o2 = T20.block<3, 1>(0, 3); st.w2 = T20.block<3, 1>(0, 2); st.T_fp = T20 * AxisAngleMat4(a2, e2);
    }
    st.p_fp = st.T_fp.block<3, 1>(0, 3); st.T_wp = st.T_fp * mount;
    return (st.T_fp.allFinite() && st.T_wp.allFinite()) ? PositionerStatus::OK : PositionerStatus::INVALID_INPUT;
}
double AngleBetweenUnit(const Vec3& a, const Vec3& b) noexcept { return std::atan2(a.cross(b).norm(), std::clamp(a.dot(b), -1.0, 1.0)); }
Eigen::Vector2d Solve2x2Dls(const Eigen::Matrix<double, 3, 2>& J, const Vec3& err, double lambda) noexcept {
    const Eigen::Matrix2d H = J.transpose() * J + (lambda * lambda) * Eigen::Matrix2d::Identity();
    const Eigen::Vector2d g = J.transpose() * err;
    const double det = H(0, 0) * H(1, 1) - H(0, 1) * H(1, 0);
    if (!std::isfinite(det) || std::abs(det) <= 1e-24) return Eigen::Vector2d::Zero();
    return Eigen::Vector2d((H(1, 1) * g(0) - H(0, 1) * g(1)) / det, (-H(1, 0) * g(0) + H(0, 0) * g(1)) / det);
}

PositionerStatus SolveGravityImpl(const PositionerConfigPod& cfg, const std::array<double, 3>& seam_normal_wp,
    const std::array<double, 3>& gravity_world, double ref_e1, double ref_e2, double tol_rad,
    PositionerGravitySolutionsPod& out, double& min_unclamped_res) noexcept {
    Vec3 a1, a2, n_wp, g_unit; Mat4 mount;
    auto st = ValidateConfig(cfg, a1, a2, mount);
    if (st != PositionerStatus::OK) return st;
    if ((st = NormalizeVec(seam_normal_wp, n_wp, false)) != PositionerStatus::OK) return st;
    if ((st = NormalizeVec(gravity_world, g_unit, false)) != PositionerStatus::OK) return st;
    const Vec3 anti_g = -g_unit;
    Mat3 RA = RpyToMat3(cfg.base_rpy_rad), RB = Mat3::Identity(), RC = mount.block<3, 3>(0, 0);
    if (cfg.mode == PositionerChainMode::URDF_CHAIN) {
        RA = RA * RpyToMat3(cfg.e1.origin_rpy_rad); RB = RpyToMat3(cfg.e2.origin_rpy_rad); RC = RpyToMat3(cfg.faceplate_rpy_rad) * RC;
    } else {
        RB = AxisAngleMat3(Vec3::UnitX(), cfg.pash_alpha_rad);
    }
    const Vec3 u = RC * n_wp, d = RA.transpose() * anti_g, m = RB.transpose() * a1;
    const Vec3 u_par = a2.dot(u) * a2, u_perp = u - u_par, u_cross = a2.cross(u);
    const double C = m.dot(u_par), A = m.dot(u_perp), B = m.dot(u_cross), R_ab = std::hypot(A, B), tau = a1.dot(d) - C;
    const double e2_def = std::clamp(ref_e2, cfg.e2.q_min_rad, cfg.e2.q_max_rad);
    double e2_roots[2]{e2_def, WrapPi(e2_def + kPi)};
    if (R_ab > 1e-12) {
        const double phi = std::atan2(B, A);
        if (std::abs(tau) <= R_ab) {
            const double delta = std::acos(std::clamp(tau / R_ab, -1.0, 1.0));
            e2_roots[0] = WrapPi(phi + delta); e2_roots[1] = WrapPi(phi - delta);
        } else {
            e2_roots[0] = (tau > 0.0) ? phi : WrapPi(phi + kPi);
            e2_roots[1] = WrapPi(e2_roots[0] + kPi);
        }
    }
    min_unclamped_res = kPi;
    std::array<PositionerIkSolutionPod, 20> pool{}; std::size_t pool_n = 0;
    for (double e2_b : e2_roots) {
        const Vec3 w = RB * (u_par + u_perp * std::cos(e2_b) + u_cross * std::sin(e2_b));
        const double c1 = a1.dot(d) * a1.dot(w), ca = d.dot(w) - c1, cb = d.dot(a1.cross(w));
        const double e1_b = (std::hypot(ca, cb) > 1e-12) ? std::atan2(cb, ca) : std::clamp(ref_e1, cfg.e1.q_min_rad, cfg.e1.q_max_rad);
        min_unclamped_res = std::min(min_unclamped_res, AngleBetweenUnit(RA * (AxisAngleMat3(a1, e1_b) * (RB * (AxisAngleMat3(a2, e2_b) * u))), anti_g));
        for (int k1 = -1; k1 <= 1; ++k1) {
            for (int k2 = -1; k2 <= 1; ++k2) {
                const double q1 = e1_b + 2.0 * kPi * k1, q2 = e2_b + 2.0 * kPi * k2;
                if (!std::isfinite(q1) || !std::isfinite(q2)) continue;
                const bool in_lim = (q1 >= cfg.e1.q_min_rad && q1 <= cfg.e1.q_max_rad && q2 >= cfg.e2.q_min_rad && q2 <= cfg.e2.q_max_rad);
                if (!in_lim && !(k1 == 0 && k2 == 0)) continue;
                bool dup = false;
                for (std::size_t p = 0; p < pool_n; ++p)
                    if (std::abs(pool[p].e1_rad - q1) < 1e-5 && std::abs(pool[p].e2_rad - q2) < 1e-5) { dup = true; break; }
                if (!dup && pool_n < pool.size()) {
                    const double res_rad = AngleBetweenUnit(RA * (AxisAngleMat3(a1, q1) * (RB * (AxisAngleMat3(a2, q2) * u))), anti_g);
                    pool[pool_n++] = {q1, q2, res_rad, in_lim, in_lim && (res_rad <= tol_rad), 0u, {}};
                }
            }
        }
    }
    auto better = [ref_e1, ref_e2](const PositionerIkSolutionPod& x, const PositionerIkSolutionPod& y) noexcept {
        if (x.within_limits != y.within_limits) return x.within_limits > y.within_limits;
        if (x.converged != y.converged) return x.converged > y.converged;
        const double bx = x.converged ? 0.0 : std::floor(x.residual_rad * 1.0e9);
        const double by = y.converged ? 0.0 : std::floor(y.residual_rad * 1.0e9);
        if (bx != by) return bx < by;
        const double dx = std::hypot(x.e1_rad - ref_e1, x.e2_rad - ref_e2);
        const double dy = std::hypot(y.e1_rad - ref_e1, y.e2_rad - ref_e2);
        return (dx != dy) ? (dx < dy) : (x.residual_rad < y.residual_rad);
    };
    for (std::size_t i = 1; i < pool_n; ++i)
        for (std::size_t j = i; j > 0 && better(pool[j], pool[j - 1]); --j) std::swap(pool[j], pool[j - 1]);
    PositionerGravitySolutionsPod res{}; res.count = static_cast<uint32_t>(std::min<std::size_t>(pool_n, 4u));
    for (uint32_t i = 0; i < res.count; ++i) { res.solutions[i] = pool[i]; if (pool[i].within_limits) ++res.valid_in_limits_count; }
    out = res; return PositionerStatus::OK;
}

PositionerStatus TransformBetweenFrames(const PositionerConfigPod& cfg, const FkTransform& world_rb,
    const FkTransform& in_pose, double e1, double e2, bool wp_to_rb, FkTransform& out_pose) noexcept {
    Mat4 T_w_rb, T_in;
    if (!ParseSe3(world_rb, T_w_rb) || !ParseSe3(in_pose, T_in)) return PositionerStatus::INVALID_INPUT;
    ChainState cs; const auto st = EvalChain(cfg, e1, e2, true, cs);
    if (st != PositionerStatus::OK) return st;
    const Mat4 M = wp_to_rb ? (RigidInverse(T_w_rb) * cs.T_wp * T_in) : (RigidInverse(cs.T_wp) * T_w_rb * T_in);
    if (!M.allFinite()) return PositionerStatus::INVALID_INPUT;
    out_pose = ToFk(M); return PositionerStatus::OK;
}
}  // namespace

const char* ToString(PositionerStatus s) noexcept {
    static const char* const kNames[] = {"OK", "INVALID_INPUT", "OUT_OF_LIMITS", "DEGENERATE_GEOMETRY", "NOT_CONVERGED"};
    return static_cast<unsigned>(s) < 5u ? kNames[static_cast<unsigned>(s)] : "UNKNOWN";
}
PositionerConfigPod MakeDefaultD500PositionerConfig() noexcept {
    PositionerConfigPod c{}; c.base_xyz_mm = {1500.0, 0.0, 0.0};
    c.e1.origin_xyz_mm = {0.0, 0.0, 380.0}; c.e1.axis = {0.0, -1.0, 0.0};
    c.e1.q_min_rad = Deg2Rad(-135.0); c.e1.q_max_rad = Deg2Rad(135.0);
    c.e2.axis = {0.0, 0.0, -1.0}; c.e2.q_min_rad = Deg2Rad(-200.0); c.e2.q_max_rad = Deg2Rad(200.0);
    c.faceplate_xyz_mm = {0.0, 0.0, 150.0}; c.pash_a1_mm = 1500.0; c.pash_alpha_rad = kPi * 0.5; c.pash_d2_mm = 380.0;
    return c;
}
PositionerStatus ComputePositionerFk(const PositionerConfigPod& cfg, double e1_rad, double e2_rad,
                                     PositionerFkResultPod& out, bool check_limits) noexcept {
    ChainState st; const auto status = EvalChain(cfg, e1_rad, e2_rad, check_limits, st);
    if (status != PositionerStatus::OK) return status;
    out.world_to_faceplate = ToFk(st.T_fp); out.world_to_workpiece = ToFk(st.T_wp);
    out.faceplate_xyz_mm = {st.p_fp.x(), st.p_fp.y(), st.p_fp.z()}; out.valid = true; return PositionerStatus::OK;
}
PositionerStatus ComputePositionerJacobian(const PositionerConfigPod& cfg, double e1_rad, double e2_rad,
                                           PositionerJacobian6x2& out_jac) noexcept {
    ChainState st; const auto status = EvalChain(cfg, e1_rad, e2_rad, false, st);
    if (status != PositionerStatus::OK) return status;
    const Vec3 v1 = st.w1.cross(st.p_fp - st.o1), v2 = st.w2.cross(st.p_fp - st.o2);
    if (!v1.allFinite() || !v2.allFinite() || !st.w1.allFinite() || !st.w2.allFinite()) return PositionerStatus::INVALID_INPUT;
    out_jac = {v1.x(), v2.x(), v1.y(), v2.y(), v1.z(), v2.z(), st.w1.x(), st.w2.x(), st.w1.y(), st.w2.y(), st.w1.z(), st.w2.z()};
    return PositionerStatus::OK;
}
PositionerStatus SolvePositionerGravityAnalytical(const PositionerConfigPod& cfg,
    const std::array<double, 3>& seam_normal_workpiece, const std::array<double, 3>& gravity_world,
    PositionerGravitySolutionsPod& out) noexcept {
    double min_unclamped = kPi;
    return SolveGravityImpl(cfg, seam_normal_workpiece, gravity_world, 0.0, 0.0, 1e-4, out, min_unclamped);
}
PositionerStatus SolvePositionerOrientationDls(const PositionerConfigPod& cfg,
    const FkTransform& desired_world_to_faceplate, double seed_e1_rad, double seed_e2_rad,
    const PositionerIkConfigPod& ik_cfg, PositionerIkSolutionPod& out) noexcept {
    Mat4 T_des;
    if (!ParseSe3(desired_world_to_faceplate, T_des) || !std::isfinite(seed_e1_rad) || !std::isfinite(seed_e2_rad) ||
        !std::isfinite(ik_cfg.convergence_tol_rad) || ik_cfg.convergence_tol_rad <= 0.0 ||
        !std::isfinite(ik_cfg.damping_lambda) || ik_cfg.damping_lambda < 0.0 || ik_cfg.max_iterations < 1) return PositionerStatus::INVALID_INPUT;
    Vec3 a1, a2; Mat4 mount; const auto vc = ValidateConfig(cfg, a1, a2, mount);
    if (vc != PositionerStatus::OK) return vc;
    const Mat3 R_des = T_des.block<3, 3>(0, 0);
    double e1 = std::clamp(seed_e1_rad, cfg.e1.q_min_rad, cfg.e1.q_max_rad);
    double e2 = std::clamp(seed_e2_rad, cfg.e2.q_min_rad, cfg.e2.q_max_rad), err_angle = kPi;
    const int max_it = std::min<int>(ik_cfg.max_iterations, 200);
    for (int it = 0; it <= max_it; ++it) {
        ChainState cs; if (EvalChain(cfg, e1, e2, false, cs) != PositionerStatus::OK) return PositionerStatus::INVALID_INPUT;
        const Mat3 Re = R_des * cs.T_fp.block<3, 3>(0, 0).transpose();
        const Vec3 s(0.5 * (Re(2, 1) - Re(1, 2)), 0.5 * (Re(0, 2) - Re(2, 0)), 0.5 * (Re(1, 0) - Re(0, 1)));
        const double sn = s.norm(); err_angle = std::atan2(sn, 0.5 * (Re.trace() - 1.0));
        if (err_angle <= ik_cfg.convergence_tol_rad) { out = {e1, e2, err_angle, true, true, 1u, {}}; return PositionerStatus::OK; }
        if (it == max_it) break;
        Vec3 err_vec = s; if (sn > 1e-12) err_vec = s * (err_angle / sn);
        if (sn <= 1e-12 && err_angle > 1.0) {
            const Mat3 B = Re + Mat3::Identity();
            int bc = (B.col(1).squaredNorm() > B.col(0).squaredNorm()) ? 1 : 0;
            if (B.col(2).squaredNorm() > B.col(bc).squaredNorm()) bc = 2;
            if (B.col(bc).norm() > 1e-12) err_vec = B.col(bc).normalized() * err_angle;
        }
        Eigen::Matrix<double, 3, 2> Jw; Jw.col(0) = cs.w1; Jw.col(1) = cs.w2;
        const Eigen::Vector2d dq = Solve2x2Dls(Jw, err_vec, std::max(ik_cfg.damping_lambda, 1e-6));
        e1 = std::clamp(e1 + dq(0), cfg.e1.q_min_rad, cfg.e1.q_max_rad); e2 = std::clamp(e2 + dq(1), cfg.e2.q_min_rad, cfg.e2.q_max_rad);
    }
    out = {e1, e2, err_angle, true, false, 1u, {}}; return PositionerStatus::NOT_CONVERGED;
}

PositionerStatus SolvePositionerGravityBest(const PositionerConfigPod& cfg,
    const std::array<double, 3>& seam_normal_workpiece, double seed_e1_rad, double seed_e2_rad,
    const PositionerIkConfigPod& ik_cfg, PositionerIkSolutionPod& out) noexcept {
    if (!std::isfinite(seed_e1_rad) || !std::isfinite(seed_e2_rad) || !std::isfinite(ik_cfg.convergence_tol_rad) ||
        ik_cfg.convergence_tol_rad <= 0.0 || !std::isfinite(ik_cfg.damping_lambda) || ik_cfg.damping_lambda < 0.0 ||
        ik_cfg.max_iterations < 1) return PositionerStatus::INVALID_INPUT;
    PositionerGravitySolutionsPod sols{}; double min_unclamped = kPi;
    const auto st = SolveGravityImpl(cfg, seam_normal_workpiece, ik_cfg.gravity_world,
                                     seed_e1_rad, seed_e2_rad, ik_cfg.convergence_tol_rad, sols, min_unclamped);
    if (st != PositionerStatus::OK) return st;
    for (uint32_t i = 0; i < sols.count; ++i)
        if (sols.solutions[i].within_limits && sols.solutions[i].converged) { out = sols.solutions[i]; return PositionerStatus::OK; }
    Vec3 n_wp, g_u; ChainState cs;
    NormalizeVec(seam_normal_workpiece, n_wp, false); NormalizeVec(ik_cfg.gravity_world, g_u, false);
    const Vec3 anti_g = -g_u;
    double e1 = std::clamp(seed_e1_rad, cfg.e1.q_min_rad, cfg.e1.q_max_rad);
    double e2 = std::clamp(seed_e2_rad, cfg.e2.q_min_rad, cfg.e2.q_max_rad);
    EvalChain(cfg, e1, e2, false, cs);
    double best_res = AngleBetweenUnit(cs.T_wp.block<3, 3>(0, 0) * n_wp, anti_g);
    for (uint32_t i = 0; i < sols.count; ++i) {
        const double c1 = std::clamp(sols.solutions[i].e1_rad, cfg.e1.q_min_rad, cfg.e1.q_max_rad);
        const double c2 = std::clamp(sols.solutions[i].e2_rad, cfg.e2.q_min_rad, cfg.e2.q_max_rad);
        EvalChain(cfg, c1, c2, false, cs);
        const double r = AngleBetweenUnit(cs.T_wp.block<3, 3>(0, 0) * n_wp, anti_g);
        if (r < best_res) { best_res = r; e1 = c1; e2 = c2; }
    }
    const double lam = std::max(ik_cfg.damping_lambda, 1e-4);
    for (int it = 0, max_it = std::min<int>(ik_cfg.max_iterations, 100); it < max_it; ++it) {
        EvalChain(cfg, e1, e2, false, cs);
        const Vec3 nw = cs.T_wp.block<3, 3>(0, 0) * n_wp;
        const double theta = AngleBetweenUnit(nw, anti_g);
        if (theta <= ik_cfg.convergence_tol_rad) break;
        Eigen::Matrix<double, 3, 2> Jn; Jn.col(0) = cs.w1.cross(nw); Jn.col(1) = cs.w2.cross(nw);
        const Vec3 p_tan = anti_g - nw.dot(anti_g) * nw;
        const double pn = p_tan.norm();
        Vec3 e_tan = Vec3::Zero();
        if (pn > 1e-12) e_tan = p_tan * (theta / pn);
        else if (theta > 1.0) {
            const Vec3 cp = (Jn.col(0).squaredNorm() >= Jn.col(1).squaredNorm()) ? Jn.col(0) : Jn.col(1);
            if (cp.norm() > 1e-12) e_tan = cp.normalized() * theta;
        }
        const Eigen::Vector2d dq = Solve2x2Dls(Jn, e_tan, lam);
        double n1 = std::clamp(e1 + dq(0), cfg.e1.q_min_rad, cfg.e1.q_max_rad);
        double n2 = std::clamp(e2 + dq(1), cfg.e2.q_min_rad, cfg.e2.q_max_rad);
        if (n1 != e1 + dq(0) && n2 == e2 + dq(1)) {
            const Vec3 rem = e_tan - Jn.col(0) * (n1 - e1);
            n2 = std::clamp(e2 + Jn.col(1).dot(rem) / (Jn.col(1).squaredNorm() + lam * lam), cfg.e2.q_min_rad, cfg.e2.q_max_rad);
        } else if (n2 != e2 + dq(1) && n1 == e1 + dq(0)) {
            const Vec3 rem = e_tan - Jn.col(1) * (n2 - e2);
            n1 = std::clamp(e1 + Jn.col(0).dot(rem) / (Jn.col(0).squaredNorm() + lam * lam), cfg.e1.q_min_rad, cfg.e1.q_max_rad);
        }
        if (std::hypot(n1 - e1, n2 - e2) < 1e-10) break;
        e1 = n1; e2 = n2;
    }
    EvalChain(cfg, e1, e2, false, cs);
    const double res = AngleBetweenUnit(cs.T_wp.block<3, 3>(0, 0) * n_wp, anti_g);
    const bool ok = res <= ik_cfg.convergence_tol_rad;
    out = {e1, e2, res, true, ok, 1u, {}};
    return ok ? PositionerStatus::OK : ((min_unclamped <= ik_cfg.convergence_tol_rad) ? PositionerStatus::OUT_OF_LIMITS : PositionerStatus::NOT_CONVERGED);
}

PositionerStatus SolveConstrainedPositionerStep(const PositionerConfigPod& cfg,
    const std::array<double, 3>& seam_normal_workpiece, double current_e1_rad, double current_e2_rad,
    double dt_s, const PositionerIkConfigPod& ik_cfg, PositionerIkSolutionPod& out) noexcept {
    if (!std::isfinite(current_e1_rad) || !std::isfinite(current_e2_rad) || !std::isfinite(dt_s) || dt_s <= 0.0 ||
        !std::isfinite(ik_cfg.e1_max_vel_rad_s) || ik_cfg.e1_max_vel_rad_s <= 0.0 ||
        !std::isfinite(ik_cfg.e2_max_vel_rad_s) || ik_cfg.e2_max_vel_rad_s <= 0.0) return PositionerStatus::INVALID_INPUT;
    Vec3 a1, a2; Mat4 mount; const auto vc = ValidateConfig(cfg, a1, a2, mount);
    if (vc != PositionerStatus::OK) return vc;
    if (current_e1_rad < cfg.e1.q_min_rad || current_e1_rad > cfg.e1.q_max_rad ||
        current_e2_rad < cfg.e2.q_min_rad || current_e2_rad > cfg.e2.q_max_rad) return PositionerStatus::OUT_OF_LIMITS;
    PositionerIkSolutionPod best{};
    const auto st = SolvePositionerGravityBest(cfg, seam_normal_workpiece, current_e1_rad, current_e2_rad, ik_cfg, best);
    if (st != PositionerStatus::OK) return st;
    const double m1 = ik_cfg.e1_max_vel_rad_s * dt_s, m2 = ik_cfg.e2_max_vel_rad_s * dt_s;
    const double e1 = std::clamp(current_e1_rad + std::clamp(best.e1_rad - current_e1_rad, -m1, m1), cfg.e1.q_min_rad, cfg.e1.q_max_rad);
    const double e2 = std::clamp(current_e2_rad + std::clamp(best.e2_rad - current_e2_rad, -m2, m2), cfg.e2.q_min_rad, cfg.e2.q_max_rad);
    Vec3 n_wp, g_u; ChainState cs;
    NormalizeVec(seam_normal_workpiece, n_wp, false); NormalizeVec(ik_cfg.gravity_world, g_u, false);
    EvalChain(cfg, e1, e2, false, cs);
    out = {e1, e2, AngleBetweenUnit(cs.T_wp.block<3, 3>(0, 0) * n_wp, -g_u), true, true, best.method, {}};
    return PositionerStatus::OK;
}
PositionerStatus TransformWorkpiecePoseToRobotBase(const PositionerConfigPod& cfg, const FkTransform& world_to_robot_base,
    const FkTransform& workpiece_pose, double e1_rad, double e2_rad, FkTransform& out_robot_base_pose) noexcept {
    return TransformBetweenFrames(cfg, world_to_robot_base, workpiece_pose, e1_rad, e2_rad, true, out_robot_base_pose);
}
PositionerStatus TransformRobotBasePoseToWorkpiece(const PositionerConfigPod& cfg, const FkTransform& world_to_robot_base,
    const FkTransform& robot_base_pose, double e1_rad, double e2_rad, FkTransform& out_workpiece_pose) noexcept {
    return TransformBetweenFrames(cfg, world_to_robot_base, robot_base_pose, e1_rad, e2_rad, false, out_workpiece_pose);
}
}  // namespace robotcore::kinematics
