#include "kinematics/AnalyticalPieperIK.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::kinematics {
namespace {

constexpr double TWO_PI = 2.0 * PI, INV_TWO_PI = 1.0 / TWO_PI;
constexpr double GEOM_TOL = 1e-9, SO3_TOL = 1e-6, POLE_TOL = 1e-9;
constexpr double MAX_POS_RES_MM = 1e-4, MAX_ORI_RES_RAD = 1e-6, DEDUP_Q_TOL = 1e-7;

struct PieperGeom {
    double s1 = 0, s3 = 0, s4 = 0, s5 = 0;
    double a1 = 0, d1 = 0, a2 = 0, d23 = 0, a3 = 0, d4 = 0, d6 = 0, L3 = 0;
    std::array<double, MAX_ROBOT_JOINTS> ca{}, sa{};
};

template <std::size_t N>
bool AllFinite(const std::array<double, N>& a) noexcept {
    for (double v : a) if (!std::isfinite(v)) return false;
    return true;
}

bool IsRightAngle(double ca, double sa, double& sign_out) noexcept {
    if (!std::isfinite(ca) || !std::isfinite(sa) || std::abs(ca) > GEOM_TOL || std::abs(std::abs(sa) - 1.0) > GEOM_TOL)
        return false;
    sign_out = (sa >= 0.0) ? 1.0 : -1.0;
    return true;
}

bool IsZeroAngle(double ca, double sa) noexcept {
    return std::isfinite(ca) && std::isfinite(sa) && std::abs(sa) <= GEOM_TOL && std::abs(ca - 1.0) <= GEOM_TOL;
}

bool ExtractPieperGeom(const RobotKinConfig& cfg, PieperGeom& g) noexcept {
    if (cfg.num_joints != MAX_ROBOT_JOINTS || cfg.dh_table.num_joints != MAX_ROBOT_JOINTS ||
        cfg.joints.size() != static_cast<std::size_t>(MAX_ROBOT_JOINTS) ||
        cfg.dh_table.convention != DHConvention::STANDARD_DH ||
        cfg.wrist_type != WristType::SPHERICAL ||
        (cfg.ik_solver != IKSolverType::AUTO && cfg.ik_solver != IKSolverType::ANALYTICAL)) return false;
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const auto& d = cfg.dh_table.params[i];
        const std::array<double, 7> vals{d.a, d.alpha, d.d, d.theta_offset, d.sign, d.q_min, d.q_max};
        if (!cfg.joints[i].is_revolute || !AllFinite(vals) || (d.sign != 1.0 && d.sign != -1.0) || !(d.q_min < d.q_max))
            return false;
        g.ca[i] = std::cos(d.alpha);
        g.sa[i] = std::sin(d.alpha);
    }
    const auto& p = cfg.dh_table.params;
    if (!IsRightAngle(g.ca[0], g.sa[0], g.s1) || !IsZeroAngle(g.ca[1], g.sa[1]) ||
        !IsRightAngle(g.ca[2], g.sa[2], g.s3) || !IsRightAngle(g.ca[3], g.sa[3], g.s4) ||
        !IsRightAngle(g.ca[4], g.sa[4], g.s5) || !IsZeroAngle(g.ca[5], g.sa[5])) return false;
    if (std::abs(p[3].a) > GEOM_TOL || std::abs(p[4].a) > GEOM_TOL ||
        std::abs(p[5].a) > GEOM_TOL || std::abs(p[4].d) > GEOM_TOL) return false;
    const double d23 = p[1].d + p[2].d, L3 = std::hypot(p[2].a, p[3].d);
    if (!std::isfinite(d23) || !std::isfinite(L3) || !(p[1].a > 1e-6) || !(L3 > 1e-6)) return false;
    g.a1 = p[0].a; g.d1 = p[0].d; g.a2 = p[1].a; g.d23 = d23; g.a3 = p[2].a; g.d4 = p[3].d; g.d6 = p[5].d; g.L3 = L3;
    return true;
}

bool IsValidSO3Transform(const FkTransform& T) noexcept {
    if (!AllFinite(T) || T[12] != 0.0 || T[13] != 0.0 || T[14] != 0.0 || T[15] != 1.0) return false;
    for (int i = 0; i < 3; ++i)
        for (int j = i; j < 3; ++j) {
            const double dot = T[i] * T[j] + T[4 + i] * T[4 + j] + T[8 + i] * T[8 + j];
            if (!std::isfinite(dot) || std::abs(dot - (i == j ? 1.0 : 0.0)) > SO3_TOL) return false;
        }
    const double det = T[0] * (T[5] * T[10] - T[6] * T[9]) - T[1] * (T[4] * T[10] - T[6] * T[8]) +
                       T[2] * (T[4] * T[9] - T[5] * T[8]);
    return std::isfinite(det) && std::abs(det - 1.0) <= SO3_TOL;
}

bool MulRigid(const FkTransform& A, const FkTransform& B, FkTransform& out) noexcept {
    FkTransform C{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    for (int r = 0; r < 3; ++r) {
        const double a0 = A[4 * r], a1 = A[4 * r + 1], a2 = A[4 * r + 2], a3 = A[4 * r + 3];
        for (int c = 0; c < 3; ++c) {
            const double p0 = a0 * B[c], p1 = a1 * B[4 + c], p2 = a2 * B[8 + c];
            const double s01 = p0 + p1, v = s01 + p2;
            if (!std::isfinite(p0) || !std::isfinite(p1) || !std::isfinite(p2) || !std::isfinite(s01) || !std::isfinite(v)) return false;
            C[4 * r + c] = v;
        }
        const double q0 = a0 * B[3], q1 = a1 * B[7], q2 = a2 * B[11], t0 = q0 + q1, t1 = t0 + q2, p = t1 + a3;
        if (!std::isfinite(q0) || !std::isfinite(q1) || !std::isfinite(q2) || !std::isfinite(t0) || !std::isfinite(t1) || !std::isfinite(p)) return false;
        C[4 * r + 3] = p;
    }
    out = C; return true;
}

bool BuildTcpAndInv(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy,
                    FkTransform& tcp_out, FkTransform& inv_tcp_out) noexcept {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
    const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    const double r00 = cy * cp, r01 = cy * sp * sr - sy * cr, r02 = cy * sp * cr + sy * sr;
    const double r10 = sy * cp, r11 = sy * sp * sr + cy * cr, r12 = sy * sp * cr - cy * sr;
    const double r20 = -sp, r21 = cp * sr, r22 = cp * cr;
    tcp_out = {r00, r01, r02, xyz[0], r10, r11, r12, xyz[1], r20, r21, r22, xyz[2], 0, 0, 0, 1};
    const double ix = -(r00 * xyz[0] + r10 * xyz[1] + r20 * xyz[2]), iy = -(r01 * xyz[0] + r11 * xyz[1] + r21 * xyz[2]);
    const double iz = -(r02 * xyz[0] + r12 * xyz[1] + r22 * xyz[2]);
    inv_tcp_out = {r00, r10, r20, ix, r01, r11, r21, iy, r02, r12, r22, iz, 0, 0, 0, 1};
    return AllFinite(tcp_out) && AllFinite(inv_tcp_out);
}

bool AppendDhLink(const FkTransform& prev, const DHParam& d, double ca, double sa, double q, FkTransform& out) noexcept {
    const double th = d.sign * q + d.theta_offset;
    if (!std::isfinite(th)) return false;
    const double ct = std::cos(th), st = std::sin(th);
    const FkTransform L{ct, -st * ca, st * sa, d.a * ct, st, ct * ca, -ct * sa, d.a * st, 0, sa, ca, d.d, 0, 0, 0, 1};
    return AllFinite(L) && MulRigid(prev, L, out);
}

bool MapThetaToJointInLimits(double theta, const DHParam& dh, const double* ref_q, double& q_out) noexcept {
    const double raw = dh.sign * (theta - dh.theta_offset);
    if (!std::isfinite(raw)) return false;
    const double base = std::remainder(raw, TWO_PI);
    if (!std::isfinite(base)) return false;
    const double k_lo = std::ceil(dh.q_min * INV_TWO_PI - base * INV_TWO_PI - 1e-12);
    const double k_hi = std::floor(dh.q_max * INV_TWO_PI - base * INV_TWO_PI + 1e-12);
    if (!std::isfinite(k_lo) || !std::isfinite(k_hi) || k_lo > k_hi) return false;
    const double k_pref = std::round(((ref_q != nullptr) ? *ref_q : 0.0) * INV_TWO_PI - base * INV_TWO_PI);
    if (!std::isfinite(k_pref)) return false;
    const double k = std::clamp(k_pref, k_lo, k_hi);
    const double c0 = base + TWO_PI * k;
    if (std::isfinite(c0) && c0 >= dh.q_min && c0 <= dh.q_max) { q_out = c0; return true; }
    for (double dk : {-1.0, 1.0}) {
        const double k2 = k + dk;
        if (k2 < k_lo || k2 > k_hi) continue;
        const double c2 = base + TWO_PI * k2;
        if (std::isfinite(c2) && c2 >= dh.q_min && c2 <= dh.q_max) { q_out = c2; return true; }
    }
    return false;
}

double OriResidualRad(const FkTransform& a, const FkTransform& b) noexcept {
    double R[3][3]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            R[i][j] = a[i] * b[j] + a[4 + i] * b[4 + j] + a[8 + i] * b[8 + j];
    const double sx = 0.5 * (R[2][1] - R[1][2]), sy = 0.5 * (R[0][2] - R[2][0]), sz = 0.5 * (R[1][0] - R[0][1]);
    return std::atan2(std::sqrt(sx * sx + sy * sy + sz * sz), 0.5 * (R[0][0] + R[1][1] + R[2][2] - 1.0));
}

bool IsDuplicate(const PieperIkSolutionSet& set, const std::array<double, MAX_ROBOT_JOINTS>& q) noexcept {
    for (uint8_t k = 0; k < set.count; ++k) {
        bool same = true;
        for (std::size_t j = 0; j < MAX_ROBOT_JOINTS; ++j)
            if (std::abs(set.solutions[k].q[j] - q[j]) > DEDUP_Q_TOL) { same = false; break; }
        if (same) return true;
    }
    return false;
}

double NormalizedJointLimitCost(const RobotKinConfig& cfg,
                                const std::array<double, MAX_ROBOT_JOINTS>& q) noexcept {
    double cost = 0.0;
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const double lo = cfg.dh_table.params[i].q_min, hi = cfg.dh_table.params[i].q_max;
        const double half_span = 0.5 * hi - 0.5 * lo;
        if (!(half_span > 0.5e-10)) continue;
        const double mid = 0.5 * lo + 0.5 * hi;
        const double n = (0.5 * q[i] - 0.5 * mid) / half_span;
        cost += n * n;
    }
    return cost;
}
}  // namespace

bool PoseToFkTransform(double x_mm, double y_mm, double z_mm, double qw, double qx, double qy, double qz,
                       FkTransform& out, double norm_tol) noexcept {
    const std::array<double, 8> vals{x_mm, y_mm, z_mm, qw, qx, qy, qz, norm_tol};
    if (!AllFinite(vals) || !(norm_tol >= 0.0 && norm_tol <= 1e-2)) return false;
    const double n2 = qw * qw + qx * qx + qy * qy + qz * qz;
    if (!std::isfinite(n2) || !(n2 > 0.0)) return false;
    const double n = std::sqrt(n2);
    if (!std::isfinite(n) || !(std::abs(n - 1.0) <= norm_tol)) return false;
    const double w = qw / n, x = qx / n, y = qy / n, z = qz / n;
    const FkTransform T{
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y), x_mm,
        2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x), y_mm,
        2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y), z_mm,
        0.0, 0.0, 0.0, 1.0};
    if (!AllFinite(T)) return false;
    out = T;
    return true;
}

bool RotateTargetAroundToolZ(const FkTransform& target_tcp, double psi_rad, FkTransform& out) noexcept {
    if (!std::isfinite(psi_rad) || !IsValidSO3Transform(target_tcp)) return false;
    const double cp = (std::abs(std::abs(psi_rad) - PI) <= 1e-15) ? -1.0 : std::cos(psi_rad);
    const double sp = (std::abs(std::abs(psi_rad) - PI) <= 1e-15) ? 0.0 : std::sin(psi_rad);
    const FkTransform rz{cp, -sp, 0.0, 0.0, sp, cp, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    return MulRigid(target_tcp, rz, out);
}

bool IsPieperSphericalWristCompatible(const RobotKinConfig& config) noexcept {
    PieperGeom g{};
    return ExtractPieperGeom(config, g);
}

namespace {
PieperIkStatus SolvePieperCore(const RobotKinConfig& config, const PieperGeom& g,
                               const FkTransform& T_tcp, const FkTransform& inv_tcp,
                               const FkTransform& target_tcp, PieperIkSolutionSet& out,
                               const std::array<double, MAX_ROBOT_JOINTS>* reference_q,
                               WeldingPieperIkResult* weld_best = nullptr,
                               double psi_rad = 0.0, double limit_weight = 0.0) noexcept {
    FkTransform T_flange{};
    if (!MulRigid(target_tcp, inv_tcp, T_flange)) return PieperIkStatus::NUMERICAL_FAULT;
    const double wx = T_flange[3] - g.d6 * T_flange[2], wy = T_flange[7] - g.d6 * T_flange[6];
    const double wz = T_flange[11] - g.d6 * T_flange[10];
    const double d_lat = -g.s1 * g.d23, r_xy = std::hypot(wx, wy);
    if (!std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz) || !std::isfinite(r_xy))
        return PieperIkStatus::NUMERICAL_FAULT;

    std::array<double, 2> th1_cands{};
    if (r_xy <= POLE_TOL) {
        if (std::abs(d_lat) > POLE_TOL) return PieperIkStatus::UNREACHABLE;
        const auto& dh0 = config.dh_table.params[0];
        const double th1_0 = std::remainder(dh0.sign * ((reference_q != nullptr) ? (*reference_q)[0] : 0.0) + dh0.theta_offset, TWO_PI);
        if (!std::isfinite(th1_0)) return PieperIkStatus::NUMERICAL_FAULT;
        th1_cands = {th1_0, th1_0 + PI};
    } else {
        if (std::abs(d_lat) > r_xy + GEOM_TOL) return PieperIkStatus::UNREACHABLE;
        const double phi1 = std::atan2(wy, wx), beta = std::asin(std::clamp(d_lat / r_xy, -1.0, 1.0));
        th1_cands = {phi1 - beta, phi1 + beta - PI};
    }

    PieperIkSolutionSet cand_set{};
    bool any_geom = false, any_lim_rej = false, any_res_rej = false;
    const double psi3 = std::atan2(g.s3 * g.d4, g.a3), y1 = g.s1 * (wz - g.d1);
    const auto& dh = config.dh_table.params;
    constexpr FkTransform ID{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    for (int sh = 0; sh < 2; ++sh) {
        const double th1 = th1_cands[static_cast<std::size_t>(sh)];
        const double u = wx * std::cos(th1) + wy * std::sin(th1) - g.a1;
        const double r2 = u * u + y1 * y1, denom = 2.0 * g.a2 * g.L3;
        if (!std::isfinite(r2) || !std::isfinite(denom) || !(denom > 0.0)) return PieperIkStatus::NUMERICAL_FAULT;
        const double K = (r2 - g.a2 * g.a2 - g.L3 * g.L3) / denom;
        if (!std::isfinite(K)) return PieperIkStatus::NUMERICAL_FAULT;
        if (std::abs(K) > 1.0 + GEOM_TOL) continue;
        const double Kc = std::clamp(K, -1.0, 1.0);
        const double gamma = std::atan2(std::sqrt(std::max(0.0, 1.0 - Kc * Kc)), Kc);
        const double th3_cands[2] = {psi3 + gamma, psi3 - gamma};

        for (int el = 0; el < 2; ++el) {
            const double th3 = th3_cands[el], c3 = std::cos(th3), s3 = std::sin(th3);
            const double A = g.a2 + g.a3 * c3 + g.s3 * g.d4 * s3, B = g.a3 * s3 - g.s3 * g.d4 * c3;
            if (A * A + B * B <= 1e-18) continue;
            const double th2 = std::atan2(y1, u) - std::atan2(B, A);
            any_geom = true;

            std::array<double, MAX_ROBOT_JOINTS> q{};
            const double th123[3] = {th1, th2, th3};
            bool arm_ok = true;
            for (std::size_t j = 0; j < 3; ++j) {
                const double* rq = (reference_q != nullptr) ? &((*reference_q)[j]) : nullptr;
                if (!MapThetaToJointInLimits(th123[j], dh[j], rq, q[j])) { arm_ok = false; break; }
            }
            if (!arm_ok) { any_lim_rej = true; continue; }
            double arm_d2 = 0.0;
            if (weld_best != nullptr) {
                for (std::size_t j = 0; j < 3; ++j) { const double dq = q[j] - (*reference_q)[j]; arm_d2 += dq * dq; }
                if (!std::isfinite(arm_d2)) return PieperIkStatus::NUMERICAL_FAULT;
                if (arm_d2 >= weld_best->total_cost) continue;
            }

            FkTransform T03 = ID;
            if (!AppendDhLink(T03, dh[0], g.ca[0], g.sa[0], q[0], T03) ||
                !AppendDhLink(T03, dh[1], g.ca[1], g.sa[1], q[1], T03) ||
                !AppendDhLink(T03, dh[2], g.ca[2], g.sa[2], q[2], T03)) { any_res_rej = true; continue; }

            double R36[3][3]{};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    R36[i][j] = T03[i] * T_flange[j] + T03[4 + i] * T_flange[4 + j] + T03[8 + i] * T_flange[8 + j];

            const double c5 = -g.s4 * g.s5 * R36[2][2];
            const double s5_mag = 0.5 * (std::hypot(R36[0][2], R36[1][2]) + std::hypot(R36[2][0], R36[2][1]));
            const int wr_count = (s5_mag <= POLE_TOL) ? 1 : 2;

            for (int wr = 0; wr < wr_count; ++wr) {
                double th4 = 0, th5 = 0, th6 = 0;
                if (s5_mag <= POLE_TOL) {
                    th4 = std::remainder(dh[3].sign * ((reference_q != nullptr) ? (*reference_q)[3] : 0.0) + dh[3].theta_offset, TWO_PI);
                    if (!std::isfinite(th4)) { any_res_rej = true; continue; }
                    if (c5 >= 0.0) { th5 = 0.0; th6 = (g.s4 * g.s5) * (th4 - std::atan2(R36[1][0], R36[0][0])); }
                    else { th5 = PI; th6 = (g.s4 * g.s5) * (std::atan2(-R36[1][0], -R36[0][0]) - th4); }
                } else {
                    const double w = (wr == 0) ? 1.0 : -1.0, k4 = w * g.s5, k6 = w * g.s4;
                    th5 = std::atan2(w * s5_mag, c5);
                    th4 = std::atan2(k4 * R36[1][2], k4 * R36[0][2]);
                    th6 = std::atan2(-k6 * R36[2][1], k6 * R36[2][0]);
                }

                const double th456[3] = {th4, th5, th6};
                bool wr_ok = true;
                for (std::size_t j = 0; j < 3; ++j) {
                    const double* rq = (reference_q != nullptr) ? &((*reference_q)[3 + j]) : nullptr;
                    if (!MapThetaToJointInLimits(th456[j], dh[3 + j], rq, q[3 + j])) { wr_ok = false; break; }
                }
                if (!wr_ok) { any_lim_rej = true; continue; }
                double cand_cost = 0.0;
                if (weld_best != nullptr) {
                    double wr_d2 = 0.0;
                    for (std::size_t j = 3; j < 6; ++j) { const double dq = q[j] - (*reference_q)[j]; wr_d2 += dq * dq; }
                    cand_cost = arm_d2 + wr_d2 + limit_weight * NormalizedJointLimitCost(config, q);
                    if (!std::isfinite(cand_cost)) return PieperIkStatus::NUMERICAL_FAULT;
                    if (cand_cost >= weld_best->total_cost) continue;
                }

                FkTransform fk_check = T03;
                if (!AppendDhLink(fk_check, dh[3], g.ca[3], g.sa[3], q[3], fk_check) ||
                    !AppendDhLink(fk_check, dh[4], g.ca[4], g.sa[4], q[4], fk_check) ||
                    !AppendDhLink(fk_check, dh[5], g.ca[5], g.sa[5], q[5], fk_check) ||
                    !MulRigid(fk_check, T_tcp, fk_check)) { any_res_rej = true; continue; }

                const double dx = fk_check[3] - target_tcp[3], dy = fk_check[7] - target_tcp[7], dz = fk_check[11] - target_tcp[11];
                const double pos_res = std::sqrt(dx * dx + dy * dy + dz * dz), ori_res = OriResidualRad(fk_check, target_tcp);
                if (!std::isfinite(pos_res) || !std::isfinite(ori_res) || !(pos_res <= MAX_POS_RES_MM) || !(ori_res <= MAX_ORI_RES_RAD)) {
                    any_res_rej = true; continue;
                }
                if (IsDuplicate(cand_set, q) || cand_set.count >= PIEPER_MAX_SOLUTIONS) continue;
                auto& dst = cand_set.solutions[cand_set.count++];
                dst.q = q;
                dst.config = {(sh == 0) ? ShoulderConfig::LEFT : ShoulderConfig::RIGHT,
                              (el == 0) ? ElbowConfig::UP : ElbowConfig::DOWN,
                              (wr == 0) ? WristConfig::NO_FLIP : WristConfig::FLIP};
                dst.pos_residual_mm = pos_res; dst.ori_residual_rad = ori_res; dst.valid = true;
                if (weld_best != nullptr && cand_cost < weld_best->total_cost) {
                    weld_best->solution = dst; weld_best->psi_rad = psi_rad;
                    weld_best->total_cost = cand_cost; weld_best->valid = true;
                }
            }
        }
    }
    if (cand_set.count > 0) { out = cand_set; return PieperIkStatus::OK; }
    if (!any_geom) return PieperIkStatus::UNREACHABLE;
    return (any_res_rej && !any_lim_rej) ? PieperIkStatus::NUMERICAL_FAULT : PieperIkStatus::NO_SOLUTION_IN_LIMITS;
}
}  // namespace

PieperIkStatus SolvePieperIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
                              const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                              PieperIkSolutionSet& out,
                              const std::array<double, MAX_ROBOT_JOINTS>* reference_q) noexcept {
    PieperGeom g{};
    if (!ExtractPieperGeom(config, g)) return PieperIkStatus::UNSUPPORTED_GEOMETRY;
    if (!AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad)) return PieperIkStatus::INVALID_TCP;
    if (reference_q != nullptr && !AllFinite(*reference_q)) return PieperIkStatus::INVALID_REFERENCE;
    if (!IsValidSO3Transform(target_tcp)) return PieperIkStatus::INVALID_TARGET_POSE;
    FkTransform T_tcp{}, inv_tcp{};
    if (!BuildTcpAndInv(tcp_xyz_mm, tcp_rpy_rad, T_tcp, inv_tcp)) return PieperIkStatus::NUMERICAL_FAULT;
    return SolvePieperCore(config, g, T_tcp, inv_tcp, target_tcp, out, reference_q);
}

PieperIkStatus SolveWeldingPieperIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
                                     const std::array<double, 3>& tcp_xyz_mm,
                                     const std::array<double, 3>& tcp_rpy_rad,
                                     const std::array<double, MAX_ROBOT_JOINTS>& current_q,
                                     WeldingPieperIkResult& out, double limit_weight) noexcept {
    PieperGeom g{};
    if (!ExtractPieperGeom(config, g)) return PieperIkStatus::UNSUPPORTED_GEOMETRY;
    if (!AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad)) return PieperIkStatus::INVALID_TCP;
    if (!AllFinite(current_q) || !std::isfinite(limit_weight) || limit_weight < 0.0)
        return PieperIkStatus::INVALID_REFERENCE;
    if (!IsValidSO3Transform(target_tcp)) return PieperIkStatus::INVALID_TARGET_POSE;
    FkTransform T_tcp{}, inv_tcp{};
    if (!BuildTcpAndInv(tcp_xyz_mm, tcp_rpy_rad, T_tcp, inv_tcp)) return PieperIkStatus::NUMERICAL_FAULT;

    static constexpr double kPsiSamples[12] = {
        0.0,  30.0 * DEG_TO_RAD,  -30.0 * DEG_TO_RAD,  60.0 * DEG_TO_RAD,  -60.0 * DEG_TO_RAD,
             90.0 * DEG_TO_RAD,  -90.0 * DEG_TO_RAD, 120.0 * DEG_TO_RAD, -120.0 * DEG_TO_RAD,
            150.0 * DEG_TO_RAD, -150.0 * DEG_TO_RAD, PI
    };
    WeldingPieperIkResult best{};
    best.total_cost = std::numeric_limits<double>::infinity();
    bool saw_limits_rej = false, saw_num_fault = false;
    for (double psi : kPsiSamples) {
        const double cp = (psi == PI) ? -1.0 : std::cos(psi), sp = (psi == PI) ? 0.0 : std::sin(psi);
        const FkTransform rz{cp, -sp, 0.0, 0.0, sp, cp, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        FkTransform rotated{};
        if (!MulRigid(target_tcp, rz, rotated)) { saw_num_fault = true; continue; }
        PieperIkSolutionSet set{};
        const auto st = SolvePieperCore(config, g, T_tcp, inv_tcp, rotated, set, &current_q, &best, psi, limit_weight);
        if (st == PieperIkStatus::NO_SOLUTION_IN_LIMITS) saw_limits_rej = true;
        else if (st == PieperIkStatus::NUMERICAL_FAULT) saw_num_fault = true;
    }
    if (best.valid) { out = best; return PieperIkStatus::OK; }
    if (saw_limits_rej) return PieperIkStatus::NO_SOLUTION_IN_LIMITS;
    return saw_num_fault ? PieperIkStatus::NUMERICAL_FAULT : PieperIkStatus::UNREACHABLE;
}

PieperIkStatus SelectNearestPieperSolution(const PieperIkSolutionSet& set,
                                           const std::array<double, MAX_ROBOT_JOINTS>& reference_q,
                                           PieperIkSolution& out) noexcept {
    if (!AllFinite(reference_q)) return PieperIkStatus::INVALID_REFERENCE;
    if (set.count == 0 || set.count > PIEPER_MAX_SOLUTIONS) return PieperIkStatus::NO_SOLUTION_IN_LIMITS;
    double best_d2 = std::numeric_limits<double>::infinity();
    int best_idx = -1;
    for (uint8_t i = 0; i < set.count; ++i) {
        const auto& s = set.solutions[i];
        if (!s.valid || !AllFinite(s.q)) continue;
        double d2 = 0.0;
        for (std::size_t j = 0; j < MAX_ROBOT_JOINTS; ++j) { const double d = s.q[j] - reference_q[j]; d2 += d * d; }
        if (std::isfinite(d2) && d2 < best_d2) { best_d2 = d2; best_idx = static_cast<int>(i); }
    }
    if (best_idx < 0) return PieperIkStatus::NO_SOLUTION_IN_LIMITS;
    out = set.solutions[static_cast<std::size_t>(best_idx)];
    return PieperIkStatus::OK;
}

const char* ToString(PieperIkStatus status) noexcept {
    switch (status) {
        case PieperIkStatus::OK: return "OK"; case PieperIkStatus::UNSUPPORTED_GEOMETRY: return "UNSUPPORTED_GEOMETRY";
        case PieperIkStatus::INVALID_TARGET_POSE: return "INVALID_TARGET_POSE"; case PieperIkStatus::INVALID_TCP: return "INVALID_TCP";
        case PieperIkStatus::INVALID_REFERENCE: return "INVALID_REFERENCE"; case PieperIkStatus::UNREACHABLE: return "UNREACHABLE";
        case PieperIkStatus::NO_SOLUTION_IN_LIMITS: return "NO_SOLUTION_IN_LIMITS";
        case PieperIkStatus::NUMERICAL_FAULT: return "NUMERICAL_FAULT"; default: return "UNKNOWN";
    }
}
}  // namespace robotcore::kinematics
