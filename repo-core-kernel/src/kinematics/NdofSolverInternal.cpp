#define EIGEN_NO_MALLOC
#include "kinematics/NdofSolverInternal.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::kinematics::detail {
namespace {
using Vec3 = std::array<double, 3>;
constexpr double kTwoPi = 2.0 * PI, kPosTolMm = 1.0e-3, kOriTolRad = 1.0e-5;
bool Fin(double v) noexcept { return std::isfinite(v); }
template <std::size_t N> bool AllFin(const std::array<double, N>& a) noexcept { for (double v : a) if (!Fin(v)) return false; return true; }
double Dot3(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 Cross3(const Vec3& a, const Vec3& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }

bool ValidSe3(const FkTransform& t) noexcept {
    if (!AllFin(t) || std::abs(t[12]) > 1e-9 || std::abs(t[13]) > 1e-9 || std::abs(t[14]) > 1e-9 || std::abs(t[15] - 1.0) > 1e-9) return false;
    for (int r = 0; r < 3; ++r) for (int c = r; c < 3; ++c) {
        const double d = t[static_cast<std::size_t>(4 * r)] * t[static_cast<std::size_t>(4 * c)] + t[static_cast<std::size_t>(4 * r + 1)] * t[static_cast<std::size_t>(4 * c + 1)] + t[static_cast<std::size_t>(4 * r + 2)] * t[static_cast<std::size_t>(4 * c + 2)];
        if (!Fin(d) || std::abs(d - (r == c ? 1.0 : 0.0)) > 1e-5) return false;
    }
    return std::abs(t[0] * (t[5] * t[10] - t[6] * t[9]) - t[1] * (t[4] * t[10] - t[6] * t[8]) + t[2] * (t[4] * t[9] - t[5] * t[8]) - 1.0) <= 1e-5;
}
bool SolveSpd11(int n, const std::array<double, 121>& A, const std::array<double, 11>& b, std::array<double, 11>& x) noexcept {
    std::array<double, 121> L{}; std::array<double, 11> y{};
    for (int i = 0; i < n; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        for (int j = 0; j <= i; ++j) {
            const auto uj = static_cast<std::size_t>(j); double s = A[11u * ui + uj];
            for (int k = 0; k < j; ++k) { const auto uk = static_cast<std::size_t>(k); s -= L[11u * ui + uk] * L[11u * uj + uk]; }
            if (i == j) { if (!Fin(s) || s <= 1.0e-18) return false; L[12u * ui] = std::sqrt(s); } else L[11u * ui + uj] = s / L[12u * uj];
        }
        double sy = b[ui]; for (int k = 0; k < i; ++k) sy -= L[11u * ui + static_cast<std::size_t>(k)] * y[static_cast<std::size_t>(k)];
        y[ui] = sy / L[12u * ui]; if (!Fin(y[ui])) return false;
    }
    for (int rev = 0; rev < n; ++rev) {
        const int i = n - 1 - rev; const auto ui = static_cast<std::size_t>(i); double s = y[ui];
        for (int k = i + 1; k < n; ++k) { const auto uk = static_cast<std::size_t>(k); s -= L[11u * uk + ui] * x[uk]; }
        x[ui] = s / L[12u * ui]; if (!Fin(x[ui])) return false;
    }
    return true;
}
bool LogSo3Diff(const FkTransform& cur, const FkTransform& tgt, Vec3& out_w, double& out_th) noexcept {
    double R[3][3]{};
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
        R[r][c] = tgt[static_cast<std::size_t>(4 * r)] * cur[static_cast<std::size_t>(4 * c)] + tgt[static_cast<std::size_t>(4 * r + 1)] * cur[static_cast<std::size_t>(4 * c + 1)] + tgt[static_cast<std::size_t>(4 * r + 2)] * cur[static_cast<std::size_t>(4 * c + 2)];
    const double ct = std::clamp(0.5 * (R[0][0] + R[1][1] + R[2][2] - 1.0), -1.0, 1.0);
    const Vec3 v{0.5 * (R[2][1] - R[1][2]), 0.5 * (R[0][2] - R[2][0]), 0.5 * (R[1][0] - R[0][1])};
    const double s = std::hypot(v[0], std::hypot(v[1], v[2])), th = std::atan2(s, ct);
    if (!Fin(th)) return false;
    out_th = th;
    if (s > 1.0e-7) { const double k = th / s; out_w = {k * v[0], k * v[1], k * v[2]}; }
    else if (ct >= 0.0) { const double k = 1.0 + (s * s) / 6.0; out_w = {k * v[0], k * v[1], k * v[2]}; }
    else {
        const double den = std::max(1.0 - ct, 1.0), d0 = std::max(0.0, (R[0][0] - ct) / den), d1 = std::max(0.0, (R[1][1] - ct) / den), d2 = std::max(0.0, (R[2][2] - ct) / den);
        Vec3 u{1, 0, 0};
        if (d0 >= d1 && d0 >= d2 && d0 > 1e-12) u = {std::sqrt(d0), 0.5 * (R[0][1] + R[1][0]) / (den * std::sqrt(d0)), 0.5 * (R[0][2] + R[2][0]) / (den * std::sqrt(d0))};
        else if (d1 >= d2 && d1 > 1e-12) u = {0.5 * (R[0][1] + R[1][0]) / (den * std::sqrt(d1)), std::sqrt(d1), 0.5 * (R[1][2] + R[2][1]) / (den * std::sqrt(d1))};
        else if (d2 > 1e-12) u = {0.5 * (R[0][2] + R[2][0]) / (den * std::sqrt(d2)), 0.5 * (R[1][2] + R[2][1]) / (den * std::sqrt(d2)), std::sqrt(d2)};
        const double un = std::hypot(u[0], std::hypot(u[1], u[2])); if (un > 1e-12) u = {u[0] / un, u[1] / un, u[2] / un};
        if (Dot3(u, v) < 0.0) u = {-u[0], -u[1], -u[2]};
        out_w = {th * u[0], th * u[1], th * u[2]};
    }
    return AllFin(out_w);
}
bool TaskErrRows(TaskSpaceMask mask, const FkTransform& cur, const FkTransform& tgt, const NdofJacobian6x11& jr,
                 int cols, double inv_l, std::array<double, 6>& err, std::array<double, 66>& jt, int& rows, double& pm, double& orad) noexcept {
    err.fill(0.0); jt.fill(0.0);
    const double dx = tgt[3] - cur[3], dy = tgt[7] - cur[7], dz = tgt[11] - cur[11];
    pm = std::hypot(dx, std::hypot(dy, dz)); if (!Fin(pm)) return false;
    err[0] = dx * inv_l; err[1] = dy * inv_l; err[2] = dz * inv_l;
    for (std::size_t r = 0; r < 3u; ++r) for (int c = 0; c < cols; ++c) jt[11u * r + static_cast<std::size_t>(c)] = jr[11u * r + static_cast<std::size_t>(c)] * inv_l;
    if (mask == TaskSpaceMask::XYZ_3DOF) { orad = 0.0; rows = 3; return AllFin(err); }
    if (mask == TaskSpaceMask::XYZ_YAW_4DOF) {
        const double cn = std::hypot(cur[0], cur[4]), tn = std::hypot(tgt[0], tgt[4]);
        if (cn > 1.0e-6 && tn > 1.0e-6) {
            err[3] = std::atan2(cur[0] * tgt[4] - cur[4] * tgt[0], cur[0] * tgt[0] + cur[4] * tgt[4]);
        } else {
            Vec3 w{}; double th = 0.0; if (!LogSo3Diff(cur, tgt, w, th)) return false;
            err[3] = w[2];
        }
        orad = std::abs(err[3]); rows = 4;
        for (int c = 0; c < cols; ++c) jt[33u + static_cast<std::size_t>(c)] = jr[55u + static_cast<std::size_t>(c)];
        return AllFin(err);
    }
    if (mask == TaskSpaceMask::XYZ_TOOL_AXIS_5DOF) {
        const Vec3 zc{cur[2], cur[6], cur[10]}, zt{tgt[2], tgt[6], tgt[10]}, cr = Cross3(zc, zt);
        Vec3 u1{}, u2{}; BuildPerpBasis(zc, u1, u2);
        const double s = std::hypot(cr[0], std::hypot(cr[1], cr[2])), dp = std::clamp(Dot3(zc, zt), -1.0, 1.0), th = std::atan2(s, dp);
        if (!Fin(th)) return false;
        orad = th; rows = 5;
        const Vec3 wd = (s > 1e-8) ? Vec3{cr[0] * (th / s), cr[1] * (th / s), cr[2] * (th / s)} : ((dp >= 0.0) ? cr : Vec3{th * u1[0], th * u1[1], th * u1[2]});
        err[3] = Dot3(u1, wd); err[4] = Dot3(u2, wd);
        for (int c = 0; c < cols; ++c) { const auto u = static_cast<std::size_t>(c); const Vec3 jw{jr[33u + u], jr[44u + u], jr[55u + u]}; jt[33u + u] = Dot3(u1, jw); jt[44u + u] = Dot3(u2, jw); }
        return AllFin(err);
    }
    Vec3 w{}; double th = 0.0; if (!LogSo3Diff(cur, tgt, w, th)) return false;
    err[3] = w[0]; err[4] = w[1]; err[5] = w[2]; orad = th; rows = 6;
    for (std::size_t r = 3u; r < 6u; ++r) for (int c = 0; c < cols; ++c) jt[11u * r + static_cast<std::size_t>(c)] = jr[11u * r + static_cast<std::size_t>(c)];
    return AllFin(err);
}
double ProjJ(const UrdfJoint11Pod& j, double qc, double qr, bool lim) noexcept {
    if (!Fin(qc)) return std::clamp(qr, j.q_min, j.q_max);
    if (j.kind == JointKind::PRISMATIC) return lim ? std::clamp(qc, j.q_min, j.q_max) : std::clamp(qc, -1e4, 1e4);
    if (!lim) return qr + std::remainder(qc - qr, kTwoPi);
    if (qc >= j.q_min && qc <= j.q_max) return qc;
    const double nr = qr + std::remainder(qc - qr, kTwoPi), mid = 0.5 * (j.q_min + j.q_max), nm = mid + std::remainder(qc - mid, kTwoPi);
    return (Fin(nr) && nr >= j.q_min && nr <= j.q_max) ? nr : ((Fin(nm) && nm >= j.q_min && nm <= j.q_max) ? nm : std::clamp(qc, j.q_min, j.q_max));
}
bool EvalM(const UrdfChain11Pod& ch, bool wc, const std::array<double, MAX_JOINTS>& q, const Vec3& xyz, const Vec3& rpy, FkTransform& tf, NdofJacobian6x11& j) noexcept {
    return (wc ? ComputeNdofWorkcellRelativeFkAndJacobian(ch, q, xyz, rpy, tf, j) : ComputeNdofArmJacobian(ch, q, xyz, rpy, j, &tf)) == NdofStatus::OK;
}
bool RunLma(const UrdfChain11Pod& ch, bool wc, const FkTransform& tgt, const Vec3& xyz, const Vec3& rpy,
            const std::array<double, MAX_JOINTS>& iq, const std::array<double, MAX_JOINTS>& pq, bool lim, uint16_t max_it, NdofIkSolutionPod& out) noexcept {
    const int na = wc ? (static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof)) : static_cast<int>(ch.arm_dof);
    std::array<double, MAX_JOINTS> q{}; for (int i = 0; i < na; ++i) { const auto u = static_cast<std::size_t>(i); q[u] = ProjJ(ch.joints[u], iq[u], pq[u], lim); }
    FkTransform cur{}; NdofJacobian6x11 jr{}; std::array<double, 6> err{}; std::array<double, 66> jt{}; int rows = 0; double pm = 0.0, orad = 0.0;
    if (!EvalM(ch, wc, q, xyz, rpy, cur, jr) || !TaskErrRows(ch.task_mask, cur, tgt, jr, na, 1e-3, err, jt, rows, pm, orad)) return false;
    double cost = 0.0, lam = 1e-6; for (int r = 0; r < rows; ++r) cost += 0.5 * err[static_cast<std::size_t>(r)] * err[static_cast<std::size_t>(r)];
    const double kn = (na > static_cast<int>(ch.task_mask)) ? 2.0e-4 : 0.0;
    for (uint16_t it = 0; it < max_it; ++it) {
        if (pm <= kPosTolMm && orad <= kOriTolRad) { out = {q, pm, orad, it, 0u, 1u, {}}; return true; }
        std::array<double, 121> JtJ{}; std::array<double, 11> g{};
        for (int r = 0; r < rows; ++r) for (int i = 0; i < na; ++i) {
            const auto ui = static_cast<std::size_t>(i); const double jri = jt[11u * static_cast<std::size_t>(r) + ui];
            g[ui] += jri * err[static_cast<std::size_t>(r)];
            for (int k = 0; k <= i; ++k) JtJ[11u * ui + static_cast<std::size_t>(k)] += jri * jt[11u * static_cast<std::size_t>(r) + static_cast<std::size_t>(k)];
        }
        for (int i = 0; i < na; ++i) for (int k = 0; k < i; ++k) JtJ[11u * static_cast<std::size_t>(k) + static_cast<std::size_t>(i)] = JtJ[11u * static_cast<std::size_t>(i) + static_cast<std::size_t>(k)];
        bool acc = false;
        for (int dt = 0; dt < 4 && !acc; ++dt) {
            std::array<double, 121> H = JtJ; std::array<double, 11> rhs = g, dq{}; const double kn_eff = kn * cost;
            for (int i = 0; i < na; ++i) { const auto ui = static_cast<std::size_t>(i); H[12u * ui] += (cost + lam + kn_eff) * ((wc && i >= static_cast<int>(ch.arm_dof)) ? 3.0 : 1.0); rhs[ui] += kn_eff * (pq[ui] - q[ui]); }
            if (!SolveSpd11(na, H, rhs, dq)) { lam = std::min(lam * 8.0, 1e2); continue; }
            double sc = 1.0;
            for (int i = 0; i < na; ++i) { const auto ui = static_cast<std::size_t>(i); const double cap = (ch.joints[ui].kind == JointKind::PRISMATIC) ? 0.45 : 0.65; if (std::abs(dq[ui]) > cap) sc = std::min(sc, cap / std::abs(dq[ui])); }
            for (double al : {1.0, 0.5, 0.25, 0.125}) {
                std::array<double, MAX_JOINTS> qt = q;
                for (int i = 0; i < na; ++i) { const auto ui = static_cast<std::size_t>(i); qt[ui] = ProjJ(ch.joints[ui], q[ui] + al * sc * dq[ui], q[ui], lim); }
                FkTransform tft{}; NdofJacobian6x11 jrt{}; std::array<double, 6> ert{}; std::array<double, 66> jtt{}; int rt = 0; double pmt = 0.0, ort = 0.0;
                if (!EvalM(ch, wc, qt, xyz, rpy, tft, jrt) || !TaskErrRows(ch.task_mask, tft, tgt, jrt, na, 1e-3, ert, jtt, rt, pmt, ort)) continue;
                double tc = 0.0; for (int r = 0; r < rt; ++r) tc += 0.5 * ert[static_cast<std::size_t>(r)] * ert[static_cast<std::size_t>(r)];
                if (tc < cost || (pmt <= kPosTolMm && ort <= kOriTolRad)) { q = qt; err = ert; jt = jtt; rows = rt; pm = pmt; orad = ort; cost = tc; lam = std::max(1e-6, lam * 0.5); acc = true; break; }
            }
            if (!acc) lam = std::min(lam * 6.0, 1e2);
        }
        if (!acc) break;
    }
    if (pm <= kPosTolMm && orad <= kOriTolRad) { out = {q, pm, orad, max_it, 0u, 1u, {}}; return true; }
    return false;
}
double MaxReach(const UrdfChain11Pod& ch, bool wc, const Vec3& tcp_xyz) noexcept {
    double r = std::hypot(tcp_xyz[0], std::hypot(tcp_xyz[1], tcp_xyz[2])) + std::hypot(ch.flange_xyz_mm[0], std::hypot(ch.flange_xyz_mm[1], ch.flange_xyz_mm[2])) + 10.0;
    const int n = wc ? (static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof)) : static_cast<int>(ch.arm_dof);
    if (wc) r += std::hypot(ch.positioner_base_xyz_mm[0], std::hypot(ch.positioner_base_xyz_mm[1], ch.positioner_base_xyz_mm[2])) + std::hypot(ch.positioner_faceplate_xyz_mm[0], std::hypot(ch.positioner_faceplate_xyz_mm[1], ch.positioner_faceplate_xyz_mm[2]));
    for (int i = 0; i < n; ++i) { const auto& j = ch.joints[static_cast<std::size_t>(i)]; r += std::hypot(j.origin_xyz_mm[0], std::hypot(j.origin_xyz_mm[1], j.origin_xyz_mm[2])) + ((j.kind == JointKind::PRISMATIC) ? 1000.0 * std::max(std::abs(j.q_min), std::abs(j.q_max)) : 0.0); }
    return r;
}
double KktRes11(int n, const std::array<double, 121>& H, const std::array<double, 11>& f, const std::array<double, 11>& l,
                const std::array<double, 11>& h, const std::array<double, 11>& u, std::array<double, 11>& g) noexcept {
    double res = 0.0;
    for (int i = 0; i < n; ++i) {
        const auto ui = static_cast<std::size_t>(i); if (!Fin(u[ui])) return std::numeric_limits<double>::quiet_NaN();
        double gi = f[ui]; for (int j = 0; j < n; ++j) gi += H[11u * ui + static_cast<std::size_t>(j)] * u[static_cast<std::size_t>(j)];
        if (!Fin(gi)) return std::numeric_limits<double>::quiet_NaN();
        g[ui] = gi; if (h[ui] - l[ui] <= 1e-14) continue;
        res = std::max(res, (u[ui] <= l[ui] + 1e-12) ? std::max(0.0, -gi) : ((u[ui] >= h[ui] - 1e-12) ? std::max(0.0, gi) : std::abs(gi)));
    }
    return res;
}
}  // namespace

Rigid34 MakeRpyPose(const Vec3& xyz, const Vec3& rpy) noexcept {
    if (rpy[0] == 0.0 && rpy[1] == 0.0 && rpy[2] == 0.0) return {{1, 0, 0, 0, 1, 0, 0, 0, 1}, {xyz[0], xyz[1], xyz[2]}};
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr}, {xyz[0], xyz[1], xyz[2]}};
}
Rigid34 MulRigid34(const Rigid34& a, const Rigid34& b) noexcept {
    Rigid34 c{};
    for (int i = 0; i < 3; ++i) {
        const double a0 = a.r[3 * i], a1 = a.r[3 * i + 1], a2 = a.r[3 * i + 2];
        c.r[3 * i] = a0 * b.r[0] + a1 * b.r[3] + a2 * b.r[6]; c.r[3 * i + 1] = a0 * b.r[1] + a1 * b.r[4] + a2 * b.r[7];
        c.r[3 * i + 2] = a0 * b.r[2] + a1 * b.r[5] + a2 * b.r[8]; c.p[i] = a0 * b.p[0] + a1 * b.p[1] + a2 * b.p[2] + a.p[i];
    }
    return c;
}
FkTransform ToFkTransform(const Rigid34& t) noexcept { return {t.r[0], t.r[1], t.r[2], t.p[0], t.r[3], t.r[4], t.r[5], t.p[1], t.r[6], t.r[7], t.r[8], t.p[2], 0, 0, 0, 1}; }
void BuildPerpBasis(const Vec3& z_in, Vec3& u1, Vec3& u2) noexcept {
    const double zn = std::hypot(z_in[0], std::hypot(z_in[1], z_in[2]));
    const Vec3 z = (zn > 1e-12) ? Vec3{z_in[0] / zn, z_in[1] / zn, z_in[2] / zn} : Vec3{0, 0, 1}, c = Cross3(z, (std::abs(z[0]) < 0.9) ? Vec3{1, 0, 0} : Vec3{0, 1, 0});
    const double cn = std::hypot(c[0], std::hypot(c[1], c[2])); u1 = {c[0] / cn, c[1] / cn, c[2] / cn}; u2 = Cross3(z, u1);
}

static double BaseAzimuthSeed(const UrdfJoint11Pod& j0, const FkTransform& tgt) noexcept {
    const Rigid34 pre = MakeRpyPose(j0.origin_xyz_mm, j0.origin_rpy_rad);
    const double n = std::hypot(j0.axis[0], std::hypot(j0.axis[1], j0.axis[2]));
    if (!Fin(n) || n <= 1e-12) return 0.0;
    const double inv_n = 1.0 / n;
    const Vec3 u{j0.sign * j0.axis[0] * inv_n, j0.sign * j0.axis[1] * inv_n, j0.sign * j0.axis[2] * inv_n};
    const Vec3 d{tgt[3] - pre.p[0], tgt[7] - pre.p[1], tgt[11] - pre.p[2]};
    const Vec3 pl{pre.r[0] * d[0] + pre.r[3] * d[1] + pre.r[6] * d[2],
                  pre.r[1] * d[0] + pre.r[4] * d[1] + pre.r[7] * d[2],
                  pre.r[2] * d[0] + pre.r[5] * d[1] + pre.r[8] * d[2]};
    const double ax = std::abs(u[0]), ay = std::abs(u[1]), az = std::abs(u[2]);
    if (az >= ax && az >= ay) return ((u[2] < 0.0) ? -1.0 : 1.0) * std::atan2(pl[1], pl[0]);
    if (ax >= ay) return ((u[0] < 0.0) ? -1.0 : 1.0) * std::atan2(pl[2], pl[1]);
    return ((u[1] < 0.0) ? -1.0 : 1.0) * std::atan2(pl[0], pl[2]);
}

NdofStatus SolveArmIkInternal(const UrdfChain11Pod& ch, const FkTransform& tgt, const Vec3& xyz, const Vec3& rpy,
                              const std::array<double, MAX_JOINTS>& seed_q, NdofIkSolutionSetPod& out) noexcept {
    if (!IsValidUrdfChain11(ch)) return NdofStatus::INVALID_MODEL;
    const int arm = static_cast<int>(ch.arm_dof), tot = arm + static_cast<int>(ch.ext_dof);
    if (!ValidSe3(tgt) || !AllFin(xyz) || !AllFin(rpy) || !AllFin(seed_q)) return NdofStatus::INVALID_INPUT;
    for (int i = tot; i < MAX_JOINTS; ++i) if (seed_q[static_cast<std::size_t>(i)] != 0.0) return NdofStatus::INVALID_INPUT;
    if (std::hypot(tgt[3], std::hypot(tgt[7], tgt[11])) > MaxReach(ch, false, xyz)) return NdofStatus::UNREACHABLE;
    std::array<std::array<double, MAX_JOINTS>, 8> seeds{}; for (auto& s : seeds) s = seed_q;
    if (ch.family == KinematicFamily::GANTRY_CARTESIAN_3_TO_5) {
        const Vec3 p0 = ch.joints[0].origin_xyz_mm, dm{(tgt[3] - p0[0]) * 1e-3, (tgt[7] - p0[1]) * 1e-3, (tgt[11] - p0[2]) * 1e-3};
        for (int k = 0; k < 3 && k < arm; ++k) { const auto u = static_cast<std::size_t>(k); if (ch.joints[u].kind == JointKind::PRISMATIC) seeds[1][u] = seeds[2][u] = ch.joints[u].sign * Dot3(ch.joints[u].axis, dm); }
        if (arm >= 5) { seeds[1][3] = 0.25; seeds[1][4] = -0.25; seeds[2][3] = -0.25; seeds[2][4] = 0.25; }
    } else if (ch.family == KinematicFamily::SCARA_4DOF) {
        std::size_t r0 = 0u, r1 = 1u; int nr = 0;
        for (int i = 0; i < arm; ++i) if (ch.joints[static_cast<std::size_t>(i)].kind == JointKind::REVOLUTE) { if (nr == 0) r0 = static_cast<std::size_t>(i); else if (nr == 1) r1 = static_cast<std::size_t>(i); ++nr; }
        const double az = BaseAzimuthSeed(ch.joints[r0], tgt);
        seeds[1][r0] = az + 0.5; seeds[1][r1] = -0.9; seeds[2][r0] = az - 0.5; seeds[2][r1] = 0.9;
        seeds[3][r0] = az + 1.1; seeds[3][r1] = -1.8; seeds[4][r0] = az - 1.1; seeds[4][r1] = 1.8;
        for (int s = 1; s <= 4; ++s) for (int i = 0; i < arm; ++i) { const auto u = static_cast<std::size_t>(i); if (ch.joints[u].kind == JointKind::PRISMATIC) seeds[static_cast<std::size_t>(s)][u] = 0.5 * (ch.joints[u].q_min + ch.joints[u].q_max); }
    } else {
        const double az = BaseAzimuthSeed(ch.joints[0], tgt);
        seeds[1][std::min(arm - 1, 3)] += PI; if (arm >= 5) seeds[1][4] = -seeds[1][4]; if (arm >= 6) seeds[1][5] += PI;
        const double j1s[6] = {az, az, az + PI, az + PI, az, az}, j2s[6] = {-0.6, -1.1, 0.6, -0.7, 0.7, 1.0}, j3s[6] = {0.9, -0.9, -0.9, 1.1, -0.6, 0.8};
        for (int k = 0; k < 6; ++k) {
            auto& sk = seeds[static_cast<std::size_t>(k + 2)]; sk[0] = j1s[k]; sk[1] = j2s[k]; sk[2] = j3s[k];
            if (arm == 7) { sk[2] = (k % 2 == 0) ? 0.55 : -0.55; sk[3] = j3s[k]; sk[5] = (k < 3) ? 0.7 : -0.7; } else if (arm >= 5) sk[4] = (k % 2 == 0) ? 0.7 : -0.7;
        }
    }
    NdofIkSolutionSetPod col{};
    for (std::size_t s = 0; s < seeds.size() && col.count < 8u; ++s) {
        NdofIkSolutionPod sol{};
        if (RunLma(ch, false, tgt, xyz, rpy, seeds[s], seed_q, true, 95u, sol)) {
            for (int i = arm; i < tot; ++i) { const auto u = static_cast<std::size_t>(i); sol.q[u] = std::clamp(seed_q[u], ch.joints[u].q_min, ch.joints[u].q_max); }
            bool dup = false;
            for (uint8_t c = 0; c < col.count; ++c) { double md = 0.0; for (int i = 0; i < arm; ++i) md = std::max(md, std::abs(col.solutions[c].q[static_cast<std::size_t>(i)] - sol.q[static_cast<std::size_t>(i)])); if (md <= 1e-3) dup = true; }
            if (!dup) { sol.branch_index = col.count; col.solutions[col.count++] = sol; }
        }
    }
    if (col.count == 0u) {
        bool saw_oob = false;
        for (std::size_t s = 0; s < seeds.size(); ++s) {
            NdofIkSolutionPod unc{}, pr{};
            if (RunLma(ch, false, tgt, xyz, rpy, seeds[s], seed_q, false, 55u, unc)) {
                if (RunLma(ch, false, tgt, xyz, rpy, unc.q, seed_q, true, 30u, pr)) {
                    for (int i = arm; i < tot; ++i) { const auto u = static_cast<std::size_t>(i); pr.q[u] = std::clamp(seed_q[u], ch.joints[u].q_min, ch.joints[u].q_max); }
                    col.solutions[col.count++] = pr; break;
                }
                saw_oob = true;
            }
        }
        if (col.count == 0u) return saw_oob ? NdofStatus::OUT_OF_LIMITS : NdofStatus::UNREACHABLE;
    }
    std::sort(col.solutions.begin(), col.solutions.begin() + col.count, [&](const NdofIkSolutionPod& a, const NdofIkSolutionPod& b) noexcept {
        double da = 0.0, db = 0.0;
        for (int i = 0; i < arm; ++i) { const auto u = static_cast<std::size_t>(i); da += (a.q[u] - seed_q[u]) * (a.q[u] - seed_q[u]); db += (b.q[u] - seed_q[u]) * (b.q[u] - seed_q[u]); }
        return da < db;
    });
    out = col; return NdofStatus::OK;
}

NdofStatus SolveWorkcellQp11Internal(const UrdfChain11Pod& ch, const NdofJacobian6x11& j_rel, const FkTransform& cur_wp,
    const std::array<double, 6>& tw, const std::array<double, MAX_JOINTS>& cq, const std::array<double, MAX_JOINTS>& cqd,
    const NdofQpLimitsPod& lim, const NdofQpConfigPod& cfg, NdofQpSolutionPod& out) noexcept {
    out = {}; if (!IsValidUrdfChain11(ch)) return NdofStatus::INVALID_MODEL;
    const int nj = static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof);
    if (lim.num_joints != nj || !ValidSe3(cur_wp) || !AllFin(j_rel) || !AllFin(tw) || !AllFin(cq) || !AllFin(cqd) ||
        !AllFin(lim.q_min) || !AllFin(lim.q_max) || !AllFin(lim.qd_max) || !AllFin(lim.qdd_max) || !AllFin(cfg.joint_vel_weights) ||
        !Fin(cfg.slack_weight) || cfg.slack_weight <= 0.0 || !Fin(cfg.linear_scale_mm) || cfg.linear_scale_mm <= 0.0 ||
        !Fin(cfg.nullspace_limit_gain) || cfg.nullspace_limit_gain < 0.0 || !Fin(cfg.dt_s) || cfg.dt_s <= 0.0 || cfg.dt_s > 1.0) return NdofStatus::INVALID_INPUT;
    for (int i = nj; i < MAX_JOINTS; ++i) if (cq[static_cast<std::size_t>(i)] != 0.0 || cqd[static_cast<std::size_t>(i)] != 0.0) return NdofStatus::INVALID_INPUT;
    std::array<double, 11> lo{}, hi{}, gn{};
    for (int i = 0; i < nj; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (cfg.joint_vel_weights[u] <= 0.0 || lim.q_min[u] >= lim.q_max[u] || lim.qd_max[u] <= 0.0 || (lim.enforce_acceleration && lim.qdd_max[u] <= 0.0)) return NdofStatus::INVALID_INPUT;
        if (cq[u] < lim.q_min[u] - 1e-9 || cq[u] > lim.q_max[u] + 1e-9) return NdofStatus::OUT_OF_LIMITS;
        double l_i = std::max(-lim.qd_max[u], (lim.q_min[u] - cq[u]) / cfg.dt_s), h_i = std::min(+lim.qd_max[u], (lim.q_max[u] - cq[u]) / cfg.dt_s);
        if (lim.enforce_acceleration) { l_i = std::max(l_i, cqd[u] - lim.qdd_max[u] * cfg.dt_s); h_i = std::min(h_i, cqd[u] + lim.qdd_max[u] * cfg.dt_s); }
        if (!Fin(l_i) || !Fin(h_i) || l_i > h_i + 1e-9) return NdofStatus::OUT_OF_LIMITS;
        if (l_i > h_i) l_i = h_i = 0.5 * (l_i + h_i);
        lo[u] = l_i; hi[u] = h_i; const double sp = std::max(1e-6, lim.q_max[u] - lim.q_min[u]);
        gn[u] = -cfg.nullspace_limit_gain * ((cq[u] - 0.5 * (lim.q_min[u] + lim.q_max[u])) / (sp * sp));
    }
    const double inv_l = 1.0 / cfg.linear_scale_mm;
    std::array<double, 66> jt{}; std::array<double, 6> bt{}; int rows = 6;
    for (std::size_t r = 0; r < 3u; ++r) { bt[r] = tw[r] * inv_l; for (int c = 0; c < nj; ++c) jt[11u * r + static_cast<std::size_t>(c)] = j_rel[11u * r + static_cast<std::size_t>(c)] * inv_l; }
    if (ch.task_mask == TaskSpaceMask::XYZ_3DOF) rows = 3;
    else if (ch.task_mask == TaskSpaceMask::XYZ_YAW_4DOF) { bt[3] = tw[5]; rows = 4; for (int c = 0; c < nj; ++c) jt[33u + static_cast<std::size_t>(c)] = j_rel[55u + static_cast<std::size_t>(c)]; }
    else if (ch.task_mask == TaskSpaceMask::XYZ_TOOL_AXIS_5DOF) {
        Vec3 u1{}, u2{}; BuildPerpBasis({cur_wp[2], cur_wp[6], cur_wp[10]}, u1, u2);
        const Vec3 t3{tw[3], tw[4], tw[5]}; bt[3] = Dot3(u1, t3); bt[4] = Dot3(u2, t3); rows = 5;
        for (int c = 0; c < nj; ++c) { const auto u = static_cast<std::size_t>(c); const Vec3 jw{j_rel[33u + u], j_rel[44u + u], j_rel[55u + u]}; jt[33u + u] = Dot3(u1, jw); jt[44u + u] = Dot3(u2, jw); }
    } else for (std::size_t r = 3u; r < 6u; ++r) { bt[r] = tw[r]; for (int c = 0; c < nj; ++c) jt[11u * r + static_cast<std::size_t>(c)] = j_rel[11u * r + static_cast<std::size_t>(c)]; }
    std::array<double, 121> H{}; std::array<double, 11> f{};
    for (int i = 0; i < nj; ++i) { const auto u = static_cast<std::size_t>(i); H[12u * u] = cfg.joint_vel_weights[u]; f[u] = -gn[u]; }
    for (int r = 0; r < rows; ++r) for (int i = 0; i < nj; ++i) {
        const auto ur = static_cast<std::size_t>(r), ui = static_cast<std::size_t>(i);
        f[ui] -= cfg.slack_weight * jt[11u * ur + ui] * bt[ur];
        for (int k = 0; k < nj; ++k) H[11u * ui + static_cast<std::size_t>(k)] += cfg.slack_weight * jt[11u * ur + ui] * jt[11u * ur + static_cast<std::size_t>(k)];
    }
    if (!AllFin(H) || !AllFin(f)) return NdofStatus::INVALID_INPUT;
    std::array<double, 11> u{}, nf{}, g{}; for (int i = 0; i < nj; ++i) nf[static_cast<std::size_t>(i)] = -f[static_cast<std::size_t>(i)];
    uint8_t iters = 0; bool unc = SolveSpd11(nj, H, nf, u);
    for (int i = 0; unc && i < nj; ++i) { const auto ui = static_cast<std::size_t>(i); unc = (u[ui] >= lo[ui] && u[ui] <= hi[ui]); }
    if (!unc) {
        std::array<int8_t, 11> st{};
        for (int i = 0; i < nj; ++i) { const auto ui = static_cast<std::size_t>(i); u[ui] = std::clamp(0.0, lo[ui], hi[ui]); st[ui] = (hi[ui] - lo[ui] <= 1e-14) ? int8_t{-1} : int8_t{0}; }
        for (uint8_t it = 0; it < 36u; ++it) {
            iters = static_cast<uint8_t>(it + 1u); if (!Fin(KktRes11(nj, H, f, lo, hi, u, g))) break;
            std::array<int, 11> fr{}; int m = 0; for (int i = 0; i < nj; ++i) if (st[static_cast<std::size_t>(i)] == 0) fr[static_cast<std::size_t>(m++)] = i;
            std::array<double, 11> d{}; double md = 0.0;
            if (m > 0) {
                std::array<double, 121> Hff{}; std::array<double, 11> rhs{}, df{};
                for (int a = 0; a < m; ++a) { const auto ua = static_cast<std::size_t>(a), fa = static_cast<std::size_t>(fr[ua]); rhs[ua] = -g[fa]; for (int b = 0; b < m; ++b) Hff[11u * ua + static_cast<std::size_t>(b)] = H[11u * fa + static_cast<std::size_t>(fr[static_cast<std::size_t>(b)])]; }
                if (!SolveSpd11(m, Hff, rhs, df)) break;
                for (int a = 0; a < m; ++a) { const auto fa = static_cast<std::size_t>(fr[static_cast<std::size_t>(a)]); d[fa] = df[static_cast<std::size_t>(a)]; md = std::max(md, std::abs(d[fa])); }
            }
            if (md > 1e-12) {
                double al = 1.0; int blk = -1; int8_t side = 0;
                for (int a = 0; a < m; ++a) {
                    const auto idx = static_cast<std::size_t>(fr[static_cast<std::size_t>(a)]);
                    if (d[idx] < -1e-15 && (lo[idx] - u[idx]) / d[idx] < al) { al = std::max(0.0, (lo[idx] - u[idx]) / d[idx]); blk = static_cast<int>(idx); side = -1; }
                    else if (d[idx] > 1e-15 && (hi[idx] - u[idx]) / d[idx] < al) { al = std::max(0.0, (hi[idx] - u[idx]) / d[idx]); blk = static_cast<int>(idx); side = +1; }
                }
                for (int a = 0; a < m; ++a) { const auto idx = static_cast<std::size_t>(fr[static_cast<std::size_t>(a)]); u[idx] = std::clamp(u[idx] + al * d[idx], lo[idx], hi[idx]); }
                if (blk >= 0) { const auto bi = static_cast<std::size_t>(blk); u[bi] = (side < 0) ? lo[bi] : hi[bi]; st[bi] = side; continue; }
            }
            if (!Fin(KktRes11(nj, H, f, lo, hi, u, g))) break;
            int rel = -1; double best = 1e-11;
            for (int i = 0; i < nj; ++i) { const auto ui = static_cast<std::size_t>(i); if (hi[ui] - lo[ui] <= 1e-14 || st[ui] == 0) continue; const double v = (st[ui] < 0) ? -g[ui] : g[ui]; if (v > best) { best = v; rel = i; } }
            if (rel < 0) break;
            st[static_cast<std::size_t>(rel)] = 0;
        }
    }
    double kkt = KktRes11(nj, H, f, lo, hi, u, g);
    for (int sw = 0; sw < 45 && Fin(kkt) && kkt > 1e-10; ++sw) {
        for (int i = 0; i < nj; ++i) {
            const auto ui = static_cast<std::size_t>(i); double gi = f[ui];
            for (int j = 0; j < nj; ++j) gi += H[11u * ui + static_cast<std::size_t>(j)] * u[static_cast<std::size_t>(j)];
            if (!Fin(gi) || H[12u * ui] <= 0.0) { kkt = std::numeric_limits<double>::quiet_NaN(); break; }
            u[ui] = std::clamp(u[ui] - gi / H[12u * ui], lo[ui], hi[ui]);
        }
        if (Fin(kkt)) kkt = KktRes11(nj, H, f, lo, hi, u, g);
    }
    NdofQpSolutionPod cand{}; double cost = 0.0, fn = 1.0;
    for (int i = 0; i < nj; ++i) {
        const auto ui = static_cast<std::size_t>(i); cand.dq_dt[ui] = u[ui]; cand.next_q[ui] = std::clamp(cq[ui] + u[ui] * cfg.dt_s, lim.q_min[ui], lim.q_max[ui]);
        cost += 0.5 * cfg.joint_vel_weights[ui] * u[ui] * u[ui] - gn[ui] * u[ui]; fn = std::max(fn, std::abs(f[ui]) + H[12u * ui] * std::abs(u[ui]));
    }
    for (int r = 0; r < rows; ++r) {
        const auto ur = static_cast<std::size_t>(r); double ju = 0.0;
        for (int c = 0; c < nj; ++c) ju += jt[11u * ur + static_cast<std::size_t>(c)] * u[static_cast<std::size_t>(c)];
        const double sl = bt[ur] - ju; cand.task_slack[ur] = (r < 3) ? (sl * cfg.linear_scale_mm) : sl; cost += 0.5 * cfg.slack_weight * sl * sl;
    }
    if (!Fin(kkt) || kkt > 1e-5 * fn || !Fin(cost) || !AllFin(cand.dq_dt) || !AllFin(cand.next_q)) return NdofStatus::SINGULAR_OR_NOT_CONVERGED;
    cand.objective_cost = cost; cand.kkt_residual = kkt; cand.active_set_iters = iters; cand.feasible = 1u; out = cand;
    return NdofStatus::OK;
}

NdofStatus SolveWorkcellIkInternal(const UrdfChain11Pod& ch, const FkTransform& tgt, const Vec3& xyz, const Vec3& rpy,
                                   const std::array<double, MAX_JOINTS>& seed, NdofIkSolutionPod& out) noexcept {
    if (!IsValidUrdfChain11(ch)) return NdofStatus::INVALID_MODEL;
    const int tot = static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof);
    if (!ValidSe3(tgt) || !AllFin(xyz) || !AllFin(rpy) || !AllFin(seed)) return NdofStatus::INVALID_INPUT;
    for (int i = tot; i < MAX_JOINTS; ++i) if (seed[static_cast<std::size_t>(i)] != 0.0) return NdofStatus::INVALID_INPUT;
    if (std::hypot(tgt[3], std::hypot(tgt[7], tgt[11])) > MaxReach(ch, true, xyz)) return NdofStatus::UNREACHABLE;
    NdofIkSolutionPod sol{};
    if (RunLma(ch, true, tgt, xyz, rpy, seed, seed, true, 120u, sol)) { out = sol; return NdofStatus::OK; }
    std::array<double, MAX_JOINTS> mid = seed;
    for (int i = 0; i < tot; ++i) { const auto u = static_cast<std::size_t>(i); mid[u] = 0.5 * (ch.joints[u].q_min + ch.joints[u].q_max); }
    if (RunLma(ch, true, tgt, xyz, rpy, mid, seed, true, 120u, sol)) { out = sol; return NdofStatus::OK; }
    NdofIkSolutionPod unc{};
    return RunLma(ch, true, tgt, xyz, rpy, seed, seed, false, 80u, unc) ? NdofStatus::OUT_OF_LIMITS : NdofStatus::UNREACHABLE;
}
}  // namespace robotcore::kinematics::detail
