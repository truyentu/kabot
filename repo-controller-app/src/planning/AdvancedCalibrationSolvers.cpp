#include "robotcontroller/planning/AdvancedCalibrationSolvers.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>

namespace robotcontroller::planning {
namespace {
constexpr double kPi = 3.14159265358979323846, kRadToDeg = 180.0 / kPi;
constexpr std::uintmax_t kMaxSensorRegBytes = 262144u;
constexpr uint64_t kMaxSensorRev = 999999999999ULL;

double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const std::array<double, 3>& a, double cap = 1.0e6) noexcept { return Fin(a[0]) && Fin(a[1]) && Fin(a[2]) && std::hypot(a[0], std::hypot(a[1], a[2])) <= cap; }
std::string PathU8(const std::filesystem::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
std::array<double, 3> Cross3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double Dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double Norm3(const std::array<double, 3>& a) noexcept { return std::hypot(a[0], std::hypot(a[1], a[2])); }
double Det3(const std::array<double, 9>& r) noexcept { return r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]); }
std::array<double, 9> Mul3(const std::array<double, 9>& a, const std::array<double, 9>& b) noexcept {
    std::array<double, 9> c{};
    for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) for (int k = 0; k < 3; ++k) c[static_cast<std::size_t>(3 * r + col)] += a[static_cast<std::size_t>(3 * r + k)] * b[static_cast<std::size_t>(3 * k + col)];
    return c;
}
std::array<double, 9> Transpose3(const std::array<double, 9>& a) noexcept { return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]}; }
std::array<double, 9> RotOf4(const std::array<double, 16>& t) noexcept { return {t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]}; }
std::array<double, 3> Mul3Vec(const std::array<double, 9>& r, const std::array<double, 3>& v) noexcept { return {r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2], r[6] * v[0] + r[7] * v[1] + r[8] * v[2]}; }
std::array<double, 16> InvSe3(const std::array<double, 16>& t) noexcept {
    return {t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]), t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]), t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0.0, 0.0, 0.0, 1.0};
}
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (int r = 0; r < 4; ++r) for (int col = 0; col < 4; ++col) for (int k = 0; k < 4; ++k) c[static_cast<std::size_t>(4 * r + col)] += a[static_cast<std::size_t>(4 * r + k)] * b[static_cast<std::size_t>(4 * k + col)];
    return c;
}
std::array<double, 9> RpyZyxToMat3(const std::array<double, 3>& rpy) noexcept {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr};
}
bool ExtractZyxRpyAndVerify(const std::array<double, 9>& r, double max_frob, std::array<double, 3>& out_rpy, double& out_frob) noexcept {
    for (double v : r) if (!Fin(v)) return false;
    if (std::fabs(Det3(r) - 1.0) > 1.0e-9) return false;
    const double cp = std::hypot(r[0], r[3]), pitch = std::atan2(-r[6], cp);
    const double yaw = (cp > 1.0e-15) ? std::atan2(r[3], r[0]) : 0.0, cy = std::cos(yaw), sy = std::sin(yaw);
    const double roll = std::atan2(sy * r[2] - cy * r[5], cy * r[4] - sy * r[1]);
    const std::array<double, 3> rpy{CleanZero(roll), CleanZero(pitch), CleanZero(yaw)};
    const auto reb = RpyZyxToMat3(rpy); double sq = 0.0;
    for (std::size_t i = 0; i < 9u; ++i) { const double d = reb[i] - r[i]; sq += d * d; }
    const double frob = std::sqrt(sq);
    return Fin(frob) && frob <= max_frob && (out_rpy = rpy, out_frob = frob, true);
}
// Two-sided 3x3 Givens/Jacobi SVD: B_in = U * diag(s) * V^T with s[0] >= s[1] >= s[2] >= 0.
bool Svd3x3(std::array<double, 9> b, std::array<double, 9>& u, std::array<double, 3>& s, std::array<double, 9>& v) noexcept {
    for (double x : b) if (!Fin(x)) return false;
    u = {1, 0, 0, 0, 1, 0, 0, 0, 1}; v = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    for (int sw = 0; sw < 28; ++sw) for (int p = 0; p < 2; ++p) for (int q = p + 1; q < 3; ++q) {
        const double bpp = b[static_cast<std::size_t>(4 * p)], bpq = b[static_cast<std::size_t>(3 * p + q)], bqp = b[static_cast<std::size_t>(3 * q + p)], bqq = b[static_cast<std::size_t>(4 * q)];
        if (std::hypot(bqp - bpq, bpp + bqq) > 0.0) {
            const double th1 = std::atan2(bqp - bpq, bpp + bqq), c1 = std::cos(th1), s1 = std::sin(th1);
            for (int col = 0; col < 3; ++col) { const double rp = b[static_cast<std::size_t>(3 * p + col)], rq = b[static_cast<std::size_t>(3 * q + col)]; b[static_cast<std::size_t>(3 * p + col)] = c1 * rp + s1 * rq; b[static_cast<std::size_t>(3 * q + col)] = -s1 * rp + c1 * rq; }
            for (int row = 0; row < 3; ++row) { const double up = u[static_cast<std::size_t>(3 * row + p)], uq = u[static_cast<std::size_t>(3 * row + q)]; u[static_cast<std::size_t>(3 * row + p)] = c1 * up + s1 * uq; u[static_cast<std::size_t>(3 * row + q)] = -s1 * up + c1 * uq; }
        }
        const double spq = 0.5 * (b[static_cast<std::size_t>(3 * p + q)] + b[static_cast<std::size_t>(3 * q + p)]);
        if (std::fabs(spq) <= 1.0e-16) continue;
        const double phi = 0.5 * std::atan2(2.0 * spq, b[static_cast<std::size_t>(4 * p)] - b[static_cast<std::size_t>(4 * q)]), c = std::cos(phi), sn = std::sin(phi);
        for (int col = 0; col < 3; ++col) { const double rp = b[static_cast<std::size_t>(3 * p + col)], rq = b[static_cast<std::size_t>(3 * q + col)]; b[static_cast<std::size_t>(3 * p + col)] = c * rp + sn * rq; b[static_cast<std::size_t>(3 * q + col)] = -sn * rp + c * rq; }
        for (int row = 0; row < 3; ++row) {
            const double cpv = b[static_cast<std::size_t>(3 * row + p)], cqv = b[static_cast<std::size_t>(3 * row + q)]; b[static_cast<std::size_t>(3 * row + p)] = c * cpv + sn * cqv; b[static_cast<std::size_t>(3 * row + q)] = -sn * cpv + c * cqv;
            const double up = u[static_cast<std::size_t>(3 * row + p)], uq = u[static_cast<std::size_t>(3 * row + q)]; u[static_cast<std::size_t>(3 * row + p)] = c * up + sn * uq; u[static_cast<std::size_t>(3 * row + q)] = -sn * up + c * uq;
            const double vp = v[static_cast<std::size_t>(3 * row + p)], vq = v[static_cast<std::size_t>(3 * row + q)]; v[static_cast<std::size_t>(3 * row + p)] = c * vp + sn * vq; v[static_cast<std::size_t>(3 * row + q)] = -sn * vp + c * vq;
        }
    }
    s = {b[0], b[4], b[8]};
    for (int k = 0; k < 3; ++k) { if (!Fin(s[static_cast<std::size_t>(k)])) return false; if (s[static_cast<std::size_t>(k)] < 0.0) { s[static_cast<std::size_t>(k)] = -s[static_cast<std::size_t>(k)]; for (int r = 0; r < 3; ++r) u[static_cast<std::size_t>(3 * r + k)] = -u[static_cast<std::size_t>(3 * r + k)]; } }
    for (int i = 0; i < 2; ++i) for (int j = i + 1; j < 3; ++j) if (s[static_cast<std::size_t>(j)] > s[static_cast<std::size_t>(i)]) {
        std::swap(s[static_cast<std::size_t>(i)], s[static_cast<std::size_t>(j)]);
        for (int r = 0; r < 3; ++r) { std::swap(u[static_cast<std::size_t>(3 * r + i)], u[static_cast<std::size_t>(3 * r + j)]); std::swap(v[static_cast<std::size_t>(3 * r + i)], v[static_cast<std::size_t>(3 * r + j)]); }
    }
    return true;
}
bool ProjectSo3(const std::array<double, 9>& m, std::array<double, 9>& out_r) noexcept {
    std::array<double, 9> u{}, v{}; std::array<double, 3> s{};
    if (!Svd3x3(m, u, s, v)) return false;
    const double sgn = (Det3(Mul3(u, Transpose3(v))) < 0.0) ? -1.0 : 1.0;
    const auto cand = Mul3({u[0], u[1], sgn * u[2], u[3], u[4], sgn * u[5], u[6], u[7], sgn * u[8]}, Transpose3(v));
    return std::fabs(Det3(cand) - 1.0) <= 1.0e-9 && (out_r = cand, true);
}
double BestTriangleMinAngleDeg(const std::vector<std::array<double, 3>>& pts) noexcept {
    const std::size_t m = std::min<std::size_t>(pts.size(), 12u);
    auto vtx = [](const std::array<double, 3>& u, const std::array<double, 3>& w) noexcept { const double nu = Norm3(u), nw = Norm3(w); return (nu < 1.0e-12 || nw < 1.0e-12) ? 0.0 : std::atan2(Norm3(Cross3(u, w)), Dot3(u, w)) * kRadToDeg; };
    double best = 0.0;
    for (std::size_t i = 0; i < m; ++i) for (std::size_t j = i + 1; j < m; ++j) for (std::size_t k = j + 1; k < m; ++k) {
        const std::array<double, 3> ab{pts[j][0] - pts[i][0], pts[j][1] - pts[i][1], pts[j][2] - pts[i][2]}, ac{pts[k][0] - pts[i][0], pts[k][1] - pts[i][1], pts[k][2] - pts[i][2]}, bc{pts[k][0] - pts[j][0], pts[k][1] - pts[j][1], pts[k][2] - pts[j][2]};
        best = std::max(best, std::min({vtx(ab, ac), vtx({-ab[0], -ab[1], -ab[2]}, bc), vtx({-ac[0], -ac[1], -ac[2]}, {-bc[0], -bc[1], -bc[2]})}));
    }
    return best;
}
bool LogSo3(const std::array<double, 16>& t, std::array<double, 3>& w, double& theta) noexcept {
    const double c = std::clamp(0.5 * (t[0] + t[5] + t[10] - 1.0), -1.0, 1.0);
    const std::array<double, 3> v{0.5 * (t[9] - t[6]), 0.5 * (t[2] - t[8]), 0.5 * (t[4] - t[1])};
    const double s = Norm3(v); theta = std::atan2(s, c);
    if (!Fin(theta) || c < -0.985) return false;
    const double k = (s > 1.0e-7) ? (theta / s) : (1.0 + theta * theta / 6.0);
    w = {k * v[0], k * v[1], k * v[2]};
    return Fin3(w, 10.0);
}
bool ParseSensorRev(const std::string& fn, uint64_t& out_rev) noexcept {
    constexpr std::size_t kPL = 17u, kSL = 5u;
    if (fn.size() <= kPL + kSL || fn.compare(0, kPL, "sensor_calib_rev_") != 0 || fn.compare(fn.size() - kSL, kSL, ".json") != 0) return false;
    const std::size_t digits = fn.size() - kPL - kSL;
    if (digits == 0u || digits > 12u) return false;
    uint64_t val = 0;
    for (std::size_t i = 0; i < digits; ++i) { const char c = fn[kPL + i]; if (c < '0' || c > '9') return false; val = val * 10ULL + static_cast<uint64_t>(c - '0'); }
    return val > 0ULL && (out_rev = val, true);
}
bool IsValidSensorMountFrame(const std::string& mf) noexcept {
    return mf == "flange" || mf == "world_fixed" || mf == "cell_frame";
}
}  // namespace

CalibrationStatus SolveTcpOrientationAbc2Point(
    const robotcore::config::RobotPackage& pkg, const std::array<double, 3>& preserved_tcp_xyz_mm,
    const std::array<double, 6>& q_ref_rad, const std::array<double, 6>& q_negx_rad,
    const std::array<double, 6>& q_negy_rad, TcpOrientationAbcResult& out, const TcpOrientationAbcPolicy& policy) noexcept {
    if (!Fin3(preserved_tcp_xyz_mm, 5000.0) || !Fin(policy.min_baseline_mm) || policy.min_baseline_mm <= 0.0 || policy.min_baseline_mm > 5000.0 ||
        !Fin(policy.min_xy_angle_deg) || policy.min_xy_angle_deg <= 0.0 || policy.min_xy_angle_deg > 90.0 ||
        !Fin(policy.max_roundtrip_frobenius) || policy.max_roundtrip_frobenius <= 0.0 || policy.max_roundtrip_frobenius > 1.0e-6)
        return CalibrationStatus::INVALID_ARGUMENT;
    for (std::size_t i = 0; i < 6u; ++i) if (!Fin(q_ref_rad[i]) || !Fin(q_negx_rad[i]) || !Fin(q_negy_rad[i]) || std::fabs(q_ref_rad[i]) > 100.0 || std::fabs(q_negx_rad[i]) > 100.0 || std::fabs(q_negy_rad[i]) > 100.0) return CalibrationStatus::INVALID_ARGUMENT;
    robotcore::kinematics::FkTransform t1{}, t2{}, t3{}, inv{}; double id_err = 1.0;
    if (!ComputePackageFk6(pkg, q_ref_rad, {0, 0, 0}, {0, 0, 0}, t1) ||
        !ComputePackageFk6(pkg, q_negx_rad, {0, 0, 0}, {0, 0, 0}, t2) ||
        !ComputePackageFk6(pkg, q_negy_rad, {0, 0, 0}, {0, 0, 0}, t3) ||
        !adapters::VerifyRigidTransformAndInverse(t1, inv, id_err) || !adapters::VerifyRigidTransformAndInverse(t2, inv, id_err) || !adapters::VerifyRigidTransformAndInverse(t3, inv, id_err))
        return CalibrationStatus::FK_FAILED;
    const std::array<double, 3> p_pin{t1[0] * preserved_tcp_xyz_mm[0] + t1[1] * preserved_tcp_xyz_mm[1] + t1[2] * preserved_tcp_xyz_mm[2] + t1[3],
                                      t1[4] * preserved_tcp_xyz_mm[0] + t1[5] * preserved_tcp_xyz_mm[1] + t1[6] * preserved_tcp_xyz_mm[2] + t1[7],
                                      t1[8] * preserved_tcp_xyz_mm[0] + t1[9] * preserved_tcp_xyz_mm[1] + t1[10] * preserved_tcp_xyz_mm[2] + t1[11]};
    auto pin_f = [&](const robotcore::kinematics::FkTransform& tf) noexcept -> std::array<double, 3> {
        const double dx = p_pin[0] - tf[3], dy = p_pin[1] - tf[7], dz = p_pin[2] - tf[11];
        return {tf[0] * dx + tf[4] * dy + tf[8] * dz, tf[1] * dx + tf[5] * dy + tf[9] * dz, tf[2] * dx + tf[6] * dy + tf[10] * dz};
    };
    const auto pf2 = pin_f(t2), pf3 = pin_f(t3);
    const std::array<double, 3> vx{preserved_tcp_xyz_mm[0] - pf2[0], preserved_tcp_xyz_mm[1] - pf2[1], preserved_tcp_xyz_mm[2] - pf2[2]};
    const std::array<double, 3> vy{preserved_tcp_xyz_mm[0] - pf3[0], preserved_tcp_xyz_mm[1] - pf3[1], preserved_tcp_xyz_mm[2] - pf3[2]};
    const double dx = Norm3(vx), dy = Norm3(vy);
    if (!Fin(dx) || !Fin(dy) || dx < policy.min_baseline_mm || dy < policy.min_baseline_mm) return CalibrationStatus::DEGENERATE_POSES;
    const std::array<double, 3> ux{vx[0] / dx, vx[1] / dx, vx[2] / dx}, vy_u{vy[0] / dy, vy[1] / dy, vy[2] / dy};
    const auto cxy = Cross3(ux, vy_u); const double sin_a = Norm3(cxy), ang_deg = std::atan2(std::clamp(sin_a, 0.0, 1.0), std::fabs(Dot3(ux, vy_u))) * kRadToDeg;
    if (!Fin(sin_a) || sin_a < 1.0e-9 || ang_deg < policy.min_xy_angle_deg) return CalibrationStatus::DEGENERATE_POSES;
    const std::array<double, 3> uz{cxy[0] / sin_a, cxy[1] / sin_a, cxy[2] / sin_a};
    const auto cy = Cross3(uz, ux); const double ny = Norm3(cy);
    if (!Fin(ny) || ny < 1.0e-9) return CalibrationStatus::DEGENERATE_POSES;
    const std::array<double, 3> uy{cy[0] / ny, cy[1] / ny, cy[2] / ny};
    const std::array<double, 9> r_ft{CleanZero(ux[0]), CleanZero(uy[0]), CleanZero(uz[0]), CleanZero(ux[1]), CleanZero(uy[1]), CleanZero(uz[1]), CleanZero(ux[2]), CleanZero(uy[2]), CleanZero(uz[2])};
    std::array<double, 3> rpy{}; double frob = 0.0;
    if (!ExtractZyxRpyAndVerify(r_ft, policy.max_roundtrip_frobenius, rpy, frob)) return CalibrationStatus::INVALID_TRANSFORM;
    out = {preserved_tcp_xyz_mm, rpy, r_ft, dx, dy, ang_deg, frob};
    return CalibrationStatus::OK;
}

CalibrationStatus SolveBaseIndirectKabsch(
    const std::string& frame_id, const std::vector<std::array<double, 3>>& cad_points_wp_mm,
    const std::vector<std::array<double, 3>>& tcp_points_base_mm, BaseIndirectResult& out, const BaseIndirectPolicy& policy) {
    if (!IsSafeCatalogId(frame_id) || frame_id == "base" || cad_points_wp_mm.size() != tcp_points_base_mm.size() || cad_points_wp_mm.size() > 256u ||
        !Fin(policy.min_pairwise_distance_mm) || policy.min_pairwise_distance_mm <= 0.0 || !Fin(policy.min_triangle_angle_deg) ||
        policy.min_triangle_angle_deg <= 0.0 || policy.min_triangle_angle_deg > 60.0 || !Fin(policy.max_error_mm) || policy.max_error_mm <= 0.0 ||
        policy.max_error_mm > 100.0 || !Fin(policy.max_condition_number) || policy.max_condition_number < 1.0 || policy.max_condition_number > 1000.0)
        return CalibrationStatus::INVALID_ARGUMENT;
    const std::size_t n = cad_points_wp_mm.size();
    if (n < 4u) return CalibrationStatus::INSUFFICIENT_POINTS;
    for (std::size_t i = 0; i < n; ++i) if (!Fin3(cad_points_wp_mm[i]) || !Fin3(tcp_points_base_mm[i])) return CalibrationStatus::INVALID_ARGUMENT;
    double min_dist = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < n; ++i) for (std::size_t j = i + 1; j < n; ++j) {
        min_dist = std::min(min_dist, Norm3({cad_points_wp_mm[i][0] - cad_points_wp_mm[j][0], cad_points_wp_mm[i][1] - cad_points_wp_mm[j][1], cad_points_wp_mm[i][2] - cad_points_wp_mm[j][2]}));
        min_dist = std::min(min_dist, Norm3({tcp_points_base_mm[i][0] - tcp_points_base_mm[j][0], tcp_points_base_mm[i][1] - tcp_points_base_mm[j][1], tcp_points_base_mm[i][2] - tcp_points_base_mm[j][2]}));
    }
    const double min_ang = std::min(BestTriangleMinAngleDeg(cad_points_wp_mm), BestTriangleMinAngleDeg(tcp_points_base_mm));
    if (!Fin(min_dist) || min_dist < policy.min_pairwise_distance_mm || !Fin(min_ang) || min_ang < policy.min_triangle_angle_deg) return CalibrationStatus::DEGENERATE_POSES;
    std::array<double, 3> q_bar{}, p_bar{};
    const double inv_n = 1.0 / static_cast<double>(n);
    for (std::size_t i = 0; i < n; ++i) for (std::size_t d = 0; d < 3u; ++d) { q_bar[d] += cad_points_wp_mm[i][d] * inv_n; p_bar[d] += tcp_points_base_mm[i][d] * inv_n; }
    std::array<double, 9> cq{}, ptq{}, uq{}, vq{}, r{}; std::array<double, 3> sq{};
    for (std::size_t i = 0; i < n; ++i) {
        const std::array<double, 3> dq{cad_points_wp_mm[i][0] - q_bar[0], cad_points_wp_mm[i][1] - q_bar[1], cad_points_wp_mm[i][2] - q_bar[2]};
        const std::array<double, 3> dp{tcp_points_base_mm[i][0] - p_bar[0], tcp_points_base_mm[i][1] - p_bar[1], tcp_points_base_mm[i][2] - p_bar[2]};
        for (std::size_t row = 0; row < 3u; ++row) for (std::size_t col = 0; col < 3u; ++col) { cq[3 * row + col] += dq[row] * dq[col]; ptq[3 * row + col] += dp[row] * dq[col]; }
    }
    if (!Svd3x3(cq, uq, sq, vq) || sq[1] <= 1.0e-6) return CalibrationStatus::DEGENERATE_POSES;
    const double cond = std::sqrt(sq[0] / sq[1]);
    if (!Fin(cond) || cond > policy.max_condition_number || !ProjectSo3(ptq, r)) return CalibrationStatus::DEGENERATE_POSES;
    const auto r_qbar = Mul3Vec(r, q_bar);
    const std::array<double, 3> t{CleanZero(p_bar[0] - r_qbar[0]), CleanZero(p_bar[1] - r_qbar[1]), CleanZero(p_bar[2] - r_qbar[2])};
    std::array<double, 3> rpy{}; double frob = 0.0, id_err = 1.0; std::array<double, 16> inv{};
    const std::array<double, 16> tf{CleanZero(r[0]), CleanZero(r[1]), CleanZero(r[2]), t[0], CleanZero(r[3]), CleanZero(r[4]), CleanZero(r[5]), t[1], CleanZero(r[6]), CleanZero(r[7]), CleanZero(r[8]), t[2], 0.0, 0.0, 0.0, 1.0};
    if (!Fin3(t) || !ExtractZyxRpyAndVerify(r, 1.0e-12, rpy, frob) || !adapters::VerifyRigidTransformAndInverse(tf, inv, id_err)) return CalibrationStatus::INVALID_TRANSFORM;
    std::vector<double> errs(n, 0.0); double sum_sq = 0.0, max_err = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const auto rq = Mul3Vec(r, cad_points_wp_mm[i]);
        const double e = Norm3({rq[0] + t[0] - tcp_points_base_mm[i][0], rq[1] + t[1] - tcp_points_base_mm[i][1], rq[2] + t[2] - tcp_points_base_mm[i][2]});
        errs[i] = e; sum_sq += e * e; max_err = std::max(max_err, e);
    }
    const double rms = std::sqrt(sum_sq * inv_n);
    if (!Fin(rms) || !Fin(max_err) || max_err > policy.max_error_mm) return CalibrationStatus::HIGH_RESIDUAL;
    out = {{frame_id, "base", "4-point+ indirect Kabsch calibrated frame", tf}, t, rpy, std::move(errs), rms, max_err, min_dist, min_ang, cond};
    return CalibrationStatus::OK;
}

CalibrationStatus SolveHandEyeAxXb(
    const std::string& sensor_id, const std::vector<std::array<double, 16>>& t_base_flange_seq,
    const std::vector<std::array<double, 16>>& t_sensor_target_seq, PersistedSensorCalib& out, const HandEyePolicy& policy) noexcept {
    try {
        if (!IsSafeCatalogId(sensor_id) || (!out.mount_frame.empty() && out.mount_frame != "flange") ||
            t_base_flange_seq.size() != t_sensor_target_seq.size() || t_base_flange_seq.size() > 256u ||
            !Fin(policy.max_rms_mm) || policy.max_rms_mm <= 0.0 || policy.max_rms_mm > 50.0 || !Fin(policy.max_rot_residual_deg) ||
            policy.max_rot_residual_deg <= 0.0 || policy.max_rot_residual_deg > 30.0 || !Fin(policy.max_condition_number) ||
            policy.max_condition_number < 1.0 || policy.max_condition_number > 1000.0)
            return CalibrationStatus::INVALID_ARGUMENT;
        const std::size_t n = t_base_flange_seq.size();
        if (n < 4u) return CalibrationStatus::INSUFFICIENT_POINTS;
        std::array<double, 16> inv{}; double id_err = 1.0;
        for (std::size_t k = 0; k < n; ++k)
            if (!adapters::VerifyRigidTransformAndInverse(t_base_flange_seq[k], inv, id_err) || !adapters::VerifyRigidTransformAndInverse(t_sensor_target_seq[k], inv, id_err) ||
                !Fin3({t_base_flange_seq[k][3], t_base_flange_seq[k][7], t_base_flange_seq[k][11]}) || !Fin3({t_sensor_target_seq[k][3], t_sensor_target_seq[k][7], t_sensor_target_seq[k][11]}))
                return CalibrationStatus::INVALID_TRANSFORM;
        std::array<double, 9> c_beta{}, k_ab{}, ub{}, vb{}, rx{}, ry{}, r_mean{}, g_mat{}, ug{}, vg{};
        std::array<double, 3> sb{}, sg{}, w_mean{}, g_rhs{}, tx{}; std::size_t rot_pairs = 0;
        for (std::size_t i = 0; i < n; ++i) {
            const auto bf_i_inv = InvSe3(t_base_flange_seq[i]);
            for (std::size_t j = i + 1; j < n; ++j) {
                const auto a_ij = MulSe3(bf_i_inv, t_base_flange_seq[j]), b_ij = MulSe3(t_sensor_target_seq[i], InvSe3(t_sensor_target_seq[j]));
                std::array<double, 3> alpha{}, beta{}; double tha = 0.0, thb = 0.0;
                if (!LogSo3(a_ij, alpha, tha) || !LogSo3(b_ij, beta, thb) || tha < 0.035 || thb < 0.035 || tha > 2.95 || thb > 2.95) continue;
                ++rot_pairs;
                for (std::size_t r = 0; r < 3u; ++r) for (std::size_t c = 0; c < 3u; ++c) { c_beta[3 * r + c] += beta[r] * beta[c]; k_ab[3 * r + c] += alpha[r] * beta[c]; }
            }
        }
        if (rot_pairs < 2u || !Svd3x3(c_beta, ub, sb, vb) || sb[1] <= 1.0e-3) return CalibrationStatus::DEGENERATE_POSES;
        const double rot_cond = std::sqrt(sb[0] / sb[1]);
        if (!Fin(rot_cond) || rot_cond > policy.max_condition_number || !ProjectSo3(k_ab, rx)) return CalibrationStatus::DEGENERATE_POSES;
        for (int it = 0; it < 2; ++it) {
            std::array<double, 9> my{}, mx{};
            for (std::size_t k = 0; k < n; ++k) { const auto yk = Mul3(Mul3(RotOf4(t_base_flange_seq[k]), rx), RotOf4(t_sensor_target_seq[k])); for (std::size_t i = 0; i < 9u; ++i) my[i] += yk[i]; }
            if (!ProjectSo3(my, ry)) break;
            for (std::size_t k = 0; k < n; ++k) { const auto xk = Mul3(Mul3(Transpose3(RotOf4(t_base_flange_seq[k])), ry), Transpose3(RotOf4(t_sensor_target_seq[k]))); for (std::size_t i = 0; i < 9u; ++i) mx[i] += xk[i]; }
            if (!ProjectSo3(mx, rx)) break;
        }
        const double inv_n = 1.0 / static_cast<double>(n);
        std::vector<std::array<double, 3>> w_vec(n);
        for (std::size_t k = 0; k < n; ++k) {
            const auto r_bf = RotOf4(t_base_flange_seq[k]);
            const auto rbf_rx_tst = Mul3Vec(r_bf, Mul3Vec(rx, {t_sensor_target_seq[k][3], t_sensor_target_seq[k][7], t_sensor_target_seq[k][11]}));
            w_vec[k] = {rbf_rx_tst[0] + t_base_flange_seq[k][3], rbf_rx_tst[1] + t_base_flange_seq[k][7], rbf_rx_tst[2] + t_base_flange_seq[k][11]};
            for (std::size_t i = 0; i < 9u; ++i) r_mean[i] += r_bf[i] * inv_n;
            for (std::size_t d = 0; d < 3u; ++d) w_mean[d] += w_vec[k][d] * inv_n;
        }
        for (std::size_t k = 0; k < n; ++k) {
            const auto r_bf = RotOf4(t_base_flange_seq[k]);
            std::array<double, 9> dr{}; for (std::size_t i = 0; i < 9u; ++i) dr[i] = r_bf[i] - r_mean[i];
            const std::array<double, 3> dw{w_vec[k][0] - w_mean[0], w_vec[k][1] - w_mean[1], w_vec[k][2] - w_mean[2]};
            for (std::size_t r = 0; r < 3u; ++r) {
                for (std::size_t d = 0; d < 3u; ++d) g_rhs[r] -= dr[3 * d + r] * dw[d];
                for (std::size_t c = 0; c < 3u; ++c) for (std::size_t d = 0; d < 3u; ++d) g_mat[3 * r + c] += dr[3 * d + r] * dr[3 * d + c];
            }
        }
        if (!Svd3x3(g_mat, ug, sg, vg) || sg[2] <= 1.0e-4) return CalibrationStatus::DEGENERATE_POSES;
        const double cond = std::max(rot_cond, std::sqrt(sg[0] / sg[2]));
        if (!Fin(cond) || cond > policy.max_condition_number) return CalibrationStatus::DEGENERATE_POSES;
        for (std::size_t k = 0; k < 3u; ++k) { const double uk_g = (ug[k] * g_rhs[0] + ug[3 + k] * g_rhs[1] + ug[6 + k] * g_rhs[2]) / sg[k]; for (std::size_t r = 0; r < 3u; ++r) tx[r] += vg[3 * r + k] * uk_g; }
        const std::array<double, 16> x_tf{CleanZero(rx[0]), CleanZero(rx[1]), CleanZero(rx[2]), CleanZero(tx[0]), CleanZero(rx[3]), CleanZero(rx[4]), CleanZero(rx[5]), CleanZero(tx[1]), CleanZero(rx[6]), CleanZero(rx[7]), CleanZero(rx[8]), CleanZero(tx[2]), 0.0, 0.0, 0.0, 1.0};
        if (!Fin3(tx, 5000.0) || !adapters::VerifyRigidTransformAndInverse(x_tf, inv, id_err)) return CalibrationStatus::INVALID_TRANSFORM;
        std::vector<std::array<double, 16>> bt(n); std::array<double, 3> p_mean{};
        for (std::size_t k = 0; k < n; ++k) { bt[k] = MulSe3(MulSe3(t_base_flange_seq[k], x_tf), t_sensor_target_seq[k]); p_mean[0] += bt[k][3] * inv_n; p_mean[1] += bt[k][7] * inv_n; p_mean[2] += bt[k][11] * inv_n; }
        double sum_sq = 0.0, max_err = 0.0, max_rot_deg = 0.0; const auto bt0_inv = InvSe3(bt[0]);
        for (std::size_t k = 0; k < n; ++k) {
            const double e = Norm3({bt[k][3] - p_mean[0], bt[k][7] - p_mean[1], bt[k][11] - p_mean[2]}); sum_sq += e * e; max_err = std::max(max_err, e);
            const auto rel = MulSe3(bt0_inv, bt[k]); max_rot_deg = std::max(max_rot_deg, std::acos(std::clamp(0.5 * (rel[0] + rel[5] + rel[10] - 1.0), -1.0, 1.0)) * kRadToDeg);
        }
        const double rms = std::sqrt(sum_sq * inv_n);
        if (!Fin(rms) || rms > policy.max_rms_mm || max_err > 2.5 * policy.max_rms_mm || max_rot_deg > policy.max_rot_residual_deg) return CalibrationStatus::HIGH_RESIDUAL;
        out = {sensor_id, "flange", x_tf, rms, max_err, max_rot_deg, cond, n, true};
        return CalibrationStatus::OK;
    } catch (...) { return CalibrationStatus::INVALID_ARGUMENT; }
}

CalibrationStatus SolveHandEyeAxXbFromJoints(
    const robotcore::config::RobotPackage& pkg, const std::string& sensor_id,
    const std::vector<std::array<double, 6>>& joint_samples_rad,
    const std::vector<std::array<double, 16>>& t_sensor_target_seq, PersistedSensorCalib& out, const HandEyePolicy& policy) noexcept {
    try {
        if (!IsSafeCatalogId(sensor_id) || joint_samples_rad.size() != t_sensor_target_seq.size() || joint_samples_rad.size() > 256u) return CalibrationStatus::INVALID_ARGUMENT;
        if (joint_samples_rad.size() < 4u) return CalibrationStatus::INSUFFICIENT_POINTS;
        std::vector<std::array<double, 16>> bfs(joint_samples_rad.size());
        for (std::size_t k = 0; k < joint_samples_rad.size(); ++k) {
            for (double q : joint_samples_rad[k]) if (!Fin(q) || std::fabs(q) > 100.0) return CalibrationStatus::INVALID_ARGUMENT;
            if (!ComputePackageFk6(pkg, joint_samples_rad[k], {0, 0, 0}, {0, 0, 0}, bfs[k])) return CalibrationStatus::FK_FAILED;
        }
        return SolveHandEyeAxXb(sensor_id, bfs, t_sensor_target_seq, out, policy);
    } catch (...) { return CalibrationStatus::INVALID_ARGUMENT; }
}

SensorCalibRegistry::SensorCalibRegistry(std::filesystem::path d) : dir_(std::move(d)) {}
void SensorCalibRegistry::ConfigurePath(std::filesystem::path d) { dir_ = std::move(d); revision_ = 0; }

CalibrationStatus SensorCalibRegistry::LoadLatest(PersistedSensorCalib& out) {
    if (dir_.empty()) return CalibrationStatus::INVALID_ARGUMENT;
    std::error_code ec;
    if (!std::filesystem::exists(dir_, ec)) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::NOT_FOUND;
    if (!std::filesystem::is_directory(dir_, ec) || ec) return CalibrationStatus::IO_ERROR;
    uint64_t max_r = 0; std::filesystem::path max_p; std::vector<uint64_t> seen;
    for (std::filesystem::directory_iterator it(dir_, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || ec) continue;
        const std::string fn = PathU8(it->path().filename());
        if (fn.size() >= 4u && fn.compare(fn.size() - 4u, 4u, ".tmp") == 0) continue;
        uint64_t rv = 0;
        if (!ParseSensorRev(fn, rv) || std::find(seen.begin(), seen.end(), rv) != seen.end()) return CalibrationStatus::PARSE_ERROR;
        seen.push_back(rv); if (rv > max_r) { max_r = rv; max_p = it->path(); }
    }
    if (ec || max_r == 0ULL) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::NOT_FOUND;
    const auto sz = std::filesystem::file_size(max_p, ec);
    if (ec || sz == 0u || sz > kMaxSensorRegBytes) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::PARSE_ERROR;
    std::ifstream in(max_p, std::ios::binary);
    if (!in.is_open()) return CalibrationStatus::IO_ERROR;
    try {
        const auto j = nlohmann::json::parse(in, nullptr, false);
        if (in.bad()) return CalibrationStatus::IO_ERROR;
        if (j.is_discarded() || !j.is_object() || !j.contains("schema_version") || !j["schema_version"].is_string()) return CalibrationStatus::PARSE_ERROR;
        const std::string sv = j["schema_version"].get<std::string>();
        if (sv != "sensor-calib/0.1") return (sv.compare(0, 13, "sensor-calib/") == 0) ? CalibrationStatus::UNSUPPORTED_VERSION : CalibrationStatus::PARSE_ERROR;
        if (!j.contains("revision") || !j["revision"].is_number_unsigned() || j["revision"].get<uint64_t>() != max_r ||
            !j.contains("units") || !j["units"].is_object() || j["units"].value("length", "") != "mm" || j["units"].value("angle", "") != "rad" ||
            !j.contains("sensor_id") || !j["sensor_id"].is_string() || !j.contains("mount_frame") || !j["mount_frame"].is_string() ||
            !j.contains("T_flange_sensor") || !j["T_flange_sensor"].is_array() || j["T_flange_sensor"].size() != 16u ||
            !j.contains("rms_residual_mm") || !j["rms_residual_mm"].is_number() || !j.contains("max_residual_mm") || !j["max_residual_mm"].is_number() ||
            !j.contains("max_rot_residual_deg") || !j["max_rot_residual_deg"].is_number() || !j.contains("condition_number") || !j["condition_number"].is_number() ||
            !j.contains("sample_count") || !j["sample_count"].is_number_unsigned() || !j.contains("calibrated") || !j["calibrated"].is_boolean())
            return CalibrationStatus::PARSE_ERROR;
        PersistedSensorCalib c{j["sensor_id"].get<std::string>(), j["mount_frame"].get<std::string>(), {}, j["rms_residual_mm"].get<double>(),
                               j["max_residual_mm"].get<double>(), j["max_rot_residual_deg"].get<double>(), j["condition_number"].get<double>(),
                               j["sample_count"].get<std::size_t>(), j["calibrated"].get<bool>()};
        if (!IsSafeCatalogId(c.sensor_id) || !IsValidSensorMountFrame(c.mount_frame)) return CalibrationStatus::PARSE_ERROR;
        for (std::size_t i = 0; i < 16u; ++i) { if (!j["T_flange_sensor"][i].is_number()) return CalibrationStatus::PARSE_ERROR; c.T_flange_sensor[i] = CleanZero(j["T_flange_sensor"][i].get<double>()); }
        std::array<double, 16> inv{}; double err = 1.0;
        if (!Fin(c.rms_residual_mm) || c.rms_residual_mm < 0.0 || !Fin(c.max_residual_mm) || c.max_residual_mm < 0.0 ||
            !Fin(c.max_rot_residual_deg) || c.max_rot_residual_deg < 0.0 || !Fin(c.condition_number) || c.condition_number < 0.0 ||
            !Fin3({c.T_flange_sensor[3], c.T_flange_sensor[7], c.T_flange_sensor[11]}, 5000.0) || !adapters::VerifyRigidTransformAndInverse(c.T_flange_sensor, inv, err))
            return CalibrationStatus::INVALID_TRANSFORM;
        revision_ = max_r; out = std::move(c); return CalibrationStatus::OK;
    } catch (...) { return CalibrationStatus::PARSE_ERROR; }
}

CalibrationStatus SensorCalibRegistry::Save(const PersistedSensorCalib& e) {
    std::array<double, 16> inv{}; double err = 1.0;
    if (dir_.empty() || !IsSafeCatalogId(e.sensor_id) || !IsValidSensorMountFrame(e.mount_frame) || !Fin(e.rms_residual_mm) || e.rms_residual_mm < 0.0 ||
        !Fin(e.max_residual_mm) || e.max_residual_mm < 0.0 || !Fin(e.max_rot_residual_deg) || e.max_rot_residual_deg < 0.0 ||
        !Fin(e.condition_number) || e.condition_number < 0.0 || !Fin3({e.T_flange_sensor[3], e.T_flange_sensor[7], e.T_flange_sensor[11]}, 5000.0))
        return CalibrationStatus::INVALID_ARGUMENT;
    if (!adapters::VerifyRigidTransformAndInverse(e.T_flange_sensor, inv, err)) return CalibrationStatus::INVALID_TRANSFORM;
    PersistedSensorCalib cur{};
    if (const auto ls = LoadLatest(cur); ls != CalibrationStatus::OK && ls != CalibrationStatus::NOT_FOUND) return ls;
    std::error_code ec; std::filesystem::create_directories(dir_, ec);
    if (ec || !std::filesystem::is_directory(dir_, ec)) return CalibrationStatus::IO_ERROR;
    uint64_t rev = revision_ + 1ULL; std::filesystem::path fp, tp;
    for (unsigned s = 0; s <= 1024u; ++s, ++rev) {
        if (rev == 0ULL || rev > kMaxSensorRev) return CalibrationStatus::IO_ERROR;
        char buf[64]{}; std::snprintf(buf, sizeof(buf), "sensor_calib_rev_%06llu.json", static_cast<unsigned long long>(rev));
        fp = dir_ / buf; tp = fp; tp += ".tmp";
        const bool fe = std::filesystem::exists(fp, ec); if (ec) return CalibrationStatus::IO_ERROR;
        const bool te = std::filesystem::exists(tp, ec); if (ec) return CalibrationStatus::IO_ERROR;
        if (!fe && !te) break;
        if (s == 1024u) return CalibrationStatus::IO_ERROR;
    }
    const std::string body = nlohmann::json{
        {"schema_version", "sensor-calib/0.1"}, {"revision", rev}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
        {"sensor_id", e.sensor_id}, {"mount_frame", e.mount_frame}, {"T_flange_sensor", e.T_flange_sensor},
        {"rms_residual_mm", e.rms_residual_mm}, {"max_residual_mm", e.max_residual_mm}, {"max_rot_residual_deg", e.max_rot_residual_deg},
        {"condition_number", e.condition_number}, {"sample_count", e.sample_count}, {"calibrated", e.calibrated}}.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    { std::ofstream out_f(tp, std::ios::binary | std::ios::trunc); if (!out_f.is_open()) return CalibrationStatus::IO_ERROR; out_f << body << '\n'; out_f.flush(); if (!out_f.good()) return CalibrationStatus::IO_ERROR; }
    std::filesystem::rename(tp, fp, ec);
    return ec ? CalibrationStatus::IO_ERROR : (revision_ = rev, CalibrationStatus::OK);
}
}  // namespace robotcontroller::planning
