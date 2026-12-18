#include "robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
namespace robotcontroller::planning { namespace { constexpr double kPi = 3.14159265358979323846, kRadToDeg = 180.0 / kPi;
constexpr std::uintmax_t kMaxZoneRegBytes = 262144u; constexpr uint64_t kMaxZoneRev = 999999999999ULL;
constexpr std::array<double, 16> kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
double CleanZ(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const std::array<double, 3>& a, double cap = 1.0e6) noexcept { return Fin(a[0]) && Fin(a[1]) && Fin(a[2]) && std::hypot(a[0], std::hypot(a[1], a[2])) <= cap; }
bool InLim(const robotcore::safety::SafetyConfig& sc, std::size_t j, double q) noexcept { return sc.kinematics_configured && Fin(q) && Fin(sc.q_min[j]) && Fin(sc.q_max[j]) && sc.q_min[j] < sc.q_max[j] && q >= sc.q_min[j] && q <= sc.q_max[j]; }
std::string PathU8(const std::filesystem::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
std::array<double, 3> Cross3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double Dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double Norm3(const std::array<double, 3>& a) noexcept { return std::hypot(a[0], std::hypot(a[1], a[2])); }
double Det3(const std::array<double, 9>& r) noexcept { return r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]); }
std::array<double, 9> Mul3(const std::array<double, 9>& a, const std::array<double, 9>& b) noexcept { std::array<double, 9> c{};
    for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) for (int k = 0; k < 3; ++k) c[static_cast<std::size_t>(3 * r + col)] += a[static_cast<std::size_t>(3 * r + k)] * b[static_cast<std::size_t>(3 * k + col)];
    return c; }
std::array<double, 9> Trans3(const std::array<double, 9>& a) noexcept { return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]}; }
std::array<double, 9> RotOf4(const std::array<double, 16>& t) noexcept { return {t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]}; }
std::array<double, 3> Mul3V(const std::array<double, 9>& r, const std::array<double, 3>& v) noexcept { return {r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2], r[6] * v[0] + r[7] * v[1] + r[8] * v[2]}; }
std::array<double, 16> InvSe3(const std::array<double, 16>& t) noexcept { return {t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]), t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]), t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0, 0, 0, 1}; }
std::array<double, 9> RpyZyxMat3(const std::array<double, 3>& rpy) noexcept {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr}; }
bool ExtractZyxRpy(const std::array<double, 9>& r, std::array<double, 3>& out_rpy) noexcept { for (double v : r) if (!Fin(v)) return false;
    if (std::fabs(Det3(r) - 1.0) > 1.0e-8) return false; const double cp = std::hypot(r[0], r[3]), pitch = std::atan2(-r[6], cp);
    const double yaw = (cp > 1.0e-15) ? std::atan2(r[3], r[0]) : 0.0, cy = std::cos(yaw), sy = std::sin(yaw);
    const double roll = std::atan2(sy * r[2] - cy * r[5], cy * r[4] - sy * r[1]); const std::array<double, 3> rpy{CleanZ(roll), CleanZ(pitch), CleanZ(yaw)};
    const auto reb = RpyZyxMat3(rpy); double sq = 0.0; for (std::size_t i = 0; i < 9u; ++i) { const double d = reb[i] - r[i]; sq += d * d; }
    return std::sqrt(sq) <= 1.0e-11 && (out_rpy = rpy, true); }
bool Svd3(std::array<double, 9> b, std::array<double, 9>& u, std::array<double, 3>& s, std::array<double, 9>& v) noexcept {
    double scale = 0.0; for (double x : b) { if (!Fin(x)) return false; scale = std::max(scale, std::fabs(x)); }
    const double tol = 1.0e-14 * std::max(1.0, scale); u = {1, 0, 0, 0, 1, 0, 0, 0, 1}; v = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    for (int sw = 0; sw < 20; ++sw) { double max_off = 0.0; for (int p = 0; p < 2; ++p) for (int q = p + 1; q < 3; ++q) {
            const double bpp = b[static_cast<std::size_t>(4 * p)], bpq = b[static_cast<std::size_t>(3 * p + q)], bqp = b[static_cast<std::size_t>(3 * q + p)], bqq = b[static_cast<std::size_t>(4 * q)];
            max_off = std::max(max_off, std::fabs(bpq) + std::fabs(bqp)); if (std::hypot(bqp - bpq, bpp + bqq) > 0.0) {
                const double th1 = std::atan2(bqp - bpq, bpp + bqq), c1 = std::cos(th1), s1 = std::sin(th1);
                for (int col = 0; col < 3; ++col) { const double rp = b[static_cast<std::size_t>(3 * p + col)], rq = b[static_cast<std::size_t>(3 * q + col)]; b[static_cast<std::size_t>(3 * p + col)] = c1 * rp + s1 * rq; b[static_cast<std::size_t>(3 * q + col)] = -s1 * rp + c1 * rq; }
                for (int row = 0; row < 3; ++row) { const double up = u[static_cast<std::size_t>(3 * row + p)], uq = u[static_cast<std::size_t>(3 * row + q)]; u[static_cast<std::size_t>(3 * row + p)] = c1 * up + s1 * uq; u[static_cast<std::size_t>(3 * row + q)] = -s1 * up + c1 * uq; } }
            const double spq = 0.5 * (b[static_cast<std::size_t>(3 * p + q)] + b[static_cast<std::size_t>(3 * q + p)]); if (std::fabs(spq) <= tol) continue;
            const double phi = 0.5 * std::atan2(2.0 * spq, b[static_cast<std::size_t>(4 * p)] - b[static_cast<std::size_t>(4 * q)]), c = std::cos(phi), sn = std::sin(phi);
            for (int col = 0; col < 3; ++col) { const double rp = b[static_cast<std::size_t>(3 * p + col)], rq = b[static_cast<std::size_t>(3 * q + col)]; b[static_cast<std::size_t>(3 * p + col)] = c * rp + sn * rq; b[static_cast<std::size_t>(3 * q + col)] = -sn * rp + c * rq; }
            for (int row = 0; row < 3; ++row) {
                const double cpv = b[static_cast<std::size_t>(3 * row + p)], cqv = b[static_cast<std::size_t>(3 * row + q)]; b[static_cast<std::size_t>(3 * row + p)] = c * cpv + sn * cqv; b[static_cast<std::size_t>(3 * row + q)] = -sn * cpv + c * cqv;
                const double up = u[static_cast<std::size_t>(3 * row + p)], uq = u[static_cast<std::size_t>(3 * row + q)]; u[static_cast<std::size_t>(3 * row + p)] = c * up + sn * uq; u[static_cast<std::size_t>(3 * row + q)] = -sn * up + c * uq;
                const double vp = v[static_cast<std::size_t>(3 * row + p)], vq = v[static_cast<std::size_t>(3 * row + q)]; v[static_cast<std::size_t>(3 * row + p)] = c * vp + sn * vq; v[static_cast<std::size_t>(3 * row + q)] = -sn * vp + c * vq;
            } } if (max_off <= tol) break; }
    const double rem = std::max({std::fabs(b[1]) + std::fabs(b[3]), std::fabs(b[2]) + std::fabs(b[6]), std::fabs(b[5]) + std::fabs(b[7])});
    if (!Fin(rem) || rem > 1.0e-9 * std::max(1.0, scale)) return false;
    s = {b[0], b[4], b[8]};
    for (int k = 0; k < 3; ++k) { if (!Fin(s[static_cast<std::size_t>(k)])) return false; if (s[static_cast<std::size_t>(k)] < 0.0) { s[static_cast<std::size_t>(k)] = -s[static_cast<std::size_t>(k)]; for (int r = 0; r < 3; ++r) u[static_cast<std::size_t>(3 * r + k)] = -u[static_cast<std::size_t>(3 * r + k)]; } }
    for (int i = 0; i < 2; ++i) for (int j = i + 1; j < 3; ++j) if (s[static_cast<std::size_t>(j)] > s[static_cast<std::size_t>(i)]) {
        std::swap(s[static_cast<std::size_t>(i)], s[static_cast<std::size_t>(j)]);
        for (int r = 0; r < 3; ++r) { std::swap(u[static_cast<std::size_t>(3 * r + i)], u[static_cast<std::size_t>(3 * r + j)]); std::swap(v[static_cast<std::size_t>(3 * r + i)], v[static_cast<std::size_t>(3 * r + j)]); }
    } return true; }
std::array<double, 9> InvSymSvd3(const std::array<double, 9>& u, const std::array<double, 3>& s, const std::array<double, 9>& v) noexcept { std::array<double, 9> inv{}; for (std::size_t r = 0; r < 3u; ++r) for (std::size_t c = 0; c < 3u; ++c) for (std::size_t j = 0; j < 3u; ++j) inv[3 * r + c] += v[3 * r + j] * (u[3 * c + j] / s[j]); return inv; }
bool ProjectSo3(const std::array<double, 9>& m, std::array<double, 9>& out_r) noexcept { std::array<double, 9> u{}, v{}; std::array<double, 3> s{};
    if (!Svd3(m, u, s, v)) return false; const double sgn = (Det3(Mul3(u, Trans3(v))) < 0.0) ? -1.0 : 1.0;
    const auto cand = Mul3({u[0], u[1], sgn * u[2], u[3], u[4], sgn * u[5], u[6], u[7], sgn * u[8]}, Trans3(v));
    return std::fabs(Det3(cand) - 1.0) <= 1.0e-8 && (out_r = cand, true); }
std::array<double, 9> ExpSo3(const std::array<double, 3>& w) noexcept { const double th = Norm3(w);
    if (th < 1.0e-12) return {1, -w[2], w[1], w[2], 1, -w[0], -w[1], w[0], 1}; const double a = std::sin(th) / th, b = (1.0 - std::cos(th)) / (th * th);
    const double wx = w[0], wy = w[1], wz = w[2]; return {1.0 - b * (wy * wy + wz * wz), -a * wz + b * wx * wy, a * wy + b * wx * wz,
            a * wz + b * wx * wy, 1.0 - b * (wx * wx + wz * wz), -a * wx + b * wy * wz, -a * wy + b * wx * wz, a * wx + b * wy * wz, 1.0 - b * (wx * wx + wy * wy)}; }
bool Solve9x9Spd(std::array<double, 81> a, std::array<double, 9> b, std::array<double, 9>& x) noexcept { double l[81]{}; for (int i = 0; i < 9; ++i) {
        for (int j = 0; j <= i; ++j) { double sm = a[static_cast<std::size_t>(9 * i + j)]; for (int k = 0; k < j; ++k) sm -= l[9 * i + k] * l[9 * j + k];
            if (i == j) { if (!Fin(sm) || sm <= 1.0e-15) return false; l[9 * i + i] = std::sqrt(sm); } else l[9 * i + j] = sm / l[9 * j + j]; } }
    double y[9]{};
    for (int i = 0; i < 9; ++i) { double sm = b[static_cast<std::size_t>(i)]; for (int k = 0; k < i; ++k) sm -= l[9 * i + k] * y[k]; y[i] = sm / l[9 * i + i]; }
    for (int i = 8; i >= 0; --i) { double sm = y[i]; for (int k = i + 1; k < 9; ++k) sm -= l[9 * k + i] * x[static_cast<std::size_t>(k)]; x[static_cast<std::size_t>(i)] = sm / l[9 * i + i]; if (!Fin(x[static_cast<std::size_t>(i)])) return false; }
    return true; }
double BestTriMinAngleDeg(const std::vector<ExternalRoot4PinSample>& pts) noexcept { const std::size_t n = pts.size(), m = std::min<std::size_t>(n, 12u);
    auto at = [&](std::size_t t) -> const std::array<double, 3>& { return pts[(n <= 12u) ? t : ((t * (n - 1u)) / 11u)].tcp_base_mm; };
    auto vtx = [](const std::array<double, 3>& u, const std::array<double, 3>& w) noexcept { const double nu = Norm3(u), nw = Norm3(w); return (nu < 1.0e-12 || nw < 1.0e-12) ? 0.0 : std::atan2(Norm3(Cross3(u, w)), Dot3(u, w)) * kRadToDeg; };
    double best = 0.0; for (std::size_t i = 0; i < m; ++i) for (std::size_t j = i + 1; j < m; ++j) for (std::size_t k = j + 1; k < m; ++k) {
        const auto& pi = at(i); const auto& pj = at(j); const auto& pk = at(k);
        const std::array<double, 3> ab{pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2]}, ac{pk[0] - pi[0], pk[1] - pi[1], pk[2] - pi[2]}, bc{pk[0] - pj[0], pk[1] - pj[1], pk[2] - pj[2]};
        best = std::max(best, std::min({vtx(ab, ac), vtx({-ab[0], -ab[1], -ab[2]}, bc), vtx({-ac[0], -ac[1], -ac[2]}, {-bc[0], -bc[1], -bc[2]})})); } return best; }
bool HasFourSeparatedPoints(const std::vector<ExternalRoot4PinSample>& pts, double min_d) noexcept {
    for (std::size_t i0 = 0; i0 < pts.size(); ++i0) { std::array<std::array<double, 3>, 4> ch{}; ch[0] = pts[i0].tcp_base_mm; std::size_t cnt = 1u;
        for (const auto& s : pts) { const auto& p = s.tcp_base_mm; bool far = true; for (std::size_t c = 0; c < cnt; ++c) if (Norm3({p[0] - ch[c][0], p[1] - ch[c][1], p[2] - ch[c][2]}) < min_d) { far = false; break; } if (far && (++cnt, ch[cnt - 1u] = p, cnt >= 4u)) return true; }
    } return false; }
const std::array<std::array<double, 9>, 24>& OctSeeds() noexcept { static const auto kS = []() { std::array<std::array<double, 9>, 24> out{}; std::size_t cnt = 0;
        for (double ax : {0.0, 0.5 * kPi, kPi, 1.5 * kPi}) for (double ay : {0.0, 0.5 * kPi, kPi, 1.5 * kPi}) for (double az : {0.0, 0.5 * kPi, kPi, 1.5 * kPi}) {
            const auto rs = RpyZyxMat3({ax, ay, az}); bool dup = false; for (std::size_t i = 0; i < cnt; ++i) { double d = 0.0; for (std::size_t k = 0; k < 9u; ++k) d = std::max(d, std::fabs(out[i][k] - rs[k])); if (d < 1e-3) dup = true; } if (!dup && cnt < 24u) out[cnt++] = rs; } return out; }(); return kS; }
bool ParseZoneRev(const std::string& fn, uint64_t& out_rev) noexcept { constexpr std::size_t kPL = 20u, kSL = 5u;
    if (fn.size() <= kPL + kSL || fn.compare(0, kPL, "workspace_zones_rev_") != 0 || fn.compare(fn.size() - kSL, kSL, ".json") != 0) return false;
    const std::size_t digits = fn.size() - kPL - kSL; if (digits == 0u || digits > 12u) return false; uint64_t val = 0;
    for (std::size_t i = 0; i < digits; ++i) { const char c = fn[kPL + i]; if (c < '0' || c > '9') return false; val = val * 10ULL + static_cast<uint64_t>(c - '0'); }
    return val > 0ULL && val <= kMaxZoneRev && (out_rev = val, true); }
bool ParseZoneModeStr(const std::string& s, robotcore::safety::ZoneMode& out) noexcept {
    static const char* const k[] = {"DISABLED", "INSIDE_STOP", "OUTSIDE_STOP", "INSIDE_PERMITTED"};
    for (uint8_t i = 0; i < 4u; ++i) if (s == k[i]) { out = static_cast<robotcore::safety::ZoneMode>(i); return true; } return false; }
const char* ZoneModeJsonStr(robotcore::safety::ZoneMode m) noexcept { switch (m) { case robotcore::safety::ZoneMode::DISABLED: return "DISABLED";
        case robotcore::safety::ZoneMode::INSIDE_STOP: return "INSIDE_STOP"; case robotcore::safety::ZoneMode::OUTSIDE_STOP: return "OUTSIDE_STOP";
        case robotcore::safety::ZoneMode::INSIDE_PERMITTED: return "INSIDE_PERMITTED"; } return "DISABLED"; }
template <std::size_t N> bool JsonArrN(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    if (!j.contains(k) || !j[k].is_array() || j[k].size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!j[k][i].is_number() || !Fin(j[k][i].get<double>())) return false; out[i] = CleanZ(j[k][i].get<double>()); }
    return true; }
}  // namespace
CalibrationStatus SolveExternalRoot4Pin(
    const robotcore::kinematics::PositionerConfigPod& pos_kin_cfg, const std::vector<ExternalRoot4PinSample>& samples,
    ExternalRoot4PinResult& out, const ExternalRoot4PinPolicy& policy) noexcept { try {
        if (samples.size() > 256u || !Fin(policy.min_pairwise_distance_mm) || policy.min_pairwise_distance_mm <= 0.0 || policy.min_pairwise_distance_mm > 5000.0 ||
            !Fin(policy.min_triangle_angle_deg) || policy.min_triangle_angle_deg <= 0.0 || policy.min_triangle_angle_deg > 60.0 ||
            !Fin(policy.max_rms_mm) || policy.max_rms_mm <= 0.0 || policy.max_rms_mm > 50.0 || !Fin(policy.max_error_mm) ||
            policy.max_error_mm < policy.max_rms_mm || policy.max_error_mm > 100.0 || !Fin(policy.max_condition_number) ||
            policy.max_condition_number < 1.0 || policy.max_condition_number > 1000.0 || !Fin(policy.min_pin_faceplate_z_mm) ||
            policy.min_pin_faceplate_z_mm < -500.0 || policy.min_pin_faceplate_z_mm > 500.0) return CalibrationStatus::INVALID_ARGUMENT;
        const std::size_t n = samples.size(); if (n < 4u) return CalibrationStatus::INSUFFICIENT_POINTS; auto zero_cfg = pos_kin_cfg;
        zero_cfg.base_xyz_mm = {0.0, 0.0, 0.0}; zero_cfg.base_rpy_rad = {0.0, 0.0, 0.0}; zero_cfg.workpiece_mount = kId4;
        std::array<std::array<double, 9>, 32> rk_s{}; std::array<std::array<double, 3>, 32> tk_s{}, pb_s{}, xk_s{};
        std::vector<std::array<double, 9>> rk_v(n > 32u ? n : 0u); std::vector<std::array<double, 3>> tk_v(n > 32u ? n : 0u), pb_v(n > 32u ? n : 0u), xk_v(n > 32u ? n : 0u);
        auto* rk = (n <= 32u) ? rk_s.data() : rk_v.data(); auto* tk = (n <= 32u) ? tk_s.data() : tk_v.data();
        auto* pb = (n <= 32u) ? pb_s.data() : pb_v.data(); auto* xk = (n <= 32u) ? xk_s.data() : xk_v.data();
        std::array<double, 9> r_mean{}; std::array<double, 3> t_mean{}, pb_mean{};
        const double inv_n = 1.0 / static_cast<double>(n); for (std::size_t k = 0; k < n; ++k) {
            if (!Fin3(samples[k].tcp_base_mm) || !Fin(samples[k].e1_rad) || !Fin(samples[k].e2_rad)) return CalibrationStatus::INVALID_ARGUMENT;
            robotcore::kinematics::PositionerFkResultPod fk{};
            if (robotcore::kinematics::ComputePositionerFk(zero_cfg, samples[k].e1_rad, samples[k].e2_rad, fk, true) != robotcore::kinematics::PositionerStatus::OK)
                return CalibrationStatus::FK_FAILED; rk[k] = RotOf4(fk.world_to_faceplate);
            tk[k] = {fk.world_to_faceplate[3], fk.world_to_faceplate[7], fk.world_to_faceplate[11]}; pb[k] = samples[k].tcp_base_mm;
            for (std::size_t i = 0; i < 9u; ++i) r_mean[i] += rk[k][i] * inv_n;
            for (std::size_t d = 0; d < 3u; ++d) { t_mean[d] += tk[k][d] * inv_n; pb_mean[d] += pb[k][d] * inv_n; } }
        if (!HasFourSeparatedPoints(samples, policy.min_pairwise_distance_mm) || BestTriMinAngleDeg(samples) < policy.min_triangle_angle_deg)
            return CalibrationStatus::DEGENERATE_POSES; std::array<double, 9> m_rot{}, um{}, vm{}; std::array<double, 3> sm{}; for (std::size_t k = 0; k < n; ++k) {
            std::array<double, 9> dr{}; for (std::size_t i = 0; i < 9u; ++i) dr[i] = rk[k][i] - r_mean[i];
            for (std::size_t r = 0; r < 3u; ++r) for (std::size_t c = 0; c < 3u; ++c) for (std::size_t d = 0; d < 3u; ++d)
                m_rot[3 * r + c] += dr[3 * d + r] * dr[3 * d + c]; }
        if (!Svd3(m_rot, um, sm, vm) || sm[2] <= 1.0e-4) return CalibrationStatus::DEGENERATE_POSES; const double rot_cond = std::sqrt(sm[0] / sm[2]);
        if (!Fin(rot_cond) || rot_cond > policy.max_condition_number) return CalibrationStatus::DEGENERATE_POSES;
        auto eval_ssq = [&](const std::array<double, 9>& r_br, const std::array<double, 3>& t_br, const std::array<double, 3>& p_fp) noexcept -> double {
            double sq = 0.0; for (std::size_t k = 0; k < n; ++k) { const auto rp = Mul3V(rk[k], p_fp);
                const auto pred = Mul3V(r_br, {rp[0] + tk[k][0], rp[1] + tk[k][1], rp[2] + tk[k][2]});
                const double e = Norm3({pred[0] + t_br[0] - pb[k][0], pred[1] + t_br[1] - pb[k][1], pred[2] + t_br[2] - pb[k][2]}); sq += e * e; } return sq; };
        auto recenter_t = [&](const std::array<double, 9>& r_br, const std::array<double, 3>& p_fp) noexcept -> std::array<double, 3> {
            const auto rp_m = Mul3V(r_mean, p_fp); const auto rxm = Mul3V(r_br, {rp_m[0] + t_mean[0], rp_m[1] + t_mean[1], rp_m[2] + t_mean[2]});
            return {pb_mean[0] - rxm[0], pb_mean[1] - rxm[1], pb_mean[2] - rxm[2]}; };
        auto solve_pfp_and_kabsch = [&](std::array<double, 9>& r_br, std::array<double, 3>& t_br, std::array<double, 3>& p_fp, int iters) noexcept -> double {
            for (int it = 0; it < iters; ++it) { const auto rbt = Trans3(r_br); std::array<double, 3> rhs{}, p_sol{}; for (std::size_t k = 0; k < n; ++k) {
                    const auto dpb = Mul3V(rbt, {pb[k][0] - pb_mean[0], pb[k][1] - pb_mean[1], pb[k][2] - pb_mean[2]});
                    const std::array<double, 3> yk{dpb[0] - (tk[k][0] - t_mean[0]), dpb[1] - (tk[k][1] - t_mean[1]), dpb[2] - (tk[k][2] - t_mean[2])};
                    for (std::size_t r = 0; r < 3u; ++r) for (std::size_t d = 0; d < 3u; ++d) rhs[r] += (rk[k][3 * d + r] - r_mean[3 * d + r]) * yk[d]; }
                for (std::size_t j = 0; j < 3u; ++j) { const double uj = (um[j] * rhs[0] + um[3 + j] * rhs[1] + um[6 + j] * rhs[2]) / sm[j];
                    for (std::size_t r = 0; r < 3u; ++r) p_sol[r] += vm[3 * r + j] * uj; }
                p_fp = {p_sol[0], p_sol[1], std::max(policy.min_pin_faceplate_z_mm, p_sol[2])};
                std::array<double, 3> x_mean{}; for (std::size_t k = 0; k < n; ++k) {
                    const auto rp = Mul3V(rk[k], p_fp); xk[k] = {rp[0] + tk[k][0], rp[1] + tk[k][1], rp[2] + tk[k][2]};
                    for (std::size_t d = 0; d < 3u; ++d) x_mean[d] += xk[k][d] * inv_n; }
                std::array<double, 9> h_cov{}, r_next{};
                for (std::size_t k = 0; k < n; ++k) for (std::size_t r = 0; r < 3u; ++r) for (std::size_t c = 0; c < 3u; ++c)
                    h_cov[3 * r + c] += (pb[k][r] - pb_mean[r]) * (xk[k][c] - x_mean[c]);
                if (ProjectSo3(h_cov, r_next)) r_br = r_next;
                t_br = recenter_t(r_br, p_fp); }
            return eval_ssq(r_br, t_br, p_fp); };
        std::array<double, 9> best_r = RpyZyxMat3(Fin3(pos_kin_cfg.base_rpy_rad, 100.0) ? pos_kin_cfg.base_rpy_rad : std::array<double, 3>{0, 0, 0});
        std::array<double, 3> best_t{}, best_p{}; double best_cost = solve_pfp_and_kabsch(best_r, best_t, best_p, 3);
        if (!Fin(best_cost) || best_cost > 1.0e-2 * static_cast<double>(n)) {
            for (const auto& s0 : OctSeeds()) {
                auto r_try = s0; std::array<double, 3> t_try{}, p_try{}; const double c = solve_pfp_and_kabsch(r_try, t_try, p_try, 1);
                if (Fin(c) && c < best_cost) { best_cost = c; best_r = r_try; best_t = t_try; best_p = p_try; } }
            best_cost = solve_pfp_and_kabsch(best_r, best_t, best_p, 4); }
        for (int gn = 0; gn < 6; ++gn) { std::array<double, 81> jtj{}; std::array<double, 9> jte{};
            for (int d = 0; d < 9; ++d) jtj[static_cast<std::size_t>(10 * d)] = 1.0e-9; for (std::size_t k = 0; k < n; ++k) { const auto rp = Mul3V(rk[k], best_p);
                const auto qk = Mul3V(best_r, {rp[0] + tk[k][0], rp[1] + tk[k][1], rp[2] + tk[k][2]});
                const std::array<double, 3> ek{qk[0] + best_t[0] - pb[k][0], qk[1] + best_t[1] - pb[k][1], qk[2] + best_t[2] - pb[k][2]};
                const auto rbrk = Mul3(best_r, rk[k]); const double j_rows[3][9] = {{0.0, qk[2], -qk[1], 1.0, 0.0, 0.0, rbrk[0], rbrk[1], rbrk[2]},
                    {-qk[2], 0.0, qk[0], 0.0, 1.0, 0.0, rbrk[3], rbrk[4], rbrk[5]}, {qk[1], -qk[0], 0.0, 0.0, 0.0, 1.0, rbrk[6], rbrk[7], rbrk[8]}};
                for (int r = 0; r < 3; ++r) for (int i = 0; i < 9; ++i) { jte[static_cast<std::size_t>(i)] -= j_rows[r][i] * ek[static_cast<std::size_t>(r)];
                    for (int j = 0; j < 9; ++j) jtj[static_cast<std::size_t>(9 * i + j)] += j_rows[r][i] * j_rows[r][j]; } }
            std::array<double, 9> dx{}; if (!Solve9x9Spd(jtj, jte, dx)) break;
            bool accepted = false;
            for (double alpha : {1.0, 0.25, 0.0625}) {
                std::array<double, 9> r_c{}; if (!ProjectSo3(Mul3(ExpSo3({alpha * dx[0], alpha * dx[1], alpha * dx[2]}), best_r), r_c)) continue;
                std::array<double, 3> p_c{best_p[0] + alpha * dx[6], best_p[1] + alpha * dx[7], std::max(policy.min_pin_faceplate_z_mm, best_p[2] + alpha * dx[8])};
                const auto t_c = recenter_t(r_c, p_c); const double ssq_c = eval_ssq(r_c, t_c, p_c);
                if (Fin(ssq_c) && ssq_c < best_cost) { best_r = r_c; best_p = p_c; best_t = t_c; best_cost = ssq_c; accepted = true; break; } }
            if (!accepted || (Norm3({dx[0], dx[1], dx[2]}) < 1.0e-13 && Norm3({dx[6], dx[7], dx[8]}) < 1.0e-11)) break; }
        std::array<double, 3> x_mean{}; for (std::size_t k = 0; k < n; ++k) { const auto rp = Mul3V(rk[k], best_p);
            xk[k] = {rp[0] + tk[k][0], rp[1] + tk[k][1], rp[2] + tk[k][2]}; for (std::size_t d = 0; d < 3u; ++d) x_mean[d] += xk[k][d] * inv_n; }
        std::array<double, 9> cx{}, ux{}, vx{}; std::array<double, 3> sx{};
        for (std::size_t k = 0; k < n; ++k) for (std::size_t r = 0; r < 3u; ++r) for (std::size_t c = 0; c < 3u; ++c)
            cx[3 * r + c] += (xk[k][r] - x_mean[r]) * (xk[k][c] - x_mean[c]);
        if (!Svd3(cx, ux, sx, vx) || sx[1] <= 1.0) return CalibrationStatus::DEGENERATE_POSES;
        const double inv_l = 1.0 / std::max(100.0, std::sqrt((sx[0] + sx[1] + sx[2]) * inv_n));
        std::array<double, 9> h_xx{}, h_xp{}, u_xx{}, v_xx{}, u_sp{}, v_sp{}, u_sx{}, v_sx{}; std::array<double, 3> s_xx{}, s_sp{}, s_sx{};
        for (std::size_t k = 0; k < n; ++k) {
            const std::array<double, 3> dk{xk[k][0] - x_mean[0], xk[k][1] - x_mean[1], xk[k][2] - x_mean[2]};
            const std::array<double, 9> ak{0.0, dk[2] * inv_l, -dk[1] * inv_l, -dk[2] * inv_l, 0.0, dk[0] * inv_l, dk[1] * inv_l, -dk[0] * inv_l, 0.0};
            std::array<double, 9> dr{}; for (std::size_t i = 0; i < 9u; ++i) dr[i] = rk[k][i] - r_mean[i];
            const auto akt = Trans3(ak), a2 = Mul3(akt, ak), ab = Mul3(akt, dr);
            for (std::size_t i = 0; i < 9u; ++i) { h_xx[i] += a2[i]; h_xp[i] += ab[i]; } }
        if (!Svd3(h_xx, u_xx, s_xx, v_xx) || s_xx[2] <= 1.0e-4) return CalibrationStatus::DEGENERATE_POSES;
        const auto schur_p_sub = Mul3(Trans3(h_xp), Mul3(InvSymSvd3(u_xx, s_xx, v_xx), h_xp));
        const auto schur_x_sub = Mul3(h_xp, Mul3(InvSymSvd3(um, sm, vm), Trans3(h_xp)));
        std::array<double, 9> s_p_mat{}, s_x_mat{};
        for (std::size_t i = 0; i < 9u; ++i) { s_p_mat[i] = m_rot[i] - schur_p_sub[i]; s_x_mat[i] = h_xx[i] - schur_x_sub[i]; }
        if (!Svd3(s_p_mat, u_sp, s_sp, v_sp) || !Svd3(s_x_mat, u_sx, s_sx, v_sx) || s_sp[2] <= 1.0e-3 || s_sx[2] <= 1.0e-3) return CalibrationStatus::DEGENERATE_POSES;
        const double coupled_cond = std::sqrt((s_xx[0] + sm[0]) / std::min(s_sp[2], s_sx[2]));
        const double cond = std::max({rot_cond, std::sqrt(sx[0] / sx[1]), coupled_cond});
        if (!Fin(cond) || cond > policy.max_condition_number) return CalibrationStatus::DEGENERATE_POSES;
        std::array<double, 3> rpy{}; std::array<double, 16> inv{}; double id_err = 1.0;
        const std::array<double, 3> t_clean{CleanZ(best_t[0]), CleanZ(best_t[1]), CleanZ(best_t[2])}, p_clean{CleanZ(best_p[0]), CleanZ(best_p[1]), CleanZ(best_p[2])};
        const std::array<double, 16> tf{CleanZ(best_r[0]), CleanZ(best_r[1]), CleanZ(best_r[2]), t_clean[0], CleanZ(best_r[3]), CleanZ(best_r[4]), CleanZ(best_r[5]), t_clean[1], CleanZ(best_r[6]), CleanZ(best_r[7]), CleanZ(best_r[8]), t_clean[2], 0, 0, 0, 1};
        if (!Fin3(t_clean, 10000.0) || !Fin3(p_clean, 5000.0) || !ExtractZyxRpy(best_r, rpy) || !adapters::VerifyRigidTransformAndInverse(tf, inv, id_err))
            return CalibrationStatus::INVALID_TRANSFORM;
        double sum_sq = 0.0, max_err = 0.0; for (std::size_t k = 0; k < n; ++k) { const auto pred = Mul3V(best_r, xk[k]);
            const double e = Norm3({pred[0] + t_clean[0] - pb[k][0], pred[1] + t_clean[1] - pb[k][1], pred[2] + t_clean[2] - pb[k][2]});
            sum_sq += e * e; max_err = std::max(max_err, e); }
        const double rms = std::sqrt(sum_sq * inv_n); if (!Fin(rms) || !Fin(max_err) || rms > policy.max_rms_mm || max_err > policy.max_error_mm)
            return CalibrationStatus::HIGH_RESIDUAL; out = {t_clean, rpy, p_clean, tf, rms, max_err, cond, n}; return CalibrationStatus::OK;
    } catch (...) { return CalibrationStatus::INVALID_ARGUMENT; } }
CalibrationStatus SolveExternalRoot4PinFromJoints(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool, const robotcore::kinematics::PositionerConfigPod& pos_kin_cfg,
    const std::vector<std::array<double, 8>>& joint8_samples_rad, ExternalRoot4PinResult& out, const ExternalRoot4PinPolicy& policy) noexcept { try {
        if (pkg.kinematics.num_joints != 6 || pkg.safety.num_joints < 8 || active_tool.frame_id != "base" || joint8_samples_rad.size() > 256u)
            return CalibrationStatus::INVALID_ARGUMENT;
        if (joint8_samples_rad.size() < 4u) return CalibrationStatus::INSUFFICIENT_POINTS; std::vector<ExternalRoot4PinSample> samples(joint8_samples_rad.size());
        const auto& sc = pkg.safety; for (std::size_t k = 0; k < joint8_samples_rad.size(); ++k) {
            for (std::size_t j = 0; j < 8u; ++j) if (!InLim(sc, j, joint8_samples_rad[k][j])) return CalibrationStatus::INVALID_ARGUMENT;
            const std::array<double, 6> q6{joint8_samples_rad[k][0], joint8_samples_rad[k][1], joint8_samples_rad[k][2],
                                           joint8_samples_rad[k][3], joint8_samples_rad[k][4], joint8_samples_rad[k][5]}; std::array<double, 3> xyz{}, rpy{};
            if (!ComputeAuthoritativeTcpPose(pkg, active_tool, q6, xyz, rpy)) return CalibrationStatus::FK_FAILED;
            samples[k] = {xyz, joint8_samples_rad[k][6], joint8_samples_rad[k][7]}; } return SolveExternalRoot4Pin(pos_kin_cfg, samples, out, policy);
    } catch (...) { return CalibrationStatus::INVALID_ARGUMENT; } }
CalibrationStatus SolveExternalOffset3Pt(
    const std::string& frame_id, const robotcore::kinematics::PositionerConfigPod& calibrated_pos_cfg,
    const std::array<ExternalRoot4PinSample, 3>& points, ExternalOffset3PtResult& out) {
    if (!IsSafeCatalogId(frame_id) || frame_id == "base" || frame_id == "faceplate") return CalibrationStatus::INVALID_ARGUMENT;
    auto cfg = calibrated_pos_cfg; cfg.workpiece_mount = kId4; std::array<std::array<double, 3>, 3> p_fp{}; for (std::size_t k = 0; k < 3u; ++k) {
        if (!Fin3(points[k].tcp_base_mm) || !Fin(points[k].e1_rad) || !Fin(points[k].e2_rad)) return CalibrationStatus::INVALID_ARGUMENT;
        robotcore::kinematics::PositionerFkResultPod fk{};
        if (robotcore::kinematics::ComputePositionerFk(cfg, points[k].e1_rad, points[k].e2_rad, fk, true) != robotcore::kinematics::PositionerStatus::OK)
            return CalibrationStatus::FK_FAILED; const auto inv_fp = InvSe3(fk.world_to_faceplate); const auto& p = points[k].tcp_base_mm;
        p_fp[k] = {inv_fp[0] * p[0] + inv_fp[1] * p[1] + inv_fp[2] * p[2] + inv_fp[3], inv_fp[4] * p[0] + inv_fp[5] * p[1] + inv_fp[6] * p[2] + inv_fp[7],
                   inv_fp[8] * p[0] + inv_fp[9] * p[1] + inv_fp[10] * p[2] + inv_fp[11]}; }
    CalibratedFrameEntry fe{}; if (const auto st = SolveWorkpieceFrame3Point(frame_id, p_fp[0], p_fp[1], p_fp[2], fe); st != CalibrationStatus::OK) return st;
    fe.parent_id = "faceplate"; fe.description = "3-point external workpiece offset frame";
    out = {fe, fe.transform_parent_to_frame, {fe.transform_parent_to_frame[3], fe.transform_parent_to_frame[7], fe.transform_parent_to_frame[11]}};
    return CalibrationStatus::OK; }
CalibrationStatus SolveFixedStationaryTcp(
    const robotcore::config::RobotPackage& pkg, const std::vector<std::array<double, 6>>& joint_samples_rad,
    double max_rms_mm, FixedStationaryTcpResult& out, const std::array<double, 3>* known_tool_xyz_flange_mm) noexcept { try {
        if (pkg.kinematics.num_joints != 6 || joint_samples_rad.size() > 256u || !Fin(max_rms_mm) || max_rms_mm <= 0.0 || max_rms_mm > 50.0 ||
            (known_tool_xyz_flange_mm != nullptr && !Fin3(*known_tool_xyz_flange_mm, 5000.0))) return CalibrationStatus::INVALID_ARGUMENT;
        const std::size_t n = joint_samples_rad.size(); if (n < 4u) return CalibrationStatus::INSUFFICIENT_POINTS;
        std::vector<std::array<double, 9>> rf(n); std::vector<std::array<double, 3>> tf(n); std::array<double, 9> r_mean{}; std::array<double, 3> t_mean{};
        const double inv_n = 1.0 / static_cast<double>(n); for (std::size_t k = 0; k < n; ++k) {
            for (std::size_t j = 0; j < 6u; ++j) if (!InLim(pkg.safety, j, joint_samples_rad[k][j])) return CalibrationStatus::INVALID_ARGUMENT;
            robotcore::kinematics::FkTransform fk{};
            if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, joint_samples_rad[k], {0, 0, 0}, {0, 0, 0}, fk))
                return CalibrationStatus::FK_FAILED; rf[k] = RotOf4(fk); tf[k] = {fk[3], fk[7], fk[11]};
            for (std::size_t i = 0; i < 9u; ++i) r_mean[i] += rf[k][i] * inv_n; for (std::size_t d = 0; d < 3u; ++d) t_mean[d] += tf[k][d] * inv_n; }
        std::array<double, 9> m_rot{}, um{}, vm{}; std::array<double, 3> sm{}, rhs{}, tool_xyz{}; for (std::size_t k = 0; k < n; ++k) {
            std::array<double, 9> dr{}; for (std::size_t i = 0; i < 9u; ++i) dr[i] = rf[k][i] - r_mean[i];
            const std::array<double, 3> dt{tf[k][0] - t_mean[0], tf[k][1] - t_mean[1], tf[k][2] - t_mean[2]}; for (std::size_t r = 0; r < 3u; ++r) {
                for (std::size_t d = 0; d < 3u; ++d) rhs[r] -= dr[3 * d + r] * dt[d];
                for (std::size_t c = 0; c < 3u; ++c) for (std::size_t d = 0; d < 3u; ++d) m_rot[3 * r + c] += dr[3 * d + r] * dr[3 * d + c]; } }
        if (!Svd3(m_rot, um, sm, vm) || sm[2] <= 1.0e-4) return CalibrationStatus::DEGENERATE_POSES; const double cond = std::sqrt(sm[0] / sm[2]);
        if (!Fin(cond) || cond > 120.0) return CalibrationStatus::DEGENERATE_POSES; if (known_tool_xyz_flange_mm != nullptr) tool_xyz = *known_tool_xyz_flange_mm;
        else { for (std::size_t j = 0; j < 3u; ++j) { const double uj = (um[j] * rhs[0] + um[3 + j] * rhs[1] + um[6 + j] * rhs[2]) / sm[j];
                for (std::size_t r = 0; r < 3u; ++r) tool_xyz[r] += vm[3 * r + j] * uj; } }
        if (!Fin3(tool_xyz, 5000.0)) return CalibrationStatus::INVALID_TRANSFORM; std::array<double, 3> pin_mean{}; std::vector<std::array<double, 3>> pk(n);
        for (std::size_t k = 0; k < n; ++k) { const auto rt = Mul3V(rf[k], tool_xyz); pk[k] = {rt[0] + tf[k][0], rt[1] + tf[k][1], rt[2] + tf[k][2]};
            for (std::size_t d = 0; d < 3u; ++d) pin_mean[d] += pk[k][d] * inv_n; }
        if (!Fin3(pin_mean, 10000.0)) return CalibrationStatus::INVALID_TRANSFORM;
        double sum_sq = 0.0, max_err = 0.0; for (std::size_t k = 0; k < n; ++k) {
            const double e = Norm3({pk[k][0] - pin_mean[0], pk[k][1] - pin_mean[1], pk[k][2] - pin_mean[2]}); sum_sq += e * e; max_err = std::max(max_err, e); }
        const double rms = std::sqrt(sum_sq * inv_n); if (!Fin(rms) || rms > max_rms_mm || max_err > 2.5 * max_rms_mm) return CalibrationStatus::HIGH_RESIDUAL;
        out = {{CleanZ(pin_mean[0]), CleanZ(pin_mean[1]), CleanZ(pin_mean[2])}, {CleanZ(tool_xyz[0]), CleanZ(tool_xyz[1]), CleanZ(tool_xyz[2])}, rms, max_err, cond, n};
        return CalibrationStatus::OK; } catch (...) { return CalibrationStatus::INVALID_ARGUMENT; } }
WorkspaceZoneRegistry::WorkspaceZoneRegistry(std::filesystem::path d) : dir_(std::move(d)) {}
void WorkspaceZoneRegistry::ConfigurePath(std::filesystem::path d) { dir_ = std::move(d); revision_ = 0; }
CalibrationStatus WorkspaceZoneRegistry::LoadLatest(const robotcore::safety::SafetyConfig& safety_cfg,
                                                    robotcore::safety::WorkspaceZoneSetPod& out_zones,
                                                    const robotcore::kinematics::UrdfChain11Pod* ndof_chain) {
    if (dir_.empty()) return CalibrationStatus::INVALID_ARGUMENT; std::error_code ec;
    if (!std::filesystem::exists(dir_, ec)) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::NOT_FOUND;
    if (!std::filesystem::is_directory(dir_, ec) || ec) return CalibrationStatus::IO_ERROR;
    uint64_t max_r = 0; std::filesystem::path max_p; std::vector<uint64_t> seen;
    for (std::filesystem::directory_iterator it(dir_, ec), end; !ec && it != end; it.increment(ec)) {
        const bool is_reg = it->is_regular_file(ec); if (ec) return CalibrationStatus::IO_ERROR; if (!is_reg) continue;
        const std::string fn = PathU8(it->path().filename()); if (fn.size() >= 4u && fn.compare(fn.size() - 4u, 4u, ".tmp") == 0) continue; uint64_t rv = 0;
        if (!ParseZoneRev(fn, rv) || std::find(seen.begin(), seen.end(), rv) != seen.end()) return CalibrationStatus::PARSE_ERROR;
        seen.push_back(rv); if (rv > max_r) { max_r = rv; max_p = it->path(); } }
    if (ec || max_r == 0ULL) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::NOT_FOUND; const auto sz = std::filesystem::file_size(max_p, ec);
    if (ec || sz == 0u || sz > kMaxZoneRegBytes) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::PARSE_ERROR; std::ifstream in(max_p, std::ios::binary);
    if (!in.is_open()) return CalibrationStatus::IO_ERROR; try { const auto j = nlohmann::json::parse(in, nullptr, false);
        if (in.bad()) return CalibrationStatus::IO_ERROR;
        if (j.is_discarded() || !j.is_object() || !j.contains("schema_version") || !j["schema_version"].is_string()) return CalibrationStatus::PARSE_ERROR;
        const std::string sv = j["schema_version"].get<std::string>();
        if (sv != "workspace-zones/0.1") return (sv.compare(0, 16, "workspace-zones/") == 0) ? CalibrationStatus::UNSUPPORTED_VERSION : CalibrationStatus::PARSE_ERROR;
        if (!j.contains("revision") || !j["revision"].is_number_unsigned() || j["revision"].get<uint64_t>() != max_r ||
            !j.contains("units") || !j["units"].is_object() || !j["units"].contains("length") || !j["units"]["length"].is_string() || j["units"]["length"].get<std::string>() != "mm" ||
            !j["units"].contains("angle") || !j["units"]["angle"].is_string() || j["units"]["angle"].get<std::string>() != "rad" ||
            !j.contains("cartesian_zones") || !j["cartesian_zones"].is_array() || j["cartesian_zones"].size() > robotcore::safety::MAX_WORKSPACE_ZONES ||
            !j.contains("axis_zones") || !j["axis_zones"].is_array() || j["axis_zones"].size() > robotcore::safety::MAX_WORKSPACE_ZONES)
            return CalibrationStatus::PARSE_ERROR; robotcore::safety::WorkspaceZoneSetPod z{}; z.cartesian_count = static_cast<uint8_t>(j["cartesian_zones"].size());
        for (std::size_t i = 0; i < z.cartesian_count; ++i) { const auto& cj = j["cartesian_zones"][i];
            if (!cj.is_object() || !cj.contains("id") || !cj["id"].is_number_unsigned() || cj["id"].get<uint64_t>() > 255ULL ||
                !cj.contains("mode") || !cj["mode"].is_string() || !cj.contains("check_flange_and_wrist") || !cj["check_flange_and_wrist"].is_boolean())
                return CalibrationStatus::PARSE_ERROR; auto& cz = z.cartesian[i]; cz.id = static_cast<uint8_t>(cj["id"].get<uint64_t>());
            cz.check_flange_and_wrist = cj["check_flange_and_wrist"].get<bool>();
            if (!ParseZoneModeStr(cj["mode"].get<std::string>(), cz.mode) || !JsonArrN<3>(cj, "origin_xyz_mm", cz.origin_xyz_mm) ||
                !JsonArrN<3>(cj, "origin_rpy_rad", cz.origin_rpy_rad) || !JsonArrN<3>(cj, "min_xyz_mm", cz.min_xyz_mm) || !JsonArrN<3>(cj, "max_xyz_mm", cz.max_xyz_mm))
                return CalibrationStatus::PARSE_ERROR; }
        z.axis_count = static_cast<uint8_t>(j["axis_zones"].size()); for (std::size_t i = 0; i < z.axis_count; ++i) { const auto& aj = j["axis_zones"][i];
            if (!aj.is_object() || !aj.contains("id") || !aj["id"].is_number_unsigned() || aj["id"].get<uint64_t>() > 255ULL ||
                !aj.contains("mode") || !aj["mode"].is_string() || !aj.contains("axis_mask") || !aj["axis_mask"].is_number_unsigned() || aj["axis_mask"].get<uint64_t>() > 0xFFFFULL)
                return CalibrationStatus::PARSE_ERROR; auto& az = z.axis[i]; az.id = static_cast<uint8_t>(aj["id"].get<uint64_t>());
            az.axis_mask = static_cast<uint16_t>(aj["axis_mask"].get<uint64_t>());
            if (!ParseZoneModeStr(aj["mode"].get<std::string>(), az.mode) || !JsonArrN<11>(aj, "min_rad", az.min_rad) || !JsonArrN<11>(aj, "max_rad", az.max_rad))
                return CalibrationStatus::PARSE_ERROR; }
        const bool z_ok = (ndof_chain != nullptr && ndof_chain->configured == 1u)
                              ? robotcore::safety::IsValidWorkspaceZoneSet(safety_cfg, *ndof_chain, z)
                              : robotcore::safety::IsValidWorkspaceZoneSet(safety_cfg, z);
        if (!z_ok) return CalibrationStatus::INVALID_TRANSFORM;
        revision_ = max_r; out_zones = z; return CalibrationStatus::OK; } catch (...) { return CalibrationStatus::PARSE_ERROR; } }
CalibrationStatus WorkspaceZoneRegistry::Save(const robotcore::safety::SafetyConfig& safety_cfg,
                                              const robotcore::safety::WorkspaceZoneSetPod& zones,
                                              const robotcore::kinematics::UrdfChain11Pod* ndof_chain) {
    const bool z_ok = (ndof_chain != nullptr && ndof_chain->configured == 1u)
                          ? robotcore::safety::IsValidWorkspaceZoneSet(safety_cfg, *ndof_chain, zones)
                          : robotcore::safety::IsValidWorkspaceZoneSet(safety_cfg, zones);
    if (dir_.empty() || !z_ok) return CalibrationStatus::INVALID_ARGUMENT;
    robotcore::safety::WorkspaceZoneSetPod cur{};
    if (const auto ls = LoadLatest(safety_cfg, cur, ndof_chain); ls != CalibrationStatus::OK && ls != CalibrationStatus::NOT_FOUND) return ls;
    std::error_code ec; std::filesystem::create_directories(dir_, ec); if (ec || !std::filesystem::is_directory(dir_, ec)) return CalibrationStatus::IO_ERROR;
    uint64_t rev = revision_ + 1ULL; std::filesystem::path fp, tp; for (unsigned s = 0; s <= 1024u; ++s, ++rev) {
        if (rev == 0ULL || rev > kMaxZoneRev) return CalibrationStatus::IO_ERROR;
        char buf[64]{}; std::snprintf(buf, sizeof(buf), "workspace_zones_rev_%06llu.json", static_cast<unsigned long long>(rev));
        fp = dir_ / buf; tp = fp; tp += ".tmp"; const bool fe = std::filesystem::exists(fp, ec); if (ec) return CalibrationStatus::IO_ERROR;
        const bool te = std::filesystem::exists(tp, ec); if (ec) return CalibrationStatus::IO_ERROR; if (!fe && !te) break;
        if (s == 1024u) return CalibrationStatus::IO_ERROR; }
    nlohmann::json carr = nlohmann::json::array(), aarr = nlohmann::json::array(); for (std::size_t i = 0; i < zones.cartesian_count; ++i) {
        const auto& c = zones.cartesian[i]; carr.push_back({{"id", c.id}, {"mode", ZoneModeJsonStr(c.mode)}, {"check_flange_and_wrist", c.check_flange_and_wrist},
                        {"origin_xyz_mm", c.origin_xyz_mm}, {"origin_rpy_rad", c.origin_rpy_rad}, {"min_xyz_mm", c.min_xyz_mm}, {"max_xyz_mm", c.max_xyz_mm}}); }
    for (std::size_t i = 0; i < zones.axis_count; ++i) { const auto& a = zones.axis[i];
        aarr.push_back({{"id", a.id}, {"mode", ZoneModeJsonStr(a.mode)}, {"axis_mask", a.axis_mask}, {"min_rad", a.min_rad}, {"max_rad", a.max_rad}}); }
    const std::string body = nlohmann::json{{"schema_version", "workspace-zones/0.1"}, {"revision", rev}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
                                            {"cartesian_zones", std::move(carr)}, {"axis_zones", std::move(aarr)}}.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    { std::ofstream out_f(tp, std::ios::binary | std::ios::trunc); if (!out_f.is_open()) return CalibrationStatus::IO_ERROR; out_f << body << '\n'; out_f.flush(); if (!out_f.good()) return CalibrationStatus::IO_ERROR; }
    std::filesystem::rename(tp, fp, ec); return ec ? CalibrationStatus::IO_ERROR : (revision_ = rev, CalibrationStatus::OK); }
namespace { bool PrepZoneToolCfg(const robotcore::safety::SafetyConfig& safety_cfg, const jobs::ToolFrameSnapshot& tool, const robotcore::safety::WorkspaceZoneSetPod& zones,
                     bool empty_steps, robotcore::safety::SafetyConfig& out_sc, bool& out_dual, TrajectoryZoneReport& out_err,
                     const robotcore::kinematics::UrdfChain11Pod* ndof = nullptr) noexcept {
    const bool valid_z = (ndof != nullptr && ndof->configured == 1u) ? robotcore::safety::IsValidWorkspaceZoneSet(safety_cfg, *ndof, zones)
                                                                      : robotcore::safety::IsValidWorkspaceZoneSet(safety_cfg, zones);
    if (!valid_z) { out_err = {robotcore::safety::ZoneVerdict::INVALID_CONFIG, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0}; return false; }
    if (tool.frame_id != "base" || !Fin3(tool.tcp_xyz_mm, 5000.0) || !Fin3(tool.tcp_rpy_rad, 4.0 * kPi) || empty_steps) { out_err = {robotcore::safety::ZoneVerdict::INVALID_INPUT, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0}; return false; }
    out_sc = safety_cfg; out_sc.tcp_xyz_mm = tool.tcp_xyz_mm; out_sc.tcp_rpy_rad = tool.tcp_rpy_rad;
    out_dual = !MatchesCertifiedSafetyTcp(tool.tcp_xyz_mm, tool.tcp_rpy_rad, safety_cfg); return true; }
bool EvalZoneStep(const robotcore::safety::SafetyConfig& safety_cfg, const robotcore::safety::SafetyConfig& sc, bool dual,
                  const robotcore::safety::WorkspaceZoneSetPod& zones, const std::array<double, 11>& q, std::size_t step, double& min_m, TrajectoryZoneReport& rep,
                  const robotcore::kinematics::UrdfChain11Pod* ndof = nullptr) noexcept {
    const auto ra = (ndof != nullptr && ndof->configured == 1u) ? robotcore::safety::EvaluateWorkspaceZones(sc, *ndof, zones, q)
                                                                 : robotcore::safety::EvaluateWorkspaceZones(sc, zones, q);
    if (ra.verdict != robotcore::safety::ZoneVerdict::CLEAR) { rep = {ra.verdict, ra.violated_zone_id, ra.point_kind, ra.violated_axis_index, step, ra.signed_margin_mm_or_rad}; return false; }
    min_m = std::min(min_m, ra.signed_margin_mm_or_rad);
    if (dual) {
        const auto rc = (ndof != nullptr && ndof->configured == 1u) ? robotcore::safety::EvaluateWorkspaceZones(safety_cfg, *ndof, zones, q)
                                                                     : robotcore::safety::EvaluateWorkspaceZones(safety_cfg, zones, q);
        if (rc.verdict != robotcore::safety::ZoneVerdict::CLEAR) { rep = {rc.verdict, rc.violated_zone_id, rc.point_kind, rc.violated_axis_index, step, rc.signed_margin_mm_or_rad}; return false; }
        min_m = std::min(min_m, rc.signed_margin_mm_or_rad); }
    return true; }
}  // namespace
TrajectoryZoneReport CheckTrajectoryWorkspaceZones(
    const robotcore::safety::SafetyConfig& safety_cfg, const jobs::ToolFrameSnapshot& active_tool,
    const robotcore::safety::WorkspaceZoneSetPod& zones, const std::vector<std::array<double, 11>>& q_steps,
    const std::array<double, 11>* optional_start_q, const robotcore::kinematics::UrdfChain11Pod* ndof_chain) noexcept {
    robotcore::safety::SafetyConfig sc{}; bool dual = false; TrajectoryZoneReport bad{};
    if (!PrepZoneToolCfg(safety_cfg, active_tool, zones, q_steps.empty(), sc, dual, bad, ndof_chain)) return bad;
    double min_m = std::numeric_limits<double>::infinity();
    if (optional_start_q != nullptr && !EvalZoneStep(safety_cfg, sc, dual, zones, *optional_start_q, 0u, min_m, bad, ndof_chain)) return bad;
    for (std::size_t k = 0; k < q_steps.size(); ++k) if (!EvalZoneStep(safety_cfg, sc, dual, zones, q_steps[k], k, min_m, bad, ndof_chain)) return bad;
    return {robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, Fin(min_m) ? min_m : 0.0}; }
TrajectoryZoneReport CheckTrajectoryWorkspaceZones6(
    const robotcore::safety::SafetyConfig& safety_cfg, const jobs::ToolFrameSnapshot& active_tool,
    const robotcore::safety::WorkspaceZoneSetPod& zones, const std::vector<std::array<double, 6>>& q_steps,
    const std::array<double, 6>* optional_start_q, const std::array<double, 5>* optional_ext_q) noexcept {
    robotcore::safety::SafetyConfig sc{}; bool dual = false; TrajectoryZoneReport bad{};
    if (!PrepZoneToolCfg(safety_cfg, active_tool, zones, q_steps.empty(), sc, dual, bad)) return bad;
    if (optional_ext_q == nullptr && safety_cfg.num_joints > 6) {
        for (std::size_t i = 0; i < zones.axis_count; ++i)
            if (zones.axis[i].mode != robotcore::safety::ZoneMode::DISABLED && (zones.axis[i].axis_mask & 0x07C0u) != 0u)
                return {robotcore::safety::ZoneVerdict::INVALID_INPUT, zones.axis[i].id, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
    }
    auto mk11 = [&](const std::array<double, 6>& q6) noexcept {
        std::array<double, 11> q11{q6[0], q6[1], q6[2], q6[3], q6[4], q6[5], 0, 0, 0, 0, 0};
        if (optional_ext_q != nullptr) for (std::size_t k = 0; k < 5u; ++k) q11[6u + k] = (*optional_ext_q)[k];
        return q11; };
    double min_m = std::numeric_limits<double>::infinity();
    if (optional_start_q != nullptr && !EvalZoneStep(safety_cfg, sc, dual, zones, mk11(*optional_start_q), 0u, min_m, bad)) return bad;
    for (std::size_t k = 0; k < q_steps.size(); ++k) if (!EvalZoneStep(safety_cfg, sc, dual, zones, mk11(q_steps[k]), k, min_m, bad)) return bad;
    return {robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, Fin(min_m) ? min_m : 0.0}; }
}  // namespace robotcontroller::planning
