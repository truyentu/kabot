#define EIGEN_NO_MALLOC
#include "robotcore/trajectory/CartesianSplineInterpolator.hpp"
#include <algorithm>
#include <cmath>

namespace robotcore::trajectory {
namespace {
constexpr double kEps = 1.0e-12, kMaxCoordMm = 1.0e7, kCurvatureSafetyScale = 1.002;
using Vec3 = std::array<double, 3>;
using Quat4 = std::array<double, 4>;
constexpr std::array<double, 5> kGlNodes{-0.9061798459386640, -0.5384693101056831, 0.0, 0.5384693101056831, 0.9061798459386640};
constexpr std::array<double, 5> kGlWeights{0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891};

bool Finite3(const Vec3& v) noexcept { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
double Dot3(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double Norm3(const Vec3& v) noexcept { return std::hypot(v[0], std::hypot(v[1], v[2])); }
Vec3 Add3(const Vec3& a, const Vec3& b) noexcept { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec3 Sub3(const Vec3& a, const Vec3& b) noexcept { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Scale3(const Vec3& a, double s) noexcept { return {a[0] * s, a[1] * s, a[2] * s}; }
Vec3 Cross3(const Vec3& a, const Vec3& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
bool IsUnitQuat(const Quat4& q, double tol = 1.0e-5) noexcept {
    for (double v : q) if (!std::isfinite(v)) return false;
    const double qn = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
    return std::isfinite(qn) && std::fabs(qn - 1.0) <= tol;
}
bool NormalizePose(const CartesianPose& in, CartesianPose& out) noexcept {
    if (!Finite3(in.xyz_mm) || Norm3(in.xyz_mm) > kMaxCoordMm || !IsUnitQuat(in.quat_wxyz, 1.0e-3)) return false;
    const double qn = std::hypot(std::hypot(in.quat_wxyz[0], in.quat_wxyz[1]), std::hypot(in.quat_wxyz[2], in.quat_wxyz[3]));
    out = {in.xyz_mm, {in.quat_wxyz[0] / qn, in.quat_wxyz[1] / qn, in.quat_wxyz[2] / qn, in.quat_wxyz[3] / qn}};
    return true;
}
Quat4 QuatMul(const Quat4& a, const Quat4& b) noexcept {
    return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}
Quat4 QuatNorm(const Quat4& q) noexcept {
    const double n = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
    return (n > 1.0e-15) ? Quat4{q[0] / n, q[1] / n, q[2] / n, q[3] / n} : Quat4{1.0, 0.0, 0.0, 0.0};
}
Vec3 QuatRotate(const Quat4& q, const Vec3& v) noexcept {
    const Vec3 qv{q[1], q[2], q[3]}, t = Scale3(Cross3(qv, v), 2.0);
    return Add3(v, Add3(Scale3(t, q[0]), Cross3(qv, t)));
}
Vec3 QuatLogRel(const Quat4& q0, const Quat4& q1) noexcept {
    Quat4 dq = QuatNorm(QuatMul({q0[0], -q0[1], -q0[2], -q0[3]}, q1));
    if (dq[0] < 0.0) dq = {-dq[0], -dq[1], -dq[2], -dq[3]};
    const double vn = std::hypot(dq[1], std::hypot(dq[2], dq[3]));
    if (vn < 1.0e-11) return {2.0 * dq[1], 2.0 * dq[2], 2.0 * dq[3]};
    return Scale3({dq[1], dq[2], dq[3]}, (2.0 * std::atan2(vn, std::max(0.0, dq[0]))) / vn);
}
Quat4 QuatExp(const Vec3& rv) noexcept {
    const double th = Norm3(rv);
    if (th < 1.0e-11) return QuatNorm({1.0, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2]});
    const double half = 0.5 * th, s = std::sin(half) / th;
    return QuatNorm({std::cos(half), rv[0] * s, rv[1] * s, rv[2] * s});
}
Vec3 RightJacSO3(const Vec3& phi, const Vec3& v) noexcept {
    const double th = Norm3(phi);
    if (th < 1.0e-6) return Sub3(v, Scale3(Cross3(phi, v), 0.5));
    const Vec3 ax = Scale3(phi, 1.0 / th), k1 = Cross3(ax, v);
    return Add3(Sub3(v, Scale3(k1, (1.0 - std::cos(th)) / th)), Scale3(Cross3(ax, k1), 1.0 - std::sin(th) / th));
}
Vec3 RightJacInvSO3(const Vec3& phi, const Vec3& w) noexcept {
    const double th = Norm3(phi);
    if (th < 1.0e-6) return Add3(w, Scale3(Cross3(phi, w), 0.5));
    const Vec3 ax = Scale3(phi, 1.0 / th), k1 = Cross3(ax, w);
    const double half = 0.5 * th, g = 1.0 - half * (std::cos(half) / std::sin(half));
    return Add3(Add3(w, Scale3(k1, half)), Scale3(Cross3(ax, k1), g));
}

void EvalCubicSeg(const SplineCubicSegmentPod& s, double u, Vec3& pos, Vec3& d1, Vec3& d2) noexcept {
    const double h = s.u1 - s.u0;
    if (!(h > 0.0)) { pos = s.p0_mm; d1 = {}; d2 = {}; return; }
    const double uc = (u <= s.u0) ? s.u0 : ((u >= s.u1) ? s.u1 : u), a = (s.u1 - uc) / h, b = (uc - s.u0) / h;
    for (int i = 0; i < 3; ++i) {
        pos[i] = a * s.p0_mm[i] + b * s.p1_mm[i] + ((h * h) / 6.0) * ((a * a * a - a) * s.m0[i] + (b * b * b - b) * s.m1[i]);
        d1[i] = (s.p1_mm[i] - s.p0_mm[i]) / h + (h / 6.0) * ((1.0 - 3.0 * a * a) * s.m0[i] + (3.0 * b * b - 1.0) * s.m1[i]);
        d2[i] = a * s.m0[i] + b * s.m1[i];
    }
}
void EvalOriSeg(const SplineCubicSegmentPod& s, double u, Quat4& q_out, Vec3& omega_base_du) noexcept {
    const double h = s.u1 - s.u0;
    if (!(h > 0.0)) { q_out = s.q0_wxyz; omega_base_du = {}; return; }
    const double raw = (u - s.u0) / h, tau = (raw <= 0.0) ? 0.0 : ((raw >= 1.0) ? 1.0 : raw), t2 = tau * tau, t3 = t2 * tau;
    const Vec3 r = QuatLogRel(s.q0_wxyz, s.q1_wxyz);
    Vec3 phi{}, dphi_dtau{};
    for (int i = 0; i < 3; ++i) {
        phi[i] = (t3 - 2.0 * t2 + tau) * s.w0_local_rad[i] + (-2.0 * t3 + 3.0 * t2) * r[i] + (t3 - t2) * s.w1_local_rad[i];
        dphi_dtau[i] = (3.0 * t2 - 4.0 * tau + 1.0) * s.w0_local_rad[i] + (-6.0 * t2 + 6.0 * tau) * r[i] + (3.0 * t2 - 2.0 * tau) * s.w1_local_rad[i];
    }
    q_out = QuatNorm(QuatMul(s.q0_wxyz, QuatExp(phi)));
    omega_base_du = QuatRotate(q_out, Scale3(RightJacSO3(phi, dphi_dtau), 1.0 / h));
}
double IntegrateSpeedGl5(const SplineCubicSegmentPod& seg, double ua, double ub) noexcept {
    const double mid = 0.5 * (ua + ub), half = 0.5 * (ub - ua);
    if (!(half > 0.0)) return 0.0;
    double sum = 0.0; Vec3 p{}, d1{}, d2{};
    for (std::size_t i = 0; i < 5; ++i) { EvalCubicSeg(seg, mid + half * kGlNodes[i], p, d1, d2); sum += kGlWeights[i] * Norm3(d1); }
    return half * sum;
}
bool IsUnitQuatFast(const Quat4& q, double sq_tol = 2.0e-5) noexcept {
    const double n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    return std::isfinite(n2) && std::fabs(n2 - 1.0) <= sq_tol;
}
bool IsValidSegmentFast(const SplineCubicSegmentPod& s) noexcept {
    return std::isfinite(s.u0) && std::isfinite(s.u1) && (s.u1 > s.u0 + 1.0e-6) &&
           Finite3(s.p0_mm) && Finite3(s.p1_mm) && Finite3(s.m0) && Finite3(s.m1) &&
           Finite3(s.w0_local_rad) && Finite3(s.w1_local_rad) && IsUnitQuatFast(s.q0_wxyz) && IsUnitQuatFast(s.q1_wxyz);
}
bool IsValidSplineHeader(const CartesianSplinePlan& plan) noexcept {
    if (!plan.valid || plan.segment_count == 0u || plan.segment_count > MAX_SPLINE_SEGMENTS) return false;
    const std::size_t exp_lut = static_cast<std::size_t>(plan.segment_count) * SPLINE_LUT_SUBDIVS + 1u;
    return plan.lut_count == exp_lut && exp_lut <= MAX_SPLINE_LUT_ENTRIES &&
           std::isfinite(plan.total_arc_length_mm) && (plan.total_arc_length_mm > 0.0) &&
           plan.lut_u[0] == 0.0 && plan.lut_s_mm[0] == 0.0 &&
           std::fabs(plan.lut_s_mm[exp_lut - 1u] - plan.total_arc_length_mm) <= 1.0e-6 &&
           IsValidSegmentFast(plan.segments[0]) && IsValidSegmentFast(plan.segments[plan.segment_count - 1u]);
}
SampleStatus InvertArcToU(const CartesianSplinePlan& plan, double s_clamped, std::size_t& out_seg_idx, double& out_u) noexcept {
    const std::size_t n_lut = plan.lut_count;
    if (n_lut < 2u || n_lut > MAX_SPLINE_LUT_ENTRIES || plan.segment_count == 0u || plan.segment_count > MAX_SPLINE_SEGMENTS) return SampleStatus::INVALID_PLAN;
    if (s_clamped <= 0.0) { out_seg_idx = 0u; out_u = plan.segments[0].u0; return SampleStatus::OK; }
    if (s_clamped >= plan.total_arc_length_mm) { out_seg_idx = plan.segment_count - 1u; out_u = plan.segments[out_seg_idx].u1; return SampleStatus::OK; }
    std::size_t lo = 0u, hi = n_lut - 1u;
    while (lo + 1u < hi) { const std::size_t mid = lo + (hi - lo) / 2u; if (plan.lut_s_mm[mid] <= s_clamped) lo = mid; else hi = mid; }
    out_seg_idx = std::min<std::size_t>(lo / SPLINE_LUT_SUBDIVS, plan.segment_count - 1u);
    const auto& seg = plan.segments[out_seg_idx];
    double u_lo = plan.lut_u[lo], u_hi = plan.lut_u[lo + 1u];
    const double s_lo = plan.lut_s_mm[lo], s_hi = plan.lut_s_mm[lo + 1u], ds = s_hi - s_lo;
    if (!IsValidSegmentFast(seg) || !std::isfinite(u_lo) || !std::isfinite(u_hi) || !(u_hi > u_lo) ||
        u_lo < seg.u0 - 1.0e-9 || u_hi > seg.u1 + 1.0e-9 || !std::isfinite(s_lo) || !std::isfinite(s_hi) ||
        !(ds > 0.0) || s_clamped < s_lo - 1.0e-6 || s_clamped > s_hi + 1.0e-6) return SampleStatus::INVALID_PLAN;
    double u = (ds > kEps) ? (u_lo + ((s_clamped - s_lo) / ds) * (u_hi - u_lo)) : u_lo;
    Vec3 p{}, d1{}, d2{};
    for (int iter = 0; iter < 5; ++iter) {
        const double f = (s_lo + IntegrateSpeedGl5(seg, plan.lut_u[lo], u)) - s_clamped;
        if (std::fabs(f) <= 1.0e-9) break;
        if (f < 0.0) u_lo = u; else u_hi = u;
        EvalCubicSeg(seg, u, p, d1, d2);
        const double spd = Norm3(d1), cand = (spd > 1.0e-9) ? (u - f / spd) : (0.5 * (u_lo + u_hi));
        u = (cand > u_lo && cand < u_hi) ? cand : (0.5 * (u_lo + u_hi));
    }
    out_u = u;
    return std::isfinite(out_u) ? SampleStatus::OK : SampleStatus::NUMERICAL_FAULT;
}
}  // namespace

CartesianInterpStatus PlanCartesianSpline(const CartesianSplineRequest& req, CartesianSplinePlan& out) noexcept {
    if (req.knot_count < 2u || req.knot_count > MAX_SPLINE_KNOTS) return CartesianInterpStatus::INVALID_POSE;
    const auto& lim = req.limits;
    if (!std::isfinite(lim.v_start_mm_s) || !std::isfinite(lim.v_end_mm_s) || !std::isfinite(lim.v_max_mm_s) ||
        !std::isfinite(lim.a_max_mm_s2) || !std::isfinite(lim.j_max_mm_s3) || !std::isfinite(req.max_centripetal_acc_mm_s2) ||
        lim.v_max_mm_s <= 0.0 || lim.a_max_mm_s2 <= 0.0 || lim.j_max_mm_s3 <= 0.0 || req.max_centripetal_acc_mm_s2 <= 0.0 ||
        lim.v_start_mm_s < 0.0 || lim.v_end_mm_s < 0.0 || lim.v_start_mm_s > lim.v_max_mm_s || lim.v_end_mm_s > lim.v_max_mm_s) return CartesianInterpStatus::INVALID_LIMITS;
    Vec3 t0_hat{}, tm_hat{};
    if (req.clamp_start_tangent) {
        if (!Finite3(req.start_tangent_dir) || Norm3(req.start_tangent_dir) < 1.0e-6) return CartesianInterpStatus::INVALID_POSE;
        t0_hat = Scale3(req.start_tangent_dir, 1.0 / Norm3(req.start_tangent_dir));
    }
    if (req.clamp_end_tangent) {
        if (!Finite3(req.end_tangent_dir) || Norm3(req.end_tangent_dir) < 1.0e-6) return CartesianInterpStatus::INVALID_POSE;
        tm_hat = Scale3(req.end_tangent_dir, 1.0 / Norm3(req.end_tangent_dir));
    }
    const std::size_t n_knots = req.knot_count, m = n_knots - 1u;
    std::array<CartesianPose, MAX_SPLINE_KNOTS> kp{};
    for (std::size_t k = 0; k < n_knots; ++k) {
        if (!NormalizePose(req.knots[k], kp[k])) return CartesianInterpStatus::INVALID_POSE;
        if (k > 0u && (kp[k - 1u].quat_wxyz[0] * kp[k].quat_wxyz[0] + kp[k - 1u].quat_wxyz[1] * kp[k].quat_wxyz[1] +
                       kp[k - 1u].quat_wxyz[2] * kp[k].quat_wxyz[2] + kp[k - 1u].quat_wxyz[3] * kp[k].quat_wxyz[3]) < 0.0) {
            for (double& v : kp[k].quat_wxyz) v = -v;
        }
    }
    std::array<double, MAX_SPLINE_KNOTS> u_knot{}, lower{}, diag{}, upper{};
    std::array<double, MAX_SPLINE_SEGMENTS> h{};
    for (std::size_t k = 0; k < m; ++k) {
        h[k] = Norm3(Sub3(kp[k + 1u].xyz_mm, kp[k].xyz_mm));
        if (!std::isfinite(h[k]) || h[k] < 1.0e-3) return CartesianInterpStatus::DEGENERATE_CORNER;
        u_knot[k + 1u] = u_knot[k] + h[k];
    }
    diag[0] = req.clamp_start_tangent ? (2.0 * h[0]) : 1.0; upper[0] = req.clamp_start_tangent ? h[0] : 0.0;
    for (std::size_t k = 1u; k < m; ++k) { lower[k] = h[k - 1u]; diag[k] = 2.0 * (h[k - 1u] + h[k]); upper[k] = h[k]; }
    lower[m] = req.clamp_end_tangent ? h[m - 1u] : 0.0; diag[m] = req.clamp_end_tangent ? (2.0 * h[m - 1u]) : 1.0;
    std::array<Vec3, MAX_SPLINE_KNOTS> m_sec{};
    for (int ax = 0; ax < 3; ++ax) {
        std::array<double, MAX_SPLINE_KNOTS> rhs{}, cp{}, dp{};
        if (req.clamp_start_tangent) rhs[0] = 6.0 * (((kp[1].xyz_mm[ax] - kp[0].xyz_mm[ax]) / h[0]) - t0_hat[ax]);
        for (std::size_t k = 1u; k < m; ++k) rhs[k] = 6.0 * (((kp[k + 1u].xyz_mm[ax] - kp[k].xyz_mm[ax]) / h[k]) - ((kp[k].xyz_mm[ax] - kp[k - 1u].xyz_mm[ax]) / h[k - 1u]));
        if (req.clamp_end_tangent) rhs[m] = 6.0 * (tm_hat[ax] - ((kp[m].xyz_mm[ax] - kp[m - 1u].xyz_mm[ax]) / h[m - 1u]));
        cp[0] = upper[0] / diag[0]; dp[0] = rhs[0] / diag[0];
        for (std::size_t k = 1u; k <= m; ++k) {
            const double den = diag[k] - lower[k] * cp[k - 1u];
            if (!std::isfinite(den) || std::fabs(den) <= kEps) return CartesianInterpStatus::NUMERICAL_FAULT;
            cp[k] = (k < m) ? (upper[k] / den) : 0.0; dp[k] = (rhs[k] - lower[k] * dp[k - 1u]) / den;
        }
        m_sec[m][ax] = dp[m];
        for (std::size_t k = m; k-- > 0u;) m_sec[k][ax] = dp[k] - cp[k] * m_sec[k + 1u][ax];
    }
    std::array<Vec3, MAX_SPLINE_SEGMENTS> rel_rot{};
    for (std::size_t k = 0; k < m; ++k) rel_rot[k] = QuatLogRel(kp[k].quat_wxyz, kp[k + 1u].quat_wxyz);
    std::array<Vec3, MAX_SPLINE_KNOTS> omega_knot{};
    omega_knot[0] = Scale3(rel_rot[0], 1.0 / h[0]); omega_knot[m] = Scale3(rel_rot[m - 1u], 1.0 / h[m - 1u]);
    for (std::size_t k = 1u; k < m; ++k) {
        const Vec3 w_prev = Scale3(rel_rot[k - 1u], 1.0 / h[k - 1u]), w_next = Scale3(rel_rot[k], 1.0 / h[k]);
        omega_knot[k] = Scale3(Add3(Scale3(w_prev, h[k]), Scale3(w_next, h[k - 1u])), 1.0 / (h[k - 1u] + h[k]));
    }
    CartesianSplinePlan cand{};
    cand.segment_count = static_cast<uint8_t>(m); cand.lut_count = static_cast<uint16_t>(m * SPLINE_LUT_SUBDIVS + 1u);
    double cum_s = 0.0, max_kap = 0.0;
    for (std::size_t k = 0; k < m; ++k) {
        auto& seg = cand.segments[k];
        seg = {u_knot[k], u_knot[k + 1u], kp[k].xyz_mm, kp[k + 1u].xyz_mm, m_sec[k], m_sec[k + 1u], kp[k].quat_wxyz, kp[k + 1u].quat_wxyz,
               Scale3(omega_knot[k], h[k]), Scale3(RightJacInvSO3(rel_rot[k], omega_knot[k + 1u]), h[k])};
        for (std::size_t sub = 0; sub < SPLINE_LUT_SUBDIVS; ++sub) {
            const double ua = seg.u0 + (h[k] * static_cast<double>(sub)) / SPLINE_LUT_SUBDIVS, ub = seg.u0 + (h[k] * static_cast<double>(sub + 1u)) / SPLINE_LUT_SUBDIVS;
            const double ds = IntegrateSpeedGl5(seg, ua, ub);
            if (!std::isfinite(ds) || ds <= 1.0e-7) return CartesianInterpStatus::DEGENERATE_CORNER;
            cum_s += ds; const std::size_t idx = k * SPLINE_LUT_SUBDIVS + sub + 1u;
            cand.lut_u[idx] = ub; cand.lut_s_mm[idx] = cum_s;
        }
        for (std::size_t j = 0; j <= 64u; ++j) {
            Vec3 p{}, d1{}, d2{}; EvalCubicSeg(seg, seg.u0 + (h[k] * static_cast<double>(j)) / 64.0, p, d1, d2);
            const double spd = Norm3(d1); if (!std::isfinite(spd) || spd < 1.0e-5) return CartesianInterpStatus::DEGENERATE_CORNER;
            const double kap = Norm3(Cross3(d1, d2)) / (spd * spd * spd); if (!std::isfinite(kap)) return CartesianInterpStatus::NUMERICAL_FAULT;
            max_kap = std::max(max_kap, kap);
        }
    }
    cand.total_arc_length_mm = cum_s; cand.max_curvature_1_per_mm = max_kap;
    const double kap_safe = max_kap * kCurvatureSafetyScale;
    const double v_curv = (kap_safe > 1.0e-9) ? std::sqrt(req.max_centripetal_acc_mm_s2 / kap_safe) : lim.v_max_mm_s;
    const double v_eff = std::min(lim.v_max_mm_s, v_curv);
    cand.velocity_clamped_by_curvature = (v_eff + 1.0e-9 < lim.v_max_mm_s);
    if (!std::isfinite(v_eff) || v_eff <= 0.0 || lim.v_start_mm_s > v_eff || lim.v_end_mm_s > v_eff) return CartesianInterpStatus::INFEASIBLE_PROFILE;
    const PlanStatus pst = (lim.v_start_mm_s == 0.0 && lim.v_end_mm_s == 0.0)
        ? PlanRestToRest({0.0, cum_s, v_eff, lim.a_max_mm_s2, lim.j_max_mm_s3}, cand.profile)
        : PlanBoundarySpeeds({0.0, cum_s, lim.v_start_mm_s, lim.v_end_mm_s, v_eff, lim.a_max_mm_s2, lim.j_max_mm_s3}, cand.profile);
    if (pst != PlanStatus::OK || !cand.profile.valid) return CartesianInterpStatus::INFEASIBLE_PROFILE;
    cand.effective_const_vel_mm_s = cand.profile.peak_velocity;
    cand.const_vel_start_s_mm = cand.profile.knot_dq[3]; cand.const_vel_end_s_mm = cand.profile.knot_dq[4];
    cand.valid = true; out = cand; return CartesianInterpStatus::OK;
}

SampleStatus EvaluateCartesianSplineAtArc(const CartesianSplinePlan& plan, double s_mm, CartesianPose& out_pose,
                                          std::array<double, 3>* out_unit_tangent, double* out_curvature_1_per_mm) noexcept {
    if (!IsValidSplineHeader(plan)) return SampleStatus::INVALID_PLAN;
    if (!std::isfinite(s_mm)) return SampleStatus::NONFINITE_TIME;
    if (s_mm < -1.0e-6 || s_mm > plan.total_arc_length_mm + 1.0e-6) return SampleStatus::OUT_OF_RANGE;
    const double sc = (s_mm <= 0.0) ? 0.0 : ((s_mm >= plan.total_arc_length_mm) ? plan.total_arc_length_mm : s_mm);
    std::size_t seg_idx = 0u; double u = 0.0;
    if (const SampleStatus ist = InvertArcToU(plan, sc, seg_idx, u); ist != SampleStatus::OK) return ist;
    Vec3 pos{}, d1{}, d2{}, w_du{}; Quat4 q{};
    EvalCubicSeg(plan.segments[seg_idx], u, pos, d1, d2);
    EvalOriSeg(plan.segments[seg_idx], u, q, w_du);
    const double spd = Norm3(d1);
    if (!std::isfinite(spd) || spd <= 1.0e-9) return SampleStatus::NUMERICAL_FAULT;
    out_pose = {pos, q};
    if (out_unit_tangent != nullptr) *out_unit_tangent = Scale3(d1, 1.0 / spd);
    if (out_curvature_1_per_mm != nullptr) *out_curvature_1_per_mm = Norm3(Cross3(d1, d2)) / (spd * spd * spd);
    return SampleStatus::OK;
}

SampleStatus SampleCartesianSpline(const CartesianSplinePlan& plan, double t_s, CartesianSample& out) noexcept {
    if (!IsValidSplineHeader(plan) || !plan.profile.valid) return SampleStatus::INVALID_PLAN;
    DoubleSScalarSample ds{};
    if (const SampleStatus sst = Sample(plan.profile, t_s, ds); sst != SampleStatus::OK) return sst;
    const double sc = (ds.q <= 0.0) ? 0.0 : ((ds.q >= plan.total_arc_length_mm) ? plan.total_arc_length_mm : ds.q);
    std::size_t seg_idx = 0u; double u = 0.0;
    if (const SampleStatus ist = InvertArcToU(plan, sc, seg_idx, u); ist != SampleStatus::OK) return ist;
    Vec3 pos{}, d1{}, d2{}, w_du{}; Quat4 q{};
    EvalCubicSeg(plan.segments[seg_idx], u, pos, d1, d2);
    EvalOriSeg(plan.segments[seg_idx], u, q, w_du);
    const double spd = Norm3(d1);
    if (!std::isfinite(spd) || spd <= 1.0e-9) return SampleStatus::NUMERICAL_FAULT;
    const Vec3 tan = Scale3(d1, 1.0 / spd), kap_vec = Scale3(Sub3(d2, Scale3(tan, Dot3(d2, tan))), 1.0 / (spd * spd));
    CartesianSample cand{{pos, q}, Scale3(tan, ds.v), Scale3(w_du, ds.v / spd), Add3(Scale3(tan, ds.a), Scale3(kap_vec, ds.v * ds.v)), sc, ds.v, ds.a};
    if (!Finite3(cand.pose.xyz_mm) || !Finite3(cand.linear_vel_mm_s) || !Finite3(cand.angular_vel_rad_s) || !Finite3(cand.linear_acc_mm_s2)) {
        return SampleStatus::NUMERICAL_FAULT;
    }
    out = cand;
    return SampleStatus::OK;
}
}  // namespace robotcore::trajectory
