#include "robotcore/trajectory/CartesianInterpolator.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::trajectory {
namespace {
constexpr double kPi = 3.14159265358979323846, kMaxCoordMm = 1.0e7;
using Vec3 = std::array<double, 3>;
using Quat4 = std::array<double, 4>;

bool AllFinite3(const Vec3& v) noexcept { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
double Norm3(const Vec3& v) noexcept { return std::hypot(v[0], std::hypot(v[1], v[2])); }
double Dot3(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 Sub3(const Vec3& a, const Vec3& b) noexcept { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Add3(const Vec3& a, const Vec3& b) noexcept { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec3 Scale3(const Vec3& a, double s) noexcept { return {a[0] * s, a[1] * s, a[2] * s}; }
Vec3 Cross3(const Vec3& a, const Vec3& b) noexcept {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double LerpClamped(double a, double b, double u) noexcept {
    const double v = (1.0 - u) * a + u * b;
    return std::isfinite(v) ? std::clamp(v, std::min(a, b), std::max(a, b)) : v;
}

bool ValidatePose(const CartesianPose& in, CartesianPose& out) noexcept {
    if (!AllFinite3(in.xyz_mm) || Norm3(in.xyz_mm) > kMaxCoordMm) return false;
    for (double q : in.quat_wxyz) if (!std::isfinite(q)) return false;
    const double qn = std::hypot(std::hypot(in.quat_wxyz[0], in.quat_wxyz[1]),
                                 std::hypot(in.quat_wxyz[2], in.quat_wxyz[3]));
    if (!std::isfinite(qn) || std::abs(qn - 1.0) > 1e-3) return false;
    out.xyz_mm = in.xyz_mm;
    out.quat_wxyz = {in.quat_wxyz[0] / qn, in.quat_wxyz[1] / qn, in.quat_wxyz[2] / qn, in.quat_wxyz[3] / qn};
    return true;
}

bool IsUnitQuat(const Quat4& q) noexcept {
    if (!std::isfinite(q[0]) || !std::isfinite(q[1]) || !std::isfinite(q[2]) || !std::isfinite(q[3])) return false;
    const double qn = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
    return std::isfinite(qn) && std::abs(qn - 1.0) <= 1e-6;
}

bool ValidateLimits(const CartesianMotionLimits& l) noexcept {
    return std::isfinite(l.v_start_mm_s) && std::isfinite(l.v_end_mm_s) &&
           std::isfinite(l.v_max_mm_s) && std::isfinite(l.a_max_mm_s2) && std::isfinite(l.j_max_mm_s3) &&
           l.v_max_mm_s > 0.0 && l.a_max_mm_s2 > 0.0 && l.j_max_mm_s3 > 0.0 &&
           l.v_start_mm_s >= 0.0 && l.v_end_mm_s >= 0.0 &&
           l.v_start_mm_s <= l.v_max_mm_s && l.v_end_mm_s <= l.v_max_mm_s;
}

Quat4 QuatMul(const Quat4& a, const Quat4& b) noexcept {
    return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

void AlignAndExtractBaseRotation(const Quat4& q0, Quat4& q1_io, double& theta_out, Vec3& axis_out) noexcept {
    const double dot = q0[0] * q1_io[0] + q0[1] * q1_io[1] + q0[2] * q1_io[2] + q0[3] * q1_io[3];
    if (dot < 0.0) for (double& v : q1_io) v = -v;
    const Quat4 dq = QuatMul(q1_io, {q0[0], -q0[1], -q0[2], -q0[3]});
    const double vn = std::hypot(dq[1], std::hypot(dq[2], dq[3]));
    theta_out = 2.0 * std::atan2(vn, std::max(0.0, dq[0]));
    axis_out = (vn > 1e-15) ? Vec3{dq[1] / vn, dq[2] / vn, dq[3] / vn} : Vec3{0.0, 0.0, 1.0};
}

Quat4 EvalLieSlerp(const Quat4& q0, const Quat4& q1_aligned, double theta, const Vec3& axis_base, double u) noexcept {
    if (u <= 0.0 || theta <= 0.0) return q0;
    if (u >= 1.0) return q1_aligned;
    const double half = 0.5 * u * theta, ch = std::cos(half), sh = std::sin(half);
    const Quat4 q = QuatMul({ch, sh * axis_base[0], sh * axis_base[1], sh * axis_base[2]}, q0);
    const double qn = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
    return (qn > 1e-15) ? Quat4{q[0] / qn, q[1] / qn, q[2] / qn, q[3] / qn} : q0;
}

Vec3 RodriguesRot(const Vec3& axis, double theta, const Vec3& v) noexcept {
    if (theta <= 0.0) return v;
    const double c = std::cos(theta), s = std::sin(theta), d = Dot3(axis, v);
    return Add3(Add3(Scale3(v, c), Scale3(Cross3(axis, v), s)), Scale3(axis, d * (1.0 - c)));
}

Vec3 LeftJacSO3(const Vec3& axis, double theta, const Vec3& v) noexcept {
    const double t2 = theta * theta;
    const double b1 = (theta < 1e-4) ? (0.5 * theta * (1.0 - t2 / 12.0)) : ((1.0 - std::cos(theta)) / theta);
    const double b2 = (theta < 1e-4) ? ((t2 / 6.0) * (1.0 - t2 / 20.0)) : (1.0 - std::sin(theta) / theta);
    const Vec3 k1 = Cross3(axis, v);
    return Add3(v, Add3(Scale3(k1, b1), Scale3(Cross3(axis, k1), b2)));
}

Vec3 LeftJacInvSO3(const Vec3& axis, double theta, const Vec3& w) noexcept {
    const double t2 = theta * theta;
    const double d2 = (theta < 1e-4) ? ((t2 / 12.0) * (1.0 + t2 / 60.0))
                                     : (1.0 - (0.5 * theta * std::cos(0.5 * theta)) / std::sin(0.5 * theta));
    const Vec3 m1 = Cross3(axis, w);
    return Add3(Sub3(w, Scale3(m1, 0.5 * theta)), Scale3(Cross3(axis, m1), d2));
}

CartesianInterpStatus MapPlanStatus(PlanStatus st) noexcept {
    if (st == PlanStatus::OK) return CartesianInterpStatus::OK;
    if (st == PlanStatus::INFEASIBLE_BOUNDARY_SPEED) return CartesianInterpStatus::INFEASIBLE_PROFILE;
    return (st == PlanStatus::INVALID_LIMITS) ? CartesianInterpStatus::INVALID_LIMITS : CartesianInterpStatus::NUMERICAL_FAULT;
}

double ComputePositiveSweepAroundOrientedNormal(const Vec3& p1, const Vec3& p3, const Vec3& center, const Vec3& normal) noexcept {
    const Vec3 r1 = Sub3(p1, center), r3 = Sub3(p3, center);
    const double n1 = Norm3(r1), n3 = Norm3(r3);
    if (n1 <= 1e-9 || n3 <= 1e-9) return 0.0;
    const Vec3 u1 = Scale3(r1, 1.0 / n1), u3 = Scale3(r3, 1.0 / n3);
    double ang = std::atan2(Dot3(Cross3(u1, u3), normal), std::clamp(Dot3(u1, u3), -1.0, 1.0));
    return (ang <= 0.0) ? (ang + 2.0 * kPi) : ang;
}
Vec3 BezierDeriv1(const Vec3& p0, const Vec3& p1, const Vec3& p2, double u) noexcept {
    const Vec3 d01 = Sub3(p1, p0), d12 = Sub3(p2, p1);
    return {2.0 * ((1.0 - u) * d01[0] + u * d12[0]), 2.0 * ((1.0 - u) * d01[1] + u * d12[1]), 2.0 * ((1.0 - u) * d01[2] + u * d12[2])};
}
double BezierIntervalArc(const Vec3& p0, const Vec3& p1, const Vec3& p2, double ua, double ub) noexcept {
    static constexpr double kNodes[4] = {-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526};
    static constexpr double kWeights[4] = {0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538};
    const double mid = 0.5 * (ua + ub), half = 0.5 * (ub - ua);
    double sum = 0.0;
    for (int i = 0; i < 4; ++i) sum += kWeights[i] * Norm3(BezierDeriv1(p0, p1, p2, mid + half * kNodes[i]));
    return half * sum;
}
}  // namespace

CartesianInterpStatus PlanMoveL(const CartesianPose& start, const CartesianPose& end,
                                const CartesianMotionLimits& limits, MoveLPlan& out) noexcept {
    CartesianPose s_norm{}, e_norm{};
    if (!ValidatePose(start, s_norm) || !ValidatePose(end, e_norm)) return CartesianInterpStatus::INVALID_POSE;
    if (!ValidateLimits(limits)) return CartesianInterpStatus::INVALID_LIMITS;
    MoveLPlan cand{}; cand.start = s_norm; cand.end = e_norm;
    AlignAndExtractBaseRotation(cand.start.quat_wxyz, cand.end.quat_wxyz, cand.rot_angle_rad, cand.rot_axis_base);
    const Vec3 dp = Sub3(cand.end.xyz_mm, cand.start.xyz_mm);
    const double len = Norm3(dp);
    if (!std::isfinite(len)) return CartesianInterpStatus::NUMERICAL_FAULT;
    if (len < 1e-9) {
        if (cand.rot_angle_rad < 1e-9) {
            if (limits.v_start_mm_s > 0.0 || limits.v_end_mm_s > 0.0) return CartesianInterpStatus::INFEASIBLE_PROFILE;
            const auto st = PlanBoundarySpeeds({0.0, 0.0, 0.0, 0.0, limits.v_max_mm_s, limits.a_max_mm_s2, limits.j_max_mm_s3}, cand.profile);
            if (st != PlanStatus::OK) return MapPlanStatus(st);
            cand.stationary = true; cand.valid = true; out = cand; return CartesianInterpStatus::OK;
        }
        cand.orientation_only = true; cand.path_length_mm = cand.rot_angle_rad * (180.0 / kPi);
    } else {
        cand.path_length_mm = len; cand.unit_dir = Scale3(dp, 1.0 / len);
    }
    const auto st = PlanBoundarySpeeds({0.0, cand.path_length_mm, limits.v_start_mm_s, limits.v_end_mm_s,
                                        limits.v_max_mm_s, limits.a_max_mm_s2, limits.j_max_mm_s3}, cand.profile);
    if (st != PlanStatus::OK) return MapPlanStatus(st);
    cand.valid = true; out = cand; return CartesianInterpStatus::OK;
}

SampleStatus SampleMoveL(const MoveLPlan& plan, double t_s, CartesianSample& out) noexcept {
    if (!plan.valid || !AllFinite3(plan.start.xyz_mm) || !AllFinite3(plan.end.xyz_mm) ||
        !IsUnitQuat(plan.start.quat_wxyz) || !IsUnitQuat(plan.end.quat_wxyz) ||
        !AllFinite3(plan.unit_dir) || !AllFinite3(plan.rot_axis_base) ||
        !std::isfinite(plan.path_length_mm) || plan.path_length_mm < 0.0 ||
        !std::isfinite(plan.rot_angle_rad) || plan.rot_angle_rad < 0.0) {
        return SampleStatus::INVALID_PLAN;
    }
    DoubleSScalarSample sc{};
    const auto sst = Sample(plan.profile, t_s, sc);
    if (sst != SampleStatus::OK) return sst;

    CartesianSample res{};
    res.path_s_mm = sc.q; res.path_v_mm_s = sc.v; res.path_a_mm_s2 = sc.a;
    if (plan.stationary || plan.path_length_mm == 0.0) {
        res.pose = plan.start;
        out = res;
        return SampleStatus::OK;
    }
    const double u = std::clamp(sc.q / plan.path_length_mm, 0.0, 1.0);
    if (plan.orientation_only) {
        res.pose.xyz_mm = plan.start.xyz_mm;
    } else {
        if (u <= 0.0) res.pose.xyz_mm = plan.start.xyz_mm;
        else if (u >= 1.0) res.pose.xyz_mm = plan.end.xyz_mm;
        else for (int i = 0; i < 3; ++i) res.pose.xyz_mm[i] = LerpClamped(plan.start.xyz_mm[i], plan.end.xyz_mm[i], u);
        for (int i = 0; i < 3; ++i) {
            res.linear_vel_mm_s[i] = plan.unit_dir[i] * sc.v;
            res.linear_acc_mm_s2[i] = plan.unit_dir[i] * sc.a;
        }
    }
    res.pose.quat_wxyz = EvalLieSlerp(plan.start.quat_wxyz, plan.end.quat_wxyz, plan.rot_angle_rad, plan.rot_axis_base, u);
    const double omega_mag = (sc.v / plan.path_length_mm) * plan.rot_angle_rad;
    res.angular_vel_rad_s = Scale3(plan.rot_axis_base, omega_mag);
    if (!AllFinite3(res.pose.xyz_mm) || !IsUnitQuat(res.pose.quat_wxyz) || !AllFinite3(res.linear_vel_mm_s) ||
        !AllFinite3(res.angular_vel_rad_s) || !AllFinite3(res.linear_acc_mm_s2)) return SampleStatus::NUMERICAL_FAULT;
    out = res;
    return SampleStatus::OK;
}

CartesianInterpStatus PlanMoveC(const CartesianPose& start, const CartesianPose& via, const CartesianPose& end,
                                const CartesianMotionLimits& limits, MoveCPlan& out) noexcept {
    CartesianPose s_norm{}, v_norm{}, e_norm{};
    if (!ValidatePose(start, s_norm) || !ValidatePose(via, v_norm) || !ValidatePose(end, e_norm))
        return CartesianInterpStatus::INVALID_POSE;
    if (!ValidateLimits(limits)) return CartesianInterpStatus::INVALID_LIMITS;

    const Vec3 p1 = s_norm.xyz_mm, p2 = v_norm.xyz_mm, p3 = e_norm.xyz_mm;
    const Vec3 v1 = Sub3(p2, p1), v2 = Sub3(p3, p1), v23 = Sub3(p3, p2);
    const double l1 = Norm3(v1), l2 = Norm3(v2), l23 = Norm3(v23);
    if (l1 < 1e-6 || l2 < 1e-6 || l23 < 1e-6) return CartesianInterpStatus::DEGENERATE_ARC;
    const Vec3 n_raw = Cross3(v1, v2);
    const double n_len = Norm3(n_raw);
    if (!std::isfinite(n_len) || n_len < 1e-6 || (n_len / (l1 * l2)) < 1e-6) return CartesianInterpStatus::DEGENERATE_ARC;

    MoveCPlan cand{};
    cand.start = s_norm; cand.end = e_norm;
    cand.normal = Scale3(n_raw, 1.0 / n_len);
    const Vec3 mid1 = Scale3(Add3(p1, p2), 0.5), mid2 = Scale3(Add3(p2, p3), 0.5);
    const Vec3 d1 = Cross3(cand.normal, v1), d2 = Cross3(cand.normal, v23);
    const Vec3 c12 = Cross3(d1, d2);
    const double denom = Dot3(c12, c12);
    if (!std::isfinite(denom) || denom <= 1e-12) return CartesianInterpStatus::DEGENERATE_ARC;

    const double t_param = Dot3(Cross3(Sub3(mid2, mid1), d2), c12) / denom;
    if (!std::isfinite(t_param)) return CartesianInterpStatus::DEGENERATE_ARC;
    cand.center_mm = Add3(mid1, Scale3(d1, t_param));
    cand.radius_mm = Norm3(Sub3(p1, cand.center_mm));
    if (!std::isfinite(cand.radius_mm) || cand.radius_mm < 1e-6 || cand.radius_mm > kMaxCoordMm)
        return CartesianInterpStatus::DEGENERATE_ARC;
    const double r_tol = 1e-5 * std::max(1.0, cand.radius_mm);
    if (std::abs(Norm3(Sub3(p2, cand.center_mm)) - cand.radius_mm) > r_tol ||
        std::abs(Norm3(Sub3(p3, cand.center_mm)) - cand.radius_mm) > r_tol) return CartesianInterpStatus::DEGENERATE_ARC;

    cand.start_dir = Scale3(Sub3(p1, cand.center_mm), 1.0 / cand.radius_mm);
    cand.sweep_angle_rad = ComputePositiveSweepAroundOrientedNormal(p1, p3, cand.center_mm, cand.normal);
    cand.arc_length_mm = cand.radius_mm * std::abs(cand.sweep_angle_rad);
    if (!std::isfinite(cand.arc_length_mm) || cand.arc_length_mm < 1e-6) return CartesianInterpStatus::DEGENERATE_ARC;

    AlignAndExtractBaseRotation(cand.start.quat_wxyz, cand.end.quat_wxyz, cand.rot_angle_rad, cand.rot_axis_base);
    const auto st = PlanBoundarySpeeds({0.0, cand.arc_length_mm, limits.v_start_mm_s, limits.v_end_mm_s,
                                        limits.v_max_mm_s, limits.a_max_mm_s2, limits.j_max_mm_s3}, cand.profile);
    if (st != PlanStatus::OK) return MapPlanStatus(st);
    cand.valid = true;
    out = cand;
    return CartesianInterpStatus::OK;
}

SampleStatus SampleMoveC(const MoveCPlan& plan, double t_s, CartesianSample& out) noexcept {
    if (!plan.valid || !AllFinite3(plan.start.xyz_mm) || !AllFinite3(plan.end.xyz_mm) ||
        !AllFinite3(plan.center_mm) || !AllFinite3(plan.normal) || !AllFinite3(plan.start_dir) ||
        !IsUnitQuat(plan.start.quat_wxyz) || !IsUnitQuat(plan.end.quat_wxyz) || !AllFinite3(plan.rot_axis_base) ||
        !std::isfinite(plan.radius_mm) || plan.radius_mm <= 0.0 || !std::isfinite(plan.arc_length_mm) ||
        plan.arc_length_mm <= 0.0 || !std::isfinite(plan.sweep_angle_rad) ||
        !std::isfinite(plan.rot_angle_rad) || plan.rot_angle_rad < 0.0) {
        return SampleStatus::INVALID_PLAN;
    }
    DoubleSScalarSample sc{};
    const auto sst = Sample(plan.profile, t_s, sc);
    if (sst != SampleStatus::OK) return sst;

    const double u = std::clamp(sc.q / plan.arc_length_mm, 0.0, 1.0);
    const double ang = u * plan.sweep_angle_rad;
    const Vec3 ortho = Cross3(plan.normal, plan.start_dir);
    const Vec3 r_hat = Add3(Scale3(plan.start_dir, std::cos(ang)), Scale3(ortho, std::sin(ang)));
    const double sgn = (plan.sweep_angle_rad >= 0.0) ? 1.0 : -1.0;
    const Vec3 t_hat = Scale3(Cross3(plan.normal, r_hat), sgn);

    CartesianSample res{};
    res.path_s_mm = sc.q; res.path_v_mm_s = sc.v; res.path_a_mm_s2 = sc.a;
    if (u <= 0.0) res.pose.xyz_mm = plan.start.xyz_mm;
    else if (u >= 1.0) res.pose.xyz_mm = plan.end.xyz_mm;
    else res.pose.xyz_mm = Add3(plan.center_mm, Scale3(r_hat, plan.radius_mm));
    res.pose.quat_wxyz = EvalLieSlerp(plan.start.quat_wxyz, plan.end.quat_wxyz, plan.rot_angle_rad, plan.rot_axis_base, u);
    res.linear_vel_mm_s = Scale3(t_hat, sc.v);
    const double a_cent = (sc.v * sc.v) / plan.radius_mm;
    res.linear_acc_mm_s2 = Sub3(Scale3(t_hat, sc.a), Scale3(r_hat, a_cent));
    res.angular_vel_rad_s = Scale3(plan.rot_axis_base, (sc.v / plan.arc_length_mm) * plan.rot_angle_rad);
    if (!AllFinite3(res.pose.xyz_mm) || !IsUnitQuat(res.pose.quat_wxyz) || !AllFinite3(res.linear_vel_mm_s) ||
        !AllFinite3(res.angular_vel_rad_s) || !AllFinite3(res.linear_acc_mm_s2)) return SampleStatus::NUMERICAL_FAULT;
    out = res;
    return SampleStatus::OK;
}

CartesianInterpStatus PlanCartesianCornerBlend(const CartesianPose& prev, const CartesianPose& corner,
                                               const CartesianPose& next, double radius_mm,
                                               const CartesianMotionLimits& limits, CartesianBlendPlan& out) noexcept {
    CartesianPose pr_n{}, co_n{}, nx_n{};
    if (!ValidatePose(prev, pr_n) || !ValidatePose(corner, co_n) || !ValidatePose(next, nx_n))
        return CartesianInterpStatus::INVALID_POSE;
    if (!std::isfinite(radius_mm) || radius_mm < 1e-6 || radius_mm > kMaxCoordMm || !ValidateLimits(limits))
        return CartesianInterpStatus::INVALID_LIMITS;

    const Vec3 seg1 = Sub3(co_n.xyz_mm, pr_n.xyz_mm), seg2 = Sub3(nx_n.xyz_mm, co_n.xyz_mm);
    const double l1 = Norm3(seg1), l2 = Norm3(seg2);
    if (l1 < 2e-6 || l2 < 2e-6) return CartesianInterpStatus::DEGENERATE_CORNER;
    const Vec3 d1 = Scale3(seg1, 1.0 / l1), d2 = Scale3(seg2, 1.0 / l2);
    if (Dot3(d1, d2) < -1.0 + 1e-6) return CartesianInterpStatus::DEGENERATE_CORNER;

    CartesianBlendPlan cand{};
    cand.effective_radius_mm = std::min(radius_mm, 0.5 * std::min(l1, l2));
    if (cand.effective_radius_mm < 1e-6) return CartesianInterpStatus::DEGENERATE_CORNER;
    cand.entry_fraction = cand.effective_radius_mm / l1;
    cand.exit_fraction = cand.effective_radius_mm / l2;
    cand.p0.xyz_mm = Sub3(co_n.xyz_mm, Scale3(d1, cand.effective_radius_mm));
    cand.p1.xyz_mm = co_n.xyz_mm;
    cand.p2.xyz_mm = Add3(co_n.xyz_mm, Scale3(d2, cand.effective_radius_mm));

    Quat4 q_co_from_pr = co_n.quat_wxyz, q_nx_from_co = nx_n.quat_wxyz;
    double th_a = 0.0, th_b = 0.0; Vec3 ax_a{}, ax_b{};
    AlignAndExtractBaseRotation(pr_n.quat_wxyz, q_co_from_pr, th_a, ax_a);
    AlignAndExtractBaseRotation(co_n.quat_wxyz, q_nx_from_co, th_b, ax_b);
    cand.p0.quat_wxyz = EvalLieSlerp(pr_n.quat_wxyz, q_co_from_pr, th_a, ax_a, 1.0 - cand.entry_fraction);
    cand.p1.quat_wxyz = co_n.quat_wxyz;
    cand.p2.quat_wxyz = EvalLieSlerp(co_n.quat_wxyz, q_nx_from_co, th_b, ax_b, cand.exit_fraction);
    AlignAndExtractBaseRotation(cand.p0.quat_wxyz, cand.p1.quat_wxyz, cand.rot_angle_01, cand.rot_axis_01);
    AlignAndExtractBaseRotation(cand.p1.quat_wxyz, cand.p2.quat_wxyz, cand.rot_angle_12, cand.rot_axis_12);

    cand.arc_lut_mm[0] = 0.0;
    for (int k = 0; k < 16; ++k) {
        const double ds = BezierIntervalArc(cand.p0.xyz_mm, cand.p1.xyz_mm, cand.p2.xyz_mm, k / 16.0, (k + 1) / 16.0);
        if (!std::isfinite(ds) || ds <= 0.0) return CartesianInterpStatus::NUMERICAL_FAULT;
        cand.arc_lut_mm[k + 1] = cand.arc_lut_mm[k] + ds;
    }
    cand.approx_arc_mm = cand.arc_lut_mm[16];
    const auto st = PlanBoundarySpeeds({0.0, cand.approx_arc_mm, limits.v_start_mm_s, limits.v_end_mm_s,
                                        limits.v_max_mm_s, limits.a_max_mm_s2, limits.j_max_mm_s3}, cand.profile);
    if (st != PlanStatus::OK) return MapPlanStatus(st);
    cand.valid = true;
    out = cand;
    return CartesianInterpStatus::OK;
}

SampleStatus SampleCartesianCornerBlend(const CartesianBlendPlan& plan, double t_s, CartesianSample& out) noexcept {
    if (!plan.valid || !AllFinite3(plan.p0.xyz_mm) || !AllFinite3(plan.p1.xyz_mm) || !AllFinite3(plan.p2.xyz_mm) ||
        !IsUnitQuat(plan.p0.quat_wxyz) || !IsUnitQuat(plan.p1.quat_wxyz) || !IsUnitQuat(plan.p2.quat_wxyz) ||
        !AllFinite3(plan.rot_axis_01) || !AllFinite3(plan.rot_axis_12) ||
        !std::isfinite(plan.rot_angle_01) || plan.rot_angle_01 < 0.0 || plan.rot_angle_01 > kPi + 1e-6 ||
        !std::isfinite(plan.rot_angle_12) || plan.rot_angle_12 < 0.0 || plan.rot_angle_12 > kPi + 1e-6 ||
        !std::isfinite(plan.approx_arc_mm) || plan.approx_arc_mm <= 0.0 ||
        plan.arc_lut_mm[0] != 0.0 || plan.arc_lut_mm[16] != plan.approx_arc_mm) return SampleStatus::INVALID_PLAN;
    for (int k = 0; k < 16; ++k) {
        if (!std::isfinite(plan.arc_lut_mm[k + 1]) || plan.arc_lut_mm[k + 1] <= plan.arc_lut_mm[k]) return SampleStatus::INVALID_PLAN;
    }
    DoubleSScalarSample sc{};
    const auto sst = Sample(plan.profile, t_s, sc);
    if (sst != SampleStatus::OK) return sst;

    const double s_clamped = std::clamp(sc.q, 0.0, plan.approx_arc_mm);
    double u = 0.0;
    if (s_clamped >= plan.approx_arc_mm) {
        u = 1.0;
    } else if (s_clamped > 0.0) {
        int seg = 0;
        for (int k = 0; k < 16; ++k) if (s_clamped >= plan.arc_lut_mm[k]) seg = k;
        double lo = seg / 16.0, hi = (seg + 1) / 16.0;
        const double u_lo = lo, ds_seg = plan.arc_lut_mm[seg + 1] - plan.arc_lut_mm[seg];
        const double s_tol = 1e-14 * std::max(1.0, plan.approx_arc_mm);
        u = (ds_seg > 0.0) ? std::clamp(u_lo + ((s_clamped - plan.arc_lut_mm[seg]) / ds_seg) / 16.0, lo, hi) : lo;
        for (int it = 0; it < 5; ++it) {
            const double err = (plan.arc_lut_mm[seg] + BezierIntervalArc(plan.p0.xyz_mm, plan.p1.xyz_mm, plan.p2.xyz_mm, u_lo, u)) - s_clamped;
            if (std::abs(err) <= s_tol) break;
            if (err > 0.0) hi = u; else lo = u;
            const double g_it = Norm3(BezierDeriv1(plan.p0.xyz_mm, plan.p1.xyz_mm, plan.p2.xyz_mm, u));
            const double cand_u = (g_it > 1e-12) ? (u - err / g_it) : -1.0;
            u = (cand_u > lo && cand_u < hi) ? cand_u : 0.5 * (lo + hi);
        }
    }

    const double u1 = 1.0 - u;
    CartesianSample res{};
    res.path_s_mm = sc.q; res.path_v_mm_s = sc.v; res.path_a_mm_s2 = sc.a;
    if (u <= 0.0) res.pose.xyz_mm = plan.p0.xyz_mm;
    else if (u >= 1.0) res.pose.xyz_mm = plan.p2.xyz_mm;
    else {
        for (int i = 0; i < 3; ++i) {
            const double raw = u1 * u1 * plan.p0.xyz_mm[i] + 2.0 * u * u1 * plan.p1.xyz_mm[i] + u * u * plan.p2.xyz_mm[i];
            const double lo = std::min({plan.p0.xyz_mm[i], plan.p1.xyz_mm[i], plan.p2.xyz_mm[i]});
            const double hi = std::max({plan.p0.xyz_mm[i], plan.p1.xyz_mm[i], plan.p2.xyz_mm[i]});
            res.pose.xyz_mm[i] = std::isfinite(raw) ? std::clamp(raw, lo, hi) : raw;
        }
    }
    const Vec3 bp = BezierDeriv1(plan.p0.xyz_mm, plan.p1.xyz_mm, plan.p2.xyz_mm, u);
    const double g = Norm3(bp);
    if (g <= 1e-12) return SampleStatus::NUMERICAL_FAULT;
    const Vec3 t_hat = Scale3(bp, 1.0 / g);
    const Vec3 bpp{2.0 * (plan.p2.xyz_mm[0] - 2.0 * plan.p1.xyz_mm[0] + plan.p0.xyz_mm[0]),
                   2.0 * (plan.p2.xyz_mm[1] - 2.0 * plan.p1.xyz_mm[1] + plan.p0.xyz_mm[1]),
                   2.0 * (plan.p2.xyz_mm[2] - 2.0 * plan.p1.xyz_mm[2] + plan.p0.xyz_mm[2])};
    const Vec3 bpp_perp = Sub3(bpp, Scale3(t_hat, Dot3(t_hat, bpp)));
    res.linear_vel_mm_s = Scale3(t_hat, sc.v);
    res.linear_acc_mm_s2 = Add3(Scale3(t_hat, sc.a), Scale3(bpp_perp, (sc.v * sc.v) / (g * g)));

    // C-infinity De Casteljau Quadratic SLERP on SO(3) + exact Left-Jacobian base-frame angular velocity
    const Quat4 qa = EvalLieSlerp(plan.p0.quat_wxyz, plan.p1.quat_wxyz, plan.rot_angle_01, plan.rot_axis_01, u);
    Quat4 qb = EvalLieSlerp(plan.p1.quat_wxyz, plan.p2.quat_wxyz, plan.rot_angle_12, plan.rot_axis_12, u);
    double th_ab = 0.0; Vec3 ax_ab{};
    AlignAndExtractBaseRotation(qa, qb, th_ab, ax_ab);
    res.pose.quat_wxyz = EvalLieSlerp(qa, qb, th_ab, ax_ab, u);
    const Vec3 w_a = Scale3(plan.rot_axis_01, plan.rot_angle_01), w_b = Scale3(plan.rot_axis_12, plan.rot_angle_12);
    const Vec3 phi = Scale3(ax_ab, th_ab);
    const Vec3 phi_p = LeftJacInvSO3(ax_ab, th_ab, Sub3(w_b, RodriguesRot(ax_ab, th_ab, w_a)));
    const Vec3 w_du = Add3(LeftJacSO3(ax_ab, u * th_ab, Add3(phi, Scale3(phi_p, u))), RodriguesRot(ax_ab, u * th_ab, w_a));
    res.angular_vel_rad_s = Scale3(w_du, sc.v / g);
    if (!AllFinite3(res.pose.xyz_mm) || !IsUnitQuat(res.pose.quat_wxyz) || !AllFinite3(res.linear_vel_mm_s) ||
        !AllFinite3(res.angular_vel_rad_s) || !AllFinite3(res.linear_acc_mm_s2)) return SampleStatus::NUMERICAL_FAULT;
    out = res;
    return SampleStatus::OK;
}

const char* ToString(CartesianInterpStatus status) noexcept {
    switch (status) {
        case CartesianInterpStatus::OK: return "OK";
        case CartesianInterpStatus::INVALID_POSE: return "INVALID_POSE";
        case CartesianInterpStatus::INVALID_LIMITS: return "INVALID_LIMITS";
        case CartesianInterpStatus::DEGENERATE_ARC: return "DEGENERATE_ARC";
        case CartesianInterpStatus::DEGENERATE_CORNER: return "DEGENERATE_CORNER";
        case CartesianInterpStatus::INFEASIBLE_PROFILE: return "INFEASIBLE_PROFILE";
        case CartesianInterpStatus::NUMERICAL_FAULT: return "NUMERICAL_FAULT";
        default: return "UNKNOWN";
    }
}

}  // namespace robotcore::trajectory
