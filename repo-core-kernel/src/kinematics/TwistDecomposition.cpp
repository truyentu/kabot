#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/TwistDecomposition.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

namespace robotcore::kinematics {
namespace {

constexpr double kEps = 1.0e-10;
constexpr double kPsCap = 1.0e6;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Vec6 = Eigen::Matrix<double, 6, 1>;

bool Bounded(double v, double max_abs) noexcept { return std::isfinite(v) && std::abs(v) <= max_abs; }

template <std::size_t N>
bool BoundedArr(const std::array<double, N>& a, double max_abs) noexcept {
    for (double v : a) if (!Bounded(v, max_abs)) return false;
    return true;
}

bool ValidLinearScale(double s) noexcept { return std::isfinite(s) && s > 0.0 && s <= 1.0e3; }

bool ValidConfig(const TwaConfigPod& c) noexcept {
    if (!Bounded(c.ps_enter, kPsCap) || !Bounded(c.ps_exit, kPsCap) || !Bounded(c.ps_max_cap, kPsCap) ||
        !(c.ps_enter > 0.0) || !(c.ps_exit >= 0.0) || !(c.ps_exit <= c.ps_enter) || !(c.ps_max_cap >= c.ps_enter) ||
        !std::isfinite(c.velocity_scale_min) || !(c.velocity_scale_min >= 0.05) || !(c.velocity_scale_min <= 1.0) ||
        !std::isfinite(c.dls_lambda_max) || !(c.dls_lambda_max >= 0.0) || !(c.dls_lambda_max <= 1.0e3) ||
        !ValidLinearScale(c.linear_scale) || !std::isfinite(c.limit_warning_ratio) ||
        !(c.limit_warning_ratio > 0.0) || !(c.limit_warning_ratio <= 1.0) ||
        !Bounded(c.max_joint_vel_rad_s, 1.0e4) || c.max_joint_vel_rad_s < 0.0 ||
        !BoundedArr(c.joint_limit_weights, 1.0e6) || !BoundedArr(c.singularity_weights, 1.0e6) ||
        !BoundedArr(c.joint_mid_rad, 1.0e6) || !BoundedArr(c.joint_min_rad, 1.0e6) || !BoundedArr(c.joint_max_rad, 1.0e6)) {
        return false;
    }
    for (std::size_t i = 0; i < 6; ++i) {
        if (c.joint_limit_weights[i] < 0.0 || c.singularity_weights[i] < 0.0 ||
            c.joint_min_rad[i] > c.joint_max_rad[i] ||
            c.joint_mid_rad[i] < c.joint_min_rad[i] || c.joint_mid_rad[i] > c.joint_max_rad[i]) {
            return false;
        }
    }
    return true;
}

Mat6 ToScaledMat6(const GeometricJacobian& j, double lin_scale) noexcept {
    Mat6 m;
    for (int r = 0; r < 6; ++r) {
        const double s = (r < 3) ? lin_scale : 1.0;
        for (int c = 0; c < 6; ++c) m(r, c) = j[static_cast<std::size_t>(6 * r + c)] * s;
    }
    return m;
}

Vec6 ToScaledVec6(const std::array<double, 6>& v, double lin_scale) noexcept {
    Vec6 out;
    for (int i = 0; i < 6; ++i) out(i) = v[static_cast<std::size_t>(i)] * ((i < 3) ? lin_scale : 1.0);
    return out;
}

bool ValidProjector6(const GeometricJacobian& p, Mat6& out_p) noexcept {
    if (!BoundedArr(p, 10.0)) return false;
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c) out_p(r, c) = p[static_cast<std::size_t>(6 * r + c)];
    const Mat6 sym_err = out_p - out_p.transpose();
    const Mat6 idem_err = out_p * out_p - out_p;
    return sym_err.lpNorm<Eigen::Infinity>() <= 1.0e-6 && idem_err.lpNorm<Eigen::Infinity>() <= 1.0e-5;
}

}  // namespace

const char* ToString(TwaStatus status) noexcept {
    static const char* const kNames[] = {"OK", "INVALID_INPUT", "DEGENERATE_AXIS", "SINGULAR_UNRECOVERABLE"};
    return static_cast<unsigned>(status) < 4u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
}

TwaStatus ComputeTwistProjector(const std::array<double, 3>& torch_axis, GeometricJacobian& out_proj) noexcept {
    if (!std::isfinite(torch_axis[0]) || !std::isfinite(torch_axis[1]) || !std::isfinite(torch_axis[2])) {
        return TwaStatus::INVALID_INPUT;
    }
    const double s2 = torch_axis[0] * torch_axis[0] + torch_axis[1] * torch_axis[1] + torch_axis[2] * torch_axis[2];
    const double n = std::isfinite(s2) ? std::sqrt(s2) : std::hypot(torch_axis[0], std::hypot(torch_axis[1], torch_axis[2]));
    if (!std::isfinite(n)) return TwaStatus::INVALID_INPUT;
    if (!(n > kEps)) return TwaStatus::DEGENERATE_AXIS;
    const std::array<double, 3> e{torch_axis[0] / n, torch_axis[1] / n, torch_axis[2] / n};
    if (!BoundedArr(e, 2.0)) return TwaStatus::INVALID_INPUT;

    GeometricJacobian t{};
    t[0] = 1.0; t[7] = 1.0; t[14] = 1.0;  // Linear rows 0..2: M_v = I_3
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            t[6 * (r + 3) + (c + 3)] = ((r == c) ? 1.0 : 0.0) - e[r] * e[c];
        }
    }
    out_proj = t;
    return TwaStatus::OK;
}

TwaStatus ComputePsIndex(const GeometricJacobian& jacobian, double linear_scale, double& out_ps) noexcept {
    if (!BoundedArr(jacobian, 1.0e12) || !ValidLinearScale(linear_scale)) return TwaStatus::INVALID_INPUT;
    const Mat6 js = ToScaledMat6(jacobian, linear_scale);
    Eigen::JacobiSVD<Mat6, Eigen::NoQRPreconditioner> svd(js);
    const Vec6 sv = svd.singularValues();
    for (int i = 0; i < 6; ++i) if (!std::isfinite(sv(i))) return TwaStatus::INVALID_INPUT;
    const double sigma1 = sv(0), sigma6 = sv(5);
    if (!(sigma1 >= 1.0e-12)) { out_ps = kPsCap; return TwaStatus::OK; }
    double denom = sigma6;
    for (int i = 1; i < 6; ++i) denom *= sv(i);
    if (!(denom >= 1.0e-15) || !std::isfinite(denom)) { out_ps = kPsCap; return TwaStatus::OK; }
    const double ratio = sigma1 / denom;
    out_ps = (!std::isfinite(ratio) || ratio >= kPsCap * kPsCap) ? kPsCap : std::min(kPsCap, std::sqrt(std::max(0.0, ratio)));
    return TwaStatus::OK;
}

TwaStatus ComputeTwaGradient(const std::array<double, 6>& current_q_rad,
    const std::array<double, 6>& mid_q_rad, const std::array<double, 6>& sing_entry_q_rad,
    const std::array<double, 6>& w_limit, const std::array<double, 6>& k_sing,
    double ps_capped, std::array<double, 6>& out_h) noexcept {
    if (!BoundedArr(current_q_rad, 1.0e6) || !BoundedArr(mid_q_rad, 1.0e6) || !BoundedArr(sing_entry_q_rad, 1.0e6) ||
        !BoundedArr(w_limit, 1.0e6) || !BoundedArr(k_sing, 1.0e6) || !Bounded(ps_capped, kPsCap) || ps_capped < 0.0) {
        return TwaStatus::INVALID_INPUT;
    }
    std::array<double, 6> h{};
    for (std::size_t i = 0; i < 6; ++i) {
        if (w_limit[i] < 0.0 || k_sing[i] < 0.0) return TwaStatus::INVALID_INPUT;
        h[i] = w_limit[i] * (mid_q_rad[i] - current_q_rad[i]) + k_sing[i] * ps_capped * (sing_entry_q_rad[i] - current_q_rad[i]);
        if (!Bounded(h[i], 1.0e15)) return TwaStatus::INVALID_INPUT;
    }
    out_h = h;
    return TwaStatus::OK;
}

TwaStatus SolveDampedLeastSquares(const GeometricJacobian& jacobian, const std::array<double, 6>& twist,
    double lambda, double linear_scale, std::array<double, 6>& out_qdot) noexcept {
    if (!BoundedArr(jacobian, 1.0e12) || !BoundedArr(twist, 1.0e9) || !ValidLinearScale(linear_scale) ||
        !std::isfinite(lambda) || lambda < 0.0 || lambda > 1.0e3) {
        return TwaStatus::INVALID_INPUT;
    }
    const Mat6 js = ToScaledMat6(jacobian, linear_scale);
    const Vec6 ts = ToScaledVec6(twist, linear_scale);
    const Mat6 jjt = js * js.transpose();
    const double det = jjt.determinant();
    if (!std::isfinite(det)) return TwaStatus::INVALID_INPUT;
    const double lam2 = lambda * lambda;
    if (!(det > 1.0e-18) && !(lam2 >= 1.0e-24)) return TwaStatus::SINGULAR_UNRECOVERABLE;
    const Mat6 damped = jjt + lam2 * Mat6::Identity();
    const Eigen::LDLT<Mat6> ldlt(damped);
    if (ldlt.info() != Eigen::Success) return TwaStatus::SINGULAR_UNRECOVERABLE;
    const Vec6 inter = ldlt.solve(ts);
    const Vec6 qd = js.transpose() * inter;
    std::array<double, 6> res{};
    for (int i = 0; i < 6; ++i) {
        if (!Bounded(qd(i), 1.0e12)) return TwaStatus::SINGULAR_UNRECOVERABLE;
        res[static_cast<std::size_t>(i)] = qd(i);
    }
    out_qdot = res;
    return TwaStatus::OK;
}

TwaStatus FindCriticalJoint(const std::array<double, 6>& current_q_rad, const std::array<double, 6>& min_q_rad,
    const std::array<double, 6>& max_q_rad, double warning_ratio, int32_t& out_joint) noexcept {
    if (!BoundedArr(current_q_rad, 1.0e6) || !BoundedArr(min_q_rad, 1.0e6) || !BoundedArr(max_q_rad, 1.0e6) ||
        !std::isfinite(warning_ratio) || !(warning_ratio > 0.0) || !(warning_ratio <= 1.0)) {
        return TwaStatus::INVALID_INPUT;
    }
    for (std::size_t i = 0; i < 6; ++i) if (min_q_rad[i] > max_q_rad[i]) return TwaStatus::INVALID_INPUT;
    int32_t crit = -1;
    double worst = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        const double range = max_q_rad[i] - min_q_rad[i];
        if (range < 1.0e-6) continue;
        const double mid = 0.5 * (max_q_rad[i] + min_q_rad[i]);
        const double ratio = std::abs(current_q_rad[i] - mid) / (0.5 * range);
        if (ratio > warning_ratio && ratio > worst) { worst = ratio; crit = static_cast<int32_t>(i); }
    }
    out_joint = crit;
    return TwaStatus::OK;
}

TwaStatus ResolveTwa(const GeometricJacobian& jacobian, const GeometricJacobian& projector,
    const std::array<double, 6>& desired_twist, const std::array<double, 6>& gradient_h,
    const TwaConfigPod& config, double raw_ps, bool was_singularity_active, TwaResultPod& out_result) noexcept {
    Mat6 t_mat;
    if (!BoundedArr(jacobian, 1.0e12) || !BoundedArr(desired_twist, 1.0e9) || !BoundedArr(gradient_h, 1.0e15) ||
        !ValidConfig(config) || !ValidProjector6(projector, t_mat) || !std::isfinite(raw_ps) || raw_ps < 0.0) {
        return TwaStatus::INVALID_INPUT;
    }
    const double ps = std::min(raw_ps, kPsCap);
    const double ps_vel = std::min(ps, config.ps_max_cap);
    const bool active = (ps > config.ps_enter) || (was_singularity_active && ps >= config.ps_exit);
    double v_scale = 1.0;
    if (active && ps_vel > 0.0) {
        const double ratio = std::clamp(config.ps_enter / ps_vel, 0.0, 1.0);
        v_scale = std::clamp(1.0 - (1.0 - config.velocity_scale_min) * (1.0 - ratio * ratio),
                             config.velocity_scale_min, 1.0);
    }

    const Mat6 js = ToScaledMat6(jacobian, config.linear_scale);
    const Vec6 scaled_tw = ToScaledVec6(desired_twist, config.linear_scale) * v_scale;
    const Mat6 jjt = js * js.transpose();
    const double det = jjt.determinant();
    if (!std::isfinite(det)) return TwaStatus::INVALID_INPUT;

    const bool use_dls = !(std::abs(det) >= 1.0e-10) || (ps >= 1.0e5);
    const double lam2 = config.dls_lambda_max * config.dls_lambda_max;
    if (use_dls && !(lam2 >= 1.0e-24)) return TwaStatus::SINGULAR_UNRECOVERABLE;
    const Mat6 reg = use_dls ? (jjt + lam2 * Mat6::Identity()) : jjt;
    const Eigen::LDLT<Mat6> ldlt(reg);
    if (ldlt.info() != Eigen::Success) return TwaStatus::SINGULAR_UNRECOVERABLE;
    const Mat6 j_pinv = js.transpose() * ldlt.solve(Mat6::Identity());

    Vec6 h_vec;
    for (int i = 0; i < 6; ++i) h_vec(i) = gradient_h[static_cast<std::size_t>(i)];
    const Vec6 task_comp = j_pinv * (t_mat * scaled_tw);
    const Vec6 red_comp = active ? Vec6(j_pinv * ((Mat6::Identity() - t_mat) * (js * h_vec))) : Vec6::Zero();
    Vec6 total = task_comp + red_comp;
    if (config.max_joint_vel_rad_s > 0.0) {
        const double peak = total.lpNorm<Eigen::Infinity>();
        if (peak > config.max_joint_vel_rad_s) {
            const double s = config.max_joint_vel_rad_s / peak;
            total *= s;
            v_scale *= s;
        }
    }

    TwaResultPod res{};
    for (int i = 0; i < 6; ++i) {
        if (!Bounded(total(i), 1.0e12)) return TwaStatus::SINGULAR_UNRECOVERABLE;
        res.joint_delta_or_vel[static_cast<std::size_t>(i)] = total(i);
    }
    res.ps_index = ps;
    res.velocity_scale = v_scale;
    res.singularity_active = active;
    res.dls_fallback_used = use_dls;
    res.valid = true;
    out_result = res;
    return TwaStatus::OK;
}

TwaStatus ComputeSafeTwaVelocity(const GeometricJacobian& jacobian, const std::array<double, 3>& torch_axis,
    const std::array<double, 6>& desired_twist, const std::array<double, 6>& current_q_rad,
    const std::array<double, 6>& sing_entry_q_rad, const TwaConfigPod& config,
    bool was_singularity_active, TwaResultPod& out_result) noexcept {
    if (!ValidConfig(config)) return TwaStatus::INVALID_INPUT;
    GeometricJacobian proj{};
    if (const auto sp = ComputeTwistProjector(torch_axis, proj); sp != TwaStatus::OK) return sp;
    double raw_ps = 0.0;
    if (const auto sps = ComputePsIndex(jacobian, config.linear_scale, raw_ps); sps != TwaStatus::OK) return sps;
    const double ps_grad = std::min(raw_ps, config.ps_max_cap);
    const bool active = (raw_ps > config.ps_enter) || (was_singularity_active && raw_ps >= config.ps_exit);
    std::array<double, 6> h{};
    if (active) {
        if (const auto sg = ComputeTwaGradient(current_q_rad, config.joint_mid_rad, sing_entry_q_rad,
                                               config.joint_limit_weights, config.singularity_weights, ps_grad, h);
            sg != TwaStatus::OK) return sg;
    } else if (!BoundedArr(current_q_rad, 1.0e6) || !BoundedArr(sing_entry_q_rad, 1.0e6)) {
        return TwaStatus::INVALID_INPUT;
    }
    int32_t crit = -1;
    if (const auto sc = FindCriticalJoint(current_q_rad, config.joint_min_rad, config.joint_max_rad,
                                          config.limit_warning_ratio, crit);
        sc != TwaStatus::OK) return sc;
    TwaResultPod res{};
    if (const auto sr = ResolveTwa(jacobian, proj, desired_twist, h, config, raw_ps, was_singularity_active, res);
        sr != TwaStatus::OK) return sr;
    res.critical_joint = crit;
    out_result = res;
    return TwaStatus::OK;
}

}  // namespace robotcore::kinematics
