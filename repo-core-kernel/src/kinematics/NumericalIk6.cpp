#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/NumericalIk6.hpp"
#include "robotcore/kinematics/GeometricJacobian.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::kinematics {
namespace {
using Vec6 = std::array<double, MAX_ROBOT_JOINTS>;
using Vec3 = std::array<double, 3>;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Col6 = Eigen::Matrix<double, 6, 1>;
constexpr double TWO_PI = 2.0 * PI, SO3_TOL = 1.0e-6, DEDUP_Q_TOL = 1.0e-4;
constexpr std::array<double, 12> kWeldSpinAnglesRad{
    0.0, 0.5235987755982988, -0.5235987755982988, 1.0471975511965976, -1.0471975511965976,
    1.5707963267948966, -1.5707963267948966, 2.0943951023931953, -2.0943951023931953,
    2.6179938779914944, -2.6179938779914944, 3.1415926535897932};

template <std::size_t N>
bool AllFinite(const std::array<double, N>& a) noexcept {
    for (double v : a) if (!std::isfinite(v)) return false;
    return true;
}
bool ValidSolverCfg(const NumericalIkConfigPod& c) noexcept {
    return c.max_iterations >= 1u && c.max_iterations <= 2000u &&
           std::isfinite(c.pos_tol_mm) && c.pos_tol_mm > 0.0 && std::isfinite(c.ori_tol_rad) && c.ori_tol_rad > 0.0 &&
           std::isfinite(c.linear_scale_mm) && c.linear_scale_mm > 0.0 &&
           std::isfinite(c.lambda_min) && c.lambda_min > 0.0 && std::isfinite(c.max_step_rad) && c.max_step_rad > 0.0;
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
double MaxOuterReachMm(const RobotKinConfig& cfg, const Vec3& tcp_xyz_mm) noexcept {
    double reach = std::hypot(tcp_xyz_mm[0], std::hypot(tcp_xyz_mm[1], tcp_xyz_mm[2])) + 2.0;
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i)
        reach += std::abs(cfg.dh_table.params[i].a) + std::abs(cfg.dh_table.params[i].d);
    return reach;
}
double ProjectIntoLimits(double q_cand, double q_ref, double q_min, double q_max) noexcept {
    if (!std::isfinite(q_cand)) return std::clamp(q_ref, q_min, q_max);
    if (q_cand >= q_min && q_cand <= q_max) return q_cand;
    const double near_ref = q_ref + std::remainder(q_cand - q_ref, TWO_PI);
    if (std::isfinite(near_ref) && near_ref >= q_min && near_ref <= q_max) return near_ref;
    const double mid = 0.5 * q_min + 0.5 * q_max, near_mid = mid + std::remainder(q_cand - mid, TWO_PI);
    if (std::isfinite(near_mid) && near_mid >= q_min && near_mid <= q_max) return near_mid;
    return std::clamp(q_cand, q_min, q_max);
}
bool ComputeSe3Error(const FkTransform& cur, const FkTransform& tgt, double inv_scale,
                     Col6& out_e, double& out_pos_mm, double& out_ori_rad) noexcept {
    const double dx = tgt[3] - cur[3], dy = tgt[7] - cur[7], dz = tgt[11] - cur[11];
    out_pos_mm = std::hypot(dx, std::hypot(dy, dz));
    if (!std::isfinite(out_pos_mm)) return false;
    out_e(0) = dx * inv_scale; out_e(1) = dy * inv_scale; out_e(2) = dz * inv_scale;
    double R[3][3]{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            R[r][c] = tgt[4 * r] * cur[4 * c] + tgt[4 * r + 1] * cur[4 * c + 1] + tgt[4 * r + 2] * cur[4 * c + 2];
    const double cos_th = std::clamp(0.5 * (R[0][0] + R[1][1] + R[2][2] - 1.0), -1.0, 1.0);
    const double vx = 0.5 * (R[2][1] - R[1][2]), vy = 0.5 * (R[0][2] - R[2][0]), vz = 0.5 * (R[1][0] - R[0][1]);
    const double s = std::hypot(vx, std::hypot(vy, vz)), theta = std::atan2(s, cos_th);
    if (!std::isfinite(theta)) return false;
    out_ori_rad = theta;
    if (s > 1.0e-7) {
        const double k = theta / s;
        out_e(3) = k * vx; out_e(4) = k * vy; out_e(5) = k * vz;
    } else if (cos_th >= 0.0) {
        const double k = 1.0 + (s * s) / 6.0;
        out_e(3) = k * vx; out_e(4) = k * vy; out_e(5) = k * vz;
    } else {
        const double denom = std::max(1.0 - cos_th, 1.0);
        const double d0 = std::max(0.0, (R[0][0] - cos_th) / denom), d1 = std::max(0.0, (R[1][1] - cos_th) / denom);
        const double d2 = std::max(0.0, (R[2][2] - cos_th) / denom);
        double ux = 1.0, uy = 0.0, uz = 0.0;
        if (d0 >= d1 && d0 >= d2 && d0 > 1.0e-12) {
            ux = std::sqrt(d0); uy = 0.5 * (R[0][1] + R[1][0]) / (denom * ux); uz = 0.5 * (R[0][2] + R[2][0]) / (denom * ux);
        } else if (d1 >= d2 && d1 > 1.0e-12) {
            uy = std::sqrt(d1); ux = 0.5 * (R[0][1] + R[1][0]) / (denom * uy); uz = 0.5 * (R[1][2] + R[2][1]) / (denom * uy);
        } else if (d2 > 1.0e-12) {
            uz = std::sqrt(d2); ux = 0.5 * (R[0][2] + R[2][0]) / (denom * uz); uy = 0.5 * (R[1][2] + R[2][1]) / (denom * uz);
        }
        const double un = std::hypot(ux, std::hypot(uy, uz));
        if (un > 1.0e-12) { ux /= un; uy /= un; uz /= un; }
        if (ux * vx + uy * vy + uz * vz < 0.0) { ux = -ux; uy = -uy; uz = -uz; }
        out_e(3) = theta * ux; out_e(4) = theta * uy; out_e(5) = theta * uz;
    }
    return out_e.allFinite();
}

bool RunSugiharaLma(const RobotKinConfig& cfg, const FkTransform& target_tcp, const Vec3& tcp_xyz_mm,
                    const Vec3& tcp_rpy_rad, const Vec6& init_q, const NumericalIkConfigPod& scfg,
                    bool enforce_limits, NumericalIkSolutionPod& sol_out) noexcept {
    const double inv_scale = 1.0 / scfg.linear_scale_mm;
    Vec6 q = init_q;
    if (enforce_limits)
        for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i)
            q[i] = ProjectIntoLimits(q[i], init_q[i], cfg.dh_table.params[i].q_min, cfg.dh_table.params[i].q_max);
    FkTransform cur_tf{}; Col6 e = Col6::Zero(); double pos_mm = 0.0, ori_rad = 0.0;
    if (!ComputeForwardKinematics(cfg, q, tcp_xyz_mm, tcp_rpy_rad, cur_tf) ||
        !ComputeSe3Error(cur_tf, target_tcp, inv_scale, e, pos_mm, ori_rad)) return false;
    double cost = 0.5 * e.squaredNorm(), lambda_reg = scfg.lambda_min;
    for (uint16_t iter = 0; iter < scfg.max_iterations; ++iter) {
        if (pos_mm <= scfg.pos_tol_mm && ori_rad <= scfg.ori_tol_rad) { sol_out = {q, pos_mm, ori_rad, iter, true}; return true; }
        GeometricJacobian jac_raw{};
        if (!ComputeGeometricJacobian(cfg, q, tcp_xyz_mm, tcp_rpy_rad, jac_raw)) return false;
        Mat6 J = Mat6::Zero();
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 6; ++c) {
                J(r, c) = jac_raw[static_cast<std::size_t>(6 * r + c)] * inv_scale;
                J(r + 3, c) = jac_raw[static_cast<std::size_t>(6 * (r + 3) + c)];
            }
        const Mat6 JtJ = J.transpose() * J; const Col6 g = J.transpose() * e;
        bool accepted = false;
        for (int damp_try = 0; damp_try < 4 && !accepted; ++damp_try) {
            Mat6 H = JtJ; H.diagonal().array() += (cost + lambda_reg);
            const Eigen::LDLT<Mat6> ldlt(H);
            if (ldlt.info() != Eigen::Success) { lambda_reg = std::min(lambda_reg * 8.0, 1.0e2); continue; }
            Col6 dq = ldlt.solve(g);
            if (!dq.allFinite()) { lambda_reg = std::min(lambda_reg * 8.0, 1.0e2); continue; }
            const double max_dq = dq.cwiseAbs().maxCoeff();
            if (max_dq > scfg.max_step_rad) dq *= (scfg.max_step_rad / max_dq);
            for (double alpha : {1.0, 0.5, 0.25, 0.125}) {
                Vec6 q_try{};
                for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
                    const double cand = q[i] + alpha * dq(static_cast<Eigen::Index>(i));
                    q_try[i] = enforce_limits
                        ? ProjectIntoLimits(cand, q[i], cfg.dh_table.params[i].q_min, cfg.dh_table.params[i].q_max)
                        : (q[i] + std::remainder(cand - q[i], TWO_PI));
                }
                FkTransform try_tf{}; Col6 try_e = Col6::Zero(); double try_pos = 0.0, try_ori = 0.0;
                if (!ComputeForwardKinematics(cfg, q_try, tcp_xyz_mm, tcp_rpy_rad, try_tf) ||
                    !ComputeSe3Error(try_tf, target_tcp, inv_scale, try_e, try_pos, try_ori)) continue;
                const double try_cost = 0.5 * try_e.squaredNorm();
                if (try_cost < cost || (try_pos <= scfg.pos_tol_mm && try_ori <= scfg.ori_tol_rad)) {
                    q = q_try; e = try_e; pos_mm = try_pos; ori_rad = try_ori; cost = try_cost;
                    lambda_reg = std::max(scfg.lambda_min, lambda_reg * 0.5); accepted = true; break;
                }
            }
            if (!accepted) lambda_reg = std::min(lambda_reg * 6.0, 1.0e2);
        }
        if (!accepted) break;
    }
    if (pos_mm <= scfg.pos_tol_mm && ori_rad <= scfg.ori_tol_rad) { sol_out = {q, pos_mm, ori_rad, scfg.max_iterations, true}; return true; }
    return false;
}

bool ProjectAndVerifyInLimits(const RobotKinConfig& cfg, const FkTransform& target_tcp, const Vec3& tcp_xyz_mm,
                              const Vec3& tcp_rpy_rad, const Vec6& ref_q, const NumericalIkSolutionPod& unc_sol,
                              const NumericalIkConfigPod& scfg, NumericalIkSolutionPod& out) noexcept {
    Vec6 proj_q{};
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i)
        proj_q[i] = ProjectIntoLimits(unc_sol.q[i], ref_q[i], cfg.dh_table.params[i].q_min, cfg.dh_table.params[i].q_max);
    FkTransform tf{}; Col6 e = Col6::Zero(); double pos_mm = 0.0, ori_rad = 0.0;
    if (!ComputeForwardKinematics(cfg, proj_q, tcp_xyz_mm, tcp_rpy_rad, tf) ||
        !ComputeSe3Error(tf, target_tcp, 1.0 / scfg.linear_scale_mm, e, pos_mm, ori_rad) ||
        !(pos_mm <= scfg.pos_tol_mm && ori_rad <= scfg.ori_tol_rad)) return false;
    out = {proj_q, pos_mm, ori_rad, unc_sol.iterations, true};
    return true;
}
double AzimuthSeedJ1(const RobotKinConfig& cfg, const FkTransform& target_tcp) noexcept {
    const auto& d0 = cfg.dh_table.params[0];
    return d0.sign * (std::atan2(target_tcp[7], target_tcp[3]) - d0.theta_offset);
}
ConfigFlags ClassifyPostureFlags(const Vec6& q) noexcept {
    return {(q[0] >= 0.0) ? ShoulderConfig::LEFT : ShoulderConfig::RIGHT,
            (q[2] >= 0.0) ? ElbowConfig::UP : ElbowConfig::DOWN, (q[4] >= 0.0) ? WristConfig::NO_FLIP : WristConfig::FLIP};
}
double SquaredDist6(const Vec6& a, const Vec6& b) noexcept {
    double s = 0.0; for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) { const double d = a[i] - b[i]; s += d * d; } return s;
}
double JointLimitCost6(const RobotKinConfig& cfg, const Vec6& q) noexcept {
    double c = 0.0;
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const double lo = cfg.dh_table.params[i].q_min, hi = cfg.dh_table.params[i].q_max;
        const double half_span = 0.5 * hi - 0.5 * lo, mid = 0.5 * lo + 0.5 * hi;
        if (std::isfinite(half_span) && half_span > 5.0e-10) { const double d = (q[i] - mid) / (2.0 * half_span); c += d * d; }
    }
    return c;
}
}  // namespace

bool IsValidSixRevoluteDhConfig(const RobotKinConfig& config) noexcept {
    if (config.num_joints != MAX_ROBOT_JOINTS || config.dh_table.num_joints != MAX_ROBOT_JOINTS ||
        config.joints.size() != static_cast<std::size_t>(MAX_ROBOT_JOINTS) ||
        config.dh_table.convention != DHConvention::STANDARD_DH) return false;
    for (std::size_t i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const auto& d = config.dh_table.params[i];
        const std::array<double, 7> vals{d.a, d.alpha, d.d, d.theta_offset, d.sign, d.q_min, d.q_max};
        if (!config.joints[i].is_revolute || !AllFinite(vals) || (d.sign != 1.0 && d.sign != -1.0) || !(d.q_min < d.q_max)) return false;
    }
    return true;
}
IKSolverType SelectEffectiveIkSolver(const RobotKinConfig& config) noexcept {
    if (!IsValidSixRevoluteDhConfig(config)) return IKSolverType::AUTO;
    const bool pieper_ok = IsPieperSphericalWristCompatible(config);
    if (config.ik_solver == IKSolverType::ANALYTICAL) return pieper_ok ? IKSolverType::ANALYTICAL : IKSolverType::AUTO;
    if (config.ik_solver == IKSolverType::NUMERICAL) return IKSolverType::NUMERICAL;
    if (config.ik_solver == IKSolverType::AUTO) return pieper_ok ? IKSolverType::ANALYTICAL : IKSolverType::NUMERICAL;
    return IKSolverType::AUTO;
}

PieperIkStatus SolveNumericalIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& seed_q, NumericalIkSolutionPod& out,
    const NumericalIkConfigPod& solver_cfg) noexcept {
    if (!IsValidSixRevoluteDhConfig(config) || !ValidSolverCfg(solver_cfg)) return PieperIkStatus::UNSUPPORTED_GEOMETRY;
    if (!IsValidSO3Transform(target_tcp)) return PieperIkStatus::INVALID_TARGET_POSE;
    if (!AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad)) return PieperIkStatus::INVALID_TCP;
    if (!AllFinite(seed_q)) return PieperIkStatus::INVALID_REFERENCE;
    const double tgt_dist = std::hypot(target_tcp[3], std::hypot(target_tcp[7], target_tcp[11]));
    if (!std::isfinite(tgt_dist) || tgt_dist > MaxOuterReachMm(config, tcp_xyz_mm)) return PieperIkStatus::UNREACHABLE;

    NumericalIkSolutionPod cand{};
    if (RunSugiharaLma(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, seed_q, solver_cfg, true, cand)) { out = cand; return PieperIkStatus::OK; }
    Vec6 flipped = seed_q;
    flipped[3] = ProjectIntoLimits(seed_q[3] + PI, seed_q[3], config.dh_table.params[3].q_min, config.dh_table.params[3].q_max);
    flipped[4] = ProjectIntoLimits(-seed_q[4], seed_q[4], config.dh_table.params[4].q_min, config.dh_table.params[4].q_max);
    flipped[5] = ProjectIntoLimits(seed_q[5] + PI, seed_q[5], config.dh_table.params[5].q_min, config.dh_table.params[5].q_max);
    if (RunSugiharaLma(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, flipped, solver_cfg, true, cand)) { out = cand; return PieperIkStatus::OK; }

    NumericalIkConfigPod unc_cfg = solver_cfg;
    unc_cfg.max_iterations = std::min<uint16_t>(solver_cfg.max_iterations, 45u);
    const std::array<Vec6, 2> unc_seeds{{seed_q, {AzimuthSeedJ1(config, target_tcp), -0.8, 1.0, 0.0, 0.8, 0.0}}};
    bool any_unconstrained = false;
    for (const auto& us : unc_seeds) {
        NumericalIkSolutionPod unc_sol{}, proj_sol{};
        if (RunSugiharaLma(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, us, unc_cfg, false, unc_sol)) {
            any_unconstrained = true;
            if (ProjectAndVerifyInLimits(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, seed_q, unc_sol, solver_cfg, proj_sol)) {
                out = proj_sol; return PieperIkStatus::OK;
            }
        }
    }
    return any_unconstrained ? PieperIkStatus::NO_SOLUTION_IN_LIMITS : PieperIkStatus::UNREACHABLE;
}

PieperIkStatus SolveNumericalIk6MultiBranch(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad, PieperIkSolutionSet& out,
    const std::array<double, MAX_ROBOT_JOINTS>* reference_q, const NumericalIkConfigPod& solver_cfg) noexcept {
    if (!IsValidSixRevoluteDhConfig(config) || !ValidSolverCfg(solver_cfg)) return PieperIkStatus::UNSUPPORTED_GEOMETRY;
    if (!IsValidSO3Transform(target_tcp)) return PieperIkStatus::INVALID_TARGET_POSE;
    if (!AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad)) return PieperIkStatus::INVALID_TCP;
    if (reference_q != nullptr && !AllFinite(*reference_q)) return PieperIkStatus::INVALID_REFERENCE;
    const double tgt_dist = std::hypot(target_tcp[3], std::hypot(target_tcp[7], target_tcp[11]));
    if (!std::isfinite(tgt_dist) || tgt_dist > MaxOuterReachMm(config, tcp_xyz_mm)) return PieperIkStatus::UNREACHABLE;

    const double q0_az = AzimuthSeedJ1(config, target_tcp);
    const double q0_op = AzimuthSeedJ1(config, {1,0,0,-target_tcp[3], 0,1,0,-target_tcp[7], 0,0,1,target_tcp[11], 0,0,0,1});
    std::array<Vec6, 8> seeds{{
        {q0_az, -0.7, 1.0, 0.0, 0.8, 0.0}, {q0_az, -0.7, 1.0, PI, -0.8, PI},
        {q0_az, -1.2, -1.0, 0.0, 0.8, 0.0}, {q0_az, -1.2, -1.0, PI, -0.8, PI},
        {q0_op, 0.7, -1.0, 0.0, 0.8, 0.0}, {q0_op, 0.7, -1.0, PI, -0.8, PI},
        {q0_op, 1.2, 1.0, 0.0, -0.8, 0.0}, {q0_az + 0.5 * PI, -0.5, 0.8, -0.5, 0.6, 0.2}}};
    if (reference_q != nullptr) {
        seeds[0] = *reference_q; seeds[1] = *reference_q;
        seeds[1][3] += PI; seeds[1][4] = -seeds[1][4]; seeds[1][5] += PI;
    }
    PieperIkSolutionSet collected{};
    for (std::size_t s = 0; s < seeds.size() && collected.count < PIEPER_MAX_SOLUTIONS; ++s) {
        Vec6 clamped_seed{};
        for (std::size_t j = 0; j < MAX_ROBOT_JOINTS; ++j)
            clamped_seed[j] = ProjectIntoLimits(seeds[s][j], 0.0, config.dh_table.params[j].q_min, config.dh_table.params[j].q_max);
        NumericalIkSolutionPod nsol{};
        if (RunSugiharaLma(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, clamped_seed, solver_cfg, true, nsol)) {
            bool dup = false;
            for (uint8_t k = 0; k < collected.count; ++k) {
                double max_d = 0.0;
                for (std::size_t j = 0; j < MAX_ROBOT_JOINTS; ++j) max_d = std::max(max_d, std::abs(collected.solutions[k].q[j] - nsol.q[j]));
                if (max_d <= DEDUP_Q_TOL) { dup = true; break; }
            }
            if (!dup) collected.solutions[collected.count++] = {nsol.q, ClassifyPostureFlags(nsol.q), nsol.pos_residual_mm, nsol.ori_residual_rad, true};
        }
    }
    if (collected.count == 0u) {
        NumericalIkConfigPod ucfg = solver_cfg; ucfg.max_iterations = std::min<uint16_t>(solver_cfg.max_iterations, 40u);
        const Vec6 ref_vec = (reference_q != nullptr) ? *reference_q : Vec6{};
        bool any_unc = false;
        for (std::size_t idx : {std::size_t{0}, std::size_t{2}, std::size_t{4}}) {
            NumericalIkSolutionPod unc_sol{}, proj_sol{};
            if (RunSugiharaLma(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, seeds[idx], ucfg, false, unc_sol)) {
                any_unc = true;
                if (ProjectAndVerifyInLimits(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, ref_vec, unc_sol, solver_cfg, proj_sol)) {
                    collected.solutions[collected.count++] = {proj_sol.q, ClassifyPostureFlags(proj_sol.q), proj_sol.pos_residual_mm, proj_sol.ori_residual_rad, true};
                    break;
                }
            }
        }
        if (collected.count == 0u) return any_unc ? PieperIkStatus::NO_SOLUTION_IN_LIMITS : PieperIkStatus::UNREACHABLE;
    }
    if (reference_q != nullptr && collected.count > 1u)
        std::sort(collected.solutions.begin(), collected.solutions.begin() + collected.count,
                  [&](const PieperIkSolution& a, const PieperIkSolution& b) noexcept { return SquaredDist6(a.q, *reference_q) < SquaredDist6(b.q, *reference_q); });
    out = collected;
    return PieperIkStatus::OK;
}

PieperIkStatus SolveWeldingNumericalIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& current_q, WeldingPieperIkResult& out,
    double limit_weight, const NumericalIkConfigPod& solver_cfg) noexcept {
    if (!IsValidSixRevoluteDhConfig(config) || !ValidSolverCfg(solver_cfg)) return PieperIkStatus::UNSUPPORTED_GEOMETRY;
    if (!IsValidSO3Transform(target_tcp)) return PieperIkStatus::INVALID_TARGET_POSE;
    if (!AllFinite(tcp_xyz_mm) || !AllFinite(tcp_rpy_rad)) return PieperIkStatus::INVALID_TCP;
    if (!AllFinite(current_q) || !std::isfinite(limit_weight) || limit_weight < 0.0) return PieperIkStatus::INVALID_REFERENCE;
    const double tgt_dist = std::hypot(target_tcp[3], std::hypot(target_tcp[7], target_tcp[11]));
    if (!std::isfinite(tgt_dist) || tgt_dist > MaxOuterReachMm(config, tcp_xyz_mm)) return PieperIkStatus::UNREACHABLE;

    WeldingPieperIkResult best{}; best.total_cost = std::numeric_limits<double>::infinity();
    PieperIkStatus last_err = PieperIkStatus::UNREACHABLE;
    Vec6 warm_seed = current_q;
    for (double psi : kWeldSpinAnglesRad) {
        FkTransform spun_tf{};
        if (!RotateTargetAroundToolZ(target_tcp, psi, spun_tf)) continue;
        NumericalIkSolutionPod nsol{};
        PieperIkStatus st = SolveNumericalIk6(config, spun_tf, tcp_xyz_mm, tcp_rpy_rad, current_q, nsol, solver_cfg);
        if (st != PieperIkStatus::OK) st = SolveNumericalIk6(config, spun_tf, tcp_xyz_mm, tcp_rpy_rad, warm_seed, nsol, solver_cfg);
        if (st == PieperIkStatus::OK && nsol.valid) {
            warm_seed = nsol.q;
            const double cost = SquaredDist6(nsol.q, current_q) + limit_weight * JointLimitCost6(config, nsol.q);
            if (std::isfinite(cost) && cost < best.total_cost) {
                best.solution = {nsol.q, ClassifyPostureFlags(nsol.q), nsol.pos_residual_mm, nsol.ori_residual_rad, true};
                best.psi_rad = psi; best.total_cost = cost; best.valid = true;
            }
        } else if (st == PieperIkStatus::NO_SOLUTION_IN_LIMITS) last_err = PieperIkStatus::NO_SOLUTION_IN_LIMITS;
    }
    if (!best.valid) return last_err;
    out = best;
    return PieperIkStatus::OK;
}

PieperIkStatus SolveRobotIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad, PieperIkSolutionSet& out,
    const std::array<double, MAX_ROBOT_JOINTS>* reference_q, IKSolverType* out_solver_used) noexcept {
    const IKSolverType eff = SelectEffectiveIkSolver(config);
    if (eff == IKSolverType::ANALYTICAL) {
        if (out_solver_used != nullptr) *out_solver_used = IKSolverType::ANALYTICAL;
        return SolvePieperIk6(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, out, reference_q);
    }
    if (eff == IKSolverType::NUMERICAL) {
        if (out_solver_used != nullptr) *out_solver_used = IKSolverType::NUMERICAL;
        return SolveNumericalIk6MultiBranch(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, out, reference_q);
    }
    return PieperIkStatus::UNSUPPORTED_GEOMETRY;
}
PieperIkStatus SolveWeldingRobotIk6(const RobotKinConfig& config, const FkTransform& target_tcp,
    const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
    const std::array<double, MAX_ROBOT_JOINTS>& current_q, WeldingPieperIkResult& out,
    double limit_weight, IKSolverType* out_solver_used) noexcept {
    const IKSolverType eff = SelectEffectiveIkSolver(config);
    if (eff == IKSolverType::ANALYTICAL) {
        if (out_solver_used != nullptr) *out_solver_used = IKSolverType::ANALYTICAL;
        return SolveWeldingPieperIk6(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, current_q, out, limit_weight);
    }
    if (eff == IKSolverType::NUMERICAL) {
        if (out_solver_used != nullptr) *out_solver_used = IKSolverType::NUMERICAL;
        return SolveWeldingNumericalIk6(config, target_tcp, tcp_xyz_mm, tcp_rpy_rad, current_q, out, limit_weight);
    }
    return PieperIkStatus::UNSUPPORTED_GEOMETRY;
}
}  // namespace robotcore::kinematics
