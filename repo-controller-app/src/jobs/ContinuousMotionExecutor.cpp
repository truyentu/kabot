#include "robotcontroller/jobs/ContinuousMotionExecutor.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/GeometricJacobian.hpp>
#include <robotcore/kinematics/NdofKinematics.hpp>
#include <robotcore/kinematics/TwistDecomposition.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/trajectory/CartesianInterpolator.hpp>
#include <robotcore/trajectory/JointPtp6.hpp>
#include <algorithm>
#include <cmath>

namespace robotcontroller::jobs {
namespace {
constexpr double kStartMatchTol = 1e-6, kTrackPosTol = 1e-4, kSettlePosTol = 1e-11;
constexpr double kIsoT1MaxTcpMmS = 250.0, kShieldVelMargin = 0.999, kShieldAccMargin = 0.995, kMaxOverrideRatePerS = 4.0;
constexpr std::size_t kMaxDiscreteSteps = 200000u;
bool IsFin(double v) noexcept { return std::isfinite(v); }
bool AllFin6(const std::array<double, 6>& a) noexcept { for (double v : a) if (!IsFin(v)) return false; return true; }
double MaxDiff6(const std::array<double, 6>& a, const std::array<double, 6>& b) noexcept {
    double m = 0.0; for (std::size_t i = 0; i < 6; ++i) m = std::max(m, std::fabs(a[i] - b[i])); return m;
}
bool ValidSafety6(const robotcore::safety::SafetyConfig& sc) noexcept {
    if (sc.num_joints != 6 || sc.cycle_ns == 0ULL || sc.cycle_ns > 1000000000ULL) return false;
    if (sc.check_process && (!IsFin(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0)) return false;
    for (int i = 0; i < 6; ++i) if (!IsFin(sc.q_min[i]) || !IsFin(sc.q_max[i]) || sc.q_min[i] >= sc.q_max[i] || !IsFin(sc.qd_max[i]) || sc.qd_max[i] <= 0.0 || !IsFin(sc.qdd_max[i]) || sc.qdd_max[i] <= 0.0) return false;
    return true;
}
bool ValidDiscreteSteps6(const robotcore::safety::SafetyConfig& sc, const DiscreteStepTrajectory& tr) noexcept {
    if (!tr.valid || tr.q_steps.empty() || tr.q_steps.size() > kMaxDiscreteSteps || tr.q_steps.size() != tr.qd_steps.size() || tr.cycle_ns != sc.cycle_ns || !AllFin6(tr.start_q)) return false;
    for (std::size_t j = 0; j < 6; ++j) if (tr.start_q[j] < sc.q_min[j] || tr.start_q[j] > sc.q_max[j]) return false;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; std::array<double, 6> pq = tr.start_q, pqd{};
    for (std::size_t k = 0; k < tr.q_steps.size(); ++k) {
        const auto& q = tr.q_steps[k]; const auto& qd = tr.qd_steps[k];
        for (std::size_t j = 0; j < 6; ++j) {
            if (!IsFin(q[j]) || !IsFin(qd[j]) || q[j] < sc.q_min[j] || q[j] > sc.q_max[j] || std::fabs(qd[j] - (q[j] - pq[j]) / dt_s) > 1e-4 ||
                std::fabs(qd[j]) > kShieldVelMargin * sc.qd_max[j] || std::fabs(qd[j] - pqd[j]) > kShieldAccMargin * sc.qdd_max[j] * dt_s) return false;
        }
        pq = q; pqd = qd;
    }
    for (std::size_t j = 0; j < 6; ++j) if (std::fabs(tr.qd_steps.back()[j]) > kShieldAccMargin * sc.qdd_max[j] * dt_s) return false;
    return true;
}
std::array<double, 4> RotToQuatWxyz(const robotcore::kinematics::FkTransform& tf) noexcept {
    const double r00 = tf[0], r01 = tf[1], r02 = tf[2], r10 = tf[4], r11 = tf[5], r12 = tf[6], r20 = tf[8], r21 = tf[9], r22 = tf[10], tr = r00 + r11 + r22;
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) { const double s = 0.5 / std::sqrt(tr + 1.0); qw = 0.25 / s; qx = (r21 - r12) * s; qy = (r02 - r20) * s; qz = (r10 - r01) * s; }
    else if (r00 > r11 && r00 > r22) { const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22); qw = (r21 - r12) / s; qx = 0.25 * s; qy = (r01 + r10) / s; qz = (r02 + r20) / s; }
    else if (r11 > r22) { const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22); qw = (r02 - r20) / s; qx = (r01 + r10) / s; qy = 0.25 * s; qz = (r12 + r21) / s; }
    else { const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11); qw = (r10 - r01) / s; qx = (r02 + r20) / s; qy = (r12 + r21) / s; qz = 0.25 * s; }
    const double n = std::hypot(std::hypot(qw, qx), std::hypot(qy, qz));
    return (n > 1e-12) ? std::array<double, 4>{qw / n, qx / n, qy / n, qz / n} : std::array<double, 4>{1, 0, 0, 0};
}
bool SolveArm3Dls(const robotcore::kinematics::GeometricJacobian& jac, const std::array<double, 3>& v_mm_s, double lam_m, std::array<double, 6>& out_qd) noexcept {
    double a[3][3]{}; const double l2 = lam_m * lam_m;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
        double s = (r == c) ? l2 : 0.0; for (int k = 0; k < 3; ++k) s += (1e-3 * jac[6 * r + k]) * (1e-3 * jac[6 * c + k]); a[r][c] = s;
    }
    const double c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1], c01 = a[0][2] * a[2][1] - a[0][1] * a[2][2], c02 = a[0][1] * a[1][2] - a[0][2] * a[1][1];
    const double c11 = a[0][0] * a[2][2] - a[0][2] * a[2][0], c12 = a[0][2] * a[1][0] - a[0][0] * a[1][2], c22 = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    const double det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
    if (!IsFin(det) || std::fabs(det) <= 1e-18) return false;
    const double vx = 1e-3 * v_mm_s[0], vy = 1e-3 * v_mm_s[1], vz = 1e-3 * v_mm_s[2], inv = 1.0 / det;
    const double u[3]{(c00 * vx + c01 * vy + c02 * vz) * inv, (c01 * vx + c11 * vy + c12 * vz) * inv, (c02 * vx + c12 * vy + c22 * vz) * inv};
    out_qd = {}; for (int j = 0; j < 3; ++j) for (int r = 0; r < 3; ++r) out_qd[static_cast<std::size_t>(j)] += (1e-3 * jac[6 * r + j]) * u[r];
    return IsFin(out_qd[0]) && IsFin(out_qd[1]) && IsFin(out_qd[2]);
}
bool ComputeSigmaMin6(const robotcore::kinematics::GeometricJacobian& jac, double lin_scale, double& out_sigma) noexcept {
    double a[6][6]{};
    for (int r = 0; r < 6; ++r) {
        const double sr = (r < 3) ? lin_scale : 1.0;
        for (int s = r; s < 6; ++s) {
            const double ss = (s < 3) ? lin_scale : 1.0;
            double acc = 0.0; for (int c = 0; c < 6; ++c) acc += (jac[6 * r + c] * sr) * (jac[6 * s + c] * ss);
            if (!IsFin(acc)) return false;
            a[r][s] = a[s][r] = acc;
        }
    }
    for (int sw = 0; sw < 12; ++sw) {
        double max_off = 0.0;
        for (int p = 0; p < 5; ++p)
            for (int q = p + 1; q < 6; ++q) {
                const double apq = a[p][q]; max_off = std::max(max_off, std::fabs(apq));
                if (std::fabs(apq) <= 1.0e-15) continue;
                const double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0) ? (1.0 / (tau + std::hypot(1.0, tau))) : (-1.0 / (-tau + std::hypot(1.0, tau)));
                const double c = 1.0 / std::hypot(1.0, t), s = t * c;
                a[p][p] -= t * apq; a[q][q] += t * apq; a[p][q] = a[q][p] = 0.0;
                for (int k = 0; k < 6; ++k) {
                    if (k == p || k == q) continue;
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = a[p][k] = c * akp - s * akq; a[k][q] = a[q][k] = s * akp + c * akq;
                }
            }
        if (max_off <= 1.0e-13) break;
    }
    double ev_min = a[0][0], ev_max = a[0][0];
    for (int i = 1; i < 6; ++i) { ev_min = std::min(ev_min, a[i][i]); ev_max = std::max(ev_max, a[i][i]); }
    if (!IsFin(ev_min) || !IsFin(ev_max)) return false;
    out_sigma = (ev_min <= 1.0e-15 * std::max(1.0, ev_max)) ? 0.0 : std::sqrt(ev_min);
    return IsFin(out_sigma);
}
void SampleHermite(const DiscreteStepTrajectory& tr, double dt_s, double tau_s, std::array<double, 6>& out_q, std::array<double, 6>& out_qd, std::array<double, 6>& out_qdd) noexcept {
    const std::size_t n = tr.q_steps.size(); const double tot = static_cast<double>(n) * dt_s, u = std::clamp(tau_s, 0.0, tot) / dt_s;
    const std::size_t k = std::min(n - 1u, static_cast<std::size_t>(u));
    const double s = std::clamp(u - static_cast<double>(k), 0.0, 1.0), s2 = s * s, s3 = s2 * s;
    const auto& q0 = (k == 0u) ? tr.start_q : tr.q_steps[k - 1u]; const auto& q1 = tr.q_steps[k];
    const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0, h10 = s3 - 2.0 * s2 + s, h01 = -2.0 * s3 + 3.0 * s2, h11 = s3 - s2;
    for (std::size_t j = 0; j < 6; ++j) {
        const double v0 = (k == 0u) ? 0.0 : 0.5 * (tr.qd_steps[k - 1u][j] + tr.qd_steps[k][j]), v1 = (k + 1u >= n) ? 0.0 : 0.5 * (tr.qd_steps[k][j] + tr.qd_steps[k + 1u][j]);
        out_q[j] = h00 * q0[j] + h10 * dt_s * v0 + h01 * q1[j] + h11 * dt_s * v1;
        out_qd[j] = ((6.0 * s2 - 6.0 * s) * (q0[j] - q1[j]) + (3.0 * s2 - 4.0 * s + 1.0) * dt_s * v0 + (3.0 * s2 - 2.0 * s) * dt_s * v1) / dt_s;
        out_qdd[j] = ((12.0 * s - 6.0) * (q0[j] - q1[j]) + (6.0 * s - 4.0) * dt_s * v0 + (6.0 * s - 2.0) * dt_s * v1) / (dt_s * dt_s);
    }
}
bool CheckStepCand(const DiscreteStepTrajectory& tr, double tau_base, double tot_s, double dt_s, double alpha_try, bool exact_knot, std::size_t next_idx,
                   const std::array<double, 6>& fb_q, const std::array<double, 6>& fb_qd, const std::array<double, 6>& q_min, const std::array<double, 6>& q_max,
                   const std::array<double, 6>& qd_max, const std::array<double, 6>& qdd_max, double& out_tau, std::array<double, 6>& out_q, std::array<double, 6>& out_qd) noexcept {
    if (!IsFin(alpha_try) || alpha_try < 0.0 || alpha_try > 1.0) return false;
    double tau_c = exact_knot ? ((next_idx >= tr.q_steps.size()) ? tot_s : static_cast<double>(next_idx) * dt_s) : (tau_base + alpha_try * dt_s);
    if (!IsFin(tau_c) || tau_c < tau_base) return false;
    if (tau_c >= tot_s - 1e-13 && alpha_try > 0.0) tau_c = tot_s;
    std::array<double, 6> sq{}, sqd{}, sqdd{}, cqd{};
    if (exact_knot && next_idx >= 1u && next_idx <= tr.q_steps.size()) sq = tr.q_steps[next_idx - 1u]; else SampleHermite(tr, dt_s, tau_c, sq, sqd, sqdd);
    for (std::size_t i = 0; i < 6; ++i) {
        if (!IsFin(sq[i]) || sq[i] < q_min[i] || sq[i] > q_max[i]) return false;
        const double wqd = (sq[i] - fb_q[i]) / dt_s;
        if (!IsFin(wqd) || std::fabs(wqd) > kShieldVelMargin * qd_max[i] || std::fabs(wqd - fb_qd[i]) > kShieldAccMargin * qdd_max[i] * dt_s) return false;
        cqd[i] = wqd;
    }
    out_tau = tau_c; out_q = sq; out_qd = cqd; return true;
}
}  // namespace

MotionStatus ValidateDiscreteTrajectoryForMode(const robotcore::config::RobotPackage& pkg, const DiscreteStepTrajectory& traj, const std::array<double, 6>& current_q, bool is_t1_mode) noexcept {
    const auto& sc = pkg.safety;
    if (!planning::IsArm6Package(pkg) || !ValidSafety6(sc)) return MotionStatus::INVALID_CONFIG;
    if (!ValidDiscreteSteps6(sc, traj) || !AllFin6(current_q) || MaxDiff6(traj.start_q, current_q) > kStartMatchTol) return MotionStatus::INVALID_ARGUMENT;
    if (is_t1_mode && !traj.is_t1_compatible) return MotionStatus::MODE_FORBIDDEN;
    if (!is_t1_mode && !sc.check_process) return MotionStatus::OK;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; robotcore::kinematics::FkTransform prev_fk{};
    if (!planning::ComputePackageFk6(pkg, traj.start_q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, prev_fk)) return MotionStatus::INVALID_ARGUMENT;
    for (const auto& q : traj.q_steps) {
        robotcore::kinematics::FkTransform fk{};
        if (!planning::ComputePackageFk6(pkg, q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return MotionStatus::INVALID_ARGUMENT;
        const double v_tcp = std::hypot(fk[3] - prev_fk[3], std::hypot(fk[7] - prev_fk[7], fk[11] - prev_fk[11])) / dt_s;
        if (!IsFin(v_tcp)) return MotionStatus::INVALID_ARGUMENT;
        if (is_t1_mode && v_tcp > kIsoT1MaxTcpMmS + 1e-5) return MotionStatus::MODE_FORBIDDEN;
        if (sc.check_process && v_tcp > sc.travel_speed_max_mm_s + 1e-5) return MotionStatus::INVALID_ARGUMENT;
        prev_fk = fk;
    }
    return MotionStatus::OK;
}

MotionStatus PlanTwaCartesianJog(const robotcore::config::RobotPackage& pkg, const robotcore::trajectory::JointMotionLimits6& t1_limits,
    const std::array<double, 6>& start_q, double dx_mm, double dy_mm, double dz_mm, double speed_scale, DiscreteStepTrajectory& out_traj, TwaJogDiagnostics* out_diag) {
    const auto& sc = pkg.safety;
    if (!planning::IsArm6Package(pkg) || !ValidSafety6(sc) || !t1_limits.valid) return MotionStatus::INVALID_CONFIG;
    if (!IsFin(dx_mm) || !IsFin(dy_mm) || !IsFin(dz_mm) || !IsFin(speed_scale) || speed_scale <= 0.0 || speed_scale > 1.0) return MotionStatus::INVALID_ARGUMENT;
    if (speed_scale > MotionSimRunner::kManualT1MaxScale) return MotionStatus::MODE_FORBIDDEN;
    for (std::size_t j = 0; j < 6; ++j) if (!IsFin(start_q[j]) || start_q[j] < sc.q_min[j] || start_q[j] > sc.q_max[j]) return MotionStatus::INVALID_ARGUMENT;
    if (std::fabs(dx_mm) > 1.0e5 || std::fabs(dy_mm) > 1.0e5 || std::fabs(dz_mm) > 1.0e5) return MotionStatus::IK_FAILED;
    const bool legacy_dh = planning::IsLegacy6rStandardDh(pkg);
    robotcore::kinematics::FkTransform fk0{};
    if (!planning::ComputePackageFk6(pkg, start_q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk0)) return MotionStatus::IK_FAILED;
    const std::array<double, 3> p0{fk0[3], fk0[7], fk0[11]}, pg{fk0[3] + dx_mm, fk0[7] + dy_mm, fk0[11] + dz_mm};
    double reach = 100.0 + std::hypot(sc.tcp_xyz_mm[0], std::hypot(sc.tcp_xyz_mm[1], sc.tcp_xyz_mm[2]));
    if (legacy_dh) {
        for (const auto& lk : sc.dh) reach += std::fabs(lk.a_mm) + std::fabs(lk.d_mm);
    } else {
        reach += std::hypot(pkg.ndof_urdf.flange_xyz_mm[0], std::hypot(pkg.ndof_urdf.flange_xyz_mm[1], pkg.ndof_urdf.flange_xyz_mm[2]));
        for (uint8_t i = 0; i < pkg.ndof_urdf.arm_dof; ++i) {
            const auto& j = pkg.ndof_urdf.joints[i];
            reach += std::hypot(j.origin_xyz_mm[0], std::hypot(j.origin_xyz_mm[1], j.origin_xyz_mm[2]));
        }
    }
    if (std::hypot(pg[0], std::hypot(pg[1], pg[2])) > reach) return MotionStatus::IK_FAILED;
    const robotcore::safety::SafetyShield shield(sc, planning::BuildPackageSafetyModel(pkg));
    auto shield_pose_ok = [&](const std::array<double, 6>& q) noexcept {
        robotcore::safety::SafetyInput in{}; in.estop_active = false; in.timestamp_ns = in.last_feedback_ns = in.command_ts_ns = 1000000ULL;
        for (std::size_t j = 0; j < 6u; ++j) in.current_q[j] = in.target_q[j] = q[j];
        return shield.Verify(in).verdict == robotcore::safety::Verdict::ACCEPT;
    };
    if (!shield_pose_ok(start_q)) return MotionStatus::SAFETY_REJECTED;
    DiscreteStepTrajectory cand{}; cand.start_q = start_q; cand.cycle_ns = sc.cycle_ns; cand.is_t1_compatible = true; cand.valid = true; TwaJogDiagnostics diag{};
    if (std::hypot(dx_mm, std::hypot(dy_mm, dz_mm)) <= 1e-9) { cand.q_steps.push_back(start_q); cand.qd_steps.push_back({}); out_traj = std::move(cand); if (out_diag) *out_diag = diag; return MotionStatus::OK; }
    const double rel = std::clamp(speed_scale / MotionSimRunner::kManualT1MaxScale, 0.01, 1.0);
    const double tcp_cap = sc.check_process ? std::min(kIsoT1MaxTcpMmS, sc.travel_speed_max_mm_s) : kIsoT1MaxTcpMmS;
    const double v_max = std::max(1.0, 0.80 * tcp_cap * rel), a_max = std::max(15.0, 3.0 * v_max), j_max = std::max(80.0, 10.0 * a_max);
    robotcore::trajectory::MoveLPlan ml{};
    if (robotcore::trajectory::PlanMoveL({p0, RotToQuatWxyz(fk0)}, {pg, RotToQuatWxyz(fk0)}, {0.0, 0.0, v_max, a_max, j_max}, ml) != robotcore::trajectory::CartesianInterpStatus::OK) return MotionStatus::PLAN_FAILED;
    robotcore::kinematics::TwaConfigPod twa_cfg{}; twa_cfg.ps_enter = 3.5; twa_cfg.ps_exit = 2.8; twa_cfg.velocity_scale_min = 0.25; twa_cfg.dls_lambda_max = 0.06;
    for (std::size_t j = 0; j < 6; ++j) { twa_cfg.joint_min_rad[j] = sc.q_min[j]; twa_cfg.joint_max_rad[j] = sc.q_max[j]; twa_cfg.joint_mid_rad[j] = 0.5 * (sc.q_min[j] + sc.q_max[j]); }
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    const double lin_scale_mm = (IsFin(sc.jacobian_linear_scale_mm) && sc.jacobian_linear_scale_mm > 0.0) ? sc.jacobian_linear_scale_mm : 1000.0;
    const std::size_t max_steps = std::clamp<std::size_t>(static_cast<std::size_t>(std::ceil(ml.profile.total_duration / dt_s)) + 6000u, 6000u, 60000u);
    std::array<double, 6> cur_q = start_q, cur_qd{}, sing_entry_q = start_q; robotcore::kinematics::FkTransform cur_fk = fk0;
    double t_ml = 0.0, prev_scale = 1.0; bool was_sing = false, settled = false;
    for (std::size_t step = 0; step < max_steps; ++step) {
        t_ml = std::min(ml.profile.total_duration, t_ml + prev_scale * dt_s);
        robotcore::trajectory::CartesianSample cs{};
        if (robotcore::trajectory::SampleMoveL(ml, t_ml, cs) != robotcore::trajectory::SampleStatus::OK) return MotionStatus::PLAN_FAILED;
        robotcore::kinematics::GeometricJacobian jac{};
        if (!planning::ComputePackageJacobian6(pkg, cur_q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, jac)) return MotionStatus::IK_FAILED;
        const double ex = cs.pose.xyz_mm[0] - cur_fk[3], ey = cs.pose.xyz_mm[1] - cur_fk[7], ez = cs.pose.xyz_mm[2] - cur_fk[11], kp = (t_ml >= ml.profile.total_duration - 1e-12) ? 38.0 : 24.0;
        const bool in_tail = (t_ml >= ml.profile.total_duration - 1e-12);
        if (in_tail && std::hypot(pg[0] - cur_fk[3], std::hypot(pg[1] - cur_fk[7], pg[2] - cur_fk[11])) <= 5.0e-8) {
            bool can_zero = true; for (std::size_t j = 0; j < 6; ++j) if (std::fabs(cur_qd[j]) > std::min(0.65 * sc.qdd_max[j], t1_limits.qdd_max_rad_s2[j]) * dt_s) can_zero = false;
            if (can_zero) { cand.q_steps.push_back(cur_q); cand.qd_steps.push_back({}); settled = true; break; }
        }
        std::array<double, 6> twist{(in_tail ? 0.0 : cs.linear_vel_mm_s[0]) + kp * ex, (in_tail ? 0.0 : cs.linear_vel_mm_s[1]) + kp * ey, (in_tail ? 0.0 : cs.linear_vel_mm_s[2]) + kp * ez, 0.0, 0.0, 0.0};
        const double v_tw = std::hypot(twist[0], std::hypot(twist[1], twist[2]));
        if (v_tw > 0.92 * tcp_cap) { const double s = (0.92 * tcp_cap) / v_tw; twist[0] *= s; twist[1] *= s; twist[2] *= s; }
        const std::array<double, 3> er{0.5 * (cur_fk[4] * fk0[8] - cur_fk[8] * fk0[4] + cur_fk[5] * fk0[9] - cur_fk[9] * fk0[5] + cur_fk[6] * fk0[10] - cur_fk[10] * fk0[6]),
                                       0.5 * (cur_fk[8] * fk0[0] - cur_fk[0] * fk0[8] + cur_fk[9] * fk0[1] - cur_fk[1] * fk0[9] + cur_fk[10] * fk0[2] - cur_fk[2] * fk0[10]),
                                       0.5 * (cur_fk[0] * fk0[4] - cur_fk[4] * fk0[0] + cur_fk[1] * fk0[5] - cur_fk[5] * fk0[1] + cur_fk[2] * fk0[6] - cur_fk[6] * fk0[2])};
        std::array<double, 6> cmd_qd{};
        if (legacy_dh) {
            for (std::size_t a = 0; a < 3; ++a) twist[3u + a] = was_sing ? 0.0 : std::clamp(10.0 * er[a], -0.8, 0.8);
            robotcore::kinematics::TwaResultPod twa{};
            if (robotcore::kinematics::ComputeSafeTwaVelocity(jac, {cur_fk[2], cur_fk[6], cur_fk[10]}, twist, cur_q, sing_entry_q, twa_cfg, was_sing, twa) != robotcore::kinematics::TwaStatus::OK) return MotionStatus::IK_FAILED;
            if (!was_sing && twa.singularity_active) sing_entry_q = cur_q;
            was_sing = twa.singularity_active; prev_scale = twa.velocity_scale; cmd_qd = twa.joint_delta_or_vel;
            if (twa.singularity_active) {
                const double stw = in_tail ? 1.0 : twa.velocity_scale;
                if (!SolveArm3Dls(jac, {twist[0] * stw, twist[1] * stw, twist[2] * stw}, 0.015, cmd_qd)) return MotionStatus::IK_FAILED;
                twa.dls_fallback_used = true;
            }
            diag.max_ps_index = std::max(diag.max_ps_index, twa.ps_index); diag.min_velocity_scale = std::min(diag.min_velocity_scale, twa.velocity_scale);
            if (twa.singularity_active) ++diag.singularity_steps;
            if (twa.dls_fallback_used) ++diag.dls_steps;
        } else {
            double sv_min = 0.0;
            if (!ComputeSigmaMin6(jac, 1.0 / lin_scale_mm, sv_min)) return MotionStatus::IK_FAILED;
            if (sv_min < 0.065) {
                const std::array<double, 11> cur_q11{cur_q[0], cur_q[1], cur_q[2], cur_q[3], cur_q[4], cur_q[5]};
                if (robotcore::kinematics::ComputeNdofHomogeneousTaskSigmaMin(pkg.ndof_urdf, cur_q11, sc.tcp_xyz_mm, sc.tcp_rpy_rad, lin_scale_mm, sv_min) != robotcore::kinematics::NdofStatus::OK || !IsFin(sv_min)) return MotionStatus::IK_FAILED;
            }
            if (sc.check_singularity && sv_min < sc.sigma_min_threshold) return MotionStatus::SAFETY_REJECTED;
            const bool sing_active = (sv_min < 0.05) || (was_sing && sv_min <= 0.06);
            was_sing = sing_active;
            const double eff_v_scale = sing_active ? std::clamp(sv_min / 0.05, 0.25, 1.0) : 1.0;
            if (sing_active) {
                const double stw = in_tail ? 1.0 : eff_v_scale;
                if (!SolveArm3Dls(jac, {twist[0] * stw, twist[1] * stw, twist[2] * stw}, 0.015, cmd_qd)) return MotionStatus::IK_FAILED;
                ++diag.singularity_steps; ++diag.dls_steps;
            } else {
                for (std::size_t a = 0; a < 3; ++a) twist[3u + a] = std::clamp(15.0 * er[a], -1.2, 1.2);
                if (robotcore::kinematics::SolveDampedLeastSquares(jac, twist, 1.0e-6, 1.0 / lin_scale_mm, cmd_qd) != robotcore::kinematics::TwaStatus::OK) return MotionStatus::IK_FAILED;
            }
            diag.max_ps_index = std::max(diag.max_ps_index, 1.0 / std::max(sv_min, 1.0e-6));
            diag.min_velocity_scale = std::min(diag.min_velocity_scale, eff_v_scale);
            prev_scale = eff_v_scale;
        }
        double v_ratio = 1.0; for (std::size_t j = 0; j < 6; ++j) if (std::fabs(cmd_qd[j]) > 0.50 * sc.qd_max[j]) v_ratio = std::min(v_ratio, (0.50 * sc.qd_max[j]) / std::fabs(cmd_qd[j]));
        std::array<double, 6> next_qd{}, next_q{};
        if (legacy_dh) {
            for (std::size_t j = 0; j < 6; ++j) {
                const double max_dqd = std::min(0.65 * sc.qdd_max[j], t1_limits.qdd_max_rad_s2[j]) * dt_s;
                next_qd[j] = cur_qd[j] + std::clamp(cmd_qd[j] * v_ratio - cur_qd[j], -max_dqd, max_dqd); next_q[j] = cur_q[j] + next_qd[j] * dt_s;
                if (next_q[j] < sc.q_min[j] || next_q[j] > sc.q_max[j]) return MotionStatus::PLAN_FAILED;
            }
        } else {
            double a_ratio = 1.0;
            for (std::size_t j = 0; j < 6; ++j) {
                const double max_dqd = std::min(0.65 * sc.qdd_max[j], t1_limits.qdd_max_rad_s2[j]) * dt_s;
                const double dqd = std::fabs(cmd_qd[j] * v_ratio - cur_qd[j]);
                if (dqd > max_dqd && dqd > 1.0e-12) a_ratio = std::min(a_ratio, max_dqd / dqd);
            }
            for (std::size_t j = 0; j < 6; ++j) {
                const double max_dqd = std::min(0.65 * sc.qdd_max[j], t1_limits.qdd_max_rad_s2[j]) * dt_s;
                next_qd[j] = cur_qd[j] + std::clamp((cmd_qd[j] * v_ratio - cur_qd[j]) * a_ratio, -max_dqd, max_dqd); next_q[j] = cur_q[j] + next_qd[j] * dt_s;
                if (next_q[j] < sc.q_min[j] || next_q[j] > sc.q_max[j]) return MotionStatus::PLAN_FAILED;
            }
            // Matches achieved next_qd = v_ratio * a_ratio * cmd_qd from rest so MoveL clock t_ml stays synchronized without lag.
            prev_scale = std::clamp(std::min(prev_scale, v_ratio * a_ratio), 0.05, 1.0);
        }
        robotcore::kinematics::FkTransform next_fk{};
        if (!planning::ComputePackageFk6(pkg, next_q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, next_fk)) return MotionStatus::IK_FAILED;
        const double step_v = std::hypot(next_fk[3] - cur_fk[3], std::hypot(next_fk[7] - cur_fk[7], next_fk[11] - cur_fk[11])) / dt_s;
        if (step_v > tcp_cap) return MotionStatus::PLAN_FAILED;
        diag.max_tcp_speed_mm_s = std::max(diag.max_tcp_speed_mm_s, step_v);
        diag.max_wrist_step_rad = std::max({diag.max_wrist_step_rad, std::fabs(next_q[3] - cur_q[3]), std::fabs(next_q[5] - cur_q[5])});
        cur_q = next_q; cur_qd = next_qd; cur_fk = next_fk; cand.q_steps.push_back(cur_q); cand.qd_steps.push_back(cur_qd);
    }
    if (!settled) return MotionStatus::IK_FAILED;
    const std::size_t chk_stride = std::min<std::size_t>(16u, std::max<std::size_t>(1u, cand.q_steps.size() / 16u));
    for (std::size_t k = 0; k < cand.q_steps.size(); k += chk_stride) if (!shield_pose_ok(cand.q_steps[k])) return MotionStatus::SAFETY_REJECTED;
    if (!cand.q_steps.empty() && !shield_pose_ok(cand.q_steps.back())) return MotionStatus::SAFETY_REJECTED;
    out_traj = std::move(cand); if (out_diag) *out_diag = diag; return MotionStatus::OK;
}

MotionStatus BuildResumedDiscreteTrajectory(const robotcore::config::RobotPackage& pkg, const robotcore::trajectory::JointMotionLimits6& lim,
    const DiscreteStepTrajectory& src, const std::array<double, 6>& paused_q, std::size_t resume_step_idx, bool is_t1_mode, DiscreteStepTrajectory& out_traj) {
    if (!ValidSafety6(pkg.safety) || !ValidDiscreteSteps6(pkg.safety, src) || !AllFin6(paused_q)) return MotionStatus::INVALID_ARGUMENT;
    const std::size_t r_idx = std::min(resume_step_idx, src.q_steps.size() - 1u);
    const auto q_rejoin = src.q_steps[r_idx]; const double dt_s = static_cast<double>(src.cycle_ns) * 1.0e-9;
    DiscreteStepTrajectory rem{}; rem.start_q = paused_q; rem.cycle_ns = src.cycle_ns; rem.is_t1_compatible = is_t1_mode; rem.valid = true; auto q_cur = paused_q;
    if (MaxDiff6(paused_q, q_rejoin) > 1e-9) {
        robotcore::trajectory::JointPtp6Plan br{};
        if (robotcore::trajectory::PlanJointPtp6(lim, {paused_q, q_rejoin, is_t1_mode ? 0.25 : 0.80}, br) != robotcore::trajectory::Ptp6PlanStatus::OK) return MotionStatus::PLAN_FAILED;
        for (uint64_t s = 1; s <= br.num_steps; ++s) {
            robotcore::trajectory::JointPtp6Sample smp{};
            if (robotcore::trajectory::SampleJointPtp6(br, std::min(br.total_duration, static_cast<double>(s) * dt_s), smp) != robotcore::trajectory::SampleStatus::OK) return MotionStatus::PLAN_FAILED;
            std::array<double, 6> qd{}; for (std::size_t j = 0; j < 6; ++j) qd[j] = (smp.q[j] - q_cur[j]) / dt_s;
            rem.q_steps.push_back(smp.q); rem.qd_steps.push_back(qd); q_cur = smp.q;
        }
        std::array<double, 6> sj_qd{}; for (std::size_t j = 0; j < 6; ++j) sj_qd[j] = (q_rejoin[j] - q_cur[j]) / dt_s;
        rem.q_steps.push_back(q_rejoin); rem.qd_steps.push_back(sj_qd); rem.q_steps.push_back(q_rejoin); rem.qd_steps.push_back({}); q_cur = q_rejoin;
    }
    ContinuousMotionExecutor tail{};
    if (tail.Init(pkg.safety, src, q_cur, 0.0, static_cast<double>(r_idx + 1u) * dt_s) != robotcore::rt::TrackerStatus::OK) return MotionStatus::PLAN_FAILED;
    std::array<double, 6> fqd{};
    for (std::size_t step = 0; step < src.q_steps.size() + 4000u && !tail.IsFinished(); ++step) {
        robotcore::rt::TrackerStepOutput so{};
        if (tail.Step(q_cur, fqd, 1.0, so) != robotcore::rt::TrackerStatus::OK) return MotionStatus::PLAN_FAILED;
        rem.q_steps.push_back(so.target_q); rem.qd_steps.push_back(so.target_qd); q_cur = so.target_q; fqd = so.target_qd;
    }
    if (!tail.IsFinished() || rem.q_steps.size() > kMaxDiscreteSteps) return MotionStatus::PLAN_FAILED;
    out_traj = std::move(rem); return MotionStatus::OK;
}

robotcore::rt::TrackerStatus ContinuousMotionExecutor::Init(const robotcore::safety::SafetyConfig& safety_cfg,
    DiscreteStepTrajectory traj, const std::array<double, 6>& start_q_rad, double initial_override, double initial_tau_s) noexcept {
    if (!IsFin(initial_override) || initial_override < 0.0 || initial_override > 1.0 || !IsFin(initial_tau_s) || initial_tau_s < 0.0) return robotcore::rt::TrackerStatus::INVALID_OVERRIDE;
    if (!ValidSafety6(safety_cfg)) return robotcore::rt::TrackerStatus::INVALID_CONFIG;
    if (!ValidDiscreteSteps6(safety_cfg, traj)) return robotcore::rt::TrackerStatus::INVALID_PLAN;
    const double dt_s = static_cast<double>(safety_cfg.cycle_ns) * 1.0e-9, tot_s = static_cast<double>(traj.q_steps.size()) * dt_s;
    if (initial_tau_s > tot_s + 1e-12) return robotcore::rt::TrackerStatus::INVALID_PLAN;
    std::array<double, 6> ref_q = traj.start_q, d1{}, d2{};
    if (initial_tau_s > 0.0) SampleHermite(traj, dt_s, std::min(tot_s, initial_tau_s), ref_q, d1, d2);
    for (int i = 0; i < 6; ++i) if (!IsFin(start_q_rad[i]) || !IsFin(ref_q[i]) || start_q_rad[i] < safety_cfg.q_min[i] || start_q_rad[i] > safety_cfg.q_max[i]) return robotcore::rt::TrackerStatus::INVALID_FEEDBACK;
    if (MaxDiff6(start_q_rad, ref_q) > kStartMatchTol) return robotcore::rt::TrackerStatus::START_MISMATCH;
    ContinuousMotionExecutor cand{};
    for (int i = 0; i < 6; ++i) { cand.q_min_[i] = safety_cfg.q_min[i]; cand.q_max_[i] = safety_cfg.q_max[i]; cand.qd_max_[i] = safety_cfg.qd_max[i]; cand.qdd_max_[i] = safety_cfg.qdd_max[i]; }
    cand.dt_s_ = dt_s; cand.total_duration_s_ = tot_s; cand.tau_s_ = std::min(tot_s, initial_tau_s); cand.expected_q_ = start_q_rad; cand.end_q_ = traj.q_steps.back();
    cand.alpha_ = initial_override; cand.lockstep_ = (initial_override == 1.0 && initial_tau_s == 0.0); cand.traj_ = std::move(traj); cand.initialized_ = true; *this = std::move(cand);
    return robotcore::rt::TrackerStatus::OK;
}

robotcore::rt::TrackerStatus ContinuousMotionExecutor::Step(const std::array<double, 6>& fb_q_rad,
    const std::array<double, 6>& fb_qd_rad_s, double target_override, robotcore::rt::TrackerStepOutput& out) noexcept {
    if (!initialized_) return robotcore::rt::TrackerStatus::NOT_INITIALIZED;
    if (faulted_) return robotcore::rt::TrackerStatus::FAULTED;
    if (!IsFin(target_override) || target_override < 0.0 || target_override > 1.0) { faulted_ = true; return robotcore::rt::TrackerStatus::INVALID_OVERRIDE; }
    for (int i = 0; i < 6; ++i) {
        if (!IsFin(fb_q_rad[i]) || !IsFin(fb_qd_rad_s[i]) || fb_q_rad[i] < q_min_[i] || fb_q_rad[i] > q_max_[i] || std::fabs(fb_qd_rad_s[i]) > qd_max_[i] + 1e-6) { faulted_ = true; return robotcore::rt::TrackerStatus::INVALID_FEEDBACK; }
        if (std::fabs(fb_q_rad[i] - expected_q_[i]) > kTrackPosTol || std::fabs(fb_qd_rad_s[i] - expected_qd_[i]) > std::max(1e-3, 0.25 * qdd_max_[i] * dt_s_)) { faulted_ = true; return robotcore::rt::TrackerStatus::FEEDBACK_DIVERGED; }
    }
    if (target_override != 1.0) lockstep_ = false;
    if (tau_s_ >= total_duration_s_) {
        bool can_zero = true;
        for (int i = 0; i < 6; ++i) {
            const double w = (end_q_[i] - fb_q_rad[i]) / dt_s_;
            if (!IsFin(w) || std::fabs(w) > kShieldVelMargin * qd_max_[i] || std::fabs(w - fb_qd_rad_s[i]) > kShieldAccMargin * qdd_max_[i] * dt_s_) { faulted_ = true; return robotcore::rt::TrackerStatus::NUMERICAL_FAULT; }
            if (std::fabs(end_q_[i] - fb_q_rad[i]) > kSettlePosTol) can_zero = false;
        }
        robotcore::rt::TrackerStepOutput res{end_q_, {}, total_duration_s_, 0.0, can_zero, true};
        if (!can_zero) for (int i = 0; i < 6; ++i) res.target_qd[i] = (end_q_[i] - fb_q_rad[i]) / dt_s_;
        tau_s_ = total_duration_s_; alpha_ = 0.0; expected_q_ = res.target_q; expected_qd_ = res.target_qd; finished_ = can_zero;
        out = res; return robotcore::rt::TrackerStatus::OK;
    }
    if (target_override == 0.0) {
        bool hold_ok = true; for (int i = 0; i < 6; ++i) if (std::fabs(fb_qd_rad_s[i]) > 0.90 * qdd_max_[i] * dt_s_) { hold_ok = false; break; }
        if (hold_ok) { alpha_ = 0.0; expected_q_ = fb_q_rad; expected_qd_.fill(0.0); out = {fb_q_rad, {}, tau_s_, 0.0, false, true}; return robotcore::rt::TrackerStatus::OK; }
    }
    std::array<double, 6> cur_q{}, cur_qd{}, cur_qdd{}; SampleHermite(traj_, dt_s_, tau_s_, cur_q, cur_qd, cur_qdd);
    double alpha_cand = alpha_;
    if (target_override != alpha_) {
        double max_da = kMaxOverrideRatePerS * dt_s_; const double a_ref = std::max(alpha_, target_override);
        for (int i = 0; i < 6; ++i) {
            const double vp = std::fabs(cur_qd[i]), avail = std::max(0.004 * qdd_max_[i], 0.985 * qdd_max_[i] - std::fabs(cur_qdd[i]) * a_ref * a_ref);
            if (vp > 1e-9) max_da = std::min(max_da, (avail * dt_s_) / vp);
        }
        alpha_cand = std::clamp(alpha_ + std::clamp(target_override - alpha_, -max_da, max_da), 0.0, 1.0);
    }
    const bool use_lock = (lockstep_ && alpha_cand == 1.0); const std::size_t next_idx = nominal_idx_ + 1u;
    double chosen_tau = tau_s_, chosen_alpha = alpha_cand; std::array<double, 6> cq{}, cqd{};
    if (!CheckStepCand(traj_, tau_s_, total_duration_s_, dt_s_, alpha_cand, use_lock, next_idx, fb_q_rad, fb_qd_rad_s, q_min_, q_max_, qd_max_, qdd_max_, chosen_tau, cq, cqd)) {
        lockstep_ = false; double safe_a = -1.0, dc = 0.02;
        for (int i = 0; i < 6; ++i) if (std::fabs(fb_qd_rad_s[i]) > 1e-6) dc = std::min(dc, (0.45 * qdd_max_[i] * dt_s_) / std::fabs(fb_qd_rad_s[i]));
        for (double anc : {alpha_, std::clamp(alpha_ - dc, 0.0, 1.0), std::clamp(alpha_ + dc, 0.0, 1.0), std::clamp(alpha_ * 0.98, 0.0, 1.0), std::clamp(alpha_ * 1.02, 0.0, 1.0), 0.0})
            if (CheckStepCand(traj_, tau_s_, total_duration_s_, dt_s_, anc, false, 0u, fb_q_rad, fb_qd_rad_s, q_min_, q_max_, qd_max_, qdd_max_, chosen_tau, cq, cqd)) { safe_a = anc; break; }
        if (safe_a < 0.0) { faulted_ = true; return robotcore::rt::TrackerStatus::NUMERICAL_FAULT; }
        double bad_a = alpha_cand; chosen_alpha = safe_a;
        for (int it = 0; it < 12; ++it) {
            const double mid = 0.5 * (chosen_alpha + bad_a); double mt = tau_s_; std::array<double, 6> mq{}, mqd{};
            if (CheckStepCand(traj_, tau_s_, total_duration_s_, dt_s_, mid, false, 0u, fb_q_rad, fb_qd_rad_s, q_min_, q_max_, qd_max_, qdd_max_, mt, mq, mqd))
                { chosen_alpha = mid; chosen_tau = mt; cq = mq; cqd = mqd; } else bad_a = mid;
        }
    } else if (use_lock) { nominal_idx_ = next_idx; }
    tau_s_ = chosen_tau; alpha_ = chosen_alpha; expected_q_ = cq; expected_qd_ = cqd;
    out = {cq, cqd, chosen_tau, chosen_alpha, false, true}; return robotcore::rt::TrackerStatus::OK;
}
void ContinuousMotionExecutor::Reset() noexcept { *this = ContinuousMotionExecutor{}; }
std::size_t ContinuousMotionExecutor::RemainingStepIndex() const noexcept {
    return (!initialized_ || traj_.q_steps.empty() || dt_s_ <= 0.0) ? 0u : std::min(traj_.q_steps.size() - 1u, static_cast<std::size_t>(std::max(0.0, tau_s_ / dt_s_)));
}
}  // namespace robotcontroller::jobs
