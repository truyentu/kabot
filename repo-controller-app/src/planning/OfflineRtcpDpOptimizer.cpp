#include "robotcontroller/planning/OfflineRtcpDpOptimizer.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/GeometricJacobian.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <robotcore/kinematics/WeldTorchOrientation.hpp>
#include <robotcore/kinematics/WristSingularityHandler.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/trajectory/DoubleSScalar.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
namespace robotcontroller::planning { namespace {
constexpr double kPi = 3.14159265358979323846, kRadToDeg = 180.0 / kPi, kIsoT1MaxTcpMmS = 250.0;
constexpr std::size_t kMaxSteps = 200000u;
using robotcore::kinematics::FkTransform;
constexpr FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const std::array<double, 3>& a, double cap = 1.0e6) noexcept { return Fin(a[0]) && Fin(a[1]) && Fin(a[2]) && std::hypot(a[0], std::hypot(a[1], a[2])) <= cap; }
double EvalQuinticC2(double y0, double y1, double h, double d0, double d1, double f) noexcept {
    const double f3 = f * f * f, f4 = f3 * f, f5 = f4 * f;
    return y0 + h * d0 * (f - 6.0 * f3 + 8.0 * f4 - 3.0 * f5) + h * d1 * (-4.0 * f3 + 7.0 * f4 - 3.0 * f5) + (y1 - y0) * (10.0 * f3 - 15.0 * f4 + 6.0 * f5);
}
bool ValidSafetyBounds8(const robotcore::config::RobotPackage& pkg) noexcept {
    const auto& sc = pkg.safety;
    if (!pkg.motion.has_jerk_limits || !sc.kinematics_configured || sc.num_joints != 8 || sc.num_external_axes != 2 || sc.cycle_ns == 0ULL || sc.cycle_ns > 1000000000ULL || sc.stale_command_ns == 0ULL || sc.stale_feedback_ns == 0ULL || !Fin3(sc.tcp_xyz_mm) || !Fin3(sc.tcp_rpy_rad, 100.0)) return false;
    if (sc.check_cartesian && (!Fin(sc.workspace_x_min) || !Fin(sc.workspace_x_max) || sc.workspace_x_min >= sc.workspace_x_max || !Fin(sc.workspace_y_min) || !Fin(sc.workspace_y_max) || sc.workspace_y_min >= sc.workspace_y_max || !Fin(sc.workspace_z_min) || !Fin(sc.workspace_z_max) || sc.workspace_z_min >= sc.workspace_z_max)) return false;
    if (sc.check_process && (!Fin(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0 || !Fin(sc.torch_angle_max_deg) || sc.torch_angle_max_deg <= 0.0 || !Fin3(sc.work_normal, 1.0e3) || std::hypot(sc.work_normal[0], std::hypot(sc.work_normal[1], sc.work_normal[2])) <= 1.0e-9)) return false;
    if (sc.check_singularity && (!Fin(sc.sigma_min_threshold) || sc.sigma_min_threshold <= 0.0 || !Fin(sc.jacobian_linear_scale_mm) || sc.jacobian_linear_scale_mm <= 0.0)) return false;
    for (std::size_t u = 0; u < 8u; ++u) if (!Fin(sc.q_min[u]) || !Fin(sc.q_max[u]) || sc.q_min[u] >= sc.q_max[u] || !Fin(sc.qd_max[u]) || sc.qd_max[u] <= 0.0 || !Fin(sc.qdd_max[u]) || sc.qdd_max[u] <= 0.0 || !Fin(pkg.motion.all_max_jerk_rad_s3[u]) || pkg.motion.all_max_jerk_rad_s3[u] <= 0.0) return false;
    return true;
}
bool ValidDpConfig(const DpRtcpOptimizerConfig& c) noexcept {
    return c.local_e1_steps >= 1 && c.local_e1_steps <= 15 && c.local_e2_steps >= 1 && c.local_e2_steps <= 15 && c.coarse_e1_steps >= 1 && c.coarse_e1_steps <= 15 && c.coarse_e2_steps >= 1 && c.coarse_e2_steps <= 15 &&
           Fin(c.local_e1_half_span_rad) && c.local_e1_half_span_rad >= 0.0 && c.local_e1_half_span_rad <= kPi && Fin(c.local_e2_half_span_rad) && c.local_e2_half_span_rad >= 0.0 && c.local_e2_half_span_rad <= kPi &&
           Fin(c.w_joint_motion) && c.w_joint_motion >= 0.0 && Fin(c.w_ext_motion) && c.w_ext_motion >= 0.0 && Fin(c.w_gravity) && c.w_gravity >= 0.0 && Fin(c.w_singularity) && c.w_singularity >= 0.0 &&
           Fin(c.w_joint_limits) && c.w_joint_limits >= 0.0 && Fin(c.w_start_bias) && c.w_start_bias >= 0.0 && Fin(c.wrist_flip_penalty) && c.wrist_flip_penalty >= 0.0 &&
           Fin(c.max_gravity_deviation_deg) && c.max_gravity_deviation_deg >= 0.0 && c.max_gravity_deviation_deg <= 180.0 && Fin(c.standoff_mm) && c.standoff_mm >= 0.0 && c.standoff_mm <= 200.0 && c.max_dp_knots >= 2u && c.max_dp_knots <= 32u && c.crater_dwell_steps <= 2000u;
}
bool CheckPoseFkSafety(const robotcore::safety::SafetyConfig& sc, const FkTransform& fk) noexcept {
    for (int i = 0; i < 12; ++i) if (!Fin(fk[static_cast<std::size_t>(i)])) return false;
    if (sc.check_cartesian && (fk[3] < sc.workspace_x_min || fk[3] > sc.workspace_x_max || fk[7] < sc.workspace_y_min || fk[7] > sc.workspace_y_max || fk[11] < sc.workspace_z_min || fk[11] > sc.workspace_z_max)) return false;
    if (!sc.check_process) return true;
    const double wn = std::hypot(sc.work_normal[0], std::hypot(sc.work_normal[1], sc.work_normal[2])), ux = sc.work_normal[0] / wn, uy = sc.work_normal[1] / wn, uz = sc.work_normal[2] / wn;
    return std::atan2(std::hypot(fk[6] * uz - fk[10] * uy, std::hypot(fk[10] * ux - fk[2] * uz, fk[2] * uy - fk[6] * ux)), fk[2] * ux + fk[6] * uy + fk[10] * uz) * kRadToDeg <= sc.torch_angle_max_deg * (1.0 - 1.0e-6);
}
bool ComputeSigmaMinSi(const robotcore::config::RobotPackage& pkg, const std::array<double, 6>& q, double& out_sigma) noexcept {
    robotcore::kinematics::GeometricJacobian jac{};
    if (!robotcore::kinematics::ComputeGeometricJacobian(pkg.kinematics, q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac)) return false;
    const double inv_lin = (pkg.safety.jacobian_linear_scale_mm > 0.0) ? (1.0 / pkg.safety.jacobian_linear_scale_mm) : 1.0e-3;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 6; ++c) jac[static_cast<std::size_t>(6 * r + c)] *= inv_lin;
    std::array<double, 36> g{}; double tr = 0.0;
    for (int r = 0; r < 6; ++r) { for (int c = 0; c < 6; ++c) for (int k = 0; k < 6; ++k) g[static_cast<std::size_t>(6 * r + c)] += jac[static_cast<std::size_t>(6 * r + k)] * jac[static_cast<std::size_t>(6 * c + k)]; tr += g[static_cast<std::size_t>(7 * r)]; }
    for (int sw = 0; sw < 10; ++sw) {
        double max_off = 0.0;
        for (int p = 0; p < 5; ++p) for (int qi = p + 1; qi < 6; ++qi) {
            const double gpq = g[static_cast<std::size_t>(6 * p + qi)]; max_off = std::max(max_off, std::fabs(gpq)); if (std::fabs(gpq) <= 1.0e-18) continue;
            const double phi = 0.5 * std::atan2(2.0 * gpq, g[static_cast<std::size_t>(7 * p)] - g[static_cast<std::size_t>(7 * qi)]), c = std::cos(phi), s = std::sin(phi);
            for (int k = 0; k < 6; ++k) { const double rp = g[static_cast<std::size_t>(6 * p + k)], rq = g[static_cast<std::size_t>(6 * qi + k)]; g[static_cast<std::size_t>(6 * p + k)] = c * rp + s * rq; g[static_cast<std::size_t>(6 * qi + k)] = -s * rp + c * rq; }
            for (int k = 0; k < 6; ++k) { const double cpv = g[static_cast<std::size_t>(6 * k + p)], cqv = g[static_cast<std::size_t>(6 * k + qi)]; g[static_cast<std::size_t>(6 * k + p)] = c * cpv + s * cqv; g[static_cast<std::size_t>(6 * k + qi)] = -s * cpv + c * cqv; }
        }
        if (max_off <= 1.0e-14 * std::max(1.0, tr)) break;
    }
    double l_min = g[0]; for (int i = 0; i < 6; ++i) { if (!Fin(g[static_cast<std::size_t>(7 * i)])) return false; l_min = std::min(l_min, g[static_cast<std::size_t>(7 * i)]); }
    return Fin(l_min) && (out_sigma = std::sqrt(std::max(0.0, l_min)), true);
}
double LimitMarginPenalty(double q, double q_min, double q_max) noexcept {
    const double span = q_max - q_min, d = (span <= 1.0e-6) ? 0.0 : (std::fabs(q - 0.5 * (q_min + q_max)) / (0.5 * span)); return (d <= 0.80) ? 0.0 : ((d - 0.80) / 0.20) * ((d - 0.80) / 0.20) * 5.0;
}
double TrueUpwardGravityDeg(const FkTransform& w2wp, const std::array<double, 3>& n_wp) noexcept {
    return std::atan2(std::hypot(w2wp[0] * n_wp[0] + w2wp[1] * n_wp[1] + w2wp[2] * n_wp[2], w2wp[4] * n_wp[0] + w2wp[5] * n_wp[1] + w2wp[6] * n_wp[2]), w2wp[8] * n_wp[0] + w2wp[9] * n_wp[1] + w2wp[10] * n_wp[2]) * kRadToDeg;
}
bool SolveNearestInLimitIk(const robotcore::config::RobotPackage& pkg, bool is_analytical, const FkTransform& target_tcp, const std::array<double, 6>& seed6, double max_step_rad, std::array<double, 6>& out_q) noexcept {
    if (!is_analytical) {
        robotcore::kinematics::NumericalIkSolutionPod nsol{};
        if (robotcore::kinematics::SolveNumericalIk6(pkg.kinematics, target_tcp, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, seed6, nsol) == robotcore::kinematics::PieperIkStatus::OK && nsol.valid) {
            double mx = 0.0; bool ok = true; for (std::size_t j = 0; j < 6u; ++j) { if (!Fin(nsol.q[j]) || nsol.q[j] < pkg.safety.q_min[j] || nsol.q[j] > pkg.safety.q_max[j]) { ok = false; break; } mx = std::max(mx, std::fabs(nsol.q[j] - seed6[j])); }
            if (ok && mx <= max_step_rad) { out_q = nsol.q; return true; }
        }
        if (max_step_rad <= 0.50) return false;
    }
    robotcore::kinematics::PieperIkSolutionSet sols{};
    const auto st = is_analytical ? robotcore::kinematics::SolvePieperIk6(pkg.kinematics, target_tcp, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, sols, &seed6) : robotcore::kinematics::SolveRobotIk6(pkg.kinematics, target_tcp, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, sols, &seed6);
    if (st != robotcore::kinematics::PieperIkStatus::OK || sols.count == 0u) return false;
    double best_d2 = std::numeric_limits<double>::infinity(); bool found = false;
    for (uint8_t b = 0; b < sols.count; ++b) {
        if (!sols.solutions[b].valid) continue;
        double d2 = 0.0, mx = 0.0; bool ok = true; for (std::size_t j = 0; j < 6u; ++j) { const double qv = sols.solutions[b].q[j]; if (!Fin(qv) || qv < pkg.safety.q_min[j] || qv > pkg.safety.q_max[j]) { ok = false; break; } const double dq = qv - seed6[j]; d2 += dq * dq; mx = std::max(mx, std::fabs(dq)); }
        if (ok && mx <= max_step_rad && d2 < best_d2) { best_d2 = d2; out_q = sols.solutions[b].q; found = true; }
    }
    return found;
}
}  // namespace

jobs::MotionStatus OptimizeRtcpWeldPathDp(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_cfg, const std::vector<std::array<double, 3>>& seam_points_wp_mm,
    const std::array<double, 3>& seam_normal_wp, const welding::WeaveConfig& weave, const std::array<double, 11>& start_q11, double travel_speed_mm_s, bool is_t1_mode, RtcpWeldPlanOutput& out_plan,
    const DpRtcpOptimizerConfig& dp_cfg, DpRtcpPlanDiagnostics* out_diag, const ValidatedSceneView* optional_scene, uint64_t now_ns, const CollisionCheckConfig& col_cfg, const std::vector<std::array<double, 3>>* optional_point_normals_wp) {
    out_plan = RtcpWeldPlanOutput{}; if (out_diag != nullptr) *out_diag = DpRtcpPlanDiagnostics{};
    const auto& sc = pkg.safety; robotcore::kinematics::PositionerConfigPod chk{};
    const auto eff_ik = robotcore::kinematics::SelectEffectiveIkSolver(pkg.kinematics);
    if (!BuildPositionerConfigFromPackage(pkg, chk) || !ValidSafetyBounds8(pkg) || (eff_ik != robotcore::kinematics::IKSolverType::ANALYTICAL && eff_ik != robotcore::kinematics::IKSolverType::NUMERICAL)) return jobs::MotionStatus::INVALID_CONFIG;
    if (!ValidDpConfig(dp_cfg) || tool.tcp_id.empty() || tool.frame_id != "base" || !Fin3(tool.tcp_xyz_mm) || !Fin3(tool.tcp_rpy_rad, 100.0) || seam_points_wp_mm.size() < 2u || seam_points_wp_mm.size() > 256u ||
        !Fin(travel_speed_mm_s) || travel_speed_mm_s <= 0.0 || (optional_point_normals_wp != nullptr && optional_point_normals_wp->size() != seam_points_wp_mm.size())) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (std::size_t a = 0; a < 3u; ++a) if (std::fabs(tool.tcp_xyz_mm[a] - sc.tcp_xyz_mm[a]) > 1.0e-6 || std::fabs(tool.tcp_rpy_rad[a] - sc.tcp_rpy_rad[a]) > 1.0e-6) return jobs::MotionStatus::INVALID_ARGUMENT;

    auto eff_pos = pos_cfg;
    eff_pos.e1.q_min_rad = std::max(eff_pos.e1.q_min_rad, sc.q_min[6]); eff_pos.e1.q_max_rad = std::min(eff_pos.e1.q_max_rad, sc.q_max[6]);
    eff_pos.e2.q_min_rad = std::max(eff_pos.e2.q_min_rad, sc.q_min[7]); eff_pos.e2.q_max_rad = std::min(eff_pos.e2.q_max_rad, sc.q_max[7]);
    std::array<double, 16> wp_inv{}; double wp_err = 1.0; robotcore::kinematics::PositionerFkResultPod pfk_mid{};
    if (!Fin(eff_pos.e1.q_min_rad) || !Fin(eff_pos.e1.q_max_rad) || eff_pos.e1.q_min_rad >= eff_pos.e1.q_max_rad || !Fin(eff_pos.e2.q_min_rad) || !Fin(eff_pos.e2.q_max_rad) ||
        eff_pos.e2.q_min_rad >= eff_pos.e2.q_max_rad || !adapters::VerifyRigidTransformAndInverse(eff_pos.workpiece_mount, wp_inv, wp_err) ||
        robotcore::kinematics::ComputePositionerFk(eff_pos, 0.5 * (eff_pos.e1.q_min_rad + eff_pos.e1.q_max_rad), 0.5 * (eff_pos.e2.q_min_rad + eff_pos.e2.q_max_rad), pfk_mid, true) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::INVALID_ARGUMENT;
    const double n_len = std::hypot(seam_normal_wp[0], std::hypot(seam_normal_wp[1], seam_normal_wp[2]));
    if (!Fin3(seam_normal_wp, 10.0) || std::fabs(n_len - 1.0) > 1.0e-2) return jobs::MotionStatus::INVALID_ARGUMENT;
    const std::array<double, 3> n_wp_def{seam_normal_wp[0] / n_len, seam_normal_wp[1] / n_len, seam_normal_wp[2] / n_len};
    for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); if (!Fin(start_q11[u]) || (j >= 8 && start_q11[u] != 0.0) || (j < 8 && (start_q11[u] < sc.q_min[u] || start_q11[u] > sc.q_max[u]))) return jobs::MotionStatus::INVALID_ARGUMENT; }
    const double proc_cap = sc.check_process ? sc.travel_speed_max_mm_s : 1.0e9, max_tcp = is_t1_mode ? std::min(proc_cap, kIsoT1MaxTcpMmS) : proc_cap;
    if (travel_speed_mm_s > max_tcp) return (is_t1_mode && travel_speed_mm_s > kIsoT1MaxTcpMmS) ? jobs::MotionStatus::MODE_FORBIDDEN : jobs::MotionStatus::SAFETY_REJECTED;
    if (const auto wv_st = welding::ValidateWeaveConfig(weave, travel_speed_mm_s, sc, is_t1_mode); wv_st != welding::WeldStatus::OK)
        return (wv_st == welding::WeldStatus::MODE_FORBIDDEN) ? jobs::MotionStatus::MODE_FORBIDDEN : ((wv_st == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED) ? (is_t1_mode ? jobs::MotionStatus::MODE_FORBIDDEN : jobs::MotionStatus::SAFETY_REJECTED) : jobs::MotionStatus::INVALID_ARGUMENT);

    std::vector<std::array<double, 3>> pts, v_norms; std::vector<double> cum_s;
    for (std::size_t idx = 0; idx < seam_points_wp_mm.size(); ++idx) {
        const auto& p = seam_points_wp_mm[idx]; if (!Fin3(p, 1.0e5)) return jobs::MotionStatus::INVALID_ARGUMENT;
        std::array<double, 3> nv = n_wp_def;
        if (optional_point_normals_wp != nullptr) { const auto& rn = (*optional_point_normals_wp)[idx]; const double rl = std::hypot(rn[0], std::hypot(rn[1], rn[2])); if (!Fin3(rn, 10.0) || std::fabs(rl - 1.0) > 1.0e-2) return jobs::MotionStatus::INVALID_ARGUMENT; nv = {rn[0] / rl, rn[1] / rl, rn[2] / rl}; }
        if (!pts.empty() && std::hypot(p[0] - pts.back()[0], std::hypot(p[1] - pts.back()[1], p[2] - pts.back()[2])) <= 1.0e-6) continue;
        cum_s.push_back(pts.empty() ? 0.0 : cum_s.back() + std::hypot(p[0] - pts.back()[0], std::hypot(p[1] - pts.back()[1], p[2] - pts.back()[2]))); pts.push_back(p); v_norms.push_back(nv);
    }
    if (pts.size() < 2u || cum_s.back() <= 1.0e-3) return jobs::MotionStatus::INVALID_ARGUMENT;
    const double total_len = cum_s.back(), dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    std::vector<robotcore::kinematics::SeamFramePod> v_sf(pts.size()); std::vector<robotcore::kinematics::WeldTorchPosePod> v_tp(pts.size());
    if (robotcore::kinematics::BuildSeamFramesFromPath(pts.data(), v_norms.data(), pts.size(), v_sf.data(), v_sf.size()) != robotcore::kinematics::TorchOrientStatus::OK) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        if (robotcore::kinematics::ApplySeamFrameTorchAngles(v_sf[i], {}, v_tp[i]) != robotcore::kinematics::TorchOrientStatus::OK) return jobs::MotionStatus::INVALID_ARGUMENT;
        if (i > 0u) { const auto& qa = v_tp[i - 1u].quat_wxyz; auto& qb = v_tp[i].quat_wxyz; if (qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3] < 0.0) for (double& v : qb) v = -v; }
    }
    std::vector<std::array<double, 3>> dp_ds(pts.size()), dn_ds(pts.size()); std::vector<std::array<double, 4>> dq_ds(pts.size());
    for (std::size_t i = 0; i < pts.size(); ++i) {
        const std::size_t lo = (i == 0u) ? 0u : (i - 1u), hi = (i + 1u < pts.size()) ? (i + 1u) : (pts.size() - 1u); const double spn = std::max(1.0e-6, cum_s[hi] - cum_s[lo]);
        for (std::size_t a = 0; a < 3u; ++a) { dp_ds[i][a] = (pts[hi][a] - pts[lo][a]) / spn; dn_ds[i][a] = (v_norms[hi][a] - v_norms[lo][a]) / spn; }
        for (std::size_t a = 0; a < 4u; ++a) dq_ds[i][a] = (v_tp[hi].quat_wxyz[a] - v_tp[lo].quat_wxyz[a]) / spn;
    }

    auto eff_sc = sc; eff_sc.strictness = robotcore::safety::Strictness::HARD_REJECT;
    if (is_t1_mode && eff_sc.check_process) eff_sc.travel_speed_max_mm_s = std::min(eff_sc.travel_speed_max_mm_s, kIsoT1MaxTcpMmS);
    const bool is_analytical = (eff_ik == robotcore::kinematics::IKSolverType::ANALYTICAL);

    auto sample_seam_wp = [&](double s_mm, double standoff_z_mm, bool apply_weave, std::array<double, 3>& out_n, FkTransform& out_wp_tf) noexcept -> bool {
        const double sc_mm = std::clamp(s_mm, 0.0, total_len); std::size_t sg = 0; while (sg + 2u < pts.size() && cum_s[sg + 1u] < sc_mm) ++sg;
        const double ds = std::max(1.0e-9, cum_s[sg + 1u] - cum_s[sg]), f = std::clamp((sc_mm - cum_s[sg]) / ds, 0.0, 1.0), uf = f * f * f * (10.0 - 15.0 * f + 6.0 * f * f);
        std::array<double, 3> p_wp{}, n_i{}; std::array<double, 4> q_wp{};
        for (std::size_t a = 0; a < 3u; ++a) { p_wp[a] = EvalQuinticC2(pts[sg][a], pts[sg + 1u][a], ds, dp_ds[sg][a], dp_ds[sg + 1u][a], f); n_i[a] = EvalQuinticC2(v_norms[sg][a], v_norms[sg + 1u][a], ds, dn_ds[sg][a], dn_ds[sg + 1u][a], f); }
        for (std::size_t a = 0; a < 4u; ++a) q_wp[a] = EvalQuinticC2(v_tp[sg].quat_wxyz[a], v_tp[sg + 1u].quat_wxyz[a], ds, dq_ds[sg][a], dq_ds[sg + 1u][a], f);
        const double nn = std::hypot(n_i[0], std::hypot(n_i[1], n_i[2])), qn = std::hypot(std::hypot(q_wp[0], q_wp[1]), std::hypot(q_wp[2], q_wp[3]));
        if (!Fin(nn) || nn <= 1.0e-6 || !Fin(qn) || qn <= 1.0e-6) return false;
        out_n = {n_i[0] / nn, n_i[1] / nn, n_i[2] / nn}; q_wp = {q_wp[0] / qn, q_wp[1] / qn, q_wp[2] / qn, q_wp[3] / qn};
        for (int a = 0; a < 3; ++a) p_wp[a] += standoff_z_mm * out_n[a];
        if (apply_weave && weave.pattern != welding::WeavePattern::NONE && weave.amplitude_mm > 1.0e-9 && weave.wavelength_mm > 1.0e-6) {
            const double w = std::max(1.0e-3, std::min(0.25 * total_len, 0.5 * weave.wavelength_mm)), r = std::clamp(std::min(sc_mm, total_len - sc_mm) / w, 0.0, 1.0), env = r * r * r * (10.0 - 15.0 * r + 6.0 * r * r), ph = 2.0 * kPi * (sc_mm / weave.wavelength_mm);
            double dy = std::sin(ph), dx = (weave.pattern == welding::WeavePattern::CIRCULAR) ? 0.35 * (1.0 - std::cos(ph)) : ((weave.pattern == welding::WeavePattern::FIGURE8) ? weave.figure8_ratio * std::sin(2.0 * ph) : ((weave.pattern == welding::WeavePattern::CRESCENT) ? 0.25 * std::sin(ph) * std::sin(ph) : 0.0));
            if (weave.pattern == welding::WeavePattern::TRIANGULAR || weave.pattern == welding::WeavePattern::LINEAR) dy = (8.0 / (kPi * kPi)) * (std::sin(ph) - (1.0 / 9.0) * std::sin(3.0 * ph));
            for (int a = 0; a < 3; ++a) p_wp[a] += weave.amplitude_mm * env * (dy * (v_sf[sg].binormal[a] + uf * (v_sf[sg + 1u].binormal[a] - v_sf[sg].binormal[a])) + dx * (v_sf[sg].tangent[a] + uf * (v_sf[sg + 1u].tangent[a] - v_sf[sg].tangent[a])));
        }
        return robotcore::kinematics::PoseToFkTransform(p_wp[0], p_wp[1], p_wp[2], q_wp[0], q_wp[1], q_wp[2], q_wp[3], out_wp_tf);
    };

    const std::size_t n_knots = std::clamp<std::size_t>(std::max<std::size_t>(4u, pts.size()), 2u, dp_cfg.max_dp_knots), max_ext = is_analytical ? 7u : 5u;
    const double nom_seg_dt = std::max(dt_s, (total_len / static_cast<double>(n_knots - 1u)) / std::max(1.0, std::min(travel_speed_mm_s, max_tcp)));
    robotcore::kinematics::PositionerIkConfigPod pos_ik_cfg{}; pos_ik_cfg.e1_max_vel_rad_s = sc.qd_max[6]; pos_ik_cfg.e2_max_vel_rad_s = sc.qd_max[7];
    const std::array<double, 6> ref6{start_q11[0], start_q11[1], start_q11[2], start_q11[3], start_q11[4], start_q11[5]};
    std::vector<std::vector<DpKnotSolution>> grids(n_knots);
    std::array<double, 6> rolling_seed = ref6; double seed_e1 = start_q11[6], seed_e2 = start_q11[7], track_e1 = seed_e1, track_e2 = seed_e2;

    for (std::size_t m = 0; m < n_knots; ++m) {
        const double s_m = total_len * (static_cast<double>(m) / static_cast<double>(n_knots - 1u));
        std::array<double, 3> n_m{}; FkTransform wp_tf{}; if (!sample_seam_wp(s_m, 0.0, false, n_m, wp_tf)) return jobs::MotionStatus::IK_FAILED;
        struct ExtCand { double e1, e2, grav_deg; }; std::vector<ExtCand> ext_cands;
        auto push_ext = [&](double e1, double e2) {
            e1 = std::clamp(e1, eff_pos.e1.q_min_rad, eff_pos.e1.q_max_rad); e2 = std::clamp(e2, eff_pos.e2.q_min_rad, eff_pos.e2.q_max_rad);
            for (const auto& ex : ext_cands) if (std::hypot(ex.e1 - e1, ex.e2 - e2) < 1.5e-3) return;
            robotcore::kinematics::PositionerFkResultPod pfk{}; if (robotcore::kinematics::ComputePositionerFk(eff_pos, e1, e2, pfk, true) != robotcore::kinematics::PositionerStatus::OK) return;
            const double g_deg = TrueUpwardGravityDeg(pfk.world_to_workpiece, n_m); if (Fin(g_deg) && g_deg <= dp_cfg.max_gravity_deviation_deg) ext_cands.push_back({e1, e2, g_deg});
        };
        robotcore::kinematics::PositionerIkSolutionPod cstep{};
        if (m == 0u) { if (robotcore::kinematics::SolvePositionerGravityBest(eff_pos, n_m, track_e1, track_e2, pos_ik_cfg, cstep) == robotcore::kinematics::PositionerStatus::OK) { track_e1 = cstep.e1_rad; track_e2 = cstep.e2_rad; push_ext(track_e1, track_e2); } }
        else { const int sub_n = std::clamp(static_cast<int>(std::ceil(nom_seg_dt / 0.005)), 1, 120); for (int s = 0; s < sub_n; ++s) if (robotcore::kinematics::SolveConstrainedPositionerStep(eff_pos, n_m, track_e1, track_e2, nom_seg_dt / sub_n, pos_ik_cfg, cstep) == robotcore::kinematics::PositionerStatus::OK) { track_e1 = cstep.e1_rad; track_e2 = cstep.e2_rad; } push_ext(track_e1, track_e2); }
        robotcore::kinematics::PositionerGravitySolutionsPod gsols{};
        const bool has_gsols = (robotcore::kinematics::SolvePositionerGravityAnalytical(eff_pos, n_m, {0.0, 0.0, -1.0}, gsols) == robotcore::kinematics::PositionerStatus::OK);
        if (has_gsols) for (uint32_t gi = 0; gi < gsols.count; ++gi) for (double w2 : {0.0, -2.0 * kPi, 2.0 * kPi}) { const double ce2 = gsols.solutions[gi].e2_rad + w2; if (ce2 >= eff_pos.e2.q_min_rad && ce2 <= eff_pos.e2.q_max_rad) push_ext(gsols.solutions[gi].e1_rad, ce2); }
        push_ext(0.0, 0.0); push_ext(seed_e1, seed_e2);
        const std::size_t pin_cnt = std::min<std::size_t>(ext_cands.size(), 3u);
        if (has_gsols) for (uint32_t gi = 0; gi < gsols.count; ++gi) for (int i1 = 0; i1 < dp_cfg.local_e1_steps; ++i1) for (int i2 = 0; i2 < dp_cfg.local_e2_steps; ++i2) {
            const double o1 = (dp_cfg.local_e1_steps == 1) ? 0.0 : (-dp_cfg.local_e1_half_span_rad + 2.0 * dp_cfg.local_e1_half_span_rad * i1 / (dp_cfg.local_e1_steps - 1));
            const double o2 = (dp_cfg.local_e2_steps == 1) ? 0.0 : (-dp_cfg.local_e2_half_span_rad + 2.0 * dp_cfg.local_e2_half_span_rad * i2 / (dp_cfg.local_e2_steps - 1));
            push_ext(gsols.solutions[gi].e1_rad + o1, gsols.solutions[gi].e2_rad + o2);
        }
        for (int i1 = 0; i1 < dp_cfg.coarse_e1_steps; ++i1) for (int i2 = 0; i2 < dp_cfg.coarse_e2_steps; ++i2) {
            const double e1 = (dp_cfg.coarse_e1_steps == 1) ? (0.5 * (eff_pos.e1.q_min_rad + eff_pos.e1.q_max_rad)) : (eff_pos.e1.q_min_rad + (eff_pos.e1.q_max_rad - eff_pos.e1.q_min_rad) * i1 / (dp_cfg.coarse_e1_steps - 1));
            const double e2 = (dp_cfg.coarse_e2_steps == 1) ? (0.5 * (eff_pos.e2.q_min_rad + eff_pos.e2.q_max_rad)) : (eff_pos.e2.q_min_rad + (eff_pos.e2.q_max_rad - eff_pos.e2.q_min_rad) * i2 / (dp_cfg.coarse_e2_steps - 1));
            push_ext(e1, e2);
        }
        if (ext_cands.size() > pin_cnt) std::sort(ext_cands.begin() + static_cast<std::ptrdiff_t>(pin_cnt), ext_cands.end(), [&](const ExtCand& a, const ExtCand& b) { return (a.grav_deg + 1.5 * std::hypot(a.e1 - track_e1, a.e2 - track_e2)) < (b.grav_deg + 1.5 * std::hypot(b.e1 - track_e1, b.e2 - track_e2)); });
        if (ext_cands.size() > max_ext) ext_cands.resize(max_ext);

        for (std::size_t ei = 0; ei < ext_cands.size(); ++ei) {
            const auto& ec = ext_cands[ei]; FkTransform base_tf{};
            if (robotcore::kinematics::TransformWorkpiecePoseToRobotBase(eff_pos, kId4, wp_tf, ec.e1, ec.e2, base_tf) != robotcore::kinematics::PositionerStatus::OK) continue;
            std::vector<double> spins{-kPi / 4.0, 0.0, kPi / 4.0}; robotcore::kinematics::WeldingPieperIkResult wik{};
            if (ei == 0u && robotcore::kinematics::SolveWeldingRobotIk6(pkg.kinematics, base_tf, sc.tcp_xyz_mm, sc.tcp_rpy_rad, rolling_seed, wik, 0.1) == robotcore::kinematics::PieperIkStatus::OK && wik.valid && std::none_of(spins.begin(), spins.end(), [&](double p) { return std::fabs(std::remainder(p - wik.psi_rad, 2.0 * kPi)) < 1.0e-3; })) spins.push_back(wik.psi_rad);
            for (double psi : spins) {
                FkTransform rot_tf{}; if (!robotcore::kinematics::RotateTargetAroundToolZ(base_tf, psi, rot_tf)) continue;
                robotcore::kinematics::PieperIkSolutionSet sols{};
                if (is_analytical) { if (robotcore::kinematics::SolvePieperIk6(pkg.kinematics, rot_tf, sc.tcp_xyz_mm, sc.tcp_rpy_rad, sols, &rolling_seed) != robotcore::kinematics::PieperIkStatus::OK) continue; }
                else { robotcore::kinematics::NumericalIkSolutionPod nsol{}; if (robotcore::kinematics::SolveNumericalIk6(pkg.kinematics, rot_tf, sc.tcp_xyz_mm, sc.tcp_rpy_rad, rolling_seed, nsol) == robotcore::kinematics::PieperIkStatus::OK && nsol.valid) { sols.solutions[0] = {nsol.q, {}, nsol.pos_residual_mm, nsol.ori_residual_rad, true}; sols.count = 1u; } else if (m == 0u) { (void)robotcore::kinematics::SolveRobotIk6(pkg.kinematics, rot_tf, sc.tcp_xyz_mm, sc.tcp_rpy_rad, sols, &rolling_seed); } }
                for (uint8_t b = 0; b < sols.count; ++b) {
                    if (!sols.solutions[b].valid) continue;
                    const auto& q6 = sols.solutions[b].q; bool in_lim = true; for (std::size_t j = 0; j < 6u; ++j) if (!Fin(q6[j]) || q6[j] < sc.q_min[j] || q6[j] > sc.q_max[j]) { in_lim = false; break; }
                    FkTransform fk_chk{}; double sig = 1.0;
                    if (!in_lim || !robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q6, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk_chk) || !CheckPoseFkSafety(eff_sc, fk_chk) || !ComputeSigmaMinSi(pkg, q6, sig) || (sc.check_singularity && sig <= 1.05 * sc.sigma_min_threshold)) continue;
                    double lim_pen = LimitMarginPenalty(ec.e1, eff_pos.e1.q_min_rad, eff_pos.e1.q_max_rad) + LimitMarginPenalty(ec.e2, eff_pos.e2.q_min_rad, eff_pos.e2.q_max_rad);
                    for (std::size_t j = 0; j < 6u; ++j) lim_pen += LimitMarginPenalty(q6[j], sc.q_min[j], sc.q_max[j]);
                    grids[m].push_back({s_m, ec.e1, ec.e2, psi, ec.grav_deg, sig, dp_cfg.w_gravity * ec.grav_deg + dp_cfg.w_singularity * (1.0 / std::max(sig, 1.0e-4)) + dp_cfg.w_joint_limits * lim_pen, q6});
                }
            }
        }
        if (grids[m].empty()) return jobs::MotionStatus::IK_FAILED;
        const auto best_it = std::min_element(grids[m].begin(), grids[m].end(), [&](const DpKnotSolution& a, const DpKnotSolution& b) { return a.node_cost < b.node_cost; });
        rolling_seed = best_it->q_arm_rad; seed_e1 = best_it->e1_rad; seed_e2 = best_it->e2_rad;
    }

    const double kInf = std::numeric_limits<double>::infinity();
    std::vector<std::vector<double>> dp(n_knots); std::vector<std::vector<int>> parent(n_knots);
    dp[0].resize(grids[0].size()); parent[0].assign(grids[0].size(), -1);
    for (std::size_t j = 0; j < grids[0].size(); ++j) {
        double start_l1 = 0.5 * (std::fabs(grids[0][j].e1_rad - start_q11[6]) + std::fabs(grids[0][j].e2_rad - start_q11[7]));
        for (std::size_t a = 0; a < 6u; ++a) start_l1 += std::fabs(grids[0][j].q_arm_rad[a] - ref6[a]);
        dp[0][j] = grids[0][j].node_cost + dp_cfg.w_start_bias * start_l1;
    }
    const double max_de1_seg = 1.05 * sc.qd_max[6] * nom_seg_dt, max_de2_seg = 1.05 * sc.qd_max[7] * nom_seg_dt;
    for (std::size_t m = 1; m < n_knots; ++m) {
        dp[m].assign(grids[m].size(), kInf); parent[m].assign(grids[m].size(), -1);
        for (std::size_t pass = 0; pass < 2u; ++pass) {
            for (std::size_t j = 0; j < grids[m].size(); ++j) {
                const auto& to = grids[m][j];
                for (std::size_t i = 0; i < grids[m - 1].size(); ++i) {
                    if (!Fin(dp[m - 1][i])) continue;
                    const auto& fr = grids[m - 1][i]; const double de1 = std::fabs(to.e1_rad - fr.e1_rad), de2 = std::fabs(to.e2_rad - fr.e2_rad), dpsi = std::fabs(std::remainder(to.psi_rad - fr.psi_rad, 2.0 * kPi));
                    if (dpsi > (kPi / 3.0 + 1.0e-5) || (pass == 0u && (de1 > max_de1_seg || de2 > max_de2_seg))) continue;
                    double arm_l1 = 0.0, max_dq = 0.0;
                    for (std::size_t a = 0; a < 6u; ++a) { const double dq = std::fabs(to.q_arm_rad[a] - fr.q_arm_rad[a]); arm_l1 += dq; max_dq = std::max(max_dq, dq); }
                    if (max_dq > 0.85) continue;
                    const double flip = (is_analytical && (to.q_arm_rad[4] * fr.q_arm_rad[4] < -1.0e-4)) ? dp_cfg.wrist_flip_penalty : 0.0;
                    const double tot = dp[m - 1][i] + dp_cfg.w_joint_motion * arm_l1 + dp_cfg.w_ext_motion * (de1 + de2) + 0.25 * dpsi + flip + to.node_cost;
                    if (tot < dp[m][j]) { dp[m][j] = tot; parent[m][j] = static_cast<int>(i); }
                }
            }
            if (std::any_of(dp[m].begin(), dp[m].end(), Fin)) break;
        }
    }
    int best_last = -1; double best_cost = kInf;
    for (std::size_t j = 0; j < dp.back().size(); ++j) if (dp.back()[j] < best_cost) { best_cost = dp.back()[j]; best_last = static_cast<int>(j); }
    if (best_last < 0 || !Fin(best_cost)) return jobs::MotionStatus::IK_FAILED;
    std::vector<DpKnotSolution> opt_knots(n_knots); int cur_idx = best_last;
    for (std::size_t m = n_knots; m-- > 0;) { if (cur_idx < 0) return jobs::MotionStatus::IK_FAILED; opt_knots[m] = grids[m][static_cast<std::size_t>(cur_idx)]; cur_idx = parent[m][static_cast<std::size_t>(cur_idx)]; }
    for (std::size_t m = 1; m < n_knots; ++m) opt_knots[m].psi_rad = opt_knots[m - 1u].psi_rad + std::remainder(opt_knots[m].psi_rad - opt_knots[m - 1u].psi_rad, 2.0 * kPi);

    std::vector<double> de1_ds(n_knots, 0.0), de2_ds(n_knots, 0.0), dpsi_ds(n_knots, 0.0);
    for (std::size_t m = 0; m < n_knots; ++m) {
        const std::size_t lo = (m == 0u) ? 0u : (m - 1u), hi = (m + 1u < n_knots) ? (m + 1u) : (n_knots - 1u); const double span_s = std::max(1.0e-6, opt_knots[hi].s_mm - opt_knots[lo].s_mm);
        de1_ds[m] = (opt_knots[hi].e1_rad - opt_knots[lo].e1_rad) / span_s; de2_ds[m] = (opt_knots[hi].e2_rad - opt_knots[lo].e2_rad) / span_s; dpsi_ds[m] = (opt_knots[hi].psi_rad - opt_knots[lo].psi_rad) / span_s;
    }
    auto solve_standoff_q11 = [&](double s_mm, const std::array<double, 6>& q_seed, double e1, double e2, double psi, std::array<double, 11>& out_q11) noexcept -> bool {
        if (dp_cfg.standoff_mm <= 1.0e-6) { out_q11 = {q_seed[0], q_seed[1], q_seed[2], q_seed[3], q_seed[4], q_seed[5], e1, e2, 0, 0, 0}; return true; }
        std::array<double, 3> nm{}; FkTransform wp_tf{}, base_tf{}, rot_tf{}; std::array<double, 6> qs{};
        if (!sample_seam_wp(s_mm, dp_cfg.standoff_mm, false, nm, wp_tf) || robotcore::kinematics::TransformWorkpiecePoseToRobotBase(eff_pos, kId4, wp_tf, e1, e2, base_tf) != robotcore::kinematics::PositionerStatus::OK ||
            !robotcore::kinematics::RotateTargetAroundToolZ(base_tf, psi, rot_tf) || !SolveNearestInLimitIk(pkg, is_analytical, rot_tf, q_seed, 0.85, qs)) return false;
        out_q11 = {qs[0], qs[1], qs[2], qs[3], qs[4], qs[5], e1, e2, 0, 0, 0}; return true;
    };
    const std::array<double, 11> seam_q0{opt_knots[0].q_arm_rad[0], opt_knots[0].q_arm_rad[1], opt_knots[0].q_arm_rad[2], opt_knots[0].q_arm_rad[3], opt_knots[0].q_arm_rad[4], opt_knots[0].q_arm_rad[5], opt_knots[0].e1_rad, opt_knots[0].e2_rad, 0, 0, 0};
    std::array<double, 11> st_start_q11{}; if (!solve_standoff_q11(0.0, opt_knots[0].q_arm_rad, opt_knots[0].e1_rad, opt_knots[0].e2_rad, opt_knots[0].psi_rad, st_start_q11)) return jobs::MotionStatus::IK_FAILED;

    const double vr = is_t1_mode ? jobs::MotionSimRunner::kManualT1MaxScale : 0.90, ar = is_t1_mode ? 0.50 : 0.75;
    robotcore::trajectory::JointMotionCapN cap_n{}; for (std::size_t j = 0; j < 8u; ++j) { cap_n.qd_max_rad_s[j] = vr * sc.qd_max[j]; cap_n.qdd_max_rad_s2[j] = ar * sc.qdd_max[j]; }
    robotcore::trajectory::JointMotionLimitsN lim_n{}; if (robotcore::trajectory::BuildJointMotionLimitsN(sc, pkg.motion.all_max_jerk_rad_s3, lim_n, &cap_n) != robotcore::trajectory::LimitsStatus::OK) return jobs::MotionStatus::INVALID_CONFIG;

    auto append_ptp8 = [&](const std::array<double, 11>& q_a, const std::array<double, 11>& q_b, double init_scale, MultiAxisStepTrajectory& tr, double& io_max_vtcp) -> jobs::MotionStatus {
        double diff = 0.0; for (std::size_t j = 0; j < 8u; ++j) diff = std::max(diff, std::fabs(q_a[j] - q_b[j]));
        if (diff <= 1.0e-12) { tr.q_steps.push_back(q_a); tr.qd_steps.push_back({}); return jobs::MotionStatus::OK; }
        double scale = init_scale;
        for (int it = 0; it < 6; ++it) {
            const std::size_t base_sz = tr.q_steps.size(); robotcore::trajectory::JointPtpNPlan ptp{};
            if (robotcore::trajectory::PlanJointPtpN(lim_n, {q_a, q_b, scale, 8, {}}, ptp) != robotcore::trajectory::PtpNPlanStatus::OK || base_sz + ptp.num_steps + 2u > kMaxSteps) return jobs::MotionStatus::PLAN_FAILED;
            auto pq = q_a; std::array<double, 11> pqd{}, end_qd{}; FkTransform pfk{}; double v_peak = 0.0; bool kin_ok = true;
            if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {pq[0], pq[1], pq[2], pq[3], pq[4], pq[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pfk) || !CheckPoseFkSafety(eff_sc, pfk)) return jobs::MotionStatus::SAFETY_REJECTED;
            for (uint64_t s = 1; s <= ptp.num_steps; ++s) {
                robotcore::trajectory::JointPtpNSample smp{}; if (robotcore::trajectory::SampleJointPtpN(ptp, std::min(ptp.total_duration, static_cast<double>(s) * dt_s), smp) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
                std::array<double, 11> qd{}; for (std::size_t j = 0; j < 8u; ++j) { qd[j] = (smp.q[j] - pq[j]) / dt_s; if (std::fabs(qd[j]) > 0.95 * sc.qd_max[j] || std::fabs(qd[j] - pqd[j]) > 0.92 * sc.qdd_max[j] * dt_s) kin_ok = false; }
                FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {smp.q[0], smp.q[1], smp.q[2], smp.q[3], smp.q[4], smp.q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk) || !CheckPoseFkSafety(eff_sc, fk)) return jobs::MotionStatus::SAFETY_REJECTED;
                v_peak = std::max(v_peak, std::hypot(fk[3] - pfk[3], std::hypot(fk[7] - pfk[7], fk[11] - pfk[11])) / dt_s); tr.q_steps.push_back(smp.q); tr.qd_steps.push_back(qd); pq = smp.q; pqd = qd; pfk = fk;
            }
            for (std::size_t j = 0; j < 8u; ++j) { end_qd[j] = (q_b[j] - pq[j]) / dt_s; if (std::fabs(q_b[j] - pq[j]) > 1.0e-4 || std::fabs(end_qd[j]) > 0.50 * sc.qdd_max[j] * dt_s || std::fabs(end_qd[j] - pqd[j]) > 0.92 * sc.qdd_max[j] * dt_s) kin_ok = false; }
            if (!kin_ok || v_peak > 0.94 * max_tcp) { tr.q_steps.resize(base_sz); tr.qd_steps.resize(base_sz); scale = std::max(0.02, scale * std::min(0.75, (0.88 * max_tcp) / std::max(1.0, v_peak))); continue; }
            tr.q_steps.push_back(q_b); tr.qd_steps.push_back(end_qd); tr.q_steps.push_back(q_b); tr.qd_steps.push_back({}); io_max_vtcp = std::max(io_max_vtcp, v_peak); return jobs::MotionStatus::OK;
        }
        return jobs::MotionStatus::PLAN_FAILED;
    };

    MultiAxisStepTrajectory pre_seam{{}, {}, start_q11, sc.cycle_ns, 8, is_t1_mode, true}; double pre_vtcp = 0.0;
    if (const auto st = append_ptp8(start_q11, st_start_q11, 0.90, pre_seam, pre_vtcp); st != jobs::MotionStatus::OK) return st;
    const std::size_t plunge_start = pre_seam.q_steps.size() - 1u;
    if (dp_cfg.standoff_mm > 1.0e-6) { if (const auto st = append_ptp8(st_start_q11, seam_q0, 0.85, pre_seam, pre_vtcp); st != jobs::MotionStatus::OK) return st; }

    robotcore::kinematics::WristSingularityPlan wrist_plan{};
    if (is_analytical && robotcore::kinematics::PrepareWristSingularityAdaptive(opt_knots.front().q_arm_rad, opt_knots.back().q_arm_rad, wrist_plan) != robotcore::kinematics::WristSingularityStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
    double v_eff = std::min(travel_speed_mm_s, 0.90 * max_tcp), a_eff = std::max(20.0, 2.5 * v_eff), j_eff = std::max(120.0, 8.0 * a_eff);
    auto bound_axis = [&](double dq_sgn, double d0, double d1, double ds_k, std::size_t ax) {
        const double dl = dq_sgn / ds_k, dev = std::fabs(d0 - dl) + std::fabs(d1 - dl), q1 = std::fabs(dl) + 0.90 * dev, q2 = 4.0 * dev / ds_k;
        if (q1 > 1.0e-7) { v_eff = std::min(v_eff, 0.80 * sc.qd_max[ax] / q1); a_eff = std::min(a_eff, 0.50 * sc.qdd_max[ax] / q1); }
        if (q2 > 1.0e-8) v_eff = std::min(v_eff, std::sqrt(0.42 * sc.qdd_max[ax] / q2));
    };
    for (std::size_t m = 1; m < n_knots; ++m) {
        const double ds_k = std::max(1.0e-3, opt_knots[m].s_mm - opt_knots[m - 1u].s_mm);
        for (std::size_t j = 0; j < 6u; ++j) { const double dq = opt_knots[m].q_arm_rad[j] - opt_knots[m - 1u].q_arm_rad[j]; bound_axis(dq, dq / ds_k, dq / ds_k, ds_k, j); }
        bound_axis(opt_knots[m].e1_rad - opt_knots[m - 1u].e1_rad, de1_ds[m - 1u], de1_ds[m], ds_k, 6u);
        bound_axis(opt_knots[m].e2_rad - opt_knots[m - 1u].e2_rad, de2_ds[m - 1u], de2_ds[m], ds_k, 7u);
    }
    j_eff = std::max(25.0, 6.0 * a_eff);
    for (int att = 0; att < 6; ++att) {
        robotcore::trajectory::DoubleSScalarPlan sp{}; if (robotcore::trajectory::PlanRestToRest({0.0, total_len, v_eff, a_eff, j_eff}, sp) != robotcore::trajectory::PlanStatus::OK || sp.total_duration <= 0.0) return jobs::MotionStatus::PLAN_FAILED;
        const std::size_t n_st = static_cast<std::size_t>(std::ceil(sp.total_duration / dt_s)); if (pre_seam.q_steps.size() + n_st + dp_cfg.crater_dwell_steps + 5000u > kMaxSteps) return jobs::MotionStatus::PLAN_FAILED;
        MultiAxisStepTrajectory cand = pre_seam; const std::size_t seam_s = cand.q_steps.size();
        cand.q_steps.reserve(seam_s + n_st + 512u); cand.qd_steps.reserve(seam_s + n_st + 512u);
        auto prev_q = seam_q0; std::array<double, 11> prev_qd{}; std::array<double, 6> seed6 = opt_knots.front().q_arm_rad;
        double max_vtcp = pre_vtcp, max_grav = 0.0, ratio = 1.0; std::size_t wrist_steps = 0; FkTransform prev_fk{};
        if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, seed6, sc.tcp_xyz_mm, sc.tcp_rpy_rad, prev_fk) || !CheckPoseFkSafety(eff_sc, prev_fk)) return jobs::MotionStatus::SAFETY_REJECTED;
        for (std::size_t k = 1; k <= n_st; ++k) {
            robotcore::trajectory::DoubleSScalarSample ss{}; if (robotcore::trajectory::Sample(sp, std::min(sp.total_duration, static_cast<double>(k) * dt_s), ss) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
            const double u_s = std::clamp(ss.q / total_len, 0.0, 1.0), kf = u_s * static_cast<double>(n_knots - 1u);
            const std::size_t ki = std::min<std::size_t>(n_knots - 2u, static_cast<std::size_t>(kf));
            const double h_k = std::max(1.0e-6, opt_knots[ki + 1u].s_mm - opt_knots[ki].s_mm), lf = std::clamp((ss.q - opt_knots[ki].s_mm) / h_k, 0.0, 1.0);
            const double e1_k = std::clamp(EvalQuinticC2(opt_knots[ki].e1_rad, opt_knots[ki + 1u].e1_rad, h_k, de1_ds[ki], de1_ds[ki + 1u], lf), eff_pos.e1.q_min_rad, eff_pos.e1.q_max_rad);
            const double e2_k = std::clamp(EvalQuinticC2(opt_knots[ki].e2_rad, opt_knots[ki + 1u].e2_rad, h_k, de2_ds[ki], de2_ds[ki + 1u], lf), eff_pos.e2.q_min_rad, eff_pos.e2.q_max_rad);
            const double psi_k = EvalQuinticC2(opt_knots[ki].psi_rad, opt_knots[ki + 1u].psi_rad, h_k, dpsi_ds[ki], dpsi_ds[ki + 1u], lf);
            std::array<double, 3> nm{}; FkTransform wp_tf{}, base_tf{}, rtk{}, fk{}; robotcore::kinematics::PositionerFkResultPod pfk{}; std::array<double, 6> q6{};
            if (!sample_seam_wp(ss.q, 0.0, true, nm, wp_tf) || robotcore::kinematics::ComputePositionerFk(eff_pos, e1_k, e2_k, pfk, true) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::IK_FAILED;
            const auto& m_w = pfk.world_to_workpiece;
            for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) base_tf[static_cast<std::size_t>(4 * r + c)] = m_w[static_cast<std::size_t>(4 * r)] * wp_tf[static_cast<std::size_t>(c)] + m_w[static_cast<std::size_t>(4 * r + 1)] * wp_tf[static_cast<std::size_t>(4 + c)] + m_w[static_cast<std::size_t>(4 * r + 2)] * wp_tf[static_cast<std::size_t>(8 + c)] + m_w[static_cast<std::size_t>(4 * r + 3)] * wp_tf[static_cast<std::size_t>(12 + c)];
            const double g_step = TrueUpwardGravityDeg(m_w, nm);
            if (!Fin(g_step) || g_step > dp_cfg.max_gravity_deviation_deg || !robotcore::kinematics::RotateTargetAroundToolZ(base_tf, psi_k, rtk) || !SolveNearestInLimitIk(pkg, is_analytical, rtk, seed6, 0.40, q6)) return jobs::MotionStatus::IK_FAILED;
            max_grav = std::max(max_grav, g_step); seed6 = q6;
            if (is_analytical) { if (robotcore::kinematics::ShouldApplyWristOverride(wrist_plan, u_s)) ++wrist_steps; if (robotcore::kinematics::ApplyWristSingularityOverride(wrist_plan, u_s, q6) != robotcore::kinematics::WristSingularityStatus::OK) return jobs::MotionStatus::PLAN_FAILED; }
            std::array<double, 11> nq{q6[0], q6[1], q6[2], q6[3], q6[4], q6[5], e1_k, e2_k, 0, 0, 0}, nqd{};
            for (std::size_t j = 0; j < 8u; ++j) { if (nq[j] < sc.q_min[j] || nq[j] > sc.q_max[j]) return jobs::MotionStatus::IK_FAILED; nqd[j] = (nq[j] - prev_q[j]) / dt_s; ratio = std::max({ratio, std::fabs(nqd[j]) / (0.90 * sc.qd_max[j]), std::sqrt(std::fabs(nqd[j] - prev_qd[j]) / (0.85 * sc.qdd_max[j] * dt_s))}); }
            if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q6, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk) || !CheckPoseFkSafety(eff_sc, fk)) return jobs::MotionStatus::SAFETY_REJECTED;
            const double sv = std::hypot(fk[3] - prev_fk[3], std::hypot(fk[7] - prev_fk[7], fk[11] - prev_fk[11])) / dt_s;
            max_vtcp = std::max(max_vtcp, sv); ratio = std::max(ratio, sv / (0.94 * max_tcp)); prev_fk = fk; prev_q = nq; prev_qd = nqd; cand.q_steps.push_back(nq); cand.qd_steps.push_back(nqd);
        }
        for (std::size_t j = 0; j < 8u; ++j) ratio = std::max(ratio, std::sqrt(std::fabs(prev_qd[j]) / (0.85 * sc.qdd_max[j] * dt_s)));
        if (ratio > 1.0) { const double d = 1.08 * ratio; v_eff = std::max(1.0, v_eff / d); a_eff = std::max(5.0, a_eff / (d * d)); j_eff = std::max(25.0, j_eff / (d * d * d)); continue; }
        const std::size_t crater_s = cand.q_steps.size(), dwell_n = std::max<std::size_t>(2u, dp_cfg.crater_dwell_steps);
        for (std::size_t d = 0; d < dwell_n; ++d) { cand.q_steps.push_back(prev_q); cand.qd_steps.push_back({}); }
        const std::size_t seam_e = cand.q_steps.size() - 1u; std::array<double, 11> retract_goal = prev_q;
        if (!solve_standoff_q11(total_len, {prev_q[0], prev_q[1], prev_q[2], prev_q[3], prev_q[4], prev_q[5]}, prev_q[6], prev_q[7], opt_knots.back().psi_rad, retract_goal)) return jobs::MotionStatus::IK_FAILED;
        if (const auto rst = append_ptp8(prev_q, retract_goal, 0.85, cand, max_vtcp); rst != jobs::MotionStatus::OK) return rst;
        const std::size_t retract_e = cand.q_steps.size() - 1u;

        robotcore::rt::RtCycle rt_cycle(eff_sc); auto cur_q = cand.start_q; std::array<double, 11> cur_qd{}; uint64_t ts_ns = 10000000ULL; uint32_t seq = 0; bool rt_ok = true; uint16_t vcode = RT_V_NONE;
        for (std::size_t k = 0; k < cand.q_steps.size(); ++k) {
            ts_ns += eff_sc.cycle_ns; ++seq;
            RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0}; cmd.seq = seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = ts_ns; cmd.override_pct = 1.0f;
            RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0}; fb.seq = seq; fb.status_flags = RT_STATUS_RUNNING; fb.ts_ns = ts_ns;
            for (std::size_t j = 0; j < 8u; ++j) { cmd.q[j] = cand.q_steps[k][j]; cmd.qd[j] = cand.qd_steps[k][j]; fb.q[j] = cur_q[j]; fb.qd[j] = cur_qd[j]; }
            const auto prep = rt_cycle.Prepare(cmd, fb, ts_ns); if (!prep.publish || prep.safety.verdict != RT_VERDICT_ACCEPT) { rt_ok = false; vcode = prep.safety.violation_code; break; }
            for (std::size_t j = 0; j < 8u; ++j) { cur_q[j] = prep.command.q[j]; cur_qd[j] = prep.command.qd[j]; }
        }
        if (!rt_ok) { if (att < 5 && (vcode == RT_V_VELOCITY || vcode == RT_V_ACCELERATION || vcode == RT_V_PROCESS)) { v_eff = std::max(1.0, 0.80 * v_eff); a_eff = std::max(5.0, 0.64 * a_eff); j_eff = std::max(25.0, 0.51 * j_eff); continue; } return jobs::MotionStatus::SAFETY_REJECTED; }
        CollisionReport crep{CollisionVerdict::CLEAR, "", 0, -1, 0.0};
        if (optional_scene != nullptr) { crep = CheckRtcpTrajectoryCollisionFree(pkg, tool, eff_pos, cand, plunge_start, retract_e, *optional_scene, now_ns, col_cfg); if (crep.verdict != CollisionVerdict::CLEAR) { out_plan.collision = crep; return jobs::MotionStatus::PLAN_FAILED; } }
        if (out_diag != nullptr) { double max_kg = 0.0, min_sig = std::numeric_limits<double>::infinity(); for (const auto& kn : opt_knots) { max_kg = std::max(max_kg, kn.gravity_deg); min_sig = std::min(min_sig, kn.sigma_min); } *out_diag = {std::move(opt_knots), best_cost, max_kg, min_sig, plunge_start, crater_s, retract_e, !is_analytical}; }
        out_plan = {std::move(cand), seam_s, seam_e, max_grav, max_vtcp, crep, wrist_steps}; return jobs::MotionStatus::OK;
    }
    return jobs::MotionStatus::PLAN_FAILED;
}
}  // namespace robotcontroller::planning
