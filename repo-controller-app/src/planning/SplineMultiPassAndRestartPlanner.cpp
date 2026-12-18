#include "robotcontroller/planning/SplineMultiPassAndRestartPlanner.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <robotcore/kinematics/WeldTorchOrientation.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/trajectory/DoubleSScalar.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
namespace robotcontroller::planning { namespace {
constexpr double kPi = 3.14159265358979323846, kRadToDeg = 180.0 / kPi, kIsoT1MaxTcpMmS = 250.0, kVelM = 0.999, kAccM = 0.995;
constexpr std::size_t kMaxTotalSteps = 200000u, kMaxPasses = 16u;
using robotcore::kinematics::FkTransform;
constexpr FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const std::array<double, 3>& a, double cap = 1.0e5) noexcept { return Fin(a[0]) && Fin(a[1]) && Fin(a[2]) && std::hypot(a[0], std::hypot(a[1], a[2])) <= cap; }
double Dist3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return std::hypot(a[0] - b[0], std::hypot(a[1] - b[1], a[2] - b[2])); }
std::array<double, 3> Cross3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double Smooth5(double x) noexcept { const double c = std::clamp(x, 0.0, 1.0); return c * c * c * (10.0 - 15.0 * c + 6.0 * c * c); }
bool UnitNrm3(const std::array<double, 3>& v, std::array<double, 3>& o) noexcept { if (!Fin3(v, 10.0)) return false; const double n = std::hypot(v[0], std::hypot(v[1], v[2])); return std::fabs(n - 1.0) <= 1.0e-2 && (o = {v[0] / n, v[1] / n, v[2] / n}, true); }
std::array<double, 3> UnitOr(const std::array<double, 3>& v, const std::array<double, 3>& fb) noexcept { const double n = std::hypot(v[0], std::hypot(v[1], v[2])); return (n > 1.0e-6) ? std::array<double, 3>{v[0] / n, v[1] / n, v[2] / n} : fb; }
std::array<double, 3> OrthoBinorm(const std::array<double, 3>& nu, const std::array<double, 3>& ut) noexcept {
    const auto c = Cross3(nu, ut); if (std::hypot(c[0], std::hypot(c[1], c[2])) > 1.0e-6) return UnitOr(c, {0, 1, 0});
    return UnitOr(Cross3((std::fabs(ut[0]) < 0.9) ? std::array<double, 3>{1, 0, 0} : std::array<double, 3>{0, 1, 0}, ut), {0, 0, 1});
}
bool SafeCeilSteps(double dur_s, double dt_s, std::size_t min_s, std::size_t& out_n) noexcept {
    if (!Fin(dur_s) || !Fin(dt_s) || dur_s < 0.0 || dt_s <= 0.0) return false;
    const double r = std::ceil(dur_s / dt_s); if (!Fin(r) || r < 0.0 || r > static_cast<double>(kMaxTotalSteps)) return false;
    out_n = std::max(min_s, static_cast<std::size_t>(r)); return out_n <= kMaxTotalSteps;
}
double MaxTcpCap(const robotcore::safety::SafetyConfig& sc, bool is_t1) noexcept { const double p = sc.check_process ? sc.travel_speed_max_mm_s : 1.0e6; return is_t1 ? std::min(p, kIsoT1MaxTcpMmS) : p; }
std::array<double, 4> MatToQuatWxyz(const FkTransform& m) noexcept {
    const double r00 = m[0], r01 = m[1], r02 = m[2], r10 = m[4], r11 = m[5], r12 = m[6], r20 = m[8], r21 = m[9], r22 = m[10], tr = r00 + r11 + r22;
    std::array<double, 4> q{1, 0, 0, 0};
    if (tr > 0.0) { const double s = 2.0 * std::sqrt(tr + 1.0); q = {0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s}; }
    else if (r00 > r11 && r00 > r22) { const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22); q = {(r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s}; }
    else if (r11 > r22) { const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22); q = {(r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s}; }
    else { const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11); q = {(r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s}; }
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    return (n > 1.0e-12) ? std::array<double, 4>{q[0] / n, q[1] / n, q[2] / n, q[3] / n} : std::array<double, 4>{1, 0, 0, 0};
}
bool CheckPkgAndTool(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod* opt_pos, bool& has_pos, robotcore::kinematics::PositionerConfigPod& ep) noexcept {
    const auto& sc = pkg.safety; const auto ik_eff = robotcore::kinematics::SelectEffectiveIkSolver(pkg.kinematics);
    robotcore::trajectory::JointMotionLimitsN lim{}; std::array<double, 3> wn{};
    if (pkg.kinematics.num_joints != 6 || !pkg.motion.has_jerk_limits || (sc.num_joints != 6 && sc.num_joints != 8) || sc.num_external_axes < 0 || sc.num_joints != 6 + sc.num_external_axes ||
        sc.stale_command_ns == 0ULL || sc.stale_feedback_ns == 0ULL || (ik_eff != robotcore::kinematics::IKSolverType::ANALYTICAL && ik_eff != robotcore::kinematics::IKSolverType::NUMERICAL) ||
        robotcore::trajectory::BuildJointMotionLimitsN(sc, pkg.motion.all_max_jerk_rad_s3, lim) != robotcore::trajectory::LimitsStatus::OK ||
        (sc.check_process && (!Fin(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0 || !Fin(sc.torch_angle_max_deg) || sc.torch_angle_max_deg <= 0.0 || sc.torch_angle_max_deg > 180.0 || !UnitNrm3(sc.work_normal, wn))) ||
        tool.frame_id != "base" || !IsSafeCatalogId(tool.tcp_id) || !MatchesCertifiedSafetyTcp(tool.tcp_xyz_mm, tool.tcp_rpy_rad, sc)) return false;
    for (int i = sc.num_joints; i < 11; ++i) { const auto u = static_cast<std::size_t>(i); if (!Fin(sc.q_min[u]) || !Fin(sc.q_max[u]) || !Fin(sc.qd_max[u]) || !Fin(sc.qdd_max[u])) return false; }
    if (opt_pos == nullptr) { has_pos = false; return sc.num_joints == 6; }
    robotcore::kinematics::PositionerConfigPod chk{}; if (sc.num_joints != 8 || !BuildPositionerConfigFromPackage(pkg, chk)) return false;
    ep = *opt_pos; ep.e1.q_min_rad = std::max(ep.e1.q_min_rad, sc.q_min[6]); ep.e1.q_max_rad = std::min(ep.e1.q_max_rad, sc.q_max[6]);
    ep.e2.q_min_rad = std::max(ep.e2.q_min_rad, sc.q_min[7]); ep.e2.q_max_rad = std::min(ep.e2.q_max_rad, sc.q_max[7]);
    robotcore::kinematics::PositionerFkResultPod pfk{}; has_pos = true;
    return Fin(ep.e1.q_min_rad) && Fin(ep.e1.q_max_rad) && ep.e1.q_min_rad < ep.e1.q_max_rad && Fin(ep.e2.q_min_rad) && Fin(ep.e2.q_max_rad) && ep.e2.q_min_rad < ep.e2.q_max_rad &&
           robotcore::kinematics::ComputePositionerFk(ep, 0.5 * (ep.e1.q_min_rad + ep.e1.q_max_rad), 0.5 * (ep.e2.q_min_rad + ep.e2.q_max_rad), pfk, true) == robotcore::kinematics::PositionerStatus::OK;
}
bool CheckQ11N(const robotcore::safety::SafetyConfig& sc, bool has_pos, const robotcore::kinematics::PositionerConfigPod& ep, const std::array<double, 11>& q) noexcept {
    for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); if (!Fin(q[u]) || (j >= sc.num_joints && q[u] != 0.0) || (j < sc.num_joints && (q[u] < sc.q_min[u] || q[u] > sc.q_max[u]))) return false; }
    return !has_pos || (q[6] >= ep.e1.q_min_rad && q[6] <= ep.e1.q_max_rad && q[7] >= ep.e2.q_min_rad && q[7] <= ep.e2.q_max_rad);
}
bool VerifyFullRtShieldN(const robotcore::config::RobotPackage& pkg, const MultiAxisStepTrajectory& tr, bool is_t1_mode, double& out_max_tcp_mm_s, double v_sc = 1.0, double aj_sc = 1.0) noexcept {
    auto sc = pkg.safety; sc.strictness = robotcore::safety::Strictness::HARD_REJECT; const int nj = sc.num_joints;
    if (is_t1_mode && sc.check_process) sc.travel_speed_max_mm_s = std::min(sc.travel_speed_max_mm_s, kIsoT1MaxTcpMmS);
    if (tr.q_steps.empty() || tr.q_steps.size() != tr.qd_steps.size() || tr.q_steps.size() > kMaxTotalSteps) return false;
    for (double v : tr.qd_steps.back()) if (v != 0.0) return false;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; robotcore::rt::RtCycle cyc(sc);
    std::array<double, 11> fb_q = tr.start_q, fb_qd{}; FkTransform prev_fk{};
    if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {fb_q[0], fb_q[1], fb_q[2], fb_q[3], fb_q[4], fb_q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, prev_fk)) return false;
    uint64_t now_ns = 1000000ULL; double max_spd = 0.0;
    for (std::size_t k = 0; k < tr.q_steps.size(); ++k) {
        now_ns += sc.cycle_ns; RtCommandV1 cmd{}; RtFeedbackV1 fb{};
        cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
        cmd.seq = fb.seq = static_cast<uint32_t>(k + 1u); cmd.ts_ns = fb.ts_ns = now_ns; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f;
        fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int j = 0; j < 11; ++j) {
            const auto u = static_cast<std::size_t>(j); const double q = tr.q_steps[k][u], qd = tr.qd_steps[k][u];
            if (!Fin(q) || !Fin(qd) || (j >= nj && (q != 0.0 || qd != 0.0)) || (j < nj && (q < sc.q_min[u] || q > sc.q_max[u] || std::fabs(qd - (q - fb_q[u]) / dt_s) > 1.0e-4 || std::fabs(qd) > kVelM * v_sc * sc.qd_max[u] || std::fabs(qd - fb_qd[u]) > kAccM * aj_sc * sc.qdd_max[u] * dt_s))) return false;
            cmd.q[u] = q; cmd.qd[u] = qd; fb.q[u] = fb_q[u]; fb.qd[u] = fb_qd[u];
        }
        if (const auto prep = cyc.Prepare(cmd, fb, now_ns); !prep.publish || prep.safety.verdict != RT_VERDICT_ACCEPT) return false;
        FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {cmd.q[0], cmd.q[1], cmd.q[2], cmd.q[3], cmd.q[4], cmd.q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return false;
        const double v_mm_s = Dist3({fk[3], fk[7], fk[11]}, {prev_fk[3], prev_fk[7], prev_fk[11]}) / dt_s;
        if (!Fin(v_mm_s) || (is_t1_mode && v_mm_s > kIsoT1MaxTcpMmS + 1.0e-5) || (sc.check_process && v_mm_s > sc.travel_speed_max_mm_s + 1.0e-5)) return false;
        max_spd = std::max(max_spd, v_mm_s); prev_fk = fk; fb_q = tr.q_steps[k]; fb_qd = tr.qd_steps[k];
    }
    out_max_tcp_mm_s = max_spd; return true;
}
bool AppendPtpBridgeN(const robotcore::config::RobotPackage& pkg, const std::array<double, 11>& q_from, const std::array<double, 11>& q_to, bool is_t1_mode, std::size_t min_total_steps, MultiAxisStepTrajectory& io_traj, double v_sc = 1.0, double aj_sc = 1.0) {
    const auto& sc = pkg.safety; const int nj = sc.num_joints; if (min_total_steps > kMaxTotalSteps) return false;
    double max_diff = 0.0; for (int j = 0; j < nj; ++j) max_diff = std::max(max_diff, std::fabs(q_to[static_cast<std::size_t>(j)] - q_from[static_cast<std::size_t>(j)]));
    if (max_diff > 1.0e-7) {
        const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9, max_tcp = v_sc * MaxTcpCap(sc, is_t1_mode), vr = (is_t1_mode ? 0.25 : 0.90) * v_sc, ar = (is_t1_mode ? 0.55 : 0.85) * aj_sc;
        robotcore::trajectory::JointMotionCapN cap{}; robotcore::trajectory::JointMotionLimitsN lim{}; auto j_max = pkg.motion.all_max_jerk_rad_s3;
        for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); cap.qd_max_rad_s[u] = vr * sc.qd_max[u]; cap.qdd_max_rad_s2[u] = ar * sc.qdd_max[u]; j_max[u] *= aj_sc; }
        if (robotcore::trajectory::BuildJointMotionLimitsN(sc, j_max, lim, &cap) != robotcore::trajectory::LimitsStatus::OK) return false;
        double app_scale = is_t1_mode ? 0.58 : 0.66; bool ok = false;
        for (int it = 0; it < 6; ++it) {
            robotcore::trajectory::JointPtpNPlan pl{};
            if (robotcore::trajectory::PlanJointPtpN(lim, {q_from, q_to, app_scale, nj, {}}, pl) != robotcore::trajectory::PtpNPlanStatus::OK || io_traj.q_steps.size() + pl.num_steps + 3u > kMaxTotalSteps) return false;
            std::vector<std::array<double, 11>> qs, qds; qs.reserve(pl.num_steps + 1u); qds.reserve(pl.num_steps + 1u);
            std::array<double, 11> pq = q_from, pqd{}, end_qd{}; FkTransform pfk{}; uint64_t pfk_s = 0; double vtcp = 0.0; bool kin_ok = true;
            if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {pq[0], pq[1], pq[2], pq[3], pq[4], pq[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pfk)) return false;
            for (uint64_t s = 1; s <= pl.num_steps; ++s) {
                robotcore::trajectory::JointPtpNSample smp{}; if (robotcore::trajectory::SampleJointPtpN(pl, std::min(pl.total_duration, static_cast<double>(s) * dt_s), smp) != robotcore::trajectory::SampleStatus::OK) return false;
                std::array<double, 11> qd{}; for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); qd[u] = (smp.q[u] - pq[u]) / dt_s; if (std::fabs(qd[u]) > 0.94 * v_sc * sc.qd_max[u] || std::fabs(qd[u] - pqd[u]) > 0.90 * aj_sc * sc.qdd_max[u] * dt_s) kin_ok = false; }
                if ((s & 3ULL) == 0ULL || s == pl.num_steps) { FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {smp.q[0], smp.q[1], smp.q[2], smp.q[3], smp.q[4], smp.q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return false; vtcp = std::max(vtcp, Dist3({fk[3], fk[7], fk[11]}, {pfk[3], pfk[7], pfk[11]}) / (static_cast<double>(s - pfk_s) * dt_s)); pfk = fk; pfk_s = s; }
                qs.push_back(smp.q); qds.push_back(qd); pq = smp.q; pqd = qd;
            }
            for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); end_qd[u] = (q_to[u] - pq[u]) / dt_s; if (std::fabs(q_to[u] - pq[u]) > 1.0e-4 || std::fabs(end_qd[u]) > 0.50 * aj_sc * sc.qdd_max[u] * dt_s || std::fabs(end_qd[u] - pqd[u]) > 0.90 * aj_sc * sc.qdd_max[u] * dt_s) kin_ok = false; }
            if (!kin_ok || vtcp > 0.90 * max_tcp) { app_scale = std::max(0.02, app_scale * std::min(0.75, (0.84 * max_tcp) / std::max(1.0, vtcp))); continue; }
            io_traj.q_steps.insert(io_traj.q_steps.end(), qs.begin(), qs.end()); io_traj.qd_steps.insert(io_traj.qd_steps.end(), qds.begin(), qds.end()); io_traj.q_steps.push_back(q_to); io_traj.qd_steps.push_back(end_qd); ok = true; break;
        }
        if (!ok) return false;
    }
    do { io_traj.q_steps.push_back(q_to); io_traj.qd_steps.push_back({}); } while (io_traj.q_steps.size() < min_total_steps);
    return io_traj.q_steps.size() <= kMaxTotalSteps;
}
bool StepPoseMm(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, bool has_pos, const robotcore::kinematics::PositionerConfigPod& ep, const std::array<double, 11>& q, std::array<double, 3>& out_b, std::array<double, 3>& out_w) noexcept {
    FkTransform fk{}, wp{};
    if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {q[0], q[1], q[2], q[3], q[4], q[5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk)) return false;
    out_b = {fk[3], fk[7], fk[11]}; return !has_pos ? (out_w = out_b, true) : (robotcore::kinematics::TransformRobotBasePoseToWorkpiece(ep, kId4, fk, q[6], q[7], wp) == robotcore::kinematics::PositionerStatus::OK && (out_w = {wp[3], wp[7], wp[11]}, true));
}
jobs::MotionStatus ValidatePlannerCfg(const CurvedSplinePlannerConfig& cfg) noexcept {
    if (!Fin(cfg.standoff_mm) || !Fin(cfg.bridge_clearance_mm) || !Fin(cfg.payload_velocity_scale) || !Fin(cfg.payload_accel_jerk_scale) || !Fin(cfg.a_max_mm_s2) || !Fin(cfg.j_max_mm_s3) || !Fin(cfg.max_centripetal_acc_mm_s2) ||
        cfg.standoff_mm < 5.0 || cfg.standoff_mm > 150.0 || cfg.bridge_clearance_mm < 15.0 || cfg.bridge_clearance_mm > 400.0 || cfg.a_max_mm_s2 < 10.0 || cfg.a_max_mm_s2 > 5000.0 ||
        cfg.j_max_mm_s3 < 50.0 || cfg.j_max_mm_s3 > 50000.0 || cfg.max_centripetal_acc_mm_s2 < 50.0 || cfg.max_centripetal_acc_mm_s2 > 20000.0 || cfg.min_interpass_bridge_steps < 20u || cfg.min_interpass_bridge_steps > 5000u ||
        cfg.payload_velocity_scale <= 0.0 || cfg.payload_velocity_scale > 1.0 || cfg.payload_accel_jerk_scale <= 0.0 || cfg.payload_accel_jerk_scale > 1.0) return jobs::MotionStatus::INVALID_ARGUMENT;
    return (cfg.payload_velocity_scale < 0.25 || cfg.payload_accel_jerk_scale < 0.0625) ? jobs::MotionStatus::SAFETY_REJECTED : jobs::MotionStatus::OK;
}
bool CheckKnotsAndNormals(const std::vector<std::array<double, 3>>& knots, const std::array<double, 3>& seam_nrm, const std::vector<std::array<double, 3>>* opt_nrms,
                          std::vector<std::array<double, 3>>& out_nrms, std::vector<std::array<double, 3>>& out_tans, std::vector<double>& out_cum_s) {
    const std::size_t n = knots.size(); std::array<double, 3> base_n{};
    if (n < 3u || n > robotcore::trajectory::MAX_SPLINE_KNOTS || !UnitNrm3(seam_nrm, base_n) || (opt_nrms != nullptr && opt_nrms->size() != n)) return false;
    out_nrms.resize(n); out_tans.resize(n); out_cum_s.assign(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        if (!Fin3(knots[i]) || !UnitNrm3(opt_nrms != nullptr ? (*opt_nrms)[i] : base_n, out_nrms[i])) return false;
        if (i > 0u) { const double ds = Dist3(knots[i], knots[i - 1u]); if (ds < 1.0) return false; out_cum_s[i] = out_cum_s[i - 1u] + ds; }
    }
    if (out_cum_s.back() < 4.0) return false;
    for (std::size_t i = 0; i < n; ++i) { const auto& a = knots[(i == 0u) ? 0u : (i - 1u)]; const auto& b = knots[(i + 1u == n) ? (n - 1u) : (i + 1u)]; out_tans[i] = UnitOr({b[0] - a[0], b[1] - a[1], b[2] - a[2]}, {1, 0, 0}); }
    return true;
}
double EvalMonotoneHermite(const std::vector<double>& u, const std::vector<double>& y, double x) noexcept {
    const std::size_t n = u.size(); if (x <= u.front()) return y.front(); if (x >= u.back()) return y.back();
    const auto it = std::upper_bound(u.begin(), u.end(), x); const std::size_t i = static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(it - u.begin() - 1, 0, static_cast<std::ptrdiff_t>(n - 2)));
    const double h = std::max(1.0e-9, u[i + 1u] - u[i]), t = std::clamp((x - u[i]) / h, 0.0, 1.0), t2 = t * t, t3 = t2 * t;
    auto slp = [&](std::size_t k) { if (k == 0u || k + 1u == n) return 0.0; const double s0 = (y[k] - y[k - 1u]) / std::max(1.0e-9, u[k] - u[k - 1u]), s1 = (y[k + 1u] - y[k]) / std::max(1.0e-9, u[k + 1u] - u[k]); return (s0 * s1 <= 0.0) ? 0.0 : (0.5 * (s0 + s1)); };
    return (2.0 * t3 - 3.0 * t2 + 1.0) * y[i] + (t3 - 2.0 * t2 + t) * (slp(i) * h) + (-2.0 * t3 + 3.0 * t2) * y[i + 1u] + (t3 - t2) * (slp(i + 1u) * h);
}
}  // namespace
const char* ToString(GrooveLayerRole role) noexcept { static const char* const k[] = {"ROOT", "FILL", "CAP"}; return static_cast<unsigned>(role) < 3u ? k[static_cast<unsigned>(role)] : "ROOT"; }

jobs::MotionStatus PlanCurvedSplineWeldJob(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg,
    const std::vector<std::array<double, 3>>& seam_knots_mm, const std::array<double, 3>& seam_normal, const welding::WeaveConfig& weave, const std::array<double, 11>& start_q11,
    double travel_speed_mm_s, bool is_t1_mode, const CurvedSplinePlannerConfig& cfg, CurvedSplinePlanOutput& out, const ValidatedSceneView* optional_scene, uint64_t now_ns,
    const CollisionCheckConfig& col_cfg, const robotcore::safety::WorkspaceZoneSetPod* optional_zones, const std::vector<std::array<double, 3>>* optional_knot_normals) {
    out = CurvedSplinePlanOutput{}; const auto& sc = pkg.safety; bool has_pos = false; robotcore::kinematics::PositionerConfigPod eff_pos{};
    if (!CheckPkgAndTool(pkg, tool, optional_pos_cfg, has_pos, eff_pos)) return jobs::MotionStatus::INVALID_CONFIG;
    if (const auto cs = ValidatePlannerCfg(cfg); cs != jobs::MotionStatus::OK) return cs;
    if (!Fin(travel_speed_mm_s) || travel_speed_mm_s <= 0.0 || travel_speed_mm_s > sc.travel_speed_max_mm_s || !CheckQ11N(sc, has_pos, eff_pos, start_q11)) return jobs::MotionStatus::INVALID_ARGUMENT;
    const double v_sc = cfg.payload_velocity_scale, aj_sc = cfg.payload_accel_jerk_scale, v_scaled = travel_speed_mm_s * v_sc, max_tcp = MaxTcpCap(sc, is_t1_mode);
    if (is_t1_mode && (travel_speed_mm_s > kIsoT1MaxTcpMmS || v_scaled > kIsoT1MaxTcpMmS)) return jobs::MotionStatus::MODE_FORBIDDEN;
    if (weave.pattern != welding::WeavePattern::NONE) {
        if (const auto ws = welding::ValidateWeaveConfig(weave, v_scaled, sc, is_t1_mode); ws != welding::WeldStatus::OK)
            return (ws == welding::WeldStatus::MODE_FORBIDDEN) ? jobs::MotionStatus::MODE_FORBIDDEN : ((ws == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED) ? jobs::MotionStatus::SAFETY_REJECTED : jobs::MotionStatus::INVALID_ARGUMENT);
    }
    if (optional_scene != nullptr && (col_cfg.substeps_per_segment < 2u || col_cfg.substeps_per_segment > 512u)) return jobs::MotionStatus::INVALID_ARGUMENT;
    std::vector<std::array<double, 3>> nrms, tans; std::vector<double> cum_s;
    if (!CheckKnotsAndNormals(seam_knots_mm, seam_normal, optional_knot_normals, nrms, tans, cum_s)) return jobs::MotionStatus::INVALID_ARGUMENT;
    const std::size_t n_k = seam_knots_mm.size();
    robotcore::trajectory::CartesianSplineRequest sreq{}; sreq.knot_count = static_cast<uint8_t>(n_k); sreq.max_centripetal_acc_mm_s2 = cfg.max_centripetal_acc_mm_s2 * aj_sc;
    std::vector<FkTransform> knot_tfs(n_k); std::vector<double> u_kn(n_k), e1_kn(n_k, 0.0), e2_kn(n_k, 0.0), nx_kn(n_k), ny_kn(n_k), nz_kn(n_k);
    for (std::size_t i = 0; i < n_k; ++i) {
        robotcore::kinematics::SeamFramePod sf{}; robotcore::kinematics::WeldTorchPosePod tp{}; const auto& p = seam_knots_mm[i]; const auto& t = tans[i];
        if (robotcore::kinematics::BuildSeamFrame(p, p, {p[0] + 20.0 * t[0], p[1] + 20.0 * t[1], p[2] + 20.0 * t[2]}, nrms[i], sf) != robotcore::kinematics::TorchOrientStatus::OK ||
            robotcore::kinematics::ApplySeamFrameTorchAngles(sf, {0, 0, 0, 0}, tp) != robotcore::kinematics::TorchOrientStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
        knot_tfs[i] = tp.pose_matrix; auto q = MatToQuatWxyz(tp.pose_matrix);
        if (i > 0u && (q[0] * sreq.knots[i - 1u].quat_wxyz[0] + q[1] * sreq.knots[i - 1u].quat_wxyz[1] + q[2] * sreq.knots[i - 1u].quat_wxyz[2] + q[3] * sreq.knots[i - 1u].quat_wxyz[3]) < 0.0) q = {-q[0], -q[1], -q[2], -q[3]};
        sreq.knots[i] = {p, q}; u_kn[i] = cum_s[i] / cum_s.back(); nx_kn[i] = nrms[i][0]; ny_kn[i] = nrms[i][1]; nz_kn[i] = nrms[i][2];
    }
    if (has_pos) {
        robotcore::kinematics::PositionerIkConfigPod pik_cfg{}; pik_cfg.e1_max_vel_rad_s = sc.qd_max[6]; pik_cfg.e2_max_vel_rad_s = sc.qd_max[7]; double pe1 = start_q11[6], pe2 = start_q11[7];
        for (std::size_t i = 0; i < n_k; ++i) { robotcore::kinematics::PositionerIkSolutionPod pik{}; if (robotcore::kinematics::SolvePositionerGravityBest(eff_pos, nrms[i], pe1, pe2, pik_cfg, pik) != robotcore::kinematics::PositionerStatus::OK || !pik.within_limits) return jobs::MotionStatus::IK_FAILED; e1_kn[i] = pe1 = pik.e1_rad; e2_kn[i] = pe2 = pik.e2_rad; }
    }
    const bool use_pieper = (robotcore::kinematics::SelectEffectiveIkSolver(pkg.kinematics) == robotcore::kinematics::IKSolverType::ANALYTICAL) && robotcore::kinematics::IsPieperSphericalWristCompatible(pkg.kinematics);
    const robotcore::kinematics::NumericalIkConfigPod tight_nik{1.0e-9, 1.0e-11, 1000.0, 1.0e-10, 0.6, 80, 0};
    auto solve_psi = [&](double psi, const FkTransform& l_tf, double e1, double e2, const std::array<double, 6>& seed, double max_jump, std::array<double, 11>& oq) noexcept {
        FkTransform rtf{}, b_tf{}; std::array<double, 6> q6{};
        if (!robotcore::kinematics::RotateTargetAroundToolZ(l_tf, psi, rtf)) return false;
        if (!has_pos) b_tf = rtf; else if (robotcore::kinematics::TransformWorkpiecePoseToRobotBase(eff_pos, kId4, rtf, e1, e2, b_tf) != robotcore::kinematics::PositionerStatus::OK) return false;
        if (use_pieper) { robotcore::kinematics::PieperIkSolutionSet iks{}; robotcore::kinematics::PieperIkSolution ps{}; if (robotcore::kinematics::SolvePieperIk6(pkg.kinematics, b_tf, tool.tcp_xyz_mm, tool.tcp_rpy_rad, iks, &seed) != robotcore::kinematics::PieperIkStatus::OK || robotcore::kinematics::SelectNearestPieperSolution(iks, seed, ps) != robotcore::kinematics::PieperIkStatus::OK || !ps.valid) return false; q6 = ps.q; }
        else { robotcore::kinematics::NumericalIkSolutionPod nik{}; if (robotcore::kinematics::SolveNumericalIk6(pkg.kinematics, b_tf, tool.tcp_xyz_mm, tool.tcp_rpy_rad, seed, nik, tight_nik) != robotcore::kinematics::PieperIkStatus::OK || !nik.valid) return false; q6 = nik.q; }
        for (std::size_t j = 0; j < 6u; ++j) if (std::fabs(q6[j] - seed[j]) > max_jump) return false;
        oq = {q6[0], q6[1], q6[2], q6[3], q6[4], q6[5], has_pos ? e1 : 0.0, has_pos ? e2 : 0.0, 0, 0, 0}; return CheckQ11N(sc, has_pos, eff_pos, oq);
    };
    const std::array<double, 6> ref6{start_q11[0], start_q11[1], start_q11[2], start_q11[3], start_q11[4], start_q11[5]};
    FkTransform pre_tf = knot_tfs[0], ret_tf = knot_tfs.back(), tf0_b = knot_tfs[0];
    pre_tf[3] += cfg.standoff_mm * nrms[0][0]; pre_tf[7] += cfg.standoff_mm * nrms[0][1]; pre_tf[11] += cfg.standoff_mm * nrms[0][2];
    ret_tf[3] += cfg.standoff_mm * nrms.back()[0]; ret_tf[7] += cfg.standoff_mm * nrms.back()[1]; ret_tf[11] += cfg.standoff_mm * nrms.back()[2];
    if (has_pos && robotcore::kinematics::TransformWorkpiecePoseToRobotBase(eff_pos, kId4, knot_tfs[0], e1_kn[0], e2_kn[0], tf0_b) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::IK_FAILED;
    double psi_opt = 0.0, best_psi_cost = std::numeric_limits<double>::infinity(); std::array<double, 11> q_pre{}; bool found_psi = false;
    auto check_chain = [&](double cpsi, const std::array<double, 6>& q0_seed, std::array<double, 11>& out_pre) noexcept {
        if (!solve_psi(cpsi, pre_tf, e1_kn[0], e2_kn[0], q0_seed, 1.4, out_pre)) return false;
        std::array<double, 6> sd{out_pre[0], out_pre[1], out_pre[2], out_pre[3], out_pre[4], out_pre[5]}; std::array<double, 11> qk{};
        for (std::size_t i = 0; i < n_k; ++i) { if (!solve_psi(cpsi, knot_tfs[i], e1_kn[i], e2_kn[i], sd, 1.4, qk)) return false; for (std::size_t j = 0; j < 6u; ++j) sd[j] = qk[j]; }
        return solve_psi(cpsi, ret_tf, e1_kn.back(), e2_kn.back(), sd, 1.4, qk);
    };
    robotcore::kinematics::WeldingPieperIkResult wik0{};
    if (robotcore::kinematics::SolveWeldingRobotIk6(pkg.kinematics, tf0_b, tool.tcp_xyz_mm, tool.tcp_rpy_rad, ref6, wik0) == robotcore::kinematics::PieperIkStatus::OK && wik0.valid && check_chain(wik0.psi_rad, wik0.solution.q, q_pre)) { psi_opt = wik0.psi_rad; found_psi = true; }
    else for (int ps_i = -6; ps_i <= 6; ++ps_i) {
        const double cpsi = ps_i * (kPi / 6.0); FkTransform r0{}, b0{}; robotcore::kinematics::PieperIkSolutionSet s0{};
        if (!robotcore::kinematics::RotateTargetAroundToolZ(pre_tf, cpsi, r0) || (has_pos && robotcore::kinematics::TransformWorkpiecePoseToRobotBase(eff_pos, kId4, r0, e1_kn[0], e2_kn[0], b0) != robotcore::kinematics::PositionerStatus::OK)) continue;
        if (!has_pos) b0 = r0;
        if (robotcore::kinematics::SolveRobotIk6(pkg.kinematics, b0, tool.tcp_xyz_mm, tool.tcp_rpy_rad, s0, &ref6) != robotcore::kinematics::PieperIkStatus::OK) continue;
        for (uint8_t br = 0; br < s0.count; ++br) {
            std::array<double, 11> cand_pre{}; if (!s0.solutions[br].valid || !check_chain(cpsi, s0.solutions[br].q, cand_pre)) continue;
            double cost = (cand_pre[4] * ref6[4] < 0.0) ? 4.0 : 0.0; for (std::size_t j = 0; j < 6u; ++j) { const double d = cand_pre[j] - ref6[j]; cost += d * d; }
            if (cost < best_psi_cost) { best_psi_cost = cost; psi_opt = cpsi; q_pre = cand_pre; found_psi = true; }
        }
    }
    if (!found_psi) return jobs::MotionStatus::IK_FAILED;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    auto solve_step6 = [&](const FkTransform& l_tf, double e1, double e2, const std::array<double, 6>& seed, std::array<double, 11>& oq) noexcept { return solve_psi(psi_opt, l_tf, e1, e2, seed, 0.35, oq); };
    MultiAxisStepTrajectory base_tr{{}, {}, start_q11, sc.cycle_ns, sc.num_joints, is_t1_mode, false};
    if (!AppendPtpBridgeN(pkg, start_q11, q_pre, is_t1_mode, 1u, base_tr, v_sc, aj_sc)) return jobs::MotionStatus::PLAN_FAILED;
    auto append_linear_leg = [&](MultiAxisStepTrajectory& io_t, const FkTransform& base_pose, const std::array<double, 3>& dir, double dist, double e1, double e2) {
        double lv = std::min({v_scaled, (is_t1_mode ? 75.0 : 100.0) * v_sc, 0.85 * v_sc * max_tcp}), la = std::max(5.0, 160.0 * aj_sc), lj = std::max(25.0, 1000.0 * aj_sc);
        for (int it = 0; it < 5; ++it) {
            robotcore::trajectory::DoubleSScalarPlan lp{}; std::size_t ns = 0u;
            if (robotcore::trajectory::PlanRestToRest({0.0, dist, lv, la, lj}, lp) != robotcore::trajectory::PlanStatus::OK || !SafeCeilSteps(lp.total_duration, dt_s, 2u, ns) || io_t.q_steps.size() + ns + 2u > kMaxTotalSteps) return false;
            std::vector<std::array<double, 11>> qs, qds; qs.reserve(ns + 1u); qds.reserve(ns + 1u); std::array<double, 11> pq = io_t.q_steps.back(), pqd{}; double ratio = 1.0;
            for (std::size_t s = 1; s <= ns; ++s) {
                robotcore::trajectory::DoubleSScalarSample ss{}; if (robotcore::trajectory::Sample(lp, std::min(lp.total_duration, static_cast<double>(s) * dt_s), ss) != robotcore::trajectory::SampleStatus::OK) return false;
                FkTransform tf = base_pose; tf[3] += ss.q * dir[0]; tf[7] += ss.q * dir[1]; tf[11] += ss.q * dir[2];
                std::array<double, 11> nq{}, qd{}; if (!solve_step6(tf, e1, e2, {pq[0], pq[1], pq[2], pq[3], pq[4], pq[5]}, nq)) return false;
                for (int j = 0; j < sc.num_joints; ++j) { const auto u = static_cast<std::size_t>(j); qd[u] = (nq[u] - pq[u]) / dt_s; ratio = std::max({ratio, std::fabs(qd[u]) / (0.88 * v_sc * sc.qd_max[u]), std::sqrt(std::fabs(qd[u] - pqd[u]) / (0.85 * aj_sc * sc.qdd_max[u] * dt_s))}); }
                qs.push_back(nq); qds.push_back(qd); pq = nq; pqd = qd;
            }
            for (int j = 0; j < sc.num_joints; ++j) ratio = std::max(ratio, std::sqrt(std::fabs(pqd[static_cast<std::size_t>(j)]) / (0.85 * aj_sc * sc.qdd_max[static_cast<std::size_t>(j)] * dt_s)));
            if (ratio > 1.0) { const double d = 1.08 * ratio; lv = std::max(1.0, lv / d); la = std::max(3.0, la / (d * d)); lj = std::max(15.0, lj / (d * d * d)); continue; }
            io_t.q_steps.insert(io_t.q_steps.end(), qs.begin(), qs.end()); io_t.qd_steps.insert(io_t.qd_steps.end(), qds.begin(), qds.end()); io_t.q_steps.push_back(pq); io_t.qd_steps.push_back({}); return true;
        }
        return false;
    };
    if (!append_linear_leg(base_tr, pre_tf, {-nrms[0][0], -nrms[0][1], -nrms[0][2]}, cfg.standoff_mm, e1_kn[0], e2_kn[0])) return jobs::MotionStatus::IK_FAILED;
    double v_eff = std::min(v_scaled, 0.94 * v_sc * max_tcp), a_eff = cfg.a_max_mm_s2 * aj_sc, j_eff = cfg.j_max_mm_s3 * aj_sc;
    MultiAxisStepTrajectory tr{}; robotcore::trajectory::CartesianSplinePlan splan{}; std::size_t seam_s0 = 0, seam_s1 = 0; double max_grav = 0.0; bool sp_ok = false;
    const bool has_wv = (weave.pattern != welding::WeavePattern::NONE && weave.amplitude_mm > 1.0e-6 && weave.wavelength_mm >= 2.0);
    for (int att = 0; att < 6; ++att) {
        sreq.limits = {0.0, 0.0, v_eff, a_eff, j_eff}; std::size_t n_sp = 0u;
        if (robotcore::trajectory::PlanCartesianSpline(sreq, splan) != robotcore::trajectory::CartesianInterpStatus::OK || !splan.valid || !SafeCeilSteps(splan.profile.total_duration, dt_s, 4u, n_sp) || base_tr.q_steps.size() + n_sp + 512u > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;
        tr = base_tr; seam_s0 = tr.q_steps.size(); std::array<double, 11> pq = tr.q_steps.back(), pqd{}; max_grav = 0.0; double ratio = 1.0;
        FkTransform pfk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {pq[0], pq[1], pq[2], pq[3], pq[4], pq[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pfk)) return jobs::MotionStatus::IK_FAILED;
        const double tot_len = std::max(1.0e-6, splan.total_arc_length_mm), w_ramp = std::min(0.25 * tot_len, std::max(4.0, weave.wavelength_mm)); std::array<double, 3> prev_ut = tans[0];
        for (std::size_t s = 1; s <= n_sp; ++s) {
            robotcore::trajectory::CartesianSample cs{}; if (robotcore::trajectory::SampleCartesianSpline(splan, std::min(splan.profile.total_duration, static_cast<double>(s) * dt_s), cs) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
            const double u = std::clamp(cs.path_s_mm / tot_len, 0.0, 1.0); const auto nu = UnitOr({EvalMonotoneHermite(u_kn, nx_kn, u), EvalMonotoneHermite(u_kn, ny_kn, u), EvalMonotoneHermite(u_kn, nz_kn, u)}, nrms[0]); auto xyz = cs.pose.xyz_mm;
            if (has_wv) {
                const auto ut = UnitOr(cs.linear_vel_mm_s, prev_ut); prev_ut = ut; const auto bn = OrthoBinorm(nu, ut); const auto np = Cross3(ut, bn);
                const double env = Smooth5(cs.path_s_mm / w_ramp) * Smooth5((tot_len - cs.path_s_mm) / w_ramp), phase = 2.0 * kPi * cs.path_s_mm / weave.wavelength_mm;
                const double lat = (weave.pattern == welding::WeavePattern::TRIANGULAR) ? (0.81057 * std::sin(phase) - 0.09006 * std::sin(3.0 * phase)) : std::sin(phase);
                const double lng = (weave.pattern == welding::WeavePattern::CIRCULAR) ? (0.35 * std::cos(phase)) : ((weave.pattern == welding::WeavePattern::FIGURE8) ? (0.45 * weave.figure8_ratio * std::sin(2.0 * phase)) : 0.0);
                const double nrm_o = (weave.pattern == welding::WeavePattern::CRESCENT) ? (0.20 * (1.0 - std::cos(phase))) : 0.0;
                for (std::size_t d = 0; d < 3u; ++d) xyz[d] += env * weave.amplitude_mm * (lat * bn[d] + lng * ut[d] + nrm_o * np[d]);
            }
            FkTransform l_tf{}; if (!robotcore::kinematics::PoseToFkTransform(xyz[0], xyz[1], xyz[2], cs.pose.quat_wxyz[0], cs.pose.quat_wxyz[1], cs.pose.quat_wxyz[2], cs.pose.quat_wxyz[3], l_tf)) return jobs::MotionStatus::PLAN_FAILED;
            const double e1 = has_pos ? EvalMonotoneHermite(u_kn, e1_kn, u) : 0.0, e2 = has_pos ? EvalMonotoneHermite(u_kn, e2_kn, u) : 0.0;
            if (has_pos) { robotcore::kinematics::GravityJacobian2x8 jg{}; std::array<double, 2> ge{}; if (robotcore::kinematics::ComputeWorkcellGravityJacobian8(eff_pos, nu, {0, 0, -1}, e1, e2, jg, ge) != robotcore::kinematics::WorkcellQpStatus::OK) return jobs::MotionStatus::IK_FAILED; max_grav = std::max(max_grav, std::hypot(ge[0], ge[1]) * kRadToDeg); }
            std::array<double, 11> nq{}, qd{}; if (!solve_step6(l_tf, e1, e2, {pq[0], pq[1], pq[2], pq[3], pq[4], pq[5]}, nq)) return jobs::MotionStatus::IK_FAILED;
            for (int j = 0; j < sc.num_joints; ++j) { const auto ju = static_cast<std::size_t>(j); qd[ju] = (nq[ju] - pq[ju]) / dt_s; ratio = std::max({ratio, std::fabs(qd[ju]) / (0.88 * v_sc * sc.qd_max[ju]), std::sqrt(std::fabs(qd[ju] - pqd[ju]) / (0.84 * aj_sc * sc.qdd_max[ju] * dt_s))}); }
            FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {nq[0], nq[1], nq[2], nq[3], nq[4], nq[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return jobs::MotionStatus::IK_FAILED;
            ratio = std::max(ratio, (Dist3({fk[3], fk[7], fk[11]}, {pfk[3], pfk[7], pfk[11]}) / dt_s) / (0.92 * v_sc * max_tcp)); tr.q_steps.push_back(nq); tr.qd_steps.push_back(qd); pq = nq; pqd = qd; pfk = fk;
        }
        for (int j = 0; j < sc.num_joints; ++j) ratio = std::max(ratio, std::sqrt(std::fabs(pqd[static_cast<std::size_t>(j)]) / (0.84 * aj_sc * sc.qdd_max[static_cast<std::size_t>(j)] * dt_s)));
        if (ratio > 1.0) { const double d = 1.06 * ratio; v_eff = std::max(0.5, v_eff / d); a_eff = std::max(2.0, a_eff / (d * d)); j_eff = std::max(10.0, j_eff / (d * d * d)); continue; }
        tr.q_steps.push_back(pq); tr.qd_steps.push_back({}); seam_s1 = tr.q_steps.size() - 1u; sp_ok = true; break;
    }
    if (!sp_ok) return jobs::MotionStatus::PLAN_FAILED;
    if (!append_linear_leg(tr, knot_tfs.back(), nrms.back(), cfg.standoff_mm, e1_kn.back(), e2_kn.back())) return jobs::MotionStatus::IK_FAILED;
    tr.valid = true;
    if (optional_zones != nullptr) { out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, tr.q_steps, &tr.start_q); if (out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED; }
    if (optional_scene != nullptr) {
        if (has_pos) out.collision = CheckRtcpTrajectoryCollisionFree(pkg, tool, eff_pos, tr, seam_s0, seam_s1, *optional_scene, now_ns, col_cfg);
        else {
            out.collision = {CollisionVerdict::CLEAR, "", 0, -1, std::numeric_limits<double>::infinity()};
            auto chk_q6 = [&](const std::array<double, 11>& qk, std::size_t idx, bool is_w) { auto r = CheckPoseCollisionFree(pkg, tool, {qk[0], qk[1], qk[2], qk[3], qk[4], qk[5]}, *optional_scene, now_ns, col_cfg, is_w); r.segment_index = idx; if (r.verdict != CollisionVerdict::CLEAR) { out.collision = r; return false; } out.collision.min_clearance_mm = std::min(out.collision.min_clearance_mm, r.min_clearance_mm); return true; };
            const std::size_t st = std::min<std::size_t>(16u, std::max<std::size_t>(1u, tr.q_steps.size() / col_cfg.substeps_per_segment));
            if (chk_q6(tr.start_q, 0u, false)) { for (std::size_t k = 0; k < tr.q_steps.size(); k += st) if (!chk_q6(tr.q_steps[k], k, k >= seam_s0 && k <= seam_s1)) break; if (out.collision.verdict == CollisionVerdict::CLEAR) (void)chk_q6(tr.q_steps.back(), tr.q_steps.size() - 1u, false); }
        }
        if (out.collision.verdict != CollisionVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED;
    }
    double max_spd = 0.0; if (!VerifyFullRtShieldN(pkg, tr, is_t1_mode, max_spd, v_sc, aj_sc)) return jobs::MotionStatus::SAFETY_REJECTED;
    out = {std::move(tr), seam_s0, seam_s1, splan.total_arc_length_mm, splan.effective_const_vel_mm_s, splan.max_curvature_1_per_mm, max_grav, max_spd, out.collision, out.zone_report}; return jobs::MotionStatus::OK;
}

jobs::MotionStatus PlanMultiPassGrooveWeldJob(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg,
    const std::vector<std::array<double, 3>>& groove_knots_mm, const std::array<double, 3>& seam_normal, const std::vector<GroovePassSpec>& passes, const welding::WeaveConfig& base_weave,
    const std::array<double, 11>& start_q11, double base_travel_speed_mm_s, bool is_t1_mode, const CurvedSplinePlannerConfig& cfg, MultiPassGroovePlanOutput& out,
    const ValidatedSceneView* optional_scene, uint64_t now_ns, const CollisionCheckConfig& col_cfg, const robotcore::safety::WorkspaceZoneSetPod* optional_zones, const std::vector<std::array<double, 3>>* optional_knot_normals) {
    out = MultiPassGroovePlanOutput{}; const auto& sc = pkg.safety; bool has_pos = false; robotcore::kinematics::PositionerConfigPod eff_pos{};
    if (!CheckPkgAndTool(pkg, tool, optional_pos_cfg, has_pos, eff_pos)) return jobs::MotionStatus::INVALID_CONFIG;
    if (const auto cs = ValidatePlannerCfg(cfg); cs != jobs::MotionStatus::OK) return cs;
    if (passes.empty() || passes.size() > kMaxPasses || !Fin(base_travel_speed_mm_s) || base_travel_speed_mm_s <= 0.0 || !CheckQ11N(sc, has_pos, eff_pos, start_q11)) return jobs::MotionStatus::INVALID_ARGUMENT;
    std::vector<std::array<double, 3>> nrms, tans; std::vector<double> cum_s;
    if (!CheckKnotsAndNormals(groove_knots_mm, seam_normal, optional_knot_normals, nrms, tans, cum_s) || passes.front().role != GrooveLayerRole::ROOT) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (std::size_t p = 0; p < passes.size(); ++p) {
        const auto& ps = passes[p];
        if (ps.pass_index == 0u || static_cast<unsigned>(ps.role) > 2u || (p > 0u && (ps.pass_index <= passes[p - 1u].pass_index || static_cast<unsigned>(ps.role) < static_cast<unsigned>(passes[p - 1u].role))) || !Fin(ps.delta_y_mm) || std::fabs(ps.delta_y_mm) > 25.0 ||
            !Fin(ps.delta_z_mm) || ps.delta_z_mm < -5.0 || ps.delta_z_mm > 35.0 || !Fin(ps.weave_amplitude_mm) || ps.weave_amplitude_mm < 0.0 || ps.weave_amplitude_mm > 12.0 || !Fin(ps.travel_speed_trim_ratio) || !Fin(ps.wire_feed_trim_ratio)) return jobs::MotionStatus::INVALID_ARGUMENT;
        if (std::fabs(ps.travel_speed_trim_ratio) > 0.20 + 1.0e-9 || std::fabs(ps.wire_feed_trim_ratio) > 0.20 + 1.0e-9) return jobs::MotionStatus::SAFETY_REJECTED;
    }
    MultiAxisStepTrajectory stitched{{}, {}, start_q11, sc.cycle_ns, sc.num_joints, is_t1_mode, false};
    std::array<double, 11> cur_q = start_q11; double ref_arc = 0.0, max_grav = 0.0, max_spd = 0.0, min_clr = std::numeric_limits<double>::infinity();
    for (std::size_t p = 0; p < passes.size(); ++p) {
        const auto& ps = passes[p]; std::vector<std::array<double, 3>> pk(groove_knots_mm.size()), pn = nrms;
        for (std::size_t i = 0; i < groove_knots_mm.size(); ++i) { const auto bn = OrthoBinorm(nrms[i], tans[i]); for (std::size_t d = 0; d < 3u; ++d) pk[i][d] = groove_knots_mm[i][d] + ps.delta_y_mm * bn[d] + ps.delta_z_mm * nrms[i][d]; }
        if (ps.reverse_direction) { std::reverse(pk.begin(), pk.end()); std::reverse(pn.begin(), pn.end()); }
        if (p > 0u && !AppendPtpBridgeN(pkg, cur_q, cur_q, is_t1_mode, stitched.q_steps.size() + cfg.min_interpass_bridge_steps, stitched, cfg.payload_velocity_scale, cfg.payload_accel_jerk_scale)) return jobs::MotionStatus::PLAN_FAILED;
        welding::WeaveConfig wv = base_weave;
        if (ps.weave_amplitude_mm > 1.0e-6) { if (wv.pattern == welding::WeavePattern::NONE) wv.pattern = welding::WeavePattern::SINUSOIDAL; wv.amplitude_mm = ps.weave_amplitude_mm; if (wv.wavelength_mm < 2.0) wv.wavelength_mm = 10.0; } else wv.pattern = welding::WeavePattern::NONE;
        auto pass_cfg = cfg; if (passes.size() > 1u) pass_cfg.standoff_mm = std::min(150.0, std::max(cfg.standoff_mm, cfg.bridge_clearance_mm));
        const std::size_t off = stitched.q_steps.size(); CurvedSplinePlanOutput sp{};
        const auto ms = PlanCurvedSplineWeldJob(pkg, tool, optional_pos_cfg, pk, seam_normal, wv, cur_q, base_travel_speed_mm_s * (1.0 + ps.travel_speed_trim_ratio), is_t1_mode, pass_cfg, sp, optional_scene, now_ns, col_cfg, optional_zones, &pn);
        out.zone_report = sp.zone_report; out.collision = sp.collision; if (out.collision.verdict != CollisionVerdict::CLEAR) out.collision.segment_index += off;
        if (ms != jobs::MotionStatus::OK) return ms;
        if (optional_scene != nullptr) { min_clr = std::min(min_clr, sp.collision.min_clearance_mm); out.collision.min_clearance_mm = min_clr; }
        if (off + sp.trajectory.q_steps.size() > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;
        stitched.q_steps.insert(stitched.q_steps.end(), sp.trajectory.q_steps.begin(), sp.trajectory.q_steps.end()); stitched.qd_steps.insert(stitched.qd_steps.end(), sp.trajectory.qd_steps.begin(), sp.trajectory.qd_steps.end());
        out.seam_windows.push_back({"pass_" + std::to_string(ps.pass_index) + "_" + ToString(ps.role), p, off + sp.seam_start_step, off + sp.seam_end_step, ps.reverse_direction});
        out.pass_windows.push_back({ps.pass_index, ps.role, off + sp.seam_start_step, off + sp.seam_end_step, sp.effective_const_vel_mm_s, 1.0 + ps.wire_feed_trim_ratio, ps.reverse_direction});
        if (p == 0u) ref_arc = sp.spline_arc_length_mm; max_grav = std::max(max_grav, sp.max_gravity_residual_deg); max_spd = std::max(max_spd, sp.max_tcp_speed_mm_s); cur_q = stitched.q_steps.back();
    }
    stitched.valid = true;
    if (optional_zones != nullptr) { out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, stitched.q_steps, &stitched.start_q); if (out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED; }
    double full_spd = 0.0; if (!VerifyFullRtShieldN(pkg, stitched, is_t1_mode, full_spd, cfg.payload_velocity_scale, cfg.payload_accel_jerk_scale)) return jobs::MotionStatus::SAFETY_REJECTED;
    out.trajectory = std::move(stitched); out.spline_arc_length_mm = ref_arc; out.max_gravity_residual_deg = max_grav; out.max_tcp_speed_mm_s = std::max(max_spd, full_spd); return jobs::MotionStatus::OK;
}

jobs::MotionStatus PlanBackwardOnSeamPath(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const MultiAxisStepTrajectory& source_traj,
    const std::array<double, 11>& current_q11, bool is_t1_mode, const BackwardRetraceRequest& req, BackwardRetraceOutput& out,
    const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg, const robotcore::safety::WorkspaceZoneSetPod* optional_zones) {
    out = BackwardRetraceOutput{}; const auto& sc = pkg.safety; bool has_pos = false; robotcore::kinematics::PositionerConfigPod eff_pos{};
    if (!CheckPkgAndTool(pkg, tool, optional_pos_cfg, has_pos, eff_pos)) return jobs::MotionStatus::INVALID_CONFIG;
    if (!is_t1_mode || !req.warning_acknowledged) return jobs::MotionStatus::MODE_FORBIDDEN;
    if (!req.arc_is_off) return jobs::MotionStatus::SAFETY_REJECTED;
    if (!Fin(req.retrace_distance_mm) || req.retrace_distance_mm < 5.0 || req.retrace_distance_mm > 80.0 || !Fin(req.t1_retrace_speed_mm_s) || req.t1_retrace_speed_mm_s <= 0.0) return jobs::MotionStatus::INVALID_ARGUMENT;
    if (req.t1_retrace_speed_mm_s > kIsoT1MaxTcpMmS) return jobs::MotionStatus::MODE_FORBIDDEN;
    if (!source_traj.valid || source_traj.num_joints != sc.num_joints || source_traj.cycle_ns != sc.cycle_ns || source_traj.q_steps.size() < 4u || source_traj.q_steps.size() > kMaxTotalSteps || source_traj.q_steps.size() != source_traj.qd_steps.size() || req.halted_step == 0u || req.halted_step >= source_traj.q_steps.size() || !CheckQ11N(sc, has_pos, eff_pos, current_q11)) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (int j = 0; j < sc.num_joints; ++j) if (std::fabs(current_q11[static_cast<std::size_t>(j)] - source_traj.q_steps[req.halted_step][static_cast<std::size_t>(j)]) > 1.0e-3) return jobs::MotionStatus::INVALID_ARGUMENT;
    std::array<double, 3> pb_prev{}, pw_prev{}; if (!StepPoseMm(pkg, tool, has_pos, eff_pos, source_traj.q_steps[req.halted_step], pb_prev, pw_prev)) return jobs::MotionStatus::IK_FAILED;
    double acc_mm = 0.0, max_step_mm = 1.0e-6; std::size_t ov_step = req.halted_step;
    for (std::size_t k = req.halted_step; k > 0u; --k) { std::array<double, 3> pb{}, pw{}; if (!StepPoseMm(pkg, tool, has_pos, eff_pos, source_traj.q_steps[k - 1u], pb, pw)) return jobs::MotionStatus::IK_FAILED; const double d = has_pos ? std::max(Dist3(pb, pb_prev), Dist3(pw, pw_prev)) : Dist3(pb, pb_prev); acc_mm += d; max_step_mm = std::max(max_step_mm, d); pb_prev = pb; pw_prev = pw; ov_step = k - 1u; if (acc_mm >= req.retrace_distance_mm) break; }
    if (ov_step >= req.halted_step || acc_mm < 5.0) return jobs::MotionStatus::PLAN_FAILED;
    const std::size_t m = req.halted_step - ov_step; const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; double max_rate = std::min(0.95, (req.t1_retrace_speed_mm_s * dt_s) / max_step_mm);
    for (std::size_t idx = ov_step + 1u; idx <= req.halted_step; ++idx) for (int j = 0; j < sc.num_joints; ++j) { const auto u = static_cast<std::size_t>(j); const double dq = std::fabs(source_traj.q_steps[idx][u] - source_traj.q_steps[idx - 1u][u]) / dt_s; if (dq > 1.0e-9) max_rate = std::min(max_rate, (0.20 * sc.qd_max[u]) / dq); }
    robotcore::trajectory::DoubleSScalarPlan sp{}; std::size_t n_out = 0u;
    if (robotcore::trajectory::PlanRestToRest({0.0, static_cast<double>(m), std::max(0.02, max_rate) / dt_s, 3.0 / dt_s, 18.0 / dt_s}, sp) != robotcore::trajectory::PlanStatus::OK || !SafeCeilSteps(sp.total_duration, dt_s, 4u, n_out) || n_out + 4u > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;
    MultiAxisStepTrajectory rtr{{}, {}, current_q11, sc.cycle_ns, sc.num_joints, true, false};
    std::array<double, 11> pq = current_q11, q_err{}; for (int j = 0; j < sc.num_joints; ++j) { const auto u = static_cast<std::size_t>(j); q_err[u] = current_q11[u] - source_traj.q_steps[req.halted_step][u]; }
    for (std::size_t s = 1; s <= n_out; ++s) {
        robotcore::trajectory::DoubleSScalarSample ss{}; if (robotcore::trajectory::Sample(sp, std::min(sp.total_duration, static_cast<double>(s) * dt_s), ss) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
        const double u_pos = std::clamp(ss.q, 0.0, static_cast<double>(m)); const std::size_t i0 = std::min(m - 1u, static_cast<std::size_t>(std::floor(u_pos)));
        const double frac = u_pos - static_cast<double>(i0), blend = 1.0 - Smooth5(u_pos / static_cast<double>(m));
        const auto& qa = source_traj.q_steps[req.halted_step - i0]; const auto& qb = source_traj.q_steps[req.halted_step - i0 - 1u];
        std::array<double, 11> nq{}, qd{}; for (int j = 0; j < sc.num_joints; ++j) { const auto ju = static_cast<std::size_t>(j); nq[ju] = qa[ju] + frac * (qb[ju] - qa[ju]) + blend * q_err[ju]; qd[ju] = (nq[ju] - pq[ju]) / dt_s; }
        rtr.q_steps.push_back(nq); rtr.qd_steps.push_back(qd); pq = nq;
    }
    std::array<double, 11> qd_last{}; for (int j = 0; j < sc.num_joints; ++j) { const auto ju = static_cast<std::size_t>(j); qd_last[ju] = (source_traj.q_steps[ov_step][ju] - pq[ju]) / dt_s; }
    rtr.q_steps.push_back(source_traj.q_steps[ov_step]); rtr.qd_steps.push_back(qd_last); rtr.q_steps.push_back(source_traj.q_steps[ov_step]); rtr.qd_steps.push_back({}); rtr.valid = true;
    if (optional_zones != nullptr) { out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, rtr.q_steps, &rtr.start_q); if (out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED; }
    double max_spd = 0.0; if (!VerifyFullRtShieldN(pkg, rtr, true, max_spd) || max_spd > req.t1_retrace_speed_mm_s * 1.15 + 5.0) return jobs::MotionStatus::SAFETY_REJECTED;
    out = {std::move(rtr), req.halted_step, ov_step, acc_mm, max_spd, out.zone_report}; return jobs::MotionStatus::OK;
}

jobs::MotionStatus BuildSeamOverlapRestartPlan(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const MultiAxisStepTrajectory& source_traj,
    const std::vector<SeamStepWindow>& source_windows, std::size_t halted_step, std::size_t overlap_step, const std::array<double, 11>& current_q11,
    SeamOverlapRestartOutput& out, const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg, const robotcore::safety::WorkspaceZoneSetPod* optional_zones) {
    out = SeamOverlapRestartOutput{}; const auto& sc = pkg.safety; bool has_pos = false; robotcore::kinematics::PositionerConfigPod eff_pos{};
    if (!CheckPkgAndTool(pkg, tool, optional_pos_cfg, has_pos, eff_pos)) return jobs::MotionStatus::INVALID_CONFIG;
    if (!source_traj.valid || source_traj.num_joints != sc.num_joints || source_traj.cycle_ns != sc.cycle_ns || source_traj.q_steps.size() < 4u || source_traj.q_steps.size() > kMaxTotalSteps || source_traj.q_steps.size() != source_traj.qd_steps.size() || overlap_step >= halted_step || halted_step >= source_traj.q_steps.size() || !CheckQ11N(sc, has_pos, eff_pos, current_q11)) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (const auto& w : source_windows) if (!IsSafeCatalogId(w.seam_id) || w.start_step >= w.end_step || w.end_step >= source_traj.q_steps.size()) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (int j = 0; j < sc.num_joints; ++j) if (std::fabs(current_q11[static_cast<std::size_t>(j)] - source_traj.q_steps[overlap_step][static_cast<std::size_t>(j)]) > 1.0e-3) return jobs::MotionStatus::INVALID_ARGUMENT;
    std::array<double, 3> pb_prev{}, pw_prev{}; if (!StepPoseMm(pkg, tool, has_pos, eff_pos, source_traj.q_steps[overlap_step], pb_prev, pw_prev)) return jobs::MotionStatus::IK_FAILED;
    double ov_mm = 0.0;
    for (std::size_t k = overlap_step + 1u; k <= halted_step; ++k) { std::array<double, 3> pb{}, pw{}; if (!StepPoseMm(pkg, tool, has_pos, eff_pos, source_traj.q_steps[k], pb, pw)) return jobs::MotionStatus::IK_FAILED; ov_mm += has_pos ? std::max(Dist3(pb, pb_prev), Dist3(pw, pw_prev)) : Dist3(pb, pb_prev); pb_prev = pb; pw_prev = pw; }
    if (ov_mm < 4.5 || ov_mm > 85.0) return jobs::MotionStatus::INVALID_ARGUMENT;
    const std::size_t n_src = source_traj.q_steps.size(), rem = n_src - 1u - overlap_step; if (rem < 4u) return jobs::MotionStatus::PLAN_FAILED;
    if (!CheckQ11N(sc, has_pos, eff_pos, (overlap_step > 0u) ? source_traj.q_steps[overlap_step - 1u] : source_traj.start_q)) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (std::size_t k = overlap_step; k < n_src; ++k) if (!CheckQ11N(sc, has_pos, eff_pos, source_traj.q_steps[k])) return jobs::MotionStatus::INVALID_ARGUMENT;
    const int nj = sc.num_joints; const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    const bool t1_req = source_traj.is_t1_compatible; const double max_tcp = MaxTcpCap(sc, t1_req);
    FkTransform start_fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {current_q11[0], current_q11[1], current_q11[2], current_q11[3], current_q11[4], current_q11[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, start_fk)) return jobs::MotionStatus::IK_FAILED;
    std::array<double, 11> q_err{}; double t_err_s = 0.08;
    for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); q_err[u] = current_q11[u] - source_traj.q_steps[overlap_step][u]; t_err_s = std::max(t_err_s, std::sqrt((5.7735027 * std::fabs(q_err[u])) / (0.30 * sc.qdd_max[u]))); }
    std::size_t base_err = 0u; if (!SafeCeilSteps(t_err_s, dt_s, 4u, base_err)) return jobs::MotionStatus::PLAN_FAILED;
    auto tangent_at = [&](std::size_t k, std::size_t u) noexcept -> double {
        if (k + 1u >= n_src) return 0.0;
        const double qk = source_traj.q_steps[k][u], d0 = qk - ((k > 0u) ? source_traj.q_steps[k - 1u][u] : source_traj.start_q[u]), d1 = source_traj.q_steps[k + 1u][u] - qk;
        if (!Fin(d0) || !Fin(d1) || d0 * d1 <= 0.0) return 0.0;
        const double cap = 2.0 * std::min(std::fabs(d0), std::fabs(d1)); return std::clamp(0.5 * (d0 + d1), -cap, cap);
    };
    auto sample_src = [&](double tau, double blend) noexcept {
        const double cl = std::clamp(tau, 0.0, static_cast<double>(rem)); const std::size_t i0 = std::min(rem - 1u, static_cast<std::size_t>(std::floor(cl))), idx0 = overlap_step + i0, idx1 = idx0 + 1u;
        const double f = cl - static_cast<double>(i0), f2 = f * f, f3 = f2 * f, h00 = 2.0 * f3 - 3.0 * f2 + 1.0, h10 = f3 - 2.0 * f2 + f, h01 = -2.0 * f3 + 3.0 * f2, h11 = f3 - f2;
        const auto& qa = source_traj.q_steps[idx0]; const auto& qb = source_traj.q_steps[idx1]; std::array<double, 11> nq{};
        for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); nq[u] = h00 * qa[u] + h10 * tangent_at(idx0, u) + h01 * qb[u] + h11 * tangent_at(idx1, u) + blend * q_err[u]; }
        return nq;
    };
    auto check_step = [&](const std::array<double, 11>& nq, const std::array<double, 11>& pq, const std::array<double, 11>& pqd, const FkTransform& pfk, std::array<double, 11>& out_qd, FkTransform& out_fk, double& io_ratio, bool& out_geom_ok) noexcept -> bool {
        out_qd.fill(0.0); out_fk = pfk; out_geom_ok = CheckQ11N(sc, has_pos, eff_pos, nq); if (!out_geom_ok) return false;
        bool lim_ok = true;
        for (int j = 0; j < nj; ++j) {
            const auto u = static_cast<std::size_t>(j); const double qd = (nq[u] - pq[u]) / dt_s; if (!Fin(qd)) { out_geom_ok = false; return false; }
            out_qd[u] = qd; const double dqd = std::fabs(qd - pqd[u]);
            if (std::fabs(qd) > kVelM * sc.qd_max[u] || dqd > kAccM * sc.qdd_max[u] * dt_s) lim_ok = false;
            io_ratio = std::max({io_ratio, std::fabs(qd) / (0.94 * sc.qd_max[u]), std::sqrt(dqd / (0.90 * sc.qdd_max[u] * dt_s))});
        }
        if (t1_req || sc.check_process) {
            if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {nq[0], nq[1], nq[2], nq[3], nq[4], nq[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, out_fk)) { out_geom_ok = false; return false; }
            const double v_mm_s = Dist3({out_fk[3], out_fk[7], out_fk[11]}, {pfk[3], pfk[7], pfk[11]}) / dt_s;
            if (!Fin(v_mm_s)) { out_geom_ok = false; return false; }
            if (v_mm_s > kVelM * max_tcp) lim_ok = false;
            io_ratio = std::max(io_ratio, v_mm_s / (0.95 * max_tcp));
        }
        return lim_ok;
    };
    MultiAxisStepTrajectory rst{{}, {}, current_q11, sc.cycle_ns, nj, t1_req, false}; std::vector<double> tau_hist; bool built = false;
    for (std::size_t h_ramp : {40u, 80u, 120u, 180u, 260u, 400u, 600u, 900u, 1400u}) {
        if (rem <= h_ramp + 4u || rem + h_ramp + 4u > kMaxTotalSteps) continue;
        const std::size_t n_ramp = 2u * h_ramp, n_err = std::min(n_ramp, base_err); std::vector<std::array<double, 11>> rq, rqd; std::vector<double> rtau; rq.reserve(n_ramp); rqd.reserve(n_ramp); rtau.reserve(n_ramp);
        std::array<double, 11> pq = current_q11, pqd{}; FkTransform pfk = start_fk; double tau = 0.0, dummy_r = 1.0; bool ok = true, fatal_geom = false;
        for (std::size_t k = 1u; k <= n_ramp; ++k) {
            tau = (k == n_ramp) ? static_cast<double>(h_ramp) : (tau + Smooth5((static_cast<double>(k) - 0.5) / static_cast<double>(n_ramp)));
            const double bl = (k >= n_err) ? 0.0 : (1.0 - Smooth5(static_cast<double>(k) / static_cast<double>(n_err)));
            const auto nq = sample_src(tau, bl); std::array<double, 11> qd{}; FkTransform fk{}; bool g_ok = true;
            if (!check_step(nq, pq, pqd, pfk, qd, fk, dummy_r, g_ok)) { ok = false; if (!g_ok && (bl == 0.0 || !CheckQ11N(sc, has_pos, eff_pos, sample_src(tau, 0.0)))) fatal_geom = true; break; }
            rq.push_back(nq); rqd.push_back(qd); rtau.push_back(tau); pq = nq; pqd = qd; pfk = fk;
        }
        if (ok) { std::array<double, 11> sqd{}; FkTransform sfk{}; bool g_ok = true; if (!check_step(source_traj.q_steps[overlap_step + h_ramp + 1u], pq, pqd, pfk, sqd, sfk, dummy_r, g_ok)) { ok = false; if (!g_ok) fatal_geom = true; } }
        if (!ok) { if (fatal_geom) return jobs::MotionStatus::SAFETY_REJECTED; continue; }
        const std::size_t tail_start = overlap_step + h_ramp + 1u; rst.q_steps = std::move(rq); rst.qd_steps = std::move(rqd); tau_hist = std::move(rtau);
        rst.q_steps.reserve(rst.q_steps.size() + (n_src - tail_start) + 1u); rst.qd_steps.reserve(rst.qd_steps.size() + (n_src - tail_start) + 1u); tau_hist.reserve(tau_hist.size() + (n_src - tail_start) + 1u);
        for (std::size_t idx = tail_start; idx < n_src; ++idx) {
            std::array<double, 11> qd{}; for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); qd[u] = (source_traj.q_steps[idx][u] - pq[u]) / dt_s; }
            rst.q_steps.push_back(source_traj.q_steps[idx]); rst.qd_steps.push_back(qd); tau_hist.push_back(static_cast<double>(idx - overlap_step)); pq = source_traj.q_steps[idx];
        }
        built = true; break;
    }
    if (!built) {
        double max_vr = 0.05; FkTransform p_scan{};
        if ((t1_req || sc.check_process) && !robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {source_traj.q_steps[overlap_step][0], source_traj.q_steps[overlap_step][1], source_traj.q_steps[overlap_step][2], source_traj.q_steps[overlap_step][3], source_traj.q_steps[overlap_step][4], source_traj.q_steps[overlap_step][5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, p_scan)) return jobs::MotionStatus::IK_FAILED;
        for (std::size_t idx = overlap_step + 1u; idx < n_src; ++idx) {
            for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); const double vr = std::fabs(source_traj.q_steps[idx][u] - source_traj.q_steps[idx - 1u][u]) / (dt_s * sc.qd_max[u]); if (!Fin(vr)) return jobs::MotionStatus::INVALID_ARGUMENT; max_vr = std::max(max_vr, vr); }
            if (t1_req || sc.check_process) { FkTransform fk_s{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {source_traj.q_steps[idx][0], source_traj.q_steps[idx][1], source_traj.q_steps[idx][2], source_traj.q_steps[idx][3], source_traj.q_steps[idx][4], source_traj.q_steps[idx][5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk_s)) return jobs::MotionStatus::IK_FAILED; max_vr = std::max(max_vr, Dist3({fk_s[3], fk_s[7], fk_s[11]}, {p_scan[3], p_scan[7], p_scan[11]}) / (dt_s * max_tcp)); p_scan = fk_s; }
        }
        double v_rate = std::min(0.90, 0.88 / max_vr), a_rate = std::min(2.5, 0.80 / max_vr);
        for (int att = 0; att < 6; ++att) {
            robotcore::trajectory::DoubleSScalarPlan sp{}; std::size_t ns = 0u, s_err = 0u;
            if (robotcore::trajectory::PlanRestToRest({0.0, static_cast<double>(rem), v_rate / dt_s, a_rate / dt_s, (6.0 * a_rate) / dt_s}, sp) != robotcore::trajectory::PlanStatus::OK || !SafeCeilSteps(sp.total_duration, dt_s, 4u, ns) || ns + 4u > kMaxTotalSteps || !SafeCeilSteps(std::min(0.50, t_err_s * (1.0 + 0.5 * static_cast<double>(att))), dt_s, 4u, s_err)) return jobs::MotionStatus::PLAN_FAILED;
            s_err = std::min(ns, s_err); std::vector<std::array<double, 11>> rq, rqd; std::vector<double> rtau; rq.reserve(ns + 1u); rqd.reserve(ns + 1u); rtau.reserve(ns + 1u);
            std::array<double, 11> pq = current_q11, pqd{}; FkTransform pfk = start_fk; double ratio = 1.0; bool ok = true, fatal_geom = false;
            for (std::size_t s = 1u; s <= ns; ++s) {
                robotcore::trajectory::DoubleSScalarSample ss{}; if (robotcore::trajectory::Sample(sp, std::min(sp.total_duration, static_cast<double>(s) * dt_s), ss) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
                const double tau_s = (s == ns) ? static_cast<double>(rem) : std::clamp(ss.q, rtau.empty() ? 0.0 : rtau.back(), static_cast<double>(rem)), bl = (s >= s_err) ? 0.0 : (1.0 - Smooth5(static_cast<double>(s) / static_cast<double>(s_err)));
                const auto nq = sample_src(tau_s, bl); std::array<double, 11> qd{}; FkTransform fk{}; bool g_ok = true;
                if (!check_step(nq, pq, pqd, pfk, qd, fk, ratio, g_ok)) { ok = false; if (!g_ok) { if (bl == 0.0 || !CheckQ11N(sc, has_pos, eff_pos, sample_src(tau_s, 0.0))) fatal_geom = true; break; } }
                rq.push_back(nq); rqd.push_back(qd); rtau.push_back(tau_s); pq = nq; pqd = qd; pfk = fk;
            }
            if (fatal_geom) return jobs::MotionStatus::SAFETY_REJECTED;
            for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); if (std::fabs(pqd[u]) > kAccM * sc.qdd_max[u] * dt_s) ok = false; ratio = std::max(ratio, std::sqrt(std::fabs(pqd[u]) / (0.90 * sc.qdd_max[u] * dt_s))); }
            if (ok) { rst.q_steps = std::move(rq); rst.qd_steps = std::move(rqd); tau_hist = std::move(rtau); built = true; break; }
            const double d = std::max(1.25, 1.10 * ratio); v_rate = std::max(1.0e-4, v_rate / d); a_rate = std::max(1.0e-4, a_rate / (d * d));
        }
    }
    if (!built) return jobs::MotionStatus::PLAN_FAILED;
    rst.q_steps.push_back(rst.q_steps.back()); rst.qd_steps.push_back({}); tau_hist.push_back(static_cast<double>(rem)); rst.valid = true;
    auto map_step = [&](std::size_t orig) -> std::size_t { if (orig <= overlap_step) return 0u; const auto it = std::lower_bound(tau_hist.begin(), tau_hist.end(), static_cast<double>(orig - overlap_step) - 1.0e-9); return (it == tau_hist.end()) ? (rst.q_steps.size() - 1u) : static_cast<std::size_t>(it - tau_hist.begin()); };
    for (const auto& w : source_windows) if (w.end_step > overlap_step + 2u) { const std::size_t s0 = map_step(std::max(w.start_step, overlap_step)), s1 = map_step(w.end_step); if (s0 < s1 && s1 < rst.q_steps.size()) out.shifted_windows.push_back({w.seam_id, w.original_index, s0, s1, w.reversed}); }
    if (optional_zones != nullptr) { out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, rst.q_steps, &rst.start_q); if (out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED; }
    double max_spd = 0.0; if (!VerifyFullRtShieldN(pkg, rst, t1_req, max_spd)) return jobs::MotionStatus::SAFETY_REJECTED;
    out = {std::move(rst), std::move(out.shifted_windows), overlap_step, ov_mm, max_spd, out.zone_report}; return jobs::MotionStatus::OK;
}
}  // namespace robotcontroller::planning
