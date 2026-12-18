#include "robotcontroller/planning/MultiSeamWeldPlanner.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <robotcore/kinematics/WeldTorchOrientation.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
namespace robotcontroller::planning { namespace {
constexpr double kPi = 3.14159265358979323846, kIsoT1MaxTcpMmS = 250.0;
constexpr std::size_t kMaxMultiSeams = 12u, kMaxTotalSteps = 200000u;
using robotcore::kinematics::FkTransform;
constexpr FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const std::array<double, 3>& a, double cap = 1.0e5) noexcept { return Fin(a[0]) && Fin(a[1]) && Fin(a[2]) && std::hypot(a[0], std::hypot(a[1], a[2])) <= cap; }
double Dist3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return std::hypot(a[0] - b[0], std::hypot(a[1] - b[1], a[2] - b[2])); }
double Dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
bool UnitNrm3(const std::array<double, 3>& v, std::array<double, 3>& out) noexcept {
    if (!Fin3(v, 10.0)) return false;
    const double n = std::hypot(v[0], std::hypot(v[1], v[2]));
    return std::fabs(n - 1.0) <= 1.0e-2 && (out = {v[0] / n, v[1] / n, v[2] / n}, true);
}
std::array<double, 3> UnitOr(const std::array<double, 3>& v, const std::array<double, 3>& fb) noexcept {
    const double n = std::hypot(v[0], std::hypot(v[1], v[2])); return (n > 1.0e-6) ? std::array<double, 3>{v[0] / n, v[1] / n, v[2] / n} : fb;
}
bool CheckToolAndEffPos(const robotcore::safety::SafetyConfig& sc, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_in,
                        robotcore::kinematics::PositionerConfigPod& ep) noexcept {
    if (tool.frame_id != "base" || !IsSafeCatalogId(tool.tcp_id) || !MatchesCertifiedSafetyTcp(tool.tcp_xyz_mm, tool.tcp_rpy_rad, sc)) return false;
    ep = pos_in; ep.e1.q_min_rad = std::max(ep.e1.q_min_rad, sc.q_min[6]); ep.e1.q_max_rad = std::min(ep.e1.q_max_rad, sc.q_max[6]);
    ep.e2.q_min_rad = std::max(ep.e2.q_min_rad, sc.q_min[7]); ep.e2.q_max_rad = std::min(ep.e2.q_max_rad, sc.q_max[7]);
    robotcore::kinematics::PositionerFkResultPod pfk{};
    return Fin(ep.e1.q_min_rad) && Fin(ep.e1.q_max_rad) && ep.e1.q_min_rad < ep.e1.q_max_rad && Fin(ep.e2.q_min_rad) && Fin(ep.e2.q_max_rad) && ep.e2.q_min_rad < ep.e2.q_max_rad &&
           robotcore::kinematics::ComputePositionerFk(ep, 0.5 * (ep.e1.q_min_rad + ep.e1.q_max_rad), 0.5 * (ep.e2.q_min_rad + ep.e2.q_max_rad), pfk, true) == robotcore::kinematics::PositionerStatus::OK;
}
bool CheckQ11(const robotcore::safety::SafetyConfig& sc, const robotcore::kinematics::PositionerConfigPod& ep, const std::array<double, 11>& q) noexcept {
    for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); if (!Fin(q[u]) || (j >= 8 && q[u] != 0.0) || (j < 8 && (q[u] < sc.q_min[u] || q[u] > sc.q_max[u]))) return false; }
    return q[6] >= ep.e1.q_min_rad && q[6] <= ep.e1.q_max_rad && q[7] >= ep.e2.q_min_rad && q[7] <= ep.e2.q_max_rad;
}
bool ValidateSpecs(const std::vector<MultiSeamSpec>& seams, const MultiSeamPlannerConfig& cfg) noexcept {
    if (seams.size() < 2u || seams.size() > kMaxMultiSeams || !Fin(cfg.bridge_clearance_mm) || cfg.bridge_clearance_mm < 15.0 || cfg.bridge_clearance_mm > 400.0 ||
        !Fin(cfg.standoff_mm) || cfg.standoff_mm < 5.0 || cfg.standoff_mm > 150.0 || !Fin(cfg.tilt_weight_mm_per_rad) || cfg.tilt_weight_mm_per_rad < 0.0 ||
        cfg.tilt_weight_mm_per_rad > 1000.0 || cfg.min_bridge_steps < 20u || cfg.min_bridge_steps > 5000u || static_cast<uint8_t>(cfg.sequence_mode) > 1u) return false;
    for (std::size_t i = 0; i < seams.size(); ++i) {
        const auto& s = seams[i]; std::array<double, 3> un{};
        if (!IsSafeCatalogId(s.seam_id) || s.points_wp_mm.size() < 2u || s.points_wp_mm.size() > 128u || !UnitNrm3(s.surface_normal_wp, un)) return false;
        for (std::size_t j = 0; j < i; ++j) if (seams[j].seam_id == s.seam_id) return false;
        double len = 0.0;
        for (std::size_t p = 0; p < s.points_wp_mm.size(); ++p) { if (!Fin3(s.points_wp_mm[p])) return false; if (p > 0u) len += Dist3(s.points_wp_mm[p], s.points_wp_mm[p - 1u]); }
        if (len < 2.0) return false;
    }
    return true;
}
bool VerifyFullRtShield8(const robotcore::config::RobotPackage& pkg, const MultiAxisStepTrajectory& tr, bool is_t1_mode, double& out_max_tcp_mm_s) noexcept {
    auto sc = pkg.safety; sc.strictness = robotcore::safety::Strictness::HARD_REJECT;
    if (is_t1_mode && sc.check_process) sc.travel_speed_max_mm_s = std::min(sc.travel_speed_max_mm_s, kIsoT1MaxTcpMmS);
    if (tr.q_steps.empty() || tr.q_steps.size() != tr.qd_steps.size() || tr.q_steps.size() > kMaxTotalSteps) return false;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; robotcore::rt::RtCycle cyc(sc);
    std::array<double, 11> fb_q = tr.start_q, fb_qd{}; FkTransform prev_fk{};
    if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {fb_q[0], fb_q[1], fb_q[2], fb_q[3], fb_q[4], fb_q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, prev_fk)) return false;
    uint64_t now_ns = 1000000ULL; double max_spd = 0.0;
    for (std::size_t k = 0; k < tr.q_steps.size(); ++k) {
        now_ns += sc.cycle_ns; RtCommandV1 cmd{}; RtFeedbackV1 fb{};
        cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
        cmd.seq = fb.seq = static_cast<uint32_t>(k + 1u); cmd.ts_ns = fb.ts_ns = now_ns;
        cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (std::size_t j = 0; j < 11u; ++j) { cmd.q[j] = tr.q_steps[k][j]; cmd.qd[j] = tr.qd_steps[k][j]; fb.q[j] = fb_q[j]; fb.qd[j] = fb_qd[j]; }
        if (const auto prep = cyc.Prepare(cmd, fb, now_ns); !prep.publish || prep.safety.verdict != RT_VERDICT_ACCEPT) return false;
        FkTransform fk{};
        if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {cmd.q[0], cmd.q[1], cmd.q[2], cmd.q[3], cmd.q[4], cmd.q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return false;
        const double v_mm_s = Dist3({fk[3], fk[7], fk[11]}, {prev_fk[3], prev_fk[7], prev_fk[11]}) / dt_s;
        if (!Fin(v_mm_s) || (is_t1_mode && v_mm_s > kIsoT1MaxTcpMmS + 1.0e-5)) return false;
        max_spd = std::max(max_spd, v_mm_s); prev_fk = fk; fb_q = tr.q_steps[k]; fb_qd = tr.qd_steps[k];
    }
    out_max_tcp_mm_s = max_spd; return true;
}
bool AppendPtpBridge8(const robotcore::config::RobotPackage& pkg, const std::array<double, 11>& q_from, const std::array<double, 11>& q_to,
                      bool is_t1_mode, std::size_t min_total_steps, MultiAxisStepTrajectory& io_traj) {
    if (min_total_steps > kMaxTotalSteps) return false;
    const auto& sc = pkg.safety; double max_diff = 0.0;
    for (std::size_t j = 0; j < 8u; ++j) max_diff = std::max(max_diff, std::fabs(q_to[j] - q_from[j]));
    if (max_diff > 1.0e-7) {
        robotcore::trajectory::JointMotionCapN cap{}; const double scale = is_t1_mode ? 0.14 : 0.72;
        for (std::size_t j = 0; j < 8u; ++j) { cap.qd_max_rad_s[j] = scale * sc.qd_max[j]; cap.qdd_max_rad_s2[j] = scale * sc.qdd_max[j]; }
        robotcore::trajectory::JointMotionLimitsN lim{}; robotcore::trajectory::JointPtpNPlan pl{};
        if (robotcore::trajectory::BuildJointMotionLimitsN(sc, pkg.motion.all_max_jerk_rad_s3, lim, &cap) != robotcore::trajectory::LimitsStatus::OK ||
            robotcore::trajectory::PlanJointPtpN(lim, {q_from, q_to, 0.90, 8, {}}, pl) != robotcore::trajectory::PtpNPlanStatus::OK ||
            io_traj.q_steps.size() + pl.num_steps + 2u > kMaxTotalSteps) return false;
        const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; std::array<double, 11> prev_q = q_from;
        for (uint64_t s = 1; s <= pl.num_steps; ++s) {
            robotcore::trajectory::JointPtpNSample smp{};
            if (robotcore::trajectory::SampleJointPtpNStep(pl, s, smp) != robotcore::trajectory::SampleStatus::OK) return false;
            std::array<double, 11> qd{}; for (std::size_t j = 0; j < 8u; ++j) qd[j] = (smp.q[j] - prev_q[j]) / dt_s;
            io_traj.q_steps.push_back(smp.q); io_traj.qd_steps.push_back(qd); prev_q = smp.q;
        }
    }
    do { io_traj.q_steps.push_back(q_to); io_traj.qd_steps.push_back({}); } while (io_traj.q_steps.size() < min_total_steps);
    return io_traj.q_steps.size() <= kMaxTotalSteps;
}
}  // namespace

jobs::MotionStatus SequenceMultiSeams(const std::vector<MultiSeamSpec>& seams, const std::array<double, 3>& initial_tcp_wp_mm,
                                      const MultiSeamPlannerConfig& cfg, std::vector<std::size_t>& out_order,
                                      std::vector<bool>& out_reversed, double& out_air_travel_mm) {
    if (!ValidateSpecs(seams, cfg) || !Fin3(initial_tcp_wp_mm)) return jobs::MotionStatus::INVALID_ARGUMENT;
    const std::size_t m = seams.size();
    auto start_pt = [&](std::size_t idx, int dir) { return (dir == 0) ? seams[idx].points_wp_mm.front() : seams[idx].points_wp_mm.back(); };
    auto end_pt = [&](std::size_t idx, int dir) { return (dir == 0) ? seams[idx].points_wp_mm.back() : seams[idx].points_wp_mm.front(); };
    auto trans_cost = [&](const std::array<double, 3>& from_p, const std::array<double, 3>* from_n, std::size_t to_i, int to_d) {
        double c = Dist3(from_p, start_pt(to_i, to_d));
        if (from_n != nullptr) { std::array<double, 3> u1{}, u2{}; (void)UnitNrm3(*from_n, u1); (void)UnitNrm3(seams[to_i].surface_normal_wp, u2); c += cfg.tilt_weight_mm_per_rad * std::acos(std::clamp(Dot3(u1, u2), -1.0, 1.0)); }
        return c;
    };
    out_order.clear(); out_reversed.clear();
    if (cfg.sequence_mode == MultiSeamSequenceMode::SYMMETRIC_ALTERNATING) {
        std::vector<std::array<double, 3>> ctrs(m); std::array<double, 3> gc{};
        for (std::size_t i = 0; i < m; ++i) {
            for (const auto& p : seams[i].points_wp_mm) for (std::size_t d = 0; d < 3u; ++d) ctrs[i][d] += p[d] / static_cast<double>(seams[i].points_wp_mm.size());
            for (std::size_t d = 0; d < 3u; ++d) gc[d] += ctrs[i][d] / static_cast<double>(m);
        }
        std::vector<uint8_t> used(m, 0u); std::array<double, 3> cur_p = initial_tcp_wp_mm; const std::array<double, 3>* cur_n = nullptr; double air = 0.0;
        for (std::size_t step = 0; step < m; ++step) {
            std::size_t best_i = 0; int best_d = 0; double best_sc = -std::numeric_limits<double>::infinity();
            for (std::size_t i = 0; i < m; ++i) {
                if (used[i] != 0u) continue;
                const double sym = (step == 0u) ? -Dist3(initial_tcp_wp_mm, ctrs[i]) : (-Dot3({ctrs[i][0] - gc[0], ctrs[i][1] - gc[1], ctrs[i][2] - gc[2]}, {ctrs[out_order.back()][0] - gc[0], ctrs[out_order.back()][1] - gc[1], ctrs[out_order.back()][2] - gc[2]}) + 0.25 * Dist3(ctrs[i], ctrs[out_order.back()]));
                for (int d = 0; d < (seams[i].reversible ? 2 : 1); ++d) if (const double sc = sym - 1.0e-3 * trans_cost(cur_p, cur_n, i, d); sc > best_sc) { best_sc = sc; best_i = i; best_d = d; }
            }
            used[best_i] = 1u; air += Dist3(cur_p, start_pt(best_i, best_d)); cur_p = end_pt(best_i, best_d); cur_n = &seams[best_i].surface_normal_wp;
            out_order.push_back(best_i); out_reversed.push_back(best_d == 1);
        }
        out_air_travel_mm = air; return jobs::MotionStatus::OK;
    }
    const std::size_t num_masks = (std::size_t{1} << m), states = 2u * m;
    const double inf = std::numeric_limits<double>::infinity();
    std::vector<double> dp(num_masks * states, inf); std::vector<int16_t> par(num_masks * states, -1);
    for (std::size_t i = 0; i < m; ++i) for (int d = 0; d < (seams[i].reversible ? 2 : 1); ++d) dp[(std::size_t{1} << i) * states + 2u * i + static_cast<std::size_t>(d)] = trans_cost(initial_tcp_wp_mm, nullptr, i, d);
    for (std::size_t mask = 1; mask < num_masks; ++mask) {
        for (std::size_t i = 0; i < m; ++i) {
            if (((mask >> i) & 1u) == 0u) continue;
            for (int di = 0; di < 2; ++di) {
                const std::size_t u_st = 2u * i + static_cast<std::size_t>(di); const double cur = dp[mask * states + u_st]; if (!Fin(cur)) continue;
                const auto ep = end_pt(i, di);
                for (std::size_t j = 0; j < m; ++j) {
                    if (((mask >> j) & 1u) != 0u) continue;
                    const std::size_t nmask = mask | (std::size_t{1} << j);
                    for (int dj = 0; dj < (seams[j].reversible ? 2 : 1); ++dj) {
                        const std::size_t v_st = 2u * j + static_cast<std::size_t>(dj);
                        if (const double cand = cur + trans_cost(ep, &seams[i].surface_normal_wp, j, dj); cand < dp[nmask * states + v_st]) { dp[nmask * states + v_st] = cand; par[nmask * states + v_st] = static_cast<int16_t>(u_st); }
                    }
                }
            }
        }
    }
    const std::size_t full = num_masks - 1u; double best_c = inf; int best_st = -1;
    for (std::size_t st = 0; st < states; ++st) if (dp[full * states + st] < best_c) { best_c = dp[full * states + st]; best_st = static_cast<int>(st); }
    if (best_st < 0 || !Fin(best_c)) return jobs::MotionStatus::PLAN_FAILED;
    out_order.resize(m); out_reversed.resize(m); std::size_t cur_mask = full; int cur_st = best_st;
    for (std::size_t pos = m; pos > 0u; --pos) {
        const std::size_t idx = static_cast<std::size_t>(cur_st / 2); out_order[pos - 1u] = idx; out_reversed[pos - 1u] = (cur_st % 2) == 1;
        const int16_t prev_st = par[cur_mask * states + static_cast<std::size_t>(cur_st)]; cur_mask &= ~(std::size_t{1} << idx); cur_st = prev_st;
    }
    double air_mm = Dist3(initial_tcp_wp_mm, start_pt(out_order[0], out_reversed[0] ? 1 : 0));
    for (std::size_t k = 1; k < m; ++k) air_mm += Dist3(end_pt(out_order[k - 1u], out_reversed[k - 1u] ? 1 : 0), start_pt(out_order[k], out_reversed[k] ? 1 : 0));
    out_air_travel_mm = air_mm; return jobs::MotionStatus::OK;
}

jobs::MotionStatus PlanMultiSeamWeldJob(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_cfg,
    const std::vector<MultiSeamSpec>& seams, const welding::WeaveConfig& weave, const std::array<double, 11>& start_q11, double travel_speed_mm_s,
    bool is_t1_mode, const MultiSeamPlannerConfig& cfg, MultiSeamPlanOutput& out, const ValidatedSceneView* optional_scene, uint64_t now_ns,
    const CollisionCheckConfig& col_cfg, const robotcore::safety::WorkspaceZoneSetPod* optional_zones) {
    out = MultiSeamPlanOutput{}; const auto& sc = pkg.safety; robotcore::kinematics::PositionerConfigPod chk{}, eff_pos{};
    if (!BuildPositionerConfigFromPackage(pkg, chk) || pkg.kinematics.num_joints != 6 || sc.num_joints != 8) return jobs::MotionStatus::INVALID_CONFIG;
    if (!ValidateSpecs(seams, cfg) || !Fin(travel_speed_mm_s) || travel_speed_mm_s <= 0.0 || !CheckToolAndEffPos(sc, tool, pos_cfg, eff_pos) || !CheckQ11(sc, eff_pos, start_q11)) return jobs::MotionStatus::INVALID_ARGUMENT;
    FkTransform arm0{}, wp0{};
    if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {start_q11[0], start_q11[1], start_q11[2], start_q11[3], start_q11[4], start_q11[5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, arm0) ||
        robotcore::kinematics::TransformRobotBasePoseToWorkpiece(eff_pos, kId4, arm0, start_q11[6], start_q11[7], wp0) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::IK_FAILED;
    std::vector<std::size_t> order; std::vector<bool> rev_flags; double air_mm = 0.0;
    if (const auto ss = SequenceMultiSeams(seams, {wp0[3], wp0[7], wp0[11]}, cfg, order, rev_flags, air_mm); ss != jobs::MotionStatus::OK) return ss;
    MultiAxisStepTrajectory stitched{{}, {}, start_q11, sc.cycle_ns, 8, is_t1_mode, false};
    std::vector<SeamStepWindow> windows; std::vector<std::pair<std::size_t, std::size_t>> prox_wins;
    std::array<double, 11> cur_q = start_q11; double max_grav = 0.0, max_spd = 0.0;
    auto solve_wp_q = [&](const std::array<double, 3>& pt, const std::array<double, 3>& tg_in, const std::array<double, 3>& nrm, double e1, double e2, const std::array<double, 11>& sq, std::array<double, 11>& oq) {
        const auto tg = UnitOr(tg_in, (std::fabs(nrm[0]) < 0.9) ? std::array<double, 3>{1, 0, 0} : std::array<double, 3>{0, 1, 0});
        robotcore::kinematics::SeamFramePod sf{}; robotcore::kinematics::WeldTorchPosePod tp{}; FkTransform trb{}; robotcore::kinematics::WeldingPieperIkResult wik{};
        if (robotcore::kinematics::BuildSeamFrame(pt, pt, {pt[0] + 20.0 * tg[0], pt[1] + 20.0 * tg[1], pt[2] + 20.0 * tg[2]}, nrm, sf) != robotcore::kinematics::TorchOrientStatus::OK ||
            robotcore::kinematics::ApplySeamFrameTorchAngles(sf, {0, 0, 0, 0}, tp) != robotcore::kinematics::TorchOrientStatus::OK ||
            robotcore::kinematics::TransformWorkpiecePoseToRobotBase(eff_pos, kId4, tp.pose_matrix, e1, e2, trb) != robotcore::kinematics::PositionerStatus::OK ||
            robotcore::kinematics::SolveWeldingRobotIk6(pkg.kinematics, trb, tool.tcp_xyz_mm, tool.tcp_rpy_rad, {sq[0], sq[1], sq[2], sq[3], sq[4], sq[5]}, wik) != robotcore::kinematics::PieperIkStatus::OK || !wik.valid) return false;
        oq = {wik.solution.q[0], wik.solution.q[1], wik.solution.q[2], wik.solution.q[3], wik.solution.q[4], wik.solution.q[5], e1, e2, 0, 0, 0}; return CheckQ11(sc, eff_pos, oq);
    };
    auto append_verified = [&](const std::array<double, 11>& q_goal, std::size_t min_steps) -> jobs::MotionStatus {
        MultiAxisStepTrajectory br{{}, {}, cur_q, sc.cycle_ns, 8, is_t1_mode, true}; double bs = 0.0;
        if (!AppendPtpBridge8(pkg, cur_q, q_goal, is_t1_mode, min_steps, br)) return jobs::MotionStatus::PLAN_FAILED;
        if (!VerifyFullRtShield8(pkg, br, is_t1_mode, bs)) return jobs::MotionStatus::SAFETY_REJECTED;
        if (stitched.q_steps.size() + br.q_steps.size() > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;
        stitched.q_steps.insert(stitched.q_steps.end(), br.q_steps.begin(), br.q_steps.end()); stitched.qd_steps.insert(stitched.qd_steps.end(), br.qd_steps.begin(), br.qd_steps.end());
        max_spd = std::max(max_spd, bs); cur_q = stitched.q_steps.back(); return jobs::MotionStatus::OK;
    };
    robotcore::kinematics::PositionerIkConfigPod pik_cfg{}; pik_cfg.e1_max_vel_rad_s = sc.qd_max[6]; pik_cfg.e2_max_vel_rad_s = sc.qd_max[7];
    for (std::size_t k = 0; k < order.size(); ++k) {
        const auto& spec = seams[order[k]]; std::vector<std::array<double, 3>> pts = spec.points_wp_mm; if (rev_flags[k]) std::reverse(pts.begin(), pts.end());
        std::array<double, 3> n_k{}; (void)UnitNrm3(spec.surface_normal_wp, n_k); robotcore::kinematics::PositionerIkSolutionPod pik{};
        if (robotcore::kinematics::SolvePositionerGravityBest(eff_pos, n_k, cur_q[6], cur_q[7], pik_cfg, pik) != robotcore::kinematics::PositionerStatus::OK || !pik.within_limits) return jobs::MotionStatus::IK_FAILED;
        if (k > 0u) {
            const auto& ps = seams[order[k - 1u]]; const auto pe = rev_flags[k - 1u] ? ps.points_wp_mm.front() : ps.points_wp_mm.back();
            std::array<double, 3> n_p{}; (void)UnitNrm3(ps.surface_normal_wp, n_p); const auto nav = UnitOr({0.5 * (n_p[0] + n_k[0]), 0.5 * (n_p[1] + n_k[1]), 0.5 * (n_p[2] + n_k[2])}, n_k);
            const std::array<double, 3> via{0.5 * (pe[0] + pts.front()[0]) + cfg.bridge_clearance_mm * nav[0], 0.5 * (pe[1] + pts.front()[1]) + cfg.bridge_clearance_mm * nav[1], 0.5 * (pe[2] + pts.front()[2]) + cfg.bridge_clearance_mm * nav[2]};
            std::array<double, 11> q_via = cur_q;
            if (!solve_wp_q(via, {pts[1][0] - pts[0][0], pts[1][1] - pts[0][1], pts[1][2] - pts[0][2]}, n_k, pik.e1_rad, pik.e2_rad, cur_q, q_via)) return jobs::MotionStatus::IK_FAILED;
            if (const auto bs = append_verified(q_via, cfg.min_bridge_steps); bs != jobs::MotionStatus::OK) return bs;
        }
        RtcpWeldPlanOutput sp{}; DpRtcpOptimizerConfig dpc{}; dpc.standoff_mm = cfg.standoff_mm; DpRtcpPlanDiagnostics dp_diag{};
        if (cfg.use_dp_per_seam) {
            if (const auto ms = OptimizeRtcpWeldPathDp(pkg, tool, eff_pos, pts, n_k, weave, cur_q, travel_speed_mm_s, is_t1_mode, sp, dpc, &dp_diag, nullptr, 0ULL, col_cfg); ms != jobs::MotionStatus::OK) return ms;
            const std::size_t off = stitched.q_steps.size(); if (off + sp.trajectory.q_steps.size() > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;
            stitched.q_steps.insert(stitched.q_steps.end(), sp.trajectory.q_steps.begin(), sp.trajectory.q_steps.end()); stitched.qd_steps.insert(stitched.qd_steps.end(), sp.trajectory.qd_steps.begin(), sp.trajectory.qd_steps.end());
            windows.push_back({spec.seam_id, order[k], off + sp.seam_start_step, off + sp.seam_end_step, rev_flags[k]}); prox_wins.emplace_back(off + dp_diag.plunge_start_step, off + dp_diag.retract_end_step);
            max_grav = std::max(max_grav, sp.max_gravity_residual_deg); max_spd = std::max(max_spd, sp.max_tcp_speed_mm_s); cur_q = stitched.q_steps.back();
        } else {
            std::array<double, 11> q_pre = cur_q, q_post = cur_q; const auto& p0 = pts.front(); const auto& p1 = pts[1]; const auto& pe = pts.back(); const auto& pm = pts[pts.size() - 2u];
            if (!solve_wp_q({p0[0] + cfg.standoff_mm * n_k[0], p0[1] + cfg.standoff_mm * n_k[1], p0[2] + cfg.standoff_mm * n_k[2]}, {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]}, n_k, pik.e1_rad, pik.e2_rad, cur_q, q_pre)) return jobs::MotionStatus::IK_FAILED;
            if (const auto as = append_verified(q_pre, 1u); as != jobs::MotionStatus::OK) return as;
            const std::size_t off = stitched.q_steps.size();
            if (const auto ms = PlanRtcpContinuousWeld(pkg, tool, eff_pos, pts, n_k, weave, cur_q, travel_speed_mm_s, is_t1_mode, sp, nullptr, 0ULL, col_cfg); ms != jobs::MotionStatus::OK) return ms;
            if (off + sp.trajectory.q_steps.size() > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;
            stitched.q_steps.insert(stitched.q_steps.end(), sp.trajectory.q_steps.begin(), sp.trajectory.q_steps.end()); stitched.qd_steps.insert(stitched.qd_steps.end(), sp.trajectory.qd_steps.begin(), sp.trajectory.qd_steps.end());
            windows.push_back({spec.seam_id, order[k], off + sp.seam_start_step, off + sp.seam_end_step, rev_flags[k]});
            max_grav = std::max(max_grav, sp.max_gravity_residual_deg); max_spd = std::max(max_spd, sp.max_tcp_speed_mm_s); cur_q = stitched.q_steps.back();
            if (!solve_wp_q({pe[0] + cfg.standoff_mm * n_k[0], pe[1] + cfg.standoff_mm * n_k[1], pe[2] + cfg.standoff_mm * n_k[2]}, {pe[0] - pm[0], pe[1] - pm[1], pe[2] - pm[2]}, n_k, cur_q[6], cur_q[7], cur_q, q_post)) return jobs::MotionStatus::IK_FAILED;
            if (const auto rs = append_verified(q_post, 1u); rs != jobs::MotionStatus::OK) return rs;
            prox_wins.emplace_back(off, stitched.q_steps.size() - 1u);
        }
    }
    stitched.valid = true;
    if (optional_zones != nullptr) {
        out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, stitched.q_steps, &stitched.start_q);
        if (out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED;
    }
    if (optional_scene != nullptr) {
        robotcore::kinematics::PositionerFkResultPod fk_home{};
        if (pkg.external_axes.size() != 2u || robotcore::kinematics::ComputePositionerFk(eff_pos, pkg.external_axes[0].home_rad, pkg.external_axes[1].home_rad, fk_home, true) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::INVALID_CONFIG;
        const FkTransform inv_fp0{fk_home.world_to_faceplate[0], fk_home.world_to_faceplate[4], fk_home.world_to_faceplate[8], -(fk_home.world_to_faceplate[0] * fk_home.world_to_faceplate[3] + fk_home.world_to_faceplate[4] * fk_home.world_to_faceplate[7] + fk_home.world_to_faceplate[8] * fk_home.world_to_faceplate[11]),
                                  fk_home.world_to_faceplate[1], fk_home.world_to_faceplate[5], fk_home.world_to_faceplate[9], -(fk_home.world_to_faceplate[1] * fk_home.world_to_faceplate[3] + fk_home.world_to_faceplate[5] * fk_home.world_to_faceplate[7] + fk_home.world_to_faceplate[9] * fk_home.world_to_faceplate[11]),
                                  fk_home.world_to_faceplate[2], fk_home.world_to_faceplate[6], fk_home.world_to_faceplate[10], -(fk_home.world_to_faceplate[2] * fk_home.world_to_faceplate[3] + fk_home.world_to_faceplate[6] * fk_home.world_to_faceplate[7] + fk_home.world_to_faceplate[10] * fk_home.world_to_faceplate[11]), 0, 0, 0, 1};
        auto eval_air_pose = [&](const std::array<double, 11>& q11, std::size_t idx) -> CollisionReport {
            robotcore::kinematics::PositionerFkResultPod fks{};
            if (robotcore::kinematics::ComputePositionerFk(eff_pos, q11[6], q11[7], fks, true) != robotcore::kinematics::PositionerStatus::OK) return {CollisionVerdict::INVALID_INPUT, "positioner", idx, -1, 0.0};
            FkTransform dt{};
            for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) dt[static_cast<std::size_t>(4 * r + c)] = fks.world_to_faceplate[static_cast<std::size_t>(4 * r)] * inv_fp0[static_cast<std::size_t>(c)] + fks.world_to_faceplate[static_cast<std::size_t>(4 * r + 1)] * inv_fp0[static_cast<std::size_t>(4 + c)] + fks.world_to_faceplate[static_cast<std::size_t>(4 * r + 2)] * inv_fp0[static_cast<std::size_t>(8 + c)] + fks.world_to_faceplate[static_cast<std::size_t>(4 * r + 3)] * inv_fp0[static_cast<std::size_t>(12 + c)];
            ValidatedSceneView dyn = *optional_scene;
            for (auto& obb : dyn.obstacles_base) {
                if (obb.kind != "workpiece" && obb.obstacle_id.rfind("pos_", 0) != 0 && obb.obstacle_id.rfind("faceplate", 0) != 0) continue;
                const auto c0 = obb.center_base_mm;
                obb.center_base_mm = {dt[0] * c0[0] + dt[1] * c0[1] + dt[2] * c0[2] + dt[3], dt[4] * c0[0] + dt[5] * c0[1] + dt[6] * c0[2] + dt[7], dt[8] * c0[0] + dt[9] * c0[1] + dt[10] * c0[2] + dt[11]};
                std::array<double, 9> nr{};
                for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) nr[static_cast<std::size_t>(3 * r + c)] = dt[static_cast<std::size_t>(4 * r)] * obb.rot_base_from_local[static_cast<std::size_t>(c)] + dt[static_cast<std::size_t>(4 * r + 1)] * obb.rot_base_from_local[static_cast<std::size_t>(3 + c)] + dt[static_cast<std::size_t>(4 * r + 2)] * obb.rot_base_from_local[static_cast<std::size_t>(6 + c)];
                obb.rot_base_from_local = nr;
            }
            auto r = CheckPoseCollisionFree(pkg, tool, {q11[0], q11[1], q11[2], q11[3], q11[4], q11[5]}, dyn, now_ns, col_cfg, false); r.segment_index = idx; return r;
        };
        auto check_slice = [&](std::size_t s0, std::size_t s1, bool prox_win, CollisionReport& rep) {
            if (s0 >= s1) return true;
            if (prox_win) {
                MultiAxisStepTrajectory sub{{stitched.q_steps.begin() + static_cast<std::ptrdiff_t>(s0), stitched.q_steps.begin() + static_cast<std::ptrdiff_t>(s1)},
                                            {stitched.qd_steps.begin() + static_cast<std::ptrdiff_t>(s0), stitched.qd_steps.begin() + static_cast<std::ptrdiff_t>(s1)},
                                            (s0 == 0u) ? stitched.start_q : stitched.q_steps[s0 - 1u], stitched.cycle_ns, 8, is_t1_mode, true};
                rep = CheckRtcpTrajectoryCollisionFree(pkg, tool, eff_pos, sub, 0u, sub.q_steps.size() - 1u, *optional_scene, now_ns, col_cfg);
                return rep.verdict == CollisionVerdict::CLEAR;
            }
            const std::size_t n_sub = s1 - s0, stride = std::min<std::size_t>(16u, std::max<std::size_t>(1u, n_sub / std::max<std::size_t>(2u, col_cfg.substeps_per_segment)));
            double mc = std::numeric_limits<double>::infinity();
            if (s0 == 0u) { rep = eval_air_pose(stitched.start_q, 0u); if (rep.verdict != CollisionVerdict::CLEAR) return false; mc = rep.min_clearance_mm; }
            for (std::size_t k = s0; k < s1; k += stride) { rep = eval_air_pose(stitched.q_steps[k], k); if (rep.verdict != CollisionVerdict::CLEAR) return false; mc = std::min(mc, rep.min_clearance_mm); }
            rep = eval_air_pose(stitched.q_steps[s1 - 1u], s1 - 1u); if (rep.verdict != CollisionVerdict::CLEAR) return false;
            rep.min_clearance_mm = std::min(mc, rep.min_clearance_mm); return true;
        };
        std::size_t cur = 0u; CollisionReport crep{CollisionVerdict::CLEAR, "", 0, -1, std::numeric_limits<double>::infinity()};
        for (const auto& pw : prox_wins) {
            CollisionReport ra{}, rs{};
            if (!check_slice(cur, pw.first, false, ra)) { out.collision = ra; return jobs::MotionStatus::SAFETY_REJECTED; }
            if (pw.first > cur) crep.min_clearance_mm = std::min(crep.min_clearance_mm, ra.min_clearance_mm);
            if (!check_slice(pw.first, pw.second + 1u, true, rs)) { out.collision = rs; return jobs::MotionStatus::SAFETY_REJECTED; }
            crep.min_clearance_mm = std::min(crep.min_clearance_mm, rs.min_clearance_mm); cur = pw.second + 1u;
        }
        CollisionReport rt{};
        if (!check_slice(cur, stitched.q_steps.size(), false, rt)) { out.collision = rt; return jobs::MotionStatus::SAFETY_REJECTED; }
        if (stitched.q_steps.size() > cur) crep.min_clearance_mm = std::min(crep.min_clearance_mm, rt.min_clearance_mm);
        if (!Fin(crep.min_clearance_mm)) crep.min_clearance_mm = 0.0;
        out.collision = crep;
    }
    MultiAxisStepExecutor exec_chk{};
    if (const auto es = exec_chk.Init(pkg, stitched, start_q11, is_t1_mode, 1.0); es != jobs::MotionStatus::OK) return es;
    out.trajectory = std::move(stitched); out.seam_windows = std::move(windows); out.ordered_indices = std::move(order);
    out.reversed_flags = std::move(rev_flags); out.total_air_travel_mm = air_mm; out.max_gravity_residual_deg = max_grav; out.max_tcp_speed_mm_s = max_spd;
    return jobs::MotionStatus::OK;
}

jobs::MotionStatus PlanQpCoordinatedRtcpJogStep(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_cfg,
    const std::array<double, 11>& current_q11, bool is_t1_mode, const CoordinatedRtcpJogRequest& req, CoordinatedRtcpJogOutput& out,
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones) {
    out = CoordinatedRtcpJogOutput{}; const auto& sc = pkg.safety; robotcore::kinematics::PositionerConfigPod chk{}, eff_pos{};
    if (!BuildPositionerConfigFromPackage(pkg, chk) || pkg.kinematics.num_joints != 6 || sc.num_joints != 8) return jobs::MotionStatus::INVALID_CONFIG;
    if (!CheckToolAndEffPos(sc, tool, pos_cfg, eff_pos) || static_cast<uint8_t>(req.mode) > 1u || !Fin(req.duration_s) || req.duration_s < 0.02 ||
        req.duration_s > 2.0 || !Fin(req.speed_scale) || req.speed_scale <= 0.0 || req.speed_scale > 1.0 || !Fin(req.delta_e1_rad) || !Fin(req.delta_e2_rad) ||
        !Fin3(req.seam_normal_wp, 10.0) || !CheckQ11(sc, eff_pos, current_q11)) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (double v : req.twist_wp_mm_rad_s) if (!Fin(v)) return jobs::MotionStatus::INVALID_ARGUMENT;
    if (is_t1_mode && req.speed_scale > jobs::MotionSimRunner::kManualT1MaxScale + 1.0e-9) return jobs::MotionStatus::MODE_FORBIDDEN;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9, cap_sc = is_t1_mode ? std::min(req.speed_scale, jobs::MotionSimRunner::kManualT1MaxScale) : req.speed_scale;
    if (!Fin(dt_s) || dt_s <= 0.0 || req.duration_s / dt_s > static_cast<double>(kMaxTotalSteps - 300u)) return jobs::MotionStatus::INVALID_ARGUMENT;
    const std::size_t n_steps = std::max<std::size_t>(20u, static_cast<std::size_t>(std::llround(req.duration_s / dt_s)));
    const double total_s = static_cast<double>(n_steps) * dt_s, kp = std::min(200.0, 0.5 / dt_s);
    robotcore::kinematics::WorkcellQpLimits8Pod lim{};
    for (std::size_t i = 0; i < 8u; ++i) { lim.q_min_rad[i] = sc.q_min[i]; lim.q_max_rad[i] = sc.q_max[i]; lim.qd_max_rad_s[i] = 0.90 * cap_sc * sc.qd_max[i]; lim.qdd_max_rad_s2[i] = 0.85 * sc.qdd_max[i]; }
    lim.q_min_rad[6] = eff_pos.e1.q_min_rad; lim.q_max_rad[6] = eff_pos.e1.q_max_rad; lim.q_min_rad[7] = eff_pos.e2.q_min_rad; lim.q_max_rad[7] = eff_pos.e2.q_max_rad;
    FkTransform arm0{}, locked_wp{};
    if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {current_q11[0], current_q11[1], current_q11[2], current_q11[3], current_q11[4], current_q11[5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, arm0) ||
        robotcore::kinematics::TransformRobotBasePoseToWorkpiece(eff_pos, kId4, arm0, current_q11[6], current_q11[7], locked_wp) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::IK_FAILED;
    std::array<double, 8> q8{current_q11[0], current_q11[1], current_q11[2], current_q11[3], current_q11[4], current_q11[5], current_q11[6], current_q11[7]}, qd8{};
    const double e1_0 = q8[6], e2_0 = q8[7]; const bool locked_mode = (req.mode == CoordinatedRtcpJogMode::LOCKED_TCP_POSITIONER);
    robotcore::kinematics::WorkcellQpConfigPod qcfg{}; qcfg.dt_s = dt_s; std::array<double, 3> n_wp{0, 0, 1};
    if (locked_mode) {
        if ((std::fabs(req.delta_e1_rad) + std::fabs(req.delta_e2_rad)) < 1.0e-7) return jobs::MotionStatus::INVALID_ARGUMENT;
        if (1.88 * std::fabs(req.delta_e1_rad) / total_s > lim.qd_max_rad_s[6] || 1.88 * std::fabs(req.delta_e2_rad) / total_s > lim.qd_max_rad_s[7] ||
            5.80 * std::fabs(req.delta_e1_rad) / (total_s * total_s) > lim.qdd_max_rad_s2[6] || 5.80 * std::fabs(req.delta_e2_rad) / (total_s * total_s) > lim.qdd_max_rad_s2[7]) return jobs::MotionStatus::SAFETY_REJECTED;
        auto lim_chk = lim; lim_chk.enforce_acceleration = false; auto qcfg_chk = qcfg; qcfg_chk.dt_s = std::clamp(total_s / 1.875, 0.01, 1.0);
        robotcore::kinematics::LockedTcpStepResultPod lr{};
        if (robotcore::kinematics::SolvePositionerLockedTcpStep8(pkg.kinematics, tool.tcp_xyz_mm, tool.tcp_rpy_rad, eff_pos, kId4, locked_wp,
                q8, {}, req.delta_e1_rad, req.delta_e2_rad, lim_chk, qcfg_chk, lr) != robotcore::kinematics::WorkcellQpStatus::OK ||
            !lr.valid || lr.applied_fraction < 0.999 || std::fabs(lr.e1_rad - (e1_0 + req.delta_e1_rad)) > 1.0e-6 || std::fabs(lr.e2_rad - (e2_0 + req.delta_e2_rad)) > 1.0e-6) return jobs::MotionStatus::IK_FAILED;
        qcfg.slack_primary_weight = 1.0e7; qcfg.slack_gravity_weight = 1.0e7; qcfg.nullspace_limit_gain = 0.0;
    } else {
        const double lin_spd = std::hypot(req.twist_wp_mm_rad_s[0], std::hypot(req.twist_wp_mm_rad_s[1], req.twist_wp_mm_rad_s[2]));
        if (is_t1_mode && lin_spd > kIsoT1MaxTcpMmS) return jobs::MotionStatus::MODE_FORBIDDEN;
        if (lin_spd + std::hypot(req.twist_wp_mm_rad_s[3], std::hypot(req.twist_wp_mm_rad_s[4], req.twist_wp_mm_rad_s[5])) < 1.0e-7 || !UnitNrm3(req.seam_normal_wp, n_wp)) return jobs::MotionStatus::INVALID_ARGUMENT;
    }
    MultiAxisStepTrajectory tr{{}, {}, current_q11, sc.cycle_ns, 8, is_t1_mode, false};
    tr.q_steps.reserve(n_steps + 64u); tr.qd_steps.reserve(n_steps + 64u);
    FkTransform prev_wp = locked_wp; double max_wp_spd = 0.0, max_lock_pos = 0.0, max_lock_ori = 0.0;
    for (std::size_t s = 1; s <= n_steps + 256u; ++s) {
        const bool settling = (s > n_steps);
        if (settling) { bool q = true; for (std::size_t j = 0; j < 8u; ++j) if (std::fabs(qd8[j]) > 0.5 * lim.qdd_max_rad_s2[j] * dt_s) q = false; if (q) break; }
        robotcore::kinematics::RelativeJacobian6x8 j_rel{}; robotcore::kinematics::GravityJacobian2x8 j_grav{}; FkTransform wfk{};
        if (robotcore::kinematics::ComputeRelativeWorkcellJacobian8(pkg.kinematics, tool.tcp_xyz_mm, tool.tcp_rpy_rad, eff_pos, kId4, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]}, q8[6], q8[7], j_rel, &wfk) != robotcore::kinematics::WorkcellQpStatus::OK) return jobs::MotionStatus::IK_FAILED;
        std::array<double, 6> tw{}; std::array<double, 2> gr{}; auto qcfg_s = qcfg;
        if (locked_mode) {
            const double u = settling ? 1.0 : (static_cast<double>(s) / static_cast<double>(n_steps)), u3 = u * u * u, poly = 10.0 * u3 - 15.0 * u3 * u + 6.0 * u3 * u * u;
            j_grav[6] = 1.0; j_grav[15] = 1.0; gr = {((e1_0 + poly * req.delta_e1_rad) - q8[6]) / dt_s, ((e2_0 + poly * req.delta_e2_rad) - q8[7]) / dt_s};
            double re[9]{}; for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) re[3 * a + b] = locked_wp[4 * a] * wfk[4 * b] + locked_wp[4 * a + 1] * wfk[4 * b + 1] + locked_wp[4 * a + 2] * wfk[4 * b + 2];
            tw = {kp * (locked_wp[3] - wfk[3]), kp * (locked_wp[7] - wfk[7]), kp * (locked_wp[11] - wfk[11]), 0.5 * kp * (re[7] - re[5]), 0.5 * kp * (re[2] - re[6]), 0.5 * kp * (re[3] - re[1])};
        } else {
            const double bell = settling ? 0.0 : (0.5 * (1.0 - std::cos(2.0 * kPi * static_cast<double>(s) / static_cast<double>(n_steps))));
            qcfg_s.nullspace_limit_gain = 0.25 * bell; std::array<double, 2> g_err{};
            if (robotcore::kinematics::ComputeWorkcellGravityJacobian8(eff_pos, n_wp, {0, 0, -1}, q8[6], q8[7], j_grav, g_err) != robotcore::kinematics::WorkcellQpStatus::OK) return jobs::MotionStatus::IK_FAILED;
            for (std::size_t i = 0; i < 6u; ++i) tw[i] = bell * req.twist_wp_mm_rad_s[i];
            gr = {2.0 * bell * g_err[0], 2.0 * bell * g_err[1]};
        }
        robotcore::kinematics::WorkcellQpSolutionPod qsol{};
        if (robotcore::kinematics::SolveRedundantWorkcellQp8(j_rel, j_grav, tw, gr, q8, qd8, lim, qcfg_s, qsol) != robotcore::kinematics::WorkcellQpStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
        std::array<double, 11> q11{}, qd11{};
        for (std::size_t j = 0; j < 8u; ++j) { qd8[j] = (qsol.next_q_rad[j] - q8[j]) / dt_s; q8[j] = qsol.next_q_rad[j]; q11[j] = q8[j]; qd11[j] = qd8[j]; }
        FkTransform afk{}, n_wfk{};
        if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]}, tool.tcp_xyz_mm, tool.tcp_rpy_rad, afk) ||
            robotcore::kinematics::TransformRobotBasePoseToWorkpiece(eff_pos, kId4, afk, q8[6], q8[7], n_wfk) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::IK_FAILED;
        if (locked_mode) {
            max_lock_pos = std::max(max_lock_pos, Dist3({n_wfk[3], n_wfk[7], n_wfk[11]}, {locked_wp[3], locked_wp[7], locked_wp[11]}));
            double r[9]{}; for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) r[3 * a + b] = n_wfk[4 * a] * locked_wp[4 * b] + n_wfk[4 * a + 1] * locked_wp[4 * b + 1] + n_wfk[4 * a + 2] * locked_wp[4 * b + 2];
            max_lock_ori = std::max(max_lock_ori, std::atan2(0.5 * std::hypot(r[7] - r[5], std::hypot(r[2] - r[6], r[3] - r[1])), std::clamp(0.5 * (r[0] + r[4] + r[8] - 1.0), -1.0, 1.0)));
        } else {
            const double v_wp = Dist3({n_wfk[3], n_wfk[7], n_wfk[11]}, {prev_wp[3], prev_wp[7], prev_wp[11]}) / dt_s;
            if (is_t1_mode && v_wp > kIsoT1MaxTcpMmS + 1.0e-5) return jobs::MotionStatus::MODE_FORBIDDEN;
            max_wp_spd = std::max(max_wp_spd, v_wp); prev_wp = n_wfk;
        }
        tr.q_steps.push_back(q11); tr.qd_steps.push_back(qd11);
    }
    if (locked_mode && (max_lock_pos > 0.05 || max_lock_ori > 1.0e-3 || std::fabs(q8[6] - (e1_0 + req.delta_e1_rad)) > 1.0e-4 || std::fabs(q8[7] - (e2_0 + req.delta_e2_rad)) > 1.0e-4)) return jobs::MotionStatus::IK_FAILED;
    tr.q_steps.push_back(tr.q_steps.back()); tr.qd_steps.push_back({}); tr.valid = true;
    if (optional_zones != nullptr) {
        out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, tr.q_steps, &tr.start_q);
        if (out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED;
    }
    double max_base_spd = 0.0;
    if (!VerifyFullRtShield8(pkg, tr, is_t1_mode, max_base_spd)) return jobs::MotionStatus::SAFETY_REJECTED;
    MultiAxisStepExecutor exec_chk{};
    if (const auto es = exec_chk.Init(pkg, tr, current_q11, is_t1_mode, 1.0); es != jobs::MotionStatus::OK) return es;
    out.target_q11 = tr.q_steps.back(); out.trajectory = std::move(tr);
    out.max_base_tcp_speed_mm_s = max_base_spd; out.max_wp_tcp_speed_mm_s = max_wp_spd;
    out.max_locked_tcp_pos_err_mm = max_lock_pos; out.max_locked_tcp_ori_err_rad = max_lock_ori;
    return jobs::MotionStatus::OK;
}
}  // namespace robotcontroller::planning
