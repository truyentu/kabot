#include "robotcontroller/planning/WeldPathConfigPlanner.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/kinematics/WristSingularityHandler.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/trajectory/VelocityLookAhead.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcontroller::planning {
namespace {
constexpr double kIsoT1MaxTcpMmS = 250.0, kPi = 3.14159265358979323846;
constexpr std::size_t kMaxSampleWaypoints = 7u, kMaxContinuousSteps = 200000u;
constexpr std::array<double, 13> kPsiSamples{
    0.0,  0.5235987755982988, -0.5235987755982988,  1.0471975511965976, -1.0471975511965976,
    1.5707963267948966, -1.5707963267948966,  2.0943951023931953, -2.0943951023931953,
    2.6179938779914944, -2.6179938779914944,  3.1415926535897932, -3.1415926535897932};
using robotcore::kinematics::FkTransform;
using robotcore::trajectory::CartesianBlendPlan;
using robotcore::trajectory::CartesianInterpStatus;
using robotcore::trajectory::CartesianPose;
using robotcore::trajectory::CartesianSample;
using robotcore::trajectory::LookAheadSegment;
using robotcore::trajectory::MoveCPlan;
using robotcore::trajectory::MoveLPlan;

bool ValidJointVec6(const std::array<double, 6>& q, const robotcore::safety::SafetyConfig& sc) noexcept {
    for (std::size_t j = 0; j < 6; ++j) if (!std::isfinite(q[j]) || q[j] < sc.q_min[j] || q[j] > sc.q_max[j]) return false;
    return true;
}
bool ValidPackage6(const robotcore::config::RobotPackage& pkg) noexcept {
    const auto& sc = pkg.safety;
    if (!IsArm6Package(pkg) || sc.cycle_ns == 0ULL || sc.cycle_ns > 1000000000ULL) return false;
    for (std::size_t j = 0; j < 6; ++j) {
        if (!std::isfinite(sc.q_min[j]) || !std::isfinite(sc.q_max[j]) || sc.q_max[j] <= sc.q_min[j] ||
            !std::isfinite(sc.qd_max[j]) || sc.qd_max[j] <= 0.0 || !std::isfinite(sc.qdd_max[j]) || sc.qdd_max[j] <= 0.0) return false;
    }
    for (int a = 0; a < 3; ++a) if (!std::isfinite(sc.tcp_xyz_mm[a]) || !std::isfinite(sc.tcp_rpy_rad[a])) return false;
    return !sc.check_process || (std::isfinite(sc.travel_speed_max_mm_s) && sc.travel_speed_max_mm_s > 0.0);
}
double JointLimitCost6(const std::array<double, 6>& q, const robotcore::safety::SafetyConfig& sc) noexcept {
    double cost = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
        const double d = (q[j] - 0.5 * (sc.q_min[j] + sc.q_max[j])) / (sc.q_max[j] - sc.q_min[j]);
        cost += d * d;
    }
    return cost;
}
double MaxAbsDiff6(const std::array<double, 6>& a, const std::array<double, 6>& b) noexcept {
    double m = 0.0;
    for (std::size_t j = 0; j < 6; ++j) m = std::max(m, std::abs(a[j] - b[j]));
    return m;
}
bool PoseToFk(const CartesianPose& p, FkTransform& out) noexcept {
    return robotcore::kinematics::PoseToFkTransform(
        p.xyz_mm[0], p.xyz_mm[1], p.xyz_mm[2], p.quat_wxyz[0], p.quat_wxyz[1], p.quat_wxyz[2], p.quat_wxyz[3], out);
}
bool PoseToRotatedFk(const CartesianPose& p, double psi_rad, FkTransform& out) noexcept {
    FkTransform base_tf{};
    return PoseToFk(p, base_tf) && robotcore::kinematics::RotateTargetAroundToolZ(base_tf, psi_rad, out);
}
bool FkMatchesPose(const FkTransform& a, const FkTransform& b, double pos_tol_mm, double rot_cos_tol) noexcept {
    const double dp = std::hypot(a[3] - b[3], std::hypot(a[7] - b[7], a[11] - b[11]));
    const double tr = (a[0] * b[0] + a[4] * b[4] + a[8] * b[8]) + (a[1] * b[1] + a[5] * b[5] + a[9] * b[9]) +
                      (a[2] * b[2] + a[6] * b[6] + a[10] * b[10]);
    return std::isfinite(dp) && std::isfinite(tr) && dp <= pos_tol_mm && tr >= (3.0 - rot_cos_tol);
}
bool SolveTrackedIk6(const robotcore::config::RobotPackage& pkg, const FkTransform& tf,
                     const std::array<double, 3>& tcp_xyz, const std::array<double, 3>& tcp_rpy,
                     const std::array<double, 6>& seed, robotcore::kinematics::PieperIkSolution& out) noexcept {
    std::array<double, 6> q{};
    if (!SolvePackageNearestIk6(pkg, tf, tcp_xyz, tcp_rpy, seed, q)) return false;
    out = {}; out.q = q; out.valid = true;
    return true;
}
bool EvaluateSeedRoll(const robotcore::config::RobotPackage& pkg, const FkTransform* tfs, std::size_t count,
                      const std::array<double, 6>& start_q, double cutoff, double& out_cost) noexcept {
    if (!ValidJointVec6(start_q, pkg.safety)) return false;
    double total = JointLimitCost6(start_q, pkg.safety);
    if (total >= cutoff) return false;
    std::array<double, 6> seed = start_q;
    for (std::size_t i = 1; i < count; ++i) {
        robotcore::kinematics::PieperIkSolution sol{};
        if (!SolveTrackedIk6(pkg, tfs[i], pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, seed, sol) ||
            !ValidJointVec6(sol.q, pkg.safety) || MaxAbsDiff6(sol.q, seed) > 1.2) return false;
        double d2 = 0.0;
        for (std::size_t j = 0; j < 6; ++j) { const double dq = sol.q[j] - seed[j]; d2 += dq * dq; }
        total += JointLimitCost6(sol.q, pkg.safety) + 0.02 * d2;
        if (total >= cutoff) return false;
        seed = sol.q;
    }
    out_cost = total;
    return std::isfinite(out_cost);
}
std::array<double, 3> UnitOrDefault(double x, double y, double z) noexcept {
    const double n = std::hypot(x, std::hypot(y, z));
    return (std::isfinite(n) && n > 1e-9) ? std::array<double, 3>{x / n, y / n, z / n} : std::array<double, 3>{1.0, 0.0, 0.0};
}
std::array<double, 3> Cross3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double Dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
}  // namespace

const char* ToString(WeldPathPlanStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_CONFIG", "INVALID_PATH", "UNREACHABLE", "LOOKAHEAD_FAILED", "INTERP_FAILED", "SAFETY_REJECTED"};
    return static_cast<unsigned>(s) < 7u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}

WeldPathPlanStatus AnalyzeWeldPathConfig(const robotcore::config::RobotPackage& pkg,
                                         const std::vector<CartesianPose>& seam_poses,
                                         const std::array<double, 6>& current_q,
                                         PathConfigAnalysis& out,
                                         double hysteresis_ratio) noexcept {
    if (!ValidPackage6(pkg) || !std::isfinite(hysteresis_ratio) || hysteresis_ratio < 1.0) return WeldPathPlanStatus::INVALID_CONFIG;
    if (seam_poses.size() < 2u || !ValidJointVec6(current_q, pkg.safety)) return WeldPathPlanStatus::INVALID_PATH;
    double seam_len_mm = 0.0;
    FkTransform prev_tf{};
    for (std::size_t i = 0; i < seam_poses.size(); ++i) {
        FkTransform cur_tf{};
        if (!PoseToFk(seam_poses[i], cur_tf)) return WeldPathPlanStatus::INVALID_PATH;
        if (i > 0u) seam_len_mm += std::hypot(cur_tf[3] - prev_tf[3], std::hypot(cur_tf[7] - prev_tf[7], cur_tf[11] - prev_tf[11]));
        prev_tf = cur_tf;
    }
    if (!std::isfinite(seam_len_mm) || seam_len_mm <= 1e-6) return WeldPathPlanStatus::INVALID_PATH;

    std::array<FkTransform, 8> base_tfs{};
    std::size_t n_smp = 0;
    const std::size_t total = seam_poses.size(), step = std::max<std::size_t>(1u, total / kMaxSampleWaypoints);
    for (std::size_t i = 0; i < total && n_smp < kMaxSampleWaypoints; i += step) {
        if (!PoseToFk(seam_poses[i], base_tfs[n_smp])) return WeldPathPlanStatus::INVALID_PATH;
        ++n_smp;
    }
    const auto& last_s = base_tfs[n_smp - 1u];
    if (std::hypot(prev_tf[3] - last_s[3], std::hypot(prev_tf[7] - last_s[7], prev_tf[11] - last_s[11])) > 1e-6 && n_smp < base_tfs.size()) {
        base_tfs[n_smp++] = prev_tf;
    }
    if (n_smp < 2u) return WeldPathPlanStatus::INVALID_PATH;

    PathConfigAnalysis cand{};
    cand.sample_count = n_smp;
    cand.optimal_cost = std::numeric_limits<double>::infinity();
    cand.current_cost = std::numeric_limits<double>::infinity();
    FkTransform cur_q_fk{};
    if (ComputePackageFk6(pkg, current_q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, cur_q_fk) &&
        FkMatchesPose(cur_q_fk, base_tfs[0], 1.0, 2e-3)) {
        double c_cur = 0.0;
        if (EvaluateSeedRoll(pkg, base_tfs.data(), n_smp, current_q, std::numeric_limits<double>::infinity(), c_cur)) cand.current_cost = c_cur;
    }

    std::array<FkTransform, 8> rot_tfs{};
    for (double psi : kPsiSamples) {
        for (std::size_t i = 0; i < n_smp; ++i) {
            if (!robotcore::kinematics::RotateTargetAroundToolZ(base_tfs[i], psi, rot_tfs[i])) return WeldPathPlanStatus::INVALID_PATH;
        }
        std::array<double, 6> seed_hint = current_q;
        if (psi <= -3.0) seed_hint[5] = std::clamp(current_q[5] - kPi, pkg.safety.q_min[5], pkg.safety.q_max[5]);
        else if (psi >= 3.0) seed_hint[5] = std::clamp(current_q[5] + kPi, pkg.safety.q_min[5], pkg.safety.q_max[5]);
        robotcore::kinematics::PieperIkSolutionSet first_set{};
        if (!SolvePackageIk6(pkg, rot_tfs[0], pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, seed_hint, first_set)) continue;
        for (uint8_t b = 0; b < first_set.count; ++b) {
            const auto& sol0 = first_set.solutions[b];
            if (!sol0.valid || !ValidJointVec6(sol0.q, pkg.safety)) continue;
            double c = 0.0;
            if (!EvaluateSeedRoll(pkg, rot_tfs.data(), n_smp, sol0.q, cand.optimal_cost, c)) continue;
            cand.valid = true; cand.optimal_cost = c; cand.optimal_start_q = sol0.q; cand.config = sol0.config; cand.best_psi_rad = psi;
        }
    }
    if (!cand.valid) return WeldPathPlanStatus::UNREACHABLE;
    cand.switch_recommended = (!std::isfinite(cand.current_cost) || (cand.current_cost > cand.optimal_cost * hysteresis_ratio + 1e-12)) &&
                              (MaxAbsDiff6(cand.optimal_start_q, current_q) > 1e-4);
    out = cand;
    return WeldPathPlanStatus::OK;
}

WeldPathPlanStatus PlanContinuousWeldPath(const robotcore::config::RobotPackage& pkg,
                                          const CartesianPose& start_pose,
                                          const std::vector<WeldPathSegmentSpec>& segments,
                                          const std::array<double, 6>& start_q,
                                          bool is_t1_mode,
                                          double psi_rad,
                                          ContinuousWeldTrajectory& out) {
    if (!ValidPackage6(pkg) || !std::isfinite(psi_rad)) return WeldPathPlanStatus::INVALID_CONFIG;
    if (segments.empty() || !ValidJointVec6(start_q, pkg.safety)) return WeldPathPlanStatus::INVALID_PATH;

    robotcore::safety::SafetyConfig eff_safety = pkg.safety;
    eff_safety.strictness = robotcore::safety::Strictness::HARD_REJECT;
    if (is_t1_mode && eff_safety.check_process) eff_safety.travel_speed_max_mm_s = std::min(eff_safety.travel_speed_max_mm_s, kIsoT1MaxTcpMmS);
    const double proc_cap = eff_safety.check_process ? eff_safety.travel_speed_max_mm_s : 1e9;
    const double max_allowed_v = is_t1_mode ? std::min(proc_cap, kIsoT1MaxTcpMmS) : proc_cap;

    FkTransform start_rot_fk{}, start_q_fk{};
    if (!PoseToRotatedFk(start_pose, psi_rad, start_rot_fk) ||
        !ComputePackageFk6(pkg, start_q, eff_safety.tcp_xyz_mm, eff_safety.tcp_rpy_rad, start_q_fk) ||
        !FkMatchesPose(start_q_fk, start_rot_fk, 1.0, 5e-3)) return WeldPathPlanStatus::INVALID_PATH;

    struct SubPrim {
        uint8_t type = 0;
        bool g1_ok = false;
        CartesianPose s{}, v{}, e{};
        std::array<double, 3> t_in{1, 0, 0}, t_out{1, 0, 0};
        double blend_r = 0.0, vmax = 0.0, amax = 0.0, jmax = 0.0;
        MoveLPlan ml{}; CartesianBlendPlan cb{}; MoveCPlan mc{};
        double duration = 0.0, arc_len = 0.0;
    };
    std::vector<CartesianBlendPlan> corner_probes(segments.size());
    std::vector<bool> has_blend(segments.size(), false);
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& sg = segments[i];
        if ((sg.kind != WeldSegKind::MOVE_L && sg.kind != WeldSegKind::MOVE_C) ||
            !std::isfinite(sg.v_max_mm_s) || !std::isfinite(sg.a_max_mm_s2) || !std::isfinite(sg.j_max_mm_s3) || !std::isfinite(sg.blend_radius_mm) ||
            sg.v_max_mm_s <= 0.0 || sg.a_max_mm_s2 <= 0.0 || sg.j_max_mm_s3 <= 0.0 || sg.blend_radius_mm < 0.0) return WeldPathPlanStatus::INVALID_PATH;
        if (sg.v_max_mm_s > max_allowed_v) return WeldPathPlanStatus::SAFETY_REJECTED;
        if (i + 1u < segments.size() && sg.kind == WeldSegKind::MOVE_L && segments[i + 1u].kind == WeldSegKind::MOVE_L && sg.blend_radius_mm > 0.0) {
            const CartesianPose prev_p = (i == 0u) ? start_pose : segments[i - 1u].target;
            if (robotcore::trajectory::PlanCartesianCornerBlend(prev_p, sg.target, segments[i + 1u].target, sg.blend_radius_mm,
                    {0.0, 0.0, sg.v_max_mm_s, sg.a_max_mm_s2, sg.j_max_mm_s3}, corner_probes[i]) != CartesianInterpStatus::OK)
                return WeldPathPlanStatus::INTERP_FAILED;
            has_blend[i] = true;
        }
    }

    std::vector<SubPrim> subs;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& sg = segments[i];
        const bool trimmed_in = (i > 0u && has_blend[i - 1u]), trimmed_out = has_blend[i];
        const CartesianPose seg_s = (i == 0u) ? start_pose : (trimmed_in ? corner_probes[i - 1u].p2 : segments[i - 1u].target);
        const CartesianPose seg_e = trimmed_out ? corner_probes[i].p0 : sg.target;
        if (sg.kind == WeldSegKind::MOVE_L) {
            MoveLPlan mp{};
            if (robotcore::trajectory::PlanMoveL(seg_s, seg_e, {0.0, 0.0, sg.v_max_mm_s, sg.a_max_mm_s2, sg.j_max_mm_s3}, mp) != CartesianInterpStatus::OK)
                return WeldPathPlanStatus::INTERP_FAILED;
            if (mp.stationary) {
                if (!trimmed_in && !trimmed_out) return WeldPathPlanStatus::INVALID_PATH;
            } else {
                const bool g1 = !mp.orientation_only;
                const auto dir = g1 ? UnitOrDefault(mp.unit_dir[0], mp.unit_dir[1], mp.unit_dir[2]) : std::array<double, 3>{1, 0, 0};
                subs.push_back({0, g1, seg_s, {}, seg_e, dir, dir, 0.0, sg.v_max_mm_s, sg.a_max_mm_s2, sg.j_max_mm_s3, mp, {}, {}, 0.0, mp.path_length_mm});
            }
        } else {
            MoveCPlan cp{};
            if (robotcore::trajectory::PlanMoveC(seg_s, sg.via, seg_e, {0.0, 0.0, sg.v_max_mm_s, sg.a_max_mm_s2, sg.j_max_mm_s3}, cp) != CartesianInterpStatus::OK)
                return WeldPathPlanStatus::INTERP_FAILED;
            const auto ncr = Cross3(cp.normal, cp.start_dir);
            const auto tin = UnitOrDefault(ncr[0], ncr[1], ncr[2]);
            const double cs = std::cos(cp.sweep_angle_rad), sn = std::sin(cp.sweep_angle_rad);
            const auto tout = UnitOrDefault(cs * tin[0] - sn * cp.start_dir[0], cs * tin[1] - sn * cp.start_dir[1], cs * tin[2] - sn * cp.start_dir[2]);
            subs.push_back({2, true, seg_s, sg.via, seg_e, tin, tout, 0.0, std::min(sg.v_max_mm_s, std::sqrt(0.4 * sg.a_max_mm_s2 * cp.radius_mm)), sg.a_max_mm_s2, sg.j_max_mm_s3, {}, {}, cp, 0.0, cp.arc_length_mm});
        }
        if (has_blend[i]) {
            const auto& bp = corner_probes[i];
            const auto tin = UnitOrDefault(bp.p1.xyz_mm[0] - bp.p0.xyz_mm[0], bp.p1.xyz_mm[1] - bp.p0.xyz_mm[1], bp.p1.xyz_mm[2] - bp.p0.xyz_mm[2]);
            const auto tout = UnitOrDefault(bp.p2.xyz_mm[0] - bp.p1.xyz_mm[0], bp.p2.xyz_mm[1] - bp.p1.xyz_mm[1], bp.p2.xyz_mm[2] - bp.p1.xyz_mm[2]);
            const double beta = 0.5 * (kPi - std::acos(std::clamp(Dot3(tin, tout), -1.0, 1.0)));
            const double kappa_max = std::max(1e-6, std::cos(beta) / (bp.effective_radius_mm * std::max(1e-4, std::sin(beta) * std::sin(beta))));
            const CartesianPose prev_p = (i == 0u) ? start_pose : segments[i - 1u].target;
            subs.push_back({1, true, prev_p, sg.target, segments[i + 1u].target, tin, tout, sg.blend_radius_mm, std::min(sg.v_max_mm_s, std::sqrt(0.4 * sg.a_max_mm_s2 / kappa_max)), sg.a_max_mm_s2, sg.j_max_mm_s3, {}, bp, {}, 0.0, bp.approx_arc_mm});
        }
    }
    if (subs.empty()) return WeldPathPlanStatus::INVALID_PATH;

    auto sampleSub = [](const SubPrim& sb, double t_local, CartesianSample& cs) noexcept {
        if (sb.type == 0) return robotcore::trajectory::SampleMoveL(sb.ml, t_local, cs);
        return (sb.type == 1) ? robotcore::trajectory::SampleCartesianCornerBlend(sb.cb, t_local, cs) : robotcore::trajectory::SampleMoveC(sb.mc, t_local, cs);
    };

    const double dt_s = static_cast<double>(eff_safety.cycle_ns) * 1e-9;
    const double ndof_j6_mm = (pkg.ndof_urdf.arm_dof >= 6u)
                                  ? std::hypot(pkg.ndof_urdf.joints[5].origin_xyz_mm[0],
                                               std::hypot(pkg.ndof_urdf.joints[5].origin_xyz_mm[1], pkg.ndof_urdf.joints[5].origin_xyz_mm[2]))
                                  : 0.0;
    const double l_wrist = (IsLegacy6rStandardDh(pkg)
                                ? std::abs(eff_safety.dh[5].d_mm)
                                : (ndof_j6_mm + std::hypot(pkg.ndof_urdf.flange_xyz_mm[0], std::hypot(pkg.ndof_urdf.flange_xyz_mm[1], pkg.ndof_urdf.flange_xyz_mm[2])))) +
                           std::hypot(eff_safety.tcp_xyz_mm[0], std::hypot(eff_safety.tcp_xyz_mm[1], eff_safety.tcp_xyz_mm[2]));
    ContinuousWeldTrajectory cand{}; cand.psi_applied_rad = psi_rad;
    robotcore::rt::RtCycle rt_cycle(eff_safety, BuildPackageSafetyModel(pkg));
    std::array<double, 6> cur_q = start_q, cur_qd{}, raw_seed = start_q;
    FkTransform cur_fk = start_q_fk;
    uint64_t now_ns = 10000000ULL; uint32_t seq = 0;

    std::size_t ch_begin = 0;
    while (ch_begin < subs.size()) {
        std::size_t ch_end = ch_begin + 1u;
        while (ch_end < subs.size() && subs[ch_end - 1u].g1_ok && subs[ch_end].g1_ok &&
               Dot3(subs[ch_end - 1u].t_out, subs[ch_end].t_in) >= (1.0 - 1e-5)) ++ch_end;
        double chain_arc_mm = 0.0;
        for (std::size_t m = ch_begin; m < ch_end; ++m) chain_arc_mm += subs[m].arc_len;

        std::array<double, 6> end_seed = raw_seed;
        for (std::size_t m = ch_begin; m < ch_end; ++m) {
            const auto& pr = subs[m];
            const double probe_dur = (pr.type == 0) ? pr.ml.profile.total_duration : ((pr.type == 1) ? pr.cb.profile.total_duration : pr.mc.profile.total_duration);
            for (int p = 1; p <= 8; ++p) {
                CartesianSample ps{}; FkTransform ptf{};
                if (sampleSub(pr, probe_dur * (p / 8.0), ps) != robotcore::trajectory::SampleStatus::OK ||
                    !PoseToRotatedFk({ps.pose.xyz_mm, ps.pose.quat_wxyz}, psi_rad, ptf)) return WeldPathPlanStatus::INTERP_FAILED;
                robotcore::kinematics::PieperIkSolution psol{};
                if (!SolveTrackedIk6(pkg, ptf, eff_safety.tcp_xyz_mm, eff_safety.tcp_rpy_rad, end_seed, psol))
                    return WeldPathPlanStatus::UNREACHABLE;
                end_seed = psol.q;
            }
        }
        robotcore::kinematics::WristSingularityPlan wrist_plan{};
        if (pkg.kinematics.AnalyticalCompatible() &&
            robotcore::kinematics::PrepareWristSingularityAdaptive(cur_q, end_seed, wrist_plan) !=
                robotcore::kinematics::WristSingularityStatus::OK) return WeldPathPlanStatus::INTERP_FAILED;

        double v_cap_wrist = 1e9, a_cap_wrist = 1e9;
        if (wrist_plan.active && chain_arc_mm > 1e-6) {
            const double k4 = std::abs(wrist_plan.end_j4_rad - wrist_plan.start_j4_rad) / chain_arc_mm;
            const double k6 = std::abs(wrist_plan.end_j6_rad - wrist_plan.start_j6_rad) / chain_arc_mm;
            if (k4 > 1e-9) { v_cap_wrist = std::min(v_cap_wrist, 0.75 * eff_safety.qd_max[3] / k4); a_cap_wrist = std::min(a_cap_wrist, 0.65 * eff_safety.qdd_max[3] / k4); }
            if (k6 > 1e-9) { v_cap_wrist = std::min(v_cap_wrist, 0.75 * eff_safety.qd_max[5] / k6); a_cap_wrist = std::min(a_cap_wrist, 0.65 * eff_safety.qdd_max[5] / k6); }
            if (max_allowed_v < 1e8) v_cap_wrist = std::min(v_cap_wrist, 0.90 * max_allowed_v / (1.15 + l_wrist * (k4 + k6 + 0.005)));
        }

        std::vector<LookAheadSegment> la_segs;
        for (std::size_t m = ch_begin; m < ch_end; ++m) {
            auto& sb = subs[m];
            sb.vmax = std::min(sb.vmax, v_cap_wrist); sb.amax = std::min(sb.amax, a_cap_wrist);
            const double eff_len = (sb.type == 0 && sb.ml.orientation_only) ? std::max(1.0, sb.ml.rot_angle_rad * 50.0) : std::max(1e-6, sb.arc_len);
            la_segs.push_back({eff_len, 1.0, 0.0, 0.0, sb.vmax, sb.amax, sb.jmax, 0, 0, 0});
        }
        if (robotcore::trajectory::OptimizeVelocityLookAhead(la_segs.data(), la_segs.size(), 0.0, 0.0, 1.0) !=
            robotcore::trajectory::LookAheadStatus::OK) return WeldPathPlanStatus::LOOKAHEAD_FAILED;

        double chain_dur_s = 0.0;
        for (std::size_t m = ch_begin; m < ch_end; ++m) {
            auto& sb = subs[m]; const auto& la = la_segs[m - ch_begin];
            const robotcore::trajectory::CartesianMotionLimits lim{la.v_start, la.v_end, sb.vmax, sb.amax, sb.jmax};
            CartesianInterpStatus st = CartesianInterpStatus::OK;
            if (sb.type == 0) { st = robotcore::trajectory::PlanMoveL(sb.s, sb.e, lim, sb.ml); sb.duration = sb.ml.profile.total_duration; sb.arc_len = sb.ml.path_length_mm; }
            else if (sb.type == 1) { st = robotcore::trajectory::PlanCartesianCornerBlend(sb.s, sb.v, sb.e, sb.blend_r, lim, sb.cb); sb.duration = sb.cb.profile.total_duration; sb.arc_len = sb.cb.approx_arc_mm; }
            else { st = robotcore::trajectory::PlanMoveC(sb.s, sb.v, sb.e, lim, sb.mc); sb.duration = sb.mc.profile.total_duration; sb.arc_len = sb.mc.arc_length_mm; }
            if (st != CartesianInterpStatus::OK || sb.duration <= 0.0) return WeldPathPlanStatus::INTERP_FAILED;
            chain_dur_s += sb.duration;
        }

        double t_chain = dt_s; bool done_chain = false;
        while (!done_chain) {
            if (cand.q_steps.size() >= kMaxContinuousSteps) return WeldPathPlanStatus::INVALID_PATH;
            if (t_chain >= chain_dur_s) { t_chain = chain_dur_s; done_chain = true; }
            double rem_t = t_chain, s_prefix = 0.0;
            std::size_t idx = ch_begin;
            while (idx + 1u < ch_end && rem_t > subs[idx].duration) { rem_t -= subs[idx].duration; s_prefix += subs[idx].arc_len; ++idx; }
            const auto& sb = subs[idx];
            CartesianSample cs{}; FkTransform tf_k{};
            if (sampleSub(sb, std::min(rem_t, sb.duration), cs) != robotcore::trajectory::SampleStatus::OK ||
                !PoseToRotatedFk({cs.pose.xyz_mm, cs.pose.quat_wxyz}, psi_rad, tf_k)) return WeldPathPlanStatus::INTERP_FAILED;

            robotcore::kinematics::PieperIkSolution ik_sol{};
            if (!SolveTrackedIk6(pkg, tf_k, eff_safety.tcp_xyz_mm, eff_safety.tcp_rpy_rad, raw_seed, ik_sol))
                return WeldPathPlanStatus::UNREACHABLE;
            raw_seed = ik_sol.q;
            const double u_chain = (chain_arc_mm > 1e-9) ? std::clamp((s_prefix + cs.path_s_mm) / chain_arc_mm, 0.0, 1.0) : (t_chain / chain_dur_s);
            if (pkg.kinematics.AnalyticalCompatible()) {
                if (robotcore::kinematics::ShouldApplyWristOverride(wrist_plan, u_chain)) ++cand.wrist_override_steps;
                if (robotcore::kinematics::ApplyWristSingularityOverride(wrist_plan, u_chain, ik_sol.q) !=
                    robotcore::kinematics::WristSingularityStatus::OK) return WeldPathPlanStatus::INTERP_FAILED;
            }

            now_ns += eff_safety.cycle_ns; ++seq;
            RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0};
            cmd.seq = seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = now_ns; cmd.override_pct = 1.0f;
            RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
            fb.seq = seq; fb.status_flags = RT_STATUS_RUNNING; fb.ts_ns = now_ns;
            for (std::size_t j = 0; j < 6; ++j) { cmd.q[j] = ik_sol.q[j]; cmd.qd[j] = (ik_sol.q[j] - cur_q[j]) / dt_s; fb.q[j] = cur_q[j]; fb.qd[j] = cur_qd[j]; }
            const auto prep = rt_cycle.Prepare(cmd, fb, now_ns);
            if (!prep.publish || prep.safety.verdict != RT_VERDICT_ACCEPT) return WeldPathPlanStatus::SAFETY_REJECTED;
            std::array<double, 6> next_q{};
            for (std::size_t j = 0; j < 6; ++j) next_q[j] = prep.command.q[j];
            FkTransform next_fk{};
            if (!ComputePackageFk6(pkg, next_q, eff_safety.tcp_xyz_mm, eff_safety.tcp_rpy_rad, next_fk))
                return WeldPathPlanStatus::SAFETY_REJECTED;
            const double step_v = std::hypot(next_fk[3] - cur_fk[3], std::hypot(next_fk[7] - cur_fk[7], next_fk[11] - cur_fk[11])) / dt_s;
            if (!std::isfinite(step_v) || step_v > max_allowed_v) return WeldPathPlanStatus::SAFETY_REJECTED;
            cur_fk = next_fk; cur_q = next_q;
            for (std::size_t j = 0; j < 6; ++j) cur_qd[j] = prep.command.qd[j];
            cand.q_steps.push_back(cur_q); cand.qd_steps.push_back(cur_qd);
            t_chain += dt_s;
        }
        cand.total_duration_s += chain_dur_s; ch_begin = ch_end;
    }
    if (cand.q_steps.empty()) return WeldPathPlanStatus::INVALID_PATH;
    cand.valid = true; out = std::move(cand);
    return WeldPathPlanStatus::OK;
}
}  // namespace robotcontroller::planning
