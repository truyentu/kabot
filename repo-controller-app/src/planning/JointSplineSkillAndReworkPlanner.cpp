#include "robotcontroller/planning/JointSplineSkillAndReworkPlanner.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
namespace robotcontroller::planning { namespace {
constexpr double kIsoT1MaxTcpMmS = 250.0, kVelM = 0.999, kAccM = 0.995, kAdr004MaxTrim = 0.20;
constexpr std::size_t kMaxTotalSteps = 200000u;
using robotcore::kinematics::FkTransform;
constexpr FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
bool Fin(double v) noexcept { return std::isfinite(v); }
double Dist3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return std::hypot(a[0] - b[0], std::hypot(a[1] - b[1], a[2] - b[2])); }
bool UnitNrm3(const std::array<double, 3>& v, std::array<double, 3>& u) noexcept {
    if (!Fin(v[0]) || !Fin(v[1]) || !Fin(v[2])) return false;
    const double n = std::hypot(v[0], std::hypot(v[1], v[2])); return std::fabs(n - 1.0) <= 1.0e-2 && (u = {v[0] / n, v[1] / n, v[2] / n}, true);
}
FkTransform InvSe3(const FkTransform& t) noexcept {
    return {t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]), t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]),
            t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0, 0, 0, 1};
}
FkTransform MulSe3(const FkTransform& a, const FkTransform& b) noexcept {
    FkTransform c{}; for (int r = 0; r < 4; ++r) for (int col = 0; col < 4; ++col) for (int k = 0; k < 4; ++k) c[4 * r + col] += a[4 * r + k] * b[4 * k + col]; return c;
}
std::array<double, 3> XformPt(const FkTransform& t, const std::array<double, 3>& p) noexcept {
    return {t[0] * p[0] + t[1] * p[1] + t[2] * p[2] + t[3], t[4] * p[0] + t[5] * p[1] + t[6] * p[2] + t[7], t[8] * p[0] + t[9] * p[1] + t[10] * p[2] + t[11]};
}
double MaxTcpCap(const robotcore::safety::SafetyConfig& sc, bool is_t1) noexcept { const double p = sc.check_process ? sc.travel_speed_max_mm_s : 1.0e6; return is_t1 ? std::min(p, kIsoT1MaxTcpMmS) : p; }
bool IsIgnoredExtAxis(int j, uint8_t mask) noexcept { return (j >= 6) && (((mask >> (j - 6)) & 1u) != 0u); }
uint8_t AllowedExtMask(int nj) noexcept { return (nj > 6) ? static_cast<uint8_t>((1u << (nj - 6)) - 1u) : 0u; }

bool BuildPkgPositionerPod(const robotcore::config::RobotPackage& pkg, robotcore::kinematics::PositionerConfigPod& out) noexcept {
    const int nj = pkg.safety.num_joints;
    if ((nj != 7 && nj != 8) || !pkg.positioner_frame.configured || pkg.external_axes.size() != static_cast<std::size_t>(nj - 6)) return false;
    robotcore::kinematics::PositionerConfigPod c{}; c.mode = robotcore::kinematics::PositionerChainMode::URDF_CHAIN;
    c.base_xyz_mm = pkg.positioner_frame.base_xyz_mm; c.base_rpy_rad = pkg.positioner_frame.base_rpy_rad;
    c.faceplate_xyz_mm = pkg.positioner_frame.faceplate_xyz_mm; c.faceplate_rpy_rad = pkg.positioner_frame.faceplate_rpy_rad;
    c.e1 = {pkg.external_axes[0].origin_xyz_mm, pkg.external_axes[0].origin_rpy_rad, pkg.external_axes[0].axis, pkg.external_axes[0].q_min_rad, pkg.external_axes[0].q_max_rad};
    c.e2 = (nj == 8) ? robotcore::kinematics::PositionerJointPod{pkg.external_axes[1].origin_xyz_mm, pkg.external_axes[1].origin_rpy_rad, pkg.external_axes[1].axis, pkg.external_axes[1].q_min_rad, pkg.external_axes[1].q_max_rad}
                     : robotcore::kinematics::PositionerJointPod{{}, {}, {0.0, 0.0, 1.0}, -1.0, 1.0};
    robotcore::kinematics::PositionerFkResultPod fk{};
    return robotcore::kinematics::ComputePositionerFk(c, pkg.external_axes[0].home_rad, (nj == 8) ? pkg.external_axes[1].home_rad : 0.0, fk, true) == robotcore::kinematics::PositionerStatus::OK && (out = c, true);
}
bool CheckPkgAndToolN(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                      const robotcore::kinematics::PositionerConfigPod* opt_pos, bool& has_pos, robotcore::kinematics::PositionerConfigPod& ep) noexcept {
    const auto& sc = pkg.safety; const auto ik_eff = robotcore::kinematics::SelectEffectiveIkSolver(pkg.kinematics);
    robotcore::trajectory::JointMotionLimitsN lim{}; std::array<double, 3> wn{};
    if (pkg.kinematics.num_joints != 6 || !pkg.motion.has_jerk_limits || sc.num_joints < 6 || sc.num_joints > 8 || sc.num_external_axes < 0 ||
        sc.num_joints != 6 + sc.num_external_axes || sc.cycle_ns == 0ULL || sc.stale_command_ns == 0ULL || sc.stale_feedback_ns == 0ULL ||
        (ik_eff != robotcore::kinematics::IKSolverType::ANALYTICAL && ik_eff != robotcore::kinematics::IKSolverType::NUMERICAL) ||
        robotcore::trajectory::BuildJointMotionLimitsN(sc, pkg.motion.all_max_jerk_rad_s3, lim) != robotcore::trajectory::LimitsStatus::OK ||
        (sc.check_process && (!Fin(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0 || !Fin(sc.torch_angle_max_deg) || sc.torch_angle_max_deg <= 0.0 || sc.torch_angle_max_deg > 180.0 || !UnitNrm3(sc.work_normal, wn))) ||
        tool.frame_id != "base" || !IsSafeCatalogId(tool.tcp_id) || !MatchesCertifiedSafetyTcp(tool.tcp_xyz_mm, tool.tcp_rpy_rad, sc)) return false;
    for (int i = sc.num_joints; i < 11; ++i) { const auto u = static_cast<std::size_t>(i); if (!Fin(sc.q_min[u]) || !Fin(sc.q_max[u]) || !Fin(sc.qd_max[u]) || !Fin(sc.qdd_max[u])) return false; }
    if (sc.num_joints == 6) { has_pos = false; return opt_pos == nullptr; }
    robotcore::kinematics::PositionerConfigPod chk{}; if (!BuildPkgPositionerPod(pkg, chk)) return false;
    ep = (opt_pos != nullptr) ? *opt_pos : chk;
    ep.e1.q_min_rad = std::max(ep.e1.q_min_rad, sc.q_min[6]); ep.e1.q_max_rad = std::min(ep.e1.q_max_rad, sc.q_max[6]);
    if (sc.num_joints == 8) { ep.e2.q_min_rad = std::max(ep.e2.q_min_rad, sc.q_min[7]); ep.e2.q_max_rad = std::min(ep.e2.q_max_rad, sc.q_max[7]); }
    else { ep.e2.q_min_rad = std::min(ep.e2.q_min_rad, -1.0e-3); ep.e2.q_max_rad = std::max(ep.e2.q_max_rad, 1.0e-3); }
    std::array<double, 16> wp_inv{}; double wp_err = 1.0; robotcore::kinematics::PositionerFkResultPod pfk{}; has_pos = true;
    return Fin(ep.e1.q_min_rad) && Fin(ep.e1.q_max_rad) && ep.e1.q_min_rad < ep.e1.q_max_rad && Fin(ep.e2.q_min_rad) && Fin(ep.e2.q_max_rad) && ep.e2.q_min_rad < ep.e2.q_max_rad &&
           adapters::VerifyRigidTransformAndInverse(ep.workpiece_mount, wp_inv, wp_err) &&
           robotcore::kinematics::ComputePositionerFk(ep, 0.5 * (ep.e1.q_min_rad + ep.e1.q_max_rad), (sc.num_joints == 8) ? 0.5 * (ep.e2.q_min_rad + ep.e2.q_max_rad) : 0.0, pfk, true) == robotcore::kinematics::PositionerStatus::OK;
}
bool CheckQ11N(const robotcore::safety::SafetyConfig& sc, bool has_pos, const robotcore::kinematics::PositionerConfigPod& ep, const std::array<double, 11>& q) noexcept {
    for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); if (!Fin(q[u]) || (j >= sc.num_joints && q[u] != 0.0) || (j < sc.num_joints && (q[u] < sc.q_min[u] || q[u] > sc.q_max[u]))) return false; }
    return !has_pos || (q[6] >= ep.e1.q_min_rad && q[6] <= ep.e1.q_max_rad && (sc.num_joints < 8 || (q[7] >= ep.e2.q_min_rad && q[7] <= ep.e2.q_max_rad)));
}
void SampleHermiteLocalN(const MultiAxisStepTrajectory& tr, int nj, double dt_s, double tau_s, std::array<double, 11>& q) noexcept {
    q.fill(0.0); const std::size_t n = tr.q_steps.size(); const double uc = std::clamp(tau_s, 0.0, static_cast<double>(n) * dt_s) / dt_s;
    const std::size_t k = std::min(n - 1u, static_cast<std::size_t>(uc)); const double s = std::clamp(uc - static_cast<double>(k), 0.0, 1.0), s2 = s * s, s3 = s2 * s;
    const auto& q0 = (k == 0u) ? tr.start_q : tr.q_steps[k - 1u]; const auto& q1 = tr.q_steps[k];
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j);
        const double v0 = (k == 0u) ? 0.0 : 0.5 * (tr.qd_steps[k - 1u][u] + tr.qd_steps[k][u]), v1 = (k + 1u >= n) ? 0.0 : 0.5 * (tr.qd_steps[k][u] + tr.qd_steps[k + 1u][u]);
        q[u] = (2.0 * s3 - 3.0 * s2 + 1.0) * q0[u] + (s3 - 2.0 * s2 + s) * dt_s * v0 + (-2.0 * s3 + 3.0 * s2) * q1[u] + (s3 - s2) * dt_s * v1;
    }
}
bool VerifyFullRtShieldFromStateN(const robotcore::config::RobotPackage& pkg, const MultiAxisStepTrajectory& tr, const std::array<double, 11>& init_q, const std::array<double, 11>& init_qd,
                                  bool is_t1_mode, double& out_max_tcp_mm_s, double v_sc, double aj_sc, const robotcore::kinematics::PositionerConfigPod* opt_pos = nullptr) noexcept {
    auto sc = pkg.safety; sc.strictness = robotcore::safety::Strictness::HARD_REJECT; const int nj = sc.num_joints;
    if (is_t1_mode && sc.check_process) sc.travel_speed_max_mm_s = std::min(sc.travel_speed_max_mm_s, kIsoT1MaxTcpMmS);
    if (tr.q_steps.empty() || tr.q_steps.size() != tr.qd_steps.size() || tr.q_steps.size() > kMaxTotalSteps) return false;
    for (double v : tr.qd_steps.back()) if (v != 0.0) return false;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; robotcore::rt::RtCycle cyc(sc);
    std::array<double, 11> fb_q = init_q, fb_qd = init_qd; FkTransform prev_fk{}, prev_wp{};
    if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {fb_q[0], fb_q[1], fb_q[2], fb_q[3], fb_q[4], fb_q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, prev_fk)) return false;
    if (opt_pos != nullptr && robotcore::kinematics::TransformRobotBasePoseToWorkpiece(*opt_pos, kId4, prev_fk, fb_q[6], (nj == 8) ? fb_q[7] : 0.0, prev_wp) != robotcore::kinematics::PositionerStatus::OK) return false;
    uint64_t now_ns = 1000000ULL; double max_spd = 0.0;
    for (std::size_t k = 0; k < tr.q_steps.size(); ++k) {
        now_ns += sc.cycle_ns; RtCommandV1 cmd{}; RtFeedbackV1 fb{};
        cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
        cmd.seq = fb.seq = static_cast<uint32_t>(k + 1u); cmd.ts_ns = fb.ts_ns = now_ns; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int j = 0; j < 11; ++j) {
            const auto u = static_cast<std::size_t>(j); const double q = tr.q_steps[k][u], qd = tr.qd_steps[k][u];
            if (!Fin(q) || !Fin(qd) || (j >= nj && (q != 0.0 || qd != 0.0)) ||
                (j < nj && (q < sc.q_min[u] || q > sc.q_max[u] || std::fabs(qd - (q - fb_q[u]) / dt_s) > 1.0e-4 || std::fabs(qd) > kVelM * v_sc * sc.qd_max[u] || std::fabs(qd - fb_qd[u]) > kAccM * aj_sc * sc.qdd_max[u] * dt_s))) return false;
            cmd.q[u] = q; cmd.qd[u] = qd; fb.q[u] = fb_q[u]; fb.qd[u] = fb_qd[u];
        }
        if (const auto prep = cyc.Prepare(cmd, fb, now_ns); !prep.publish || prep.safety.verdict != RT_VERDICT_ACCEPT) return false;
        FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {cmd.q[0], cmd.q[1], cmd.q[2], cmd.q[3], cmd.q[4], cmd.q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return false;
        double v_mm_s = Dist3({fk[3], fk[7], fk[11]}, {prev_fk[3], prev_fk[7], prev_fk[11]}) / dt_s;
        if (opt_pos != nullptr) {
            FkTransform wp{}; if (robotcore::kinematics::TransformRobotBasePoseToWorkpiece(*opt_pos, kId4, fk, cmd.q[6], (nj == 8) ? cmd.q[7] : 0.0, wp) != robotcore::kinematics::PositionerStatus::OK) return false;
            v_mm_s = std::max(v_mm_s, Dist3({wp[3], wp[7], wp[11]}, {prev_wp[3], prev_wp[7], prev_wp[11]}) / dt_s); prev_wp = wp;
        }
        if (!Fin(v_mm_s) || (is_t1_mode && v_mm_s > kIsoT1MaxTcpMmS) || (sc.check_process && v_mm_s > sc.travel_speed_max_mm_s)) return false;
        max_spd = std::max(max_spd, v_mm_s); prev_fk = fk; fb_q = tr.q_steps[k]; fb_qd = tr.qd_steps[k];
    }
    out_max_tcp_mm_s = max_spd; return true;
}
CollisionReport SweepNonContactCollisionN(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, bool has_pos, const robotcore::kinematics::PositionerConfigPod& ep,
                                          const MultiAxisStepTrajectory& tr, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& col_cfg) {
    FkTransform inv_fp0 = kId4; const int nj = pkg.safety.num_joints;
    if (has_pos) {
        robotcore::kinematics::PositionerFkResultPod fk0{};
        if (robotcore::kinematics::ComputePositionerFk(ep, pkg.external_axes[0].home_rad, (nj == 8) ? pkg.external_axes[1].home_rad : 0.0, fk0, true) != robotcore::kinematics::PositionerStatus::OK)
            return {CollisionVerdict::INVALID_INPUT, "positioner", 0, -1, 0.0};
        inv_fp0 = InvSe3(fk0.world_to_faceplate);
    }
    CollisionReport rep{CollisionVerdict::CLEAR, "", 0, -1, std::numeric_limits<double>::infinity()};
    auto eval_step = [&](const std::array<double, 11>& qk, std::size_t idx) {
        ValidatedSceneView dyn = scene;
        if (has_pos) {
            robotcore::kinematics::PositionerFkResultPod fks{};
            if (robotcore::kinematics::ComputePositionerFk(ep, qk[6], (nj == 8) ? qk[7] : 0.0, fks, true) != robotcore::kinematics::PositionerStatus::OK) { rep = {CollisionVerdict::INVALID_INPUT, "positioner", idx, -1, 0.0}; return false; }
            const FkTransform dt = MulSe3(fks.world_to_faceplate, inv_fp0);
            for (auto& obb : dyn.obstacles_base) {
                if (obb.kind != "workpiece" && obb.obstacle_id.rfind("pos_", 0) != 0 && obb.obstacle_id.rfind("faceplate", 0) != 0) continue;
                obb.center_base_mm = XformPt(dt, obb.center_base_mm); std::array<double, 9> nr{};
                for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) nr[3 * r + c] = dt[4 * r] * obb.rot_base_from_local[c] + dt[4 * r + 1] * obb.rot_base_from_local[3 + c] + dt[4 * r + 2] * obb.rot_base_from_local[6 + c];
                obb.rot_base_from_local = nr;
            }
        }
        auto r = CheckPoseCollisionFree(pkg, tool, {qk[0], qk[1], qk[2], qk[3], qk[4], qk[5]}, dyn, now_ns, col_cfg, false); r.segment_index = idx;
        if (r.verdict != CollisionVerdict::CLEAR) { rep = r; return false; }
        rep.min_clearance_mm = std::min(rep.min_clearance_mm, r.min_clearance_mm); return true;
    };
    const std::size_t st = std::min<std::size_t>(8u, std::max<std::size_t>(1u, tr.q_steps.size() / col_cfg.substeps_per_segment));
    if (eval_step(tr.start_q, 0u)) {
        for (std::size_t k = 0; k < tr.q_steps.size(); k += st) if (!eval_step(tr.q_steps[k], k)) return rep;
        (void)eval_step(tr.q_steps.back(), tr.q_steps.size() - 1u);
    }
    return rep;
}
}  // namespace

const char* ToString(TypedSkillKind kind) noexcept {
    static const char* const k[] = {"MACHINE_TEND_PICK_PLACE", "POSTWELD_LASER_INSPECT_SWEEP", "APPROVED_CAP_REWORK_PASS"};
    return static_cast<unsigned>(kind) < 3u ? k[static_cast<unsigned>(kind)] : "MACHINE_TEND_PICK_PLACE";
}
const char* ToString(SkillLifecycleState state) noexcept {
    static const char* const k[] = {"IDLE", "PREFLIGHTED", "RUNNING", "PAUSED_PATH_BRAKE", "COMPLETED", "CANCELLED", "FAULT_RECOVERY"};
    return static_cast<unsigned>(state) < 7u ? k[static_cast<unsigned>(state)] : "FAULT_RECOVERY";
}

jobs::MotionStatus PlanJointSplineMotionJob(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg,
    const JointSplineJobRequest& req, bool is_t1_mode, JointSplineJobOutput& out, const ValidatedSceneView* optional_scene,
    uint64_t now_ns, const CollisionCheckConfig& col_cfg, const robotcore::safety::WorkspaceZoneSetPod* optional_zones) {
    out = JointSplineJobOutput{}; const auto& sc = pkg.safety; bool has_pos = false; robotcore::kinematics::PositionerConfigPod ep{};
    if (!CheckPkgAndToolN(pkg, tool, optional_pos_cfg, has_pos, ep)) return jobs::MotionStatus::INVALID_CONFIG;
    if (!Fin(req.speed_scale) || req.speed_scale <= 0.0 || req.speed_scale > 1.0 || !Fin(req.payload_velocity_scale) || req.payload_velocity_scale <= 0.0 || req.payload_velocity_scale > 1.0 ||
        !Fin(req.payload_accel_jerk_scale) || req.payload_accel_jerk_scale <= 0.0 || req.payload_accel_jerk_scale > 1.0 || !Fin(req.min_total_duration_s) || req.min_total_duration_s < 0.0 || req.min_total_duration_s > 600.0 ||
        (req.external_axis_ignore_mask & static_cast<uint8_t>(~AllowedExtMask(sc.num_joints))) != 0u || req.q_knots_rad.size() < 2u || req.q_knots_rad.size() > robotcore::trajectory::MAX_SPLINE_KNOTS ||
        (optional_scene != nullptr && (col_cfg.substeps_per_segment < 2u || col_cfg.substeps_per_segment > 512u))) return jobs::MotionStatus::INVALID_ARGUMENT;
    if (req.payload_velocity_scale < 0.25 || req.payload_accel_jerk_scale < 0.0625) return jobs::MotionStatus::SAFETY_REJECTED;
    if (req.use_time_blocks) {
        if (req.segment_time_block_s.size() != req.q_knots_rad.size() - 1u) return jobs::MotionStatus::INVALID_ARGUMENT;
        for (double tb : req.segment_time_block_s) if (!Fin(tb) || tb < 1.0e-3 || tb > 1.0e4) return jobs::MotionStatus::INVALID_ARGUMENT;
    }
    const int nj = sc.num_joints; robotcore::trajectory::JointSplineRequestN creq{};
    creq.num_joints = nj; creq.knot_count = static_cast<uint8_t>(req.q_knots_rad.size());
    creq.external_axis_ignore_mask = req.external_axis_ignore_mask; creq.use_time_blocks = req.use_time_blocks; creq.accel_jerk_scale = 1.0;
    for (std::size_t k = 0; k < req.q_knots_rad.size(); ++k) {
        auto qk = req.q_knots_rad[k];
        for (int j = 0; j < 11; ++j) {
            if (!Fin(qk[static_cast<std::size_t>(j)]) || (j >= nj && qk[static_cast<std::size_t>(j)] != 0.0)) return jobs::MotionStatus::INVALID_ARGUMENT;
            if (j < nj && IsIgnoredExtAxis(j, req.external_axis_ignore_mask)) qk[static_cast<std::size_t>(j)] = req.q_knots_rad[0][static_cast<std::size_t>(j)];
        }
        if (!CheckQ11N(sc, has_pos, ep, qk)) return jobs::MotionStatus::SAFETY_REJECTED;
        creq.q_knots_rad[k] = qk; if (req.use_time_blocks && k + 1u < req.q_knots_rad.size()) creq.segment_time_block_s[k] = req.segment_time_block_s[k];
    }
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9, v_sc = req.payload_velocity_scale, aj_sc = req.payload_accel_jerk_scale;
    const double max_tcp = is_t1_mode ? std::min(kIsoT1MaxTcpMmS, v_sc * MaxTcpCap(sc, true)) : (v_sc * MaxTcpCap(sc, false));
    robotcore::trajectory::JointMotionCapN cap{}; robotcore::trajectory::JointMotionLimitsN lim{}; auto j_max = pkg.motion.all_max_jerk_rad_s3;
    for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); cap.qd_max_rad_s[u] = 0.90 * v_sc * sc.qd_max[u]; cap.qdd_max_rad_s2[u] = 0.80 * aj_sc * sc.qdd_max[u]; j_max[u] *= 0.80 * aj_sc; }
    if (robotcore::trajectory::BuildJointMotionLimitsN(sc, j_max, lim, &cap) != robotcore::trajectory::LimitsStatus::OK) return jobs::MotionStatus::INVALID_CONFIG;

    double sp_scale = is_t1_mode ? std::min(req.speed_scale, 0.45) : req.speed_scale, min_dur = req.min_total_duration_s;
    robotcore::trajectory::JointSplinePlanN cplan{}; MultiAxisStepTrajectory tr{}; bool ok = false;
    for (int att = 0; att < 8; ++att) {
        creq.plan_speed_scale = sp_scale; creq.min_total_duration_s = min_dur;
        const auto pst = robotcore::trajectory::PlanJointSplineN(lim, creq, cplan);
        if (pst == robotcore::trajectory::JointSplineStatus::DEGENERATE_KNOTS || pst == robotcore::trajectory::JointSplineStatus::INVALID_INPUT) return jobs::MotionStatus::INVALID_ARGUMENT;
        if (pst == robotcore::trajectory::JointSplineStatus::OUT_OF_JOINT_LIMITS) return jobs::MotionStatus::SAFETY_REJECTED;
        if (pst != robotcore::trajectory::JointSplineStatus::OK || cplan.num_steps + 2u > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;

        tr = {{}, {}, creq.q_knots_rad[0], sc.cycle_ns, nj, is_t1_mode, false};
        tr.q_steps.reserve(static_cast<std::size_t>(cplan.num_steps) + 1u); tr.qd_steps.reserve(static_cast<std::size_t>(cplan.num_steps) + 1u);
        std::array<double, 11> pq = creq.q_knots_rad[0], pqd{}; FkTransform pfk{}, pwp{};
        if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {pq[0], pq[1], pq[2], pq[3], pq[4], pq[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pfk)) return jobs::MotionStatus::IK_FAILED;
        if (has_pos && robotcore::kinematics::TransformRobotBasePoseToWorkpiece(ep, kId4, pfk, pq[6], (nj == 8) ? pq[7] : 0.0, pwp) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::IK_FAILED;
        double ratio = 1.0;
        for (uint64_t s = 1; s <= cplan.num_steps; ++s) {
            robotcore::trajectory::JointPtpNSample smp{};
            if (robotcore::trajectory::SampleJointSplineN(cplan, std::min(cplan.total_duration_s, static_cast<double>(s) * dt_s), smp) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
            std::array<double, 11> qd{};
            for (int j = 0; j < nj; ++j) {
                const auto u = static_cast<std::size_t>(j); qd[u] = (smp.q[u] - pq[u]) / dt_s;
                ratio = std::max({ratio, std::fabs(qd[u]) / (0.94 * v_sc * sc.qd_max[u]), std::sqrt(std::fabs(qd[u] - pqd[u]) / (0.86 * aj_sc * sc.qdd_max[u] * dt_s))});
            }
            FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {smp.q[0], smp.q[1], smp.q[2], smp.q[3], smp.q[4], smp.q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return jobs::MotionStatus::IK_FAILED;
            double v_mm_s = Dist3({fk[3], fk[7], fk[11]}, {pfk[3], pfk[7], pfk[11]}) / dt_s;
            if (has_pos) {
                FkTransform wp{}; if (robotcore::kinematics::TransformRobotBasePoseToWorkpiece(ep, kId4, fk, smp.q[6], (nj == 8) ? smp.q[7] : 0.0, wp) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::IK_FAILED;
                v_mm_s = std::max(v_mm_s, Dist3({wp[3], wp[7], wp[11]}, {pwp[3], pwp[7], pwp[11]}) / dt_s); pwp = wp;
            }
            ratio = std::max(ratio, v_mm_s / (0.92 * max_tcp)); tr.q_steps.push_back(smp.q); tr.qd_steps.push_back(qd); pq = smp.q; pqd = qd; pfk = fk;
        }
        for (int j = 0; j < nj; ++j) ratio = std::max(ratio, std::sqrt(std::fabs(pqd[static_cast<std::size_t>(j)]) / (0.86 * aj_sc * sc.qdd_max[static_cast<std::size_t>(j)] * dt_s)));
        if (ratio > 1.0) { const double d = 1.08 * ratio; sp_scale = std::max(0.01, sp_scale / d); min_dur = std::max(min_dur, cplan.total_duration_s * d); continue; }
        tr.q_steps.push_back(pq); tr.qd_steps.push_back({}); tr.valid = true; ok = true; break;
    }
    if (!ok) return jobs::MotionStatus::PLAN_FAILED;
    if (optional_zones != nullptr && (out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, tr.q_steps, &tr.start_q)).verdict != robotcore::safety::ZoneVerdict::CLEAR)
        return jobs::MotionStatus::SAFETY_REJECTED;
    if (optional_scene != nullptr && (out.collision = SweepNonContactCollisionN(pkg, tool, has_pos, ep, tr, *optional_scene, now_ns, col_cfg)).verdict != CollisionVerdict::CLEAR)
        return jobs::MotionStatus::SAFETY_REJECTED;
    double max_spd = 0.0;
    if (!VerifyFullRtShieldFromStateN(pkg, tr, tr.start_q, {}, is_t1_mode, max_spd, v_sc, aj_sc, has_pos ? &ep : nullptr)) return jobs::MotionStatus::SAFETY_REJECTED;
    out.trajectory = std::move(tr); out.core_plan = cplan; out.total_duration_s = cplan.total_duration_s; out.max_tcp_speed_mm_s = max_spd;
    return jobs::MotionStatus::OK;
}

jobs::MotionStatus PlanStop2PathBrakeTrajectory(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::trajectory::JointSplinePlanN& core_plan,
    double trigger_t_s, bool is_t1_mode, PathBrakeTrajectoryOutput& out, double payload_velocity_scale, double payload_accel_jerk_scale,
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones, const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg) {
    out = PathBrakeTrajectoryOutput{}; const auto& sc = pkg.safety; bool has_pos = false; robotcore::kinematics::PositionerConfigPod ep{};
    if (!CheckPkgAndToolN(pkg, tool, optional_pos_cfg, has_pos, ep)) return jobs::MotionStatus::INVALID_CONFIG;
    if (!core_plan.valid || core_plan.num_joints != sc.num_joints || core_plan.cycle_ns != sc.cycle_ns || !Fin(trigger_t_s) || trigger_t_s < 0.0 || trigger_t_s > core_plan.total_duration_s ||
        !Fin(payload_velocity_scale) || payload_velocity_scale <= 0.0 || payload_velocity_scale > 1.0 || !Fin(payload_accel_jerk_scale) || payload_accel_jerk_scale <= 0.0 || payload_accel_jerk_scale > 1.0)
        return jobs::MotionStatus::INVALID_ARGUMENT;
    if (payload_velocity_scale < 0.25 || payload_accel_jerk_scale < 0.0625) return jobs::MotionStatus::SAFETY_REJECTED;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    robotcore::trajectory::JointPtpNSample init_smp{}, prev_smp{}; robotcore::trajectory::PathMaintainingBrakeStateN bstate{};
    if (robotcore::trajectory::SampleJointSplineN(core_plan, trigger_t_s, init_smp) != robotcore::trajectory::SampleStatus::OK ||
        robotcore::trajectory::InitPathMaintainingBrakeN(core_plan, trigger_t_s, bstate) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
    if (!CheckQ11N(sc, has_pos, ep, init_smp.q)) return jobs::MotionStatus::SAFETY_REJECTED;
    std::array<double, 11> init_qd{};
    if (trigger_t_s >= dt_s && robotcore::trajectory::SampleJointSplineN(core_plan, trigger_t_s - dt_s, prev_smp) == robotcore::trajectory::SampleStatus::OK)
        for (int j = 0; j < sc.num_joints; ++j) init_qd[static_cast<std::size_t>(j)] = (init_smp.q[static_cast<std::size_t>(j)] - prev_smp.q[static_cast<std::size_t>(j)]) / dt_s;
    const double trig_u = bstate.u; MultiAxisStepTrajectory tr{{}, {}, init_smp.q, sc.cycle_ns, sc.num_joints, is_t1_mode, false};
    std::array<double, 11> pq = init_smp.q; double max_err = 0.0;
    while (!bstate.standstill_reached) {
        if (tr.q_steps.size() + 2u > kMaxTotalSteps) return jobs::MotionStatus::PLAN_FAILED;
        robotcore::trajectory::JointPtpNSample bsmp{}; std::array<double, 11> q_curve{};
        if (robotcore::trajectory::StepPathMaintainingBrakeN(core_plan, bstate, bsmp) != robotcore::trajectory::SampleStatus::OK ||
            robotcore::trajectory::EvaluateJointSplineAtParamN(core_plan, bstate.u, q_curve) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
        if (!CheckQ11N(sc, has_pos, ep, bsmp.q)) return jobs::MotionStatus::SAFETY_REJECTED;
        std::array<double, 11> qd{};
        for (int j = 0; j < sc.num_joints; ++j) { const auto u = static_cast<std::size_t>(j); max_err = std::max(max_err, std::fabs(bsmp.q[u] - q_curve[u])); qd[u] = (bsmp.q[u] - pq[u]) / dt_s; }
        tr.q_steps.push_back(bsmp.q); tr.qd_steps.push_back(qd); pq = bsmp.q;
    }
    tr.q_steps.push_back(pq); tr.qd_steps.push_back({}); tr.valid = true;
    if (optional_zones != nullptr && (out.zone_report = CheckTrajectoryWorkspaceZones(sc, tool, *optional_zones, tr.q_steps, &tr.start_q)).verdict != robotcore::safety::ZoneVerdict::CLEAR)
        return jobs::MotionStatus::SAFETY_REJECTED;
    double max_spd = 0.0;
    if (!VerifyFullRtShieldFromStateN(pkg, tr, init_smp.q, init_qd, is_t1_mode, max_spd, payload_velocity_scale, payload_accel_jerk_scale, has_pos ? &ep : nullptr))
        return jobs::MotionStatus::SAFETY_REJECTED;
    out = {std::move(tr), trig_u, bstate.u, max_err, max_spd, static_cast<std::size_t>(bstate.brake_steps), out.zone_report};
    return jobs::MotionStatus::OK;
}

jobs::MotionStatus TypedSkillLifecycleRunner::PreflightSkill(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg,
    const std::array<double, 11>& start_q11, bool is_t1_mode, const TypedSkillRequest& req, const std::vector<SubmitIoRule>& active_submit_rules,
    const ValidatedSceneView* optional_scene, uint64_t now_ns, const CollisionCheckConfig& col_cfg, const robotcore::safety::WorkspaceZoneSetPod* optional_zones) {
    if (snap_.state == SkillLifecycleState::FAULT_RECOVERY) return jobs::MotionStatus::FAULT_LATCHED;
    if (snap_.state == SkillLifecycleState::RUNNING || snap_.state == SkillLifecycleState::PAUSED_PATH_BRAKE) return jobs::MotionStatus::BUSY;
    snap_ = {}; active_traj_ = {}; seam_windows_.clear(); core_plan_ = {}; has_zones_ = false; has_pos_ = false;
    if (!IsSafeCatalogId(req.skill_id) || static_cast<unsigned>(req.kind) > 2u) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (const auto& r : active_submit_rules)
        if (static_cast<unsigned>(r.op) > 5u || (r.op == SubmitRuleOp::REQUEST_ROB_STOP ? r.target_out_pin != 0u : (r.target_out_pin < 1u || r.target_out_pin > 64u)))
            return jobs::MotionStatus::INVALID_ARGUMENT;
    bool has_pos = false; robotcore::kinematics::PositionerConfigPod ep{};
    if (!CheckPkgAndToolN(pkg, tool, optional_pos_cfg, has_pos, ep)) return jobs::MotionStatus::INVALID_CONFIG;
    if (!CheckQ11N(pkg.safety, has_pos, ep, start_q11)) return jobs::MotionStatus::INVALID_ARGUMENT;
    if (const uint64_t clash = AuditSharedOutputConflicts(req.digital_out_mask64, active_submit_rules); clash != 0ULL) {
        snap_.skill_id = req.skill_id; snap_.kind = req.kind; snap_.conflict_out_mask64 = clash; return jobs::MotionStatus::SAFETY_REJECTED;
    }

    MultiAxisStepTrajectory next_traj{}; std::vector<SeamStepWindow> next_wins; robotcore::trajectory::JointSplinePlanN next_core{};
    double app_tr = 0.0, app_wr = 0.0, max_spd = 0.0, v_sc = 1.0, aj_sc = 1.0; bool arc_en = false, clamped = false;
    if (req.kind == TypedSkillKind::MACHINE_TEND_PICK_PLACE) {
        auto jreq = req.joint_spline; if (jreq.q_knots_rad.empty()) return jobs::MotionStatus::INVALID_ARGUMENT;
        const auto& qf = jreq.q_knots_rad.front();
        for (int j = 0; j < 11; ++j) if (!Fin(qf[static_cast<std::size_t>(j)]) || (j >= pkg.safety.num_joints && qf[static_cast<std::size_t>(j)] != 0.0)) return jobs::MotionStatus::INVALID_ARGUMENT;
        if (!CheckQ11N(pkg.safety, has_pos, ep, qf)) return jobs::MotionStatus::SAFETY_REJECTED;
        double d0 = 0.0; for (int j = 0; j < pkg.safety.num_joints; ++j) d0 = std::max(d0, std::fabs(qf[static_cast<std::size_t>(j)] - start_q11[static_cast<std::size_t>(j)]));
        if (d0 > 1.0e-4) {
            if (jreq.use_time_blocks || jreq.q_knots_rad.size() >= robotcore::trajectory::MAX_SPLINE_KNOTS) return jobs::MotionStatus::INVALID_ARGUMENT;
            jreq.q_knots_rad.insert(jreq.q_knots_rad.begin(), start_q11);
        } else jreq.q_knots_rad.front() = start_q11;
        JointSplineJobOutput jout{};
        if (const auto ms = PlanJointSplineMotionJob(pkg, tool, optional_pos_cfg, jreq, is_t1_mode, jout, optional_scene, now_ns, col_cfg, optional_zones); ms != jobs::MotionStatus::OK) return ms;
        next_traj = std::move(jout.trajectory); next_core = jout.core_plan; max_spd = jout.max_tcp_speed_mm_s; v_sc = jreq.payload_velocity_scale; aj_sc = jreq.payload_accel_jerk_scale;
    } else if (req.kind == TypedSkillKind::POSTWELD_LASER_INSPECT_SWEEP) {
        std::array<double, 3> nu{};
        if (!Fin(req.inspect_speed_mm_s) || req.inspect_speed_mm_s <= 0.0 || !Fin(req.inspect_standoff_mm) || req.inspect_standoff_mm < 10.0 || req.inspect_standoff_mm > 150.0 ||
            req.inspect_knots_mm.size() < 4u || !UnitNrm3(req.inspect_normal, nu)) return jobs::MotionStatus::INVALID_ARGUMENT;
        std::vector<std::array<double, 3>> scan_knots; scan_knots.reserve(req.inspect_knots_mm.size());
        for (const auto& p : req.inspect_knots_mm) {
            if (!Fin(p[0]) || !Fin(p[1]) || !Fin(p[2])) return jobs::MotionStatus::INVALID_ARGUMENT;
            scan_knots.push_back({p[0] + req.inspect_standoff_mm * nu[0], p[1] + req.inspect_standoff_mm * nu[1], p[2] + req.inspect_standoff_mm * nu[2]});
        }
        auto scfg = req.spline_cfg; scfg.standoff_mm = std::clamp(req.spline_cfg.standoff_mm, 15.0, 60.0); CurvedSplinePlanOutput sout{};
        if (const auto ms = PlanCurvedSplineWeldJob(pkg, tool, has_pos ? &ep : optional_pos_cfg, scan_knots, nu, {}, start_q11, req.inspect_speed_mm_s, is_t1_mode, scfg, sout, optional_scene, now_ns, col_cfg, optional_zones); ms != jobs::MotionStatus::OK) return ms;
        if (optional_scene != nullptr && SweepNonContactCollisionN(pkg, tool, has_pos, ep, sout.trajectory, *optional_scene, now_ns, col_cfg).verdict != CollisionVerdict::CLEAR) return jobs::MotionStatus::SAFETY_REJECTED;
        if (!VerifyFullRtShieldFromStateN(pkg, sout.trajectory, sout.trajectory.start_q, {}, is_t1_mode, max_spd, scfg.payload_velocity_scale, scfg.payload_accel_jerk_scale, has_pos ? &ep : nullptr)) return jobs::MotionStatus::SAFETY_REJECTED;
        next_traj = std::move(sout.trajectory); v_sc = scfg.payload_velocity_scale; aj_sc = scfg.payload_accel_jerk_scale;
    } else {
        const auto& rw = req.rework;
        if (!IsSafeCatalogId(rw.proposal_id) || !Fin(rw.rework_travel_trim_ratio) || !Fin(rw.rework_wire_trim_ratio) || !Fin(rw.base_travel_speed_mm_s) || rw.base_travel_speed_mm_s <= 0.0 ||
            !Fin(rw.cap_weave_amplitude_mm) || rw.cap_weave_amplitude_mm < 0.0 || rw.cap_weave_amplitude_mm > 12.0 || rw.rework_knots_mm.size() < 4u) return jobs::MotionStatus::INVALID_ARGUMENT;
        if (rw.review_status != "accepted" || rw.quality_class != "REWORK_CAP_PROPOSAL" || !rw.rework_permitted) return jobs::MotionStatus::SAFETY_REJECTED;
        app_tr = std::clamp(rw.rework_travel_trim_ratio, -kAdr004MaxTrim, kAdr004MaxTrim); app_wr = std::clamp(rw.rework_wire_trim_ratio, -kAdr004MaxTrim, kAdr004MaxTrim);
        clamped = (std::fabs(rw.rework_travel_trim_ratio) > kAdr004MaxTrim || std::fabs(rw.rework_wire_trim_ratio) > kAdr004MaxTrim);
        welding::WeaveConfig wv{}; if (rw.cap_weave_amplitude_mm > 1.0e-6) { wv.pattern = welding::WeavePattern::SINUSOIDAL; wv.amplitude_mm = rw.cap_weave_amplitude_mm; wv.wavelength_mm = 10.0; }
        CurvedSplinePlanOutput sout{};
        if (const auto ms = PlanCurvedSplineWeldJob(pkg, tool, has_pos ? &ep : optional_pos_cfg, rw.rework_knots_mm, rw.seam_normal, wv, start_q11, rw.base_travel_speed_mm_s * (1.0 + app_tr), is_t1_mode, req.spline_cfg, sout, optional_scene, now_ns, col_cfg, optional_zones); ms != jobs::MotionStatus::OK) return ms;
        if (!VerifyFullRtShieldFromStateN(pkg, sout.trajectory, sout.trajectory.start_q, {}, is_t1_mode, max_spd, req.spline_cfg.payload_velocity_scale, req.spline_cfg.payload_accel_jerk_scale, has_pos ? &ep : nullptr)) return jobs::MotionStatus::SAFETY_REJECTED;
        next_wins.push_back({"rework_cap_" + rw.proposal_id, 0u, sout.seam_start_step, sout.seam_end_step, false});
        next_traj = std::move(sout.trajectory); arc_en = !is_t1_mode; v_sc = req.spline_cfg.payload_velocity_scale; aj_sc = req.spline_cfg.payload_accel_jerk_scale;
    }
    last_pkg_ = pkg; last_tool_ = tool; core_plan_ = next_core; v_sc_ = v_sc; aj_sc_ = aj_sc; is_t1_ = is_t1_mode;
    has_zones_ = (optional_zones != nullptr); if (has_zones_) last_zones_ = *optional_zones;
    has_pos_ = has_pos; if (has_pos_) last_pos_ = ep;
    active_traj_ = std::move(next_traj); seam_windows_ = std::move(next_wins);
    snap_ = {req.skill_id, "", req.kind, SkillLifecycleState::PREFLIGHTED, arc_en, clamped, 0ULL, app_tr, app_wr, max_spd, 0.0, active_traj_.q_steps.size(), seam_windows_.size()};
    return jobs::MotionStatus::OK;
}

jobs::MotionStatus TypedSkillLifecycleRunner::StartSkill() noexcept {
    if (snap_.state == SkillLifecycleState::FAULT_RECOVERY) return jobs::MotionStatus::FAULT_LATCHED;
    return (snap_.state == SkillLifecycleState::PREFLIGHTED && active_traj_.valid) ? (snap_.state = SkillLifecycleState::RUNNING, jobs::MotionStatus::OK) : jobs::MotionStatus::UNCONFIGURED;
}
jobs::MotionStatus TypedSkillLifecycleRunner::TriggerPausePathBrake(double elapsed_t_s, PathBrakeTrajectoryOutput* out_brake) {
    if (snap_.state != SkillLifecycleState::RUNNING || !active_traj_.valid) return jobs::MotionStatus::UNCONFIGURED;
    if (!Fin(elapsed_t_s) || elapsed_t_s < 0.0) return jobs::MotionStatus::INVALID_ARGUMENT;
    auto fail_closed = [&](jobs::MotionStatus st) { LatchFault("path_brake_failed"); return st; };
    if (core_plan_.valid) {
        PathBrakeTrajectoryOutput brk{};
        if (const auto ms = PlanStop2PathBrakeTrajectory(last_pkg_, last_tool_, core_plan_, std::min(elapsed_t_s, core_plan_.total_duration_s), is_t1_, brk, v_sc_, aj_sc_, has_zones_ ? &last_zones_ : nullptr, has_pos_ ? &last_pos_ : nullptr); ms != jobs::MotionStatus::OK) return fail_closed(ms);
        snap_.paused_u = brk.stopped_u; snap_.arc_enabled = false; snap_.state = SkillLifecycleState::PAUSED_PATH_BRAKE; if (out_brake != nullptr) *out_brake = std::move(brk); return jobs::MotionStatus::OK;
    }
    const auto& sc = last_pkg_.safety; const int nj = sc.num_joints; const std::size_t n = active_traj_.q_steps.size();
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9, total_s = static_cast<double>(n) * dt_s;
    const std::size_t m = std::min(n, static_cast<std::size_t>(std::llround(std::min(elapsed_t_s, total_s) / dt_s)));
    const std::array<double, 11> init_q = (m == 0u) ? active_traj_.start_q : active_traj_.q_steps[m - 1u];
    const std::array<double, 11> init_qd = (m == 0u) ? std::array<double, 11>{} : active_traj_.qd_steps[m - 1u];
    double tau = static_cast<double>(m) * dt_s, alpha = (m == 0u || m >= n) ? 0.0 : 1.0; const double trig_u = tau;
    MultiAxisStepTrajectory brk_tr{{}, {}, init_q, sc.cycle_ns, nj, is_t1_, false}; std::array<double, 11> pq = init_q, pqd = init_qd;
    auto step_ok = [&](double a_try, double& nt, std::array<double, 11>& nq, std::array<double, 11>& nqd) noexcept {
        nt = std::min(total_s, tau + a_try * dt_s); SampleHermiteLocalN(active_traj_, nj, dt_s, nt, nq); nqd.fill(0.0);
        for (int j = 0; j < nj; ++j) {
            const auto u = static_cast<std::size_t>(j); const double w = (nq[u] - pq[u]) / dt_s;
            if (!Fin(nq[u]) || nq[u] < sc.q_min[u] || nq[u] > sc.q_max[u] || std::fabs(w) > 0.98 * v_sc_ * sc.qd_max[u] || std::fabs(w - pqd[u]) > 0.92 * aj_sc_ * sc.qdd_max[u] * dt_s) return false;
            nqd[u] = w;
        }
        return CheckQ11N(sc, has_pos_, last_pos_, nq);
    };
    while (alpha > 1.0e-6 && tau < total_s) {
        if (brk_tr.q_steps.size() + 2u > kMaxTotalSteps) return fail_closed(jobs::MotionStatus::PLAN_FAILED);
        double nt = tau, hi = alpha; std::array<double, 11> nq{}, nqd{};
        if (step_ok(0.0, nt, nq, nqd)) break;
        if (!step_ok(hi, nt, nq, nqd) && !(hi = std::min(1.0, alpha + 0.02), step_ok(hi, nt, nq, nqd))) return fail_closed(jobs::MotionStatus::PLAN_FAILED);
        double lo = 0.0, best_a = hi, best_t = nt; auto best_q = nq, best_qd = nqd;
        for (int it = 0; it < 14; ++it) {
            const double mid = 0.5 * (lo + best_a); double mt = tau; std::array<double, 11> mq{}, mqd{};
            if (step_ok(mid, mt, mq, mqd)) { best_a = mid; best_t = mt; best_q = mq; best_qd = mqd; } else lo = mid;
        }
        brk_tr.q_steps.push_back(best_q); brk_tr.qd_steps.push_back(best_qd); pq = best_q; pqd = best_qd; tau = best_t; alpha = std::min(best_a, std::max(0.0, alpha - 1.0e-4));
    }
    brk_tr.q_steps.push_back(pq); brk_tr.qd_steps.push_back({}); brk_tr.valid = true;
    TrajectoryZoneReport zr{}; double max_spd = 0.0;
    if (has_zones_ && (zr = CheckTrajectoryWorkspaceZones(sc, last_tool_, last_zones_, brk_tr.q_steps, &brk_tr.start_q)).verdict != robotcore::safety::ZoneVerdict::CLEAR) return fail_closed(jobs::MotionStatus::SAFETY_REJECTED);
    if (!VerifyFullRtShieldFromStateN(last_pkg_, brk_tr, init_q, init_qd, is_t1_, max_spd, v_sc_, aj_sc_, has_pos_ ? &last_pos_ : nullptr)) return fail_closed(jobs::MotionStatus::SAFETY_REJECTED);
    const std::size_t bsteps = brk_tr.q_steps.size(); snap_.paused_u = tau; snap_.arc_enabled = false; snap_.state = SkillLifecycleState::PAUSED_PATH_BRAKE;
    if (out_brake != nullptr) *out_brake = {std::move(brk_tr), trig_u, snap_.paused_u, 0.0, max_spd, bsteps, zr};
    return jobs::MotionStatus::OK;
}
jobs::MotionStatus TypedSkillLifecycleRunner::ResumeFromPause() noexcept {
    if (snap_.state != SkillLifecycleState::PAUSED_PATH_BRAKE || !active_traj_.valid) return jobs::MotionStatus::UNCONFIGURED;
    snap_.state = SkillLifecycleState::RUNNING; snap_.arc_enabled = (snap_.kind == TypedSkillKind::APPROVED_CAP_REWORK_PASS && !is_t1_); return jobs::MotionStatus::OK;
}
jobs::MotionStatus TypedSkillLifecycleRunner::MarkCompleted() noexcept {
    return (snap_.state == SkillLifecycleState::RUNNING) ? (snap_.state = SkillLifecycleState::COMPLETED, snap_.arc_enabled = false, jobs::MotionStatus::OK) : jobs::MotionStatus::UNCONFIGURED;
}
jobs::MotionStatus TypedSkillLifecycleRunner::CancelSkill() noexcept {
    if (snap_.state != SkillLifecycleState::PREFLIGHTED && snap_.state != SkillLifecycleState::RUNNING && snap_.state != SkillLifecycleState::PAUSED_PATH_BRAKE) return jobs::MotionStatus::UNCONFIGURED;
    snap_.state = SkillLifecycleState::CANCELLED; snap_.arc_enabled = false; active_traj_ = {}; seam_windows_.clear(); core_plan_ = {}; return jobs::MotionStatus::OK;
}
void TypedSkillLifecycleRunner::LatchFault(const std::string& reason) {
    snap_.state = SkillLifecycleState::FAULT_RECOVERY; snap_.fault_reason = reason.empty() ? "skill_fault" : reason; snap_.arc_enabled = false; active_traj_ = {}; seam_windows_.clear(); core_plan_ = {};
}
jobs::MotionStatus TypedSkillLifecycleRunner::RecoverFault(bool operator_confirmed) noexcept {
    if (snap_.state != SkillLifecycleState::FAULT_RECOVERY) return jobs::MotionStatus::UNCONFIGURED;
    return operator_confirmed ? (snap_ = {}, active_traj_ = {}, seam_windows_.clear(), core_plan_ = {}, jobs::MotionStatus::OK) : jobs::MotionStatus::SAFETY_REJECTED;
}
}  // namespace robotcontroller::planning
